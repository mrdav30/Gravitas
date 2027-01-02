//=======================================================================
// SolidBody2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Chronicler;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Represents deterministic pure 2D body state owned by one world context.
/// </summary>
/// <content>Owns core body state, motion configuration, initialization and sleep/wake lifecycle.</content>
public sealed partial class SolidBody2D : IRecordable
{
    private Vector2d _position;
    private Fixed64 _rotation;
    private Fixed64 _hostYawRotation;
    private FixedQuaternion _hostYaw = FixedQuaternion.Identity;
    private Vector2d _linearVelocity;
    private Vector2d _linearAccelerationStore;
    private Vector2d _deltaAcceleration;
    private Fixed64 _linearSpeed;
    private Fixed64 _mass;
    private Vector2d _localCenterOfMassOffset;
    private bool _centerOfMassOffsetExplicit;
    private Fixed64 _momentOfInertia;
    private Fixed64 _inverseMomentOfInertia;
    private Fixed64 _angularVelocity;
    private Fixed64 _angularAccelerationStore;
    private Fixed64 _deltaAngularAcceleration;
    private Fixed64 _angularSpeed;
    private bool _isSleeping;
    private PhysicsMobilityType _motionType;
    private int _sleepFrameCount;
    private bool _sleepEnabled = true;
    private int _sleepFrameThreshold = 16;
    private Fixed64 _sleepLinearSpeedThreshold = (Fixed64)0.001f;
    private Fixed64 _sleepAngularSpeedThreshold = (Fixed64)0.001f;
    private ContinuousCollisionMode _continuousCollisionMode = ContinuousCollisionMode.Inherit;
    private long _continuousCollisionFrameToken = -1;
    private readonly SwiftList<ContinuousCollisionMotionSegment2D> _continuousCollisionTrajectory =
        new(PhysicsSettings.DefaultContinuousCollisionMaxToiIterations + 1);
    private bool _continuousCollisionHandoffPending;
    private long _continuousCollisionHandoffToken = -1;
    private Fixed64 _continuousCollisionHandoffRemainingTime;
    private readonly SwiftList<Physics2DHit> _continuousCollisionHits = new();
    private readonly SwiftList<int> _rotationalContinuousCollisionCandidateIds = new();
    private readonly SwiftList<PhysicsMixedHit> _continuousMixedCollisionHits = new();

    /// <summary>Creates a pure 2D body bound to a host agent and collider.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    /// <param name="collider">Collider bound to the new body.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="agent"/> or <paramref name="collider"/> is null.</exception>
    public SolidBody2D(IMatterAgent agent, LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        Agent = agent;
        Context = agent.Context;
        Collider = collider;
        _rotationalMixedKnownManifold = Context.CollisionScratch.MixedCcdCandidate;
        _rotationalMixedEarliestManifold = Context.CollisionScratch.MixedCcdImpact;
    }

    /// <summary>Gets the host agent that owns this body.</summary>
    public IMatterAgent Agent { get; }

    /// <summary>Gets the world context supplied by the host agent.</summary>
    public GravitasWorldContext Context { get; }

    /// <summary>Gets the runtime 2D collider attached to this body.</summary>
    public LSCollider2D Collider { get; }

    /// <summary>
    /// Gets the ephemeral simulated-body slot, or <c>-1</c> for a static or
    /// unregistered body.
    /// </summary>
    public int DynamicId { get; internal set; } = -1;

    // Scratch for the append-only island gather. Recheck against the current
    // node list before use, including after sorting or body reuse.
    internal int IslandNodeHint;

    /// <summary>Gets whether the body is initialized and registered.</summary>
    public bool Active { get; private set; }

    private BodyFreezeAxes2D _freezeAxes;

    /// <summary>
    /// Gets or sets the planar translational and yaw rotational degrees of
    /// freedom frozen for pure 2D solver response, integration, CCD, and
    /// rotational CCD.
    /// </summary>
    /// <exception cref="System.ArgumentException">Unsupported 2D freeze axis bits.</exception>
    public BodyFreezeAxes2D FreezeAxes
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _freezeAxes;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                (value & ~BodyFreezeAxes2D.All) != BodyFreezeAxes2D.None,
                nameof(value),
                "Unsupported 2D freeze axis bits.");

            if (_freezeAxes == value)
                return;

            _freezeAxes = value;
            ApplyFreezeConstraintsToMotion();
            RefreshPartitionMobility();
            Context.RecordMotionChange(this);
            // Frozen axes do not change the dynamic role or coverage, but can
            // change whether an existing membership participates in collisions.
            if (Active)
                RefreshPartitionAwakeState();
        }
    }

    /// <summary>
    /// Gets whether both planar translation axes are frozen.
    /// </summary>
    public bool IsPositionFullyFrozen
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => (_freezeAxes & BodyFreezeAxes2D.Position) == BodyFreezeAxes2D.Position;
    }

    /// <summary>
    /// Gets this body's explicit solver-controlled, host-controlled, or static
    /// runtime role.
    /// </summary>
    public PhysicsMobilityType MotionType => _motionType;

    /// <summary>
    /// Gets whether the solver controls this body.
    /// </summary>
    public bool IsDynamic => _motionType == PhysicsMobilityType.Dynamic;

    /// <summary>
    /// Gets whether this body is excluded from per-frame motion.
    /// </summary>
    public bool IsStatic => _motionType == PhysicsMobilityType.Static;

    /// <summary>
    /// Gets whether the host controls this body's pose.
    /// </summary>
    public bool IsKinematic => _motionType == PhysicsMobilityType.Kinematic;

    /// <summary>
    /// Changes this registered body's runtime role between fixed-step
    /// transactions.
    /// </summary>
    /// <remarks>Change roles between fixed steps. The registration and collider identity are retained.</remarks>
    /// <exception cref="System.ArgumentOutOfRangeException">
    /// <paramref name="motionType"/> is undefined.
    /// </exception>
    /// <exception cref="System.InvalidOperationException">
    /// The body is not currently registered, its context registration has been
    /// reset, or a simulation transaction or callback is active.
    /// </exception>
    /// <param name="motionType">Mobility role used for integration, response and partition membership.</param>
    public void SetMotionType(PhysicsMobilityType motionType)
    {
        if (!PrepareMotionTypeTransition(motionType))
            return;

        if (motionType != PhysicsMobilityType.Dynamic)
            PublishAuthoritativePose();
        CommitMotionTypeTransition(motionType);
    }

    internal bool PrepareMotionTypeTransition(PhysicsMobilityType motionType)
    {
        motionType.ThrowIfInvalid(nameof(motionType));
        ThrowIfRuntimeRegistrationMissing();
        if (_motionType == motionType)
            return false;

        Context.ThrowIfFixedStepMutationNotAllowed();
        Collider.ValidateCurrentRuntimeTransform();
        return true;
    }

    internal void CommitMotionTypeTransition(PhysicsMobilityType motionType)
    {
        ReconcileMotionTypeRegistration(motionType);

        ClearMotionForMotionTypeTransition();
        _isSleeping = false;
        _sleepFrameCount = 0;
        InvalidateContinuousCollisionFrame();
        ApplyFreezeConstraintsToMotion();
        RefreshMassPropertiesFromColliderShape();
        RefreshPartitionMobility();
    }

    internal void ApplyLoadedMotionType(PhysicsMobilityType motionType)
    {
        motionType.ThrowIfInvalid(nameof(motionType));
        if (_motionType == motionType)
            return;

        if (!Active)
        {
            _motionType = motionType;
            return;
        }

        ReconcileMotionTypeRegistration(motionType);
        InvalidateContinuousCollisionFrame();
    }

    internal void PreflightLoadedMotionType(PhysicsMobilityType motionType)
    {
        motionType.ThrowIfInvalid(nameof(motionType));
        if (!Active)
            return;

        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        Collider.ValidateCurrentRuntimeTransform();
    }

    internal void ThrowIfRuntimeRegistrationMissing()
    {
        ChronicleGuard.ThrowIfTrue(
            !Active,
            nameof(SolidBody2D),
            "2D body runtime state cannot change before initialization or after deactivation.");
        ChronicleGuard.ThrowIfTrue(
            !Context.Physics2D.TryGetColliderById(Collider.Id, out LSCollider2D? registeredCollider)
                || !ReferenceEquals(registeredCollider, Collider)
                || !ReferenceEquals(Collider.Body, this),
            nameof(SolidBody2D),
            "2D body runtime state cannot change after its registration has been reset or replaced.");
    }

    private void ReconcileMotionTypeRegistration(PhysicsMobilityType motionType)
    {
        PhysicsMobilityType previousMotionType = _motionType;
        InvalidateMassDependentSolverState();

        _motionType = motionType;
        Context.Physics2D.RefreshBodyMotionTypeRegistration(this, previousMotionType);
        Context.Physics2D.RefreshColliderServiceRefreshRegistration(Collider);
    }

    private void ClearMotionForMotionTypeTransition()
    {
        _linearVelocity = Vector2d.Zero;
        _linearAccelerationStore = Vector2d.Zero;
        _deltaAcceleration = Vector2d.Zero;
        _linearSpeed = Fixed64.Zero;
        _angularVelocity = Fixed64.Zero;
        _angularAccelerationStore = Fixed64.Zero;
        _deltaAngularAcceleration = Fixed64.Zero;
        _angularSpeed = Fixed64.Zero;
    }

    /// <summary>
    /// Selects the deterministic tunneling guard used when this pure 2D body commits frame movement.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The value is not a declared continuous-collision mode.</exception>
    public ContinuousCollisionMode ContinuousCollisionMode
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionMode;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            value.ThrowIfInvalid(nameof(value));
            _continuousCollisionMode = value;
        }
    }

    /// <summary>
    /// Gets the number of continuous-collision impacts consumed by the most recent 2D late simulation step.
    /// </summary>
    public int LastContinuousCollisionToiIterationCount { get; private set; }

    /// <summary>
    /// Gets whether a CCD work/state limit or unresolved refinement required a conservative clamp in the most recent 2D late simulation step.
    /// </summary>
    public bool LastContinuousCollisionToiIterationLimitReached { get; private set; }

    /// <summary>
    /// Gets whether pure 2D yaw rotation is frozen.
    /// </summary>
    public bool IsRotationFullyFrozen
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => (_freezeAxes & BodyFreezeAxes2D.Rotation) == BodyFreezeAxes2D.Rotation;
    }

    /// <summary>Gets or sets mass in kilograms. Non-positive mass disables solver motion.</summary>
    /// <remarks>
    /// A changed runtime value must be assigned between fixed steps. It refreshes inertia,
    /// invalidates cached impulses and CCD state, and wakes the body without changing its
    /// role, pose, velocities, or already accepted accelerations. Equal values are a no-op.
    /// </remarks>
    public Fixed64 Mass
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _mass;
        set
        {
            if (_mass == value)
                return;

            if (!Active)
            {
                _mass = value;
                return;
            }

            PreflightMassPropertyChange();
            RefreshMomentOfInertia(value, _localCenterOfMassOffset);
            _mass = value;
            CompleteMassPropertyChange();
        }
    }

    private void PreflightMassPropertyChange()
    {
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        Collider.ValidateCurrentRuntimeTransform();
    }

    private void CompleteMassPropertyChange()
    {
        InvalidateMassDependentSolverState();
        InvalidateContinuousCollisionFrame();
        _sleepFrameCount = 0;
        _isSleeping = false;
        // Wake alone cannot synchronize an already-awake zero-mass body.
        RefreshPartitionAwakeState();
    }

    private void InvalidateMassDependentSolverState()
    {
        Context.Physics2D.ClearWarmStartCachesForCollider(Collider);
        Context.Constraints2D.ClearSolverCachesForBody(this);
        Context.Physics2D.InvalidateContinuousCollisionStateForBodyMutation(this, DynamicId);
    }

    private void RefreshPartitionAwakeState()
    {
        Context.Collisions2D.RefreshPartitionAwakeState(Collider);
        Context.MixedCollisions.Refresh2DPartitionAwakeState(Collider);
    }

    /// <summary>Gets the reciprocal mass, or zero when the mass is non-positive.</summary>
    public Fixed64 InverseMass => _mass > Fixed64.Zero ? Fixed64.One / _mass : Fixed64.Zero;

    /// <summary>
    /// Gets whether solver-side response may translate this pure 2D body.
    /// </summary>
    public bool CanTranslate => Active && DynamicId >= 0 && IsDynamic && !IsPositionFullyFrozen && Mass > Fixed64.Zero;

    /// <summary>
    /// Gets whether solver-side response may rotate this pure 2D body around its yaw axis.
    /// </summary>
    public bool CanRotate => Active
        && DynamicId >= 0
        && IsDynamic
        && !IsRotationFullyFrozen
        && _inverseMomentOfInertia > Fixed64.Zero;

    internal bool HasSolverMobility => CanTranslate || CanRotate;

    /// <summary>
    /// Gets the inverse mass that should be used by pure 2D and mixed response.
    /// </summary>
    public Fixed64 EffectiveInverseMass => CanTranslate ? InverseMass : Fixed64.Zero;

    /// <summary>
    /// Gets the inverse scalar moment that should be used by pure 2D angular response.
    /// </summary>
    public Fixed64 EffectiveInverseMomentOfInertia => CanRotate ? _inverseMomentOfInertia : Fixed64.Zero;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector2d ProjectLinearMotion(Vector2d value)
    {
        if (value == Vector2d.Zero || IsPositionFullyFrozen)
            return Vector2d.Zero;

        Fixed64 x = (_freezeAxes & BodyFreezeAxes2D.PositionX) == BodyFreezeAxes2D.PositionX ? Fixed64.Zero : value.X;
        Fixed64 y = (_freezeAxes & BodyFreezeAxes2D.PositionY) == BodyFreezeAxes2D.PositionY ? Fixed64.Zero : value.Y;
        return new Vector2d(x, y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Vector2d ProjectLinearEndpoint(Vector2d start, Vector2d end)
    {
        Fixed64 x = (_freezeAxes & BodyFreezeAxes2D.PositionX) == BodyFreezeAxes2D.PositionX ? start.X : end.X;
        Fixed64 y = (_freezeAxes & BodyFreezeAxes2D.PositionY) == BodyFreezeAxes2D.PositionY ? start.Y : end.Y;
        return new Vector2d(x, y);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Fixed64 GetConstrainedInverseMass(Vector2d axis)
    {
        if (!CanTranslate || axis == Vector2d.Zero)
            return Fixed64.Zero;

        Fixed64 axisMagnitudeSquared = axis.MagnitudeSquared;
        if (axisMagnitudeSquared <= Fixed64.Epsilon)
            return Fixed64.Zero;

        Vector2d allowedAxis = ProjectLinearMotion(axis);
        Fixed64 allowedScale = Vector2d.Dot(allowedAxis, axis) / axisMagnitudeSquared;
        return allowedScale > Fixed64.Zero ? InverseMass * allowedScale : Fixed64.Zero;
    }

    /// <summary>Gets the scalar moment of inertia around the yaw axis.</summary>
    public Fixed64 MomentOfInertia => _momentOfInertia;

    /// <summary>Gets the reciprocal yaw moment of inertia.</summary>
    public Fixed64 InverseMomentOfInertia => _inverseMomentOfInertia;

    /// <summary>Gets the signed yaw velocity.</summary>
    public Fixed64 AngularVelocity => _angularVelocity;

    /// <summary>Gets the accumulated yaw acceleration.</summary>
    public Fixed64 AngularAcceleration => _angularAccelerationStore;

    /// <summary>Gets the absolute yaw speed.</summary>
    public Fixed64 AngularSpeed => _angularSpeed;

    /// <summary>Gets the authoritative planar X/Z position.</summary>
    public Vector2d Position
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _position;
    }

    /// <summary>Gets the authoritative yaw rotation.</summary>
    public Fixed64 Rotation
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _rotation;
    }

    /// <summary>Gets the authoritative planar linear velocity.</summary>
    public Vector2d LinearVelocity => _linearVelocity;

    /// <summary>Gets the magnitude of <see cref="LinearVelocity"/>.</summary>
    public Fixed64 LinearSpeed => _linearSpeed;

    private Vector2d _gravity = Vector2d.Zero;

    /// <summary>Gets or sets the planar gravity acceleration applied to this body.</summary>
    public Vector2d Gravity
    {
        get => _gravity;
        set
        {
            if (_gravity == value)
                return;
            Vector2d previousUp = ResolveGroundUpDirection();
            _gravity = value;
            if (previousUp != ResolveGroundUpDirection())
                InvalidateAutomaticGroundSupport();
        }
    }

    private Fixed64 _gravityScale = Fixed64.One;

    /// <summary>
    /// Multiplies this body's planar gravity vector. Zero disables body-authored gravity acceleration.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D gravity scale cannot be negative.</exception>
    public Fixed64 GravityScale
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _gravityScale;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "2D gravity scale cannot be negative.");
            _gravityScale = value;
        }
    }

    /// <summary>
    /// Enables deterministic sleep evaluation for this body. Disabling sleep wakes a sleeping body immediately.
    /// </summary>
    public bool SleepEnabled
    {
        get => _sleepEnabled;
        set
        {
            if (_sleepEnabled == value)
                return;

            _sleepEnabled = value;
            if (!value)
                Wake();
        }
    }

    /// <summary>
    /// Number of consecutive fixed frames below sleep thresholds required before the body sleeps.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public int SleepFrameThreshold
    {
        get => _sleepFrameThreshold;
        set
        {
            ChronicleGuard.ThrowIfNegative(value, nameof(value));
            _sleepFrameThreshold = value;
        }
    }

    /// <summary>
    /// Linear speed at or below which the body can count toward sleeping.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D sleep linear speed threshold cannot be negative.</exception>
    public Fixed64 SleepLinearSpeedThreshold
    {
        get => _sleepLinearSpeedThreshold;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "2D sleep linear speed threshold cannot be negative.");
            _sleepLinearSpeedThreshold = value;
        }
    }

    /// <summary>
    /// Angular speed at or below which the body can count toward sleeping.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D angular sleep threshold cannot be negative.</exception>
    public Fixed64 SleepAngularSpeedThreshold
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _sleepAngularSpeedThreshold;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "2D angular sleep threshold cannot be negative.");
            _sleepAngularSpeedThreshold = value;
        }
    }

    /// <summary>Gets whether the body is sleeping.</summary>
    public bool IsSleeping => _isSleeping;

    internal bool IsAwakeForCollision => HasSolverMobility && !IsSleeping;

    /// <summary>Initializes and registers the body at an authoritative planar pose.</summary>
    /// <param name="position">Authoritative position in world coordinates.</param>
    /// <param name="rotation">Rotation in radians within the physics plane.</param>
    /// <param name="motionType">Mobility role used for integration, response and partition membership.</param>
    /// <exception cref="System.ArgumentException">Body collider must be unregistered and free of another host binding before initialization.</exception>
    /// <exception cref="System.InvalidOperationException">2D body is already initialized.</exception>
    /// <exception cref="System.OverflowException">The 2D collider registration order is exhausted.</exception>
    public void Initialize(
        Vector2d position,
        Fixed64 rotation = default,
        PhysicsMobilityType motionType = PhysicsMobilityType.Dynamic)
    {
        Context.ThrowIfDispatchingColliderAttachments();
        motionType.ThrowIfInvalid(nameof(motionType));
        ChronicleGuard.ThrowIfTrue(Active, nameof(SolidBody2D), "2D body is already initialized.");
        ChronicleGuard.ThrowIfArgument(
            Collider.Id >= 0
                || (Collider.HasHostBinding && !ReferenceEquals(Collider.Body, this)),
            nameof(Collider),
            "Body collider must be unregistered and free of another host binding before initialization.");
        Fixed64 canonicalRotation = CanonicalizeRotation(rotation);
        Collider.PreflightBodyInitialization(this, position, canonicalRotation);

        _position = position;
        _rotation = canonicalRotation;
        _linearVelocity = Vector2d.Zero;
        _linearAccelerationStore = Vector2d.Zero;
        _deltaAcceleration = Vector2d.Zero;
        _linearSpeed = Fixed64.Zero;
        _angularVelocity = Fixed64.Zero;
        _angularAccelerationStore = Fixed64.Zero;
        _deltaAngularAcceleration = Fixed64.Zero;
        _angularSpeed = Fixed64.Zero;
        _isSleeping = false;
        _motionType = motionType;
        _sleepFrameCount = 0;
        _collisionPositionPublicationPending = false;
        InvalidateContinuousCollisionFrame();
        ResetGroundingForInitialize(position);
        Active = true;
        Collider.Initialize(this);
        RefreshMassPropertiesFromColliderShape();
        Context.Physics2D.AssimilateBody(this, motionType);
        CheckGroundForSimulation();
    }

    /// <summary>
    /// Gets a world-space point from the authoritative 2D body pose and committed collider scale.
    /// </summary>
    /// <param name="point">Point in body-local coordinates, before committed scale and pose.</param>
    /// <returns>Absolute position in world coordinates.</returns>
    /// <exception cref="System.InvalidOperationException">Cannot get the world point because the 2D collider has no committed scale or the final coordinate is not representable.</exception>
    public Vector2d GetWorldPoint(Vector2d point)
    {
        bool transformed = TryGetWorldPoint(point, out Vector2d result);
        ChronicleGuard.ThrowIfTrue(
            !transformed,
            nameof(Collider),
            "Cannot get the world point because the 2D collider has no committed scale or the final coordinate is not representable.");
        return result;
    }

    /// <summary>
    /// Attempts to get a world-space point from the authoritative 2D body pose and committed collider scale.
    /// </summary>
    /// <param name="point">Point in body-local coordinates, before committed scale and pose.</param>
    /// <param name="result">Transformed point in the destination coordinate system, usable on success.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    public bool TryGetWorldPoint(Vector2d point, out Vector2d result)
    {
        if (!Collider.TryGetCommittedOwnerScale(out Vector2d scale))
        {
            result = Vector2d.Zero;
            return false;
        }

        return Vector2d.TryTransformScaledPoint(
            Position,
            point,
            scale,
            Rotation,
            out result);
    }

    /// <summary>
    /// Gets a body-local point from the authoritative 2D body pose and committed collider scale.
    /// </summary>
    /// <param name="point">Point in world coordinates.</param>
    /// <returns>Position expressed in the destination local frame.</returns>
    /// <exception cref="System.InvalidOperationException">Cannot get the local point because the 2D collider has no committed scale, its scale is singular, or the final coordinate is not representable.</exception>
    public Vector2d GetLocalPoint(Vector2d point)
    {
        bool transformed = TryGetLocalPoint(point, out Vector2d result);
        ChronicleGuard.ThrowIfTrue(
            !transformed,
            nameof(Collider),
            "Cannot get the local point because the 2D collider has no committed scale, its scale is singular, or the final coordinate is not representable.");
        return result;
    }

    /// <summary>
    /// Attempts to get a body-local point from the authoritative 2D body pose and committed collider scale.
    /// </summary>
    /// <param name="point">Point in world coordinates.</param>
    /// <param name="result">Transformed point in the destination coordinate system, usable on success.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    public bool TryGetLocalPoint(Vector2d point, out Vector2d result)
    {
        if (!Collider.TryGetCommittedOwnerScale(out Vector2d scale))
        {
            result = Vector2d.Zero;
            return false;
        }

        return Vector2d.TryInverseTransformScaledPoint(
            Position,
            point,
            scale,
            Rotation,
            out result);
    }

    /// <summary>
    /// Resets authoritative 2D pose and clears accumulated linear/angular motion for deterministic fixture reuse.
    /// </summary>
    /// <param name="position">The new X/Z-plane position.</param>
    /// <param name="rotation">The new yaw rotation in radians.</param>
    /// <exception cref="System.InvalidOperationException">The requested 2D body pose produces collider geometry outside the representable coordinate domain.</exception>
    public void ResetPosition(Vector2d position = default, Fixed64 rotation = default)
    {
        PreflightPoseChange();
        Fixed64 canonicalRotation = CanonicalizeRotation(rotation);
        var moment = PrepareExplicitBodyPose(position, canonicalRotation, nameof(position),
            "The requested 2D body pose produces collider geometry outside the representable coordinate domain.");
        _linearVelocity = Vector2d.Zero;
        _linearAccelerationStore = Vector2d.Zero;
        _deltaAcceleration = Vector2d.Zero;
        _linearSpeed = Fixed64.Zero;
        _angularVelocity = Fixed64.Zero;
        _angularAccelerationStore = Fixed64.Zero;
        _deltaAngularAcceleration = Fixed64.Zero;
        _angularSpeed = Fixed64.Zero;
        bool wasSleeping = _isSleeping;
        _isSleeping = false;
        _sleepFrameCount = 0;
        _position = position;
        _rotation = canonicalRotation;
        // Record the pose edit while the old frame token is still available.
        Context.RecordMotionChange(this);
        if (!Context.RetainMotionOnReset(this))
            InvalidateContinuousCollisionFrame();
        ResetGroundingForInitialize(position);

        if (!Active)
            return;

        Collider.PublishPreparedExplicitBodyPose(moment);
        RefreshStaticColliderAfterExplicitPoseChange();
        if (wasSleeping)
            RefreshPartitionAwakeState();
    }

    /// <summary>Puts an eligible body to sleep and clears its motion.</summary>
    public void Sleep()
    {
        if (!CanSleep)
            return;

        _isSleeping = true;
        _sleepFrameCount = SleepFrameThreshold;
        _linearVelocity = Vector2d.Zero;
        _linearAccelerationStore = Vector2d.Zero;
        _deltaAcceleration = Vector2d.Zero;
        _linearSpeed = Fixed64.Zero;
        _angularVelocity = Fixed64.Zero;
        _angularAccelerationStore = Fixed64.Zero;
        _deltaAngularAcceleration = Fixed64.Zero;
        _angularSpeed = Fixed64.Zero;
        RefreshPartitionAwakeState();
        Context.RecordMotionChange(this);
    }

    /// <summary>Wakes the body and resumes collision participation.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Wake()
    {
        bool wasSleeping = _isSleeping;
        _sleepFrameCount = 0;
        _isSleeping = false;
        if (Active && wasSleeping)
            RefreshPartitionAwakeState();
    }

    internal void WakeFromCollision()
    {
        if (!_isSleeping)
            return;

        _sleepFrameCount = 0;
        _isSleeping = false;
        RefreshPartitionAwakeState();
    }

    internal void LateSimulate()
    {
        // Keep this path available to later sources. Only the next
        // standalone turn of this body needs a fresh preparation.
        if (_standaloneTurnCompleted && !HasPendingContinuousMotion)
            _continuousCollisionFrameToken = -1;

        LateSimulate(updateSleepState: true, updateColliderState: true);
        _standaloneTurnCompleted = true;
    }

    internal void LateSimulate(bool updateSleepState, bool updateColliderState)
    {
        if (!Active)
            return;

        CaptureGroundedStepState();
        try
        {
            // A direct call may finish an earlier turn under the same token.
            if (!_standaloneTurnCompleted || !HasPendingContinuousMotion)
            {
                LastContinuousCollisionToiIterationCount = 0;
                LastContinuousCollisionToiIterationLimitReached = false;
            }

            if (TryConsumeContinuousCollisionHandoff(updateSleepState, updateColliderState))
                return;

            if (!EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken, refreshGroundSupport: true))
                return;

            if (IsKinematic)
                UpdateKinematicPositionAndRotation(updateColliderState);

            if (!HasSolverMobility)
            {
                _linearAccelerationStore = Vector2d.Zero;
                _deltaAcceleration = Vector2d.Zero;
                _angularAccelerationStore = Fixed64.Zero;
                _deltaAngularAcceleration = Fixed64.Zero;
                return;
            }

            // An earlier source already committed the endpoint. Recoil starts next step.
            if (_isSleeping || _terminalImpactTime.HasValue)
                return;

            Fixed64 startRotation = _rotation;
            Fixed64 angularDelta = _angularVelocity * Context.DeltaTime;
            Fixed64 proposedRotation = startRotation + angularDelta;
            Vector2d startPosition = _position;
            Vector2d proposedPosition = ResolveProposedMotion(startPosition, angularDelta);
            if (ShouldUseRotationalContinuousCollisionArbiter(
                    startPosition,
                    proposedPosition,
                    startRotation,
                    proposedRotation,
                    forceContinuous: false))
            {
                TryResolveRotationalContinuousCollision(
                    startPosition,
                    ref proposedPosition,
                    startRotation,
                    ref proposedRotation);
            }
            else
            {
                TryResolveContinuousCollision(startPosition, ref proposedPosition, ref proposedRotation);
            }
            _position = proposedPosition;
            _rotation = CanonicalizeRotation(proposedRotation);
            if (updateColliderState)
                Collider.Rebuild();

            if (updateSleepState)
                UpdateSleepState();
        }
        finally
        {
            // Service-owned motion defers the same step's grounding refresh
            // until after response; retain its original transition snapshot.
            if (updateSleepState)
                CompleteGroundedStepState();
        }
    }

    internal void OnVisualize()
    {
        if (IsKinematic)
            return;

        SetHostWorldPose(Agent.Transform, _position, _rotation);
    }

    private Vector2d ResolveProposedMotion(Vector2d start, Fixed64 angularDelta)
    {
        var travel = ProjectLinearMotion(_linearVelocity) * Context.DeltaTime;
        if (_canReusePreparedEndpoint && _lastOrbitSample.Pivot == MotionPivot)
        {
            var segment = _continuousCollisionTrajectory[0];
            if (segment.StartPosition == start && segment.StartRotation == _rotation
                && segment.Displacement == travel && segment.AngularDelta == angularDelta)
                return segment.EndPosition;
        }

        return ResolveMotionPosition(start, travel, _rotation, _rotation + angularDelta);
    }

    private void UpdateKinematicPositionAndRotation(bool updateColliderState)
    {
        Vector2d startPosition = _position;
        Fixed64 startRotation = _rotation;
        FixedTransform transform = Agent.Transform;
        Vector2d kinematicPosition = ContinuousCollisionFrameEnd;
        Fixed64 kinematicRotation = ContinuousCollisionFrameTargetRotation;
        if (startPosition == kinematicPosition && startRotation == kinematicRotation)
        {
            SetHostWorldPose(transform, kinematicPosition, kinematicRotation);
            return;
        }

        Vector2d requestedHostPosition = transform.WorldPositionXZ;
        Fixed64 requestedHostRotation = ReadHostRotation(transform);
        Wake();
        Vector2d resolvedPosition = kinematicPosition;
        Fixed64 resolvedRotation = kinematicRotation;
        if (ShouldUseRotationalContinuousCollisionArbiter(
                startPosition,
                resolvedPosition,
                startRotation,
                resolvedRotation,
                forceContinuous: false))
        {
            TryResolveKinematicRotationalContinuousCollision(
                startPosition,
                ref resolvedPosition,
                startRotation,
                ref resolvedRotation);
        }
        else
        {
            TryResolveKinematicContinuousCollision(startPosition, ref resolvedPosition);
        }

        resolvedRotation = CanonicalizeRotation(resolvedRotation);
        if (resolvedPosition != requestedHostPosition
            || resolvedRotation != requestedHostRotation)
            SetHostWorldPose(transform, resolvedPosition, resolvedRotation);

        _position = resolvedPosition;
        _rotation = resolvedRotation;
        if (updateColliderState)
            Collider.Rebuild();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Fixed64 CanonicalizeRotation(Fixed64 rotation) =>
        PlanarRotation.Canonicalize(rotation);

    private Fixed64 ReadHostRotation(FixedTransform transform)
    {
        FixedQuaternion localYaw = GetHostYaw(_rotation);
        // Match the parent-relative orientation written by FixedTransform.TrySetWorldPose.
        if (transform.Parent is FixedTransform parent)
            localYaw = (parent.WorldRotation.Inverse() * localYaw).Normalized;

        // The host pose can already represent the accepted scalar even when atan2 would round it differently.
        FixedQuaternion localRotation = transform.LocalRotation;
        if (localRotation == localYaw || localRotation == -localYaw)
            return _rotation;

        return CanonicalizeRotation(transform.WorldRotationXZRadians);
    }

    private FixedQuaternion GetHostYaw(Fixed64 rotation)
    {
        if (_hostYawRotation != rotation)
        {
            _hostYaw = FixedQuaternion.FromAxisAngle(Vector3d.Up, -rotation).Normalized;
            _hostYawRotation = rotation;
        }
        return _hostYaw;
    }

    private void SetHostWorldPose(
        FixedTransform transform,
        Vector2d position,
        Fixed64 rotation)
    {
        Vector3d currentWorldPosition = transform.WorldPosition;
        Vector3d worldPosition = new(position.X, currentWorldPosition.Y, position.Y);
        ChronicleGuard.ThrowIfTrue(
            !transform.TrySetWorldPose(worldPosition, GetHostYaw(rotation)),
            nameof(FixedTransform),
            "Host transform cannot represent the requested world-space 2D pose.");
    }

    internal void StageKinematicPose(Constraints.RagdollPoseBatch poses, int index)
    {
        var transform = Agent.Transform;
        poses.Add(index, transform, new Vector3d(_position.X, transform.WorldPosition.Y, _position.Y), GetHostYaw(_rotation), !IsKinematic);
    }

    private void PublishAuthoritativePose() =>
        SetHostWorldPose(Agent.Transform, _position, _rotation);

    /// <summary>
    /// Removes this body and its collider from the pure 2D runtime service.
    /// </summary>
    public void Deactivate()
    {
        Context.ThrowIfDispatchingColliderAttachments();
        if (Collider.IsDeactivationInProgress || !ReferenceEquals(Collider.Body, this))
            return;

        DiscardContinuousCollisionHandoff();
        InvalidateContinuousCollisionFrame();
        var registration = new ColliderLifetimeToken2D(Collider);
        SwiftList<Exception>? notificationExceptions = Context.Physics2D.DessimilateBody(this);
        Active = false;
        DynamicId = -1;
        if (!registration.IsCurrentLifetime)
        {
            CollisionNotificationExceptions.ThrowFirst(notificationExceptions);
            return;
        }
        Collider.IsActive = false;
        Collider.ClearPhysicsState();
        Collider.ClearBindingState();
        Context.Physics2D.Attachments.RetireForCollider(Collider, notificationExceptions);
    }
}
