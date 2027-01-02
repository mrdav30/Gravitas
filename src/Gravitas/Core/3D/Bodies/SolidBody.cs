//=======================================================================
// SolidBody.cs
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
using GridForge.Grids;
using SwiftCollections;

namespace Gravitas;

/// <summary>Represents deterministic 3D rigid-body state owned by one world context.</summary>
/// <content>Owns motion, mass properties, grounding, CCD and recorded body state.</content>
public partial class SolidBody : IRecordable
{
    /// <summary>Stores the host-controlled body diagnostic flag.</summary>
    public bool Debug = false;

    /// <summary>Gets whether the body is initialized and registered.</summary>
    public bool Active { get; private set; }

    private int _dynamicId = -1;

    /// <summary>
    /// Gets the ephemeral simulated-body slot, or <c>-1</c> for a static or
    /// unregistered body.
    /// </summary>
    public int DynamicId => _dynamicId;

    // Scratch for the append-only island gather. Recheck against the current
    // node list before use, including after sorting or body reuse.
    internal int IslandNodeHint;

    private BodyFreezeAxes3D _freezeAxes;

    /// <summary>
    /// Gets or sets the 3D translational and rotational degrees of freedom
    /// frozen for solver response, integration, and CCD.
    /// </summary>
    /// <exception cref="System.ArgumentException">Unsupported 3D freeze axis bits.</exception>
    public BodyFreezeAxes3D FreezeAxes
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _freezeAxes;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                (value & ~BodyFreezeAxes3D.All) != BodyFreezeAxes3D.None,
                nameof(value),
                "Unsupported 3D freeze axis bits.");

            if (_freezeAxes == value)
                return;

            _freezeAxes = value;
            ApplyFreezeConstraintsToMotion();
            if (Active)
                RefreshInertiaTensor(Mass);
            RefreshPartitionMobility();
            RefreshPartitionAwakeState();
            Context.RecordMotionChange(this);
        }
    }

    /// <summary>
    /// Gets whether all translation axes are frozen.
    /// </summary>
    public bool IsPositionFullyFrozen
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => (_freezeAxes & BodyFreezeAxes3D.Position) == BodyFreezeAxes3D.Position;
    }

    private PhysicsMobilityType _motionType;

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
    /// <exception cref="ArgumentOutOfRangeException">
    /// <paramref name="motionType"/> is undefined.
    /// </exception>
    /// <exception cref="InvalidOperationException">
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

        ClearMotionForSleep();
        _isSleeping = false;
        _sleepFrameCount = 0;
        InvalidateContinuousCollisionTrajectory();
        ApplyFreezeConstraintsToMotion();
        RefreshInertiaTensor(Mass);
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
        InvalidateContinuousCollisionTrajectory();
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
            nameof(SolidBody),
            "Body runtime state cannot change before initialization or after deactivation.");
        ChronicleGuard.ThrowIfTrue(
            !Context.Physics.TryGetColliderById(Collider.Id, out LSCollider? registeredCollider)
                || !ReferenceEquals(registeredCollider, Collider)
                || !ReferenceEquals(Collider.Body, this),
            nameof(SolidBody),
            "Body runtime state cannot change after its registration has been reset or replaced.");
    }

    private void ReconcileMotionTypeRegistration(PhysicsMobilityType motionType)
    {
        PhysicsMobilityType previousMotionType = _motionType;
        InvalidateMassDependentSolverState();

        _motionType = motionType;
        Context.Physics.RefreshBodyMotionTypeRegistration(this, previousMotionType);
        Context.Physics.RefreshColliderServiceRefreshRegistration(Collider);
    }

    internal void SetDynamicId(int dynamicId) => _dynamicId = dynamicId;

    private ContinuousCollisionMode _continuousCollisionMode = ContinuousCollisionMode.Inherit;
    private long _continuousCollisionFrameToken = -1;
    private readonly SwiftList<ContinuousCollisionMotionSegment3D> _continuousCollisionTrajectory =
        new(PhysicsSettings.DefaultContinuousCollisionMaxToiIterations + 1);
    private Vector3d _continuousCollisionAngularVelocityStepStart;
    private bool _continuousCollisionHandoffPending;
    private long _continuousCollisionHandoffToken = -1;
    private Fixed64 _continuousCollisionHandoffRemainingTime;

    /// <summary>
    /// Selects the deterministic tunneling guard used when this body commits frame movement.
    /// Inherited values resolve through the cached top-parent body before falling back to context settings.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is not a declared continuous-collision mode.</exception>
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
    /// Gets the number of continuous-collision impacts consumed by the most recent late simulation step.
    /// </summary>
    public int LastContinuousCollisionToiIterationCount { get; private set; }

    /// <summary>
    /// Gets whether a CCD work/state limit or unresolved refinement required a conservative clamp in the most recent late simulation step.
    /// </summary>
    public bool LastContinuousCollisionToiIterationLimitReached { get; private set; }

    private FixedTransform _positionTransform = null!;
    /// <summary>Gets the host transform that receives authoritative or visual position updates.</summary>
    public FixedTransform PositionTransform => _positionTransform;

    private FixedTransform _rotationTransform = null!;
    /// <summary>Gets the host transform that receives authoritative or visual rotation updates.</summary>
    public FixedTransform RotationTransform => _rotationTransform;

    #region Position Properties

    private bool _positionMutated;
    private bool _positionChangedBuffer;
    /// <summary>Gets whether an authoritative position change awaits presentation.</summary>
    public bool PositionChangePending => _positionMutated || _positionChangedBuffer;

    private Vector2d _position2dUnmarked;
    private void SetPosition2d(Vector2d value)
    {
        if (_position2dUnmarked == value)
            return;

        _position2dUnmarked = value;
        _positionMutated = true;
    }

    /// <summary>Gets the authoritative world-space position.</summary>
    public Vector3d Position3d
    {
        get => _position2dUnmarked.ToVector3d(_heightPosUnmarked);
        private set
        {
            if (Position3d == value)
                return;
            _position2dUnmarked.Set(value.X, value.Z);
            _heightPosUnmarked = value.Y;
            _positionMutated = true;
        }
    }

    private Fixed64 _heightPosUnmarked = Fixed64.Zero;  // Actor's transform position Y
    /// <summary>Gets the authoritative world-space Y coordinate.</summary>
    public Fixed64 HeightPos
    {
        get => _heightPosUnmarked;
        private set
        {
            if (_heightPosUnmarked == value)
                return;
            _heightPosUnmarked = value;
            _positionMutated = true;
        }
    }

    private Vector3d _lastPosition;

    private const int DefaultBodyHitBufferCapacity = 16;
    private readonly SwiftList<Physics3DHit> _continuousCollisionHits;
    // Replay retains the last gather and sample sizes after the next body reuses the buffers.
    private int _continuousCollisionHitCount;
    private int _continuousMixedCollisionHitCount;
    private int _continuousCollisionContactCount;
    private readonly SwiftList<int> _rotationalContinuousCollisionCandidateIds = new(DefaultBodyHitBufferCapacity);
    private readonly ContactManifold _rotationalContinuousCollisionManifold;

    // Shape-exact CCD must remain separated even when a degenerate support
    // feature is recognized at the far edge of the convex sweep contact band.
    private static readonly Fixed64 ShapeExactContinuousContactSlop =
        ConvexSweepQueryWorker.ContactTolerance * (Fixed64)4;


    /// <summary>Enables publishing interpolated positions to <see cref="PositionTransform"/>.</summary>
    public bool CanSetVisualPosition;

    private Vector3d _visualPosition;
    /// <summary>Gets the current position interpolation endpoint.</summary>
    public Vector3d VisualPosition => _visualPosition;

    private Vector3d _lastVisualPosition;
    /// <summary>Gets the previous position interpolation endpoint.</summary>
    public Vector3d LastVisualPosition => _lastVisualPosition;

    #endregion

    #region Rotation Properties

    private bool _rotationMutated;
    private bool _rotationChangedBuffer;
    /// <summary>Gets whether an authoritative rotation change awaits presentation.</summary>
    public bool RotationChangePending => _rotationMutated || _rotationChangedBuffer;

    private FixedQuaternion _rotation = FixedQuaternion.Identity;

    /// <summary>Gets the authoritative world-space rotation.</summary>
    public FixedQuaternion Rotation
    {
        get => _rotation;
        private set
        {
            if (_rotation == value)
                return;
            _rotation = value;
            _inertiaOrientationDirty = true;
            _rotationMutated = true;
        }
    }

    /// <summary>Gets the body's world-space forward direction.</summary>
    public Vector3d Forward => _rotation.Rotate(Vector3d.Forward);
    /// <summary>Gets the body's world-space up direction.</summary>
    public Vector3d Up => _rotation.Rotate(Vector3d.Up);
    /// <summary>Gets the body's world-space right direction.</summary>
    public Vector3d Right => _rotation.Rotate(Vector3d.Right);

    /// <summary>Enables publishing interpolated rotations to <see cref="RotationTransform"/>.</summary>
    public bool CanSetVisualRotation;

    private FixedQuaternion _visualRotation = FixedQuaternion.Identity;
    /// <summary>Gets the current rotation interpolation endpoint.</summary>
    public FixedQuaternion VisualRotation => _visualRotation;

    private FixedQuaternion _lastVisualRotation = FixedQuaternion.Identity;
    /// <summary>Gets the previous rotation interpolation endpoint.</summary>
    public FixedQuaternion LastVisualRotation => _lastVisualRotation;

    /// <summary>
    /// Gets whether all rotation axes are frozen.
    /// </summary>
    public bool IsRotationFullyFrozen
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => (_freezeAxes & BodyFreezeAxes3D.Rotation) == BodyFreezeAxes3D.Rotation;
    }

    /// <summary>Controls visual rotation interpolation when the host agent is not interacting.</summary>
    public Fixed64 DefaultRotationSpeed = (Fixed64)30; // 1 for NPC...

    /// <summary>Controls visual rotation interpolation while the host agent is interacting.</summary>
    public Fixed64 InteractionRotationSpeed = (Fixed64)3; // 0.15 for NPC...

    private Fixed64 _rotationSpeed;
    private Fixed64 _rotationInterpoleSpeed;

    #endregion

    private int _settingVisualsCounter;
    private bool SettingVisuals => _settingVisualsCounter > 0;

    /// <summary>
    /// The desiredSpeed an object has in a specific direction
    /// AKA units per second the unit is moving
    /// </summary>
    private Vector3d _linearVelocity;
    /// <summary>Gets the authoritative world-space linear velocity.</summary>
    public Vector3d LinearVelocity => _linearVelocity;

    // Only rest needs a historical direction. Moving bodies derive it from
    // the published velocity, including any rounding from the speed cap.
    private Vector3d _restingLinearDirection;
    private Vector3d LinearDirection => _linearSpeed > Fixed64.Zero
        ? _linearVelocity.Normalized : _restingLinearDirection;

    /// <summary>
    /// Represents the angular velocity of the body.
    /// </summary>
    private Vector3d _angularVelocity;
    /// <summary>Gets the authoritative world-space angular velocity.</summary>
    public Vector3d AngularVelocity => _angularVelocity;

    private Vector3d _angularDirection;

    /// <summary>
    /// Represents the torque applied to the body.
    /// </summary>
    private Vector3d _deltaTorque;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Fixed64 GetConstrainedInverseMass(Vector3d axis)
    {
        if (!CanTranslate || axis == Vector3d.Zero)
            return Fixed64.Zero;

        Fixed64 axisMagnitudeSquared = axis.MagnitudeSquared;
        if (axisMagnitudeSquared <= Fixed64.Epsilon)
            return Fixed64.Zero;

        Vector3d allowedAxis = ProjectLinearMotion(axis);
        Fixed64 allowedScale = Vector3d.Dot(allowedAxis, axis) / axisMagnitudeSquared;
        return allowedScale > Fixed64.Zero ? InverseMass * allowedScale : Fixed64.Zero;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector3d ApplyConstrainedInverseInertia(Vector3d torqueAxis)
    {
        if (!CanRotate || torqueAxis == Vector3d.Zero)
            return Vector3d.Zero;

        return ProjectAngularMotion(_inverseInertiaTensor * torqueAxis);
    }

    internal Fixed3x3 GetConstrainedInverseInertiaTensor() =>
        new(
            ApplyConstrainedInverseInertia(Vector3d.Right),
            ApplyConstrainedInverseInertia(Vector3d.Up),
            ApplyConstrainedInverseInertia(Vector3d.Forward));

    private Fixed64 _gravityScale = Fixed64.One;

    /// <summary>
    /// Multiplies context environment gravity for this body. Zero disables gravity-derived acceleration and grounded weight.
    /// </summary>
    /// <exception cref="System.ArgumentException">Gravity scale cannot be negative.</exception>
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
                "Gravity scale cannot be negative.");
            _gravityScale = value;
            RefreshGroundNormalForce();
        }
    }

    /// <summary>Gets whether both linear and angular velocity are exactly zero.</summary>
    public bool IsAtRest => _linearVelocity.IsZero && _angularVelocity.IsZero;

    private bool _isSleeping;
    private int _sleepFrameCount;
    private bool _sleepEnabled = true;
    private int _sleepFrameThreshold = 16;
    private Fixed64 _sleepLinearSpeedThreshold = (Fixed64)0.001f;
    private Fixed64 _sleepAngularSpeedThreshold = (Fixed64)0.001f;

    /// <summary>
    /// Gets whether this dynamic body is currently excluded from solver work until a deterministic wake event occurs.
    /// </summary>
    public bool IsSleeping => _isSleeping;

    /// <summary>
    /// Enables deterministic sleep evaluation for this body.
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
    /// <exception cref="System.ArgumentException">Sleep linear speed threshold cannot be negative.</exception>
    public Fixed64 SleepLinearSpeedThreshold
    {
        get => _sleepLinearSpeedThreshold;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "Sleep linear speed threshold cannot be negative.");
            _sleepLinearSpeedThreshold = value;
        }
    }

    /// <summary>
    /// Angular speed at or below which the body can count toward sleeping.
    /// </summary>
    /// <exception cref="System.ArgumentException">Sleep angular speed threshold cannot be negative.</exception>
    public Fixed64 SleepAngularSpeedThreshold
    {
        get => _sleepAngularSpeedThreshold;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "Sleep angular speed threshold cannot be negative.");
            _sleepAngularSpeedThreshold = value;
        }
    }

    internal bool IsAwakeForCollision => HasSolverMobility && !IsSleeping;

    // LinearVelocity magnitude
    private Fixed64 _linearSpeed;
    /// <summary>Gets the magnitude of <see cref="LinearVelocity"/>.</summary>
    public Fixed64 LinearSpeed => _linearSpeed;

    /// <summary>
    /// Represents the total accumulated force on the object. This can be the sum of all external forces acting on the object, such as gravity, push/pull forces, etc.
    /// Changing this value directly affects the object's acceleration and, subsequently, its velocity and position.
    /// </summary>
    private Vector3d _linearAccelerationStore;
    private Vector3d _deltaAcceleration;

    private Vector3d _linearAcceleration;
    /// <summary>Gets the linear acceleration measured during the latest integration step.</summary>
    public Vector3d LinearAcceleration => _linearAcceleration;

    private Fixed64 _angularSpeed;
    /// <summary>Gets the magnitude of <see cref="AngularVelocity"/>.</summary>
    public Fixed64 AngularSpeed => _angularSpeed;

    private Vector3d _angularAccelerationStore;

    private Vector3d _angularAcceleration;
    /// <summary>Gets the angular acceleration measured during the latest integration step.</summary>
    public Vector3d AngularAcceleration => _angularAcceleration;

    /// <summary>
    /// Represents the normal force on the object.
    /// It's usually perpendicular to the contact surface and prevents the object from "falling" into the surface.
    /// Can be updated to simulate changes in terrain or surface inclination.
    /// </summary>
    private Vector3d _normalForce;

    // Weight is a measure of how the force of gravity acts upon the mass.
    // Weight (in Newtons) is mass (in Kilograms) multiplied by the acceleration of gravity (g).
    // ex: 68 kg * 9.8 m/s^2 = 667 Newtons / PhysicsEnvironment.PoundToNewton = 150 Pounds
    private Fixed64 Weight => Mass * Context.Environment.Gravity * _gravityScale;

    /// <summary>Gets the host agent that owns this body.</summary>
    public IMatterAgent Agent { get; private set; } = null!;

    /// <summary>Gets the world context supplied by the host agent.</summary>
    public GravitasWorldContext Context { get; private set; } = null!;

    /// <summary>Gets the GridForge world owned by <see cref="Context"/>.</summary>
    public GridWorld World => Context.World;

    /// <summary>Gets the runtime collider attached to this body.</summary>
    public LSCollider Collider { get; private set; } = null!;

    /// <summary>
    /// Called after authoritative position or rotation changes have been
    /// committed during simulation.
    /// </summary>
    public Action? OnMoved;

    /// <summary>Creates a 3D body bound to a host agent and collider.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    /// <param name="collider">Collider bound to the new body.</param>
    /// <exception cref="System.ArgumentException">Agent and collider must be bound to the same context.</exception>
    public SolidBody(IMatterAgent agent, LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));

        GravitasWorldContext context = agent.Context;
        ChronicleGuard.ThrowIfNull(context, nameof(agent.Context));
        ChronicleGuard.ThrowIfArgument(
            collider.TryGetBoundContext(out GravitasWorldContext? colliderContext)
                && !ReferenceEquals(colliderContext, context),
            nameof(collider),
            "Agent and collider must be bound to the same context.");

        Agent = agent;
        Collider = collider;
        Context = context;
        Collider.BindContext(context);

        // Reserve once per world with its first spatial body, before any simulation work.
        _continuousCollisionHits = context.Physics.ContinuousHits;
        _continuousCollisionHits.EnsureCapacity(DefaultBodyHitBufferCapacity);
        context.Physics.GroundProbeHits.EnsureCapacity(DefaultBodyHitBufferCapacity);
        context.Physics.MixedContinuousHits.EnsureCapacity(DefaultBodyHitBufferCapacity);
        _rotationalContinuousCollisionManifold = Context.CollisionScratch.SpatialCcdSample;
        _rotationalMixedKnownManifold = Context.CollisionScratch.MixedCcdCandidate;
        _rotationalMixedEarliestManifold = Context.CollisionScratch.MixedCcdImpact;

        _positionTransform = agent.Transform;
        _rotationTransform = agent.Transform;

        _rotationSpeed = DefaultRotationSpeed;
        _rotationInterpoleSpeed = Fixed64.Zero;
    }

    /// <summary>Initializes and registers the body at an authoritative world pose.</summary>
    /// <exception cref="ArgumentException"><paramref name="startRotation"/> is zero.</exception>
    /// <param name="startPosition">Authoritative position in world coordinates.</param>
    /// <param name="startRotation">Orientation relative to the world axes.</param>
    /// <param name="motionType">Mobility role used for integration, response and partition membership.</param>
    /// <exception cref="System.OverflowException">The 3D collider registration order is exhausted.</exception>
    public void Initialize(
        Vector3d startPosition,
        FixedQuaternion startRotation,
        PhysicsMobilityType motionType = PhysicsMobilityType.Dynamic)
    {
        Context.ThrowIfDispatchingColliderAttachments();
        motionType.ThrowIfInvalid(nameof(motionType));
        ChronicleGuard.ThrowIfArgument(
            Collider.Id >= 0
                || (Collider.HasHostBinding && !ReferenceEquals(Collider.Body, this)),
            nameof(Collider),
            "Body collider must be unregistered and free of another host binding before initialization.");
        FixedQuaternion normalizedRotation = AdmitRotation(startRotation, nameof(startRotation));
        Collider.PreflightBodyInitialization(this, startPosition, normalizedRotation);

        _motionType = motionType;
        Active = true;
        _collisionPositionPublicationPending = false;

        InvalidateContinuousCollisionTrajectory();
        ClearMotionForSleep();
        _normalForce = Vector3d.Zero;
        _isSleeping = false;
        _sleepFrameCount = 0;

        _isGrounded = false;
        _wasGrounded = false;
        _groundedTransitionCapturedForStep = false;
        ClearGroundingSkip();
        _lastGroundCheckFrame = -1;
        ResetGroundCalculations();

        _positionChangedBuffer = true;
        _position2dUnmarked = startPosition.ToVector2d();
        _lastGroundedPosition = _lastPosition = startPosition;
        _heightPosUnmarked = startPosition.Y;

        _rotationChangedBuffer = true;
        _rotation = normalizedRotation;

        if (!IsKinematic)
        {
            _lastVisualPosition = _visualPosition = Position3d;
            _visualRotation = normalizedRotation;
            _lastVisualRotation = _visualRotation;
        }

        OnVisualize();

        _dynamicId = Context.Physics.AssimilateBody(this, motionType);
        Collider!.Initialize(this);
        RefreshMassPropertiesFromColliderShape();
        CheckGround(force: true, grounded: IsGrounded);
    }


    /// <summary>Completes deferred body integration and post-step bookkeeping.</summary>
    /// <exception cref="OverflowException">An integrated or corrected body position cannot be represented.</exception>
    public void LateSimulate()
    {
        Context.ThrowIfLifecycleChangeBlocked();
        Context.EnterSimulationPhase();
        try
        {
            // Keep this path available to later sources. Only the next
            // standalone turn of this body needs a fresh preparation.
            if (_standaloneTurnCompleted && !HasPendingContinuousMotion)
                _continuousCollisionFrameToken = -1;

            LateSimulate(updateSleepState: true, updateColliderState: true);
            _standaloneTurnCompleted = true;
        }
        finally
        {
            Context.ExitSimulationPhase();
        }
    }

    // Keep the motion pipeline out of the loop that advances every body.
    [MethodImpl(MethodImplOptions.NoInlining)]
    internal void LateSimulate(bool updateSleepState, bool updateColliderState)
    {
        if (!Active) return;

        CaptureGroundedStepState();
        try
        {
            // A direct call may finish an earlier turn under the same token.
            if (!_standaloneTurnCompleted || !HasPendingContinuousMotion)
            {
                LastContinuousCollisionToiIterationCount = 0;
                LastContinuousCollisionToiIterationLimitReached = false;
            }

            if (!EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken, refreshGroundSupport: true))
                return;
            _lastPosition = Position3d;
            if (TryConsumeContinuousCollisionHandoff(updateSleepState, updateColliderState))
                return;

            if (IsKinematic)
                UpdateKinematicPositionAndRotation();

            if (HasSolverMobility)
            {
                if (!IsSleeping)
                {
                    // A source processed first can commit this body's endpoint.
                    // Publish the pose, but leave its recoil for the next step.
                    if (_terminalImpactTime.HasValue)
                    {
                        if (!CheckGroundForSimulation(rewind: true))
                            return;
                        CheckChangedValues();
                    }
                    else
                    {
                        ProcessMovable();
                    }
                    if (updateSleepState)
                        UpdateSleepState();
                }

                if (updateColliderState)
                    Collider!.Simulate();
            }

            if (SettingVisuals)
                _settingVisualsCounter--;

            if (PositionChangePending || RotationChangePending)
                NotifyAuthoritativeMovement();
        }
        finally
        {
            CompleteGroundedStepState();
        }
    }

    private void UpdateKinematicPositionAndRotation()
    {
        EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
        Vector3d startPosition = Position3d;
        FixedQuaternion startRotation = Rotation;
        Vector3d requestedPosition = _positionTransform.WorldPosition;
        FixedQuaternion requestedRotation = _rotationTransform.WorldRotation;
        Vector3d kinematicPosition = ContinuousCollisionFrameEnd;
        FixedQuaternion kinematicRotation = ContinuousCollisionFrameTargetRotation;
        if (startPosition == kinematicPosition && startRotation == kinematicRotation)
        {
            SetPositionTransformWorldPosition(kinematicPosition);
            SetRotationTransformWorldRotation(kinematicRotation);
            return;
        }

        Wake();

        Vector3d resolvedPosition = ProjectLinearEndpoint(startPosition, kinematicPosition);
        if (ShouldUseContinuousCollision(out _))
            _ = ContinuousCollisionSweepRange.ValidateEndpoint(startPosition, resolvedPosition, out _);
        FixedQuaternion resolvedRotation = kinematicRotation;
        if (!TryResolveKinematicRotationalContinuousCollision(
                startPosition,
                ref resolvedPosition,
                startRotation,
                ref resolvedRotation))
        {
            TryResolveKinematicContinuousCollision(startPosition, ref resolvedPosition);
        }

        if (resolvedPosition != requestedPosition)
            SetPositionTransformWorldPosition(resolvedPosition);
        if (resolvedRotation != requestedRotation)
            SetRotationTransformWorldRotation(resolvedRotation);

        SetPosition2d(resolvedPosition.ToVector2d());
        HeightPos = resolvedPosition.Y;
        SetVisualPosition(resolvedPosition);

        Rotation = resolvedRotation;
        StoreVisualRotation(resolvedRotation);
    }


    /// <summary>
    /// Puts the body to sleep and keeps it partitioned for queries and deterministic wake propagation.
    /// </summary>
    public void Sleep()
    {
        if (!CanSleep)
            return;

        _sleepFrameCount = _sleepFrameThreshold;
        ClearMotionForSleep();
        if (_isSleeping)
            return;

        _isSleeping = true;
        RefreshPartitionAwakeState();
        Context.RecordMotionChange(this);
    }

    /// <summary>
    /// Wakes a sleeping body because a deterministic simulation or host stimulus changed its state.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void Wake()
    {
        _sleepFrameCount = 0;
        if (!_isSleeping)
            return;

        _isSleeping = false;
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

    private bool CanSleep => SleepEnabled && HasSolverMobility;


    private Fixed3x3? SetTransformWorldPose(Vector3d position, FixedQuaternion rotation)
    {
        Vector3d originalLocalPosition = _positionTransform.LocalPosition;
        FixedQuaternion originalLocalRotation = _positionTransform.LocalRotation;
        ChronicleGuard.ThrowIfTrue(
            !_positionTransform.TrySetWorldPose(position, rotation),
            nameof(FixedTransform),
            "Host transform cannot represent the requested world pose.");

        try
        {
            return PrepareExplicitBodyPose(position, rotation, nameof(position),
                "The requested body pose produces collider geometry outside the representable coordinate domain.");
        }
        catch
        {
            _positionTransform.LocalPosition = originalLocalPosition;
            _positionTransform.LocalRotation = originalLocalRotation;
            throw;
        }
    }

    /// <summary>Releases the body's collider and context-local registration.</summary>
    public void Deactivate()
    {
        Context.ThrowIfDispatchingColliderAttachments();
        if (Collider.IsDeactivationInProgress || !ReferenceEquals(Collider.Body, this))
            return;

        ClearGroundingSkip();
        DiscardContinuousCollisionHandoff();
        InvalidateContinuousCollisionTrajectory();
        var registration = new ColliderLifetimeToken(Collider);
        SwiftList<Exception>? notificationExceptions = Collider.DeactivateRuntimeRegistration();
        if (!registration.IsCurrentLifetime)
        {
            CollisionNotificationExceptions.ThrowFirst(notificationExceptions);
            return;
        }
        Context.Physics.DessimilateBody(this);
        _dynamicId = -1;
        Active = false;
        Context.Physics.Attachments.RetireForCollider(Collider, notificationExceptions);
    }

    /// <summary>Sets an authoritative target rotation and visual interpolation rate.</summary>
    /// <exception cref="ArgumentException"><paramref name="targetRotation"/> is zero.</exception>
    /// <param name="targetRotation">New target orientation in world coordinates.</param>
    /// <param name="bufferInterpolation">Interpolation rate. Positive values blend from the displayed rotation using the frame delta and role speed. Nonpositive values use the fixed-frame interpolation endpoints.</param>
    public void UpdateRotation(FixedQuaternion targetRotation, Fixed64 bufferInterpolation)
    {
        FixedQuaternion normalizedRotation = AdmitRotation(targetRotation, nameof(targetRotation));
        PreflightPoseChange();
        // Read host state before staging a tensor that depends on the current mass.
        bool interacting = Agent.IsInteracting;
        var inertia = PrepareExplicitBodyPose(
            Position3d,
            normalizedRotation,
            nameof(targetRotation),
            "The requested target rotation produces collider geometry outside the representable coordinate domain.");
        _rotationInterpoleSpeed = bufferInterpolation;
        _rotationSpeed = interacting
            ? InteractionRotationSpeed
            : DefaultRotationSpeed;
        bool poseChanged = Rotation != normalizedRotation;
        Rotation = normalizedRotation;
        PublishExplicitBodyPose(inertia, poseChanged);
    }

    /// <summary>
    /// Gets a world-space point from the authoritative body pose and committed collider scale.
    /// </summary>
    /// <param name="point">The body-local point.</param>
    /// <returns>The corresponding world-space point.</returns>
    /// <exception cref="InvalidOperationException">
    /// The collider has no committed scale or the final world-space point is not representable.
    /// </exception>
    public Vector3d GetWorldPoint(Vector3d point)
    {
        bool transformed = TryGetWorldPoint(point, out Vector3d result);
        ChronicleGuard.ThrowIfTrue(
            !transformed,
            nameof(Collider),
            "Cannot get the world point because the collider has no committed scale or the final coordinate is not representable.");
        return result;
    }

    /// <summary>
    /// Attempts to get a world-space point from the authoritative body pose and committed collider scale.
    /// </summary>
    /// <param name="point">The body-local point.</param>
    /// <param name="result">The world-space point on success; otherwise zero.</param>
    /// <returns><see langword="true"/> when a committed scale exists and the final point is representable.</returns>
    public bool TryGetWorldPoint(Vector3d point, out Vector3d result)
    {
        if (!Collider.TryGetCommittedOwnerScale(out Vector3d scale))
        {
            result = Vector3d.Zero;
            return false;
        }

        return Rotation.TryTransformScaledPoint(Position3d, point, scale, out result);
    }

    /// <summary>
    /// Gets a body-local point from the authoritative body pose and committed collider scale.
    /// </summary>
    /// <param name="point">The world-space point.</param>
    /// <returns>The corresponding body-local point.</returns>
    /// <exception cref="InvalidOperationException">
    /// The collider has no committed scale, its scale is singular, or the final body-local point is not representable.
    /// </exception>
    public Vector3d GetLocalPoint(Vector3d point)
    {
        bool transformed = TryGetLocalPoint(point, out Vector3d result);
        ChronicleGuard.ThrowIfTrue(
            !transformed,
            nameof(Collider),
            "Cannot get the local point because the collider has no committed scale, its scale is singular, or the final coordinate is not representable.");
        return result;
    }

    /// <summary>
    /// Attempts to get a body-local point from the authoritative body pose and committed collider scale.
    /// </summary>
    /// <param name="point">The world-space point.</param>
    /// <param name="result">The body-local point on success; otherwise zero.</param>
    /// <returns>
    /// <see langword="true"/> when a committed nonsingular scale exists and the final point is representable.
    /// </returns>
    public bool TryGetLocalPoint(Vector3d point, out Vector3d result)
    {
        if (!Collider.TryGetCommittedOwnerScale(out Vector3d scale))
        {
            result = Vector3d.Zero;
            return false;
        }

        return Rotation.TryInverseTransformScaledPoint(Position3d, point, scale, out result);
    }

    /// <summary>Resets the authoritative pose, motion, grounding, and presentation state.</summary>
    /// <param name="position">The new world-space position.</param>
    /// <remarks>The new orientation is <see cref="FixedQuaternion.Identity"/>.</remarks>
    public void ResetPosition(Vector3d position = default) => ResetPosition(position, FixedQuaternion.Identity);

    /// <summary>Resets the authoritative pose, motion, grounding, and presentation state.</summary>
    /// <param name="position">The new world-space position.</param>
    /// <param name="rotation">The new orientation.</param>
    /// <exception cref="ArgumentException"><paramref name="rotation"/> is zero.</exception>
    public void ResetPosition(Vector3d position, FixedQuaternion rotation)
    {
        FixedQuaternion normalizedRotation = AdmitRotation(rotation, nameof(rotation));
        PreflightPoseChange();
        var inertia = SetTransformWorldPose(position, normalizedRotation);
        ClearMotionForSleep();
        bool wasSleeping = _isSleeping;
        _isSleeping = false;
        _sleepFrameCount = 0;
        _normalForce = Vector3d.Zero;

        SetPosition2d(position.ToVector2d());
        HeightPos = position.Y;
        _lastPosition = position;
        _lastVisualPosition = _visualPosition = position;
        Rotation = normalizedRotation;

        _visualRotation = normalizedRotation;

        // Record the pose edit while the old frame token is still available.
        PublishExplicitBodyPose(inertia, poseChanged: true);
        if (!Context.RetainMotionOnReset(this))
            InvalidateContinuousCollisionTrajectory();
        if (wasSleeping)
            RefreshPartitionAwakeState();
    }

    private static FixedQuaternion AdmitRotation(FixedQuaternion rotation, string parameterName)
    {
        ChronicleGuard.ThrowIfArgument(rotation == FixedQuaternion.Zero, parameterName,
            "A pose rotation must be nonzero. Use FixedQuaternion.Identity for an unchanged orientation.");
        return rotation.Normalized;
    }

}
