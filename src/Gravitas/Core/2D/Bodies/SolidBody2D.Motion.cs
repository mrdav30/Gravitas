//=======================================================================
// SolidBody2D.Motion.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;

namespace Gravitas;

/// <content>Applies planar forces, impulses, and pose changes and updates motion, mobility, and sleep state.</content>
public sealed partial class SolidBody2D
{
    /// <summary>
    /// Queues a planar force in mass-distance-per-time-squared units for
    /// integration during the next fixed step.
    /// </summary>
    /// <param name="force">The X/Z-plane force to apply.</param>
    public void AddForce(Vector2d force)
    {
        Vector2d accelerationDelta = ProjectLinearMotion(force * EffectiveInverseMass);
        if (accelerationDelta == Vector2d.Zero)
            return;

        Wake();
        _deltaAcceleration += accelerationDelta;
    }

    /// <summary>
    /// Queues a yaw torque in mass-distance-squared-per-time-squared units for
    /// integration during the next fixed step.
    /// </summary>
    /// <param name="torque">The signed yaw torque applied to the body.</param>
    public void AddTorque(Fixed64 torque)
    {
        Fixed64 accelerationDelta = torque * EffectiveInverseMomentOfInertia;
        if (accelerationDelta == Fixed64.Zero)
            return;

        Wake();
        _deltaAngularAcceleration += accelerationDelta;
    }

    /// <summary>
    /// Applies an X/Z-plane linear impulse immediately as a velocity change.
    /// The impulse is expressed in mass-distance-per-time units and does not
    /// advance the fixed-step simulation or apply a time-step factor.
    /// </summary>
    /// <param name="impulse">The planar linear impulse to apply.</param>
    public void AddLinearImpulse(Vector2d impulse)
    {
        Vector2d velocityDelta = ProjectLinearMotion(impulse * EffectiveInverseMass);
        if (velocityDelta == Vector2d.Zero)
            return;

        Wake();
        _linearVelocity += velocityDelta;
        RefreshLinearSpeed();
    }

    /// <summary>
    /// Applies an immediate yaw-velocity change derived from the supplied
    /// angular impulse and inverse moment of inertia. The impulse is expressed
    /// in mass-distance-squared-per-time units and does not apply a time-step
    /// factor.
    /// </summary>
    /// <param name="impulse">The signed yaw impulse applied to the body.</param>
    public void AddAngularImpulse(Fixed64 impulse)
    {
        Fixed64 velocityDelta = impulse * EffectiveInverseMomentOfInertia;
        if (velocityDelta == Fixed64.Zero)
            return;

        Wake();
        _angularVelocity += velocityDelta;
        RefreshAngularSpeed();
    }

    /// <summary>Sets the authoritative planar position and refreshes collider state.</summary>
    /// <param name="position">Authoritative position in world coordinates.</param>
    /// <exception cref="System.InvalidOperationException">The requested 2D body position produces collider geometry outside the representable coordinate domain.</exception>
    public void SetPosition(Vector2d position)
    {
        PreflightStaticPoseChange();
        ChronicleGuard.ThrowIfTrue(
            !Collider.TryPrepareBodyPose(position, _rotation),
            nameof(position),
            "The requested 2D body position produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = _position != position;
        if (poseChanged)
            Wake();

        _position = position;
        Collider.PublishPreparedExplicitBodyPose(poseChanged);
        RefreshStaticColliderAfterExplicitPoseChange();
    }

    /// <summary>Sets the authoritative yaw rotation and refreshes collider state.</summary>
    /// <param name="rotation">Rotation in radians within the physics plane.</param>
    /// <exception cref="System.InvalidOperationException">The requested 2D body rotation produces collider geometry outside the representable coordinate domain.</exception>
    public void SetRotation(Fixed64 rotation)
    {
        PreflightStaticPoseChange();
        Fixed64 canonicalRotation = CanonicalizeRotation(rotation);
        ChronicleGuard.ThrowIfTrue(
            !Collider.TryPrepareBodyPose(_position, canonicalRotation),
            nameof(rotation),
            "The requested 2D body rotation produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = _rotation != canonicalRotation;
        if (poseChanged)
            Wake();

        _rotation = canonicalRotation;
        Collider.PublishPreparedExplicitBodyPose(poseChanged);
        RefreshStaticColliderAfterExplicitPoseChange();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RefreshStaticColliderAfterExplicitPoseChange()
    {
        if (Active && IsStatic && Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh2DColliderPartition(Collider);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PreflightStaticPoseChange()
    {
        if (Active && IsStatic)
        {
            ThrowIfRuntimeRegistrationMissing();
            Context.ThrowIfFixedStepMutationNotAllowed();
            Collider.ValidateCurrentRuntimeTransform();
        }
    }

    private void RefreshPartitionMobility()
    {
        if (!Active)
            return;

        if (Collider.IsPartitioned)
            Collider.Simulate();

        Context.Collisions2D.RefreshColliderPartition(Collider);
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh2DColliderPartition(Collider);
    }

    internal void ApplyCollisionLinearVelocityDelta(Vector2d velocityDelta)
    {
        velocityDelta = ProjectLinearMotion(velocityDelta);
        if (!CanTranslate || velocityDelta == Vector2d.Zero)
            return;

        WakeFromCollision();
        _linearVelocity += velocityDelta;
        RefreshLinearSpeed();
    }

    internal void ApplyCollisionAngularVelocityDelta(Fixed64 velocityDelta)
    {
        if (!CanRotate || velocityDelta == Fixed64.Zero)
            return;

        WakeFromCollision();
        _angularVelocity += velocityDelta;
        RefreshAngularSpeed();
    }

    internal bool CanApplyCollisionVelocityDeltas(
        Vector2d linearVelocityDelta,
        Fixed64 angularVelocityDelta)
    {
        linearVelocityDelta = ProjectLinearMotion(linearVelocityDelta);
        bool linearVelocityFits = Vector2d.TryAdd(
            _linearVelocity,
            linearVelocityDelta,
            out _);
        bool angularVelocityFits = Fixed64.TryAdd(
            _angularVelocity,
            angularVelocityDelta,
            out _);
        return (!CanTranslate | linearVelocityFits)
            & (!CanRotate | angularVelocityFits);
    }

    internal Vector2d PrepareCollisionPositionCorrection(Vector2d positionCorrection) =>
        CanTranslate
            ? AddPositionDisplacement(_position, ProjectLinearMotion(positionCorrection))
            : _position;

    private bool _collisionPositionPublicationPending;

    internal void ApplyCollisionPositionState(Vector2d position)
    {
        if (_position == position)
            return;
        _position = position;
        // Recovery needs current geometry; spatial membership can coalesce until publication or a query.
        Collider.RebuildRuntimeShapeOnly(skipUnchangedMassProperties: true);
        _collisionPositionPublicationPending = true;
        Context.Physics2D.MarkCollisionPositionPublicationPending();
    }

    internal void PublishCollisionPositionState()
    {
        if (!_collisionPositionPublicationPending)
            return;
        _collisionPositionPublicationPending = false;
        Context.Collisions2D.RefreshColliderPartition(Collider);
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh2DColliderPartition(Collider, rebuildShape: false);
    }

    // Callers project frozen axes first; numeric exhaustion is not a physical wall.
    private static Vector2d AddPositionDisplacement(Vector2d start, Vector2d displacement)
    {
        if (!Vector2d.TryAdd(start, displacement, out Vector2d position))
            throw new OverflowException("The requested body position is outside the representable coordinate domain.");
        return position;
    }

    private bool CanSleep => SleepEnabled && HasSolverMobility;

    private void ApplyFreezeConstraintsToMotion()
    {
        _linearVelocity = ProjectLinearMotion(_linearVelocity);
        _linearAccelerationStore = ProjectLinearMotion(_linearAccelerationStore);
        _deltaAcceleration = ProjectLinearMotion(_deltaAcceleration);
        RefreshLinearSpeed();

        if (!CanRotate)
        {
            _angularVelocity = Fixed64.Zero;
            _angularAccelerationStore = Fixed64.Zero;
            _deltaAngularAcceleration = Fixed64.Zero;
            _angularSpeed = Fixed64.Zero;
        }
    }

    private void UpdateSleepState()
    {
        if (AdvanceSleepCounter())
            Sleep();
    }

    private bool CanCountTowardSleep => CanSleep
        && _linearSpeed <= SleepLinearSpeedThreshold && _angularSpeed <= SleepAngularSpeedThreshold
        && _deltaAcceleration == Vector2d.Zero && _deltaAngularAcceleration == Fixed64.Zero;

    internal bool ReadyForAutomaticSleep => _sleepFrameCount >= SleepFrameThreshold && CanCountTowardSleep;

    internal bool AdvanceSleepCounter()
    {
        if (_isSleeping)
            return false;
        if (!CanCountTowardSleep)
        {
            _sleepFrameCount = 0;
            return false;
        }

        if (_sleepFrameCount < SleepFrameThreshold)
            _sleepFrameCount++;

        return _sleepFrameCount >= SleepFrameThreshold;
    }

    private void RefreshLinearSpeed()
    {
        _linearSpeed = _linearVelocity.Magnitude;
        if (_linearSpeed <= Fixed64.Epsilon)
        {
            _linearVelocity = Vector2d.Zero;
            _linearSpeed = Fixed64.Zero;
        }
    }

    private void RefreshAngularSpeed()
    {
        _angularSpeed = _angularVelocity.Abs();
        if (_angularSpeed <= Fixed64.Epsilon)
        {
            _angularVelocity = Fixed64.Zero;
            _angularSpeed = Fixed64.Zero;
        }
    }

    internal void RefreshMassPropertiesFromColliderShape()
    {
        if (!_centerOfMassOffsetExplicit)
            _localCenterOfMassOffset = Collider.CalculateLocalCenterOfMassOffset();

        RefreshMomentOfInertia(_mass);
    }

    private void RefreshMomentOfInertia(Fixed64 mass)
    {
        Fixed64 inertia = mass > Fixed64.Zero
            ? Collider.CalculateMomentOfInertia(mass, _localCenterOfMassOffset)
            : Fixed64.Zero;
        Fixed64 inverseInertia = inertia > Fixed64.Zero
            ? Fixed64.One / inertia
            : Fixed64.Zero;
        _momentOfInertia = inertia;
        _inverseMomentOfInertia = inverseInertia;
    }

}
