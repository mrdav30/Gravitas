//=======================================================================
// SolidBody.Motion.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;

namespace Gravitas;

/// <content>Projects spatial motion, applies forces and impulses, and updates the body pose and sleep state.</content>
public partial class SolidBody
{
    private Fixed64 _linearDragCoefficient = (Fixed64)0.75f;
    private Fixed64 _angularDragCoefficient = (Fixed64)0.75f;
    private Fixed64 _angularDampingScale = Fixed64.One;

    /// <summary>Gets or sets the empirical linear drag coefficient. Zero disables the empirical term.</summary>
    /// <remarks>Air density and frontal area convert this coefficient to a decay rate independent of mass.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 LinearDragCoefficient
    {
        get => _linearDragCoefficient;
        set => _linearDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    /// <summary>Gets or sets the empirical angular drag coefficient. Zero disables angular drag.</summary>
    /// <remarks>Air density and frontal area convert this coefficient to a decay rate independent of inertia.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 AngularDragCoefficient
    {
        get => _angularDragCoefficient;
        set => _angularDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    /// <summary>Gets or sets the multiplier on the environment's angular damping torque coefficient.</summary>
    /// <remarks>Zero disables angular damping. One applies the environment coefficient directly.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 AngularDampingScale
    {
        get => _angularDampingScale;
        set => _angularDampingScale = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector3d ProjectLinearMotion(Vector3d value)
    {
        if (value == Vector3d.Zero || IsPositionFullyFrozen)
            return Vector3d.Zero;

        Fixed64 x = (_freezeAxes & BodyFreezeAxes3D.PositionX) == BodyFreezeAxes3D.PositionX ? Fixed64.Zero : value.X;
        Fixed64 y = (_freezeAxes & BodyFreezeAxes3D.PositionY) == BodyFreezeAxes3D.PositionY ? Fixed64.Zero : value.Y;
        Fixed64 z = (_freezeAxes & BodyFreezeAxes3D.PositionZ) == BodyFreezeAxes3D.PositionZ ? Fixed64.Zero : value.Z;
        return new Vector3d(x, y, z);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Vector3d ProjectLinearEndpoint(Vector3d start, Vector3d end)
    {
        Fixed64 x = (_freezeAxes & BodyFreezeAxes3D.PositionX) == BodyFreezeAxes3D.PositionX ? start.X : end.X;
        Fixed64 y = (_freezeAxes & BodyFreezeAxes3D.PositionY) == BodyFreezeAxes3D.PositionY ? start.Y : end.Y;
        Fixed64 z = (_freezeAxes & BodyFreezeAxes3D.PositionZ) == BodyFreezeAxes3D.PositionZ ? start.Z : end.Z;
        return new Vector3d(x, y, z);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector3d ProjectAngularMotion(Vector3d value)
    {
        if (value == Vector3d.Zero || IsRotationFullyFrozen)
            return Vector3d.Zero;

        Fixed64 x = (_freezeAxes & BodyFreezeAxes3D.RotationX) == BodyFreezeAxes3D.RotationX ? Fixed64.Zero : value.X;
        Fixed64 y = (_freezeAxes & BodyFreezeAxes3D.RotationY) == BodyFreezeAxes3D.RotationY ? Fixed64.Zero : value.Y;
        Fixed64 z = (_freezeAxes & BodyFreezeAxes3D.RotationZ) == BodyFreezeAxes3D.RotationZ ? Fixed64.Zero : value.Z;
        return new Vector3d(x, y, z);
    }

    private void UpdateSleepState()
    {
        if (AdvanceSleepCounter())
            Sleep();
    }

    private bool CanCountTowardSleep => CanSleep
        && _linearSpeed <= SleepLinearSpeedThreshold && _angularSpeed <= SleepAngularSpeedThreshold
        && _deltaAcceleration == Vector3d.Zero && _deltaTorque == Vector3d.Zero;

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

        if (_sleepFrameCount < _sleepFrameThreshold)
            _sleepFrameCount++;

        return _sleepFrameCount >= SleepFrameThreshold;
    }

    private void ClearMotionForSleep()
    {
        _linearVelocity = Vector3d.Zero;
        _linearDirection = Vector3d.Zero;
        _linearAccelerationStore = Vector3d.Zero;
        _deltaAcceleration = Vector3d.Zero;
        _linearAcceleration = Vector3d.Zero;
        _linearSpeed = Fixed64.Zero;
        _angularVelocity = Vector3d.Zero;
        _angularDirection = Vector3d.Zero;
        _deltaTorque = Vector3d.Zero;
        _angularAccelerationStore = Vector3d.Zero;
        _angularAcceleration = Vector3d.Zero;
        _angularSpeed = Fixed64.Zero;
    }

    private void ApplyFreezeConstraintsToMotion(bool restoring = false)
    {
        Vector3d lastLinearVelocity = _linearVelocity;
        _linearVelocity = ProjectLinearMotion(_linearVelocity);
        _linearAccelerationStore = ProjectLinearMotion(_linearAccelerationStore);
        _deltaAcceleration = ProjectLinearMotion(_deltaAcceleration);
        // A checkpoint already records the post-limit motion. Reapplying
        // thresholds here can change it before the next drive. Refresh for
        // a changed projection or a record without a populated speed.
        if (!restoring || _linearVelocity != lastLinearVelocity || _linearSpeed == Fixed64.Zero)
            RefreshLinearMotionState(lastLinearVelocity);

        Vector3d lastAngularVelocity = _angularVelocity;
        _angularVelocity = ProjectAngularMotion(_angularVelocity);
        _deltaTorque = ProjectAngularMotion(_deltaTorque);
        _angularAccelerationStore = ProjectAngularMotion(_angularAccelerationStore);
        if (!restoring || _angularVelocity != lastAngularVelocity || _angularSpeed == Fixed64.Zero)
            RefreshAngularMotionState(lastAngularVelocity);
    }

    private void RefreshPartitionAwakeState()
    {
        if (Collider.IsPartitioned)
            Context.Collisions.RefreshPartitionAwakeState(Collider);
        Context.MixedCollisions.Refresh3DPartitionAwakeState(Collider);
    }

    private void RefreshPartitionMobility()
    {
        if (!Active || Collider.Id < 0 || !ReferenceEquals(Collider.Body, this))
            return;

        Collider.Simulate();

        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh3DColliderPartition(Collider);
    }

    /// <summary>
    /// Queues a torque in mass-distance-squared-per-time-squared units for
    /// integration during the next fixed step.
    /// </summary>
    /// <param name="torque">The world-space torque to apply.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void AddTorque(Vector3d torque)
    {
        Vector3d accelerationDelta = ProjectAngularMotion(torque * EffectiveInverseInertiaTensor);
        if (accelerationDelta == Vector3d.Zero)
            return;

        Wake();
        _deltaTorque += accelerationDelta;
        Context.Diagnostics.EmitTorqueDelta(this, torque);
    }

    /// <summary>
    /// Queues a force in mass-distance-per-time-squared units for integration
    /// during the next fixed step.
    /// </summary>
    /// <param name="force">The world-space force to apply.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void AddForce(Vector3d force)
    {
        Vector3d accelerationDelta = ProjectLinearMotion(force * EffectiveInverseMass);
        if (accelerationDelta == Vector3d.Zero)
            return;

        Wake();
        _deltaAcceleration += accelerationDelta;
        Context.Diagnostics.EmitForceDelta(this, force, accelerationDelta);
    }

    /// <summary>
    /// Applies a world-space linear impulse immediately as a velocity change.
    /// The impulse is expressed in mass-distance-per-time units and does not
    /// advance the fixed-step simulation or apply a time-step factor.
    /// </summary>
    /// <param name="impulse">The world-space linear impulse to apply.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void AddLinearImpulse(Vector3d impulse)
    {
        Vector3d velocityDelta = ProjectLinearMotion(impulse * EffectiveInverseMass);
        if (velocityDelta == Vector3d.Zero)
            return;

        Wake();
        Vector3d lastVelocity = _linearVelocity;
        _linearVelocity += velocityDelta;
        RefreshLinearMotionState(lastVelocity);
        Context.RecordMotionChange(this);
    }

    /// <summary>
    /// Applies a world-space angular impulse immediately as an angular-velocity
    /// change. The impulse is expressed in mass-distance-squared-per-time units
    /// and does not apply a time-step factor.
    /// </summary>
    /// <param name="impulse">The world-space angular impulse to apply.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void AddAngularImpulse(Vector3d impulse)
    {
        Vector3d velocityDelta = ProjectAngularMotion(impulse * EffectiveInverseInertiaTensor);
        if (velocityDelta == Vector3d.Zero)
            return;

        Wake();
        _angularVelocity += velocityDelta;
        RefreshAngularMotionState(_angularVelocity - velocityDelta);
        Context.RecordMotionChange(this);
    }

    internal void ApplyCollisionLinearVelocityDelta(Vector3d velocityDelta)
    {
        velocityDelta = ProjectLinearMotion(velocityDelta);
        if (!CanTranslate || velocityDelta == Vector3d.Zero)
            return;

        WakeFromCollision();
        Vector3d lastVelocity = _linearVelocity;
        _linearVelocity += velocityDelta;
        RefreshLinearMotionState(lastVelocity);
        Context.Diagnostics.EmitLinearVelocityDelta(this, lastVelocity, _linearVelocity);
    }

    internal void ApplyCollisionAngularVelocityDelta(Vector3d velocityDelta)
    {
        velocityDelta = ProjectAngularMotion(velocityDelta);
        if (!CanRotate || velocityDelta == Vector3d.Zero)
            return;

        WakeFromCollision();
        Vector3d lastVelocity = _angularVelocity;
        _angularVelocity += velocityDelta;
        RefreshAngularMotionState(lastVelocity);
        Context.Diagnostics.EmitAngularVelocityDelta(this, lastVelocity, _angularVelocity);
    }

    internal bool CanApplyCollisionVelocityDeltas(
        Vector3d linearVelocityDelta,
        Vector3d angularVelocityDelta) =>
        TryPrepareCollisionVelocityState(
            linearVelocityDelta,
            angularVelocityDelta,
            out _,
            out _);

    internal bool TryPrepareCollisionVelocityState(
        Vector3d linearVelocityDelta,
        Vector3d angularVelocityDelta,
        out Vector3d linearVelocity,
        out Vector3d angularVelocity)
    {
        linearVelocityDelta = ProjectLinearMotion(linearVelocityDelta);
        angularVelocityDelta = ProjectAngularMotion(angularVelocityDelta);
        linearVelocity = _linearVelocity;
        angularVelocity = _angularVelocity;
        bool linearVelocityFits = !CanTranslate
            || Vector3d.TryAdd(
                _linearVelocity,
                linearVelocityDelta,
                out linearVelocity);
        bool angularVelocityFits = !CanRotate
            || Vector3d.TryAdd(
                _angularVelocity,
                angularVelocityDelta,
                out angularVelocity);
        return linearVelocityFits & angularVelocityFits;
    }

    internal void ApplyCollisionVelocityState(
        Vector3d linearVelocity,
        Vector3d angularVelocity)
    {
        linearVelocity = ProjectLinearMotion(linearVelocity);
        angularVelocity = ProjectAngularMotion(angularVelocity);
        if (_linearVelocity == linearVelocity && _angularVelocity == angularVelocity)
            return;

        WakeFromCollision();
        if (_linearVelocity != linearVelocity)
        {
            Vector3d lastLinearVelocity = _linearVelocity;
            _linearVelocity = linearVelocity;
            RefreshLinearMotionState(lastLinearVelocity);
            Context.Diagnostics.EmitLinearVelocityDelta(this, lastLinearVelocity, _linearVelocity);
        }

        if (_angularVelocity != angularVelocity)
        {
            Vector3d lastAngularVelocity = _angularVelocity;
            _angularVelocity = angularVelocity;
            RefreshAngularMotionState(lastAngularVelocity);
            Context.Diagnostics.EmitAngularVelocityDelta(this, lastAngularVelocity, _angularVelocity);
        }
    }

    internal Vector3d PrepareCollisionPositionCorrection(Vector3d positionCorrection) =>
        CanTranslate
            ? AddPositionDisplacement(Position3d, ProjectLinearMotion(positionCorrection))
            : Position3d;

    private bool _collisionPositionPublicationPending;

    internal void ApplyCollisionPositionState(Vector3d position)
    {
        if (Position3d == position)
            return;
        Position3d = position;
        _collisionPositionPublicationPending = true;
        Context.Physics.MarkCollisionPositionPublicationPending();
    }

    internal void PublishCollisionPositionState()
    {
        if (!_collisionPositionPublicationPending)
            return;
        _collisionPositionPublicationPending = false;
        // Publish after response bookkeeping; translation alone preserves inertia.
        Collider.Simulate(skipUnchangedMassProperties: true);
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh3DColliderPartition(Collider);
    }

    // Dynamic velocity advances the mass center. Convert back to the authored
    // origin only after rotating the arm. Neither absolute COM need fit Q32.32.
    private Vector3d ResolveMotionPosition(Vector3d start, Vector3d displacement,
        FixedQuaternion startRotation, FixedQuaternion endRotation)
    {
        Vector3d pivot = MotionPivot;
        if (pivot == Vector3d.Zero || startRotation == endRotation)
            return AddPositionDisplacement(start, displacement);

        // Subtracting the second anchor adds travel without rounding either arm.
        // A MinValue travel component has no positive counterpart. Its
        // saturated negative leaves exactly one negative raw unit to carry.
        if (!Vector3d.TrySubtract(Vector3d.Zero, displacement, out Vector3d negativeTravel))
        {
            negativeTravel = -displacement;
            start = AddPositionDisplacement(start, displacement + negativeTravel);
        }
        var initial = new FixedPointAnchor(start, startRotation, pivot);
        var final = new FixedPointAnchor(negativeTravel, endRotation, pivot);
        if (!initial.TryGetOffsetFrom(final, out Vector3d origin))
            throw new OverflowException("The rotating body's origin is outside the representable coordinate domain.");
        return origin;
    }

    // Callers project frozen axes first; numeric exhaustion is not a physical wall.
    private static Vector3d AddPositionDisplacement(Vector3d start, Vector3d displacement)
    {
        if (!Vector3d.TryAdd(start, displacement, out Vector3d position))
            throw new OverflowException("The requested body position is outside the representable coordinate domain.");
        return position;
    }


    /// <summary>Sets the authoritative world position and refreshes collider state.</summary>
    /// <param name="position">Authoritative position in world coordinates.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetPosition(Vector3d position)
    {
        PreflightPoseChange();
        var inertia = PrepareExplicitBodyPose(
            position,
            Rotation,
            nameof(position),
            "The requested body position produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = Position3d != position;
        if (poseChanged)
            Wake();

        Position3d = position;
        PublishExplicitBodyPose(inertia, poseChanged);
    }

    /// <summary>Sets the authoritative world-space Y coordinate.</summary>
    /// <param name="height">New world-space Y coordinate.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetHeight(Fixed64 height)
    {
        PreflightPoseChange();
        Vector3d position = Position3d;
        position.Y = height;
        var inertia = PrepareExplicitBodyPose(
            position,
            Rotation,
            nameof(height),
            "The requested body height produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = HeightPos != height;
        if (poseChanged)
            Wake();

        HeightPos = height;
        PublishExplicitBodyPose(inertia, poseChanged);
    }

    /// <summary>Sets the authoritative world rotation and refreshes collider state.</summary>
    /// <exception cref="ArgumentException"><paramref name="quaternion"/> is zero.</exception>
    /// <param name="quaternion">Orientation relative to the world axes.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetRotation(FixedQuaternion quaternion)
    {
        FixedQuaternion normalizedRotation = AdmitRotation(quaternion, nameof(quaternion));
        PreflightPoseChange();
        var inertia = PrepareExplicitBodyPose(
            Position3d,
            normalizedRotation,
            nameof(quaternion),
            "The requested body rotation produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = Rotation != normalizedRotation;
        if (poseChanged)
            Wake();

        Rotation = normalizedRotation;
        PublishExplicitBodyPose(inertia, poseChanged);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Fixed3x3? PrepareExplicitBodyPose(
        Vector3d position,
        FixedQuaternion rotation,
        string parameterName,
        string message)
    {
        if (!Active)
            return null;

        ChronicleGuard.ThrowIfTrue(
            !Collider.TryPrepareBodyPose(position, rotation),
            parameterName,
            message);
        return Collider is LSCompoundCollider compound && CanUseAngularInertia && Mass > Fixed64.Zero
            ? compound.PrepareInertia(Mass, _centerOfMassOffsetExplicit ? _localCenterOfMassOffset : null)
            : null;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PublishExplicitBodyPose(in Fixed3x3? inertia, bool poseChanged)
    {
        if (!Active)
            return;

        Collider.PublishPreparedExplicitBodyPose(poseChanged);
        if (inertia is Fixed3x3 local)
        {
            if (!_centerOfMassOffsetExplicit)
                _localCenterOfMassOffset = Collider.CalculateLocalCenterOfMassOffset();

            // World-space inertia must use the newly accepted orientation.
            PublishInertiaState(CalculateInertiaState(local));
        }
        else
        {
            RefreshMassPropertiesFromColliderShape();
        }
        RefreshPartitionMobility();
        Context.RecordMotionChange(this);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void PreflightPoseChange()
    {
        // Detached pose authoring must not write through a collider rebound to another owner.
        if (!Active && Collider.Id < 0)
            return;

        ThrowIfRuntimeRegistrationMissing();
        if (!IsStatic)
            return;

        Context.ThrowIfFixedStepMutationNotAllowed();
        Collider.ValidateCurrentRuntimeTransform();
    }

    private void ProcessMovable()
    {
        EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);

        // Non-kinematic bodies position is calculated from the motion prepared
        // for every body before ordered body processing begins.
        NonKinematicUpdate(_continuousCollisionAngularVelocityStepStart);

    }

    private void ApplyLinearForces()
    {
        _linearAccelerationStore = ProjectLinearMotion(_deltaAcceleration);
        _deltaAcceleration = Vector3d.Zero;
    }

    private Vector3d ApplyDrag(Vector3d velocity, Fixed64 coefficient, Vector3d previousVelocity, Vector3d previousDirection)
    {
        Fixed64 density = Context.Environment.AirDensity;
        if (coefficient == Fixed64.Zero || density == Fixed64.Zero || velocity == Vector3d.Zero)
            return velocity;

        Vector3d direction = velocity == previousVelocity ? previousDirection : velocity.Normalized;
        Fixed64 area = Collider.GetFrontalArea(direction);
        Fixed64 time = Context.DeltaTime;
        if (area == Fixed64.MaxValue)
        {
            Signed192 wideArea = Collider.GetWideFrontalArea(direction, area);
            if (WideArithmetic.SubtractSigned192(wideArea, Signed192.Raw(area)).Sign > 0)
                return ApplyWideDrag(velocity, coefficient, density, wideArea, time);
        }

        Fixed64 densityWeighted = coefficient * density;
        // The smallest admitted step exceeds epsilon, so a saturated area rate still stops motion.
        Fixed64 fraction = densityWeighted * area * time;
        if ((densityWeighted == Fixed64.MaxValue
                && !Fixed64.TryMultiplyAdd(coefficient, density, Fixed64.Zero, out _))
            || (fraction == Fixed64.Zero && area > Fixed64.Zero))
        {
            return ApplyWideDrag(velocity, coefficient, density, Signed192.Raw(area), time);
        }

        // The existing drag law is linear in speed. Bound its radial decay before it reverses motion.
        return fraction >= Fixed64.One ? Vector3d.Zero : velocity * (Fixed64.One - fraction);
    }

    private static Vector3d ApplyWideDrag(Vector3d velocity, Fixed64 coefficient, Fixed64 density, Signed192 area, Fixed64 time)
    {
        // Two scalar tuning factors and a step of at most one second fit in signed Q96.
        Signed192 tuning = Signed192.NarrowValue(WideArithmetic.MultiplySigned192(
            Fixed64.GetExactRawProduct(coefficient, density), Signed192.Raw(time)));
        Signed320 fraction = WideArithmetic.MultiplySigned192(tuning, area);
        Signed320 unit = new(0UL, 0UL, 1UL, 0UL, 0UL); // 2^128
        // Subtract at full width so even oversized decay clamps before materializing retention.
        _ = Fixed64.TryRoundNonnegativeQ128(WideArithmetic.SubtractSigned320(unit, fraction), out Fixed64 retention);
        return velocity * retention;
    }

    private void ApplyGroundLinearFriction()
    {
        if (!HasCurrentGroundSupport || Collider.Material.DynamicFriction == Fixed64.Zero)
            return;

        // Project within the permitted axes so friction cannot consume separating normal motion.
        Vector3d direction = Vector3d.GetNormalizedProjectionOnPlane(
            _linearVelocity, ProjectLinearMotion(_groundNormal));
        if (direction == Vector3d.Zero)
            return;

        Fixed64 speed = Vector3d.Dot(_linearVelocity, direction);
        _linearVelocity = ApplyBoundedDissipation(
            _linearVelocity, direction, direction, ResolveGroundFrictionImpulse(speed) * InverseMass);
    }

    private void UpdateLinearVelocity()
    {
        Fixed64 deltaTime = Context.DeltaTime;
        PhysicsEnvironment environment = Context.Environment;
        Vector3d lastVelocity = _linearVelocity;

        _linearVelocity += ProjectLinearMotion(_linearAccelerationStore * deltaTime);
        _linearVelocity = _linearDragMode == LinearDragMode.Empirical
            ? ApplyDrag(_linearVelocity, LinearDragCoefficient, lastVelocity, _linearDirection)
            : ApplyQuadraticDrag(_linearVelocity, lastVelocity, environment.AirDensity, deltaTime);
        ApplyGroundLinearFriction();

        // Reset stores for the next frame
        _linearAccelerationStore = Vector3d.Zero;

        // Apply gravity only if not grounded
        if (!HasCurrentGroundSupport && (_freezeAxes & BodyFreezeAxes3D.PositionY) != BodyFreezeAxes3D.PositionY)
            _linearVelocity.Y -= environment.Gravity * _gravityScale * deltaTime;

        // Make sure we don't fall any faster than maxFallSpeed. This gives our character a terminal velocity
        _linearVelocity.Y = FixedMath.Max(_linearVelocity.Y, -environment.MaxFallSpeed);
        _linearVelocity = ProjectLinearMotion(_linearVelocity);

        RefreshLinearMotionState(lastVelocity);
    }

    private void RefreshLinearMotionState(Vector3d lastVelocity)
    {
        _linearVelocity = ResolveLimitedVelocity(_linearVelocity, _linearVelocity.Magnitude, out _linearSpeed);

        // Update the direction of the linear velocity, if we're not moving maintain previous direction
        _linearDirection = _linearSpeed > Fixed64.Zero
            ? _linearVelocity.Normalized
            : _linearDirection;
        _linearAcceleration = _linearSpeed > Fixed64.Zero
            ? (_linearVelocity - lastVelocity) / Context.DeltaTime
            : Vector3d.Zero;
    }

    private void ApplyAngularTorques()
    {
        _angularAccelerationStore = ProjectAngularMotion(_deltaTorque);
        _deltaTorque = Vector3d.Zero;
    }

    private Vector3d ApplyGroundAngularFriction(Vector3d velocity)
    {
        if (!HasCurrentGroundSupport || Collider.Material.DynamicFriction == Fixed64.Zero)
            return velocity;

        Fixed64 speed = velocity == _angularVelocity ? _angularSpeed : velocity.Magnitude;
        if (speed <= Fixed64.Zero)
            return velocity;

        Vector3d direction = velocity == _angularVelocity ? _angularDirection : velocity.Normalized;
        Fixed64 impulse = ResolveGroundFrictionImpulse(speed);
        return ApplyAngularDissipation(velocity, direction, impulse);
    }

    private Vector3d ApplyAngularDamping(Vector3d velocity)
    {
        Fixed64 damping = Context.Environment.DampingFactor;
        Fixed64 scale = _angularDampingScale;
        if (damping == Fixed64.Zero || scale == Fixed64.Zero || velocity == Vector3d.Zero)
            return velocity;

        Vector3d direction = velocity;
        Fixed64 speed;
        if (velocity == _angularVelocity)
        {
            direction = _angularDirection;
            speed = _angularSpeed;
        }
        else
            direction.NormalizeInPlace(out speed);
        Fixed64 time = Context.DeltaTime;
        Fixed64 scaledDamping = scale == Fixed64.One ? damping : damping * scale;
        Fixed64 impulseRate = scaledDamping * speed;
        Fixed64 impulse = impulseRate * time;
        // The scalar endpoint can also be a valid rounded product.
        if (((scaledDamping == Fixed64.MaxValue) | (impulseRate == Fixed64.MaxValue) | (impulse == Fixed64.MaxValue))
            && !(Fixed64.TryMultiplyAdd(damping, scale, Fixed64.Zero, out _)
                & Fixed64.TryMultiplyAdd(scaledDamping, speed, Fixed64.Zero, out _)
                & Fixed64.TryMultiplyAdd(impulseRate, time, Fixed64.Zero, out _)))
        {
            return ApplyWideAngularDamping(velocity, direction, damping, scale, speed, time);
        }
        return ApplyAngularDissipation(velocity, direction, impulse);
    }

    private Vector3d ApplyWideAngularDamping(
        Vector3d velocity, Vector3d direction, Fixed64 damping, Fixed64 scale, Fixed64 speed, Fixed64 time)
    {
        Signed320 impulse = WideArithmetic.MultiplySigned192(
            Fixed64.GetExactRawProduct(damping, scale), Fixed64.GetExactRawProduct(speed, time));
        if (Fixed64.TryRoundNonnegativeQ128(impulse, out Fixed64 representableImpulse))
            return ApplyAngularDissipation(velocity, direction, representableImpulse);

        // A wide impulse may produce a partial, representable velocity change on a high-inertia body.
        Vector3d response = ProjectAngularMotion(_inverseInertiaTensor * direction);
        Vector3d candidate = ApplyConstrainedAngularDissipation(velocity, response, Fixed64.Zero, impulse);
        return KeepDissipativeAngularVelocity(velocity, candidate);
    }

    private Vector3d ApplyAngularDissipation(Vector3d velocity, Vector3d direction, Fixed64 impulse)
    {
        Vector3d response = ProjectAngularMotion(_inverseInertiaTensor * direction);
        Vector3d candidate = (_freezeAxes & BodyFreezeAxes3D.Rotation) != BodyFreezeAxes3D.None
            ? ApplyConstrainedAngularDissipation(velocity, response, impulse)
            : ApplyBoundedDissipation(velocity, direction, response, impulse);
        return KeepDissipativeAngularVelocity(velocity, candidate);
    }

    private Vector3d KeepDissipativeAngularVelocity(Vector3d velocity, Vector3d candidate)
    {
        if (candidate == velocity)
            return velocity;

        // With nonnegative diagonal inertia, each shrinking component reduces its own energy term.
        if (InertiaTensorMath.IsDiagonal(_worldInertiaTensor)
            & IsDissipativeAxis(velocity.X, candidate.X, _worldInertiaTensor.M11)
            & IsDissipativeAxis(velocity.Y, candidate.Y, _worldInertiaTensor.M22)
            & IsDissipativeAxis(velocity.Z, candidate.Z, _worldInertiaTensor.M33))
            return candidate;

        // Compare the exact Q96 quadratic form. A bounded impulse can still round to an energy gain.
        Signed320 change = WideArithmetic.SubtractSigned320(
            GetExactAngularEnergy(candidate), GetExactAngularEnergy(velocity));
        return change.Sign <= 0 ? candidate : velocity;
    }

    private static bool IsDissipativeAxis(Fixed64 before, Fixed64 after, Fixed64 inertia) =>
        (inertia >= Fixed64.Zero)
        & (Fixed64.AbsToUInt64(after.m_rawValue) <= Fixed64.AbsToUInt64(before.m_rawValue));

    private Signed320 GetExactAngularEnergy(Vector3d velocity)
    {
        MultiplyWorldInertiaExact(velocity, out Signed192 x, out Signed192 y, out Signed192 z);
        return WideArithmetic.GetDotProduct3D(
            Signed192.Raw(velocity.X), Signed192.Raw(velocity.Y), Signed192.Raw(velocity.Z), x, y, z);
    }

    private void MultiplyWorldInertiaExact(Vector3d vector, out Signed192 x, out Signed192 y, out Signed192 z)
    {
        x = MultiplyInertiaRowExact(vector, _worldInertiaTensor.M11, _worldInertiaTensor.M12, _worldInertiaTensor.M13);
        y = MultiplyInertiaRowExact(vector, _worldInertiaTensor.M21, _worldInertiaTensor.M22, _worldInertiaTensor.M23);
        z = MultiplyInertiaRowExact(vector, _worldInertiaTensor.M31, _worldInertiaTensor.M32, _worldInertiaTensor.M33);
    }

    private static Signed192 MultiplyInertiaRowExact(Vector3d vector, Fixed64 x, Fixed64 y, Fixed64 z) =>
        WideArithmetic.AddSigned192(
            WideArithmetic.AddSigned192(Fixed64.GetExactRawProduct(vector.X, x), Fixed64.GetExactRawProduct(vector.Y, y)),
            Fixed64.GetExactRawProduct(vector.Z, z));

    private Vector3d ApplyConstrainedAngularDissipation(
        Vector3d velocity, Vector3d response, Fixed64 impulse, in Signed320 wideImpulse = default)
    {
        // Projection and rotated inertia do not commute. Keep M*r exact: supported
        // slender bodies can overflow both this intermediate and its energy dot products.
        Signed192 x = Signed192.Raw(response.X), y = Signed192.Raw(response.Y), z = Signed192.Raw(response.Z);
        MultiplyWorldInertiaExact(response, out Signed192 mx, out Signed192 my, out Signed192 mz);
        Signed320 work = WideArithmetic.GetDotProduct3D(
            Signed192.Raw(velocity.X), Signed192.Raw(velocity.Y), Signed192.Raw(velocity.Z), mx, my, mz);
        Signed320 curvature = WideArithmetic.GetDotProduct3D(x, y, z, mx, my, mz);
        if ((work.Sign <= 0) | (curvature.Sign <= 0))
            return velocity;

        // Energy products fit 196 bits. The widened Q128 impulse uses up to 252 bits,
        // so its comparison with the energy minimum fits in the same 576-bit domain.
        bool useWideImpulse = !wideImpulse.IsZero;
        Signed320 impulseUnit = new(0UL, 0UL, 1UL, 0UL, 0UL); // 2^128
        Signed576 budget = useWideImpulse
            ? WideArithmetic.MultiplySigned320(curvature, wideImpulse)
            : WideArithmetic.MultiplySigned320(curvature, Signed192.Raw(impulse));
        Signed576 minimum = useWideImpulse
            ? WideArithmetic.MultiplySigned320(work, impulseUnit)
            : WideArithmetic.MultiplySigned320(work, Signed192.One);
        if (WideArithmetic.SubtractSigned576(budget, minimum).Sign >= 0)
        {
            return new Vector3d(
                ResolveConstrainedDissipativeVelocity(velocity.X, response.X, work, curvature),
                ResolveConstrainedDissipativeVelocity(velocity.Y, response.Y, work, curvature),
                ResolveConstrainedDissipativeVelocity(velocity.Z, response.Z, work, curvature));
        }
        if (useWideImpulse)
        {
            return new Vector3d(
                ResolveConstrainedDissipativeVelocity(velocity.X, response.X, wideImpulse, impulseUnit),
                ResolveConstrainedDissipativeVelocity(velocity.Y, response.Y, wideImpulse, impulseUnit),
                ResolveConstrainedDissipativeVelocity(velocity.Z, response.Z, wideImpulse, impulseUnit));
        }

        return new Vector3d(
            ResolveDissipativeVelocity(velocity.X, response.X, impulse, Fixed64.One),
            ResolveDissipativeVelocity(velocity.Y, response.Y, impulse, Fixed64.One),
            ResolveDissipativeVelocity(velocity.Z, response.Z, impulse, Fixed64.One));
    }

    private static Fixed64 ResolveConstrainedDissipativeVelocity(
        Fixed64 velocity, Fixed64 response, Signed320 work, Signed320 curvature)
    {
        Signed576 numerator = WideArithmetic.SubtractSigned576(
            WideArithmetic.MultiplySigned320(curvature, Signed192.Raw(velocity)),
            WideArithmetic.MultiplySigned320(work, Signed192.Raw(response)));
        if (!Fixed64.TryGetSignedRawRatio(numerator, Signed576.ExtendValue(curvature), out Fixed64 result))
            throw new OverflowException("Dissipation produces an unrepresentable velocity.");
        return result;
    }

    private static Vector3d ApplyBoundedDissipation(
        Vector3d velocity, Vector3d energyResponse, Vector3d response, Fixed64 impulse)
    {
        Fixed64 curvature = Vector3d.Dot(energyResponse, response);
        Fixed64 work = Vector3d.Dot(velocity, energyResponse);
        if ((curvature <= Fixed64.Zero) | (work <= Fixed64.Zero))
            return velocity;

        // For response r and energy metric M, energy is minimal at j = (v . M r) / (r . M r).
        // Retain the tensor response: anisotropic inertia need not stop every component at once.
        Fixed64 divisor = Fixed64.One;
        if (impulse * curvature >= work)
        {
            impulse = work;
            divisor = curvature;
        }
        return new Vector3d(
            ResolveDissipativeVelocity(velocity.X, response.X, impulse, divisor),
            ResolveDissipativeVelocity(velocity.Y, response.Y, impulse, divisor),
            ResolveDissipativeVelocity(velocity.Z, response.Z, impulse, divisor));
    }

    private static Fixed64 ResolveDissipativeVelocity(
        Fixed64 velocity, Fixed64 response, Fixed64 impulse, Fixed64 divisor)
    {
        Fixed64 result;
        if (divisor == Fixed64.One)
        {
            if (Fixed64.TrySubtractProducts(velocity, Fixed64.One, response, impulse, out result))
                return result;
        }
        else
        {
            // The correction may exceed Fixed64 even when the completed velocity fits.
            Signed192 numerator = WideArithmetic.SubtractSigned192(
                Fixed64.GetExactRawProduct(velocity, divisor), Fixed64.GetExactRawProduct(response, impulse));
            if (Fixed64.TryGetSignedRawRatio(numerator, Signed192.Raw(divisor), out result))
                return result;
        }
        throw new OverflowException("Dissipation produces an unrepresentable velocity.");
    }

    private void UpdateAngularVelocity()
    {
        Vector3d lastVelocity = _angularVelocity;
        _angularVelocity = ResolveAngularVelocityForStep(_angularVelocity, _angularAccelerationStore);
        _angularAccelerationStore = Vector3d.Zero;
        RefreshAngularMotionState(lastVelocity);
    }

    private Vector3d ResolveAngularVelocityForStep(
        Vector3d startVelocity,
        Vector3d angularAcceleration)
    {
        // Drag, friction and damping vanish at rest. Still publish the step's
        // speed, direction and acceleration in RefreshAngularMotionState.
        if (startVelocity == Vector3d.Zero && angularAcceleration == Vector3d.Zero)
            return Vector3d.Zero;

        Fixed64 deltaTime = Context.DeltaTime;
        Vector3d velocity = startVelocity
            + ProjectAngularMotion(angularAcceleration * deltaTime);
        velocity = ApplyDrag(velocity, AngularDragCoefficient, startVelocity, _angularDirection);
        velocity = ApplyGroundAngularFriction(velocity);
        velocity = ApplyAngularDamping(velocity);
        velocity = ProjectAngularMotion(velocity);

        Fixed64 desiredSpeed = velocity.Magnitude;
        if (desiredSpeed <= Context.Environment.MinSpeed)
            return Vector3d.Zero;

        return desiredSpeed > Context.Environment.MaxSpeed
            ? velocity.Normalized * Context.Environment.MaxSpeed
            : velocity;
    }

    private void RefreshAngularMotionState(Vector3d lastVelocity)
    {
        Fixed64 desiredSpeed = _angularVelocity.Magnitude;
        _angularVelocity = ResolveLimitedVelocity(_angularVelocity, desiredSpeed, out _angularSpeed);
        if (desiredSpeed > Context.Environment.MinSpeed)
            _angularDirection = _angularVelocity.Normalized;

        _angularAcceleration = _angularSpeed > Fixed64.Zero
            ? (_angularVelocity - lastVelocity) / Context.DeltaTime
            : Vector3d.Zero;
    }

    private Vector3d ResolveLimitedVelocity(Vector3d velocity, Fixed64 desiredSpeed, out Fixed64 speed)
    {
        PhysicsEnvironment environment = Context.Environment;
        if (desiredSpeed <= environment.MinSpeed)
        {
            speed = Fixed64.Zero;
            return Vector3d.Zero;
        }
        if (desiredSpeed > environment.MaxSpeed)
        {
            speed = environment.MaxSpeed;
            return velocity.Normalized * speed;
        }
        speed = desiredSpeed;
        return velocity;
    }

    private Fixed64 ResolveGroundFrictionImpulse(Fixed64 speed)
    {
        Fixed64 friction = Collider.Material.DynamicFriction;
        Fixed64 transition = Context.Environment.FrictionTransitionSpeed;
        if (speed < transition)
            friction *= speed / transition;
        return friction * _normalForce.Magnitude * Context.DeltaTime;
    }

    private Vector3d ResolveProposedMotion(Vector3d start, out FixedQuaternion rotation)
    {
        var travel = ProjectLinearMotion(_linearVelocity) * Context.DeltaTime;
        // Earlier callbacks can edit the pose or velocity after frame preparation.
        if (_canReusePreparedEndpoint && _lastOrbitSample.Pivot == MotionPivot
            && _lastOrbitSample.DeltaTime == Context.DeltaTime)
        {
            var segment = _continuousCollisionTrajectory[0];
            if (segment.StartPosition == start && segment.StartRotation == Rotation
                && segment.Displacement == travel && segment.AngularVelocity == _angularVelocity)
            {
                rotation = segment.TargetRotation;
                return segment.EndPosition;
            }
        }

        rotation = IntegrateAngularRotation(Rotation, Context.DeltaTime);
        return ResolveMotionPosition(start, travel, Rotation, rotation);
    }

    private void NonKinematicUpdate(Vector3d angularVelocityStateStart)
    {
        Vector3d start = Position3d;
        Vector3d position = ResolveProposedMotion(start, out FixedQuaternion rotation);
        bool rotationalSweep = TryResolveRotationalContinuousCollision(start, ref position, Rotation, ref rotation);
        if (!rotationalSweep)
            ResolveTranslationalMotion(start, ref position, ref rotation, Context.DeltaTime, Fixed64.Zero, false);

        ApplyResolvedPosition(position);
        if (rotationalSweep || rotation != Rotation)
        {
            Rotation = rotation;
            // Rotation preserves local mass properties. Publish world inertia
            // before a grounding callback can read it or apply an impulse.
            Collider.RebuildRuntimeShapeOnly(skipUnchangedMassProperties: true);
            UpdateInertiaTensorOrientation();
        }

        CheckGroundForSimulation();
        ApplyGroundedHeightOrReset();

        CheckChangedValues();
        if (!CanRotate && !RotationChangePending)
            return;

        UpdateInertiaTensorOrientation();
        ApplyGyroscopicPrecession(angularVelocityStateStart);
    }

    private void ApplyResolvedPosition(Vector3d position)
    {
        // Linear locks have already projected COM travel. Projecting the
        // recovered origin again would constrain the rotating arm instead.
        if (HasCurrentGroundSupport && (_freezeAxes & BodyFreezeAxes3D.PositionY) == BodyFreezeAxes3D.None)
            _lastGroundedPosition = Position3d;
        else
            HeightPos = position.Y;
        SetPosition2d(position.ToVector2d());
    }

    //  gyroscopic precession is a correction to the object's angular velocity based on its rotation
    private void ApplyGyroscopicPrecession(Vector3d angularVelocityStateStart)
    {
        if (_angularVelocity == Vector3d.Zero || !CanRotate)
            return;

        Vector3d gyroscopicCorrection = ProjectAngularMotion(
            _inverseInertiaTensor
            * Vector3d.Cross(_angularVelocity, _worldInertiaTensor * _angularVelocity)
            * Context.DeltaTime);
        if (gyroscopicCorrection == Vector3d.Zero)
            return;

        _angularVelocity -= gyroscopicCorrection;
        _angularVelocity = ProjectAngularMotion(_angularVelocity);
        RefreshAngularMotionState(angularVelocityStateStart);
    }

}
