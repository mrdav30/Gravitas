//=======================================================================
// SolidBody2D.Motion.cs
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

/// <content>Applies planar forces, impulses, and pose changes and updates motion, mobility, and sleep state.</content>
public sealed partial class SolidBody2D
{
    private static readonly Signed576 DragFractionDenominator = WideArithmetic.MultiplySigned576(
        Signed576.ExtendValue(ExactMassWeight.One.Numerator), Signed192.One, Signed192.One);

    private Fixed64 _linearDragCoefficient;
    private Fixed64 _angularDragCoefficient;
    private Fixed64 _angularDampingScale;

    /// <summary>Gets or sets the empirical planar linear drag coefficient. Zero disables the empirical term.</summary>
    /// <remarks>Air density and projected width at unit reference depth determine the mass-independent decay rate.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 LinearDragCoefficient
    {
        get => _linearDragCoefficient;
        set => _linearDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    /// <summary>Gets or sets the empirical yaw drag coefficient. Zero disables angular drag.</summary>
    /// <remarks>Air density and occupied planar area determine the inertia-independent decay rate.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 AngularDragCoefficient
    {
        get => _angularDragCoefficient;
        set => _angularDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    /// <summary>Gets or sets the multiplier on the environment's angular damping torque coefficient.</summary>
    /// <remarks>Zero disables yaw damping. One applies the environment coefficient directly.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 AngularDampingScale
    {
        get => _angularDampingScale;
        set => _angularDampingScale = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    private void PrepareLinearMotionWithDrag(Vector2d gravity, Fixed64 density, Fixed64 deltaTime)
    {
        Vector2d drive = RemoveIntoGroundComponent(_deltaAcceleration);
        Vector2d driveDelta = ProjectLinearMotion(drive * deltaTime);
        Vector2d combinedDelta = gravity == Vector2d.Zero
            ? driveDelta
            : ProjectLinearMotion(RemoveIntoGroundComponent(_deltaAcceleration + gravity) * deltaTime);
        Vector2d drivenVelocity = RemoveIntoGroundComponent(_linearVelocity + driveDelta);
        if (drivenVelocity != Vector2d.Zero && TryApplyLinearDrag(drivenVelocity, density, deltaTime, out Vector2d retained))
        {
            // Subtract only the drag loss from the combined advance. A single
            // final support projection covers both models. A radial loss affecting
            // any component also moves a MinValue component away from MinValue.
            if (!Vector2d.TrySubtractSums(
                    _linearVelocity, combinedDelta, drivenVelocity, -retained, out Vector2d velocity))
                throw new OverflowException("Planar drag produces an unrepresentable velocity.");
            _linearVelocity = RemoveIntoGroundComponent(velocity);
            return;
        }

        // A quantized no-op uses the same velocity projection as disabled drag.
        _linearVelocity = RemoveIntoGroundComponent(_linearVelocity + combinedDelta);
    }

    private bool TryApplyLinearDrag(Vector2d velocity, Fixed64 density, Fixed64 step, out Vector2d retained)
    {
        ExactMassWeight area = Collider.GetLinearDragArea(velocity.Normalized);
        if (_linearDragMode == LinearDragMode.Quadratic)
        {
            retained = ApplyQuadraticDrag(velocity, area, density, step);
            return retained != velocity;
        }

        Fixed64 retention = GetDragRetention(area, _linearDragCoefficient, density, step);
        if (retention == Fixed64.One)
        {
            retained = velocity;
            return false;
        }

        retained = velocity * retention;
        return true;
    }

    private void ApplyAngularDissipation(Fixed64 deltaTime)
    {
        PhysicsEnvironment environment = Context.Environment;
        Fixed64 density = environment.AirDensity;
        if (_angularDragCoefficient != Fixed64.Zero && density != Fixed64.Zero)
            _angularVelocity *= GetDragRetention(Collider.GetAngularDragArea(), _angularDragCoefficient, density, deltaTime);

        Fixed64 damping = environment.DampingFactor;
        if (_angularDampingScale == Fixed64.Zero || damping == Fixed64.Zero || _angularVelocity == Fixed64.Zero)
            return;

        // The scalar inertia response is a velocity fraction. Bound the
        // completed Q128 product before scaling spin, even when torque alone is huge.
        Signed320 fraction = WideArithmetic.MultiplySigned192(
            Fixed64.GetExactRawProduct(damping, _angularDampingScale),
            Fixed64.GetExactRawProduct(_inverseMomentOfInertia, deltaTime));
        _angularVelocity = Fixed64.TryRoundNonnegativeQ128(fraction, out Fixed64 decay) && decay < Fixed64.One
            ? _angularVelocity * (Fixed64.One - decay) : Fixed64.Zero;
    }

    private static Fixed64 GetDragRetention(
        ExactMassWeight area, Fixed64 coefficient, Fixed64 density, Fixed64 deltaTime)
    {
        // The area includes the mass-weight factor of six. Its Q128 numerator
        // times three Q32 factors is Q224, so the Q192 denominator returns raw Q32.
        Signed192 factors = GetDragFactors(coefficient, density, deltaTime);
        Signed576 fraction = WideArithmetic.MultiplySigned320(area.Numerator, factors);
        return Fixed64.TryGetSignedRawRatio(fraction, DragFractionDenominator, out Fixed64 decay) && decay < Fixed64.One
            ? Fixed64.One - decay : Fixed64.Zero;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Signed192 GetDragFactors(Fixed64 coefficient, Fixed64 density, Fixed64 step) =>
        // The three nonnegative raw factors fit in 189 bits.
        Signed192.NarrowValue(WideArithmetic.MultiplySigned192(
            Fixed64.GetExactRawProduct(coefficient, density), Signed192.Raw(step)));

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
        Context.RecordMotionChange(this);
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
        Context.RecordMotionChange(this);
    }

    /// <summary>Sets the authoritative planar position and refreshes collider state.</summary>
    /// <param name="position">Authoritative position in world coordinates.</param>
    /// <exception cref="System.InvalidOperationException">The requested 2D body position produces collider geometry outside the representable coordinate domain.</exception>
    public void SetPosition(Vector2d position)
    {
        PreflightPoseChange();
        var moment = PrepareExplicitBodyPose(position, _rotation, nameof(position),
            "The requested 2D body position produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = _position != position;
        if (poseChanged)
            Wake();

        _position = position;
        Collider.PublishPreparedExplicitBodyPose(moment, poseChanged);
        RefreshStaticColliderAfterExplicitPoseChange();
        Context.RecordMotionChange(this);
    }

    /// <summary>Sets the authoritative yaw rotation and refreshes collider state.</summary>
    /// <param name="rotation">Rotation in radians within the physics plane.</param>
    /// <exception cref="System.InvalidOperationException">The requested 2D body rotation produces collider geometry outside the representable coordinate domain.</exception>
    public void SetRotation(Fixed64 rotation)
    {
        PreflightPoseChange();
        Fixed64 canonicalRotation = CanonicalizeRotation(rotation);
        var moment = PrepareExplicitBodyPose(_position, canonicalRotation, nameof(rotation),
            "The requested 2D body rotation produces collider geometry outside the representable coordinate domain.");
        bool poseChanged = _rotation != canonicalRotation;
        if (poseChanged)
            Wake();

        _rotation = canonicalRotation;
        Collider.PublishPreparedExplicitBodyPose(moment, poseChanged);
        RefreshStaticColliderAfterExplicitPoseChange();
        Context.RecordMotionChange(this);
    }

    private Fixed64? PrepareExplicitBodyPose(Vector2d position, Fixed64 rotation, string parameterName, string message)
    {
        ChronicleGuard.ThrowIfTrue(!Collider.TryPrepareBodyPose(position, rotation), parameterName, message);
        return Active && Collider is LSCompoundCollider2D compound && Mass > Fixed64.Zero
            ? compound.PrepareMoment(Mass, _centerOfMassOffsetExplicit ? _localCenterOfMassOffset : null)
            : null;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RefreshStaticColliderAfterExplicitPoseChange()
    {
        if (Active && IsStatic && Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh2DColliderPartition(Collider);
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

    private void RefreshPartitionMobility()
    {
        if (!Active || Collider.Id < 0 || !ReferenceEquals(Collider.Body, this))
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
        Collider.RebuildRuntimeShapeOnly();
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

    // Linear locks constrain the pivot. The authored origin still follows
    // its arm when turning, even when both translation axes are locked.
    private Vector2d ResolveMotionPosition(
        Vector2d origin, Vector2d travel, Fixed64 startRotation, Fixed64 endRotation)
    {
        Vector2d pivot = MotionPivot;
        endRotation = CanonicalizeRotation(endRotation);
        if (pivot == Vector2d.Zero || startRotation == endRotation)
            return AddPositionDisplacement(origin, travel);

        // Origin + travel + (R(start) - R(end)) * pivot. Combining the
        // matrix terms keeps the arm exact even if travel is MinValue or
        // the world COM cannot be represented. Round the final origin once.
        Fixed64 cos = FixedMath.Cos(startRotation) - FixedMath.Cos(endRotation);
        Fixed64 sin = FixedMath.Sin(startRotation) - FixedMath.Sin(endRotation);
        return new Vector2d(
            Coordinate(origin.X, travel.X, cos, -sin),
            Coordinate(origin.Y, travel.Y, sin, cos));

        Fixed64 Coordinate(Fixed64 position, Fixed64 displacement, Fixed64 x, Fixed64 y)
        {
            // Q64 numerator. Each trig difference is at most two, so
            // both products and both translations sum to under 2^99 raw.
            Signed192 translation = WideArithmetic.AddSigned192(
                Fixed64.GetExactRawProduct(position, Fixed64.One),
                Fixed64.GetExactRawProduct(displacement, Fixed64.One));
            Signed192 arm = WideArithmetic.AddSigned192(
                Fixed64.GetExactRawProduct(pivot.X, x),
                Fixed64.GetExactRawProduct(pivot.Y, y));
            if (!Fixed64.TryGetSignedRawRatio(WideArithmetic.AddSigned192(translation, arm),
                    Signed192.Raw(Fixed64.One), out Fixed64 result))
                throw new OverflowException("The rotating body's origin is outside the representable coordinate domain.");
            return result;
        }
    }

    // Callers project frozen axes first; numeric exhaustion is not a physical wall.
    internal static Vector2d AddPositionDisplacement(Vector2d start, Vector2d displacement)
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

    private void RefreshLinearSpeed() =>
        _linearVelocity = ResolveLinearVelocity(_linearVelocity, out _linearSpeed);

    private Vector2d ResolveLinearVelocity(Vector2d velocity, out Fixed64 speed)
    {
        Fixed64 limit = Context.Environment.MaxSpeed;
        if (ExceedsSpeedLimit(velocity, limit))
            velocity = LimitLinearVelocity(velocity, limit);

        // Keep the existing planar speed and sleep thresholds. Rounded
        // magnitude can read just above a representable limit.
        speed = FixedMath.Min(velocity.Magnitude, limit);
        if (speed <= Fixed64.Epsilon)
        {
            speed = Fixed64.Zero;
            return Vector2d.Zero;
        }

        return velocity;
    }

    // MaxValue keeps the full representable component range, as in 3D.
    internal static bool ExceedsSpeedLimit(Vector2d velocity, Fixed64 limit) =>
        limit != Fixed64.MaxValue && Vector2d.CompareMagnitudeSquared(velocity, new Vector2d(limit, Fixed64.Zero)) > 0;

    private static Vector2d LimitLinearVelocity(Vector2d velocity, Fixed64 limit)
    {
        // Two raw squares sum to at most 2^127. The outward length fits
        // one unsigned word even when it exceeds the Fixed64 range.
        Signed192 x = Signed192.Raw(velocity.X), y = Signed192.Raw(velocity.Y);
        Signed320 squared = WideGeometry.GetSquaredMagnitude(x, y, default, out _, out _, out _);
        Signed192 length = WideArithmetic.GetFloorSquareRoot(squared, out Signed192 remainder);
        if (!remainder.IsZero)
            length = WideArithmetic.AddSigned192(length, Signed192.Signed(1));

        // Round only the final components. If they land outside the disk,
        // retreat one raw radius unit, more than their combined rounding
        // error (sqrt(2)/2). The resulting velocity survives a second refresh.
        Vector2d result = Scale(limit);
        return ExceedsSpeedLimit(result, limit) ? Scale(limit - Fixed64.MinIncrement) : result;

        Vector2d Scale(Fixed64 radius) => new(
            Fixed64.GetSignedRawRatio(WideArithmetic.MultiplySigned192(x, Signed192.Raw(radius)), length),
            Fixed64.GetSignedRawRatio(WideArithmetic.MultiplySigned192(y, Signed192.Raw(radius)), length));
    }

    private void RefreshAngularSpeed() =>
        _angularVelocity = ResolveAngularVelocity(_angularVelocity, out _angularSpeed);

    private Fixed64 ResolveAngularVelocity(Fixed64 velocity, out Fixed64 speed)
    {
        Fixed64 limit = Context.Environment.MaxSpeed;
        speed = FixedMath.Min(velocity.Abs(), limit);
        if (speed <= Fixed64.Epsilon)
        {
            speed = Fixed64.Zero;
            return Fixed64.Zero;
        }
        if (limit == Fixed64.MaxValue)
            return velocity;
        return FixedMath.Clamp(velocity, -limit, limit);
    }

    internal void RefreshMassPropertiesFromColliderShape(Fixed64? preparedMoment = null)
    {
        if (!_centerOfMassOffsetExplicit)
            _localCenterOfMassOffset = Collider.CalculateLocalCenterOfMassOffset();

        if (preparedMoment is Fixed64 moment)
            PublishMomentOfInertia(moment);
        else
            RefreshMomentOfInertia(_mass, _localCenterOfMassOffset);
    }

    private void RefreshMomentOfInertia(Fixed64 mass, Vector2d centerOfMass)
    {
        Fixed64 inertia = mass > Fixed64.Zero
            ? Collider.CalculateMomentOfInertia(mass, centerOfMass)
            : Fixed64.Zero;
        PublishMomentOfInertia(inertia);
    }

    private void PublishMomentOfInertia(Fixed64 inertia)
    {
        Fixed64 inverseInertia = inertia > Fixed64.Zero
            ? Fixed64.One / inertia
            : Fixed64.Zero;
        _momentOfInertia = inertia;
        _inverseMomentOfInertia = inverseInertia;
    }

}
