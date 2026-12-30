//=======================================================================
// SolidBody.Serialization.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler;
using Chronicler.Timing;
using FixedMathSharp;
using Gravitas.Colliders;
using AttachmentRecording = Gravitas.ColliderAttachmentRecording<FixedMathSharp.Vector3d, Gravitas.Colliders.LSCollider>;

namespace Gravitas;

/// <content>Records spatial body state and rebuilds its dependent state after loading.</content>
public partial class SolidBody
{
    /// <summary>Records or restores deterministic body state through Chronicler.</summary>
    /// <param name="chronicler">Active recording pass. A reading pass populates the existing instance.</param>
    /// <exception cref="System.ArgumentException">Unsupported 3D freeze axis bits, inconsistent recorded motion, or a ground probe radius above 4,096 world units.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">A recorded dissipation coefficient is negative or the linear drag mode is unsupported.</exception>
    /// <exception cref="System.InvalidOperationException">The body schema is missing or unsupported, or recorded grounding timing is invalid.</exception>
    /// <remarks>
    /// Reading populates this body and refreshes derived state using its existing host binding.
    /// The host supplies registered attachment shells with matching identities and typed links to retained overlap targets.
    /// </remarks>
    public void RecordData(IChronicler chronicler)
    {
        // Validate timing before publishing any body fields. Numeric coercion must not
        // silently admit an obsolete narrow-frame snapshot in one transport only.
        int bodySchemaVersion = 1;
        RecordValues.Look(chronicler, ref bodySchemaVersion, "BodySchemaVersion", 0);
        if (chronicler.Mode == SerializationMode.Loading)
            ChronicleGuard.ThrowIfTrue(bodySchemaVersion != 1, nameof(SolidBody),
                "The body schema is missing or unsupported.");
        AttachmentRecording.Checkpoint[]? attachmentCheckpoints = AttachmentRecording.Record(chronicler,
            Context, Collider, _attachments, Context.Physics.ColliderRegistry, BodyColliderAttachment3D.ValidateGeometry);
        long lastGroundCheckFrame = _lastGroundCheckFrame;
        RecordValues.Look(chronicler, ref lastGroundCheckFrame, "LastGroundCheckFrame", -1L);
        if (chronicler.Mode == SerializationMode.Loading)
            ChronicleGuard.ThrowIfTrue(lastGroundCheckFrame < -1, nameof(SolidBody),
                "The grounding frame must be nonnegative or the unset value -1.");

        RecordGroundingSkip(chronicler, out Fixed64 pendingSkip, out ChronicleTimestamp skipDeadline);

        Fixed64 linearDrag = _linearDragCoefficient;
        Fixed64 angularDrag = _angularDragCoefficient;
        Fixed64 dampingScale = _angularDampingScale;
        LinearDragMode linearDragMode = _linearDragMode;
        Fixed64 quadraticDrag = _quadraticDragCoefficient;
        RecordValues.Look(chronicler, ref linearDrag, nameof(LinearDragCoefficient), Fixed64.Zero);
        RecordValues.Look(chronicler, ref angularDrag, nameof(AngularDragCoefficient), Fixed64.Zero);
        RecordValues.Look(chronicler, ref dampingScale, nameof(AngularDampingScale), Fixed64.One);
        RecordValues.Look(chronicler, ref linearDragMode, nameof(LinearDragMode), LinearDragMode.Empirical);
        RecordValues.Look(chronicler, ref quadraticDrag, nameof(QuadraticDragCoefficient), Fixed64.Zero);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            PhysicsEnvironment.ValidateDissipationCoefficient(linearDrag, nameof(LinearDragCoefficient));
            PhysicsEnvironment.ValidateDissipationCoefficient(angularDrag, nameof(AngularDragCoefficient));
            PhysicsEnvironment.ValidateDissipationCoefficient(dampingScale, nameof(AngularDampingScale));
            QuadraticDragMath.ValidateMode(linearDragMode, nameof(LinearDragMode));
            PhysicsEnvironment.ValidateDissipationCoefficient(quadraticDrag, nameof(QuadraticDragCoefficient));
        }

        GroundingMode groundingMode = GroundingMode;
        GroundProbeMode groundProbeMode = GroundProbeMode;
        Fixed64 groundProbeRadius = GroundProbeRadius;
        Fixed64 groundMinNormalDot = GroundMinNormalDot;
        RecordValues.Look(chronicler, ref groundMinNormalDot, "GroundMinNormalDot", Fixed64.Half);
        if (chronicler.Mode == SerializationMode.Loading)
            ValidateGroundMinNormalDot(groundMinNormalDot);
        bool active = Active;
        BodyFreezeAxes3D freezeAxes = FreezeAxes;
        PhysicsMobilityType motionType = MotionType;
        Fixed64 gravityScale = GravityScale;
        ContinuousCollisionMode continuousCollisionMode = ContinuousCollisionMode;

        RecordValues.Look(chronicler, ref active, "Active");
        RecordValues.Look(chronicler, ref freezeAxes, "FreezeAxes", BodyFreezeAxes3D.None);
        RecordValues.Look(chronicler, ref motionType, "MotionType", PhysicsMobilityType.Dynamic);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            PreflightLoadedMotionType(motionType);
            ChronicleGuard.ThrowIfArgument(
                (freezeAxes & ~BodyFreezeAxes3D.All) != BodyFreezeAxes3D.None,
                nameof(freezeAxes),
                "Unsupported 3D freeze axis bits.");
        }

        RecordMotionState(chronicler);
        RecordValues.Look(chronicler, ref Debug, "Debug");
        RecordValues.Look(chronicler, ref GroundOriginOffset, "GroundOriginOffset");
        RecordValues.Look(chronicler, ref GroundedDistanceRay, "GroundedDistanceRay");
        RecordValues.Look(chronicler, ref GroundDownDistanceOnAir, "GroundDownDistanceOnAir");
        RecordValues.Look(chronicler, ref groundingMode, "GroundingMode", GroundingMode.Automatic);
        RecordValues.Look(chronicler, ref groundProbeMode, "GroundProbeMode", GroundProbeMode.Auto);
        RecordValues.Look(chronicler, ref groundProbeRadius, "GroundProbeRadius");
        if (chronicler.Mode == SerializationMode.Loading)
            ChronicleGuard.ThrowIfArgument(groundProbeRadius > ColliderGeometryPolicy.MaximumGeometryReach,
                nameof(GroundProbeRadius), "Ground probe radius must not exceed 4,096 world units.");
        RecordValues.Look(chronicler, ref _groundNormal, "GroundNormal");
        RecordValues.Look(chronicler, ref _hitPlatformPosition, "HitPlatformPosition");
        RecordValues.Look(chronicler, ref _hitPoint, "HitPoint");
        RecordValues.Look(chronicler, ref _hasHitPoint, "HasHitPoint");
        RecordValues.Look(chronicler, ref _isGrounded, "IsGrounded");
        RecordValues.Look(chronicler, ref _pendingAirborneSnap, "PendingAirborneSnap", false);
        RecordValues.Look(chronicler, ref _wasGrounded, "WasGrounded");
        RecordValues.Look(chronicler, ref _groundedTransitionCapturedForStep, "GroundedTransitionCapturedForStep", false);
        RecordValues.Look(chronicler, ref _lastGroundedPosition, "LastGroundedPosition");
        RecordValues.Look(chronicler, ref _deltaTorque, "DeltaTorque");
        RecordValues.Look(chronicler, ref _localCenterOfMassOffset, "LocalCenterOfMassOffset");
        RecordValues.Look(chronicler, ref _centerOfMassOffsetExplicit, "CenterOfMassOffsetExplicit", false);
        RecordValues.Look(chronicler, ref gravityScale, "GravityScale", Fixed64.One);
        RecordValues.Look(chronicler, ref _isSleeping, "IsSleeping");
        RecordValues.Look(chronicler, ref _sleepFrameCount, "SleepFrameCount");
        RecordValues.Look(chronicler, ref _sleepEnabled, "SleepEnabled", true);
        RecordValues.Look(chronicler, ref _sleepFrameThreshold, "SleepFrameThreshold", 16);
        RecordValues.Look(chronicler, ref _sleepLinearSpeedThreshold, "SleepLinearSpeedThreshold", (Fixed64)0.001f);
        RecordValues.Look(chronicler, ref _sleepAngularSpeedThreshold, "SleepAngularSpeedThreshold", (Fixed64)0.001f);
        RecordValues.Look(chronicler, ref continuousCollisionMode, "ContinuousCollisionMode", ContinuousCollisionMode.Inherit);
        RecordValues.Look(chronicler, ref _linearAccelerationStore, "LinearAccelerationStore");
        RecordValues.Look(chronicler, ref _deltaAcceleration, "DeltaAcceleration");
        RecordValues.Look(chronicler, ref _linearAcceleration, "LinearAcceleration");
        RecordValues.Look(chronicler, ref _angularAccelerationStore, "AngularAccelerationStore");
        RecordValues.Look(chronicler, ref _angularAcceleration, "AngularAcceleration");
        RecordValues.Look(chronicler, ref _normalForce, "NormalForce");
        // Restore backing state without the public setter's host-mutation wake policy.
        RecordValues.Look(chronicler, ref _mass, "Mass");

        if (chronicler.Mode == SerializationMode.Loading)
        {
            _linearDragCoefficient = linearDrag;
            _angularDragCoefficient = angularDrag;
            _angularDampingScale = dampingScale;
            _linearDragMode = linearDragMode;
            _quadraticDragCoefficient = quadraticDrag;
            ApplyLoadedMotionType(motionType);
            ContinuousCollisionMode = continuousCollisionMode;
            // Schema 1 already restored zero poses as identity.
            _rotation = _rotation == FixedQuaternion.Zero ? FixedQuaternion.Identity : _rotation.Normalized;
            _freezeAxes = freezeAxes;
            GroundingMode = groundingMode;
            GroundProbeMode = groundProbeMode;
            GroundProbeRadius = groundProbeRadius;
            _lastGroundCheckFrame = lastGroundCheckFrame;
            // Restore the validated policy without waking or invalidating saved probe timing.
            _groundMinNormalDot = groundMinNormalDot;
            GravityScale = gravityScale;
            _hitPlatform = null;
            _groundSupport = default;
            _groundSupportVersion = 0;
        }

        Collider.RecordData(chronicler);

        if (chronicler.Mode == SerializationMode.Loading)
        {
            SetGroundingSkip(pendingSkip, skipDeadline);
            ApplyLoadedState();
            AttachmentRecording.Apply(_attachments, attachmentCheckpoints);
            if (!active || Collider.Id < 0)
                Deactivate();
            _groundingStateVersion++;
        }
    }

    private void RecordMotionState(IChronicler chronicler)
    {
        Vector2d position = _position2dUnmarked;
        Fixed64 height = _heightPosUnmarked;
        Vector3d lastPosition = _lastPosition;
        FixedQuaternion rotation = _rotation;
        Vector3d linearVelocity = _linearVelocity;
        Fixed64 linearSpeed = _linearSpeed;
        Vector3d angularVelocity = _angularVelocity;
        Fixed64 angularSpeed = _angularSpeed;
        Vector3d linearDirection = LinearDirection;
        Vector3d angularDirection = _angularDirection;
        RecordValues.Look(chronicler, ref position, "Position2d");
        RecordValues.Look(chronicler, ref height, "HeightPos");
        RecordValues.Look(chronicler, ref lastPosition, "LastPosition");
        RecordValues.Look(chronicler, ref linearVelocity, "LinearVelocity");
        RecordValues.Look(chronicler, ref linearSpeed, "LinearSpeed");
        RecordValues.Look(chronicler, ref angularVelocity, "AngularVelocity");
        RecordValues.Look(chronicler, ref angularSpeed, "AngularSpeed");
        RecordValues.Look(chronicler, ref linearDirection, "LinearDirection");
        RecordValues.Look(chronicler, ref angularDirection, "AngularDirection");
        RecordValues.Look(chronicler, ref rotation, "Rotation");

        if (chronicler.Mode != SerializationMode.Loading)
            return;

        ValidateVelocity(linearVelocity, linearSpeed, ref linearDirection);
        ValidateVelocity(angularVelocity, angularSpeed, ref angularDirection);

        _position2dUnmarked = position;
        _heightPosUnmarked = height;
        _lastPosition = lastPosition;
        _rotation = rotation;
        _linearVelocity = linearVelocity;
        _linearSpeed = linearSpeed;
        _angularVelocity = angularVelocity;
        _angularSpeed = angularSpeed;
        _restingLinearDirection = linearDirection;
        _angularDirection = angularDirection;
    }

    private static void ValidateVelocity(Vector3d velocity, Fixed64 speed, ref Vector3d direction)
    {
        ChronicleGuard.ThrowIfArgument(speed < Fixed64.Zero, nameof(speed), "Recorded speed cannot be negative.");
        if (velocity == Vector3d.Zero)
        {
            // Rest retains the last direction, even though speed is zero.
            ChronicleGuard.ThrowIfArgument(speed != Fixed64.Zero, nameof(speed), "Resting velocity requires zero speed.");
            return;
        }

        if (speed != Fixed64.Zero && speed != velocity.Magnitude)
            ValidateCappedSpeed(velocity, speed);

        Vector3d expected = velocity.Normalized;
        ChronicleGuard.ThrowIfArgument(direction != Vector3d.Zero && direction != expected,
            nameof(direction), "Recorded direction must agree with moving velocity.");
        direction = expected;
    }

    private static void ValidateCappedSpeed(Vector3d velocity, Fixed64 speed)
    {
        // A spatial cap stores the limit and rounds each component of
        // normalized velocity times the limit. FixedMathSharp accepts unit
        // vectors within Epsilon on squared length. Epsilon bounds their
        // length error too. Allow one raw unit for component rounding
        // (sqrt(3)/2) and one for the outward length below.
        Fixed64 tolerance = speed * Fixed64.Epsilon + Fixed64.MinIncrement * 2;
        if (!velocity.TryGetMagnitudeCeiling(out Fixed64 length))
        {
            // A diagonal can exceed MaxValue. Halving all three components
            // guarantees a representable length (sqrt(3) / 2 < 1). Allow
            // another raw unit each for scaling the vector and the limit.
            (velocity * Fixed64.Half).TryGetMagnitudeCeiling(out length);
            speed *= Fixed64.Half;
            tolerance = tolerance * Fixed64.Half + Fixed64.MinIncrement * 2;
        }
        ChronicleGuard.ThrowIfArgument(FixedMath.Abs(length - speed) > tolerance,
            nameof(speed), "Recorded speed is inconsistent with spatial velocity.");
    }

    private void RecordGroundingSkip(IChronicler chronicler, out Fixed64 pendingSkip, out ChronicleTimestamp skipDeadline)
    {
        // v3.0.0 only stored a flag. Missing timing fields restore with no skip.
        GetGroundingSkip(out pendingSkip, out skipDeadline);
        long deadlineSeconds = skipDeadline.WholeSeconds;
        uint deadlineFraction = skipDeadline.FractionalSecond;
        RecordValues.Look(chronicler, ref pendingSkip, "PendingGroundingSkipDuration", Fixed64.Zero);
        RecordValues.Look(chronicler, ref deadlineSeconds, "GroundingSkipDeadlineSeconds", 0L);
        RecordValues.Look(chronicler, ref deadlineFraction, "GroundingSkipDeadlineFraction", 0u);
        if (chronicler.Mode != SerializationMode.Loading)
            return;

        ChronicleGuard.ThrowIfTrue(pendingSkip < Fixed64.Zero || deadlineSeconds < 0,
            nameof(SolidBody), "Grounding skip timing must be nonnegative.");
        skipDeadline = new ChronicleTimestamp(deadlineSeconds, deadlineFraction);
        ChronicleGuard.ThrowIfTrue(pendingSkip != Fixed64.Zero && skipDeadline != ChronicleTimestamp.Zero,
            nameof(SolidBody), "A grounding skip cannot be both pending and started.");
    }

    private void ApplyLoadedState()
    {
        DiscardContinuousCollisionHandoff();
        InvalidateContinuousCollisionTrajectory();
        SetPositionTransformWorldPosition(Position3d);
        SetRotationTransformWorldRotation(Rotation);

        _positionMutated = false;
        _positionChangedBuffer = false;
        _rotationMutated = false;
        _rotationChangedBuffer = false;
        _settingVisualsCounter = 0;
        _rotationSpeed = DefaultRotationSpeed;
        _rotationInterpoleSpeed = Fixed64.Zero;
        _visualPosition = Position3d;
        _lastVisualPosition = Position3d;
        _visualRotation = Rotation;
        _lastVisualRotation = Rotation;

        if (Collider.HasHostBinding)
            RefreshMassPropertiesFromColliderShape();
        // Velocity constraints refresh derived motion. Retain the acceleration
        // measured in the saved step instead of measuring the population itself.
        Vector3d linearAcceleration = ProjectLinearMotion(_linearAcceleration);
        Vector3d angularAcceleration = ProjectAngularMotion(_angularAcceleration);
        ApplyFreezeConstraintsToMotion(restoring: true);
        _linearAcceleration = linearAcceleration;
        _angularAcceleration = angularAcceleration;

        if (Active)
        {
            InvalidateMassDependentSolverState();
            Collider.Simulate();
            RefreshPartitionAwakeState();
        }
    }

}
