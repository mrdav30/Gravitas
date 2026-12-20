//=======================================================================
// SolidBody2D.Serialization.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler;
using FixedMathSharp;
using Gravitas.Colliders;
using AttachmentRecording = Gravitas.ColliderAttachmentRecording<FixedMathSharp.Vector2d, Gravitas.Colliders.LSCollider2D>;

namespace Gravitas;

/// <content>Records planar body state and rebuilds its dependent state after loading.</content>
public sealed partial class SolidBody2D
{
    /// <summary>Records or restores deterministic body state through Chronicler.</summary>
    /// <param name="chronicler">Active recording pass. A reading pass populates the existing instance.</param>
    /// <exception cref="System.ArgumentException">Unsupported 2D freeze axis bits, inconsistent recorded motion, or a ground probe radius above 4,096 world units.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">A recorded dissipation coefficient or depth is negative, or the linear drag mode is unsupported.</exception>
    /// <remarks>
    /// Reading populates this body and refreshes derived state using its existing host binding.
    /// The host supplies registered attachment shells with matching identities and typed links to retained overlap targets.
    /// </remarks>
    public void RecordData(IChronicler chronicler)
    {
        AttachmentRecording.Checkpoint[]? attachmentCheckpoints = AttachmentRecording.Record(chronicler,
            Context, Collider, _attachments, Context.Physics2D.AttachmentRegistry, BodyColliderAttachment2D.ValidateGeometry);
        bool active = Active;
        BodyFreezeAxes2D freezeAxes = FreezeAxes;
        PhysicsMobilityType motionType = MotionType;
        Fixed64 mass = Mass;
        Fixed64 linearDrag = _linearDragCoefficient;
        Fixed64 angularDrag = _angularDragCoefficient;
        Fixed64 dampingScale = _angularDampingScale;
        LinearDragMode linearDragMode = _linearDragMode;
        Fixed64 quadraticDrag = _quadraticDragCoefficient;
        Fixed64 dragDepth = _quadraticDragReferenceDepth;
        RecordValues.Look(chronicler, ref linearDrag, nameof(LinearDragCoefficient), Fixed64.Zero);
        RecordValues.Look(chronicler, ref angularDrag, nameof(AngularDragCoefficient), Fixed64.Zero);
        RecordValues.Look(chronicler, ref dampingScale, nameof(AngularDampingScale), Fixed64.Zero);
        RecordValues.Look(chronicler, ref linearDragMode, nameof(LinearDragMode), LinearDragMode.Empirical);
        RecordValues.Look(chronicler, ref quadraticDrag, nameof(QuadraticDragCoefficient), Fixed64.Zero);
        RecordValues.Look(chronicler, ref dragDepth, nameof(QuadraticDragReferenceDepth), Fixed64.Zero);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            PhysicsEnvironment.ValidateDissipationCoefficient(linearDrag, nameof(LinearDragCoefficient));
            PhysicsEnvironment.ValidateDissipationCoefficient(angularDrag, nameof(AngularDragCoefficient));
            PhysicsEnvironment.ValidateDissipationCoefficient(dampingScale, nameof(AngularDampingScale));
            QuadraticDragMath.ValidateMode(linearDragMode, nameof(LinearDragMode));
            PhysicsEnvironment.ValidateDissipationCoefficient(quadraticDrag, nameof(QuadraticDragCoefficient));
            ValidateQuadraticDragDepth(dragDepth, nameof(QuadraticDragReferenceDepth));
        }
        Vector2d gravity = Gravity;
        Fixed64 gravityScale = GravityScale;
        bool sleepEnabled = SleepEnabled;
        int sleepFrameThreshold = SleepFrameThreshold;
        Fixed64 sleepLinearSpeedThreshold = SleepLinearSpeedThreshold;
        Fixed64 sleepAngularSpeedThreshold = SleepAngularSpeedThreshold;
        GroundingMode groundingMode = GroundingMode;
        GroundProbeMode2D groundProbeMode = GroundProbeMode;
        bool useGravityDerivedGroundUpDirection = UseGravityDerivedGroundUpDirection;
        Vector2d groundUpDirection = GroundUpDirection;
        Fixed64 groundProbeRadius = GroundProbeRadius;
        Fixed64 groundedDistanceRay = GroundedDistanceRay;
        Fixed64 groundDownDistanceOnAir = GroundDownDistanceOnAir;
        Fixed64 groundMinNormalDot = GroundMinNormalDot;
        RecordValues.Look(chronicler, ref groundMinNormalDot, "GroundMinNormalDot", Fixed64.Half);
        if (chronicler.Mode == SerializationMode.Loading)
            ValidateGroundMinNormalDot(groundMinNormalDot);
        ContinuousCollisionMode continuousCollisionMode = ContinuousCollisionMode;

        RecordValues.Look(chronicler, ref active, "Active", false);
        RecordValues.Look(chronicler, ref freezeAxes, "FreezeAxes", BodyFreezeAxes2D.None);
        RecordValues.Look(chronicler, ref motionType, "MotionType", PhysicsMobilityType.Dynamic);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            PreflightLoadedMotionType(motionType);
            ChronicleGuard.ThrowIfArgument(
                (freezeAxes & ~BodyFreezeAxes2D.All) != BodyFreezeAxes2D.None,
                nameof(freezeAxes),
                "Unsupported 2D freeze axis bits.");
        }

        RecordVelocityState(chronicler);
        RecordValues.Look(chronicler, ref _position, "Position");
        RecordValues.Look(chronicler, ref _rotation, "Rotation");
        RecordValues.Look(chronicler, ref _localCenterOfMassOffset, "LocalCenterOfMassOffset");
        RecordValues.Look(chronicler, ref _centerOfMassOffsetExplicit, "CenterOfMassOffsetExplicit", false);
        RecordValues.Look(chronicler, ref _linearAccelerationStore, "LinearAccelerationStore");
        RecordValues.Look(chronicler, ref _deltaAcceleration, "DeltaAcceleration");
        RecordValues.Look(chronicler, ref _angularAccelerationStore, "AngularAccelerationStore");
        RecordValues.Look(chronicler, ref _deltaAngularAcceleration, "DeltaAngularAcceleration");
        RecordValues.Look(chronicler, ref _isSleeping, "IsSleeping");
        RecordValues.Look(chronicler, ref _sleepFrameCount, "SleepFrameCount");
        RecordValues.Look(chronicler, ref mass, "Mass");
        RecordValues.Look(chronicler, ref gravity, "Gravity", Vector2d.Zero);
        RecordValues.Look(chronicler, ref gravityScale, "GravityScale", Fixed64.One);
        RecordValues.Look(chronicler, ref sleepEnabled, "SleepEnabled", true);
        RecordValues.Look(chronicler, ref sleepFrameThreshold, "SleepFrameThreshold", 16);
        RecordValues.Look(chronicler, ref sleepLinearSpeedThreshold, "SleepLinearSpeedThreshold", (Fixed64)0.001f);
        RecordValues.Look(chronicler, ref sleepAngularSpeedThreshold, "SleepAngularSpeedThreshold", (Fixed64)0.001f);
        RecordValues.Look(chronicler, ref groundingMode, "GroundingMode", GroundingMode.Automatic);
        RecordValues.Look(chronicler, ref groundProbeMode, "GroundProbeMode", GroundProbeMode2D.Auto);
        RecordValues.Look(chronicler, ref useGravityDerivedGroundUpDirection, "UseGravityDerivedGroundUpDirection", true);
        RecordValues.Look(chronicler, ref groundUpDirection, "GroundUpDirection", Vector2d.Forward);
        RecordValues.Look(chronicler, ref groundProbeRadius, "GroundProbeRadius");
        if (chronicler.Mode == SerializationMode.Loading)
            ChronicleGuard.ThrowIfArgument(groundProbeRadius > ColliderGeometryPolicy.MaximumGeometryReach,
                nameof(GroundProbeRadius), "Ground probe radius must not exceed 4,096 world units.");
        RecordValues.Look(chronicler, ref groundedDistanceRay, "GroundedDistanceRay", Fixed64.Half);
        RecordValues.Look(chronicler, ref groundDownDistanceOnAir, "GroundDownDistanceOnAir", Fixed64.Half);
        RecordValues.Look(chronicler, ref _isGrounded, "IsGrounded");
        RecordValues.Look(chronicler, ref _wasGrounded, "WasGrounded");
        RecordValues.Look(chronicler, ref _groundedTransitionCapturedForStep, "GroundedTransitionCapturedForStep", false);
        RecordValues.Look(chronicler, ref _groundNormal, "GroundNormal");
        RecordValues.Look(chronicler, ref _hasGroundPoint, "HasGroundPoint");
        RecordValues.Look(chronicler, ref _groundPoint, "GroundPoint");
        RecordValues.Look(chronicler, ref _lastGroundedPosition, "LastGroundedPosition");
        RecordValues.Look(chronicler, ref continuousCollisionMode, "ContinuousCollisionMode", ContinuousCollisionMode.Inherit);

        if (chronicler.Mode == SerializationMode.Loading)
        {
            ApplyLoadedMotionType(motionType);
            DiscardContinuousCollisionHandoff();
            InvalidateContinuousCollisionFrame();
            ContinuousCollisionMode = continuousCollisionMode;
            _rotation = CanonicalizeRotation(_rotation);
            _freezeAxes = freezeAxes;
            // Restore saved sleep/motion; the public setter is a waking host mutation.
            _mass = mass;
            _linearDragCoefficient = linearDrag;
            _linearDragMode = linearDragMode;
            _quadraticDragCoefficient = quadraticDrag;
            _quadraticDragReferenceDepth = dragDepth;
            _angularDragCoefficient = angularDrag;
            _angularDampingScale = dampingScale;
            // Restore policy without the public setters' cache/wake mutations.
            _gravity = gravity;
            GravityScale = gravityScale;
            SleepEnabled = sleepEnabled;
            SleepFrameThreshold = sleepFrameThreshold;
            SleepLinearSpeedThreshold = sleepLinearSpeedThreshold;
            SleepAngularSpeedThreshold = sleepAngularSpeedThreshold;
            _groundingMode = groundingMode;
            _groundProbeMode = groundProbeMode;
            _useGravityDerivedGroundUpDirection = useGravityDerivedGroundUpDirection;
            _groundUpDirection = groundUpDirection.MagnitudeSquared > Fixed64.Epsilon
                ? groundUpDirection.Normalized
                : DefaultGroundUpDirection;
            _groundProbeRadius = groundProbeRadius < Fixed64.Zero ? Fixed64.Zero : groundProbeRadius;
            GroundedDistanceRay = groundedDistanceRay;
            GroundDownDistanceOnAir = groundDownDistanceOnAir;
            _groundMinNormalDot = groundMinNormalDot;
            _groundNormal = _groundNormal.MagnitudeSquared > Fixed64.Epsilon
                ? _groundNormal.Normalized
                : Vector2d.Zero;
            _groundCollider = null;
            _groundColliderContactDependencyVersion = 0;
            _groundColliderLifetimeVersion = 0;
            _groundOwnContactDependencyVersion = 0;
            _lastGroundCheckFrame = -1;
            ClearGroundContactCandidate();
        }

        Collider.RecordData(chronicler);

        if (chronicler.Mode == SerializationMode.Loading)
        {
            RefreshMassPropertiesFromColliderShape();
            ApplyLoadedFreezeConstraintsToMotion();
            ApplyLoadedState();
            AttachmentRecording.Apply(_attachments, attachmentCheckpoints);
            if (Active)
            {
                InvalidateMassDependentSolverState();
                RefreshPartitionAwakeState();
            }
            if (!active || Collider.Id < 0)
                Deactivate();
            _groundingStateVersion++;
        }
    }

    private void RecordVelocityState(IChronicler chronicler)
    {
        Vector2d linearVelocity = _linearVelocity;
        Fixed64 linearSpeed = _linearSpeed;
        Fixed64 angularVelocity = _angularVelocity;
        Fixed64 angularSpeed = _angularSpeed;
        RecordValues.Look(chronicler, ref linearVelocity, "LinearVelocity");
        RecordValues.Look(chronicler, ref linearSpeed, "LinearSpeed");
        RecordValues.Look(chronicler, ref angularVelocity, "AngularVelocity");
        RecordValues.Look(chronicler, ref angularSpeed, "AngularSpeed");

        if (chronicler.Mode != SerializationMode.Loading)
            return;

        // Zero is the legacy missing-speed sentinel, rebuilt after projection.
        ChronicleGuard.ThrowIfArgument(
            linearSpeed != Fixed64.Zero && !MatchesLinearSpeed(linearVelocity, linearSpeed),
            nameof(LinearSpeed), "Recorded linear speed is inconsistent with planar velocity.");
        ChronicleGuard.ThrowIfArgument(
            angularSpeed != Fixed64.Zero && angularSpeed != angularVelocity.Abs(),
            nameof(AngularSpeed), "Recorded angular speed is inconsistent with yaw velocity.");

        _linearVelocity = linearVelocity;
        _linearSpeed = linearSpeed;
        _angularVelocity = angularVelocity;
        _angularSpeed = angularSpeed;
    }

    private static bool MatchesLinearSpeed(Vector2d velocity, Fixed64 speed)
    {
        // The rounded magnitude can exceed the historical cap even when
        // the exact vector lies inside its disk. Do not use today's cap.
        Fixed64 length = velocity.Magnitude;
        return speed == length
            || (speed > Fixed64.Zero && speed < length && !ExceedsSpeedLimit(velocity, speed));
    }

    private void ApplyLoadedState()
    {
        SetHostWorldPose(Agent.Transform, _position, _rotation);
        Collider.Rebuild();
    }

    private void ApplyLoadedFreezeConstraintsToMotion()
    {
        // Loading is not an integration step. A newly lowered limit must
        // act on the same combined drive as in the uninterrupted world.
        Vector2d savedVelocity = _linearVelocity;
        _linearVelocity = ProjectLinearMotion(_linearVelocity);
        _linearAccelerationStore = ProjectLinearMotion(_linearAccelerationStore);
        _deltaAcceleration = ProjectLinearMotion(_deltaAcceleration);
        if (_linearVelocity != savedVelocity || _linearSpeed == Fixed64.Zero)
            RefreshLinearSpeed();

        if (IsRotationFullyFrozen)
        {
            _angularVelocity = Fixed64.Zero;
            _angularAccelerationStore = Fixed64.Zero;
            _deltaAngularAcceleration = Fixed64.Zero;
            _angularSpeed = Fixed64.Zero;
            return;
        }

        if (_angularSpeed == Fixed64.Zero)
            RefreshAngularSpeed();
    }
}
