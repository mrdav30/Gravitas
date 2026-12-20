//=======================================================================
// SolidBody.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Hashing;
using Chronicler.Timing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;
using AttachmentRecording = Gravitas.ColliderAttachmentRecording<FixedMathSharp.Vector3d, Gravitas.Colliders.LSCollider>;

namespace Gravitas;

/// <content>Writes spatial body state and continuous collision trajectories to the replay hash.</content>
public partial class SolidBody
{
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode)
    {
        writer.WriteSection("body.3d", 11);
        writer.WriteInt32(_dynamicId);
        writer.WriteBool(Debug);
        writer.WriteBool(Active);
        writer.WriteEnum(_freezeAxes);
        writer.WriteEnum(_motionType);
        writer.WriteVector2d(_position2dUnmarked);
        writer.WriteFixed64(_heightPosUnmarked);
        writer.WriteVector3d(_lastPosition);
        writer.WriteFixed64(GroundOriginOffset);
        writer.WriteFixed64(GroundedDistanceRay);
        writer.WriteFixed64(GroundDownDistanceOnAir);
        writer.WriteEnum(GroundingMode);
        writer.WriteEnum(GroundProbeMode);
        writer.WriteFixed64(GroundProbeRadius);
        writer.WriteFixed64(GroundMinNormalDot);
        GetGroundingSkip(out Fixed64 pendingSkip, out ChronicleTimestamp skipDeadline);
        bool skipActive = pendingSkip != Fixed64.Zero || skipDeadline != ChronicleTimestamp.Zero;
        writer.WriteBool(skipActive);
        if (skipActive)
        {
            // Keep the existing layout for bodies with no pending or active skip.
            writer.WriteSection("body.3d.grounding-skip", 1);
            writer.WriteFixed64(pendingSkip);
            writer.WriteInt64(skipDeadline.WholeSeconds);
            writer.WriteUInt32(skipDeadline.FractionalSecond);
        }
        writer.WriteInt64(_lastGroundCheckFrame);
        writer.WriteVector3d(_groundNormal);
        writer.WriteVector3d(_hitPlatformPosition);
        writer.WriteVector3d(_hitPoint);
        writer.WriteBool(_hasHitPoint);
        writer.WriteBool(_isGrounded);
        writer.WriteBool(_pendingAirborneSnap);
        writer.WriteBool(_wasGrounded);
        writer.WriteBool(_groundedTransitionCapturedForStep);
        writer.WriteVector3d(_lastGroundedPosition);
        writer.WriteQuaternion(_rotation);
        writer.WriteVector3d(_linearVelocity);
        writer.WriteVector3d(_linearDirection);
        writer.WriteVector3d(_angularVelocity);
        writer.WriteVector3d(_angularDirection);
        writer.WriteVector3d(_deltaTorque);
        writer.WriteVector3d(_localCenterOfMassOffset);
        writer.WriteBool(_centerOfMassOffsetExplicit);
        writer.WriteFixed64(_gravityScale);
        writer.WriteBool(_isSleeping);
        writer.WriteInt32(_sleepFrameCount);
        writer.WriteBool(_sleepEnabled);
        writer.WriteInt32(_sleepFrameThreshold);
        writer.WriteFixed64(_sleepLinearSpeedThreshold);
        writer.WriteFixed64(_sleepAngularSpeedThreshold);
        writer.WriteEnum(_continuousCollisionMode);
        writer.WriteFixed64(_linearSpeed);
        writer.WriteVector3d(_linearAccelerationStore);
        writer.WriteVector3d(_deltaAcceleration);
        writer.WriteVector3d(_linearAcceleration);
        writer.WriteFixed64(_angularSpeed);
        writer.WriteVector3d(_angularAccelerationStore);
        writer.WriteVector3d(_angularAcceleration);
        writer.WriteFixed64(LinearDragCoefficient);
        writer.WriteEnum(_linearDragMode);
        writer.WriteFixed64(_quadraticDragCoefficient);
        writer.WriteFixed64(AngularDragCoefficient);
        writer.WriteFixed64(AngularDampingScale);
        writer.WriteVector3d(_normalForce);
        writer.WriteFixed64(Mass);
        AttachmentRecording.ContributeReplayHash(ref writer, _attachments, "body.3d.collider-attachments",
            static (ref ChronicleHashWriter target, Vector3d vector) => target.WriteVector3d(vector));

        writer.WriteSection("body.3d.ccd-authoritative", 4);
        writer.WriteBool(_continuousCollisionHandoffPending);
        if (_continuousCollisionHandoffPending)
        {
            writer.WriteInt64(_continuousCollisionHandoffToken);
            writer.WriteFixed64(_continuousCollisionHandoffRemainingTime);
            writer.WriteInt32(_continuousCollisionHandoffIgnoredCollider3D?.ReplayOrdinal ?? -1);
            writer.WriteInt32(_continuousCollisionHandoffIgnoredCollider2D?.ReplayOrdinal ?? -1);
            WriteContinuousCollisionTrajectory(ref writer);
        }

        if (mode != GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            return;

        writer.WriteSection("body.3d.solver-caches", 4);
        writer.WriteInt64(_continuousCollisionFrameToken);
        writer.WriteVector3d(_continuousCollisionAngularVelocityStepStart);
        WriteContinuousCollisionTrajectory(ref writer);
        writer.WriteInt64(_continuousCollisionHandoffToken);
        writer.WriteFixed64(_continuousCollisionHandoffRemainingTime);
        writer.WriteInt32(LastContinuousCollisionToiIterationCount);
        writer.WriteBool(LastContinuousCollisionToiIterationLimitReached);
        writer.WriteFixed3x3(_inertiaTensor);
        writer.WriteFixed3x3(_worldInertiaTensor);
        writer.WriteFixed3x3(_inverseLocalInertiaTensor);
        writer.WriteFixed3x3(_inverseInertiaTensor);
        writer.WriteInt32(_continuousCollisionHits.Count);
        writer.WriteInt32(_continuousMixedCollisionHits.Count);
        writer.WriteInt32(_rotationalContinuousCollisionManifold.Count);
    }

    private void WriteContinuousCollisionTrajectory(ref ChronicleHashWriter writer)
    {
        writer.WriteInt32(_continuousCollisionTrajectory.Count);
        for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
        {
            Gravitas.CollisionHandling.ContinuousCollisionMotionSegment3D segment =
                _continuousCollisionTrajectory[i];
            writer.WriteFixed64(segment.StartFraction);
            writer.WriteFixed64(segment.EndFraction);
            writer.WriteVector3d(segment.StartPosition);
            writer.WriteVector3d(segment.EndPosition);
            writer.WriteVector3d(segment.Displacement);
            writer.WriteQuaternion(segment.StartRotation);
            writer.WriteVector3d(segment.AngularVelocity);
            writer.WriteQuaternion(segment.TargetRotation);
            writer.WriteFixed64(segment.AngularDistance);
            writer.WriteEnum(segment.RotationPath);
        }
    }
}
