//=======================================================================
// SolidBody2D.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Hashing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;
using AttachmentRecording = Gravitas.ColliderAttachmentRecording<FixedMathSharp.Vector2d, Gravitas.Colliders.LSCollider2D>;

namespace Gravitas;

/// <content>Writes planar body state and continuous collision trajectories to the replay hash.</content>
public sealed partial class SolidBody2D
{
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode)
    {
        writer.WriteSection("body.2d", 7);
        writer.WriteInt32(DynamicId);
        writer.WriteBool(Active);
        writer.WriteEnum(_freezeAxes);
        writer.WriteEnum(_motionType);
        writer.WriteVector2d(_position);
        writer.WriteFixed64(_rotation);
        writer.WriteVector2d(_localCenterOfMassOffset);
        writer.WriteBool(_centerOfMassOffsetExplicit);
        writer.WriteVector2d(_linearVelocity);
        writer.WriteVector2d(_linearAccelerationStore);
        writer.WriteVector2d(_deltaAcceleration);
        writer.WriteFixed64(_linearSpeed);
        writer.WriteFixed64(_angularVelocity);
        writer.WriteFixed64(_angularAccelerationStore);
        writer.WriteFixed64(_deltaAngularAcceleration);
        writer.WriteFixed64(_angularSpeed);
        writer.WriteBool(_isSleeping);
        writer.WriteInt32(_sleepFrameCount);
        writer.WriteFixed64(_mass);
        writer.WriteFixed64(LinearDragCoefficient);
        writer.WriteEnum(_linearDragMode);
        writer.WriteFixed64(_quadraticDragCoefficient);
        writer.WriteFixed64(_quadraticDragReferenceDepth);
        writer.WriteFixed64(AngularDragCoefficient);
        writer.WriteFixed64(AngularDampingScale);
        writer.WriteVector2d(Gravity);
        writer.WriteFixed64(_gravityScale);
        writer.WriteBool(SleepEnabled);
        writer.WriteInt32(SleepFrameThreshold);
        writer.WriteFixed64(SleepLinearSpeedThreshold);
        writer.WriteFixed64(_sleepAngularSpeedThreshold);
        writer.WriteEnum(_groundingMode);
        writer.WriteEnum(_groundProbeMode);
        writer.WriteBool(_useGravityDerivedGroundUpDirection);
        writer.WriteVector2d(_groundUpDirection);
        writer.WriteFixed64(_groundProbeRadius);
        writer.WriteFixed64(GroundedDistanceRay);
        writer.WriteFixed64(GroundDownDistanceOnAir);
        writer.WriteFixed64(GroundMinNormalDot);
        writer.WriteBool(_isGrounded);
        writer.WriteBool(_wasGrounded);
        writer.WriteBool(_groundedTransitionCapturedForStep);
        writer.WriteVector2d(_groundNormal);
        writer.WriteBool(_hasGroundPoint);
        writer.WriteVector2d(_groundPoint);
        writer.WriteVector2d(_lastGroundedPosition);
        writer.WriteEnum(_continuousCollisionMode);
        AttachmentRecording.ContributeReplayHash(ref writer, _attachments, "body.2d.collider-attachments",
            static (ref ChronicleHashWriter target, Vector2d vector) => target.WriteVector2d(vector));

        writer.WriteSection("body.2d.ccd-authoritative", 4);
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

        writer.WriteSection("body.2d.solver-caches", 4);
        writer.WriteInt64(_continuousCollisionFrameToken);
        WriteContinuousCollisionTrajectory(ref writer);
        writer.WriteInt64(_continuousCollisionHandoffToken);
        writer.WriteFixed64(_continuousCollisionHandoffRemainingTime);
        writer.WriteInt32(LastContinuousCollisionToiIterationCount);
        writer.WriteBool(LastContinuousCollisionToiIterationLimitReached);
        writer.WriteFixed64(_momentOfInertia);
        writer.WriteFixed64(_inverseMomentOfInertia);
        writer.WriteInt32(_continuousCollisionHits.Count);
        writer.WriteInt32(_continuousMixedCollisionHits.Count);
    }

    private void WriteContinuousCollisionTrajectory(ref ChronicleHashWriter writer)
    {
        writer.WriteInt32(_continuousCollisionTrajectory.Count);
        for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
        {
            Gravitas.CollisionHandling.ContinuousCollisionMotionSegment2D segment =
                _continuousCollisionTrajectory[i];
            writer.WriteFixed64(segment.StartFraction);
            writer.WriteFixed64(segment.EndFraction);
            writer.WriteVector2d(segment.StartPosition);
            writer.WriteVector2d(segment.EndPosition);
            writer.WriteVector2d(segment.Displacement);
            writer.WriteFixed64(segment.StartRotation);
            writer.WriteFixed64(segment.AngularDelta);
            writer.WriteFixed64(segment.AngularVelocity);
        }
    }
}
