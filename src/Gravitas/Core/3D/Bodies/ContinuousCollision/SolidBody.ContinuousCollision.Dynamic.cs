//=======================================================================
// SolidBody.ContinuousCollision.Dynamic.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Resolves dynamic spatial sweeps and applies spatial and mixed collision handoffs.</content>
public partial class SolidBody
{
    internal bool ApplyContinuousCollisionHandoff(
        Vector3d positionAtImpact,
        Vector3d velocityDelta,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        var prior = _recoil.Sample(Context.DeltaTime - remainingTime,
            _linearVelocity, _angularVelocity);
        if (!Vector3d.TryAdd(prior.Linear, ProjectLinearMotion(velocityDelta), out Vector3d postLinearVelocity))
            return false;

        return ApplyContinuousCollisionHandoff(
            positionAtImpact,
            Rotation,
            postLinearVelocity,
            prior.Angular,
            remainingTime,
            ignoredCollider3D,
            ignoredCollider2D);
    }

    internal bool ApplyContinuousCollisionHandoff(
        Vector3d positionAtImpact,
        FixedQuaternion rotationAtImpact,
        Vector3d postLinearVelocity,
        Vector3d postAngularVelocity,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        if (!CanApplyContinuousCollisionHandoff(
                positionAtImpact,
                rotationAtImpact,
                remainingTime,
                out Vector3d resolvedPosition))
            return false;

        ValidateContinuousCollisionHandoffPosition(resolvedPosition, postLinearVelocity, postAngularVelocity, remainingTime, rotationAtImpact);
        _ = Context.Physics.TryReserveContinuousCollisionCandidateRefresh(this);

        ApplyContinuousCollisionHandoffReserved(
            resolvedPosition,
            rotationAtImpact,
            postLinearVelocity,
            postAngularVelocity,
            remainingTime,
            ignoredCollider3D,
            ignoredCollider2D);
        return true;
    }

    internal void ApplyContinuousCollisionHandoffReserved(
        Vector3d resolvedPosition,
        FixedQuaternion rotationAtImpact,
        Vector3d postLinearVelocity,
        Vector3d postAngularVelocity,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        FixedQuaternion resolvedRotation = rotationAtImpact.Normalized;
        Fixed64 elapsedTime = Context.DeltaTime - remainingTime;
        bool spent = HasSpentContinuousCollisionBudget();
        bool reuseTail = (spent || remainingTime <= Fixed64.Epsilon)
            && CanReuseStoppedTail(resolvedPosition, resolvedRotation, remainingTime);
        if (reuseTail)
            _recoil.Record(elapsedTime, _linearVelocity, _angularVelocity);
        else
            _recoil.Clear();

        Vector3d previousPosition = Position3d;
        FixedQuaternion previousRotation = Rotation;
        Position3d = resolvedPosition;
        Rotation = resolvedRotation;
        Collider.PublishPreparedBodyPose();
        UpdateInertiaTensorOrientation();
        ApplyCollisionVelocityState(postLinearVelocity, postAngularVelocity);
        bool hasRemainingMotion = HasRemainingHandoffMotion(_linearVelocity, _angularVelocity, remainingTime);
        if (spent)
        {
            LastContinuousCollisionToiIterationLimitReached |= hasRemainingMotion;
            hasRemainingMotion = false;
        }

        if (!reuseTail)
        {
            AppendContinuousCollisionSegment(
                resolvedPosition,
                Rotation,
                hasRemainingMotion ? _linearVelocity : Vector3d.Zero,
                hasRemainingMotion ? _angularVelocity : Vector3d.Zero,
                elapsedTime);
        }
        Context.Physics.RefreshContinuousCollisionCandidate(this);
        // Remember a changed pose only after the receiver's own turn. A
        // continuation reports it directly unless the queue runs out of time.
        if ((previousPosition != resolvedPosition | previousRotation != resolvedRotation)
            && (spent || Context.Physics.HasProcessedMotion(this)))
            _handoffPosePending = true;

        if (!hasRemainingMotion)
        {
            DiscardContinuousCollisionHandoff();
            if (!reuseTail)
                _terminalImpactTime = elapsedTime;
            return;
        }

        _continuousCollisionHandoffToken = Context.LateSimulateToken;
        _continuousCollisionHandoffRemainingTime = remainingTime;
        _continuousCollisionHandoffIgnoredCollider3D = ignoredCollider3D;
        _continuousCollisionHandoffIgnoredCollider2D = ignoredCollider2D;
        _continuousCollisionHandoffPending = true;
        Context.Physics.QueueContinuousCollisionHandoff(this);
    }

    // A receiver can become a source and then receive another impulse.
    // Keep recoil but stop the trajectory when this step's budget is spent.
    // Before the body's own turn the counters still describe the prior step.
    private bool HasSpentContinuousCollisionBudget() =>
        (LastContinuousCollisionToiIterationLimitReached
            || LastContinuousCollisionToiIterationCount >= Context.ContinuousCollisionIterationLimit)
        && Context.Physics.HasProcessedMotion(this);

    internal void ValidateContinuousCollisionHandoffPosition(
        Vector3d position, Vector3d linearVelocity, Vector3d angularVelocity, Fixed64 remainingTime,
        FixedQuaternion rotationAtImpact)
    {
        linearVelocity = ResolveCommittedLinearVelocity(linearVelocity);
        angularVelocity = ProjectAngularMotion(angularVelocity);
        if (angularVelocity != _angularVelocity)
            angularVelocity = ResolveLimitedVelocity(angularVelocity, angularVelocity.Magnitude, out _);
        if (HasRemainingHandoffMotion(linearVelocity, angularVelocity, remainingTime)
            && !HasSpentContinuousCollisionBudget())
            _ = ResolveMotionPosition(position, linearVelocity * remainingTime, rotationAtImpact,
                IntegrateAngularRotation(rotationAtImpact, angularVelocity, remainingTime));
    }

    // Compare speed to epsilon in velocity units. Squaring a small speed
    // first can round away motion that must advance for the remaining time.
    private bool HasRemainingHandoffMotion(Vector3d linearVelocity, Vector3d angularVelocity, Fixed64 remainingTime) =>
        remainingTime > Fixed64.Epsilon
        && (Vector3d.CompareMagnitudeSquared(linearVelocity, Fixed64.Epsilon, 1) > 0
            || HasAngularMotion(angularVelocity.Magnitude));

    internal bool CanApplyContinuousCollisionHandoff(
        Vector3d positionAtImpact,
        FixedQuaternion rotationAtImpact,
        Fixed64 remainingTime,
        out Vector3d resolvedPosition)
    {
        bool hasMobility = CanTranslate | CanRotate;
        bool hasTrajectoryCapacity = CanAppendContinuousCollisionSegment(
            Context.DeltaTime - remainingTime);
        // The sampled origin includes rotation about the constrained mass center.
        Vector3d pivotStart = (_freezeAxes & BodyFreezeAxes3D.Position) != BodyFreezeAxes3D.None
            ? ResolveMotionPosition(Position3d, Vector3d.Zero, Rotation, rotationAtImpact)
            : Position3d;
        bool positionDeltaResolved = Vector3d.TrySubtract(positionAtImpact, pivotStart, out Vector3d positionDelta);
        bool positionResolved = Vector3d.TryAdd(
            pivotStart,
            ProjectLinearMotion(positionDelta),
            out resolvedPosition);
        if (!(hasMobility & positionDeltaResolved & positionResolved))
            return false;

        FixedQuaternion resolvedRotation = rotationAtImpact.Normalized;
        if (!hasTrajectoryCapacity && !CanReuseStoppedTail(resolvedPosition, resolvedRotation, remainingTime))
            return false;

        return Collider.TryPrepareBodyPose(resolvedPosition, resolvedRotation);
    }

    private ContinuousCollisionRecoil<Vector3d, Vector3d> _recoil;

    // The trajectory stops when travel runs out. Impulses on that stationary tail
    // still act on the momentum carried into the next frame. Earlier hits must
    // use the approach velocity at their own time of impact.
    internal Vector3d GetContinuousCollisionImpactLinearVelocity(Fixed64 frameFraction) =>
        UsesRetainedRecoil(frameFraction)
            ? ProjectLinearMotion(SampleRetainedRecoil(frameFraction).Linear)
            : SampleContinuousCollisionLinearVelocity(frameFraction);

    internal Vector3d GetContinuousCollisionImpactAngularVelocity(Fixed64 frameFraction) =>
        UsesRetainedRecoil(frameFraction)
            ? SampleRetainedRecoil(frameFraction).Angular
            : SampleContinuousCollisionAngularVelocity(frameFraction);

    private bool UsesRetainedRecoil(Fixed64 frameFraction) =>
        (_terminalImpactTime is { } stop && Context.DeltaTime * frameFraction >= stop)
        || IsStoppedTail(frameFraction);

    private (Vector3d Linear, Vector3d Angular) SampleRetainedRecoil(Fixed64 frameFraction)
        => _recoil.Sample(Context.DeltaTime * frameFraction, _linearVelocity, _angularVelocity);

    private bool IsStoppedTail(Fixed64 frameFraction)
    {
        // A stop in the last sliver of a step also exhausts travel. Preserve
        // its history if another impulse lands at the same pose.
        if (_continuousCollisionTrajectory.Count == 0
            || !(HasSpentContinuousCollisionBudget()
                || (_terminalImpactTime is { } stop && Context.DeltaTime - stop <= Fixed64.Epsilon)))
            return false;

        var tail = _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        // The segment fraction was reconstructed from elapsed step time.
        Fixed64 dt = Context.DeltaTime;
        return dt * tail.StartFraction <= dt * frameFraction
            & tail.Displacement == Vector3d.Zero
            & tail.AngularVelocity == Vector3d.Zero
            & tail.StartRotation == tail.TargetRotation;
    }

    private bool CanReuseStoppedTail(Vector3d position, FixedQuaternion rotation, Fixed64 remainingTime)
    {
        if (!IsStoppedTail(ResolveContinuousCollisionFrameFraction(Context.DeltaTime - remainingTime)))
            return false;

        var tail = _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        return tail.StartPosition == position & tail.EndPosition == position
            & tail.StartRotation == rotation;
    }

    internal bool TryConsumeContinuousCollisionHandoff(bool updateSleepState, bool updateColliderState) =>
        TryConsumeContinuousCollisionHandoff(
            updateSleepState,
            updateColliderState,
            queued: false,
            out _);

    internal bool TryConsumeQueuedContinuousCollisionHandoff(
        bool updateSleepState,
        bool updateColliderState,
        out bool shouldNotifyMovement) =>
        TryConsumeContinuousCollisionHandoff(
            updateSleepState,
            updateColliderState,
            queued: true,
            out shouldNotifyMovement);

    private bool TryConsumeContinuousCollisionHandoff(
        bool updateSleepState,
        bool updateColliderState,
        bool queued,
        out bool shouldNotifyMovement)
    {
        shouldNotifyMovement = false;
        if (!HasPendingContinuousMotion)
            return false;

        Fixed64 remainingTime = _continuousCollisionHandoffRemainingTime;
        _continuousCollisionHandoffPending = false;
        _continuousCollisionHandoffRemainingTime = Fixed64.Zero;
        if ((!CanTranslate || Vector3d.CompareMagnitudeSquared(_linearVelocity, Fixed64.Epsilon, 1) <= 0)
            && (!CanRotate || !HasAngularMotion(_angularVelocity.Magnitude)))
        {
            DiscardContinuousCollisionHandoff();
            if (updateColliderState)
                Collider.Simulate();
            return true;
        }

        Vector3d startPosition = Position3d;
        Vector3d proposedPosition = ContinuousCollisionFrameEnd;
        FixedQuaternion startRotation = Rotation;
        FixedQuaternion proposedRotation = IntegrateAngularRotation(
            startRotation,
            _angularVelocity,
            remainingTime);
        Fixed64 elapsedTime = FixedMath.Max(Fixed64.Zero, Context.DeltaTime - remainingTime);
        try
        {
            if (!TryResolveRotationalContinuousCollision(
                    startPosition,
                    ref proposedPosition,
                    startRotation,
                    ref proposedRotation,
                    remainingTime,
                    elapsedTime,
                    forceContinuous: true))
            {
                ResolveTranslationalMotion(
                    startPosition,
                    ref proposedPosition,
                    ref proposedRotation,
                    remainingTime,
                    elapsedTime,
                    forceContinuous: true);
            }
        }
        finally
        {
            _continuousCollisionHandoffIgnoredCollider3D = null;
            _continuousCollisionHandoffIgnoredCollider2D = null;
        }

        SetPosition2d(proposedPosition.ToVector2d());
        HeightPos = proposedPosition.Y;
        Rotation = proposedRotation;
        UpdateInertiaTensorOrientation();

        // Queued receivers already probed their original stop. A return
        // from that very pose can still invalidate the support witness.
        if (!CheckGroundForSimulation(rewind: queued))
            return true;
        ApplyGroundedHeightOrReset();

        // Only this continuation's mutations warrant a new report. Keep
        // earlier presentation flags even when this hit began at the stop.
        shouldNotifyMovement = _positionMutated | _rotationMutated;
        if (queued)
            BufferPoseChanges();
        else
            CheckChangedValues();

        if (updateColliderState)
            Collider.Simulate();
        else
            Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);

        if (updateSleepState)
            UpdateSleepState();

        // This continuation now reports any earlier terminal correction.
        _handoffPosePending = false;
        if (!queued && shouldNotifyMovement)
            NotifyAuthoritativeMovement();

        return true;
    }

    private bool _handoffPosePending;

    internal void PublishHandoffPose()
    {
        if (!_handoffPosePending)
            return;

        _handoffPosePending = false;
        // A rewind can return to the frame start, where the normal probe
        // throttle would retain support from the discarded stop. Refresh the
        // witness without snapping away from the impact or recapturing WasGrounded.
        if (!CheckGroundForSimulation(rewind: true))
            return;

        BufferPoseChanges();
        NotifyAuthoritativeMovement();
    }

    internal void NotifyAuthoritativeMovement()
    {
        if (OnMoved is { } callback)
            Context.NotifyMovement(this, callback);
    }

    internal void DiscardContinuousCollisionHandoff()
    {
        if (_handoffPosePending)
            Context.Physics.MarkHandoffPosePending();
        _continuousCollisionHandoffPending = false;
        _continuousCollisionHandoffRemainingTime = Fixed64.Zero;
        _continuousCollisionHandoffIgnoredCollider3D = null;
        _continuousCollisionHandoffIgnoredCollider2D = null;
    }

    private void ResolveTranslationalMotion(
        Vector3d startPosition,
        ref Vector3d proposedPosition,
        ref FixedQuaternion proposedRotation,
        Fixed64 initialRemainingTime,
        Fixed64 initialElapsedTime,
        bool forceContinuous)
    {
        ContinuousCollisionMode mode = ContinuousCollisionMode.Continuous;
        if (!forceContinuous && !ShouldUseContinuousCollision(out mode))
            return;

        // Shape casts hold the initial rotation throughout their linear sweep.
        Vector3d displacement = ProjectLinearMotion(_linearVelocity) * initialRemainingTime;
        Vector3d segmentEnd = AddPositionDisplacement(startPosition, displacement);
        _ = ContinuousCollisionSweepRange.ValidateEndpoint(
            startPosition, segmentEnd, displacement, out Fixed64 segmentLength);

        Fixed64 displacementMagnitudeSquared = displacement.MagnitudeSquared;
        if (displacementMagnitudeSquared <= Fixed64.Epsilon)
            return;

        Fixed64 proxyRadius = ResolveContinuousCollisionProxyRadius();
        if (proxyRadius <= Fixed64.Epsilon
            || (mode == ContinuousCollisionMode.Auto
                && ContinuousCollisionMath.IsWithinProxyRadius(displacement, displacementMagnitudeSquared, proxyRadius)))
        {
            return;
        }

        bool resolved = false;
        int conservativeMixedRefinementCount = 0;
        Vector3d currentPosition = startPosition;
        Fixed64 remainingTime = initialRemainingTime;
        Fixed64 elapsedTime = initialElapsedTime;
        int maxToiIterations = Context.ContinuousCollisionIterationLimit;
        LSCollider? originalIgnoredCollider3D = _continuousCollisionHandoffIgnoredCollider3D;
        LSCollider2D? originalIgnoredCollider2D = _continuousCollisionHandoffIgnoredCollider2D;
        try
        {
            while (LastContinuousCollisionToiIterationCount < maxToiIterations)
            {
                // The first segment was validated before the auto-mode distance check.
                // Every continuation needs the new velocity and remaining time.
                if (resolved)
                {
                    displacement = ProjectLinearMotion(_linearVelocity) * remainingTime;
                    segmentEnd = AddPositionDisplacement(currentPosition, displacement);
                    _ = ContinuousCollisionSweepRange.ValidateEndpoint(
                        currentPosition, segmentEnd, displacement, out segmentLength);
                }

                Fixed64 elapsedFraction = elapsedTime / Context.DeltaTime;
                if (!TryGetFirstContinuousCollisionHit(
                        currentPosition,
                        segmentEnd,
                        displacement,
                        segmentLength,
                        proxyRadius,
                        elapsedFraction,
                        out Vector3d hitNormal,
                        out Fixed64 hitDistance,
                        out ContinuousCollisionTargetKind targetKind,
                        out LSCollider? target3D,
                        out PhysicsMixedHit mixedHit))
                {
                    currentPosition = segmentEnd;
                    break;
                }

                Fixed64 hitTime = FixedMath.Clamp01(hitDistance / segmentLength);
                currentPosition = new FixedSegment(currentPosition, segmentEnd)
                    .GetPointAtDistance(hitDistance, segmentLength);
                Vector3d previousVelocity = _linearVelocity;
                Fixed64 consumedTime = remainingTime * hitTime;
                Fixed64 remainingAfterHit = remainingTime - consumedTime;
                Fixed64 hitElapsedTime = elapsedTime + consumedTime;
                if (targetKind
                    == ContinuousCollisionTargetKind.UnresolvedMixed)
                {
                    resolved = true;
                    if (hitTime > Fixed64.Epsilon
                        && conservativeMixedRefinementCount
                            < ContinuousCollisionMath.RotationalIntervalMaxDepth)
                    {
                        conservativeMixedRefinementCount++;
                        remainingTime = remainingAfterHit;
                        elapsedTime = hitElapsedTime;
                        if (remainingTime > Fixed64.Epsilon)
                            continue;
                    }

                    LastContinuousCollisionToiIterationCount++;
                    LastContinuousCollisionToiIterationLimitReached =
                        remainingAfterHit > Fixed64.Epsilon;
                    _ = Context.Physics
                        .TryReserveContinuousCollisionCandidateRefresh(this);
                    ClampTranslationalTrajectory(currentPosition, hitElapsedTime);

                    if (LastContinuousCollisionToiIterationLimitReached)
                        Context.Physics.ReportContinuousCollisionIterationLimit();

                    break;
                }

                if (!CanAppendContinuousCollisionSegment(hitElapsedTime))
                {
                    ContinuousCollisionMotionSegment3D activeSegment =
                        ResolveContinuousCollisionSegment(
                            ResolveContinuousCollisionFrameFraction(hitElapsedTime));
                    currentPosition = ResolveMotionPosition(
                        activeSegment.StartPosition, Vector3d.Zero, activeSegment.StartRotation, Rotation);
                    elapsedTime = activeSegment.StartFraction * Context.DeltaTime;
                    RemoveClosingContinuousCollisionVelocity(hitNormal);
                    ClampTranslationalTrajectory(currentPosition, elapsedTime);
                    LastContinuousCollisionToiIterationCount++;
                    LastContinuousCollisionToiIterationLimitReached = true;
                    Context.Physics.ReportContinuousCollisionIterationLimit();
                    resolved = true;
                    break;
                }

                Vector3d previousAngularVelocity = _angularVelocity;
                bool appliedResponse = TryApplyContinuousCollisionDynamicResponse(
                        hitNormal,
                        targetKind,
                        target3D,
                        mixedHit,
                        currentPosition,
                        hitElapsedTime,
                        remainingAfterHit);
                if (!appliedResponse)
                {
                    RemoveClosingContinuousCollisionVelocity(hitNormal);
                    // An exact first stop can reuse the prepared bounds. A movement
                    // callback may have changed the cast since frame preparation.
                    var prepared = _continuousCollisionTrajectory[0];
                    bool coveredStop = InitialContinuousCollisionPathIndexed
                        & _linearVelocity == Vector3d.Zero & _angularVelocity == Vector3d.Zero
                        & MotionPivot == Vector3d.Zero
                        & FixedBoundBox.FromMinMax(prepared.StartPosition, prepared.EndPosition).Contains(currentPosition);
                    UpdateContinuousCollisionFrameTrajectory(currentPosition, _linearVelocity, hitElapsedTime);
                    if (!coveredStop)
                    {
                        _ = Context.Physics.TryReserveContinuousCollisionCandidateRefresh(this);
                        Context.Physics.RefreshContinuousCollisionCandidate(this);
                    }
                }
                else if (targetKind == ContinuousCollisionTargetKind.Dynamic3D)
                {
                    _continuousCollisionHandoffIgnoredCollider3D = target3D;
                    _continuousCollisionHandoffIgnoredCollider2D = null;
                }
                else if (targetKind == ContinuousCollisionTargetKind.Dynamic2D)
                {
                    _continuousCollisionHandoffIgnoredCollider3D = null;
                    _continuousCollisionHandoffIgnoredCollider2D = mixedHit.Collider2D;
                }

                LastContinuousCollisionToiIterationCount++;
                resolved = true;

                remainingTime = remainingAfterHit;
                elapsedTime = hitElapsedTime;
                if (remainingTime > Fixed64.Epsilon && _angularVelocity != previousAngularVelocity
                    && !HasRotationInvariantCollider)
                {
                    // A mixed manifold can impart spin during a straight cast.
                    // Sweep the remaining arc under the original frame budget.
                    _continuousCollisionHandoffIgnoredCollider2D = mixedHit.Collider2D;
                    ContinueRotatingAfterImpact(ref proposedPosition, ref proposedRotation,
                        elapsedTime, remainingTime);
                    return;
                }

                if (remainingTime <= Fixed64.Epsilon)
                {
                    // A final sliver of time cannot fund another sweep. Keep
                    // the published endpoint at the impact even for a slide.
                    if (remainingTime > Fixed64.Zero
                        && (_linearVelocity != Vector3d.Zero | _angularVelocity != Vector3d.Zero))
                        ClampTranslationalTrajectory(currentPosition, elapsedTime);
                    _terminalImpactTime = elapsedTime;
                    break;
                }

                // Even a sub-threshold slide has a nonzero displacement.
                // Freeze the path exactly when the budget stops all travel.
                if (LastContinuousCollisionToiIterationCount >= maxToiIterations
                    && (_linearVelocity != Vector3d.Zero | _angularVelocity != Vector3d.Zero))
                {
                    LastContinuousCollisionToiIterationLimitReached = true;
                    ClampTranslationalTrajectory(currentPosition, elapsedTime);
                    break;
                }

                if (_linearVelocity.MagnitudeSquared <= Fixed64.Epsilon)
                {
                    // No further sweep is needed. Commit the same small slide
                    // that later sources will sample from the prepared path.
                    proposedPosition = ContinuousCollisionFrameEnd;
                    proposedRotation = ContinuousCollisionFrameTargetRotation;
                    return;
                }

                if (hitTime <= Fixed64.Epsilon && previousVelocity == _linearVelocity)
                    break;
            }

            if (resolved)
            {
                proposedRotation = ContinuousCollisionFrameTargetRotation;
                proposedPosition = ResolveMotionPosition(currentPosition, Vector3d.Zero, Rotation, proposedRotation);
            }
        }
        finally
        {
            _continuousCollisionHandoffIgnoredCollider3D = originalIgnoredCollider3D;
            _continuousCollisionHandoffIgnoredCollider2D = originalIgnoredCollider2D;
        }
    }

    private void ContinueRotatingAfterImpact(ref Vector3d position, ref FixedQuaternion rotation,
        Fixed64 elapsedTime, Fixed64 remainingTime)
    {
        var tail = _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        if (LastContinuousCollisionToiIterationCount >= Context.ContinuousCollisionIterationLimit)
        {
            LastContinuousCollisionToiIterationLimitReached = true;
            position = tail.StartPosition;
            rotation = tail.StartRotation;
            ClampRotationalTrajectory(position, rotation, elapsedTime);
            return;
        }

        position = tail.EndPosition;
        rotation = tail.TargetRotation;
        TryResolveRotationalContinuousCollision(tail.StartPosition, ref position, tail.StartRotation,
            ref rotation, remainingTime, elapsedTime, forceContinuous: true);
    }

    private bool TryApplyContinuousCollisionDynamicResponse(
        Vector3d normalForSource,
        ContinuousCollisionTargetKind targetKind,
        LSCollider? target3D,
        in PhysicsMixedHit mixedHit,
        Vector3d sourcePositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime)
    {
        if (targetKind == ContinuousCollisionTargetKind.Static2D)
            return TryApplyStaticMixedContinuousCollisionResponse(mixedHit.Collider2D!, sourcePositionAtImpact,
                hitElapsedTime, remainingTime);

        if (targetKind == ContinuousCollisionTargetKind.Dynamic3D)
        {
            SolidBody targetBody = target3D!.Body!;
            Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
            Vector3d targetPositionAtImpact = targetBody.SampleContinuousCollisionPosition(
                frameFraction);
            return TryApplyContinuousCollisionDynamicResponse(
                targetBody,
                normalForSource,
                sourcePositionAtImpact,
                targetPositionAtImpact,
                hitElapsedTime,
                remainingTime);
        }

        if (targetKind == ContinuousCollisionTargetKind.Dynamic2D)
        {
            SolidBody2D targetBody = mixedHit.Body2D!;
            Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
            Vector2d targetPositionAtImpact = targetBody.SampleContinuousCollisionPosition(
                frameFraction);
            return TryApplyContinuousCollisionMixed2DResponse(
                targetBody,
                normalForSource,
                sourcePositionAtImpact,
                targetPositionAtImpact,
                hitElapsedTime,
                remainingTime, mixedHit);
        }

        return false;
    }

    internal bool TryApplyContinuousCollisionDynamicResponse(
        SolidBody target,
        Vector3d normalForSource,
        Vector3d sourcePositionAtImpact,
        Vector3d targetPositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime)
    {
        if (!ContinuousCollisionImpulsePolicy.TryResolveImpactNormal(normalForSource, out Vector3d normal))
            return false;

        Fixed64 constrainedInverseMassA = GetConstrainedInverseMass(normal);
        Fixed64 constrainedInverseMassB = target.GetConstrainedInverseMass(normal);
        Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
        Vector3d targetLinearVelocity = target.GetContinuousCollisionImpactLinearVelocity(frameFraction);
        bool inverseMassResolved = Fixed64.TryAdd(
            constrainedInverseMassA,
            constrainedInverseMassB,
            out Fixed64 inverseMass);
        bool relativeVelocityResolved = Vector3d.TrySubtract(
            _linearVelocity,
            targetLinearVelocity,
            out Vector3d relativeVelocity);
        if (!(inverseMassResolved & relativeVelocityResolved))
        {
            return false;
        }

        Fixed64 normalVelocity = Vector3d.Dot(relativeVelocity, normal);
        if (normalVelocity >= -Fixed64.Epsilon)
            return false;

        Fixed64 restitution = ResolveContinuousCollisionRestitution(target, -normalVelocity);
        bool responseFactorResolved = Fixed64.TryAdd(
            Fixed64.One,
            restitution,
            out Fixed64 responseFactor);
        bool closingSpeedResolved = Fixed64.TrySubtract(
            Fixed64.Zero,
            normalVelocity,
            out Fixed64 closingSpeed);
        bool responseSpeedResolved = Fixed64.TryMultiplyDivide(
            closingSpeed,
            responseFactor,
            Fixed64.One,
            out Fixed64 responseSpeed);
        if (!(responseFactorResolved & closingSpeedResolved & responseSpeedResolved))
        {
            return false;
        }

        Vector3d sourceResponseNormal = ProjectLinearMotion(normal);
        Vector3d targetResponseNormal = target.ProjectLinearMotion(-normal);
        bool sourceDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            sourceResponseNormal,
            responseSpeed,
            EffectiveInverseMass,
            inverseMass,
            out Vector3d sourceVelocityDelta);
        bool targetDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            targetResponseNormal,
            responseSpeed,
            target.EffectiveInverseMass,
            inverseMass,
            out Vector3d targetVelocityDelta);
        if (!(sourceDeltaResolved & targetDeltaResolved))
        {
            return false;
        }

        bool sourceVelocityResolved = Vector3d.TryAdd(
            _linearVelocity,
            sourceVelocityDelta,
            out Vector3d sourcePostLinearVelocity);
        bool sourceTrajectoryAvailable = CanAppendContinuousCollisionSegment(hitElapsedTime);
        if (!(sourceVelocityResolved & sourceTrajectoryAvailable))
        {
            return false;
        }

        Vector3d targetResolvedPosition = default;
        Vector3d targetPostLinearVelocity = targetLinearVelocity;
        FixedQuaternion targetRotationAtImpact = target.SampleContinuousCollisionRotation(frameFraction);
        Vector3d targetAngularVelocity = target.GetContinuousCollisionImpactAngularVelocity(frameFraction);
        bool targetStateAvailable = true;
        if (target.CanTranslate)
        {
            bool targetVelocityResolved = Vector3d.TryAdd(
                targetLinearVelocity,
                targetVelocityDelta,
                out targetPostLinearVelocity);
            bool targetTrajectoryAvailable = target.CanApplyContinuousCollisionHandoff(
                targetPositionAtImpact,
                targetRotationAtImpact,
                remainingTime,
                out targetResolvedPosition);
            targetStateAvailable = targetVelocityResolved & targetTrajectoryAvailable;
        }

        if (!targetStateAvailable)
        {
            return false;
        }

        ValidateContinuousCollisionPosition(sourcePositionAtImpact, sourcePostLinearVelocity, Context.DeltaTime - hitElapsedTime);
        if (target.CanTranslate)
            target.ValidateContinuousCollisionHandoffPosition(targetResolvedPosition, targetPostLinearVelocity, targetAngularVelocity, remainingTime, targetRotationAtImpact);

        _ = target.CanTranslate
            ? Context.Physics.TryReserveContinuousCollisionCandidateRefresh(this, target)
            : Context.Physics.TryReserveContinuousCollisionCandidateRefresh(this);

        ApplyCollisionVelocityState(sourcePostLinearVelocity, _angularVelocity);
        UpdateContinuousCollisionFrameTrajectory(sourcePositionAtImpact, _linearVelocity, hitElapsedTime);
        Context.Physics.RefreshContinuousCollisionCandidate(this);
        if (target.CanTranslate)
        {
            target.ApplyContinuousCollisionHandoffReserved(
                targetResolvedPosition,
                targetRotationAtImpact,
                targetPostLinearVelocity,
                targetAngularVelocity,
                remainingTime,
                ignoredCollider3D: Collider);
        }

        return true;
    }

    internal bool TryApplyContinuousCollisionMixed2DResponse(
        SolidBody2D target,
        Vector3d normalForSource,
        Vector3d sourcePositionAtImpact,
        Vector2d targetPositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime,
        in PhysicsMixedHit mixedHit = default)
    {
        if (Collider is LSCompoundCollider or LSMeshCollider || target.Collider is LSCompoundCollider2D)
            return TryApplyMixedTranslationalManifoldResponse(target, sourcePositionAtImpact,
                targetPositionAtImpact, hitElapsedTime, remainingTime);
        // The moving-pair search certified a single primitive contact at this TOI.
        // Preserve its two anchors and world normal before planar projection.
        if (mixedHit.Normal3DTo2D.Y != Fixed64.Zero)
        {
            var contact = new MixedContact(mixedHit.Anchor3D, mixedHit.Anchor2D, mixedHit.Normal3DTo2D, Fixed64.Zero);
            var rotation = SampleContinuousCollisionRotation(ResolveContinuousCollisionFrameFraction(hitElapsedTime));
            var origin = ResolveMotionPosition(sourcePositionAtImpact, Vector3d.Zero, Rotation, rotation);
            return TryApplyMixedRotationalContinuousCollisionResponse(target.Collider, contact, Fixed64.Zero,
                origin, Vector3d.Zero, rotation, rotation, hitElapsedTime, remainingTime, IsKinematic);
        }
        bool normalResolved = ContinuousCollisionImpulsePolicy.TryResolveImpactNormal(
            normalForSource,
            out Vector3d normal);
        Vector2d planarNormal = normal.ToVector2d();
        bool targetParticipates =
            planarNormal != Vector2d.Zero && target.CanTranslate;
        Fixed64 constrainedInverseMassA = GetConstrainedInverseMass(normal);
        Fixed64 constrainedInverseMassB = targetParticipates
            ? target.GetConstrainedInverseMass(planarNormal)
                * planarNormal.MagnitudeSquared
            : Fixed64.Zero;
        Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
        Vector2d targetLinearVelocity = target.GetContinuousCollisionImpactLinearVelocity(frameFraction);
        Vector3d targetVelocity = targetLinearVelocity
            .ToVector3d(Fixed64.Zero);
        bool inverseMassResolved = Fixed64.TryAdd(
            constrainedInverseMassA,
            constrainedInverseMassB,
            out Fixed64 inverseMass);
        bool relativeVelocityResolved = Vector3d.TrySubtract(
            _linearVelocity,
            targetVelocity,
            out Vector3d relativeVelocity);
        Fixed64 normalVelocity = Vector3d.Dot(relativeVelocity, normal);
        Fixed64 restitution = ResolveContinuousCollisionRestitution(target, -normalVelocity);
        bool responseFactorResolved = Fixed64.TryAdd(
            Fixed64.One,
            restitution,
            out Fixed64 responseFactor);
        bool closingSpeedResolved = Fixed64.TrySubtract(
            Fixed64.Zero,
            normalVelocity,
            out Fixed64 closingSpeed);
        bool responseSpeedResolved = Fixed64.TryMultiplyDivide(
            closingSpeed,
            responseFactor,
            Fixed64.One,
            out Fixed64 responseSpeed);
        Vector3d sourceResponseNormal = ProjectLinearMotion(normal);
        Vector2d targetResponseNormal = targetParticipates
            ? target.ProjectLinearMotion(-planarNormal)
            : Vector2d.Zero;
        bool sourceDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            sourceResponseNormal,
            responseSpeed,
            EffectiveInverseMass,
            inverseMass,
            out Vector3d sourceVelocityDelta);
        Vector2d targetVelocityDelta = Vector2d.Zero;
        bool targetDeltaResolved = !targetParticipates
            || ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
                targetResponseNormal,
                responseSpeed,
                target.EffectiveInverseMass,
                inverseMass,
                out targetVelocityDelta);
        bool sourceVelocityResolved = Vector3d.TryAdd(
            _linearVelocity,
            sourceVelocityDelta,
            out Vector3d sourcePostLinearVelocity);
        bool sourceTrajectoryAvailable = CanAppendContinuousCollisionSegment(hitElapsedTime);
        Vector2d targetResolvedPosition = default;
        Vector2d targetPostLinearVelocity = targetLinearVelocity;
        Fixed64 targetRotationAtImpact = target.SampleContinuousCollisionRotation(frameFraction);
        Fixed64 targetAngularVelocity = target.GetContinuousCollisionImpactAngularVelocity(frameFraction);
        bool targetStateAvailable = true;
        if (targetParticipates)
        {
            bool targetVelocityResolved = Vector2d.TryAdd(
                targetLinearVelocity,
                targetVelocityDelta,
                out targetPostLinearVelocity);
            bool targetTrajectoryAvailable = target.CanApplyContinuousCollisionHandoffState(
                targetPositionAtImpact,
                targetRotationAtImpact,
                remainingTime,
                out targetResolvedPosition);
            targetStateAvailable = targetVelocityResolved & targetTrajectoryAvailable;
        }

        bool responseAdmissible = normalResolved
            & inverseMassResolved
            & relativeVelocityResolved
            & normalVelocity < -Fixed64.Epsilon
            & responseFactorResolved
            & closingSpeedResolved
            & responseSpeedResolved
            & sourceDeltaResolved
            & targetDeltaResolved
            & sourceVelocityResolved
            & sourceTrajectoryAvailable
            & targetStateAvailable;
        if (!responseAdmissible)
        {
            return false;
        }

        ValidateContinuousCollisionPosition(sourcePositionAtImpact, sourcePostLinearVelocity, Context.DeltaTime - hitElapsedTime);
        if (targetParticipates)
            target.ValidateContinuousCollisionHandoffPosition(targetResolvedPosition, targetPostLinearVelocity, targetAngularVelocity, remainingTime, targetRotationAtImpact);

        _ = Context.Physics.TryReserveContinuousCollisionCandidateRefresh(this);
        if (targetParticipates)
            _ = Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(target);

        ApplyCollisionVelocityState(sourcePostLinearVelocity, _angularVelocity);
        UpdateContinuousCollisionFrameTrajectory(sourcePositionAtImpact, _linearVelocity, hitElapsedTime);
        Context.Physics.RefreshContinuousCollisionCandidate(this);
        if (targetParticipates)
        {
            target.ApplyContinuousCollisionHandoffStateReserved(
                targetResolvedPosition,
                targetRotationAtImpact,
                targetPostLinearVelocity,
                targetAngularVelocity,
                remainingTime,
                ignoredCollider3D: Collider);
        }

        return true;
    }

    // The straight cast holds the initial orientation. Freeze the actual impact pose,
    // including the origin's turn around its pivot, without clearing next-step spin.
    private void ClampTranslationalTrajectory(Vector3d castPosition, Fixed64 elapsedTime)
    {
        FixedQuaternion rotation = SampleContinuousCollisionRotation(ResolveContinuousCollisionFrameFraction(elapsedTime));
        Vector3d position = ResolveMotionPosition(castPosition, Vector3d.Zero, Rotation, rotation);
        ClampRotationalTrajectory(position, rotation, elapsedTime);
    }

    private void UpdateContinuousCollisionFrameTrajectory(
        Vector3d positionAtElapsedTime,
        Vector3d velocity,
        Fixed64 elapsedTime)
    {
        AppendContinuousCollisionSegment(
            positionAtElapsedTime,
            velocity,
            elapsedTime);
    }

    private Fixed64 ResolveContinuousCollisionFrameFraction(Fixed64 hitElapsedTime)
    {
        return FixedMath.Clamp01(hitElapsedTime / Context.DeltaTime);
    }

    private Fixed64 ResolveContinuousCollisionRestitution(SolidBody target, Fixed64 closingSpeed)
    {
        if (closingSpeed <= Context.Settings.RestitutionVelocityThreshold)
            return Fixed64.Zero;

        return PhysicsMaterial.CombineRestitution(Collider.Material, target.Collider.Material);
    }

    private Fixed64 ResolveContinuousCollisionRestitution(SolidBody2D target, Fixed64 closingSpeed)
    {
        if (closingSpeed <= Context.Settings.RestitutionVelocityThreshold)
            return Fixed64.Zero;

        return PhysicsMaterial.CombineRestitution(Collider.Material, target.Collider.Material);
    }

    private void RemoveClosingContinuousCollisionVelocity(Vector3d normal)
    {
        Fixed64 closingSpeed = Vector3d.Dot(_linearVelocity, normal);
        if (closingSpeed >= Fixed64.Zero)
            return;

        Vector3d lastVelocity = _linearVelocity;
        _linearVelocity -= normal * closingSpeed;
        RefreshLinearMotionState(lastVelocity);
        Context.Diagnostics.EmitLinearVelocityDelta(this, lastVelocity, _linearVelocity);
    }

}
