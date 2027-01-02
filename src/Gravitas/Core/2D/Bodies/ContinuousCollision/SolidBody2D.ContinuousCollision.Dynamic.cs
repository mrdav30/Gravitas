//=======================================================================
// SolidBody2D.ContinuousCollision.Dynamic.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Resolves dynamic planar sweeps and applies same-plane and mixed collision handoffs.</content>
public sealed partial class SolidBody2D
{
    internal bool ApplyContinuousCollisionHandoff(
        Vector2d positionAtImpact,
        Vector2d velocityDelta,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        Fixed64 elapsedTime = Context.DeltaTime - remainingTime;
        Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(elapsedTime);
        Fixed64 rotationAtImpact = _continuousCollisionTrajectory.Count == 0
            ? _rotation
            : SampleContinuousCollisionRotation(frameFraction);
        return ApplyContinuousCollisionHandoff(
            positionAtImpact,
            rotationAtImpact,
            velocityDelta,
            Fixed64.Zero,
            remainingTime,
            ignoredCollider3D,
            ignoredCollider2D);
    }

    internal bool ApplyContinuousCollisionHandoff(
        Vector2d positionAtImpact,
        Fixed64 rotationAtImpact,
        Vector2d linearVelocityDelta,
        Fixed64 angularVelocityDelta,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        var prior = _recoil.Sample(Context.DeltaTime - remainingTime,
            _linearVelocity, _angularVelocity);
        Vector2d projectedLinearDelta = ProjectLinearMotion(linearVelocityDelta);
        bool linearVelocityResolved = Vector2d.TryAdd(
            prior.Linear,
            projectedLinearDelta,
            out Vector2d postLinearVelocity);
        bool angularVelocityResolved = Fixed64.TryAdd(
            prior.Angular,
            angularVelocityDelta,
            out Fixed64 postAngularVelocity);
        if (!(linearVelocityResolved & angularVelocityResolved))
        {
            return false;
        }

        return ApplyContinuousCollisionHandoffState(
            positionAtImpact,
            rotationAtImpact,
            postLinearVelocity,
            postAngularVelocity,
            remainingTime,
            ignoredCollider3D,
            ignoredCollider2D);
    }

    internal bool ApplyContinuousCollisionHandoffState(
        Vector2d positionAtImpact,
        Fixed64 rotationAtImpact,
        Vector2d postLinearVelocity,
        Fixed64 postAngularVelocity,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        if (!CanApplyContinuousCollisionHandoffState(
                positionAtImpact,
                rotationAtImpact,
                remainingTime,
                out Vector2d resolvedPosition))
        {
            return false;
        }

        ValidateContinuousCollisionHandoffPosition(resolvedPosition, postLinearVelocity, postAngularVelocity, remainingTime, rotationAtImpact);
        _ = Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(this);

        ApplyContinuousCollisionHandoffStateReserved(
            resolvedPosition,
            rotationAtImpact,
            postLinearVelocity,
            postAngularVelocity,
            remainingTime,
            ignoredCollider3D,
            ignoredCollider2D);
        return true;
    }

    internal void ApplyContinuousCollisionHandoffStateReserved(
        Vector2d resolvedPosition,
        Fixed64 rotationAtImpact,
        Vector2d postLinearVelocity,
        Fixed64 postAngularVelocity,
        Fixed64 remainingTime,
        LSCollider? ignoredCollider3D = null,
        LSCollider2D? ignoredCollider2D = null)
    {
        Fixed64 elapsedTime = Context.DeltaTime - remainingTime;
        Fixed64 resolvedRotation = CanonicalizeRotation(rotationAtImpact);
        bool spent = HasSpentContinuousCollisionBudget();
        bool reuseTail = (spent || remainingTime <= Fixed64.Epsilon)
            && CanReuseStoppedTail(resolvedPosition, resolvedRotation, remainingTime);
        if (reuseTail)
            _recoil.Record(elapsedTime, _linearVelocity, _angularVelocity);
        else
            _recoil.Clear();

        _position = resolvedPosition;
        _rotation = resolvedRotation;
        Collider.PublishPreparedBodyPose();
        postLinearVelocity = ProjectLinearMotion(postLinearVelocity);
        postAngularVelocity = CanRotate ? postAngularVelocity : Fixed64.Zero;
        if (_linearVelocity != postLinearVelocity || _angularVelocity != postAngularVelocity)
            WakeFromCollision();
        _linearVelocity = postLinearVelocity;
        _angularVelocity = postAngularVelocity;
        RefreshLinearSpeed();
        RefreshAngularSpeed();
        bool hasRemainingMotion = HasRemainingHandoffMotion(_linearVelocity, _angularVelocity, remainingTime);
        if (hasRemainingMotion && spent)
        {
            LastContinuousCollisionToiIterationLimitReached = true;
            hasRemainingMotion = false;
        }

        if (!reuseTail)
        {
            AppendContinuousCollisionFrameSegment(
                resolvedPosition,
                _rotation,
                hasRemainingMotion ? _linearVelocity : Vector2d.Zero,
                hasRemainingMotion ? _angularVelocity : Fixed64.Zero,
                elapsedTime);
        }
        Context.Physics2D.RefreshContinuousCollisionCandidate(this);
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
        Context.Physics2D.QueueContinuousCollisionHandoff(this);
    }

    // A receiver can become a source and then receive another impulse.
    // Keep recoil but stop the trajectory when this step's budget is spent.
    // Before the body's own turn the counters still describe the prior step.
    private bool HasSpentContinuousCollisionBudget() =>
        (LastContinuousCollisionToiIterationLimitReached
            || LastContinuousCollisionToiIterationCount >= Context.ContinuousCollisionIterationLimit)
        && Context.Physics2D.HasProcessedMotion(this);

    internal void ValidateContinuousCollisionHandoffPosition(
        Vector2d position, Vector2d linearVelocity, Fixed64 angularVelocity, Fixed64 remainingTime, Fixed64 rotationAtImpact)
    {
        linearVelocity = ResolveLinearVelocity(ProjectLinearMotion(linearVelocity), out _);
        angularVelocity = CanRotate ? ResolveAngularVelocity(angularVelocity, out _) : Fixed64.Zero;
        if (HasRemainingHandoffMotion(linearVelocity, angularVelocity, remainingTime)
            && !HasSpentContinuousCollisionBudget())
            _ = ResolveMotionPosition(position, linearVelocity * remainingTime,
                rotationAtImpact, rotationAtImpact + angularVelocity * remainingTime);
    }

    // Compare speed to epsilon in velocity units. Squaring a small speed
    // first can round away motion that must advance for the remaining time.
    private static bool HasRemainingHandoffMotion(Vector2d linearVelocity, Fixed64 angularVelocity, Fixed64 remainingTime) =>
        remainingTime > Fixed64.Epsilon
        && (Vector2d.CompareMagnitudeSquared(linearVelocity, Fixed64.Epsilon, 1) > 0
            || angularVelocity.Abs() > Fixed64.Epsilon);

    internal bool CanApplyContinuousCollisionHandoffState(
        Vector2d positionAtImpact,
        Fixed64 rotationAtImpact,
        Fixed64 remainingTime,
        out Vector2d resolvedPosition)
    {
        Fixed64 elapsedTime = Context.DeltaTime - remainingTime;
        bool hasMobility = CanTranslate | CanRotate;
        bool hasTrajectoryCapacity = CanAppendContinuousCollisionFrameSegment(elapsedTime);
        Vector2d lockedOrigin = (_freezeAxes & BodyFreezeAxes2D.Position) != 0
            ? ResolveMotionPosition(_position, Vector2d.Zero, _rotation, rotationAtImpact)
            : _position;
        bool positionDeltaResolved = Vector2d.TrySubtract(
            positionAtImpact,
            lockedOrigin,
            out Vector2d positionDelta);
        bool positionResolved = Vector2d.TryAdd(
            lockedOrigin,
            ProjectLinearMotion(positionDelta),
            out resolvedPosition);
        if (!(hasMobility & positionDeltaResolved & positionResolved))
            return false;

        Fixed64 resolvedRotation = CanonicalizeRotation(rotationAtImpact);
        if (!hasTrajectoryCapacity && !CanReuseStoppedTail(resolvedPosition, resolvedRotation, remainingTime))
            return false;

        return Collider.TryPrepareBodyPose(resolvedPosition, resolvedRotation);
    }

    private ContinuousCollisionRecoil<Vector2d, Fixed64> _recoil;

    // The trajectory stops when travel runs out. Impulses on that stationary tail
    // still act on the momentum carried into the next frame. Earlier hits must
    // use the approach velocity at their own time of impact.
    internal Vector2d GetContinuousCollisionImpactLinearVelocity(Fixed64 frameFraction) =>
        UsesRetainedRecoil(frameFraction)
            ? ProjectLinearMotion(SampleRetainedRecoil(frameFraction).Linear)
            : SampleContinuousCollisionLinearVelocity(frameFraction);

    internal Fixed64 GetContinuousCollisionImpactAngularVelocity(Fixed64 frameFraction) =>
        UsesRetainedRecoil(frameFraction)
            ? SampleRetainedRecoil(frameFraction).Angular
            : SampleContinuousCollisionAngularVelocity(frameFraction);

    private bool UsesRetainedRecoil(Fixed64 frameFraction) =>
        (_terminalImpactTime is { } stop && Context.DeltaTime * frameFraction >= stop)
        || IsStoppedTail(frameFraction);

    private (Vector2d Linear, Fixed64 Angular) SampleRetainedRecoil(Fixed64 frameFraction)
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
            & tail.Displacement == Vector2d.Zero
            & tail.AngularVelocity == Fixed64.Zero
            & tail.AngularDelta == Fixed64.Zero;
    }

    private bool CanReuseStoppedTail(Vector2d position, Fixed64 rotation, Fixed64 remainingTime)
    {
        if (!IsStoppedTail(ResolveContinuousCollisionFrameFraction(Context.DeltaTime - remainingTime)))
            return false;

        var tail = _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        return tail.StartPosition == position & tail.EndPosition == position
            & tail.StartRotation == rotation;
    }

    internal bool TryConsumeContinuousCollisionHandoff(bool updateSleepState, bool updateColliderState)
    {
        if (!HasPendingContinuousMotion)
            return false;

        Fixed64 remainingTime = _continuousCollisionHandoffRemainingTime;
        _continuousCollisionHandoffPending = false;
        _continuousCollisionHandoffRemainingTime = Fixed64.Zero;
        bool hasLinearMotion = CanTranslate && Vector2d.CompareMagnitudeSquared(_linearVelocity, Fixed64.Epsilon, 1) > 0;
        bool hasAngularMotion = CanRotate && _angularVelocity.Abs() > Fixed64.Epsilon;
        if (!hasLinearMotion && !hasAngularMotion)
        {
            _continuousCollisionHandoffIgnoredCollider3D = null;
            _continuousCollisionHandoffIgnoredCollider2D = null;
            if (updateColliderState)
                Collider.Rebuild();
            return true;
        }

        Vector2d startPosition = _position;
        Fixed64 startRotation = _rotation;
        Fixed64 proposedRotation = hasAngularMotion
            ? startRotation + _angularVelocity * remainingTime
            : startRotation;
        Vector2d proposedPosition = ResolveMotionPosition(startPosition,
            hasLinearMotion ? ProjectLinearMotion(_linearVelocity) * remainingTime : Vector2d.Zero,
            startRotation, proposedRotation);
        Fixed64 elapsedTime = FixedMath.Max(Fixed64.Zero, Context.DeltaTime - remainingTime);
        try
        {
            if (ShouldUseRotationalContinuousCollisionArbiter(
                    startPosition,
                    proposedPosition,
                    startRotation,
                    proposedRotation,
                    forceContinuous: true))
            {
                TryResolveRotationalContinuousCollision(
                    startPosition,
                    ref proposedPosition,
                    startRotation,
                    ref proposedRotation,
                    remainingTime,
                    elapsedTime,
                    forceContinuous: true);
            }
            else if (hasLinearMotion)
            {
                TryResolveContinuousCollision(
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
        _position = proposedPosition;
        _rotation = CanonicalizeRotation(proposedRotation);
        if (updateColliderState)
            Collider.Rebuild();
        else
            Collider.RebuildRuntimeShapeOnly();

        if (updateSleepState)
            UpdateSleepState();

        return true;
    }

    internal void DiscardContinuousCollisionHandoff()
    {
        _continuousCollisionHandoffPending = false;
        _continuousCollisionHandoffRemainingTime = Fixed64.Zero;
        _continuousCollisionHandoffIgnoredCollider3D = null;
        _continuousCollisionHandoffIgnoredCollider2D = null;
    }

    private bool TryResolveContinuousCollision(
        Vector2d startPosition, ref Vector2d proposedPosition, ref Fixed64 proposedRotation) =>
        TryResolveContinuousCollision(
            startPosition,
            ref proposedPosition,
            ref proposedRotation,
            Context.DeltaTime,
            Fixed64.Zero,
            forceContinuous: false);

    private bool TryResolveContinuousCollision(
        Vector2d startPosition,
        ref Vector2d proposedPosition,
        ref Fixed64 proposedRotation,
        Fixed64 initialRemainingTime,
        Fixed64 initialElapsedTime,
        bool forceContinuous)
    {
        ContinuousCollisionMode mode = ContinuousCollisionMode.Continuous;
        if (!forceContinuous && !ShouldUseContinuousCollision(out mode))
            return false;

        // A circle centered on its mass pivot can sweep at fixed yaw.
        // Its authored origin still rotates around that pivot.
        Vector2d requestedDisplacement = _linearVelocity * initialRemainingTime;
        Vector2d requestedEnd = MotionPivot != Vector2d.Zero && _angularVelocity != Fixed64.Zero
            ? AddPositionDisplacement(startPosition, requestedDisplacement)
            : proposedPosition;
        Vector2d displacement = ContinuousCollisionSweepRange.ValidateEndpoint(
            startPosition,
            requestedEnd,
            requestedDisplacement,
            out _);

        Fixed64 displacementMagnitudeSquared = displacement.MagnitudeSquared;
        if (displacementMagnitudeSquared <= Fixed64.Epsilon)
            return false;

        Fixed64 proxyRadius = ResolveContinuousCollisionProxyRadius();
        if (proxyRadius <= Fixed64.Epsilon
            || (mode == ContinuousCollisionMode.Auto
                && ContinuousCollisionMath.IsWithinProxyRadius(displacement, displacementMagnitudeSquared, proxyRadius)))
        {
            return false;
        }

        bool resolved = false;
        int conservativeMixedRefinementCount = 0;
        Vector2d currentPosition = startPosition;
        Fixed64 remainingTime = initialRemainingTime;
        Fixed64 elapsedTime = initialElapsedTime;
        int maxToiIterations = Context.ContinuousCollisionIterationLimit;
        LSCollider2D? originalIgnoredCollider2D = _continuousCollisionHandoffIgnoredCollider2D;
        LSCollider? originalIgnoredCollider3D = _continuousCollisionHandoffIgnoredCollider3D;
        try
        {
            while (LastContinuousCollisionToiIterationCount < maxToiIterations)
            {
                Vector2d requestedSegmentDisplacement = ProjectLinearMotion(_linearVelocity) * remainingTime;
                Vector2d requestedSegmentEnd = AddPositionDisplacement(currentPosition, requestedSegmentDisplacement);
                Vector2d segmentDisplacement = ContinuousCollisionSweepRange.ValidateEndpoint(
                    currentPosition,
                    requestedSegmentEnd,
                    requestedSegmentDisplacement,
                    out Fixed64 segmentLength);
                Vector2d segmentEnd = requestedSegmentEnd;

                Fixed64 elapsedFraction = elapsedTime / Context.DeltaTime;
                if (!TryGetFirstContinuousCollisionHit(
                        currentPosition,
                        segmentEnd,
                        proxyRadius,
                        elapsedFraction,
                        out Vector2d hitNormal,
                        out Fixed64 hitDistance,
                        out ContinuousCollisionTargetKind targetKind,
                        out LSCollider2D? target2D,
                        out PhysicsMixedHit mixedHit))
                {
                    currentPosition = segmentEnd;
                    break;
                }

                Fixed64 hitTime = FixedMath.Clamp01(hitDistance / segmentLength);
                currentPosition = new FixedSegment2d(currentPosition, segmentEnd)
                    .GetPointAtDistance(hitDistance, segmentLength);
                Vector2d previousVelocity = _linearVelocity;
                Fixed64 previousAngularVelocity = _angularVelocity;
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
                    _ = Context.Physics2D
                        .TryReserveContinuousCollisionCandidateRefresh(this);
                    ClampTranslationalTrajectory(currentPosition, hitElapsedTime);

                    if (LastContinuousCollisionToiIterationLimitReached)
                        Context.Physics2D.ReportContinuousCollisionIterationLimit();

                    break;
                }

                if (!CanAppendContinuousCollisionFrameSegment(hitElapsedTime))
                {
                    ContinuousCollisionMotionSegment2D activeSegment =
                        ResolveContinuousCollisionSegment(
                            ResolveContinuousCollisionFrameFraction(hitElapsedTime));
                    currentPosition = ResolveMotionPosition(activeSegment.StartPosition,
                        Vector2d.Zero, activeSegment.StartRotation, _rotation);
                    elapsedTime = activeSegment.StartFraction * Context.DeltaTime;
                    RemoveClosingContinuousCollisionVelocity(hitNormal);
                    ClampTranslationalTrajectory(currentPosition, elapsedTime);
                    LastContinuousCollisionToiIterationCount++;
                    LastContinuousCollisionToiIterationLimitReached = true;
                    Context.Physics2D.ReportContinuousCollisionIterationLimit();
                    resolved = true;
                    break;
                }

                bool appliedResponse = TryApplyContinuousCollisionDynamicResponse(
                        hitNormal,
                        targetKind,
                        target2D,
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
                        & _linearVelocity == Vector2d.Zero & _angularVelocity == Fixed64.Zero
                        & MotionPivot == Vector2d.Zero
                        & FixedBoundArea.FromMinMax(prepared.StartPosition, prepared.EndPosition).Contains(currentPosition);
                    UpdateContinuousCollisionFrameTrajectory(currentPosition, _linearVelocity, hitElapsedTime);
                    if (!coveredStop)
                    {
                        Context.Physics2D.RefreshContinuousCollisionCandidate(this);
                    }
                }
                else if (targetKind == ContinuousCollisionTargetKind.Dynamic2D)
                {
                    _continuousCollisionHandoffIgnoredCollider2D = target2D;
                    _continuousCollisionHandoffIgnoredCollider3D = null;
                }
                else if (targetKind == ContinuousCollisionTargetKind.Dynamic3D)
                {
                    _continuousCollisionHandoffIgnoredCollider2D = null;
                    _continuousCollisionHandoffIgnoredCollider3D = mixedHit.Collider3D;
                }

                LastContinuousCollisionToiIterationCount++;
                resolved = true;

                remainingTime = remainingAfterHit;
                elapsedTime = hitElapsedTime;
                if (remainingTime <= Fixed64.Epsilon)
                {
                    // A final sliver of time cannot fund another sweep. Keep
                    // the published endpoint at the impact even for a slide.
                    if (remainingTime > Fixed64.Zero
                        && (_linearVelocity != Vector2d.Zero | _angularVelocity != Fixed64.Zero))
                        ClampTranslationalTrajectory(currentPosition, elapsedTime);
                    _terminalImpactTime = elapsedTime;
                    break;
                }

                if (_angularVelocity != previousAngularVelocity && !HasRotationInvariantCollider)
                {
                    // Mixed manifolds can make a previously straight sweep
                    // turn. Share the remaining time and iteration budget.
                    _continuousCollisionHandoffIgnoredCollider3D = mixedHit.Collider3D;
                    ResolveTurningTail(ref proposedPosition, ref proposedRotation, elapsedTime, remainingTime);
                    return true;
                }

                // Even a sub-threshold slide has a nonzero displacement.
                // Freeze the path exactly when the budget stops all travel.
                if (LastContinuousCollisionToiIterationCount >= maxToiIterations
                    && (_linearVelocity != Vector2d.Zero | _angularVelocity != Fixed64.Zero))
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
                    return true;
                }

                if (hitTime <= Fixed64.Epsilon && previousVelocity == _linearVelocity)
                    break;
            }

            // A Mixed manifold can impart spin partway through a linear
            // sweep. Use the accumulated turn, including only the post-hit tail.
            if (resolved)
                proposedRotation = ContinuousCollisionFrameTargetRotation;
            proposedPosition = ResolveMotionPosition(currentPosition, Vector2d.Zero, _rotation, proposedRotation);
            return resolved;
        }
        finally
        {
            _continuousCollisionHandoffIgnoredCollider2D = originalIgnoredCollider2D;
            _continuousCollisionHandoffIgnoredCollider3D = originalIgnoredCollider3D;
        }
    }

    private void ResolveTurningTail(
        ref Vector2d proposedPosition,
        ref Fixed64 proposedRotation,
        Fixed64 elapsedTime,
        Fixed64 remainingTime)
    {
        ContinuousCollisionMotionSegment2D tail =
            _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        if (LastContinuousCollisionToiIterationCount >= Context.ContinuousCollisionIterationLimit)
        {
            LastContinuousCollisionToiIterationLimitReached = true;
            proposedPosition = tail.StartPosition;
            proposedRotation = tail.StartRotation;
            AppendContinuousCollisionFrameSegment(
                proposedPosition, proposedRotation, Vector2d.Zero, Fixed64.Zero, elapsedTime);
            Context.Physics2D.RefreshContinuousCollisionCandidate(this);
            return;
        }

        proposedPosition = tail.EndPosition;
        proposedRotation = ContinuousCollisionFrameTargetRotation;
        TryResolveRotationalContinuousCollision(tail.StartPosition, ref proposedPosition,
            tail.StartRotation, ref proposedRotation, remainingTime, elapsedTime, forceContinuous: true);
    }

    private bool TryApplyContinuousCollisionDynamicResponse(
        Vector2d normalForSource,
        ContinuousCollisionTargetKind targetKind,
        LSCollider2D? target2D,
        in PhysicsMixedHit mixedHit,
        Vector2d sourcePositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime)
    {
        if (targetKind == ContinuousCollisionTargetKind.Static3D)
            return TryApplyStaticMixedContinuousCollisionResponse(mixedHit.Collider3D!, sourcePositionAtImpact,
                hitElapsedTime, remainingTime);

        if (targetKind == ContinuousCollisionTargetKind.Dynamic2D)
        {
            SolidBody2D targetBody = target2D!.Body!;
            Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
            Vector2d targetPositionAtImpact = targetBody.SampleContinuousCollisionPosition(
                frameFraction);
            return TryApplyContinuousCollisionDynamicResponse(
                targetBody,
                normalForSource,
                sourcePositionAtImpact,
                targetPositionAtImpact,
                hitElapsedTime,
                remainingTime);
        }

        if (targetKind == ContinuousCollisionTargetKind.Dynamic3D)
        {
            SolidBody targetBody = mixedHit.Body3D!;
            Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
            Vector3d targetPositionAtImpact = targetBody.SampleContinuousCollisionPosition(
                frameFraction);
            return TryApplyContinuousCollisionMixed3DResponse(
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
        SolidBody2D target,
        Vector2d normalForSource,
        Vector2d sourcePositionAtImpact,
        Vector2d targetPositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime)
    {
        if (!ContinuousCollisionImpulsePolicy.TryResolveImpactNormal(normalForSource, out Vector2d normal))
            return false;

        Fixed64 constrainedInverseMassA = GetConstrainedInverseMass(normal);
        Fixed64 constrainedInverseMassB = target.GetConstrainedInverseMass(normal);
        Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
        Vector2d targetLinearVelocity = target.GetContinuousCollisionImpactLinearVelocity(frameFraction);
        bool inverseMassResolved = Fixed64.TryAdd(
            constrainedInverseMassA,
            constrainedInverseMassB,
            out Fixed64 inverseMass);
        bool relativeVelocityResolved = Vector2d.TrySubtract(
            _linearVelocity,
            targetLinearVelocity,
            out Vector2d relativeVelocity);
        if (!(inverseMassResolved & relativeVelocityResolved))
        {
            return false;
        }

        Fixed64 normalVelocity = Vector2d.Dot(relativeVelocity, normal);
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

        Vector2d sourceResponseNormal = ProjectLinearMotion(normal);
        Vector2d targetResponseNormal = target.ProjectLinearMotion(-normal);
        bool sourceDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            sourceResponseNormal,
            responseSpeed,
            EffectiveInverseMass,
            inverseMass,
            out Vector2d sourceVelocityDelta);
        bool targetDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            targetResponseNormal,
            responseSpeed,
            target.EffectiveInverseMass,
            inverseMass,
            out Vector2d targetVelocityDelta);
        if (!(sourceDeltaResolved & targetDeltaResolved))
        {
            return false;
        }

        bool sourceVelocityResolved = Vector2d.TryAdd(
            _linearVelocity,
            sourceVelocityDelta,
            out Vector2d sourcePostLinearVelocity);
        bool sourceTrajectoryAvailable = CanAppendContinuousCollisionFrameSegment(hitElapsedTime);
        if (!(sourceVelocityResolved & sourceTrajectoryAvailable))
        {
            return false;
        }

        Vector2d targetResolvedPosition = default;
        Vector2d targetPostLinearVelocity = targetLinearVelocity;
        Fixed64 targetRotationAtImpact = target.SampleContinuousCollisionRotation(frameFraction);
        Fixed64 targetAngularVelocity = target.GetContinuousCollisionImpactAngularVelocity(frameFraction);
        bool targetStateAvailable = true;
        if (target.CanTranslate)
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

        if (!targetStateAvailable)
        {
            return false;
        }

        ValidateContinuousCollisionPosition(sourcePositionAtImpact, sourcePostLinearVelocity, Context.DeltaTime - hitElapsedTime);
        if (target.CanTranslate)
            target.ValidateContinuousCollisionHandoffPosition(targetResolvedPosition, targetPostLinearVelocity, targetAngularVelocity, remainingTime, targetRotationAtImpact);

        _ = target.CanTranslate
            ? Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(this, target)
            : Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(this);

        ApplyContinuousCollisionSourceResponse(
            sourcePositionAtImpact,
            sourcePostLinearVelocity,
            hitElapsedTime);
        if (target.CanTranslate)
        {
            target.ApplyContinuousCollisionHandoffStateReserved(
                targetResolvedPosition,
                targetRotationAtImpact,
                targetPostLinearVelocity,
                targetAngularVelocity,
                remainingTime,
                ignoredCollider2D: Collider);
        }

        return true;
    }

    internal bool TryApplyContinuousCollisionMixed3DResponse(
        SolidBody target,
        Vector2d normalForSource,
        Vector2d sourcePositionAtImpact,
        Vector3d targetPositionAtImpact,
        Fixed64 hitElapsedTime,
        Fixed64 remainingTime,
        in PhysicsMixedHit mixedHit = default)
    {
        if (Collider is LSCompoundCollider2D || target.Collider is LSCompoundCollider or LSMeshCollider)
            return TryApplyMixedTranslationalManifoldResponse(target, sourcePositionAtImpact,
                targetPositionAtImpact, hitElapsedTime, remainingTime);
        // The moving-pair search certified a single primitive contact at this TOI.
        // Preserve its two anchors and world normal before planar projection.
        if (mixedHit.Normal3DTo2D.Y != Fixed64.Zero)
        {
            var contact = new MixedContact(mixedHit.Anchor3D, mixedHit.Anchor2D, mixedHit.Normal3DTo2D, Fixed64.Zero);
            return TryApplyMixedTranslationalManifoldResponse(target, sourcePositionAtImpact,
                targetPositionAtImpact, hitElapsedTime, remainingTime, contact);
        }
        bool normalResolved = ContinuousCollisionImpulsePolicy.TryResolveImpactNormal(
            normalForSource,
            out Vector2d normal);
        Vector3d normal3D = normal.ToVector3d(Fixed64.Zero);
        Fixed64 constrainedInverseMassA = GetConstrainedInverseMass(normal);
        Fixed64 constrainedInverseMassB = target.GetConstrainedInverseMass(normal3D);
        Fixed64 frameFraction = ResolveContinuousCollisionFrameFraction(hitElapsedTime);
        Vector3d targetVelocity = target.GetContinuousCollisionImpactLinearVelocity(
            frameFraction);
        bool inverseMassResolved = Fixed64.TryAdd(
            constrainedInverseMassA,
            constrainedInverseMassB,
            out Fixed64 inverseMass);
        bool relativeVelocityResolved = Vector3d.TrySubtract(
            _linearVelocity.ToVector3d(Fixed64.Zero),
            targetVelocity,
            out Vector3d relativeVelocity);
        Fixed64 normalVelocity = Vector3d.Dot(relativeVelocity, normal3D);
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
        Vector2d sourceResponseNormal = ProjectLinearMotion(normal);
        Vector3d targetResponseNormal = target.ProjectLinearMotion(-normal3D);
        bool sourceDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            sourceResponseNormal,
            responseSpeed,
            EffectiveInverseMass,
            inverseMass,
            out Vector2d sourceVelocityDelta);
        bool targetDeltaResolved = ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            targetResponseNormal,
            responseSpeed,
            target.EffectiveInverseMass,
            inverseMass,
            out Vector3d targetVelocityDelta);
        bool sourceVelocityResolved = Vector2d.TryAdd(
            _linearVelocity,
            sourceVelocityDelta,
            out Vector2d sourcePostLinearVelocity);
        bool sourceTrajectoryAvailable = CanAppendContinuousCollisionFrameSegment(hitElapsedTime);
        Vector3d targetResolvedPosition = default;
        Vector3d targetPostLinearVelocity = targetVelocity;
        FixedQuaternion targetRotationAtImpact = target.SampleContinuousCollisionRotation(frameFraction);
        Vector3d targetAngularVelocity = target.GetContinuousCollisionImpactAngularVelocity(frameFraction);
        bool targetStateAvailable = true;
        if (target.CanTranslate)
        {
            bool targetVelocityResolved = Vector3d.TryAdd(
                targetVelocity,
                targetVelocityDelta,
                out targetPostLinearVelocity);
            bool targetTrajectoryAvailable = target.CanApplyContinuousCollisionHandoff(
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
        if (target.CanTranslate)
            target.ValidateContinuousCollisionHandoffPosition(targetResolvedPosition, targetPostLinearVelocity, targetAngularVelocity, remainingTime, targetRotationAtImpact);

        _ = Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(this);
        if (target.CanTranslate)
            _ = Context.Physics.TryReserveContinuousCollisionCandidateRefresh(target);

        ApplyContinuousCollisionSourceResponse(
            sourcePositionAtImpact,
            sourcePostLinearVelocity,
            hitElapsedTime);
        if (target.CanTranslate)
        {
            target.ApplyContinuousCollisionHandoffReserved(
                targetResolvedPosition,
                targetRotationAtImpact,
                targetPostLinearVelocity,
                targetAngularVelocity,
                remainingTime,
                ignoredCollider2D: Collider);
        }

        return true;
    }

    private void ApplyContinuousCollisionSourceResponse(
        Vector2d positionAtImpact,
        Vector2d postLinearVelocity,
        Fixed64 elapsedTime)
    {
        postLinearVelocity = ProjectLinearMotion(postLinearVelocity);
        WakeFromCollision();
        _linearVelocity = postLinearVelocity;
        RefreshLinearSpeed();
        UpdateContinuousCollisionFrameTrajectory(positionAtImpact, _linearVelocity, elapsedTime);
        Context.Physics2D.RefreshContinuousCollisionCandidate(this);
    }

    // The straight cast holds the initial orientation. Freeze the actual impact pose,
    // including the origin's turn around its pivot, without clearing next-step spin.
    private void ClampTranslationalTrajectory(Vector2d castPosition, Fixed64 elapsedTime)
    {
        Fixed64 rotation = SampleContinuousCollisionRotation(ResolveContinuousCollisionFrameFraction(elapsedTime));
        Vector2d position = ResolveMotionPosition(castPosition, Vector2d.Zero, _rotation, rotation);
        AppendContinuousCollisionFrameSegment(position, rotation, Vector2d.Zero, Fixed64.Zero, elapsedTime);
        Context.Physics2D.RefreshContinuousCollisionCandidate(this);
    }

    private void UpdateContinuousCollisionFrameTrajectory(
        Vector2d positionAtElapsedTime,
        Vector2d velocity,
        Fixed64 elapsedTime)
    {
        AppendContinuousCollisionFrameSegment(
            positionAtElapsedTime,
            velocity,
            elapsedTime);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Fixed64 ResolveContinuousCollisionFrameFraction(Fixed64 hitElapsedTime) =>
        FixedMath.Clamp01(hitElapsedTime / Context.DeltaTime);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Fixed64 ResolveContinuousCollisionRestitution(SolidBody2D target, Fixed64 closingSpeed)
    {
        if (closingSpeed <= Context.Settings.RestitutionVelocityThreshold)
            return Fixed64.Zero;

        return PhysicsMaterial.CombineRestitution(Collider.Material, target.Collider.Material);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private Fixed64 ResolveContinuousCollisionRestitution(SolidBody target, Fixed64 closingSpeed)
    {
        if (closingSpeed <= Context.Settings.RestitutionVelocityThreshold)
            return Fixed64.Zero;

        return PhysicsMaterial.CombineRestitution(Collider.Material, target.Collider.Material);
    }

    private void RemoveClosingContinuousCollisionVelocity(Vector2d normal)
    {
        if (normal.MagnitudeSquared <= Fixed64.Epsilon)
            return;

        Fixed64 closingSpeed = Vector2d.Dot(_linearVelocity, normal);
        if (closingSpeed >= Fixed64.Zero)
            return;

        _linearVelocity -= normal * closingSpeed;
        RefreshLinearSpeed();
    }

}
