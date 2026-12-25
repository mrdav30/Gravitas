//=======================================================================
// SolidBody2D.ContinuousCollision.Rotational.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Support;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas;

/// <content>Searches planar trajectories for the earliest rotational contact and resolves the resulting motion.</content>
public sealed partial class SolidBody2D
{
    /// <summary>Gets whether body rotation leaves this collider's occupied geometry unchanged.</summary>
    internal bool HasRotationInvariantCollider =>
        Collider is LSCircleCollider2D circle && circle.ScaledLocalOffset == MotionPivot;

    /// <summary>Reports whether the conservative source sweep admits a rotating target owned by this source.</summary>
    internal bool HasNearbyRotationalContinuousCollisionTarget(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 pivotRadius)
    {
        SwiftList<int> candidateIds = Context.Physics2D.QueryPlanarContinuousCollisionCandidates(
            DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
                startPosition,
                displacement,
                pivotRadius));
        for (int i = 0; i < candidateIds.Count; i++)
        {
            SolidBody2D target = Context.Physics2D.GetContinuousCollisionCandidate(candidateIds[i]);
            if (IsRotatingContinuousCollisionTarget(target))
            {
                return true;
            }
        }

        if (!Context.Settings.RuntimeMode.RunsMixedContacts())
            return false;

        Vector3d start3D = new(startPosition.X, Collider.MixedSlabCenterY, startPosition.Y);
        Vector3d end3D = new(
            startPosition.X + displacement.X,
            Collider.MixedSlabCenterY,
            startPosition.Y + displacement.Y);
        FixedBoundVolume bounds = DynamicCcdCandidateIndex.CreateBoundsBetween(
            start3D,
            end3D,
            new Vector3d(pivotRadius, Collider.MixedHalfThickness, pivotRadius));
        candidateIds = Context.Physics.QueryContinuousCollisionCandidates(bounds);
        for (int i = 0; i < candidateIds.Count; i++)
        {
            SolidBody target = Context.Physics.GetContinuousCollisionCandidate(candidateIds[i]);
            if (IsRotatingContinuousCollisionTarget(target))
                return true;
        }

        return false;
    }

    private bool IsRotatingContinuousCollisionTarget(SolidBody2D target)
    {
        if (ReferenceEquals(target, this)
            || !IsMovingRotationalContinuousCollisionTarget(target))
        {
            return false;
        }

        target.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
        return !target.HasRotationInvariantCollider && target.HasContinuousCollisionRotationalMotion;
    }

    private bool IsRotatingContinuousCollisionTarget(SolidBody target)
    {
        if (!IsMovingMixedRotationalContinuousCollisionTarget(target))
            return false;

        target.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
        return !target.HasRotationInvariantCollider && target.HasContinuousCollisionRotationalMotion;
    }

    private bool ShouldUseRotationalContinuousCollisionArbiter(
        Vector2d startPosition,
        Vector2d proposedPosition,
        Fixed64 startRotation,
        Fixed64 proposedRotation,
        bool forceContinuous)
    {
        ContinuousCollisionMode mode = ContinuousCollisionMode.Continuous;
        if (!forceContinuous && !ShouldUseContinuousCollision(out mode))
            return false;

        Fixed64 pivotRadius = ResolveContinuousCollisionProxyRadius();
        if (pivotRadius <= Fixed64.Epsilon)
            return false;

        Vector2d displacement = proposedPosition - startPosition;
        // Centered circles do not sweep new geometry when they turn. Nearby
        // rotating targets still require the shared rotational arbiter below.
        Fixed64 angularDistance = HasRotationInvariantCollider
            ? Fixed64.Zero
            : (proposedRotation - startRotation).Abs();
        bool sourceTurns = HasContinuousCollisionTurn(angularDistance);
        bool targetRequiresRotationalSampling = !sourceTurns
            && HasNearbyRotationalContinuousCollisionTarget(
                startPosition,
                displacement,
                pivotRadius);
        if (!sourceTurns && !targetRequiresRotationalSampling)
            return false;

        Fixed64 angularArcLength = angularDistance * pivotRadius;
        if (!targetRequiresRotationalSampling
            && angularArcLength <= Fixed64.Epsilon)
            return false;
        if (targetRequiresRotationalSampling)
            return true;

        if (mode != ContinuousCollisionMode.Auto)
            return true;

        Fixed64 geometryRadius = Collider.CanonicalPivotProxyRadius;
        return angularArcLength > geometryRadius
            || !ContinuousCollisionMath.IsWithinProxyRadius(
                displacement,
                displacement.MagnitudeSquared,
                geometryRadius);
    }

    private bool TryResolveRotationalContinuousCollision(
        Vector2d startPosition,
        ref Vector2d proposedPosition,
        Fixed64 startRotation,
        ref Fixed64 proposedRotation) =>
        TryResolveRotationalContinuousCollision(
            startPosition,
            ref proposedPosition,
            startRotation,
            ref proposedRotation,
            Context.DeltaTime,
            Fixed64.Zero,
            forceContinuous: false);

    private bool TryResolveRotationalContinuousCollision(
        Vector2d startPosition,
        ref Vector2d proposedPosition,
        Fixed64 startRotation,
        ref Fixed64 proposedRotation,
        Fixed64 remainingTime,
        Fixed64 elapsedTime,
        bool forceContinuous)
    {
        Vector2d originalPosition = _position;
        Fixed64 originalRotation = _rotation;
        LSCollider2D? originalIgnoredCollider = _continuousCollisionHandoffIgnoredCollider2D;
        LSCollider? originalIgnoredMixedCollider = _continuousCollisionHandoffIgnoredCollider3D;
        _resolvedMixedSurfaceFamilies?.Clear();
        bool resolved = false;
        Vector2d currentPosition = startPosition;
        Fixed64 currentRotation = startRotation;
        Fixed64 pivotRadius = ResolveContinuousCollisionProxyRadius();
        Vector2d kinematicLinearVelocity = (proposedPosition - startPosition) / remainingTime;
        Fixed64 kinematicAngularVelocity =
            CanonicalizeRotation(proposedRotation - startRotation) / remainingTime;
        Vector2d motionSegmentStartPosition = startPosition;
        Fixed64 motionSegmentStartRotation = startRotation;
        Fixed64 motionSegmentStartElapsedTime = elapsedTime;
        Vector2d motionSegmentLinearVelocity = IsKinematic
            ? kinematicLinearVelocity
            : ProjectLinearMotion(_linearVelocity);
        Fixed64 motionSegmentAngularVelocity = IsKinematic
            ? kinematicAngularVelocity
            : _angularVelocity;
        int maxToiIterations = Context.Settings.ContinuousCollisionMaxToiIterations;
        int conservativeRefinementCount = 0;
        bool reuseCandidates = false;
        int hitCount = 0;
        try
        {
            while (remainingTime > Fixed64.Epsilon)
            {
                Fixed64 segmentEndElapsedTime = elapsedTime + remainingTime;
                Fixed64 segmentElapsedTime = segmentEndElapsedTime
                    - motionSegmentStartElapsedTime;
                Fixed64 segmentEndRotation = CanonicalizeRotation(
                    motionSegmentStartRotation
                    + motionSegmentAngularVelocity * segmentElapsedTime);
                Vector2d segmentEnd = ResolveMotionPosition(motionSegmentStartPosition,
                    motionSegmentLinearVelocity * segmentElapsedTime, motionSegmentStartRotation, segmentEndRotation);
                Vector2d displacement = MotionPivot == Vector2d.Zero
                    ? segmentEnd - currentPosition
                    : motionSegmentLinearVelocity * remainingTime;
                Fixed64 angularDelta = motionSegmentAngularVelocity * remainingTime;
                Fixed64 angularDistance = angularDelta.Abs();
                if (!HasContinuousCollisionTurn(angularDistance))
                {
                    angularDelta = Fixed64.Zero;
                    angularDistance = Fixed64.Zero;
                }
                if (HasRotationInvariantCollider)
                    angularDistance = Fixed64.Zero;
                if (!reuseCandidates)
                    hitCount = GatherRotationalContinuousCollisionCandidates(
                        currentPosition,
                        segmentEnd,
                        displacement,
                        pivotRadius);
                Fixed64 safeTime = Fixed64.Zero;
                Contact2D contact = default;
                bool hasContact = false;
                Fixed64 contactTime = Fixed64.Zero;
                LSCollider2D? target = null;
                bool foundSameDimension = hitCount != 0
                    && TryFindEarliestRotationalContinuousCollision(
                        currentPosition,
                        displacement,
                        currentRotation,
                        angularDelta,
                        angularDistance,
                        pivotRadius,
                        elapsedTime,
                        remainingTime,
                        out safeTime,
                        out contact,
                        out hasContact,
                        out contactTime,
                        out target);
                bool foundMixed = TryFindEarliestMixedRotationalContinuousCollision(
                    currentPosition,
                    displacement,
                    currentRotation,
                    angularDelta,
                    angularDistance,
                    pivotRadius,
                    elapsedTime,
                    remainingTime,
                    reuseCandidates,
                    out RotationalMixed3DHit mixedHit);
                reuseCandidates = false;
                // 2D targets precede 3D targets at equal normalized time.
                bool useMixed = foundMixed
                    && (!foundSameDimension || mixedHit.SafeTime < safeTime);
                if (!foundSameDimension && !foundMixed)
                {
                    currentPosition = segmentEnd;
                    currentRotation = segmentEndRotation;
                    break;
                }

                Fixed64 conservativeTime = useMixed ? mixedHit.SafeTime : safeTime;
                Fixed64 witnessedTime = useMixed ? mixedHit.ContactTime : contactTime;
                bool responseWitnessIsEarliest = witnessedTime == conservativeTime;
                bool canResolveMovingPair = responseWitnessIsEarliest && (useMixed
                    ? mixedHit.HasClosingContact
                        && TryApplyMixedRotationalContinuousCollisionResponse(
                            mixedHit.Target,
                            mixedHit.Contact,
                            mixedHit.ContactTime,
                            currentPosition,
                            displacement,
                            currentRotation,
                            angularDelta,
                            elapsedTime,
                            remainingTime,
                            manifold: mixedHit.Manifold)
                    : hasContact
                        && target!.Body is SolidBody2D targetBody
                        && TryApplyRotationalContinuousCollisionResponse(
                            targetBody,
                            contact,
                            contactTime,
                            currentPosition,
                            currentRotation,
                            displacement,
                            angularDelta,
                            elapsedTime,
                            remainingTime));
                bool deferUnresolvedWitness = !responseWitnessIsEarliest
                    && witnessedTime > conservativeTime
                    && conservativeTime > Fixed64.Epsilon
                    && conservativeRefinementCount
                        < ContinuousCollisionMath.RotationalIntervalMaxDepth;
                Fixed64 eventTime = canResolveMovingPair
                    ? witnessedTime
                    : conservativeTime;
                Fixed64 consumedTime = remainingTime * eventTime;
                Fixed64 impactElapsedTime = elapsedTime + consumedTime;
                if (!canResolveMovingPair
                    && !deferUnresolvedWitness
                    && !CanAppendContinuousCollisionFrameSegment(impactElapsedTime))
                {
                    // No room for a new cut. Replace the last stored segment
                    // at its start, discarding any provisional refinement.
                    LastContinuousCollisionToiIterationLimitReached = true;
                    currentPosition = motionSegmentStartPosition;
                    currentRotation = motionSegmentStartRotation;
                    AppendContinuousCollisionFrameSegment(currentPosition, currentRotation,
                        Vector2d.Zero, Fixed64.Zero, motionSegmentStartElapsedTime);
                    Context.Physics2D.RefreshContinuousCollisionCandidate(this);
                    break;
                }

                Fixed64 impactSegmentElapsedTime = impactElapsedTime
                    - motionSegmentStartElapsedTime;
                currentRotation = CanonicalizeRotation(
                    motionSegmentStartRotation
                    + motionSegmentAngularVelocity * impactSegmentElapsedTime);
                currentPosition = ResolveMotionPosition(motionSegmentStartPosition,
                    motionSegmentLinearVelocity * impactSegmentElapsedTime, motionSegmentStartRotation, currentRotation);
                resolved = true;

                Fixed64 remainingAfterImpact = remainingTime - consumedTime;
                if (deferUnresolvedWitness)
                {
                    conservativeRefinementCount++;
                    // Pure rotation keeps the candidate proxy unchanged; responses regather.
                    reuseCandidates = displacement == Vector2d.Zero;
                    remainingTime = remainingAfterImpact;
                    elapsedTime = impactElapsedTime;
                    continue;
                }

                LastContinuousCollisionToiIterationCount++;
                if (!canResolveMovingPair)
                {
                    bool unresolvedInterval = !responseWitnessIsEarliest
                        || !(useMixed ? mixedHit.HasContact : hasContact)
                        || useMixed && !mixedHit.HasClosingContact;
                    if (unresolvedInterval)
                    {
                        // A later witness cannot supply a response at this frontier.
                        // Retain momentum while the stationary tail bounds this frame.
                        LastContinuousCollisionToiIterationLimitReached =
                            remainingAfterImpact > Fixed64.Epsilon;
                        if (LastContinuousCollisionToiIterationLimitReached)
                            Context.Physics2D.ReportContinuousCollisionIterationLimit();
                    }
                    else if (!IsKinematic)
                    {
                        StopRotationalContinuousCollision(
                            useMixed
                                ? mixedHit.Contact.Normal3DTo2D.ToVector2d()
                                : -contact.Normal);
                    }
                    AppendContinuousCollisionFrameSegment(
                        currentPosition,
                        currentRotation,
                        Vector2d.Zero,
                        Fixed64.Zero,
                        impactElapsedTime);
                    Context.Physics2D.RefreshContinuousCollisionCandidate(this);
                    break;
                }

                if (!IsKinematic)
                {
                    // At the iteration limit the committed pose stops at
                    // impact. Later sources must see that same stationary tail.
                    bool clamped = LastContinuousCollisionToiIterationCount >= maxToiIterations;
                    AppendContinuousCollisionFrameSegment(
                        currentPosition,
                        currentRotation,
                        clamped ? Vector2d.Zero : _linearVelocity,
                        clamped ? Fixed64.Zero : _angularVelocity,
                        impactElapsedTime);
                    Context.Physics2D.RefreshContinuousCollisionCandidate(this);
                    motionSegmentStartPosition = currentPosition;
                    motionSegmentStartRotation = currentRotation;
                    motionSegmentStartElapsedTime = impactElapsedTime;
                    motionSegmentLinearVelocity = ProjectLinearMotion(_linearVelocity);
                    motionSegmentAngularVelocity = _angularVelocity;
                    pivotRadius = ResolveContinuousCollisionProxyRadius();
                }

                if (useMixed)
                {
                    _continuousCollisionHandoffIgnoredCollider3D = mixedHit.Target;
                    _continuousCollisionHandoffIgnoredCollider2D = null;
                }
                else
                {
                    _resolvedMixedSurfaceFamilies?.Clear();
                    _continuousCollisionHandoffIgnoredCollider2D = target;
                    _continuousCollisionHandoffIgnoredCollider3D = null;
                }
                remainingTime = remainingAfterImpact;
                elapsedTime = impactElapsedTime;
                if (LastContinuousCollisionToiIterationCount >= maxToiIterations)
                {
                    LastContinuousCollisionToiIterationLimitReached = remainingTime > Fixed64.Epsilon;
                    if (IsKinematic)
                    {
                        currentPosition = proposedPosition;
                        currentRotation = proposedRotation;
                    }
                    break;
                }
            }

            proposedPosition = currentPosition;
            proposedRotation = currentRotation;
            return resolved;
        }
        finally
        {
            _resolvedMixedSurfaceFamilies?.Clear();
            _continuousCollisionHandoffIgnoredCollider2D = originalIgnoredCollider;
            _position = originalPosition;
            _rotation = originalRotation;
            Collider.RebuildRuntimeShapeOnly();
            _continuousCollisionHandoffIgnoredCollider3D = originalIgnoredMixedCollider;
        }
    }

    private bool TryResolveKinematicRotationalContinuousCollision(
        Vector2d startPosition,
        ref Vector2d proposedPosition,
        Fixed64 startRotation,
        ref Fixed64 proposedRotation)
        => TryResolveRotationalContinuousCollision(
            startPosition,
            ref proposedPosition,
            startRotation,
            ref proposedRotation,
            Context.DeltaTime,
            Fixed64.Zero,
            forceContinuous: true);

    internal int GatherRotationalContinuousCollisionCandidates(
        Vector2d startPosition,
        Vector2d proposedPosition,
        Vector2d displacement,
        Fixed64 pivotRadius)
    {
        _rotationalContinuousCollisionCandidateIds.FastClear();
        // The live root registry cannot supply another target when it contains only this source.
        if (Context.Physics2D.ColliderCount == 1
            && ReferenceEquals(Context.Physics2D.GetColliderByServiceIndex(0), Collider))
        {
            _continuousCollisionHits.Clear();
            _continuousCollisionHitCount = 0;
            return 0;
        }

        int staticHitCount = displacement.MagnitudeSquared <= Fixed64.Epsilon
            ? Context.Query2D.OverlapCircleAgainstStaticAll(
                startPosition,
                pivotRadius,
                PhysicsLayerMask.All,
                _continuousCollisionHits,
                Collider,
                includeTriggers: false)
            : Context.Query2D.SweepCircleAgainstStaticAll(
                startPosition,
                proposedPosition,
                pivotRadius,
                PhysicsLayerMask.All,
                _continuousCollisionHits,
                Collider,
                includeTriggers: false);

        _continuousCollisionHitCount = staticHitCount;
        SwiftList<int> candidateIds = Context.Physics2D.QueryPlanarContinuousCollisionCandidates(
            DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
                startPosition,
                displacement,
                pivotRadius));
        _rotationalContinuousCollisionCandidateIds.EnsureCapacity(candidateIds.Count);
        for (int i = 0; i < candidateIds.Count; i++)
        {
            int candidateId = candidateIds[i];
            if (candidateId != DynamicId)
                _rotationalContinuousCollisionCandidateIds.Add(candidateId);
        }

        return staticHitCount + _rotationalContinuousCollisionCandidateIds.Count;
    }

    private bool TryFindEarliestRotationalContinuousCollision(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularDistance,
        Fixed64 pivotRadius,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        out Fixed64 safeTime,
        out Contact2D contact,
        out bool hasContact,
        out Fixed64 contactTime,
        out LSCollider2D? hitTarget)
    {
        safeTime = Fixed64.Zero;
        contact = default;
        hasContact = false;
        contactTime = Fixed64.Zero;
        hitTarget = null;

        bool foundCollision = false;
        Fixed64 earliestTime = Fixed64.One;
        int earliestTargetId = int.MaxValue;
        Contact2D earliestContact = default;
        bool earliestHasContact = false;
        Fixed64 earliestContactTime = Fixed64.Zero;
        LSCollider2D? earliestTarget = null;

        int staticHitCount = _continuousCollisionHits.Count;
        Fixed64 sourceRadius = ResolveAngularMotionRadius(pivotRadius);
        bool hasRootBound = ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
            displacement, angularDistance, sourceRadius, Fixed64.One, out Fixed64 rootBound);
        var sourceMotion = (sourceRadius, rootBound, hasRootBound);
        // Candidates in this pass share one source trajectory. A new segment
        // (including a clipped remainder) always starts with an empty sample.
        Vector2d? sourceMidpoint = null;
        for (int hitIndex = 0; hitIndex < staticHitCount; hitIndex++)
        {
            Physics2DHit hit = _continuousCollisionHits[hitIndex];
            LSCollider2D target = hit.Collider;
            if (!IsValidContinuousCollisionTarget(target)
                || CanExcludeInvariantTangentialContact(hit, displacement)
                || !TryFindEarliestRotationalContinuousCollisionAgainstTarget(
                    ref sourceMidpoint,
                    target,
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    angularDistance,
                    sourceMotion,
                    elapsedTime,
                    remainingTime,
                    out Fixed64 candidateTime,
                    out Contact2D candidateContact,
                    out bool candidateHasContact,
                    out Fixed64 candidateContactTime))
            {
                continue;
            }

            if (!ContinuousCollisionMath.ShouldReplaceContinuousCollisionHit(
                    candidateTime,
                    target.Id,
                    foundCollision,
                    earliestTime,
                    earliestTargetId))
            {
                continue;
            }

            foundCollision = true;
            earliestTime = candidateTime;
            earliestTargetId = target.Id;
            earliestContact = candidateContact;
            earliestHasContact = candidateHasContact;
            earliestContactTime = candidateContactTime;
            earliestTarget = target;
        }

        for (int candidateIndex = 0;
            candidateIndex < _rotationalContinuousCollisionCandidateIds.Count;
            candidateIndex++)
        {
            int dynamicId = _rotationalContinuousCollisionCandidateIds[candidateIndex];
            SolidBody2D targetBody = Context.Physics2D.GetContinuousCollisionCandidate(dynamicId);
            if (!IsMovingRotationalContinuousCollisionTarget(targetBody)
                || ColliderSettings2D.GetCollisionType(
                    Collider.Shape,
                    targetBody.Collider.Shape) == CollisionType2D.None
                || !TryFindEarliestRotationalContinuousCollisionAgainstTarget(
                    ref sourceMidpoint,
                    targetBody.Collider,
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    angularDistance,
                    sourceMotion,
                    elapsedTime,
                    remainingTime,
                    out Fixed64 candidateTime,
                    out Contact2D candidateContact,
                    out bool candidateHasContact,
                    out Fixed64 candidateContactTime))
            {
                continue;
            }

            if (!ContinuousCollisionMath.ShouldReplaceContinuousCollisionHit(
                    candidateTime,
                    targetBody.Collider.Id,
                    foundCollision,
                    earliestTime,
                    earliestTargetId))
            {
                continue;
            }

            foundCollision = true;
            earliestTime = candidateTime;
            earliestTargetId = targetBody.Collider.Id;
            earliestContact = candidateContact;
            earliestHasContact = candidateHasContact;
            earliestContactTime = candidateContactTime;
            earliestTarget = targetBody.Collider;
        }

        if (!foundCollision)
            return false;

        safeTime = earliestTime;
        contact = earliestContact;
        hasContact = earliestHasContact;
        contactTime = earliestContactTime;
        hitTarget = earliestTarget;
        return true;
    }

    private bool TryFindEarliestRotationalContinuousCollisionAgainstTarget(
        ref Vector2d? sourceMidpoint,
        LSCollider2D target,
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularDistance,
        (Fixed64 Radius, Fixed64 RootBound, bool HasRootBound) sourceMotion,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        out Fixed64 safeTime,
        out Contact2D contact,
        out bool hasContact,
        out Fixed64 contactTime)
    {
        safeTime = Fixed64.Zero;
        contact = default;
        hasContact = false;
        contactTime = Fixed64.Zero;
        SolidBody2D? targetBody = target.Body;
        bool samplesTargetMotion = targetBody != null
            && IsMovingRotationalContinuousCollisionTarget(targetBody);
        Vector2d originalTargetPosition = targetBody?._position ?? Vector2d.Zero;
        Fixed64 originalTargetRotation = targetBody?._rotation ?? Fixed64.Zero;
        Fixed64 targetRadius = Fixed64.Zero;
        if (samplesTargetMotion)
        {
            targetBody!.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
            targetRadius = targetBody.ResolveAngularMotionRadius();
        }

        bool sampledPair = false;
        try
        {
            Span<RotationalInterval> intervals =
                stackalloc RotationalInterval[
                    ContinuousCollisionMath.RotationalIntervalMaxDepth + 2];
            int intervalCount = 1;
            int processedNodeCount = 0;
            bool hasKnownContact = false;
            Fixed64 knownContactTime = Fixed64.One;
            Contact2D knownContact = default;
            intervals[0] = new RotationalInterval(
                Fixed64.Zero,
                Fixed64.One,
                depth: 0);

            while (intervalCount > 0)
            {
                RotationalInterval interval = intervals[--intervalCount];
                Fixed64 midpoint = (interval.LowerTime + interval.UpperTime) * Fixed64.Half;
                Fixed64 intervalSpan = interval.UpperTime - interval.LowerTime;
                Fixed64 midpointFrameFraction = ResolveRotationalFrameFraction(
                    elapsedTime,
                    remainingTime,
                    midpoint);
                processedNodeCount++;

                Fixed64 motionBound = sourceMotion.RootBound;
                bool hasMotionBound = interval.Depth == 0
                    ? sourceMotion.HasRootBound
                    : ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                        displacement, angularDistance, sourceMotion.Radius, intervalSpan, out motionBound);
                if (hasMotionBound && samplesTargetMotion)
                {
                    Fixed64 lowerFrameFraction = ResolveRotationalFrameFraction(
                        elapsedTime,
                        remainingTime,
                        interval.LowerTime);
                    Fixed64 upperFrameFraction = ResolveRotationalFrameFraction(
                        elapsedTime,
                        remainingTime,
                        interval.UpperTime);
                    bool targetBoundResolved = targetBody!.TryResolveContinuousCollisionMotionBound(
                        lowerFrameFraction,
                        upperFrameFraction,
                        targetRadius,
                        out Fixed64 targetMotionBound);
                    bool combinedBoundResolved = Fixed64.TryAdd(
                        motionBound,
                        targetMotionBound,
                        out motionBound);
                    hasMotionBound = targetBoundResolved & combinedBoundResolved;
                }
                // Only the root can clear the whole segment without publishing either pose.
                if (interval.Depth == 0 && hasMotionBound && samplesTargetMotion
                    && CanSkipCircleSample(ref sourceMidpoint, targetBody!, startPosition, displacement, startRotation,
                        angularDelta, midpointFrameFraction, motionBound))
                    return false;

                sampledPair = true;
                SampleRotationalContinuousPairPose(
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    midpoint,
                    targetBody,
                    midpointFrameFraction,
                    samplesTargetMotion);
                bool sampleHasContact = CollisionDetection2D.TryCollide(
                    Collider,
                    target,
                    out Contact2D sampleContact);
                if (sampleHasContact
                    && (!hasKnownContact || midpoint < knownContactTime))
                {
                    hasKnownContact = true;
                    knownContactTime = midpoint;
                    knownContact = sampleContact;
                }

                if (!sampleHasContact
                    && hasMotionBound
                    && IsRotationalIntervalSeparated(target, motionBound))
                {
                    continue;
                }

                if (ContinuousCollisionMath.TryResolveRotationalSearchLimit(
                        interval,
                        processedNodeCount,
                        hasKnownContact,
                        knownContactTime,
                        out safeTime,
                        out contactTime,
                        out hasContact))
                {
                    contact = knownContact;
                    return true;
                }

                int childDepth = interval.Depth + 1;
                if (sampleHasContact)
                {
                    // A real midpoint contact is already an upper bound. Only the
                    // earlier half can contain an earlier first contact.
                    intervals[intervalCount++] = new RotationalInterval(
                        interval.LowerTime,
                        midpoint,
                        childDepth);
                    continue;
                }

                intervals[intervalCount++] = new RotationalInterval(
                    midpoint,
                    interval.UpperTime,
                    childDepth);
                intervals[intervalCount++] = new RotationalInterval(
                    interval.LowerTime,
                    midpoint,
                    childDepth);
            }

            safeTime = knownContactTime;
            contact = knownContact;
            hasContact = hasKnownContact;
            contactTime = knownContactTime;
            return hasKnownContact;
        }
        finally
        {
            if (sampledPair && targetBody != null)
            {
                targetBody._position = originalTargetPosition;
                targetBody._rotation = originalTargetRotation;
                targetBody.Collider.RebuildRuntimeShapeOnly();
            }
        }
    }

    private bool CanExcludeInvariantTangentialContact(Physics2DHit hit, Vector2d displacement) =>
        HasRotationInvariantCollider
        && MotionPivot == Vector2d.Zero
        && hit.Collider is LSAABBoxCollider2D or LSCircleCollider2D or LSCapsuleCollider2D or LSPolygonCollider2D
        && hit.Normal != Vector2d.Zero
        && !IsClosingContinuousCollisionHit(displacement, hit.Normal);

    internal bool CanSkipCircleSample(ref Vector2d? sourceMidpoint, SolidBody2D target, Vector2d start, Vector2d displacement,
        Fixed64 startRotation, Fixed64 angularDelta, Fixed64 frameFraction, Fixed64 motionBound)
    {
        if (!IsDynamic || !target.IsDynamic
            || Collider is not LSCircleCollider2D circle || target.Collider is not LSCircleCollider2D other)
            return false;

        if (!sourceMidpoint.HasValue)
        {
            ResolveRotationalSample(start, displacement, startRotation, angularDelta, Fixed64.Half,
                out Vector2d position, out Fixed64 rotation);
            if (!circle.TrySampleCenter(position, rotation, out Vector2d center))
                return false;
            sourceMidpoint = center;
        }

        bool targetReady = other.TrySampleCenter(target.SampleContinuousCollisionPosition(frameFraction),
            other.LocalOffset == Vector2d.Zero ? Fixed64.Zero : target.SampleContinuousCollisionRotation(frameFraction),
            out Vector2d targetCenter);
        if (!targetReady)
            return false;

        var scope = new Vector2d(other.ScaledRadius, other.ScaledRadius);
        var bounds = FixedBoundArea.FromCenterAndScopeClippedToDomain(targetCenter, scope);
        return TryGetCirclePairGap(sourceMidpoint.Value, targetCenter, circle.ScaledRadius, other.ScaledRadius,
                bounds.Size, out Fixed64 gap) && gap > motionBound;
    }

    private bool IsRotationalIntervalSeparated(LSCollider2D target, Fixed64 motionBound)
    {
        if (TryGetCirclePairSeparationGap(target, out Fixed64 closestPointGap))
            return closestPointGap > motionBound;

        return ContinuousCollisionBounds.AreSeparated(Collider, target, motionBound);
    }

    private bool TryGetCirclePairSeparationGap(LSCollider2D target, out Fixed64 separationGap)
    {
        if (Collider is LSCircleCollider2D sourceCircle)
            return TryGetCircleSeparationGap(sourceCircle, target, out separationGap);

        if (target is LSCircleCollider2D targetCircle)
            return TryGetCircleSeparationGap(targetCircle, Collider, out separationGap);

        separationGap = default;
        return false;
    }

    internal static bool TryGetCircleSeparationGap(
        LSCircleCollider2D circle,
        LSCollider2D other,
        out Fixed64 separationGap)
    {
        if (other is LSCircleCollider2D otherCircle)
            return TryGetCirclePairGap(circle.Center, otherCircle.Center, circle.ScaledRadius,
                otherCircle.ScaledRadius, other.Bounds.Size, out separationGap);

        Fixed64 distance;
        if (other.ContainsPoint(circle.Center))
        {
            distance = Fixed64.Zero;
        }
        else if (!other.TryGetClosestBoundaryAnchor(
                     circle.Center,
                     out _,
                     out distance))
        {
            separationGap = default;
            return false;
        }

        return TryResolveCircleGap(distance, circle.ScaledRadius, Fixed64.Zero, other.Bounds.Size, out separationGap);
    }

    private static bool TryGetCirclePairGap(Vector2d center, Vector2d otherCenter, Fixed64 radius,
        Fixed64 otherRadius, Vector2d otherSize, out Fixed64 separationGap)
    {
        if (!Vector2d.TryGetDistance(center, otherCenter, out Fixed64 distance))
        {
            separationGap = default;
            return false;
        }

        return TryResolveCircleGap(distance, radius, otherRadius, otherSize, out separationGap);
    }

    private static bool TryResolveCircleGap(Fixed64 distance, Fixed64 radius, Fixed64 otherRadius,
        Vector2d otherSize, out Fixed64 separationGap)
    {
        // An unrepresentable center distance or radius sum cannot certify
        // separation. The uncertainty scale below may saturate only upward.
        if (!Fixed64.TryAdd(
                radius,
                otherRadius,
                out Fixed64 combinedRadius))
        {
            separationGap = default;
            return false;
        }

        Fixed64 rawGap = distance - combinedRadius;
        Fixed64 characteristicScale = distance
            + combinedRadius
            + Vector2d.GetMagnitude(otherSize);
        return ContinuousCollisionMath.TrySubtractClosestFeatureUncertainty(
            rawGap,
            characteristicScale,
            out separationGap);
    }

    private void ResolveRotationalSample(Vector2d start, Vector2d displacement, Fixed64 startRotation,
        Fixed64 angularDelta, Fixed64 time, out Vector2d position, out Fixed64 rotation)
    {
        rotation = CanonicalizeRotation(startRotation + angularDelta * time);
        position = ResolveMotionPosition(start, displacement * time, startRotation, rotation);
    }

    private void SampleRotationalContinuousPairPose(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 sampleTime,
        SolidBody2D? targetBody,
        Fixed64 targetFrameFraction,
        bool samplesTargetMotion)
    {
        ResolveRotationalSample(startPosition, displacement, startRotation, angularDelta, sampleTime,
            out _position, out _rotation);
        Collider.RebuildRuntimeShapeOnly();

        if (!samplesTargetMotion)
            return;

        targetBody!._position = targetBody.SampleContinuousCollisionPosition(targetFrameFraction);
        targetBody._rotation = targetBody.SampleContinuousCollisionRotation(targetFrameFraction);
        targetBody.Collider.RebuildRuntimeShapeOnly();
    }

    private bool IsMovingRotationalContinuousCollisionTarget(SolidBody2D target)
    {
        // Query/index admission has already validated an active, nonself target.
        if (target.IsKinematic)
            target.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);

        return (IsKinematic || !target.ShouldOwnContinuousCollisionMovingPair(
                HasContinuousCollisionRotationalMotion))
            && !ContinuousCollisionCandidateOrdering.IsIgnoredTarget(
                target.Collider,
                _continuousCollisionHandoffIgnoredCollider2D)
            && !target.Collider.IsTrigger
            && Context.Physics2D.RequireCollisionPair(Collider, target.Collider)
            && (target.IsKinematic
                ? target.HasContinuousCollisionMotion
                : target.IsDynamic);
    }

}
