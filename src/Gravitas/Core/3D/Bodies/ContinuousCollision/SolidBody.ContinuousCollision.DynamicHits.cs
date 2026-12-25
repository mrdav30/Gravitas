//=======================================================================
// SolidBody.ContinuousCollision.DynamicHits.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <content>Evaluates relative motion against moving 3D and mixed targets.</content>
public partial class SolidBody
{
    private bool TryGetFirstDynamicContinuousCollisionHit(
        Vector3d startPosition,
        Vector3d proposedPosition,
        Fixed64 proxyRadius,
        Fixed64 elapsedFrameFraction,
        out Physics3DHit hit,
        out Fixed64 closingSpeed)
    {
        hit = default;
        closingSpeed = Fixed64.Zero;

        Vector3d sourceDisplacement = proposedPosition - startPosition;
        Fixed64 sourceLength = sourceDisplacement.Magnitude;
        bool found = false;
        Physics3DHit best = default;
        Fixed64 bestClosingSpeed = Fixed64.Zero;
        long token = Context.LateSimulateToken;
        SwiftList<int> candidateIds = Context.Physics.QueryContinuousCollisionCandidates(
            DynamicCcdCandidateIndex.CreateSweptSphereBounds(startPosition, sourceDisplacement, proxyRadius));
        for (int candidateIndex = 0; candidateIndex < candidateIds.Count; candidateIndex++)
        {
            int dynamicId = candidateIds[candidateIndex];
            SolidBody target = Context.Physics.GetContinuousCollisionCandidate(dynamicId);
            if (!IsEligibleDynamicContinuousCollisionTarget(target))
            {
                continue;
            }

            target.EnsureContinuousCollisionFramePrepared(token);
            if (!TryGetDynamicRelativeContinuousCollisionHit(
                    target,
                    startPosition,
                    sourceDisplacement,
                    proxyRadius,
                    sourceLength,
                    elapsedFrameFraction,
                    out Physics3DHit candidate,
                    out Fixed64 candidateClosingSpeed))
                continue;

            if (!ContinuousCollisionCandidateOrdering.ShouldReplaceHit(candidate, candidateClosingSpeed, true, found, best, bestClosingSpeed))
                continue;

            best = candidate;
            bestClosingSpeed = candidateClosingSpeed;
            found = true;
        }

        hit = best;
        closingSpeed = bestClosingSpeed;
        return found;
    }

    internal bool TryGetDynamicRelativeContinuousCollisionHit(
        SolidBody target,
        Vector3d sourceStart,
        Vector3d sourceDisplacement,
        Fixed64 sourceRadius,
        Fixed64 sourceLength,
        Fixed64 queryStartFraction,
        out Physics3DHit hit,
        out Fixed64 closingSpeed)
    {
        hit = default;
        closingSpeed = Fixed64.Zero;
        Vector3d sourceEnd = sourceStart + sourceDisplacement;
        Fixed64 targetRadius = target.ResolveContinuousCollisionProxyRadius();
        var sourceSphere = Collider as LSSphereCollider;
        var targetSphere = target.Collider as LSSphereCollider;
        bool radialPair = sourceSphere != null && targetSphere != null;
        bool refineProxy = !radialPair && (sourceSphere != null || targetSphere != null
            || IsExactConvexSourceSupported(Collider));

        Vector3d originalSourcePosition = Position3d;
        FixedQuaternion originalSourceRotation = Rotation;
        bool originalSourcePositionMutated = _positionMutated;
        bool originalSourceRotationMutated = _rotationMutated;
        Vector3d originalTargetPosition = target.Position3d;
        FixedQuaternion originalTargetRotation = target.Rotation;
        bool originalTargetPositionMutated = target._positionMutated;
        bool originalTargetRotationMutated = target._rotationMutated;

        try
        {
            target.GetContinuousCollisionTrajectorySegmentRange(
                queryStartFraction,
                out int segmentStartIndex,
                out int segmentEndExclusive);
            for (int segmentIndex = segmentStartIndex;
                segmentIndex < segmentEndExclusive;
                segmentIndex++)
            {
                ContinuousCollisionMotionSegment3D segment =
                    target.GetContinuousCollisionTrajectorySegment(segmentIndex);
                ContinuousCollisionMath.ClipTranslationalTrajectoryInterval(
                    queryStartFraction,
                    segment.StartFraction,
                    segment.EndFraction,
                    out Fixed64 overlapStart,
                    out Fixed64 overlapEnd,
                    out Fixed64 sourceStartTime,
                    out Fixed64 sourceEndTime);

                Vector3d sourceSegmentStart = Vector3d.Lerp(
                    sourceStart,
                    sourceEnd,
                    sourceStartTime);
                Vector3d sourceSegmentEnd = Vector3d.Lerp(
                    sourceStart,
                    sourceEnd,
                    sourceEndTime);
                Vector3d sourceSegmentDisplacement =
                    ContinuousCollisionSweepRange.ValidateEndpoint(
                        sourceSegmentStart,
                        sourceSegmentEnd,
                        out Fixed64 sourceSegmentLength);
                Vector3d targetStart = segment.SamplePosition(overlapStart);
                Vector3d targetEnd = segment.SamplePosition(overlapEnd);
                Vector3d targetDisplacement =
                    ContinuousCollisionSweepRange.ValidateEndpoint(
                        targetStart,
                        targetEnd,
                        out _);
                Fixed64 contactDistance = default;
                Fixed64 localClosingSpeed = default;
                Vector3d relativeDisplacement = default;
                Fixed64 relativeLength = default;
                Vector3d normal = default;
                if (!radialPair)
                {
                    bool admitted = refineProxy
                        ? ContinuousCollisionMath.TryAdmitRelativeSphereSweep(
                            sourceSegmentStart, sourceSegmentDisplacement, sourceRadius,
                            targetStart, targetDisplacement, targetRadius,
                            out relativeDisplacement, out relativeLength)
                        : ContinuousCollisionMath.TryGetRelativeSphereOverlapDistanceInterval(
                            sourceSegmentStart, sourceSegmentDisplacement, sourceRadius,
                            targetStart, targetDisplacement, targetRadius,
                            out contactDistance, out _, out relativeDisplacement, out relativeLength,
                            out normal, out localClosingSpeed);
                    if (!admitted)
                        continue;
                }

                Position3d = sourceSegmentStart;
                target.Position3d = targetStart;
                target.Rotation = segment.StartRotation;
                Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
                target.Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);

                Physics3DHit relativeHit = default;
                if (radialPair)
                {
                    // For two spheres the interval is already exact in their sampled centers.
                    if (!ContinuousCollisionMath.TryGetRelativeSphereOverlapDistanceInterval(
                            sourceSphere!.Center,
                            sourceSegmentDisplacement,
                            sourceSphere.ScaledRadius,
                            targetSphere!.Center,
                            targetDisplacement,
                            targetSphere.ScaledRadius,
                            out contactDistance,
                            out _,
                            out relativeDisplacement,
                            out relativeLength,
                            out normal,
                            out localClosingSpeed))
                        continue;
                }
                else if (refineProxy)
                {
                    if (!TrySweepRelativeShapes(target.Collider, relativeDisplacement, out relativeHit))
                        continue;

                    contactDistance = relativeHit.Distance;
                    normal = relativeHit.Normal;
                    localClosingSpeed = -Vector3d.Dot(relativeDisplacement, normal);
                }

                Fixed64 successorStart = segmentIndex + 1
                    < target.ContinuousCollisionTrajectoryCount
                    ? target.GetContinuousCollisionTrajectorySegment(segmentIndex + 1)
                        .StartFraction
                    : Fixed64.Zero;
                if (ContinuousCollisionMath.IsSupersededTranslationalBoundaryHit(
                        contactDistance >= relativeLength,
                        overlapEnd,
                        segmentIndex,
                        target.ContinuousCollisionTrajectoryCount,
                        successorStart))
                {
                    continue;
                }

                if (!ContinuousCollisionMath.TryNormalizeTranslationalClosingSpeed(
                        localClosingSpeed,
                        sourceEndTime - sourceStartTime,
                        out Fixed64 candidateClosingSpeed))
                    continue;

                Vector3d targetCenter = new FixedSegment(
                    targetStart,
                    targetEnd).GetPointAtDistance(
                        contactDistance,
                        relativeLength);
                ContactAnchor anchor;
                if (radialPair)
                {
                    anchor = new ContactAnchor(targetCenter, normal * targetSphere!.ScaledRadius);
                }
                else if (refineProxy
                    && relativeHit.Anchor.TryGetOffsetFrom(
                        target.Collider.Center,
                        out Vector3d targetOffset))
                {
                    anchor = new ContactAnchor(targetCenter, targetOffset);
                }
                else
                {
                    Vector3d sourceCenter = new FixedSegment(
                        sourceSegmentStart,
                        sourceSegmentEnd).GetPointAtDistance(
                            contactDistance,
                            relativeLength);
                    anchor = ContactAnchor.FromWorldPoint(
                        ContinuousCollisionMath.ResolveContactPointOnTarget(
                            sourceCenter,
                            targetCenter,
                            normal,
                            targetRadius));
                }
                if (!Fixed64.TryMultiplyDivide(
                        sourceSegmentLength,
                        contactDistance,
                        relativeLength,
                        out Fixed64 localSourceDistance)
                    || !Fixed64.TryMultiplyAdd(
                        sourceLength,
                        sourceStartTime,
                        localSourceDistance,
                        out Fixed64 sourceDistance))
                {
                    continue;
                }

                hit = new Physics3DHit(
                    target.Collider,
                    anchor,
                    normal,
                    sourceDistance,
                    sourceDisplacement.Normalized);
                closingSpeed = candidateClosingSpeed;
                return true;
            }
        }
        finally
        {
            Position3d = originalSourcePosition;
            Rotation = originalSourceRotation;
            target.Position3d = originalTargetPosition;
            target.Rotation = originalTargetRotation;
            target.Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
            Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
            target._positionMutated = originalTargetPositionMutated;
            target._rotationMutated = originalTargetRotationMutated;
            _positionMutated = originalSourcePositionMutated;
            _rotationMutated = originalSourceRotationMutated;
        }

        return false;
    }

    private bool TrySweepRelativeShapes(
        LSCollider target,
        Vector3d displacement,
        out Physics3DHit hit)
    {
        if (Collider is LSSphereCollider sourceSphere)
            return TrySweepRelativeSourceSphere(
                sourceSphere, target, displacement, displacement.Normalized, out hit);

        if (target is LSSphereCollider targetSphere)
            return TryRefineContinuousCollisionAgainstTargetSphere(
                targetSphere, displacement, displacement.Normalized, out hit, out _);

        PrepareExactConvexSourceSweep(displacement);
        bool swept = _shapeExactContinuousConvexSweepWorker.TrySweepPreparedSource(
            target, out hit, requireClosingInitialContact: true);
        if (swept)
            hit = ApplyShapeExactContinuousContactSlop(hit);
        return swept;
    }

    private bool TrySweepRelativeSourceSphere(
        LSSphereCollider sourceSphere,
        LSCollider target,
        Vector3d relativeDisplacement,
        Vector3d relativeDirection,
        out Physics3DHit hit)
    {
        hit = default;
        _shapeExactContinuousSweepWorker.Prepare(
            sourceSphere.Center,
            sourceSphere.Center + relativeDisplacement,
            sourceSphere.ScaledRadius);
        if (!_shapeExactContinuousSweepWorker.TrySweep(target, out Vector3d sphereCenterAtImpact, out Fixed64 distance))
            return false;

        _ = ContinuousCollisionContactPolicy.TryResolveSweptSphereContact(
            target,
            sphereCenterAtImpact,
            relativeDirection,
            out ContactAnchor anchor,
            out Vector3d normal);

        hit = new Physics3DHit(target, anchor, normal, distance, relativeDirection);
        return true;
    }

    private bool TryGetFirstDynamicMixedContinuousCollisionHit(
        Vector3d startPosition,
        Vector3d proposedPosition,
        Fixed64 proxyRadius,
        Fixed64 elapsedFrameFraction,
        out DynamicMixedIntervalHit hit)
    {
        hit = default;

        if (!Context.Settings.RuntimeMode.RunsMixedContacts())
            return false;

        Vector3d sourceDisplacement = proposedPosition - startPosition;
        Fixed64 sourceLength = sourceDisplacement.Magnitude;
        Vector3d sourceDirection = sourceDisplacement.Normalized;
        bool found = false;
        DynamicMixedIntervalHit best = default;
        long token = Context.LateSimulateToken;
        SwiftList<int> candidateIds = Context.Physics2D.QueryMixedContinuousCollisionCandidates(
            DynamicCcdCandidateIndex.CreateSweptSphereBounds(startPosition, sourceDisplacement, proxyRadius));
        for (int candidateIndex = 0; candidateIndex < candidateIds.Count; candidateIndex++)
        {
            int dynamicId = candidateIds[candidateIndex];
            SolidBody2D target = Context.Physics2D.GetContinuousCollisionCandidate(dynamicId);
            if (!IsEligibleDynamicMixed2DTarget(target))
            {
                continue;
            }

            target.EnsureContinuousCollisionFramePrepared(token);
            Fixed64 targetRadius =
                target.ResolveMixedContinuousCollisionProxyRadius();
            IntervalSearchStatus status =
                TryGetDynamicMixed2DContinuousCollisionHit(
                    target,
                    startPosition,
                    sourceDisplacement,
                    proxyRadius,
                    targetRadius,
                    sourceLength,
                    elapsedFrameFraction,
                    out DynamicMixedIntervalHit candidate);
            if (status
                == IntervalSearchStatus.CertifiedNoHit)
            {
                continue;
            }

            best = DynamicMixedIntervalHit.Select(
                candidate,
                best,
                ref found);
        }

        hit = best;
        return found;
    }

    private IntervalSearchStatus
        TryGetDynamicMixed2DContinuousCollisionHit(
        SolidBody2D target,
        Vector3d sourceStart,
        Vector3d sourceDisplacement,
        Fixed64 sourceRadius,
        Fixed64 targetRadius,
        Fixed64 sourceLength,
        Fixed64 queryStartFraction,
        out DynamicMixedIntervalHit hit)
    {
        hit = default;
        Vector3d sourceEnd = sourceStart + sourceDisplacement;
        Vector3d sourceDirection = sourceDisplacement.Normalized;
        target.GetContinuousCollisionTrajectorySegmentRange(
            queryStartFraction,
            out int segmentStartIndex,
            out int segmentEndExclusive);
        for (int segmentIndex = segmentStartIndex;
            segmentIndex < segmentEndExclusive;
            segmentIndex++)
        {
            ContinuousCollisionMotionSegment2D segment =
                target.GetContinuousCollisionTrajectorySegment(segmentIndex);
            ContinuousCollisionMath.ClipTranslationalTrajectoryInterval(
                queryStartFraction,
                segment.StartFraction,
                segment.EndFraction,
                out Fixed64 overlapStart,
                out Fixed64 overlapEnd,
                out Fixed64 sourceStartTime,
                out Fixed64 sourceEndTime);

            Vector3d sourceSegmentStart = Vector3d.Lerp(
                sourceStart,
                sourceEnd,
                sourceStartTime);
            Vector3d sourceSegmentEnd = Vector3d.Lerp(
                sourceStart,
                sourceEnd,
                sourceEndTime);
            Vector3d sourceSegmentDisplacement =
                ContinuousCollisionSweepRange.ValidateEndpoint(
                    sourceSegmentStart,
                    sourceSegmentEnd,
                    out Fixed64 sourceSegmentLength);
            Vector2d targetStart2D = segment.SamplePosition(overlapStart);
            Vector2d targetEnd2D = segment.SamplePosition(overlapEnd);
            Vector2d targetDisplacement2D =
                ContinuousCollisionSweepRange.ValidateEndpoint(
                    targetStart2D,
                    targetEnd2D,
                    out Fixed64 targetSegmentLength);
            Vector3d targetStart = new(
                targetStart2D.X,
                target.Collider.MixedSlabCenterY,
                targetStart2D.Y);
            Vector3d targetEnd = new(
                targetEnd2D.X,
                target.Collider.MixedSlabCenterY,
                targetEnd2D.Y);
            Vector3d targetDisplacement = new(
                targetDisplacement2D.X,
                Fixed64.Zero,
                targetDisplacement2D.Y);
            if (!ContinuousCollisionMath.TryGetRelativeSphereOverlapDistanceInterval(
                    sourceSegmentStart,
                    sourceSegmentDisplacement,
                    sourceRadius,
                    targetStart,
                    targetDisplacement,
                    targetRadius,
                    out Fixed64 entryDistance,
                    out Fixed64 exitDistance,
                    out Vector3d relativeDisplacement,
                    out Fixed64 relativeLength,
                    out _,
                    out _))
            {
                continue;
            }

            Fixed64 successorStart = segmentIndex + 1
                < target.ContinuousCollisionTrajectoryCount
                ? target.GetContinuousCollisionTrajectorySegment(segmentIndex + 1)
                    .StartFraction
                : Fixed64.Zero;
            if (ContinuousCollisionMath.IsSupersededTranslationalBoundaryHit(
                    entryDistance >= relativeLength,
                    overlapEnd,
                    segmentIndex,
                    target.ContinuousCollisionTrajectoryCount,
                    successorStart))
            {
                continue;
            }

            // The segment endpoints are virtual origins at the sweep orientation.
            FixedQuaternion sourceStartRotation = Rotation;
            FixedQuaternion sourceEndRotation =
                SampleContinuousCollisionRotation(overlapEnd);
            Fixed64 angularDistance =
                ResolveKinematicAngularDistanceRadians(
                    sourceStartRotation,
                    sourceEndRotation);
            Fixed64 intervalElapsedTime =
                overlapStart * Context.DeltaTime;
            Fixed64 intervalDuration =
                (overlapEnd - overlapStart) * Context.DeltaTime;
            bool foundExactContact =
                TryGetExactSphereCircleTranslationalContact(
                    target,
                    segment,
                    new FixedSegment2d(targetStart2D, targetEnd2D),
                    targetDisplacement2D,
                    targetSegmentLength,
                    new FixedSegment(sourceSegmentStart, sourceSegmentEnd),
                    sourceSegmentDisplacement,
                    sourceSegmentLength,
                    sourceStartRotation,
                    angularDistance,
                    out bool requiresRotationalFallback,
                    out Fixed64 exactRelativeDistance,
                    out Fixed64 sourceContactDistance,
                    out Fixed64 exactLocalClosingSpeed,
                    out MixedContact exactContact);
            if (foundExactContact)
            {
                if (ContinuousCollisionMath.IsSupersededTranslationalBoundaryHit(
                        exactRelativeDistance >= relativeLength,
                        overlapEnd,
                        segmentIndex,
                        target.ContinuousCollisionTrajectoryCount,
                        successorStart))
                {
                    continue;
                }

                if (!ContinuousCollisionMath.TryNormalizeTranslationalClosingSpeed(
                        exactLocalClosingSpeed,
                        sourceEndTime - sourceStartTime,
                        out Fixed64 exactClosingSpeed))
                {
                    continue;
                }

                if (!Fixed64.TryMultiplyAdd(
                        sourceLength,
                        sourceStartTime,
                        sourceContactDistance,
                        out Fixed64 exactSourceDistance))
                {
                    continue;
                }

                var analyticHit = new PhysicsMixedHit(
                    null,
                    target.Collider,
                    exactContact.Anchor3D,
                    exactContact.Anchor2D,
                    exactContact.Normal3DTo2D,
                    PhysicsQueryReducerKind.Exact,
                    exactSourceDistance,
                    sourceDirection);
                hit = new DynamicMixedIntervalHit(
                    IntervalSearchStatus.ExactHit,
                    analyticHit,
                    analyticHit.Distance,
                    exactClosingSpeed,
                    target.Collider.Id);
                return IntervalSearchStatus.ExactHit;
            }
            if (!requiresRotationalFallback)
                continue;

            Fixed64 entryTime = entryDistance / relativeLength;
            Fixed64 exitTime = exitDistance / relativeLength;

            bool searchFound =
                TryFindEarliestMixedRotationalContinuousCollisionAgainstTarget(
                    target.Collider,
                    sourceSegmentStart,
                    sourceSegmentDisplacement,
                    sourceStartRotation,
                    sourceEndRotation,
                    angularDistance,
                    sourceRadius,
                    intervalElapsedTime,
                    intervalDuration,
                    IsKinematic,
                    entryTime,
                    exitTime,
                    needsResponseContact: true,
                    out Fixed64 safeTime,
                    out MixedContact contact,
                    out bool hasContact,
                    out Fixed64 contactTime);
            if (!searchFound)
            {
                continue;
            }

            bool closingResolved = Vector3d.TryDot(
                relativeDisplacement,
                contact.Normal3DTo2D,
                out Fixed64 contactClosingSpeed);
            bool hasOnlyTranslationalMotion =
                angularDistance <= Fixed64.Epsilon
                & segment.AngularDistance <= Fixed64.Epsilon;
            bool useContactClosingSpeed = hasContact & hasOnlyTranslationalMotion;
            if (useContactClosingSpeed
                & (!closingResolved
                    | contactClosingSpeed <= Fixed64.Epsilon))
            {
                continue;
            }
            Fixed64 candidateClosingSpeed =
                (useContactClosingSpeed
                    ? contactClosingSpeed
                    : relativeLength)
                / (sourceEndTime - sourceStartTime);

            Fixed64 safeSourceTime = FixedMath.Lerp(
                sourceStartTime,
                sourceEndTime,
                safeTime);
            bool exactHit = hasContact & contactTime == safeTime;
            PhysicsMixedHit exact = exactHit
                ? new PhysicsMixedHit(
                    null,
                    target.Collider,
                    contact.Anchor3D,
                    contact.Anchor2D,
                    contact.Normal3DTo2D,
                    PhysicsQueryReducerKind.ConservativeFallback,
                    sourceLength * safeSourceTime,
                    sourceDirection)
                : default;
            IntervalSearchStatus status = exactHit
                ? IntervalSearchStatus.ExactHit
                : IntervalSearchStatus.Unresolved;
            hit = new DynamicMixedIntervalHit(
                status,
                exact,
                sourceLength * safeSourceTime,
                candidateClosingSpeed,
                target.Collider.Id);
            return status;
        }

        return IntervalSearchStatus.CertifiedNoHit;
    }
}
