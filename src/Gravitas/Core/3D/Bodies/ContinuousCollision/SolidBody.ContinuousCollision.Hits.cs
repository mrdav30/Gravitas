//=======================================================================
// SolidBody.ContinuousCollision.Hits.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Support;

namespace Gravitas;

/// <content>Selects the earliest 3D sweep hit and resolves static and mixed surface contacts.</content>
public partial class SolidBody
{
    private ContinuousSurfaceTriangleAdmission? _admitContinuousSurfaceTriangle;
    private Vector3d _continuousSurfaceStart, _continuousSurfaceEnd, _continuousSurfaceBodyStart;

    private bool TryGetFirstContinuousCollisionHit(
        Vector3d startPosition,
        Vector3d proposedPosition,
        Fixed64 proxyRadius,
        Fixed64 elapsedFrameFraction,
        out Vector3d normal,
        out Fixed64 distance,
        out ContinuousCollisionTargetKind targetKind,
        out LSCollider? target3D,
        out PhysicsMixedHit mixedHit)
    {
        Vector3d originalPosition = Position3d;
        bool originalPositionMutated = _positionMutated;
        try
        {
            Position3d = startPosition;
            Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);

            int hitCount = QueryStaticContinuousCollisionHits(
                startPosition,
                proposedPosition,
                proxyRadius,
                out bool staticHitsAreShapeExact);
            int mixedHitCount = Context.Settings.RuntimeMode.RunsMixedContacts()
                ? Context.QueryMixed.SweepSphereAgainstStatic2DAll(
                    startPosition,
                    proposedPosition,
                    proxyRadius,
                    PhysicsLayerMask.All,
                    _continuousMixedCollisionHits,
                    Collider,
                    includeTriggers: false,
                    cacheTargetPartitions: true,
                    requireClosingContact: true)
                : 0;

            bool found3D = TryGetFirstValidContinuousCollisionHit(
                startPosition,
                proposedPosition,
                hitCount,
                staticHitsAreShapeExact,
                out Physics3DHit hit3D);
            ContinuousCollisionTargetKind hit3DKind = found3D
                ? ContinuousCollisionTargetKind.Static3D
                : ContinuousCollisionTargetKind.None;
            bool foundDynamic3D = TryGetFirstDynamicContinuousCollisionHit(
                startPosition,
                proposedPosition,
                proxyRadius,
                elapsedFrameFraction,
                out Physics3DHit dynamicHit3D,
                out Fixed64 dynamicClosingSpeed3D);
            if (ContinuousCollisionCandidateOrdering.ShouldReplaceHit(dynamicHit3D, dynamicClosingSpeed3D, foundDynamic3D, found3D, hit3D, Fixed64.Zero))
            {
                hit3D = dynamicHit3D;
                found3D = true;
                hit3DKind = ContinuousCollisionTargetKind.Dynamic3D;
            }

            bool foundMixed = TryGetFirstValidMixedContinuousCollisionHit(startPosition, proposedPosition, mixedHitCount, out PhysicsMixedHit hitMixed);
            ContinuousCollisionTargetKind hitMixedKind = foundMixed
                ? ContinuousCollisionTargetKind.Static2D
                : ContinuousCollisionTargetKind.None;
            Fixed64 hitMixedDistance = foundMixed
                ? hitMixed.Distance
                : Fixed64.Zero;
            bool foundDynamicMixed = TryGetFirstDynamicMixedContinuousCollisionHit(
                startPosition,
                proposedPosition,
                proxyRadius,
                elapsedFrameFraction,
                out DynamicMixedIntervalHit dynamicMixed);
            if (DynamicMixedIntervalHit.ShouldReplaceStatic(
                    dynamicMixed,
                    foundDynamicMixed,
                    hitMixed,
                    foundMixed))
            {
                hitMixed = dynamicMixed.ExactHit;
                hitMixedDistance = dynamicMixed.SafeDistance;
                foundMixed = true;
                hitMixedKind = dynamicMixed.Status
                    == IntervalSearchStatus.ExactHit
                    ? ContinuousCollisionTargetKind.Dynamic2D
                    : ContinuousCollisionTargetKind.UnresolvedMixed;
            }

            if (DynamicMixedIntervalHit.ShouldSelect3D(
                    found3D,
                    hit3D.Distance,
                    foundMixed,
                    hitMixedDistance))
            {
                normal = hit3D.Normal;
                distance = hit3D.Distance;
                targetKind = hit3DKind;
                target3D = hit3D.Collider;
                mixedHit = default;
                return true;
            }

            if (foundMixed)
            {
                normal = hitMixedKind == ContinuousCollisionTargetKind.UnresolvedMixed
                    ? Vector3d.Zero
                    : hitMixed.NormalFor3DSource;
                distance = hitMixedDistance;
                targetKind = hitMixedKind;
                target3D = null;
                mixedHit = hitMixed;
                return true;
            }
        }
        finally
        {
            Position3d = originalPosition;
            Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
            _positionMutated = originalPositionMutated;
        }

        normal = Vector3d.Zero;
        distance = Fixed64.Zero;
        targetKind = ContinuousCollisionTargetKind.None;
        target3D = null;
        mixedHit = default;
        return false;
    }

    private bool TryGetFirstValidContinuousCollisionHit(
        Vector3d startPosition,
        Vector3d proposedPosition,
        int hitCount,
        bool hitsAreShapeExact,
        out Physics3DHit hit)
    {
        Vector3d displacement = proposedPosition - startPosition;
        bool found = false;
        Physics3DHit best = default;
        for (int i = 0; i < hitCount; i++)
        {
            Physics3DHit candidate = _continuousCollisionHits[i];
            if (!IsValidContinuousCollisionTarget(candidate.Collider!))
                continue;

            Physics3DHit refined;
            // Other convex sources already apply native admission in their
            // exact candidate query; sphere candidates use the proxy collector.
            bool surfaceHit = Collider is LSSphereCollider
                && candidate.Collider is LSMeshCollider { StaticSurface: not null };
            if (surfaceHit)
            {
                _continuousSurfaceBodyStart = startPosition;
                _continuousSurfaceStart = Collider.Center;
                _continuousSurfaceEnd = Collider.Center + displacement;
                var admission = _admitContinuousSurfaceTriangle ??= AdmitContinuousSurfaceTriangle;
                _shapeExactContinuousSweepWorker.Prepare(_continuousSurfaceStart, _continuousSurfaceEnd, Collider.ScaledRadius);
                if (!_shapeExactContinuousSweepWorker.TrySweepMeshForContinuousCollision((LSMeshCollider)candidate.Collider!,
                    admission, out refined)) continue;
                refined = ApplyShapeExactContinuousContactSlop(refined);
            }
            else if (hitsAreShapeExact)
                refined = ApplyShapeExactContinuousContactSlop(candidate);
            else if (TryRefineShapeExactContinuousCollisionHit(candidate, displacement, out Physics3DHit exactHit, out bool exactSupported))
                refined = exactHit;
            else if (exactSupported)
                continue;
            else
                refined = candidate;

            Vector3d closingNormal = hitsAreShapeExact ? candidate.Normal
                : refined.Normal;

            if (!IsClosingContinuousCollisionHit(displacement, closingNormal))
                continue;

            if (found && !ContinuousCollisionHitComesBefore(refined, best))
                continue;

            best = refined;
            found = true;
        }

        hit = best;
        return found;
    }

    private bool AdmitContinuousSurfaceTriangle(int triangle, ref Physics3DHit hit, WideDirection3d? exactNormal)
    {
        var target = (LSMeshCollider)hit.Collider!;
        Vector3d displacement = _continuousSurfaceEnd - _continuousSurfaceStart;
        Vector3d center = new FixedSegment(_continuousSurfaceStart, _continuousSurfaceEnd)
            .GetPointAtDistance(hit.Distance, displacement.Magnitude);
        Vector3d original = Position3d;
        bool positionMutated = _positionMutated;
        try
        {
            Position3d = _continuousSurfaceBodyStart + (center - _continuousSurfaceStart);
            Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
            // Filled joined contact owners remove authored diagonals before a
            // triangle's conservative sweep witness can select response.
            if (TryBuildContinuousCollisionManifold(target))
            {
                OrderRotationalContinuousCollisionPair(target, out _, out _, out bool sourceIsA);
                foreach (ManifoldContact row in _rotationalContinuousCollisionManifold)
                {
                    Vector3d normal = ResolveSourceOutwardContactNormal(target, row);
                    if (!IsClosingContinuousCollisionHit(displacement, normal)) continue;
                    hit = new(target, sourceIsA ? row.AnchorB : row.AnchorA, normal, hit.Distance, hit.Direction);
                    return true;
                }
                return false;
            }
            return IsClosingContinuousCollisionHit(displacement, hit.Normal)
                && target.StaticSurface!.AdmitContinuousWitness(Collider, null, center, target, triangle, hit.Anchor, exactNormal);
        }
        finally
        {
            Position3d = original; Collider.RebuildRuntimeShapeOnly(refreshMassProperties: false);
            _positionMutated = positionMutated;
        }
    }
    private int QueryStaticContinuousCollisionHits(
        Vector3d startPosition,
        Vector3d proposedPosition,
        Fixed64 proxyRadius,
        out bool hitsAreShapeExact)
    {
        Vector3d displacement = proposedPosition - startPosition;
        if (Collider is not LSSphereCollider && IsExactConvexSourceSupported(Collider))
        {
            hitsAreShapeExact = true;
            _continuousSurfaceBodyStart = startPosition;
            _continuousSurfaceStart = Collider.Center;
            _continuousSurfaceEnd = Collider.Center + displacement;
            return Context.Query3D.SweepExactSourceAgainstStaticAll(
                Collider,
                displacement,
                PhysicsLayerMask.All,
                _continuousCollisionHits,
                Collider,
                includeTriggers: false,
                surfaceAdmission: _admitContinuousSurfaceTriangle ??= AdmitContinuousSurfaceTriangle);
        }

        hitsAreShapeExact = false;
        return Context.Query3D.SweepSphereAgainstStaticAll(
            startPosition,
            proposedPosition,
            proxyRadius,
            PhysicsLayerMask.All,
            _continuousCollisionHits,
            Collider,
            includeTriggers: false);
    }

    private bool TryGetFirstValidMixedContinuousCollisionHit(
        Vector3d startPosition,
        Vector3d proposedPosition,
        int hitCount,
        out PhysicsMixedHit hit)
    {
        Vector3d displacement = proposedPosition - startPosition;
        for (int i = 0; i < hitCount; i++)
        {
            PhysicsMixedHit candidate = _continuousMixedCollisionHits[i];
            if (!IsValidMixedContinuousCollisionHit(candidate.Collider2D!))
                continue;
            bool exactSphere = candidate.Collider2D!.StaticSurface != null && GravitasQueryMixedService.TryResolveExactSphereSourceFor2D(Collider,
                candidate.Collider2D!, displacement, out _, out _, out _);

            if (UsesMixedStaticManifold(candidate.Collider2D!))
            {
                Vector3d position = new FixedSegment(startPosition, proposedPosition)
                    .GetPointAtDistance(candidate.Distance, displacement.Magnitude);
                if (TryBuildStaticMixedContinuousCollisionManifold(candidate.Collider2D!, position, Rotation))
                {
                    ContactAnchor center = ContactAnchor.FromWorldPoint(Vector3d.Zero);
                    if (!MixedContact.TrySelectClosingContact(_rotationalMixedEarliestManifold,
                            center, displacement, Vector3d.Zero, center, Vector2d.Zero, Fixed64.Zero,
                            out MixedContact closing))
                        continue;
                    candidate = new PhysicsMixedHit(Collider, candidate.Collider2D, closing.Anchor3D,
                        closing.Anchor2D, closing.Normal3DTo2D, candidate.ReducerKind,
                        candidate.Distance, candidate.Direction3D);
                }
                else if (exactSphere && candidate.Collider2D!.StaticSurface is { } surface)
                {
                    Vector3d original = Position3d;
                    try
                    {
                        SetMixedContinuousCollisionSamplePose(position, Rotation);
                        if (!surface.AdmitMixedContinuousWitness(Collider, Collider.Center, candidate.Collider2D,
                            candidate.Anchor2D)) continue;
                    }
                    finally { SetMixedContinuousCollisionSamplePose(original, Rotation); }
                }
            }
            if (!IsClosingContinuousCollisionHit(displacement, candidate.NormalFor3DSource))
                continue;

            hit = candidate;
            return true;
        }

        hit = default;
        return false;
    }

    private bool UsesMixedStaticManifold(LSCollider2D target)
        => target.StaticSurface != null || target is LSCompoundCollider2D || Collider is LSCompoundCollider or LSMeshCollider;

    private bool TryBuildStaticMixedContinuousCollisionManifold(LSCollider2D target,
        Vector3d position, FixedQuaternion rotation)
    {
        Vector3d originalPosition = Position3d;
        FixedQuaternion originalRotation = Rotation;
        try
        {
            SetMixedContinuousCollisionSamplePose(position, rotation);
            // Translational moving-target searches overwrite Known only; the
            // mutually exclusive rotational path owns this same accepted buffer.
            return CollisionDetectionMixed.TryBuildDiscreteManifold(Collider, target, _rotationalMixedEarliestManifold);
        }
        finally
        {
            SetMixedContinuousCollisionSamplePose(originalPosition, originalRotation);
        }
    }

    private bool TryApplyStaticMixedContinuousCollisionResponse(LSCollider2D target,
        Vector3d position, Fixed64 elapsedTime, Fixed64 remainingTime)
    {
        if (!UsesMixedStaticManifold(target)
            || !_rotationalMixedEarliestManifold.HasContact)
            return false;
        FixedQuaternion rotation = SampleContinuousCollisionRotation(ResolveContinuousCollisionFrameFraction(elapsedTime));
        Vector3d origin = ResolveMotionPosition(position, Vector3d.Zero, Rotation, rotation);
        return TryApplyMixedRotationalContinuousCollisionResponse(target,
            MixedContact.FromManifoldContact(_rotationalMixedEarliestManifold.PrimaryContact),
            Fixed64.Zero, origin, Vector3d.Zero, rotation, rotation, elapsedTime, remainingTime,
            IsKinematic, _rotationalMixedEarliestManifold);
    }

    private bool TryRefineShapeExactContinuousCollisionHit(
        Physics3DHit candidate,
        Vector3d displacement,
        out Physics3DHit refined,
        out bool exactSupported)
    {
        refined = default;
        exactSupported = false;

        if (Collider is LSSphereCollider)
            return false;

        if (candidate.Collider is not LSSphereCollider targetSphere)
            return false;

        return TryRefineContinuousCollisionAgainstTargetSphere(targetSphere, displacement, candidate.Direction, out refined, out exactSupported);
    }

    private bool TryRefineContinuousCollisionAgainstTargetSphere(
        LSSphereCollider targetSphere,
        Vector3d displacement,
        Vector3d direction,
        out Physics3DHit refined,
        out bool exactSupported)
    {
        exactSupported = true;
        refined = default;

        Vector3d origin = Position3d;
        if (!TrySweepRelativeSphere(
                targetSphere, Collider, -displacement, -direction, ref origin, out Physics3DHit reverse))
            return false;

        Vector3d normal = -reverse.Normal;
        refined = new Physics3DHit(
            targetSphere,
            new ContactAnchor(
                targetSphere.Center,
                normal * targetSphere.ScaledRadius),
            normal,
            reverse.Distance,
            direction);
        return true;
    }

    private bool TrySweepRelativeSphere(
        LSSphereCollider sphere,
        LSCollider shape,
        Vector3d travel,
        Vector3d direction,
        ref Vector3d shapeOrigin,
        out Physics3DHit hit)
    {
        Vector3d start = sphere.Center;
        if (Vector3d.TryAdd(start, travel, out Vector3d end))
            return TrySweepSphereSegment(shape, start, end, sphere.ScaledRadius, direction, out hit);

        // The real paths fit, but their difference can leave world space.
        // Keep the hit and the sampled body origin in the same frame so
        // the caller can recover the contact lever before applying motion.
        Vector3d original = shapeOrigin;
        end = start + travel;
        ContinuousCollisionSweepRange.RebaseSweepAxis(ref start.X, ref end.X, travel.X, ref shapeOrigin.X);
        ContinuousCollisionSweepRange.RebaseSweepAxis(ref start.Y, ref end.Y, travel.Y, ref shapeOrigin.Y);
        ContinuousCollisionSweepRange.RebaseSweepAxis(ref start.Z, ref end.Z, travel.Z, ref shapeOrigin.Z);
        try
        {
            shape.SampleSweepGeometry(shapeOrigin);
            return TrySweepSphereSegment(shape, start, end, sphere.ScaledRadius, direction, out hit);
        }
        finally
        {
            shape.SampleSweepGeometry(original);
        }
    }

    private bool TrySweepSphereSegment(
        LSCollider shape,
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        Vector3d direction,
        out Physics3DHit hit)
    {
        hit = default;
        _shapeExactContinuousSweepWorker.Prepare(start, end, radius);
        if (!_shapeExactContinuousSweepWorker.TrySweep(
                shape, out Vector3d center, out Fixed64 distance, scratch: null, relativeMotion: true))
            return false;

        _ = ContinuousCollisionContactPolicy.TryResolveSweptSphereContact(
            shape, center, direction, out ContactAnchor anchor, out Vector3d normal);
        hit = new Physics3DHit(shape, anchor, normal, distance, direction);
        return true;
    }

    private static Physics3DHit ApplyShapeExactContinuousContactSlop(Physics3DHit hit)
    {
        Fixed64 distance = hit.Distance > ShapeExactContinuousContactSlop
            ? hit.Distance - ShapeExactContinuousContactSlop
            : Fixed64.Zero;
        return new Physics3DHit(hit.Collider, hit.Anchor, hit.Normal, distance, hit.Direction);
    }

    private void PrepareExactConvexSourceSweep(Vector3d displacement)
    {
        switch (Collider)
        {
            case LSMeshCollider mesh:
                _shapeExactContinuousConvexSweepWorker.PrepareConvexMeshSource(mesh, displacement);
                return;
            case LSCompoundCollider compound:
                _shapeExactContinuousConvexSweepWorker.PrepareCompoundSource(compound, displacement);
                return;
            default:
                _shapeExactContinuousConvexSweepWorker.PreparePrimitiveSource(Collider, displacement);
                return;
        }
    }

    private static bool IsExactConvexSourceSupported(LSCollider collider)
    {
        return collider switch
        {
            LSCapsuleCollider => true,
            LSCuboidCollider => true,
            LSCylinderCollider => true,
            LSConeCollider => true,
            LSMeshCollider { Mode: MeshColliderMode.Convex } => true,
            LSCompoundCollider => true,
            _ => false
        };
    }

    private static bool ContinuousCollisionHitComesBefore(Physics3DHit left, Physics3DHit right)
    {
        int distanceCompare = left.Distance.CompareTo(right.Distance);
        if (distanceCompare != 0)
            return distanceCompare < 0;

        return left.Collider!.Id < right.Collider!.Id;
    }
}
