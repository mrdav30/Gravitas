//=======================================================================
// SolidBody2D.ContinuousCollision.Hits.cs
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
using SwiftCollections;

namespace Gravitas;

/// <content>Selects the earliest 2D sweep hit and resolves static and mixed surface contacts.</content>
public sealed partial class SolidBody2D
{
    private ContactManifold2D? _surfaceContinuousCollisionManifold;

    private bool TryGetFirstContinuousCollisionHit(
        Vector2d startPosition,
        Vector2d proposedPosition,
        Fixed64 proxyRadius,
        Fixed64 elapsedFrameFraction,
        out Vector2d normal,
        out Fixed64 distance,
        out ContinuousCollisionTargetKind targetKind,
        out LSCollider2D? target2D,
        out PhysicsMixedHit mixedHit)
    {
        Vector2d originalPosition = _position;
        try
        {
            _position = startPosition;
            Collider.RebuildRuntimeShapeOnly();

            bool found2D = TryGetFirstStaticContinuousCollisionHit(
                startPosition, proposedPosition, proxyRadius, out Physics2DHit hit2D, out int mixedHitCount);
            ContinuousCollisionTargetKind hit2DKind = found2D
                ? ContinuousCollisionTargetKind.Static2D
                : ContinuousCollisionTargetKind.None;
            bool foundDynamic2D = TryGetFirstDynamicContinuousCollisionHit(
                startPosition,
                proposedPosition,
                proxyRadius,
                elapsedFrameFraction,
                out Physics2DHit dynamicHit2D,
                out Fixed64 dynamicClosingSpeed2D);
            if (ContinuousCollisionCandidateOrdering.ShouldReplaceHit(dynamicHit2D, dynamicClosingSpeed2D, foundDynamic2D, found2D, hit2D, Fixed64.Zero))
            {
                hit2D = dynamicHit2D;
                found2D = true;
                hit2DKind = ContinuousCollisionTargetKind.Dynamic2D;
            }

            bool foundMixed = TryGetFirstValidMixedContinuousCollisionHit(startPosition, proposedPosition, mixedHitCount, out PhysicsMixedHit hitMixed);
            ContinuousCollisionTargetKind hitMixedKind = foundMixed
                ? ContinuousCollisionTargetKind.Static3D
                : ContinuousCollisionTargetKind.None;
            Fixed64 hitMixedDistance = foundMixed
                ? hitMixed.Distance
                : Fixed64.Zero;
            bool foundDynamicMixed = TryGetFirstDynamicMixedContinuousCollisionHit(
                startPosition,
                proposedPosition,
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
                    ? ContinuousCollisionTargetKind.Dynamic3D
                    : ContinuousCollisionTargetKind.UnresolvedMixed;
            }

            if (DynamicMixedIntervalHit.ShouldSelect2D(
                    found2D,
                    hit2D.Distance,
                    foundMixed,
                    hitMixedDistance))
            {
                normal = hit2D.Normal;
                distance = hit2D.Distance;
                targetKind = hit2DKind;
                target2D = hit2D.Collider;
                mixedHit = default;
                return true;
            }

            if (foundMixed)
            {
                normal = hitMixedKind == ContinuousCollisionTargetKind.UnresolvedMixed
                    ? Vector2d.Zero
                    : hitMixed.NormalFor2DSource;
                distance = hitMixedDistance;
                targetKind = hitMixedKind;
                target2D = null;
                mixedHit = hitMixed;
                return true;
            }
        }
        finally
        {
            _position = originalPosition;
            Collider.RebuildRuntimeShapeOnly();
        }

        normal = Vector2d.Zero;
        distance = Fixed64.Zero;
        targetKind = ContinuousCollisionTargetKind.None;
        target2D = null;
        mixedHit = default;
        return false;
    }

    // Solver-cache replay records the last gather size on each body, even when
    // the result storage belongs to the world and has already been reused.
    private int _continuousCollisionHitCount;

    private bool TryGetFirstStaticContinuousCollisionHit(
        Vector2d startPosition,
        Vector2d proposedPosition,
        Fixed64 proxyRadius,
        out Physics2DHit hit,
        out int mixedHitCount)
    {
        // Kinematic pushes and rotational refinements need body-owned storage.
        // Reuse it once allocated so a linear pass also releases its previous targets.
        var hits = IsKinematic || _continuousCollisionHits.Capacity != 0
            ? _continuousCollisionHits
            : Context.Physics2D.LinearStaticHits;
        try
        {
            Context.Query2D.SweepCircleAgainstStaticAll(
                startPosition,
                proposedPosition,
                proxyRadius,
                PhysicsLayerMask.All,
                hits,
                Collider,
                includeTriggers: false);
            mixedHitCount = Context.Settings.RuntimeMode.RunsMixedContacts()
                ? Context.QueryMixed.SweepCircleAgainstStatic3DAll(
                    startPosition,
                    proposedPosition,
                    proxyRadius,
                    Collider.MixedSlabCenterY,
                    Collider.MixedHalfThickness,
                    PhysicsLayerMask.All,
                    _continuousMixedCollisionHits,
                    Collider,
                    includeTriggers: false,
                    cacheTargetPartitions: true,
                    requireClosingContact: true)
                : 0;

            return TryGetFirstValidContinuousCollisionHit(startPosition, proposedPosition, proxyRadius, hits, out hit);
        }
        finally
        {
            _continuousCollisionHitCount = hits.Count;
            hits.Clear();
        }
    }

    private bool TryGetFirstValidContinuousCollisionHit(
        Vector2d startPosition,
        Vector2d proposedPosition,
        Fixed64 proxyRadius,
        SwiftList<Physics2DHit> hits,
        out Physics2DHit hit)
    {
        Vector2d displacement = proposedPosition - startPosition;
        bool exactCircleSource = Collider is LSCircleCollider2D circle && circle.LocalOffset == Vector2d.Zero
            && proxyRadius == circle.ScaledRadius;
        bool found = false;
        Physics2DHit best = default;
        for (int i = 0; i < hits.Count; i++)
        {
            Physics2DHit candidate = hits[i];
            if (!IsValidContinuousCollisionHit(candidate))
                continue;

            // The collector swept this exact circle along the same segment.
            // Kinematic targets can rebuild their geometry during eligibility checks.
            Physics2DHit refined = candidate;
            if (!(exactCircleSource && candidate.Collider.IsStatic)
                && !QueryDetection2D.TrySweepMoverShape(Collider, displacement, candidate.Collider, out refined))
                continue;
            // Admission can replace anchors/normals, never this ordering key.
            if (found && !Physics2DHitSorter.ComesBefore(refined, best))
                continue;
            if (candidate.Collider.StaticSurface != null
                && !AdmitStaticSurfaceContinuousCollisionHit(ref refined, startPosition, proposedPosition, displacement))
                continue;
            if (!IsClosingContinuousCollisionHit(displacement, refined.Normal))
                continue;

            best = refined;
            found = true;
        }

        hit = best;
        return found;
    }

    private bool AdmitStaticSurfaceContinuousCollisionHit(ref Physics2DHit hit,
        Vector2d start, Vector2d end, Vector2d displacement)
    {
        Vector2d original = _position;
        try
        {
            _position = new FixedSegment2d(start, end).GetPointAtDistance(hit.Distance, displacement.Magnitude);
            Collider.RebuildRuntimeShapeOnly();
            ContactManifold2D manifold = _surfaceContinuousCollisionManifold ??= new();
            bool overlaps = CollisionDetection2D.TryCollide(new CollisionWorkItem2D(Collider, hit.Collider,
                    ColliderSettings2D.GetCollisionType(Collider.Shape, hit.Collider.Shape)), manifold, Context.FrameCount);
            if (!overlaps)
                return hit.Collider.StaticSurface!.AdmitContinuousWitness(Collider, hit.Collider, hit.Anchor);
            foreach (ManifoldContact2D row in manifold)
            {
                Vector2d normal = -row.Normal;
                if (!IsClosingContinuousCollisionHit(displacement, normal)) continue;
                hit = new(hit.Collider, row.AnchorB, normal, hit.Distance);
                return true;
            }
            return false;
        }
        finally { _position = original; Collider.RebuildRuntimeShapeOnly(); }
    }

    private bool TryGetFirstValidMixedContinuousCollisionHit(
        Vector2d startPosition,
        Vector2d proposedPosition,
        int hitCount,
        out PhysicsMixedHit hit)
    {
        Vector2d displacement = proposedPosition - startPosition;
        for (int i = 0; i < hitCount; i++)
        {
            PhysicsMixedHit candidate = _continuousMixedCollisionHits[i];
            if (!IsValidMixedContinuousCollisionHit(candidate.Collider3D!))
                continue;

            if (UsesMixedStaticManifold(candidate.Collider3D!))
            {
                Vector2d position = new FixedSegment2d(startPosition, proposedPosition)
                    .GetPointAtDistance(candidate.Distance, displacement.Magnitude);
                if (TryBuildStaticMixedContinuousCollisionManifold(candidate.Collider3D!, position, Rotation))
                {
                    ContactAnchor center = ContactAnchor.FromWorldPoint(Vector3d.Zero);
                    if (!MixedContact.TrySelectClosingContact(_rotationalMixedEarliestManifold,
                            center, Vector3d.Zero, Vector3d.Zero, center, displacement, Fixed64.Zero,
                            out MixedContact closing))
                        continue;
                    candidate = new PhysicsMixedHit(candidate.Collider3D, Collider, closing.Anchor3D,
                        closing.Anchor2D, closing.Normal3DTo2D, candidate.ReducerKind,
                        candidate.Distance, candidate.Direction3D);
                }
            }
            // A proxy hit without a real witness retains the conservative stop.
            if (!IsClosingContinuousCollisionHit(displacement, candidate.NormalFor2DSource))
                continue;

            hit = candidate;
            return true;
        }

        hit = default;
        return false;
    }

    private bool UsesMixedStaticManifold(LSCollider target)
        => target is LSCompoundCollider or LSMeshCollider || Collider is LSCompoundCollider2D;

    private bool TryBuildStaticMixedContinuousCollisionManifold(LSCollider target,
        Vector2d position, Fixed64 rotation)
    {
        Vector2d originalPosition = Position;
        Fixed64 originalRotation = Rotation;
        try
        {
            SetMixedContinuousCollisionSamplePose(position, rotation);
            // Translational moving-target searches overwrite Known only; the
            // mutually exclusive rotational path owns this same accepted buffer.
            return CollisionDetectionMixed.TryBuildDiscreteManifold(target, Collider, _rotationalMixedEarliestManifold);
        }
        finally
        {
            SetMixedContinuousCollisionSamplePose(originalPosition, originalRotation);
        }
    }

    private bool TryApplyStaticMixedContinuousCollisionResponse(LSCollider target,
        Vector2d position, Fixed64 elapsedTime, Fixed64 remainingTime)
    {
        if (!UsesMixedStaticManifold(target)
            || !_rotationalMixedEarliestManifold.HasContact)
            return false;
        Fixed64 rotationAtImpact = SampleContinuousCollisionRotation(ResolveContinuousCollisionFrameFraction(elapsedTime));
        Vector2d originAtImpact = ResolveMotionPosition(position, Vector2d.Zero, Rotation, rotationAtImpact);
        if (!TryApplyMixedRotationalContinuousCollisionResponse(target,
                MixedContact.FromManifoldContact(_rotationalMixedEarliestManifold.PrimaryContact),
                Fixed64.Zero, originAtImpact, Vector2d.Zero, rotationAtImpact, Fixed64.Zero, elapsedTime, remainingTime,
                _rotationalMixedEarliestManifold))
            return false;
        UpdateContinuousCollisionFrameTrajectory(position, _linearVelocity, elapsedTime);
        Context.Physics2D.RefreshContinuousCollisionCandidate(this);
        return true;
    }
}
