//=======================================================================
// GravitasQueryMixedService.SweepCircle3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns mixed 2D-circle against 3D-collider sweep query behavior.
/// </content>
public sealed partial class GravitasQueryMixedService
{
    /// <summary>
    /// Sweeps a 2D circle embedded in a finite mixed slab against 3D colliders and returns the closest hit.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="slabCenterY">World-space Y coordinate of the embedded slab's center.</param>
    /// <param name="halfThickness">Positive world-space distance from the slab center plane to either face.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <param name="excludedCollider">Optional collider on the source side. Targets sharing its host agent or excluded by the mixed hierarchy are skipped.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The radius and slab half-thickness must be positive. Their combined radial reach may be at most 4,096 world units.</exception>
    public bool SweepCircleAgainst3D(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        out PhysicsMixedHit hit,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepCircleAgainst3DClosestCore(
            start,
            end,
            radius,
            slabCenterY,
            halfThickness,
            layerMask,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: false,
            cacheTargetPartitions: false,
            out hit);
    }

    /// <summary>
    /// Sweeps a 2D circle embedded in a finite mixed slab against 3D colliders and writes hits from closest to farthest.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="slabCenterY">World-space Y coordinate of the embedded slab's center.</param>
    /// <param name="halfThickness">Positive world-space distance from the slab center plane to either face.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Optional collider on the source side. Targets sharing its host agent or excluded by the mixed hierarchy are skipped.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentException">The radius and slab half-thickness must be positive. Their combined radial reach may be at most 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int SweepCircleAgainst3DAll(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        SwiftList<PhysicsMixedHit> results,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepCircleAgainst3DAllCore(
            start,
            end,
            radius,
            slabCenterY,
            halfThickness,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: false);
    }

    internal int SweepCircleAgainstStatic3DAll(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        SwiftList<PhysicsMixedHit> results,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true,
        bool cacheTargetPartitions = false,
        bool requireClosingContact = false)
    {
        return SweepCircleAgainst3DAllCore(
            start,
            end,
            radius,
            slabCenterY,
            halfThickness,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: true,
            cacheTargetPartitions,
            requireClosingContact);
    }

    private bool SweepCircleAgainst3DClosestCore(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        LSCollider2D? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly,
        bool cacheTargetPartitions,
        out PhysicsMixedHit hit)
    {
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "Mixed swept circle radius must be greater than zero.");
        ChronicleGuard.ThrowIfArgument(halfThickness <= Fixed64.Zero, nameof(halfThickness), "Mixed swept circle half-thickness must be greater than zero.");
        ColliderGeometryPolicy.ValidateReach(new Vector2d(radius, halfThickness), nameof(radius));

        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 length)
            || length <= Fixed64.Epsilon)
        {
            ResetLastQueryCounters();
            hit = default;
            return false;
        }

        Vector3d start3D = new(start.X, slabCenterY, start.Y);
        Vector3d end3D = new(end.X, slabCenterY, end.Y);
        Vector2d direction2D = segment.Normalized;
        Vector3d direction = new(direction2D.X, Fixed64.Zero, direction2D.Y);
        CreateCircleSlabSweepBounds(start, end, radius, slabCenterY, halfThickness, out Vector3d min, out Vector3d max);
        try
        {
            _context.MixedCollisions.Collect3DCandidatesInMixedBounds(
                min,
                max,
                layerMask,
                _candidates3D,
                staticStyleOnly: staticTargetsOnly,
                cachePartitionRefresh: cacheTargetPartitions);
            LastQueryCandidateCount = _candidates3D.Count;
            LastMeshTriangleCandidateCount = 0;
            bool captureReducerDiagnostics = _context.Diagnostics.Enabled;
            QueryReducerCounters reducerCounters = default;
            bool found = false;
            PhysicsMixedHit best = default;

            for (int i = 0; i < _candidates3D.Count; i++)
            {
                if (!TrySweepCircleAgainst3DCandidate(
                    _candidates3D[i],
                    start,
                    end,
                    direction2D,
                    length,
                    radius,
                    slabCenterY,
                    halfThickness,
                    direction,
                    excludedCollider,
                    includeTriggers,
                    staticTargetsOnly,
                    captureReducerDiagnostics,
                    ref reducerCounters,
                    out PhysicsMixedHit candidate))
                {
                    continue;
                }

                if (PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, best))
                {
                    best = candidate;
                    found = true;
                }
            }

            hit = found ? best : default;
            EmitMixedSweepDiagnostics(
                GravitasColliderDimension.TwoD,
                GravitasColliderDimension.ThreeD,
                start3D,
                end3D,
                radius,
                layerMask.Bits,
                found,
                reducerCounters.AcceptedHits,
                hit,
                captureReducerDiagnostics,
                reducerCounters);
            return found;
        }
        finally
        {
            EndQuery();
        }
    }

    private int SweepCircleAgainst3DAllCore(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        SwiftList<PhysicsMixedHit> results,
        LSCollider2D? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly,
        bool cacheTargetPartitions = false,
        bool requireClosingContact = false)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "Mixed swept circle radius must be greater than zero.");
        ChronicleGuard.ThrowIfArgument(halfThickness <= Fixed64.Zero, nameof(halfThickness), "Mixed swept circle half-thickness must be greater than zero.");
        if (!staticTargetsOnly)
            ColliderGeometryPolicy.ValidateReach(new Vector2d(radius, halfThickness), nameof(radius));

        results.Clear();
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 length)
            || length <= Fixed64.Epsilon)
        {
            ResetLastQueryCounters();
            return 0;
        }

        Vector3d start3D = new(start.X, slabCenterY, start.Y);
        Vector3d end3D = new(end.X, slabCenterY, end.Y);
        Vector2d direction2D = segment.Normalized;
        Vector3d direction = new(direction2D.X, Fixed64.Zero, direction2D.Y);
        CreateCircleSlabSweepBounds(start, end, radius, slabCenterY, halfThickness, out Vector3d min, out Vector3d max);
        try
        {
            _context.MixedCollisions.Collect3DCandidatesInMixedBounds(
                min,
                max,
                layerMask,
                _candidates3D,
                staticStyleOnly: staticTargetsOnly,
                cachePartitionRefresh: cacheTargetPartitions);
            LastQueryCandidateCount = _candidates3D.Count;
            LastMeshTriangleCandidateCount = 0;
            bool captureReducerDiagnostics = _context.Diagnostics.Enabled;
            QueryReducerCounters reducerCounters = default;

            for (int i = 0; i < _candidates3D.Count; i++)
            {
                if (!TrySweepCircleAgainst3DCandidate(
                    _candidates3D[i],
                    start,
                    end,
                    direction2D,
                    length,
                    radius,
                    slabCenterY,
                    halfThickness,
                    direction,
                    excludedCollider,
                    includeTriggers,
                    staticTargetsOnly,
                    captureReducerDiagnostics,
                    ref reducerCounters,
                    out PhysicsMixedHit candidate,
                    requireClosingContact))
                {
                    continue;
                }

                results.Add(candidate);
            }

            PhysicsMixedHitSorter.SortByDistance(results);
            EmitMixedSweepDiagnostics(
                GravitasColliderDimension.TwoD,
                GravitasColliderDimension.ThreeD,
                start3D,
                end3D,
                radius,
                layerMask.Bits,
                results.Count > 0,
                results.Count,
                results.Count > 0 ? results[0] : default,
                captureReducerDiagnostics,
                reducerCounters);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

}
