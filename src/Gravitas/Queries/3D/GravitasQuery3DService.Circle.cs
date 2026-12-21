//=======================================================================
// GravitasQuery3DService.Circle.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Utility;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.Queries;

/// <content>
/// Owns 3D X/Z circle overlap query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery3DService
{
    /// <summary>
    /// Finds the closest collider whose complete X/Z projection overlaps the supplied circle.
    /// The query position's Y component does not affect classification.
    /// </summary>
    /// <param name="position">Center of the query in world X/Z coordinates. Y is ignored.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="raycastHit">Closest matching hit when the query succeeds.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public bool OverlapCircle(
        Vector3d position,
        Fixed64 radius,
        out Physics3DHit raycastHit,
        PhysicsLayerMask layerMask)
    {
        ChronicleGuard.ThrowIfArgument(
            radius < Fixed64.Zero,
            nameof(radius),
            "3D query radius cannot be negative.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        _currentLayerMask = layerMask;
        ResetLastQueryCounters();

        Physics3DHit closestHit = default;
        bool found = false;

        TraceCircleForClosestHit(position, radius, ref found, ref closestHit);

        raycastHit = closestHit;
        _context.Diagnostics.EmitCircleQuery(
            position,
            radius,
            Vector3d.Zero,
            Fixed64.Zero,
            layerMask.Bits,
            found,
            found ? 1 : 0,
            closestHit);

        return found;
    }

    /// <summary>
    /// Finds the closest projected-circle overlap whose exact separation lies in the supplied X/Z
    /// direction and whose rounded distance is within the supplied limit. Containment is admitted in
    /// every direction, and the query position's Y component is ignored.
    /// </summary>
    /// <param name="position">Center of the query in world X/Z coordinates. Y is ignored.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="direction">Directional filter projected onto world X/Z.</param>
    /// <param name="raycastHit">Closest matching hit when the query succeeds.</param>
    /// <param name="maxDistance">Maximum distance in world units.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public bool OverlapCircleInDirection(
        Vector3d position,
        Fixed64 radius,
        Vector3d direction,
        out Physics3DHit raycastHit,
        Fixed64 maxDistance,
        PhysicsLayerMask layerMask)
    {
        ChronicleGuard.ThrowIfArgument(
            radius < Fixed64.Zero,
            nameof(radius),
            "3D query radius cannot be negative.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        _currentLayerMask = layerMask;
        ResetLastQueryCounters();

        var planarDirection = new Vector2d(direction.X, direction.Z);
        Vector2d normalizedPlanarDirection = Vector2d.GetNormalized(planarDirection);
        var normalizedDirection = new Vector3d(
            normalizedPlanarDirection.X,
            Fixed64.Zero,
            normalizedPlanarDirection.Y);
        Physics3DHit closestHit = default;
        bool found = false;

        TraceCircleForDirectionalHit(
            position,
            radius,
            planarDirection,
            maxDistance,
            ref found,
            ref closestHit);

        raycastHit = closestHit;
        _context.Diagnostics.EmitCircleQuery(
            position,
            radius,
            normalizedDirection,
            maxDistance,
            layerMask.Bits,
            found,
            found ? 1 : 0,
            closestHit);

        return found;
    }

    /// <summary>
    /// Finds all colliders whose complete X/Z projections overlap the supplied circle. The query
    /// position's Y component does not affect classification.
    /// </summary>
    /// <param name="position">Center of the query in world X/Z coordinates. Y is ignored.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleAll(
        Vector3d position,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        ChronicleGuard.ThrowIfArgument(
            radius < Fixed64.Zero,
            nameof(radius),
            "3D query radius cannot be negative.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        _currentLayerMask = layerMask;
        ResetLastQueryCounters();

        results.Clear();

        TraceCircleForAllHits(position, radius, results);

        Physics3DHitSorter.SortByDistance(results);
        Physics3DHit firstHit = results.Count > 0 ? results[0] : default;
        _context.Diagnostics.EmitCircleQuery(
            position,
            radius,
            Vector3d.Zero,
            Fixed64.Zero,
            layerMask.Bits,
            results.Count > 0,
            results.Count,
            firstHit);

        return results.Count;
    }

    internal int OverlapSphereAgainstStaticAll(
        Vector3d position,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));

        results.Clear();
        if (radius <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return 0;
        }

        try
        {
            _currentLayerMask = layerMask;
            _currentExcludedCollider = excludedCollider;
            _currentIncludeTriggers = includeTriggers;
            NextCircleVersion();
            ResetLastQueryCounters();
            _redundantColliderCheck.Clear();
            _redundantVoxelCheck.Clear();

            if (_context.Collisions.StaticStyleMembershipCount == 0)
                return 0;

            var sphere = new FixedBoundSphere(position, radius);
            Vector3d extent = new(radius, radius, radius);
            var bounds = new FixedBoundVolume(position - extent, position + extent);
            ResidentGridTracer.GetCoveredVoxelsInto(_context.World, bounds.Min, bounds.Max, _coveredVoxels, _traceScratch);
            for (int i = 0; i < _coveredVoxels.Count; i++)
            {
                Voxel voxel = _coveredVoxels[i];
                if (!GridTraversal.TryGetUniquePartition(voxel, _redundantVoxelCheck, out PhysicsPartition? partition))
                    continue;

                ProcessPartitionForAllSphereHits(partition!, sphere, bounds, results);
            }

            Physics3DHitSorter.SortByDistance(results);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    private void ProcessPartitionForAllSphereHits(
        PhysicsPartition partition,
        in FixedBoundSphere sphere,
        in FixedBoundVolume bounds,
        SwiftList<Physics3DHit> results)
    {
        ProcessColliderListForAllSphereHits(partition.ContainedKinematicObjects, sphere, bounds, results);
        ProcessColliderListForAllSphereHits(partition.ContainedStaticObjects, sphere, bounds, results);
    }

    private void ProcessColliderListForAllSphereHits(
        SwiftSortedList<int>? colliderIds,
        in FixedBoundSphere sphere,
        in FixedBoundVolume bounds,
        SwiftList<Physics3DHit> results)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds)
            if (TryBuildOverlapSphereHit(colliderId, sphere, bounds, out Physics3DHit hitInfo))
                results.Add(hitInfo);
    }

    private bool TryBuildOverlapSphereHit(int colliderId, in FixedBoundSphere sphere,
        in FixedBoundVolume bounds, out Physics3DHit hit)
    {
        hit = default;
        if (!_context.Physics.TryGetColliderById(colliderId, out LSCollider? current))
            return false;

        LSCollider collider = current!;
        if (ReferenceEquals(collider, _currentExcludedCollider)
            || (_currentExcludedCollider != null
                && _context.Constraints3D.ShouldExcludeLinkedCollision(_currentExcludedCollider, collider))
            || !_currentLayerMask.Includes(collider.Layer)
            || collider.CircleQueryVersion == CircleVersion
            || (!_currentIncludeTriggers && collider.IsTrigger)
            || !IsStaticStyleSweepTarget(collider))
        {
            return false;
        }

        collider.CircleQueryVersion = CircleVersion;
        LastQueryCandidateCount++;

        // A contained search sphere can be farther from every surface than its radius.
        // Admit the occupied volume first. The witness only ranks and orients the candidate.
        return IsSphereCandidate(collider, sphere, bounds)
            && TryBuildSurfaceOverlapHit(collider, sphere.Center, sphere.Radius, out hit);
    }

    // Box refinement shares the nearest face with hit construction.
    private bool IsSphereCandidate(LSCollider target, in FixedBoundSphere sphere, in FixedBoundVolume bounds) =>
        target.Bounds.Intersects(sphere)
        && (target is LSCuboidCollider || OverlapsSphere(target, sphere, bounds, includeUnsupported: true));

    private void TraceCircleForClosestHit(
        Vector3d position,
        Fixed64 radius,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        GetPlanarCircleCandidates(position, radius);
        for (int i = 0; i < _planarCircleCandidates.Count; i++)
        {
            if (!TryBuildOverlapHit(
                    _planarCircleCandidates[i],
                    position,
                    radius,
                    out Physics3DHit hitInfo,
                    out _)
                || !PhysicsHitSelectionPolicy.ShouldReplace(hitInfo, found, closestHit))
                continue;

            found = true;
            closestHit = hitInfo;
        }
    }

    private void TraceCircleForDirectionalHit(
        Vector3d position,
        Fixed64 radius,
        Vector2d direction,
        Fixed64 maxDistance,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (direction == Vector2d.Zero)
            return;

        GetPlanarCircleCandidates(position, radius);
        for (int i = 0; i < _planarCircleCandidates.Count; i++)
        {
            if (!TryBuildOverlapHit(
                    _planarCircleCandidates[i],
                    position,
                    radius,
                    out Physics3DHit hitInfo,
                    out ProjectedSurfaceRelation relation)
                || hitInfo.Distance > maxDistance
                || (!relation.IsContained
                    && WideGeometry.GetDifferenceDotProduct2D(
                        relation.Direction.X,
                        Fixed64.Zero,
                        relation.Direction.Y,
                        Fixed64.Zero,
                        direction.X,
                        Fixed64.Zero,
                        direction.Y,
                        Fixed64.Zero).Sign <= 0)
                || !PhysicsHitSelectionPolicy.ShouldReplace(hitInfo, found, closestHit))
            {
                continue;
            }

            found = true;
            closestHit = hitInfo;
        }
    }

    private void TraceCircleForAllHits(Vector3d position, Fixed64 radius, SwiftList<Physics3DHit> results)
    {
        GetPlanarCircleCandidates(position, radius);
        for (int i = 0; i < _planarCircleCandidates.Count; i++)
            if (TryBuildOverlapHit(
                    _planarCircleCandidates[i],
                    position,
                    radius,
                    out Physics3DHit hitInfo,
                    out _))
                results.Add(hitInfo);
    }

    private void GetPlanarCircleCandidates(Vector3d position, Fixed64 radius)
    {
        var center = new Vector2d(position.X, position.Z);
        _context.Collisions.QueryPlanarColliderCandidates(
            DynamicCcdCandidateIndex2D.CreateBoundsBetween(
                center,
                center,
                radius),
            _planarCircleCandidates);
    }

    private bool TryBuildOverlapHit(
        int colliderId,
        Vector3d position,
        Fixed64 radius,
        out Physics3DHit raycastHit,
        out ProjectedSurfaceRelation relation)
    {
        raycastHit = default;
        relation = default;
        ChronicleGuard.ThrowIfTrue(
            !_context.Physics.TryGetColliderById(colliderId, out LSCollider? current),
            nameof(GravitasQuery3DService),
            "Planar query index contained an unregistered collider.");
        LSCollider collider = current!;
        if (!_currentLayerMask.Includes(collider.Layer))
            return false;

        LastQueryCandidateCount++;

        return TryBuildPlanarOverlapHit(
            collider,
            position,
            radius,
            out raycastHit,
            out relation);
    }

    private static bool TryBuildPlanarOverlapHit(
        LSCollider collider,
        Vector3d position,
        Fixed64 radius,
        out Physics3DHit hit,
        out ProjectedSurfaceRelation relation)
    {
        if (!ColliderPlanarProjection.TryGetRelation(
                collider,
                new Vector2d(position.X, position.Z),
                radius,
                out relation))
        {
            hit = default;
            return false;
        }

        hit = new Physics3DHit(
            collider,
            new ContactAnchor(relation.ContactAnchor),
            relation.OutwardNormal,
            relation.Distance,
            new Vector3d(
                relation.Offset.X,
                Fixed64.Zero,
                relation.Offset.Y));
        return true;
    }

    // Requires a candidate admitted by IsSphereCandidate.
    internal static bool TryBuildSurfaceOverlapHit(
        LSCollider collider,
        Vector3d position,
        Fixed64 radius,
        out Physics3DHit hit)
    {
        Vector3d normal = default;
        var box = collider as LSCuboidCollider;
        var anchor = new ContactAnchor(box == null
            ? collider.GetClosestSurfaceAnchor(position, out normal)
            : box.OrientedBox.GetClosestPointAnchor(position));
        if (!anchor.TryGetOffsetFrom(position, out Vector3d toPoint)
            || !Vector3d.TryGetMagnitude(toPoint, out Fixed64 distance))
        {
            hit = default;
            return false;
        }

        if (box != null)
        {
            if (!OverlapsBox(box, position, radius, toPoint))
            {
                hit = default;
                return false;
            }
            normal = box.OrientedBox.GetNearestFaceNormal(position);
        }

        hit = new Physics3DHit(collider, anchor, normal, distance, toPoint);
        return true;
    }

    private static bool OverlapsBox(LSCuboidCollider box, Vector3d center, Fixed64 radius, Vector3d toPoint)
    {
        // An unrotated box fills its tested bounds. A rotated box's anchor
        // lies on a face. Rounding its world offset moves it by at most
        // sqrt(3)/2 raw units, so one raw unit of clearance proves a hit.
        // Let the exact solid test decide containment and boundary cases.
        return box.Rotation == FixedQuaternion.Identity
            || WideGeometry.CompareDistanceToRadiusSum(toPoint, Vector3d.Zero,
                radius - Fixed64.MinIncrement, Fixed64.Zero) <= 0
            || box.OrientedBox.TryGetSphereContact(center, FixedQuaternion.Identity, radius, out _);
    }

    private static Vector3d GetClosestSurfacePoint(LSCollider collider, Vector3d position)
    {
        if (position == collider.Center && collider is not LSMeshCollider)
            return collider.Center + Vector3d.Right * collider.ScaledRadius;

        return collider.ClosestPointOnSurface(position);
    }
}
