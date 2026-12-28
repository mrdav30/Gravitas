//=======================================================================
// GravitasQuery3DService.Raycast.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>Runs 3D raycasts and selects intersections along the ray.</content>
public sealed partial class GravitasQuery3DService
{
    /// <summary>
    /// Performs a raycast from an origin in a direction up to a maximum distance.
    /// </summary>
    /// <param name="origin">Origin in world coordinates.</param>
    /// <param name="direction">Direction in world coordinates.</param>
    /// <param name="maxDistance">Maximum distance in world units.</param>
    /// <param name="raycastHit">Closest matching hit when the query succeeds.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <remarks>A zero direction, nonpositive travel limit, or unrepresentable endpoint yields a miss with a default hit.</remarks>
    public bool Raycast(
        Vector3d origin,
        Vector3d direction,
        Fixed64 maxDistance,
        out Physics3DHit raycastHit,
        PhysicsLayerMask layerMask)
    {
        _currentLayerMask = layerMask;
        if (direction == Vector3d.Zero || maxDistance <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            raycastHit = default;
            return false;
        }

        Vector3d rayDirection = direction.Normalized;
        Vector3d requestedDisplacement = rayDirection * maxDistance;
        if (!Vector3d.TryAdd(origin, requestedDisplacement, out Vector3d end))
        {
            ResetLastQueryCounters();
            raycastHit = default;
            return false;
        }

        _worker.PrepareSegmentCheck(origin, end);
        BeginRaycastTrace();
        bool hit = TryFindClosestHit(origin, end, rayDirection, out raycastHit);
        _context.Diagnostics.EmitRayQuery(
            origin,
            end,
            Fixed64.Zero,
            layerMask.Bits,
            hit,
            hit ? 1 : 0,
            raycastHit);
        return hit;
    }

    /// <summary>
    /// Executes a raycast between two points and writes hits from closest to farthest into caller-owned storage.
    /// </summary>
    /// <param name="start3d">Start of the segment in world coordinates.</param>
    /// <param name="end3d">End of the segment in world coordinates.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int RaycastAll(
        Vector3d start3d,
        Vector3d end3d,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));

        _currentLayerMask = layerMask;
        results.Clear();

        if (!TryBeginRaycastSegment(start3d, end3d))
            return 0;

        AddAllHits(start3d, end3d, results);
        _context.Diagnostics.EmitRayQuery(
            start3d,
            end3d,
            Fixed64.Zero,
            layerMask.Bits,
            results.Count > 0,
            results.Count,
            results.Count > 0 ? results[0] : default);
        return results.Count;
    }

    private bool TryBeginRaycastSegment(Vector3d start, Vector3d end)
    {
        _worker.PrepareSegmentCheck(start, end);
        if (_worker.SegmentLength == Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return false;
        }

        BeginRaycastTrace();
        return true;
    }

    private void BeginRaycastTrace()
    {
        _redundantColliderCheck.Clear();
        _bufferIntersectionPoints.FastClear();
        _currentExcludedCollider = null;
        _currentSweepSourceCollider = null;
        _currentStaticSweepTargetsOnly = false;
        _currentIncludeTriggers = true;
        ResetLastQueryCounters();
        NextRaycastVersion();
    }

    private bool TryFindClosestHit(Vector3d start, Vector3d end, Vector3d direction, out Physics3DHit raycastHit)
    {
        bool found = false;
        Physics3DHit closestHit = default;

        TraceLineForClosestHit(start, end, direction, ref found, ref closestHit);

        raycastHit = closestHit;
        return found;
    }

    private void AddAllHits(Vector3d start, Vector3d end, SwiftList<Physics3DHit> results)
    {
        TraceLineForAllHits(start, end, _worker.SegmentDirection, results);
        Physics3DHitSorter.SortByDistance(results);
    }

    private bool TryBuildHitForCollider(
        int colliderId,
        Vector3d origin,
        Vector3d direction,
        out Physics3DHit hit)
    {
        hit = default;
        return _context.Physics.TryGetColliderById(colliderId, out LSCollider? current)
            && DoesCurrentColliderIntersectRay(current!)
            && TryBuildHit(current!, origin, direction, out hit);
    }

    private bool TryBuildHit(
        LSCollider collider,
        Vector3d origin,
        Vector3d direction,
        out Physics3DHit raycastHit)
    {
        bool found = false;
        Fixed64 closestDistance = Fixed64.Zero;
        Vector3d closestIntersection = Vector3d.Zero;

        for (int i = _bufferIntersectionPoints.Count - 1; i >= 0; i--)
        {
            Vector3d point = _bufferIntersectionPoints[i];
            // A saturated square can hide distinct long distances, including
            // a valid endpoint at MaxValue. Round those from the original points.
            Fixed64 square = Vector3d.DistanceSquared(point, origin);
            Fixed64 distance;
            if (square != Fixed64.MaxValue)
                distance = FixedMath.Sqrt(square);
            else if (!Vector3d.TryGetDistance(point, origin, out distance))
                continue;

            if (!PhysicsHitSelectionPolicy.ShouldReplaceDistance(distance, found, closestDistance))
                continue;

            found = true;
            closestDistance = distance;
            closestIntersection = point;
        }

        if (!found)
        {
            raycastHit = default;
            return false;
        }

        Vector3d normal = collider.GetNormalAtPoint(closestIntersection);
        raycastHit = new Physics3DHit(collider, closestIntersection, normal, closestDistance, direction);
        return true;
    }

    private bool DoesCurrentColliderIntersectRay(LSCollider current)
    {
        if (!_currentLayerMask.Includes(current.Layer)
            || current.RaycastVersion == RaycastVersion
            || !_redundantColliderCheck.Add(current.Id))
        {
            return false;
        }

        current.RaycastVersion = RaycastVersion;
        _bufferIntersectionPoints.FastClear();
        return current.ColliderOverlapsRay(_worker, ref _bufferIntersectionPoints);
    }
}
