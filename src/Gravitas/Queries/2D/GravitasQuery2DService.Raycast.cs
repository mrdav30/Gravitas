//=======================================================================
// GravitasQuery2DService.Raycast.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns pure 2D segment raycast query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery2DService
{
    /// <summary>
    /// Finds the closest pure 2D collider hit by the segment from <paramref name="start"/> to <paramref name="end"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    public bool Raycast(Vector2d start, Vector2d end, out Physics2DHit hit)
    {
        return Raycast(start, end, PhysicsLayerMask.All, out hit);
    }

    /// <summary>
    /// Finds the closest pure 2D collider on an included layer hit by the segment.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    public bool Raycast(Vector2d start, Vector2d end, PhysicsLayerMask layerMask, out Physics2DHit hit)
    {
        return RaycastCore(start, end, layerMask, out hit, groundingBody: null);
    }

    internal bool RaycastForGrounding(Vector2d start, Vector2d end, SolidBody2D body, out Physics2DHit hit)
    {
        return RaycastCore(start, end, _context.Settings.GroundCheckLayerMask, out hit, body);
    }

    private bool RaycastCore(
        Vector2d start, Vector2d end, PhysicsLayerMask layerMask,
        out Physics2DHit hit, SolidBody2D? groundingBody)
    {
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength == Fixed64.Zero)
        {
            LastQueryCandidateCount = 0;
            hit = default;
            return false;
        }

        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextRaycastVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                CreateMin(start, end),
                CreateMax(start, end),
                layerMask,
                queryVersion,
                raycastQuery: true,
                _queryCandidates);

            LastQueryCandidateCount = _queryCandidates.Count;
            bool found = false;
            Physics2DHit closest = default;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                // Only accepted witnesses enter closest. Ground policy is pure, so
                // losing hits need no additional normal normalization or filtering.
                if (!QueryDetection2D.TryRaycast(start, end, segment, segmentLength, _queryCandidates[i], out Physics2DHit candidate)
                    || !PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, closest, groundingBody is not null)
                    || (groundingBody is not null && !groundingBody.IsValidGroundHit(candidate)))
                {
                    continue;
                }

                closest = candidate;
                found = true;
            }

            hit = closest;
            return found;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Writes all pure 2D colliders hit by the segment into <paramref name="results"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int RaycastAll(Vector2d start, Vector2d end, SwiftList<Physics2DHit> results)
    {
        return RaycastAll(start, end, PhysicsLayerMask.All, results);
    }

    /// <summary>
    /// Writes all pure 2D colliders on included layers hit by the segment into <paramref name="results"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int RaycastAll(Vector2d start, Vector2d end, PhysicsLayerMask layerMask, SwiftList<Physics2DHit> results)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));

        results.Clear();
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength == Fixed64.Zero)
        {
            LastQueryCandidateCount = 0;
            return 0;
        }

        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextRaycastVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                CreateMin(start, end),
                CreateMax(start, end),
                layerMask,
                queryVersion,
                raycastQuery: true,
                _queryCandidates);

            LastQueryCandidateCount = _queryCandidates.Count;
            for (int i = 0; i < _queryCandidates.Count; i++)
                if (QueryDetection2D.TryRaycast(start, end, segment, segmentLength, _queryCandidates[i], out Physics2DHit hit))
                    results.Add(hit);

            Physics2DHitSorter.SortByDistance(results);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

}
