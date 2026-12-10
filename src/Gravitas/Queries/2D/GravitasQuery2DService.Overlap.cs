//=======================================================================
// GravitasQuery2DService.Overlap.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns pure 2D overlap query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery2DService
{
    /// <summary>
    /// Writes all active pure 2D colliders overlapping the query circle into <paramref name="results"/>.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int OverlapCircleAll(Vector2d center, Fixed64 radius, SwiftList<Physics2DHit> results)
    {
        return OverlapCircleAll(center, radius, PhysicsLayerMask.All, results);
    }

    /// <summary>
    /// Writes all active pure 2D colliders on included layers that overlap the query circle.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int OverlapCircleAll(
        Vector2d center,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results)
    {
        return OverlapCircleAllCore(center, radius, layerMask, results, staticTargetsOnly: false);
    }

    internal int OverlapCircleAgainstStaticAll(
        Vector2d center,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return OverlapCircleAllCore(
            center,
            radius,
            layerMask,
            results,
            staticTargetsOnly: true,
            excludedCollider: excludedCollider,
            includeTriggers: includeTriggers);
    }

    /// <summary>
    /// Finds the closest active pure 2D collider overlapping the supplied query circle.
    /// </summary>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public bool OverlapCircle(Vector2d center, Fixed64 radius, out Physics2DHit hit)
    {
        return OverlapCircle(center, radius, PhysicsLayerMask.All, out hit);
    }

    /// <summary>
    /// Finds the closest active pure 2D collider on an included layer overlapping the supplied query circle.
    /// </summary>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Radius in world units from 0 through 4,096. A zero radius tests the center point.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public bool OverlapCircle(Vector2d center, Fixed64 radius, PhysicsLayerMask layerMask, out Physics2DHit hit)
    {
        ChronicleGuard.ThrowIfArgument(radius < Fixed64.Zero, nameof(radius), "2D query radius cannot be negative.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextOverlapQueryVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                new Vector2d(center.X - radius, center.Y - radius),
                new Vector2d(center.X + radius, center.Y + radius),
                layerMask,
                queryVersion,
                raycastQuery: false,
                _queryCandidates);

            LastQueryCandidateCount = _queryCandidates.Count;
            bool found = false;
            Physics2DHit closest = default;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                if (!QueryDetection2D.TryOverlapCircle(center, radius, _queryCandidates[i], out Physics2DHit candidate)
                    || !PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, closest))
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
    /// Finds the closest active pure 2D collider overlapping the supplied axis-aligned box.
    /// </summary>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="size">Positive full X/Z side lengths in world units. The half-diagonal may be at most 4,096.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    public bool OverlapAabb(Vector2d center, Vector2d size, out Physics2DHit hit)
    {
        return OverlapAabb(center, size, PhysicsLayerMask.All, out hit);
    }

    /// <summary>
    /// Finds the closest active pure 2D collider on an included layer overlapping the supplied axis-aligned box.
    /// </summary>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="size">Positive full X/Z side lengths in world units. The half-diagonal may be at most 4,096.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    public bool OverlapAabb(Vector2d center, Vector2d size, PhysicsLayerMask layerMask, out Physics2DHit hit)
    {
        Vector2d halfExtents = QueryDetection2D.ValidateAabbSize(size);
        Span<Vector2d> vertices = stackalloc Vector2d[4];
        CreateAabbVertices(center, halfExtents, vertices);
        return OverlapAreaCore(
            vertices,
            center,
            center - halfExtents,
            center + halfExtents,
            layerMask,
            out hit);
    }

    /// <summary>
    /// Writes all active pure 2D colliders overlapping the supplied axis-aligned box into <paramref name="results"/>.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="size">Positive full X/Z side lengths in world units. The half-diagonal may be at most 4,096.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentException">A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int OverlapAabbAll(Vector2d center, Vector2d size, SwiftList<Physics2DHit> results)
    {
        return OverlapAabbAll(center, size, PhysicsLayerMask.All, results);
    }

    /// <summary>
    /// Writes all active pure 2D colliders on included layers that overlap the supplied axis-aligned box.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="size">Positive full X/Z side lengths in world units. The half-diagonal may be at most 4,096.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    /// <exception cref="System.ArgumentException">A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    public int OverlapAabbAll(
        Vector2d center,
        Vector2d size,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        Vector2d halfExtents = QueryDetection2D.ValidateAabbSize(size);
        Span<Vector2d> vertices = stackalloc Vector2d[4];
        CreateAabbVertices(center, halfExtents, vertices);
        return OverlapAreaAllCore(
            vertices,
            center,
            center - halfExtents,
            center + halfExtents,
            layerMask,
            results);
    }

    /// <summary>
    /// Finds the closest active pure 2D collider overlapping the supplied convex polygon.
    /// </summary>
    /// <param name="vertices">World-space planar vertices read during this call in boundary order.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    public bool OverlapPolygon(ReadOnlySpan<Vector2d> vertices, out Physics2DHit hit)
    {
        return OverlapPolygon(vertices, PhysicsLayerMask.All, out hit);
    }

    /// <summary>
    /// Finds the closest active pure 2D collider on an included layer overlapping the supplied convex polygon.
    /// </summary>
    /// <param name="vertices">World-space planar vertices read during this call in boundary order.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    public bool OverlapPolygon(ReadOnlySpan<Vector2d> vertices, PhysicsLayerMask layerMask, out Physics2DHit hit)
    {
        QueryDetection2D.ValidateConvexQueryPolygon(vertices);
        Vector2d center = QueryDetection2D.CalculateAverageCenter(vertices);
        CalculateAreaBounds(vertices, out Vector2d min, out Vector2d max);
        return OverlapAreaCore(vertices, center, min, max, layerMask, out hit);
    }

    /// <summary>
    /// Writes all active pure 2D colliders overlapping the supplied convex polygon into <paramref name="results"/>.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="vertices">World-space planar vertices read during this call in boundary order.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentException">The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int OverlapPolygonAll(ReadOnlySpan<Vector2d> vertices, SwiftList<Physics2DHit> results)
    {
        return OverlapPolygonAll(vertices, PhysicsLayerMask.All, results);
    }

    /// <summary>
    /// Writes all active pure 2D colliders on included layers that overlap the supplied convex polygon.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="results"/>.</returns>
    /// <param name="vertices">World-space planar vertices read during this call in boundary order.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    /// <exception cref="System.ArgumentException">The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    public int OverlapPolygonAll(
        ReadOnlySpan<Vector2d> vertices,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        QueryDetection2D.ValidateConvexQueryPolygon(vertices);
        Vector2d center = QueryDetection2D.CalculateAverageCenter(vertices);
        CalculateAreaBounds(vertices, out Vector2d min, out Vector2d max);
        return OverlapAreaAllCore(vertices, center, min, max, layerMask, results);
    }

    internal void CollectAttachmentOverlaps(Vector2d center, Fixed64 radius, PhysicsLayerMask layerMask,
        LSCollider2D owner, SwiftList<ColliderLifetimeToken2D> results)
    {
        results.Clear();
        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextOverlapQueryVersion();
            Vector2d extent = new(radius, radius);
            _context.Collisions2D.CollectBoundsCandidates(center - extent, center + extent, layerMask,
                queryVersion, raycastQuery: false, _queryCandidates);
            foreach (LSCollider2D collider in _queryCandidates.AsReadOnlySpan())
                if (!ReferenceEquals(owner, collider) && QueryDetection2D.TryOverlapCircle(center, radius, collider, out _))
                    results.Add(new ColliderLifetimeToken2D(collider));
            results.SortInPlace(AttachmentTargetComparer);
        }
        finally { EndQuery(); }
    }

    private static readonly System.Collections.Generic.IComparer<ColliderLifetimeToken2D> AttachmentTargetComparer =
        System.Collections.Generic.Comparer<ColliderLifetimeToken2D>.Create(static (first, second) =>
            BodyColliderAttachment2D.CompareTargets(first.Collider, second.Collider));

    private int OverlapCircleAllCore(
        Vector2d center,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results,
        bool staticTargetsOnly,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        ChronicleGuard.ThrowIfArgument(radius < Fixed64.Zero, nameof(radius), "2D query radius cannot be negative.");
        // CCD's internal search enclosure includes padding beyond admitted shape reach.
        if (!staticTargetsOnly)
            ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        results.Clear();
        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextOverlapQueryVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                new Vector2d(center.X - radius, center.Y - radius),
                new Vector2d(center.X + radius, center.Y + radius),
                layerMask,
                queryVersion,
                raycastQuery: false,
                _queryCandidates,
                staticStyleOnly: staticTargetsOnly);

            LastQueryCandidateCount = _queryCandidates.Count;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                LSCollider2D collider = _queryCandidates[i];
                if (IsEligibleSweepCandidate(collider, excludedCollider, includeTriggers)
                    && QueryDetection2D.TryOverlapCircle(center, radius, collider, out Physics2DHit hit))
                {
                    results.Add(hit);
                }
            }

            Physics2DHitSorter.SortByDistance(results);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    private bool OverlapAreaCore(
        ReadOnlySpan<Vector2d> vertices,
        Vector2d center,
        Vector2d min,
        Vector2d max,
        PhysicsLayerMask layerMask,
        out Physics2DHit hit)
    {
        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextOverlapQueryVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                min,
                max,
                layerMask,
                queryVersion,
                raycastQuery: false,
                _queryCandidates);

            LastQueryCandidateCount = _queryCandidates.Count;
            bool found = false;
            Physics2DHit closest = default;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                if (!QueryDetection2D.TryOverlapPolygon(vertices, center, _queryCandidates[i], out Physics2DHit candidate)
                    || !PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, closest))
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

    private int OverlapAreaAllCore(
        ReadOnlySpan<Vector2d> vertices,
        Vector2d center,
        Vector2d min,
        Vector2d max,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results)
    {
        results.Clear();
        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextOverlapQueryVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                min,
                max,
                layerMask,
                queryVersion,
                raycastQuery: false,
                _queryCandidates);

            LastQueryCandidateCount = _queryCandidates.Count;
            for (int i = 0; i < _queryCandidates.Count; i++)
                if (QueryDetection2D.TryOverlapPolygon(vertices, center, _queryCandidates[i], out Physics2DHit hit))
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
