//=======================================================================
// GravitasQuery2DService.Batch.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns batched pure 2D query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery2DService
{
    private readonly SwiftList<Physics2DHit> _batch2DHits = new();

    /// <summary>Gets the submitted request count for the most recent 2D batch to begin processing.</summary>
    /// <value>The input span length, set before the first request runs. A later request can fail before this many requests complete.</value>
    /// <remarks>A batch rejected during initial validation preserves the previous count. Resetting the service clears it.</remarks>
    public int LastBatchRequestCount { get; private set; }

    /// <summary>Gets the accumulated hit count for the most recent 2D batch to begin processing.</summary>
    /// <value>Hits written by completed requests. Each closest-hit request contributes zero or one. An all-hit request contributes its hit count.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchHitCount { get; private set; }

    /// <summary>Gets the accumulated candidate count for the most recent 2D batch to begin processing.</summary>
    /// <value>Sum of the candidate counts reported by completed requests.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchCandidateCount { get; private set; }

    /// <summary>
    /// Executes multiple pure 2D segment raycasts and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span.</exception>
    public int RaycastBatch(ReadOnlySpan<PhysicsRaycast2DRequest> requests, Span<Physics2DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsRaycast2DRequest request = requests[i];
            bool found = Raycast(request.Start, request.End, request.LayerMask, out Physics2DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple pure 2D segment raycasts and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span.</exception>
    public int RaycastAllBatch(
        ReadOnlySpan<PhysicsRaycast2DRequest> requests,
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsRaycast2DRequest request = requests[i];
                int count = RaycastAll(request.Start, request.End, request.LayerMask, _batch2DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch2DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple pure 2D circle overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleBatch(ReadOnlySpan<PhysicsOverlapCircle2DRequest> requests, Span<Physics2DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateOverlapCircleRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapCircle2DRequest request = requests[i];
            bool found = OverlapCircle(request.Center, request.Radius, request.LayerMask, out Physics2DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple pure 2D circle overlaps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleAllBatch(
        ReadOnlySpan<PhysicsOverlapCircle2DRequest> requests,
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateOverlapCircleRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsOverlapCircle2DRequest request = requests[i];
                int count = OverlapCircleAll(request.Center, request.Radius, request.LayerMask, _batch2DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch2DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple pure 2D AABB overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    public int OverlapAabbBatch(ReadOnlySpan<PhysicsOverlapAabb2DRequest> requests, Span<Physics2DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateOverlapAabbRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapAabb2DRequest request = requests[i];
            bool found = OverlapAabb(request.Center, request.Size, request.LayerMask, out Physics2DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple pure 2D AABB overlaps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A full size component is nonpositive or the half-diagonal exceeds 4,096 world units.</exception>
    public int OverlapAabbAllBatch(
        ReadOnlySpan<PhysicsOverlapAabb2DRequest> requests,
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateOverlapAabbRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsOverlapAabb2DRequest request = requests[i];
                int count = OverlapAabbAll(request.Center, request.Size, request.LayerMask, _batch2DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch2DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple pure 2D convex polygon overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="vertices">World-space planar vertices read during this call, in the ranges selected by the requests.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A polygon vertex range extends outside the supplied span. The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    public int OverlapPolygonBatch(
        ReadOnlySpan<PhysicsOverlapPolygon2DRequest> requests,
        ReadOnlySpan<Vector2d> vertices,
        Span<Physics2DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidatePolygonRequestRanges(requests, vertices);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapPolygon2DRequest request = requests[i];
            ReadOnlySpan<Vector2d> polygon = vertices.Slice(request.VertexStart, request.VertexCount);
            bool found = OverlapPolygon(polygon, request.LayerMask, out Physics2DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple pure 2D convex polygon overlaps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="vertices">World-space planar vertices read during this call, in the ranges selected by the requests.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A polygon vertex range extends outside the supplied span. The boundary has fewer than three vertices, is not strictly convex, or a vertex lies more than 4,096 world units from the vertex mean.</exception>
    public int OverlapPolygonAllBatch(
        ReadOnlySpan<PhysicsOverlapPolygon2DRequest> requests,
        ReadOnlySpan<Vector2d> vertices,
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidatePolygonRequestRanges(requests, vertices);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsOverlapPolygon2DRequest request = requests[i];
                ReadOnlySpan<Vector2d> polygon = vertices.Slice(request.VertexStart, request.VertexCount);
                int count = OverlapPolygonAll(polygon, request.LayerMask, _batch2DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch2DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple pure 2D swept-circle queries and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    public int SweepCircleBatch(ReadOnlySpan<PhysicsSweepCircle2DRequest> requests, Span<Physics2DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateSweepCircleRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsSweepCircle2DRequest request = requests[i];
            bool found = SweepCircle(
                request.Start,
                request.End,
                request.Radius,
                request.LayerMask,
                out Physics2DHit hit,
                request.ExcludedCollider,
                request.IncludeTriggers);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple pure 2D swept-circle queries and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    public int SweepCircleAllBatch(
        ReadOnlySpan<PhysicsSweepCircle2DRequest> requests,
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateSweepCircleRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsSweepCircle2DRequest request = requests[i];
                int count = SweepCircleAll(
                    request.Start,
                    request.End,
                    request.Radius,
                    request.LayerMask,
                    _batch2DHits,
                    request.ExcludedCollider,
                    request.IncludeTriggers);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch2DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    private void WriteClosestHit(Span<Physics2DHit> closestHits, int index, Physics2DHit hit, bool found, ref int hitCount)
    {
        if (found)
        {
            closestHits[index] = hit;
            hitCount++;
            AccumulateBatchCounters(1);
        }
        else
        {
            closestHits[index] = default;
            AccumulateBatchCounters(0);
        }
    }

    private void AppendRange(
        SwiftList<Physics2DHit> hits,
        Span<PhysicsQueryHitRange> ranges,
        int index,
        int count)
    {
        int start = hits.Count;
        if (count > 0)
            hits.AddRange(_batch2DHits.AsReadOnlySpan());

        ranges[index] = new PhysicsQueryHitRange(start, count);
        AccumulateBatchCounters(count);
    }

    private void ResetBatchCounters(int requestCount)
    {
        LastBatchRequestCount = requestCount;
        LastBatchHitCount = 0;
        LastBatchCandidateCount = 0;
    }

    private void AccumulateBatchCounters(int hitCount)
    {
        LastBatchHitCount += hitCount;
        LastBatchCandidateCount += LastQueryCandidateCount;
    }

    private static void ValidateClosestBatchOutput(int requestCount, Span<Physics2DHit> closestHits)
    {
        ChronicleGuard.ThrowIfArgument(
            closestHits.Length < requestCount,
            nameof(closestHits),
            "Closest-hit output span must contain at least one slot per request.");
    }

    private static void ValidateRangeBatchOutput(int requestCount, Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfArgument(
            ranges.Length < requestCount,
            nameof(ranges),
            "Range output span must contain at least one slot per request.");
    }

    private static void ValidatePolygonRequestRanges(
        ReadOnlySpan<PhysicsOverlapPolygon2DRequest> requests,
        ReadOnlySpan<Vector2d> vertices)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapPolygon2DRequest request = requests[i];
            ChronicleGuard.ThrowIfArgument(
                request.VertexStart < 0
                || request.VertexCount < 0
                || request.VertexStart > vertices.Length
                || request.VertexCount > vertices.Length - request.VertexStart,
                nameof(requests),
                "Polygon batch request vertex range must be contained by the supplied vertex span.");

            QueryDetection2D.ValidateConvexQueryPolygon(vertices.Slice(request.VertexStart, request.VertexCount));
        }
    }

    private static void ValidateOverlapCircleRequests(ReadOnlySpan<PhysicsOverlapCircle2DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius < Fixed64.Zero,
                nameof(requests),
                "2D query radius cannot be negative.");
            ColliderGeometryPolicy.ValidateReach(requests[i].Radius, nameof(requests));
        }
    }

    private static void ValidateOverlapAabbRequests(ReadOnlySpan<PhysicsOverlapAabb2DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
            QueryDetection2D.ValidateAabbSize(requests[i].Size);
    }

    private static void ValidateSweepCircleRequests(ReadOnlySpan<PhysicsSweepCircle2DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius <= Fixed64.Zero,
                nameof(requests),
                "2D sweep radius must be greater than zero.");
            ColliderGeometryPolicy.ValidateReach(requests[i].Radius, nameof(requests));
        }
    }
}
