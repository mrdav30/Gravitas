//=======================================================================
// GravitasQueryMixedService.Batch.cs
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
/// Owns batched mixed 3D/2D query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQueryMixedService
{
    private readonly SwiftList<PhysicsMixedHit> _batchMixedHits = new();

    /// <summary>Gets the submitted request count for the most recent Mixed batch to begin processing.</summary>
    /// <value>The input span length, set before the first request runs. A later request can fail before this many requests complete.</value>
    /// <remarks>A batch rejected during initial validation preserves the previous count. Resetting the service clears it.</remarks>
    public int LastBatchRequestCount { get; private set; }

    /// <summary>Gets the accumulated hit count for the most recent Mixed batch to begin processing.</summary>
    /// <value>Hits written by completed requests. Each closest-hit request contributes zero or one. An all-hit request contributes its hit count.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchHitCount { get; private set; }

    /// <summary>Gets the accumulated candidate count for the most recent Mixed batch to begin processing.</summary>
    /// <value>Sum of the candidate counts reported by completed requests.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchCandidateCount { get; private set; }

    /// <summary>Gets the accumulated mesh-triangle candidate count for the most recent Mixed batch to begin processing.</summary>
    /// <value>Sum of the mesh-triangle candidate counts reported by completed requests.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchMeshTriangleCandidateCount { get; private set; }

    /// <summary>
    /// Executes multiple mixed swept-sphere-against-2D queries and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The sweep radius is outside (0, 4,096] world units.</exception>
    public int SweepSphereAgainst2DBatch(
        ReadOnlySpan<PhysicsSweepSphereAgainst2DRequest> requests,
        Span<PhysicsMixedHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateSweepSphereAgainst2DRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsSweepSphereAgainst2DRequest request = requests[i];
            bool found = SweepSphereAgainst2D(
                request.Start,
                request.End,
                request.Radius,
                request.LayerMask,
                out PhysicsMixedHit hit,
                request.ExcludedCollider,
                request.IncludeTriggers);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple mixed swept-sphere-against-2D queries and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The sweep radius is outside (0, 4,096] world units.</exception>
    public int SweepSphereAgainst2DAllBatch(
        ReadOnlySpan<PhysicsSweepSphereAgainst2DRequest> requests,
        SwiftList<PhysicsMixedHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateSweepSphereAgainst2DRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsSweepSphereAgainst2DRequest request = requests[i];
                int count = SweepSphereAgainst2DAll(
                    request.Start,
                    request.End,
                    request.Radius,
                    request.LayerMask,
                    _batchMixedHits,
                    request.ExcludedCollider,
                    request.IncludeTriggers);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batchMixedHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple mixed swept-circle-against-3D queries and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The radius and slab half-thickness must be positive. Their combined radial reach may be at most 4,096 world units.</exception>
    public int SweepCircleAgainst3DBatch(
        ReadOnlySpan<PhysicsSweepCircleAgainst3DRequest> requests,
        Span<PhysicsMixedHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateSweepCircleAgainst3DRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsSweepCircleAgainst3DRequest request = requests[i];
            bool found = SweepCircleAgainst3D(
                request.Start,
                request.End,
                request.Radius,
                request.SlabCenterY,
                request.HalfThickness,
                request.LayerMask,
                out PhysicsMixedHit hit,
                request.ExcludedCollider,
                request.IncludeTriggers);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple mixed swept-circle-against-3D queries and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The radius and slab half-thickness must be positive. Their combined radial reach may be at most 4,096 world units.</exception>
    public int SweepCircleAgainst3DAllBatch(
        ReadOnlySpan<PhysicsSweepCircleAgainst3DRequest> requests,
        SwiftList<PhysicsMixedHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateSweepCircleAgainst3DRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsSweepCircleAgainst3DRequest request = requests[i];
                int count = SweepCircleAgainst3DAll(
                    request.Start,
                    request.End,
                    request.Radius,
                    request.SlabCenterY,
                    request.HalfThickness,
                    request.LayerMask,
                    _batchMixedHits,
                    request.ExcludedCollider,
                    request.IncludeTriggers);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batchMixedHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    private void WriteClosestHit(Span<PhysicsMixedHit> closestHits, int index, PhysicsMixedHit hit, bool found, ref int hitCount)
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
        SwiftList<PhysicsMixedHit> hits,
        Span<PhysicsQueryHitRange> ranges,
        int index,
        int count)
    {
        int start = hits.Count;
        if (count > 0)
            hits.AddRange(_batchMixedHits.AsReadOnlySpan());

        ranges[index] = new PhysicsQueryHitRange(start, count);
        AccumulateBatchCounters(count);
    }

    private void ResetBatchCounters(int requestCount)
    {
        LastBatchRequestCount = requestCount;
        LastBatchHitCount = 0;
        LastBatchCandidateCount = 0;
        LastBatchMeshTriangleCandidateCount = 0;
    }

    private void AccumulateBatchCounters(int hitCount)
    {
        LastBatchHitCount += hitCount;
        LastBatchCandidateCount += LastQueryCandidateCount;
        LastBatchMeshTriangleCandidateCount += LastMeshTriangleCandidateCount;
    }

    private static void ValidateClosestBatchOutput(int requestCount, Span<PhysicsMixedHit> closestHits)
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

    private static void ValidateSweepSphereAgainst2DRequests(ReadOnlySpan<PhysicsSweepSphereAgainst2DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius <= Fixed64.Zero,
                nameof(requests),
                "Mixed swept sphere radius must be greater than zero.");
            ColliderGeometryPolicy.ValidateReach(requests[i].Radius, nameof(requests));
        }
    }

    private static void ValidateSweepCircleAgainst3DRequests(ReadOnlySpan<PhysicsSweepCircleAgainst3DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius <= Fixed64.Zero,
                nameof(requests),
                "Mixed swept circle radius must be greater than zero.");
            ChronicleGuard.ThrowIfArgument(
                requests[i].HalfThickness <= Fixed64.Zero,
                nameof(requests),
                "Mixed swept circle half-thickness must be greater than zero.");
            ColliderGeometryPolicy.ValidateReach(new Vector2d(requests[i].Radius, requests[i].HalfThickness), nameof(requests));
        }
    }
}
