//=======================================================================
// GravitasQuery3DService.Batch.cs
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
/// Owns batched 3D query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery3DService
{
    private readonly SwiftList<Physics3DHit> _batch3DHits = new();

    /// <summary>Gets the submitted request count for the most recent 3D batch to begin processing.</summary>
    /// <value>The input span length, set before the first request runs. A later request can fail before this many requests complete.</value>
    /// <remarks>A batch rejected during initial validation preserves the previous count. Resetting the service clears it.</remarks>
    public int LastBatchRequestCount { get; private set; }

    /// <summary>Gets the accumulated hit count for the most recent 3D batch to begin processing.</summary>
    /// <value>Hits written by completed requests. Each closest-hit request contributes zero or one. An all-hit request contributes its hit count.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchHitCount { get; private set; }

    /// <summary>Gets the accumulated candidate count for the most recent 3D batch to begin processing.</summary>
    /// <value>Sum of the candidate counts reported by completed requests.</value>
    /// <remarks>Cleared on service reset and when a batch passes initial validation. A failure during processing leaves the total for completed requests.</remarks>
    public int LastBatchCandidateCount { get; private set; }

    /// <summary>
    /// Executes multiple 3D segment raycasts and writes one closest-hit slot per request.
    /// </summary>
    /// <returns>The number of requests that produced a hit.</returns>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span.</exception>
    public int RaycastBatch(ReadOnlySpan<PhysicsRaycast3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsRaycast3DRequest request = requests[i];
            bool found = TryRaycastBatchRequest(request, out Physics3DHit hit);
            if (found)
            {
                closestHits[i] = hit;
                hitCount++;
            }
            else
            {
                closestHits[i] = default;
            }

            AccumulateBatchCounters(found ? 1 : 0);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple 3D segment raycasts and collects all hits in request order.
    /// </summary>
    /// <returns>The number of hits written to <paramref name="hits"/>.</returns>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span.</exception>
    public int RaycastAllBatch(
        ReadOnlySpan<PhysicsRaycast3DRequest> requests,
        SwiftList<Physics3DHit> hits,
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
                PhysicsRaycast3DRequest request = requests[i];
                int count = RaycastAllBatchRequest(request, _batch3DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch3DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple 3D swept-sphere queries and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The sweep radius exceeds 4,096 world units.</exception>
    public int SweepSphereBatch(ReadOnlySpan<PhysicsSweepSphere3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateSweepSphereRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsSweepSphere3DRequest request = requests[i];
            bool found = SweepSphere(
                request.Start,
                request.End,
                request.Radius,
                request.LayerMask,
                request.ExcludedCollider,
                out Physics3DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple 3D swept-sphere queries and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The sweep radius exceeds 4,096 world units.</exception>
    public int SweepSphereAllBatch(
        ReadOnlySpan<PhysicsSweepSphere3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateSweepSphereRequests(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsSweepSphere3DRequest request = requests[i];
                int count = SweepSphereAllBatchRequest(request, _batch3DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch3DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple registered capsule-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCapsuleBatch(ReadOnlySpan<PhysicsSweepCapsule3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepCapsule3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered capsule-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCapsuleAllBatch(
        ReadOnlySpan<PhysicsSweepCapsule3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepCapsule3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cuboid-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCuboidBatch(ReadOnlySpan<PhysicsSweepCuboid3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepCuboid3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cuboid-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCuboidAllBatch(
        ReadOnlySpan<PhysicsSweepCuboid3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepCuboid3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cylinder-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCylinderBatch(ReadOnlySpan<PhysicsSweepCylinder3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepCylinder3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cylinder-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCylinderAllBatch(
        ReadOnlySpan<PhysicsSweepCylinder3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepCylinder3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cone-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepConeBatch(ReadOnlySpan<PhysicsSweepCone3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepCone3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered cone-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepConeAllBatch(
        ReadOnlySpan<PhysicsSweepCone3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepCone3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered convex mesh-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The source belongs to another context or uses concave mesh collision.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepConvexMeshBatch(ReadOnlySpan<PhysicsSweepConvexMesh3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepConvexMesh3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered convex mesh-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The source belongs to another context or uses concave mesh collision.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepConvexMeshAllBatch(
        ReadOnlySpan<PhysicsSweepConvexMesh3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepConvexMesh3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered compound-source sweeps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>
    /// A short output span is rejected before any slot is written. Sources are checked in request order.
    /// If a source is rejected, earlier slots contain their results. The rejected and subsequent slots retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.ArgumentNullException">A request has a null source, including a default-initialized request.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCompoundBatch(ReadOnlySpan<PhysicsSweepCompound3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ResetBatchCounters(requests.Length);

        try
        {
            int hitCount = 0;
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                PhysicsSweepCompound3DRequest request = requests[i];
                bool found = TrySweepSourceBatchRequest(
                    request.Source,
                    request.Displacement,
                    request.LayerMask,
                    request.ExcludedCollider,
                    request.IncludeTriggers,
                    ref preparedSource,
                    ref preparedDisplacement,
                    out Physics3DHit hit);
                WriteClosestHit(closestHits, i, hit, found, ref hitCount);
            }

            LastBatchHitCount = hitCount;
            return hitCount;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple registered compound-source sweeps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>
    /// A short range span is rejected before either output changes. The batch then clears the hit list.
    /// Sources are checked in request order. If a source is rejected, the list and written ranges contain the completed requests,
    /// in single-query hit order. Range slots from the rejected request onward retain their previous values.
    /// </remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null, or a request has a null source (including a default-initialized request).</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">A request source is not bound to a world context.</exception>
    public int SweepCompoundAllBatch(
        ReadOnlySpan<PhysicsSweepCompound3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        try
        {
            LSCollider? preparedSource = null;
            Vector3d preparedDisplacement = default;
            for (int i = 0; i < requests.Length; i++)
            {
                try
                {
                    PhysicsSweepCompound3DRequest request = requests[i];
                    int count = SweepSourceAllBatchRequest(
                        request.Source,
                        request.Displacement,
                        request.LayerMask,
                        request.ExcludedCollider,
                        request.IncludeTriggers,
                        ref preparedSource,
                        ref preparedDisplacement,
                        _batch3DHits);
                    AppendRange(hits, ranges, i, count);
                }
                finally
                {
                    _batch3DHits.Clear();
                }
            }

            LastBatchHitCount = hits.Count;
            return hits.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Executes multiple 3D X/Z circle overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleBatch(ReadOnlySpan<PhysicsOverlapCircle3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateOverlapCircleRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapCircle3DRequest request = requests[i];
            bool found = TryOverlapCircleBatchRequest(request, out Physics3DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple 3D X/Z circle overlaps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written. Each range uses the ordering of the corresponding single query.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleAllBatch(
        ReadOnlySpan<PhysicsOverlapCircle3DRequest> requests,
        SwiftList<Physics3DHit> hits,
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
                PhysicsOverlapCircle3DRequest request = requests[i];
                int count = OverlapCircleAllBatchRequest(request, _batch3DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch3DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple directional cone-volume overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Source sizes are checked before writing outputs. Other per-request failures can leave earlier results in the supplied buffers.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The direction is zero, length or end radius is nonpositive, the endpoint is unrepresentable, or finite-axis source reach exceeds 4,096 world units.</exception>
    public int OverlapConeBatch(ReadOnlySpan<PhysicsOverlapCone3DRequest> requests, Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateOverlapConeEnvelopes(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapCone3DRequest request = requests[i];
            bool found = TryOverlapConeBatchRequest(request, out Physics3DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    /// <summary>
    /// Executes multiple directional cone-volume overlaps and collects all hits in request order.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="hits">Caller-owned list cleared for the batch, then filled in request order. Copy its entries before reusing it for another call.</param>
    /// <param name="ranges">Caller-owned output with at least one slot per request. Each range indexes this call's shared hit list.</param>
    /// <returns>Total hits written across all requests.</returns>
    /// <remarks>Source sizes are checked before writing outputs. Other per-request failures can leave earlier results in the supplied buffers.</remarks>
    /// <exception cref="System.ArgumentNullException"><paramref name="hits"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. The direction is zero, length or end radius is nonpositive, the endpoint is unrepresentable, or finite-axis source reach exceeds 4,096 world units.</exception>
    public int OverlapConeAllBatch(
        ReadOnlySpan<PhysicsOverlapCone3DRequest> requests,
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges)
    {
        ChronicleGuard.ThrowIfNull(hits, nameof(hits));
        ValidateRangeBatchOutput(requests.Length, ranges);
        ValidateOverlapConeEnvelopes(requests);
        ResetBatchCounters(requests.Length);
        hits.Clear();

        for (int i = 0; i < requests.Length; i++)
        {
            try
            {
                PhysicsOverlapCone3DRequest request = requests[i];
                int count = OverlapConeAllBatchRequest(request, _batch3DHits);
                AppendRange(hits, ranges, i, count);
            }
            finally
            {
                _batch3DHits.Clear();
            }
        }

        LastBatchHitCount = hits.Count;
        return hits.Count;
    }

    /// <summary>
    /// Executes multiple directional 3D X/Z projected-circle overlaps and writes one closest-hit slot per request.
    /// </summary>
    /// <param name="requests">Requests read in span order for this call.</param>
    /// <param name="closestHits">Caller-owned span with at least one slot per request. A miss writes the default hit to its slot.</param>
    /// <returns>Number of requests that produced a hit.</returns>
    /// <remarks>Requests retain input order. Only the first request-count slots in the output span are written.</remarks>
    /// <exception cref="System.ArgumentException">The output span is shorter than the request span. A circle radius is outside the inclusive range 0 through 4,096 world units.</exception>
    public int OverlapCircleInDirectionBatch(
        ReadOnlySpan<PhysicsOverlapCircleInDirection3DRequest> requests,
        Span<Physics3DHit> closestHits)
    {
        ValidateClosestBatchOutput(requests.Length, closestHits);
        ValidateOverlapCircleRequests(requests);
        ResetBatchCounters(requests.Length);

        int hitCount = 0;
        for (int i = 0; i < requests.Length; i++)
        {
            PhysicsOverlapCircleInDirection3DRequest request = requests[i];
            bool found = TryOverlapCircleInDirectionBatchRequest(request, out Physics3DHit hit);
            WriteClosestHit(closestHits, i, hit, found, ref hitCount);
        }

        LastBatchHitCount = hitCount;
        return hitCount;
    }

    private bool TryRaycastBatchRequest(PhysicsRaycast3DRequest request, out Physics3DHit hit)
    {
        _currentLayerMask = request.LayerMask;
        if (!Vector3d.TrySubtract(request.End, request.Start, out Vector3d segment)
            || !Vector3d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength == Fixed64.Zero)
        {
            ResetLastQueryCounters();
            hit = default;
            return false;
        }

        Vector3d direction = segment.Normalized;
        BeginRaycastTrace(request.Start, request.End);
        return TryFindClosestHit(request.Start, request.End, direction, out hit);
    }

    private int RaycastAllBatchRequest(PhysicsRaycast3DRequest request, SwiftList<Physics3DHit> results)
    {
        _currentLayerMask = request.LayerMask;
        results.Clear();
        if (!Vector3d.TrySubtract(request.End, request.Start, out Vector3d segment)
            || !Vector3d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength == Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return 0;
        }

        BeginRaycastTrace(request.Start, request.End);
        AddAllHits(request.Start, request.End, segment.Normalized, results);
        Physics3DHitSorter.SortByDistance(results);
        return results.Count;
    }

    private int SweepSphereAllBatchRequest(PhysicsSweepSphere3DRequest request, SwiftList<Physics3DHit> results)
    {
        results.Clear();
        if (!Vector3d.TrySubtract(request.End, request.Start, out Vector3d segment)
            || !Vector3d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon
            || request.Radius <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return 0;
        }

        try
        {
            BeginSweepTrace(
                request.Start,
                request.End,
                request.Radius,
                request.LayerMask,
                request.ExcludedCollider);
            AddAllSweepHits(request.Start, request.End, segment.Normalized, request.Radius, results);
            Physics3DHitSorter.SortByDistance(results);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    private bool TrySweepSourceBatchRequest(
        LSCollider? source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider,
        bool includeTriggers,
        ref LSCollider? preparedSource,
        ref Vector3d preparedDisplacement,
        out Physics3DHit hit)
    {
        PrepareBatchConvexSweepSource(source, displacement, ref preparedSource, ref preparedDisplacement);
        LSCollider prepared = preparedSource!;
        if (!Vector3d.TryGetMagnitude(displacement, out Fixed64 displacementLength)
            || displacementLength <= Fixed64.Epsilon)
        {
            ResetLastQueryCounters();
            hit = default;
            return false;
        }

        BeginConvexSweepTrace(prepared, layerMask, excludedCollider, includeTriggers);
        return TryFindClosestConvexSweepHit(prepared, displacement, out hit);
    }

    private int SweepSourceAllBatchRequest(
        LSCollider? source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider,
        bool includeTriggers,
        ref LSCollider? preparedSource,
        ref Vector3d preparedDisplacement,
        SwiftList<Physics3DHit> results)
    {
        results.Clear();
        PrepareBatchConvexSweepSource(source, displacement, ref preparedSource, ref preparedDisplacement);
        LSCollider prepared = preparedSource!;
        if (!Vector3d.TryGetMagnitude(displacement, out Fixed64 displacementLength)
            || displacementLength <= Fixed64.Epsilon)
        {
            ResetLastQueryCounters();
            return 0;
        }

        BeginConvexSweepTrace(prepared, layerMask, excludedCollider, includeTriggers);
        AddAllConvexSweepHits(prepared, displacement, results);
        Physics3DHitSorter.SortByDistance(results);
        return results.Count;
    }

    private void PrepareBatchConvexSweepSource(
        LSCollider? source,
        Vector3d displacement,
        ref LSCollider? preparedSource,
        ref Vector3d preparedDisplacement)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        EnsureSourceBelongsToContext(source!);

        if (ReferenceEquals(source, preparedSource) && displacement.Equals(preparedDisplacement))
            return;

        PrepareConvexSweepSource(source!, displacement);
        preparedSource = source;
        preparedDisplacement = displacement;
    }

    private bool TryOverlapCircleBatchRequest(PhysicsOverlapCircle3DRequest request, out Physics3DHit hit)
    {
        _currentLayerMask = request.LayerMask;
        ResetLastQueryCounters();

        bool found = false;
        Physics3DHit closest = default;
        TraceCircleForClosestHit(
            request.Position,
            request.Radius,
            ref found,
            ref closest);

        hit = closest;
        return found;
    }

    private int OverlapCircleAllBatchRequest(PhysicsOverlapCircle3DRequest request, SwiftList<Physics3DHit> results)
    {
        _currentLayerMask = request.LayerMask;
        ResetLastQueryCounters();
        results.Clear();

        TraceCircleForAllHits(request.Position, request.Radius, results);
        Physics3DHitSorter.SortByDistance(results);
        return results.Count;
    }

    private bool TryOverlapCircleInDirectionBatchRequest(
        PhysicsOverlapCircleInDirection3DRequest request,
        out Physics3DHit hit)
    {
        _currentLayerMask = request.LayerMask;
        ResetLastQueryCounters();

        var direction = new Vector2d(
            request.Direction.X,
            request.Direction.Z);
        bool found = false;
        Physics3DHit closest = default;
        TraceCircleForDirectionalHit(
            request.Position,
            request.Radius,
            direction,
            request.MaxDistance,
            ref found,
            ref closest);

        hit = found ? closest : default;
        return found;
    }

    private bool TryOverlapConeBatchRequest(PhysicsOverlapCone3DRequest request, out Physics3DHit hit) =>
        OverlapCone(
            request.Origin,
            request.Direction,
            request.Length,
            request.EndRadius,
            out hit,
            request.LayerMask);

    private static void ValidateOverlapCircleRequests(ReadOnlySpan<PhysicsOverlapCircle3DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius < Fixed64.Zero,
                nameof(requests),
                "3D query radius cannot be negative.");
            ColliderGeometryPolicy.ValidateReach(requests[i].Radius, nameof(requests));
        }
    }

    private static void ValidateOverlapCircleRequests(
        ReadOnlySpan<PhysicsOverlapCircleInDirection3DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            ChronicleGuard.ThrowIfArgument(
                requests[i].Radius < Fixed64.Zero,
                nameof(requests),
                "3D query radius cannot be negative.");
            ColliderGeometryPolicy.ValidateReach(requests[i].Radius, nameof(requests));
        }
    }

    private static void ValidateSweepSphereRequests(ReadOnlySpan<PhysicsSweepSphere3DRequest> requests)
    {
        // Nonpositive radii retain the existing 3D miss contract.
        for (int i = 0; i < requests.Length; i++)
            ChronicleGuard.ThrowIfArgument(requests[i].Radius > ColliderGeometryPolicy.MaximumGeometryReach,
                nameof(requests), "Effective geometry reach must not exceed 4,096 world units.");
    }

    private static void ValidateOverlapConeEnvelopes(ReadOnlySpan<PhysicsOverlapCone3DRequest> requests)
    {
        for (int i = 0; i < requests.Length; i++)
        {
            // Existing sign/direction/endpoint errors retain their per-request behavior.
            if (requests[i].Length > Fixed64.Zero && requests[i].EndRadius > Fixed64.Zero)
                ColliderGeometryPolicy.ValidateFiniteAxisReach(requests[i].EndRadius, requests[i].Length, nameof(requests));
        }
    }

    private int OverlapConeAllBatchRequest(PhysicsOverlapCone3DRequest request, SwiftList<Physics3DHit> results) =>
        OverlapConeAll(
            request.Origin,
            request.Direction,
            request.Length,
            request.EndRadius,
            request.LayerMask,
            results);

    private void WriteClosestHit(Span<Physics3DHit> closestHits, int index, Physics3DHit hit, bool found, ref int hitCount)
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
        SwiftList<Physics3DHit> hits,
        Span<PhysicsQueryHitRange> ranges,
        int index,
        int count)
    {
        int start = hits.Count;
        if (count > 0)
            hits.AddRange(_batch3DHits.AsReadOnlySpan());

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

    private static void ValidateClosestBatchOutput(int requestCount, Span<Physics3DHit> closestHits)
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
}
