//=======================================================================
// GravitasQuery3DService.Batch.Sweeps.cs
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

/// <content>Runs batches of sphere and registered collider sweeps in request order.</content>
public sealed partial class GravitasQuery3DService
{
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

    private static void ValidateSweepSphereRequests(ReadOnlySpan<PhysicsSweepSphere3DRequest> requests)
    {
        // Nonpositive radii retain the existing 3D miss contract.
        for (int i = 0; i < requests.Length; i++)
            ChronicleGuard.ThrowIfArgument(requests[i].Radius > ColliderGeometryPolicy.MaximumGeometryReach,
                nameof(requests), "Effective geometry reach must not exceed 4,096 world units.");
    }
}
