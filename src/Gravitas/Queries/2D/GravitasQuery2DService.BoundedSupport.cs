//=======================================================================
// GravitasQuery2DService.BoundedSupport.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>Queries planar support through bounded world and candidate traversal.</content>
public sealed partial class GravitasQuery2DService
{
    /// <summary>Applies the same support preference and tie rules within caller-owned work and scratch limits.</summary>
    /// <remarks>
    /// Requires pure 2D and a stable between-step host phase.
    /// Completed with null support is a proven miss. Other outcomes clear support.
    /// Serialize this call with world and collider mutation.
    /// </remarks>
    /// <param name="request">Support probe describing the source, sweep and eligibility filters.</param>
    /// <param name="budget">Independent work limits for discovery, candidate inspection and geometry.</param>
    /// <param name="scratch">Reusable caller-owned query storage. Capacity limits can prevent completion.</param>
    /// <param name="support">Selected support on completion, or null for a completed miss or incomplete query.</param>
    /// <param name="work">Work charged during this attempt, including incomplete attempts.</param>
    /// <returns>Completed when the result is authoritative. Other statuses describe why the bounded attempt could not finish.</returns>
    /// <exception cref="System.ArgumentNullException">The request has no source collider. The scratch argument must also be non-null.</exception>
    /// <exception cref="System.ArgumentException">The source is inactive or is not registered with this context.</exception>
    /// <exception cref="System.InvalidOperationException">The supplied scratch is already in use.</exception>
    public PhysicsQueryExecutionStatus QuerySupport(
        in Physics2DSupportQuery request, in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out Physics2DSupportHit? support, out PhysicsQueryWork work)
    {
        support = null;
        work = default;
        ChronicleGuard.ThrowIfNull(scratch, nameof(scratch));
        ValidateSupportSource(request);
        var meter = new PhysicsQueryMeter(budget);
        int voxelCount = 0;
        scratch.Borrow();
        try
        {
            if (_context.Settings.RuntimeMode != PhysicsRuntimeMode.TwoD)
                return PhysicsQueryExecutionStatus.UnsupportedRuntimeMode;
            if (!_context.BoundedQueryPartitionsReady)
                return PhysicsQueryExecutionStatus.WorldNotReady;
            if (!TryGetSupportBounds(request, out var end, out var min, out var max))
                return PhysicsQueryExecutionStatus.Unrepresentable;

            var status = scratch.Discover(_context, new Vector3d(min.X, Fixed64.Zero, min.Y),
                new Vector3d(max.X, Fixed64.Zero, max.Y), planar: true, ref meter, out voxelCount, out ulong sequence);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            Physics2DHit? closest = null;
            for (int i = 0; i < voxelCount; i++)
            {
                var voxel = scratch.Voxels[i]!;
                status = PhysicsQueryScratch.GetNativePartition<PhysicsPartition2D, PhysicsPartition>(
                    _context.World, voxel, ref meter, out var partition);
                if (status != PhysicsQueryExecutionStatus.Completed)
                    return status;
                if (partition == null)
                    continue;

                status = VisitBoundedSupportPartition(voxel.WorldIndex, partition, request, end,
                    min, max, scratch, ref meter, ref closest);
                if (status != PhysicsQueryExecutionStatus.Completed)
                    return status;
            }

            status = PhysicsQueryScratch.CheckView(_context, sequence, ref meter);
            if (status == PhysicsQueryExecutionStatus.Completed && closest.HasValue)
                support = new Physics2DSupportHit(closest.Value, _context.FrameCount);
            return status;
        }
        finally
        {
            scratch.Release(voxelCount);
            work = meter.Work;
        }
    }

    private PhysicsQueryExecutionStatus VisitBoundedSupportPartition(
        WorldVoxelIndex voxel, PhysicsPartition2D partition, in Physics2DSupportQuery request,
        Vector2d end, Vector2d min, Vector2d max, PhysicsQueryScratch scratch, ref PhysicsQueryMeter meter, ref Physics2DHit? closest)
    {
        var status = VisitBoundedSupportMembership(voxel, partition.ContainedDynamicObjects, request, end, min, max,
            scratch, ref meter, ref closest);
        if (status == PhysicsQueryExecutionStatus.Completed)
            status = VisitBoundedSupportMembership(voxel, partition.ContainedKinematicObjects, request, end, min, max,
                scratch, ref meter, ref closest);
        if (status == PhysicsQueryExecutionStatus.Completed)
            status = VisitBoundedSupportMembership(voxel, partition.ContainedStaticObjects, request, end, min, max,
                scratch, ref meter, ref closest);
        return status;
    }

    private PhysicsQueryExecutionStatus VisitBoundedSupportMembership(
        WorldVoxelIndex voxel, SwiftSortedList<int>? membership, in Physics2DSupportQuery request,
        Vector2d end, Vector2d min, Vector2d max, PhysicsQueryScratch scratch, ref PhysicsQueryMeter meter, ref Physics2DHit? closest)
    {
        if (membership == null || membership.Count == 0)
            return PhysicsQueryExecutionStatus.Completed;
        if (!meter.ChargeCandidates((ulong)membership.Count))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;

        foreach (int id in membership.AsReadOnlySpan())
        {
            if (!_context.Physics2D.TryGetColliderById(id, out var collider)
                || !collider!.IsActive || !collider.CoversVoxel(voxel)
                || !request.Layers.Includes(collider.Layer) || !IsSupportCandidate(request, collider)
                || collider.MaxX < min.X || collider.MinX > max.X
                || collider.MaxY < min.Y || collider.MinY > max.Y)
                continue;

            var status = scratch.RememberCandidate(id, ref meter, out bool isNew);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (!isNew)
                continue;

            status = VisitBoundedSupportCandidate(collider, request, end, ref meter, ref closest);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
        }
        return PhysicsQueryExecutionStatus.Completed;
    }

    private PhysicsQueryExecutionStatus VisitBoundedSupportCandidate(
        LSCollider2D collider, in Physics2DSupportQuery request, Vector2d end,
        ref PhysicsQueryMeter meter, ref Physics2DHit? closest)
    {
        if (!meter.ChargeCandidates(_context.Constraints2D.LinkedCollisionProbeLimit))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        if (!_context.Physics2D.RequireCollisionPair(request.Source, collider))
            return PhysicsQueryExecutionStatus.Completed;
        var status = QueryDetection2D.ReserveSupportGeometry(collider, ref meter);
        if (status != PhysicsQueryExecutionStatus.Completed)
            return status;
        QueryDetection2D.ConsiderSupport(request, end, collider, ref closest);
        return PhysicsQueryExecutionStatus.Completed;
    }
}
