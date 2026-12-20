//=======================================================================
// GravitasQuery3DService.Support.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Grids;
using GridForge.Utility;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>Selects a physical support surface for a registered 3D collider.</content>
public sealed partial class GravitasQuery3DService
{
    /// <summary>Probes registered 3D geometry for physical support between complete steps in any runtime mode.</summary>
    /// <remarks>Tests each compound part separately. Prefers qualifying normals, then nearer hits,
    /// earlier live registrations and earlier authored parts. This synchronous traversal may grow query buffers.</remarks>
    /// <param name="request">Sphere probe and physical source filters.</param>
    /// <param name="support">Sampled support for Found, otherwise the default value.</param>
    /// <returns>Found, NoSupport for a complete miss, or the reason the probe could not finish.</returns>
    /// <exception cref="System.ArgumentNullException">The request has no source.</exception>
    /// <exception cref="System.ArgumentException">The source is inactive or not registered with this context.</exception>
    public Physics3DSupportQueryStatus QuerySupport(in Physics3DSupportQuery request, out Physics3DSupportHit support)
    {
        support = default;
        ResetLastQueryCounters();
        ValidateSupportSource(request);
        if (!_context.RefreshQueryPartitions())
            return Physics3DSupportQueryStatus.WorldNotReady;
        if (!TryGetSupportBounds(request, out var end, out var min, out var max))
            return Physics3DSupportQueryStatus.Unrepresentable;

        try
        {
            _redundantColliderCheck.Clear();
            _redundantVoxelCheck.Clear();
            _sweepWorker.PrepareSupport(request, end);
            ResidentGridTracer.GetCoveredVoxelsInto(_context.World, min, max, _coveredVoxels, _traceScratch);
            foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
            {
                if (!GridTraversal.TryGetUniquePartition(voxel, _redundantVoxelCheck, out PhysicsPartition? partition))
                    continue;

                ConsiderSupportMembers(partition!.ContainedKinematicObjects, request, ref support);
                ConsiderSupportMembers(partition.ContainedStaticObjects, request, ref support);
            }
            return support.Hit.Collider == null ? Physics3DSupportQueryStatus.NoSupport : Physics3DSupportQueryStatus.Found;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>Selects physical support in a pure 3D world using caller-owned work and storage limits.</summary>
    /// <param name="request">Sphere probe and physical source filters.</param>
    /// <param name="budget">Discovery, candidate and geometry work limits.</param>
    /// <param name="scratch">Exclusive reusable scratch sized for covered cells, IDs and mesh triangles.</param>
    /// <param name="support">Selected support on completion. Null for a complete miss or any incomplete attempt.</param>
    /// <param name="work">Work charged, including on incomplete attempts.</param>
    /// <returns>Completed for an authoritative outcome, otherwise the reason the attempt stopped.</returns>
    /// <exception cref="System.ArgumentNullException">The source or scratch is null.</exception>
    /// <exception cref="System.ArgumentException">The source is inactive or not registered with this context.</exception>
    /// <exception cref="System.InvalidOperationException">The supplied scratch is already in use.</exception>
    public PhysicsQueryExecutionStatus QuerySupport(in Physics3DSupportQuery request,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out Physics3DSupportHit? support, out PhysicsQueryWork work)
    {
        support = null;
        work = default;
        ChronicleGuard.ThrowIfNull(scratch, nameof(scratch));
        ValidateSupportSource(request);
        int voxelCount = 0;
        var meter = new PhysicsQueryMeter(budget);
        scratch.Borrow();
        try
        {
            if (_context.Settings.RuntimeMode != PhysicsRuntimeMode.ThreeD)
                return PhysicsQueryExecutionStatus.UnsupportedRuntimeMode;
            if (!_context.BoundedQueryPartitionsReady)
                return PhysicsQueryExecutionStatus.WorldNotReady;
            if (!TryGetSupportBounds(request, out var end, out var min, out var max))
                return PhysicsQueryExecutionStatus.Unrepresentable;

            var selection = new BoundedSphereSelection { Request = request };
            var status = ScanBoundedSphere(request.Center, end, request.Radius, min, max,
                -request.Up, request.Layers, request.Source, scratch, ref meter, out voxelCount, ref selection);
            if (status == PhysicsQueryExecutionStatus.Completed && selection.Support.Hit.Collider != null)
                support = selection.Support;
            return status;
        }
        finally
        {
            work = meter.Work;
            scratch.Release(voxelCount);
        }
    }

    private void ValidateSupportSource(in Physics3DSupportQuery request)
    {
        ChronicleGuard.ThrowIfNull(request.Source, nameof(request));
        ChronicleGuard.ThrowIfArgument(!request.Source.IsActive || request.Source.IsDeactivationInProgress
            || !_context.Physics.TryGetColliderById(request.Source.Id, out var registered)
            || !ReferenceEquals(registered, request.Source), nameof(request),
            "Support source must be active and registered in this context.");
    }

    private static bool TryGetSupportBounds(in Physics3DSupportQuery request,
        out Vector3d end, out Vector3d min, out Vector3d max)
    {
        end = min = max = default;
        Vector3d direction = -request.Up;
        if (!Fixed64.TryMultiplyAdd(direction.X, request.Distance, request.Center.X, out Fixed64 x)
            || !Fixed64.TryMultiplyAdd(direction.Y, request.Distance, request.Center.Y, out Fixed64 y)
            || !Fixed64.TryMultiplyAdd(direction.Z, request.Distance, request.Center.Z, out Fixed64 z))
            return false;
        end = new Vector3d(x, y, z);
        Vector3d padding = Vector3d.One * request.Radius;
        return Vector3d.TrySubtract(Vector3d.Min(request.Center, end), padding, out min)
            && Vector3d.TryAdd(Vector3d.Max(request.Center, end), padding, out max);
    }

    private void ConsiderSupportMembers(SwiftSortedList<int>? members,
        in Physics3DSupportQuery request, ref Physics3DSupportHit support)
    {
        if (members == null) return;
        foreach (int id in members.AsReadOnlySpan())
        {
            if (!_redundantColliderCheck.Add(id)
                || !_context.Physics.TryGetColliderById(id, out var target)
                || ReferenceEquals(request.Source, target) || !request.Layers.Includes(target!.Layer)
                || !IsPhysicalSupport(request.Source, target))
                continue;
            LastQueryCandidateCount++;
            if (_sweepWorker.BoundsOverlap(target))
                ConsiderSupport(request, target, null, ref support);
        }
    }

    private bool IsPhysicalSupport(LSCollider source, LSCollider target) =>
        PhysicsHitSelectionPolicy.IsSupportTarget(target.IsTrigger, target.Body?.MotionType)
        && _context.Physics.RequireCollisionPair(source, target);

    private void ConsiderSupport(in Physics3DSupportQuery request, LSCollider owner,
        MeshQueryScratch? mesh, ref Physics3DSupportHit support)
    {
        if (owner is LSCompoundCollider compound)
        {
            for (int i = 0; i < compound.PartCount; i++)
                ConsiderSupportLeaf(request, owner, compound.GetPartCollider(i), compound.GetPartIdAt(i), mesh, ref support);
        }
        else
            ConsiderSupportLeaf(request, owner, owner, default, mesh, ref support);
    }

    private void ConsiderSupportLeaf(in Physics3DSupportQuery request, LSCollider owner, LSCollider leaf,
        CompoundPartId partId, MeshQueryScratch? mesh, ref Physics3DSupportHit support)
    {
        bool found = _sweepWorker.TrySweepSupportLeaf(leaf, request, mesh, out Physics3DHit hit);
        if (mesh == null)
            LastMeshTriangleCandidateCount += _sweepWorker.LastMeshTriangleCandidateCount;
        if (!found) return;

        Fixed64 dot = Vector3d.Dot(hit.Normal, request.Up);
        if (dot < request.MinimumNormalDot) return;
        var current = support.Hit;
        if (current.Collider != null)
        {
            int tier = PhysicsHitSelectionPolicy.PreferSupport(
                dot, Vector3d.Dot(current.Normal, request.Up), request.PreferredNormalDot);
            if (tier > 0 || (tier == 0 && !PhysicsHitSelectionPolicy.SupportComesBefore(
                    hit.Distance, owner, current.Distance, current.Collider)))
                return;
        }

        // Keep the supplier's exact witness and material, but sample the owner's registration.
        support = new Physics3DSupportHit(
            new Physics3DHit(owner, hit.Anchor, hit.Normal, hit.Distance, -request.Up),
            _context.FrameCount, leaf.Material, partId);
    }
}
