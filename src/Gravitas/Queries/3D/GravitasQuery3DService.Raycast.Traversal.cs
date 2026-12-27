//=======================================================================
// GravitasQuery3DService.Raycast.Traversal.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Grids;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns partition traversal for 3D raycasts, swept spheres, and registered-source sweeps.
/// </content>
public sealed partial class GravitasQuery3DService
{
    private void TraceLineForClosestHit(
        Vector3d start,
        Vector3d end,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        try
        {
            ResidentGridTracer.GetSegmentCandidatesInto(_context.World, start, end, _coveredVoxels, _traceScratch);
            for (int i = 0; i < _coveredVoxels.Count; i++)
                ProcessTraceVoxelForClosestHit(
                    _coveredVoxels[i],
                    start,
                    direction,
                    ref found,
                    ref closestHit);
        }
        finally
        {
            EndQuery();
        }
    }

    private void TraceLineForAllHits(
        Vector3d start,
        Vector3d end,
        Vector3d direction,
        SwiftList<Physics3DHit> results)
    {
        try
        {
            ResidentGridTracer.GetSegmentCandidatesInto(_context.World, start, end, _coveredVoxels, _traceScratch);
            for (int i = 0; i < _coveredVoxels.Count; i++)
                ProcessTraceVoxelForAllHits(_coveredVoxels[i], start, direction, results);
        }
        finally
        {
            EndQuery();
        }
    }

    // Resident coverage visits physical voxels once. A collider can span
    // several of them, so sweep admission still checks its query version.
    private void TraceSweepForClosestHit(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        PrepareSweepBounds(start, end, radius, out Vector3d coverageMin, out Vector3d coverageMax);
        ResidentGridTracer.GetCoveredVoxelsInto(_context.World, coverageMin, coverageMax, _coveredVoxels, _traceScratch);
        for (int i = 0; i < _coveredVoxels.Count; i++)
            ProcessSweepVoxelForClosestHit(
                _coveredVoxels[i],
                direction,
                ref found,
                ref closestHit);
    }

    private void TraceSweepForAllHits(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        Vector3d segment,
        SwiftList<Physics3DHit> results)
    {
        Vector3d? direction = null;
        PrepareSweepBounds(start, end, radius, out Vector3d coverageMin, out Vector3d coverageMax);
        ResidentGridTracer.GetCoveredVoxelsInto(_context.World, coverageMin, coverageMax, _coveredVoxels, _traceScratch);

        ReadOnlySpan<int> dynamics = default, kinematics = default, statics = default;
        foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
        {
            if (!voxel.TryGetPartition(out PhysicsPartition? partition))
                continue;

            if (!_currentStaticSweepTargetsOnly)
                Visit(partition!.ContainedDynamicObjects, ref dynamics);
            Visit(partition!.ContainedKinematicObjects, ref kinematics);
            Visit(partition.ContainedStaticObjects, ref statics);
        }

        // Reject repeated lists before entering the candidate loop.
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        void Visit(SwiftSortedList<int>? members, ref ReadOnlySpan<int> previous)
        {
            if (members == null || members.Count == 0)
                return;

            // A narrower voxel can repeat either end of the last sorted role list.
            // Keep the larger list as the hint. Other overlaps still use RaycastVersion.
            ReadOnlySpan<int> ids = members.AsReadOnlySpan();
            if (previous.StartsWith(ids) || previous.EndsWith(ids))
                return;

            previous = ids;
            Collect(ids);
        }

        void Collect(ReadOnlySpan<int> ids)
        {
            foreach (int colliderId in ids)
            {
                if (TryGetSweepCandidate(colliderId, out LSCollider? collider)
                    && _sweepWorker.BoundsOverlap(collider!))
                    TryAddHit(collider!);
            }
        }

        // Keep the large hit temporary off the stack until a candidate passes bounds.
        void TryAddHit(LSCollider collider)
        {
            if (TryBuildSweepHit(collider, direction ??= segment.Normalized, out Physics3DHit hit))
                results.Add(hit);
        }
    }

    private void TraceConvexSweepForClosestHit(
        LSCollider source,
        Vector3d displacement,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        PrepareConvexSweepBounds(source, displacement, out Vector3d coverageMin, out Vector3d coverageMax);
        ResidentGridTracer.GetCoveredVoxelsInto(_context.World, coverageMin, coverageMax, _coveredVoxels, _traceScratch);
        for (int i = 0; i < _coveredVoxels.Count; i++)
            ProcessConvexSweepVoxelForClosestHit(
                _coveredVoxels[i],
                ref found,
                ref closestHit);
    }

    private void TraceConvexSweepForAllHits(
        LSCollider source,
        Vector3d displacement,
        SwiftList<Physics3DHit> results)
    {
        PrepareConvexSweepBounds(source, displacement, out Vector3d coverageMin, out Vector3d coverageMax);
        ResidentGridTracer.GetCoveredVoxelsInto(_context.World, coverageMin, coverageMax, _coveredVoxels, _traceScratch);
        for (int i = 0; i < _coveredVoxels.Count; i++)
            ProcessConvexSweepVoxelForAllHits(_coveredVoxels[i], results);
    }

    private void PrepareSweepBounds(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        out Vector3d coverageMin,
        out Vector3d coverageMax)
    {
        Vector3d radiusExtents = Vector3d.One * radius;
        coverageMin = Vector3d.Min(start, end) - radiusExtents;
        coverageMax = Vector3d.Max(start, end) + radiusExtents;
    }

    private static void PrepareConvexSweepBounds(
        LSCollider source,
        Vector3d displacement,
        out Vector3d coverageMin,
        out Vector3d coverageMax)
    {
        coverageMin = Vector3d.Min(source.BoundsMin, source.BoundsMin + displacement);
        coverageMax = Vector3d.Max(source.BoundsMax, source.BoundsMax + displacement);
    }

    private void ProcessTraceVoxelForClosestHit(
        Voxel voxel,
        Vector3d origin,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (!voxel.IsPartioned || !voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            return;
        }

        ProcessPartitionForClosestHit(
            partition!,
            origin,
            direction,
            ref found,
            ref closestHit);
    }

    private void ProcessTraceVoxelForAllHits(
        Voxel voxel,
        Vector3d origin,
        Vector3d direction,
        SwiftList<Physics3DHit> results)
    {
        if (!voxel.IsPartioned || !voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            return;
        }

        ProcessPartitionForAllHits(partition!, origin, direction, results);
    }

    private void ProcessSweepVoxelForClosestHit(
        Voxel voxel,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (!voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            return;
        }

        ProcessPartitionForClosestSweepHit(
            partition!,
            direction,
            ref found,
            ref closestHit);
    }

    private void ProcessConvexSweepVoxelForClosestHit(
        Voxel voxel,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (!voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            return;
        }

        ProcessPartitionForClosestConvexSweepHit(
            partition!,
            ref found,
            ref closestHit);
    }

    private void ProcessConvexSweepVoxelForAllHits(
        Voxel voxel,
        SwiftList<Physics3DHit> results)
    {
        if (!voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            return;
        }

        ProcessPartitionForAllConvexSweepHits(partition!, results);
    }

    private void ProcessPartitionForClosestHit(
        PhysicsPartition partition,
        Vector3d origin,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        ProcessColliderListForClosestHit(
            partition.ContainedDynamicObjects,
            origin,
            direction,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestHit(
            partition.ContainedKinematicObjects,
            origin,
            direction,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestHit(
            partition.ContainedStaticObjects,
            origin,
            direction,
            ref found,
            ref closestHit);
    }

    private void ProcessColliderListForClosestHit(
        SwiftSortedList<int>? colliderIds,
        Vector3d origin,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds)
        {
            if (!TryBuildHitForCollider(colliderId, origin, direction, out Physics3DHit hit)
                || !PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
            {
                continue;
            }

            found = true;
            closestHit = hit;
        }
    }

    private void ProcessPartitionForAllHits(
        PhysicsPartition partition,
        Vector3d origin,
        Vector3d direction,
        SwiftList<Physics3DHit> results)
    {
        ProcessColliderListForAllHits(partition.ContainedDynamicObjects, origin, direction, results);
        ProcessColliderListForAllHits(partition.ContainedKinematicObjects, origin, direction, results);
        ProcessColliderListForAllHits(partition.ContainedStaticObjects, origin, direction, results);
    }

    private void ProcessColliderListForAllHits(
        SwiftSortedList<int>? colliderIds,
        Vector3d origin,
        Vector3d direction,
        SwiftList<Physics3DHit> results)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds)
        {
            if (TryBuildHitForCollider(colliderId, origin, direction, out Physics3DHit hit))
                results.Add(hit);
        }
    }

    private void ProcessPartitionForClosestSweepHit(
        PhysicsPartition partition,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        ProcessColliderListForClosestSweepHit(
            partition.ContainedDynamicObjects,
            direction,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestSweepHit(
            partition.ContainedKinematicObjects,
            direction,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestSweepHit(
            partition.ContainedStaticObjects,
            direction,
            ref found,
            ref closestHit);
    }

    private void ProcessColliderListForClosestSweepHit(
        SwiftSortedList<int>? colliderIds,
        Vector3d direction,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds.AsReadOnlySpan())
        {
            // Count candidates before culling. As in the all-hit path, avoid
            // building hit data for bounds misses while keeping worker checks intact.
            if (!TryGetSweepCandidate(colliderId, out LSCollider? collider)
                || !_sweepWorker.BoundsOverlap(collider!)
                || !TryBuildSweepHit(collider!, direction, out Physics3DHit hit)
                || !PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
            {
                continue;
            }

            found = true;
            closestHit = hit;
        }
    }

    private void ProcessPartitionForClosestConvexSweepHit(
        PhysicsPartition partition,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        ProcessColliderListForClosestConvexSweepHit(
            partition.ContainedDynamicObjects,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestConvexSweepHit(
            partition.ContainedKinematicObjects,
            ref found,
            ref closestHit);

        ProcessColliderListForClosestConvexSweepHit(
            partition.ContainedStaticObjects,
            ref found,
            ref closestHit);
    }

    private void ProcessPartitionForAllConvexSweepHits(
        PhysicsPartition partition,
        SwiftList<Physics3DHit> results)
    {
        if (!_currentStaticSweepTargetsOnly)
            ProcessColliderListForAllConvexSweepHits(partition.ContainedDynamicObjects, results);

        ProcessColliderListForAllConvexSweepHits(partition.ContainedKinematicObjects, results);
        ProcessColliderListForAllConvexSweepHits(partition.ContainedStaticObjects, results);
    }

    private void ProcessColliderListForClosestConvexSweepHit(
        SwiftSortedList<int>? colliderIds,
        ref bool found,
        ref Physics3DHit closestHit)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds)
        {
            if (!TryBuildConvexSweepHitForCollider(colliderId, out Physics3DHit hit)
                || !PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
            {
                continue;
            }

            found = true;
            closestHit = hit;
        }
    }

    private void ProcessColliderListForAllConvexSweepHits(
        SwiftSortedList<int>? colliderIds,
        SwiftList<Physics3DHit> results)
    {
        if (colliderIds == null)
            return;

        foreach (int colliderId in colliderIds)
        {
            if (TryBuildConvexSweepHitForCollider(colliderId, out Physics3DHit hit))
                results.Add(hit);
        }
    }

}
