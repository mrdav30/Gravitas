//=======================================================================
// GravitasQuery3DService.Raycast.Traversal.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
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
            var candidates = Candidates();
            while (candidates.TryNext(out var collider))
            {
                if (TryBuildHitForCollider(collider, start, direction, out Physics3DHit hit)
                    && PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
                {
                    found = true;
                    closestHit = hit;
                }
            }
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
            var candidates = Candidates();
            while (candidates.TryNext(out var collider))
                if (TryBuildHitForCollider(collider, start, direction, out Physics3DHit hit))
                    results.Add(hit);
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
        var candidates = Candidates(_currentStaticSweepTargetsOnly);
        while (candidates.TryNext(out var collider))
        {
            if (IsSweepCandidate(collider) && _sweepWorker.BoundsOverlap(collider)
                && TryBuildSweepHit(collider, direction, out Physics3DHit hit)
                && PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
            {
                found = true;
                closestHit = hit;
            }
        }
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

        var candidates = Candidates(_currentStaticSweepTargetsOnly);
        while (candidates.TryNext(out var collider))
            if (IsSweepCandidate(collider) && _sweepWorker.BoundsOverlap(collider))
                TryAddHit(collider);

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
        var candidates = Candidates(_currentStaticSweepTargetsOnly);
        while (candidates.TryNext(out var collider))
        {
            if (TryBuildConvexSweepHitForCollider(collider, out Physics3DHit hit)
                && PhysicsHitSelectionPolicy.ShouldReplace(hit, found, closestHit))
            {
                found = true;
                closestHit = hit;
            }
        }
    }

    private void TraceConvexSweepForAllHits(
        LSCollider source,
        Vector3d displacement,
        SwiftList<Physics3DHit> results)
    {
        PrepareConvexSweepBounds(source, displacement, out Vector3d coverageMin, out Vector3d coverageMax);
        ResidentGridTracer.GetCoveredVoxelsInto(_context.World, coverageMin, coverageMax, _coveredVoxels, _traceScratch);
        var candidates = Candidates(_currentStaticSweepTargetsOnly);
        while (candidates.TryNext(out var collider))
            if (TryBuildConvexSweepHitForCollider(collider, out Physics3DHit hit))
                results.Add(hit);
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
}
