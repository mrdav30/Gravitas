//=======================================================================
// GravitasQuery3DService.Candidates.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Gravitas.Colliders;
using GridForge.Grids;

namespace Gravitas.Queries;

/// <content>Resolves native scan-cell roles against the physical voxels visited by each query.</content>
public sealed partial class GravitasQuery3DService
{
    private PhysicalCandidates Candidates(bool staticOnly = false) =>
        new(_context, _coveredVoxels.AsReadOnlySpan(), staticOnly);

    /// <summary>
    /// Borrows one trace and resolves each consecutive run of voxels in a scan cell once.
    /// Query-specific admission still deduplicates across runs, roles and grids.
    /// </summary>
    private ref struct PhysicalCandidates
    {
        private readonly GravitasWorldContext _context;
        private readonly bool _staticOnly;
        private ReadOnlySpan<Voxel> _remaining;
        private ReadOnlySpan<Voxel> _run;
        private ReadOnlySpan<int> _members;
        private ReadOnlySpan<int> _kinematics;
        private ReadOnlySpan<int> _statics;

        internal PhysicalCandidates(GravitasWorldContext context, ReadOnlySpan<Voxel> voxels, bool staticOnly)
        {
            _context = context;
            _remaining = voxels;
            _staticOnly = staticOnly;
        }

        internal bool TryNext(out LSCollider candidate)
        {
            while (!_members.IsEmpty || NextRole())
            {
                int id = _members[0];
                _members = _members.Slice(1);
                if (_context.Physics.TryGetColliderById(id, out var collider) && SharesAddress(collider!))
                {
                    candidate = collider!;
                    return true;
                }
            }

            candidate = null!;
            return false;
        }

        // Require an exact shared address before a query stamps the collider as
        // visited. A nearby sparse voxel may nominate it before a later valid hit.
        private readonly bool SharesAddress(LSCollider collider)
        {
            foreach (Voxel voxel in _run)
                if (collider.CoversVoxel(voxel.WorldIndex))
                    return true;
            return false;
        }

        private PhysicsPartition? TakeRun()
        {
            Voxel first = _remaining[0];
            int count = 1;
            while (count < _remaining.Length && _remaining[count].GridIndex == first.GridIndex
                && _remaining[count].ScanCellKey == first.ScanCellKey)
                count++;
            _run = _remaining.Slice(0, count);
            _remaining = _remaining.Slice(count);
            // These resident voxels were just traced in the serialized host phase.
            var grid = _context.World.ActiveGrids[first.GridIndex];
            grid.TryGetScanCell(first.ScanCellKey, out var cell);
            cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition);
            return partition;
        }

        private bool NextRole()
        {
            while (_kinematics.IsEmpty && _statics.IsEmpty)
            {
                if (_remaining.IsEmpty)
                    return false;

                PhysicsPartition? partition = TakeRun();
                if (partition == null)
                    continue;

                if (partition.ContainedKinematicObjects is { } kinematic)
                    _kinematics = kinematic.AsReadOnlySpan();
                if (partition.ContainedStaticObjects is { } stationary)
                    _statics = stationary.AsReadOnlySpan();
                if (!_staticOnly && partition.ContainedDynamicObjects is { Count: > 0 } dynamicIds)
                {
                    _members = dynamicIds.AsReadOnlySpan();
                    return true;
                }
            }

            if (!_kinematics.IsEmpty)
            {
                _members = _kinematics;
                _kinematics = default;
            }
            else
            {
                _members = _statics;
                _statics = default;
            }
            return true;
        }
    }
}
