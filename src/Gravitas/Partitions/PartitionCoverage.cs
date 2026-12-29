//=======================================================================
// PartitionCoverage.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Records the exact resident footprint behind coarse scan-cell nominations.
/// A full box needs just two corners. Holes, clipped hex rows and overlays
/// retain the actual address set. Neither representation contains collider IDs.
/// </summary>
internal sealed class PartitionCoverage
{
    private WorldVoxelIndex _min;
    private VoxelIndex _max;
    private int _count;

    // A crossing on two axes can touch four cells. Share the grid identity
    // already in _min and the first materialization sequence across their
    // keys. Keep complete identities for overlays, later edits and overflow.
    private ulong _sequence;
    private int _first, _second, _third, _fourth;
    private SwiftHashSet<WorldVoxelIndex>? _irregular;
    private SwiftHashSet<WorldScanCellIndex>? _seen;
    private SwiftList<EditGuard>? _guards;
    private SwiftStack<EditGuard>? _spare;

    internal bool ContainsCell(WorldScanCellIndex index) =>
        _count != 0 && ((HasKey(index.CellKey) && SharesIdentity(index))
            || (_seen != null && _seen.Contains(index)));

    private bool HasKey(int key) => key == _first || key == _second || key == _third || key == _fourth;

    private bool SharesIdentity(WorldScanCellIndex index) =>
        index.MaterializationSequence == _sequence && index.GridIndex == _min.GridIndex
        && index.GridSpawnToken == _min.GridSpawnToken && index.WorldSpawnToken == _min.WorldSpawnToken;

    internal static bool TryGetCell(GridWorld world, Voxel voxel, out ScanCell cell)
    {
        cell = null!;
        return world.ActiveGrids.TryGetValue(voxel.GridIndex, out VoxelGrid grid)
            && grid.SpawnToken == voxel.WorldIndex.GridSpawnToken
            && world.SpawnToken == voxel.WorldIndex.WorldSpawnToken
            && grid.TryGetScanCell(voxel.ScanCellKey, out cell!);
    }

    internal void Clear()
    {
        _count = 0;
        _irregular?.Clear();
        if (_guards != null)
        {
            foreach (EditGuard guard in _guards.AsReadOnlySpan())
                if (guard.Release())
                    _spare!.Push(guard);
            _guards.Clear();
        }
        _spare = null;
    }

    internal void Update(GridWorld world, ReadOnlySpan<Voxel> voxels, SwiftList<ScanCell> cells,
        SwiftStack<EditGuard>? guards = null)
    {
        Clear();
        _spare = guards;
        cells.FastClear();
        if (voxels.IsEmpty)
            return;

        _seen?.Clear();
        _min = voxels[0].WorldIndex;
        _max = _min.VoxelIndex;
        bool oneGrid = true;
        VoxelGrid grid = world.ActiveGrids[_min.GridIndex];
        int previousKey = -1;
        foreach (Voxel voxel in voxels)
        {
            if (grid.GridIndex != voxel.GridIndex)
            {
                grid = world.ActiveGrids[voxel.GridIndex];
                oneGrid = false;
                previousKey = -1;
            }
            if (guards != null && grid.StorageKind == GridStorageKind.Sparse)
                Protect(voxel);

            Expand(voxel.Index);
            if (previousKey == voxel.ScanCellKey)
                continue;

            previousKey = voxel.ScanCellKey;
            grid.TryGetScanCell(previousKey, out var cell);
            if (AddCell(cell!.WorldIndex, cells.Count))
                cells.Add(cell);
        }

        // Resident tracing visits each address once. Equality proves that
        // there is no missing address inside the enclosing box.
        _count = voxels.Length;
        VoxelIndex min = _min.VoxelIndex;
        if (oneGrid && (long)(_max.x - min.x + 1) * (_max.y - min.y + 1) * (_max.z - min.z + 1) == _count)
            return;

        _irregular ??= new();
        foreach (Voxel voxel in voxels)
            _irregular.Add(voxel.WorldIndex);
    }

    private bool AddCell(WorldScanCellIndex index, int count)
    {
        if (count == 0)
        {
            _sequence = index.MaterializationSequence;
            // Fill unused slots with a real key so every key value is valid.
            _first = _second = _third = _fourth = index.CellKey;
            return true;
        }

        if (SharesIdentity(index))
        {
            if (HasKey(index.CellKey))
                return false;
            switch (count)
            {
                case 1: _second = index.CellKey; return true;
                case 2: _third = index.CellKey; return true;
                case 3: _fourth = index.CellKey; return true;
            }
        }
        return (_seen ??= new()).Add(index);
    }

    private void Expand(VoxelIndex index)
    {
        _min.VoxelIndex = Minimum(_min.VoxelIndex, index);
        _max = Maximum(_max, index);
    }

    private bool Irregular => _irregular is { Count: > 0 };

    // Every resident contributes to these extrema, even across grid overlays.
    // Disjoint ranges rule out a shared index. Overlap still needs an exact check.
    internal bool MayShareVoxel(PartitionCoverage other) =>
        _min.VoxelIndex.x <= other._max.x && _max.x >= other._min.VoxelIndex.x
        && _min.VoxelIndex.y <= other._max.y && _max.y >= other._min.VoxelIndex.y
        && _min.VoxelIndex.z <= other._max.z && _max.z >= other._min.VoxelIndex.z;

    internal bool CoversVoxel(WorldVoxelIndex index)
    {
        if (Irregular)
            return _irregular!.Contains(index);

        VoxelIndex v = index.VoxelIndex;
        VoxelIndex min = _min.VoxelIndex;
        return _count != 0 && SameGrid(index)
            && v.x >= min.x && v.x <= _max.x
            && v.y >= min.y && v.y <= _max.y
            && v.z >= min.z && v.z <= _max.z;
    }

    private bool SameGrid(WorldVoxelIndex index) =>
        index.GridIndex == _min.GridIndex && index.GridSpawnToken == _min.GridSpawnToken
        && index.WorldSpawnToken == _min.WorldSpawnToken;

    // Planar distribution uses one physical witness per grid. The minimum
    // of each axis separately can describe a hole in sparse or hex coverage.
    internal bool TryFirstPlanar(PartitionCoverage other, ushort gridIndex, out WorldVoxelIndex first)
    {
        if (Irregular || other.Irregular)
        {
            var sparse = Irregular ? this : other;
            var target = Irregular ? other : this;
            bool found = false;
            first = default;
            foreach (var index in sparse._irregular!)
            {
                if (index.GridIndex == gridIndex && target.CoversVoxel(index)
                    && (!found || WorldVoxelIndexOrdering.ComparePlanar(index, first) < 0))
                {
                    first = index;
                    found = true;
                }
            }
            return found;
        }

        first = _min;
        first.VoxelIndex = Maximum(_min.VoxelIndex, other._min.VoxelIndex);
        return first.GridIndex == gridIndex && CoversVoxel(first) && other.CoversVoxel(first);
    }

    private static VoxelIndex Maximum(VoxelIndex a, VoxelIndex b) =>
        new(Math.Max(a.x, b.x), Math.Max(a.y, b.y), Math.Max(a.z, b.z));

    private static VoxelIndex Minimum(VoxelIndex a, VoxelIndex b) =>
        new(Math.Min(a.x, b.x), Math.Min(a.y, b.y), Math.Min(a.z, b.z));

    internal bool IntersectsInCell(PartitionCoverage other, GridWorld world, WorldScanCellIndex cell,
        PartitionCoverage? awake = null) =>
        SharedAddresses(other, world, cell, out _, awake);

    // Clip to the local scan range before looking for exact physical addresses.
    // A dormant spatial pair needs all witnesses because an earlier contact
    // can wake a member during the pass. Other callers need only the first.
    internal bool SharedAddresses(PartitionCoverage other, GridWorld world, WorldScanCellIndex cell,
        out WorldVoxelIndex first, PartitionCoverage? awake = null,
        SwiftList<PartitionCandidate>? visits = null, PartitionCandidate pair = default)
    {
        first = default;
        if (!ContainsCell(cell) || !other.ContainsCell(cell) || (awake != null && !awake.ContainsCell(cell)))
            return false;

        // ContainsCell verified the complete materialization for each footprint.
        // The grid is live and stable during nomination.
        var grid = world.ActiveGrids[cell.GridIndex];
        grid.TryGetScanCellRange(cell.CellKey, out var min, out var max);
        min = Maximum(min, Maximum(_min.VoxelIndex, other._min.VoxelIndex));
        max = Minimum(max, Minimum(_max, other._max));
        if (awake != null)
        {
            min = Maximum(min, awake._min.VoxelIndex);
            max = Minimum(max, awake._max);
        }
        if (min.x > max.x || min.y > max.y || min.z > max.z)
            return false;

        var address = new WorldVoxelIndex(cell.WorldSpawnToken, cell.GridIndex, cell.GridSpawnToken, min);
        if (visits == null && !Irregular && !other.Irregular && awake?.Irregular != true)
        {
            first = address;
            return true;
        }

        // An arbitrarily large sparse cell can contain just two distant residents.
        long volume = (long)(max.x - min.x + 1) * (max.y - min.y + 1) * (max.z - min.z + 1);
        var sparse = _count <= other._count ? this : other;
        bool found = false;
        if (sparse.Irregular && sparse._count < volume)
        {
            foreach (var index in sparse._irregular!)
            {
                if (!PartitionCandidate.Owns(world, cell, index) || !Shared(index))
                    continue;
                if (!found || WorldVoxelIndexOrdering.Compare3D(index, first) < 0)
                    first = index;
                found = true;
                visits?.Add(pair.At(index));
            }
            return found;
        }

        ref VoxelIndex v = ref address.VoxelIndex;
        for (v.x = min.x; v.x <= max.x; v.x++)
            for (v.y = min.y; v.y <= max.y; v.y++)
                for (v.z = min.z; v.z <= max.z; v.z++)
                {
                    if (!Shared(address))
                        continue;
                    first = address;
                    if (visits == null)
                        return true;
                    found = true;
                    visits.Add(pair.At(address));
                }
        return found;

        bool Shared(WorldVoxelIndex index) => CoversVoxel(index) && other.CoversVoxel(index)
            && (awake == null || awake.CoversVoxel(index));
    }

    private void Protect(Voxel voxel)
    {
        if (!voxel.TryGetPartition(out EditGuard? guard))
        {
            guard = _spare!.Count > 0 ? _spare.Pop() : new EditGuard();
            ChronicleGuard.ThrowIfTrue(!voxel.TryAddPartition(guard), nameof(PartitionCoverage),
                "Unable to protect a resident sparse voxel.");
        }
        guard!.References++;
        (_guards ??= new()).Add(guard);
    }

    /// <summary>Blocks sparse removal until every dimensional role leaves the address.</summary>
    internal sealed class EditGuard : VoxelPartition
    {
        private Voxel? _parent;
        internal int References;

        protected override void OnAddToVoxel(Voxel voxel) => _parent = voxel;
        protected override void OnRemoveFromVoxel(Voxel voxel) => _parent = null;

        internal bool Release()
        {
            if (--References != 0)
                return false;
            _parent?.TryRemovePartition<EditGuard>();
            return true;
        }
    }
}
