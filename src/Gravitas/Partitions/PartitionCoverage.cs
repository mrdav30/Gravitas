//=======================================================================
// PartitionCoverage.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Records the exact resident footprint behind coarse scan-cell nominations.
/// A full box needs two corners, a dense hex grid needs axial row bounds,
/// and holes or overlays retain the actual address set.
/// </summary>
internal sealed class PartitionCoverage
{
    private WorldVoxelIndex _min;
    private VoxelIndex _max;
    private int _count;
    private FootprintKind _kind;

    /// <summary>Identifies the active coverage, independently of retained scratch.</summary>
    private enum FootprintKind : byte { Box, Hex, Explicit }

    // A crossing on two axes can touch four cells. Share the grid identity
    // already in _min and the first materialization sequence across their
    // keys. Keep complete identities for overlays, later edits and overflow.
    private ulong _sequence;
    private int _first, _second, _third, _fourth;
    private SwiftHashSet<WorldVoxelIndex>? _irregular;
    private SwiftHashSet<WorldScanCellIndex>? _seen;
    private SparseGuards? _guards;
    private HexRows? _hex;

    /// <summary>Keeps the return pool with the guards owned by sparse coverage.</summary>
    private sealed class SparseGuards : SwiftList<EditGuard>
    {
        internal SwiftStack<EditGuard>? Spare;
    }

    /// <summary>Stores the axial interval data only for dense hex footprints.</summary>
    private sealed class HexRows
    {
        internal HexCoverageRange Range;
    }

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
        _kind = FootprintKind.Box;
        _irregular?.Clear();
        if (_guards != null)
        {
            foreach (EditGuard guard in _guards.AsReadOnlySpan())
                if (guard.Release())
                    _guards.Spare!.Push(guard);
            _guards.Clear();
            _guards.Spare = null;
        }
    }

    internal void Update(GridWorld world, ReadOnlySpan<Voxel> voxels, SwiftList<ScanCell> cells,
        SwiftStack<EditGuard>? guards = null)
    {
        Clear();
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
                Protect(voxel, guards);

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
        if (oneGrid && Volume(min, _max) == _count)
            return;

        _kind = FootprintKind.Explicit;
        _irregular ??= new();
        foreach (Voxel voxel in voxels)
            _irregular.Add(voxel.WorldIndex);
    }

    // GridForge's resident bounds trace appends one range per grid. Equal
    // endpoint grids therefore mean a single range. Dense rectangular
    // storage emits its complete box in X/Y/Z order, including both corners.
    internal bool TryUpdateDenseBox(GridWorld world, ReadOnlySpan<Voxel> trace,
        SwiftList<ScanCell> cells, Vector3d min, Vector3d max)
    {
        Voxel first = trace[0], last = trace[trace.Length - 1];
        var grid = world.ActiveGrids[first.GridIndex];
        if (first.GridIndex != last.GridIndex || grid.StorageKind != GridStorageKind.Dense
            || grid.Configuration.TopologyKind != GridTopologyKind.RectangularPrism)
            return false;

        UpdateDenseBox(grid, first, last, cells, min, max);
        return true;
    }

    internal void UpdateDenseBox(VoxelGrid grid, Voxel first, Voxel last,
        SwiftList<ScanCell> cells, Vector3d min, Vector3d max)
    {
        Clear();
        cells.FastClear();
        _seen?.Clear();

        var bounds = SpatialBounds(grid, min, max);
        if (!TryClip(grid, first, last, bounds, out var low, out var high))
            return;

        _min = first.WorldIndex;
        _min.VoxelIndex = low;
        _max = high;
        _count = (int)Volume(low, high);
        AddCells(grid, cells, low, high);
    }

    private void AddCells(VoxelGrid grid, SwiftList<ScanCell> cells, VoxelIndex low, VoxelIndex high)
    {
        // Jump directly to the next scan cell in the original X/Y/Z
        // traversal order. GridForge clips each range to the grid.
        VoxelIndex end = default;
        for (int x = low.x; x <= high.x; x = end.x + 1)
            for (int y = low.y; y <= high.y; y = end.y + 1)
                for (int z = low.z; z <= high.z; z = end.z + 1)
                {
                    int key = grid.GetScanCellKey(new VoxelIndex(x, y, z));
                    grid.TryGetScanCellRange(key, out _, out end);
                    grid.TryGetScanCell(key, out var cell);
                    if (AddCell(cell!.WorldIndex, cells.Count))
                        cells.Add(cell);
                }
    }

    internal static FixedBoundBox SpatialBounds(VoxelGrid grid, Vector3d min, Vector3d max)
    {
        Fixed64 edge = GridTopologyMetricUtility.GetMaxCellEdge(grid);
        Vector3d padding = new(edge, edge, edge);
        return FixedBoundBox.FromMinMax(min - padding, max + padding);
    }

    internal void UpdateDenseHex(VoxelGrid grid, SwiftList<ScanCell> cells, in HexCoverageRange range)
    {
        Clear();
        cells.FastClear();
        _seen?.Clear();
        if (range.LastQ < 0)
            return;

        _kind = FootprintKind.Hex;
        (_hex ??= new()).Range = range;
        _min = new WorldVoxelIndex(grid.World!.SpawnToken, grid.GridIndex, grid.SpawnToken,
            new VoxelIndex(range.FirstQ, range.FirstLayer, int.MaxValue));
        _max = new VoxelIndex(range.LastQ, range.LastLayer, 0);
        // Adjacent Q rows can enter different R bands within one scan cell.
        // Walk every Q, jumping over layers and R values in the same cell.
        for (int q = range.FirstQ; q <= range.LastQ; q++)
        {
            if (!range.TryGetRow(q, out int first, out int last))
                continue;
            _min.VoxelIndex.z = Math.Min(_min.VoxelIndex.z, first);
            _max.z = Math.Max(_max.z, last);
            _count += (last - first + 1) * (range.LastLayer - range.FirstLayer + 1);
            AddCells(grid, cells, new VoxelIndex(q, range.FirstLayer, first),
                new VoxelIndex(q, range.LastLayer, last));
        }
    }

    private static long Volume(VoxelIndex low, VoxelIndex high) =>
        (long)(high.x - low.x + 1) * (high.y - low.y + 1) * (high.z - low.z + 1);

    // Intersect before snapping inward. GridForge clamps to the grid edge,
    // so snapping a disjoint box first could resurrect a departing plane.
    private static bool TryClip(VoxelGrid grid, Voxel first, Voxel last, FixedBoundBox bounds,
        out VoxelIndex low, out VoxelIndex high)
    {
        low = first.Index;
        high = last.Index;
        if (bounds.Contains(first.WorldPosition) && bounds.Contains(last.WorldPosition))
            return true;

        Vector3d min = Vector3d.Max(first.WorldPosition, bounds.Min);
        Vector3d max = Vector3d.Min(last.WorldPosition, bounds.Max);
        if (min.X > max.X | min.Y > max.Y | min.Z > max.Z)
            return false;

        grid.TryGetVoxelIndex(grid.CeilToGrid(min), out low);
        grid.TryGetVoxelIndex(grid.FloorToGrid(max), out high);
        return true;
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

    private bool Irregular => _kind == FootprintKind.Explicit;
    private bool HasHexRows => _kind == FootprintKind.Hex;
    private bool IsBox => _kind == FootprintKind.Box;

    // Every resident contributes to these extrema, even across grid overlays.
    // Disjoint ranges rule out a shared index. Overlap still needs an exact check.
    internal bool MayShareVoxel(PartitionCoverage other) => MayShareVoxel(other._min.VoxelIndex, other._max);

    private bool MayShareVoxel(VoxelIndex min, VoxelIndex max) =>
        _min.VoxelIndex.x <= max.x && _max.x >= min.x
        && _min.VoxelIndex.y <= max.y && _max.y >= min.y
        && _min.VoxelIndex.z <= max.z && _max.z >= min.z;

    // GridForge resident bounds and segment traces contain unique addresses.
    // Within one grid, a run fills its enclosing box iff the counts match.
    internal static bool IsCompleteBox(ReadOnlySpan<Voxel> run, out VoxelIndex min, out VoxelIndex max)
    {
        min = max = run[0].Index;
        for (int i = 1; i < run.Length; i++)
        {
            VoxelIndex index = run[i].Index;
            min = Minimum(min, index);
            max = Maximum(max, index);
        }
        return Volume(min, max) == run.Length;
    }

    internal bool SharesAddress(ReadOnlySpan<Voxel> run, bool complete, VoxelIndex min, VoxelIndex max)
    {
        if (complete)
        {
            // Disjoint index ranges cannot share an address even for
            // overlays. Only a complete box can accept on overlap alone.
            if (_count == 0 || !MayShareVoxel(min, max))
                return false;
            if (IsBox)
                return SameGrid(run[0].WorldIndex);
        }

        return SharesAnyAddress(run);
    }

    // Keep exact-address traversal separate so the JIT can inline the complete-box check.
    private bool SharesAnyAddress(ReadOnlySpan<Voxel> run)
    {
        foreach (Voxel voxel in run)
            if (CoversVoxel(voxel.WorldIndex))
                return true;
        return false;
    }

    internal bool CoversVoxel(WorldVoxelIndex index)
    {
        if (Irregular)
            return _irregular!.Contains(index);
        if (HasHexRows)
            return SameGrid(index) && _hex!.Range.Contains(index.VoxelIndex);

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

        return TryFirstBox(other, gridIndex, out first);
    }

    // The minimum corner is first in both orders if both footprints cover
    // it. Hex rows can exclude this corner and require the per-cell search.
    internal bool TryFirstBox(PartitionCoverage other, ushort gridIndex, out WorldVoxelIndex first)
    {
        first = _min;
        first.VoxelIndex = Maximum(_min.VoxelIndex, other._min.VoxelIndex);
        return !Irregular && !other.Irregular && first.GridIndex == gridIndex
            && CoversVoxel(first) && other.CoversVoxel(first);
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
        if (visits == null && IsBox && other.IsBox && awake?.IsBox != false)
        {
            first = address;
            return true;
        }

        // An arbitrarily large sparse cell can contain just two distant residents.
        long volume = Volume(min, max);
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

        // Dense footprints contain every layer and R in the intersected
        // row. Only explicit address sets can have holes inside it.
        bool explicitAddresses = Irregular || other.Irregular || awake?.Irregular == true;
        ref VoxelIndex v = ref address.VoxelIndex;
        for (v.x = min.x; v.x <= max.x; v.x++)
        {
            int low = min.z, high = max.z;
            if (!ClipRow(v.x, ref low, ref high) || !other.ClipRow(v.x, ref low, ref high)
                || (awake != null && !awake.ClipRow(v.x, ref low, ref high)))
                continue;
            for (v.y = min.y; v.y <= max.y; v.y++)
                for (v.z = low; v.z <= high; v.z++)
                {
                    if (explicitAddresses && !Shared(address))
                        continue;
                    first = address;
                    if (visits == null)
                        return true;
                    found = true;
                    visits.Add(pair.At(address));
                }
        }
        return found;

        bool Shared(WorldVoxelIndex index) => CoversVoxel(index) && other.CoversVoxel(index)
            && (awake == null || awake.CoversVoxel(index));
    }

    private bool ClipRow(int q, ref int low, ref int high)
    {
        if (!HasHexRows)
            return true;
        if (!_hex!.Range.TryGetRow(q, out int start, out int end))
            return false;
        low = Math.Max(low, start);
        high = Math.Min(high, end);
        return low <= high;
    }

    private void Protect(Voxel voxel, SwiftStack<EditGuard> spare)
    {
        if (!voxel.TryGetPartition(out EditGuard? guard))
        {
            guard = spare.Count > 0 ? spare.Pop() : new EditGuard();
            ChronicleGuard.ThrowIfTrue(!voxel.TryAddPartition(guard), nameof(PartitionCoverage),
                "Unable to protect a resident sparse voxel.");
        }
        guard!.References++;
        (_guards ??= new()).Spare = spare;
        _guards.Add(guard);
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
