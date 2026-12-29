//=======================================================================
// PartitionCandidate.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using GridForge.Grids;
using GridForge.Spatial;

namespace Gravitas;

/// <summary>
/// Orders regional nominations by the first physical voxel shared by the pair,
/// then by the source ID, dynamic-before-static role and target ID.
/// </summary>
internal readonly struct PartitionCandidate
{
    internal readonly WorldVoxelIndex Address;
    internal readonly int Source;
    internal readonly int Target;
    private readonly bool _staticStyle;

    internal PartitionCandidate(WorldVoxelIndex address, int source, int target, bool staticStyle) =>
        (Address, Source, Target, _staticStyle) = (address, source, target, staticStyle);

    internal PartitionCandidate At(WorldVoxelIndex address) => new(address, Source, Target, _staticStyle);

    internal bool IsSpatialAwake(GridWorld world)
    {
        // Spatial callbacks run after distribution. The nominated source
        // still covers this exact voxel, but its awake bit can change.
        var cell = Resolve<PhysicsPartition>(world);
        return cell != null && (cell.ContainsAwakeDynamicObject(Source) || cell.HasAwakeMemberAt(Address));
    }

    // Planar callbacks may have withdrawn this attachment since nomination.
    internal bool IsPlanarAwake(GridWorld world) =>
        Resolve<PhysicsPartition2D>(world)?.HasAwakeMemberAt(Address) == true;

    private T? Resolve<T>(GridWorld world) where T : ScanCellPartition
    {
        if (!world.ActiveGrids.TryGetValue(Address.GridIndex, out var grid)
            || grid.SpawnToken != Address.GridSpawnToken || world.SpawnToken != Address.WorldSpawnToken
            || !grid.TryGetScanCell(Address.VoxelIndex, out var cell))
            return null;

        cell!.TryGetPartition(cell.WorldIndex, out T? partition);
        return partition;
    }

    internal static bool Owns(GridWorld world, WorldScanCellIndex region, WorldVoxelIndex address) =>
        region.GridIndex == address.GridIndex
        && world.ActiveGrids[address.GridIndex].GetScanCellKey(address.VoxelIndex) == region.CellKey;

    /// <summary>Uses X/Z/Y order for planar contacts and X/Y/Z order for spatial ones.</summary>
    internal readonly struct Order : IComparer<PartitionCandidate>
    {
        private readonly bool _planar;

        internal Order(bool planar) => _planar = planar;

        public int Compare(PartitionCandidate left, PartitionCandidate right)
        {
            int result = _planar ? WorldVoxelIndexOrdering.ComparePlanar(left.Address, right.Address)
                : WorldVoxelIndexOrdering.Compare3D(left.Address, right.Address);
            if (result == 0)
                result = left.Source.CompareTo(right.Source);
            if (result == 0)
                result = left._staticStyle.CompareTo(right._staticStyle);
            return result != 0 ? result : left.Target.CompareTo(right.Target);
        }
    }
}
