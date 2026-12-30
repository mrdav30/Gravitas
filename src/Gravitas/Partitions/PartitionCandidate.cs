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
        var cell = Resolve<PhysicsPartition>(world, Address);
        return cell != null && (cell.ContainsAwakeDynamicObject(Source) || cell.HasAwakeMemberAt(Address));
    }

    // Planar callbacks may have withdrawn this attachment since nomination.
    internal static bool IsPlanarAwake(GridWorld world, WorldVoxelIndex address) =>
        Resolve<PhysicsPartition2D>(world, address)?.HasAwakeMemberAt(address) == true;

    private static T? Resolve<T>(GridWorld world, WorldVoxelIndex address) where T : ScanCellPartition
    {
        if (!world.ActiveGrids.TryGetValue(address.GridIndex, out var grid)
            || grid.SpawnToken != address.GridSpawnToken || world.SpawnToken != address.WorldSpawnToken
            || !grid.TryGetScanCell(address.VoxelIndex, out var cell))
            return null;

        cell!.TryGetPartition(cell.WorldIndex, out T? partition);
        return partition;
    }

    internal static bool Owns(GridWorld world, WorldScanCellIndex region, WorldVoxelIndex address) =>
        region.GridIndex == address.GridIndex
        && world.ActiveGrids[address.GridIndex].GetScanCellKey(address.VoxelIndex) == region.CellKey;

    /// <summary>Orders the spatial candidate queue, including candidates added by wakes.</summary>
    internal readonly struct Order : IComparer<PartitionCandidate>
    {
        public int Compare(PartitionCandidate left, PartitionCandidate right)
        {
            int result = WorldVoxelIndexOrdering.Compare3D(left.Address, right.Address);
            if (result == 0)
                result = left.Source.CompareTo(right.Source);
            if (result == 0)
                result = left._staticStyle.CompareTo(right._staticStyle);
            return result != 0 ? result : left.Target.CompareTo(right.Target);
        }
    }
}
