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
    // Registered IDs are nonnegative. Unsigned order puts every dynamic
    // target first, then every static-style target, each by its full ID.
    private const uint StaticStyle = 1u << 31;
    private readonly uint _targetKey;
    internal int Target => (int)(_targetKey & int.MaxValue);

    internal PartitionCandidate(WorldVoxelIndex address, int source, int target, bool staticStyle)
    {
        Address = address;
        Source = source;
        _targetKey = (uint)target | (staticStyle ? StaticStyle : 0u);
    }

    internal PartitionCandidate At(WorldVoxelIndex address) => new(address, Source, Target, (_targetKey & StaticStyle) != 0);

    internal bool IsSpatialAwake(GravitasWorldContext context)
    {
        // Spatial callbacks run after distribution. The nominated source
        // still covers this exact voxel, but its awake bit can change.
        // A published awake source covers every one of its addresses.
        // Direct edits invalidate publication. Another member may still
        // keep this voxel awake when the source is asleep or absent.
        if (context.Physics.TryGetColliderById(Source, out var source)
            && source!.PublishedPartitionAwake == true && source.CoversVoxel(Address))
            return true;

        var cell = Resolve<PhysicsPartition>(context.World, Address);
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

    /// <summary>Orders runs by voxel, breaking ties by original nomination order.</summary>
    internal readonly struct RunOrder : IComparer<int>
    {
        private readonly PartitionCandidate[] _pairs;
        internal RunOrder(PartitionCandidate[] pairs) => _pairs = pairs;

        public int Compare(int left, int right)
        {
            int order = WorldVoxelIndexOrdering.Compare3D(_pairs[left].Address, _pairs[right].Address);
            return order != 0 ? order : left.CompareTo(right);
        }
    }

    /// <summary>Orders the spatial candidate queue, including candidates added by wakes.</summary>
    internal readonly struct Order : IComparer<PartitionCandidate>
    {
        public int Compare(PartitionCandidate left, PartitionCandidate right)
        {
            int result = WorldVoxelIndexOrdering.Compare3D(left.Address, right.Address);
            if (result == 0)
                result = left.Source.CompareTo(right.Source);
            return result != 0 ? result : left._targetKey.CompareTo(right._targetKey);
        }
    }
}
