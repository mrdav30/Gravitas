//=======================================================================
// PartitionCandidate2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using GridForge.Spatial;

namespace Gravitas;

/// <summary>A planar nomination in the source and target order of its owning scan cell.</summary>
internal readonly struct PartitionCandidate2D
{
    internal readonly WorldVoxelIndex Address;
    internal readonly int Source;
    internal readonly int Target;

    internal PartitionCandidate2D(WorldVoxelIndex address, int source, int target) =>
        (Address, Source, Target) = (address, source, target);

    /// <summary>Orders planar runs by physical address and original position.</summary>
    internal readonly struct RunOrder : IComparer<int>
    {
        private readonly PartitionCandidate2D[] _pairs;
        internal RunOrder(PartitionCandidate2D[] pairs) => _pairs = pairs;

        public int Compare(int left, int right)
        {
            int order = WorldVoxelIndexOrdering.ComparePlanar(_pairs[left].Address, _pairs[right].Address);
            return order != 0 ? order : left.CompareTo(right);
        }
    }
}
