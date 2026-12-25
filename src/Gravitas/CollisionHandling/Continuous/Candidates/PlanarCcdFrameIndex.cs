//=======================================================================
// PlanarCcdFrameIndex.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.CollisionHandling;

/// <summary>Indexes the frame-start planar sweeps in canonical CCD order.</summary>
internal sealed class PlanarCcdFrameIndex
{
    // Bound the exact checks per leaf while keeping neighboring paths together.
    private const int PathsPerLeaf = 16;

    private readonly SwiftSparseMap<FixedBoundVolume2D> _paths = new();
    private readonly SwiftList<int> _order = new();

    // Each range precedes its children. Next skips the entire range on a miss.
    private readonly SwiftList<(FixedBoundVolume2D Bounds, int First, int Next)> _ranges = new();
    private bool _built;

    public int Count => _paths.Count;

    public void Clear()
    {
        _paths.Clear();
        _built = false;
    }

    public void Add(int dynamicId, DynamicCcdPlanarBounds bounds)
    {
        // Nested grounding callbacks may prepare the same slot again.
        _paths[dynamicId] = bounds.ToVolume();
        _built = false;

        // Reserve for the whole leaf on admission. A query never grows scratch.
        if ((_paths.Count - 1) % PathsPerLeaf == 0)
        {
            int leaves = 1 + _paths.Count / PathsPerLeaf;
            _order.EnsureCapacity(leaves * PathsPerLeaf);

            // A binary split of N leaves needs N - 1 internal ranges.
            _ranges.EnsureCapacity(2 * leaves - 1);
        }
    }

    public void Query(DynamicCcdPlanarBounds bounds, SwiftList<int> results)
    {
        // Dense offsets are valid only until the next admission or clear.
        _paths.GetDense(out int[] ids, out FixedBoundVolume2D[] paths, out int count);
        if (!_built)
        {
            Build(ids, paths, count);
            _built = true;
        }

        results.FastClear();
        FixedBoundVolume2D query = bounds.ToVolume();
        if (count <= PathsPerLeaf)
        {
            CheckPaths(0, ids, paths, query, results);
            return;
        }

        // Visiting left before right preserves candidate order without sorting matches.
        // Only a leaf has no children between itself and Next.
        var ranges = _ranges.AsReadOnlySpan();
        for (int i = 0; i < ranges.Length;)
        {
            ref readonly var range = ref ranges[i++];
            if (!query.Intersects(range.Bounds))
                i = range.Next;
            else if (i == range.Next)
                CheckPaths(range.First, ids, paths, query, results);
        }
    }

    private void CheckPaths(
        int first,
        int[] ids,
        FixedBoundVolume2D[] paths,
        FixedBoundVolume2D query,
        SwiftList<int> results)
    {
        int end = LeafEnd(first);
        for (int i = first; i < end; i++)
        {
            int slot = _order[i];
            // Min X is the primary sort key. Touching edges still qualify.
            if (paths[slot].Min.X > query.Max.X)
                break;
            if (query.Intersects(paths[slot]))
                results.Add(ids[slot]);
        }
    }

    private int LeafEnd(int first) => first + Math.Min(PathsPerLeaf, _order.Count - first);

    private void Build(int[] ids, FixedBoundVolume2D[] paths, int count)
    {
        _order.FastClear();
        for (int i = 0; i < count; i++)
            _order.Add(i);
        _order.SortInPlace(new PathComparer(ids, paths));

        _ranges.FastClear();
        if (count > PathsPerLeaf)
            BuildRange(paths, 0, 1 + (count - 1) / PathsPerLeaf);
    }

    // Halving the leaf count bounds recursion to 28 levels even at int.MaxValue paths.
    private FixedBoundVolume2D BuildRange(FixedBoundVolume2D[] paths, int first, int leaves)
    {
        int index = _ranges.Count;
        _ranges.Add(default);
        FixedBoundVolume2D bounds;
        if (leaves == 1)
        {
            bounds = paths[_order[first]];
            int end = LeafEnd(first);
            for (int i = first + 1; i < end; i++)
                bounds = bounds.Union(paths[_order[i]]);
        }
        else
        {
            int leftLeaves = leaves / 2;
            int middle = first + leftLeaves * PathsPerLeaf;
            var left = BuildRange(paths, first, leftLeaves);
            var right = BuildRange(paths, middle, leaves - leftLeaves);
            bounds = left.Union(right);
        }

        _ranges[index] = (bounds, first, _ranges.Count);
        return bounds;
    }

    private readonly struct PathComparer : IComparer<int>
    {
        private readonly int[] _ids;
        private readonly FixedBoundVolume2D[] _paths;

        public PathComparer(int[] ids, FixedBoundVolume2D[] paths)
        {
            _ids = ids;
            _paths = paths;
        }

        public int Compare(int x, int y) =>
            DynamicCcdPlanarBounds.CompareCandidates(_ids[x], _paths[x], _ids[y], _paths[y]);
    }
}
