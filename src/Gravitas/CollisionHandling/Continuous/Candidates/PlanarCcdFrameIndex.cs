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
    private readonly SwiftFixedBVH2D<int> _leaves = new(1);
    private readonly SwiftList<int> _matches = new();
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
            _matches.EnsureCapacity(leaves);
            _leaves.EnsureCapacity(2 * leaves);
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
        if (count > PathsPerLeaf)
        {
            _matches.FastClear();
            _leaves.Query(query, _matches);
            _matches.SortInPlace();
        }

        // Leaf starts sort in the same order as their paths. A leaf overlap
        // alone never admits an individual path.
        for (int i = 0; i < _matches.Count; i++)
        {
            int first = _matches[i];
            int end = Math.Min(first + PathsPerLeaf, count);
            for (int j = first; j < end; j++)
            {
                int slot = _order[j];
                if (query.Intersects(paths[slot]))
                    results.Add(ids[slot]);
            }
        }
    }

    private void Build(int[] ids, FixedBoundVolume2D[] paths, int count)
    {
        _leaves.Clear();
        _order.FastClear();
        for (int i = 0; i < count; i++)
            _order.Add(i);
        _order.SortInPlace(new PathComparer(ids, paths));

        // A single group always goes straight to the exact path checks.
        if (count <= PathsPerLeaf)
        {
            _matches.FastClear();
            if (count > 0)
                _matches.Add(0);
            return;
        }

        for (int first = 0; first < count; first += PathsPerLeaf)
        {
            FixedBoundVolume2D bounds = paths[_order[first]];
            int end = Math.Min(first + PathsPerLeaf, count);
            for (int i = first + 1; i < end; i++)
                bounds = bounds.Union(paths[_order[i]]);
            _leaves.Insert(first, bounds);
        }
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
