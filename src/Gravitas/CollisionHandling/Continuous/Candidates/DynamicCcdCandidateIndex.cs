//=======================================================================
// DynamicCcdCandidateIndex.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.CollisionHandling;

/// <summary>Indexes swept 3D bounds by minimum X for broad-phase CCD candidate queries.</summary>
internal sealed class DynamicCcdCandidateIndex
{
    private readonly SwiftList<Entry> _entries;
    private readonly SwiftDictionary<int, int>? _entryIndices;
    private Fixed64 _maxExtentX;
    private int _maxExtentXCount;
    private int _unrepresentableExtentXCount;
    private int _sortedCount;
    private int _firstMoved = int.MaxValue;

    public DynamicCcdCandidateIndex(int capacity = 0, bool supportsUpdates = false)
    {
        _entries = capacity > 0 ? new SwiftList<Entry>(capacity) : new SwiftList<Entry>();
        _entryIndices = !supportsUpdates
            ? null
            : capacity > 0
                ? new SwiftDictionary<int, int>(capacity)
                : new SwiftDictionary<int, int>();
    }

    public int Count => _entries.Count;

    public void Clear()
    {
        _entries.FastClear();
        _firstMoved = int.MaxValue;
        _entryIndices?.Clear();
        _maxExtentX = Fixed64.Zero;
        _maxExtentXCount = 0;
        _unrepresentableExtentXCount = 0;
        _sortedCount = 0;
    }

    public void Add(int dynamicId, FixedBoundVolume bounds)
    {
        _entryIndices?.Add(dynamicId, _entries.Count);
        _entries.Add(new Entry(dynamicId, bounds));
        IncludeExtent(bounds.Min.X, bounds.Max.X);
    }

    public void AddOrUpdate(int dynamicId, FixedBoundVolume bounds)
    {
        SwiftDictionary<int, int>? entryIndices = _entryIndices;
        ChronicleGuard.ThrowIfTrue(
            entryIndices == null,
            nameof(DynamicCcdCandidateIndex),
            "Candidate index was not configured for updates.");
        if (TryGetIndex(entryIndices, dynamicId, out int index))
        {
            Entry previous = _entries[index];
            _entries[index] = new Entry(dynamicId, bounds);
            if (index < _sortedCount && !IsOrderedAt(index))
                _sortedCount = 0;

            if (!DynamicCcdExtentMetadata.IsEquivalent(
                    previous.MinX,
                    previous.MaxX,
                    bounds.Min.X,
                    bounds.Max.X))
            {
                if (RemoveExtent(previous.MinX, previous.MaxX))
                    RebuildExtents();
                else
                    IncludeExtent(bounds.Min.X, bounds.Max.X);
            }

            return;
        }

        Add(dynamicId, bounds);
    }

    public bool Remove(int dynamicId)
    {
        SwiftDictionary<int, int>? entryIndices = _entryIndices;
        if (entryIndices == null || !TryGetIndex(entryIndices, dynamicId, out int index))
            return false;

        Entry removed = _entries[index];
        int lastIndex = _entries.Count - 1;
        if (index != lastIndex)
        {
            Entry moved = _entries[lastIndex];
            _entries[index] = moved;
            entryIndices[moved.DynamicId] = index;
        }

        _entries.RemoveAt(lastIndex);
        entryIndices.Remove(dynamicId);
        if (RemoveExtent(removed.MinX, removed.MaxX))
            RebuildExtents();
        _sortedCount = 0;
        return true;
    }

    public void Sort()
    {
        if (_sortedCount == _entries.Count)
            return;

        // One impact can append the source and receiver before the next search.
        // Limit insertion to that pair so bulk changes retain O(n log n) sorting.
        int firstChanged = 0;
        if (_sortedCount > 0 && _entries.Count - _sortedCount <= 2)
            firstChanged = InsertAppendedEntries();
        else
            _entries.SortInPlace(default(EntryComparer));

        _firstMoved = Math.Min(_firstMoved, firstChanged);
        _sortedCount = _entries.Count;
    }

    // Sorting preserves the keys. Coalesce overlapping shifts across searches
    // until a mutation needs an existing slot. Later appends are still in place.
    private bool TryGetIndex(SwiftDictionary<int, int> indices, int dynamicId, out int index)
    {
        if (!indices.TryGetValue(dynamicId, out index))
            return false;

        if (_firstMoved != int.MaxValue)
        {
            for (int i = _firstMoved; i < _sortedCount; i++)
                indices[_entries[i].DynamicId] = i;
            _firstMoved = int.MaxValue;
            index = indices[dynamicId];
        }

        return true;
    }

    private int InsertAppendedEntries()
    {
        Span<Entry> entries = _entries.AsSpan();
        int firstChanged = _sortedCount;
        for (int i = _sortedCount; i < entries.Length; i++)
        {
            Entry entry = entries[i];
            int slot = entries.Slice(0, i).BinarySearch(entry, default(EntryComparer));
            if (slot < 0)
                slot = ~slot;

            entries.Slice(slot, i - slot).CopyTo(entries.Slice(slot + 1));
            entries[slot] = entry;
            firstChanged = Math.Min(firstChanged, slot);
        }

        return firstChanged;
    }

    public void Query(FixedBoundVolume queryBounds, SwiftList<int> results)
    {
        results.FastClear();
        if (_entries.Count == 0)
            return;

        // Discrete-only steps prepare possible targets but never search this index.
        Sort();
        Fixed64 scanMinX = _unrepresentableExtentXCount > 0
            || !Fixed64.TrySubtract(queryBounds.Min.X, _maxExtentX, out Fixed64 representableScanMinX)
                ? Fixed64.MinValue
                : representableScanMinX;
        int index = FindFirstCandidateIndex(scanMinX);
        for (; index < _entries.Count; index++)
        {
            Entry entry = _entries[index];
            if (entry.MinX > queryBounds.Max.X)
                break;

            if (entry.Intersects(queryBounds))
                results.Add(entry.DynamicId);
        }
    }

    public static FixedBoundVolume CreateSweptSphereBounds(Vector3d start, Vector3d displacement, Fixed64 radius)
        => CreateBoundsBetween(start, start + displacement, Vector3d.One * radius);

    public static FixedBoundVolume CreateSweptBounds(
        Vector3d start,
        Vector3d displacement,
        Vector3d extents) =>
        CreateBoundsBetween(start, start + displacement, extents);

    public static FixedBoundVolume CreateBoundsBetween(
        Vector3d start,
        Vector3d end,
        Vector3d extents)
    {
        return new FixedBoundVolume(Vector3d.Min(start, end) - extents, Vector3d.Max(start, end) + extents);
    }

    private void IncludeExtent(Fixed64 minX, Fixed64 maxX)
    {
        if (!Fixed64.TrySubtract(maxX, minX, out Fixed64 extentX))
        {
            _unrepresentableExtentXCount++;
            return;
        }

        if (extentX > _maxExtentX)
        {
            _maxExtentX = extentX;
            _maxExtentXCount = 1;
        }
        else if (extentX == _maxExtentX)
        {
            _maxExtentXCount++;
        }
    }

    private bool RemoveExtent(Fixed64 minX, Fixed64 maxX)
    {
        if (!Fixed64.TrySubtract(maxX, minX, out Fixed64 extentX))
        {
            _unrepresentableExtentXCount--;
            return false;
        }

        return extentX == _maxExtentX && --_maxExtentXCount == 0;
    }

    private void RebuildExtents()
    {
        _maxExtentX = Fixed64.Zero;
        _maxExtentXCount = 0;
        _unrepresentableExtentXCount = 0;
        for (int i = 0; i < _entries.Count; i++)
            IncludeExtent(_entries[i].MinX, _entries[i].MaxX);
    }

    private int FindFirstCandidateIndex(Fixed64 minX)
    {
        int low = 0;
        int high = _entries.Count;
        while (low < high)
        {
            int middle = low + ((high - low) >> 1);
            if (_entries[middle].MinX < minX)
                low = middle + 1;
            else
                high = middle;
        }

        return low;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsOrderedAt(int index)
    {
        Entry entry = _entries[index];
        return (index == 0 || Compare(_entries[index - 1], entry) <= 0)
            && (index == _sortedCount - 1 || Compare(entry, _entries[index + 1]) <= 0);
    }

    private readonly struct EntryComparer : IComparer<Entry>
    {
        public int Compare(Entry x, Entry y) => DynamicCcdCandidateIndex.Compare(x, y);
    }

    private static int Compare(Entry x, Entry y)
    {
        int result = x.MinX.CompareTo(y.MinX);
        if (result != 0)
            return result;

        result = x.MinY.CompareTo(y.MinY);
        if (result != 0)
            return result;

        result = x.MinZ.CompareTo(y.MinZ);
        if (result != 0)
            return result;

        result = x.MaxX.CompareTo(y.MaxX);
        if (result != 0)
            return result;

        result = x.MaxY.CompareTo(y.MaxY);
        if (result != 0)
            return result;

        result = x.MaxZ.CompareTo(y.MaxZ);
        if (result != 0)
            return result;

        return x.DynamicId.CompareTo(y.DynamicId);
    }

    private readonly struct Entry
    {
        public Entry(int dynamicId, FixedBoundVolume bounds)
        {
            DynamicId = dynamicId;
            MinX = bounds.Min.X;
            MinY = bounds.Min.Y;
            MinZ = bounds.Min.Z;
            MaxX = bounds.Max.X;
            MaxY = bounds.Max.Y;
            MaxZ = bounds.Max.Z;
        }

        public int DynamicId { get; }
        public Fixed64 MinX { get; }
        public Fixed64 MinY { get; }
        public Fixed64 MinZ { get; }
        public Fixed64 MaxX { get; }
        public Fixed64 MaxY { get; }
        public Fixed64 MaxZ { get; }

        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        public bool Intersects(FixedBoundVolume queryBounds)
        {
            return !(MinX > queryBounds.Max.X || MaxX < queryBounds.Min.X ||
                     MinY > queryBounds.Max.Y || MaxY < queryBounds.Min.Y ||
                     MinZ > queryBounds.Max.Z || MaxZ < queryBounds.Min.Z);
        }
    }
}
