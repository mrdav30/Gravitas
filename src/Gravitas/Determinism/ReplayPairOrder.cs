//=======================================================================
// ReplayPairOrder.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Buffers;

namespace Gravitas;

/// <summary>
/// Reconstructs the registration order of retained pairs for one replay section.
/// Only ordinals enter the buffer, so it cannot retain a collider or a pooled pair.
/// </summary>
internal ref struct ReplayPairOrder
{
    private readonly ulong[] _keys;
    private int _count;

    public ReplayPairOrder(int capacity)
    {
        // A changing contact count needs size classes rather than an exact-length
        // pool per count. The same rental can serve every dimension in turn.
        _keys = ArrayPool<ulong>.Shared.Rent(capacity);
        _count = 0;
    }

    // Native sections visit the earlier registration first, regardless of ownership.
    public void AddNative(int a, int b) => Add(Math.Min(a, b), Math.Max(a, b));

    // The spatial ordinal is always the outer index in the Mixed section.
    public void AddMixed(int spatial, int planar) => Add(spatial, planar);

    private void Add(int first, int second) =>
        _keys[_count++] = ((ulong)(uint)first << 32) | (uint)second;

    public ReadOnlySpan<ulong> Sort()
    {
#if NET10_0_OR_GREATER
        // The comparer overloads allocate per sort on .NET 10 NativeAOT.
        // Pass a cached comparison directly to the span overload.
        _keys.AsSpan(0, _count).Sort(static (a, b) => a.CompareTo(b));
#else
        Array.Sort(_keys, 0, _count);
#endif
        return _keys.AsSpan(0, _count);
    }

    public static (int First, int Second) Decode(ulong key) =>
        ((int)(key >> 32), (int)(uint)key);

    public void Dispose() => ArrayPool<ulong>.Shared.Return(_keys);
}
