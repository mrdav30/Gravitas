//=======================================================================
// DynamicCcdPlanarBounds.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using SwiftCollections.Query;

namespace Gravitas.CollisionHandling;

/// <summary>Stores the X/Z bounds of a planar CCD candidate or query.</summary>
internal readonly struct DynamicCcdPlanarBounds
{
    public DynamicCcdPlanarBounds(Fixed64 minX, Fixed64 minZ, Fixed64 maxX, Fixed64 maxZ)
    {
        MinX = minX;
        MinZ = minZ;
        MaxX = maxX;
        MaxZ = maxZ;
    }

    public Fixed64 MinX { get; }
    public Fixed64 MinZ { get; }
    public Fixed64 MaxX { get; }
    public Fixed64 MaxZ { get; }

    internal FixedBoundVolume2D ToVolume() =>
        new(new Vector2d(MinX, MinZ), new Vector2d(MaxX, MaxZ));

    internal static int CompareCandidates(int first, in FixedBoundVolume2D a, int second, in FixedBoundVolume2D b)
    {
        int result = a.Min.X.CompareTo(b.Min.X);
        if (result != 0) return result;
        result = a.Min.Y.CompareTo(b.Min.Y);
        if (result != 0) return result;
        result = a.Max.X.CompareTo(b.Max.X);
        if (result != 0) return result;
        result = a.Max.Y.CompareTo(b.Max.Y);
        return result != 0 ? result : first.CompareTo(second);
    }
}
