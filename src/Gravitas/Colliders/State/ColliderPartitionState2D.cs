//=======================================================================
// ColliderPartitionState2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>
/// Tracks planar partition memberships, previous grid bounds, and broad-phase changes.
/// </summary>
internal struct ColliderPartitionState2D
{
    public bool IsPartitioned { get; private set; }

    public uint BroadPhaseVersion { get; private set; }

    public Vector2d LastGridBoundsMin { get; private set; }

    public Vector2d LastGridBoundsMax { get; private set; }

    public int LastPartitionKind { get; private set; }

    public SwiftList<WorldScanCellIndex>? Coordinates;
    public PartitionCoverage? Coverage;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkBroadPhaseChanged() => BroadPhaseVersion++;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkPartitioned()
    {
        IsPartitioned = true;
        MarkBroadPhaseChanged();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkUnpartitioned() => IsPartitioned = false;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool MatchesGridBounds(Vector2d min, Vector2d max, int partitionKind) =>
        IsPartitioned
        && LastGridBoundsMin == min
        && LastGridBoundsMax == max
        && LastPartitionKind == partitionKind;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetPreviousGridBounds(Vector2d min, Vector2d max, int partitionKind = 0)
    {
        LastGridBoundsMin = min;
        LastGridBoundsMax = max;
        LastPartitionKind = partitionKind;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void ClearCoordinates()
    {
        Coordinates?.Clear();
        Coverage?.Clear();
    }
}
