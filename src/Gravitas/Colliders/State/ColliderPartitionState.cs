//=======================================================================
// ColliderPartitionState.cs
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
/// Tracks 3D partition memberships, previous grid bounds, and broad-phase changes.
/// </summary>
internal struct ColliderPartitionState
{
    public bool IsPartitioned { get; private set; }

    public bool PartitionChanged { get; set; }

    // Null until the complete spatial membership and its awake state are known.
    public bool? PublishedAwake;

    public uint BroadPhaseVersion { get; private set; }

    public Vector3d LastGridBoundsMin { get; private set; }

    public Vector3d LastGridBoundsMax { get; private set; }

    public int LastPartitionKind { get; private set; }

    public SwiftList<WorldScanCellIndex>? Coordinates;
    public PartitionCoverage? Coverage;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkBroadPhaseChanged() => BroadPhaseVersion++;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkPartitioned()
    {
        IsPartitioned = true;
        PartitionChanged = true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void MarkUnpartitioned()
    {
        PublishedAwake = null;
        IsPartitioned = false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetPreviousGridBounds(Vector3d min, Vector3d max, int partitionKind = 0)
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
