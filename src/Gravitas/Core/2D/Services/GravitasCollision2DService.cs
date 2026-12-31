//=======================================================================
// GravitasCollision2DService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Spatial;
using GridForge.Utility;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Owns GridForge-backed pure 2D collision partitioning state for one context.
/// </summary>
public sealed class GravitasCollision2DService
{
    private const int DefaultPartitionPoolCapacity = 1024;
    private static readonly Collider2DIdComparer ColliderIdComparer = new();

    private readonly GravitasWorldContext _context;
    private readonly SwiftSlotMap<PhysicsPartition2D> _activePartitions = new(DefaultPartitionPoolCapacity);
    private readonly SwiftStack<PhysicsPartition2D> _inactivePartitionPool = new(DefaultPartitionPoolCapacity);
    private readonly SwiftList<ScanCell> _coveredCells = new();
    private readonly SwiftList<Voxel> _coveredVoxels = new();
    private readonly GridTraceScratch _traceScratch = new();
    private readonly SwiftList<PhysicsPartition2D> _retainedPartitions = new();
    private readonly SwiftList<PhysicsPartition2D> _emptyRetainedPartitions = new();
    private SwiftList<PartitionCandidate2D>? _candidates;
    private readonly SwiftList<LSCollider2D> _distributionMembers = new();
    private readonly SwiftList<int> _distributionIndices = new();
    private readonly PartitionCoverage _queryCoverage = new();
    private readonly SwiftList<PhysicsPartition2D> _queryPartitions = new();
    private readonly Action<PhysicsPartition2D> _releaseRetainedPartition;
    private readonly SwiftSparseSet _deferredPartitionRefreshIds = new();

    private int _retainedPartitionRetirementCursor;
    private bool _isDistributing;
    private bool _coveragePublished;

    /// <summary>Creates the pure 2D collision partition service for a world context.</summary>
    /// <param name="context">World context that owns the runtime state used by this instance.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasCollision2DService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
        _releaseRetainedPartition = ReleasePartition;
    }

    /// <summary>Gets the world context that owns this service.</summary>
    public GravitasWorldContext Context => _context;

    /// <summary>Gets the current partition-distribution pass version.</summary>
    /// <value>Initially 1.</value>
    public uint Version { get; private set; } = 1;

    /// <summary>Gets the number of partitions participating in collision work.</summary>
    public int ActivePartitionCount => _activePartitions.Count;

    /// <summary>Gets the number of partitions available for reuse.</summary>
    public int InactivePartitionCount => _inactivePartitionPool.Count;

    internal int RetainedPartitionCount => _retainedPartitions.Count;

    // Count scan-cell memberships, not unique colliders. Only zero proves that
    // no static or kinematic bucket can contribute to a static-only query.
    internal long StaticStyleMembershipCount { get; private set; }

    internal void AdjustStaticStyleMemberships(long delta) => StaticStyleMembershipCount += delta;

    /// <summary>Clears all context-local 2D partitioning state.</summary>
    public void Reset()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        DetachRetainedPartitions();
        _activePartitions.Clear();
        _coveredCells.Clear(clearRetainedReferences: true);
        _coveredVoxels.Clear(clearRetainedReferences: true);
        _traceScratch.Clear();
        _candidates?.FastClear();
        _distributionIndices.FastClear();
        _queryPartitions.Clear(clearRetainedReferences: true);
        _queryCoverage.Clear();
        _deferredPartitionRefreshIds.Clear();
        _inactivePartitionPool.Clear();
        Version = 1;
        _retainedPartitionRetirementCursor = 0;
        _isDistributing = false;
    }

    internal bool RefreshColliderPartition(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this collision service context.");

        if (!collider.IsActive)
        {
            ClearPartitionedCollider(collider, force: true);
            collider.MarkUnpartitioned();
            collider.ClearPartitionCoordinates();

            return false;
        }

        GetPlanarCoverageBounds(collider, out Vector2d coverageMin, out Vector2d coverageMax);
        PhysicsMobilityType kind = GetMobilityKind(collider);
        if (collider.MatchesPartitionGridBounds(coverageMin, coverageMax, (int)kind))
            return false;

        return PartitionCollider(collider, coverageMin, coverageMax, kind);
    }

    internal bool RefreshColliderPartitionAfterShapeChange(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!_isDistributing)
        {
            _deferredPartitionRefreshIds.Remove(collider.Id);

            return RefreshColliderPartition(collider);
        }

        _deferredPartitionRefreshIds.Add(collider.Id);

        return false;
    }

    internal bool PartitionCollider(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this collision service context.");

        if (collider.IsPartitioned)
            return false;

        GetPlanarCoverageBounds(collider, out Vector2d coverageMin, out Vector2d coverageMax);
        return PartitionCollider(collider, coverageMin, coverageMax);
    }

    private bool PartitionCollider(LSCollider2D collider, Vector2d coverageMin, Vector2d coverageMax)
    {
        return PartitionCollider(collider, coverageMin, coverageMax, GetMobilityKind(collider));
    }

    private bool PartitionCollider(
        LSCollider2D collider,
        Vector2d coverageMin,
        Vector2d coverageMax,
        PhysicsMobilityType kind)
    {
        if (!collider.IsActive)
            return false;

        SwiftList<WorldScanCellIndex> partitionedCoordinates = collider.GetOrCreatePartitionCoordinates();
        ScanCoveredColliderVoxels(collider, coverageMin, coverageMax, partitionedCoordinates, kind);
        if (partitionedCoordinates.Count == 0)
        {
            collider.MarkUnpartitioned();
            return false;
        }

        collider.MarkPartitioned(coverageMin, coverageMax, (int)kind);
        return true;
    }

    internal bool ClearPartitionedCollider(LSCollider2D collider, bool force = false)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this collision service context.");

        if (!collider.IsPartitioned)
            return false;

        GetPlanarCoverageBounds(collider, out Vector2d coverageMin, out Vector2d coverageMax);
        PhysicsMobilityType currentKind = GetMobilityKind(collider);
        if (!force && collider.MatchesPartitionGridBounds(coverageMin, coverageMax, (int)currentKind))
            return false;

        SwiftList<WorldScanCellIndex> coordinates = collider.PartitionCoordinates!;
        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.PartitionKind);
        RemovePartitionMemberships(collider, coordinates, partitionKind, preserveCovered: false);

        collider.MarkUnpartitioned();
        collider.ClearPartitionCoordinates();
        return true;
    }

    private void RemovePartitionMemberships(
        LSCollider2D collider,
        SwiftList<WorldScanCellIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        GridWorld world = _context.World;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldScanCellIndex coordinate = coordinates[i];
            if (preserveCovered && collider.Coverage.ContainsCell(coordinate))
                continue;

            if (!RetainedPartitionLifecycle.TryGetCell(world, coordinate, out ScanCell? cell)
                || !cell!.TryGetPartition(coordinate, out PhysicsPartition2D? partition))
            {
                continue;
            }

            RemoveObject(partition!, collider.Id, partitionKind);
        }
    }

    internal void RefreshPartitionAwakeState(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this collision service context.");

        if (!collider.IsPartitioned)
            return;

        SwiftList<WorldScanCellIndex> coordinates = collider.PartitionCoordinates!;
        SolidBody2D? body = collider.Body;
        if (collider.IsStatic || body!.IsKinematic)
            return;

        bool awake = body.IsAwakeForCollision;
        GridWorld world = _context.World;

        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldScanCellIndex coordinate = coordinates[i];
            if (!RetainedPartitionLifecycle.TryGetCell(world, coordinate, out ScanCell? cell)
                || !cell!.TryGetPartition(coordinate, out PhysicsPartition2D? partition))
            {
                continue;
            }

            partition!.SetDynamicObjectAwake(collider.Id, awake);
        }
    }

    /// <summary>Distributes planar candidates before the response solve.</summary>
    /// <returns>True if a callback could have changed a queued pair during distribution.</returns>
    internal bool CheckAndDistributeCollisions()
    {
        _context.Physics2D.PublishCollisionPositionStates();
        RefreshDeferredColliderPartitions();
        Version++;

        bool hasAwake = false;
        foreach (var partition in _activePartitions)
            if (partition.AwakeDynamicObjectCount > 0)
            {
                hasAwake = true;
                break;
            }
        if (!hasAwake)
            return false;

        bool callbacksPossible = HasPlanarCallbacks();
        _isDistributing = true;
        try
        {
            var candidates = _candidates ??= new SwiftList<PartitionCandidate2D>();
            WorldVoxelIndex previous = default;
            do
            {
                // Contact callbacks can introduce a partner into a later cell.
                // Finish the current address snapshot before gathering again.
                _coveragePublished = false;
                candidates.FastClear();
                foreach (var partition in _activePartitions)
                    partition.CollectCandidates(candidates, _distributionIndices, _distributionMembers,
                        checkBounds: !callbacksPossible);
                OrderCandidateRuns(candidates);
                DispatchCandidates(candidates.AsReadOnlySpan(), ref previous);
            }
            while (_coveragePublished);
            return callbacksPossible;
        }
        finally
        {
            _distributionMembers.Clear();
            _isDistributing = false;
        }
    }

    // Response is deferred, but a callback anywhere in the pass can move
    // a later partner, even within the same voxel. Check only active cells
    // before dispatch. Keep the live path through any recollection.
    private bool HasPlanarCallbacks()
    {
        foreach (var partition in _activePartitions)
            if (partition.HasPlanarCallbacks())
                return true;
        return false;
    }

    // Each address has one owning cell. Its members already nominate pairs
    // in source, dynamic-before-static, target order. Sort just the starts
    // of consecutive runs and keep the original order on ties.
    private void OrderCandidateRuns(SwiftList<PartitionCandidate2D> candidates)
    {
        // Static targets have all been nominated. Reuse that scratch and
        // reserve for the worst case at this peak, one run per nomination.
        _distributionIndices.FastClear();
        var pairs = candidates.AsReadOnlySpan();
        if (pairs.IsEmpty)
            return;
        _distributionIndices.EnsureCapacity(pairs.Length);
        _distributionIndices.Add(0);
        for (int i = 1; i < pairs.Length; i++)
            if (pairs[i].Address != pairs[i - 1].Address)
                _distributionIndices.Add(i);
        _distributionIndices.SortInPlace(new PartitionCandidate2D.RunOrder(candidates.InnerArray));
    }

    private void DispatchCandidates(ReadOnlySpan<PartitionCandidate2D> pairs, ref WorldVoxelIndex previous)
    {
        bool awake = false;
        var completed = previous;
        foreach (int start in _distributionIndices.AsReadOnlySpan())
        {
            WorldVoxelIndex address = pairs[start].Address;
            if (completed.WorldSpawnToken != 0 && WorldVoxelIndexOrdering.ComparePlanar(address, completed) <= 0)
                continue;
            if (previous != address)
            {
                if (_coveragePublished)
                    return;
                previous = address;
                awake = PartitionCandidate.IsPlanarAwake(_context.World, address);
            }
            if (!awake)
                continue;
            int i = start;
            do
            {
                _context.Physics2D.ProcessPartitionCandidate(pairs[i].Source, pairs[i].Target, address);
                i++;
            } while (i < pairs.Length && pairs[i].Address == address);
        }
    }

    internal void CollectBoundsCandidates(
        Vector2d min,
        Vector2d max,
        PhysicsLayerMask layerMask,
        uint queryVersion,
        bool raycastQuery,
        SwiftList<LSCollider2D> candidates,
        bool staticStyleOnly = false)
    {
        _context.RefreshQueryPartitions();
        _context.Physics2D.PublishCollisionPositionStates();
        RefreshDeferredColliderPartitions();
        candidates.FastClear();

        if (staticStyleOnly && StaticStyleMembershipCount == 0)
            return;

        CollectCoveredPartitions(min, max, _queryPartitions);

        // Gathering has no callbacks or geometry reduction. Canonicalize once
        // after deduplication, before query workers observe any candidate order.
        for (int i = 0; i < _queryPartitions.Count; i++)
        {
            PhysicsPartition2D partition = _queryPartitions[i];
            if (!staticStyleOnly)
                CollectMembershipCandidates(partition.WorldIndex, partition.ContainedDynamicObjects,
                    min, max, layerMask, queryVersion, raycastQuery, candidates);
            CollectMembershipCandidates(partition.WorldIndex, partition.ContainedKinematicObjects,
                min, max, layerMask, queryVersion, raycastQuery, candidates);
            CollectMembershipCandidates(partition.WorldIndex, partition.ContainedStaticObjects,
                min, max, layerMask, queryVersion, raycastQuery, candidates);
        }

        candidates.SortInPlace(ColliderIdComparer);
    }

    private void CollectMembershipCandidates(
        WorldScanCellIndex cell,
        SwiftSortedList<int>? membership,
        Vector2d min,
        Vector2d max,
        PhysicsLayerMask layerMask,
        uint queryVersion,
        bool raycastQuery,
        SwiftList<LSCollider2D> candidates)
    {
        if (membership == null)
            return;

        foreach (int colliderId in membership)
        {
            if (!_context.Physics2D.TryGetColliderById(colliderId, out LSCollider2D? collider)
                || !collider!.IsActive
                || !layerMask.Includes(collider.Layer)
                || collider.MaxX < min.X
                || collider.MinX > max.X
                || collider.MaxY < min.Y
                || collider.MinY > max.Y
                || (raycastQuery ? collider.RaycastVersion : collider.CircleQueryVersion) == queryVersion
                || !collider.Coverage.IntersectsInCell(_queryCoverage, _context.World, cell))
            {
                continue;
            }

            if (raycastQuery)
                collider.RaycastVersion = queryVersion;
            else
                collider.CircleQueryVersion = queryVersion;
            candidates.Add(collider);
        }
    }

    internal void RefreshDeferredColliderPartitions()
    {
        if (_deferredPartitionRefreshIds.Count == 0)
            return;

        for (int i = 0; i < _deferredPartitionRefreshIds.Count; i++)
        {
            int colliderId = _deferredPartitionRefreshIds.DenseKeys[i];
            if (_context.Physics2D.TryGetColliderById(colliderId, out LSCollider2D? collider) && collider!.IsActive)
                RefreshColliderPartition(collider);
        }

        _deferredPartitionRefreshIds.Clear();
    }

    internal bool HasDeferredQueryPartitionUpdates => _deferredPartitionRefreshIds.Count != 0;

    internal void RebuildPartitionsAfterWorldChange()
    {
        DetachRetainedPartitions();
        for (int i = 0; i < _context.Physics2D.ColliderCount; i++)
        {
            LSCollider2D collider = _context.Physics2D.GetColliderByServiceIndex(i);
            collider.MarkUnpartitioned();
            collider.ClearPartitionCoordinates();
            RefreshColliderPartition(collider);
        }
    }

    private void CollectCoveredPartitions(
        Vector2d min,
        Vector2d max,
        SwiftList<PhysicsPartition2D> partitions)
    {
        partitions.FastClear();
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(
            world,
            min,
            max,
            _coveredVoxels,
            _traceScratch,
            layerY: Fixed64.Zero);

        VisitPlanarVoxelsForQuery(world, min, max, partitions);
    }

    private void ScanCoveredColliderVoxels(
        LSCollider2D collider,
        Vector2d coverageMin,
        Vector2d coverageMax,
        SwiftList<WorldScanCellIndex> partitionedCoordinates,
        PhysicsMobilityType kind)
    {
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(
            world,
            coverageMin,
            coverageMax,
            _coveredVoxels,
            _traceScratch,
            layerY: Fixed64.Zero);

        VisitPlanarVoxelsForCollider(world, collider, partitionedCoordinates, kind);
    }

    private void VisitPlanarVoxelsForQuery(
        GridWorld world,
        Vector2d queryMin,
        Vector2d queryMax,
        SwiftList<PhysicsPartition2D> partitions)
    {
        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.PlanarMaxCellEdge);
        int count = 0;
        foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
        {
            if (GridTraversal.IsPlanarPositionInPaddedBounds(queryMin, queryMax, traversal.GetCellEdge(voxel), voxel.WorldPosition))
                _coveredVoxels[count++] = voxel;
        }

        _queryCoverage.Update(world, _coveredVoxels.AsReadOnlySpan().Slice(0, count), _coveredCells);
        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
            if (cell.TryGetPartition(cell.WorldIndex, out PhysicsPartition2D? partition) && !partition!.IsEmpty)
                partitions.Add(partition);
    }

    private void VisitPlanarVoxelsForCollider(
        GridWorld world,
        LSCollider2D collider,
        SwiftList<WorldScanCellIndex> partitionedCoordinates,
        PhysicsMobilityType kind)
    {
        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.PlanarMaxCellEdge);
        int count = 0;
        foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
        {
            if (collider.IsPositionInPlanarBounds(traversal.GetCellEdge(voxel), voxel.WorldPosition))
                _coveredVoxels[count++] = voxel;
        }

        // A callback can publish a new physical overlap without adding
        // any regional role. Revisit the remaining addresses in either case.
        _coveragePublished = _isDistributing;
        collider.Coverage.Update(world, _coveredVoxels.AsReadOnlySpan().Slice(0, count), _coveredCells, _context.SpareEditGuards);
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.PartitionKind);
        RemovePartitionMemberships(collider, partitionedCoordinates, previousKind, previousKind == kind);
        partitionedCoordinates.FastClear();
        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
            PartitionCell(collider, partitionedCoordinates, cell, kind);
    }

    private void PartitionCell(
        LSCollider2D collider,
        SwiftList<WorldScanCellIndex> partitionedCoordinates,
        ScanCell cell,
        PhysicsMobilityType kind)
    {
        if (!cell.TryGetPartition(cell.WorldIndex, out PhysicsPartition2D? partition))
        {
            partition = RentPartition();
            ChronicleGuard.ThrowIfTrue(
                !cell.TryAddPartition(cell.WorldIndex, partition),
                nameof(GravitasCollision2DService),
                "Unable to attach 2D physics partition to scan cell.");

            TrackRetainedPartition(partition);
        }

        partitionedCoordinates.Add(cell.WorldIndex);
        if (kind == PhysicsMobilityType.Dynamic)
            partition!.AddDynamicObject(collider.Id, collider.Body!.IsAwakeForCollision);
        else if (kind == PhysicsMobilityType.Kinematic)
            partition!.AddKinematicObject(collider.Id);
        else
            partition!.AddStaticObject(collider.Id);
    }

    private void GetPlanarCoverageBounds(LSCollider2D collider, out Vector2d coverageMin, out Vector2d coverageMax)
    {
        coverageMin = new Vector2d(collider.MinX, collider.MinY);
        coverageMax = new Vector2d(collider.MaxX, collider.MaxY);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType GetMobilityKind(LSCollider2D collider)
    {
        if (collider.IsStatic)
            return PhysicsMobilityType.Static;

        SolidBody2D? body = collider.Body;
        return body!.IsKinematic ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Dynamic;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType GetStoredMobilityKind(int partitionKind)
    {
        return partitionKind == (int)PhysicsMobilityType.Kinematic
            ? PhysicsMobilityType.Kinematic
            : partitionKind == (int)PhysicsMobilityType.Static
                ? PhysicsMobilityType.Static
                : PhysicsMobilityType.Dynamic;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RemoveObject(PhysicsPartition2D partition, int id, PhysicsMobilityType kind)
    {
        if (kind == PhysicsMobilityType.Static)
        {
            partition.RemoveStaticObject(id);
            return;
        }

        if (kind == PhysicsMobilityType.Kinematic)
        {
            partition.RemoveKinematicObject(id);
            return;
        }

        partition.RemoveDynamicObject(id);
    }

    private void DetachRetainedPartitions() => RetainedPartitionLifecycle.DetachAll(
        _retainedPartitions,
        _emptyRetainedPartitions,
        _context.World,
        this,
        _releaseRetainedPartition,
        nameof(PhysicsPartition2D),
        "Unable to detach retained 2D physics partition from its scan cell during reset.");

    private void TrackRetainedPartition(PhysicsPartition2D partition) => RetainedPartitionLifecycle.Track(
        _retainedPartitions,
        _emptyRetainedPartitions,
        this,
        partition,
        nameof(PhysicsPartition2D));

    private void UntrackRetainedPartition(PhysicsPartition2D partition) => RetainedPartitionLifecycle.Untrack(
        _retainedPartitions,
        _emptyRetainedPartitions,
        this,
        partition,
        ref _retainedPartitionRetirementCursor);

    internal void RefreshRetainedPartitionEligibility(PhysicsPartition2D partition) => RetainedPartitionLifecycle.RefreshEmptyEligibility(
        _emptyRetainedPartitions, this, partition);

    internal void RetireExpiredRetainedPartitions() => RetainedPartitionLifecycle.RetireExpired(
            _retainedPartitions,
            _context.World,
            this,
            _context.Settings.RetainedPartitionRetirementSweepBudget,
            _context.FrameCount,
            _context.Settings.RetainedPartitionTimeToKillFrames,
            _releaseRetainedPartition,
            ref _retainedPartitionRetirementCursor);

    internal int ActivatePartition(PhysicsPartition2D partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "2D partition must belong to this collision service.");

        return _activePartitions.Add(partition);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void DeactivatePartition(int activationId) => _activePartitions.TryRemoveAt(activationId);

    internal PhysicsPartition2D RentPartition()
    {
        if (_inactivePartitionPool.Count == 0)
            TryRetireEmptyRetainedPartitionForReuse();

        PhysicsPartition2D partition = _inactivePartitionPool.Count > 0
            ? _inactivePartitionPool.Pop()
            : new PhysicsPartition2D();
        partition.SetOwner(this);
        return partition;
    }

    private bool TryRetireEmptyRetainedPartitionForReuse()
    {
        return RetainedPartitionLifecycle.TryRetireEmptyForReuse(
            _emptyRetainedPartitions,
            _inactivePartitionPool,
            _context.World,
            this,
            _releaseRetainedPartition);
    }

    internal void ReleasePartition(PhysicsPartition2D partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "2D partition must be released through its owning collision service.");

        UntrackRetainedPartition(partition);
        partition.ResetForPool();
        if (!_context.IsClearingSession)
            _inactivePartitionPool.Push(partition);
    }

    private sealed class Collider2DIdComparer : IComparer<LSCollider2D>
    {
        public int Compare(LSCollider2D? left, LSCollider2D? right) =>
            left!.Id.CompareTo(right!.Id);
    }
}
