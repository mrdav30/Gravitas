//=======================================================================
// GravitasCollisionService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using GridForge.Utility;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Owns collision partitioning state for one <see cref="GravitasWorldContext"/>.
/// </summary>
public sealed class GravitasCollisionService
{
    private const int DefaultPartitionPoolCapacity = 1024;

    private readonly GravitasWorldContext _context;
    private readonly SwiftSlotMap<PhysicsPartition> _activePartitions = new();
    private readonly SwiftStack<PhysicsPartition> _inactivePartitionPool = new(DefaultPartitionPoolCapacity);
    private readonly SwiftList<ScanCell> _coveredCells = new();
    private readonly SwiftList<Voxel> _coveredVoxels = new();
    private readonly GridTraceScratch _traceScratch = new();
    private readonly SwiftList<PhysicsPartition> _retainedPartitions = new();
    private readonly SwiftList<PhysicsPartition> _emptyRetainedPartitions = new();
    private readonly SwiftList<PhysicsPartition> _distributionPartitions = new();
    private bool _distributionOrderValid;
    private bool _expandDeferredSources;
    private readonly SwiftList<PartitionCandidate> _candidates = new();
    private readonly SwiftList<int> _distributionIndices = new();
    private readonly SwiftList<LSCollider> _distributionMembers = new();
    // An ID can occupy several regions and several roles within each region.
    private readonly PlanarMembershipCounts _planarMembershipCounts = new();
    private readonly SwiftSparseSet _pendingPlanarRemovals = new();
    private readonly DynamicCcdCandidateIndex2D _planarQueryCandidates = new();
    private readonly Action<PhysicsPartition> _releaseRetainedPartition;

    private int _cullDistributor;
    private int _retainedPartitionRetirementCursor;

    /// <summary>
    /// Initializes a new collision service for the supplied context.
    /// </summary>
    /// <param name="context">The owning world context.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasCollisionService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
        _releaseRetainedPartition = ReleasePartition;
    }

    /// <summary>
    /// Gets the owning world context.
    /// </summary>
    public GravitasWorldContext Context => _context;

    /// <summary>
    /// Gets the collision distribution version for this context.
    /// </summary>
    /// <value>Initially 1.</value>
    public uint Version { get; private set; } = 1;

    /// <summary>
    /// Gets the number of active partitions in this context.
    /// </summary>
    public int ActivePartitionCount => _activePartitions.Count;

    /// <summary>
    /// Gets the number of inactive partitions currently available for reuse.
    /// </summary>
    public int InactivePartitionCount => _inactivePartitionPool.Count;

    internal int RetainedPartitionCount => _retainedPartitions.Count;

    // Count scan-cell memberships, not unique colliders. Only zero proves that
    // no static or kinematic bucket can contribute to a static-only query.
    internal long StaticStyleMembershipCount { get; private set; }

    internal void AdjustStaticStyleMemberships(long delta) => StaticStyleMembershipCount += delta;

    // Pairs advance this context's 0, +1, -1 sequence in collision dispatch order.
    internal int NextCullBias()
    {
        if (_cullDistributor > 1)
            _cullDistributor = -1;

        return _cullDistributor++;
    }

    /// <summary>
    /// Resets transient collision state owned by this context.
    /// </summary>
    public void Reset()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        DetachRetainedPartitions();
        _activePartitions.Clear();
        _coveredCells.Clear(clearRetainedReferences: true);
        _coveredVoxels.Clear(clearRetainedReferences: true);
        _traceScratch.Clear();
        _distributionOrderValid = false;
        _distributionPartitions.FastClear();
        _candidates.FastClear();
        _distributionIndices.FastClear();
        _planarMembershipCounts.Clear();
        _pendingPlanarRemovals.Clear();
        _planarQueryCandidates.Clear();
        _inactivePartitionPool.Clear();
        Version = 1;
        _cullDistributor = 0;
        _retainedPartitionRetirementCursor = 0;
    }

    private void DetachRetainedPartitions() => RetainedPartitionLifecycle.DetachAll(
        _retainedPartitions,
        _emptyRetainedPartitions,
        _context.World,
        this,
        _releaseRetainedPartition,
        nameof(PhysicsPartition),
        "Unable to detach retained physics partition from its scan cell during reset.");

    private void TrackRetainedPartition(PhysicsPartition partition) => RetainedPartitionLifecycle.Track(
        _retainedPartitions,
        _emptyRetainedPartitions,
        this,
        partition,
        nameof(PhysicsPartition),
        inserting: true);

    private void UntrackRetainedPartition(PhysicsPartition partition) => RetainedPartitionLifecycle.Untrack(
            _retainedPartitions,
        _emptyRetainedPartitions,
            this,
            partition,
            ref _retainedPartitionRetirementCursor);

    internal bool IsPartitionRefreshRequired(LSCollider collider) =>
        !collider.MatchesPartitionGridBounds(collider.BoundsMin, collider.BoundsMax, ResolvePartitionKind(collider));

    internal void RebuildPartitionsAfterWorldChange()
    {
        DetachRetainedPartitions();
        _coveredVoxels.Clear(clearRetainedReferences: true);
        _pendingPlanarRemovals.Clear();
        _planarQueryCandidates.Clear();
        for (int i = 0; i < _context.Physics.ColliderCount; i++)
        {
            LSCollider collider = _context.Physics.GetColliderByServiceIndex(i);
            collider.MarkUnpartitioned();
            collider.ClearPartitionCoordinates();
            collider.RepartitionCommittedShape();
        }
    }

    internal int ResolvePartitionKind(LSCollider collider) => (int)GetMobilityKind(collider);

    internal bool PartitionObject(
        LSCollider collider,
        ref SwiftList<WorldScanCellIndex> partitionedCoordinates)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "Collider must belong to this collision service context.");

        // A new membership publishes its own bounds. Existing and pending leaves
        // must follow this pose even when the last geometric membership departs.
        bool refreshPlanar = _planarMembershipCounts.HasRoles(collider.Id)
            || _pendingPlanarRemovals.Contains(collider.Id);
        PartitionCoveredVoxels(collider, partitionedCoordinates, GetMobilityKind(collider));
        if (refreshPlanar)
            PublishPlanarQueryBounds(collider);
        if (partitionedCoordinates.Count == 0)
        {
            collider.MarkUnpartitioned();
            return false;
        }

        return true;
    }

    private void PartitionCoveredVoxels(
        LSCollider collider,
        SwiftList<WorldScanCellIndex> partitionedCoordinates,
        PhysicsMobilityType kind)
    {
        GridWorld world = _context.World;
        bool awake = kind == PhysicsMobilityType.Dynamic && collider.Body!.IsAwakeForCollision;
        // Our own departures invalidate the publication too. Capture its validity
        // before removing anything, so direct edits still force a full repair.
        bool published = collider.PublishedPartitionAwake == awake;
        UpdateCoverage(collider, world);
        var cells = _coveredCells.AsReadOnlySpan();
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.PartitionKind);
        if (published && previousKind == kind && SameCells(partitionedCoordinates.AsReadOnlySpan(), cells))
            return;

        collider.PublishedPartitionAwake = null;
        RemovePartitionMemberships(collider, partitionedCoordinates, previousKind, previousKind == kind);
        partitionedCoordinates.FastClear();
        foreach (ScanCell cell in cells)
            PartitionCell(collider, partitionedCoordinates, cell, kind, awake);
        collider.PublishedPartitionAwake = awake;
    }

    private void UpdateCoverage(LSCollider collider, GridWorld world)
    {
        // A single dense grid can publish directly from index intervals.
        // Avoid scanning vacant slots to find a lone grid after removals.
        Vector3d min = collider.BoundsMin, max = collider.BoundsMax;
        if (world.ActiveGrids.Count == 1 && world.ActiveGrids.TryGetValue(0, out var grid)
            && grid.StorageKind == GridStorageKind.Dense)
        {
            if (grid.Configuration.TopologyKind == GridTopologyKind.HexPrism)
            {
                // A miss returns an empty range and retires previous coverage.
                ResidentGridTracer.TryGetDenseHexCoverage(grid, min, max, out var range,
                    Fixed64.Half, PartitionCoverage.SpatialBounds(grid, min, max));
                collider.Coverage.UpdateDenseHex(grid, _coveredCells, range);
                return;
            }
            if (ResidentGridTracer.TryGetDenseVoxelRange(grid, min, max, out var low, out var high, Fixed64.Half))
            {
                grid.TryGetVoxel(low, out var first);
                grid.TryGetVoxel(high, out var last);
                collider.Coverage.UpdateDenseBox(grid, first!, last!, _coveredCells, min, max);
                return;
            }
        }

        ResidentGridTracer.GetCoveredVoxelsInto(world, min, max, _coveredVoxels, _traceScratch, Fixed64.Half);
        var coverage = _coveredVoxels.AsSpan();
        if (!coverage.IsEmpty && collider.Coverage.TryUpdateDenseBox(world, coverage, _coveredCells, min, max))
            return;

        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        int coveredCount = 0;
        ushort previousGrid = default;
        FixedBoundBox paddedBounds = default;
        for (int i = 0; i < coverage.Length; i++)
        {
            Voxel voxel = coverage[i];
            // The resident trace is consumed synchronously. Every voxel in
            // a contiguous grid run belongs to the same live generation.
            if (i == 0 || voxel.GridIndex != previousGrid)
            {
                previousGrid = voxel.GridIndex;
                Fixed64 edge = traversal.GetCellEdge(voxel);
                Vector3d padding = new(edge, edge, edge);
                paddedBounds = FixedBoundBox.FromMinMax(collider.BoundsMin - padding, collider.BoundsMax + padding);
            }

            if (paddedBounds.Contains(voxel.WorldPosition))
                coverage[coveredCount++] = voxel;
        }

        collider.Coverage.Update(world, coverage.Slice(0, coveredCount), _coveredCells, _context.SpareEditGuards);
    }

    private static bool SameCells(ReadOnlySpan<WorldScanCellIndex> previous, ReadOnlySpan<ScanCell> current)
    {
        if (previous.Length != current.Length)
            return false;
        for (int i = 0; i < previous.Length; i++)
            if (previous[i] != current[i].WorldIndex)
                return false;
        return true;
    }

    private void PartitionCell(
        LSCollider collider,
        SwiftList<WorldScanCellIndex> partitionedCoordinates,
        ScanCell cell,
        PhysicsMobilityType kind,
        bool awake)
    {
        if (!cell.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition))
        {
            partition = RentPartition();
            ChronicleGuard.ThrowIfTrue(
                !cell.TryAddPartition(cell.WorldIndex, partition),
                nameof(GravitasCollisionService),
                "Unable to attach 3D physics partition to scan cell.");

            // Reserve retention before the first role publishes projected bounds.
            // The new payload never needs an empty slot unless insertion fails.
            TrackRetainedPartition(partition);
        }

        try
        {
            partitionedCoordinates.Add(cell.WorldIndex);
            if (kind == PhysicsMobilityType.Dynamic)
                partition!.AddDynamicObject(collider.Id, awake);
            else if (kind == PhysicsMobilityType.Kinematic)
                partition!.AddKinematicObject(collider.Id);
            else
                partition!.AddStaticObject(collider.Id);
        }
        catch
        {
            RefreshRetainedPartitionEligibility(partition!);
            throw;
        }
    }

    internal bool ClearPartitionedObject(LSCollider collider, bool force = false)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "Collider must belong to this collision service context.");

        if (!collider.IsPartitioned)
            return false;

        PhysicsMobilityType currentKind = GetMobilityKind(collider);
        if (!force && collider.MatchesPartitionGridBounds(collider.BoundsMin, collider.BoundsMax, (int)currentKind))
            return false;

        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.PartitionKind);
        RemovePartitionMemberships(collider, collider.PartitionCoordinates!, partitionKind, preserveCovered: false);

        collider.MarkUnpartitioned();
        collider.ClearPartitionCoordinates();

        return true;
    }

    private void RemovePartitionMemberships(
        LSCollider collider,
        SwiftList<WorldScanCellIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
        {
            if (!preserveCovered || !collider.Coverage.ContainsCell(coordinate))
                RemoveMembership(collider, coordinate, partitionKind);
        }
    }

    private void RemoveMembership(LSCollider collider, in WorldScanCellIndex coordinate, PhysicsMobilityType kind)
    {
        // Leave empty partitions attached for reuse until the retirement sweep.
        if (FindPartition(_context.World, coordinate) is PhysicsPartition partition)
            RemoveObject(partition, collider.Id, kind);
    }

    private static PhysicsPartition? FindPartition(GridWorld world, in WorldScanCellIndex coordinate)
    {
        if (RetainedPartitionLifecycle.TryGetCell(world, coordinate, out ScanCell? cell)
            && cell!.TryGetPartition(coordinate, out PhysicsPartition? partition))
            return partition;

        return null;
    }

    internal void QueryPlanarColliderCandidates(
        DynamicCcdPlanarBounds bounds,
        SwiftList<int> results,
        bool sortByBounds = true)
    {
        _context.RefreshQueryPartitions();
        foreach (int id in _pendingPlanarRemovals.AsReadOnlySpan())
            _planarQueryCandidates.Remove(id);
        _pendingPlanarRemovals.Clear();
        _planarQueryCandidates.Query(bounds, results, sortByBounds);
    }

    // Signal only the first and last role for an ID. Intermediate changes update
    // one existing entry without probing the dictionary again through its indexer.
    private sealed class PlanarMembershipCounts : SwiftDictionary<int, long>
    {
        private int FindRole(int id)
        {
            // Dense IDs often occupy their own slot. Validate it on every edit.
            // Raw IDs can collide, and growth or removal can change the slot.
            if ((uint)id < (uint)_entries.Length && _entries[id].IsUsed && _entries[id].Key == id)
                return id;

            return FindEntry(id);
        }

        public bool HasRoles(int id) => FindRole(id) >= 0;

        public bool AddRole(int id)
        {
            int slot = FindRole(id);
            if (slot < 0)
                return Add(id, 1);

            _entries[slot].Value++;
            return false;
        }

        public bool RemoveRole(int id)
        {
            int slot = FindRole(id);
            return slot >= 0 && --_entries[slot].Value == 0 && Remove(id);
        }
    }

    internal void AddPlanarMembership(int id)
    {
        if (!_planarMembershipCounts.AddRole(id) || _pendingPlanarRemovals.Remove(id))
            return;
        if (_context.Physics.TryGetColliderById(id, out LSCollider? collider) && collider!.IsActive)
            PublishPlanarQueryBounds(collider);
    }

    // Direct edits can leave the total role count unchanged. Both individual
    // removals and payload teardown flow through RemovePlanarMembership.
    internal void InvalidatePartitionPublication(int id)
    {
        if (_context.Physics.TryGetColliderById(id, out LSCollider? collider))
            collider!.PublishedPartitionAwake = null;
    }

    internal void RemovePlanarMembership(int id)
    {
        InvalidatePartitionPublication(id);
        if (!_planarMembershipCounts.RemoveRole(id))
            return;

        // A last removal followed by a re-add before the next query needs no tree edit.
        if (_planarQueryCandidates.Contains(id))
            _pendingPlanarRemovals.Add(id);
    }

    private void PublishPlanarQueryBounds(LSCollider collider)
    {
        // A batch of removals may hide every published collider before the next query.
        _pendingPlanarRemovals.EnsureDenseCapacity(collider.Id + 1);
        _pendingPlanarRemovals.EnsureSparseCapacity(collider.Id + 1);
        _planarQueryCandidates.AddOrUpdate(collider.Id, new DynamicCcdPlanarBounds(
            collider.BoundsMin.X, collider.BoundsMin.Z, collider.BoundsMax.X, collider.BoundsMax.Z));
    }

    internal void RemovePlanarQueryCandidate(int id)
    {
        _pendingPlanarRemovals.Remove(id);
        _planarQueryCandidates.Remove(id);
    }

    internal void RefreshPartitionAwakeState(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "Collider must belong to this collision service context.");

        SwiftList<WorldScanCellIndex> coordinates = collider.PartitionCoordinates!;
        SolidBody? body = collider.Body;
        if (collider.IsStatic || body!.IsKinematic)
            return;

        bool awake = body.IsAwakeForCollision;
        GridWorld world = _context.World;

        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
        {
            PhysicsPartition? partition = FindPartition(world, coordinate);
            if (partition == null)
                continue;

            // A retained contact can wake a body during distribution.
            // Collect before publishing the bit so even this member contributes
            // every shared address. Its first address may already have passed.
            if (awake && _expandDeferredSources && partition.HasDeferredSources)
                partition.CollectCandidates(_candidates, _distributionIndices, _distributionMembers, deferred: true);
            partition.SetDynamicObjectAwake(collider.Id, awake);
        }
    }

    internal void InvalidateDistributionOrder() => _distributionOrderValid = false;

    // Membership determines eligibility. Physical witnesses determine order.
    // Awake state can change during distribution and is read at each visit.
    private void PrepareDistributionOrder()
    {
        _distributionPartitions.FastClear();

        // Reserve for the whole active set so moving isolated bodies together
        // doesn't defer scratch growth to their first contact.
        _distributionPartitions.EnsureCapacity(_activePartitions.Count);
        int largestCell = 0;
        long sleepingSupports = 0;
        foreach (PhysicsPartition partition in _activePartitions)
        {
            // Active cells already contain a dynamic. Membership is stable
            // until spatial notifications, but contacts can wake later bodies.
            int staticStyle = partition.StaticObjectCount + partition.KinematicObjectCount;
            int members = partition.DynamicObjectCount + staticStyle;
            if (members > 1)
            {
                _distributionPartitions.Add(partition);
                largestCell = Math.Max(largestCell, members);
            }
            if (staticStyle != 0)
                sleepingSupports += partition.DynamicObjectCount - partition.AwakeDynamicObjectCount;
        }

        // A single floor cell can wake many sleepers. Allow one candidate per
        // sleeper, capping duplicate memberships at the body count.
        int supports = (int)Math.Min(sleepingSupports, _context.Physics.BodyCount);
        int capacity = Math.Max(_distributionPartitions.Count, supports);
        _candidates.EnsureCapacity(capacity);
        // A fully sleeping cell skips collection. Reserve its member and run
        // scratch now so waking all supported bodies does not grow either.
        int scratch = Math.Max(capacity, largestCell);
        _distributionMembers.EnsureCapacity(Math.Min(scratch, _context.Physics.ColliderCount));
        _distributionIndices.EnsureCapacity(scratch);
        _distributionOrderValid = true;
    }

    internal void CheckAndDistributeCollisions()
    {
        Version++;
        if (_activePartitions.Count == 0)
            return;
        if (!_distributionOrderValid)
            PrepareDistributionOrder();

        _candidates.FastClear();
        try
        {
            bool deferred = false;
            foreach (var partition in _distributionPartitions.AsReadOnlySpan())
            {
                partition.CollectCandidates(_candidates, _distributionIndices, _distributionMembers);
                deferred |= partition.HasDeferredSources;
            }

            // Only a deferred source can append nominations during dispatch.
            // Otherwise the static ID scratch is free for ordering voxel runs.
            _expandDeferredSources = deferred;
            DistributeCandidates();
        }
        finally
        {
            _distributionMembers.Clear();
            _expandDeferredSources = false;
        }
    }

    private void OrderCandidateRuns(ReadOnlySpan<PartitionCandidate> pairs)
    {
        // A voxel belongs to one cell. Equal addresses are already in source,
        // role and target order, even when other voxels split them into runs.
        // Keep sorting outside the scan so loop recompilation does not
        // also compile the inlined sort.
        CollectRunStarts(pairs);
        _distributionIndices.SortInPlace(new PartitionCandidate.RunOrder(_candidates.InnerArray));
    }

    private void CollectRunStarts(ReadOnlySpan<PartitionCandidate> pairs)
    {
        _distributionIndices.FastClear();
        _distributionIndices.EnsureCapacity(pairs.Length);
        _distributionIndices.Add(0);
        for (int i = 1; i < pairs.Length; i++)
            if (pairs[i].Address != pairs[i - 1].Address)
                _distributionIndices.Add(i);
    }

    private void DistributeCandidates()
    {
        var initial = _candidates.AsReadOnlySpan();
        if (initial.IsEmpty)
            return;

        WorldVoxelIndex previous = default;
        bool awake = false;
        if (!_expandDeferredSources)
        {
            OrderCandidateRuns(initial);
            foreach (int start in _distributionIndices.AsReadOnlySpan())
            {
                int index = start;
                do
                {
                    Visit(initial[index++]);
                } while (index < initial.Length && initial[index].Address == previous);
            }
            return;
        }

        var order = new PartitionCandidate.Order();
        _candidates.SortInPlace(order);
        int i = 0;
        while (i < initial.Length && initial.Length == _candidates.Count)
            Visit(initial[i++]);

        // The unvisited sorted suffix is already a min-heap. Only switch to
        // heap operations if a wake appends candidates during distribution.
        // Each new entry is inserted and removed once, even for a wake chain.
        int ordered = initial.Length - i;
        while (i < _candidates.Count)
        {
            var next = TakeNextCandidate(i, ref ordered, order);
            if (WorldVoxelIndexOrdering.Compare3D(next.Address, previous) >= 0)
                Visit(next);
        }

        // Keep one copy of the contact path. Inlining it makes the JIT
        // recompile it when a long distribution loop is already running.
        [MethodImpl(MethodImplOptions.NoInlining)]
        void Visit(in PartitionCandidate candidate)
        {
            if (previous != candidate.Address)
            {
                previous = candidate.Address;
                awake = candidate.IsSpatialAwake(_context);
            }
            if (!awake)
                return;
            CollisionPair? pair = _context.Physics.GetCollisionPair(candidate.Source, candidate.Target);
            if (pair == null || pair.PartitionVersion == Version)
                return;
            pair.PartitionVersion = Version;
            pair.UpdateCollisionDeferred();
        }
    }

    private PartitionCandidate TakeNextCandidate(int offset, ref int ordered, PartitionCandidate.Order order)
    {
        var pending = _candidates.AsSpan().Slice(offset);
        while (ordered < pending.Length)
        {
            int child = ordered++;
            while (child > 0)
            {
                int parent = (child - 1) / 2;
                if (order.Compare(pending[parent], pending[child]) <= 0)
                    break;
                _candidates.Swap(offset + child, offset + parent);
                child = parent;
            }
        }

        var next = pending[0];
        pending[0] = pending[--ordered];
        _candidates.RemoveAt(_candidates.Count - 1);
        int root = 0;
        while (root < ordered / 2)
        {
            int child = root * 2 + 1;
            if (child + 1 < ordered && order.Compare(pending[child + 1], pending[child]) < 0)
                child++;
            if (order.Compare(pending[root], pending[child]) <= 0)
                break;
            _candidates.Swap(offset + child, offset + root);
            root = child;
        }
        return next;
    }

    internal void RefreshRetainedPartitionEligibility(PhysicsPartition partition) => RetainedPartitionLifecycle.RefreshEmptyEligibility(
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

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType GetMobilityKind(LSCollider collider)
    {
        if (collider.IsStatic)
            return PhysicsMobilityType.Static;

        SolidBody? body = collider.Body;
        return body!.IsKinematic ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Dynamic;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType GetStoredMobilityKind(int partitionKind) => partitionKind == (int)PhysicsMobilityType.Kinematic
        ? PhysicsMobilityType.Kinematic
        : partitionKind == (int)PhysicsMobilityType.Static
            ? PhysicsMobilityType.Static
            : PhysicsMobilityType.Dynamic;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void RemoveObject(PhysicsPartition partition, int id, PhysicsMobilityType kind)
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

    internal int ActivatePartition(PhysicsPartition partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "Partition must belong to this collision service.");

        return _activePartitions.Add(partition);
    }

    internal void DeactivatePartition(int activationId)
    {
        InvalidateDistributionOrder();
        _activePartitions.TryRemoveAt(activationId);
    }

    internal PhysicsPartition RentPartition()
    {
        if (_inactivePartitionPool.Count == 0)
            TryRetireEmptyRetainedPartitionForReuse();

        PhysicsPartition partition = _inactivePartitionPool.Count > 0
            ? _inactivePartitionPool.Pop()
            : new PhysicsPartition();
        partition.SetOwner(this);
        return partition;
    }

    private bool TryRetireEmptyRetainedPartitionForReuse() => RetainedPartitionLifecycle.TryRetireEmptyForReuse(
            _emptyRetainedPartitions,
            _inactivePartitionPool,
            _context.World,
            this,
            _releaseRetainedPartition);

    internal void ReleasePartition(PhysicsPartition partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "Partition must be released through its owning collision service.");

        partition.RemoveRetainedPlanarMemberships();
        UntrackRetainedPartition(partition);
        partition.ResetForPool();
        if (!_context.IsClearingSession)
            _inactivePartitionPool.Push(partition);
    }
}
