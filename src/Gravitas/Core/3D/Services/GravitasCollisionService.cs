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
    private static readonly PhysicsPartitionOrderComparer PartitionOrderComparer = new();

    private readonly GravitasWorldContext _context;
    private readonly SwiftSlotMap<PhysicsPartition> _activePartitions = new();
    private readonly SwiftStack<PhysicsPartition> _inactivePartitionPool = new(DefaultPartitionPoolCapacity);
    private readonly SwiftList<Voxel> _coveredVoxels = new();
    private readonly SwiftHashSet<WorldVoxelIndex> _nextCoveredCoordinates = new();
    private int _largestIndexedCoverage;
    private readonly GridTraceScratch _traceScratch = new();
    private readonly SwiftList<PhysicsPartition> _retainedPartitions = new();
    private readonly SwiftList<PhysicsPartition> _emptyRetainedPartitions = new();
    private readonly SwiftList<PhysicsPartition> _distributionPartitions = new();
    private bool _distributionOrderValid;
    private readonly SwiftList<int> _distributionNewDynamicIds = new();
    private readonly SwiftList<int> _distributionStaticIds = new();
    // An ID can occupy several voxels and several mobility roles within one voxel.
    private readonly PlanarMembershipCounts _planarMembershipCounts = new();
    private readonly SwiftSparseSet _pendingPlanarRemovals = new();
    private readonly DynamicCcdCandidateIndex2D _planarQueryCandidates = new();
    private readonly Action<PhysicsPartition> _releaseRetainedPartition;
    private readonly object _cullDistributorLock = new();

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

    // Count voxel memberships, not unique colliders. Only zero proves that
    // no static or kinematic bucket can contribute to a static-only query.
    internal long StaticStyleMembershipCount { get; private set; }

    internal void AdjustStaticStyleMemberships(long delta) => StaticStyleMembershipCount += delta;

    internal int CullDistributor
    {
        get
        {
            lock (_cullDistributorLock)
            {
                if (_cullDistributor > 1)
                    _cullDistributor = -1;

                return _cullDistributor++;
            }
        }
    }

    /// <summary>
    /// Resets transient collision state owned by this context.
    /// </summary>
    public void Reset()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        DetachRetainedPartitions();
        _activePartitions.Clear();
        _coveredVoxels.FastClear();
        _nextCoveredCoordinates.Clear();
        _traceScratch.Clear();
        _distributionOrderValid = false;
        _distributionPartitions.FastClear();
        _distributionNewDynamicIds.FastClear();
        _distributionStaticIds.FastClear();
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
        "Unable to detach retained physics partition from its voxel during reset.");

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
        ref SwiftList<WorldVoxelIndex> partitionedCoordinates)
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
        SwiftList<WorldVoxelIndex> partitionedCoordinates,
        PhysicsMobilityType kind)
    {
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(
            world,
            collider.BoundsMin,
            collider.BoundsMax,
            _coveredVoxels,
            _traceScratch,
            Fixed64.Half);

        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        Span<Voxel> coverage = _coveredVoxels.AsSpan();
        int coveredCount = 0;
        Fixed64 previousEdge = default;
        FixedBoundBox paddedBounds = default;
        for (int i = 0; i < coverage.Length; i++)
        {
            Voxel voxel = coverage[i];
            Fixed64 edge = traversal.GetCellEdge(voxel);
            // A footprint can cross grids. With nonnegative cell edges we can
            // pad the bounds once per edge change, including at fixed-point limits.
            if (i == 0 || edge != previousEdge)
            {
                previousEdge = edge;
                Vector3d padding = new(edge, edge, edge);
                paddedBounds = FixedBoundBox.FromMinMax(collider.BoundsMin - padding, collider.BoundsMax + padding);
            }

            if (paddedBounds.Contains(voxel.WorldPosition))
                coverage[coveredCount++] = voxel;
        }

        coverage = coverage.Slice(0, coveredCount);
        bool awake = kind == PhysicsMobilityType.Dynamic && collider.Body!.IsAwakeForCollision;
        // Our own departures invalidate the publication too. Capture its validity
        // before removing anything, so direct edits still force a full repair.
        bool published = collider.PublishedPartitionAwake == awake;
        bool unchanged = RemoveDepartures(collider, partitionedCoordinates, kind, coverage, out ulong survivors);
        if (unchanged && published)
            return;

        // An interrupted update must force a full publication on the next refresh.
        collider.PublishedPartitionAwake = null;
        partitionedCoordinates.FastClear();
        foreach (Voxel voxel in coverage)
        {
            if (published && (survivors & 1) != 0)
                partitionedCoordinates.Add(voxel.WorldIndex);
            else
                PartitionVoxel(collider, partitionedCoordinates, voxel, kind, awake);
            survivors >>= 1;
        }
        collider.PublishedPartitionAwake = awake;
    }

    // True only for equal mobility and the same ordered world voxel identities.
    private bool RemoveDepartures(
        LSCollider collider,
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType kind,
        ReadOnlySpan<Voxel> covered,
        out ulong survivors)
    {
        survivors = 0;
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.PartitionKind);
        // Warm the fallback set when coverage grows, before a later sideways move needs it.
        ReadOnlySpan<WorldVoxelIndex> previous = coordinates.AsReadOnlySpan();
        bool canMatch = previousKind == kind && covered.Length <= _largestIndexedCoverage;
        if (!canMatch || !IsNestedCoverage(previous, covered))
        {
            // A bit per new voxel lets us retire departures first and activate
            // arrivals in trace order without allocating another scratch buffer.
            if (canMatch && covered.Length <= sizeof(ulong) * 8 && IsOrdered(previous, covered))
            {
                survivors = RemoveOrderedDepartures(collider, kind, previous, covered);
                return false;
            }

            _nextCoveredCoordinates.Clear();
            foreach (Voxel voxel in covered)
                _nextCoveredCoordinates.Add(voxel.WorldIndex);
            _largestIndexedCoverage = Math.Max(_largestIndexedCoverage, covered.Length);
            RemovePartitionMemberships(collider, coordinates, previousKind, previousKind == kind);
            return false;
        }

        if (previous.Length <= covered.Length)
            return previous.Length == covered.Length;

        // The new list is a subsequence. Retire the gaps in the original activation order.
        int next = 0;
        foreach (ref readonly WorldVoxelIndex coordinate in previous)
        {
            if (next < covered.Length && coordinate.Equals(covered[next].WorldIndex))
                next++;
            else
                RemoveMembership(collider, coordinate, kind);
        }
        return false;
    }

    // A growing or shrinking footprint can interleave whole rows. Match identities
    // in tracer order without assuming a particular grid, topology or sort order.
    private static bool IsNestedCoverage(ReadOnlySpan<WorldVoxelIndex> previous, ReadOnlySpan<Voxel> covered)
    {
        bool expanding = previous.Length <= covered.Length;
        int gaps = Math.Abs(previous.Length - covered.Length);
        int old = 0, next = 0;
        while (old < previous.Length && next < covered.Length)
        {
            if (previous[old].Equals(covered[next].WorldIndex))
            {
                old++;
                next++;
            }
            else if (gaps-- == 0)
                return false;
            else if (expanding)
                next++;
            else
                old++;
        }

        return true;
    }

    // Sparse blocks can interleave rows. Validate both streams before the
    // first removal, leaving arbitrary trace orders to the hashed path.
    private static bool IsOrdered(ReadOnlySpan<WorldVoxelIndex> previous, ReadOnlySpan<Voxel> covered)
    {
        for (int i = 1; i < previous.Length; i++)
            if (WorldVoxelIndexOrdering.Compare3D(previous[i - 1], previous[i]) >= 0)
                return false;
        for (int i = 1; i < covered.Length; i++)
            if (WorldVoxelIndexOrdering.Compare3D(covered[i - 1].WorldIndex, covered[i].WorldIndex) >= 0)
                return false;
        return true;
    }

    private ulong RemoveOrderedDepartures(
        LSCollider collider,
        PhysicsMobilityType kind,
        ReadOnlySpan<WorldVoxelIndex> previous,
        ReadOnlySpan<Voxel> covered)
    {
        int next = 0;
        ulong survivors = 0;
        foreach (ref readonly WorldVoxelIndex coordinate in previous)
        {
            while (next < covered.Length && WorldVoxelIndexOrdering.Compare3D(covered[next].WorldIndex, coordinate) < 0)
                next++;

            // Compare3D orders slots within a world. Only full equality also
            // proves the world generation before we skip a membership write.
            if (next < covered.Length && coordinate.Equals(covered[next].WorldIndex))
                survivors |= 1UL << next++;
            else
                RemoveMembership(collider, coordinate, kind);
        }
        return survivors;
    }

    private void PartitionVoxel(
        LSCollider collider,
        SwiftList<WorldVoxelIndex> partitionedCoordinates,
        Voxel voxel,
        PhysicsMobilityType kind,
        bool awake)
    {
        if (!voxel.IsPartioned || !voxel.TryGetPartition(out PhysicsPartition? partition))
        {
            partition = RentPartition();
            ChronicleGuard.ThrowIfTrue(
                !voxel.TryAddPartition(partition),
                nameof(GravitasCollisionService),
                "Unable to attach 3D physics partition to voxel.");

            // Reserve retention before the first role publishes projected bounds.
            // The new payload never needs an empty slot unless insertion fails.
            TrackRetainedPartition(partition);
        }

        try
        {
            partitionedCoordinates.Add(voxel.WorldIndex);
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
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        foreach (ref readonly WorldVoxelIndex coordinate in coordinates.AsReadOnlySpan())
        {
            if (!preserveCovered || !_nextCoveredCoordinates.Contains(coordinate))
                RemoveMembership(collider, coordinate, partitionKind);
        }
    }

    private void RemoveMembership(LSCollider collider, in WorldVoxelIndex coordinate, PhysicsMobilityType kind)
    {
        // Leave empty partitions attached for reuse until the retirement sweep.
        if (FindPartition(_context.World, coordinate) is PhysicsPartition partition)
            RemoveObject(partition, collider.Id, kind);
    }

    private static PhysicsPartition? FindPartition(GridWorld world, in WorldVoxelIndex coordinate)
    {
        if (RetainedPartitionLifecycle.TryGetVoxel(world, coordinate, out Voxel? voxel)
            && voxel!.TryGetPartition(out PhysicsPartition? partition))
            return partition;

        return null;
    }

    internal void QueryPlanarColliderCandidates(
        DynamicCcdPlanarBounds bounds,
        SwiftList<int> results)
    {
        _context.RefreshQueryPartitions();
        foreach (int id in _pendingPlanarRemovals.AsReadOnlySpan())
            _planarQueryCandidates.Remove(id);
        _pendingPlanarRemovals.Clear();
        _planarQueryCandidates.Query(bounds, results);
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

        SwiftList<WorldVoxelIndex> coordinates = collider.PartitionCoordinates!;
        SolidBody? body = collider.Body;
        if (collider.IsStatic || body!.IsKinematic)
            return;

        bool awake = body.IsAwakeForCollision;
        GridWorld world = _context.World;

        foreach (ref readonly WorldVoxelIndex coordinate in coordinates.AsReadOnlySpan())
            FindPartition(world, coordinate)?.SetDynamicObjectAwake(collider.Id, awake);
    }

    internal void InvalidateDistributionOrder() => _distributionOrderValid = false;

    // Membership determines eligibility and attachment determines order.
    // Awake state can change during distribution and is read at each visit.
    private void PrepareDistributionOrder()
    {
        _distributionPartitions.FastClear();

        // Reserve for the whole active set so moving isolated bodies together
        // doesn't defer scratch growth to their first contact.
        _distributionPartitions.EnsureCapacity(_activePartitions.Count);
        _distributionNewDynamicIds.EnsureCapacity(1);
        foreach (PhysicsPartition partition in _activePartitions)
        {
            // Active voxels already contain a dynamic. Membership is stable
            // until spatial notifications, but contacts can wake later bodies.
            if (partition.DynamicObjectCount > 1 || partition.StaticObjectCount != 0
                || partition.KinematicObjectCount != 0)
                _distributionPartitions.Add(partition);
        }

        _distributionPartitions.SortInPlace(PartitionOrderComparer);
        _distributionOrderValid = true;
    }

    internal void CheckAndDistributeCollisions()
    {
        Version++;
        PhysicsPartition? covered = null;

        if (_activePartitions.Count == 0)
            return;
        if (!_distributionOrderValid)
            PrepareDistributionOrder();

        // X/Y/Z traversal often repeats the same Z run at the next height. A slot
        // identifies a processed partition. The actual IDs in each role prove coverage.
        // Store one-based indices so zero means empty. Bound scratch to 128 bytes.
        Span<int> previousByZ = stackalloc int[32];
        previousByZ.Clear();
        for (int i = 0; i < _distributionPartitions.Count; i++)
        {
            PhysicsPartition partition = _distributionPartitions[i];
            ref int previous = ref previousByZ[partition.WorldIndex.VoxelIndex.z & (previousByZ.Length - 1)];
            PhysicsPartition? row = previous == 0 ? null : _distributionPartitions[previous - 1];
            if (partition.TryDistribute(
                ref covered, row, _distributionNewDynamicIds, _distributionStaticIds))
                previous = i + 1;
        }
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

    private sealed class PhysicsPartitionOrderComparer : IComparer<PhysicsPartition>
    {
        public int Compare(PhysicsPartition? left, PhysicsPartition? right) =>
            WorldVoxelIndexOrdering.Compare3D(left!.WorldIndex, right!.WorldIndex);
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
