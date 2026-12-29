//=======================================================================
// GravitasMixedCollisionService.Partitioning.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Spatial;
using GridForge.Utility;
using SwiftCollections;

namespace Gravitas;

/// <content>Maintains mixed collider partition membership and gathers cross-dimensional broad-phase candidates.</content>
internal sealed partial class GravitasMixedCollisionService
{
    internal void InvalidatePartitionsAfterWorldChange()
    {
        DetachRetainedPartitions();
        _cached3DQueryRefreshFrame = -1;
        _cached2DQueryRefreshFrame = -1;
        for (int i = 0; i < _context.Physics.ColliderCount; i++)
        {
            LSCollider collider = _context.Physics.GetColliderByServiceIndex(i);
            collider.MarkMixedUnpartitioned();
            collider.ClearMixedPartitionCoordinates();
        }
        for (int i = 0; i < _context.Physics2D.ColliderCount; i++)
        {
            LSCollider2D collider = _context.Physics2D.GetColliderByServiceIndex(i);
            collider.MarkMixedUnpartitioned();
            collider.ClearMixedPartitionCoordinates();
        }
    }

    internal bool Refresh3DColliderPartition(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "3D collider must belong to this mixed collision service context.");

        if (!collider.IsActive || collider.Shape == ColliderType.None)
        {
            ClearPartitioned3DCollider(collider, force: true);
            collider.MarkMixedUnpartitioned();
            collider.ClearMixedPartitionCoordinates();

            return false;
        }

        Get3DCoverageBounds(collider, out Vector3d coverageMin, out Vector3d coverageMax);
        PhysicsMobilityType kind = Get3DMobilityKind(collider);
        if (collider.MatchesMixedPartitionGridBounds(coverageMin, coverageMax, (int)kind))
        {
            Refresh3DPartitionAwakeState(collider);
            return false;
        }

        return Partition3DCollider(collider, coverageMin, coverageMax);
    }

    internal bool Refresh2DColliderPartition(LSCollider2D collider) =>
        Refresh2DColliderPartition(collider, rebuildShape: true);

    internal bool Refresh2DColliderPartition(LSCollider2D collider, bool rebuildShape)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this mixed collision service context.");

        if (rebuildShape)
            collider.Rebuild();

        if (!collider.IsActive || collider.Shape == ColliderType2D.None)
        {
            ClearPartitioned2DCollider(collider, force: true);
            collider.MarkMixedUnpartitioned();
            collider.ClearMixedPartitionCoordinates();

            return false;
        }

        Get2DMixedCoverageBounds(collider, out Vector3d coverageMin, out Vector3d coverageMax);
        PhysicsMobilityType kind = Get2DMobilityKind(collider);
        if (collider.MatchesMixedPartitionGridBounds(coverageMin, coverageMax, (int)kind))
        {
            Refresh2DPartitionAwakeState(collider);
            return false;
        }

        return Partition2DCollider(collider, coverageMin, coverageMax);
    }

    internal bool ClearPartitioned3DCollider(LSCollider collider, bool force = false)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return false;

        Get3DCoverageBounds(collider, out Vector3d coverageMin, out Vector3d coverageMax);
        PhysicsMobilityType currentKind = Get3DMobilityKind(collider);
        if (!force && collider.MatchesMixedPartitionGridBounds(coverageMin, coverageMax, (int)currentKind))
            return false;

        SwiftList<WorldScanCellIndex> coordinates = collider.MixedPartitionCoordinates!;
        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove3DPartitionMemberships(collider, coordinates, partitionKind, preserveCovered: false);

        collider.MarkMixedUnpartitioned();
        collider.ClearMixedPartitionCoordinates();
        return true;
    }

    private void Remove3DPartitionMemberships(
        LSCollider collider,
        SwiftList<WorldScanCellIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
        {
            if (preserveCovered && collider.MixedCoverage.ContainsCell(coordinate))
                continue;
            if (FindPartition(coordinate) is PhysicsMixedPartition partition)
                Remove3DObject(partition, collider.Id, partitionKind);
        }
    }

    internal bool ClearPartitioned2DCollider(LSCollider2D collider, bool force = false)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return false;

        Get2DMixedCoverageBounds(collider, out Vector3d coverageMin, out Vector3d coverageMax);
        PhysicsMobilityType currentKind = Get2DMobilityKind(collider);
        if (!force && collider.MatchesMixedPartitionGridBounds(coverageMin, coverageMax, (int)currentKind))
            return false;

        SwiftList<WorldScanCellIndex> coordinates = collider.MixedPartitionCoordinates!;
        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove2DPartitionMemberships(collider, coordinates, partitionKind, preserveCovered: false);

        collider.MarkMixedUnpartitioned();
        collider.ClearMixedPartitionCoordinates();
        return true;
    }

    private void Remove2DPartitionMemberships(
        LSCollider2D collider,
        SwiftList<WorldScanCellIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
        {
            if (preserveCovered && collider.MixedCoverage.ContainsCell(coordinate))
                continue;
            if (FindPartition(coordinate) is PhysicsMixedPartition partition)
                Remove2DObject(partition, collider.Id, partitionKind);
        }
    }

    internal void Refresh3DPartitionAwakeState(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return;

        SwiftList<WorldScanCellIndex> coordinates = collider.MixedPartitionCoordinates!;
        SolidBody? body = collider.Body;
        if (collider.IsStatic)
            return;

        bool awake = body!.IsAwakeForCollision;
        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
            FindPartition(coordinate)?.SetDynamic3DObjectAwake(collider.Id, awake);
    }

    internal void Refresh2DPartitionAwakeState(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return;

        SwiftList<WorldScanCellIndex> coordinates = collider.MixedPartitionCoordinates!;
        SolidBody2D? body = collider.Body;
        if (collider.IsStatic)
            return;

        bool awake = body!.IsAwakeForCollision;
        foreach (ref readonly WorldScanCellIndex coordinate in coordinates.AsReadOnlySpan())
            FindPartition(coordinate)?.SetDynamic2DObjectAwake(collider.Id, awake);
    }

    internal void ProcessPartitionCandidate(int collider3DId, int collider2DId, PhysicsMixedPartition partition)
    {
        if (!_context.Physics.TryGetColliderById(collider3DId, out LSCollider? collider3D)
            || !_context.Physics2D.TryGetColliderById(collider2DId, out LSCollider2D? collider2D)
            || !RequireCollisionPair(collider3D!, collider2D!)
            || !MixedBoundsOverlap(collider3D!, collider2D!)
            || !SharesAwakeVoxel(collider3D!, collider2D!, partition))
        {
            return;
        }

        ulong key = MixedColliderKey.CreateKey(collider3DId, collider2DId);
        if (!_processedPairKeys.Add(key))
            return;

        _candidatePairs.Add(new MixedColliderKey(collider3DId, collider2DId));
    }

    private bool SharesAwakeVoxel(LSCollider spatial, LSCollider2D planar, PhysicsMixedPartition partition)
    {
        var first = spatial.MixedCoverage;
        var second = planar.MixedCoverage;
        if (HasAwakeMovableParticipant(spatial, planar))
            return first.IntersectsInCell(second, _context.World, partition.WorldIndex);

        // A third body can admit a dormant pair (including a trigger) only
        // where it shares a resident voxel with both of the candidates.
        if (partition.ContainedAwakeDynamic3DObjects is { } awake3D)
            foreach (int id in awake3D)
                if (_context.Physics.TryGetColliderById(id, out var other)
                    && first.IntersectsInCell(second, _context.World, partition.WorldIndex, other!.MixedCoverage))
                    return true;
        if (partition.ContainedAwakeDynamic2DObjects is { } awake2D)
            foreach (int id in awake2D)
                if (_context.Physics2D.TryGetColliderById(id, out var other)
                    && first.IntersectsInCell(second, _context.World, partition.WorldIndex, other!.MixedCoverage))
                    return true;
        return false;
    }

    internal void Collect2DCandidatesInMixedBounds(
        Vector3d min,
        Vector3d max,
        PhysicsLayerMask layerMask,
        SwiftList<LSCollider2D> candidates,
        bool staticStyleOnly = false,
        bool cachePartitionRefresh = false)
    {
        ChronicleGuard.ThrowIfNull(candidates, nameof(candidates));
        _context.RefreshQueryPartitions();
        Refresh2DColliderPartitionsForQuery(cachePartitionRefresh);
        candidates.FastClear();
        FixedBoundBox queryBounds = FixedBoundBox.FromMinMax(min, max);
        CollectCoverage(min, max, _queryCoverage, protectSparse: false);
        _queryColliderRedundancy.Clear();

        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
        {
            if (!cell.TryGetPartition(cell.WorldIndex, out PhysicsMixedPartition? partition) || partition!.IsEmpty)
                continue;
            if (staticStyleOnly)
                partition.CopyStaticStyle2DColliderIds(_queryColliderIds);
            else
                partition.Copy2DColliderIds(_queryColliderIds);

            for (int j = 0; j < _queryColliderIds.Count; j++)
            {
                int colliderId = _queryColliderIds[j];
                if (_queryColliderRedundancy.Contains(colliderId)
                    || !_context.Physics2D.TryGetColliderById(colliderId, out LSCollider2D? collider)
                    || !Is2DQueryCandidate(collider!, queryBounds, layerMask)
                    || !_queryCoverage.IntersectsInCell(collider!.MixedCoverage, _context.World, cell.WorldIndex))
                {
                    continue;
                }

                _queryColliderRedundancy.Add(colliderId);
                candidates.Add(collider!);
            }
        }

        _queryColliderRedundancy.Clear();
        candidates.SortInPlace(Collider2DIdOrderComparer);
    }

    internal void Collect3DCandidatesInMixedBounds(
        Vector3d min,
        Vector3d max,
        PhysicsLayerMask layerMask,
        SwiftList<LSCollider> candidates,
        bool staticStyleOnly = false,
        bool cachePartitionRefresh = false)
    {
        ChronicleGuard.ThrowIfNull(candidates, nameof(candidates));
        _context.RefreshQueryPartitions();
        Refresh3DColliderPartitionsForQuery(cachePartitionRefresh);
        candidates.FastClear();
        FixedBoundBox queryBounds = FixedBoundBox.FromMinMax(min, max);
        CollectCoverage(min, max, _queryCoverage, protectSparse: false);
        _queryColliderRedundancy.Clear();

        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
        {
            if (!cell.TryGetPartition(cell.WorldIndex, out PhysicsMixedPartition? partition) || partition!.IsEmpty)
                continue;
            if (staticStyleOnly)
                partition.CopyStaticStyle3DColliderIds(_queryColliderIds);
            else
                partition.Copy3DColliderIds(_queryColliderIds);

            for (int j = 0; j < _queryColliderIds.Count; j++)
            {
                int colliderId = _queryColliderIds[j];
                if (_queryColliderRedundancy.Contains(colliderId)
                    || !_context.Physics.TryGetColliderById(colliderId, out LSCollider? collider)
                    || !Is3DQueryCandidate(collider!, queryBounds, layerMask)
                    || !_queryCoverage.IntersectsInCell(collider!.MixedCoverage, _context.World, cell.WorldIndex))
                {
                    continue;
                }

                _queryColliderRedundancy.Add(colliderId);
                candidates.Add(collider!);
            }
        }

        _queryColliderRedundancy.Clear();
        candidates.SortInPlace(Collider3DIdOrderComparer);
    }


    internal int ActivatePartition(PhysicsMixedPartition partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "Mixed partition must belong to this collision service.");

        return _activePartitions.Add(partition);
    }

    internal void DeactivatePartition(int activationId) => _activePartitions.TryRemoveAt(activationId);

    internal PhysicsMixedPartition RentPartition()
    {
        if (_inactivePartitionPool.Count == 0)
            TryRetireEmptyRetainedPartitionForReuse();

        PhysicsMixedPartition partition = _inactivePartitionPool.Count > 0
            ? _inactivePartitionPool.Pop()
            : new PhysicsMixedPartition();
        partition.SetOwner(this);
        return partition;
    }

    internal void ReleasePartition(PhysicsMixedPartition partition)
    {
        ChronicleGuard.ThrowIfNull(partition, nameof(partition));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(partition.Owner, this),
            nameof(partition),
            "Mixed partition must be released through its owning collision service.");

        UntrackRetainedPartition(partition);
        partition.ResetForPool();
        if (!_context.IsClearingSession)
            _inactivePartitionPool.Push(partition);
    }

    internal SwiftHashSet<int> RentPartitionMembership()
    {
        return _inactivePartitionMembershipPool.Count > 0
            ? _inactivePartitionMembershipPool.Pop()
            : new SwiftHashSet<int>();
    }

    internal void ReleasePartitionMembership(ref SwiftHashSet<int>? membership)
    {
        if (membership == null)
            return;

        SwiftHashSet<int> released = membership;
        membership = null;
        released.Clear();
        if (!_context.IsClearingSession)
            _inactivePartitionMembershipPool.Push(released);
    }

    private void Refresh3DColliderPartitions()
    {
        int count = _context.Physics.ColliderCount;
        for (int i = 0; i < count; i++)
            Refresh3DColliderPartition(_context.Physics.GetColliderByServiceIndex(i));
    }

    private void Refresh3DColliderPartitionsForQuery(bool cachePartitionRefresh)
    {
        if (!cachePartitionRefresh)
        {
            Refresh3DColliderPartitions();
            return;
        }

        long frame = _context.FrameCount;
        long lateToken = _context.LateSimulateToken;
        // CCD batches query stable opposite-dimension targets many times in one late-sim phase.
        // Cache only the partition refresh; every sweep still gathers and sorts its own hits.
        if (_cached3DQueryRefreshFrame == frame && _cached3DQueryRefreshLateToken == lateToken)
            return;

        Refresh3DColliderPartitions();
        _cached3DQueryRefreshFrame = frame;
        _cached3DQueryRefreshLateToken = lateToken;
    }

    private void Refresh2DColliderPartitions(bool rebuildShapes = true)
    {
        int count = _context.Physics2D.ColliderCount;
        for (int i = 0; i < count; i++)
            Refresh2DColliderPartition(_context.Physics2D.GetColliderByServiceIndex(i), rebuildShapes);
    }

    private void Refresh2DColliderPartitionsForQuery(bool cachePartitionRefresh)
    {
        if (!_context.Settings.RuntimeMode.RunsMixedContacts())
        {
            // Explicit mixed queries can index slabs that pure 2D admission did not use.
            for (int i = 0; i < _context.Physics2D.ColliderCount; i++)
            {
                LSCollider2D collider = _context.Physics2D.GetColliderByServiceIndex(i);
                if (collider.IsActive)
                {
                    collider.Rebuild();
                    collider.ValidateCommittedMixedGeometry();
                }
            }
            Refresh2DColliderPartitions(rebuildShapes: false);
            return;
        }
        if (!cachePartitionRefresh)
        {
            Refresh2DColliderPartitions();
            return;
        }

        long frame = _context.FrameCount;
        long lateToken = _context.LateSimulateToken;
        // CCD batches query stable opposite-dimension targets many times in one late-sim phase.
        // Cache only the partition refresh; every sweep still gathers and sorts its own hits.
        if (_cached2DQueryRefreshFrame == frame && _cached2DQueryRefreshLateToken == lateToken)
            return;

        // CCD callers request a cached refresh only after the 2D frame has
        // prepared its authoritative target poses. Rebuilding those shapes
        // again here duplicates work and can churn shape-owned scratch state.
        Refresh2DColliderPartitions(rebuildShapes: false);
        _cached2DQueryRefreshFrame = frame;
        _cached2DQueryRefreshLateToken = lateToken;
    }

    private bool Partition3DCollider(LSCollider collider, Vector3d coverageMin, Vector3d coverageMax)
    {
        PhysicsMobilityType kind = Get3DMobilityKind(collider);
        SwiftList<WorldScanCellIndex> coordinates = collider.GetOrCreateMixedPartitionCoordinates();
        CollectCoverage(coverageMin, coverageMax, collider.MixedCoverage, protectSparse: true, spatial: collider);
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove3DPartitionMemberships(collider, coordinates, previousKind, previousKind == kind);
        coordinates.FastClear();
        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
        {
            PhysicsMixedPartition partition = GetOrCreatePartition(cell);
            coordinates.Add(cell.WorldIndex);
            Add3DObject(partition, collider.Id, kind);
            if (kind == PhysicsMobilityType.Dynamic)
                partition.SetDynamic3DObjectAwake(collider.Id, collider.Body!.IsAwakeForCollision);
        }
        if (coordinates.Count == 0)
        {
            collider.MarkMixedUnpartitioned();
            return false;
        }

        collider.MarkMixedPartitioned(coverageMin, coverageMax, (int)kind);
        return true;
    }

    private bool Partition2DCollider(LSCollider2D collider, Vector3d coverageMin, Vector3d coverageMax)
    {
        PhysicsMobilityType kind = Get2DMobilityKind(collider);
        SwiftList<WorldScanCellIndex> coordinates = collider.GetOrCreateMixedPartitionCoordinates();
        CollectCoverage(coverageMin, coverageMax, collider.MixedCoverage, protectSparse: true);
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove2DPartitionMemberships(collider, coordinates, previousKind, previousKind == kind);
        coordinates.FastClear();
        foreach (ScanCell cell in _coveredCells.AsReadOnlySpan())
        {
            PhysicsMixedPartition partition = GetOrCreatePartition(cell);
            coordinates.Add(cell.WorldIndex);
            Add2DObject(partition, collider.Id, kind);
            if (kind == PhysicsMobilityType.Dynamic)
                partition.SetDynamic2DObjectAwake(collider.Id, collider.Body!.IsAwakeForCollision);
        }
        if (coordinates.Count == 0)
        {
            collider.MarkMixedUnpartitioned();
            return false;
        }

        collider.MarkMixedPartitioned(coverageMin, coverageMax, (int)kind);
        return true;
    }

    private void CollectCoverage(
        Vector3d min,
        Vector3d max,
        PartitionCoverage coverage,
        bool protectSparse,
        LSCollider? spatial = null)
    {
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(world, min, max, _coveredVoxels, _traceScratch, Fixed64.Half);
        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        int count = 0;
        foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
        {
            // Spatial membership uses a full edge. Slabs and queries use the
            // same half-edge test on their three-dimensional bounds.
            Fixed64 edge = traversal.GetCellEdge(voxel);
            if (spatial != null
                ? spatial.IsPositionInBounds(edge, voxel.WorldPosition)
                : GridTraversal.IsWorldPositionInPaddedBounds(min, max, edge, voxel.WorldPosition))
                _coveredVoxels[count++] = voxel;
        }

        coverage.Update(world, _coveredVoxels.AsReadOnlySpan().Slice(0, count), _coveredCells,
            protectSparse ? _context.SpareEditGuards : null);
    }

    private PhysicsMixedPartition? FindPartition(in WorldScanCellIndex index) =>
        RetainedPartitionLifecycle.TryGetCell(_context.World, index, out ScanCell? cell)
        && cell!.TryGetPartition(index, out PhysicsMixedPartition? partition)
            ? partition
            : null;

    private PhysicsMixedPartition GetOrCreatePartition(ScanCell cell)
    {
        var index = cell.WorldIndex;
        if (cell.TryGetPartition(index, out PhysicsMixedPartition? partition))
            return partition!;

        partition = RentPartition();
        ChronicleGuard.ThrowIfTrue(
            !cell.TryAddPartition(index, partition),
            nameof(GravitasMixedCollisionService),
            "Unable to attach mixed physics partition to scan cell.");

        TrackRetainedPartition(partition);
        return partition;
    }

    private void Get3DCoverageBounds(LSCollider collider, out Vector3d coverageMin, out Vector3d coverageMax)
    {
        coverageMin = collider.BoundsMin;
        coverageMax = collider.BoundsMax;
    }

    private void Get2DMixedCoverageBounds(LSCollider2D collider, out Vector3d coverageMin, out Vector3d coverageMax)
    {
        FixedBoundBox bounds = collider.MixedBounds3D;
        coverageMin = bounds.Min;
        coverageMax = bounds.Max;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType Get3DMobilityKind(LSCollider collider)
    {
        if (collider.IsStatic)
            return PhysicsMobilityType.Static;

        SolidBody? body = collider.Body;
        return body!.IsKinematic ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Dynamic;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static PhysicsMobilityType Get2DMobilityKind(LSCollider2D collider)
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
    private static void Add3DObject(PhysicsMixedPartition partition, int id, PhysicsMobilityType kind)
    {
        if (kind == PhysicsMobilityType.Static)
        {
            partition.AddStatic3DObject(id);
            return;
        }

        if (kind == PhysicsMobilityType.Kinematic)
        {
            partition.AddKinematic3DObject(id);
            return;
        }

        partition.AddDynamic3DObject(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Add2DObject(PhysicsMixedPartition partition, int id, PhysicsMobilityType kind)
    {
        if (kind == PhysicsMobilityType.Static)
        {
            partition.AddStatic2DObject(id);
            return;
        }

        if (kind == PhysicsMobilityType.Kinematic)
        {
            partition.AddKinematic2DObject(id);
            return;
        }

        partition.AddDynamic2DObject(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Remove3DObject(PhysicsMixedPartition partition, int id, PhysicsMobilityType kind)
    {
        if (kind == PhysicsMobilityType.Static)
        {
            partition.RemoveStatic3DObject(id);
            return;
        }

        if (kind == PhysicsMobilityType.Kinematic)
        {
            partition.RemoveKinematic3DObject(id);
            return;
        }

        partition.RemoveDynamic3DObject(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Remove2DObject(PhysicsMixedPartition partition, int id, PhysicsMobilityType kind)
    {
        if (kind == PhysicsMobilityType.Static)
        {
            partition.RemoveStatic2DObject(id);
            return;
        }

        if (kind == PhysicsMobilityType.Kinematic)
        {
            partition.RemoveKinematic2DObject(id);
            return;
        }

        partition.RemoveDynamic2DObject(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool MixedBoundsOverlap(LSCollider collider3D, LSCollider2D collider2D)
    {
        return collider3D.Bounds.Intersects(collider2D.MixedBounds3D);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool Is2DQueryCandidate(LSCollider2D collider, FixedBoundBox queryBounds, PhysicsLayerMask layerMask)
    {
        if (!layerMask.Includes(collider.Layer))
            return false;

        return collider.MixedBounds3D.Intersects(queryBounds);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool Is3DQueryCandidate(LSCollider collider, FixedBoundBox queryBounds, PhysicsLayerMask layerMask)
    {
        return collider.IsActive
            && layerMask.Includes(collider.Layer)
            && collider.Bounds.Intersects(queryBounds);
    }

    private void DetachRetainedPartitions() => RetainedPartitionLifecycle.DetachAll(
            _retainedPartitions,
            _emptyRetainedPartitions,
            _context.World,
            this,
            _releaseRetainedPartition,
            nameof(PhysicsMixedPartition),
            "Unable to detach retained mixed physics partition from its scan cell during reset.");

    private void TrackRetainedPartition(PhysicsMixedPartition partition) => RetainedPartitionLifecycle.Track(
            _retainedPartitions,
            _emptyRetainedPartitions,
            this,
            partition,
            nameof(PhysicsMixedPartition));

    private void UntrackRetainedPartition(PhysicsMixedPartition partition) => RetainedPartitionLifecycle.Untrack(
            _retainedPartitions,
            _emptyRetainedPartitions,
            this,
            partition,
            ref _retainedPartitionRetirementCursor);

    internal void RefreshRetainedPartitionEligibility(PhysicsMixedPartition partition) => RetainedPartitionLifecycle.RefreshEmptyEligibility(
        _emptyRetainedPartitions, this, partition);

    private void RetireExpiredRetainedPartitions() => RetainedPartitionLifecycle.RetireExpired(
            _retainedPartitions,
            _context.World,
            this,
            _context.Settings.RetainedPartitionRetirementSweepBudget,
            _context.FrameCount,
            _context.Settings.RetainedPartitionTimeToKillFrames,
            _releaseRetainedPartition,
            ref _retainedPartitionRetirementCursor);

    private bool TryRetireEmptyRetainedPartitionForReuse() => RetainedPartitionLifecycle.TryRetireEmptyForReuse(
            _emptyRetainedPartitions,
            _inactivePartitionPool,
            _context.World,
            this,
            _releaseRetainedPartition);

}
