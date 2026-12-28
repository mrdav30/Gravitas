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

        SwiftList<WorldVoxelIndex> coordinates = collider.MixedPartitionCoordinates!;
        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove3DPartitionMemberships(collider, coordinates, partitionKind, preserveCovered: false);

        collider.MarkMixedUnpartitioned();
        collider.ClearMixedPartitionCoordinates();
        return true;
    }

    private void Remove3DPartitionMemberships(
        LSCollider collider,
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        GridWorld world = _context.World;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldVoxelIndex coordinate = coordinates[i];
            if (preserveCovered && _nextCoveredCoordinates.Contains(coordinate))
                continue;

            if (!RetainedPartitionLifecycle.TryGetVoxel(world, coordinate, out Voxel? voxel)
                || !voxel!.TryGetPartition(out PhysicsMixedPartition? partition))
            {
                continue;
            }

            Remove3DObject(partition!, collider.Id, partitionKind);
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

        SwiftList<WorldVoxelIndex> coordinates = collider.MixedPartitionCoordinates!;
        PhysicsMobilityType partitionKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove2DPartitionMemberships(collider, coordinates, partitionKind, preserveCovered: false);

        collider.MarkMixedUnpartitioned();
        collider.ClearMixedPartitionCoordinates();
        return true;
    }

    private void Remove2DPartitionMemberships(
        LSCollider2D collider,
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType partitionKind,
        bool preserveCovered)
    {
        GridWorld world = _context.World;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldVoxelIndex coordinate = coordinates[i];
            if (preserveCovered && _nextCoveredCoordinates.Contains(coordinate))
                continue;

            if (!RetainedPartitionLifecycle.TryGetVoxel(world, coordinate, out Voxel? voxel)
                || !voxel!.TryGetPartition(out PhysicsMixedPartition? partition))
            {
                continue;
            }

            Remove2DObject(partition!, collider.Id, partitionKind);
        }
    }

    internal void Refresh3DPartitionAwakeState(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return;

        SwiftList<WorldVoxelIndex> coordinates = collider.MixedPartitionCoordinates!;
        SolidBody? body = collider.Body;
        if (collider.IsStatic)
            return;

        bool awake = body!.IsAwakeForCollision;
        GridWorld world = _context.World;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldVoxelIndex coordinate = coordinates[i];
            if (!RetainedPartitionLifecycle.TryGetVoxel(world, coordinate, out Voxel? voxel)
                || !voxel!.TryGetPartition(out PhysicsMixedPartition? partition))
            {
                continue;
            }

            partition!.SetDynamic3DObjectAwake(collider.Id, awake);
        }
    }

    internal void Refresh2DPartitionAwakeState(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        if (!collider.IsMixedPartitioned)
            return;

        SwiftList<WorldVoxelIndex> coordinates = collider.MixedPartitionCoordinates!;
        SolidBody2D? body = collider.Body;
        if (collider.IsStatic)
            return;

        bool awake = body!.IsAwakeForCollision;
        GridWorld world = _context.World;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldVoxelIndex coordinate = coordinates[i];
            if (!RetainedPartitionLifecycle.TryGetVoxel(world, coordinate, out Voxel? voxel)
                || !voxel!.TryGetPartition(out PhysicsMixedPartition? partition))
            {
                continue;
            }

            partition!.SetDynamic2DObjectAwake(collider.Id, awake);
        }
    }

    internal void ProcessPartitionCandidate(int collider3DId, int collider2DId)
    {
        if (!_context.Physics.TryGetColliderById(collider3DId, out LSCollider? collider3D)
            || !_context.Physics2D.TryGetColliderById(collider2DId, out LSCollider2D? collider2D)
            || !RequireCollisionPair(collider3D!, collider2D!)
            || !MixedBoundsOverlap(collider3D!, collider2D!))
        {
            return;
        }

        ulong key = MixedColliderKey.CreateKey(collider3DId, collider2DId);
        if (!_processedPairKeys.Add(key))
            return;

        _candidatePairs.Add(new MixedColliderKey(collider3DId, collider2DId));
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
        CollectCoveredMixedQueryPartitions(min, max, _queryPartitions);
        _queryPartitions.SortInPlace(PartitionOrderComparer);
        _queryColliderRedundancy.Clear();

        for (int i = 0; i < _queryPartitions.Count; i++)
        {
            PhysicsMixedPartition partition = _queryPartitions[i];
            if (staticStyleOnly)
                partition.CopyStaticStyle2DColliderIds(_queryColliderIds);
            else
                partition.Copy2DColliderIds(_queryColliderIds);

            for (int j = 0; j < _queryColliderIds.Count; j++)
            {
                int colliderId = _queryColliderIds[j];
                if (!_queryColliderRedundancy.Add(colliderId)
                    || !_context.Physics2D.TryGetColliderById(colliderId, out LSCollider2D? collider)
                    || !Is2DQueryCandidate(collider!, queryBounds, layerMask))
                {
                    continue;
                }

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
        CollectCoveredMixedQueryPartitions(min, max, _queryPartitions);
        _queryPartitions.SortInPlace(PartitionOrderComparer);
        _queryColliderRedundancy.Clear();

        for (int i = 0; i < _queryPartitions.Count; i++)
        {
            PhysicsMixedPartition partition = _queryPartitions[i];
            if (staticStyleOnly)
                partition.CopyStaticStyle3DColliderIds(_queryColliderIds);
            else
                partition.Copy3DColliderIds(_queryColliderIds);

            for (int j = 0; j < _queryColliderIds.Count; j++)
            {
                int colliderId = _queryColliderIds[j];
                if (!_queryColliderRedundancy.Add(colliderId)
                    || !_context.Physics.TryGetColliderById(colliderId, out LSCollider? collider)
                    || !Is3DQueryCandidate(collider!, queryBounds, layerMask))
                {
                    continue;
                }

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
        SwiftList<WorldVoxelIndex> coordinates = collider.GetOrCreateMixedPartitionCoordinates();
        ScanCovered3DVoxels(collider, coverageMin, coverageMax, coordinates, kind);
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
        SwiftList<WorldVoxelIndex> coordinates = collider.GetOrCreateMixedPartitionCoordinates();
        ScanCovered2DMixedVoxels(collider, coverageMin, coverageMax, coordinates, kind);
        if (coordinates.Count == 0)
        {
            collider.MarkMixedUnpartitioned();
            return false;
        }

        collider.MarkMixedPartitioned(coverageMin, coverageMax, (int)kind);
        return true;
    }

    private void ScanCovered3DVoxels(
        LSCollider collider,
        Vector3d coverageMin,
        Vector3d coverageMax,
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType kind)
    {
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(
            world,
            coverageMin,
            coverageMax,
            _coveredVoxels,
            _traceScratch,
            Fixed64.Half);

        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        _nextCoveredCoordinates.Clear();
        int coveredCount = 0;
        for (int i = 0; i < _coveredVoxels.Count; i++)
        {
            Voxel voxel = _coveredVoxels[i];
            if (collider.IsPositionInBounds(traversal.GetCellEdge(voxel), voxel.WorldPosition))
            {
                _nextCoveredCoordinates.Add(voxel.WorldIndex);
                _coveredVoxels[coveredCount++] = voxel;
            }
        }

        // Remove departures in the previous coordinate order, then publish the
        // new tracer order. Hash storage never determines simulation order.
        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove3DPartitionMemberships(collider, coordinates, previousKind, previousKind == kind);
        coordinates.FastClear();
        for (int i = 0; i < coveredCount; i++)
            Partition3DVoxel(collider, coordinates, _coveredVoxels[i], kind);
    }

    private void ScanCovered2DMixedVoxels(
        LSCollider2D collider,
        Vector3d coverageMin,
        Vector3d coverageMax,
        SwiftList<WorldVoxelIndex> coordinates,
        PhysicsMobilityType kind)
    {
        GridWorld world = _context.World;
        ResidentGridTracer.GetCoveredVoxelsInto(
            world,
            coverageMin,
            coverageMax,
            _coveredVoxels,
            _traceScratch,
            Fixed64.Half);

        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        _nextCoveredCoordinates.Clear();
        for (int i = 0; i < _coveredVoxels.Count; i++)
        {
            Voxel voxel = _coveredVoxels[i];
            if (collider.IsPositionInMixedBounds(traversal.GetCellEdge(voxel), voxel.WorldPosition))
                _nextCoveredCoordinates.Add(voxel.WorldIndex);
        }

        PhysicsMobilityType previousKind = GetStoredMobilityKind(collider.MixedPartitionKind);
        Remove2DPartitionMemberships(collider, coordinates, previousKind, previousKind == kind);
        coordinates.FastClear();
        for (int i = 0; i < _coveredVoxels.Count; i++)
            TryPartition2DMixedVoxel(collider, coordinates, _coveredVoxels[i], kind);
    }

    private void CollectCoveredMixedQueryPartitions(
        Vector3d min,
        Vector3d max,
        SwiftList<PhysicsMixedPartition> partitions)
    {
        partitions.FastClear();
        ScanCoveredMixedQueryPartitions(min, max, partitions);
    }

    private void ScanCoveredMixedQueryPartitions(
        Vector3d queryMin,
        Vector3d queryMax,
        SwiftList<PhysicsMixedPartition> partitions)
    {
        ResidentGridTracer.GetCoveredVoxelsInto(
            _context.World,
            queryMin,
            queryMax,
            _coveredVoxels,
            _traceScratch,
            Fixed64.Half);

        VisitCoveredVoxelsForMixedQuery(queryMin, queryMax, partitions);
    }

    private void VisitCoveredVoxelsForMixedQuery(
        Vector3d queryMin,
        Vector3d queryMax,
        SwiftList<PhysicsMixedPartition> partitions)
    {
        GridWorld world = _context.World;
        var traversal = new GridTraversalState(world, GridTraversalPaddingMode.MaxCellEdge);
        for (int i = 0; i < _coveredVoxels.Count; i++)
        {
            Voxel voxel = _coveredVoxels[i];
            Fixed64 cellEdge = traversal.GetCellEdge(voxel);

            if (!GridTraversal.IsWorldPositionInPaddedBounds(queryMin, queryMax, cellEdge, voxel.WorldPosition)
                || !voxel.TryGetPartition(out PhysicsMixedPartition? partition)
                || partition!.IsEmpty)
            {
                continue;
            }

            partitions.Add(partition);
        }
    }

    private void Partition3DVoxel(
        LSCollider collider,
        SwiftList<WorldVoxelIndex> coordinates,
        Voxel voxel,
        PhysicsMobilityType kind)
    {
        PhysicsMixedPartition partition = GetOrCreatePartition(voxel);
        coordinates.Add(voxel.WorldIndex);
        Add3DObject(partition, collider.Id, kind);
        // Duplicate additions leave membership unchanged, including its awake
        // bit. Mixed refresh remains responsible for synchronizing that bit.
        if (kind == PhysicsMobilityType.Dynamic)
            partition.SetDynamic3DObjectAwake(collider.Id, collider.Body!.IsAwakeForCollision);
    }

    private void TryPartition2DMixedVoxel(
        LSCollider2D collider,
        SwiftList<WorldVoxelIndex> coordinates,
        Voxel voxel,
        PhysicsMobilityType kind)
    {
        if (!_nextCoveredCoordinates.Contains(voxel.WorldIndex))
            return;

        PhysicsMixedPartition partition = GetOrCreatePartition(voxel);
        coordinates.Add(voxel.WorldIndex);
        Add2DObject(partition, collider.Id, kind);
        if (kind == PhysicsMobilityType.Dynamic)
            partition.SetDynamic2DObjectAwake(collider.Id, collider.Body!.IsAwakeForCollision);
    }

    private PhysicsMixedPartition GetOrCreatePartition(Voxel voxel)
    {
        if (voxel.IsPartioned && voxel.TryGetPartition(out PhysicsMixedPartition? partition))
            return partition!;

        partition = RentPartition();
        ChronicleGuard.ThrowIfTrue(
            !voxel.TryAddPartition(partition),
            nameof(GravitasMixedCollisionService),
            "Unable to attach mixed physics partition to voxel.");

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
            "Unable to detach retained mixed physics partition from its voxel during reset.");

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
