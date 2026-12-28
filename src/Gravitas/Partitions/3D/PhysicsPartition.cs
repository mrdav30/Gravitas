//=======================================================================
// PhysicsPartition.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Stores the 3D collider IDs assigned to one GridForge voxel.
/// </summary>
/// <remarks>Use an attached partition only until its voxel releases it. Direct role edits affect
/// projected-circle queries at the collider's current X/Z bounds. Remove manually added entries
/// before retiring a collider if a later registration must not inherit its numeric ID membership.</remarks>
public sealed class PhysicsPartition : VoxelPartition, IRetainedPhysicsPartition<GravitasCollisionService>
{
    private GravitasCollisionService? _owner;
    private long _emptySinceFrame = -1;
    private int _retainedIndex = -1;

    /// <summary>
    /// Stores context-local dynamic body IDs.
    /// </summary>
    internal SwiftSortedList<int>? ContainedDynamicObjects;

    /// <summary>
    /// Stores the subset of dynamic collider IDs whose bodies can currently drive collision work.
    /// </summary>
    internal SwiftHashSet<int>? ContainedAwakeDynamicObjects;

    /// <summary>Stores context-local kinematic collider IDs.</summary>
    internal SwiftSortedList<int>? ContainedKinematicObjects;

    /// <summary>Stores context-local static collider IDs.</summary>
    internal SwiftSortedList<int>? ContainedStaticObjects;

    /// <summary>Gets the active-partition slot, or <c>-1</c> when inactive.</summary>
    /// <value>The current activation ID, or -1 while inactive.</value>
    public int ActivationId { get; private set; }

    /// <summary>Gets whether this partition has an active-partition slot.</summary>
    /// <value>True while the partition has an activation ID.</value>
    public bool IsAllocated => ActivationId != -1;

    /// <summary>Gets the number of dynamic collider IDs, including sleeping bodies.</summary>
    public int DynamicObjectCount => ContainedDynamicObjects?.Count ?? 0;

    /// <summary>Gets the number of kinematic collider IDs.</summary>
    public int KinematicObjectCount => ContainedKinematicObjects?.Count ?? 0;

    /// <summary>Gets the number of static collider IDs.</summary>
    public int StaticObjectCount => ContainedStaticObjects?.Count ?? 0;

    internal bool IsEmpty => DynamicObjectCount == 0 && KinematicObjectCount == 0 && StaticObjectCount == 0;

    internal long EmptySinceFrame => _emptySinceFrame;

    internal int RetainedIndex => _retainedIndex;

    internal int EmptyIndex { get; set; } = -1;

    /// <summary>
    /// Gets the number of awake dynamic IDs currently in this partition.
    /// </summary>
    public int AwakeDynamicObjectCount => ContainedAwakeDynamicObjects?.Count ?? 0;

    /// <summary>Gets the collision service that owns this partition.</summary>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition is missing its owner collision service.</exception>
    public GravitasCollisionService Owner => RequireOwner();

    /// <summary>Creates an inactive 3D physics partition.</summary>
    public PhysicsPartition()
    {
        ActivationId = -1;
    }

    /// <summary>Verifies that the collision service owns this partition before accepting the attachment.</summary>
    /// <param name="voxel">Grid voxel associated with this partition.</param>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition is missing its owner collision service.</exception>
    protected override void OnAddToVoxel(Voxel voxel) => RequireOwner().InvalidateDistributionOrder();

    internal bool TryDistribute(
        ref PhysicsPartition? covered,
        PhysicsPartition? row,
        SwiftList<int> newDynamicIds,
        SwiftList<int> staticIds)
    {
        if (DynamicObjectCount == 0 || AwakeDynamicObjectCount == 0)
            return false;

        // Awake membership gates work, but every dynamic member participates. Deferred updates
        // can wake sleepers without changing dynamic membership, bounds or filters in this pass.
        ReadOnlySpan<int> current = ContainedDynamicObjects!.AsReadOnlySpan();
        if (AlreadyDistributed(current, ref covered, row, newDynamicIds))
            return true;

        if (newDynamicIds.Count > 0 && current.Length > 1 && AllDynamicsIgnoreGroup(current))
            newDynamicIds.FastClear();

        CopyStaticStyleColliderIds(staticIds);
        DistributePairs(current, newDynamicIds.AsReadOnlySpan(), staticIds.AsReadOnlySpan());
        return true;
    }

    private bool AlreadyDistributed(
        ReadOnlySpan<int> current,
        ref PhysicsPartition? covered,
        PhysicsPartition? row,
        SwiftList<int> newDynamicIds)
    {
        SwiftSortedList<int>? coveredDynamicIds = covered?.ContainedDynamicObjects;
        newDynamicIds.FastClear();
        if (coveredDynamicIds == null || !current.SequenceEqual(coveredDynamicIds.AsReadOnlySpan()))
        {
            newDynamicIds.EnsureCapacity(current.Length);
            foreach (int id in current)
            {
                if (coveredDynamicIds == null || !coveredDynamicIds.Contains(id))
                    newDynamicIds.Add(id);
            }
        }

        // Advance the adjacent hint independently of the row hint. To skip the
        // whole voxel, one earlier voxel must cover all three roles together.
        // Combining the lists from different voxels could hide a first contact.
        if (newDynamicIds.Count != 0)
            covered = this;
        else if (StaticTargetsCoveredBy(covered!))
            return true;

        if (row != null && IsCovered(current, row.ContainedDynamicObjects!))
        {
            if (StaticTargetsCoveredBy(row))
                return true;
            newDynamicIds.FastClear();
        }

        return false;
    }

    private void DistributePairs(
        ReadOnlySpan<int> current,
        ReadOnlySpan<int> remaining,
        ReadOnlySpan<int> staticIds)
    {
        GravitasCollisionService owner = Owner;

        // A new source needs every later partner. A covered source only needs later new IDs.
        // Both lists are sorted, so the first visit to each pair stays in the original order.
        for (int j = 0; j < current.Length; j++)
        {
            int id1 = current[j];
            ReadOnlySpan<int> partners = remaining;
            if (!remaining.IsEmpty && remaining[0] == id1)
            {
                remaining = remaining.Slice(1);
                partners = current.Slice(j + 1);
            }

            if (partners.IsEmpty && staticIds.IsEmpty)
                continue;
            if (!owner.Context.Physics.TryGetColliderById(id1, out LSCollider? source))
                continue;

            // Keep a separating partner eligible regardless of which end owns it.
            int? retained = source!.SingleCollisionPartnerId;
            foreach (int id2 in partners)
                ProcessPair(owner, source!, retained, id2);

            foreach (int id2 in staticIds)
                ProcessPair(owner, source!, retained, id2);
        }
    }

    private bool AllDynamicsIgnoreGroup(ReadOnlySpan<int> current)
    {
        // The layer union can only grow and the common exclusions can only
        // shrink. Fall back to pair checks as soon as the proof fails.
        GravitasPhysicsService physics = Owner.Context.Physics;
        int layers = 0;
        int ignored = -1;
        foreach (int id in current)
        {
            if (!physics.TryGetColliderById(id, out var collider))
                return false;
            layers |= collider!.Layer.MaskBit;
            ignored &= collider.IgnoredCollisionLayers.Bits;
            if ((layers & ignored) != layers)
                return false;
        }
        return true;
    }

    private bool StaticTargetsCoveredBy(PhysicsPartition prior) =>
        RoleCovered(ContainedKinematicObjects, prior.ContainedKinematicObjects)
        && RoleCovered(ContainedStaticObjects, prior.ContainedStaticObjects);

    private static bool RoleCovered(SwiftSortedList<int>? current, SwiftSortedList<int>? prior) =>
        current == null || current.Count == 0 || (prior != null && IsCovered(current.AsReadOnlySpan(), prior));

    private static bool IsCovered(ReadOnlySpan<int> current, SwiftSortedList<int> prior)
    {
        if (current.Length >= prior.Count)
            return current.SequenceEqual(prior.AsReadOnlySpan());

        foreach (int id in current)
            if (!prior.Contains(id))
                return false;

        return true;
    }

    /// <summary>Clears and fills caller-owned storage with all collider IDs in ascending order.</summary>
    /// <param name="destination">Caller-owned list cleared before IDs are copied in ascending order.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="destination"/> is null.</exception>
    public void CopyAllColliderIds(SwiftList<int> destination)
    {
        ChronicleGuard.ThrowIfNull(destination, nameof(destination));
        destination.FastClear();
        CopyIds(ContainedDynamicObjects, destination);
        CopyIds(ContainedKinematicObjects, destination);
        CopyIds(ContainedStaticObjects, destination);
        destination.SortInPlace();
    }

    internal void CopyStaticStyleColliderIds(SwiftList<int> destination)
    {
        destination.FastClear();
        CopyIds(ContainedKinematicObjects, destination);
        CopyIds(ContainedStaticObjects, destination);
        destination.SortInPlace();
    }

    private static void CopyIds(SwiftSortedList<int>? source, SwiftList<int> destination)
    {
        if (source == null)
            return;

        destination.AddRange(source.AsReadOnlySpan());
    }

    private static void ProcessPair(GravitasCollisionService owner, LSCollider source, int? retained, int id2)
    {
        // Distribution defers response. New pairs must overlap and their
        // bounds cannot separate before this source finishes its row.
        GravitasPhysicsService physics = owner.Context.Physics;
        if (retained.HasValue && retained.Value != id2
            && (!physics.TryGetColliderById(id2, out LSCollider? target)
                || !CollisionPair.BoundsOverlapInclusive(source, target!)))
            return;

        CollisionPair? pair = physics.GetCollisionPair(source.Id, id2);
        if (pair == null || pair.PartitionVersion == owner.Version)
            return;

        pair.PartitionVersion = owner.Version;
        pair.UpdateCollisionDeferred();
    }

    /// <summary>Adds a dynamic collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddDynamicObject(int item) => AddDynamicObject(item, awake: null);

    // Direct duplicate adds preserve the current awake bit. A service refresh
    // supplies the body's authoritative state even for surviving memberships.
    // Awake IDs are a subset of the members, so equal counts prove that
    // every surviving ID is already awake.
    internal void AddDynamicObject(int item, bool? awake)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedDynamicObjects ??= new();
        // Keep ascending appends constant-time. Probe existing IDs directly
        // only when membership also proves the requested awake state.
        ReadOnlySpan<int> ids = ContainedDynamicObjects.AsReadOnlySpan();
        if (!ids.IsEmpty && item <= ids[ids.Length - 1] && awake == true
            && AwakeDynamicObjectCount == ids.Length && ids.BinarySearch(item) >= 0)
            return;

        if (ContainedDynamicObjects.TryAddUnique(item))
        {
            MarkOccupied(item);
            SetMemberAwake(item, awake ?? IsDynamicObjectAwake(item));
            if (ContainedDynamicObjects.Count == 1)
                ActivationId = Owner.ActivatePartition(this);
        }
        else if (awake.HasValue)
        {
            SetMemberAwake(item, awake.Value);
        }
    }

    /// <summary>Adds a static collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddStaticObject(int item)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedStaticObjects ??= new();
        if (ContainedStaticObjects.TryAddUnique(item))
        {
            _owner?.AdjustStaticStyleMemberships(1);
            MarkOccupied(item);
        }
    }

    /// <summary>Adds a kinematic collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddKinematicObject(int item)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedKinematicObjects ??= new();
        if (ContainedKinematicObjects.TryAddUnique(item))
        {
            _owner?.AdjustStaticStyleMemberships(1);
            MarkOccupied(item);
        }
    }

    /// <summary>Removes a dynamic collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveDynamicObject(int item)
    {
        // Ordered drains can run in either direction. Search only for interior or absent IDs.
        ReadOnlySpan<int> ids = ContainedDynamicObjects == null ? default : ContainedDynamicObjects.AsReadOnlySpan();
        int index = ids.IsEmpty ? -1
            : ids[0] == item ? 0
            : ids[ids.Length - 1] == item ? ids.Length - 1
            : ids.BinarySearch(item);
        if (index < 0)
        {
            GravitasLogger.DebugChannel.Info($"Dynamic item not removed - {item}");
            return;
        }

        ContainedDynamicObjects!.RemoveAt(index);

        MembershipRemoved(item);
        ContainedAwakeDynamicObjects?.Remove(item);

        if (ContainedDynamicObjects.Count > 0)
            return;

        // If there are no more dynamic objects, we can deactivate the partition to save on future checks until it's needed again.
        Owner.DeactivatePartition(ActivationId);
        ActivationId = -1;
        MarkEmptyIfUnoccupied();
    }

    /// <summary>Removes a static collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveStaticObject(int item)
    {
        if (ContainedStaticObjects?.Remove(item) != true)
        {
            GravitasLogger.DebugChannel.Info($"Static item not removed - {item}");
            return;
        }

        _owner?.AdjustStaticStyleMemberships(-1);
        MembershipRemoved(item);
        MarkEmptyIfUnoccupied();
    }

    /// <summary>Removes a kinematic collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveKinematicObject(int item)
    {
        if (ContainedKinematicObjects?.Remove(item) != true)
        {
            GravitasLogger.DebugChannel.Info($"Kinematic item not removed - {item}");
            return;
        }

        _owner?.AdjustStaticStyleMemberships(-1);
        MembershipRemoved(item);
        MarkEmptyIfUnoccupied();
    }

    /// <summary>
    /// Returns true when the supplied dynamic collider ID is marked awake in this partition.
    /// </summary>
    /// <param name="item">Context-local collider ID.</param>
    /// <returns>True when the collider ID belongs to the awake dynamic set.</returns>
    public bool ContainsAwakeDynamicObject(int item) => ContainedAwakeDynamicObjects?.Contains(item) == true;

    /// <summary>
    /// Updates the awake dynamic subset for a collider already present in dynamic membership.
    /// </summary>
    /// <param name="item">Context-local collider ID.</param>
    /// <param name="awake">Whether the dynamic member should participate in awake traversal.</param>
    public void SetDynamicObjectAwake(int item, bool awake)
    {
        if (ContainedDynamicObjects?.Contains(item) == true)
        {
            if (_retainedIndex >= 0)
                _owner!.InvalidatePartitionPublication(item);
            SetMemberAwake(item, awake);
        }
    }

    // Spatial neighbors can share the same low ID bits. Rotate the golden-ratio
    // product so those strides spread across power-of-two buckets. The 12-bit
    // rotation kept both consecutive and strided removals cheap. This set only
    // gates work. The sorted member list still defines traversal order.
    private sealed class AwakeIdComparer : IEqualityComparer<int>
    {
        public static readonly AwakeIdComparer Instance = new();

        public bool Equals(int x, int y) => x == y;

        public int GetHashCode(int id)
        {
            uint hash = unchecked((uint)id * 0x9E3779B9u);
            return unchecked((int)((hash >> 12) | (hash << 20)));
        }
    }

    private void SetMemberAwake(int item, bool awake)
    {
        if (awake)
        {
            ContainedAwakeDynamicObjects ??= new(AwakeIdComparer.Instance);
            ContainedAwakeDynamicObjects.Add(item);
            return;
        }

        ContainedAwakeDynamicObjects?.Remove(item);
    }

    private bool IsDynamicObjectAwake(int item)
    {
        if (!Owner.Context.Physics.TryGetColliderById(item, out Gravitas.Colliders.LSCollider? collider))
            return true;

        SolidBody? body = collider!.Body;
        return body == null || body.IsAwakeForCollision;
    }

    /// <summary>Releases this partition when it is removed from a voxel.</summary>
    /// <param name="voxel">Grid voxel associated with this partition.</param>
    protected override void OnRemoveFromVoxel(Voxel voxel)
    {
        Owner.ReleasePartition(this);
    }

    private GravitasCollisionService RequireOwner()
    {
        ChronicleGuard.ThrowIfTrue(
            _owner == null,
            nameof(PhysicsPartition),
            "PhysicsPartition is missing its owner collision service.");
        return _owner!;
    }

    internal void SetOwner(GravitasCollisionService owner)
    {
        ChronicleGuard.ThrowIfNull(owner, nameof(owner));
        ChronicleGuard.ThrowIfArgument(
            _owner != null && !ReferenceEquals(_owner, owner),
            nameof(owner),
            "PhysicsPartition is already owned by a different collision service.");

        if (_owner == null)
            owner.AdjustStaticStyleMemberships((long)StaticObjectCount + KinematicObjectCount);
        _owner = owner;
    }

    internal bool IsOwnedBy(GravitasCollisionService owner) => ReferenceEquals(_owner, owner);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void SetRetainedIndex(int index)
    {
        ChronicleGuard.ThrowIfNegative(index, nameof(index));
        _retainedIndex = index;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearRetainedIndex() => _retainedIndex = -1;

    internal void ResetRetainedMembership()
    {
        RemoveRetainedPlanarMemberships();
        ClearMemberships();
        ActivationId = -1;
        MarkEmpty(_owner?.Context.FrameCount ?? 0);
    }

    internal void ResetForPool()
    {
        ClearMemberships();

        if (ActivationId != -1)
            Owner.DeactivatePartition(ActivationId);

        _owner = null;
        ActivationId = -1;
        _emptySinceFrame = -1;
        _retainedIndex = -1;
        EmptyIndex = -1;
    }

    private void ClearMemberships()
    {
        _owner?.AdjustStaticStyleMemberships(-(long)StaticObjectCount - KinematicObjectCount);
        ContainedDynamicObjects?.Clear();
        ContainedKinematicObjects?.Clear();
        ContainedStaticObjects?.Clear();
        ContainedAwakeDynamicObjects?.Clear();
    }

    internal void RemoveRetainedPlanarMemberships()
    {
        if (_retainedIndex < 0)
            return;
        RemoveRole(ContainedDynamicObjects);
        RemoveRole(ContainedKinematicObjects);
        RemoveRole(ContainedStaticObjects);
    }

    private void RemoveRole(SwiftSortedList<int>? ids)
    {
        if (ids != null)
            foreach (int id in ids.AsReadOnlySpan())
                _owner!.RemovePlanarMembership(id);
    }

    private void MembershipRemoved(int id)
    {
        _owner?.InvalidateDistributionOrder();
        if (_retainedIndex >= 0)
            _owner!.RemovePlanarMembership(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkOccupied(int id)
    {
        _owner?.InvalidateDistributionOrder();
        if (_retainedIndex >= 0)
            _owner!.AddPlanarMembership(id);
        _emptySinceFrame = -1;
        if (EmptyIndex >= 0)
            _owner!.RefreshRetainedPartitionEligibility(this);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkEmptyIfUnoccupied()
    {
        if (IsEmpty)
            MarkEmpty(Owner.Context.FrameCount);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkEmpty(long frame)
    {
        _emptySinceFrame = frame;
        _owner?.RefreshRetainedPartitionEligibility(this);
    }

    int IRetainedPhysicsPartition<GravitasCollisionService>.RetainedIndex => RetainedIndex;

    int IRetainedPhysicsPartition<GravitasCollisionService>.EmptyIndex
    {
        get => EmptyIndex;
        set => EmptyIndex = value;
    }

    bool IRetainedPhysicsPartition<GravitasCollisionService>.IsEmpty => IsEmpty;

    long IRetainedPhysicsPartition<GravitasCollisionService>.EmptySinceFrame => EmptySinceFrame;

    bool IRetainedPhysicsPartition<GravitasCollisionService>.IsOwnedBy(GravitasCollisionService owner) => IsOwnedBy(owner);

    void IRetainedPhysicsPartition<GravitasCollisionService>.SetRetainedIndex(int index) => SetRetainedIndex(index);

    void IRetainedPhysicsPartition<GravitasCollisionService>.ClearRetainedIndex() => ClearRetainedIndex();
}
