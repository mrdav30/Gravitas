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
/// Stores the 3D collider IDs assigned to one GridForge scan cell.
/// </summary>
/// <remarks>Use an attached partition only until its scan cell releases it. Direct role edits affect
/// projected-circle queries at the collider's current X/Z bounds. Remove manually added entries
/// before retiring a collider if a later registration must not inherit its numeric ID membership.</remarks>
public sealed class PhysicsPartition : ScanCellPartition, IRetainedPhysicsPartition<GravitasCollisionService>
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
    /// <param name="cell">Grid scan cell associated with this partition.</param>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition is missing its owner collision service.</exception>
    protected override void OnAddToScanCell(ScanCell cell) => RequireOwner().InvalidateDistributionOrder();

    // A new wake can open an earlier address for a sleeping source.
    // Expand the remaining possibilities once, before publishing that wake.
    internal bool HasDeferredSources { get; private set; }

    internal void CollectCandidates(SwiftList<PartitionCandidate> candidates, SwiftList<int> staticIds,
        SwiftList<LSCollider> members, bool deferred = false)
    {
        HasDeferredSources = !deferred && AwakeDynamicObjectCount == 0;
        if (HasDeferredSources)
            return;

        ReadOnlySpan<int> current = ContainedDynamicObjects!.AsReadOnlySpan();
        // Resolve each live member once, preserving the ID order within each role.
        // Only candidate IDs survive into dispatch. Wakes can reuse this scratch.
        members.Clear();
        AddMembers(current, members);
        int sources = members.Count;
        bool skipDynamics = sources > 1 && sources == current.Length
            && AllDynamicsIgnoreGroup(members.AsReadOnlySpan());
        // Preserve the linear scan for mutually ignored groups. Comparing
        // every sleeper to every awake body could cost more than that scan.
        bool filterSources = !skipDynamics && !deferred && AwakeDynamicObjectCount < current.Length;
        CopyStaticStyleColliderIds(staticIds);
        AddMembers(staticIds.AsReadOnlySpan(), members);
        var ordered = members.AsReadOnlySpan();
        for (int i = 0; i < sources; i++)
        {
            var source = ordered[i];
            if (deferred && ContainsAwakeDynamicObject(source.Id))
                continue;

            WorldVoxelIndex firstAwake = default;
            if (filterSources && !ContainsAwakeDynamicObject(source.Id))
            {
                HasDeferredSources = true;
                if (!TryFirstAwakeVoxel(source, out firstAwake))
                    continue;
            }

            CollectPartners(source, firstAwake, ordered, skipDynamics ? sources : i + 1, sources, candidates);
        }
    }

    private void CollectPartners(LSCollider source, in WorldVoxelIndex firstAwake, ReadOnlySpan<LSCollider> ordered,
        int start, int sources, SwiftList<PartitionCandidate> candidates)
    {
        ulong retained = source.GetCollisionPartnerMask();
        for (int j = start; j < ordered.Length; j++)
        {
            var target = ordered[j];
            // Retained pairs still need separation updates. IDs 64 apart
            // share a bit, so check ownership in both directions on a hit.
            if (CollisionPair.BoundsOverlapInclusive(source, target)
                || ((retained & ColliderPairState<CollisionPair>.PartnerBit(target.Id)) != 0
                    && (source.TryGetCollisionPair(target.Id, out _) || target.TryGetCollisionPair(source.Id, out _))))
                Nominate(source, firstAwake, target, j >= sources, candidates);
        }
    }

    private void AddMembers(ReadOnlySpan<int> ids, SwiftList<LSCollider> members)
    {
        var physics = Owner.Context.Physics;
        foreach (int id in ids)
            if (physics.TryGetColliderById(id, out var member))
                members.Add(member!);
    }

    // A third body can make two sleeping neighbors eligible. Use the
    // earliest physical intersection regardless of awake set iteration order.
    private bool TryFirstAwakeVoxel(LSCollider source, out WorldVoxelIndex first)
    {
        first = default;
        foreach (int id in ContainedAwakeDynamicObjects!)
        {
            if (Owner.Context.Physics.TryGetColliderById(id, out var awake)
                && source.Coverage.MayShareVoxel(awake!.Coverage)
                && source.Coverage.SharedAddresses(awake.Coverage, Owner.Context.World, WorldIndex, out var address)
                && (first.WorldSpawnToken == 0 || WorldVoxelIndexOrdering.Compare3D(address, first) < 0))
                first = address;
        }
        return first.WorldSpawnToken != 0;
    }

    private void Nominate(LSCollider source, in WorldVoxelIndex firstAwake,
        LSCollider target, bool staticStyle, SwiftList<PartitionCandidate> candidates)
    {
        int id = target.Id;
        // An awake source published in every covered cell admits a fully
        // published partner at their first shared voxel. Only that cell
        // nominates the pair. Direct removals invalidate publication.
        if (source.PublishedPartitionAwake == true && target.PublishedPartitionAwake.HasValue
            && source.Coverage.TryFirstBox(target.Coverage, WorldIndex.GridIndex, out var first))
        {
            if (PartitionCandidate.Owns(Owner.Context.World, WorldIndex, first))
                candidates.Add(new(first, source.Id, id, staticStyle));
            return;
        }

        // If this partner also covers the first awake voxel, the pair cannot
        // meet earlier unless another contact wakes a body during distribution.
        if (firstAwake.WorldSpawnToken != 0 && target.CoversVoxel(firstAwake))
            candidates.Add(new(firstAwake, source.Id, id, staticStyle));
        else if (!ContainsAwakeDynamicObject(source.Id) && !ContainsAwakeDynamicObject(id))
            source.Coverage.SharedAddresses(target.Coverage, Owner.Context.World, WorldIndex, out _,
                visits: candidates, pair: new(default, source.Id, id, staticStyle));
        else if (source.Coverage.SharedAddresses(target.Coverage, Owner.Context.World, WorldIndex, out var address))
            candidates.Add(new(address, source.Id, id, staticStyle));
    }

    internal bool HasAwakeMemberAt(WorldVoxelIndex address)
    {
        if (ContainedAwakeDynamicObjects == null)
            return false;
        foreach (int id in ContainedAwakeDynamicObjects)
            if (Owner.Context.Physics.TryGetColliderById(id, out var collider) && collider!.CoversVoxel(address))
                return true;
        return false;
    }

    private static bool AllDynamicsIgnoreGroup(ReadOnlySpan<LSCollider> current)
    {
        // The layer union can only grow and the common exclusions can only
        // shrink. Fall back to pair checks as soon as the proof fails.
        int layers = 0;
        int ignored = -1;
        foreach (var collider in current)
        {
            layers |= collider.Layer.MaskBit;
            ignored &= collider.IgnoredCollisionLayers.Bits;
            if ((layers & ignored) != layers)
                return false;
        }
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

    /// <summary>Releases this partition when it is removed from a scan cell.</summary>
    /// <param name="cell">Grid scan cell associated with this partition.</param>
    protected override void OnRemoveFromScanCell(ScanCell cell)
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
