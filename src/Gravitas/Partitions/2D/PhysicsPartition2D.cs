//=======================================================================
// PhysicsPartition2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Stores the pure 2D collider IDs assigned to one GridForge scan cell.
/// </summary>
public sealed class PhysicsPartition2D : ScanCellPartition, IRetainedPhysicsPartition<GravitasCollision2DService>
{
    private GravitasCollision2DService? _owner;
    private long _emptySinceFrame = -1;
    private int _retainedIndex = -1;

    /// <summary>Creates an inactive 2D physics partition.</summary>
    public PhysicsPartition2D()
    {
        ActivationId = -1;
    }

    /// <summary>Stores unique context-local dynamic collider IDs in ascending order.</summary>
    internal SwiftSortedList<int>? ContainedDynamicObjects;

    /// <summary>Stores the awake subset of the dynamic collider IDs.</summary>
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

    /// <summary>Gets the number of awake dynamic IDs in this partition.</summary>
    public int AwakeDynamicObjectCount => ContainedAwakeDynamicObjects?.Count ?? 0;

    /// <summary>Gets the collision service that owns this partition.</summary>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition2D is missing its owner collision service.</exception>
    public GravitasCollision2DService Owner => RequireOwner();

    /// <summary>Verifies that the collision service owns this partition before accepting the attachment.</summary>
    /// <param name="cell">Grid scan cell associated with this partition.</param>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition2D is missing its owner collision service.</exception>
    protected override void OnAddToScanCell(ScanCell cell) => RequireOwner();

    internal bool HasPlanarCallbacks() =>
        HasCallbacks(ContainedDynamicObjects)
        || HasCallbacks(ContainedKinematicObjects)
        || HasCallbacks(ContainedStaticObjects);

    private bool HasCallbacks(SwiftSortedList<int>? members)
    {
        if (members == null)
            return false;

        foreach (int id in members.AsReadOnlySpan())
            if (Owner.Context.Physics2D.TryGetColliderById(id, out var collider) && collider!.HasPlanarCallbacks)
                return true;
        return false;
    }

    internal void CollectCandidates(SwiftList<PartitionCandidate2D> candidates, SwiftList<int> staticIds,
        SwiftList<LSCollider2D> members, bool checkBounds)
    {
        // Keep role and ID order. Each source visits later dynamics, then
        // all static-style targets. Only IDs survive into live dispatch.
        members.Clear();
        AppendMembers(ContainedDynamicObjects!.AsReadOnlySpan(), members);
        int sources = members.Count;
        CopyStaticStyleColliderIds(staticIds);
        AppendMembers(staticIds.AsReadOnlySpan(), members);

        var ordered = members.AsReadOnlySpan();
        for (int i = 0; i < sources; i++)
        {
            var first = ordered[i];
            foreach (var second in ordered.Slice(i + 1))
                if (!checkBounds || CollisionDetection2D.BoundsOverlap(first, second))
                    Nominate(first, second, candidates);
        }
    }

    private void AppendMembers(ReadOnlySpan<int> ids, SwiftList<LSCollider2D> members)
    {
        var physics = Owner.Context.Physics2D;
        foreach (int id in ids)
            if (physics.TryGetColliderById(id, out var member))
                members.Add(member!);
    }

    private void Nominate(LSCollider2D first, LSCollider2D second, SwiftList<PartitionCandidate2D> candidates)
    {
        if (first.Coverage.MayShareVoxel(second.Coverage)
            && first.Coverage.TryFirstPlanar(second.Coverage, WorldIndex.GridIndex, out var address)
            && PartitionCandidate.Owns(Owner.Context.World, WorldIndex, address))
            candidates.Add(new(address, first.Id, second.Id));
    }

    internal bool HasAwakeMemberAt(WorldVoxelIndex address)
    {
        if (ContainedAwakeDynamicObjects == null)
            return false;
        foreach (int id in ContainedAwakeDynamicObjects)
            if (Owner.Context.Physics2D.TryGetColliderById(id, out var collider) && collider!.CoversVoxel(address))
                return true;
        return false;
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

    // A service refresh also synchronizes surviving IDs. Direct duplicate
    // adds leave the existing awake state alone.
    internal void AddDynamicObject(int item, bool? awake)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedDynamicObjects ??= new();
        if (ContainedDynamicObjects.TryAddUnique(item))
        {
            MarkOccupied();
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
            MarkOccupied();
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
            MarkOccupied();
        }
    }

    /// <summary>Removes a dynamic collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveDynamicObject(int item)
    {
        if (ContainedDynamicObjects?.Remove(item) != true)
        {
            GravitasLogger.DebugChannel.Info($"2D dynamic item not removed - {item}");
            return;
        }

        ContainedAwakeDynamicObjects?.Remove(item);

        if (ContainedDynamicObjects.Count > 0)
            return;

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
            GravitasLogger.DebugChannel.Info($"2D static item not removed - {item}");
            return;
        }

        _owner?.AdjustStaticStyleMemberships(-1);
        MarkEmptyIfUnoccupied();
    }

    /// <summary>Removes a kinematic collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveKinematicObject(int item)
    {
        if (ContainedKinematicObjects?.Remove(item) != true)
        {
            GravitasLogger.DebugChannel.Info($"2D kinematic item not removed - {item}");
            return;
        }

        _owner?.AdjustStaticStyleMemberships(-1);
        MarkEmptyIfUnoccupied();
    }

    /// <summary>Returns whether a dynamic collider ID is marked awake.</summary>
    /// <param name="item">Context-local collider ID.</param>
    /// <returns>True when the collider ID belongs to the awake dynamic set.</returns>
    public bool ContainsAwakeDynamicObject(int item) => ContainedAwakeDynamicObjects?.Contains(item) == true;

    /// <summary>Updates the awake state for a dynamic collider in this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    /// <param name="awake">Whether the dynamic member should participate in awake traversal.</param>
    public void SetDynamicObjectAwake(int item, bool awake)
    {
        if (ContainedDynamicObjects?.Contains(item) == true)
            SetMemberAwake(item, awake);
    }

    private void SetMemberAwake(int item, bool awake)
    {
        if (awake)
        {
            ContainedAwakeDynamicObjects ??= new();
            // SwiftHashSet can grow before rejecting a duplicate. Refreshing
            // an already awake member must not allocate at that threshold.
            if (!ContainedAwakeDynamicObjects.Contains(item))
                ContainedAwakeDynamicObjects.Add(item);
            return;
        }

        ContainedAwakeDynamicObjects?.Remove(item);
    }

    private bool IsDynamicObjectAwake(int item)
    {
        if (!Owner.Context.Physics2D.TryGetColliderById(item, out LSCollider2D? collider))
            return true;

        SolidBody2D? body = collider!.Body;
        return body == null || body.IsAwakeForCollision;
    }

    /// <summary>Releases this partition when it is removed from a scan cell.</summary>
    /// <param name="cell">Grid scan cell associated with this partition.</param>
    protected override void OnRemoveFromScanCell(ScanCell cell)
    {
        Owner.ReleasePartition(this);
    }

    private GravitasCollision2DService RequireOwner()
    {
        ChronicleGuard.ThrowIfTrue(
            _owner == null,
            nameof(PhysicsPartition2D),
            "PhysicsPartition2D is missing its owner collision service.");
        return _owner!;
    }

    internal void SetOwner(GravitasCollision2DService owner)
    {
        ChronicleGuard.ThrowIfNull(owner, nameof(owner));
        ChronicleGuard.ThrowIfArgument(
            _owner != null && !ReferenceEquals(_owner, owner),
            nameof(owner),
            "PhysicsPartition2D is already owned by a different collision service.");

        if (_owner == null)
            owner.AdjustStaticStyleMemberships((long)StaticObjectCount + KinematicObjectCount);
        _owner = owner;
    }

    internal bool IsOwnedBy(GravitasCollision2DService owner) => ReferenceEquals(_owner, owner);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void SetRetainedIndex(int index)
    {
        ChronicleGuard.ThrowIfNegative(index, nameof(index));
        _retainedIndex = index;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearRetainedIndex() => _retainedIndex = -1;

    private void ClearMemberships()
    {
        _owner?.AdjustStaticStyleMemberships(-(long)StaticObjectCount - KinematicObjectCount);
        ContainedDynamicObjects?.Clear();
        ContainedAwakeDynamicObjects?.Clear();
        ContainedKinematicObjects?.Clear();
        ContainedStaticObjects?.Clear();
    }

    internal void ResetRetainedMembership()
    {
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

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkOccupied()
    {
        _emptySinceFrame = -1;
        _owner?.RefreshRetainedPartitionEligibility(this);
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

    int IRetainedPhysicsPartition<GravitasCollision2DService>.RetainedIndex => RetainedIndex;

    int IRetainedPhysicsPartition<GravitasCollision2DService>.EmptyIndex
    {
        get => EmptyIndex;
        set => EmptyIndex = value;
    }

    bool IRetainedPhysicsPartition<GravitasCollision2DService>.IsEmpty => IsEmpty;

    long IRetainedPhysicsPartition<GravitasCollision2DService>.EmptySinceFrame => EmptySinceFrame;

    bool IRetainedPhysicsPartition<GravitasCollision2DService>.IsOwnedBy(GravitasCollision2DService owner) => IsOwnedBy(owner);

    void IRetainedPhysicsPartition<GravitasCollision2DService>.SetRetainedIndex(int index) => SetRetainedIndex(index);

    void IRetainedPhysicsPartition<GravitasCollision2DService>.ClearRetainedIndex() => ClearRetainedIndex();
}
