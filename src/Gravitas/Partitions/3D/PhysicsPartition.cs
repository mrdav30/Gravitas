//=======================================================================
// PhysicsPartition.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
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
public class PhysicsPartition : IVoxelPartition, IRetainedPhysicsPartition<GravitasCollisionService>
{
    private GravitasCollisionService? _owner;
    private long _emptySinceFrame = -1;
    private int _retainedIndex = -1;

    /// <summary>Gets or sets the world voxel occupied by this partition.</summary>
    public WorldVoxelIndex WorldIndex { get; set; }

    /// <summary>Gets or sets whether this partition is attached to a voxel.</summary>
    public bool IsPartitioned { get; set; }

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
    public GravitasCollisionService Owner
    {
        get
        {
            ChronicleGuard.ThrowIfTrue(
                _owner == null,
                nameof(PhysicsPartition),
                "PhysicsPartition is missing its owner collision service.");
            return _owner!;
        }
    }

    /// <summary>Creates an inactive 3D physics partition.</summary>
    public PhysicsPartition()
    {
        ActivationId = -1;
    }

    /// <summary>Attaches this partition to a voxel.</summary>
    /// <param name="voxel">Grid voxel associated with this partition.</param>
    /// <exception cref="System.InvalidOperationException">PhysicsPartition is missing its owner collision service.</exception>
    public void OnAddToVoxel(Voxel voxel)
    {
        ChronicleGuard.ThrowIfTrue(_owner == null, nameof(PhysicsPartition), "PhysicsPartition is missing its owner collision service.");
        WorldIndex = voxel.WorldIndex;
        IsPartitioned = true;
    }

    internal void Distribute(
        SwiftList<int> dynamicIds,
        SwiftList<int> staticIds)
    {
        int dynamicCount = ContainedDynamicObjects?.Count ?? 0;
        int awakeDynamicCount = ContainedAwakeDynamicObjects?.Count ?? 0;
        if (ContainedDynamicObjects == null || dynamicCount == 0 || ContainedAwakeDynamicObjects == null || awakeDynamicCount == 0)
            return;

        dynamicIds.FastClear();
        CopyIds(ContainedDynamicObjects, dynamicIds);
        CopyStaticStyleColliderIds(staticIds);

        // Sleeping bodies stay query-visible in dynamic membership, while awake membership gates partition work.
        // Once an active partition is selected, all local dynamic links are emitted so the discrete
        // island builder can wake and solve connected bodies in a stable graph instead of a flat pair pass.
        for (int j = 0; j < dynamicIds.Count; j++)
        {
            int id1 = dynamicIds[j];
            for (int k = j + 1; k < dynamicIds.Count; k++)
                ProcessPair(id1, dynamicIds[k]);

            for (int k = 0; k < staticIds.Count; k++)
            {
                int id2 = staticIds[k];
                ProcessPair(id1, id2);
            }
        }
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

    private void ProcessPair(int id1, int id2)
    {
        GravitasCollisionService owner = Owner;
        CollisionPair? pair = owner.Context.Physics.GetCollisionPair(id1, id2);

        //Ensures collision pairs are not run twice
        if (pair == null || pair.PartitionVersion == owner.Version)
            return;

        pair.PartitionVersion = owner.Version;
        pair.UpdateCollisionDeferred();
    }

    /// <summary>Adds a dynamic collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddDynamicObject(int item)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedDynamicObjects ??= new();
        if (!ContainedDynamicObjects.TryAddUnique(item))
            return;

        MarkOccupied(item);
        SetDynamicObjectAwake(item, IsDynamicObjectAwake(item));

        if (ContainedDynamicObjects.Count == 1)
            ActivationId = Owner.ActivatePartition(this);
    }

    /// <summary>Adds a static collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddStaticObject(int item)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedStaticObjects ??= new();
        if (ContainedStaticObjects.TryAddUnique(item))
            MarkOccupied(item);
    }

    /// <summary>Adds a kinematic collider ID to this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void AddKinematicObject(int item)
    {
        ChronicleGuard.ThrowIfNegative(item, nameof(item));
        ContainedKinematicObjects ??= new();
        if (ContainedKinematicObjects.TryAddUnique(item))
            MarkOccupied(item);
    }

    /// <summary>Removes a dynamic collider ID from this partition.</summary>
    /// <param name="item">Context-local collider ID.</param>
    public void RemoveDynamicObject(int item)
    {
        if (ContainedDynamicObjects?.Remove(item) != true)
        {
            GravitasLogger.DebugChannel.Info($"Dynamic item not removed - {item}");
            return;
        }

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
        if (ContainedDynamicObjects?.Contains(item) != true)
            return;

        if (awake)
        {
            ContainedAwakeDynamicObjects ??= new();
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
    public void OnRemoveFromVoxel(Voxel voxel)
    {
        Owner.ReleasePartition(this);
    }

    internal void SetOwner(GravitasCollisionService owner)
    {
        ChronicleGuard.ThrowIfNull(owner, nameof(owner));
        ChronicleGuard.ThrowIfArgument(
            _owner != null && !ReferenceEquals(_owner, owner),
            nameof(owner),
            "PhysicsPartition is already owned by a different collision service.");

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
        IsPartitioned = false;
        _emptySinceFrame = -1;
        _retainedIndex = -1;
        EmptyIndex = -1;
    }

    private void ClearMemberships()
    {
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
        if (_retainedIndex >= 0)
            _owner!.RemovePlanarMembership(id);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkOccupied(int id)
    {
        if (_retainedIndex >= 0)
            _owner!.AddPlanarMembership(id);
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

    /// <summary>
    /// Sets the parent index for the current voxel in the world.
    /// </summary>
    /// <param name="parentIndex">The index to assign as the parent of the current voxel.</param>
    public void SetParentIndex(WorldVoxelIndex parentIndex) => WorldIndex = parentIndex;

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
