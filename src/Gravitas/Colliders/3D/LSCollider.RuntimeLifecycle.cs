//=======================================================================
// LSCollider.RuntimeLifecycle.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <content>Manages runtime binding, pair bookkeeping, compound part ownership, and deactivation.</content>
public abstract partial class LSCollider
{
    /// <summary>Records the current bounds and partition role for broad-phase refresh checks.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void SetPreviousGridBounds() =>
        _partitionState.SetPreviousGridBounds(BoundsMin, BoundsMax, Context.Collisions.ResolvePartitionKind(this));

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool TryGetCollisionPair(int otherId, out CollisionPair? collisionPair) =>
        _pairState.TryGetCollisionPair(otherId, out collisionPair);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool TryAddCollisionPair(int otherId, CollisionPair collisionPair) =>
        _pairState.TryAddCollisionPair(otherId, collisionPair, Context.Physics.PairStorage);

    internal bool TryRemoveCollisionPair(int otherId) =>
        _pairState.TryRemoveCollisionPair(otherId, out _);

    internal bool TryAddCollisionPairHolder(int otherId) =>
        _pairState.TryAddCollisionPairHolder(otherId, Context.Physics.PairStorage);

    internal bool TryRemoveCollisionPairHolder(int otherId) => _pairState.TryRemoveCollisionPairHolder(otherId);

    internal void ClearCollisionPairState()
    {
        _pairState.Clear();
    }

    internal void ClearRuntimeRelationships()
    {
        ClearChildParentReferences();
        ClearParent();
    }

    /// <summary>Unregisters this collider, or deactivates its owning body.</summary>
    public void Deactivate()
    {
        ThrowIfCompoundPartLifecycle(nameof(Deactivate));
        GravitasWorldContext? context = _context;
        context?.ThrowIfDispatchingColliderAttachments();
        if (_deactivationInProgress)
            return;
        if (_body != null)
        {
            _body.Deactivate();
            return;
        }

        var registration = new ColliderLifetimeToken(this);
        SwiftList<Exception>? notificationExceptions = DeactivateRuntimeRegistration();
        if (registration.IsCurrentLifetime)
            context?.Physics.Attachments.RetireForCollider(this, notificationExceptions);
        else
            CollisionNotificationExceptions.ThrowFirst(notificationExceptions);
    }

    internal SwiftList<Exception>? DeactivateRuntimeRegistration()
    {
        _deactivationInProgress = true;
        try
        {
            var registration = new ColliderLifetimeToken(this);
            SwiftList<Exception>? notificationExceptions = _id >= 0
                ? Context.Physics.DessimilateCollider(this) : null;

            if (registration.IsCurrentLifetime)
            {
                _active = false;
                ClearBindingState();
            }
            return notificationExceptions;
        }
        finally
        {
            _deactivationInProgress = false;
        }
    }

    private void ClearBindingState()
    {
        _body = null;
        _agent = null;
        _context = null;
        _preparedContext = null;
    }

    private void ClearChildParentReferences()
    {
        SwiftHashSet<ulong>? children = _hierarchyState.Children;
        if (children == null)
            return;

        foreach (ulong childPackedKey in children)
        {
            ColliderHierarchyKey childKey = ColliderHierarchyKey.FromPacked(childPackedKey);
            if (((IColliderHierarchyNode)this).TryGetHierarchyColliderByKey(childKey, out IColliderHierarchyNode? child))
                child!.ClearParentReference();
        }

        _hierarchyState.ClearChildren();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void BindContext(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        ChronicleGuard.ThrowIfArgument(
            _context != null && !ReferenceEquals(_context, context),
            nameof(context),
            "Collider is already bound to a different GravitasWorldContext.");
        _context = context;
    }

    internal void ReserveCompoundPart(
        LSCompoundCollider owner,
        FixedQuaternion localRotation,
        Vector3d localScale)
    {
        ChronicleGuard.ThrowIfNull(owner, nameof(owner));
        ChronicleGuard.ThrowIfArgument(
            HasHostBinding,
            nameof(owner),
            "Compound collider parts cannot be initialized as standalone colliders.");
        ChronicleGuard.ThrowIfArgument(
            _compoundOwner != null && !ReferenceEquals(_compoundOwner, owner),
            nameof(owner),
            "Compound collider part is already owned by another compound collider.");

        _compoundOwner = owner;
        _compoundLocalRotation = localRotation;
        _compoundLocalScale = localScale;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void ThrowIfCompoundPartLifecycle(string operation)
    {
        ChronicleGuard.ThrowIfTrue(
            _compoundOwner != null,
            operation,
            "Compound collider parts are geometry owned by LSCompoundCollider and cannot run standalone lifecycle operations.");
    }

    private void SetTrigger(bool value)
    {
        if (_isTrigger == value)
            return;

        if (value)
            ThrowIfCannotEnableTrigger(nameof(IsTrigger));

        _isTrigger = value;
        if (this is LSMeshCollider mesh) mesh.StaticSurface?.Invalidate(changed: mesh);
        _context?.Physics.InvalidateGroundFilters();
    }

    private void ThrowIfCannotEnableTrigger(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _body != null,
            operation,
            "Trigger colliders must be initialized without a SolidBody. Use InitializeWithNoBody for trigger volumes.");
        ChronicleGuard.ThrowIfArgument(
            _compoundOwner != null,
            operation,
            "Compound collider parts are not trigger identities. Set IsTrigger on the owning compound collider.");
    }

    private void ThrowIfTriggerWouldAttachToBody(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _isTrigger,
            operation,
            "Trigger colliders must be initialized without a SolidBody. Use InitializeWithNoBody for trigger volumes.");
    }

    private void ThrowIfLoadedTriggerHasBody(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _isTrigger && _body != null,
            operation,
            "Loaded trigger state is invalid for a collider attached to a SolidBody.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool TryGetBoundContext(out GravitasWorldContext? context)
    {
        context = _context;
        return context != null;
    }
}
