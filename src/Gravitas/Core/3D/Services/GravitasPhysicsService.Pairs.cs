//=======================================================================
// GravitasPhysicsService.Pairs.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas;

/// <content>Maintains spatial collision pairs, including collider invalidation, response processing, and pooled deactivation.</content>
public sealed partial class GravitasPhysicsService
{
    internal CollisionPair? GetCollisionPair(int id1, int id2)
    {
        if (!TryGetColliderById(id1, out LSCollider? collider1)
            || !TryGetColliderById(id2, out LSCollider? collider2))
        {
            return null;
        }

        if (collider1!.Id > collider2!.Id)
            (collider2, collider1) = (collider1, collider2);

        // Retained pairs still need separation updates when their bounds no longer overlap.
        bool retained = collider1.TryGetCollisionPair(collider2.Id, out CollisionPair? pair)
            || collider2.TryGetCollisionPair(collider1.Id, out pair);
        if (!retained && !CollisionPair.BoundsOverlapInclusive(collider1, collider2))
            return null;

        if (!RequireCollisionPair(collider1, collider2))
            return null;

        if (!retained)
        {
            pair = CreatePair(collider1, collider2);
            pair.ColliderA.TryAddCollisionPair(pair.ColliderB.Id, pair);
            pair.ColliderB.TryAddCollisionPairHolder(pair.ColliderA.Id);
        }

        return pair;
    }

    internal bool RequireCollisionPair(LSCollider collider1, LSCollider collider2)
    {
        return collider1.IsActive && collider2.IsActive
            && !collider1.IsDeactivationInProgress && !collider2.IsDeactivationInProgress
            && collider1.Shape != ColliderType.None && collider2.Shape != ColliderType.None
            && (collider1.Body != null || collider2.Body != null)
            && !IsLayerCollisionDisabled(collider1.Layer, collider2.Layer)
            && ColliderCollisionFilter.AllowsPhysicalPair(collider1, collider2)
            && !_context.Constraints3D.ShouldExcludeLinkedCollision(collider1, collider2)
            && !collider1.IsSibling(collider2);
    }

    internal bool IsLayerCollisionDisabled(PhysicsLayer layer1, PhysicsLayer layer2)
    {
        bool[,] matrix = _context.Settings.CollisionMatrix;
        int layerIndex1 = layer1.Index;
        int layerIndex2 = layer2.Index;
        if (layerIndex1 >= matrix.GetLength(0) || layerIndex2 >= matrix.GetLength(1))
            return false;

        return !matrix[layerIndex1, layerIndex2];
    }

    internal void PoolForDeactivation(CollisionPair pair)
    {
        ChronicleGuard.ThrowIfNull(pair, nameof(pair));
        lock (_activeCollisionPairs)
            _activeCollisionPairs.Enqueue(new CollisionPairLifetimeToken(pair));
    }

    internal void FullDeactivateCollisionPair(CollisionPair pair)
    {
        RemovePairReferences(pair);
        SwiftList<Exception>? notificationExceptions = null;
        DeactivateAndPoolPair(pair, retiringCollider: null, ref notificationExceptions);
    }

    private bool DeactivateAndPoolPair(
        CollisionPair pair, ColliderLifetimeToken? retiringCollider, ref SwiftList<Exception>? notificationExceptions)
    {
        if (!pair.Active)
            return true;

        pair.Deactivate(ref notificationExceptions);
        if (retiringCollider == null)
            CollisionNotificationExceptions.ThrowIfAny(notificationExceptions);
        else if (!retiringCollider.Value.IsRegisteredLifetime)
            return false;

        PoolDeactivatedPair(pair);
        return true;
    }

    private void PoolDeactivatedPair(CollisionPair pair)
    {
        if (_context.Settings.PoolingEnabled && !pair.IsNotificationInProgress)
        {
            pair.ReleaseEndpointsForPooling();
            _cachedCollisionPairs.Push(pair);
        }
    }

    internal void RemovePairReferences(CollisionPair pair)
    {
        pair.ColliderA.TryRemoveCollisionPair(pair.Id2);
        pair.ColliderB.TryRemoveCollisionPairHolder(pair.Id1);
    }

    internal void InvalidatePairsForColliderReconfiguration(
        LSCollider collider,
        ref SwiftList<Exception>? notificationExceptions)
    {
        if (_context.IsDisposed || (collider.CollisionPairCount == 0 && collider.CollisionPairHolderCount == 0))
            return;
        RemovePairsForCollider(collider, _context.CaptureClockLifetime(), ref notificationExceptions);
    }

    private void RemovePairsForCollider(
        LSCollider collider,
        object? reconfigurationLifetime,
        ref SwiftList<Exception>? notificationExceptions)
    {
        var registration = new ColliderLifetimeToken(collider);
        // Accepted reconfiguration callbacks may reset the context or start a
        // nested transaction. Their snapshot must outlive service scratch state.
        SwiftList<CollisionPairLifetimeToken> pending = reconfigurationLifetime == null
            ? _pairsPendingDeactivation
            : new SwiftList<CollisionPairLifetimeToken>();
        int deactivationStart = pending.Count;
        SwiftDictionary<int, CollisionPair>? collisionPairs = collider.CollisionPairs;
        if (collisionPairs != null)
        {
            foreach (var pairEntry in collisionPairs)
                pending.Add(new CollisionPairLifetimeToken(pairEntry.Value));
        }

        SwiftHashSet<int>? collisionPairHolders = collider.CollisionPairHolders;
        if (collisionPairHolders != null)
        {
            foreach (int holderId in collisionPairHolders)
            {
                if (!TryGetColliderById(holderId, out LSCollider? holder))
                    continue;

                if (holder!.TryGetCollisionPair(collider.Id, out CollisionPair? pair))
                    pending.Add(new CollisionPairLifetimeToken(pair!));
            }
        }

        int deactivationEnd = pending.Count;
        try
        {
            for (int i = deactivationStart; i < deactivationEnd; i++)
            {
                CollisionPairLifetimeToken token = pending[i];
                if (!token.IsCurrentLifetime)
                    continue;

                if (reconfigurationLifetime == null)
                {
                    CollisionPair retiringPair = token.Pair;
                    RemovePairReferences(retiringPair);
                    if (!DeactivateAndPoolPair(retiringPair, registration, ref notificationExceptions))
                        return;
                    continue;
                }

                CollisionPair pair = token.Pair;
                if (!pair.Active)
                    continue;

                bool separated = false;
                try
                {
                    RemovePairReferences(pair);
                    pair.Deactivate();
                    separated = true;
                }
                catch (Exception exception)
                {
                    CollisionNotificationExceptions.Capture(
                        ref notificationExceptions,
                        exception);
                }

                // A reset clears pair ownership without changing the old collider
                // tokens. Drop the rest of that snapshot and keep its pairs out
                // of the new context lifetime's pool.
                if (!_context.TryReadClockLifetime(reconfigurationLifetime, out _))
                    return;
                if (separated)
                    PoolDeactivatedPair(pair);
            }

            // Exact retirement already removes old references. Reconfiguration
            // callbacks may create fresh pairs, including on a new registration.
            if (reconfigurationLifetime == null && registration.IsCurrentLifetime)
            {
                collider.ClearCollisionPairState();
                collider.ClearRuntimeRelationships();
            }
        }
        finally
        {
            if (deactivationStart == 0)
                pending.Clear();
        }
    }

    internal void ClearWarmStartCachesForCollider(LSCollider collider, SwiftHashSet<int>? changedSuppliers = null)
    {
        SwiftDictionary<int, CollisionPair>? collisionPairs = collider.CollisionPairs;
        if (collisionPairs != null)
        {
            foreach (var pairEntry in collisionPairs)
            {
                if (changedSuppliers == null) pairEntry.Value.ClearWarmStart();
                else pairEntry.Value.InvalidateSurfaceContact(collider, changedSuppliers);
            }
        }

        SwiftHashSet<int>? collisionPairHolders = collider.CollisionPairHolders;
        if (collisionPairHolders == null)
            return;

        foreach (int holderId in collisionPairHolders)
        {
            if (TryGetColliderById(holderId, out LSCollider? holder)
                && holder!.TryGetCollisionPair(collider.Id, out CollisionPair? pair))
            {
                if (changedSuppliers == null) pair!.ClearWarmStart();
                else pair!.InvalidateSurfaceContact(collider, changedSuppliers);
            }
        }
    }

    private CollisionPair CreatePair(LSCollider collider1, LSCollider collider2)
    {
        if (!_context.Settings.PoolingEnabled || _cachedCollisionPairs.Count <= 0)
            return new CollisionPair(collider1, collider2);

        CollisionPair pair = _cachedCollisionPairs.Pop();
        pair.Initialize(collider1, collider2);
        return pair;
    }

    private void ProcessActiveCollisionPairs()
    {
        int snapshotStart = _activeCollisionPairSnapshot.Count;
        int collisionCounter = _activeCollisionPairs.Count;
        for (int i = 0; i < collisionCounter; i++)
            _activeCollisionPairSnapshot.Add(_activeCollisionPairs.Dequeue());

        int snapshotEnd = _activeCollisionPairSnapshot.Count;
        int processingIndex = snapshotStart;
        try
        {
            for (; processingIndex < snapshotEnd; processingIndex++)
            {
                CollisionPairLifetimeToken token = _activeCollisionPairSnapshot[processingIndex];
                CollisionPair instancePair = token.Pair;
                if (!token.IsCurrentLifetime || !instancePair.Active)
                    continue;

                if (!RequireCollisionPair(instancePair.ColliderA, instancePair.ColliderB)
                    || !instancePair.TryRefreshRetainedContact())
                {
                    FullDeactivateCollisionPair(instancePair);
                    continue;
                }

                long passedFrames = _context.FrameCount - instancePair.LastCollidedFrame;
                if (passedFrames >= InactiveFrameThreshold)
                    FullDeactivateCollisionPair(instancePair);
                else
                {
                    if (instancePair.CullCounter <= 0 || instancePair.HasContactTransition)
                        instancePair.NotifyCollidersOfContact();
                    if (token.IsCurrentLifetime && instancePair.Active)
                        _activeCollisionPairs.Enqueue(token);
                }
            }
        }
        finally
        {
            for (; processingIndex < snapshotEnd; processingIndex++)
            {
                CollisionPairLifetimeToken token = _activeCollisionPairSnapshot[processingIndex];
                if (token.IsCurrentLifetime && token.Pair.Active)
                    _activeCollisionPairs.Enqueue(token);
            }

            if (snapshotStart == 0)
                _activeCollisionPairSnapshot.Clear();
        }
    }

}
