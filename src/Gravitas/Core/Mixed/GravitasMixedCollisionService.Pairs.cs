//=======================================================================
// GravitasMixedCollisionService.Pairs.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas;

/// <content>Finds and maintains pairs between spatial and planar colliders and clears invalid contacts.</content>
internal sealed partial class GravitasMixedCollisionService
{
    private static readonly MixedPairLifetimeComparer PairLifetimeComparer = new();
    private SwiftList<MixedPairLifetimeToken>? _idlePairSnapshot;

    internal void RetirePairsForModeChange(ref SwiftList<Exception>? exceptions)
    {
        if (_pairs.Count == 0)
            return;

        var pending = _idlePairSnapshot ?? new SwiftList<MixedPairLifetimeToken>(_pairs.Count);
        _idlePairSnapshot = null;
        foreach (var entry in _pairs)
            pending.Add(new MixedPairLifetimeToken(entry.Value));
        pending.SortInPlace(PairLifetimeComparer);

        // Publish the entire departure before an exit can remove or rebind a
        // later participant. Keep partition membership for explicit queries.
        _pairs.Clear();
        _mixedResponsePairs.Clear(clearRetainedReferences: true);
        _mixedIslandNodes.Clear(clearRetainedReferences: true);
        _mixedIslandConstraints.Clear(clearRetainedReferences: true);
        foreach (MixedPairLifetimeToken token in pending)
            token.Pair.PrepareSeparation();

        foreach (MixedPairLifetimeToken token in pending)
        {
            if (token.IsCurrentLifetime)
                token.Pair.DispatchPreparedSeparation(ref exceptions, useRetainedTriggerRole: true);
            RecyclePair(token.Pair);
        }
        pending.Clear();
        _idlePairSnapshot = pending;
    }

    internal void RemovePairsFor3DCollider(LSCollider collider, ref SwiftList<Exception>? notificationExceptions)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        int removalStart = QueuePairsFor3DCollider(collider);
        RemoveQueuedPairs(removalStart, _pairsToRemove.Count, ref notificationExceptions);
    }

    internal SwiftList<MixedPairLifetimeToken>? CaptureReconfigurationPairs(
        LSCollider? spatial, LSCollider2D? planar)
    {
        // Native exits may step the world or edit the compound again. Invalidate
        // the old geometry now and freeze the lifetimes before any exit runs.
        SwiftList<MixedPairLifetimeToken>? pending = null;
        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            if (!ReferenceEquals(pair.Collider3D, spatial) && !ReferenceEquals(pair.Collider2D, planar))
                continue;
            if (pending == null)
            {
                pending = _idlePairSnapshot ?? new();
                _idlePairSnapshot = null;
            }
            pair.InvalidateContactCache(wake: false);
            pending.Add(new MixedPairLifetimeToken(pair));
        }
        pending?.SortInPlace(PairLifetimeComparer);
        return pending;
    }

    internal void RetireReconfigurationPairs(
        SwiftList<MixedPairLifetimeToken>? pending, ref SwiftList<Exception>? notificationExceptions)
    {
        if (pending == null || _context.IsDisposed)
            return;

        object contextLifetime = _context.CaptureClockLifetime();
        try
        {
            foreach (MixedPairLifetimeToken token in pending)
            {
                if (!IsCurrentPair(token))
                    continue;

                CollisionPairMixed pair = token.Pair;
                _pairs.Remove(pair.Key);
                bool contextIsCurrent;
                try
                {
                    pair.MarkSeparated();
                }
                catch (Exception exception)
                {
                    CollisionNotificationExceptions.Capture(ref notificationExceptions, exception);
                }
                finally
                {
                    contextIsCurrent = _context.TryReadClockLifetime(contextLifetime, out _);
                    if (contextIsCurrent)
                        RecyclePair(pair);
                }

                if (!contextIsCurrent)
                    return;
            }
        }
        finally
        {
            pending.Clear();
            if (_context.TryReadClockLifetime(contextLifetime, out _))
                _idlePairSnapshot = pending;
        }
    }

    private int QueuePairsFor3DCollider(LSCollider collider)
    {
        int removalStart = _pairsToRemove.Count;
        foreach (var pairEntry in _pairs)
        {
            CollisionPairMixed pair = pairEntry.Value;
            if (!ReferenceEquals(pair.Collider3D, collider))
                continue;

            _pairsToRemove.Add(new MixedPairLifetimeToken(pair));
        }

        return removalStart;
    }

    internal void RemovePairsFor2DCollider(LSCollider2D collider, ref SwiftList<Exception>? notificationExceptions)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        int removalStart = _pairsToRemove.Count;
        foreach (var pairEntry in _pairs)
        {
            CollisionPairMixed pair = pairEntry.Value;
            if (!ReferenceEquals(pair.Collider2D, collider))
                continue;

            _pairsToRemove.Add(new MixedPairLifetimeToken(pair));
        }

        RemoveQueuedPairs(removalStart, _pairsToRemove.Count, ref notificationExceptions);
    }

    internal bool RequireCollisionPair(LSCollider collider3D, LSCollider2D collider2D)
    {
        return collider3D.IsActive && collider2D.IsActive
            && !collider3D.IsDeactivationInProgress && !collider2D.IsDeactivationInProgress
            && collider3D.Shape != ColliderType.None && collider2D.Shape != ColliderType2D.None
            && (collider3D.Body != null || collider2D.Body != null)
            && !ReferenceEquals(collider3D.AgentOrNull, collider2D.AgentOrNull)
            && !collider3D.ExcludesMixedCollisionWith(collider2D)
            && ColliderCollisionFilter.AllowsPhysicalPair(collider3D, collider2D)
            && !_context.Physics.IsLayerCollisionDisabled(collider3D.Layer, collider2D.Layer);
    }

    internal void InvalidateSurfaceContacts(StaticSurface? spatial, StaticSurface2D? planar,
        SwiftHashSet<int> changedSuppliers)
    {
        if (_pairs.Count == 0 || changedSuppliers.Count == 0) return;
        bool sourceIsPlanar = planar != null;
        SwiftHashSet<int> movers = _surfaceChangedMovers ??= new();
        movers.Clear();
        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            if (!OwnsSurface(pair)) continue;
            int supplier = (sourceIsPlanar ? pair.Collider2DId : pair.Collider3DId) + 1;
            if (!changedSuppliers.Contains(supplier)
                && !pair.Manifold.ReferencesSuppliers(changedSuppliers, !sourceIsPlanar, supplier)) continue;
            pair.InvalidateContactCache(wake: true);
            movers.Add(sourceIsPlanar ? pair.Collider3DId : pair.Collider2DId);
        }
        // Response can move to an existing empty noncarrier. Discard its old
        // empty snapshot too, without waking unrelated users of the surface.
        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            if (OwnsSurface(pair) && movers.Contains(sourceIsPlanar ? pair.Collider3DId : pair.Collider2DId))
                pair.InvalidateContactCache(wake: false);
        }
        movers.Clear();

        bool OwnsSurface(CollisionPairMixed pair) => sourceIsPlanar
            ? pair.Collider2D.StaticSurface == planar
            : pair.Collider3D is LSMeshCollider mesh && mesh.StaticSurface == spatial;
    }

    private void ProcessCandidate(MixedColliderKey candidate, long frame)
    {
        if (!_context.Physics.TryGetColliderById(candidate.Collider3DId, out LSCollider? collider3D)
            || !_context.Physics2D.TryGetColliderById(candidate.Collider2DId, out LSCollider2D? collider2D))
        {
            return;
        }

        LSCollider resolved3D = collider3D!;
        LSCollider2D resolved2D = collider2D!;
        if (!RequireCollisionPair(resolved3D, resolved2D) || !MixedBoundsOverlap(resolved3D, resolved2D))
            return;
        bool hasPair = _pairs.TryGetValue(candidate.Key, out CollisionPairMixed pair);
        bool triggerPair = resolved3D.IsTrigger || resolved2D.IsTrigger;
        bool hasAwakeMovableParticipant = HasAwakeMovableParticipant(resolved3D, resolved2D);
        if (!hasPair && !triggerPair && !hasAwakeMovableParticipant)
            return;

        ContactManifold manifold = _context.CollisionScratch.MixedManifold;
        if (!(hasPair && pair!.TryCopyCachedManifold(frame, manifold))
            && !CollisionDetectionMixed.TryBuildDiscreteManifold(resolved3D, resolved2D, manifold))
            return;

        if (!triggerPair && !hasAwakeMovableParticipant)
        {
            pair!.MarkResting(frame, manifold);
            _mixedResponsePairs.Add(pair);
            return;
        }

        if (!hasPair)
        {
            pair = CreatePair(resolved3D, resolved2D);
            _pairs.Add(candidate.Key, pair);
        }

        pair!.MarkColliding(frame, manifold);
        if (!triggerPair)
            _mixedResponsePairs.Add(pair);
    }

    private void QueueSleepingLinks(long frame)
    {
        if (_mixedResponsePairs.Count == 0 || _mixedResponsePairs.Count == _pairs.Count)
            return;

        // A sleeping contact in a distant voxel can be absent from distribution.
        // Mark only components reachable from a possible wake before solving.
        int planarOffset = _context.Physics.BodySlotCount;
        SleepIslands? islands = null;
        foreach (CollisionPairMixed pair in _mixedResponsePairs)
        {
            int slot = GetSleepingSlot(pair, planarOffset);
            if (slot < 0 || !HasAwakeMovableParticipant(pair.Collider3D, pair.Collider2D))
                continue;
            if (islands == null)
            {
                islands = _context.BeginMixedWakeIslands();
                JoinSleepIslands(islands, planarOffset, includePotentialFriction: true);
            }
            islands.Block(slot);
        }
        if (islands == null) return;

        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            if (pair.LastVisitToken == _context.LateSimulateToken || pair.Collider3D.IsTrigger || pair.Collider2D.IsTrigger)
                continue;
            int slot = GetSleepingSlot(pair, planarOffset);
            if (slot >= 0 && !islands.CanSleep(slot) && TryKeepUntouchedPair(pair, frame))
                _mixedResponsePairs.Add(pair);
        }
    }

    private int GetSleepingSlot(CollisionPairMixed pair, int planarOffset)
    {
        if (pair.Collider3D.Body is { IsSleeping: true } spatial)
            return _context.Physics.GetSleepSlot(spatial);
        return pair.Collider2D.Body is { IsSleeping: true } planar
            ? _context.Physics2D.GetSleepSlot(planar, planarOffset) : -1;
    }

    private void CleanupUntouchedPairs(long frame)
    {
        int removalStart = _pairsToRemove.Count;
        foreach (var pairEntry in _pairs)
            _pairsToRemove.Add(new MixedPairLifetimeToken(pairEntry.Value));

        int removalEnd = _pairsToRemove.Count;
        try
        {
            for (int i = removalStart; i < removalEnd; i++)
            {
                MixedPairLifetimeToken token = _pairsToRemove[i];
                CollisionPairMixed pair = token.Pair;
                if (!IsCurrentPair(token))
                    continue;

                if (pair.LastVisitToken == _context.LateSimulateToken)
                    continue;

                if (TryKeepUntouchedPair(pair, frame))
                    continue;

                _pairs.Remove(pair.Key);
                pair.MarkSeparated();
                RecyclePair(pair);
            }
        }
        finally
        {
            if (removalStart == 0)
                _pairsToRemove.FastClear();
        }
    }

    private bool TryKeepUntouchedPair(CollisionPairMixed pair, long frame)
    {
        LSCollider collider3D = pair.Collider3D;
        LSCollider2D collider2D = pair.Collider2D;
        bool triggerPair = collider3D.IsTrigger || collider2D.IsTrigger;
        ContactManifold manifold = _context.CollisionScratch.MixedManifold;
        if ((!triggerPair && HasAwakeMovableParticipant(collider3D, collider2D))
            || !RequireCollisionPair(collider3D, collider2D)
            || !MixedBoundsOverlap(collider3D, collider2D)
            || !(pair.TryCopyCachedManifold(frame, manifold)
                || CollisionDetectionMixed.TryBuildDiscreteManifold(collider3D, collider2D, manifold)))
        {
            return false;
        }

        if (triggerPair)
        {
            pair.MarkColliding(frame, manifold);
            return true;
        }

        pair.MarkResting(frame, manifold);
        return true;
    }

    private CollisionPairMixed CreatePair(LSCollider collider3D, LSCollider2D collider2D)
    {
        if (_context.Settings.PoolingEnabled && _cachedPairs.Count > 0)
        {
            CollisionPairMixed pair = _cachedPairs.Pop();
            pair.Initialize(collider3D, collider2D);
            return pair;
        }

        return new CollisionPairMixed(collider3D, collider2D);
    }

    private void RemoveQueuedPairs(int removalStart, int removalEnd, ref SwiftList<Exception>? notificationExceptions)
    {
        try
        {
            for (int i = removalStart; i < removalEnd; i++)
            {
                MixedPairLifetimeToken token = _pairsToRemove[i];
                if (!IsCurrentPair(token))
                    continue;
                CollisionPairMixed pair = token.Pair;
                _pairs.Remove(pair.Key);
                pair.MarkSeparated(ref notificationExceptions);
                // Reset clears the snapshot and the pool during the exit callback.
                if (i >= _pairsToRemove.Count)
                    return;
                RecyclePair(pair);
            }
        }
        finally
        {
            if (removalStart == 0)
                _pairsToRemove.FastClear();
        }
    }

    private bool IsCurrentPair(in MixedPairLifetimeToken token) =>
        token.IsCurrentLifetime
        && _pairs.TryGetValue(token.Pair.Key, out CollisionPairMixed currentPair)
        && ReferenceEquals(currentPair, token.Pair);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RecyclePair(CollisionPairMixed pair)
    {
        // Later callbacks can reuse this object for a different pair in this pass.
        // Retire its pending response before the pool can publish that new lifetime.
        if (pair.LastVisitToken == _context.LateSimulateToken)
            for (int i = _mixedResponsePairs.Count - 1; i >= 0; i--)
                if (ReferenceEquals(_mixedResponsePairs[i], pair)) _mixedResponsePairs.RemoveAt(i);
        if (_context.Settings.PoolingEnabled && !pair.IsNotificationInProgress)
            _cachedPairs.Push(pair);
    }

    private sealed class MixedPairLifetimeComparer : IComparer<MixedPairLifetimeToken>
    {
        public int Compare(MixedPairLifetimeToken left, MixedPairLifetimeToken right) =>
            left.Pair.Key.CompareTo(right.Pair.Key);
    }
}
