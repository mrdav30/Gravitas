//=======================================================================
// GravitasPhysics2DService.Pairs.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas;

/// <content>Finds planar collider pairs, expands the response set, and manages pair reuse and cleanup.</content>
public sealed partial class GravitasPhysics2DService
{
    internal void ProcessPartitionCandidate(int firstId, int secondId, WorldVoxelIndex partitionIndex)
    {
        if (!TryGetColliderById(firstId, out LSCollider2D? first)
            || !TryGetColliderById(secondId, out LSCollider2D? second))
        {
            return;
        }

        // Shared coarse voxels can link separated shapes. Their cached bounds
        // reject them before hierarchy, layer and constraint policy is needed.
        if (!CollisionDetection2D.BoundsOverlap(first!, second!)
            || !RequireCollisionPair(first!, second!)
            || !first!.CoversVoxel(partitionIndex) || !second!.CoversVoxel(partitionIndex))
        {
            return;
        }

        ulong key = CreatePairKey(firstId, secondId);
        if (!_processedPairKeys.Add(key))
            return;
        LastBroadPhaseCandidateCount++;
        ProcessCandidate(first!, second!, _context.FrameCount);
    }

    // Either collider can own the link. Keep the service dictionary's
    // enumeration order for separation and use the local links for lookup.
    private static bool TryGetPair(
        LSCollider2D first,
        LSCollider2D second,
        out CollisionPair2D? pair) =>
        first.TryGetCollisionPair(second.Id, out pair)
        || second.TryGetCollisionPair(first.Id, out pair);

    private void ProcessCandidate(LSCollider2D first, LSCollider2D second, long frame)
    {
        ulong key = CreatePairKey(first.Id, second.Id);
        bool hasPair = TryGetPair(first, second, out CollisionPair2D? pair);
        bool hasAwakeMovableParticipant = HasAwakeMovableParticipant(first, second);
        // Partition distribution places a body-backed dynamic first; 2D triggers are bodyless static candidates.
        bool triggerPair = second.IsTrigger;
        if (!hasPair && !hasAwakeMovableParticipant && !triggerPair)
            return;

        bool createdPair = false;
        if (!hasPair)
        {
            pair = CreatePair(first, second);
            createdPair = true;
        }

        if (!CollisionDetection2D.TryCollide(pair!, pair!.Manifold, frame))
        {
            if (createdPair)
                RecyclePair(pair);
            return;
        }

        if (triggerPair)
        {
            if (createdPair)
                RegisterPair(key, pair);

            pair.MarkColliding(frame);
            return;
        }

        if (!hasAwakeMovableParticipant)
        {
            pair.MarkResting(frame);
            _discreteResponsePairs.Add(pair);
            return;
        }

        if (createdPair)
            RegisterPair(key, pair);

        pair.MarkCollidingDeferred(frame);
        // Validate once after all notifications, including callbacks from later pairs.
        _discreteResponsePairs.Add(pair);
    }

    private void RegisterPair(ulong key, CollisionPair2D pair)
    {
        _pairs.Add(key, pair);
        pair.ColliderA.TryAddCollisionPair(pair.Id2, pair);
        pair.ColliderB.TryAddCollisionPairHolder(pair.Id1);
    }

    // Expansion can only add unprocessed live keys. Counts alone cannot
    // prove coverage because misses also enter the processed set and
    // notifications can retire pairs before expansion.
    private bool AllPairsProcessed()
    {
        if (_processedPairKeys.Count < _pairs.Count)
            return false;

        foreach (var entry in _pairs)
            if (!_processedPairKeys.Contains(entry.Key))
                return false;

        return true;
    }

    private void ExpandDiscreteResponsePairs(long frame)
    {
        _discreteResponseBodyKeys.Clear();
        _discreteResponseBodyQueue.FastClear();

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair2D pair = _discreteResponsePairs[i];
            AddDiscreteResponseBody(pair.ColliderA.Body);
            AddDiscreteResponseBody(pair.ColliderB.Body);
        }

        for (int readIndex = 0; readIndex < _discreteResponseBodyQueue.Count; readIndex++)
        {
            int dynamicId = _discreteResponseBodyQueue[readIndex];
            if (!TryGetDynamicBody(dynamicId, out SolidBody2D body))
                continue;

            AddExistingResponsePairs(body.Collider, frame);
        }
    }

    private void AddExistingResponsePairs(LSCollider2D collider, long frame)
    {
        _existingResponsePairCandidates.FastClear();
        var links = collider.ReadPairs();
        while (NextPair(collider.Id, ref links) is CollisionPair2D current)
            _existingResponsePairCandidates.Add(current);

        for (int i = 0; i < _existingResponsePairCandidates.Count; i++)
            TryAddExistingResponsePair(_existingResponsePairCandidates[i], frame);
    }

    private void TryAddExistingResponsePair(CollisionPair2D pair, long frame)
    {
        ulong key = CreatePairKey(pair.Id1, pair.Id2);
        if (!_pairs.TryGetValue(key, out CollisionPair2D currentPair)
            || !ReferenceEquals(currentPair, pair))
        {
            return;
        }

        if (!_processedPairKeys.Add(key))
            return;

        LSCollider2D first = pair.ColliderA;
        LSCollider2D second = pair.ColliderB;
        if (first.IsTrigger
            || second.IsTrigger
            || !RequireCollisionPair(first, second)
            || !CollisionDetection2D.BoundsOverlap(first, second)
            || !CollisionDetection2D.TryCollide(pair, pair.Manifold, frame))
        {
            return;
        }

        if (HasAwakeMovableParticipant(first, second))
            pair.MarkCollidingDeferred(frame);
        else
            pair.MarkResting(frame);

        _discreteResponsePairs.Add(pair);
        AddDiscreteResponseBody(first.Body);
        AddDiscreteResponseBody(second.Body);
    }

    private void AddDiscreteResponseBody(SolidBody2D? body)
    {
        if (!IsMovableIslandBody(body) || !_discreteResponseBodyKeys.Add(body!.DynamicId))
            return;

        _discreteResponseBodyQueue.Add(body.DynamicId);
    }

    private bool IsCurrentResponsePair(CollisionPair2D pair, bool callbacksPossible)
    {
        if (pair.ColliderA.IsTrigger || pair.ColliderB.IsTrigger)
            return false;

        // Without callbacks the registration, filters and geometry checked
        // at admission are still current. A surface carrier may have no row.
        if (!callbacksPossible)
            return pair.HasResponse;

        ulong key = CreatePairKey(pair.Id1, pair.Id2);
        if (!_pairs.TryGetValue(key, out CollisionPair2D currentPair)
            || !ReferenceEquals(currentPair, pair)
            || !RequireCollisionPair(pair.ColliderA, pair.ColliderB)) return false;
        // Notifications may remove a supplier that has no pair of its own.
        // Rebuild from committed geometry before using the carrier's old rows.
        if (pair.ContactDependenciesChanged)
        {
            if (!CollisionDetection2D.TryCollide(pair, pair.Manifold, _context.FrameCount)) return false;
            pair.RefreshContactDependencies();
        }
        return pair.HasResponse;
    }

    internal bool RequireCollisionPair(LSCollider2D first, LSCollider2D second)
    {
        return first.IsActive && second.IsActive
            && !first.IsDeactivationInProgress && !second.IsDeactivationInProgress
            && first.Shape != ColliderType2D.None && second.Shape != ColliderType2D.None
            && (first.Body != null || second.Body != null)
            && !ReferenceEquals(first.AgentOrNull, second.AgentOrNull)
            && !IsLayerCollisionDisabled(first.Layer, second.Layer)
            && ColliderCollisionFilter.AllowsPhysicalPair(first, second)
            && !_context.Constraints2D.ShouldExcludeLinkedCollision(first, second)
            && !first.IsSibling(second);
    }

    private void CleanupUntouchedPairs(long frame)
    {
        // Keep the full snapshot for solver-cache replay. Once any pair
        // needs cleanup, separation callbacks can change later entries.
        _pairsToRemove.FastClear();
        bool allVisited = true;
        foreach (var pairEntry in _pairs)
        {
            _pairsToRemove.Add(pairEntry.Key);
            allVisited &= pairEntry.Value.LastVisitToken == _context.LateSimulateToken;
        }

        if (allVisited)
            return;

        for (int i = 0; i < _pairsToRemove.Count; i++)
        {
            ulong key = _pairsToRemove[i];
            if (!_pairs.TryGetValue(key, out CollisionPair2D pair))
                continue;

            if (pair.LastVisitToken == _context.LateSimulateToken)
                continue;

            if (TryKeepUntouchedPair(pair, frame))
                continue;

            RemovePairReferences(pair);
            _pairs.Remove(key);
            pair.MarkSeparated();
            RecyclePair(pair);
        }
    }

    private bool TryKeepUntouchedPair(CollisionPair2D pair, long frame)
    {
        LSCollider2D first = pair.ColliderA;
        LSCollider2D second = pair.ColliderB;
        bool triggerPair = first.IsTrigger || second.IsTrigger;
        if ((!triggerPair && HasAwakeMovableParticipant(first, second))
            || !RequireCollisionPair(first, second)
            || !CollisionDetection2D.TryCollide(pair, pair.Manifold, frame))
        {
            return false;
        }

        if (triggerPair)
        {
            pair.MarkColliding(frame);
            return true;
        }

        pair.MarkResting(frame);
        return true;
    }

    private CollisionPair2D CreatePair(LSCollider2D first, LSCollider2D second)
    {
        if (_context.Settings.PoolingEnabled && _cachedPairs.Count > 0)
        {
            CollisionPair2D pair = _cachedPairs.Pop();
            pair.Initialize(first, second);
            return pair;
        }

        return new CollisionPair2D(first, second);
    }

    private void RecyclePair(CollisionPair2D pair)
    {
        if (_context.Settings.PoolingEnabled && !pair.IsNotificationInProgress)
            _cachedPairs.Push(pair);
    }

    private void RemovePairsForCollider(
        in ColliderLifetimeToken2D registration, ref SwiftList<Exception>? notificationExceptions)
    {
        LSCollider2D collider = registration.Collider;
        int separationStart = _pairsPendingSeparation.Count;
        var links = collider.ReadPairs();
        while (NextPair(collider.Id, ref links) is CollisionPair2D current)
            _pairsPendingSeparation.Add((current, current.LifetimeVersion));

        int separationEnd = _pairsPendingSeparation.Count;
        try
        {
            for (int i = separationStart; i < separationEnd; i++)
            {
                var (pair, lifetime) = _pairsPendingSeparation[i];
                ulong key = CreatePairKey(pair.Id1, pair.Id2);
                if (!IsCurrentPair(pair, lifetime, key))
                    continue;

                RemovePairReferences(pair);
                _pairs.Remove(key);
                pair.MarkSeparated(ref notificationExceptions);
                if (!registration.IsRegisteredLifetime)
                    return;
                RecyclePair(pair);
            }

            collider.ClearCollisionPairState();
            collider.ClearRuntimeRelationships();
        }
        finally
        {
            if (separationStart == 0)
                _pairsPendingSeparation.Clear();
        }
    }

    private bool IsCurrentPair(CollisionPair2D pair, long lifetime, ulong key) =>
        pair.LifetimeVersion == lifetime
        && _pairs.TryGetValue(key, out CollisionPair2D current)
        && ReferenceEquals(current, pair);

    private CollisionPair2D? NextPair(int id, ref ColliderPairState<CollisionPair2D>.Cursor links)
    {
        if (links.NextOwned() is CollisionPair2D owned)
            return owned;

        while (links.NextHolder() is int holderId)
        {
            if (TryGetColliderById(holderId, out LSCollider2D? holder)
                && holder!.TryGetCollisionPair(id, out CollisionPair2D? pair))
                return pair;
        }
        return null;
    }

    internal void ClearWarmStartCachesForCollider(LSCollider2D collider, SwiftHashSet<int>? changedSuppliers = null)
    {
        var links = collider.ReadPairs();
        while (NextPair(collider.Id, ref links) is CollisionPair2D current)
        {
            if (changedSuppliers == null) current.ClearWarmStart();
            else current.InvalidateSurfaceContact(collider, changedSuppliers);
        }
    }
}
