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
            || !IsCanonicalSharedPartition(first!, second!, partitionIndex))
        {
            return;
        }

        ulong key = CreatePairKey(firstId, secondId);
        if (!_processedPairKeys.Add(key))
            return;
        LastBroadPhaseCandidateCount++;
        ProcessCandidate(first!, second!, _context.FrameCount);
    }

    internal static bool IsCanonicalSharedPartition(LSCollider2D first, LSCollider2D second, WorldVoxelIndex currentIndex)
    {
        SwiftList<WorldVoxelIndex>? firstCoordinates = first.PartitionCoordinates;
        SwiftList<WorldVoxelIndex>? secondCoordinates = second.PartitionCoordinates;
        if (firstCoordinates == null || secondCoordinates == null)
            return true;

        if (!TryGetMinimumVoxelIndexForGrid(firstCoordinates, currentIndex, out VoxelIndex firstMin)
            || !TryGetMinimumVoxelIndexForGrid(secondCoordinates, currentIndex, out VoxelIndex secondMin))
        {
            return true;
        }

        VoxelIndex current = currentIndex.VoxelIndex;
        return current.x == Max(firstMin.x, secondMin.x)
            && current.z == Max(firstMin.z, secondMin.z);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Max(int first, int second) => first >= second ? first : second;

    internal static bool TryGetMinimumVoxelIndexForGrid(
        SwiftList<WorldVoxelIndex> coordinates,
        WorldVoxelIndex gridIdentity,
        out VoxelIndex minimum)
    {
        minimum = default;
        bool found = false;
        for (int i = 0; i < coordinates.Count; i++)
        {
            WorldVoxelIndex candidate = coordinates[i];
            if (candidate.GridIndex != gridIdentity.GridIndex || candidate.GridSpawnToken != gridIdentity.GridSpawnToken)
                continue;

            VoxelIndex voxel = candidate.VoxelIndex;
            if (!found)
            {
                minimum = voxel;
                found = true;
                continue;
            }

            if (voxel.x < minimum.x)
                minimum.x = voxel.x;
            if (voxel.z < minimum.z)
                minimum.z = voxel.z;
        }

        return found;
    }

    private void ProcessCandidate(LSCollider2D first, LSCollider2D second, long frame)
    {
        ulong key = CreatePairKey(first.Id, second.Id);
        bool hasPair = _pairs.TryGetValue(key, out CollisionPair2D pair);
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

    private void ExpandDiscreteResponsePairs(long frame)
    {
        if (_discreteResponsePairs.Count == 0)
            return;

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
        SwiftDictionary<int, CollisionPair2D>? ownedPairs = collider.CollisionPairs;
        if (ownedPairs != null)
        {
            foreach (var pairEntry in ownedPairs)
                _existingResponsePairCandidates.Add(pairEntry.Value);
        }

        SwiftHashSet<int>? pairHolders = collider.CollisionPairHolders;
        if (pairHolders != null)
        {
            foreach (int holderId in pairHolders)
            {
                if (!TryGetColliderById(holderId, out LSCollider2D? holder)
                    || !holder!.TryGetCollisionPair(collider.Id, out CollisionPair2D? pair))
                {
                    continue;
                }

                _existingResponsePairCandidates.Add(pair!);
            }
        }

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

    private bool IsCurrentResponsePair(ulong key, CollisionPair2D pair)
    {
        if (!_pairs.TryGetValue(key, out CollisionPair2D currentPair)
            || !ReferenceEquals(currentPair, pair)
            || pair.ColliderA.IsTrigger || pair.ColliderB.IsTrigger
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
        _pairsToRemove.FastClear();
        foreach (var pairEntry in _pairs)
            _pairsToRemove.Add(pairEntry.Key);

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
        SwiftDictionary<int, CollisionPair2D>? collisionPairs = collider.CollisionPairs;
        if (collisionPairs != null)
        {
            foreach (var pairEntry in collisionPairs)
                _pairsPendingSeparation.Add((pairEntry.Value, pairEntry.Value.LifetimeVersion));
        }

        SwiftHashSet<int>? collisionPairHolders = collider.CollisionPairHolders;
        if (collisionPairHolders != null)
        {
            foreach (int holderId in collisionPairHolders)
            {
                if (!TryGetColliderById(holderId, out LSCollider2D? holder)
                    || !holder!.TryGetCollisionPair(collider.Id, out CollisionPair2D? pair))
                {
                    continue;
                }

                _pairsPendingSeparation.Add((pair!, pair!.LifetimeVersion));
            }
        }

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

    internal void ClearWarmStartCachesForCollider(LSCollider2D collider, SwiftHashSet<int>? changedSuppliers = null)
    {
        SwiftDictionary<int, CollisionPair2D>? collisionPairs = collider.CollisionPairs;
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
            if (TryGetColliderById(holderId, out LSCollider2D? holder)
                && holder!.TryGetCollisionPair(collider.Id, out CollisionPair2D? pair))
            {
                if (changedSuppliers == null) pair!.ClearWarmStart();
                else pair!.InvalidateSurfaceContact(collider, changedSuppliers);
            }
        }
    }
}
