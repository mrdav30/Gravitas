//=======================================================================
// GravitasPhysics2DService.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Hashing;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas;

/// <content>Writes planar collider, body, pair, and optional solver-cache state to the replay hash.</content>
public sealed partial class GravitasPhysics2DService
{
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider2D> replayColliders)
    {
        writer.WriteSection("physics.2d", 2);
        writer.WriteBool(SimulatePhysics);
        writer.WriteInt32(BodyCount);
        writer.WriteInt32(ColliderCount);
        writer.WriteInt32(_dynamicBodies.PeakCount);
        writer.WriteInt32(replayColliders.Count);

        foreach (LSCollider2D collider in replayColliders.AsReadOnlySpan())
        {
            collider.ContributeReplayHash(ref writer, mode);
            if (collider.Body == null)
                writer.WriteBool(false);
            else
            {
                writer.WriteBool(true);
                collider.Body.ContributeReplayHash(ref writer, mode);
            }
        }

        bool membership = false;
        foreach (StaticSurface2D surface in _staticSurfaces) membership |= surface.ReplayMembership != 0;
        if (membership)
        {
            writer.WriteSection("physics.2d.surfaces", 1);
            writer.WriteInt32(replayColliders.Count);
            foreach (LSCollider2D collider in replayColliders.AsReadOnlySpan())
                writer.WriteInt32(collider.StaticSurface?.ReplayMembership ?? 0);
        }

        writer.WriteSection("physics.2d.pairs", 2);
        ContributeReplayPairs(ref writer, mode, replayColliders);

        if (mode != GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            return;

        writer.WriteSection("physics.2d.caches", 4);
        writer.WriteInt32(_colliders.PeakCount);
        writer.WriteInt32(_processedPairKeys.Count);
        writer.WriteInt32(_pairs.Count);
        writer.WriteInt32(_pairsToRemove.Count);
        writer.WriteInt32(_cachedPairs.Count);
        writer.WriteInt32(_discreteResponsePairs.Count);
        writer.WriteInt64(_continuousCollisionPreparedToken);
        writer.WriteBool(_continuousCollisionPreparedMixedIndex);
        writer.WriteInt32(_planarContinuousCollisionCandidates.Count);
        writer.WriteInt32(_dirtyPlanarContinuousCollisionCandidates.Count);
        writer.WriteInt32(_dirtyPlanarContinuousCollisionBodies.Count);
        for (int i = 0; i < _dirtyPlanarContinuousCollisionBodies.Count; i++)
            writer.WriteInt32(_dirtyPlanarContinuousCollisionBodies[i].Collider.ReplayOrdinal);
        writer.WriteInt32(_mixedContinuousCollisionCandidates.Count);
        writer.WriteInt32(_dirtyMixedContinuousCollisionCandidates.Count);
        writer.WriteInt32(_processedContinuousCollisionBodies.Count);
        writer.WriteInt32(_queuedContinuousCollisionHandoffBodies.Count);
        writer.WriteInt32(_continuousCollisionHandoffQueue.Count);
        for (int i = 0; i < _continuousCollisionHandoffQueue.Count; i++)
            writer.WriteInt32(_continuousCollisionHandoffQueue[i].DynamicId);
        writer.WriteInt32(LastBroadPhaseCandidateCount);
        writer.WriteInt32(LastContinuousCollisionIslandCount);
        writer.WriteInt32(LastContinuousCollisionIslandIterationCount);
        writer.WriteBool(LastContinuousCollisionIslandLimitReached);
    }

    internal void ContributeReplayPairs(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider2D> replayColliders)
    {
        int count = 0;
        foreach (var collider in replayColliders.AsReadOnlySpan())
            count += collider.CollisionPairCount;
        if (count == 0)
            return;

        // Visit each owned link once. Holder links point back to the same pair.
        using var order = new ReplayPairOrder(count);
        foreach (var collider in replayColliders.AsReadOnlySpan())
        {
            if (collider.CollisionPairCount == 0)
                continue;

            var links = collider.ReadPairs();
            while (links.NextOwned() is CollisionPair2D pair)
                order.AddNative(pair.ColliderA.ReplayOrdinal, pair.ColliderB.ReplayOrdinal);
        }

        foreach (ulong key in order.Sort())
        {
            var (i, j) = ReplayPairOrder.Decode(key);
            TryGetPair(replayColliders[i], replayColliders[j], out var pair);
            pair!.ContributeReplayHash(ref writer, mode);
        }
    }
}
