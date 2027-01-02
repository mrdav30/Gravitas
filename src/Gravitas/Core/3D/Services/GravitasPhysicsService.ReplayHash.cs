//=======================================================================
// GravitasPhysicsService.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using Chronicler.Hashing;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas;

/// <content>Writes spatial collider, body, pair, and optional solver-cache state to the replay hash.</content>
public sealed partial class GravitasPhysicsService
{
    // A large spatial digest can trigger synchronous recompilation in both
    // loops during a later refill. Compile them on the first digest instead.
#if NET10_0_OR_GREATER
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
#endif
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider> replayColliders)
    {
        writer.WriteSection("physics.3d", 2);
        writer.WriteBool(SimulatePhysics);
        writer.WriteInt32(BodyCount);
        writer.WriteInt32(ColliderCount);
        writer.WriteInt32(_dynamicBodies.PeakCount);
        writer.WriteInt32(replayColliders.Count);

        foreach (LSCollider collider in replayColliders.AsReadOnlySpan())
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
        foreach (StaticSurface surface in _staticSurfaces) membership |= surface.ReplayMembership != 0;
        if (membership)
        {
            writer.WriteSection("physics.3d.surfaces", 1);
            writer.WriteInt32(replayColliders.Count);
            foreach (LSCollider collider in replayColliders.AsReadOnlySpan())
                writer.WriteInt32(collider is LSMeshCollider mesh ? mesh.StaticSurface?.ReplayMembership ?? 0 : 0);
        }

        writer.WriteSection("physics.3d.pairs", 2);
        ContributeReplayPairs(ref writer, mode, replayColliders);

        if (mode != GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            return;

        writer.WriteSection("physics.3d.caches", 5);
        writer.WriteInt32(PeakColliderCount);
        writer.WriteInt32(_cachedCollisionPairs.Count);
        writer.WriteInt32(_activeCollisionPairs.Count);
        writer.WriteInt64(_continuousCollisionPreparedToken);
        writer.WriteInt32(_continuousCollisionCandidates.Count);
        writer.WriteInt32(_dirtyContinuousCollisionCandidates.Count);
        writer.WriteInt32(_dirtyContinuousCollisionBodies.Count);
        for (int i = 0; i < _dirtyContinuousCollisionBodies.Count; i++)
            writer.WriteInt32(_dirtyContinuousCollisionBodies[i].Collider.ReplayOrdinal);
        writer.WriteInt32(_processedContinuousCollisionBodies.Count);
        writer.WriteInt32(_queuedContinuousCollisionHandoffBodies.Count);
        writer.WriteInt32(_continuousCollisionHandoffQueue.Count);
        for (int i = 0; i < _continuousCollisionHandoffQueue.Count; i++)
            writer.WriteInt32(_continuousCollisionHandoffQueue[i].DynamicId);
        writer.WriteInt32(LastContinuousCollisionIslandCount);
        writer.WriteInt32(LastContinuousCollisionIslandIterationCount);
        writer.WriteBool(LastContinuousCollisionIslandLimitReached);
    }

#if NET10_0_OR_GREATER
    [MethodImpl(MethodImplOptions.AggressiveOptimization)]
#endif
    internal void ContributeReplayPairs(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider> replayColliders)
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
            while (links.NextOwned() is CollisionPair pair)
                order.AddNative(pair.ColliderA.ReplayOrdinal, pair.ColliderB.ReplayOrdinal);
        }

        foreach (ulong key in order.Sort())
        {
            var (i, j) = ReplayPairOrder.Decode(key);
            LSCollider first = replayColliders[i];
            LSCollider second = replayColliders[j];
            if (!first.TryGetCollisionPair(second.Id, out var pair))
                second.TryGetCollisionPair(first.Id, out pair);
            pair!.ContributeReplayHash(ref writer, mode);
        }
    }
}
