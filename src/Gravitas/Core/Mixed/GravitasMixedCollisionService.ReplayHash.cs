//=======================================================================
// GravitasMixedCollisionService.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Hashing;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas;

/// <content>Writes mixed collision pairs and optional broad-phase cache state to the replay hash.</content>
internal sealed partial class GravitasMixedCollisionService
{
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider> replay3DColliders,
        SwiftList<LSCollider2D> replay2DColliders)
    {
        writer.WriteSection("physics.mixed", 2);
        writer.WriteUInt32(Version);
        writer.WriteInt32(ActivePairCount);

        ContributeReplayPairs(ref writer, mode, replay3DColliders, replay2DColliders);

        if (mode != GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            return;

        writer.WriteSection("physics.mixed.caches", 2);
        writer.WriteInt32(ActivePartitionCount);
        writer.WriteInt32(InactivePartitionCount);
        writer.WriteInt32(RetainedPartitionCount);
        writer.WriteInt32(PooledPairCount);
        writer.WriteInt32(LastBroadPhaseCandidateCount);
        writer.WriteInt32(SimulateCount);
        writer.WriteInt32(LateSimulateCount);
        writer.WriteInt32(VisualizeCount);
        writer.WriteInt32(_retainedPartitionRetirementCursor);
        writer.WriteInt64(_cached3DQueryRefreshFrame);
        writer.WriteInt64(_cached3DQueryRefreshLateToken);
        writer.WriteInt64(_cached2DQueryRefreshFrame);
        writer.WriteInt64(_cached2DQueryRefreshLateToken);
    }

    internal void ContributeReplayPairs(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode,
        SwiftList<LSCollider> replay3DColliders,
        SwiftList<LSCollider2D> replay2DColliders)
    {
        if (_pairs.Count == 0)
            return;

        using var order = new ReplayPairOrder(_pairs.Count);
        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            order.AddMixed(pair.Collider3D.ReplayOrdinal, pair.Collider2D.ReplayOrdinal);
        }

        foreach (ulong key in order.Sort())
        {
            var (i, j) = ReplayPairOrder.Decode(key);
            ulong id = MixedColliderKey.CreateKey(replay3DColliders[i].Id, replay2DColliders[j].Id);
            _pairs[id].ContributeReplayHash(ref writer, mode);
        }
    }
}
