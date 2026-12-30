//=======================================================================
// GravitasPhysics2DService.SupportTypes.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Support;
using SwiftCollections.Utility;

namespace Gravitas;

/// <content>Provides planar pair ordering, body mobility checks, and response-island records and comparers.</content>
public sealed partial class GravitasPhysics2DService
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasAwakeMovableParticipant(LSCollider2D first, LSCollider2D second) =>
        IsAwakeMovable(first.Body) || IsAwakeMovable(second.Body);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasAwakeResponseParticipant(CollisionPair2D pair) =>
        IsAwakeIslandBody(pair.ColliderA.Body) || IsAwakeIslandBody(pair.ColliderB.Body);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsAwakeMovable(SolidBody2D? body) =>
        body != null && body.HasSolverMobility && !body.IsSleeping;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsMovableIslandBody(SolidBody2D? body) =>
        body != null && body.DynamicId >= 0 && body.HasSolverMobility;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsAwakeIslandBody(SolidBody2D? body) =>
        IsMovableIslandBody(body) && body!.IsAwakeForCollision;

    private bool IsLayerCollisionDisabled(PhysicsLayer layer1, PhysicsLayer layer2)
    {
        bool[,] matrix = _context.Settings.CollisionMatrix;
        int layerIndex1 = layer1.Index;
        int layerIndex2 = layer2.Index;
        if (layerIndex1 >= matrix.GetLength(0) || layerIndex2 >= matrix.GetLength(1))
            return false;

        return !matrix[layerIndex1, layerIndex2];
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void RemovePairReferences(CollisionPair2D pair)
    {
        // Separation resets the visit token; retire queued aliases before that reset and pooling.
        if (pair.LastVisitToken == _context.LateSimulateToken)
            for (int i = _discreteResponsePairs.Count - 1; i >= 0; i--)
                if (ReferenceEquals(_discreteResponsePairs[i], pair)) _discreteResponsePairs.RemoveAt(i);
        pair.ColliderA.TryRemoveCollisionPair(pair.Id2, out _);
        pair.ColliderB.TryRemoveCollisionPairHolder(pair.Id1);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static ulong CreatePairKey(int firstId, int secondId)
    {
        if (firstId > secondId)
            (firstId, secondId) = (secondId, firstId);

        return ((ulong)(uint)firstId << 32) | (uint)secondId;
    }

    /// <summary>Spreads neighboring collider IDs across the processed set while comparing the full pair key.</summary>
    private sealed class ProcessedPairComparer : IEqualityComparer<ulong>
    {
        public static readonly ProcessedPairComparer Instance = new();

        public bool Equals(ulong x, ulong y) => x == y;

        // XOR of the two halves maps whole ranks of equally spaced neighbors to one bucket.
        public int GetHashCode(ulong key) =>
            SwiftHashTools.CombineHashCodes((int)(key >> 32), unchecked((int)key));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void GetStablePairKey(CollisionPair2D pair, out int minColliderId, out int maxColliderId)
    {
        int idA = pair.ColliderA.Id;
        int idB = pair.ColliderB.Id;
        if (idA <= idB)
        {
            minColliderId = idA;
            maxColliderId = idB;
            return;
        }

        minColliderId = idB;
        maxColliderId = idA;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void GetStableJointKey(Joint2D joint, out int minColliderId, out int maxColliderId)
    {
        int idA = joint.BodyA.Collider.Id;
        int idB = joint.BodyB.Collider.Id;
        if (idA <= idB)
        {
            minColliderId = idA;
            maxColliderId = idB;
            return;
        }

        minColliderId = idB;
        maxColliderId = idA;
    }

    private sealed class CollisionPair2DStableKeyComparer : IComparer<CollisionPair2D>
    {
        public int Compare(CollisionPair2D? left, CollisionPair2D? right)
        {
            GetStablePairKey(left!, out int leftMin, out int leftMax);
            GetStablePairKey(right!, out int rightMin, out int rightMax);

            int compare = leftMin.CompareTo(rightMin);
            return compare != 0 ? compare : leftMax.CompareTo(rightMax);
        }
    }

    private sealed class DiscreteIslandConstraint2DComparer : IComparer<DiscreteIslandConstraint2D>
    {
        public int Compare(DiscreteIslandConstraint2D left, DiscreteIslandConstraint2D right)
        {
            int compare = left.RootKey.CompareTo(right.RootKey);
            if (compare != 0)
                return compare;

            // Let joints constrain the velocity from every contact, even when
            // the impacting collider was registered after the joint endpoints.
            compare = ((byte)left.Kind).CompareTo((byte)right.Kind);
            if (compare != 0)
                return compare;

            compare = left.MinColliderId.CompareTo(right.MinColliderId);
            if (compare != 0)
                return compare;

            compare = left.MaxColliderId.CompareTo(right.MaxColliderId);
            return compare != 0 ? compare : left.JointId.CompareTo(right.JointId);
        }
    }

    private struct DiscreteIslandNode2D : IIslandNodeState
    {
        public DiscreteIslandNode2D(int index, SolidBody2D body)
        {
            BodyKey = body.DynamicId;
            Body = body;
            ParentIndex = index;
            RootKey = BodyKey;
        }

        public int BodyKey { get; }

        public SolidBody2D Body { get; }

        public int ParentIndex { get; set; }

        public int RootKey { get; set; }

        public bool IsAwakeForCollision => Body.IsAwakeForCollision;

        public void WakeFromCollision() => Body.WakeFromCollision();
    }

    private readonly struct DiscreteIslandConstraint2D
    {
        private DiscreteIslandConstraint2D(
            CollisionPair2D pair,
            Joint2D? joint,
            int rootKey,
            int minColliderId,
            int maxColliderId,
            int jointId)
        {
            Pair = pair;
            Joint = joint;
            RootKey = rootKey;
            MinColliderId = minColliderId;
            MaxColliderId = maxColliderId;
            JointId = jointId;
        }

        public static DiscreteIslandConstraint2D CreatePair(
            CollisionPair2D pair,
            int rootKey,
            int minColliderId,
            int maxColliderId) =>
            new(pair, null, rootKey, minColliderId, maxColliderId, 0);

        public static DiscreteIslandConstraint2D CreateJoint(
            Joint2D joint,
            int rootKey,
            int minColliderId,
            int maxColliderId) =>
            new(null!, joint, rootKey, minColliderId, maxColliderId, joint.Id);

        public DiscreteIslandConstraint2DKind Kind => Joint == null ? DiscreteIslandConstraint2DKind.Contact : DiscreteIslandConstraint2DKind.Joint;
        public CollisionPair2D Pair { get; }
        public Joint2D? Joint { get; }
        public int RootKey { get; }
        public int MinColliderId { get; }
        public int MaxColliderId { get; }
        public int JointId { get; }
    }

    private enum DiscreteIslandConstraint2DKind : byte
    {
        Contact = 0,
        Joint = 1
    }
}
