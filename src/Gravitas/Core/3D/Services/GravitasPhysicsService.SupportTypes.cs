//=======================================================================
// GravitasPhysicsService.SupportTypes.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using System.Runtime.CompilerServices;
using Gravitas.CollisionHandling;
using Gravitas.Constraints;

namespace Gravitas;

/// <content>Provides spatial pair ordering, body mobility checks, and response-island records and comparers.</content>
public sealed partial class GravitasPhysicsService
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsMovableIslandBody(SolidBody? body) => body?.HasSolverMobility == true;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasAwakeResponseParticipant(CollisionPair pair) =>
        IsAwakeIslandBody(pair.ColliderA.Body) || IsAwakeIslandBody(pair.ColliderB.Body);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsAwakeIslandBody(SolidBody? body) =>
        IsMovableIslandBody(body) && body!.IsAwakeForCollision;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void GetStablePairKey(CollisionPair pair, out int minColliderId, out int maxColliderId)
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
    private static void GetStableJointKey(Joint3D joint, out int minColliderId, out int maxColliderId)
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

    private sealed class CollisionPairStableKeyComparer : IComparer<CollisionPair>
    {
        public int Compare(CollisionPair? left, CollisionPair? right)
        {
            GetStablePairKey(left!, out int leftMin, out int leftMax);
            GetStablePairKey(right!, out int rightMin, out int rightMax);

            int compare = leftMin.CompareTo(rightMin);
            return compare != 0 ? compare : leftMax.CompareTo(rightMax);
        }
    }

    private sealed class DiscreteIslandConstraintComparer : IComparer<DiscreteIslandConstraint>
    {
        public int Compare(DiscreteIslandConstraint left, DiscreteIslandConstraint right)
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

    private struct DiscreteIslandNode : IIslandNodeState
    {
        public DiscreteIslandNode(int bodyKey, SolidBody body)
        {
            BodyKey = bodyKey;
            Body = body;
            ParentIndex = -1;
            RootKey = bodyKey;
        }

        public int BodyKey { get; }

        public SolidBody Body { get; }

        public int ParentIndex { get; set; }

        public int RootKey { get; set; }

        public bool IsAwakeForCollision => Body.IsAwakeForCollision;

        public void WakeFromCollision() => Body.WakeFromCollision();
    }

    private readonly struct DiscreteIslandConstraint
    {
        private DiscreteIslandConstraint(
            DiscreteIslandConstraintKind kind,
            CollisionPair pair,
            Joint3D? joint,
            int rootKey,
            int minColliderId,
            int maxColliderId,
            int jointId)
        {
            Kind = kind;
            Pair = pair;
            Joint = joint;
            RootKey = rootKey;
            MinColliderId = minColliderId;
            MaxColliderId = maxColliderId;
            JointId = jointId;
        }

        public static DiscreteIslandConstraint CreatePair(
            CollisionPair pair,
            int rootKey,
            int minColliderId,
            int maxColliderId) =>
            new(DiscreteIslandConstraintKind.Contact, pair, null, rootKey, minColliderId, maxColliderId, 0);

        public static DiscreteIslandConstraint CreateJoint(
            Joint3D joint,
            int rootKey,
            int minColliderId,
            int maxColliderId) =>
            new(DiscreteIslandConstraintKind.Joint, null!, joint, rootKey, minColliderId, maxColliderId, joint.Id);

        public DiscreteIslandConstraintKind Kind { get; }
        public CollisionPair Pair { get; }
        public Joint3D? Joint { get; }
        public int RootKey { get; }
        public int MinColliderId { get; }
        public int MaxColliderId { get; }
        public int JointId { get; }
    }

    private enum DiscreteIslandConstraintKind : byte
    {
        Contact = 0,
        Joint = 1
    }

    private int InactiveFrameThreshold => _context.FrameRate * 8;
}
