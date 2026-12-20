//=======================================================================
// GravitasPhysics2DService.Response.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Gravitas.CollisionHandling;
using Gravitas.Constraints;

namespace Gravitas;

/// <content>Groups planar contacts and joints into islands and solves each island in deterministic order.</content>
public sealed partial class GravitasPhysics2DService
{
    internal int BodySlotCount => _dynamicBodies.PeakCount;

    internal int GetSleepSlot(SolidBody2D? body, int offset) => body?.HasSolverMobility == true
        && TryGetDynamicBody(body.DynamicId, out SolidBody2D registered) && ReferenceEquals(body, registered)
        ? offset + body.DynamicId : -1;

    internal bool AdvanceSleepCounters()
    {
        bool ready = false;
        foreach (SolidBody2D body in _dynamicBodies)
            ready |= body.AdvanceSleepCounter();
        return ready;
    }

    internal void BlockUnreadySleepIslands(SleepIslands islands, int offset, bool advanced)
    {
        foreach (SolidBody2D body in _dynamicBodies)
            if (!body.IsSleeping && (!advanced || !body.ReadyForAutomaticSleep))
                islands.Block(offset + body.DynamicId);
    }

    internal void SleepReadyIslands(SleepIslands islands, int offset)
    {
        foreach (SolidBody2D body in _dynamicBodies)
            if (!body.IsSleeping && islands.CanSleep(offset + body.DynamicId))
                body.Sleep();
    }

    internal void JoinSleepIslands(SleepIslands islands, int offset)
    {
        foreach (var entry in _pairs)
        {
            CollisionPair2D pair = entry.Value;
            if (!pair.HasResponse)
                continue;

            int first = GetSleepSlot(pair.ColliderA.Body, offset);
            int second = GetSleepSlot(pair.ColliderB.Body, offset);
            if (first >= 0 && second >= 0 && !pair.ColliderA.IsTrigger && !pair.ColliderB.IsTrigger
                && RequireCollisionPair(pair.ColliderA, pair.ColliderB))
                islands.Join(first, second);
        }

        GravitasConstraint2DService constraints = _context.Constraints2D;
        for (int id = 1; id <= constraints.PeakJointCount; id++)
            if (constraints.TryGetJointForSolver(id, out Joint2D? joint))
                islands.Join(GetSleepSlot(joint!.BodyA, offset), GetSleepSlot(joint.BodyB, offset));

    }

    private void SolveDiscreteResponsePairs()
    {
        // Later pair callbacks can retire a previously queued row's supplier.
        for (int i = _discreteResponsePairs.Count - 1; i >= 0; i--)
        {
            CollisionPair2D pair = _discreteResponsePairs[i];
            if (!IsCurrentResponsePair(CreatePairKey(pair.Id1, pair.Id2), pair))
                _discreteResponsePairs.RemoveAt(i);
        }
        bool hasJoints = _context.Constraints2D.HasActiveJoints;
        if (_discreteResponsePairs.Count == 0 && !hasJoints)
            return;

        if (!hasJoints && _discreteResponsePairs.Count == 1)
        {
            CollisionPair2D pair = _discreteResponsePairs[0];
            if (!HasAwakeResponseParticipant(pair))
                return;

            pair.WakeSleepingBodiesForCollision();
            CollisionResponse2D.Resolve(pair);
            return;
        }

        if (_discreteResponsePairs.Count > 1)
            _discreteResponsePairs.SortInPlace(ResponsePairComparer);
        BuildDiscreteIslands();
        if (_discreteIslandConstraints.Count == 0)
            return;

        _discreteIslandConstraints.SortInPlace(IslandConstraintComparer);

        int start = 0;
        while (start < _discreteIslandConstraints.Count)
        {
            int rootKey = _discreteIslandConstraints[start].RootKey;
            int end = start + 1;
            while (end < _discreteIslandConstraints.Count
                && _discreteIslandConstraints[end].RootKey == rootKey)
            {
                end++;
            }

            if (WakeIslandBodies(rootKey))
                SolveDiscreteIslandRange(start, end);

            start = end;
        }
    }

    private void BuildDiscreteIslands()
    {
        _discreteIslandNodes.FastClear();
        _discreteIslandConstraints.FastClear();

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair2D pair = _discreteResponsePairs[i];
            AddIslandNodeIfMovable(pair.ColliderA.Body);
            AddIslandNodeIfMovable(pair.ColliderB.Body);
        }

        AddJointIslandNodes();

        SortAndDeduplicateIslandNodes();
        if (_discreteIslandNodes.Count == 0)
            return;

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair2D pair = _discreteResponsePairs[i];
            int nodeA = FindIslandNode(pair.ColliderA.Body);
            int nodeB = FindIslandNode(pair.ColliderB.Body);
            if (nodeA >= 0 && nodeB >= 0)
                UnionIslandNodes(nodeA, nodeB);
        }

        UnionJointIslandNodes();

        CompressIslandRoots();

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair2D pair = _discreteResponsePairs[i];
            int nodeA = FindIslandNode(pair.ColliderA.Body);
            int nodeB = FindIslandNode(pair.ColliderB.Body);
            int rootKey = ResolveConstraintRootKey(nodeA, nodeB);
            if (rootKey < 0)
                continue;

            GetStablePairKey(pair, out int minColliderId, out int maxColliderId);
            _discreteIslandConstraints.Add(DiscreteIslandConstraint2D.CreatePair(
                pair,
                rootKey,
                minColliderId,
                maxColliderId));
        }

        AddJointIslandConstraints();
    }

    private void AddJointIslandNodes()
    {
        GravitasConstraint2DService constraints = _context.Constraints2D;
        for (int jointId = 1; jointId <= constraints.PeakJointCount; jointId++)
        {
            if (!constraints.TryGetJointForSolver(jointId, out Joint2D? joint))
                continue;

            AddIslandNodeIfMovable(joint!.BodyA);
            AddIslandNodeIfMovable(joint.BodyB);
        }
    }

    private void UnionJointIslandNodes()
    {
        GravitasConstraint2DService constraints = _context.Constraints2D;
        for (int jointId = 1; jointId <= constraints.PeakJointCount; jointId++)
        {
            if (!constraints.TryGetJointForSolver(jointId, out Joint2D? joint))
                continue;

            int nodeA = FindIslandNode(joint!.BodyA);
            int nodeB = FindIslandNode(joint.BodyB);
            if (nodeA >= 0 && nodeB >= 0)
                UnionIslandNodes(nodeA, nodeB);
        }
    }

    private void AddJointIslandConstraints()
    {
        GravitasConstraint2DService constraints = _context.Constraints2D;
        for (int jointId = 1; jointId <= constraints.PeakJointCount; jointId++)
        {
            if (!constraints.TryGetJointForSolver(jointId, out Joint2D? joint))
                continue;

            int nodeA = FindIslandNode(joint!.BodyA);
            int nodeB = FindIslandNode(joint.BodyB);
            int rootKey = ResolveConstraintRootKey(nodeA, nodeB);

            GetStableJointKey(joint, out int minColliderId, out int maxColliderId);
            _discreteIslandConstraints.Add(DiscreteIslandConstraint2D.CreateJoint(
                joint,
                rootKey,
                minColliderId,
                maxColliderId));
        }
    }

    private void AddIslandNodeIfMovable(SolidBody2D? body)
    {
        if (!IsMovableIslandBody(body))
            return;

        _discreteIslandNodes.Add(new DiscreteIslandNode2D(body!.DynamicId, body));
    }

    private void SortAndDeduplicateIslandNodes() =>
        IslandGraphUtility.SortAndDeduplicate(_discreteIslandNodes, IslandNodeComparer);

    private int FindIslandNode(SolidBody2D? body)
    {
        if (!IsMovableIslandBody(body))
            return -1;

        return IslandGraphUtility.Find(_discreteIslandNodes, body!.DynamicId);
    }

    private void UnionIslandNodes(int nodeA, int nodeB) =>
        IslandGraphUtility.Union(_discreteIslandNodes, nodeA, nodeB);

    private void CompressIslandRoots() =>
        IslandGraphUtility.CompressRoots(_discreteIslandNodes);

    private int ResolveConstraintRootKey(int nodeA, int nodeB) =>
        IslandGraphUtility.ResolveConstraintRootKey(_discreteIslandNodes, nodeA, nodeB);

    private bool WakeIslandBodies(int rootKey) =>
        IslandGraphUtility.WakeBodies(_discreteIslandNodes, rootKey);

    // Keep up to 6.25 KiB of incoming motion local. Larger islands reuse
    // one context buffer. These value-only rows are overwritten before use.
    private const int StackContactCapacity = 32;
    private ContactSolveState2D[] _largeIslandMotion = Array.Empty<ContactSolveState2D>();

    private void SolveDiscreteIslandRange(int start, int end)
    {
        if (end - start == 1 && _discreteIslandConstraints[start].Kind == DiscreteIslandConstraint2DKind.Contact)
        {
            CollisionResponse2D.Resolve(_discreteIslandConstraints[start].Pair);
            return;
        }

        int capacity = Math.Min(end - start, _discreteResponsePairs.Count);
        Span<ContactSolveState2D> incoming = capacity <= StackContactCapacity
            ? stackalloc ContactSolveState2D[capacity]
            : GetLargeIslandMotion(capacity);

        // Snapshot contact rows in sweep order before any joint or contact
        // changes the incoming motion. Joints consume no snapshot slots.
        int count = 0;
        for (int i = start; i < end; i++)
        {
            DiscreteIslandConstraint2D constraint = _discreteIslandConstraints[i];
            if (constraint.Kind == DiscreteIslandConstraint2DKind.Contact)
                incoming[count++] = CollisionResponse2D.CaptureIncoming(constraint.Pair);
        }
        SolvePreparedIslandRange(start, end, incoming[..count]);
    }

    private Span<ContactSolveState2D> GetLargeIslandMotion(int capacity)
    {
        if (capacity > _largeIslandMotion.Length)
            _largeIslandMotion = new ContactSolveState2D[Math.Max(capacity, _largeIslandMotion.Length * 2)];
        return _largeIslandMotion;
    }

    private void SolvePreparedIslandRange(int start, int end, ReadOnlySpan<ContactSolveState2D> incoming)
    {
        bool seededNormals = end - start == 2
            && _discreteIslandConstraints[start].Kind == DiscreteIslandConstraint2DKind.Contact
            && _discreteIslandConstraints[start + 1].Kind == DiscreteIslandConstraint2DKind.Contact
            && CollisionResponse2D.TrySeedSupportedIslandNormals(
                _discreteIslandConstraints[start].Pair, _discreteIslandConstraints[start + 1].Pair);
        int iterations = _context.Settings.DiscreteSolverIterations;
        for (int iteration = 0; iteration < iterations; iteration++)
        {
            int contact = 0;
            bool prepare = iteration == 0 && !seededNormals;
            for (int i = start; i < end; i++)
            {
                DiscreteIslandConstraint2D constraint = _discreteIslandConstraints[i];
                if (constraint.Kind == DiscreteIslandConstraint2DKind.Contact)
                {
                    CollisionResponse2D.ResolvePrepared(
                        constraint.Pair, incoming[contact++],
                        applyCachedImpulse: prepare,
                        applyPositionCorrection: prepare);
                }
                else
                    JointSolver2D.Solve(constraint.Joint!, prepare);
            }
        }
        // Use the incoming normals and depths together after the velocity refinement.
        if (seededNormals)
            CollisionResponse2D.CorrectSeededSupportPositions(
                _discreteIslandConstraints[start].Pair, _discreteIslandConstraints[start + 1].Pair);
    }
}
