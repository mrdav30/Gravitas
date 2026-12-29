//=======================================================================
// GravitasPhysicsService.Response.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.CollisionHandling;
using Gravitas.Constraints;

namespace Gravitas;

/// <content>Queues spatial contact response and solves deterministic islands of contacts and joints.</content>
public sealed partial class GravitasPhysicsService
{
    internal int BodySlotCount => _dynamicBodies.PeakCount;

    internal int GetSleepSlot(SolidBody? body) => body?.HasSolverMobility == true
        && _dynamicBodies.TryGetValue(body.DynamicId, out SolidBody registered) && ReferenceEquals(body, registered)
        ? body.DynamicId : -1;

    internal bool AdvanceSleepCounters()
    {
        bool ready = false;
        foreach (SolidBody body in _dynamicBodies)
            ready |= body.AdvanceSleepCounter();
        return ready;
    }

    internal void BlockUnreadySleepIslands(SleepIslands islands, bool advanced)
    {
        foreach (SolidBody body in _dynamicBodies)
            if (!body.IsSleeping && (!advanced || !body.ReadyForAutomaticSleep))
                islands.Block(body.DynamicId);
    }

    internal void SleepReadyIslands(SleepIslands islands)
    {
        foreach (SolidBody body in _dynamicBodies)
            if (!body.IsSleeping && islands.CanSleep(body.DynamicId))
                body.Sleep();
    }

    internal void JoinSleepIslands(SleepIslands islands)
    {
        foreach (CollisionPairLifetimeToken token in _activeCollisionPairs)
            JoinContact(token);
        // A nested late step can run while an outer notification owns tokens.
        foreach (CollisionPairLifetimeToken token in _activeCollisionPairSnapshot)
            JoinContact(token);

        GravitasConstraint3DService constraints = _context.Constraints3D;
        for (int id = 1; id <= constraints.PeakJointCount; id++)
            if (constraints.TryGetJointForSolver(id, out Joint3D? joint))
                islands.Join(GetSleepSlot(joint!.BodyA), GetSleepSlot(joint.BodyB));

        void JoinContact(CollisionPairLifetimeToken token)
        {
            CollisionPair pair = token.Pair;
            if (!token.IsCurrentLifetime || !pair.Active || !pair.Manifold.HasContact)
                return;

            int first = GetSleepSlot(pair.ColliderA.Body);
            int second = GetSleepSlot(pair.ColliderB.Body);
            if (first >= 0 && second >= 0 && !pair.ColliderA.IsTrigger && !pair.ColliderB.IsTrigger
                && RequireCollisionPair(pair.ColliderA, pair.ColliderB))
                islands.Join(first, second);
        }
    }

    internal void QueueDiscreteResponsePair(CollisionPair pair)
    {
        ChronicleGuard.ThrowIfNull(pair, nameof(pair));
        _discreteResponsePairs.Add(pair);
    }

    private void SolveDiscreteResponsePairs()
    {
        bool hasJoints = _context.Constraints3D.HasActiveJoints;
        if (_discreteResponsePairs.Count == 0 && !hasJoints)
            return;

        if (!hasJoints && _discreteResponsePairs.Count == 1)
        {
            CollisionPair pair = _discreteResponsePairs[0];
            if (!HasAwakeResponseParticipant(pair))
                return;

            pair.WakeSleepingBodiesForCollision();
            CollisionResponse.CalculateImpulse(pair);
            return;
        }

        // Union chooses the smallest body key regardless of pair order.
        // Sort the final constraints once their island keys are known.
        bool isolated = !hasJoints && TryBuildSingleBodyIslands();
        if (!isolated)
            BuildDiscreteIslands();
        if (_discreteIslandConstraints.Count == 0)
            return;

        _discreteIslandConstraints.SortInPlace(IslandConstraintComparer);

        // Reserve an upper bound for a later connected encounter. Each
        // isolated constraint contributes at most one distinct movable body.
        if (isolated)
            _discreteIslandNodes.EnsureCapacity(_discreteIslandConstraints.Count);
        else
            IslandGraphUtility.GroupForWake(_discreteIslandNodes);

        int nodeStart = 0;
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

            bool awake = isolated
                ? HasAwakeResponseParticipant(_discreteIslandConstraints[start].Pair)
                : IslandGraphUtility.WakeBodies(_discreteIslandNodes, rootKey, ref nodeStart);
            if (awake)
                SolveDiscreteIslandRange(start, end);

            start = end;
        }
    }

    // Without joints or contacts linking movable bodies, each body's ID is
    // already the island root. A one-body island cannot wake another body.
    private bool TryBuildSingleBodyIslands()
    {
        _discreteIslandConstraints.FastClear();
        foreach (CollisionPair pair in _discreteResponsePairs.AsReadOnlySpan())
        {
            SolidBody? a = pair.ColliderA.Body;
            SolidBody? b = pair.ColliderB.Body;
            bool movableA = IsMovableIslandBody(a);
            bool movableB = IsMovableIslandBody(b);
            if (movableA && movableB)
                return false;
            if (movableA || movableB)
                AddPairConstraint(pair, movableA ? a!.DynamicId : b!.DynamicId);
        }

        return true;
    }

    private void BuildDiscreteIslands()
    {
        _discreteIslandNodes.FastClear();
        _discreteIslandConstraints.FastClear();

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair pair = _discreteResponsePairs[i];
            JoinIslandBodies(pair.ColliderA.Body, pair.ColliderB.Body);
        }

        JoinJointIslandBodies();
        if (_discreteIslandNodes.Count == 0)
            return;

        IslandGraphUtility.CompressRoots(_discreteIslandNodes);

        for (int i = 0; i < _discreteResponsePairs.Count; i++)
        {
            CollisionPair pair = _discreteResponsePairs[i];
            int rootKey = ResolveConstraintRootKey(pair.ColliderA.Body, pair.ColliderB.Body);
            if (rootKey < 0)
                continue;

            AddPairConstraint(pair, rootKey);
        }

        AddJointIslandConstraints();
    }

    private void AddPairConstraint(CollisionPair pair, int rootKey)
    {
        GetStablePairKey(pair, out int min, out int max);
        _discreteIslandConstraints.Add(DiscreteIslandConstraint.CreatePair(pair, rootKey, min, max));
    }

    private void JoinJointIslandBodies()
    {
        GravitasConstraint3DService constraints = _context.Constraints3D;
        for (int jointId = 1; jointId <= constraints.PeakJointCount; jointId++)
        {
            if (!constraints.TryGetJointForSolver(jointId, out Joint3D? joint))
                continue;

            JoinIslandBodies(joint!.BodyA, joint.BodyB);
        }
    }

    private void AddJointIslandConstraints()
    {
        GravitasConstraint3DService constraints = _context.Constraints3D;
        for (int jointId = 1; jointId <= constraints.PeakJointCount; jointId++)
        {
            if (!constraints.TryGetJointForSolver(jointId, out Joint3D? joint))
                continue;

            int rootKey = ResolveConstraintRootKey(joint!.BodyA, joint.BodyB);

            GetStableJointKey(joint, out int minColliderId, out int maxColliderId);
            _discreteIslandConstraints.Add(DiscreteIslandConstraint.CreateJoint(
                joint,
                rootKey,
                minColliderId,
                maxColliderId));
        }
    }

    private void JoinIslandBodies(SolidBody? first, SolidBody? second) =>
        IslandGraphUtility.UnionIfMovable(_discreteIslandNodes, GetOrAddIslandNode(first), GetOrAddIslandNode(second));

    private int GetOrAddIslandNode(SolidBody? body)
    {
        if (!IsMovableIslandBody(body))
            return -1;

        int index = body!.IslandNodeHint;
        if ((uint)index < (uint)_discreteIslandNodes.Count && ReferenceEquals(_discreteIslandNodes[index].Body, body))
            return index;

        index = _discreteIslandNodes.Count;
        _discreteIslandNodes.Add(new DiscreteIslandNode(index, body));
        body.IslandNodeHint = index;
        return index;
    }

    // Every movable endpoint has just been indexed. Consume the indices
    // before GroupForWake reorders the list by root and body ID.
    private int ResolveConstraintRootKey(SolidBody? first, SolidBody? second) =>
        IslandGraphUtility.ResolveConstraintRootKey(_discreteIslandNodes,
            IsMovableIslandBody(first) ? first!.IslandNodeHint : -1,
            IsMovableIslandBody(second) ? second!.IslandNodeHint : -1);

    private void SolveDiscreteIslandRange(int start, int end)
    {
        if (end - start == 1
            && _discreteIslandConstraints[start].Kind == DiscreteIslandConstraintKind.Contact)
        {
            CollisionResponse.CalculateImpulse(_discreteIslandConstraints[start].Pair);
            return;
        }

        // Restitution targets belong to the incoming island state. Capture all
        // contacts before any contact or joint warm start changes shared bodies.
        for (int i = start; i < end; i++)
        {
            DiscreteIslandConstraint constraint = _discreteIslandConstraints[i];
            if (constraint.Kind == DiscreteIslandConstraintKind.Contact)
                CollisionResponse.PrepareSolve(constraint.Pair);
        }

        bool correctedPositions = false;
        bool seededNormals = end - start == 2
            && _discreteIslandConstraints[start].Kind == DiscreteIslandConstraintKind.Contact
            && _discreteIslandConstraints[start + 1].Kind == DiscreteIslandConstraintKind.Contact
            && CollisionResponse.TrySeedSupportedIslandNormals(
                _discreteIslandConstraints[start].Pair, _discreteIslandConstraints[start + 1].Pair,
                out correctedPositions);
        Fixed64 linearCorrectionRate = GetJointLinearCorrectionRate(start, end);
        int iterations = _context.Settings.DiscreteSolverIterations;
        for (int iteration = 0; iteration < iterations; iteration++)
        {
            // Only a complete refinement sweep can prove a fixed point. A later
            // row may change a shared body even when the first rows did nothing.
            bool unchanged = iteration != 0;
            bool applyCachedImpulse = iteration == 0;
            bool applyPositionCorrection = iteration == 0;
            for (int i = start; i < end; i++)
            {
                DiscreteIslandConstraint constraint = _discreteIslandConstraints[i];
                if (constraint.Kind == DiscreteIslandConstraintKind.Contact)
                {
                    unchanged &= CollisionResponse.CalculateImpulse(
                        constraint.Pair,
                        applyCachedImpulse && !seededNormals,
                        applyPositionCorrection && !correctedPositions);
                }
                else
                {
                    unchanged = false;
                    JointSolver3D.Solve(constraint.Joint!, applyCachedImpulse, linearCorrectionRate);
                }
            }
            if (unchanged)
                break;
        }

        // These pre-solve velocities and lever positions are phase-local scratch,
        // not state carried into the next frame or a retained pair's replay hash.
        for (int i = start; i < end; i++)
        {
            DiscreteIslandConstraint constraint = _discreteIslandConstraints[i];
            if (constraint.Kind == DiscreteIslandConstraintKind.Contact)
                constraint.Pair.ResponseSnapshot = default;
        }
    }

    private Fixed64 GetJointLinearCorrectionRate(int start, int end)
    {
        Fixed64 distance = Fixed64.Zero;
        for (int i = start; i < end; i++)
        {
            DiscreteIslandConstraint constraint = _discreteIslandConstraints[i];
            if (constraint.Kind != DiscreteIslandConstraintKind.Joint)
                continue;
            if (!JointSolver3D.TryGetLinearCorrectionDistance(constraint.Joint!, out Fixed64 error))
                continue;
            if (!Fixed64.TryAdd(distance, error, out distance))
                return Fixed64.Zero;
        }

        // Bound the connected chain's total repair demand before individual bodies reach their speed cap.
        Fixed64 rate = _context.InvDeltaTime;
        Fixed64 speed = _context.Environment.MaxSpeed;
        return Fixed64.TryMultiplyDivide(distance, rate, Fixed64.One, out Fixed64 demand) && demand <= speed
            ? rate : speed / distance;
    }

}
