//=======================================================================
// GravitasMixedCollisionService.Response.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;

namespace Gravitas;

/// <content>Builds mixed islands and solves every retained contact constraint.</content>
internal sealed partial class GravitasMixedCollisionService
{
    internal void JoinSleepIslands(SleepIslands islands, int planarOffset, bool includePotentialFriction = false)
    {
        foreach (var entry in _pairs)
        {
            CollisionPairMixed pair = entry.Value;
            if (!pair.Manifold.HasContact)
                continue;

            int spatial = _context.Physics.GetSleepSlot(pair.Collider3D.Body);
            int planar = _context.Physics2D.GetSleepSlot(pair.Collider2D.Body, planarOffset);
            if (spatial >= 0 && planar >= 0 && !pair.Collider3D.IsTrigger && !pair.Collider2D.IsTrigger
                && RequireCollisionPair(pair.Collider3D, pair.Collider2D)
                && (includePotentialFriction || pair.AppliedPlanarFriction || CollisionResponseMixed.HasPlanarNormal(pair.Manifold)))
                islands.Join(spatial, planar);
        }
    }

    private void SolveMixedResponsePairs()
    {
        // A later member callback can retire a previously queued carrier or supplier.
        for (int i = _mixedResponsePairs.Count - 1; i >= 0; i--)
        {
            CollisionPairMixed pair = _mixedResponsePairs[i];
            bool current = IsCurrentPair(new MixedPairLifetimeToken(pair))
                && !pair.Collider3D.IsTrigger && !pair.Collider2D.IsTrigger
                && RequireCollisionPair(pair.Collider3D, pair.Collider2D);
            if (current && !pair.HasCurrentManifoldCache)
            {
                ContactManifold rebuilt = _context.CollisionScratch.MixedManifold;
                current = CollisionDetectionMixed.TryBuildDiscreteManifold(pair.Collider3D, pair.Collider2D, rebuilt);
                if (current) pair.MarkResting(_context.FrameCount, rebuilt);
            }
            if (!current || !pair.Manifold.HasContact) _mixedResponsePairs.RemoveAt(i);
        }
        if (_mixedResponsePairs.Count == 0)
            return;

        if (_mixedResponsePairs.Count == 1)
        {
            SolveSinglePair(_mixedResponsePairs[0]);
            return;
        }

        _mixedResponsePairs.SortInPlace(ResponsePairComparer);
        BuildMixedIslands();
        if (_mixedIslandConstraints.Count == 0)
            return;

        _mixedIslandConstraints.SortInPlace(IslandConstraintComparer);

        int start = 0;
        while (start < _mixedIslandConstraints.Count)
        {
            int rootKey = _mixedIslandConstraints[start].RootKey;
            int end = start + 1;
            while (end < _mixedIslandConstraints.Count
                && _mixedIslandConstraints[end].RootKey == rootKey)
            {
                end++;
            }

            SolveMixedIslandRange(rootKey, start, end);

            start = end;
        }
    }

    private void BuildMixedIslands()
    {
        _mixedIslandNodes.FastClear();
        _mixedIslandConstraints.FastClear();

        for (int i = 0; i < _mixedResponsePairs.Count; i++)
        {
            CollisionPairMixed pair = _mixedResponsePairs[i];
            AddMixedIslandNodeIfMovable(pair.Collider3D.Body);
            AddMixedIslandNodeIfMovable(pair.Collider2D.Body);
        }

        SortAndDeduplicateMixedIslandNodes();
        if (_mixedIslandNodes.Count == 0)
            return;

        bool hasVerticalPair = false;
        for (int i = 0; i < _mixedResponsePairs.Count; i++)
        {
            CollisionPairMixed pair = _mixedResponsePairs[i];
            int node3D = FindMixedIslandNode(pair.Collider3D.Body);
            int node2D = FindMixedIslandNode(pair.Collider2D.Body);
            if (node3D < 0 || node2D < 0)
                continue;
            if (CollisionResponseMixed.HasPlanarNormal(pair.Manifold))
                UnionMixedIslandNodes(node3D, node2D);
            else
                hasVerticalPair = true;
        }

        CompressMixedIslandRoots();
        WakeNormalComponents();
        if (hasVerticalPair)
            JoinFrictionConstraints();

        for (int i = 0; i < _mixedResponsePairs.Count; i++)
        {
            CollisionPairMixed pair = _mixedResponsePairs[i];
            int node3D = FindMixedIslandNode(pair.Collider3D.Body);
            int node2D = FindMixedIslandNode(pair.Collider2D.Body);
            int rootKey = ResolveMixedConstraintRootKey(node3D, node2D);
            if (rootKey < 0)
                continue;

            _mixedIslandConstraints.Add(new MixedIslandConstraint(pair, rootKey, pair.Key));
        }
    }

    private void WakeNormalComponents()
    {
        // After compression each node points directly at its root. Propagate
        // wake through normal constraints before adding possible friction links.
        foreach (MixedIslandNode node in _mixedIslandNodes)
            if (node.IsAwakeForCollision)
                _mixedIslandNodes[node.ParentIndex].WakeFromCollision();
        foreach (MixedIslandNode node in _mixedIslandNodes)
            if (_mixedIslandNodes[node.ParentIndex].IsAwakeForCollision)
                node.WakeFromCollision();
    }

    private void JoinFrictionConstraints()
    {
        // Two riders acting on one mobile slab must iterate against the same
        // slab velocity. Only actual tangent deltas wake a sleeping slab.
        foreach (CollisionPairMixed pair in _mixedResponsePairs)
        {
            int spatial = FindMixedIslandNode(pair.Collider3D.Body);
            int planar = FindMixedIslandNode(pair.Collider2D.Body);
            if (spatial < 0 || planar < 0 || !_mixedIslandNodes[spatial].IsAwakeForCollision
                || _mixedIslandNodes[spatial].RootKey == _mixedIslandNodes[planar].RootKey)
                continue;
            foreach (ManifoldContact row in pair.Manifold)
            {
                PhysicsMaterial.CombineFriction(
                    row.HasMaterialOverride ? row.MaterialA : pair.Collider3D.Material,
                    row.HasMaterialOverride ? row.MaterialB : pair.Collider2D.Material,
                    out Fixed64 friction, out _);
                if (friction == Fixed64.Zero) continue;
                UnionMixedIslandNodes(spatial, planar);
                break;
            }
        }
        CompressMixedIslandRoots();
    }

    private void AddMixedIslandNodeIfMovable(SolidBody? body)
    {
        if (!IsMovableMixedIslandBody(body))
            return;

        _mixedIslandNodes.Add(new MixedIslandNode(Create3DBodyKey(body!), body!, null));
    }

    private void AddMixedIslandNodeIfMovable(SolidBody2D? body)
    {
        if (!IsMovableMixedIslandBody(body))
            return;

        _mixedIslandNodes.Add(new MixedIslandNode(Create2DBodyKey(body!), null, body!));
    }

    private void SortAndDeduplicateMixedIslandNodes() =>
        IslandGraphUtility.SortAndDeduplicate(_mixedIslandNodes, IslandNodeComparer);

    private int FindMixedIslandNode(SolidBody? body)
    {
        if (!IsMovableMixedIslandBody(body))
            return -1;

        return FindMixedIslandNode(Create3DBodyKey(body!));
    }

    private int FindMixedIslandNode(SolidBody2D? body)
    {
        if (!IsMovableMixedIslandBody(body))
            return -1;

        return FindMixedIslandNode(Create2DBodyKey(body!));
    }

    private int FindMixedIslandNode(int key) =>
        IslandGraphUtility.Find(_mixedIslandNodes, key);

    private void UnionMixedIslandNodes(int nodeA, int nodeB) =>
        IslandGraphUtility.Union(_mixedIslandNodes, nodeA, nodeB);

    private void CompressMixedIslandRoots() =>
        IslandGraphUtility.CompressRoots(_mixedIslandNodes);

    private int ResolveMixedConstraintRootKey(int node3D, int node2D) =>
        IslandGraphUtility.ResolveConstraintRootKey(_mixedIslandNodes, node3D, node2D);

    private static void SolveSinglePair(CollisionPairMixed pair)
    {
        if (!pair.TryActivateForResponse())
            return;
        CollisionResponseMixed.ResolveManifold(pair);
    }

    private void SolveMixedIslandRange(int rootKey, int start, int end)
    {
        if (end - start == 1)
        {
            SolveSinglePair(_mixedIslandConstraints[start].Pair);
            return;
        }

        int firstAwake = start;
        while (firstAwake < end && !_mixedIslandConstraints[firstAwake].Pair.TryActivateForResponse())
            firstAwake++;
        if (firstAwake == end)
            return;

        // Snapshot every pair before the first row changes an island participant.
        for (int i = start; i < end; i++)
            CollisionResponseMixed.PrepareSolve(_mixedIslandConstraints[i].Pair);
        int iterationLimit = _context.Settings.DiscreteSolverIterations;
        int iterationsUsed = 0;
        for (int iteration = 0; iteration < iterationLimit; iteration++)
        {
            bool applyPositionCorrection = iteration == 0;
            for (int i = start; i < end; i++)
            {
                CollisionPairMixed pair = _mixedIslandConstraints[i].Pair;
                // A sleeping side contact can become active after a cap row
                // transfers motion to its slab, even on a later iteration.
                if (!pair.TryActivateForResponse())
                    continue;
                CollisionResponseMixed.ResolveManifold(
                    pair,
                    iteration,
                    iterationLimit,
                    applyPositionCorrection);
            }

            iterationsUsed = iteration + 1;
        }
        for (int i = start; i < end; i++)
            _mixedIslandConstraints[i].Pair.ResponseSnapshot = default;

        _context.Diagnostics.EmitMixedResponseIsland(
            rootKey,
            end - start,
            iterationsUsed,
            iterationsUsed >= iterationLimit);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasAwakeMovableParticipant(LSCollider collider3D, LSCollider2D collider2D) =>
        collider3D.Body?.IsAwakeForCollision == true || collider2D.Body?.IsAwakeForCollision == true;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsMovableMixedIslandBody(SolidBody? body) =>
        body != null && body.DynamicId >= 0 && body.HasSolverMobility;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsMovableMixedIslandBody(SolidBody2D? body) =>
        body != null && body.DynamicId >= 0 && body.HasSolverMobility;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Create3DBodyKey(SolidBody body) =>
        body.DynamicId << 1;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static int Create2DBodyKey(SolidBody2D body) =>
        (body.DynamicId << 1) | 1;

}
