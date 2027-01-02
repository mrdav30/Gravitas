//=======================================================================
// GravitasPhysics2DService.ContinuousCollision.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas;

/// <content>Maintains planar sweep candidates and coordinates continuous collision handoffs and iteration limits.</content>
public sealed partial class GravitasPhysics2DService
{
    // The rotational preflight and the following sweep often cover identical bounds.
    // Reuse the spatial lookup only. Lifetimes, shadowing and motion still need checking.
    private DynamicCcdPlanarBounds? _lastPlanarQuery;

    // A mixed sweep can prepare a paused service's candidates without advancing its bodies.
    private long _processedMotionToken = -1;

    internal bool HasProcessedMotion(SolidBody2D body) =>
        _processedMotionToken == _context.LateSimulateToken && _processedContinuousCollisionBodies.Contains(body);

    internal void RefreshChangedMotion(SolidBody2D body)
    {
        if (_continuousCollisionPreparedToken != _context.LateSimulateToken
            || body.DynamicId < 0 || !TryGetContinuousCollisionCandidate(body.DynamicId, out _)
            || (HasProcessedMotion(body) && !body.HasPendingContinuousMotion))
            return;

        body.ReviseContinuousCollisionMotion();
        RefreshContinuousCollisionCandidate(body);
        // Stationary kinematics use the partition sweep, which may already
        // have cached its opposite-dimension refresh for this step.
        if (_continuousCollisionPreparedMixedIndex && body.IsKinematic)
            _context.MixedCollisions.Refresh2DColliderPartition(body.Collider, rebuildShape: false);
    }

    internal void PrepareContinuousCollisionFrame()
    {
        long token = _context.LateSimulateToken;
        bool buildMixedIndex = _context.Settings.RuntimeMode.RunsMixedContacts();
        if (_continuousCollisionPreparedToken == token
            && _continuousCollisionPreparedMixedIndex == buildMixedIndex)
        {
            return;
        }

        // A ground callback may redirect a body already in this index.
        using var changes = _context.CaptureMotionChanges();
        _lastPlanarQuery = null;
        _planarContinuousCollisionCandidates.Clear();
        _dirtyPlanarContinuousCollisionCandidates.Clear();
        _dirtyPlanarContinuousCollisionBodies.FastClear();
        _dirtyPlanarContinuousCollisionBodySet.Clear();
        _mixedContinuousCollisionCandidates.Clear();
        _dirtyMixedContinuousCollisionCandidates.Clear();
        int bodyLimit = _dynamicBodies.PeakCount;
        for (int i = 0; i < bodyLimit; i++)
        {
            if (_dynamicBodies.TryGetValue(i, out SolidBody2D body)
                && body.EnsureContinuousCollisionFramePrepared(token, refreshGroundSupport: true))
            {
                AddContinuousCollisionCandidate(body, buildMixedIndex);
            }
        }

        // Ground callbacks during preparation can themselves use query scratch.
        _lastPlanarQuery = null;
        _continuousCollisionPreparedToken = token;
        _continuousCollisionPreparedMixedIndex = buildMixedIndex;
        changes.Publish();
    }

    private void AddContinuousCollisionCandidate(SolidBody2D body, bool buildMixedIndex)
    {
        Fixed64 planarRadius = body.ResolveContinuousCollisionProxyRadius();
        if (planarRadius <= Fixed64.Epsilon)
            return;

        _continuousCollisionCandidateLifetimes[body.DynamicId] =
            new ColliderLifetimeToken2D(body.Collider);
        _planarContinuousCollisionCandidates.Add(
            body.DynamicId,
            DynamicCcdCandidateIndex2D.CreateBoundsBetween(
                body.ContinuousCollisionFrameStart,
                body.ContinuousCollisionFrameEnd,
                planarRadius));
        body.InitialContinuousCollisionPathIndexed = true;

        if (!buildMixedIndex)
            return;

        _mixedContinuousCollisionCandidates.Add(
            body.DynamicId,
            body.ResolveMixedContinuousCollisionTrajectoryBounds(planarRadius));
    }

    /// <summary>Returns borrowed IDs. Read without modifying until the next planar or mixed query.</summary>
    internal SwiftList<int> QueryPlanarContinuousCollisionCandidates(DynamicCcdPlanarBounds sourceBounds)
    {
        PrepareContinuousCollisionFrame();
        if (!MatchesLastPlanarQuery(sourceBounds))
        {
            _lastPlanarQuery = null;
            _planarContinuousCollisionCandidates.Query(sourceBounds, _continuousCollisionCandidateIds);
            _dirtyPlanarContinuousCollisionCandidates.Query(sourceBounds, _dirtyContinuousCollisionCandidateIds);
            _lastPlanarQuery = sourceBounds;
        }

        return MergeContinuousCollisionCandidateIds();
    }

    private bool MatchesLastPlanarQuery(DynamicCcdPlanarBounds bounds) =>
        _lastPlanarQuery is { } previous
        && previous.MinX == bounds.MinX && previous.MinZ == bounds.MinZ
        && previous.MaxX == bounds.MaxX && previous.MaxZ == bounds.MaxZ;

    internal void RefreshContinuousCollisionCandidate(SolidBody2D body)
    {
        Fixed64 radius = body.ResolveContinuousCollisionProxyRadius();
        TryReserveContinuousCollisionCandidateRefresh(body);

        _lastPlanarQuery = null;
        _dirtyPlanarContinuousCollisionCandidates.AddOrUpdate(
            body.DynamicId,
            body.ResolveContinuousCollisionTrajectoryBounds(radius));
        if (_continuousCollisionPreparedMixedIndex)
        {
            _dirtyMixedContinuousCollisionCandidates.AddOrUpdate(
                body.DynamicId,
                body.ResolveMixedContinuousCollisionTrajectoryBounds(radius));
        }
    }

    internal bool CanAdmitContinuousCollisionCandidateRefresh(SolidBody2D body) => true;

    internal bool TryReserveContinuousCollisionCandidateRefresh(SolidBody2D body)
    {
        if (_dirtyPlanarContinuousCollisionBodySet.Add(body))
            _dirtyPlanarContinuousCollisionBodies.Add(body);

        return true;
    }

    private void ReleaseContinuousCollisionCandidateRefresh(SolidBody2D body) =>
        ReleaseContinuousCollisionCandidateRefresh(body, body.DynamicId);

    private void ReleaseContinuousCollisionCandidateRefresh(SolidBody2D body, int dynamicId)
    {
        if (!_dirtyPlanarContinuousCollisionBodySet.Remove(body))
            return;

        _dirtyPlanarContinuousCollisionBodies.Remove(body);
        _lastPlanarQuery = null;
        _dirtyPlanarContinuousCollisionCandidates.Remove(dynamicId);
        _dirtyMixedContinuousCollisionCandidates.Remove(dynamicId);
    }

    internal void InvalidateContinuousCollisionStateForBodyMutation(
        SolidBody2D body,
        int dynamicId)
    {
        if (dynamicId >= 0)
            _continuousCollisionCandidateLifetimes[dynamicId] = default;

        ReleaseContinuousCollisionCandidateRefresh(body, dynamicId);
        _processedContinuousCollisionBodies.Remove(body);
        _queuedContinuousCollisionHandoffBodies.Remove(body);
        _continuousCollisionHandoffQueue.Remove(body);
        body.DiscardContinuousCollisionHandoff();
        _continuousCollisionPreparedToken = -1;
        _continuousCollisionPreparedMixedIndex = false;
    }

    internal bool CanAdmitContinuousCollisionCandidateRefresh(
        SolidBody2D first,
        SolidBody2D second) => true;

    internal bool TryReserveContinuousCollisionCandidateRefresh(
        SolidBody2D first,
        SolidBody2D second)
    {
        TryReserveContinuousCollisionCandidateRefresh(first);
        TryReserveContinuousCollisionCandidateRefresh(second);
        return true;
    }

    internal SwiftList<int> QueryMixedContinuousCollisionCandidates(FixedBoundVolume sourceBounds)
    {
        _lastPlanarQuery = null;
        if (!_context.Settings.RuntimeMode.RunsMixedContacts())
        {
            _continuousCollisionCandidateIds.FastClear();
            return _continuousCollisionCandidateIds;
        }

        PrepareContinuousCollisionFrame();
        _mixedContinuousCollisionCandidates.Query(sourceBounds, _continuousCollisionCandidateIds);
        _dirtyMixedContinuousCollisionCandidates.Query(
            sourceBounds,
            _dirtyContinuousCollisionCandidateIds);
        return MergeContinuousCollisionCandidateIds();
    }

    private SwiftList<int> MergeContinuousCollisionCandidateIds()
    {
        int retainedCount = 0;
        for (int i = 0; i < _continuousCollisionCandidateIds.Count; i++)
        {
            int dynamicId = _continuousCollisionCandidateIds[i];
            if (!TryGetContinuousCollisionCandidate(dynamicId, out SolidBody2D body))
            {
                // Compaction loses the ID. Reactivation needs a fresh spatial lookup.
                _lastPlanarQuery = null;
                continue;
            }

            // On reuse this also removes the prior dirty suffix. Dirty bodies
            // shadow their original entries until removal invalidates the lookup.
            if (!_dirtyPlanarContinuousCollisionBodySet.Contains(body))
                _continuousCollisionCandidateIds[retainedCount++] = dynamicId;
        }

        while (_continuousCollisionCandidateIds.Count > retainedCount)
            _continuousCollisionCandidateIds.RemoveAt(
                _continuousCollisionCandidateIds.Count - 1);

        for (int i = 0; i < _dirtyContinuousCollisionCandidateIds.Count; i++)
        {
            int dynamicId = _dirtyContinuousCollisionCandidateIds[i];
            if (TryGetContinuousCollisionCandidate(dynamicId, out _))
                _continuousCollisionCandidateIds.Add(dynamicId);
        }

        return _continuousCollisionCandidateIds;
    }

    internal bool TryGetContinuousCollisionCandidate(int dynamicId, out SolidBody2D body)
    {
        ColliderLifetimeToken2D registration = _continuousCollisionCandidateLifetimes[dynamicId];
        if (registration.Collider != null && registration.IsActive)
        {
            body = registration.Collider.Body!;
            return true;
        }

        body = null!;
        return false;
    }

    internal SolidBody2D GetContinuousCollisionCandidate(int dynamicId) =>
        _dynamicBodies[dynamicId];

    internal void QueueContinuousCollisionHandoff(SolidBody2D body)
    {
        if (!HasProcessedMotion(body)
            || !_queuedContinuousCollisionHandoffBodies.Add(body))
        {
            return;
        }

        _continuousCollisionHandoffQueue.Add(body);
    }

    internal bool ProcessQueuedContinuousCollisionHandoffs() =>
        ProcessQueuedContinuousCollisionHandoffs(_context.ContinuousCollisionIterationLimit) > 0;

    internal void ReportContinuousCollisionIterationLimit() =>
        LastContinuousCollisionIslandLimitReached = true;

    internal int ProcessQueuedContinuousCollisionHandoffs(int iterationBudget)
    {
        if (_continuousCollisionHandoffQueue.Count == 0)
            return 0;

        if (iterationBudget <= 0)
        {
            LastContinuousCollisionIslandLimitReached = true;
            DiscardContinuousCollisionHandoffQueue();
            return 0;
        }

        int readIndex = 0;
        int iterations = 0;
        bool processed = false;
        bool completed = false;
        bool limitReached = false;
        try
        {
            while (readIndex < _continuousCollisionHandoffQueue.Count && iterations < iterationBudget)
            {
                SolidBody2D body = _continuousCollisionHandoffQueue[readIndex++];
                // Consumption can synchronously return work to this body; dequeue ends dedupe ownership first.
                _queuedContinuousCollisionHandoffBodies.Remove(body);

                if (body.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: false))
                {
                    processed = true;
                    iterations++;
                }
            }

            limitReached = readIndex < _continuousCollisionHandoffQueue.Count;
            completed = true;
            return iterations;
        }
        finally
        {
            if (processed)
                LastContinuousCollisionIslandCount++;

            LastContinuousCollisionIslandIterationCount += iterations;
            LastContinuousCollisionIslandLimitReached |= completed && limitReached;
            if (!completed || limitReached)
                DiscardContinuousCollisionHandoffQueue();
            else
                ClearContinuousCollisionHandoffQueue();
        }
    }

    internal void BeginContinuousCollisionFrame()
    {
        _processedContinuousCollisionBodies.Clear();
        _processedMotionToken = _context.LateSimulateToken;
        PrepareContinuousCollisionFrame();
        DiscardContinuousCollisionHandoffQueue();
        LastContinuousCollisionIslandCount = 0;
        LastContinuousCollisionIslandIterationCount = 0;
        LastContinuousCollisionIslandLimitReached = false;
    }

    internal void AbortContinuousCollisionHandoffFrame()
    {
        _processedContinuousCollisionBodies.Clear();
        DiscardContinuousCollisionHandoffQueue();
    }

    private void ClearContinuousCollisionHandoffQueue()
    {
        _queuedContinuousCollisionHandoffBodies.Clear();
        _continuousCollisionHandoffQueue.FastClear();
    }

    private void DiscardContinuousCollisionHandoffQueue()
    {
        for (int i = 0; i < _continuousCollisionHandoffQueue.Count; i++)
            _continuousCollisionHandoffQueue[i].DiscardContinuousCollisionHandoff();

        ClearContinuousCollisionHandoffQueue();
    }

}
