//=======================================================================
// GravitasPhysicsService.ContinuousCollision.cs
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

/// <content>Maintains spatial sweep candidates and coordinates continuous collision handoffs and iteration limits.</content>
public sealed partial class GravitasPhysicsService
{
    // Only an intact frame-start result can be reused. Changed paths and
    // registration lifetimes are checked again even on an identical sweep.
    private FixedBoundVolume? _lastFrameQuery;

    private bool _handoffPosesPending;

    // A mixed sweep can prepare a paused service's candidates without advancing its bodies.
    private long _processedMotionToken = -1;

    internal void MarkHandoffPosePending() => _handoffPosesPending = true;

    // Wait for native and mixed sources to commit their poses. A corrected
    // stop has no remaining travel and spends no continuation queue entry.
    private void PublishHandoffPoses()
    {
        if (!_handoffPosesPending)
            return;

        _handoffPosesPending = false;
        int peak = _dynamicBodies.PeakCount;
        for (int i = 0; i < peak; i++)
            if (_dynamicBodies.TryGetValue(i, out SolidBody body))
                body.PublishHandoffPose();
    }

    internal bool HasProcessedMotion(SolidBody body) =>
        _processedMotionToken == _context.LateSimulateToken && _processedContinuousCollisionBodies.Contains(body);

    internal void RefreshChangedMotion(SolidBody body)
    {
        if (_continuousCollisionPreparedToken != _context.LateSimulateToken
            || body.DynamicId < 0 || !TryGetContinuousCollisionCandidate(body.DynamicId, out _)
            || (HasProcessedMotion(body) && !body.HasPendingContinuousMotion))
            return;

        body.ReviseContinuousCollisionMotion();
        TryReserveContinuousCollisionCandidateRefresh(body);
        RefreshContinuousCollisionCandidate(body);
    }

    internal void PrepareContinuousCollisionFrame()
    {
        long token = _context.LateSimulateToken;
        if (_continuousCollisionPreparedToken == token)
            return;

        // A ground callback may redirect a body already in this index.
        using var changes = _context.CaptureMotionChanges();
        _lastFrameQuery = null;
        _continuousCollisionCandidates.Clear();
        _dirtyContinuousCollisionCandidates.Clear();
        _dirtyContinuousCollisionBodyIds.Clear();
        _dirtyContinuousCollisionBodies.FastClear();
        int peak = _dynamicBodies.PeakCount;
        for (int i = 0; i < peak; i++)
        {
            if (_dynamicBodies.TryGetValue(i, out SolidBody body))
            {
                if (!body.EnsureContinuousCollisionFramePrepared(token, refreshGroundSupport: true))
                    continue;
                AddContinuousCollisionCandidate(body);
            }
        }

        _continuousCollisionPreparedToken = token;
        changes.Publish();
    }

    private void AddContinuousCollisionCandidate(SolidBody body)
    {
        Fixed64 radius = body.ResolveContinuousCollisionProxyRadius();
        if (radius <= Fixed64.Epsilon)
            return;

        _continuousCollisionCandidateLifetimes[body.DynamicId] =
            new ColliderLifetimeToken(body.Collider);
        _lastFrameQuery = null;
        _continuousCollisionCandidates.Add(
            body.DynamicId,
            DynamicCcdCandidateIndex.CreateBoundsBetween(
                body.ContinuousCollisionFrameStart,
                body.ContinuousCollisionFrameEnd,
                Vector3d.One * radius));
        body.InitialContinuousCollisionPathIndexed = true;
    }

    /// <summary>Returns borrowed IDs. Read without modifying until the next spatial or mixed lookup.</summary>
    internal SwiftList<int> QueryContinuousCollisionCandidates(FixedBoundVolume sourceBounds)
    {
        PrepareContinuousCollisionFrame();
        if (_lastFrameQuery is not { } prior || prior.Min != sourceBounds.Min || prior.Max != sourceBounds.Max)
        {
            _lastFrameQuery = null;
            _continuousCollisionCandidates.Query(sourceBounds, _continuousCollisionCandidateIds);
            _lastFrameQuery = sourceBounds;
        }
        _dirtyContinuousCollisionCandidates.Query(sourceBounds, _dirtyContinuousCollisionCandidateIds);
        int retainedCount = 0;
        for (int i = 0; i < _continuousCollisionCandidateIds.Count; i++)
        {
            int dynamicId = _continuousCollisionCandidateIds[i];
            if (!_dirtyContinuousCollisionBodyIds.Contains(dynamicId)
                && TryGetContinuousCollisionCandidate(dynamicId, out _))
            {
                _continuousCollisionCandidateIds[retainedCount++] = dynamicId;
            }
        }

        if (retainedCount != _continuousCollisionCandidateIds.Count || _dirtyContinuousCollisionCandidateIds.Count > 0)
            _lastFrameQuery = null;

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

    internal bool TryGetContinuousCollisionCandidate(int dynamicId, out SolidBody body)
    {
        ColliderLifetimeToken registration = _continuousCollisionCandidateLifetimes[dynamicId];
        if (registration.Collider != null && registration.IsActive)
        {
            body = registration.Collider.Body!;
            return true;
        }

        body = null!;
        return false;
    }

    internal SolidBody GetContinuousCollisionCandidate(int dynamicId) =>
        _dynamicBodies[dynamicId];

    internal bool CanAdmitContinuousCollisionCandidateRefresh(SolidBody body) => true;

    internal bool CanAdmitContinuousCollisionCandidateRefresh(
        SolidBody first,
        SolidBody second) => true;

    internal bool TryReserveContinuousCollisionCandidateRefresh(SolidBody body)
    {
        if (_dirtyContinuousCollisionBodyIds.Add(body.DynamicId))
            _dirtyContinuousCollisionBodies.Add(body);

        return true;
    }

    private void ReleaseContinuousCollisionCandidateRefresh(SolidBody body) =>
        ReleaseContinuousCollisionCandidateRefresh(body, body.DynamicId);

    private void ReleaseContinuousCollisionCandidateRefresh(SolidBody body, int dynamicId)
    {
        if (!_dirtyContinuousCollisionBodyIds.Remove(dynamicId))
            return;

        _dirtyContinuousCollisionBodies.Remove(body);
        _dirtyContinuousCollisionCandidates.Remove(dynamicId);
    }

    internal void InvalidateContinuousCollisionStateForBodyMutation(
        SolidBody body,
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
    }

    internal bool TryReserveContinuousCollisionCandidateRefresh(
        SolidBody first,
        SolidBody second)
    {
        TryReserveContinuousCollisionCandidateRefresh(first);
        TryReserveContinuousCollisionCandidateRefresh(second);
        return true;
    }

    internal void RefreshContinuousCollisionCandidate(SolidBody body)
    {
        Fixed64 radius = body.ResolveContinuousCollisionProxyRadius();
        _dirtyContinuousCollisionCandidates.AddOrUpdate(
            body.DynamicId,
            body.ResolveContinuousCollisionTrajectoryBounds(radius));
    }

    internal void QueueContinuousCollisionHandoff(SolidBody body)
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
                SolidBody body = _continuousCollisionHandoffQueue[readIndex++];
                // Consumption can synchronously return work to this body; dequeue ends dedupe ownership first.
                _queuedContinuousCollisionHandoffBodies.Remove(body);

                if (body.TryConsumeQueuedContinuousCollisionHandoff(
                        updateSleepState: false,
                        updateColliderState: false,
                        out bool shouldNotifyMovement))
                {
                    processed = true;
                    iterations++;
                    if (shouldNotifyMovement)
                        body.NotifyAuthoritativeMovement();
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
        _handoffPosesPending = false;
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
