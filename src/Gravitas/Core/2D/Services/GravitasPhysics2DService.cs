//=======================================================================
// GravitasPhysics2DService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Context-owned pure 2D body, broad-phase, narrow-phase, response, and query service.
/// </summary>
/// <content>Owns registration, static continuity, collision passes and dimensional solver lifecycle.</content>
public sealed partial class GravitasPhysics2DService
{
    private static readonly CollisionPair2DStableKeyComparer ResponsePairComparer = new();
    private static readonly DiscreteIslandConstraint2DComparer IslandConstraintComparer = new();

    private readonly GravitasWorldContext _context;

    // Filter edits can admit an earlier or nearer owner without touching
    // the current support. Recheck lazily, including after a link is released.
    private long _groundFilterVersion;
    internal void InvalidateGroundFilters() => _groundFilterVersion++;
    internal long GroundFilterVersion => _groundFilterVersion + _context.Constraints2D.LinkedCollisionReleaseVersion;

    private readonly SwiftSlotMap<SolidBody2D> _dynamicBodies = new();
    private readonly ColliderRegistry<LSCollider2D> _colliders = new();
    private readonly SwiftList<LSCollider2D> _serviceRefreshColliders = new();
    private readonly SwiftList<StaticSurface2D> _staticSurfaces = new();
    // Only this membership test can change bucket order. Cleanup visits _pairs in slot order.
    private readonly SwiftHashSet<ulong> _processedPairKeys = new(ProcessedPairComparer.Instance);
    private readonly SwiftDictionary<ulong, CollisionPair2D> _pairs = new();
    private readonly SwiftList<ulong> _pairsToRemove = new();
    private readonly SwiftList<(CollisionPair2D Pair, long Lifetime)> _pairsPendingSeparation = new();
    private readonly SwiftStack<CollisionPair2D> _cachedPairs = new();
    private readonly ColliderPairState<CollisionPair2D>.Pool _pairStorage = new();
    private readonly SwiftList<CollisionPair2D> _discreteResponsePairs = new();
    private readonly SwiftList<CollisionPair2D> _existingResponsePairCandidates = new();
    private readonly SwiftHashSet<int> _discreteResponseBodyKeys = new();
    private readonly SwiftList<int> _discreteResponseBodyQueue = new();
    private readonly SwiftList<DiscreteIslandNode2D> _discreteIslandNodes = new();
    private readonly SwiftList<DiscreteIslandConstraint2D> _discreteIslandConstraints = new();
    // Linear static sweeps consume their hits before a response can start another sweep.
    internal readonly SwiftList<Queries.Physics2DHit> LinearStaticHits = new();
    private readonly PlanarCcdFrameIndex _planarContinuousCollisionCandidates = new();
    private readonly DynamicCcdCandidateIndex2D _dirtyPlanarContinuousCollisionCandidates = new();
    private readonly SwiftList<SolidBody2D> _dirtyPlanarContinuousCollisionBodies = new();
    private readonly SwiftHashSet<SolidBody2D> _dirtyPlanarContinuousCollisionBodySet = new();
    private readonly DynamicCcdCandidateIndex _mixedContinuousCollisionCandidates = new();
    private readonly DynamicCcdCandidateIndex _dirtyMixedContinuousCollisionCandidates =
        new(supportsUpdates: true);
    private readonly SwiftList<ColliderLifetimeToken2D> _continuousCollisionCandidateLifetimes = new();
    private readonly SwiftList<int> _continuousCollisionCandidateIds = new();
    private readonly SwiftList<int> _dirtyContinuousCollisionCandidateIds = new();
    private readonly SwiftHashSet<SolidBody2D> _processedContinuousCollisionBodies = new();
    private readonly SwiftHashSet<SolidBody2D> _queuedContinuousCollisionHandoffBodies = new();
    private readonly SwiftList<SolidBody2D> _continuousCollisionHandoffQueue = new();
    private long _continuousCollisionPreparedToken = -1;
    private bool _continuousCollisionPreparedMixedIndex;

    /// <summary>Creates the pure 2D physics service for a world context.</summary>
    /// <param name="context">World context that owns the runtime state used by this instance.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasPhysics2DService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
        Attachments = new(context);
    }

    internal ColliderAttachmentRegistry<LSCollider2D> Attachments { get; }
    internal ColliderRegistry<LSCollider2D> ColliderRegistry => _colliders;

    internal ColliderPairState<CollisionPair2D>.Pool? PairStorage => _context.Settings.PoolingEnabled ? _pairStorage : null;

    /// <summary>Gets the number of registered dynamic bodies.</summary>
    public int BodyCount { get; private set; }

    /// <summary>Gets the number of registered 2D colliders.</summary>
    public int ColliderCount => _colliders.Count;

    /// <summary>Gets or sets whether this service advances pure 2D physics.</summary>
    /// <value>Initially true.</value>
    public bool SimulatePhysics { get; set; } = true;

    internal int LastBroadPhaseCandidateCount { get; private set; }

    /// <summary>
    /// Gets how many service-owned continuous-collision handoff batches were consumed during the last late step.
    /// </summary>
    public int LastContinuousCollisionIslandCount { get; private set; }

    /// <summary>
    /// Gets how many service-owned continuous-collision handoff iterations were consumed during the last late step.
    /// </summary>
    public int LastContinuousCollisionIslandIterationCount { get; private set; }

    /// <summary>
    /// Gets whether the service-owned continuous-collision handoff queue hit its deterministic iteration cap.
    /// </summary>
    public bool LastContinuousCollisionIslandLimitReached { get; private set; }

    internal void AssimilateBody(SolidBody2D body, PhysicsMobilityType motionType)
    {
        ChronicleGuard.ThrowIfNull(body, nameof(body));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(body.Context, _context),
            nameof(body),
            "2D body must belong to this physics service context.");

        if (motionType != PhysicsMobilityType.Static)
        {
            body.DynamicId = _dynamicBodies.Add(body);
            _context.ReserveSleepIslands();
            while (_continuousCollisionCandidateLifetimes.Count <= body.DynamicId)
                _continuousCollisionCandidateLifetimes.Add(default);
            BodyCount++;
        }

        AssimilateCollider(body.Collider);
    }

    internal void RefreshBodyMotionTypeRegistration(
        SolidBody2D body,
        PhysicsMobilityType previousMotionType)
    {
        if (previousMotionType == PhysicsMobilityType.Dynamic)
            InvalidateGroundFilters();
        if (!body.IsStatic) body.Collider.StaticSurface?.Remove(body.Collider);
        if (previousMotionType == PhysicsMobilityType.Static)
        {
            body.DynamicId = _dynamicBodies.Add(body);
            _context.ReserveSleepIslands();
            while (_continuousCollisionCandidateLifetimes.Count <= body.DynamicId)
                _continuousCollisionCandidateLifetimes.Add(default);
            BodyCount++;
            return;
        }

        if (body.MotionType == PhysicsMobilityType.Static)
        {
            int previousDynamicId = body.DynamicId;
            _dynamicBodies.RemoveAt(previousDynamicId);
            _continuousCollisionCandidateLifetimes[previousDynamicId] = default;
            ReleaseContinuousCollisionCandidateRefresh(body);
            body.DynamicId = -1;
            BodyCount--;
        }
    }

    internal void AssimilateCollider(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(collider.Context, _context),
            nameof(collider),
            "2D collider must belong to this physics service context.");

        _colliders.Register(collider);
        RefreshColliderServiceRefreshRegistration(collider);
        _context.Collisions2D.PartitionCollider(collider);
    }

    internal SwiftList<Exception>? DessimilateBody(SolidBody2D body)
    {
        ChronicleGuard.ThrowIfNull(body, nameof(body));
        int dynamicId = body.DynamicId;
        if (_dynamicBodies.TryGetValue(dynamicId, out SolidBody2D registered) && ReferenceEquals(registered, body))
        {
            _dynamicBodies.RemoveAt(dynamicId);
            _continuousCollisionCandidateLifetimes[dynamicId] = default;
            ReleaseContinuousCollisionCandidateRefresh(body);
            BodyCount--;
        }

        LSCollider2D collider = body.Collider;
        return DessimilateCollider(collider);
    }

    internal SwiftList<Exception>? DessimilateCollider(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        collider.IsDeactivationInProgress = true;
        var registration = new ColliderLifetimeToken2D(collider);
        SwiftList<Exception>? notificationExceptions = null;
        try
        {
            collider.StaticSurface?.Remove(collider);
            if (collider.Body != null)
                _context.Constraints2D.RemoveJointsForBody(collider.Body);
            RemovePairsForCollider(registration, ref notificationExceptions);
            if (!registration.IsRegisteredLifetime)
                return notificationExceptions;
            _context.MixedCollisions.RemovePairsFor2DCollider(collider, ref notificationExceptions);
            if (!registration.IsRegisteredLifetime)
                return notificationExceptions;
            if (collider.IsMixedPartitioned)
                _context.MixedCollisions.ClearPartitioned2DCollider(collider, force: true);
            if (collider.IsPartitioned)
                _context.Collisions2D.ClearPartitionedCollider(collider, force: true);

            RemoveServiceRefreshCollider(collider);
            _colliders.Remove(collider);
            return notificationExceptions;
        }
        finally
        {
            collider.IsDeactivationInProgress = false;
        }
    }

    /// <summary>Creates a context-owned continuity declaration for static filled planar pieces.</summary>
    /// <param name="members">Distinct active bodyless or explicit-static AABB or convex polygon colliders registered in this context. May be empty.</param>
    /// <returns>A declaration that retains each member's collider identity and joins only exact shared boundary spans.</returns>
    /// <remarks>The context retains the member references. Call between fixed steps. An empty span creates an empty declaration.</remarks>
    /// <exception cref="System.ArgumentException">A member is ineligible, duplicated, registered in another context, or already belongs to another declaration.</exception>
    /// <exception cref="System.ObjectDisposedException">The owning context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">A fixed step is in progress or the bound grid world is inactive.</exception>
    public StaticSurface2D CreateStaticSurface(System.ReadOnlySpan<LSCollider2D> members)
    {
        var surface = new StaticSurface2D(_context, members);
        _staticSurfaces.Add(surface);
        return surface;
    }

    internal void RemoveStaticSurface(StaticSurface2D surface) => _staticSurfaces.Remove(surface);

    private void ReleaseStaticSurfaces()
    {
        foreach (StaticSurface2D surface in _staticSurfaces) surface.Release();
        _staticSurfaces.Clear();
    }

    /// <summary>Runs the authoritative pure 2D simulation phase.</summary>
    public void Simulate()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        _context.EnterSimulationPhase();
        try
        {
            if (!SimulatePhysics)
                return;

            LastBroadPhaseCandidateCount = 0;
        }
        finally
        {
            _context.ExitSimulationPhase();
        }
    }

    /// <summary>Completes deferred pure 2D collision, response, and bookkeeping work.</summary>
    public void LateSimulate()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        _context.EnterSimulationPhase();
        try
        {
            if (!BeginLateSimulateBodies(continuousCollisionFramePrepared: false))
                return;

            ProcessQueuedContinuousCollisionHandoffs();
            CompleteLateSimulatePhysicsStep();
            PublishCollisionPositionStates();
        }
        finally
        {
            _context.ExitSimulationPhase();
        }
        if (Attachments.HasAttachments)
        {
            _context.RefreshQueryPartitions();
            Attachments.Update();
        }
    }

    internal bool BeginLateSimulateBodies(bool continuousCollisionFramePrepared)
    {
        if (!SimulatePhysics)
            return false;

        if (!continuousCollisionFramePrepared)
        {
            _context.AdvanceLateSimulateToken();
            BeginContinuousCollisionFrame();
        }
        else
        {
            PrepareContinuousCollisionFrame();
        }

        foreach (SolidBody2D body in _dynamicBodies)
        {
            body.LateSimulate(updateSleepState: false, updateColliderState: false);
            _processedContinuousCollisionBodies.Add(body);
        }

        return true;
    }

    internal void CompleteLateSimulatePhysicsStep(bool deferSleep = false)
    {
        PrepareCollisionPartitions();
        RunDiscreteCollisionStep();
        if (!deferSleep)
            _context.UpdateAutomaticSleep(ran3D: false, ran2D: true);
    }

    private bool _collisionPositionPublicationPending;

    internal bool IsCollisionPositionPublicationPending => _collisionPositionPublicationPending;

    internal void MarkCollisionPositionPublicationPending() => _collisionPositionPublicationPending = true;

    internal void PublishCollisionPositionStates()
    {
        if (!_collisionPositionPublicationPending)
            return;
        _collisionPositionPublicationPending = false;
        foreach (SolidBody2D body in _dynamicBodies)
            body.PublishCollisionPositionState();
    }

    private void PrepareCollisionPartitions()
    {
        foreach (SolidBody2D body in _dynamicBodies)
            body.Collider.Simulate();

        for (int i = 0; i < _serviceRefreshColliders.Count; i++)
            _serviceRefreshColliders[i].Simulate();
    }

    private void RunDiscreteCollisionStep()
    {
        LastBroadPhaseCandidateCount = 0;
        EnsureFrameCapacity();
        _processedPairKeys.Clear();
        _discreteResponsePairs.FastClear();
        long frame = _context.FrameCount;
        bool callbacksPossible = _context.Collisions2D.CheckAndDistributeCollisions();
        if (_discreteResponsePairs.Count != 0 && !AllPairsProcessed())
        {
            // Expansion can notify colliders outside the original partitions.
            ExpandDiscreteResponsePairs(frame);
            callbacksPossible = true;
        }
        SolveDiscreteResponsePairs(callbacksPossible);
        RefreshGroundingFromDiscreteResponse(frame);
        CleanupUntouchedPairs(frame);
        _context.Collisions2D.RetireExpiredRetainedPartitions();
    }

    /// <summary>Publishes interpolated presentation state for registered 2D bodies.</summary>
    public void Visualize()
    {
        foreach (SolidBody2D body in _dynamicBodies)
            body.OnVisualize();
    }

    /// <summary>Clears all context-local pure 2D registration and solver state.</summary>
    /// <exception cref="InvalidOperationException">Mixed pairs still reference registrations or a protected notification is in progress.</exception>
    /// <remarks>Retires joints and ragdolls in this dimension. Their IDs remain reserved until the context resets.</remarks>
    public void Reset()
    {
        _context.ThrowIfPhysicsResetBlocked();
        _context.Constraints2D.Reset(endSession: _context.IsClearingSession);
        Attachments.Clear();
        _collisionPositionPublicationPending = false;
        ReleaseStaticSurfaces();
        DiscardContinuousCollisionHandoffQueue();
        // FastClear during simulation can leave references beyond the current count.
        _continuousCollisionHandoffQueue.Clear(clearRetainedReferences: true);
        _dynamicBodies.Clear();
        _colliders.Clear();
        _serviceRefreshColliders.Clear();
        _groundingBodySnapshot.Clear(clearRetainedReferences: true);
        _groundingPairSnapshot.Clear(clearRetainedReferences: true);
        _processedPairKeys.Clear();
        _pairs.Clear();
        _pairsToRemove.FastClear();
        _pairsPendingSeparation.Clear(clearRetainedReferences: true);
        _cachedPairs.Clear();
        _pairStorage.Clear();
        _discreteResponsePairs.Clear(clearRetainedReferences: true);
        _existingResponsePairCandidates.Clear(clearRetainedReferences: true);
        _discreteResponseBodyKeys.Clear();
        _discreteResponseBodyQueue.FastClear();
        _discreteIslandNodes.Clear(clearRetainedReferences: true);
        _discreteIslandConstraints.Clear(clearRetainedReferences: true);
        _lastPlanarQuery = null;
        _planarContinuousCollisionCandidates.Clear();
        _dirtyPlanarContinuousCollisionCandidates.Clear();
        _dirtyPlanarContinuousCollisionBodies.Clear(clearRetainedReferences: true);
        _dirtyPlanarContinuousCollisionBodySet.Clear();
        _mixedContinuousCollisionCandidates.Clear();
        _dirtyMixedContinuousCollisionCandidates.Clear();
        _continuousCollisionCandidateLifetimes.Clear();
        _continuousCollisionCandidateIds.FastClear();
        _dirtyContinuousCollisionCandidateIds.FastClear();
        _processedContinuousCollisionBodies.Clear();
        _continuousCollisionPreparedToken = -1;
        _continuousCollisionPreparedMixedIndex = false;
        BodyCount = 0;
        LastBroadPhaseCandidateCount = 0;
        LastContinuousCollisionIslandCount = 0;
        LastContinuousCollisionIslandIterationCount = 0;
        LastContinuousCollisionIslandLimitReached = false;
    }

    internal bool TryGetColliderById(int colliderId, out LSCollider2D? collider) =>
        _colliders.TryGetById(colliderId, out collider);

    internal bool TryGetColliderByServiceIndex(int serviceIndex, out LSCollider2D? collider) =>
        _colliders.TryGetByServiceIndex(serviceIndex, out collider);

    internal LSCollider2D GetColliderByServiceIndex(int serviceIndex) => _colliders[serviceIndex];

    internal int FirstColliderRegistrationId => _colliders.FirstRegistrationId;

    internal LSCollider2D GetColliderByRegistrationId(int id, out int nextId) => _colliders.GetAtRegistration(id, out nextId);

    internal SwiftList<LSCollider2D> PrepareReplayColliders() => _colliders.PrepareReplayColliders();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool TryGetDynamicBody(int dynamicId, out SolidBody2D body) =>
        _dynamicBodies.TryGetValue(dynamicId, out body);

    internal void RefreshColliderServiceRefreshRegistration(LSCollider2D collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));

        if (collider.RequiresServiceSideRefresh)
            AddServiceRefreshCollider(collider);
        else
            RemoveServiceRefreshCollider(collider);
    }

    private void AddServiceRefreshCollider(LSCollider2D collider)
    {
        collider.SetServiceRefreshIndex(_serviceRefreshColliders.Count);
        _serviceRefreshColliders.Add(collider);
    }

    private void RemoveServiceRefreshCollider(LSCollider2D collider)
    {
        int index = collider.ServiceRefreshIndex;
        if (index < 0 || !ReferenceEquals(_serviceRefreshColliders[index], collider))
        {
            collider.ClearServiceRefreshIndex();
            return;
        }

        int lastIndex = _serviceRefreshColliders.Count - 1;
        if (index != lastIndex)
        {
            LSCollider2D moved = _serviceRefreshColliders[lastIndex];
            _serviceRefreshColliders[index] = moved;
            moved.SetServiceRefreshIndex(index);
        }

        _serviceRefreshColliders.RemoveAt(lastIndex);
        collider.ClearServiceRefreshIndex();
    }

    private void EnsureFrameCapacity()
    {
        int colliderCount = _colliders.Count;
        if (colliderCount <= 0)
            return;

        int expectedPairKeyCapacity = System.Math.Max(colliderCount * 4, _pairs.Count);
        _processedPairKeys.EnsureCapacity(expectedPairKeyCapacity);
        _pairsToRemove.EnsureCapacity(expectedPairKeyCapacity);
        _pairsPendingSeparation.EnsureCapacity(expectedPairKeyCapacity);
        _discreteResponsePairs.EnsureCapacity(expectedPairKeyCapacity);
        _existingResponsePairCandidates.EnsureCapacity(expectedPairKeyCapacity);
        _discreteResponseBodyKeys.EnsureCapacity(colliderCount);
        _discreteResponseBodyQueue.EnsureCapacity(colliderCount);
        _discreteIslandNodes.EnsureCapacity(colliderCount);
        _discreteIslandConstraints.EnsureCapacity(expectedPairKeyCapacity);
        if (_context.Settings.PoolingEnabled)
            _cachedPairs.EnsureCapacity(colliderCount);
    }

}
