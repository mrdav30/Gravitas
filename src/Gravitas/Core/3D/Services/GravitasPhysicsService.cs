//=======================================================================
// GravitasPhysicsService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Owns physics registration and collision-pair state for one <see cref="GravitasWorldContext"/>.
/// </summary>
/// <content>Context-owned registration, static-surface declarations and fixed-step orchestration.</content>
public sealed partial class GravitasPhysicsService
{
    private const int DefaultColliderSize = 2048;
    private const int DefaultBodySize = DefaultColliderSize / 4;
    private const int DefaultColliderIdSize = DefaultColliderSize / 8;
    private static readonly IslandNodeKeyComparer<DiscreteIslandNode> IslandNodeComparer = new();
    private static readonly DiscreteIslandConstraintComparer IslandConstraintComparer = new();

    private readonly GravitasWorldContext _context;

    internal SwiftList<Physics3DHit> ContinuousHits { get; } = new();
    internal SwiftList<Physics3DHit> GroundProbeHits { get; } = new();
    internal SwiftList<PhysicsMixedHit> MixedContinuousHits { get; } = new();

    // Filter edits can admit an earlier or nearer owner without touching
    // the current support. Recheck lazily, including after a link is released.
    private long _groundFilterVersion;
    internal void InvalidateGroundFilters() => _groundFilterVersion++;
    internal long GroundFilterVersion => _groundFilterVersion + _context.Constraints3D.LinkedCollisionReleaseVersion;

    private SwiftSlotMap<SolidBody> _dynamicBodies = new(DefaultBodySize);
    private readonly ColliderRegistry<LSCollider> _colliders = new(DefaultColliderSize);
    private SwiftList<LSCollider> _serviceRefreshColliders = new(DefaultColliderIdSize);
    private SwiftStack<CollisionPair> _cachedCollisionPairs = new();
    // Allow one compact link buffer per member of a 1,024-body formation
    // to survive whole-group replacement without growing the pool on return.
    private readonly ColliderPairState<CollisionPair>.Pool _pairStorage = new(1024);
    private SwiftQueue<CollisionPairLifetimeToken> _activeCollisionPairs = new();
    private readonly SwiftList<CollisionPairLifetimeToken> _activeCollisionPairSnapshot = new();
    private readonly SwiftList<CollisionPairLifetimeToken> _pairsPendingDeactivation = new();
    private readonly SwiftList<CollisionPair> _discreteResponsePairs = new();
    private readonly SwiftList<DiscreteIslandNode> _discreteIslandNodes = new();
    private readonly SwiftList<DiscreteIslandConstraint> _discreteIslandConstraints = new();
    private readonly DynamicCcdCandidateIndex _continuousCollisionCandidates = new(DefaultBodySize);
    private readonly DynamicCcdCandidateIndex _dirtyContinuousCollisionCandidates =
        new(DefaultBodySize, supportsUpdates: true);
    private readonly SwiftList<ColliderLifetimeToken> _continuousCollisionCandidateLifetimes =
        new(DefaultBodySize);
    private readonly SwiftList<int> _continuousCollisionCandidateIds = new(DefaultBodySize);
    private readonly SwiftList<int> _dirtyContinuousCollisionCandidateIds = new(DefaultBodySize);
    private readonly SwiftHashSet<int> _dirtyContinuousCollisionBodyIds = new(DefaultBodySize);
    private readonly SwiftList<SolidBody> _dirtyContinuousCollisionBodies = new(DefaultBodySize);
    private readonly SwiftHashSet<SolidBody> _processedContinuousCollisionBodies = new(DefaultBodySize);
    private readonly SwiftHashSet<SolidBody> _queuedContinuousCollisionHandoffBodies = new(DefaultBodySize);
    private readonly SwiftList<SolidBody> _continuousCollisionHandoffQueue = new(DefaultBodySize);
    private long _continuousCollisionPreparedToken = -1;
    private readonly SwiftList<StaticSurface> _staticSurfaces = new();
    private bool _collisionPositionPublicationPending;

    internal bool IsCollisionPositionPublicationPending => _collisionPositionPublicationPending;

    /// <summary>
    /// Initializes a new physics service for the supplied context.
    /// </summary>
    /// <param name="context">The owning world context.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasPhysicsService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
        Attachments = new(context);
    }

    internal ColliderAttachmentRegistry<LSCollider> Attachments { get; }
    internal ColliderRegistry<LSCollider> ColliderRegistry => _colliders;

    internal ColliderPairState<CollisionPair>.Pool? PairStorage => _context.Settings.PoolingEnabled ? _pairStorage : null;

    /// <summary>
    /// Gets or sets whether this context should simulate physics.
    /// </summary>
    /// <value>Initially true.</value>
    public bool SimulatePhysics { get; set; } = true;

    /// <summary>
    /// Gets the highest collider ID allocated in this context.
    /// </summary>
    public int PeakColliderCount => _colliders.PeakCount;

    /// <summary>
    /// Gets the number of dynamic bodies currently registered in this context.
    /// </summary>
    public int BodyCount { get; private set; }

    /// <summary>
    /// Gets the number of colliders currently registered in this context.
    /// </summary>
    public int ColliderCount => _colliders.Count;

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

    /// <summary>
    /// Runs this context's physics simulation step.
    /// </summary>
    public void Simulate()
    {
        _context.ThrowIfLifecycleChangeBlocked();
        _context.EnterSimulationPhase();
        try
        {
            if (!SimulatePhysics)
                return;
        }
        finally
        {
            _context.ExitSimulationPhase();
        }
    }

    private void PrepareCollisionPartitions()
    {
        // Motion updates world inertia on rotation. Translation alone preserves
        // local mass properties, while dirty geometry and scale still refresh them.
        foreach (SolidBody body in _dynamicBodies)
            body.Collider.Simulate(skipUnchangedMassProperties: true);

        for (int i = 0; i < _serviceRefreshColliders.Count; i++)
            _serviceRefreshColliders[i].Simulate();
    }

    /// <summary>
    /// Runs this context's late physics step.
    /// </summary>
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

        int peak = _dynamicBodies.PeakCount;
        for (int i = 0; i < peak; i++)
        {
            if (_dynamicBodies.TryGetValue(i, out SolidBody body))
            {
                body.LateSimulate(updateSleepState: false, updateColliderState: false);
                _processedContinuousCollisionBodies.Add(body);
            }
        }

        return true;
    }

    internal void CompleteLateSimulatePhysicsStep(bool deferSleep = false)
    {
        PrepareCollisionPartitions();
        RunDiscreteCollisionStep();
        ProcessActiveCollisionPairs();
        if (!deferSleep)
            _context.UpdateAutomaticSleep(ran3D: true, ran2D: false);
    }

    internal void MarkCollisionPositionPublicationPending() => _collisionPositionPublicationPending = true;

    internal void PublishCollisionPositionStates()
    {
        if (!_collisionPositionPublicationPending)
            return;
        _collisionPositionPublicationPending = false;
        foreach (SolidBody body in _dynamicBodies)
            body.PublishCollisionPositionState();
    }

    private void RunDiscreteCollisionStep()
    {
        _discreteResponsePairs.FastClear();
        try
        {
            _context.Collisions.CheckAndDistributeCollisions();
            SolveDiscreteResponsePairs();
        }
        finally
        {
            _discreteResponsePairs.Clear();
            _discreteIslandNodes.Clear();
            _discreteIslandConstraints.Clear();
        }
        _context.Collisions.RetireExpiredRetainedPartitions();
    }

    /// <summary>Publishes interpolated presentation state for registered 3D bodies.</summary>
    public void Visualize()
    {
        int peak = _dynamicBodies.PeakCount;
        for (int i = 0; i < peak; i++)
        {
            if (_dynamicBodies.TryGetValue(i, out SolidBody body))
                body.OnVisualize();
        }
    }

    /// <summary>
    /// Clears all context-local physics registration state.
    /// </summary>
    /// <exception cref="InvalidOperationException">Mixed pairs still reference registrations or a protected notification is in progress.</exception>
    /// <remarks>Retires joints and ragdolls in this dimension. Their IDs remain reserved until the context resets.</remarks>
    public void Reset()
    {
        _context.ThrowIfPhysicsResetBlocked();
        _context.Constraints3D.Reset(endSession: _context.IsClearingSession);
        Attachments.Clear();
        _collisionPositionPublicationPending = false;
        ReleaseStaticSurfaces();
        DiscardContinuousCollisionHandoffQueue();
        // FastClear during simulation can leave references beyond the current count.
        _continuousCollisionHandoffQueue.Clear(clearRetainedReferences: true);
        _dynamicBodies.Clear();
        _colliders.Clear();
        _serviceRefreshColliders.Clear();
        _cachedCollisionPairs.Clear();
        _pairStorage.Clear();
        _activeCollisionPairs.Clear();
        _activeCollisionPairSnapshot.Clear(clearRetainedReferences: true);
        _pairsPendingDeactivation.Clear(clearRetainedReferences: true);
        _discreteResponsePairs.Clear(clearRetainedReferences: true);
        _discreteIslandNodes.Clear(clearRetainedReferences: true);
        _discreteIslandConstraints.Clear(clearRetainedReferences: true);
        _lastFrameQuery = null;
        _continuousCollisionCandidates.Clear();
        _dirtyContinuousCollisionCandidates.Clear();
        _continuousCollisionCandidateLifetimes.Clear();
        _continuousCollisionCandidateIds.FastClear();
        _dirtyContinuousCollisionCandidateIds.FastClear();
        _dirtyContinuousCollisionBodyIds.Clear();
        _dirtyContinuousCollisionBodies.Clear(clearRetainedReferences: true);
        _processedContinuousCollisionBodies.Clear();
        _continuousCollisionPreparedToken = -1;
        LastContinuousCollisionIslandCount = 0;
        LastContinuousCollisionIslandIterationCount = 0;
        LastContinuousCollisionIslandLimitReached = false;

        BodyCount = 0;
    }

    /// <summary>Creates a context-owned continuity declaration for static meshes using triangle-surface collision.</summary>
    /// <param name="members">Distinct active bodyless or explicit-static meshes in <see cref="MeshColliderMode.Concave"/> registered in this context. May be empty.</param>
    /// <returns>A declaration that retains each member's collider identity and joins only exact shared boundary spans.</returns>
    /// <remarks>The context retains the member references. Call between fixed steps. An empty span creates an empty declaration.</remarks>
    /// <exception cref="System.ArgumentException">A member is ineligible, duplicated, registered in another context, or already belongs to another declaration.</exception>
    /// <exception cref="System.ObjectDisposedException">The owning context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">A fixed step is in progress or the bound grid world is inactive.</exception>
    public StaticSurface CreateStaticSurface(System.ReadOnlySpan<LSMeshCollider> members)
    {
        var surface = new StaticSurface(_context, members);
        _staticSurfaces.Add(surface);
        return surface;
    }

    internal void RemoveStaticSurface(StaticSurface surface) => _staticSurfaces.Remove(surface);

    private void ReleaseStaticSurfaces()
    {
        foreach (StaticSurface surface in _staticSurfaces) surface.Release();
        _staticSurfaces.Clear();
    }

    internal int AssimilateBody(SolidBody body, PhysicsMobilityType motionType)
    {
        ChronicleGuard.ThrowIfNull(body, nameof(body));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(body.Context, _context),
            nameof(body),
            "Body must belong to this physics service context.");

        int dynamicId = -1;
        if (motionType != PhysicsMobilityType.Static)
        {
            dynamicId = _dynamicBodies.Add(body);
            _context.ReserveSleepIslands();
            while (_continuousCollisionCandidateLifetimes.Count <= dynamicId)
                _continuousCollisionCandidateLifetimes.Add(default);
            BodyCount++;
        }

        return dynamicId;
    }

    internal void RefreshBodyMotionTypeRegistration(
        SolidBody body,
        PhysicsMobilityType previousMotionType)
    {
        if (previousMotionType == PhysicsMobilityType.Dynamic)
            InvalidateGroundFilters();
        if (body.MotionType != PhysicsMobilityType.Static && body.Collider is LSMeshCollider mesh)
            mesh.StaticSurface?.Remove(mesh);
        if (previousMotionType == PhysicsMobilityType.Static)
        {
            int dynamicId = _dynamicBodies.Add(body);
            _context.ReserveSleepIslands();
            while (_continuousCollisionCandidateLifetimes.Count <= dynamicId)
                _continuousCollisionCandidateLifetimes.Add(default);
            body.SetDynamicId(dynamicId);
            BodyCount++;
            return;
        }

        if (body.MotionType == PhysicsMobilityType.Static)
        {
            int previousDynamicId = body.DynamicId;
            _dynamicBodies.RemoveAt(previousDynamicId);
            _continuousCollisionCandidateLifetimes[previousDynamicId] = default;
            ReleaseContinuousCollisionCandidateRefresh(body);
            body.SetDynamicId(-1);
            BodyCount--;
        }
    }

    internal int AssimilateCollider(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        collider.BindContext(_context);

        int id = _colliders.Register(collider);
        // Match the 2D registration baseline: returning ordinary contact pairs
        // should not allocate the pool's first backing array during retirement.
        // Dense contact graphs may still exceed this collider-count reservation.
        if (_context.Settings.PoolingEnabled)
            _cachedCollisionPairs.EnsureCapacity(_colliders.Count);
        RefreshColliderServiceRefreshRegistration(collider);
        return id;
    }

    internal void DessimilateBody(SolidBody body)
    {
        ChronicleGuard.ThrowIfNull(body, nameof(body));
        int dynamicId = body.DynamicId;
        if (!_dynamicBodies.TryGetValue(dynamicId, out SolidBody registered) || !ReferenceEquals(registered, body))
            return;
        _dynamicBodies.RemoveAt(dynamicId);

        _continuousCollisionCandidateLifetimes[dynamicId] = default;
        ReleaseContinuousCollisionCandidateRefresh(body);
        BodyCount--;
    }

    internal SwiftList<Exception>? DessimilateCollider(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));
        int id = collider.Id;

        if (!_colliders.TryGetById(id, out LSCollider? registered) || !ReferenceEquals(registered, collider))
        {
            GravitasLogger.Channel.Warn($"Object with ID {collider.Id} cannot be dessimilated because it is not assimilated.");
            return null;
        }

        var registration = new ColliderLifetimeToken(collider);
        SwiftList<Exception>? notificationExceptions = null;
        if (collider is LSMeshCollider mesh) mesh.StaticSurface?.Remove(mesh);
        if (collider.Body != null)
            _context.Constraints3D.RemoveJointsForBody(collider.Body);
        RemovePairsForCollider(collider, reconfigurationLifetime: null, ref notificationExceptions);
        if (!registration.IsRegisteredLifetime)
            return notificationExceptions;
        if (collider.IsPartitioned)
            _context.Collisions.ClearPartitionedObject(collider, true);

        _context.MixedCollisions.RemovePairsFor3DCollider(collider, ref notificationExceptions);
        if (!registration.IsRegisteredLifetime)
            return notificationExceptions;
        if (collider.IsMixedPartitioned)
            _context.MixedCollisions.ClearPartitioned3DCollider(collider, force: true);

        RemoveServiceRefreshCollider(collider);
        _colliders.Remove(collider);
        return notificationExceptions;
    }

    internal void RefreshColliderServiceRefreshRegistration(LSCollider collider)
    {
        ChronicleGuard.ThrowIfNull(collider, nameof(collider));

        if (collider.RequiresServiceSideRefresh)
            AddServiceRefreshCollider(collider);
        else
            RemoveServiceRefreshCollider(collider);
    }

    /// <summary>
    /// Resolves a context-local collider ID.
    /// </summary>
    /// <param name="id">The context-local collider ID.</param>
    /// <param name="collider">The resolved collider, if present.</param>
    /// <returns>True when the ID resolves in this context.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetColliderById(int id, out LSCollider? collider) =>
        _colliders.TryGetById(id, out collider);

    internal bool TryGetColliderByServiceIndex(int serviceIndex, out LSCollider? collider) =>
        _colliders.TryGetByServiceIndex(serviceIndex, out collider);

    internal LSCollider GetColliderByServiceIndex(int serviceIndex) => _colliders[serviceIndex];

    internal int FirstColliderRegistrationId => _colliders.FirstRegistrationId;

    internal LSCollider GetColliderByRegistrationId(int id, out int nextId) => _colliders.GetAtRegistration(id, out nextId);

    internal SwiftList<LSCollider> PrepareReplayColliders() => _colliders.PrepareReplayColliders();

    private void AddServiceRefreshCollider(LSCollider collider)
    {
        collider.SetServiceRefreshIndex(_serviceRefreshColliders.Count);
        _serviceRefreshColliders.Add(collider);
    }

    private void RemoveServiceRefreshCollider(LSCollider collider)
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
            LSCollider moved = _serviceRefreshColliders[lastIndex];
            _serviceRefreshColliders[index] = moved;
            moved.SetServiceRefreshIndex(index);
        }

        _serviceRefreshColliders.RemoveAt(lastIndex);
        collider.ClearServiceRefreshIndex();
    }

}
