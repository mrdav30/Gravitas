//=======================================================================
// GravitasWorldContext.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Chronicler.Hashing;
using Chronicler.Timing;
using FixedMathSharp;
using Gravitas.CollisionHandling;
using Gravitas.Diagnostics;
using Gravitas.Queries;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Grids.Topology;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Owns Gravitas runtime state for one explicit <see cref="GridWorld"/>.
/// </summary>
/// <remarks>
/// Owns world lifetime, deterministic timing, physics registries, collision
/// partitioning, queries, coroutines, and lifecycle hooks for one simulation.
/// </remarks>
/// <content>Owns world lifetime, context services, configuration and the host lifecycle.</content>
public sealed partial class GravitasWorldContext : IDisposable
{
    private static readonly object _worldOwnershipLock = new();

    private static readonly SwiftDictionary<GridWorld, GravitasWorldContext> _worldOwners = new();

    private readonly GravitasClock _clock = new();

    private readonly GravitasLifecycleHooks _hooks = new();

    private readonly SwiftList<SolidBody> _pendingGroundingSkips = new();

    private readonly bool _ownsWorld;

    private bool _disposed;

    private long _lateSimulateToken;

    private int _simulationPhaseDepth;

    private SolidBody? _movementSource;
    private SwiftPackedSet<SolidBody>? _changedSpatialMotion;
    private SwiftPackedSet<SolidBody2D>? _changedPlanarMotion;

    private bool _fixedStepOpen;
    private bool _dispatchingColliderAttachments;
    private bool _notifyingSettings;

    internal bool IsBetweenFixedSteps => !_disposed && !_fixedStepOpen && _simulationPhaseDepth == 0;

    internal bool IsClearingSession { get; private set; }

    internal void EnterSimulationPhase() => _simulationPhaseDepth++;

    private void ThrowIfNotifyingSettings()
    {
        if (_notifyingSettings)
            throw new InvalidOperationException("Settings and the simulation lifecycle cannot change during settings notifications.");
    }

    internal void ExitSimulationPhase() => _simulationPhaseDepth--;

    internal void ThrowIfLifecycleChangeBlocked()
    {
        ThrowIfNotifyingSettings();
        ThrowIfDispatchingColliderAttachments();
    }

    internal void ThrowIfPhysicsResetBlocked()
    {
        ThrowIfLifecycleChangeBlocked();
        if (!IsClearingSession && MixedCollisions.ActivePairCount != 0)
            throw new InvalidOperationException("Reset the context or leave Mixed before clearing registrations with live Mixed pairs.");
    }

    internal void ThrowIfDispatchingColliderAttachments()
    {
        if (_dispatchingColliderAttachments)
            throw new InvalidOperationException("Collider registration and simulation cannot change during collider attachment events.");
    }

    internal void BeginColliderAttachmentEvents()
    {
        _dispatchingColliderAttachments = true;
        EnterSimulationPhase();
    }

    internal void EndColliderAttachmentEvents()
    {
        ExitSimulationPhase();
        _dispatchingColliderAttachments = false;
    }

    internal void ThrowIfFixedStepMutationNotAllowed()
    {
        ThrowIfNotifyingSettings();
        ChronicleGuard.ThrowIfTrue(
            _fixedStepOpen || _simulationPhaseDepth > 0,
            nameof(GravitasWorldContext),
            "Settings, body roles, static poses and loaded state can change only outside the Simulate-to-LateSimulate fixed-step transaction.");
    }

    private GravitasWorldContext(GridWorld world, bool ownsWorld)
    {
        World = world;
        _ownsWorld = ownsWorld;
        Settings = PhysicsSettings.DefaultSettings();
        Environment = PhysicsEnvironment.Default(Settings.FrameRate);
        CollisionScratch = new CollisionSatScratch();
        Diagnostics = new GravitasDiagnosticSink(this);
        Constraints3D = new GravitasConstraint3DService(this);
        Constraints2D = new GravitasConstraint2DService(this);
        Collisions = new GravitasCollisionService(this);
        Collisions2D = new GravitasCollision2DService(this);
        Physics = new GravitasPhysicsService(this);
        Physics2D = new GravitasPhysics2DService(this);
        MixedCollisions = new GravitasMixedCollisionService(this);
        Query2D = new GravitasQuery2DService(this);
        Query3D = new GravitasQuery3DService(this);
        QueryMixed = new GravitasQueryMixedService(this);
        Coroutines = new GravitasCoroutineService(this);
        _observedGridChangeSequence = World.ChangeSequence;
        World.OnChangeCommitted += OnQueryPartitionWorldChange;
        Settings.Owner = this;
    }

    /// <summary>
    /// Gets the explicit GridForge world owned or referenced by this context.
    /// </summary>
    public GridWorld World { get; }

    /// <summary>
    /// Gets this context's world-local physics settings.
    /// </summary>
    public PhysicsSettings Settings { get; private set; }

    /// <summary>
    /// Gets this context's world-local physical environment values.
    /// </summary>
    public PhysicsEnvironment Environment { get; }

    /// <summary>
    /// Gets this context's world-local collision partitioning service.
    /// </summary>
    public GravitasCollisionService Collisions { get; }

    /// <summary>
    /// Gets this context's world-local pure 2D collision partitioning service.
    /// </summary>
    public GravitasCollision2DService Collisions2D { get; }

    /// <summary>
    /// Gets this context's world-local physics registration and pair service.
    /// </summary>
    public GravitasPhysicsService Physics { get; }

    /// <summary>
    /// Gets this context's world-local pure 2D physics service.
    /// </summary>
    public GravitasPhysics2DService Physics2D { get; }

    internal GravitasMixedCollisionService MixedCollisions { get; }

    /// <summary>
    /// Gets this context's world-local pure 2D query service.
    /// </summary>
    public GravitasQuery2DService Query2D { get; }

    /// <summary>
    /// Gets this context's world-local 3D query service.
    /// </summary>
    public GravitasQuery3DService Query3D { get; }

    /// <summary>
    /// Gets this context's explicit mixed 3D/2D query service.
    /// </summary>
    public GravitasQueryMixedService QueryMixed { get; }

    /// <summary>
    /// Gets this context's world-local lockstep coroutine service.
    /// </summary>
    public GravitasCoroutineService Coroutines { get; }

    /// <summary>
    /// Gets this context's deterministic diagnostic sink.
    /// </summary>
    public GravitasDiagnosticSink Diagnostics { get; }

    /// <summary>
    /// Gets this context's world-local 3D constraint and ragdoll service.
    /// </summary>
    public GravitasConstraint3DService Constraints3D { get; }

    /// <summary>
    /// Gets this context's world-local pure 2D constraint and ragdoll service.
    /// </summary>
    public GravitasConstraint2DService Constraints2D { get; }

    internal CollisionSatScratch CollisionScratch { get; }

    private Constraints.RagdollPoseBatch? _ragdollPoses;
    internal Constraints.RagdollPoseBatch RagdollPoses => _ragdollPoses ??= new();

    /// <summary>
    /// Gets whether this context has been disposed.
    /// </summary>
    public bool IsDisposed => _disposed;

    /// <summary>
    /// Gets a representative grid cell edge for this context's world.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public Fixed64 VoxelSize
    {
        get
        {
            ThrowIfDisposed();
            return GridTopologyMetricUtility.GetRepresentativeCellEdge(World);
        }
    }

    /// <summary>
    /// Gets this context's fixed simulation frame rate.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public int FrameRate
    {
        get
        {
            ThrowIfDisposed();
            return _clock.FrameRate;
        }
    }

    /// <summary>
    /// Gets this context's fixed simulation time step.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public Fixed64 DeltaTime
    {
        get
        {
            ThrowIfDisposed();
            return _clock.DeltaTime;
        }
    }

    /// <summary>
    /// Gets the reciprocal of this context's fixed simulation time step.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public Fixed64 InvDeltaTime
    {
        get
        {
            ThrowIfDisposed();
            return _clock.InvDeltaTime;
        }
    }

    /// <summary>
    /// Gets this context's simulated frame count.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public long FrameCount
    {
        get
        {
            ThrowIfDisposed();
            return _clock.FrameCount;
        }
    }

    /// <summary>
    /// Gets elapsed simulation time, preserving the history of step-size changes.
    /// </summary>
    /// <value>Elapsed deterministic time in this clock lifetime, including steps taken at previous frame rates.</value>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public ChronicleTimestamp ElapsedTime
    {
        get
        {
            ThrowIfDisposed();
            return _clock.ElapsedTime;
        }
    }

    /// <summary>
    /// Gets this context's accumulated visualization time.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public Fixed64 AccumulatedTime
    {
        get
        {
            ThrowIfDisposed();
            return _clock.AccumulatedTime;
        }
    }

    /// <summary>
    /// Gets whether this context's visualization accumulation will reset on the next visualize call.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public bool ResetAccumulation
    {
        get
        {
            ThrowIfDisposed();
            return _clock.ResetAccumulation;
        }
    }

    internal bool ResetAccumulationThisVisualize
    {
        get
        {
            ThrowIfDisposed();
            return _clock.ResetAccumulationThisVisualize;
        }
    }

    internal long LateSimulateToken => _lateSimulateToken;

    // A reset can replace the future, but it cannot erase a completed
    // approach or give a pending receiver a second full step.
    internal bool RetainMotionOnReset(SolidBody body) =>
        _movementSource != null
        && (_movementSource == body || body.HasContinuousCollisionApproach || Physics.HasProcessedMotion(body));

    internal bool RetainMotionOnReset(SolidBody2D body) =>
        _movementSource != null && (body.HasContinuousCollisionApproach || Physics2D.HasProcessedMotion(body));

    // A callback can combine a reset, pose edits and impulses. Publish each
    // final path once, in first-edit order, before the next body searches.
    internal void RecordMotionChange(SolidBody body)
    {
        if (_movementSource != null && _movementSource != body)
            (_changedSpatialMotion ??= new()).Add(body);
    }

    internal void RecordMotionChange(SolidBody2D body)
    {
        if (_movementSource != null)
            (_changedPlanarMotion ??= new()).Add(body);
    }

    internal void NotifyMovement(SolidBody source, Action callback)
    {
        // Nested notifications share the outer edit set. Only its owner can
        // publish or discard it, even when a nested exception is caught.
        if (_movementSource != null)
        {
            callback();
            return;
        }

        _movementSource = source;
        try
        {
            callback();
            if (_changedSpatialMotion != null)
            {
                foreach (var body in _changedSpatialMotion.AsReadOnlySpan())
                    Physics.RefreshChangedMotion(body);
            }

            if (_changedPlanarMotion != null)
            {
                foreach (var body in _changedPlanarMotion.AsReadOnlySpan())
                    Physics2D.RefreshChangedMotion(body);
            }
        }
        finally
        {
            _movementSource = null;
            _changedSpatialMotion?.Clear();
            _changedPlanarMotion?.Clear();
        }
    }

    internal object CaptureClockLifetime()
    {
        ThrowIfDisposed();
        return _clock.Lifetime;
    }

    internal bool TryReadClockLifetime(object? lifetime, out ChronicleTimestamp elapsedTime)
    {
        // Recording an old body may still read its clock after the host releases its grid.
        elapsedTime = _clock.ElapsedTime;
        return !_disposed && ReferenceEquals(lifetime, _clock.Lifetime);
    }

    internal void QueueGroundingSkip(SolidBody body) => _pendingGroundingSkips.Add(body);

    internal void CancelGroundingSkip(SolidBody body)
    {
        for (int i = 0; i < _pendingGroundingSkips.Count; i++)
        {
            if (!ReferenceEquals(_pendingGroundingSkips[i], body))
                continue;
            _pendingGroundingSkips.RemoveAt(i);
            return;
        }
    }

    private void StartPendingGroundingSkips()
    {
        // Requests from host coroutines and hooks start on the following step.
        for (int i = _pendingGroundingSkips.Count - 1; i >= 0; i--)
        {
            SolidBody body = _pendingGroundingSkips[i];
            _pendingGroundingSkips.RemoveAt(i);
            body.StartGroundingSkip(_clock.ElapsedTime);
        }
    }

    internal void ValidateClockLifetime(object lifetime)
    {
        ThrowIfDisposed();
        ChronicleGuard.ThrowIfTrue(!ReferenceEquals(lifetime, _clock.Lifetime),
            nameof(GravitasWorldContext), "The wait belongs to a previous simulation lifetime.");
    }

    internal long GetDeadlineFrame(long framesFromNow)
    {
        ThrowIfDisposed();
        return _clock.GetDeadlineFrame(framesFromNow);
    }

    /// <summary>
    /// Gets this context's visualization accumulation expressed in simulation frames.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public Fixed64 ExpectedAccumulation
    {
        get
        {
            ThrowIfDisposed();
            return _clock.ExpectedAccumulation;
        }
    }

    /// <summary>
    /// Computes a deterministic fixed-width hash of this context's replay-relevant physics state.
    /// </summary>
    /// <param name="mode">Selects whether diagnostic solver/cache state is included in addition to authoritative state.</param>
    /// <returns>A deterministic hash suitable for lockstep replay conformance checks.</returns>
    /// <remarks>
    /// The hash includes context settings, environment values, body state, collider shape/filter state,
    /// retained pair/contact state, and continuation-affecting CCD handoff state. It excludes host object
    /// identity, delegates, diagnostics buffers, debug draw data, query scratch buffers, and visualization
    /// interpolation caches.
    /// </remarks>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public ChronicleHash ComputeReplayHash(
        GravitasReplayHashMode mode = GravitasReplayHashMode.Authoritative)
    {
        ThrowIfDisposed();
        ThrowIfDispatchingColliderAttachments();
        return GravitasReplayHashService.Compute(this, mode);
    }

    /// <summary>
    /// Attaches a context to a host-owned <see cref="GridWorld"/>.
    /// </summary>
    /// <param name="world">The active world to bind.</param>
    /// <param name="takeOwnership">True when disposing this context should dispose the supplied world.</param>
    /// <returns>A context bound to <paramref name="world"/>.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="world"/> is null.</exception>
    /// <exception cref="System.InvalidOperationException">The world is inactive or already attached to a live Gravitas context.</exception>
    public static GravitasWorldContext Attach(GridWorld world, bool takeOwnership = false)
    {
        ChronicleGuard.ThrowIfNull(world, nameof(world));
        return CreateRegistered(world, takeOwnership);
    }

    /// <summary>
    /// Creates a context with an owned <see cref="GridWorld"/>.
    /// </summary>
    /// <param name="spatialGridCellSize">Ordinary-grid spatial lookup cell size for the created world.</param>
    /// <returns>A context that owns its created world.</returns>
    public static GravitasWorldContext CreateOwned(
        int spatialGridCellSize = GridWorld.DefaultSpatialGridCellSize)
    {
        return CreateRegistered(
            new GridWorld(spatialGridCellSize),
            ownsWorld: true);
    }

    /// <summary>
    /// Advances this context's deterministic simulation clock and ordered simulate hooks.
    /// </summary>
    /// <exception cref="InvalidOperationException">The frame counter or required late-simulation phase counter is exhausted. The bound grid world is inactive.</exception>
    /// <exception cref="OverflowException">The next elapsed timestamp or a queued grounding deadline is unrepresentable.</exception>
    /// <remarks>Frame and clock exhaustion reject before state changes. A queued grounding deadline is resolved after the clock advances.</remarks>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    public void Simulate()
    {
        ThrowIfDisposed();
        ThrowIfLifecycleChangeBlocked();
        PhysicsRuntimeMode runtimeMode = Settings.RuntimeMode;
        if ((runtimeMode.Runs3D() && Physics.SimulatePhysics)
            || (runtimeMode.Runs2D() && Physics2D.SimulatePhysics)
            || runtimeMode.RunsMixedContacts())
            ThrowIfLateSimulateTokenExhausted();
        // Clock exhaustion must reject before opening the containing fixed step.
        _clock.Simulate();
        RefreshQueryPartitions();
        _fixedStepOpen = true;
        EnterSimulationPhase();
        try
        {
            if (runtimeMode.Runs3D())
                Physics.Simulate();
            if (runtimeMode.Runs2D())
                Physics2D.Simulate();
            if (runtimeMode.RunsMixedContacts())
                MixedCollisions.Simulate();

            StartPendingGroundingSkips();
            Coroutines.Simulate();
            _hooks.InvokeSimulate();
        }
        catch
        {
            _fixedStepOpen = false;
            throw;
        }
        finally
        {
            ExitSimulationPhase();
        }
    }

    /// <summary>
    /// Runs this context's late-simulation step.
    /// </summary>
    /// <exception cref="InvalidOperationException">The independent late-simulation phase counter is exhausted. Rejection occurs
    /// before this call changes world state. The bound grid world is inactive.</exception>
    /// <exception cref="OverflowException">
    /// A body position cannot be represented. Earlier step work may already have advanced;
    /// stop and restore a known state before continuing.
    /// </exception>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    public void LateSimulate()
    {
        ThrowIfDisposed();
        ThrowIfLifecycleChangeBlocked();
        PhysicsRuntimeMode runtimeMode = Settings.RuntimeMode;
        bool willRun3D = runtimeMode.Runs3D() && Physics.SimulatePhysics;
        bool willRun2D = runtimeMode.Runs2D() && Physics2D.SimulatePhysics;
        bool willRunMixed = runtimeMode.RunsMixedContacts();
        if (willRun3D || willRun2D || willRunMixed)
            AdvanceLateSimulateToken();
        RefreshQueryPartitions();
        _fixedStepOpen = true;
        EnterSimulationPhase();
        try
        {
            _clock.LateSimulate();
            // A 3D mover may hand off to an unprocessed planar receiver.
            // Both processed sets must describe this step before either runs.
            if (willRun3D)
                Physics.BeginContinuousCollisionFrame();
            if (willRun2D)
                Physics2D.BeginContinuousCollisionFrame();
            bool ran3D = willRun3D
                && Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: true);
            bool ran2D = willRun2D
                && Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: true);
            ProcessQueuedContinuousCollisionHandoffs(ran3D, ran2D);
            if (ran3D)
                Physics.CompleteLateSimulatePhysicsStep(deferSleep: willRunMixed);
            if (ran2D)
                Physics2D.CompleteLateSimulatePhysicsStep(deferSleep: willRunMixed);
            if (willRunMixed)
            {
                MixedCollisions.LateSimulate();
                UpdateAutomaticSleep(ran3D, ran2D, mixed: true);
            }

            _hooks.InvokeLateSimulate();
        }
        finally
        {
            ExitSimulationPhase();
            _fixedStepOpen = false;
        }
        Physics.PublishCollisionPositionStates();
        Physics2D.PublishCollisionPositionStates();
        RefreshQueryPartitions();
        if (willRun3D)
            Physics.Attachments.Update();
        if (willRun2D)
            Physics2D.Attachments.Update();
    }

    private void ProcessQueuedContinuousCollisionHandoffs(bool runs3D, bool runs2D)
    {
        if (!runs3D && !runs2D)
            return;

        try
        {
            int limit = Settings.ContinuousCollisionMaxToiIterations;
            // Each service drains its own continuations. Only Mixed can hand work
            // back to the other service and needs a shared, 3D-first budget.
            if (runs3D && runs2D && Settings.RuntimeMode.RunsMixedContacts())
            {
                ProcessMixedHandoffs(limit);
                return;
            }

            if (runs3D)
                Physics.ProcessQueuedContinuousCollisionHandoffs(limit);
            if (runs2D)
                Physics2D.ProcessQueuedContinuousCollisionHandoffs(limit);
        }
        catch
        {
            if (runs3D)
                Physics.AbortContinuousCollisionHandoffFrame();
            if (runs2D)
                Physics2D.AbortContinuousCollisionHandoffFrame();
            throw;
        }
    }

    private void ProcessMixedHandoffs(int remaining)
    {
        while (remaining > 0)
        {
            int before = remaining;
            remaining -= Physics.ProcessQueuedContinuousCollisionHandoffs(remaining);
            if (remaining > 0)
                remaining -= Physics2D.ProcessQueuedContinuousCollisionHandoffs(remaining);
            if (remaining == before)
                return;
        }

        // Discard continuations handed back to a queue after its final turn.
        Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 0);
        Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 0);
    }

    internal void AdvanceLateSimulateToken()
    {
        ThrowIfLateSimulateTokenExhausted();
        _lateSimulateToken++;
    }

    private void ThrowIfLateSimulateTokenExhausted() =>
        ChronicleGuard.ThrowIfTrue(_lateSimulateToken == long.MaxValue,
            nameof(GravitasWorldContext), "The late-simulation phase counter is exhausted.");

    /// <summary>
    /// Runs this context's visualization accumulation step.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public void Visualize()
    {
        ThrowIfDisposed();
        _clock.Visualize();
        PhysicsRuntimeMode runtimeMode = Settings.RuntimeMode;
        if (runtimeMode.Runs3D())
            Physics.Visualize();
        if (runtimeMode.Runs2D())
            Physics2D.Visualize();
        if (runtimeMode.RunsMixedContacts())
            MixedCollisions.Visualize();

        _hooks.InvokeVisualize();
    }

    /// <summary>
    /// Runs this context's host-owned late-visualization hook phase.
    /// </summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public void LateVisualize()
    {
        ThrowIfDisposed();
        _hooks.InvokeLateVisualize();
    }

    /// <summary>Starts a new clock lifetime and resets the context-owned simulation services.</summary>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <remarks>Abandons an unfinished step and starts a new clock lifetime. Clears runtime registrations,
    /// queries, coroutines and diagnostics before invoking reset hooks. If coroutine cleanup throws,
    /// diagnostics are still cleared and reset hooks are skipped.</remarks>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public void Reset()
    {
        ThrowIfDisposed();
        ThrowIfLifecycleChangeBlocked();
        // A nested simulation callback still owns its phase depth until it returns.
        _fixedStepOpen = false;
        _lateSimulateToken = 0;
        _clock.Reset();
        ClearSession();
        try
        {
            Coroutines.Reset();
        }
        finally
        {
            Diagnostics.Reset();
        }
        _hooks.InvokeReset();
    }

    private void ClearSession()
    {
        _pendingGroundingSkips.Clear();
        // Voxel removal calls back into each service. Do not grow pools we are about to discard.
        IsClearingSession = true;
        try
        {
            Collisions.Reset();
            Collisions2D.Reset();
            Physics.Reset();
            Physics2D.Reset();
            MixedCollisions.Reset();
        }
        finally
        {
            IsClearingSession = false;
        }
        Query2D.Reset();
        Query3D.Reset();
        QueryMixed.Reset();
        // No registrations from the previous topology remain to reconcile.
        _queryPartitionTopologyChanged = false;
    }

    /// <summary>
    /// Updates this context's fixed simulation frame rate.
    /// </summary>
    /// <param name="frameRate">The new frame rate. Must be within the supported physics settings range.</param>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">The specified rate is outside the supported range of 1 through PhysicsSettings.MaxResolvableFrameRate.</exception>
    /// <exception cref="System.InvalidOperationException">The context is stepping, notifying settings observers or inactive.</exception>
    public void SetFrameRate(int frameRate)
    {
        ThrowIfDisposed();
        ThrowIfFixedStepMutationNotAllowed();
        _clock.SetFrameRate(frameRate);
        Settings.FrameRate = frameRate;
        NotifySettingsChanged(retireMixed: false, notifyRate: true);
    }

    /// <summary>
    /// Applies context-local settings and synchronizes frame-derived clock state.
    /// </summary>
    /// <param name="settings">The settings instance to own.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="settings"/> is null.</exception>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The new settings belong to another context, a fixed step is in progress, or the bound grid world is inactive.</exception>
    /// <exception cref="System.ArgumentException">The requested mixed configuration would exceed the supported geometry reach of a registered collider.</exception>
    /// <remarks>Validation precedes ownership transfer. The new settings and clock commit before any Mixed exits,
    /// followed by frame-rate callbacks. Callback failures do not roll back the change.</remarks>
    public void ApplySettings(PhysicsSettings settings)
    {
        ThrowIfDisposed();
        ChronicleGuard.ThrowIfNull(settings, nameof(settings));
        ChronicleGuard.ThrowIfTrue(settings.Owner != null && !ReferenceEquals(settings.Owner, this),
            nameof(settings), "Physics settings are already owned by another context.");
        ApplyRuntimeMode(settings.RuntimeMode, settings);
    }

    internal void ApplyRuntimeMode(PhysicsRuntimeMode mode, PhysicsSettings? replacement = null)
    {
        ValidateMixedGeometry(mode, (replacement ?? Settings).Mixed2DHalfThickness);
        bool retireMixed = Settings.RuntimeMode.RunsMixedContacts() && !mode.RunsMixedContacts();
        if (replacement == null)
            Settings.CommitRuntimeMode(mode);
        else
        {
            _clock.SetFrameRate(replacement.FrameRate);
            Settings.Owner = null;
            Settings = replacement;
            replacement.Owner = this;
        }
        if (retireMixed || replacement != null)
            NotifySettingsChanged(retireMixed, notifyRate: replacement != null);
    }

    private void NotifySettingsChanged(bool retireMixed, bool notifyRate)
    {
        SwiftList<Exception>? failures = null;
        _notifyingSettings = true;
        try
        {
            if (retireMixed)
                MixedCollisions.RetirePairsForModeChange(ref failures);
            if (notifyRate)
                _hooks.InvokeFrameRateChanged();
        }
        catch (Exception error)
        {
            CollisionNotificationExceptions.Capture(ref failures, error);
        }
        finally
        {
            _notifyingSettings = false;
        }
        CollisionNotificationExceptions.ThrowIfAny(failures);
    }

    internal void ValidateMixedGeometry(PhysicsRuntimeMode mode, Fixed64 halfThickness)
    {
        ThrowIfDisposed();
        ThrowIfFixedStepMutationNotAllowed();
        if (mode != PhysicsRuntimeMode.TwoD && Physics2D.Attachments.HasAttachments)
            throw new InvalidOperationException("Active collider attachments require a pure 2D context.");
        if (mode != PhysicsRuntimeMode.ThreeD && Physics.Attachments.HasAttachments)
            throw new InvalidOperationException("Active collider attachments require a pure 3D context.");
        if (!mode.RunsMixedContacts())
            return;
        for (int i = 0; i < Physics2D.ColliderCount; i++)
            Physics2D.GetColliderByServiceIndex(i).ValidateMixedGeometry(halfThickness);
    }

    /// <summary>
    /// Counts complete steps in a duration using the current fixed step size.
    /// </summary>
    /// <param name="duration">A nonnegative duration in seconds.</param>
    /// <returns>The complete-step count, rounded down using exact raw-unit division.</returns>
    /// <remarks>This is not a historical timestamp-to-frame lookup.</remarks>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public long GetFrameCountForDuration(Fixed64 duration)
    {
        ThrowIfDisposed();
        return _clock.GetFrameCountForDuration(duration);
    }

    internal IDisposable RegisterOnSimulate(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnSimulate(owner, order, callback);
    }

    internal IDisposable RegisterOnLateSimulate(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnLateSimulate(owner, order, callback);
    }

    internal IDisposable RegisterOnVisualize(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnVisualize(owner, order, callback);
    }

    internal IDisposable RegisterOnLateVisualize(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnLateVisualize(owner, order, callback);
    }

    internal IDisposable RegisterOnReset(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnReset(owner, order, callback);
    }

    internal IDisposable RegisterOnFrameRateChanged(string owner, int order, Action callback)
    {
        ThrowIfDisposed();
        return _hooks.RegisterOnFrameRateChanged(owner, order, callback);
    }

    /// <summary>Ends this session and detaches its physics partitions. A borrowed world remains available for reattachment.</summary>
    public void Dispose()
    {
        ThrowIfLifecycleChangeBlocked();
        lock (_worldOwnershipLock)
        {
            if (_disposed)
                return;

            // Detach voxel payloads and invalidate registrations before another context can reuse their IDs.
            ClearSession();
            World.OnChangeCommitted -= OnQueryPartitionWorldChange;
            Settings.Owner = null;
            _disposed = true;
            try
            {
                Coroutines.Deactivate();
            }
            finally
            {
                try
                {
                    if (_ownsWorld && World.IsActive)
                        World.Dispose();
                }
                finally
                {
                    ReleaseWorldOwnership(this);
                }
            }
        }
    }

    private static GravitasWorldContext CreateRegistered(GridWorld world, bool ownsWorld)
    {
        lock (_worldOwnershipLock)
        {
            ChronicleGuard.ThrowIfTrue(
                !world.IsActive,
                nameof(GravitasWorldContext),
                "GravitasWorldContext requires an active GridWorld.");
            ThrowIfWorldOwned(world);
            GravitasWorldContext context = new(world, ownsWorld);
            _worldOwners[world] = context;
            return context;
        }
    }

    private static void ThrowIfWorldOwned(GridWorld world)
    {
        ChronicleGuard.ThrowIfTrue(
            _worldOwners.ContainsKey(world),
            nameof(GravitasWorldContext),
            "GridWorld is already attached to an active GravitasWorldContext.");
    }

    private static void ReleaseWorldOwnership(GravitasWorldContext context)
    {
        _worldOwners.Remove(context.World);
    }

    internal void ThrowIfDisposed()
    {
        ChronicleGuard.ThrowIfDisposed(_disposed, nameof(GravitasWorldContext));
        ChronicleGuard.ThrowIfTrue(
            !World.IsActive,
            nameof(GravitasWorldContext),
            "GravitasWorldContext is bound to an inactive GridWorld.");
    }
}
