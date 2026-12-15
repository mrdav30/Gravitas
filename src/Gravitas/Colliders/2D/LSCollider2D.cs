//=======================================================================
// LSCollider2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Chronicler;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Support;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas.Colliders;



/// <summary>
/// Common runtime type for the closed set of Gravitas-owned pure 2D collider
/// shapes. Use <see cref="ColliderShapeDefinition2D.CreateCollider"/> when
/// constructing from engine-adapter shape data.
/// </summary>
/// <content>Owns planar collider state, registration, authored mutations and recording.</content>
public abstract partial class LSCollider2D : IRecordable, IColliderHierarchyNode, IPhysicsColliderRegistryItem
{
    internal LSCollider2D() { }

    private SolidBody2D? _body;
    private IMatterAgent? _agent;
    private GravitasWorldContext? _context;
    private LSCompoundCollider2D? _compoundOwner;
    private Fixed64 _compoundLocalRotation;
    private Vector2d _compoundLocalScale = Vector2d.One;
    private int _id = -1;
    private int _serviceIndex = -1;
    private int _replayOrder = -1;
    private int _replayOrdinal = -1;
    private long _lifetimeVersion;
    private int _serviceRefreshIndex = -1;
    private bool _isActive = true;
    private bool _isTrigger;
    private PhysicsLayer _layer = new();
    private PhysicsLayerMask _ignoredCollisionLayers = PhysicsLayerMask.None;
    private PhysicsMaterial _material = PhysicsMaterial.Default;
    private Vector2d _localOffset;
    private FixedBoundArea _bounds;
    private FixedBoundBox _mixedBounds3D;
    private Fixed64? _mixedHalfThicknessOverride;
    private Fixed64 _mixedHalfThickness;
    private Fixed64 _mixedSlabCenterY;
    private uint _shapeVersion;
    private readonly ColliderRuntimeShapeState<ColliderShapeSnapshot2D> _runtimeShapeState = new();
    private ColliderPartitionState2D _partitionState;
    private ColliderPartitionState _mixedPartitionState;
    private ColliderQueryState _queryState;
    private ColliderPairState<CollisionPair2D> _pairState;
    private ColliderHierarchyState _hierarchyState;





    /// <summary>
    /// Raised while this collider is touching another collider that owns a 2D body.
    /// </summary>
    public event Body2DCollisionFunc? OnContact;

    /// <summary>
    /// Raised on the first simulation frame this non-trigger collider touches another 2D body.
    /// </summary>
    public event Body2DCollisionFunc? OnContactEnter;

    /// <summary>
    /// Raised when this collider stops touching another 2D body.
    /// </summary>
    public event Body2DCollisionFunc? OnContactExit;

    /// <summary>
    /// Raised on the first simulation frame this collider participates in a valid trigger pair.
    /// </summary>
    public event Trigger2DCollisionFunc? OnTriggerEnter;

    /// <summary>
    /// Raised each simulation frame this collider participates in an overlapped valid trigger pair.
    /// </summary>
    public event Trigger2DCollisionFunc? OnTriggerStay;

    /// <summary>
    /// Raised when this collider stops participating in a valid trigger pair.
    /// </summary>
    public event Trigger2DCollisionFunc? OnTriggerExit;

    /// <summary>Raised while this collider has a physical mixed contact with a 3D collider.</summary>
    public event Mixed2DCollisionFunc? OnMixedContact;
    /// <summary>Raised when this collider begins a physical mixed contact with a 3D collider.</summary>
    public event Mixed2DCollisionFunc? OnMixedContactEnter;
    /// <summary>Raised when this collider ends a physical mixed contact with a 3D collider.</summary>
    public event Mixed2DCollisionFunc? OnMixedContactExit;

    /// <summary>
    /// Raised on the first mixed 2D/3D simulation frame this collider participates in a valid trigger pair.
    /// </summary>
    public event Mixed2DCollisionFunc? OnMixedTriggerEnter;

    /// <summary>
    /// Raised each mixed 2D/3D simulation frame this collider participates in an overlapped valid trigger pair.
    /// </summary>
    public event Mixed2DCollisionFunc? OnMixedTriggerStay;

    /// <summary>
    /// Raised when this collider stops participating in a valid mixed 2D/3D trigger pair.
    /// </summary>
    public event Mixed2DCollisionFunc? OnMixedTriggerExit;

    /// <summary>Gets the context-local runtime collider identifier.</summary>
    public int Id => _id;

    internal int ReplayOrdinal => _replayOrdinal;

    internal long LifetimeVersion => _lifetimeVersion;

    internal StaticSurface2D? StaticSurface { get; set; }

    internal bool IsDeactivationInProgress { get; set; }

    internal LSCompoundCollider2D? CompoundOwner => _compoundOwner;

    internal int ServiceRefreshIndex => _serviceRefreshIndex;

    internal bool IsPartitioned => _partitionState.IsPartitioned;

    internal SwiftList<WorldVoxelIndex>? PartitionCoordinates => _partitionState.Coordinates;

    internal int PartitionKind => _partitionState.LastPartitionKind;

    internal bool IsMixedPartitioned => _mixedPartitionState.IsPartitioned;

    internal SwiftList<WorldVoxelIndex>? MixedPartitionCoordinates => _mixedPartitionState.Coordinates;

    internal int MixedPartitionKind => _mixedPartitionState.LastPartitionKind;

    internal uint BroadPhaseVersion => _partitionState.BroadPhaseVersion;

    internal uint ContactDependencyVersion { get; private set; }

    internal uint RuntimeShapeVersion => _runtimeShapeState.RuntimeVersion;

    internal bool HasHostBinding => _agent != null;

    internal int CollisionPairCount => _pairState.CollisionPairCount;

    internal int CollisionPairHolderCount => _pairState.CollisionPairHolderCount;

    internal SwiftDictionary<int, CollisionPair2D>? CollisionPairs => _pairState.CollisionPairs;

    internal SwiftHashSet<int>? CollisionPairHolders => _pairState.CollisionPairHolders;

    /// <summary>Gets the owning 2D body, or <see langword="null"/> for a bodyless collider.</summary>
    public SolidBody2D? Body => _body;

    /// <summary>
    /// Gets whether this collider is bodyless or belongs to an explicit static
    /// body role.
    /// </summary>
    public bool IsStatic => _body == null || _body.IsStatic;

    internal bool RequiresServiceSideRefresh => _body == null || _body.DynamicId < 0;

    /// <summary>Gets the host agent to which this collider is bound.</summary>
    /// <exception cref="System.InvalidOperationException">2D collider is not bound to an IMatterAgent.</exception>
    public IMatterAgent Agent
    {
        get
        {
            ChronicleGuard.ThrowIfTrue(
                _agent == null,
                nameof(LSCollider2D),
                "2D collider is not bound to an IMatterAgent.");
            return _agent!;
        }
    }

    internal IMatterAgent? AgentOrNull => _agent;

    /// <summary>Gets the world context to which this collider is bound.</summary>
    /// <exception cref="System.InvalidOperationException">2D collider is not bound to a GravitasWorldContext.</exception>
    public GravitasWorldContext Context
    {
        get
        {
            ChronicleGuard.ThrowIfTrue(
                _context == null,
                nameof(LSCollider2D),
                "2D collider is not bound to a GravitasWorldContext.");
            return _context!;
        }
    }

    /// <summary>Gets or sets whether this collider participates in runtime physics.</summary>
    public bool IsActive
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _isActive;
        set
        {
            ThrowIfCompoundPartLifecycle(nameof(IsActive));

            if (_isActive == value)
                return;

            if (_context == null || _id < 0)
            {
                _isActive = value;
                return;
            }

            _context.ThrowIfDispatchingColliderAttachments();
            if (value)
            {
                RebuildRuntimeShapeState();
                _isActive = true;
                _context.Collisions2D.RefreshColliderPartition(this);
                if (_context.Settings.RuntimeMode.RunsMixedContacts())
                    _context.MixedCollisions.Refresh2DColliderPartition(this);
            }
            else
            {
                StaticSurface?.Remove(this);
                _isActive = false;
                _context.Collisions2D.ClearPartitionedCollider(this, force: true);
                if (IsMixedPartitioned)
                    _context.MixedCollisions.ClearPartitioned2DCollider(this, force: true);
            }
        }
    }

    /// <summary>
    /// Gets or sets whether this bodyless collider is a trigger volume.
    /// Trigger volumes raise trigger enter/stay/exit callbacks for valid overlap
    /// pairs and never apply physical response.
    /// </summary>
    public bool IsTrigger
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _isTrigger;
        set => SetTrigger(value);
    }

    /// <summary>
    /// Gets or sets the single physics layer used by 2D collision matrix and query-mask filtering.
    /// </summary>
    /// <value>A zero-based layer index from 0 through 31.</value>
    public PhysicsLayer Layer
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _layer;
        set
        {
            if (_layer == value) return;
            _layer = value;
            MarkContactDependencyChanged();
            _body?.Wake();
        }
    }

    /// <summary>
    /// Gets or sets physical layers this collider ignores for collider-to-collider
    /// interactions. Public queries continue to use the caller's query mask.
    /// </summary>
    /// <value>Bits select layers excluded from physical pairs with this collider. A zero mask adds no exclusions.</value>
    public PhysicsLayerMask IgnoredCollisionLayers
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _ignoredCollisionLayers;
        set
        {
            if (_ignoredCollisionLayers == value)
                return;

            _ignoredCollisionLayers = value;
            MarkContactDependencyChanged();
            _body?.Wake();
        }
    }

    /// <summary>
    /// Gets or sets the deterministic surface material used by pure 2D and
    /// mixed collision response for this collider.
    /// </summary>
    public PhysicsMaterial Material
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _material;
        set
        {
            if (_material == value)
                return;

            _material = value;
            MarkContactDependencyChanged(surfaceNeighborsChanged: false);
            OnMaterialChanged();
            _body?.Wake();
        }
    }

    /// <summary>Gets the runtime pure 2D shape family.</summary>
    public abstract ColliderType2D Shape { get; }

    /// <summary>Gets the deterministic pure 2D narrow-phase ordering priority.</summary>
    public virtual int Priority => ColliderSettings2D.GetPriority(Shape);

    internal uint RaycastVersion
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _queryState.RaycastVersion;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set => _queryState.RaycastVersion = value;
    }

    internal uint CircleQueryVersion
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _queryState.CircleQueryVersion;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set => _queryState.CircleQueryVersion = value;
    }

    /// <summary>Gets whether this collider has a hierarchy parent.</summary>
    public bool IsChild => _hierarchyState.IsChild;

    /// <summary>Gets whether this collider is configured as or currently owns a hierarchy parent.</summary>
    public bool IsParent => _hierarchyState.IsParent;

    /// <summary>Gets the context-local identifier of the parent collider, or -1 when unparented.</summary>
    /// <value>Context-local ID, or -1 when unparented. Use the dimensional parent properties to identify the owning service.</value>
    public int ParentId => ParentKey.Id;

    /// <summary>Gets the 2D parent collider, when the parent belongs to the 2D runtime.</summary>
    public LSCollider2D? Parent2D => _hierarchyState.Parent as LSCollider2D;

    /// <summary>Gets the 3D parent collider, when the parent belongs to the 3D runtime.</summary>
    public LSCollider? Parent3D => _hierarchyState.Parent as LSCollider;

    internal LSCollider2D? TopParent2D => _hierarchyState.TopParent as LSCollider2D;

    internal LSCollider? TopParent3D => _hierarchyState.TopParent as LSCollider;

    internal int HierarchyChildCount => _hierarchyState.ChildCount;

    internal ColliderHierarchyKey HierarchyKey => Id >= 0 ? ColliderHierarchyKey.Create2D(Id) : ColliderHierarchyKey.None;

    internal ColliderHierarchyKey ParentKey => _hierarchyState.ParentKey;

    internal ColliderHierarchyKey TopParentKey => _hierarchyState.TopParentKey;

    internal ColliderHierarchyState HierarchyState => _hierarchyState;

    ColliderHierarchyKey IColliderHierarchyNode.HierarchyKey => HierarchyKey;

    IColliderHierarchyNode? IColliderHierarchyNode.HierarchyParent => _hierarchyState.Parent;

    /// <summary>Gets or sets the unscaled local center offset.</summary>
    public Vector2d LocalOffset
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _localOffset;
        set
        {
            if (_localOffset == value)
                return;

            ValidateGeometryMutation(offset: value);
            _localOffset = value;
            MarkShapeDirty();
        }
    }

    /// <summary>Gets the committed pure 2D world-space bounds.</summary>
    public FixedBoundArea Bounds => _bounds;

    internal FixedBoundBox MixedBounds3D => _mixedBounds3D;

    internal Fixed64 MixedHalfThickness => _mixedHalfThickness;

    internal Fixed64 MixedSlabCenterY => _mixedSlabCenterY;

    /// <summary>
    /// Gets or sets the optional half-thickness used when this 2D collider is embedded into mixed 2D/3D contacts.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D mixed half-thickness override must be greater than zero.</exception>
    public Fixed64? MixedHalfThicknessOverride
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _mixedHalfThicknessOverride;
        set
        {
            if (value.HasValue)
            {
                ChronicleGuard.ThrowIfArgument(
                    value.Value <= Fixed64.Zero,
                    nameof(value),
                    "2D mixed half-thickness override must be greater than zero.");
            }

            if (_mixedHalfThicknessOverride == value)
                return;

            ValidateGeometryMutation(halfThickness: value ?? _context?.Settings.Mixed2DHalfThickness
                ?? PhysicsSettings.DefaultMixed2DHalfThickness);
            _mixedHalfThicknessOverride = value;
            MarkShapeDirty();
        }
    }

    /// <summary>Gets the minimum world X coordinate of <see cref="Bounds"/>.</summary>
    public Fixed64 MinX => _bounds.Min.X;

    /// <summary>Gets the maximum world X coordinate of <see cref="Bounds"/>.</summary>
    public Fixed64 MaxX => _bounds.Max.X;

    /// <summary>Gets the minimum planar Y coordinate of <see cref="Bounds"/>.</summary>
    public Fixed64 MinY => _bounds.Min.Y;

    /// <summary>Gets the maximum planar Y coordinate of <see cref="Bounds"/>.</summary>
    public Fixed64 MaxY => _bounds.Max.Y;

    internal void Initialize(SolidBody2D body)
    {
        InitCore(body.Agent, body);
    }

    /// <summary>Binds and registers this collider as a bodyless pure 2D collider.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="agent"/> is null.</exception>
    /// <exception cref="System.ArgumentException">2D collider is already registered or bound to another host agent.</exception>
    public void InitializeWithNoBody(IMatterAgent agent)
    {
        ThrowIfCompoundPartLifecycle(nameof(InitializeWithNoBody));
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        agent.Context.ThrowIfDispatchingColliderAttachments();
        ChronicleGuard.ThrowIfArgument(
            Id >= 0 || (HasHostBinding && !ReferenceEquals(_agent, agent)),
            nameof(agent),
            "2D collider is already registered or bound to another host agent.");
        PreflightInitialization(agent);
        InitCore(agent, null);
        Context.Physics2D.AssimilateCollider(this);
    }

    internal void PreflightBodyInitialization(
        SolidBody2D body,
        Vector2d requestedPosition,
        Fixed64 requestedRotation)
    {
        ThrowIfCompoundPartLifecycle(nameof(Initialize));
        ChronicleGuard.ThrowIfNull(body, nameof(body));
        ThrowIfTriggerWouldAttachToBody(nameof(Initialize));
        PreflightInitialization(
            body.Agent,
            useRequestedPose: true,
            requestedPosition,
            requestedRotation);
    }

    private void PreflightInitialization(
        IMatterAgent agent,
        bool useRequestedPose = false,
        Vector2d requestedPosition = default,
        Fixed64 requestedRotation = default)
    {
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        OnBeforeInitialize(agent);
        PrepareStandaloneInitialization(
            agent,
            useRequestedPose,
            requestedPosition,
            requestedRotation);
    }

    private void InitCore(IMatterAgent agent, SolidBody2D? body)
    {
        _lifetimeVersion++;
        _body = body;
        _agent = agent;
        _context = agent.Context;
        _isActive = true;
        _queryState.Reset();
        _hierarchyState.Initialize(agent.IsParent);
        ContactDependencyVersion = 0;
        PublishPreparedShape();
    }

    /// <summary>Validates or prepares derived shape state before runtime registration.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    protected virtual void OnBeforeInitialize(IMatterAgent agent) { }

    internal void SetPhysicsState(int id, int serviceIndex, int replayOrder)
    {
        ChronicleGuard.ThrowIfNegative(id, nameof(id));
        ChronicleGuard.ThrowIfNegative(serviceIndex, nameof(serviceIndex));
        ChronicleGuard.ThrowIfNegative(replayOrder, nameof(replayOrder));
        _id = id;
        _serviceIndex = serviceIndex;
        _replayOrder = replayOrder;
        _replayOrdinal = -1;
    }

    internal void SetServiceIndex(int serviceIndex)
    {
        ChronicleGuard.ThrowIfNegative(serviceIndex, nameof(serviceIndex));
        _serviceIndex = serviceIndex;
    }

    internal void SetReplayOrdinal(int replayOrdinal)
    {
        ChronicleGuard.ThrowIfNegative(replayOrdinal, nameof(replayOrdinal));
        _replayOrdinal = replayOrdinal;
    }

    internal void SetServiceRefreshIndex(int serviceRefreshIndex)
    {
        ChronicleGuard.ThrowIfNegative(serviceRefreshIndex, nameof(serviceRefreshIndex));
        _serviceRefreshIndex = serviceRefreshIndex;
    }

    internal void ClearServiceRefreshIndex()
    {
        _serviceRefreshIndex = -1;
    }

    internal void ClearPhysicsState()
    {
        _partitionState.MarkUnpartitioned();
        _partitionState.ClearCoordinates();
        _mixedPartitionState.MarkUnpartitioned();
        _mixedPartitionState.ClearCoordinates();
        _pairState.ClearCollisionPairs();
        _pairState.ClearCollisionPairHolders();
        _id = -1;
        _serviceIndex = -1;
        _replayOrder = -1;
        _replayOrdinal = -1;
        _serviceRefreshIndex = -1;
    }

    void IPhysicsColliderRegistryItem.SetRegistryState(int id, int serviceIndex, int replayOrder) =>
        SetPhysicsState(id, serviceIndex, replayOrder);

    int IPhysicsColliderRegistryItem.ServiceIndex => _serviceIndex;

    int IPhysicsColliderRegistryItem.ReplayOrder => _replayOrder;

    int IPhysicsColliderRegistryItem.ReplayOrdinal => ReplayOrdinal;

    int IPhysicsColliderRegistryItem.PreviousRegistrationId { get; set; } = -1;

    int IPhysicsColliderRegistryItem.NextRegistrationId { get; set; } = -1;

    void IPhysicsColliderRegistryItem.SetRegistryServiceIndex(int serviceIndex) =>
        SetServiceIndex(serviceIndex);

    void IPhysicsColliderRegistryItem.SetRegistryReplayOrdinal(int replayOrdinal) =>
        SetReplayOrdinal(replayOrdinal);

    void IPhysicsColliderRegistryItem.ClearRegistryState() => ClearPhysicsState();

    internal void ClearBindingState()
    {
        _body = null;
        _agent = null;
        _context = null;
        _preparedContext = null;
    }

    /// <summary>Unregisters this collider, or deactivates its owning body.</summary>
    public void Deactivate()
    {
        ThrowIfCompoundPartLifecycle(nameof(Deactivate));
        GravitasPhysics2DService? physics = _context?.Physics2D;
        _context?.ThrowIfDispatchingColliderAttachments();
        if (IsDeactivationInProgress)
            return;

        if (_body != null)
        {
            _body.Deactivate();
            return;
        }

        var registration = new ColliderLifetimeToken2D(this);
        SwiftList<Exception>? notificationExceptions = _id >= 0 ? physics!.DessimilateCollider(this) : null;
        if (!registration.IsCurrentLifetime)
        {
            CollisionNotificationExceptions.ThrowFirst(notificationExceptions);
            return;
        }

        _isActive = false;
        ClearBindingState();
        physics?.Attachments.RetireForCollider(this, notificationExceptions);
    }

    /// <summary>Refreshes bodyless collider shape and broad-phase state for one simulation step.</summary>
    public void Simulate()
    {
        ThrowIfCompoundPartLifecycle(nameof(Simulate));
        _context?.ThrowIfDispatchingColliderAttachments();

        if (!IsActive)
            return;

        Rebuild();
    }

    internal bool Rebuild(bool geometryOnly = false)
    {
        if (!RebuildRuntimeShapeState(geometryOnly))
            return false;

        if (_id >= 0)
            return _context!.Collisions2D.RefreshColliderPartitionAfterShapeChange(this);

        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool RebuildRuntimeShapeOnly(bool skipUnchangedMassProperties = false) =>
        RebuildRuntimeShapeState(skipUnchangedMassProperties: skipUnchangedMassProperties);

    internal void ValidateCurrentRuntimeTransform() =>
        PrepareRuntimeShape(
            CaptureShapeSnapshot(),
            includeBodyAttachment: true);

    /// <summary>Assigns a 2D hierarchy parent used for collision exclusion.</summary>
    /// <param name="parent">Hierarchy parent used for pair filtering.</param>
    public void SetParent(LSCollider2D parent)
    {
        ThrowIfCompoundPartLifecycle(nameof(SetParent));
        if (_hierarchyState.SetParent(this, parent))
        {
            MarkContactDependencyChanged();
            _body?.Wake();
        }
    }

    /// <summary>Assigns a 3D hierarchy parent used for mixed collision exclusion.</summary>
    /// <param name="parent">Hierarchy parent used for pair filtering.</param>
    public void SetParent(LSCollider parent)
    {
        ThrowIfCompoundPartLifecycle(nameof(SetParent));
        if (_hierarchyState.SetParent(this, parent))
        {
            MarkContactDependencyChanged();
            _body?.Wake();
        }
    }

    /// <summary>Removes this collider from its current hierarchy parent.</summary>
    public void ClearParent()
    {
        ThrowIfCompoundPartLifecycle(nameof(ClearParent));
        if (_hierarchyState.ClearParent(this))
        {
            MarkContactDependencyChanged();
            _body?.Wake();
        }
    }

    /// <summary>Gets whether hierarchy rules exclude collision with another 2D collider.</summary>
    /// <param name="other">Other collider in the hierarchy.</param>
    /// <returns>True when the hierarchy excludes contacts between these colliders.</returns>
    public bool IsSibling(LSCollider2D other) =>
        _hierarchyState.ExcludesCollisionWith(other._hierarchyState, HierarchyKey, other.HierarchyKey);

    internal bool ExcludesMixedCollisionWith(LSCollider other) =>
        _hierarchyState.ExcludesCollisionWith(other.HierarchyState, HierarchyKey, other.HierarchyKey);

    internal SwiftList<WorldVoxelIndex> GetOrCreatePartitionCoordinates()
    {
        _partitionState.Coordinates ??= new();
        return _partitionState.Coordinates;
    }

    internal SwiftList<WorldVoxelIndex> GetOrCreateMixedPartitionCoordinates()
    {
        _mixedPartitionState.Coordinates ??= new();
        return _mixedPartitionState.Coordinates;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool MatchesPartitionGridBounds(Vector2d min, Vector2d max, int partitionKind) =>
        _partitionState.MatchesGridBounds(min, max, partitionKind);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool MatchesMixedPartitionGridBounds(Vector3d min, Vector3d max, int partitionKind) =>
        _mixedPartitionState.IsPartitioned
        && _mixedPartitionState.LastGridBoundsMin == min
        && _mixedPartitionState.LastGridBoundsMax == max
        && _mixedPartitionState.LastPartitionKind == partitionKind;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkPartitioned(Vector2d min, Vector2d max, int partitionKind)
    {
        _partitionState.SetPreviousGridBounds(min, max, partitionKind);
        _partitionState.MarkPartitioned();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkMixedPartitioned(Vector3d min, Vector3d max, int partitionKind)
    {
        _mixedPartitionState.SetPreviousGridBounds(min, max, partitionKind);
        _mixedPartitionState.MarkPartitioned();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkUnpartitioned() => _partitionState.MarkUnpartitioned();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkMixedUnpartitioned() => _mixedPartitionState.MarkUnpartitioned();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearPartitionCoordinates() => _partitionState.ClearCoordinates();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearMixedPartitionCoordinates() => _mixedPartitionState.ClearCoordinates();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsPositionInPlanarBounds(Fixed64 cellEdge, Vector3d worldPosition)
    {
        Fixed64 padding = cellEdge * Fixed64.Half;
        return worldPosition.X >= MinX - padding
            && worldPosition.X <= MaxX + padding
            && worldPosition.Z >= MinY - padding
            && worldPosition.Z <= MaxY + padding;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IsPositionInMixedBounds(Fixed64 cellEdge, Vector3d worldPosition)
    {
        Fixed64 padding = cellEdge * Fixed64.Half;
        return worldPosition.X >= _mixedBounds3D.Min.X - padding
            && worldPosition.X <= _mixedBounds3D.Max.X + padding
            && worldPosition.Y >= _mixedBounds3D.Min.Y - padding
            && worldPosition.Y <= _mixedBounds3D.Max.Y + padding
            && worldPosition.Z >= _mixedBounds3D.Min.Z - padding
            && worldPosition.Z <= _mixedBounds3D.Max.Z + padding;
    }

    internal bool TryGetCollisionPair(int otherId, out CollisionPair2D? collisionPair) =>
        _pairState.TryGetCollisionPair(otherId, out collisionPair);

    internal bool TryAddCollisionPair(int otherId, CollisionPair2D collisionPair) =>
        _pairState.TryAddCollisionPair(otherId, collisionPair);

    internal bool TryRemoveCollisionPair(int otherId, out CollisionPair2D? collisionPair) =>
        _pairState.TryRemoveCollisionPair(otherId, out collisionPair);

    internal bool TryAddCollisionPairHolder(int otherId) => _pairState.TryAddCollisionPairHolder(otherId);

    internal bool TryRemoveCollisionPairHolder(int otherId) => _pairState.TryRemoveCollisionPairHolder(otherId);

    internal void ClearCollisionPairState()
    {
        _pairState.ClearCollisionPairs();
        _pairState.ClearCollisionPairHolders();
    }

    internal void ClearRuntimeRelationships()
    {
        ClearChildParentReferences();
        ClearParent();
    }

    private Fixed64 ResolveAgentRotation()
    {
        return _agent == null
            ? Fixed64.Zero
            : _agent.Transform.WorldRotationXZRadians;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void BindContext(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        ChronicleGuard.ThrowIfArgument(
            _context != null && !ReferenceEquals(_context, context),
            nameof(context),
            "2D collider is already bound to a different GravitasWorldContext.");
        _context = context;
    }

    internal void ReserveCompoundPart(
        LSCompoundCollider2D owner,
        Fixed64 localRotation,
        Vector2d localScale)
    {
        ChronicleGuard.ThrowIfNull(owner, nameof(owner));
        ChronicleGuard.ThrowIfArgument(
            HasHostBinding,
            nameof(owner),
            "2D compound collider parts cannot be initialized as standalone colliders.");
        ChronicleGuard.ThrowIfArgument(
            _compoundOwner != null && !ReferenceEquals(_compoundOwner, owner),
            nameof(owner),
            "2D compound collider part is already owned by another compound collider.");

        _compoundOwner = owner;
        _compoundLocalRotation = localRotation;
        _compoundLocalScale = localScale;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void ThrowIfCompoundPartLifecycle(string operation)
    {
        ChronicleGuard.ThrowIfTrue(
            _compoundOwner != null,
            operation,
            "2D compound collider parts are geometry owned by LSCompoundCollider2D and cannot run standalone lifecycle operations.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ExactMassPoint2D TransformRelativeMassPropertyPointExact(
        Vector2d partRelativePoint)
    {
        GetCurrentScaleFactors(
            out Vector2d ownerScale,
            out _);
        return _compoundOwner == null
            ? ExactMassPoint2D.CreateScaledLocalComposition(
                LocalOffset,
                ownerScale,
                Vector2d.Zero,
                Vector2d.One,
                partRelativePoint,
                Fixed64.Zero)
            : ExactMassPoint2D.CreateScaledLocalComposition(
                _compoundOwner.LocalOffset,
                ownerScale,
                LocalOffset,
                ownerScale,
                partRelativePoint,
                _compoundLocalRotation);
    }

    internal Fixed64 CompoundLocalRotation => _compoundLocalRotation;

    /// <summary>Rotates a planar vector and removes fixed-point epsilon residue.</summary>
    /// <param name="value">Vector in the physics plane.</param>
    /// <param name="radians">Rotation angle in radians.</param>
    /// <returns>Rotated planar vector with near-zero components cleaned up.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    protected static Vector2d Rotate(Vector2d value, Fixed64 radians)
    {
        if (radians == Fixed64.Zero)
            return value;

        return ClampNearZero(Vector2d.Rotate(value, radians));
    }

    /// <summary>Replaces vector components within fixed-point epsilon of zero.</summary>
    /// <param name="value">Vector in the physics plane.</param>
    /// <returns>Input vector with components within the epsilon threshold set to zero.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    protected static Vector2d ClampNearZero(Vector2d value)
    {
        Fixed64 x = value.X.Abs() <= Fixed64.Epsilon ? Fixed64.Zero : value.X;
        Fixed64 y = value.Y.Abs() <= Fixed64.Epsilon ? Fixed64.Zero : value.Y;
        return new Vector2d(x, y);
    }

    private void SetTrigger(bool value)
    {
        if (_isTrigger == value)
            return;

        if (value)
            ThrowIfCannotEnableTrigger(nameof(IsTrigger));

        _isTrigger = value;
        StaticSurface?.Invalidate(this);
    }

    internal void MarkContactDependencyChanged(bool notifySurface = true, bool surfaceNeighborsChanged = true)
    {
        LSCollider2D owner = this;
        while (owner._compoundOwner != null)
            owner = owner._compoundOwner;
        owner.ContactDependencyVersion++;
        if (notifySurface) owner.StaticSurface?.Invalidate(owner, includeNeighbors: surfaceNeighborsChanged);
    }

    private void ThrowIfCannotEnableTrigger(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _body != null,
            operation,
            "2D trigger colliders must be initialized without a SolidBody2D. Use InitializeWithNoBody for trigger volumes.");
        ChronicleGuard.ThrowIfArgument(
            _compoundOwner != null,
            operation,
            "2D compound collider parts are not trigger identities. Set IsTrigger on the owning compound collider.");
    }

    private void ThrowIfTriggerWouldAttachToBody(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _isTrigger,
            operation,
            "2D trigger colliders must be initialized without a SolidBody2D. Use InitializeWithNoBody for trigger volumes.");
    }

    private void ThrowIfLoadedTriggerHasBody(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _isTrigger && _body != null,
            operation,
            "Loaded 2D trigger state is invalid for a collider attached to a SolidBody2D.");
    }

    /// <inheritdoc/>
    /// <exception cref="System.ArgumentException">2D mixed half-thickness override must be greater than zero.</exception>
    public void RecordData(IChronicler chronicler)
    {
        if (chronicler.Mode == SerializationMode.Loading)
            _context?.ThrowIfDispatchingColliderAttachments();
        RecordValues.Look(chronicler, ref _isActive, "Active", true);
        RecordValues.Look(chronicler, ref _isTrigger, "IsTrigger", false);
        RecordValues.Look(chronicler, ref _layer, "Layer", new());
        RecordValues.Look(chronicler, ref _ignoredCollisionLayers, "IgnoredCollisionLayers", PhysicsLayerMask.None);
        RecordValues.Look(chronicler, ref _material, "Material", PhysicsMaterial.Default);
        RecordValues.Look(chronicler, ref _localOffset, "LocalOffset", Vector2d.Zero);
        RecordValues.Look(chronicler, ref _mixedHalfThicknessOverride, "MixedHalfThicknessOverride");
        RecordShapeData(chronicler);

        if (chronicler.Mode == SerializationMode.Loading)
        {
            ChronicleGuard.ThrowIfArgument(_mixedHalfThicknessOverride <= Fixed64.Zero,
                nameof(MixedHalfThicknessOverride), "2D mixed half-thickness override must be greater than zero.");
            ThrowIfLoadedTriggerHasBody(nameof(IsTrigger));
            ApplyLoadedState();
        }
    }

    /// <summary>Records derived authored shape data.</summary>
    /// <param name="chronicler">Active recording pass. A reading pass populates the existing instance.</param>
    protected virtual void RecordShapeData(IChronicler chronicler) { }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IgnoresCollisionLayer(PhysicsLayer layer) => _ignoredCollisionLayers.Includes(layer);

    private void ApplyLoadedState()
    {
        // The record populates the field directly. Refresh inherited part
        // materials without waking the restored body through its setter.
        OnMaterialChanged();
        _runtimeShapeState.MarkDirty();
        if (_context == null)
            return;

        RebuildRuntimeShapeState();

        if (_id < 0)
            return;

        if (!_isActive)
        {
            if (IsPartitioned)
                _context.Collisions2D.ClearPartitionedCollider(this, force: true);
            MarkUnpartitioned();
            ClearPartitionCoordinates();

            if (IsMixedPartitioned)
                _context.MixedCollisions.ClearPartitioned2DCollider(this, force: true);
            MarkMixedUnpartitioned();
            ClearMixedPartitionCoordinates();
            return;
        }

        _context.Collisions2D.RefreshColliderPartition(this);
        if (_context.Settings.RuntimeMode.RunsMixedContacts())
            _context.MixedCollisions.Refresh2DColliderPartition(this);
    }
}
