//=======================================================================
// LSCollider.cs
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
using Gravitas.Queries;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>
/// Common runtime type for the closed set of Gravitas-owned 3D collider
/// shapes. Use <see cref="ColliderShapeDefinition.CreateCollider"/> when
/// constructing from engine-adapter shape data.
/// </summary>
public abstract partial class LSCollider : IRecordable, IColliderHierarchyNode, IPhysicsColliderRegistryItem
{
    internal LSCollider() { }

    #region Fields and Properties

    /// <summary>Controls collider debug diagnostics.</summary>
    protected bool _debug;
    /// <summary>Controls collider shape debug drawing.</summary>
    protected bool _drawShape;
    private bool _drawPartitions;
    private bool _drawBoundingBox;

    private bool _active = true;
    private bool _deactivationInProgress;
    /// <summary>Gets or sets whether this collider participates in runtime physics.</summary>
    public bool IsActive
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _active;
        set
        {
            ThrowIfCompoundPartLifecycle(nameof(IsActive));

            if (_active == value)
                return;

            if (_context == null || _id < 0)
            {
                _active = value;
                return;
            }

            _context.ThrowIfDispatchingColliderAttachments();
            if (value)
            {
                RebuildRuntimeShapeOnly();
                _active = true;
                InitialPartition();
                if (_context.Settings.RuntimeMode.RunsMixedContacts())
                    _context.MixedCollisions.Refresh3DColliderPartition(this);
                return;
            }

            _active = false;
            if (this is LSMeshCollider mesh) mesh.StaticSurface?.Remove(mesh);
            ClearInactivePartitions();
        }
    }

    private void ClearInactivePartitions()
    {
        // A direct membership can survive removal of the collider's geometry-assigned coordinates.
        Context.Collisions.RemovePlanarQueryCandidate(_id);
        if (IsPartitioned)
            Context.Collisions.ClearPartitionedObject(this, force: true);
        if (IsMixedPartitioned)
            Context.MixedCollisions.ClearPartitioned3DCollider(this, force: true);
    }

    private bool _isTrigger;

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

    private int _id = -1;
    /// <summary>Gets the context-local runtime collider identifier.</summary>
    public int Id => _id;

    private int _serviceIndex = -1;

    private int _replayOrder = -1;

    private int _replayOrdinal = -1;
    internal int ReplayOrdinal => _replayOrdinal;

    private long _lifetimeVersion;
    internal long LifetimeVersion => _lifetimeVersion;

    internal bool IsDeactivationInProgress => _deactivationInProgress;

    private int _serviceRefreshIndex = -1;
    internal int ServiceRefreshIndex => _serviceRefreshIndex;

    private IMatterAgent? _agent;
    internal IMatterAgent? AgentOrNull => _agent;

    private GravitasWorldContext? _context;
    /// <summary>Gets the world context to which this collider is bound.</summary>
    /// <exception cref="System.InvalidOperationException">Collider is not bound to a GravitasWorldContext.</exception>
    public GravitasWorldContext Context
    {
        get
        {
            ChronicleGuard.ThrowIfTrue(
                _context == null,
                nameof(LSCollider),
                "Collider is not bound to a GravitasWorldContext.");
            return _context!;
        }
    }

    private SolidBody? _body;
    /// <summary>Gets the owning 3D body, or <see langword="null"/> for a bodyless collider.</summary>
    public SolidBody? Body => _body;

    /// <summary>
    /// Gets whether this collider is bodyless or belongs to an explicit static
    /// body role.
    /// </summary>
    public bool IsStatic => _body == null || _body.IsStatic;

    internal bool RequiresServiceSideRefresh => _body == null || _body.DynamicId < 0;

    private LSCompoundCollider? _compoundOwner;
    private FixedQuaternion _compoundLocalRotation = FixedQuaternion.Identity;
    private Vector3d _compoundLocalScale = Vector3d.One;

    private readonly ColliderRuntimeShapeState<ColliderShapeSnapshot> _runtimeShapeState = new();
    private bool _deferredMassRefresh;
    private ColliderPartitionState _partitionState;
    private ColliderPartitionState _mixedPartitionState;
    private ColliderQueryState _queryState;
    private ColliderPairState<CollisionPair> _pairState;
    private ColliderHierarchyState _hierarchyState;

    internal uint RuntimeShapeVersion => _runtimeShapeState.RuntimeVersion;

    internal bool HasHostBinding => _agent != null;

    internal LSCompoundCollider? CompoundOwner => _compoundOwner;

    /// <summary>Gets the runtime world position, or sets it for a bodyless collider.</summary>
    /// <exception cref="System.InvalidOperationException">Compound collider parts inherit position from their owning compound collider. Collider is not bound to a static transform. Body-owned collider positions must be changed through their SolidBody. Collider has no body or static transform.</exception>
    public Vector3d Position
    {
        get => _compoundOwner?.Center
            ?? Body?.Position3d
            ?? _agent?.Transform.WorldPosition
            ?? throw new InvalidOperationException("Collider has no body or static transform.");
        set
        {
            ChronicleGuard.ThrowIfTrue(
                _compoundOwner != null,
                nameof(Position),
                "Compound collider parts inherit position from their owning compound collider.");
            ChronicleGuard.ThrowIfTrue(
                _agent == null,
                nameof(Position),
                "Collider is not bound to a static transform.");
            ChronicleGuard.ThrowIfTrue(
                _body != null,
                nameof(Position),
                "Body-owned collider positions must be changed through their SolidBody.");

            if (_agent.Transform.WorldPosition == value)
                return;
            SetBodylessWorldPose(value, default, setRotation: false, nameof(Position));
        }
    }

    /// <summary>Gets the committed world rotation, or sets it for a bodyless collider.</summary>
    /// <exception cref="System.InvalidOperationException">Compound collider parts inherit rotation from their owning compound collider. Collider is not bound to a static transform. Body-owned collider rotations must be changed through their SolidBody. Collider has no committed runtime shape.</exception>
    public FixedQuaternion Rotation
    {
        get => _hasCommittedShape
            ? _committedRotation
            : throw new InvalidOperationException(
                "Collider has no committed runtime shape.");
        set
        {
            ChronicleGuard.ThrowIfTrue(
                _compoundOwner != null,
                nameof(Rotation),
                "Compound collider parts inherit rotation from their owning compound collider.");
            ChronicleGuard.ThrowIfTrue(
                _agent == null,
                nameof(Rotation),
                "Collider is not bound to a static transform.");
            ChronicleGuard.ThrowIfTrue(
                _body != null,
                nameof(Rotation),
                "Body-owned collider rotations must be changed through their SolidBody.");

            if (_agent.Transform.WorldRotation == value)
                return;
            SetBodylessWorldPose(default, value, setRotation: true, nameof(Rotation));
        }
    }

    /// <summary>Gets the owning body's linear velocity, or zero for a bodyless collider.</summary>
    public Vector3d Velocity => Body?.LinearVelocity ?? Vector3d.Zero;

    /// <summary>Gets the GridForge world owned by this collider's context.</summary>
    public GridWorld World => Context.World;

    /// <summary>Gets the transform that supplies this collider's runtime pose.</summary>
    /// <exception cref="System.InvalidOperationException">Collider has no body or static transform.</exception>
    public FixedTransform Transform => _compoundOwner?.Transform
        ?? Body?.PositionTransform
        ?? _agent?.Transform
        ?? throw new InvalidOperationException("Collider has no body or static transform.");

    private PhysicsLayer _layer = new();
    private PhysicsLayerMask _ignoredCollisionLayers = PhysicsLayerMask.None;

    private void NotifyFilterChanged()
    {
        MarkContactDependencyChanged();
        _context?.Physics.InvalidateGroundFilters();
        _body?.Wake();
    }

    /// <summary>Gets or sets the single physics layer used for collision and query filtering.</summary>
    /// <value>A zero-based layer index from 0 through 31.</value>
    public PhysicsLayer Layer
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _layer;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            if (_layer == value) return;
            _layer = value;
            NotifyFilterChanged();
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
            NotifyFilterChanged();
        }
    }

    private PhysicsMaterial _material = PhysicsMaterial.Default;

    /// <summary>
    /// Gets or sets the deterministic surface material used by collision
    /// response for this collider.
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

    /// <summary>Gets whether this collider currently has 3D broad-phase partition membership.</summary>
    public bool IsPartitioned => _partitionState.IsPartitioned;

    /// <summary>
    /// Used for preventing culling for the first frame this object is added to a new partition node.
    /// </summary>
    public bool PartitionChanged
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _partitionState.PartitionChanged;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set => _partitionState.PartitionChanged = value;
    }

    internal uint BroadPhaseVersion => _partitionState.BroadPhaseVersion;

    /// <summary>
    /// Center of collider in local space, used for calculating bounds and offsets. Should be set in the Setup method of each collider type.
    /// </summary>
    protected Vector3d _offset;

    /// <summary>
    /// Gets or sets the unscaled local center offset used by bounds and shape-derived state.
    /// </summary>
    public Vector3d LocalOffset
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _offset;
        set
        {
            if (_offset == value)
                return;

            ValidateGeometryMutation(value, _size, _radius);
            _offset = value;
            MarkShapeDirty();
        }
    }

    /// <summary>Gets the runtime 3D shape family.</summary>
    public abstract ColliderType Shape { get; }
    /// <summary>Gets the deterministic narrow-phase ordering priority.</summary>
    public abstract int Priority { get; }

    /// <summary>Stores the unscaled radius for radius-based collider shapes.</summary>
    protected Fixed64 _radius = Fixed64.Half;

    /// <summary>
    /// Gets or sets the unscaled shape radius used by radius-based colliders.
    /// </summary>
    /// <exception cref="System.ArgumentException">Collider radius must be greater than zero.</exception>
    public Fixed64 Radius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _radius;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value <= Fixed64.Zero,
                nameof(value),
                "Collider radius must be greater than zero.");

            if (_radius == value)
                return;

            ValidateGeometryMutation(_offset, _size, value);
            _radius = value;
            OnRadiusChanged();
            MarkShapeDirty();
        }
    }

    /// <summary>Gets the effective radius used by this collider after applying scale.</summary>
    /// <value>A world-space length. Derived shapes determine the radius from their scaled geometry.</value>
    public virtual Fixed64 ScaledRadius => GetCurrentScaledRadius();

    /// <summary>Gets the squared scaled bounding radius.</summary>
    public Fixed64 ScaledRadiusSqr => ScaledRadius * ScaledRadius;

    /// <summary>Stores the unscaled local collider size.</summary>
    protected Vector3d _size = Vector3d.One;

    /// <summary>
    /// Gets or sets the unscaled local size used when rebuilding collider bounds.
    /// </summary>
    public Vector3d Size
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _size;
        set
        {
            ValidateSize(value);
            Vector3d normalizedSize = NormalizeSize(value);
            if (_size == normalizedSize)
                return;

            ValidateGeometryMutation(_offset, normalizedSize, _radius);
            _size = normalizedSize;
            MarkShapeDirty();
        }
    }

    /// <summary>Gets the committed shape-specific measure used as the frontal-area fallback.</summary>
    public virtual Fixed64 Area { get; protected set; } = Fixed64.Zero;

    #region Grid & Partition Bounds

    /// <summary>Gets the combined owner and compound-part scale.</summary>
    /// <exception cref="System.InvalidOperationException">The combined 3D collider scale is outside the Fixed64 coordinate domain.</exception>
    /// <value>The materialized local value. Use <see cref="TryGetLocalScale"/> to check whether it fits in fixed-point coordinates.</value>
    public virtual Vector3d LocalScale
    {
        get
        {
            bool representable = TryGetLocalScale(out Vector3d scale);
            ChronicleGuard.ThrowIfTrue(
                !representable,
                nameof(LocalScale),
                "The combined 3D collider scale is outside the Fixed64 coordinate domain.");
            return scale;
        }
    }

    /// <summary>
    /// Attempts to materialize the combined owner and compound-part scale.
    /// Shape preparation retains those factors separately and does not require
    /// their product to be representable.
    /// </summary>
    /// <param name="scale">Component-wise scale along the local axes.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    public bool TryGetLocalScale(out Vector3d scale)
    {
        GetCurrentShapeScales(
            out Vector3d ownerScale,
            out Vector3d partScale);

        bool representable = Fixed64.TryMultiplyDivide(
                ownerScale.X,
                partScale.X,
                Fixed64.One,
                out Fixed64 x)
            & Fixed64.TryMultiplyDivide(
                ownerScale.Y,
                partScale.Y,
                Fixed64.One,
                out Fixed64 y)
            & Fixed64.TryMultiplyDivide(
                ownerScale.Z,
                partScale.Z,
                Fixed64.One,
                out Fixed64 z);
        scale = representable ? new Vector3d(x, y, z) : default;
        return representable;
    }

    /// <summary>
    /// Gets the component-scaled local offset.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// The scaled offset itself is outside the Fixed64 coordinate domain. The
    /// collider may still have a representable world center through exact
    /// transform cancellation.
    /// </exception>
    /// <value>The materialized local value. Use <see cref="TryGetScaledOffset"/> to check whether it fits in fixed-point coordinates.</value>
    public Vector3d ScaledOffset => GetCurrentScaledOffset();

    /// <summary>
    /// Attempts to materialize the component-scaled local offset independently
    /// from the collider's complete world transform.
    /// </summary>
    /// <param name="scaledOffset">Component-scaled local offset when representable.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    public bool TryGetScaledOffset(out Vector3d scaledOffset) =>
        TryGetCurrentScaledOffset(out scaledOffset);

    /// <summary>
    /// Bodies position in world space + collider offset (center) value
    /// </summary>
    /// <exception cref="System.InvalidOperationException">Collider has no committed runtime shape.</exception>
    public Vector3d Center => _hasCommittedShape
        ? _committedCenter
        : throw new InvalidOperationException(
            "Collider has no committed runtime shape.");

    /// <summary>Stores the committed world-space axis-aligned bounds.</summary>
    protected FixedBoundBox _bounds;
    /// <summary>Gets the committed world-space axis-aligned bounds.</summary>
    public FixedBoundBox Bounds => _bounds;
    /// <summary>Gets the minimum corner of <see cref="Bounds"/>.</summary>
    public Vector3d BoundsMin => _bounds.Min;
    /// <summary>Gets the maximum corner of <see cref="Bounds"/>.</summary>
    public Vector3d BoundsMax => _bounds.Max;

    internal bool SharesAddress(ReadOnlySpan<Voxel> run, bool complete, VoxelIndex min, VoxelIndex max) =>
        _partitionState.Coverage?.SharesAddress(run, complete, min, max) == true;
    internal PartitionCoverage Coverage => _partitionState.Coverage ??= new();
    internal PartitionCoverage MixedCoverage => _mixedPartitionState.Coverage ??= new();
    internal bool CoversVoxel(WorldVoxelIndex index) => _partitionState.Coverage?.CoversVoxel(index) == true;

    internal SwiftList<WorldScanCellIndex>? PartitionCoordinates => _partitionState.Coordinates;

    internal bool? PublishedPartitionAwake
    {
        get => _partitionState.PublishedAwake;
        set => _partitionState.PublishedAwake = value;
    }

    internal int PartitionKind => _partitionState.LastPartitionKind;

    internal bool IsMixedPartitioned => _mixedPartitionState.IsPartitioned;

    internal SwiftList<WorldScanCellIndex>? MixedPartitionCoordinates => _mixedPartitionState.Coordinates;

    internal int MixedPartitionKind => _mixedPartitionState.LastPartitionKind;

    #endregion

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
    /// <summary>Gets the 3D parent collider, when the parent belongs to the 3D runtime.</summary>
    public LSCollider? Parent3D => _hierarchyState.Parent as LSCollider;
    /// <summary>Gets the 2D parent collider, when the parent belongs to the 2D runtime.</summary>
    public LSCollider2D? Parent2D => _hierarchyState.Parent as LSCollider2D;
    internal LSCollider? TopParent3D => _hierarchyState.TopParent as LSCollider;
    internal LSCollider2D? TopParent2D => _hierarchyState.TopParent as LSCollider2D;
    internal int HierarchyChildCount => _hierarchyState.ChildCount;
    internal ColliderHierarchyKey HierarchyKey => Id >= 0 ? ColliderHierarchyKey.Create3D(Id) : ColliderHierarchyKey.None;
    internal ColliderHierarchyKey ParentKey => _hierarchyState.ParentKey;
    internal ColliderHierarchyKey TopParentKey => _hierarchyState.TopParentKey;
    internal ColliderHierarchyState HierarchyState => _hierarchyState;
    ColliderHierarchyKey IColliderHierarchyNode.HierarchyKey => HierarchyKey;
    IColliderHierarchyNode? IColliderHierarchyNode.HierarchyParent => _hierarchyState.Parent;

    #endregion

    internal void Initialize(SolidBody body)
    {
        _body = body;
        InitCore(body.Agent);
    }

    /// <summary>Binds and registers this collider as a bodyless runtime collider.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="agent"/> is null.</exception>
    /// <exception cref="System.ArgumentException">Collider is already registered or bound to another host agent.</exception>
    /// <exception cref="ObjectDisposedException">The agent's context has been disposed.</exception>
    /// <exception cref="System.OverflowException">The 3D collider registration order is exhausted.</exception>
    public void InitializeWithNoBody(IMatterAgent agent)
    {
        ThrowIfCompoundPartLifecycle(nameof(InitializeWithNoBody));
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        agent.Context.ThrowIfDispatchingColliderAttachments();
        ChronicleGuard.ThrowIfArgument(
            Id >= 0 || (HasHostBinding && !ReferenceEquals(_agent, agent)),
            nameof(agent),
            "Collider is already registered or bound to another host agent.");
        PreflightInitialization(agent);
        _body = null;
        InitCore(agent);
    }

    internal void PreflightBodyInitialization(
        SolidBody body,
        Vector3d requestedPosition,
        FixedQuaternion requestedRotation)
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
        Vector3d requestedPosition = default,
        FixedQuaternion requestedRotation = default)
    {
        ChronicleGuard.ThrowIfNull(agent, nameof(agent));
        agent.Context.ThrowIfDisposed();
        OnBeforeInitialize(agent);
        agent.Context.Physics.ColliderRegistry.EnsureRegistrationAvailable();
        PrepareStandaloneInitialization(
            agent,
            useRequestedPose,
            requestedPosition,
            requestedRotation);
    }

    private void InitCore(IMatterAgent agent)
    {
        _lifetimeVersion++;

        _queryState.Reset();

        _agent = agent;
        _active = true;
        _deactivationInProgress = false;
        BindContext(agent.Context);
        ContactDependencyVersion = 0;
        _deferredMassRefresh = false;
        PublishPreparedShape();
        Context.Physics.AssimilateCollider(this);
        _hierarchyState.Initialize(_agent.IsParent);
        OnInitialize();

        _partitionState.SetPreviousGridBounds(Vector3d.Zero, Vector3d.Zero);

        InitialPartition();
    }

    /// <summary>Validates or prepares derived shape state before runtime registration.</summary>
    /// <param name="agent">Host supplying the world context and transform for the registration.</param>
    protected virtual void OnBeforeInitialize(IMatterAgent agent) { }

    /// <summary>Runs derived initialization after runtime registration.</summary>
    protected virtual void OnInitialize() { }

    internal void ValidateCurrentRuntimeTransform()
    {
        ColliderShapeSnapshot snapshot = CaptureShapeSnapshot();
        PrepareRuntimeShape(
            snapshot,
            includeBodyAttachment: true);
    }

    private void InitialPartition()
    {
        RebuildRuntimeShapeOnly();
        RepartitionCommittedShape();
    }

    internal void RepartitionCommittedShape()
    {
        if (!IsActive)
            return;

        _partitionState.Coordinates ??= new();
        SwiftList<WorldScanCellIndex> partitionCoordinates = _partitionState.Coordinates!;
        Context.Collisions.PartitionObject(this, ref partitionCoordinates);
        _partitionState.Coordinates = partitionCoordinates;
        SetPreviousGridBounds();
        _partitionState.MarkPartitioned();
        MarkBroadPhaseChanged();
    }

    /// <summary>Refreshes bodyless collider shape and broad-phase state for one simulation step.</summary>
    public void Simulate()
    {
        _context?.ThrowIfDispatchingColliderAttachments();
        Simulate(skipUnchangedMassProperties: false);
    }

    // Share one compiled refresh path across partition preparation and
    // post-response publication instead of expanding both loops.
    [MethodImpl(MethodImplOptions.NoInlining)]
    internal void Simulate(bool skipUnchangedMassProperties)
    {
        ThrowIfCompoundPartLifecycle(nameof(Simulate));
        if (!IsActive)
            return;

        if (!IsPartitioned)
        {
            // Session teardown invalidates registration even if the host retains the collider.
            if (_id >= 0)
                InitialPartition();
            return;
        }

        bool refreshPartition = RebuildRuntimeShapeOnly(skipUnchangedMassProperties: skipUnchangedMassProperties)
            || Context.Collisions.IsPartitionRefreshRequired(this);
        PartitionChanged = false;
        if (refreshPartition)
            UpdatePartition();
    }

    private void UpdatePartition()
    {
        MarkBroadPhaseChanged();

        if (!Context.Collisions.IsPartitionRefreshRequired(this))
            return;

        SwiftList<WorldScanCellIndex> partitionCoordinates = _partitionState.Coordinates!;
        bool partitioned = Context.Collisions.PartitionObject(this, ref partitionCoordinates);
        _partitionState.Coordinates = partitionCoordinates;
        if (!partitioned)
            return;

        SetPreviousGridBounds();

        _partitionState.MarkPartitioned();
    }

    private void SetBodylessWorldPose(
        Vector3d position,
        FixedQuaternion rotation,
        bool setRotation,
        string operation)
    {
        GravitasWorldContext context = _context!;
        context.ThrowIfDisposed();
        context.ThrowIfFixedStepMutationNotAllowed();
        FixedTransform transform = _agent!.Transform;
        Vector3d localPosition = transform.LocalPosition;
        FixedQuaternion localRotation = transform.LocalRotation;
        bool transformed = setRotation
            ? transform.TrySetWorldPose(transform.WorldPosition, rotation)
            : transform.TrySetWorldPosition(position);
        ChronicleGuard.ThrowIfTrue(
            !transformed,
            operation,
            setRotation
                ? "Static collider transform cannot represent the requested world rotation."
                : "Static collider transform cannot represent the requested world position.");

        try
        {
            RebuildRuntimeShapeOnly();
        }
        catch
        {
            transform.LocalPosition = localPosition;
            transform.LocalRotation = localRotation;
            throw;
        }

        if (IsActive)
            RefreshRegisteredPartitions(context);
    }

    private void RefreshRegisteredPartitions(GravitasWorldContext context)
    {
        if (_id < 0)
            return;

        if (IsPartitioned)
            UpdatePartition();
        else
            RepartitionCommittedShape();

        if (context.Settings.RuntimeMode.RunsMixedContacts())
            context.MixedCollisions.Refresh3DColliderPartition(this);
    }

    /// <summary>Assigns a 3D hierarchy parent used for collision exclusion.</summary>
    /// <param name="parent">Hierarchy parent used for pair filtering.</param>
    public void SetParent(LSCollider parent)
    {
        ThrowIfCompoundPartLifecycle(nameof(SetParent));
        if (_hierarchyState.SetParent(this, parent))
            NotifyFilterChanged();
    }

    /// <summary>Assigns a 2D hierarchy parent used for mixed collision exclusion.</summary>
    /// <param name="parent">Hierarchy parent used for pair filtering.</param>
    public void SetParent(LSCollider2D parent)
    {
        ThrowIfCompoundPartLifecycle(nameof(SetParent));
        if (_hierarchyState.SetParent(this, parent))
            NotifyFilterChanged();
    }

    /// <summary>Removes this collider from its current hierarchy parent.</summary>
    public void ClearParent()
    {
        ThrowIfCompoundPartLifecycle(nameof(ClearParent));
        if (_hierarchyState.ClearParent(this))
            NotifyFilterChanged();
    }

    /// <summary>Gets whether hierarchy rules exclude collision with another 3D collider.</summary>
    /// <param name="other">Other collider in the hierarchy.</param>
    /// <returns>True when the hierarchy excludes contacts between these colliders.</returns>
    public bool IsSibling(LSCollider other)
    {
        return _hierarchyState.ExcludesCollisionWith(other._hierarchyState, HierarchyKey, other.HierarchyKey);
    }

    internal bool ExcludesMixedCollisionWith(LSCollider2D other) =>
        _hierarchyState.ExcludesCollisionWith(other.HierarchyState, HierarchyKey, other.HierarchyKey);

    internal bool RebuildRuntimeShapeOnly(bool refreshMassProperties = true, bool geometryOnly = false,
        bool skipUnchangedMassProperties = false)
    {
        ColliderShapeSnapshot snapshot = CaptureShapeSnapshot();
        // CCD needs pending geometry, not an extra pose-only publication that
        // would advance runtime versions and disturb retained solver caches.
        if (geometryOnly && !_runtimeShapeState.IsDirty && snapshot.OwnerScale == _committedOwnerScale)
            return false;
        if (!_runtimeShapeState.ShouldRebuild(snapshot))
            return false;

        bool contactDependencyChanged = _runtimeShapeState.IsDirty
            || snapshot.OwnerScale != _committedOwnerScale || _body?.IsDynamic != true;
        PrepareRuntimeShape(
            snapshot,
            includeBodyAttachment:
                _body != null);
        PublishPreparedShape(contactDependencyChanged);
        // A CCD sample can commit a scale or shape edit made by an earlier
        // movement callback. The final pose alone cannot reveal that edit.
        _deferredMassRefresh |= contactDependencyChanged;
        if (refreshMassProperties && (!skipUnchangedMassProperties || _deferredMassRefresh))
        {
            _body?.RefreshMassPropertiesFromColliderShape();
            _deferredMassRefresh = false;
        }
        return true;
    }

    /// <summary>Marks derived runtime shape state for deterministic rebuilding.</summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    protected void MarkShapeDirty()
    {
        _runtimeShapeState.MarkDirty();
        if (_compoundOwner != null)
        {
            _compoundOwner.MarkShapeDirty();
            return;
        }

        _body?.Wake();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void MarkBroadPhaseChanged() => _partitionState.MarkBroadPhaseChanged();

    /// <summary>Updates derived authored dimensions after <see cref="Radius"/> changes.</summary>
    protected virtual void OnRadiusChanged() { }

    /// <summary>Updates derived material state after <see cref="Material"/> changes.</summary>
    protected virtual void OnMaterialChanged() { }

    /// <summary>Normalizes an authored size for the derived shape.</summary>
    /// <param name="value">Requested full dimensions in local axes.</param>
    /// <returns>Shape-adjusted local dimensions.</returns>
    protected virtual Vector3d NormalizeSize(Vector3d value) => value;

    private static void ValidateSize(Vector3d value)
    {
        ChronicleGuard.ThrowIfArgument(
            value.X <= Fixed64.Zero || value.Y <= Fixed64.Zero || value.Z <= Fixed64.Zero,
            nameof(value),
            "Collider size components must be greater than zero.");
    }

    /// <summary>
    /// Gets the point on this collider's surface nearest to a world-space point.
    /// </summary>
    /// <param name="other">Query position in world coordinates.</param>
    /// <returns>Closest surface witness in world coordinates.</returns>
    /// <exception cref="System.InvalidOperationException">The world-space surface witness cannot be represented.</exception>
    public abstract Vector3d ClosestPointOnSurface(Vector3d other);

    /// <summary>
    /// Gets the outward surface normal at a world-space point.
    /// </summary>
    /// <param name="point">Point in world coordinates.</param>
    /// <returns>Outward surface normal in world axes.</returns>
    public abstract Vector3d GetNormalAtPoint(Vector3d point);

    // Keep the exact component ratios used for anchor normals, even when
    // subtracting two representable positions would overflow a Fixed64.
    private protected static Vector3d GetSurfaceDirection(Vector3d origin, Vector3d point)
    {
        // For an axial separation only the sign matters, even if subtraction saturates.
        bool sameX = point.X == origin.X;
        bool sameY = point.Y == origin.Y;
        bool sameZ = point.Z == origin.Z;
        if ((sameX && sameY) || (sameX && sameZ) || (sameY && sameZ))
            return WideNormalization.GetNormalized(point - origin);

        // Scale by the largest absolute component, just like the wide path.
        // MinValue has no representable positive magnitude.
        if (Vector3d.TrySubtract(point, origin, out Vector3d offset)
            && offset.X != Fixed64.MinValue
            && offset.Y != Fixed64.MinValue
            && offset.Z != Fixed64.MinValue)
            return Vector3d.GetScaleNormalized(offset);

        return WideNormalization.GetNormalized(
            Signed320.ExtendValue(WideArithmetic.Difference(point.X, origin.X)),
            Signed320.ExtendValue(WideArithmetic.Difference(point.Y, origin.Y)),
            Signed320.ExtendValue(WideArithmetic.Difference(point.Z, origin.Z)));
    }

    /// <summary>
    /// Returns the semantic closest surface feature without requiring its
    /// world point or distance to fit in one <see cref="Fixed64"/> vector.
    /// </summary>
    internal abstract FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point,
        out Vector3d normal);

    /// <summary>
    /// Retains exact primitive-solid containment alongside the selected feature.
    /// The default preserves surface-only query semantics.
    /// </summary>
    internal virtual FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point, out Vector3d normal, out bool contained)
    {
        contained = false;
        return GetClosestSurfaceAnchor(point, out normal);
    }

    /// <summary>
    /// Tries to resolve a normal that is invariant across the planar surface
    /// feature containing <paramref name="point"/>. A successful result must
    /// be a nonzero outward normal.
    /// </summary>
    internal virtual bool TryGetPlanarSurfaceNormal(Vector3d point, out Vector3d normal)
    {
        normal = Vector3d.Zero;
        return false;
    }

    /// <summary>
    /// Checks if position is in the padded bounds of the collider, used for broad phase collision detection
    /// </summary>
    /// <param name="cellPadding">The topology cell edge used to conservatively pad the bounds.</param>
    /// <param name="position">The position to check</param>
    /// <returns>True if position within bounds</returns>
    public bool IsPositionInBounds(Fixed64 cellPadding, Vector3d position)
    {
        return position.X + cellPadding >= BoundsMin.X
            && position.X - cellPadding <= BoundsMax.X
            && position.Y + cellPadding >= BoundsMin.Y
            && position.Y - cellPadding <= BoundsMax.Y
            && position.Z + cellPadding >= BoundsMin.Z
            && position.Z - cellPadding <= BoundsMax.Z;
    }

    /// <summary>
    /// Tests this collider against the prepared finite segment.
    /// </summary>
    /// <param name="worker">The prepared ray-axis worker for the owning query service.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list used when point collection is enabled. Existing entries are preserved.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    /// <remarks>
    /// Oriented boxes and meshes suppress points near any existing entry. Other primitive shapes can append repeated points.
    /// Compound parts write to the same list. A hit can add zero points. Use an empty list for independent per-collider results.
    /// </remarks>
    public abstract bool ColliderOverlapsRay(RaycastSegmentWorker worker, ref SwiftList<Vector3d> outputIntersectionPoints);

    void IColliderHierarchyNode.AddChild(ColliderHierarchyKey key)
    {
        ThrowIfCompoundPartLifecycle(nameof(IColliderHierarchyNode.AddChild));
        _hierarchyState.AddChild(key);
    }

    void IColliderHierarchyNode.RemoveChild(ColliderHierarchyKey key)
    {
        ThrowIfCompoundPartLifecycle(nameof(IColliderHierarchyNode.RemoveChild));
        _hierarchyState.RemoveChild(key);
    }

    void IColliderHierarchyNode.ClearParentReference()
    {
        if (_hierarchyState.ClearParentReference())
            NotifyFilterChanged();
    }

    bool IColliderHierarchyNode.TryGetHierarchyColliderByKey(ColliderHierarchyKey key, out IColliderHierarchyNode? collider)
    {
        collider = null;
        if (!key.IsValid || _context == null)
            return false;

        if (key.Is3D && _context.Physics.TryGetColliderById(key.Id, out LSCollider? collider3D))
        {
            collider = collider3D;
            return true;
        }

        if (key.Is2D && _context.Physics2D.TryGetColliderById(key.Id, out LSCollider2D? collider2D))
        {
            collider = collider2D;
            return true;
        }

        return false;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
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
        Context.Collisions.RemovePlanarQueryCandidate(_id);
        _partitionState.MarkUnpartitioned();
        _partitionState.ClearCoordinates();
        _mixedPartitionState.MarkUnpartitioned();
        _mixedPartitionState.ClearCoordinates();
        _pairState.Clear(Context.Physics.PairStorage);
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

    internal SwiftList<WorldScanCellIndex> GetOrCreateMixedPartitionCoordinates()
    {
        _mixedPartitionState.Coordinates ??= new();
        return _mixedPartitionState.Coordinates;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool MatchesPartitionGridBounds(Vector3d min, Vector3d max, int partitionKind) =>
        _partitionState.IsPartitioned
        && _partitionState.LastGridBoundsMin == min
        && _partitionState.LastGridBoundsMax == max
        && _partitionState.LastPartitionKind == partitionKind;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkUnpartitioned() => _partitionState.MarkUnpartitioned();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearPartitionCoordinates() => _partitionState.ClearCoordinates();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool MatchesMixedPartitionGridBounds(Vector3d min, Vector3d max, int partitionKind) =>
        _mixedPartitionState.IsPartitioned
        && _mixedPartitionState.LastGridBoundsMin == min
        && _mixedPartitionState.LastGridBoundsMax == max
        && _mixedPartitionState.LastPartitionKind == partitionKind;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkMixedPartitioned(Vector3d min, Vector3d max, int partitionKind)
    {
        _mixedPartitionState.SetPreviousGridBounds(min, max, partitionKind);
        _mixedPartitionState.MarkPartitioned();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void MarkMixedUnpartitioned() => _mixedPartitionState.MarkUnpartitioned();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void ClearMixedPartitionCoordinates() => _mixedPartitionState.ClearCoordinates();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool IgnoresCollisionLayer(PhysicsLayer layer) => _ignoredCollisionLayers.Includes(layer);
}
