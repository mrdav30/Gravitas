//=======================================================================
// LSCollider2D.ShapeTransaction.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;

namespace Gravitas.Colliders;

/// <content>Prepares and commits planar shape changes, including geometry used for mixed slab admission.</content>
public abstract partial class LSCollider2D
{
    private Vector2d _committedCenter;
    private Fixed64 _committedRotation;
    private Vector2d _committedOwnerScale = Vector2d.One;
    private Vector2d _committedPartScale = Vector2d.One;
    private bool _hasCommittedShape;
    private Fixed64 _committedGeometryReach;

    /// <summary>Gets whether this collider has committed runtime shape state.</summary>
    protected bool HasCommittedShape => _hasCommittedShape;

    private ColliderShapeSnapshot2D _preparedSnapshot;
    private FixedBoundArea _preparedBounds;
    private FixedBoundBox _preparedMixedBounds;
    private Fixed64 _canonicalCenteredProxyRadius = Fixed64.MaxValue;
    private Fixed64 _canonicalPivotProxyRadius = Fixed64.MaxValue;
    private Fixed64 _preparedAttachmentReach;
    private Fixed64 _preparedGeometryReach = Fixed64.MaxValue;

    internal Fixed64 PreparedGeometryReach => _preparedGeometryReach;
    internal Fixed64 PreparedAttachmentReach => _preparedAttachmentReach;

    internal void ValidateCommittedMixedGeometry() =>
        ColliderGeometryPolicy.ValidateReach(new Vector2d(_committedGeometryReach, _mixedHalfThickness), nameof(MixedHalfThicknessOverride));
    private Fixed64 _canonicalGroundProbeRadius;
    private GravitasWorldContext? _preparedContext;
    private Fixed64 _preparedCompoundLocalRotation;

    private protected GravitasWorldContext PreparedContext => _preparedContext!;

    internal FixedBoundArea PreparedShapeBounds => _preparedBounds;
    private protected Vector2d PreparedOwnerScale => _preparedSnapshot.OwnerScale;

    internal bool TryPrepareRecoveryPose(Vector2d position, Fixed64 rotation, out Vector2d center)
    {
        center = default;
        // Recovery may translate committed geometry, never combine a pending
        // authored/host-scale change with the old collision shape.
        if (_runtimeShapeState.IsDirty || !TryPrepareBodyPose(position, rotation)
            || _preparedSnapshot.OwnerScale != _committedOwnerScale) return false;
        center = _preparedSnapshot.Center;
        return true;
    }

    internal Fixed64 CanonicalCenteredProxyRadius =>
        _canonicalCenteredProxyRadius;

    internal Fixed64 CanonicalPivotProxyRadius => _canonicalPivotProxyRadius;

    internal Fixed64 CanonicalGroundProbeRadius =>
        _canonicalGroundProbeRadius;

    internal Vector2d CanonicalCenter => _committedCenter;

    internal bool TryGetCommittedOwnerScale(out Vector2d scale)
    {
        if (_hasCommittedShape)
        {
            scale = _committedOwnerScale;
            return true;
        }

        scale = default;
        return false;
    }

    private Vector2d GetCurrentOwnerScale()
    {
        if (_hasCommittedShape)
            return _committedOwnerScale;
        if (_compoundOwner != null)
            return _compoundOwner.GetCurrentOwnerScale();
        if (_agent == null)
            return Vector2d.One;

        return ColliderScalePolicy.CapturePlanar(
            _agent.Transform,
            out _,
            out _,
            captureRotation: false);
    }

    /// <summary>Gets the current owner and compound-part scale factors separately.</summary>
    /// <param name="ownerScale">Scale supplied by the owner transform.</param>
    /// <param name="partScale">Scale supplied by the compound part.</param>
    protected void GetCurrentScaleFactors(
        out Vector2d ownerScale,
        out Vector2d partScale)
    {
        ownerScale = GetCurrentOwnerScale();
        partScale = _hasCommittedShape
            ? _committedPartScale
            : _compoundOwner != null
                ? _compoundLocalScale
                : Vector2d.One;
    }

    internal bool TryGetCurrentScaledOffset(out Vector2d scaledOffset)
    {
        Vector2d ownerScale = GetCurrentOwnerScale();
        if (ownerScale == Vector2d.One || _localOffset == Vector2d.Zero)
        {
            scaledOffset = _localOffset;
            return true;
        }

        bool representable = Fixed64.TryMultiplyDivide(
                _localOffset.X,
                ownerScale.X,
                Fixed64.One,
                out Fixed64 x)
            & Fixed64.TryMultiplyDivide(
                _localOffset.Y,
                ownerScale.Y,
                Fixed64.One,
                out Fixed64 y);
        scaledOffset = representable ? new Vector2d(x, y) : default;
        return representable;
    }

    internal Vector2d GetCurrentScaledOffset()
    {
        bool representable =
            TryGetCurrentScaledOffset(out Vector2d scaledOffset);
        ChronicleGuard.ThrowIfTrue(
            !representable,
            nameof(ScaledLocalOffset),
            "The scaled 2D collider offset is outside the Fixed64 coordinate domain.");
        return scaledOffset;
    }

    private Vector2d GetUncommittedCenter()
    {
        Vector2d ownerScale = GetCurrentOwnerScale();
        bool representable = Vector2d.TryTransformScaledPoint(
            Position,
            _localOffset,
            ownerScale,
            _compoundOwner?.Rotation ?? Rotation,
            out Vector2d center);
        ChronicleGuard.ThrowIfTrue(
            !representable,
            nameof(Center),
            "The 2D collider center is outside the Fixed64 coordinate domain.");
        return center;
    }

    internal void ValidateProjectedPose(FixedTransform projected)
    {
        var snapshot = CreateStandaloneSnapshot(_agent!, true, _body!.Position, _body.Rotation, projected);
        PrepareRuntimeShape(snapshot, includeBodyAttachment: true);
    }

    private ColliderShapeSnapshot2D CreateStandaloneSnapshot(
        IMatterAgent agent,
        bool useRequestedPose,
        Vector2d requestedPosition,
        Fixed64 requestedRotation,
        FixedTransform? projected = null)
    {
        Vector2d ownerScale = ColliderScalePolicy.CapturePlanar(
            projected ?? agent.Transform,
            out Fixed4x4 worldMatrix,
            out Fixed64 matrixRotation,
            captureRotation: !useRequestedPose);
        Vector2d center;
        Fixed64 rotation;
        if (useRequestedPose)
        {
            rotation = PlanarRotation.Canonicalize(requestedRotation);
            bool representable = Vector2d.TryTransformScaledPoint(
                requestedPosition,
                _localOffset,
                ownerScale,
                rotation,
                out center);
            ChronicleGuard.ThrowIfArgument(
                !representable,
                nameof(requestedPosition),
                "2D collider center must be representable after applying the requested body pose.");
        }
        else
        {
            rotation = matrixRotation;
            ChronicleGuard.ThrowIfArgument(
                !Fixed4x4.TryTransformAffinePoint(
                    worldMatrix,
                    _localOffset.ToVector3d(Fixed64.Zero),
                    out Vector3d transformed),
                nameof(agent),
                "2D collider center must be representable after applying the host transform.");
            center = transformed.ToVector2d();
        }

        return new ColliderShapeSnapshot2D(
            center,
            rotation,
            ownerScale,
            Vector2d.One,
            _localOffset,
            _shapeVersion,
            worldMatrix.M42,
            _mixedHalfThicknessOverride ?? agent.Context.Settings.Mixed2DHalfThickness);
    }

    // Only a pose-only sample may bypass the rebuild that would otherwise
    // publish pending geometry or restore a target to its current body pose.
    internal bool TrySampleCenter(Vector2d position, Fixed64 rotation, out Vector2d center)
    {
        var current = CaptureShapeSnapshot();
        center = position;
        if (_runtimeShapeState.ShouldRebuild(current))
            return false;
        return _localOffset == Vector2d.Zero
            || Vector2d.TryTransformScaledPoint(position, _localOffset, current.OwnerScale,
                PlanarRotation.Canonicalize(rotation), out center);
    }

    private ColliderShapeSnapshot2D CaptureShapeSnapshot()
    {
        if (_compoundOwner != null)
        {
            return CreateCompoundPartSnapshot(
                _compoundOwner._preparedSnapshot,
                _compoundLocalRotation,
                _compoundLocalScale);
        }

        IMatterAgent? agent = _agent;
        if (agent == null)
        {
            Vector2d ownerScale = Vector2d.One;
            Fixed64 rotation = PlanarRotation.Canonicalize(
                ResolveStandaloneRotation());
            _ = Vector2d.TryTransformScaledPoint(
                ResolveStandalonePosition(),
                _localOffset,
                ownerScale,
                rotation,
                out Vector2d center);
            return new ColliderShapeSnapshot2D(
                center,
                rotation,
                ownerScale,
                Vector2d.One,
                _localOffset,
                _shapeVersion,
                Fixed64.Zero,
                _mixedHalfThicknessOverride ?? PhysicsSettings.DefaultMixed2DHalfThickness);
        }

        return _body == null
            ? CreateStandaloneSnapshot(
                agent,
                useRequestedPose: false,
                default,
                default)
            : CreateStandaloneSnapshot(
                agent,
                useRequestedPose: true,
                _body.Position,
                _body.Rotation);
    }

    private ColliderShapeSnapshot2D CreateCompoundPartSnapshot(
        in ColliderShapeSnapshot2D ownerSnapshot,
        Fixed64 localRotation,
        Vector2d localScale)
    {
        ColliderScalePolicy.Validate(localScale);
        bool representable = Vector2d.TryTransformScaledPoint(
            ownerSnapshot.Center,
            _localOffset,
            ownerSnapshot.OwnerScale,
            ownerSnapshot.Rotation,
            out Vector2d center);
        ChronicleGuard.ThrowIfArgument(
            !representable,
            nameof(_localOffset),
            "Compound-part center must be representable in the owner's world frame.");
        return new ColliderShapeSnapshot2D(
            center,
            PlanarRotation.Combine(ownerSnapshot.Rotation, localRotation),
            ownerSnapshot.OwnerScale,
            localScale,
            _localOffset,
            _shapeVersion,
            ownerSnapshot.MixedSlabCenterY,
            ownerSnapshot.MixedHalfThickness);
    }

    private void PrepareRuntimeShape(
        in ColliderShapeSnapshot2D snapshot,
        bool includeBodyAttachment)
    {
        _preparedContext ??= _context;
        _preparedSnapshot = snapshot;
        _preparedGeometryReach = Fixed64.MaxValue;
        PrepareShape(snapshot);
        _preparedAttachmentReach = ColliderGeometryPolicy.Attachment(snapshot.LocalOffset, snapshot.OwnerScale);
        Fixed64 completeReach = _preparedGeometryReach;
        if (includeBodyAttachment)
            completeReach = ColliderGeometryPolicy.Add(
                _preparedAttachmentReach, completeReach);
        if (_compoundOwner == null && _preparedContext?.Settings.RuntimeMode.RunsMixedContacts() == true)
            completeReach = ColliderGeometryPolicy.Mixed(completeReach, snapshot.MixedHalfThickness);
        ColliderGeometryPolicy.ValidateReach(completeReach, nameof(snapshot));
        PrepareMixedBounds(snapshot);
    }

    private void PrepareMixedBounds(in ColliderShapeSnapshot2D snapshot)
    {
        Vector2d min = _preparedBounds.Min;
        Vector2d max = _preparedBounds.Max;
        _preparedMixedBounds = FixedBoundBox.FromMinMax(
            new Vector3d(
                min.X,
                snapshot.MixedSlabCenterY - snapshot.MixedHalfThickness,
                min.Y),
            new Vector3d(
                max.X,
                snapshot.MixedSlabCenterY + snapshot.MixedHalfThickness,
                max.Y));
    }

    private void PublishPreparedShape(bool contactDependencyChanged = true)
    {
        PublishPreparedPlacement(includeBodyAttachment: _body != null);
        PublishShape();
        CommitPreparedShape(contactDependencyChanged);
    }

    private void PublishPreparedPlacement(bool includeBodyAttachment)
    {
        _committedCenter = _preparedSnapshot.Center;
        _committedRotation = _preparedSnapshot.Rotation;
        _committedOwnerScale = _preparedSnapshot.OwnerScale;
        _committedPartScale = _preparedSnapshot.PartScale;
        _bounds = _preparedBounds;
        _mixedBounds3D = _preparedMixedBounds;
        _mixedSlabCenterY = _preparedSnapshot.MixedSlabCenterY;
        _mixedHalfThickness = _preparedSnapshot.MixedHalfThickness;
        // Queries must not read preparation scratch after a rejected transaction.
        _committedGeometryReach = includeBodyAttachment
            ? ColliderGeometryPolicy.Add(_preparedAttachmentReach, _preparedGeometryReach)
            : _preparedGeometryReach;
    }

    private void CommitPreparedShape(bool contactDependencyChanged)
    {
        Fixed64 intrinsic;
        if (this is LSCompoundCollider2D compound)
            _canonicalCenteredProxyRadius = ColliderCanonicalBounds2D.GetCompoundCenteredProxyRadius(compound, out intrinsic);
        else
        {
            _canonicalCenteredProxyRadius = _preparedGeometryReach;
            intrinsic = this is LSCapsuleCollider2D or LSPolygonCollider2D
                ? ColliderGeometryPolicy.RotatedReach(_canonicalCenteredProxyRadius, planar: true)
                : _canonicalCenteredProxyRadius;
        }
        _canonicalPivotProxyRadius = ColliderGeometryPolicy.Add(
            ColliderGeometryPolicy.RotatedReach(_preparedAttachmentReach, planar: true), intrinsic);
        _canonicalGroundProbeRadius =
            ColliderCanonicalBounds2D.GetGroundProbeRadius(this);
        _runtimeShapeState.Commit(_preparedSnapshot);
        _hasCommittedShape = true;
        if (contactDependencyChanged)
        {
            ContactDependencyVersion++;
            StaticSurface?.Invalidate(this);
        }
    }

    internal ColliderShapeSnapshot2D CaptureCompoundEditSnapshot()
    {
        ColliderShapeSnapshot2D snapshot = CaptureShapeSnapshot();
        ChronicleGuard.ThrowIfTrue(_runtimeShapeState.ShouldRebuild(snapshot),
            nameof(LSCompoundCollider2D), "Publish pending compound pose or scale changes before editing its parts.");
        return snapshot;
    }

    private protected void StageCompoundEditBounds(
        in ColliderShapeSnapshot2D snapshot, FixedBoundArea bounds, Fixed64 reach)
    {
        _localOffset = snapshot.LocalOffset;
        _preparedSnapshot = snapshot;
        _preparedBounds = bounds;
        _preparedGeometryReach = reach;
        _preparedAttachmentReach = ColliderGeometryPolicy.Attachment(snapshot.LocalOffset, snapshot.OwnerScale);
        ColliderGeometryPolicy.ValidateReach(ColliderGeometryPolicy.Add(_preparedAttachmentReach, reach), nameof(snapshot));
        PrepareMixedBounds(snapshot);
        // Staging only changes this candidate. Its borrowed leaf colliders
        // already have committed poses and cannot publish preparation scratch.
        PublishPreparedPlacement(includeBodyAttachment: true);
        CommitPreparedShape(contactDependencyChanged: false);
    }

    private protected void PublishCompoundEditBounds(LSCompoundCollider2D candidate)
    {
        _bounds = candidate._bounds;
        _mixedBounds3D = candidate._mixedBounds3D;
        _committedGeometryReach = candidate._committedGeometryReach;
        _canonicalCenteredProxyRadius = candidate._canonicalCenteredProxyRadius;
        _canonicalPivotProxyRadius = candidate._canonicalPivotProxyRadius;
        _canonicalGroundProbeRadius = candidate._canonicalGroundProbeRadius;
        _runtimeShapeState.Commit(candidate._preparedSnapshot);
        ContactDependencyVersion++;
    }

    internal bool TryPrepareBodyPose(
        Vector2d position,
        Fixed64 rotation)
    {
        try
        {
            ColliderShapeSnapshot2D snapshot = _agent != null
                ? CreateStandaloneSnapshot(
                    _agent,
                    useRequestedPose: true,
                    position,
                    rotation)
                : CreateDetachedBodySnapshot(position, rotation);
            PrepareRuntimeShape(
                snapshot,
                includeBodyAttachment: true);
            return true;
        }
        catch (System.ArgumentException)
        {
            return false;
        }
        catch (System.InvalidOperationException)
        {
            return false;
        }
    }

    private ColliderShapeSnapshot2D CreateDetachedBodySnapshot(
        Vector2d position,
        Fixed64 rotation)
    {
        bool representable = Vector2d.TryTransformScaledPoint(
            position,
            _localOffset,
            _committedOwnerScale,
            rotation,
            out Vector2d center);
        ChronicleGuard.ThrowIfArgument(
            !representable,
            nameof(position),
            "2D collider center must be representable after applying the detached body pose.");
        return new ColliderShapeSnapshot2D(
            center,
            rotation,
            _committedOwnerScale,
            Vector2d.One,
            _localOffset,
            _shapeVersion,
            _mixedSlabCenterY,
            _mixedHalfThickness);
    }

    private bool HasLocalGeometryChange(in ColliderShapeSnapshot2D snapshot) =>
        _runtimeShapeState.IsDirty || snapshot.OwnerScale != _committedOwnerScale;

    // A CCD handoff can publish geometry before motion resumes. A failed
    // inertia calculation must also remain pending for the next rebuild.
    private bool _massRefreshPending;

    private void RefreshBodyMassProperties(Fixed64? moment = null)
    {
        _massRefreshPending = true;
        _body?.RefreshMassPropertiesFromColliderShape(moment);
        _massRefreshPending = false;
    }

    internal void PublishPreparedBodyPose()
    {
        _massRefreshPending |= HasLocalGeometryChange(_preparedSnapshot);
        PublishPreparedShape(contactDependencyChanged: false);
        // A stopped or budget-clipped handoff may never rebuild its shape.
        _partitionRefreshPending = true;
    }

    internal void PublishPreparedExplicitBodyPose(Fixed64? moment, bool poseChanged = true)
    {
        bool contactDependencyChanged = poseChanged || HasLocalGeometryChange(_preparedSnapshot)
            || _preparedSnapshot.MixedSlabCenterY != _mixedSlabCenterY
            || _preparedSnapshot.MixedHalfThickness != _mixedHalfThickness;
        PublishPreparedShape(contactDependencyChanged);
        RefreshBodyMassProperties(moment);
        if (_id >= 0)
            _context!.Collisions2D.RefreshColliderPartitionAfterShapeChange(this);
    }

    private void PrepareStandaloneInitialization(
        IMatterAgent agent,
        bool useRequestedPose,
        Vector2d requestedPosition,
        Fixed64 requestedRotation)
    {
        ColliderShapeSnapshot2D snapshot = CreateStandaloneSnapshot(
            agent,
            useRequestedPose,
            requestedPosition,
            requestedRotation);
        _preparedContext = agent.Context;
        PrepareRuntimeShape(
            snapshot,
            includeBodyAttachment: useRequestedPose);
    }

    internal void PrepareCompoundPart(
        in ColliderShapeSnapshot2D ownerSnapshot,
        Fixed64 localRotation,
        Vector2d localScale,
        GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfArgument(
            _context != null && !ReferenceEquals(_context, context),
            nameof(context),
            "2D compound collider part is already bound to a different GravitasWorldContext.");
        ColliderShapeSnapshot2D snapshot = CreateCompoundPartSnapshot(
            ownerSnapshot,
            localRotation,
            localScale);
        _preparedContext = context;
        _preparedCompoundLocalRotation = localRotation;
        PrepareRuntimeShape(
            snapshot,
            includeBodyAttachment: false);
    }

    internal void PublishCompoundPart(
        Fixed64 localRotation,
        Vector2d localScale,
        GravitasWorldContext context)
    {
        _compoundLocalRotation = localRotation;
        _compoundLocalScale = localScale;
        _context = context;
        PublishPreparedShape();
    }

    private protected void SetPreparedGeometryReach(Fixed64 reach) =>
        _preparedGeometryReach = reach;

    /// <summary>Sets the bounds for the shape transaction being prepared.</summary>
    /// <param name="bounds">The committed pure 2D world-space bounds.</param>
    protected void SetPreparedBounds(FixedBoundArea bounds) =>
        _preparedBounds = bounds;

    private protected abstract void PrepareShape(in ColliderShapeSnapshot2D snapshot);

    private protected abstract void PublishShape();
}
