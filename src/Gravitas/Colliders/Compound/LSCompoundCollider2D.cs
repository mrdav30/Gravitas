//=======================================================================
// LSCompoundCollider2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.CollisionHandling;
using Gravitas.Materials;

namespace Gravitas.Colliders;

/// <summary>
/// Represents one pure 2D collider identity whose collision shape is composed
/// from deterministic internal primitive and convex-polygon parts.
/// </summary>
public sealed class LSCompoundCollider2D : LSCollider2D
{
    private CompoundPartMembership<CompoundColliderPart2D, LSCollider2D> _membership;
    private CompoundMassScratch<ExactMassPoint2D> _massScratch;
    private readonly ContactManifold2D _partManifoldScratch;
    private bool _hasMassPropertyCenter;
    private Vector2d _massPropertyOwnerScale;
    private Vector2d _massPropertyOffset;
    private bool _massPropertyCommitted;
    private Vector2d _massPropertyCenter;
    private Vector2d _preparedMassPropertyCenter;
    private bool _hasMomentGeometry;
    private Vector2d _momentReferencePoint;
    private Signed576 _momentGeometry;
    private Signed704 _momentDenominator;
    private ExactMassWeight _preparedDragArea;
    private ExactMassWeight _dragArea;

    /// <summary>Creates a runtime compound collider from authored pure 2D parts.</summary>
    /// <param name="parts">Nonempty array of authored parts copied in source order. Later changes to the array do not change this collider.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="parts"/> is null.</exception>
    /// <exception cref="System.ArgumentException">2D compound collider must contain at least one part.</exception>
    public LSCompoundCollider2D(params CompoundColliderPart2D[] parts) : this(parts, null, 0)
    {
    }

    private LSCompoundCollider2D(CompoundColliderPart2D[] parts, ulong[]? restoredSerials, ulong restoredLastSerial)
    {
        ChronicleGuard.ThrowIfNull(parts, nameof(parts));
        ChronicleGuard.ThrowIfArgument(parts.Length == 0, nameof(parts), "2D compound collider must contain at least one part.");

        _membership = new CompoundPartMembership<CompoundColliderPart2D, LSCollider2D>(
            parts, restoredSerials, restoredLastSerial);
        for (int i = 0; i < _membership.Parts.Length; i++)
            ValidatePart(_membership.Parts[i]);

        _massScratch = new(parts.Length);
        _partManifoldScratch = new ContactManifold2D();
        for (int i = 0; i < parts.Length; i++)
        {
            ref readonly CompoundColliderPart2D part = ref _membership.Parts[i];
            LSCollider2D collider = MaterializePartCollider(part, PhysicsMaterial.Default);
            collider.ReserveCompoundPart(this, part.LocalRotation, part.LocalScale);
            _membership.Colliders[i] = collider;
        }
    }

    internal LSCompoundCollider2D(LSCompoundCollider2D owner, int index, CompoundColliderPart2D part,
        LSCollider2D? added, in ColliderShapeSnapshot2D snapshot)
    {
        _membership = new CompoundPartMembership<CompoundColliderPart2D, LSCollider2D>(
            owner._membership, index, part, added);
        _massScratch = owner._massScratch.ForEdit(PartCount);
        _partManifoldScratch = owner._partManifoldScratch;

        // Reuse committed child geometry. A rejected pose can leave scratch
        // for a different transform on the live children.
        Vector2d min = _membership.Colliders[0].Bounds.Min;
        Vector2d max = _membership.Colliders[0].Bounds.Max;
        Fixed64 reach = Fixed64.Zero;
        foreach (LSCollider2D child in _membership.Colliders)
        {
            Vector2d childMin = child.Bounds.Min;
            Vector2d childMax = child.Bounds.Max;
            min = new Vector2d(FixedMath.Min(min.X, childMin.X), FixedMath.Min(min.Y, childMin.Y));
            max = new Vector2d(FixedMath.Max(max.X, childMax.X), FixedMath.Max(max.Y, childMax.Y));
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                ColliderGeometryPolicy.Attachment(child.LocalOffset, snapshot.OwnerScale),
                child.CanonicalCenteredProxyRadius));
        }

        StageCompoundEditBounds(snapshot, FixedBoundArea.FromMinMax(min, max), reach);
        EnsureMassPropertyCenter();
        _dragArea = CalculateAreaForMassProperties();
    }

    /// <inheritdoc/>
    public override ColliderType2D Shape => ColliderType2D.Compound;

    /// <inheritdoc/>
    public override int Priority => ColliderSettings2D.GetPriority(Shape);

    /// <summary>
    /// Gets the radius of a circle that conservatively contains the current
    /// aggregate shape.
    /// </summary>
    public Fixed64 ScaledRadius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get
        {
            return HasCommittedShape
                ? CanonicalCenteredProxyRadius
                : ColliderCanonicalBounds2D.GetCurrentCompoundCenteredProxyRadius(this);
        }
    }

    /// <summary>Gets the authored parts in stable source order.</summary>
    /// <value>Read-only view into the current collider-owned storage in authored order.</value>
    /// <remarks>Read this property again after a successful membership edit.</remarks>
    public ReadOnlySpan<CompoundColliderPart2D> Parts => _membership.Parts;

    /// <summary>Gets the number of authored compound parts.</summary>
    public int PartCount
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _membership.Parts.Length;
    }

    internal ulong LastIssuedPartSerial => _membership.LastIssuedSerial;

    /// <summary>Gets the stable ID of the part at a current source-order index.</summary>
    /// <param name="index">The zero-based index into <see cref="Parts"/>.</param>
    /// <returns>An ID scoped to this logical compound.</returns>
    /// <exception cref="System.ArgumentOutOfRangeException">The index is outside the current parts.</exception>
    public CompoundPartId GetPartIdAt(int index) => _membership.GetPartIdAt(index);

    /// <summary>Finds the current source-order index of a live part ID.</summary>
    /// <param name="partId">An ID issued by this logical compound.</param>
    /// <param name="index">The current index, or -1 if the ID is absent.</param>
    /// <returns>Whether the part is present.</returns>
    public bool TryGetPartIndex(CompoundPartId partId, out int index) =>
        _membership.TryGetPartIndex(partId, out index);

    /// <summary>Captures the current compound membership and allocator state for a checkpoint.</summary>
    /// <returns>An owned snapshot to save alongside this compound's body and persistent owner key.</returns>
    public CompoundPartState2D CapturePartState() =>
        new(_membership.Parts, _membership.Serials, LastIssuedPartSerial);

    /// <summary>Creates a detached compound from a captured membership checkpoint.</summary>
    /// <param name="state">The saved state for the same logical owner.</param>
    /// <returns>A compound to bind and register before populating its body record.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="state"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The saved schema, IDs, or part descriptors are invalid.</exception>
    public static LSCompoundCollider2D FromPartState(CompoundPartState2D state)
    {
        ChronicleGuard.ThrowIfNull(state, nameof(state));
        state.RestoreMembership(out CompoundColliderPart2D[] parts, out ulong[] partSerials);
        return new LSCompoundCollider2D(parts, partSerials, state.LastIssuedPartSerial);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal LSCollider2D GetPartCollider(int index)
    {
        ChronicleGuard.ThrowIfElementIndexInvalid(index, _membership.Parts.Length);
        return _membership.Colliders[index];
    }

    internal ContactManifold2D PartManifoldScratch => _partManifoldScratch;

    internal LSCollider2D PrepareAppendedPart(
        in CompoundColliderPart2D part, in ColliderShapeSnapshot2D snapshot)
    {
        ValidatePart(part);
        LSCollider2D collider = MaterializePartCollider(part, Material);
        collider.ReserveCompoundPart(this, part.LocalRotation, part.LocalScale);
        collider.PrepareCompoundPart(snapshot, part.LocalRotation, part.LocalScale, Context);
        Fixed64 rootReach = ColliderGeometryPolicy.Attachment(snapshot.LocalOffset, snapshot.OwnerScale);
        Fixed64 reach = ColliderGeometryPolicy.Add(rootReach, ColliderGeometryPolicy.Add(
            collider.PreparedAttachmentReach, collider.PreparedGeometryReach));
        // Retained parts already fit this committed slab. Check the complete
        // new path from the body pivot before looking for any blocker.
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            reach = ColliderGeometryPolicy.Mixed(reach, snapshot.MixedHalfThickness);
        ColliderGeometryPolicy.ValidateReach(reach, nameof(part));
        collider.PublishCompoundPart(part.LocalRotation, part.LocalScale, Context);
        return collider;
    }

    internal void PublishCompoundEdit(LSCompoundCollider2D candidate)
    {
        _membership = candidate._membership;
        _massScratch = candidate._massScratch;
        // Transfer the evaluated geometry and its cache keys together. The
        // candidate used this exact membership and committed local transform.
        _hasMassPropertyCenter = candidate._hasMassPropertyCenter;
        _massPropertyOwnerScale = candidate._massPropertyOwnerScale;
        _massPropertyOffset = candidate._massPropertyOffset;
        _massPropertyCommitted = candidate._massPropertyCommitted;
        _massPropertyCenter = candidate._massPropertyCenter;
        _hasMomentGeometry = candidate._hasMomentGeometry;
        _momentReferencePoint = candidate._momentReferencePoint;
        _momentGeometry = candidate._momentGeometry;
        _momentDenominator = candidate._momentDenominator;
        _dragArea = candidate._dragArea;
        PublishCompoundEditBounds(candidate);
    }

    /// <inheritdoc/>
    public override bool ContainsPoint(Vector2d point)
    {
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            if (_membership.Colliders[i].ContainsPoint(point))
                return true;
        }

        return false;
    }

    /// <inheritdoc/>
    /// <exception cref="System.InvalidOperationException">The closest compound surface point is outside the Fixed64 coordinate domain.</exception>
    public override Vector2d GetClosestPoint(Vector2d point)
    {
        _ = TryGetClosestBoundaryAnchor(
            point,
            out FixedPointAnchor2d anchor);
        if (anchor.TryGetPoint(out Vector2d closest))
        {
            return closest;
        }

        throw new InvalidOperationException(
            "The closest compound surface point is outside the Fixed64 coordinate domain.");
    }

    /// <inheritdoc/>
    public override Vector2d GetSupportPoint(Vector2d direction)
    {
        Vector2d bestPoint = _membership.Colliders[0].GetSupportPoint(direction);
        Fixed64 bestProjection = Vector2d.Dot(bestPoint, direction);
        for (int i = 1; i < _membership.Colliders.Length; i++)
        {
            Vector2d candidate = _membership.Colliders[i].GetSupportPoint(direction);
            Fixed64 projection = Vector2d.Dot(candidate, direction);
            if (projection <= bestProjection)
                continue;

            bestProjection = projection;
            bestPoint = candidate;
        }

        return bestPoint;
    }

    internal override ExactMassPoint2D CalculateLocalMassPoint()
    {
        GetCurrentScaleFactors(out Vector2d ownerScale, out _);
        return HasMassPropertyCenter(ownerScale, HasCommittedShape)
            ? ExactMassPoint2D.FromPoint(_massPropertyCenter)
            : ExactMassPoint2D.FromPoint(CalculateAggregateMassPoint(usePrepared: false));
    }

    private Vector2d CalculateAggregateMassPoint(bool usePrepared)
    {
        var points = _massScratch.Points.AsSpan(0, PartCount);
        var weights = _massScratch.Weights.AsSpan(0, PartCount);
        bool hasPositiveWeight = false;
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            LSCollider2D partCollider = _membership.Colliders[i];
            ExactMassWeight weight = usePrepared
                ? partCollider.CalculatePreparedAreaForMassProperties()
                : partCollider.CalculateAreaForMassProperties();
            points[i] = usePrepared
                ? partCollider.CalculatePreparedLocalMassPoint()
                : partCollider.CalculateLocalMassPoint();
            weights[i] = weight;
            hasPositiveWeight |= !weight.IsZero;
        }

        if (!hasPositiveWeight)
        {
            weights.Fill(ExactMassWeight.One);
        }

        if (!ExactMassPoint2D.TryGetWeightedAverage(
            points,
            weights,
            out Vector2d center))
        {
            throw new InvalidOperationException(
                usePrepared
                    ? "Prepared 2D compound mass-property point is outside the Fixed64 coordinate domain."
                    : "The 2D compound collider's center of mass is outside the Fixed64 coordinate domain.");
        }
        return center;
    }

    internal override ExactMassWeight GetLinearDragArea(Vector2d direction)
    {
        ExactMassWeight total = ExactMassWeight.Zero;
        foreach (LSCollider2D part in _membership.Colliders)
            total = total.Add(part.GetLinearDragArea(direction));
        return total;
    }

    internal override ExactMassWeight GetAngularDragArea() =>
        HasCommittedShape ? _dragArea : CalculateAreaForMassProperties();

    internal override ExactMassWeight CalculateAreaForMassProperties() =>
        CalculateAggregateMassWeight(usePrepared: false);

    internal override ExactMassWeight CalculatePreparedAreaForMassProperties() =>
        CalculateAggregateMassWeight(usePrepared: true);

    private ExactMassWeight CalculateAggregateMassWeight(bool usePrepared)
    {
        ExactMassWeight totalWeight = ExactMassWeight.Zero;
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            ExactMassWeight weight = usePrepared
                ? _membership.Colliders[i].CalculatePreparedAreaForMassProperties()
                : _membership.Colliders[i].CalculateAreaForMassProperties();
            totalWeight = totalWeight.Add(weight);
        }

        return totalWeight;
    }

    internal override Fixed64 CalculateCenterOfMassMoment(Fixed64 mass)
    {
        EnsureMassPropertyCenter();
        return CalculateMomentAboutReference(mass, _massPropertyCenter);
    }

    /// <inheritdoc/>
    public override Fixed64 CalculateMomentOfInertia(Fixed64 mass, Vector2d localReferencePoint)
    {
        if (mass <= Fixed64.Zero)
            return Fixed64.Zero;
        EnsureMassPropertyCenter();
        return localReferencePoint == _massPropertyCenter
            ? CalculateCenterOfMassMoment(mass)
            : CalculateMomentAboutReference(mass, localReferencePoint);
    }

    private bool HasMassPropertyCenter(Vector2d scale, bool committed) =>
        _hasMassPropertyCenter && _massPropertyOwnerScale == scale
        && _massPropertyOffset == LocalOffset && _massPropertyCommitted == committed;

    private void EnsureMassPropertyCenter()
    {
        GetCurrentScaleFactors(out Vector2d ownerScale, out _);
        if (HasMassPropertyCenter(ownerScale, HasCommittedShape))
            return;

        CacheMassPropertyCenter(CalculateLocalCenterOfMassOffset(), ownerScale, HasCommittedShape);
    }

    private void CacheMassPropertyCenter(Vector2d center, Vector2d ownerScale, bool committed)
    {
        _massPropertyCenter = center;
        _massPropertyOwnerScale = ownerScale;
        _massPropertyOffset = LocalOffset;
        _massPropertyCommitted = committed;
        _hasMomentGeometry = false;
        _hasMassPropertyCenter = true;
    }

    // The candidate already has a checked centroid. Its mass-weighted moment
    // can still overflow, including about a host-supplied pivot.
    internal Fixed64 PrepareMoment(Fixed64 mass, Vector2d? pivot) =>
        CalculateMomentAboutReference(mass, pivot ?? _preparedMassPropertyCenter, usePrepared: true);

    private Fixed64 CalculateMomentAboutReference(Fixed64 mass, Vector2d referencePoint, bool usePrepared = false)
    {
        // Committed callers already checked the center cache. A prepared
        // candidate must match its own scale and offset before reusing it.
        bool sameGeometry = !usePrepared || HasMassPropertyCenter(PreparedOwnerScale, committed: true);
        if (sameGeometry && _hasMomentGeometry && referencePoint == _momentReferencePoint)
            return MaterializeMoment(mass, _momentGeometry, _momentDenominator);

        CalculateMomentGeometry(referencePoint, usePrepared, out Signed576 geometry, out Signed704 denominator);
        Fixed64 moment = MaterializeMoment(mass, geometry, denominator);
        if (usePrepared)
            CacheMassPropertyCenter(_preparedMassPropertyCenter, PreparedOwnerScale, committed: true);
        _momentReferencePoint = referencePoint;
        _momentGeometry = geometry;
        _momentDenominator = denominator;
        _hasMomentGeometry = true;
        return moment;
    }

    private static Fixed64 MaterializeMoment(Fixed64 mass, Signed576 geometry, Signed704 denominator)
    {
        Signed704 numerator = WideArithmetic.MultiplySigned576ToSigned704(
            geometry, Signed320.ExtendValue(Signed192.Raw(mass)));
        if (!Fixed64.TryGetSignedRawRatio(numerator, denominator, out Fixed64 moment))
        {
            throw new InvalidOperationException(
                "The 2D compound collider's moment of inertia is outside the Fixed64 scalar domain.");
        }
        return moment;
    }

    private void CalculateMomentGeometry(Vector2d referencePoint, bool usePrepared,
        out Signed576 geometry, out Signed704 denominator)
    {
        ExactMassWeight totalWeight = ExactMassWeight.Zero;
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            // Preparation already populated both arrays for the candidate centroid.
            if (!usePrepared)
                _massScratch.Weights[i] = _membership.Colliders[i].CalculateAreaForMassProperties();
            totalWeight = totalWeight.Add(_massScratch.Weights[i]);
        }

        if (totalWeight.IsZero)
        {
            for (int i = 0; i < _membership.Colliders.Length; i++)
            {
                _massScratch.Weights[i] = ExactMassWeight.One;
                totalWeight = totalWeight.Add(ExactMassWeight.One);
            }
        }

        ExactMassPoint2D reference = ExactMassPoint2D.FromPoint(referencePoint);
        geometry = default;
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            LSCollider2D part = _membership.Colliders[i];
            ExactMassWeight weight = _massScratch.Weights[i];
            if (weight.IsZero)
                continue;
            ExactMassPoint2D point = usePrepared ? _massScratch.Points[i] : part.CalculateLocalMassPoint();
            Signed320 dx = WideArithmetic.SubtractSigned320(point.XNumerator, reference.XNumerator);
            Signed320 dy = WideArithmetic.SubtractSigned320(point.YNumerator, reference.YNumerator);
            Signed320 squaredDistance = Signed320.NarrowValue(WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned320(dx, dx), WideArithmetic.MultiplySigned320(dy, dy)));
            Signed576 parallelAxis = WideArithmetic.MultiplySigned576(
                WideArithmetic.MultiplySigned320(squaredDistance, weight.Numerator), 60);
            Signed576 intrinsic = WideArithmetic.MultiplySigned576(
                CompoundMomentMath2D.GetWeightedMoment(part, usePrepared, weight, _membership.Parts[i].LocalRotation, dx, dy,
                    out Signed576 firstMomentContribution), Signed192.One);
            geometry = WideArithmetic.AddSigned576(geometry, WideArithmetic.AddSigned576(intrinsic, parallelAxis));
            geometry = WideArithmetic.AddSigned576(geometry, firstMomentContribution);
        }
        // Semantic points retain Q64 coordinates. Their squared offsets and
        // weighted intrinsic moments share Q256; only the final parent moment rounds.
        denominator = Signed704.ExtendValue(WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned576(Signed576.ExtendValue(totalWeight.Numerator),
                Signed192.One, Signed192.One, Signed192.One, Signed192.One), 60));
    }

    internal Fixed64 GetMutationGeometryReach(LSCollider2D changed, Vector2d ownerScale,
        Fixed64 candidateIntrinsic, Vector2d candidateOffset)
    {
        Fixed64 reach = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            LSCollider2D part = _membership.Colliders[i];
            bool replaced = ReferenceEquals(part, changed);
            Fixed64 intrinsic = replaced ? candidateIntrinsic
                : part.GetCandidateGeometryReach(ownerScale, _membership.Parts[i].LocalScale);
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                ColliderGeometryPolicy.Attachment(replaced ? candidateOffset : part.LocalOffset, ownerScale),
                intrinsic));
        }
        return reach;
    }

    private protected override void PrepareShape(in ColliderShapeSnapshot2D snapshot)
    {
        Vector2d min = Vector2d.Zero;
        Vector2d max = Vector2d.Zero;

        Fixed64 reach = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            CompoundColliderPart2D part = _membership.Parts[i];
            LSCollider2D partCollider = _membership.Colliders[i];
            partCollider.PrepareCompoundPart(
                snapshot,
                part.LocalRotation,
                part.LocalScale,
                PreparedContext);
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                partCollider.PreparedAttachmentReach,
                partCollider.PreparedGeometryReach));

            Vector2d partMin = partCollider.PreparedShapeBounds.Min;
            Vector2d partMax = partCollider.PreparedShapeBounds.Max;
            if (i == 0)
            {
                min = partMin;
                max = partMax;
                continue;
            }

            min = new Vector2d(FixedMath.Min(min.X, partMin.X), FixedMath.Min(min.Y, partMin.Y));
            max = new Vector2d(FixedMath.Max(max.X, partMax.X), FixedMath.Max(max.Y, partMax.Y));
        }

        _preparedMassPropertyCenter = CalculateAggregateMassPoint(usePrepared: true);
        _preparedDragArea = CalculatePreparedAreaForMassProperties();
        SetPreparedGeometryReach(reach);
        SetPreparedBounds(FixedBoundArea.FromMinMax(min, max));
    }

    private protected override void PublishShape()
    {
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            CompoundColliderPart2D part = _membership.Parts[i];
            _membership.Colliders[i].PublishCompoundPart(
                part.LocalRotation,
                part.LocalScale,
                PreparedContext);
        }
        _dragArea = _preparedDragArea;
    }

    private static LSCollider2D MaterializePartCollider(in CompoundColliderPart2D part, PhysicsMaterial ownerMaterial)
    {
        LSCollider2D collider = part.Shape.CreateRuntimeCollider();
        collider.LocalOffset = part.LocalOffset;
        collider.Material = part.ResolveMaterial(ownerMaterial);
        return collider;
    }

    /// <inheritdoc/>
    protected override void OnMaterialChanged()
    {
        for (int i = 0; i < _membership.Parts.Length; i++)
            _membership.Colliders[i].Material = _membership.Parts[i].ResolveMaterial(Material);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ValidatePart(CompoundColliderPart2D part) =>
        ChronicleGuard.ThrowIfArgument(part.IsDefault, nameof(part), "2D compound collider part cannot be default.");
}
