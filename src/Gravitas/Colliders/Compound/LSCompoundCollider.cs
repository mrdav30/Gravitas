//=======================================================================
// LSCompoundCollider.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Materials;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>
/// Represents one collider identity whose collision shape is composed from
/// deterministic internal primitive and convex-mesh parts.
/// </summary>
public sealed class LSCompoundCollider : LSCollider
{
    private CompoundPartMembership<CompoundColliderPart, LSCollider> _membership;
    private CompoundMassScratch<ExactMassPoint3D> _massScratch;
    private bool _hasMassPropertyCenter, _massPropertyCommitted;
    private Vector3d _massPropertyCenter, _massPropertyOwnerScale, _massPropertyOffset;
    private Vector3d _preparedMassPropertyCenter;
    private bool _inertiaGeometryValid, _inertiaGeometryCommitted;
    private Vector3d _inertiaGeometryScale, _inertiaGeometryOffset, _inertiaGeometryReference;
    private ExactMassWeight _inertiaGeometryWeight;
    private CompoundInertiaTensor _inertiaGeometry;


    /// <summary>Creates a runtime compound collider from authored 3D parts.</summary>
    /// <param name="parts">Nonempty array of authored parts copied in source order. Later changes to the array do not change this collider.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="parts"/> is null.</exception>
    /// <exception cref="System.ArgumentException">Compound collider must contain at least one part.</exception>
    public LSCompoundCollider(params CompoundColliderPart[] parts) : this(parts, null, 0)
    {
    }

    private LSCompoundCollider(CompoundColliderPart[] parts, ulong[]? partSerials, ulong lastIssuedPartSerial)
    {
        ChronicleGuard.ThrowIfNull(parts, nameof(parts));
        ChronicleGuard.ThrowIfArgument(parts.Length == 0, nameof(parts), "Compound collider must contain at least one part.");

        _membership = new CompoundPartMembership<CompoundColliderPart, LSCollider>(
            parts, partSerials, lastIssuedPartSerial);
        for (int i = 0; i < _membership.Parts.Length; i++)
            ValidatePart(_membership.Parts[i]);

        _massScratch = new(parts.Length);
        for (int i = 0; i < parts.Length; i++)
        {
            ref readonly CompoundColliderPart part = ref _membership.Parts[i];
            _membership.Colliders[i] = MaterializePartCollider(part, PhysicsMaterial.Default);
            _membership.Colliders[i].ReserveCompoundPart(
                this,
                part.LocalRotation,
                part.LocalScale);
        }
    }

    internal LSCompoundCollider(LSCompoundCollider owner, int index, CompoundColliderPart part,
        LSCollider? added, in ColliderShapeSnapshot snapshot)
    {
        _membership = new CompoundPartMembership<CompoundColliderPart, LSCollider>(
            owner._membership, index, part, added);
        _massScratch = owner._massScratch.ForEdit(PartCount);

        // The edit borrows committed child geometry. Failed pose preparation
        // can leave different values in the live children's preparation scratch.
        Vector3d min = _membership.Colliders[0].Bounds.Min;
        Vector3d max = _membership.Colliders[0].Bounds.Max;
        Fixed64 reach = Fixed64.Zero;
        foreach (LSCollider child in _membership.Colliders)
        {
            min = Vector3d.Min(min, child.Bounds.Min);
            max = Vector3d.Max(max, child.Bounds.Max);
            Area += child.Area;
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                ColliderGeometryPolicy.Attachment(child.LocalOffset, snapshot.OwnerScale),
                child.CanonicalCenteredProxyRadius));
        }
        StageCompoundEditBounds(snapshot, FixedBoundBox.FromMinMax(min, max), reach);
        _ = CalculateLocalMassPoint();
        _ = CalculateMassPropertyWeight();
    }

    /// <inheritdoc/>
    public override ColliderType Shape => ColliderType.Compound;

    /// <inheritdoc/>
    public override int Priority => ColliderSettings.GetPriority(Shape);

    /// <inheritdoc/>
    public override Fixed64 ScaledRadius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => HasCommittedShape
            ? CanonicalCenteredProxyRadius
            : ColliderCanonicalBounds
                .GetCurrentCenteredProxyRadius(this);
    }

    /// <summary>Gets the authored parts in stable source order.</summary>
    /// <value>Read-only view into the current collider-owned storage in authored order.</value>
    /// <remarks>Read this property again after a successful membership edit.</remarks>
    public ReadOnlySpan<CompoundColliderPart> Parts => _membership.Parts;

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
    public CompoundPartState CapturePartState() => new(_membership.Parts, _membership.Serials, LastIssuedPartSerial);

    /// <summary>Creates a detached compound from a captured membership checkpoint.</summary>
    /// <param name="state">The saved state for the same logical owner.</param>
    /// <returns>A compound to bind and register before populating its body record.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="state"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The saved schema, IDs, or part descriptors are invalid.</exception>
    public static LSCompoundCollider FromPartState(CompoundPartState state)
    {
        ChronicleGuard.ThrowIfNull(state, nameof(state));
        state.RestoreMembership(out CompoundColliderPart[] parts, out ulong[] partSerials);
        return new LSCompoundCollider(parts, partSerials, state.LastIssuedPartSerial);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal LSCollider GetPartCollider(int index)
    {
        ChronicleGuard.ThrowIfElementIndexInvalid(index, _membership.Parts.Length);
        return _membership.Colliders[index];
    }

    internal LSCollider PrepareAppendedPart(
        in CompoundColliderPart part, in ColliderShapeSnapshot snapshot)
    {
        ValidatePart(part);
        LSCollider collider = MaterializePartCollider(part, Material);
        collider.ReserveCompoundPart(this, part.LocalRotation, part.LocalScale);
        collider.PrepareCompoundPart(snapshot, part.LocalRotation, part.LocalScale, Context);
        Fixed64 attachmentReach = ColliderGeometryPolicy.Attachment(snapshot.LocalOffset, snapshot.OwnerScale);
        ColliderGeometryPolicy.ValidateReach(
            ColliderGeometryPolicy.Add(attachmentReach, ColliderGeometryPolicy.Add(
                collider.PreparedAttachmentReach, collider.PreparedGeometryReach)), nameof(part));
        collider.PublishCompoundPart(part.LocalRotation, part.LocalScale, Context);
        return collider;
    }

    internal void PublishCompoundEdit(LSCompoundCollider candidate)
    {
        _membership = candidate._membership;
        _massScratch = candidate._massScratch;
        // Transfer the evaluated geometry and its cache keys together. The
        // candidate used this exact membership and committed local transform.
        _hasMassPropertyCenter = candidate._hasMassPropertyCenter;
        _massPropertyCommitted = candidate._massPropertyCommitted;
        _massPropertyCenter = candidate._massPropertyCenter;
        _massPropertyOwnerScale = candidate._massPropertyOwnerScale;
        _massPropertyOffset = candidate._massPropertyOffset;
        _inertiaGeometryValid = candidate._inertiaGeometryValid;
        _inertiaGeometryCommitted = candidate._inertiaGeometryCommitted;
        _inertiaGeometryScale = candidate._inertiaGeometryScale;
        _inertiaGeometryOffset = candidate._inertiaGeometryOffset;
        _inertiaGeometryReference = candidate._inertiaGeometryReference;
        _inertiaGeometryWeight = candidate._inertiaGeometryWeight;
        _inertiaGeometry = candidate._inertiaGeometry;
        PublishCompoundEditBounds(candidate);
    }

    internal Fixed64 GetMutationGeometryReach(LSCollider changed, in ColliderShapeSnapshot candidate)
    {
        Fixed64 reach = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            LSCollider part = _membership.Colliders[i];
            ColliderShapeSnapshot snapshot = ReferenceEquals(part, changed) ? candidate
                : new ColliderShapeSnapshot(default, default, candidate.OwnerScale, _membership.Parts[i].LocalScale,
                    part.LocalOffset, part.Size, part.Radius);
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                ColliderGeometryPolicy.Attachment(snapshot.LocalOffset, snapshot.OwnerScale),
                part.GetCandidateGeometryReach(snapshot)));
        }
        return reach;
    }

    private protected override void PrepareShape(in ColliderShapeSnapshot snapshot)
    {
        Vector3d min = Vector3d.Zero;
        Vector3d max = Vector3d.Zero;

        Fixed64 reach = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            CompoundColliderPart part = _membership.Parts[i];
            LSCollider partCollider = _membership.Colliders[i];
            partCollider.PrepareCompoundPart(
                snapshot,
                part.LocalRotation,
                part.LocalScale,
                PreparedContext);
            reach = FixedMath.Max(reach, ColliderGeometryPolicy.Add(
                partCollider.PreparedAttachmentReach,
                partCollider.PreparedGeometryReach));

            if (i == 0)
            {
                min = partCollider.PreparedShapeBounds.Min;
                max = partCollider.PreparedShapeBounds.Max;
            }
            else
            {
                min = Vector3d.Min(min, partCollider.PreparedShapeBounds.Min);
                max = Vector3d.Max(max, partCollider.PreparedShapeBounds.Max);
            }
        }

        _preparedMassPropertyCenter = CalculateAggregateMassPoint(usePrepared: true);
        _ = CalculatePreparedMassPropertyWeight();
        SetPreparedGeometryReach(reach);
        SetPreparedBounds(FixedBoundBox.FromMinMax(min, max));
    }

    private protected override void PublishShape()
    {
        Fixed64 area = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            CompoundColliderPart part = _membership.Parts[i];
            _membership.Colliders[i].PublishCompoundPart(
                part.LocalRotation,
                part.LocalScale,
                PreparedContext);
            area += _membership.Colliders[i].Area;
        }

        Area = area;
    }

    internal override ExactMassPoint3D CalculateLocalMassPoint()
    {
        GetCurrentShapeScales(out Vector3d scale, out _);
        return _hasMassPropertyCenter && _massPropertyOwnerScale == scale
            && _massPropertyOffset == LocalOffset && _massPropertyCommitted == HasCommittedShape
            ? ExactMassPoint3D.FromPoint(_massPropertyCenter)
            : ExactMassPoint3D.FromPoint(CalculateAggregateMassPoint(usePrepared: false));
    }

    private Vector3d CalculateAggregateMassPoint(bool usePrepared)
    {
        var points = _massScratch.Points.AsSpan(0, PartCount);
        var weights = _massScratch.Weights.AsSpan(0, PartCount);
        bool hasPositiveWeight = false;
        for (int i = 0; i < _membership.Colliders.Length; i++)
        {
            LSCollider part = _membership.Colliders[i];
            ExactMassWeight weight = usePrepared
                ? part.CalculatePreparedMassPropertyWeight()
                : part.CalculateMassPropertyWeight();
            points[i] = usePrepared
                ? part.CalculatePreparedLocalMassPoint()
                : part.CalculateLocalMassPoint();
            weights[i] = weight;
            hasPositiveWeight |= !weight.IsZero;
        }

        if (!hasPositiveWeight)
        {
            // Admitted solids and shells have positive exact weights. Only
            // unsupported closed-mesh parts need this equal-point fallback.
            weights.Fill(ExactMassWeight.One);
        }

        if (!ExactMassPoint3D.TryGetWeightedAverage(
                points,
                weights,
                out Vector3d center))
        {
            throw new InvalidOperationException(
                usePrepared
                    ? "Prepared compound mass-property point is outside the Fixed64 coordinate domain."
                    : "The compound collider's center of mass is outside the Fixed64 coordinate domain.");
        }
        if (!usePrepared)
        {
            GetCurrentShapeScales(out Vector3d scale, out _);
            CacheMassPropertyCenter(center, scale, HasCommittedShape);
        }
        return center;
    }

    private void CacheMassPropertyCenter(Vector3d center, Vector3d scale, bool committed)
    {
        _massPropertyOwnerScale = scale;
        _massPropertyOffset = LocalOffset;
        _massPropertyCommitted = committed;
        _massPropertyCenter = center;
        _hasMassPropertyCenter = true;
    }

    internal override ExactMassWeight CalculateMassPropertyWeight() =>
        CalculateAggregateMassWeight(usePrepared: false);

    internal override ExactMassWeight CalculatePreparedMassPropertyWeight() =>
        CalculateAggregateMassWeight(usePrepared: true);

    private ExactMassWeight CalculateAggregateMassWeight(bool usePrepared)
    {
        ExactMassWeight totalWeight = ExactMassWeight.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
        {
            ExactMassWeight weight = usePrepared
                ? _membership.Colliders[i].CalculatePreparedMassPropertyWeight()
                : _membership.Colliders[i].CalculateMassPropertyWeight();
            totalWeight = totalWeight.Add(weight);
        }
        return totalWeight;
    }

    internal override Fixed3x3 CalculateCenterOfMassInertiaTensor(Fixed64 mass) =>
        CalculateInertiaTensor(mass, CalculateLocalCenterOfMassOffset());

    /// <summary>Computes the combined part inertia about a body-local reference point.</summary>
    /// <param name="mass">Mass distributed among the contributing parts.</param>
    /// <param name="localCenterOfMassOffset">Point about which to calculate the tensor, in body-local coordinates.</param>
    /// <returns>The combined inertia tensor expressed along body-local axes.</returns>
    /// <exception cref="System.InvalidOperationException">No part supplies valid mass properties or the resulting tensor is unrepresentable.</exception>
    public override Fixed3x3 CalculateInertiaTensor(Fixed64 mass, Vector3d localCenterOfMassOffset)
    {
        if (mass <= Fixed64.Zero)
            return Fixed3x3.Zero;
        GetCurrentShapeScales(out Vector3d scale, out _);
        return CalculateInertia(mass, localCenterOfMassOffset, scale, usePrepared: false);
    }

    internal Fixed3x3 PrepareInertia(Fixed64 mass, Vector3d? pivot)
    {
        Fixed3x3 inertia = CalculateInertia(mass, pivot ?? _preparedMassPropertyCenter, PreparedOwnerScale, usePrepared: true);
        CacheMassPropertyCenter(_preparedMassPropertyCenter, PreparedOwnerScale, committed: true);
        return inertia;
    }

    private Fixed3x3 CalculateInertia(Fixed64 mass, Vector3d reference, Vector3d scale, bool usePrepared)
    {
        bool committed = usePrepared || HasCommittedShape;
        if (_inertiaGeometryValid && _inertiaGeometryCommitted == committed && _inertiaGeometryScale == scale
            && _inertiaGeometryOffset == LocalOffset && _inertiaGeometryReference == reference)
            return _inertiaGeometry.Materialize(mass, _inertiaGeometryWeight);

        // Keep the previous cache intact until the complete tensor fits.
        CompoundInertiaTensor geometry = CalculateInertiaGeometry(reference, usePrepared, out ExactMassWeight total);
        Fixed3x3 inertia = geometry.Materialize(mass, total);
        _inertiaGeometry = geometry;
        _inertiaGeometryWeight = total;
        _inertiaGeometryScale = scale;
        _inertiaGeometryOffset = LocalOffset;
        _inertiaGeometryReference = reference;
        _inertiaGeometryCommitted = committed;
        _inertiaGeometryValid = true;
        return inertia;
    }

    private CompoundInertiaTensor CalculateInertiaGeometry(Vector3d reference, bool usePrepared, out ExactMassWeight total)
    {
        total = ExactMassWeight.Zero;
        CompoundInertiaTensor geometry = default;
        foreach (LSCollider part in _membership.Colliders)
        {
            // A mesh without usable volume contributes no inertia, even when
            // the centroid had to use nominal weights for all parts.
            ExactMassWeight weight = usePrepared
                ? part.CalculatePreparedMassPropertyWeight()
                : part.CalculateMassPropertyWeight();
            if (weight.IsZero)
                continue;
            total = total.Add(weight);
            CompoundInertiaMath3D.Add(ref geometry, part, weight, reference, usePrepared);
        }
        if (total.IsZero)
            throw new InvalidOperationException("Compound inertia requires at least one part with valid mass properties.");
        return geometry;
    }

    /// <inheritdoc/>
    public override Fixed64 GetFrontalArea(Vector3d direction)
    {
        Fixed64 area = Fixed64.Zero;
        for (int i = 0; i < _membership.Parts.Length; i++)
            area += _membership.Colliders[i].GetFrontalArea(direction);
        return area;
    }

    internal override Signed192 GetWideFrontalArea(Vector3d direction, Fixed64 scalarArea)
    {
        // Individual admitted primitive and convex mesh parts fit a scalar area.
        Signed192 area = default;
        for (int i = 0; i < _membership.Parts.Length; i++)
            area = WideArithmetic.AddSigned192(area, Signed192.Raw(_membership.Colliders[i].GetFrontalArea(direction)));
        return area;
    }

    internal override Signed192 GetQuadraticDragArea(Vector3d direction)
    {
        Signed192 area = default;
        for (int i = 0; i < _membership.Parts.Length; i++)
            area = WideArithmetic.AddSigned192(area, _membership.Colliders[i].GetQuadraticDragArea(direction));
        return area;
    }

    /// <inheritdoc/>
    public override Vector3d ClosestPointOnSurface(Vector3d other)
    {
        FixedPointAnchor anchor =
            GetClosestSurfaceAnchor(other, out _);
        if (anchor.TryGetPoint(out Vector3d point))
            return point;

        throw new InvalidOperationException(
            "The closest compound surface point is outside the representable coordinate domain.");
    }

    /// <inheritdoc/>
    public override Vector3d GetNormalAtPoint(Vector3d point)
    {
        _ = GetClosestSurfaceAnchor(
            point,
            out Vector3d normal);
        return normal;
    }

    internal override FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point,
        out Vector3d normal) =>
        GetClosestSurfaceAnchor(point, out normal, out _);

    internal FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point,
        out Vector3d normal,
        out LSCollider surfaceOwner,
        MeshQueryScratch? scratch = null)
    {
        var reference = new FixedPointAnchor(
            point,
            FixedQuaternion.Identity,
            Vector3d.Zero);
        surfaceOwner = _membership.Colliders[0];
        FixedPointAnchor closest = GetPartSurfaceAnchor(surfaceOwner, out normal);
        for (int i = 1; i < _membership.Colliders.Length; i++)
        {
            FixedPointAnchor candidate = GetPartSurfaceAnchor(_membership.Colliders[i], out Vector3d candidateNormal);
            if (reference.CompareSquaredDistance(
                    candidate,
                    closest) >= 0)
            {
                continue;
            }

            closest = candidate;
            normal = candidateNormal;
            surfaceOwner = _membership.Colliders[i];
        }

        return closest;

        FixedPointAnchor GetPartSurfaceAnchor(LSCollider part, out Vector3d partNormal) =>
            part is LSMeshCollider mesh
                ? mesh.GetClosestSurfaceAnchor(point, out partNormal, scratch)
                : part.GetClosestSurfaceAnchor(point, out partNormal);
    }

    /// <inheritdoc/>
    public override bool ColliderOverlapsRay(RaycastSegmentWorker worker, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        bool hit = false;
        for (int i = 0; i < _membership.Parts.Length; i++)
            hit |= _membership.Colliders[i].ColliderOverlapsRay(worker, ref outputIntersectionPoints);
        return hit;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool ContainsPartCollider(LSCollider collider) =>
        ReferenceEquals(collider.CompoundOwner, this);

    private static LSCollider MaterializePartCollider(CompoundColliderPart part, PhysicsMaterial ownerMaterial)
    {
        LSCollider collider = part.Shape.CreateRuntimeCollider();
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
    private static void ValidatePart(CompoundColliderPart part) =>
        ChronicleGuard.ThrowIfArgument(part.IsDefault, nameof(part), "Compound collider part cannot be default.");
}
