//=======================================================================
// LSAABBoxCollider2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Chronicler;
using FixedMathSharp;
using FixedMathSharp.Geometry;

namespace Gravitas.Colliders;

/// <summary>
/// Pure 2D axis-aligned box collider.
/// </summary>
public sealed class LSAABBoxCollider2D : LSCollider2D, IConvexVertexSource2D
{
    private Vector2d _size;
    private Vector2d _halfExtents;
    private Vector2d _scaledHalfExtents;
    private Vector2d _preparedHalfExtents;

    /// <summary>Creates a pure 2D axis-aligned box with an authored size.</summary>
    /// <param name="size">Full dimensions along the coordinate axes, in world units.</param>
    public LSAABBoxCollider2D(Vector2d size)
    {
        Size = size;
    }

    /// <summary>Creates a runtime box from an authored shape definition.</summary>
    /// <param name="definition">Authored definition of the matching shape kind.</param>
    /// <exception cref="System.ArgumentException">The definition is uninitialized or has a different shape kind.</exception>
    public LSAABBoxCollider2D(ColliderShapeDefinition2D definition)
    {
        definition.EnsureKind(ColliderShapeDefinition2DKind.AABBox);
        Material = definition.Material;
        Size = definition.Size;
    }

    /// <inheritdoc/>
    public override ColliderType2D Shape => ColliderType2D.AABox;

    /// <summary>Gets or sets the unscaled full box size.</summary>
    /// <exception cref="System.ArgumentException">2D AABB size components must be greater than zero.</exception>
    public Vector2d Size
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _size;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value.X <= Fixed64.Zero || value.Y <= Fixed64.Zero,
                nameof(value),
                "2D AABB size components must be greater than zero.");
            if (_size == value)
                return;

            ValidateGeometryMutation(size: value);
            _size = value;
            _halfExtents = value * Fixed64.Half;
            MarkShapeDirty();
        }
    }

    /// <summary>Gets half of the authored unscaled size.</summary>
    public Vector2d HalfExtents => _halfExtents;

    /// <summary>Gets the half extents after owner and compound-part scaling.</summary>
    public Vector2d ScaledHalfExtents
    {
        get
        {
            if (HasCommittedShape)
                return _scaledHalfExtents;

            GetCurrentScaleFactors(
                out Vector2d ownerScale,
                out Vector2d partScale);
            return ColliderScalePolicy.Scale(
                _size,
                ownerScale,
                partScale,
                Fixed64.Two);
        }
    }

    int IConvexVertexSource2D.VertexCount => 4;

    Fixed64 IConvexVertexSource2D.Rotation => Fixed64.Zero;

    /// <inheritdoc/>
    public override bool ContainsPoint(Vector2d point)
    {
        Span<Vector2d> offsets = stackalloc Vector2d[4];
        GetCenterRelativeVertices(offsets);
        return FixedConvex2dRelations.ContainsPoint(point, Center, offsets);
    }

    /// <inheritdoc/>
    public override Vector2d GetClosestPoint(Vector2d point)
    {
        Span<Vector2d> offsets = stackalloc Vector2d[4];
        GetCenterRelativeVertices(offsets);
        if (FixedConvex2dRelations.ContainsPoint(point, Center, offsets))
            return point;

        Vector2d offset =
            FixedConvex2dRelations.GetClosestPointOffset(
                point,
                Center,
                offsets);
        // An exterior closest point lies on the segment from the representable
        // query to the representable box center, so its final sum is in range.
        _ = Vector2d.TryAdd(Center, offset, out Vector2d closest);
        return closest;
    }

    /// <inheritdoc/>
    public override Vector2d GetSupportPoint(Vector2d direction)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        Vector2d offset = new(
            direction.X >= Fixed64.Zero
                ? halfExtents.X
                : -halfExtents.X,
            direction.Y >= Fixed64.Zero
                ? halfExtents.Y
                : -halfExtents.Y);
        if (Vector2d.TryAdd(Center, offset, out Vector2d support))
            return support;

        throw new System.InvalidOperationException(
            "The box support point is outside the Fixed64 coordinate domain.");
    }

    Vector2d IConvexVertexSource2D.GetScaledLocalVertexUnchecked(int index)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        return index switch
        {
            0 => new Vector2d(-halfExtents.X, -halfExtents.Y),
            1 => new Vector2d(halfExtents.X, -halfExtents.Y),
            2 => new Vector2d(halfExtents.X, halfExtents.Y),
            _ => new Vector2d(-halfExtents.X, halfExtents.Y)
        };
    }

    FixedPointAnchor2d IConvexVertexSource2D.GetSupportAnchor(Vector2d direction)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        return new FixedPointAnchor2d(
            Center,
            Fixed64.Zero,
            new Vector2d(
                direction.X >= Fixed64.Zero
                    ? halfExtents.X
                    : -halfExtents.X,
                direction.Y >= Fixed64.Zero
                    ? halfExtents.Y
                    : -halfExtents.Y));
    }

    private void GetCenterRelativeVertices(Span<Vector2d> offsets)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        offsets[0] = new Vector2d(-halfExtents.X, -halfExtents.Y);
        offsets[1] = new Vector2d(halfExtents.X, -halfExtents.Y);
        offsets[2] = new Vector2d(halfExtents.X, halfExtents.Y);
        offsets[3] = new Vector2d(-halfExtents.X, halfExtents.Y);
    }

    internal override ExactMassWeight GetLinearDragArea(Vector2d direction)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        return ExactMassWeight.FromProduct(halfExtents.X * 2, direction.Y.Abs())
            .Add(ExactMassWeight.FromProduct(halfExtents.Y * 2, direction.X.Abs()));
    }

    internal override ExactMassWeight CalculateAreaForMassProperties()
    {
        Vector2d halfExtents = ScaledHalfExtents;
        return ExactMassWeight.FromProduct(
            (Fixed64)4,
            halfExtents.X,
            halfExtents.Y);
    }

    internal Vector2d PreparedHalfExtents => _preparedHalfExtents;

    internal override ExactMassWeight CalculatePreparedAreaForMassProperties() =>
        ExactMassWeight.FromProduct(
            (Fixed64)4,
            _preparedHalfExtents.X,
            _preparedHalfExtents.Y);

    internal override Fixed64 CalculateCenterOfMassMoment(Fixed64 mass)
    {
        Vector2d halfExtents = ScaledHalfExtents;
        return ExactMassProperties.InertiaBoxMoment(mass,
            Fixed64.GetExactRawProduct(halfExtents.X, halfExtents.X),
            Fixed64.GetExactRawProduct(halfExtents.Y, halfExtents.Y));
    }

    private protected override void PrepareShape(in ColliderShapeSnapshot2D snapshot)
    {
        _preparedHalfExtents = ColliderScalePolicy.ScalePositive(
            _size,
            snapshot.OwnerScale,
            snapshot.PartScale,
            Fixed64.Two);
        SetPreparedGeometryReach(HasCommittedShape && _preparedHalfExtents == _scaledHalfExtents
            ? CanonicalCenteredProxyRadius : ColliderGeometryPolicy.Magnitude(_preparedHalfExtents));
        SetPreparedBounds(FixedBoundArea.FromCenterAndScopeClippedToDomain(
            snapshot.Center,
            _preparedHalfExtents));
    }

    private protected override void PublishShape() =>
        _scaledHalfExtents = _preparedHalfExtents;

    /// <inheritdoc/>
    /// <exception cref="System.ArgumentException">2D AABB size components must be greater than zero.</exception>
    protected override void RecordShapeData(IChronicler chronicler)
    {
        Vector2d size = _size;
        RecordValues.Look(chronicler, ref size, "Size", Vector2d.One);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            ChronicleGuard.ThrowIfArgument(
                size.X <= Fixed64.Zero || size.Y <= Fixed64.Zero,
                nameof(size),
                "2D AABB size components must be greater than zero.");
            _size = size;
            _halfExtents = size * Fixed64.Half;
        }
    }
}
