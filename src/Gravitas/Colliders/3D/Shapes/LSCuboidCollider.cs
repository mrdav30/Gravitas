//=======================================================================
// LSCuboidCollider.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>Represents a runtime 3D cuboid collider.</summary>
public sealed class LSCuboidCollider : LSCollider
{
    private FixedOrientedBox _orientedBox;
    private FixedOrientedBox _preparedOrientedBox;
    private Fixed64 _preparedArea;

    /// <inheritdoc/>
    public override ColliderType Shape => Rotation == FixedQuaternion.Identity ? ColliderType.AABox : ColliderType.OBBox;

    /// <inheritdoc/>
    public override int Priority => ColliderSettings.GetPriority(Shape);

    /// <summary>
    /// Gets the canonical committed oriented-box geometry.
    /// </summary>
    public FixedOrientedBox OrientedBox => _orientedBox;

    /// <inheritdoc/>
    public override Fixed64 ScaledRadius =>
        HasCommittedShape
            ? CanonicalCenteredProxyRadius
            : ColliderCanonicalBounds
                .GetCurrentCenteredProxyRadius(this);

    internal override ExactMassWeight CalculateMassPropertyWeight()
    {
        Vector3d halfExtents = GetMassPropertyHalfExtents();
        return ExactMassWeight.FromProduct(
            halfExtents.X,
            halfExtents.Y,
            halfExtents.Z,
            (Fixed64)8);
    }

    internal Vector3d GetMassPropertyHalfExtents()
    {
        if (HasCommittedShape)
            return _orientedBox.HalfExtents;

        GetCurrentShapeScales(out Vector3d ownerScale, out Vector3d partScale);
        return ColliderScalePolicy.ScalePositive(Size, ownerScale, partScale, Fixed64.Two);
    }

    internal Vector3d PreparedHalfExtents => _preparedOrientedBox.HalfExtents;

    internal override ExactMassWeight CalculatePreparedMassPropertyWeight()
    {
        Vector3d halfExtents = _preparedOrientedBox.HalfExtents;
        return ExactMassWeight.FromProduct(
            halfExtents.X,
            halfExtents.Y,
            halfExtents.Z,
            (Fixed64)8);
    }

    /// <summary>Creates a cuboid collider with default dimensions.</summary>
    public LSCuboidCollider() { }

    /// <summary>Creates a runtime cuboid from an authored shape definition.</summary>
    /// <param name="definition">Authored definition of the matching shape kind.</param>
    /// <exception cref="System.ArgumentException">The definition is uninitialized or has a different shape kind.</exception>
    public LSCuboidCollider(ColliderShapeDefinition definition)
        : this()
    {
        definition.EnsureKind(ColliderShapeDefinitionKind.Cuboid);
        Material = definition.Material;
        Size = definition.Size;
    }

    private protected override void PrepareShape(in ColliderShapeSnapshot snapshot)
    {
        Vector3d halfExtents = ColliderScalePolicy.ScalePositive(
            snapshot.Size,
            snapshot.OwnerScale,
            snapshot.PartScale,
            Fixed64.Two);
        bool sameExtents = HasCommittedShape && halfExtents == _orientedBox.HalfExtents;
        SetPreparedGeometryReach(sameExtents
            ? CanonicalCenteredProxyRadius : ColliderGeometryPolicy.Magnitude(halfExtents));
        _preparedOrientedBox = new FixedOrientedBox(
            snapshot.Center,
            snapshot.Rotation,
            halfExtents);
        _preparedArea = sameExtents ? Area : GetSurfaceArea(halfExtents);
        SetPreparedBounds(_preparedOrientedBox.GetBoundsClippedToDomain());
    }

    private protected override void PublishShape()
    {
        _orientedBox = _preparedOrientedBox;
        Area = _preparedArea;
    }

    internal override Fixed3x3 CalculateCenterOfMassInertiaTensor(Fixed64 mass)
    {
        Vector3d halfExtents = GetMassPropertyHalfExtents();
        Signed192 xSquared = Fixed64.GetExactRawProduct(halfExtents.X, halfExtents.X);
        Signed192 ySquared = Fixed64.GetExactRawProduct(halfExtents.Y, halfExtents.Y);
        Signed192 zSquared = Fixed64.GetExactRawProduct(halfExtents.Z, halfExtents.Z);
        Fixed64 xx = ExactMassProperties.InertiaBoxMoment(mass, ySquared, zSquared);
        Fixed64 yy = ExactMassProperties.InertiaBoxMoment(mass, xSquared, zSquared);
        Fixed64 zz = ExactMassProperties.InertiaBoxMoment(mass, xSquared, ySquared);

        Fixed3x3 tensor = new(
            xx, Fixed64.Zero, Fixed64.Zero,
            Fixed64.Zero, yy, Fixed64.Zero,
            Fixed64.Zero, Fixed64.Zero, zz
        );
        return tensor;
    }

    /// <inheritdoc/>
    public override Fixed64 GetFrontalArea(Vector3d direction)
    {
        if (direction.MagnitudeSquared <= Fixed64.Epsilon)
            return Area;

        direction = direction.Normalized;
        _orientedBox.GetAxes(out Vector3d axisX, out Vector3d axisY, out Vector3d axisZ);
        Fixed64 dotX = Vector3d.Dot(direction, axisX).Abs();
        Fixed64 dotY = Vector3d.Dot(direction, axisY).Abs();
        Fixed64 dotZ = Vector3d.Dot(direction, axisZ).Abs();
        Vector3d halfExtents = _orientedBox.HalfExtents;

        // The orthographic projection of a box is the sum of each face area's
        // contribution along the view direction.
        return GetProjectedFaceArea(halfExtents.Y, halfExtents.Z, dotX)
            + GetProjectedFaceArea(halfExtents.X, halfExtents.Z, dotY)
            + GetProjectedFaceArea(halfExtents.X, halfExtents.Y, dotZ);
    }

    /// <inheritdoc/>
    public override Vector3d ClosestPointOnSurface(Vector3d other)
    {
        FixedPointAnchor anchor =
            GetClosestSurfaceAnchor(other, out _);
        if (anchor.TryGetPoint(out Vector3d closestPoint))
            return closestPoint;

        throw new InvalidOperationException(
            "The selected cuboid surface point is outside the representable coordinate domain.");
    }

    /// <inheritdoc/>
    public override Vector3d GetNormalAtPoint(Vector3d point) =>
        _orientedBox.GetNearestFaceNormal(point);

    internal override FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point,
        out Vector3d normal) =>
        GetClosestSurfaceAnchor(point, out normal, out _);

    internal override FixedPointAnchor GetClosestSurfaceAnchor(
        Vector3d point, out Vector3d normal, out bool contained)
    {
        // For identity orientation, clipping to the coordinate domain cannot
        // change the exterior projection of a representable point. Interior
        // face selection still needs the original, unclipped extents.
        if (_orientedBox.Orientation == FixedQuaternion.Identity)
        {
            Vector3d closest = Bounds.ClampPoint(point);
            if (closest != point)
            {
                contained = false;
                normal = GetSurfaceDirection(closest, point);
                return new FixedPointAnchor(_orientedBox.Center, FixedQuaternion.Identity, closest - _orientedBox.Center);
            }
        }

        contained = _orientedBox.Contains(point);
        FixedPointAnchor surface = _orientedBox.GetClosestPointAnchor(point);
        // A contained start exits through its face; an exterior corner uses the closest-feature direction.
        normal = contained ? _orientedBox.GetNearestFaceNormal(point)
            : WidePointAnchor3d.GetDirection(
                new FixedPointAnchor(point, FixedQuaternion.Identity, Vector3d.Zero), surface);
        return surface;
    }

    internal override bool TryGetPlanarSurfaceNormal(Vector3d point, out Vector3d normal)
    {
        normal = GetNormalAtPoint(point);
        return true;
    }

    private static Fixed64 GetSurfaceArea(Vector3d halfExtents) =>
        GetScaledProduct(halfExtents.X, halfExtents.Y, (Fixed64)8)
        + GetScaledProduct(halfExtents.X, halfExtents.Z, (Fixed64)8)
        + GetScaledProduct(halfExtents.Y, halfExtents.Z, (Fixed64)8);

    private static Fixed64 GetProjectedFaceArea(
        Fixed64 firstHalfExtent,
        Fixed64 secondHalfExtent,
        Fixed64 alignment)
    {
        // Published half-extents are bounded by admission; a projected face fits Fixed64.
        _ = Fixed64.TryMultiplyDivide(
            firstHalfExtent,
            secondHalfExtent,
            alignment,
            Fixed64.One / (Fixed64)4,
            out Fixed64 area);
        return area;
    }

    private static Fixed64 GetScaledProduct(
        Fixed64 first,
        Fixed64 second,
        Fixed64 multiplier) =>
        Fixed64.TryMultiplyDivide(
            first,
            second,
            multiplier,
            Fixed64.One,
            out Fixed64 product)
            ? product
            : Fixed64.MaxValue;

    /// <inheritdoc/>
    public override bool ColliderOverlapsRay(RaycastSegmentWorker worker, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (Shape == ColliderType.AABox)
            return worker.CheckAABBoxOverlaps(this, ref outputIntersectionPoints);

        return worker.CheckOBBoxOverlaps(this, ref outputIntersectionPoints);
    }
}
