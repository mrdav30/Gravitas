//=======================================================================
// LSCapsuleCollider2D.cs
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
/// Pure 2D capsule collider whose local center segment follows local 2D Y.
/// </summary>
public sealed class LSCapsuleCollider2D : LSCollider2D
{
    // Retain the fixed coefficient's rounding before bringing the cap moment
    // to the rectangle's common divisor of twelve.
    private static readonly Fixed64 CapCrossFactor =
        ((Fixed64)4 / ((Fixed64)3 * Fixed64.Pi)) * (Fixed64)12;

    private Fixed64 _radius;
    private Fixed64 _height;
    private Fixed64 _scaledRadius;
    private Fixed64 _axisLength;
    private Fixed64 _preparedRadius;
    private Fixed64 _preparedAxisLength;
    private Vector2d _preparedAxis;

    internal void SetDetachedPostureDimensions(ColliderShapeDefinition2D definition)
    {
        _radius = definition.Radius;
        _height = definition.Size.Y;
    }

    /// <summary>Creates a pure 2D capsule with authored dimensions.</summary>
    /// <param name="radius">Positive authored radius before applying local scale.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    public LSCapsuleCollider2D(Fixed64 radius, Fixed64 height)
    {
        ValidateDimensions(radius, height);
        _radius = radius;
        _height = height;
        MarkShapeDirty();
    }

    /// <summary>Creates a runtime capsule from an authored shape definition.</summary>
    /// <param name="definition">Authored definition of the matching shape kind.</param>
    /// <exception cref="System.ArgumentException">The definition is uninitialized or has a different shape kind.</exception>
    public LSCapsuleCollider2D(ColliderShapeDefinition2D definition)
    {
        definition.EnsureKind(ColliderShapeDefinition2DKind.Capsule);
        Material = definition.Material;
        Fixed64 radius = definition.Radius;
        Fixed64 height = definition.Size.Y;
        ValidateDimensions(radius, height);
        _radius = radius;
        _height = height;
        MarkShapeDirty();
    }

    /// <inheritdoc/>
    public override ColliderType2D Shape => ColliderType2D.Capsule;

    /// <summary>
    /// Gets or sets the unscaled semicircle radius.
    /// </summary>
    public Fixed64 Radius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _radius;
        set
        {
            ValidateDimensions(value, _height);
            if (_radius == value)
                return;

            ValidateGeometryMutation(radius: value);
            _radius = value;
            MarkShapeDirty();
        }
    }

    /// <summary>
    /// Gets or sets the unscaled full end-to-end capsule height.
    /// </summary>
    public Fixed64 Height
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _height;
        set
        {
            ValidateDimensions(_radius, value);
            if (_height == value)
                return;

            ValidateGeometryMutation(height: value);
            _height = value;
            MarkShapeDirty();
        }
    }

    /// <summary>
    /// Gets the radius after compound/local scaling.
    /// </summary>
    public Fixed64 ScaledRadius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get
        {
            GetMassPropertyGeometry(
                out Fixed64 radius,
                out _);
            return radius;
        }
    }

    /// <summary>
    /// Gets the derived normalized world-space direction of the capsule's
    /// conceptual center axis. Exact geometry remains authoritative in the
    /// collider's planar rigid frame.
    /// </summary>
    public Vector2d WorldAxis { get; private set; } = Vector2d.Forward;

    /// <summary>
    /// Gets the full length of the conceptual center axis.
    /// </summary>
    public Fixed64 AxisLength
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get
        {
            if (HasCommittedShape)
                return _axisLength;

            GetMassPropertyGeometry(
                out _,
                out Fixed64 axisLength);
            return axisLength;
        }
    }

    /// <inheritdoc/>
    public override bool ContainsPoint(Vector2d point)
        => FixedSegment2d.ContainsPointInCenteredCapsule(
            point,
            Center,
            Rotation,
            AxisLength,
            ScaledRadius,
            Fixed64.Zero,
            strict: false);

    /// <inheritdoc/>
    /// <exception cref="System.InvalidOperationException">The closest capsule surface point is outside the Fixed64 coordinate domain.</exception>
    public override Vector2d GetClosestPoint(Vector2d point)
    {
        Vector2d direction = FixedSegment2d.GetDirectionFromCenteredAxis(
            point,
            Center,
            Rotation,
            AxisLength);
        if (direction == Vector2d.Zero)
            direction = Rotate(Vector2d.Right, Rotation).Normalized;
        if (FixedSegment2d.TryGetSurfacePointOnCenteredCapsule(
                point,
                Center,
                Rotation,
                AxisLength,
                ScaledRadius,
                direction,
                out Vector2d surfacePoint))
            return surfacePoint;

        throw new InvalidOperationException("The closest capsule surface point is outside the Fixed64 coordinate domain.");
    }

    internal Vector2d GetNormalFromCenteredAxis(Vector2d point) => GetNormalFromCenteredAxis(point, Center);

    internal Vector2d GetNormalFromCenteredAxis(Vector2d point, Vector2d center)
    {
        Vector2d direction = FixedSegment2d.GetDirectionFromCenteredAxis(
            point,
            center,
            Rotation,
            AxisLength);
        return direction != Vector2d.Zero
            ? direction
            : Rotate(Vector2d.Right, Rotation).Normalized;
    }

    internal bool TryGetSurfacePointFromCenteredAxis(
        Vector2d point,
        Vector2d normal,
        out Vector2d surfacePoint) =>
        TryGetSurfacePoint(point, normal, out surfacePoint);

    /// <inheritdoc/>
    /// <exception cref="System.InvalidOperationException">The capsule support point is outside the Fixed64 coordinate domain.</exception>
    public override Vector2d GetSupportPoint(Vector2d direction)
    {
        if (TryGetSupportPoint(direction, out Vector2d support))
            return support;

        throw new InvalidOperationException("The capsule support point is outside the Fixed64 coordinate domain.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal bool TryGetSupportPoint(Vector2d direction, out Vector2d support)
    {
        Vector2d supportDirection = direction == Vector2d.Zero
            ? Rotate(Vector2d.Right, Rotation)
            : direction;
        return FixedSegment2d.TryGetCenteredCapsuleSupport(
            Center,
            Rotation,
            AxisLength,
            ScaledRadius,
            supportDirection,
            out support);
    }

    private bool TryGetSurfacePoint(
        Vector2d point,
        Vector2d worldNormal,
        out Vector2d surfacePoint) =>
        FixedSegment2d.TryGetSurfacePointOnCenteredCapsule(
            point,
            Center,
            Rotation,
            AxisLength,
            ScaledRadius,
            worldNormal,
            out surfacePoint);

    internal override ExactMassWeight GetLinearDragArea(Vector2d direction)
    {
        Vector2d normal = new(-direction.Y, direction.X);
        return ExactMassWeight.FromMeasure(ScaledRadius * 2)
            .Add(ExactMassProperties.CreateProjectedSpanWeight(Vector2d.Forward * AxisLength, Rotation, normal));
    }

    internal override ExactMassWeight CalculateAreaForMassProperties()
    {
        GetMassPropertyGeometry(
            out Fixed64 radius,
            out Fixed64 cylinderLength);
        return GetRectangleWeight(radius, cylinderLength)
            .Add(GetCircleWeight(radius));
    }

    internal override ExactMassWeight CalculatePreparedAreaForMassProperties() =>
        GetRectangleWeight(_preparedRadius, _preparedAxisLength)
            .Add(GetCircleWeight(_preparedRadius));

    internal override Fixed64 CalculateCenterOfMassMoment(Fixed64 mass)
    {
        GetMassPropertyGeometry(
            out Fixed64 radius,
            out Fixed64 cylinderLength);
        return CalculateCenteredMoment(mass, radius, cylinderLength);
    }

    private protected override void PrepareShape(in ColliderShapeSnapshot2D snapshot)
    {
        GetScaledGeometry(_radius, _height, snapshot.OwnerScale, snapshot.PartScale,
            out _preparedRadius, out _preparedAxisLength);
        SetPreparedGeometryReach(ColliderGeometryPolicy.Capsule(_preparedRadius, _preparedAxisLength));
        _preparedAxis = Rotate(Vector2d.Forward, snapshot.Rotation).Normalized;
        SetPreparedBounds(FixedBoundArea.FromCenteredRotatedCapsuleClippedToDomain(
            snapshot.Center,
            snapshot.Rotation,
            _preparedAxisLength,
            _preparedRadius));
    }

    internal static void GetScaledGeometry(Fixed64 authoredRadius, Fixed64 authoredHeight,
        Vector2d ownerScale, Vector2d partScale, out Fixed64 radius, out Fixed64 axisLength)
    {
        Fixed64 radiusX = ColliderScalePolicy.ScalePositive(
            authoredRadius,
            ownerScale.X,
            partScale.X);
        Fixed64 radiusY = ColliderScalePolicy.ScalePositive(
            authoredRadius,
            ownerScale.Y,
            partScale.Y);
        radius = FixedMath.Max(radiusX, radiusY);
        ChronicleGuard.ThrowIfArgument(
            !HasValidScaledDimensions(
                authoredRadius,
                authoredHeight,
                ownerScale,
                partScale),
            nameof(authoredHeight),
            "Scaled 2D capsule height must be at least the capsule diameter.");
        ChronicleGuard.ThrowIfArgument(
            !Fixed64.TryMultiplySubtractClamped(
                authoredHeight,
                ownerScale.Y,
                partScale.Y,
                Fixed64.One,
                authoredRadius,
                Fixed64.Two,
                ownerScale.X,
                partScale.X,
                out Fixed64 axisLengthX)
            | !Fixed64.TryMultiplySubtractClamped(
                authoredHeight,
                ownerScale.Y,
                partScale.Y,
                Fixed64.One,
                authoredRadius,
                Fixed64.Two,
                ownerScale.Y,
                partScale.Y,
                out Fixed64 axisLengthY),
            nameof(authoredHeight),
            "Scaled 2D capsule center-axis length must be representable.");
        axisLength = FixedMath.Min(axisLengthX, axisLengthY);
    }

    private protected override void PublishShape()
    {
        _scaledRadius = _preparedRadius;
        _axisLength = _preparedAxisLength;
        WorldAxis = _preparedAxis;
    }

    internal void CopyPreparedReconfiguration(LSCapsuleCollider2D candidate)
    {
        _radius = candidate._radius;
        _height = candidate._height;
        _preparedRadius = candidate._preparedRadius;
        _preparedAxisLength = candidate._preparedAxisLength;
        _preparedAxis = candidate._preparedAxis;
    }

    /// <inheritdoc/>
    protected override void RecordShapeData(IChronicler chronicler)
    {
        Fixed64 radius = _radius;
        Fixed64 height = _height;
        RecordValues.Look(chronicler, ref radius, "Radius", Fixed64.Half);
        RecordValues.Look(chronicler, ref height, "Height", Fixed64.One);
        if (chronicler.Mode == SerializationMode.Loading)
        {
            ValidateDimensions(radius, height);
            _radius = radius;
            _height = height;
        }
    }

    internal void GetMassPropertyGeometry(
        out Fixed64 radius,
        out Fixed64 axisLength, bool usePrepared = false)
    {
        if (usePrepared)
        {
            radius = _preparedRadius;
            axisLength = _preparedAxisLength;
            return;
        }

        if (HasCommittedShape)
        {
            radius = _scaledRadius;
            axisLength = _axisLength;
            return;
        }

        GetCurrentScaleFactors(
            out Vector2d ownerScale,
            out Vector2d partScale);
        Fixed64 radiusX = ColliderScalePolicy.Scale(
            _radius,
            ownerScale.X,
            partScale.X);
        Fixed64 radiusY = ColliderScalePolicy.Scale(
            _radius,
            ownerScale.Y,
            partScale.Y);
        radius = FixedMath.Max(radiusX, radiusY);
        ChronicleGuard.ThrowIfTrue(
            !HasValidScaledDimensions(
                _radius,
                _height,
                ownerScale,
                partScale),
            nameof(CalculateAreaForMassProperties),
            "Scaled 2D capsule height must be at least the capsule diameter.");
        bool representable = Fixed64.TryMultiplySubtractClamped(
                _height,
                ownerScale.Y,
                partScale.Y,
                Fixed64.One,
                _radius,
                Fixed64.Two,
                ownerScale.X,
                partScale.X,
                out Fixed64 axisLengthX)
            & Fixed64.TryMultiplySubtractClamped(
                _height,
                ownerScale.Y,
                partScale.Y,
                Fixed64.One,
                _radius,
                Fixed64.Two,
                ownerScale.Y,
                partScale.Y,
                out Fixed64 axisLengthY);
        ChronicleGuard.ThrowIfTrue(
            !representable,
            nameof(CalculateAreaForMassProperties),
            "Scaled 2D capsule center-axis length must be representable.");
        axisLength = FixedMath.Min(axisLengthX, axisLengthY);
    }

    private static Fixed64 CalculateCenteredMoment(Fixed64 mass, Fixed64 radius, Fixed64 cylinderLength)
    {
        if (cylinderLength <= Fixed64.Epsilon)
            return ExactMassProperties.InertiaMoment(mass,
                ExactMassProperties.InertiaGeometryTerm(Fixed64.Half, radius, radius));

        if (radius == Fixed64.Zero)
            return Fixed64.TryMultiplyDivide(mass, cylinderLength, cylinderLength, (Fixed64)12, out Fixed64 rodMoment)
                ? rodMoment : Fixed64.MaxValue;

        // Cancelling the common radius leaves exact linear area weights.
        Signed192 rectangleWeight = Fixed64.GetExactRawProduct(Fixed64.Two, cylinderLength);
        Signed192 capWeight = Fixed64.GetExactRawProduct(Fixed64.Pi, radius);
        GetCenteredMomentGeometry(radius, cylinderLength,
            out Signed192 rectangleGeometry, out Signed192 capGeometry);
        return ExactMassProperties.InertiaWeightedMoment(
            mass, rectangleGeometry, rectangleWeight, capGeometry, capWeight, divisor: 12);
    }

    /// <summary>Gets exact Q96 rectangle and paired-cap geometry with common divisor twelve.</summary>
    internal static void GetCenteredMomentGeometry(Fixed64 radius, Fixed64 cylinderLength,
        out Signed192 rectangleGeometry, out Signed192 capGeometry)
    {
        rectangleGeometry = WideArithmetic.AddSigned192(
            ExactMassProperties.InertiaGeometryTerm((Fixed64)4, radius, radius),
            ExactMassProperties.InertiaGeometryTerm(Fixed64.One, cylinderLength, cylinderLength));

        // Combining both caps cancels their centroid-square terms and retains
        // odd raw mass: Ic = mc*(r^2/2 + L^2/4 + 4Lr/(3*pi)).
        capGeometry = WideArithmetic.AddSigned192(
            ExactMassProperties.InertiaGeometryTerm((Fixed64)6, radius, radius),
            WideArithmetic.AddSigned192(
                ExactMassProperties.InertiaGeometryTerm((Fixed64)3, cylinderLength, cylinderLength),
                ExactMassProperties.InertiaGeometryTerm(CapCrossFactor, cylinderLength, radius)));
    }

    private static ExactMassWeight GetRectangleWeight(
        Fixed64 radius,
        Fixed64 cylinderLength) =>
        ExactMassWeight.FromProduct(
            Fixed64.Two,
            radius,
            cylinderLength);

    private static ExactMassWeight GetCircleWeight(Fixed64 radius) =>
        ExactMassWeight.FromProduct(
            Fixed64.Pi,
            radius,
            radius);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ValidateDimensions(Fixed64 radius, Fixed64 height)
    {
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "2D capsule radius must be greater than zero.");
        ChronicleGuard.ThrowIfArgument(
            Fixed64.CompareProducts(
                height,
                Fixed64.One,
                radius,
                Fixed64.Two) < 0,
            nameof(height),
            "2D capsule height must be at least the capsule diameter.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool HasValidScaledDimensions(
        Fixed64 radius,
        Fixed64 height,
        Vector2d ownerScale,
        Vector2d partScale) =>
        Fixed64.CompareProducts(
            height,
            ownerScale.Y,
            partScale.Y,
            Fixed64.One,
            radius,
            Fixed64.Two,
            ownerScale.X,
            partScale.X) >= 0
        & Fixed64.CompareProducts(
            height,
            ownerScale.Y,
            partScale.Y,
            Fixed64.One,
            radius,
            Fixed64.Two,
            ownerScale.Y,
            partScale.Y) >= 0;
}
