//=======================================================================
// ExactMassProperties.cs
//=======================================================================
// MIT License, Copyright (c) 2024-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

using FixedMathSharp;
using FixedMathSharp.Geometry;

namespace Gravitas.Colliders;

/// <summary>
/// Owns exact bounded arithmetic for semantic mass-property values.
/// </summary>
internal static class ExactMassProperties
{
    private static readonly Signed192 One = Signed192.One;
    private static readonly Signed320 Point3dDenominator =
        WideArithmetic.MultiplySigned192(One, One);
    private static readonly Signed576 WeightMeasureDenominator =
        PowerOfOne(3);
    // A common factor of six preserves tetrahedron volumes without dividing
    // their determinant before compound moments have been normalized.
    private static readonly Signed192 WeightFactor = Signed192.Signed(6);
    private static readonly Signed576 ParallelAxis2dDenominator =
        PowerOfOne(4);
    private static readonly Signed576 ParallelAxis3dDenominator =
        PowerOfOne(6);
    private static readonly Signed192 BoxMomentDenominator = Signed192.NarrowValue(
        WideArithmetic.MultiplySigned192(Fixed64.GetExactRawProduct(Fixed64.One, Fixed64.One), Signed192.Signed(3)));

    // Geometry retains Q96 products until mass is applied. Three positive raw
    // factors fit 192 bits; applying a full-domain mass fits 320 bits.
    internal static Signed192 InertiaGeometryTerm(
        Fixed64 coefficient, Fixed64 first, Fixed64 second) =>
        Signed192.NarrowValue(WideArithmetic.MultiplySigned192(
            Signed192.Raw(coefficient), Fixed64.GetExactRawProduct(first, second)));

    internal static Fixed64 InertiaMoment(Fixed64 mass, Signed192 geometry) =>
        MaterializeInertia(WideArithmetic.MultiplySigned192(Signed192.Raw(mass), geometry));

    // A box diagonal contains both squared extents. Rounding each /3 term
    // separately loses half-even parity even when the complete moment fits.
    internal static Fixed64 InertiaBoxMoment(Fixed64 mass, Signed192 firstSquare, Signed192 secondSquare)
    {
        Signed192 squares = WideArithmetic.AddSigned192(firstSquare, secondSquare);
        // Two full-domain squared coordinates and one mass need at most 191 bits.
        Signed192 numerator = Signed192.NarrowValue(WideArithmetic.MultiplySigned192(Signed192.Raw(mass), squares));
        return Fixed64.TryGetSignedRawRatio(numerator, BoxMomentDenominator, out Fixed64 moment)
            ? moment : Fixed64.MaxValue;
    }

    // Cancelled common radius factors leave linear weights. Keeping those
    // weights exact avoids quantizing a whole shape's internal component mass.
    internal static Fixed64 InertiaWeightedMoment(
        Fixed64 mass, Signed192 firstGeometry, Signed192 firstWeight,
        Signed192 secondGeometry, Signed192 secondWeight, uint divisor = 1)
    {
        Signed320 weightedGeometry = WideArithmetic.AddSigned320(
            WideArithmetic.MultiplySigned192(firstGeometry, firstWeight),
            WideArithmetic.MultiplySigned192(secondGeometry, secondWeight));
        Signed576 numerator = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(weightedGeometry), Signed192.Raw(mass));
        Signed192 weight = WideArithmetic.AddSigned192(firstWeight, secondWeight);
        if (divisor != 1)
            weight = Signed192.NarrowValue(WideArithmetic.MultiplySigned192(weight, Signed192.Signed(divisor)));
        Signed320 denominator = WideArithmetic.MultiplySigned192(
            weight, Signed192.NarrowValue(WeightMeasureDenominator));
        // Geometry is Q96 and linear weights are Q64: numerator stays below
        // 330 bits, denominator below 200 bits, and only final inertia saturates.
        return Fixed64.TryGetSignedRawRatio(numerator, denominator, out Fixed64 moment)
            ? moment : Fixed64.MaxValue;
    }

    private static Fixed64 MaterializeInertia(Signed320 numerator) =>
        Fixed64.TryRoundNonnegativeQ128(numerator, out Fixed64 moment)
            ? moment : Fixed64.MaxValue;

    internal static ExactMassWeight CreateWeight(Fixed64 measure)
    {
        EnsureNonNegative(measure, nameof(measure));
        return CreateWeightCore(
            measure,
            Fixed64.One,
            Fixed64.One,
            Fixed64.One);
    }

    internal static ExactMassWeight CreateWeight(
        Fixed64 first,
        Fixed64 second)
    {
        EnsureNonNegative(first, nameof(first));
        EnsureNonNegative(second, nameof(second));
        return CreateWeightCore(
            first,
            second,
            Fixed64.One,
            Fixed64.One);
    }

    internal static ExactMassWeight CreateWeight(
        Fixed64 first,
        Fixed64 second,
        Fixed64 third)
    {
        EnsureNonNegative(first, nameof(first));
        EnsureNonNegative(second, nameof(second));
        EnsureNonNegative(third, nameof(third));
        return CreateWeightCore(
            first,
            second,
            third,
            Fixed64.One);
    }

    internal static ExactMassWeight CreateWeight(
        Fixed64 first,
        Fixed64 second,
        Fixed64 third,
        Fixed64 fourth)
    {
        EnsureNonNegative(first, nameof(first));
        EnsureNonNegative(second, nameof(second));
        EnsureNonNegative(third, nameof(third));
        EnsureNonNegative(fourth, nameof(fourth));
        return CreateWeightCore(first, second, third, fourth);
    }

    internal static ExactMassWeight CreateProjectedSpanWeight(Vector2d span, Fixed64 rotation, Vector2d direction)
    {
        WideVector2dTransform.GetRotationNumerators(span, Vector2d.Zero,
            FixedMath.Cos(rotation), FixedMath.Sin(rotation), out Signed320 x, out Signed320 y);
        Signed576 projection = WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(x, Signed192.Raw(direction.X)),
            WideArithmetic.MultiplySigned320(y, Signed192.Raw(direction.Y)));
        if (projection.Sign < 0)
            projection = WideArithmetic.SubtractSigned576(default, projection);

        // Keep Q96 projection precision through the conversion to a 6 × Q128 weight.
        return new ExactMassWeight(Signed320.NarrowValue(WideArithmetic.MultiplySigned576(projection, WeightFactor, One)));
    }

    internal static ExactMassWeight CreateAreaWeight(
        Signed320 signedDoubleArea)
    {
        Signed320 absoluteArea = signedDoubleArea.Sign < 0
            ? WideArithmetic.SubtractSigned320(
                default,
                signedDoubleArea)
            : signedDoubleArea;
        Signed320 halfScale = WideArithmetic.MultiplySigned192(
            Signed192.Raw(Fixed64.Half),
            Signed192.NarrowValue(WideArithmetic.MultiplySigned192(One, WeightFactor)));
        return new ExactMassWeight(
            Signed320.NarrowValue(
                WideArithmetic.MultiplySigned320(
                    absoluteArea,
                    halfScale)));
    }

    internal static ExactMassWeight CreateTriangleAreaWeight(
        Signed320 squaredDoubleArea)
    {
        Signed320 scaledRoot =
            WideArithmetic.GetFloorSquareRootScaledByFixed64(
                Signed576.ExtendValue(squaredDoubleArea));
        Signed576 numerator = WideArithmetic.MultiplySigned320(
            scaledRoot,
            Signed320.ExtendValue(
                Signed192.Raw(Fixed64.Half)));
        numerator = WideArithmetic.MultiplySigned576(numerator, WeightFactor);
        return new ExactMassWeight(
            Signed320.NarrowValue(numerator));
    }

    internal static bool TryGetMeasure(
        ExactMassWeight weight,
        out Fixed64 measure) =>
        Fixed64.TryGetSignedRawRatio(
            Signed576.ExtendValue(weight.Numerator),
            WideArithmetic.MultiplySigned576(WeightMeasureDenominator, WeightFactor),
            out measure);

    internal static bool TryAdd(
        ExactMassWeight first,
        ExactMassWeight second,
        out ExactMassWeight result)
    {
        Signed576 sum = WideArithmetic.AddSigned576(
            Signed576.ExtendValue(first.Numerator),
            Signed576.ExtendValue(second.Numerator));
        if (!Signed320.TryNarrowSigned(sum, out Signed320 numerator)
            || numerator.Sign < 0)
        {
            result = default;
            return false;
        }

        result = new ExactMassWeight(numerator);
        return true;
    }

    internal static bool TryGetProportionalShare(
        ExactMassWeight weight,
        Fixed64 total,
        ExactMassWeight totalWeight,
        out Fixed64 share)
    {
        if (total < Fixed64.Zero
            || totalWeight.Numerator.Sign <= 0
            || WideArithmetic.CompareNonNegative(
                Signed576.ExtendValue(weight.Numerator),
                Signed576.ExtendValue(totalWeight.Numerator)) > 0)
        {
            share = default;
            return false;
        }

        Signed576 numerator = WideArithmetic.MultiplySigned320(
            weight.Numerator,
            Signed320.ExtendValue(Signed192.Raw(total)));
        return Fixed64.TryGetSignedRawRatio(
            numerator,
            Signed576.ExtendValue(totalWeight.Numerator),
            out share);
    }

    internal static ExactMassPoint3D CreatePoint(Vector3d point) =>
        new(
            ToMassCoordinate(point.X),
            ToMassCoordinate(point.Y),
            ToMassCoordinate(point.Z));

    internal static ExactMassPoint3D CreatePoint(
        Vector3d outerPoint,
        Vector3d outerScale,
        Vector3d innerOffset,
        Vector3d innerScale,
        Vector3d innerDisplacement,
        FixedQuaternion innerRotation)
    {
        // Only the displacement rotates. Without it the basis denominator cancels,
        // so both scaled offsets can stay exact until after addition.
        if (innerDisplacement == Vector3d.Zero)
        {
            return new ExactMassPoint3D(
                ComposeAxis(outerPoint.X, outerScale.X, innerOffset.X, innerScale.X),
                ComposeAxis(outerPoint.Y, outerScale.Y, innerOffset.Y, innerScale.Y),
                ComposeAxis(outerPoint.Z, outerScale.Z, innerOffset.Z, innerScale.Z));
        }

        WideRationalBasis3d basis = new(innerRotation);
        Signed576 denominator = Signed576.ExtendValue(
            WideArithmetic.MultiplySigned192(
                basis.Denominator,
                Signed192.One));
        Signed320 x = WideArithmetic.GetSignedRatioWith64FractionBits(
            WideRationalBasis3d.GetComposedScaledCoordinateNumerator(
                outerPoint.X,
                outerScale.X,
                basis.Xx,
                basis.Yx,
                basis.Zx,
                basis.Denominator,
                innerOffset.X,
                innerScale.X,
                innerDisplacement),
            denominator);
        Signed320 y = WideArithmetic.GetSignedRatioWith64FractionBits(
            WideRationalBasis3d.GetComposedScaledCoordinateNumerator(
                outerPoint.Y,
                outerScale.Y,
                basis.Xy,
                basis.Yy,
                basis.Zy,
                basis.Denominator,
                innerOffset.Y,
                innerScale.Y,
                innerDisplacement),
            denominator);
        Signed320 z = WideArithmetic.GetSignedRatioWith64FractionBits(
            WideRationalBasis3d.GetComposedScaledCoordinateNumerator(
                outerPoint.Z,
                outerScale.Z,
                basis.Xz,
                basis.Yz,
                basis.Zz,
                basis.Denominator,
                innerOffset.Z,
                innerScale.Z,
                innerDisplacement),
            denominator);
        return new ExactMassPoint3D(x, y, z);
    }

    internal static ExactMassPoint2D CreatePoint(Vector2d point) =>
        new(
            WideArithmetic.MultiplySigned192(Signed192.Raw(point.X), One),
            WideArithmetic.MultiplySigned192(Signed192.Raw(point.Y), One));

    internal static ExactMassPoint2D CreatePoint(
        Vector2d outerPoint,
        Vector2d outerScale,
        Vector2d innerOffset,
        Vector2d innerScale,
        Vector2d innerDisplacement,
        Fixed64 innerRotation)
    {
        Fixed64 cosine = FixedMath.Cos(innerRotation);
        Fixed64 sine = FixedMath.Sin(innerRotation);
        Signed320 rotatedX = WideArithmetic.SubtractSigned320(
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(innerDisplacement.X),
                Signed192.Raw(cosine)),
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(innerDisplacement.Y),
                Signed192.Raw(sine)));
        Signed320 rotatedY = WideArithmetic.AddSigned320(
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(innerDisplacement.X),
                Signed192.Raw(sine)),
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(innerDisplacement.Y),
                Signed192.Raw(cosine)));
        return new ExactMassPoint2D(
            WideArithmetic.AddSigned320(
                WideArithmetic.AddSigned320(
                    WideArithmetic.MultiplySigned192(
                        Signed192.Raw(outerPoint.X),
                        Signed192.Raw(outerScale.X)),
                    WideArithmetic.MultiplySigned192(
                        Signed192.Raw(innerOffset.X),
                        Signed192.Raw(innerScale.X))),
                rotatedX),
            WideArithmetic.AddSigned320(
                WideArithmetic.AddSigned320(
                    WideArithmetic.MultiplySigned192(
                        Signed192.Raw(outerPoint.Y),
                        Signed192.Raw(outerScale.Y)),
                    WideArithmetic.MultiplySigned192(
                        Signed192.Raw(innerOffset.Y),
                        Signed192.Raw(innerScale.Y))),
                rotatedY));
    }

    internal static bool TryGetPoint(
        ExactMassPoint3D point,
        out Vector3d result)
    {
        Signed576 denominator =
            Signed576.ExtendValue(Point3dDenominator);
        bool representable = Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(point.XNumerator),
                denominator,
                out Fixed64 x)
            & Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(point.YNumerator),
                denominator,
                out Fixed64 y)
            & Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(point.ZNumerator),
                denominator,
                out Fixed64 z);
        result = representable
            ? new Vector3d(x, y, z)
            : default;
        return representable;
    }

    internal static bool TryGetPoint(
        ExactMassPoint2D point,
        out Vector2d result)
    {
        Signed576 denominator =
            Signed576.ExtendValue(Signed320.ExtendValue(One));
        bool representable = Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(point.XNumerator),
                denominator,
                out Fixed64 x)
            & Fixed64.TryGetSignedRawRatio(
                Signed576.ExtendValue(point.YNumerator),
                denominator,
                out Fixed64 y);
        result = representable
            ? new Vector2d(x, y)
            : default;
        return representable;
    }

    internal static bool TryGetWeightedAverage(
        ReadOnlySpan<ExactMassPoint3D> points,
        ReadOnlySpan<ExactMassWeight> weights,
        out Vector3d average)
    {
        ValidateWeightedInputs(points.Length, weights.Length);
        Signed576 totalWeight = default;
        Signed576 x = default;
        Signed576 y = default;
        Signed576 z = default;
        for (int i = 0; i < points.Length; i++)
        {
            Signed320 weight = weights[i].Numerator;
            totalWeight = WideArithmetic.AddSigned576(
                totalWeight,
                Signed576.ExtendValue(weight));
            x = WideArithmetic.AddSigned576(
                x,
                WideArithmetic.MultiplySigned320(
                    points[i].XNumerator,
                    weight));
            y = WideArithmetic.AddSigned576(
                y,
                WideArithmetic.MultiplySigned320(
                    points[i].YNumerator,
                    weight));
            z = WideArithmetic.AddSigned576(
                z,
                WideArithmetic.MultiplySigned320(
                    points[i].ZNumerator,
                    weight));
        }

        if (totalWeight.Sign <= 0)
        {
            average = default;
            return false;
        }

        Signed576 denominator = WideArithmetic.MultiplySigned576(
            totalWeight,
            One,
            One);
        bool representable = Fixed64.TryGetSignedRawRatio(
                x,
                denominator,
                out Fixed64 resultX)
            & Fixed64.TryGetSignedRawRatio(
                y,
                denominator,
                out Fixed64 resultY)
            & Fixed64.TryGetSignedRawRatio(
                z,
                denominator,
                out Fixed64 resultZ);
        average = representable
            ? new Vector3d(resultX, resultY, resultZ)
            : default;
        return representable;
    }

    internal static bool TryGetWeightedAverage(
        ReadOnlySpan<ExactMassPoint2D> points,
        ReadOnlySpan<ExactMassWeight> weights,
        out Vector2d average)
    {
        ValidateWeightedInputs(points.Length, weights.Length);
        Signed576 totalWeight = default;
        Signed576 x = default;
        Signed576 y = default;
        for (int i = 0; i < points.Length; i++)
        {
            Signed320 weight = weights[i].Numerator;
            totalWeight = WideArithmetic.AddSigned576(
                totalWeight,
                Signed576.ExtendValue(weight));
            x = WideArithmetic.AddSigned576(
                x,
                WideArithmetic.MultiplySigned320(
                    points[i].XNumerator,
                    weight));
            y = WideArithmetic.AddSigned576(
                y,
                WideArithmetic.MultiplySigned320(
                    points[i].YNumerator,
                    weight));
        }

        if (totalWeight.Sign <= 0)
        {
            average = default;
            return false;
        }

        Signed576 denominator = WideArithmetic.MultiplySigned576(
            totalWeight,
            One);
        bool representable = Fixed64.TryGetSignedRawRatio(
                x,
                denominator,
                out Fixed64 resultX)
            & Fixed64.TryGetSignedRawRatio(
                y,
                denominator,
                out Fixed64 resultY);
        average = representable
            ? new Vector2d(resultX, resultY)
            : default;
        return representable;
    }

    internal static bool TryAddParallelAxisTensor(
        ExactMassPoint3D point,
        Fixed3x3 centerTensor,
        Fixed64 mass,
        Vector3d referencePoint,
        out Fixed3x3 tensor)
    {
        if (mass < Fixed64.Zero)
        {
            tensor = default;
            return false;
        }
        if (mass == Fixed64.Zero)
        {
            tensor = centerTensor;
            return true;
        }

        Signed320 dx = WideArithmetic.SubtractSigned320(
            point.XNumerator,
            ToMassCoordinate(referencePoint.X));
        Signed320 dy = WideArithmetic.SubtractSigned320(
            point.YNumerator,
            ToMassCoordinate(referencePoint.Y));
        Signed320 dz = WideArithmetic.SubtractSigned320(
            point.ZNumerator,
            ToMassCoordinate(referencePoint.Z));
        if (dx.IsZero && dy.IsZero && dz.IsZero)
        {
            tensor = centerTensor;
            return true;
        }
        Signed576 dxSquared = WideArithmetic.MultiplySigned320(dx, dx);
        Signed576 dySquared = WideArithmetic.MultiplySigned320(dy, dy);
        Signed576 dzSquared = WideArithmetic.MultiplySigned320(dz, dz);
        bool representable = TryGetParallelAxisValue(
                WideArithmetic.AddSigned576(dySquared, dzSquared),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 xx)
            & TryGetParallelAxisValue(
                WideArithmetic.AddSigned576(dxSquared, dzSquared),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 yy)
            & TryGetParallelAxisValue(
                WideArithmetic.AddSigned576(dxSquared, dySquared),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 zz)
            & TryGetParallelAxisValue(
                WideArithmetic.MultiplySigned320(dx, dy),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 xy)
            & TryGetParallelAxisValue(
                WideArithmetic.MultiplySigned320(dx, dz),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 xz)
            & TryGetParallelAxisValue(
                WideArithmetic.MultiplySigned320(dy, dz),
                mass,
                ParallelAxis3dDenominator,
                out Fixed64 yz);
        if (!representable)
        {
            tensor = default;
            return false;
        }

        representable = Fixed64.TryAdd(centerTensor.M11, xx, out Fixed64 m11)
            & Fixed64.TrySubtract(centerTensor.M12, xy, out Fixed64 m12)
            & Fixed64.TrySubtract(centerTensor.M13, xz, out Fixed64 m13)
            & Fixed64.TrySubtract(centerTensor.M21, xy, out Fixed64 m21)
            & Fixed64.TryAdd(centerTensor.M22, yy, out Fixed64 m22)
            & Fixed64.TrySubtract(centerTensor.M23, yz, out Fixed64 m23)
            & Fixed64.TrySubtract(centerTensor.M31, xz, out Fixed64 m31)
            & Fixed64.TrySubtract(centerTensor.M32, yz, out Fixed64 m32)
            & Fixed64.TryAdd(centerTensor.M33, zz, out Fixed64 m33);
        tensor = representable
            ? new Fixed3x3(
                m11, m12, m13,
                m21, m22, m23,
                m31, m32, m33)
            : default;
        return representable;
    }

    internal static bool TryAddParallelAxisMoment(
        ExactMassPoint2D point,
        Fixed64 centerMoment,
        Fixed64 mass,
        Vector2d referencePoint,
        out Fixed64 moment)
    {
        if (mass < Fixed64.Zero)
        {
            moment = default;
            return false;
        }
        if (mass == Fixed64.Zero)
        {
            moment = centerMoment;
            return true;
        }

        Signed320 dx = WideArithmetic.SubtractSigned320(
            point.XNumerator,
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(referencePoint.X),
                One));
        Signed320 dy = WideArithmetic.SubtractSigned320(
            point.YNumerator,
            WideArithmetic.MultiplySigned192(
                Signed192.Raw(referencePoint.Y),
                One));
        if (dx.IsZero && dy.IsZero)
        {
            moment = centerMoment;
            return true;
        }
        Signed576 squaredDistance = WideArithmetic.AddSigned576(
            WideArithmetic.MultiplySigned320(dx, dx),
            WideArithmetic.MultiplySigned320(dy, dy));
        if (!TryGetParallelAxisValue(
                squaredDistance,
                mass,
                ParallelAxis2dDenominator,
                out Fixed64 shift))
        {
            moment = default;
            return false;
        }

        return Fixed64.TryAdd(centerMoment, shift, out moment);
    }

    private static ExactMassWeight CreateWeightCore(
        Fixed64 first,
        Fixed64 second,
        Fixed64 third,
        Fixed64 fourth)
    {
        Signed576 product = WideArithmetic.MultiplySigned576(
            Signed576.ExtendValue(
                Signed320.ExtendValue(Signed192.Raw(first))),
            Signed192.Raw(second),
            Signed192.Raw(third),
            Signed192.Raw(fourth));
        return new ExactMassWeight(Signed320.NarrowValue(
            WideArithmetic.MultiplySigned576(product, WeightFactor)));
    }

    private static bool TryGetParallelAxisValue(
        Signed576 squaredValue,
        Fixed64 mass,
        Signed576 denominator,
        out Fixed64 value) =>
        Fixed64.TryGetSignedRawRatio(
            WideArithmetic.MultiplySigned576(
                squaredValue,
                Signed192.Raw(mass)),
            denominator,
            out value);

    // Mass points have 96 fractional bits. Two Q32.32 products need at most
    // 129 signed bits for their sum, leaving room for the 32-bit shift.
    private static Signed320 ComposeAxis(Fixed64 outer, Fixed64 outerScale, Fixed64 inner, Fixed64 innerScale) =>
        Signed320.ExtendValue(WideArithmetic.ShiftLeftSigned192By32(
            WideArithmetic.AddSigned192(
                Fixed64.GetExactRawProduct(outer, outerScale),
                Fixed64.GetExactRawProduct(inner, innerScale))));

    private static Signed320 ToMassCoordinate(Fixed64 value) =>
        Signed320.ExtendValue(WideArithmetic.ShiftLeftSigned192By32(
            WideArithmetic.ShiftLeftSigned192By32(Signed192.Raw(value))));

    private static Signed576 PowerOfOne(int exponent)
    {
        Signed576 result = Signed576.ExtendValue(
            Signed320.ExtendValue(Signed192.Signed(1)));
        for (int i = 0; i < exponent; i++)
            result = WideArithmetic.MultiplySigned576(result, One);
        return result;
    }

    private static void EnsureNonNegative(
        Fixed64 value,
        string parameterName)
    {
        if (value < Fixed64.Zero)
        {
            throw new ArgumentOutOfRangeException(
                parameterName,
                "Mass-property weight factors cannot be negative.");
        }
    }

    private static void ValidateWeightedInputs(
        int pointCount,
        int weightCount)
    {
        if (pointCount != weightCount)
        {
            throw new ArgumentException(
                "Mass points and weights must have the same length.",
                "weights");
        }
    }
}
