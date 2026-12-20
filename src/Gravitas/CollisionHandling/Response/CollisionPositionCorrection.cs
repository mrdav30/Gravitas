//=======================================================================
// CollisionPositionCorrection.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Diagnostics;
using FixedMathSharp;
using FixedMathSharp.Geometry;

namespace Gravitas.CollisionHandling;

/// <summary>Distributes bounded normal repair over the available translation axes.</summary>
internal static class CollisionPositionCorrection
{
    internal static void GetCorrections(
        Fixed64 depth, Vector3d normal,
        Fixed64 inverseMassA, Vector3d axisA,
        Fixed64 inverseMassB, Vector3d axisB,
        out Vector3d correctionA, out Vector3d correctionB, bool mixed = false)
    {
        if (axisA == Vector3d.Zero) inverseMassA = Fixed64.Zero;
        if (axisB == Vector3d.Zero) inverseMassB = Fixed64.Zero;
        if (inverseMassA == Fixed64.Zero && inverseMassB == Fixed64.Zero)
        {
            correctionA = correctionB = default;
            return;
        }

        if ((inverseMassA != Fixed64.Zero && axisA != normal)
            || (inverseMassB != Fixed64.Zero && axisB != normal))
        {
            Signed192 denominator = GetProjectedDenominator(axisA, inverseMassA, axisB, inverseMassB);
            correctionA = Project(-depth, inverseMassA, axisA, denominator);
            correctionB = Project(depth, inverseMassB, axisB, denominator);
            return;
        }

        // Preserve the original rounding order for ordinary contacts.
        if (mixed) inverseMassB *= normal.ToVector2d().MagnitudeSquared;
        if (TryGetCompactScale(depth, inverseMassA, inverseMassB, out Fixed64 scale))
        {
            if (mixed)
            {
                correctionA = -normal * (scale * inverseMassA);
                correctionB = normal * (scale * inverseMassB);
                return;
            }
            Vector3d correction = normal * scale;
            correctionA = -correction * inverseMassA;
            correctionB = correction * inverseMassB;
            return;
        }
        correctionA = -normal * GetWeightedDistance(depth, inverseMassA, inverseMassA, inverseMassB);
        correctionB = normal * GetWeightedDistance(depth, inverseMassB, inverseMassA, inverseMassB);
    }

    // With projected normals a_i and inverse masses w_i, the displacements
    // ±depth w_i a_i / sum(w_i |a_i|²) restore the requested normal depth.
    // Keep the shared divisor at least max(w_i |a_i|) so a grazing contact
    // cannot move either endpoint farther than depth. Compare squares first.
    private static Signed192 GetProjectedDenominator(
        Vector3d axisA, Fixed64 inverseMassA, Vector3d axisB, Fixed64 inverseMassB)
    {
        Signed192 weightA = GetWeight(axisA, inverseMassA, out Signed320 limitA);
        Signed192 weightB = GetWeight(axisB, inverseMassB, out Signed320 limitB);
        Signed192 sum = WideArithmetic.AddSigned192(weightA, weightB);
        Signed320 limit = WideArithmetic.CompareMagnitude(limitA, limitB) > 0 ? limitA : limitB;
        if (WideArithmetic.CompareMagnitude(WideArithmetic.MultiplySigned192(sum, sum), limit) >= 0)
            return sum;

        Signed192 floor = WideArithmetic.GetFloorSquareRoot(limit, out Signed192 remainder);
        return remainder.IsZero ? floor : WideArithmetic.AddSigned192(floor, Signed192.Signed(1));
    }

    private static Signed192 GetWeight(Vector3d axis, Fixed64 inverseMass, out Signed320 limit)
    {
        // Keep 96 fractional bits through mass weighting. A rounded square
        // could otherwise erase the only permitted component of the normal.
        Signed192 squared = Signed192.NarrowValue(WideGeometry.GetSquaredMagnitude(
            Signed192.Raw(axis.X), Signed192.Raw(axis.Y), Signed192.Raw(axis.Z), out _, out _, out _));
        Signed192 scaledMass = WideArithmetic.ShiftLeftSigned192By32(Signed192.Raw(inverseMass));
        limit = WideArithmetic.MultiplySigned192(squared, Signed192.NarrowValue(
            WideArithmetic.MultiplySigned192(scaledMass, scaledMass)));
        return Multiply(squared, inverseMass);
    }

    private static Vector3d Project(Fixed64 depth, Fixed64 inverseMass, Vector3d axis, Signed192 denominator)
    {
        // A Q32 depth and inverse mass each occupy at most 63 magnitude bits.
        // A unit component and the Q32 shift keep the product within Signed192.
        Signed192 scale = WideArithmetic.ShiftLeftSigned192By32(Fixed64.GetExactRawProduct(depth, inverseMass));
        return new Vector3d(Component(axis.X), Component(axis.Y), Component(axis.Z));

        Fixed64 Component(Fixed64 value)
        {
            bool fits = Fixed64.TryGetSignedRawRatio(Multiply(scale, value), denominator, out Fixed64 result);
            Debug.Assert(fits);
            return result;
        }
    }

    private static Signed192 Multiply(Signed192 value, Fixed64 factor) =>
        Signed192.NarrowValue(WideArithmetic.MultiplySigned192(value, Signed192.Raw(factor)));

    private static bool TryGetCompactScale(
        Fixed64 depth,
        Fixed64 inverseMassA,
        Fixed64 inverseMassB,
        out Fixed64 scale)
    {
        // Callers provide nonnegative inverse masses with a positive total.
        // Later mass multiplication must not amplify common-scale or normal rounding.
        if (!Fixed64.TryAdd(inverseMassA, inverseMassB, out Fixed64 totalInverseMass)
            || inverseMassA > Fixed64.One || inverseMassB > Fixed64.One
            || Fixed64.CompareProducts(depth, Fixed64.One, totalInverseMass, Fixed64.MaxValue) > 0)
        {
            scale = default;
            return false;
        }

        scale = depth / totalInverseMass;
        // Rounded common scales must also fit when multiplied back by mass.
        return Fixed64.CompareProducts(scale, totalInverseMass, Fixed64.MaxValue, Fixed64.One) <= 0;
    }

    private static Fixed64 GetWeightedDistance(
        Fixed64 depth,
        Fixed64 inverseMass,
        Fixed64 inverseMassA,
        Fixed64 inverseMassB)
    {
        // Callers select one of the two masses; these exact fractions need no wide division.
        if (inverseMass == Fixed64.Zero) return Fixed64.Zero;
        if (inverseMassA == Fixed64.Zero || inverseMassB == Fixed64.Zero) return depth;
        if (inverseMassA == inverseMassB) return depth * Fixed64.Half;

        // A nonnegative mass fraction cannot exceed one, so the weighted depth fits
        // even when the shared scale or the sum of inverse masses does not.
        bool fits = Fixed64.TryAdd(inverseMassA, inverseMassB, out Fixed64 totalInverseMass)
            ? Fixed64.TryMultiplyDivide(depth, inverseMass, totalInverseMass, out Fixed64 distance)
            : Fixed64.TryMultiplyDivideBySum(
                depth, inverseMass, Fixed64.One, Fixed64.One,
                inverseMassA, inverseMassB, Fixed64.Zero, Fixed64.Zero,
                out distance);
        Debug.Assert(fits);
        return distance;
    }
}
