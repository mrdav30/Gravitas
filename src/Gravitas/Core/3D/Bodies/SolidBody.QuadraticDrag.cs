//=======================================================================
// SolidBody.QuadraticDrag.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;

namespace Gravitas;

/// <content>Configures and applies mass-dependent spatial linear drag.</content>
public partial class SolidBody
{
    private LinearDragMode _linearDragMode;
    private Fixed64 _quadraticDragCoefficient;

    /// <summary>Gets or sets the spatial linear drag law. Defaults to empirical decay.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The assigned mode is unsupported.</exception>
    /// <remarks>The next unprepared motion frame reads the setting. Assignment does not wake the body.</remarks>
    public LinearDragMode LinearDragMode
    {
        get => _linearDragMode;
        set
        {
            ValidateLinearDragMode(value, nameof(value));
            _linearDragMode = value;
        }
    }

    /// <summary>Gets or sets the dimensionless coefficient for quadratic linear drag. Zero disables that term.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    /// <remarks>The next unprepared motion frame reads the setting. Assignment does not wake the body.</remarks>
    public Fixed64 QuadraticDragCoefficient
    {
        get => _quadraticDragCoefficient;
        set => _quadraticDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    private static void ValidateLinearDragMode(LinearDragMode mode, string parameterName)
    {
        if (mode > LinearDragMode.Quadratic)
            throw new ArgumentOutOfRangeException(parameterName, mode, "Unsupported spatial linear drag mode.");
    }

    private Vector3d ApplyQuadraticDrag(Vector3d velocity, Vector3d previousVelocity, Fixed64 density, Fixed64 step)
    {
        if (_quadraticDragCoefficient == Fixed64.Zero || density == Fixed64.Zero || velocity == Vector3d.Zero)
            return velocity;

        Vector3d direction = velocity == previousVelocity ? _linearDirection : velocity.Normalized;
        Signed192 area = Collider.GetQuadraticDragArea(direction);
        if (area.Sign <= 0)
            return velocity;

        Signed192 x = Signed192.Raw(velocity.X);
        Signed192 y = Signed192.Raw(velocity.Y);
        Signed192 z = Signed192.Raw(velocity.Z);
        // The Q32.32 speed can exceed Fixed64 before the motion caps. Its
        // nonnegative raw root still fits in an unsigned word.
        Signed192 speed = WideArithmetic.GetFloorSquareRoot(WideArithmetic.AddProducts(x, x, y, y, z, z), out _);
        Signed192 tuningAndStep = Signed192.NarrowValue(WideArithmetic.MultiplySigned192(
            Fixed64.GetExactRawProduct(density, _quadraticDragCoefficient), Signed192.Raw(step)));
        Signed320 areaAndSpeed = WideArithmetic.MultiplySigned192(area, speed);
        Signed576 gain = WideArithmetic.MultiplySigned320(areaAndSpeed, tuningAndStep);

        // v' = v * 2m / (2m + density * Cd * area * speed * step).
        // The five drag factors are Q160, so put the raw mass at bit 129.
        // CanTranslate admits only positive mass. Division rounds each velocity
        // component once, even when a scalar retention would round to zero.
        ulong massRaw = (ulong)_mass.m_rawValue;
        var massTerm = new Signed320(0, 0, massRaw << 1, 0, 0);
        Signed576 denominator = WideArithmetic.AddSigned576(gain, Signed576.ExtendValue(massTerm));
        return new Vector3d(
            ScaleByQuadraticRetention(x, massTerm, denominator),
            ScaleByQuadraticRetention(y, massTerm, denominator),
            ScaleByQuadraticRetention(z, massTerm, denominator));
    }

    private static Fixed64 ScaleByQuadraticRetention(Signed192 component, Signed320 massTerm, Signed576 denominator)
    {
        // The positive denominator is at least massTerm, so the result fits.
        _ = Fixed64.TryGetSignedRawRatio(WideArithmetic.MultiplySigned320(massTerm, component), denominator,
            out Fixed64 result);
        return result;
    }
}
