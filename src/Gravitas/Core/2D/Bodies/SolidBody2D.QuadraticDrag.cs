//=======================================================================
// SolidBody2D.QuadraticDrag.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;

namespace Gravitas;

/// <content>Configures and applies mass-dependent planar linear drag.</content>
public sealed partial class SolidBody2D
{
    private LinearDragMode _linearDragMode;
    private Fixed64 _quadraticDragCoefficient;
    private Fixed64 _quadraticDragReferenceDepth;

    /// <summary>Gets or sets the planar linear drag law. Defaults to empirical decay.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The assigned mode is unsupported.</exception>
    /// <remarks>Applies to the next unprepared frame in pure and mixed worlds. Assignment does not wake the body.</remarks>
    public LinearDragMode LinearDragMode
    {
        get => _linearDragMode;
        set
        {
            QuadraticDragMath.ValidateMode(value, nameof(value));
            _linearDragMode = value;
        }
    }

    /// <summary>Gets or sets the dimensionless planar quadratic drag coefficient. Zero disables that term.</summary>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 QuadraticDragCoefficient
    {
        get => _quadraticDragCoefficient;
        set => _quadraticDragCoefficient = PhysicsEnvironment.ValidateDissipationCoefficient(value, nameof(value));
    }

    /// <summary>Gets or sets the authored out-of-plane depth in world units for quadratic drag. Defaults to zero.</summary>
    /// <remarks>Projected planar width times this depth defines frontal area. A zero depth disables the quadratic term.</remarks>
    /// <exception cref="ArgumentOutOfRangeException">The assigned value is negative.</exception>
    public Fixed64 QuadraticDragReferenceDepth
    {
        get => _quadraticDragReferenceDepth;
        set => _quadraticDragReferenceDepth = ValidateQuadraticDragDepth(value, nameof(value));
    }

    private static Fixed64 ValidateQuadraticDragDepth(Fixed64 depth, string parameterName)
    {
        if (depth < Fixed64.Zero)
            throw new ArgumentOutOfRangeException(parameterName, depth, "Quadratic drag reference depth must be nonnegative.");
        return depth;
    }

    private bool HasLinearDrag => _linearDragMode == LinearDragMode.Empirical
        ? _linearDragCoefficient != Fixed64.Zero
        : _quadraticDragCoefficient != Fixed64.Zero && _quadraticDragReferenceDepth != Fixed64.Zero;

    private Vector2d ApplyQuadraticDrag(Vector2d velocity, ExactMassWeight width, Fixed64 density, Fixed64 step)
    {
        Signed192 x = Signed192.Raw(velocity.X);
        Signed192 y = Signed192.Raw(velocity.Y);
        Signed192 speed = WideArithmetic.GetFloorSquareRoot(WideArithmetic.AddProducts(x, x, y, y), out _);
        Signed192 tuning = GetDragFactors(_quadraticDragCoefficient, density, step);
        Signed192 speedAndDepth = Signed192.NarrowValue(WideArithmetic.MultiplySigned192(
            speed, Signed192.Raw(_quadraticDragReferenceDepth)));
        Signed576 gain = WideArithmetic.MultiplySigned576(
            WideArithmetic.MultiplySigned320(width.Numerator, tuning), speedAndDepth);

        // Width carries a factor of six at Q128. Five Q32 factors give
        // Q288, so 2m at the same scale is 12 times raw mass shifted by 256.
        Signed576 mass = WideArithmetic.MultiplySigned320(new Signed320(12, 0, 0, 0, 0), Signed192.Raw(_mass));
        Signed576 denominator = WideArithmetic.AddSigned576(mass, gain);
        return new Vector2d(
            QuadraticDragMath.RetainComponent(WideArithmetic.MultiplySigned576(mass, velocity.X.m_rawValue), denominator),
            QuadraticDragMath.RetainComponent(WideArithmetic.MultiplySigned576(mass, velocity.Y.m_rawValue), denominator));
    }
}
