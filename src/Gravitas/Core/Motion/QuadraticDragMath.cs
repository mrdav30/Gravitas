//=======================================================================
// QuadraticDragMath.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;

namespace Gravitas;

internal static class QuadraticDragMath
{
    internal static void ValidateMode(LinearDragMode mode, string parameterName)
    {
        if (mode > LinearDragMode.Quadratic)
            throw new ArgumentOutOfRangeException(parameterName, mode, "Unsupported linear drag mode.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static Fixed64 RetainComponent(Signed576 numerator, Signed576 denominator)
    {
        // The numerator is raw component times the scaled mass. The
        // positive denominator is at least that mass, so the quotient fits.
        _ = Fixed64.TryGetSignedRawRatio(numerator, denominator, out Fixed64 result);
        return result;
    }
}
