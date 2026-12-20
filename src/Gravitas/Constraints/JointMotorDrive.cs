//=======================================================================
// JointMotorDrive.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.Constraints;

internal static class JointMotorDrive
{
    // Solve (1 + damping) * v_next = -strength * error. The row already
    // cancels current velocity. Feeding it back again reverses the drive.
    internal static Fixed64 Bias(Fixed64 error, Fixed64 strength, Fixed64 damping)
    {
        // Keep both sides in Q64.64 until division, even at maximum gain.
        var divisor = WideArithmetic.AddSigned192(Signed192.Raw(Fixed64.One), Signed192.Raw(damping));
        return Fixed64.GetSignedRatio(
            Fixed64.GetExactRawProduct(error, strength),
            WideArithmetic.ShiftLeftSigned192By32(divisor));
    }
}
