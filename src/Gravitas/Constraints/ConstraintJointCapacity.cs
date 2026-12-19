//=======================================================================
// ConstraintJointCapacity.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using SwiftCollections.Utility;

namespace Gravitas.Constraints;

/// <summary>Grows the joint table and endpoint index under the same ID limit.</summary>
internal static class ConstraintJointCapacity
{
    // Largest power of two representable as a positive int array length.
    private const int Maximum = 1 << 30;

    internal static int LastId(int peak, int count)
    {
        if ((long)peak + count >= Maximum)
            throw new OverflowException("Joint storage exceeds its maximum capacity.");

        return peak + count;
    }

    internal static void EnsureCanStore<T>(ref T[] storage, int jointId)
    {
        if ((uint)jointId < (uint)storage.Length)
            return;
        if ((uint)jointId >= Maximum)
            throw new OverflowException("Joint storage exceeds its maximum capacity.");

        // SwiftHashTools returns a sentinel for exactly Maximum. This is a
        // valid array length for the last supported ID.
        Array.Resize(ref storage, Math.Min(Maximum, SwiftHashTools.NextPowerOfTwo(jointId + 1)));
    }
}
