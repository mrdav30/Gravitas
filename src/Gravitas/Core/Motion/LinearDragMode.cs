//=======================================================================
// LinearDragMode.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas;

/// <summary>Selects the translational drag law for a physics body.</summary>
public enum LinearDragMode : byte
{
    /// <summary>Applies the existing mass-independent velocity decay.</summary>
    Empirical,

    /// <summary>Applies still-air drag proportional to speed squared and divided by body mass.</summary>
    Quadratic
}
