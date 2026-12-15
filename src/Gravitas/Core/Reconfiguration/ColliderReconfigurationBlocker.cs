//=======================================================================
// ColliderReconfigurationBlocker.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;
using Gravitas.Diagnostics;

namespace Gravitas;

/// <summary>Identifies the registered root that blocked a posture change or compound append.</summary>
public readonly struct ColliderReconfigurationBlocker
{
    internal ColliderReconfigurationBlocker(LSCollider collider) => Collider3D = collider;

    internal ColliderReconfigurationBlocker(LSCollider2D collider) => Collider2D = collider;

    /// <summary>The blocker's dimension, or <see cref="GravitasColliderDimension.None"/> when no blocker was reported.</summary>
    public GravitasColliderDimension Dimension => Collider3D != null
        ? GravitasColliderDimension.ThreeD
        : Collider2D != null ? GravitasColliderDimension.TwoD : GravitasColliderDimension.None;

    /// <summary>The registered 3D root collider, when the blocker is spatial.</summary>
    public LSCollider? Collider3D { get; }

    /// <summary>The registered 2D root collider, when the blocker is planar.</summary>
    public LSCollider2D? Collider2D { get; }
}
