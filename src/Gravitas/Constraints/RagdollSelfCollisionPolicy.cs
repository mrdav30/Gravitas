//=======================================================================
// RagdollSelfCollisionPolicy.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Constraints;

/// <summary>
/// Controls physical collision filtering inside one ragdoll articulation.
/// </summary>
public enum RagdollSelfCollisionPolicy : byte
{
    /// <summary>
    /// Uses each authored joint policy. The default suppresses directly jointed links.
    /// </summary>
    SuppressAdjacentLinks = 0,

    /// <summary>
    /// Initially sets every owned joint to Collide. Other owners can still suppress a pair.
    /// </summary>
    CollideAllLinks = 1,

    /// <summary>
    /// Suppresses collision between every pair of links in the ragdoll.
    /// </summary>
    SuppressAllLinks = 2
}
