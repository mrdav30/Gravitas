//=======================================================================
// RagdollDefinition2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Constraints;

/// <summary>
/// Authored deterministic pure 2D ragdoll articulation definition.
/// </summary>
public sealed class RagdollDefinition2D
{
    /// <summary>
    /// Creates a pure 2D ragdoll definition.
    /// </summary>
    /// <param name="links">Array of authored links retained by reference.</param>
    /// <param name="joints">Array of authored joints retained by reference.</param>
    /// <param name="selfCollisionPolicy">Collision suppression policy for the articulation.</param>
    public RagdollDefinition2D(
        RagdollLinkDefinition2D[] links,
        RagdollJointDefinition2D[] joints,
        RagdollSelfCollisionPolicy selfCollisionPolicy = RagdollSelfCollisionPolicy.SuppressAdjacentLinks)
    {
        Links = links;
        Joints = joints;
        SelfCollisionPolicy = selfCollisionPolicy;
    }

    /// <summary>
    /// Gets authored ragdoll links.
    /// </summary>
    /// <value>Live array retained from construction. Editing entries changes the definition used for subsequent registrations.</value>
    public RagdollLinkDefinition2D[] Links { get; }

    /// <summary>
    /// Gets authored ragdoll joints.
    /// </summary>
    /// <value>Live array retained from construction. Editing entries changes the definition used for subsequent registrations.</value>
    public RagdollJointDefinition2D[] Joints { get; }

    /// <summary>
    /// Gets ragdoll-internal collision filtering behavior.
    /// </summary>
    public RagdollSelfCollisionPolicy SelfCollisionPolicy { get; }
}
