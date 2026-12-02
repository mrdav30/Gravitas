//=======================================================================
// RagdollJointDefinition3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.Constraints;

/// <summary>
/// Authored joint entry for a deterministic 3D ragdoll articulation.
/// </summary>
public readonly struct RagdollJointDefinition3D
{
    /// <summary>
    /// Creates a ragdoll joint definition with unrestricted limits, no motor, and adjacent self-collision suppression.
    /// </summary>
    /// <param name="linkAId">Authored identity of the link at the corresponding joint endpoint.</param>
    /// <param name="linkBId">Authored identity of the link at the corresponding joint endpoint.</param>
    /// <param name="type">Constraint kind for this joint.</param>
    /// <param name="localFrameA">Joint frame expressed in the corresponding body's local coordinates.</param>
    /// <param name="localFrameB">Joint frame expressed in the corresponding body's local coordinates.</param>
    public RagdollJointDefinition3D(
        int linkAId,
        int linkBId,
        JointType3D type,
        FixedTransform localFrameA,
        FixedTransform localFrameB)
        : this(
            linkAId,
            linkBId,
            type,
            localFrameA,
            localFrameB,
            JointLimit3D.Unrestricted,
            JointMotor3D.Disabled,
            JointCollisionPolicy.SuppressLinked)
    {
    }

    /// <summary>
    /// Creates a ragdoll joint definition.
    /// </summary>
    /// <param name="linkAId">Authored identity of the link at the corresponding joint endpoint.</param>
    /// <param name="linkBId">Authored identity of the link at the corresponding joint endpoint.</param>
    /// <param name="type">Constraint kind for this joint.</param>
    /// <param name="localFrameA">Joint frame expressed in the corresponding body's local coordinates.</param>
    /// <param name="localFrameB">Joint frame expressed in the corresponding body's local coordinates.</param>
    /// <param name="limits">Travel or angular restrictions for the selected joint type.</param>
    /// <param name="motor">Motor target, drive gains and impulse limit applied to this joint.</param>
    /// <param name="collisionPolicy">Whether contact between the linked bodies is suppressed.</param>
    public RagdollJointDefinition3D(
        int linkAId,
        int linkBId,
        JointType3D type,
        FixedTransform localFrameA,
        FixedTransform localFrameB,
        JointLimit3D limits,
        JointMotor3D motor,
        JointCollisionPolicy collisionPolicy)
    {
        LinkAId = linkAId;
        LinkBId = linkBId;
        Type = type;
        LocalFrameA = localFrameA;
        LocalFrameB = localFrameB;
        Limits = limits;
        Motor = motor;
        CollisionPolicy = collisionPolicy;
    }

    /// <summary>
    /// Gets the first authored link ID.
    /// </summary>
    public int LinkAId { get; }

    /// <summary>
    /// Gets the second authored link ID.
    /// </summary>
    public int LinkBId { get; }

    /// <summary>
    /// Gets the joint type.
    /// </summary>
    public JointType3D Type { get; }

    /// <summary>
    /// Gets the local frame for the first link.
    /// </summary>
    public FixedTransform LocalFrameA { get; }

    /// <summary>
    /// Gets the local frame for the second link.
    /// </summary>
    public FixedTransform LocalFrameB { get; }

    /// <summary>
    /// Gets optional angular limit data.
    /// </summary>
    public JointLimit3D Limits { get; }

    /// <summary>
    /// Gets optional angular motor data.
    /// </summary>
    public JointMotor3D Motor { get; }

    /// <summary>
    /// Gets physical collision filtering behavior for the linked colliders.
    /// </summary>
    public JointCollisionPolicy CollisionPolicy { get; }
}
