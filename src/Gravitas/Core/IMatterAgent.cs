//=======================================================================
// IMatterAgent.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas;

/// <summary>
/// Defines the host-owned object boundary Gravitas needs to bind matter into a simulation context.
/// </summary>
public interface IMatterAgent
{
    /// <summary>
    /// Gets the explicit Gravitas runtime context this agent belongs to.
    /// </summary>
    /// <value>World that owns this agent's body, colliders and runtime services. Coupled objects must belong to the same context.</value>
    GravitasWorldContext Context { get; }

    /// <summary>
    /// Gets the world transform used for collider and visual positioning.
    /// </summary>
    /// <value>The host-owned transform read for collider placement and used to publish presentation poses.</value>
    FixedTransform Transform { get; }

    /// <summary>
    /// Gets whether this agent is the top-level collider owner in its host hierarchy.
    /// </summary>
    bool IsParent { get; }

    /// <summary>
    /// Gets whether the agent is currently interacting with another agent.
    /// </summary>
    bool IsInteracting { get; }
}
