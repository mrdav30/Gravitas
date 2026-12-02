//=======================================================================
// PhysicsSweepCompound3DRequest.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;

namespace Gravitas.Queries;

/// <summary>
/// Describes one registered compound-source sweep in a batched query call.
/// </summary>
public readonly struct PhysicsSweepCompound3DRequest
{
    /// <summary>
    /// Creates a registered compound-source sweep request.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <remarks>The request retains the source reference. The batch validates it when processing this request. A default-initialized request has a null source.</remarks>
    public PhysicsSweepCompound3DRequest(
        LSCompoundCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        Source = source;
        Displacement = displacement;
        LayerMask = layerMask;
        ExcludedCollider = excludedCollider;
        IncludeTriggers = includeTriggers;
    }

    /// <summary>
    /// Gets the registered compound collider swept from its current transform.
    /// </summary>
    public LSCompoundCollider Source { get; }

    /// <summary>
    /// Gets the world-space sweep displacement.
    /// </summary>
    public Vector3d Displacement { get; }

    /// <summary>
    /// Gets the included physics layers.
    /// </summary>
    /// <value>A set bit includes that layer. The default-initialized mask includes no layers.</value>
    public PhysicsLayerMask LayerMask { get; }

    /// <summary>
    /// Gets the collider omitted from candidate results, if any.
    /// </summary>
    public LSCollider? ExcludedCollider { get; }

    /// <summary>
    /// Gets whether trigger colliders are included.
    /// </summary>
    public bool IncludeTriggers { get; }
}
