//=======================================================================
// PhysicsSweepCircleAgainst3DRequest.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;

namespace Gravitas.Queries;

/// <summary>
/// Describes one mixed 2D swept-circle query against 3D colliders.
/// </summary>
public readonly struct PhysicsSweepCircleAgainst3DRequest
{
    /// <summary>
    /// Creates a mixed 2D circle-slab sweep against 3D colliders.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive world-space sweep radius. The query validates the effective source reach during execution.</param>
    /// <param name="slabCenterY">World-space Y coordinate of the embedded slab's center.</param>
    /// <param name="halfThickness">Distance in world units from the slab's center plane to either face.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="excludedCollider">Optional collider on the source side. Targets sharing its host agent or excluded by the mixed hierarchy are skipped.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    public PhysicsSweepCircleAgainst3DRequest(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness,
        PhysicsLayerMask layerMask,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        Start = start;
        End = end;
        Radius = radius;
        SlabCenterY = slabCenterY;
        HalfThickness = halfThickness;
        LayerMask = layerMask;
        ExcludedCollider = excludedCollider;
        IncludeTriggers = includeTriggers;
    }

    /// <summary>
    /// Creates a mixed 2D circle-slab sweep against all 3D physics layers.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive world-space sweep radius. The query validates the effective source reach during execution.</param>
    /// <param name="slabCenterY">World-space Y coordinate of the embedded slab's center.</param>
    /// <param name="halfThickness">Distance in world units from the slab's center plane to either face.</param>
    public PhysicsSweepCircleAgainst3DRequest(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        Fixed64 slabCenterY,
        Fixed64 halfThickness)
        : this(start, end, radius, slabCenterY, halfThickness, PhysicsLayerMask.All)
    {
    }

    /// <summary>
    /// Gets the circle center's start in the X/Z plane.
    /// </summary>
    public Vector2d Start { get; }

    /// <summary>
    /// Gets the circle center's end in the X/Z plane.
    /// </summary>
    public Vector2d End { get; }

    /// <summary>
    /// Gets the swept circle radius.
    /// </summary>
    public Fixed64 Radius { get; }

    /// <summary>
    /// Gets the world-space Y coordinate at the center of the embedded slab.
    /// </summary>
    public Fixed64 SlabCenterY { get; }

    /// <summary>
    /// Gets the slab half-thickness along the Y axis.
    /// </summary>
    public Fixed64 HalfThickness { get; }

    /// <summary>
    /// Gets the included 3D target layers.
    /// </summary>
    /// <value>A set bit includes that layer. The default-initialized mask includes no layers.</value>
    public PhysicsLayerMask LayerMask { get; }

    /// <summary>
    /// Gets the optional 2D source collider used for mixed-collision filtering.
    /// </summary>
    /// <value>Source-side collider for host and hierarchy exclusions, or null.</value>
    public LSCollider2D? ExcludedCollider { get; }

    /// <summary>
    /// Gets whether trigger targets are included.
    /// </summary>
    public bool IncludeTriggers { get; }
}
