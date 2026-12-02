//=======================================================================
// Physics2DHit.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;

namespace Gravitas.Queries;

/// <summary>
/// Result from a pure 2D query.
/// </summary>
public readonly struct Physics2DHit
{
    /// <summary>
    /// Creates a 2D query hit from a world-space surface witness.
    /// </summary>
    /// <param name="collider">Collider associated with this hit.</param>
    /// <param name="point">Point in world coordinates.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    /// <param name="distance">Distance in world units.</param>
    public Physics2DHit(LSCollider2D collider, Vector2d point, Vector2d normal, Fixed64 distance)
        : this(
            collider,
            ContactAnchor2D.FromWorldPoint(point),
            normal,
            distance)
    {
    }

    /// <summary>
    /// Creates a 2D query hit with a rigid-frame surface witness.
    /// </summary>
    /// <param name="collider">Collider associated with this hit.</param>
    /// <param name="anchor">Frame-relative surface witness.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    /// <param name="distance">Distance in world units.</param>
    public Physics2DHit(
        LSCollider2D collider,
        ContactAnchor2D anchor,
        Vector2d normal,
        Fixed64 distance)
    {
        Collider = collider;
        Body = collider.Body;
        Anchor = anchor;
        Normal = normal;
        Distance = distance;
    }

    /// <summary>
    /// Gets the collider reported by the query.
    /// </summary>
    public LSCollider2D Collider { get; }

    /// <summary>
    /// Gets the collider's body, or <see langword="null"/> for a bodyless collider.
    /// </summary>
    public SolidBody2D? Body { get; }

    /// <summary>
    /// Gets the rigid-frame query witness.
    /// </summary>
    public ContactAnchor2D Anchor { get; }

    /// <summary>
    /// Gets the materialized world-space query witness.
    /// </summary>
    /// <remarks>
    /// A contained-start ray reports its start point at zero distance. That point
    /// may lie inside the target rather than on its surface.
    /// </remarks>
    /// <exception cref="InvalidOperationException">
    /// The conceptual witness lies outside the representable coordinate range.
    /// </exception>
    public Vector2d Point
    {
        get
        {
            if (TryGetPoint(out Vector2d point))
                return point;

            throw new InvalidOperationException(
                "Point is outside the representable coordinate range. Use TryGetPoint.");
        }
    }

    /// <summary>
    /// Attempts to materialize the world-space query witness without saturation.
    /// </summary>
    /// <param name="point">World-space point, usable only when the method returns true.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetPoint(out Vector2d point) => Anchor.TryGetWorldPoint(out point);

    /// <summary>
    /// Gets the world-space surface normal.
    /// </summary>
    /// <remarks>
    /// For a contained-start ray, this is the target's outward geometric
    /// separation normal, independent of ray direction.
    /// </remarks>
    public Vector2d Normal { get; }

    /// <summary>
    /// Gets the query-specific distance used to rank this hit.
    /// </summary>
    /// <remarks>
    /// Rays and sweeps report query travel. Overlaps rank by surface distance,
    /// clamped to zero for containment, rather than origin-to-witness distance.
    /// </remarks>
    /// <value>World units measured by the producing query. An initial overlap can have distance zero and a distinct surface witness.</value>
    public Fixed64 Distance { get; }
}
