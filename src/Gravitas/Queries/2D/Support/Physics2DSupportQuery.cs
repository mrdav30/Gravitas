//=======================================================================
// Physics2DSupportQuery.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;

namespace Gravitas.Queries;

/// <summary>Describes a downward circle probe for physical support of a registered 2D collider.</summary>
public readonly struct Physics2DSupportQuery
{
    /// <summary>Creates a support probe and normalizes its nonzero upward direction.</summary>
    /// <param name="source">Active registered collider whose physical collision filters apply to the probe.</param>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Positive probe radius in world units, at most 4,096.</param>
    /// <param name="up">Nonzero world-space direction opposite travel. The constructor normalizes it.</param>
    /// <param name="distance">Positive sweep distance in world units, opposite the up direction.</param>
    /// <param name="minimumNormalDot">Inclusive dot-product threshold between the support normal and up, greater than zero and at most one.</param>
    /// <param name="layers">Included support layers in addition to physical collision filters.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The radius is outside (0, 4,096], travel is nonpositive, up is zero, or the normal threshold is outside (0, 1].</exception>
    public Physics2DSupportQuery(LSCollider2D source, Vector2d center, Fixed64 radius,
        Vector2d up, Fixed64 distance, Fixed64 minimumNormalDot, PhysicsLayerMask layers)
        : this(source, center, radius, up, distance, minimumNormalDot, minimumNormalDot, layers)
    {
    }

    /// <summary>Prefers surfaces meeting a higher normal threshold before comparing distance.</summary>
    /// <param name="source">Active registered collider whose physical collision filters apply to the probe.</param>
    /// <param name="center">Center in world coordinates.</param>
    /// <param name="radius">Positive probe radius in world units, at most 4,096.</param>
    /// <param name="up">Nonzero world-space direction opposite travel. The constructor normalizes it.</param>
    /// <param name="distance">Positive sweep distance in world units, opposite the up direction.</param>
    /// <param name="minimumNormalDot">Inclusive dot-product threshold between the support normal and up, greater than zero and at most one.</param>
    /// <param name="preferredNormalDot">Inclusive preferred threshold from <paramref name="minimumNormalDot"/> through one.
    /// If no such surface exists, the nearest eligible surface wins.</param>
    /// <param name="layers">Included support layers in addition to physical collision filters.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The radius is outside (0, 4,096], travel is nonpositive, up is zero, or the thresholds do not satisfy 0 &lt; minimum &lt;= preferred &lt;= 1.</exception>
    public Physics2DSupportQuery(LSCollider2D source, Vector2d center, Fixed64 radius,
        Vector2d up, Fixed64 distance, Fixed64 minimumNormalDot, Fixed64 preferredNormalDot, PhysicsLayerMask layers)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "Support radius must be positive.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));
        ChronicleGuard.ThrowIfArgument(distance <= Fixed64.Zero, nameof(distance), "Support distance must be positive.");
        ChronicleGuard.ThrowIfArgument(up == Vector2d.Zero, nameof(up), "Support up must be nonzero.");
        ChronicleGuard.ThrowIfArgument(minimumNormalDot <= Fixed64.Zero || minimumNormalDot > Fixed64.One,
            nameof(minimumNormalDot), "Support normal threshold must be in (0, 1].");
        ChronicleGuard.ThrowIfArgument(preferredNormalDot < minimumNormalDot || preferredNormalDot > Fixed64.One,
            nameof(preferredNormalDot), "Preferred normal threshold must be between the minimum and one.");
        Source = source;
        Center = center;
        Radius = radius;
        Up = up.Normalized;
        Distance = distance;
        MinimumNormalDot = minimumNormalDot;
        PreferredNormalDot = preferredNormalDot;
        Layers = layers;
    }

    /// <summary>Gets the registered collider whose physical collision policy applies.</summary>
    public LSCollider2D Source { get; }
    /// <summary>Gets the initial probe center in native physics coordinates.</summary>
    public Vector2d Center { get; }
    /// <summary>Gets the positive probe radius.</summary>
    public Fixed64 Radius { get; }
    /// <summary>Gets the nonzero direction opposite to the sweep.</summary>
    public Vector2d Up { get; }
    /// <summary>Gets the positive maximum travel distance.</summary>
    public Fixed64 Distance { get; }
    /// <summary>Gets the inclusive normal/up threshold in (0, 1].</summary>
    public Fixed64 MinimumNormalDot { get; }
    /// <summary>Gets the normal threshold preferred over nearer eligible hits.</summary>
    /// <value>Defaults to <see cref="MinimumNormalDot"/> for ordinary nearest-hit selection.</value>
    public Fixed64 PreferredNormalDot { get; }
    /// <summary>Gets the included support layers, in addition to physical collision filters.</summary>
    public PhysicsLayerMask Layers { get; }
}
