//=======================================================================
// Physics3DSupportQuery.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;

namespace Gravitas.Queries;

/// <summary>Describes a downward sphere probe for physical support of a registered 3D collider.</summary>
public readonly struct Physics3DSupportQuery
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
    public Physics3DSupportQuery(LSCollider source, Vector3d center, Fixed64 radius,
        Vector3d up, Fixed64 distance, Fixed64 minimumNormalDot, PhysicsLayerMask layers)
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
    public Physics3DSupportQuery(LSCollider source, Vector3d center, Fixed64 radius,
        Vector3d up, Fixed64 distance, Fixed64 minimumNormalDot, Fixed64 preferredNormalDot, PhysicsLayerMask layers)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "Support radius must be positive.");
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));
        ChronicleGuard.ThrowIfArgument(distance <= Fixed64.Zero, nameof(distance), "Support distance must be positive.");
        ChronicleGuard.ThrowIfArgument(up == Vector3d.Zero, nameof(up), "Support up must be nonzero.");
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

    /// <summary>Prefers surfaces within an angle from up while retaining a steeper fallback.</summary>
    /// <remarks>Compares <see cref="Vector3d.Angle(Vector3d, Vector3d)"/> to the inclusive limit before
    /// selecting a compound part or mesh triangle. The minimum dot still determines eligibility.</remarks>
    /// <param name="source">Active registered collider whose physical collision filters apply.</param>
    /// <param name="center">Sphere center in world coordinates.</param>
    /// <param name="radius">Positive radius in world units, at most 4,096.</param>
    /// <param name="up">Nonzero world-space direction opposite travel. The probe normalizes it.</param>
    /// <param name="distance">Positive travel distance in world units.</param>
    /// <param name="minimumNormalDot">Inclusive normal/up threshold in (0, 1].</param>
    /// <param name="maximumPreferredAngle">Inclusive preferred angle in degrees from 0 through 180.</param>
    /// <param name="layers">Included support layers in addition to physical collision filters.</param>
    /// <returns>A probe preferring qualifying angles, then the nearest eligible hit.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The radius, travel, up, minimum dot or angle is invalid.</exception>
    public static Physics3DSupportQuery PreferAngle(LSCollider source, Vector3d center, Fixed64 radius,
        Vector3d up, Fixed64 distance, Fixed64 minimumNormalDot, Fixed64 maximumPreferredAngle, PhysicsLayerMask layers)
        => new(source, center, radius, up, distance, minimumNormalDot, layers, maximumPreferredAngle);

    private Physics3DSupportQuery(LSCollider source, Vector3d center, Fixed64 radius,
        Vector3d up, Fixed64 distance, Fixed64 minimumNormalDot, PhysicsLayerMask layers, Fixed64 maximumPreferredAngle)
        : this(source, center, radius, up, distance, minimumNormalDot, layers)
    {
        ChronicleGuard.ThrowIfArgument(maximumPreferredAngle < Fixed64.Zero || maximumPreferredAngle > Fixed64.OneEighty,
            nameof(maximumPreferredAngle), "Preferred angle must be in [0, 180] degrees.");
        MaximumPreferredAngle = maximumPreferredAngle;
    }

    /// <summary>Gets the registered collider whose physical collision policy applies.</summary>
    public LSCollider Source { get; }
    /// <summary>Gets the initial probe center in native physics coordinates.</summary>
    public Vector3d Center { get; }
    /// <summary>Gets the positive probe radius.</summary>
    public Fixed64 Radius { get; }
    /// <summary>Gets the nonzero direction opposite to the sweep.</summary>
    public Vector3d Up { get; }
    /// <summary>Gets the positive maximum travel distance.</summary>
    public Fixed64 Distance { get; }
    /// <summary>Gets the inclusive normal/up threshold in (0, 1].</summary>
    public Fixed64 MinimumNormalDot { get; }
    /// <summary>Gets the normal threshold preferred over nearer eligible hits.</summary>
    /// <value>Equals <see cref="MinimumNormalDot"/> for nearest-hit and angle-based selection.</value>
    public Fixed64 PreferredNormalDot { get; }
    /// <summary>Gets the inclusive preferred angle from up in degrees, or null for dot-based selection.</summary>
    public Fixed64? MaximumPreferredAngle { get; }
    /// <summary>Gets the included support layers, in addition to physical collision filters.</summary>
    public PhysicsLayerMask Layers { get; }

    // Compare only competing hits. Quantized normals can have the same dot
    // but different angles after accounting for their actual lengths.
    internal int ComparePreference(Vector3d candidate, Fixed64 candidateDot, Vector3d current, Fixed64 currentDot)
    {
        if (MaximumPreferredAngle is not Fixed64 limit)
            return PhysicsHitSelectionPolicy.PreferSupport(candidateDot, currentDot, PreferredNormalDot);
        bool currentPreferred = current == Up || Vector3d.Angle(Up, current) <= limit;
        bool candidatePreferred = candidate == Up || Vector3d.Angle(Up, candidate) <= limit;
        return currentPreferred.CompareTo(candidatePreferred);
    }
}
