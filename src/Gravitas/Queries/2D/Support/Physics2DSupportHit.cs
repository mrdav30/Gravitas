//=======================================================================
// Physics2DSupportHit.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;
using Gravitas.Materials;

namespace Gravitas.Queries;

/// <summary>A sampled support surface and its owning collider registration lifetime.</summary>
public readonly struct Physics2DSupportHit
{
    private readonly long _lifetime;

    internal Physics2DSupportHit(Physics2DHit hit, long frame, PhysicsMaterial material, CompoundPartId partId)
    {
        Hit = hit;
        SampledFrame = frame;
        _lifetime = hit.Collider.LifetimeVersion;
        Material = material;
        PartId = partId;
    }

    /// <summary>Gets the selected target-surface witness, not the probe center.</summary>
    public Physics2DHit Hit { get; }
    /// <summary>Gets the material sampled from the supporting surface.</summary>
    /// <value>The winning part's override, or its owner's material when no override applies.</value>
    public PhysicsMaterial Material { get; }
    /// <summary>Gets the part that supplied the selected contact.</summary>
    /// <value>The ID scoped to the hit compound, or the default ID for a single shape.</value>
    public CompoundPartId PartId { get; }
    /// <summary>Gets the context frame on which the query ran.</summary>
    public long SampledFrame { get; }
    /// <summary>Gets the owner's lifetime token for tracking a carrier without retaining the surface sample.</summary>
    public ColliderLifetimeToken2D Registration => new(Hit.Collider, _lifetime);
    /// <summary>Whether the same active collider registration still exists; this does not certify geometric freshness.</summary>
    /// <value>True while the same active collider still occupies its sampled registration.
    /// Resample after motion, material changes or compound edits, even if the owner is still registered.</value>
    public bool IsCurrentLifetime => Registration.CurrentCollider != null;
}
