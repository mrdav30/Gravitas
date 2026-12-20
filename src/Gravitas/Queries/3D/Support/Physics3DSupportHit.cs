//=======================================================================
// Physics3DSupportHit.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;
using Gravitas.Materials;

namespace Gravitas.Queries;

/// <summary>A sampled support surface and its owning collider registration lifetime.</summary>
public readonly struct Physics3DSupportHit
{
    private readonly long _lifetime;

    internal Physics3DSupportHit(Physics3DHit hit, long frame, PhysicsMaterial material, CompoundPartId partId)
    {
        Hit = hit;
        SampledFrame = frame;
        _lifetime = hit.Collider!.LifetimeVersion;
        Material = material;
        PartId = partId;
    }

    /// <summary>Gets the selected target-surface witness, not the probe center.</summary>
    public Physics3DHit Hit { get; }
    /// <summary>Gets the supplier material at sampling time, including a compound part override.</summary>
    public PhysicsMaterial Material { get; }
    /// <summary>Gets the selected part ID scoped to the hit compound, or the default ID for a single shape.</summary>
    public CompoundPartId PartId { get; }
    /// <summary>Gets the context frame on which the query ran.</summary>
    public long SampledFrame { get; }
    /// <summary>Whether the same active collider registration still exists; this does not certify geometric freshness.</summary>
    /// <value>True while the same active collider still occupies its sampled registration. Pose changes within that lifetime can make the sampled witness stale.</value>
    public bool IsCurrentLifetime => Hit.Collider != null
        && Hit.Collider.IsActive && Hit.Collider.LifetimeVersion == _lifetime
        && !Hit.Collider.Context.IsDisposed
        && Hit.Collider.Context.Physics.TryGetColliderById(Hit.Collider.Id, out var registered)
        && ReferenceEquals(registered, Hit.Collider);
}
