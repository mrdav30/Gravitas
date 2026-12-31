//=======================================================================
// ColliderLifetimeToken2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Colliders;

/// <summary>
/// Captures a planar collider registration lifetime so retained work can reject stale bindings.
/// </summary>
public readonly struct ColliderLifetimeToken2D
{
    internal ColliderLifetimeToken2D(LSCollider2D collider) : this(collider, collider.LifetimeVersion) { }

    internal ColliderLifetimeToken2D(LSCollider2D collider, long lifetimeVersion)
    {
        Collider = collider;
        LifetimeVersion = lifetimeVersion;
    }

    /// <summary>Gets the active owner of the captured registration, or null after removal or reuse.</summary>
    /// <remarks>A live registration does not guarantee that the pose, geometry or material is unchanged.</remarks>
    public LSCollider2D? CurrentCollider => Collider != null && IsRegisteredLifetime
        && Collider.Context.Query2D.IsSupportSource(Collider) ? Collider : null;

    internal LSCollider2D Collider { get; }

    internal long LifetimeVersion { get; }

    internal bool IsActive => Collider.IsActive && IsCurrentLifetime;

    internal bool IsCurrentLifetime => Collider.LifetimeVersion == LifetimeVersion;

    internal bool IsRegisteredLifetime => Collider.Id >= 0 && IsCurrentLifetime;
}
