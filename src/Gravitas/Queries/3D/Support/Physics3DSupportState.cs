//=======================================================================
// Physics3DSupportState.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;

namespace Gravitas.Queries;

/// <summary>Checks the 3D source and optional support owner across a host callback.</summary>
/// <remarks>
/// Capture immediately after the query and check before consuming its result in the same resolved frame.
/// This checks the recorded colliders only. It cannot detect a new candidate or replace a fresh query.
/// </remarks>
public readonly struct Physics3DSupportState
{
    private readonly ColliderLifetimeToken _source;
    private readonly ColliderLifetimeToken _support;
    private readonly uint _sourceVersion;
    private readonly uint _supportVersion;

    /// <summary>Captures the current registration and contact revisions.</summary>
    /// <param name="source">Registered collider used for the support probe.</param>
    /// <param name="support">Registered owner of the selected surface, or null to check only the source.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    public Physics3DSupportState(LSCollider source, LSCollider? support = null)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        _source = new(source);
        _sourceVersion = source.ContactDependencyVersion;
        if (support != null)
        {
            _support = new(support);
            _supportVersion = support.ContactDependencyVersion;
        }
    }

    /// <summary>
    /// Gets whether the captured registrations and contact revisions remain current
    /// and any supplied support is still physically eligible in the source world.
    /// </summary>
    public bool IsCurrent => _source.CurrentCollider is { } source
        && source.ContactDependencyVersion == _sourceVersion
        && (_support.Collider == null || MatchesSupport(source));

    private bool MatchesSupport(LSCollider source) => _support.CurrentCollider is { } target
        && target.ContactDependencyVersion == _supportVersion
        && ReferenceEquals(source.Context, target.Context)
        && !ReferenceEquals(source, target)
        && source.Context.Query3D.IsPhysicalSupport(source, target);
}
