//=======================================================================
// GravitasQueryMixedService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;
using SwiftCollections;

namespace Gravitas.Queries;

/// <summary>
/// Owns explicit mixed 3D/2D query buffers for one <see cref="GravitasWorldContext"/>.
/// </summary>
/// <content>Owns mixed query dispatch and reusable candidate storage.</content>
public sealed partial class GravitasQueryMixedService
{
    private readonly GravitasWorldContext _context;
    private readonly SwiftList<LSCollider2D> _candidates2D = new();
    private readonly SwiftList<LSCollider> _candidates3D = new();
    private readonly SwiftList<int> _meshTriangleCandidates = new();

    /// <summary>
    /// Creates a mixed query service owned by the specified world context.
    /// </summary>
    /// <param name="context">World context that owns the runtime state used by this instance.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasQueryMixedService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
    }

    /// <summary>
    /// Gets the world context that owns this query service.
    /// </summary>
    public GravitasWorldContext Context => _context;

    internal int LastQueryCandidateCount { get; private set; }

    internal int LastMeshTriangleCandidateCount { get; private set; }

    /// <summary>
    /// Clears reusable mixed-query buffers and diagnostic counters.
    /// </summary>
    public void Reset()
    {
        EndQuery();
        _meshTriangleCandidates.FastClear();
        _batchMixedHits.Clear();
        ResetLastQueryCounters();
        ResetBatchCounters(0);
    }

    private void EndQuery()
    {
        // Release populated references before any shorter query can hide a tail.
        _candidates2D.Clear();
        _candidates3D.Clear();
    }

}
