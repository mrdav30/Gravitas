//=======================================================================
// GravitasQuery3DService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;

namespace Gravitas.Queries;

/// <summary>
/// Owns 3D raycast, swept-sphere, and X/Z circle query buffers for one <see cref="GravitasWorldContext"/>.
/// </summary>
/// <content>Owns shared query buffers, version counters and cleanup.</content>
public sealed partial class GravitasQuery3DService
{
    private readonly GravitasWorldContext _context;
    private readonly RaycastSegmentWorker _worker = new();
    private readonly SweptSphereQueryWorker _sweepWorker = new();
    private readonly ConvexSweepQueryWorker _convexSweepWorker = new();
    private SwiftList<Vector3d> _bufferIntersectionPoints = new();
    private readonly SwiftList<int> _meshTriangleCandidates = new(16);
    private readonly SwiftList<int> _planarCircleCandidates = new();
    private readonly SwiftHashSet<int> _redundantColliderCheck = new();
    private readonly SwiftHashSet<WorldVoxelIndex> _redundantVoxelCheck = new();
    private readonly SwiftList<Voxel> _coveredVoxels = new();
    private readonly GridTraceScratch _traceScratch = new();

    private PhysicsLayerMask _currentLayerMask;
    private LSCollider? _currentExcludedCollider;
    private LSCollider? _currentSweepSourceCollider;
    private ContinuousSurfaceTriangleAdmission? _currentSurfaceAdmission;
    private bool _currentStaticSweepTargetsOnly;
    private bool _currentIncludeTriggers;

    /// <summary>
    /// Initializes a new raycast service for the supplied context.
    /// </summary>
    /// <param name="context">The owning world context.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public GravitasQuery3DService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
    }

    /// <summary>
    /// Gets the owning world context.
    /// </summary>
    public GravitasWorldContext Context => _context;

    /// <summary>
    /// Gets the context-local raycast/sweep query version.
    /// </summary>
    public uint RaycastVersion { get; internal set; }

    /// <summary>
    /// Gets the context-local partition-traversed sphere/cone deduplication version.
    /// </summary>
    public uint CircleVersion { get; internal set; }

    internal int LastQueryCandidateCount { get; private set; }

    internal int LastMeshTriangleCandidateCount { get; private set; }

    /// <summary>
    /// Resets context-local raycast query buffers.
    /// </summary>
    public void Reset()
    {
        EndQuery();
        ResetColliderRaycastVersions();
        ResetColliderCircleVersions();
        RaycastVersion = 0;
        CircleVersion = 0;
        ResetLastQueryCounters();
        ResetBatchCounters(0);
        _bufferIntersectionPoints.FastClear();
        _meshTriangleCandidates.FastClear();
        _planarCircleCandidates.FastClear();
        _batch3DHits.Clear();
        _redundantColliderCheck.Clear();
        _redundantVoxelCheck.Clear();
    }

    private void EndQuery()
    {
        // Completed queries must not keep retired host object graphs alive.
        _currentExcludedCollider = null;
        _currentSweepSourceCollider = null;
        _currentSurfaceAdmission = null;
        _convexSweepWorker.ClearSource();
        _coveredVoxels.Clear();
        _traceScratch.Clear();
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void ResetLastQueryCounters()
    {
        LastQueryCandidateCount = 0;
        LastMeshTriangleCandidateCount = 0;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private uint NextRaycastVersion()
    {
        _context.RefreshQueryPartitions();
        RaycastVersion++;
        if (RaycastVersion == 0)
        {
            ResetColliderRaycastVersions();
            RaycastVersion = 1;
        }

        return RaycastVersion;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private uint NextCircleVersion()
    {
        _context.RefreshQueryPartitions();
        CircleVersion++;
        if (CircleVersion == 0)
        {
            ResetColliderCircleVersions();
            CircleVersion = 1;
        }

        return CircleVersion;
    }

    private void ResetColliderRaycastVersions()
    {
        for (int i = 0; i < _context.Physics.ColliderCount; i++)
            _context.Physics.GetColliderByServiceIndex(i).RaycastVersion = 0;
    }

    private void ResetColliderCircleVersions()
    {
        for (int i = 0; i < _context.Physics.ColliderCount; i++)
            _context.Physics.GetColliderByServiceIndex(i).CircleQueryVersion = 0;
    }
}
