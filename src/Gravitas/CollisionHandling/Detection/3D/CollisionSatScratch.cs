//=======================================================================
// CollisionSatScratch.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using SwiftCollections;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Owns reusable SAT and mesh-query buffers for one world context.
/// </summary>
internal sealed class CollisionSatScratch
{
    internal Vector3d[] PolyhedronVertices = Array.Empty<Vector3d>();
    internal int[] PolyhedronTriangles = Array.Empty<int>(), PolyhedronEdges = Array.Empty<int>();
    internal SwiftList<MeshTriangleContactGenerator.HullSample> HullSamples { get; } = new(8);
    internal SwiftList<Vector3d> ConvexPatchVertices { get; } = new();
    internal SwiftList<int> ConvexPatchTriangles { get; } = new();
    internal SwiftList<int> ConvexPatchEdges { get; } = new();

    public SwiftList<int> MeshCylinderTriangles { get; } = new(8);

    public SwiftList<int> MeshTriangleCandidatesA { get; } = new(16);

    public SwiftList<int> MeshTriangleCandidatesB { get; } = new(16);

    public SwiftHashSet<int> MeshSurfaces { get; } = new(8);

    public MeshSurfaceConnectivity MeshConnectivity { get; } = new();

    public MeshConeFaceRegions MeshConeFaces { get; } = new();

    public MeshCapsuleFaceRegions MeshCapsuleFaces { get; } = new();

    public MeshSlabFaceRegions MeshSlabFaces { get; } = new();

    public MeshSlabSurfaceBoundary MeshSlabBoundary { get; } = new();

    public MeshCapsuleSurfaceBoundary MeshCapsuleBoundary { get; } = new();

    public MeshConeSurfaceBoundary MeshConeBoundary { get; } = new();

    public ContactManifold MeshSurfaceManifold { get; } = new();

    public ContactManifold CompoundPartManifold { get; } = new();

    public ContactManifold MixedManifold { get; } = new();

    private ContactManifold? _spatialCcdSample;
    internal ContactManifold SpatialCcdSample => _spatialCcdSample ??= new();

    // Each mixed CCD search samples into MixedManifold, keeps a candidate and
    // copies the earliest witness for synchronous response before any handoff.
    private ContactManifold? _mixedCcdCandidate, _mixedCcdImpact;
    internal ContactManifold MixedCcdCandidate => _mixedCcdCandidate ??= new();
    internal ContactManifold MixedCcdImpact => _mixedCcdImpact ??= new();

    // Pair refreshes borrow these only during synchronous narrow phase after a matrix edit.
    private ContactManifold? _surfaceContactSnapshot3D;
    internal ContactManifold SurfaceContactSnapshot3D => _surfaceContactSnapshot3D ??= new();
    private ContactManifold2D? _surfaceContactSnapshot2D;
    internal ContactManifold2D SurfaceContactSnapshot2D => _surfaceContactSnapshot2D ??= new();
}
