//=======================================================================
// CollisionDetection.CompoundPolyClearance.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.CollisionHandling;

/// <content>Classifies strict compound clearance for cones, cuboids, and meshes.</content>
public static partial class CollisionDetection
{
    private static bool DoesCompoundConePenetrate(LSConeCollider cone, LSCollider other)
    {
        if (other is LSCuboidCollider box)
            return WideOrientedBox.DoesCenteredConePenetrateBox(
                cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius,
                box.Center, box.Rotation, box.OrientedBox.HalfExtents);
        if (other is LSMeshCollider mesh)
            return DoesCompoundConePenetrateMesh(cone, mesh);
        var otherCone = (LSConeCollider)other;
        return WideFiniteAxisIntersection.DoesCenteredFiniteConesPenetrate(
            cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius,
            otherCone.Center, otherCone.Rotation, otherCone.Height, otherCone.ScaledRadius);
    }

    private static bool DoesCompoundConePenetrateMesh(LSConeCollider cone, LSMeshCollider collider)
    {
        PhysicsMesh mesh = collider.Mesh;
        // If the cone interior never crosses the hull boundary, its center
        // distinguishes the two sides. A surface mesh has no filled side.
        if (!IsCompoundClearanceSurface(collider) && collider.Bounds.Contains(cone.Center)
            && WideOrientedBox.ContainsConvexHullPoint(mesh.GeometryFrame, mesh.GeometryVertices, mesh.Triangles, cone.Center))
            return true;

        var candidates = collider.Context.CollisionScratch.MeshTriangleCandidatesA;
        collider.GetTrianglesInBounds(new FixedBoundVolume(cone.BoundsMin, cone.BoundsMax), candidates);
        foreach (int index in candidates.AsReadOnlySpan())
        {
            mesh.GetGeometryTriangleVertices(index, out Vector3d a, out Vector3d b, out Vector3d c);
            var triangle = new FixedTriangle(a, b, c);
            if (WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateTriangle(
                    cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius, triangle, mesh.GeometryFrame))
                return true;
        }
        return false;
    }

    private static bool DoesCompoundPolytopePenetrate(LSCollider candidate, LSCollider other)
    {
        if (candidate is LSMeshCollider firstMesh && IsCompoundClearanceSurface(firstMesh))
            return DoesCompoundSurfacePenetrate(firstMesh, other);
        if (other is LSMeshCollider secondMesh && IsCompoundClearanceSurface(secondMesh))
            return DoesCompoundSurfacePenetrate(secondMesh, candidate);

        Span<Vector3d> candidateBox = stackalloc Vector3d[8];
        Span<Vector3d> otherBox = stackalloc Vector3d[8];
        return StrictPolytopeOverlap(
            GetCompoundPolytope(candidate, candidateBox), GetCompoundPolytope(other, otherBox));
    }

    private static bool IsCompoundClearanceSurface(LSMeshCollider mesh) =>
        mesh.Mode != MeshColliderMode.Convex || !mesh.IsClosedSurface;

    private static CompoundPolytope GetCompoundPolytope(LSCollider collider, Span<Vector3d> boxVertices)
    {
        if (collider is LSMeshCollider meshCollider)
        {
            PhysicsMesh mesh = meshCollider.Mesh;
            return new CompoundPolytope(mesh.GeometryFrame, mesh.GeometryVertices,
                mesh.Triangles, mesh.ConvexSatEdgeVertexPairs);
        }

        var box = (LSCuboidCollider)collider;
        WideOrientedBox.GetBoxHullVertices(box.OrientedBox.HalfExtents, boxVertices);
        return new CompoundPolytope(ScaledRigidFrame3d.Rigid(box.Center, box.Rotation), boxVertices,
            WideOrientedBox.BoxHullTriangles, WideOrientedBox.BoxHullEdges);
    }

    private static bool DoesCompoundSurfacePenetrate(LSMeshCollider surface, LSCollider other)
    {
        CollisionSatScratch scratch = surface.Context.CollisionScratch;
        var candidates = scratch.MeshTriangleCandidatesA;
        surface.GetTrianglesInBounds(new FixedBoundVolume(other.BoundsMin, other.BoundsMax), candidates);
        if (other is LSMeshCollider secondSurface && IsCompoundClearanceSurface(secondSurface))
            return DoCompoundSurfacesPenetrate(
                surface.Mesh, secondSurface.Mesh, candidates.AsReadOnlySpan(), scratch.MeshTriangleCandidatesB);

        Span<Vector3d> boxVertices = stackalloc Vector3d[8];
        CompoundPolytope solid = GetCompoundPolytope(other, boxVertices);
        Span<Vector3d> triangle = stackalloc Vector3d[3];
        ReadOnlySpan<int> face = stackalloc int[] { 0, 1, 2 };
        ReadOnlySpan<int> edges = stackalloc int[] { 0, 1, 1, 2, 2, 0 };
        PhysicsMesh mesh = surface.Mesh;
        foreach (int index in candidates.AsReadOnlySpan())
        {
            mesh.GetGeometryTriangleVertices(index, out triangle[0], out triangle[1], out triangle[2]);
            if (StrictPolytopeOverlap(new CompoundPolytope(mesh.GeometryFrame, triangle, face, edges), solid))
                return true;
        }

        return false;
    }

    private static bool DoCompoundSurfacesPenetrate(PhysicsMesh first, PhysicsMesh second,
        ReadOnlySpan<int> candidates, SwiftList<int> secondCandidates)
    {
        Span<Vector3d> firstTriangle = stackalloc Vector3d[3];
        Span<Vector3d> secondTriangle = stackalloc Vector3d[3];
        ReadOnlySpan<int> face = stackalloc int[] { 0, 1, 2 };
        ReadOnlySpan<int> edges = stackalloc int[] { 0, 1, 1, 2, 2, 0 };
        foreach (int index in candidates)
        {
            first.GetGeometryTriangleVertices(index, out firstTriangle[0], out firstTriangle[1], out firstTriangle[2]);
            FixedBoundBox localBounds = new FixedTriangle(firstTriangle[0], firstTriangle[1], firstTriangle[2]).Bounds;
            // Admitted mesh frames have positive scale. The transformed bounds enclose the exact triangle.
            ChronicleGuard.ThrowIfTrue(!first.GeometryFrame.TryGetBoundsIn(
                localBounds.Min, localBounds.Max, second.GeometryFrame, out FixedBoundBox bounds),
                nameof(second), "The target geometry frame could not bound compound clearance.");
            second.GetTrianglesInGeometryBounds(new FixedBoundVolume(bounds.Min, bounds.Max), secondCandidates);

            var primary = new CompoundPolytope(first.GeometryFrame, firstTriangle, face, edges);
            foreach (int otherIndex in secondCandidates.AsReadOnlySpan())
            {
                second.GetGeometryTriangleVertices(otherIndex, out secondTriangle[0], out secondTriangle[1], out secondTriangle[2]);
                var secondary = new CompoundPolytope(second.GeometryFrame, secondTriangle, face, edges);
                if (StrictPolytopeOverlap(primary, secondary))
                    return true;
            }
        }

        return false;
    }

    private static bool StrictPolytopeOverlap(scoped in CompoundPolytope first, scoped in CompoundPolytope second)
    {
        // A zero exact exit is admissible contact. The rounded solver depth can
        // also be zero for positive clearance violations.
        if (first.Frame.IsRigid && second.Frame.IsRigid)
            return WideOrientedBox.TryGetConvexHullPenetration(
                first.Frame.RigidOrigin, first.Frame.Rotation, first.Vertices, first.Triangles, first.Edges,
                second.Frame.RigidOrigin, second.Frame.Rotation, second.Vertices, second.Triangles, second.Edges,
                out WidePointSpanPenetration rigid, skipParallelDirections: true) && rigid.ExactOverlap.Sign > 0;

        return WideOrientedBox.TryGetConvexHullPenetration(
            first.Frame, first.Vertices, first.Triangles, first.Edges,
            second.Frame, second.Vertices, second.Triangles, second.Edges,
            out WideScaledHullPenetration scaled, skipParallelDirections: true) && scaled.Overlap.Sign > 0;
    }

    private readonly ref struct CompoundPolytope
    {
        internal readonly ScaledRigidFrame3d Frame;
        internal readonly ReadOnlySpan<Vector3d> Vertices;
        internal readonly ReadOnlySpan<int> Triangles, Edges;

        internal CompoundPolytope(ScaledRigidFrame3d frame, ReadOnlySpan<Vector3d> vertices,
            ReadOnlySpan<int> triangles, ReadOnlySpan<int> edges)
        {
            Frame = frame;
            Vertices = vertices;
            Triangles = triangles;
            Edges = edges;
        }
    }
}
