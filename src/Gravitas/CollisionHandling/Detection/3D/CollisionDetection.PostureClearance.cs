//=======================================================================
// CollisionDetection.PostureClearance.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.Queries;

namespace Gravitas.CollisionHandling;

/// <content>Classifies posture clearance before solver contact rounding.</content>
public static partial class CollisionDetection
{
    // Pair policy, supported collision types, root bounds and root ordering are
    // checked by SolidBody. Compound parts are geometry only and must retain
    // their parent's blocker identity.
    internal static PhysicsQueryExecutionStatus CheckPostureCandidatePenetration(LSCollider candidate, LSCollider other,
        ref PhysicsQueryMeter meter, bool bounded, out bool penetrates)
    {
        penetrates = false;
        if (other is LSCompoundCollider compound)
        {
            for (int i = 0; i < compound.PartCount; i++)
            {
                if (bounded && !meter.ChargeGeometry(1))
                    return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
                LSCollider part = compound.GetPartCollider(i);
                if (!candidate.Bounds.Intersects(part.Bounds))
                    continue;
                var status = CheckPostureLeafPenetration(candidate, part, ref meter, bounded, out penetrates);
                if (status != PhysicsQueryExecutionStatus.Completed || penetrates)
                    return status;
            }
            return PhysicsQueryExecutionStatus.Completed;
        }
        return CheckPostureLeafPenetration(candidate, other, ref meter, bounded, out penetrates);
    }

    private static PhysicsQueryExecutionStatus CheckPostureLeafPenetration(LSCollider candidate, LSCollider other,
        ref PhysicsQueryMeter meter, bool bounded, out bool penetrates)
    {
        penetrates = false;
        if (bounded && !meter.ChargeGeometry(GetPostureLeafWork(other)))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;

        penetrates = DoesPostureLeafPenetrate(candidate, other);
        return PhysicsQueryExecutionStatus.Completed;
    }

    internal static ulong GetPostureLeafWork(LSCollider other)
    {
        if (other is not LSMeshCollider meshCollider)
            return 1;

        PhysicsMesh mesh = meshCollider.Mesh;
        ulong triangles = (ulong)mesh.Triangles.Length / 3;
        if (meshCollider.Mode == MeshColliderMode.Convex && meshCollider.IsClosedSurface)
        {
            ulong vertices = (ulong)mesh.GeometryVertices.Length;
            ulong edges = (ulong)mesh.ConvexSatEdgeVertexPairs.Length / 2;
            return GetPostureMeshWork(triangles, vertices, edges);
        }

        // Each triangle uses the same strict hull test with three vertices and edges.
        return 1 + triangles * GetPostureMeshWork(1, 3, 3);
    }

    // One face axis per triangle, up to three axes per edge and one per vertex.
    // Each axis can inspect three defining vertices, project both capsule endpoints,
    // and project every mesh vertex. Admitted meshes have at most 131,072 triangles.
    private static ulong GetPostureMeshWork(ulong triangles, ulong vertices, ulong edges) =>
        (1 + triangles + vertices + 3 * edges) * (1 + 3 + 2 + vertices);

    private static bool DoesPostureLeafPenetrate(LSCollider candidate, LSCollider other)
    {
        // Strict tests are symmetric. Route to the existing curved-source
        // kernels when either side is a sphere, capsule, or cylinder.
        if (candidate is not (LSSphereCollider or LSCapsuleCollider or LSCylinderCollider)
            && other is LSSphereCollider or LSCapsuleCollider or LSCylinderCollider)
            (candidate, other) = (other, candidate);

        if (candidate is LSCylinderCollider cylinder)
            return DoesPostureCylinderPenetrate(
                cylinder.Center, cylinder.Rotation, cylinder.Height, cylinder.ScaledRadius, other);
        if (candidate is LSCapsuleCollider capsule)
            return DoesPostureCapsulePenetrate(capsule, capsule.AxisLength, other);
        if (candidate is LSSphereCollider sphere)
            return DoesPostureCapsulePenetrate(sphere, Fixed64.Zero, other);

        if (candidate is LSConeCollider cone)
            return DoesCompoundConePenetrate(cone, other);
        if (other is LSConeCollider otherCone)
            return DoesCompoundConePenetrate(otherCone, candidate);
        return DoesCompoundPolytopePenetrate(candidate, other);
    }

    private static bool DoesPostureCapsulePenetrate(LSCollider candidate, Fixed64 length, LSCollider other)
    {
        switch (other)
        {
            case LSSphereCollider sphere:
                return FixedSegment.DoCenteredCapsulesOverlapStrict(
                    candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius,
                    sphere.Center, sphere.Rotation, Vector3d.Up, Fixed64.Zero, sphere.ScaledRadius);
            case LSCapsuleCollider capsule:
                return FixedSegment.DoCenteredCapsulesOverlapStrict(
                    candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius,
                    capsule.Center, capsule.Rotation, Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius);
            case LSCuboidCollider box:
                return WideOrientedBox.DoesCenteredCapsulePenetrate(
                    box.Center, box.Rotation, box.OrientedBox.HalfExtents,
                    candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius);
            case LSCylinderCollider cylinder:
                return length == Fixed64.Zero
                    ? WideFiniteAxisIntersection.DoesCenteredFiniteCylinderPenetrateSphere(
                        cylinder.Center, cylinder.Rotation, cylinder.Height, cylinder.ScaledRadius,
                        candidate.Center, candidate.ScaledRadius)
                    : WideFiniteAxisIntersection.DoesCenteredFiniteCylinderPenetrateCapsule(
                        cylinder.Center, cylinder.Rotation, cylinder.Height, cylinder.ScaledRadius,
                        candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius);
            case LSConeCollider cone:
                return length == Fixed64.Zero
                    ? WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateSphere(
                        cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius,
                        candidate.Center, candidate.ScaledRadius)
                    : WideFiniteAxisIntersection.DoesCenteredFiniteConePenetrateCapsule(
                        cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius,
                        candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius);
            default:
                return DoesPostureCapsulePenetrateMesh(candidate, length, (LSMeshCollider)other);
        }
    }

    internal static bool DoesPostureCylinderPenetrate(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius, LSCollider other)
    {
        switch (other)
        {
            case LSSphereCollider sphere:
                return WideFiniteAxisIntersection.DoesCenteredFiniteCylinderPenetrateSphere(
                    center, rotation, height, radius,
                    sphere.Center, sphere.ScaledRadius);
            case LSCapsuleCollider capsule:
                return WideFiniteAxisIntersection.DoesCenteredFiniteCylinderPenetrateCapsule(
                    center, rotation, height, radius,
                    capsule.Center, capsule.Rotation, Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius);
            case LSCuboidCollider box:
                return WideOrientedBox.DoesCenteredCylinderPenetrateBox(
                    center, rotation, height, radius,
                    box.Center, box.Rotation, box.OrientedBox.HalfExtents);
            case LSCylinderCollider otherCylinder:
                return WideFiniteAxisIntersection.DoesCenteredFiniteCylindersPenetrate(
                    center, rotation, height, radius,
                    otherCylinder.Center, otherCylinder.Rotation, otherCylinder.Height, otherCylinder.ScaledRadius);
            case LSConeCollider cone:
                return WideFiniteAxisIntersection.DoesCenteredFiniteCylinderPenetrateCone(
                    center, rotation, height, radius,
                    cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius);
            default:
                return DoesPostureCylinderPenetrateMesh(center, rotation, height, radius, (LSMeshCollider)other);
        }
    }

    private static bool DoesPostureCapsulePenetrateMesh(LSCollider candidate, Fixed64 length, LSMeshCollider collider)
    {
        PhysicsMesh mesh = collider.Mesh;
        if (collider.Mode == MeshColliderMode.Convex && collider.IsClosedSurface)
        {
            return WideOrientedBox.DoesConvexHullCenteredCapsuleStrictlyOverlap(
                mesh.GeometryFrame, mesh.GeometryVertices, mesh.Triangles,
                mesh.ConvexSatEdgeVertexPairs, candidate.Center, candidate.Rotation,
                Vector3d.Up, length, candidate.ScaledRadius);
        }

        // Open convex meshes and concave meshes are surfaces, not filled hulls.
        // Pass authored local vertices plus the exact rigid frame: transforming
        // triangle points into rounded world coordinates changes boundary truth.
        ReadOnlySpan<int> indices = mesh.Triangles;
        ReadOnlySpan<Vector3d> points = mesh.GeometryVertices;
        Span<Vector3d> triangle = stackalloc Vector3d[3];
        // Constant stackalloc initializers can allocate field handles in Debug.
        Span<int> face = stackalloc int[3];
        face[0] = 0;
        face[1] = 1;
        face[2] = 2;
        Span<int> edges = stackalloc int[6];
        edges[0] = 0;
        edges[1] = 1;
        edges[2] = 1;
        edges[3] = 2;
        edges[4] = 2;
        edges[5] = 0;
        for (int i = 0; i < indices.Length; i += 3)
        {
            triangle[0] = points[indices[i]];
            triangle[1] = points[indices[i + 1]];
            triangle[2] = points[indices[i + 2]];
            if (WideOrientedBox.DoesConvexHullCenteredCapsuleStrictlyOverlap(
                mesh.GeometryFrame, triangle, face, edges,
                candidate.Center, candidate.Rotation, Vector3d.Up, length, candidate.ScaledRadius))
                return true;
        }
        return false;
    }

    private static bool DoesPostureCylinderPenetrateMesh(
        Vector3d center, FixedQuaternion rotation, Fixed64 height, Fixed64 radius, LSMeshCollider collider)
    {
        PhysicsMesh mesh = collider.Mesh;
        if (collider.Mode == MeshColliderMode.Convex)
        {
            return WideOrientedBox.DoesCenteredCylinderPenetrateConvexHull(
                center, rotation, height, radius,
                mesh.GeometryFrame, mesh.GeometryVertices, mesh.Triangles, collider.IsClosedSurface);
        }
        ReadOnlySpan<int> indices = mesh.Triangles;
        ReadOnlySpan<Vector3d> points = mesh.GeometryVertices;
        for (int i = 0; i < indices.Length; i += 3)
        {
            var triangle = new FixedTriangle(points[indices[i]], points[indices[i + 1]], points[indices[i + 2]]);
            if (WideOrientedBox.DoesCenteredCylinderPenetrateTriangle(
                center, rotation, height, radius,
                triangle, mesh.GeometryFrame))
                return true;
        }
        return false;
    }
}
