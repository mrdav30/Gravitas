//=======================================================================
// CollisionDetectionMixed.FlatPolyClearance.cs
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

/// <content>Tests cuboids and mesh geometry against finite AABB and polygon slabs.</content>
public static partial class CollisionDetectionMixed
{
    private static PhysicsQueryExecutionStatus CheckFlatPolyPenetration(
        LSCollider spatial, LSCollider2D planar, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        ulong count = (ulong)planar.VertexCount;
        if (spatial is LSCuboidCollider aligned && aligned.Rotation == FixedQuaternion.Identity)
        {
            // One axis per edge, projecting both loops, plus winding.
            if (!meter.ChargeGeometryProduct(count + 4, count + 5))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            penetrates = DoesSlabPenetrateAlignedBox(planar, aligned);
            return PhysicsQueryExecutionStatus.Completed;
        }

        Span<Vector2d> boxOffsets = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> offsets = GetConvexPrismOffsets(planar, boxOffsets);
        Vector3d center = GetEmbeddedCenter3D(planar);
        if (spatial is LSCuboidCollider box)
        {
            // Up, three box axes and their crosses with up, then one wall
            // normal and three box-edge crosses per footprint edge.
            if (!meter.ChargeGeometryProduct(7 + 4 * count, count))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            penetrates = WideOrientedBox.TryGetConvexPrismPenetration(
                box.Center, new WideRationalBasis3d(box.Rotation), box.OrientedBox.HalfExtents, center,
                planar.ConvexRotation, offsets, planar.MixedHalfThickness, out WidePointSpanPenetration overlap)
                && overlap.ExactOverlap.Sign > 0;
            return PhysicsQueryExecutionStatus.Completed;
        }

        PhysicsMesh mesh = ((LSMeshCollider)spatial).Mesh;
        var prism = new NativePrismYawFrame3d(center, planar.ConvexRotation);
        ulong triangles = (ulong)mesh.Triangles.Length / 3;
        // One normal per face and every edge cross. Each axis scans both
        // point sets and expands its interval by the projected slab height.
        if (mesh.Mode == MeshColliderMode.Convex && mesh.IsClosedSurface)
        {
            ulong edges = (ulong)mesh.ConvexSatEdgeVertexPairs.Length / 2;
            ulong axes = triangles + (1 + edges) * (1 + count);
            if (!meter.ChargeGeometryProduct(axes, (ulong)mesh.GeometryVertices.Length + count + 1))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            penetrates = WideOrientedBox.DoesConvexHullPenetratePrism(mesh.GeometryFrame, mesh.GeometryVertices,
                mesh.Triangles, mesh.ConvexSatEdgeVertexPairs, prism, offsets, planar.MixedHalfThickness);
            return PhysicsQueryExecutionStatus.Completed;
        }

        // For an open or concave surface each finite triangle stands alone.
        // Charge the full scan before inspecting the first triangle.
        if (!meter.ChargeGeometryProduct(triangles * (1 + 4 * (1 + count)), 3 + count + 1))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        Span<Vector3d> triangle = stackalloc Vector3d[3];
        ReadOnlySpan<int> face = stackalloc int[] { 0, 1, 2 };
        ReadOnlySpan<int> perimeter = stackalloc int[] { 0, 1, 1, 2, 2, 0 };
        for (int index = 0; index < mesh.Triangles.Length / 3; index++)
        {
            mesh.GetGeometryTriangleVertices(index, out triangle[0], out triangle[1], out triangle[2]);
            if (WideOrientedBox.DoesConvexHullPenetratePrism(mesh.GeometryFrame, triangle, face, perimeter,
                    prism, offsets, planar.MixedHalfThickness))
            {
                penetrates = true;
                break;
            }
        }
        return PhysicsQueryExecutionStatus.Completed;
    }
}
