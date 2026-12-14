//=======================================================================
// CollisionDetectionMixed.PostureClearance.cs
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

/// <content>Classifies cross-dimensional posture clearance before solver contact rounding.</content>
public static partial class CollisionDetectionMixed
{
    internal static PhysicsQueryExecutionStatus CheckPostureCandidatePenetration(
        LSCollider spatial, LSCollider2D planar, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        if (!meter.ChargeGeometry(1))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        if (!spatial.Bounds.Intersects(planar.MixedBounds3D))
            return PhysicsQueryExecutionStatus.Completed;

        if (spatial is LSCompoundCollider compound3D)
        {
            for (int i = 0; i < compound3D.PartCount; i++)
            {
                var status = CheckPostureCandidatePenetration(
                    compound3D.GetPartCollider(i), planar, ref meter, out penetrates);
                if (status != PhysicsQueryExecutionStatus.Completed || penetrates)
                    return status;
            }
            return PhysicsQueryExecutionStatus.Completed;
        }
        if (planar is LSCompoundCollider2D compound2D)
        {
            for (int i = 0; i < compound2D.PartCount; i++)
            {
                var status = CheckPostureCandidatePenetration(
                    spatial, compound2D.GetPartCollider(i), ref meter, out penetrates);
                if (status != PhysicsQueryExecutionStatus.Completed || penetrates)
                    return status;
            }
            return PhysicsQueryExecutionStatus.Completed;
        }

        return CheckPostureLeafPenetration(spatial, planar, ref meter, out penetrates);
    }

    private static PhysicsQueryExecutionStatus CheckPostureLeafPenetration(
        LSCollider spatial, LSCollider2D planar, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        if (!meter.ChargeGeometry(1))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;

        switch (planar)
        {
            case LSCircleCollider2D circle:
                return CheckPostureCircleSlabPenetration(spatial, circle, circle.ScaledRadius, ref meter, out penetrates);
            case LSCapsuleCollider2D capsule when capsule.AxisLength == Fixed64.Zero:
                return CheckPostureCircleSlabPenetration(spatial, capsule, capsule.ScaledRadius, ref meter, out penetrates);
            case LSCapsuleCollider2D capsule when spatial is LSCuboidCollider box && box.Rotation == FixedQuaternion.Identity:
                penetrates = DoesPostureCapsuleSlabPenetrateAlignedBox(capsule, box);
                return PhysicsQueryExecutionStatus.Completed;
            case LSAABBoxCollider2D box:
                penetrates = DoesPostureRoundShapePenetrateBoxSlab(spatial, box);
                return PhysicsQueryExecutionStatus.Completed;
            case LSPolygonCollider2D polygon when spatial is LSSphereCollider sphere:
                // Charge full scans of both the polygon interior and its edges.
                if (!meter.ChargeGeometry(2UL * (ulong)polygon.VertexCount))
                    return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
                penetrates = WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
                    sphere.Center, sphere.ScaledRadius, GetEmbeddedCenter3D(polygon), polygon.ConvexRotation,
                    polygon.ScaledLocalVertices, polygon.MixedHalfThickness);
                return PhysicsQueryExecutionStatus.Completed;
            case LSPolygonCollider2D polygon when spatial is LSCapsuleCollider spatialCapsule:
                // Cover containment, winding, face rejection, and the full boundary.
                ulong vertexCount = (ulong)polygon.VertexCount;
                if (!meter.ChargeGeometry(7 * vertexCount))
                    return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
                penetrates = WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                    spatialCapsule.Center, spatialCapsule.Rotation, Vector3d.Up, spatialCapsule.AxisLength,
                    spatialCapsule.ScaledRadius, GetEmbeddedCenter3D(polygon), polygon.ConvexRotation,
                    polygon.ScaledLocalVertices, polygon.MixedHalfThickness);
                return PhysicsQueryExecutionStatus.Completed;
            default:
                return PhysicsQueryExecutionStatus.UnsupportedGeometry;
        }
    }

    private static PhysicsQueryExecutionStatus CheckPostureCircleSlabPenetration(
        LSCollider spatial, LSCollider2D planar, Fixed64 radius, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        if (spatial is LSMeshCollider && !meter.ChargeGeometry(CollisionDetection.GetPostureLeafWork(spatial) - 1))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;

        // A target can still have its pure-mode committed thickness just
        // after the switch to Mixed. Avoid saturating to a narrower slab.
        if (!Fixed64.TryAdd(planar.MixedHalfThickness, planar.MixedHalfThickness, out Fixed64 height))
            return PhysicsQueryExecutionStatus.Unrepresentable;
        penetrates = CollisionDetection.DoesPostureCylinderPenetrate(
            GetEmbeddedCenter3D(planar), FixedQuaternion.Identity, height, radius, spatial);
        return PhysicsQueryExecutionStatus.Completed;
    }

    private static bool DoesPostureCapsuleSlabPenetrateAlignedBox(LSCapsuleCollider2D capsule, LSCuboidCollider box)
    {
        Vector3d halfExtents = box.OrientedBox.HalfExtents;
        Signed192 yOffset = WideArithmetic.SubtractSigned192(
            Signed192.Raw(capsule.MixedSlabCenterY), Signed192.Raw(box.Center.Y));
        Signed192 yReach = WideArithmetic.AddSigned192(
            Signed192.Raw(capsule.MixedHalfThickness), Signed192.Raw(halfExtents.Y));
        // The two shapes are Cartesian products of their planar footprints and
        // vertical intervals. Both factors must overlap strictly.
        if (WideArithmetic.SubtractSigned192(yOffset, yReach).Sign >= 0
            || WideArithmetic.AddSigned192(yOffset, yReach).Sign <= 0)
            return false;

        Span<Vector2d> offsets = stackalloc Vector2d[4]
        {
            new(-halfExtents.X, -halfExtents.Z),
            new(halfExtents.X, -halfExtents.Z),
            new(halfExtents.X, halfExtents.Z),
            new(-halfExtents.X, halfExtents.Z)
        };
        return FixedSegment2d.DoesCenteredCapsulePenetrateConvex(
            capsule.Center, capsule.Rotation, capsule.AxisLength, capsule.ScaledRadius,
            new Vector2d(box.Center.X, box.Center.Z), Fixed64.Zero, offsets);
    }

    private static bool DoesPostureRoundShapePenetrateBoxSlab(LSCollider spatial, LSAABBoxCollider2D planar)
    {
        Vector3d center = GetEmbeddedCenter3D(planar);
        Vector2d planarHalfExtents = planar.ScaledHalfExtents;
        Vector3d halfExtents = new(planarHalfExtents.X, planar.MixedHalfThickness, planarHalfExtents.Y);

        // A planar box can only be a target. The spatial candidate has
        // already passed bounded sphere/capsule admission.
        if (spatial is LSSphereCollider sphere)
            return WideOrientedBox.DoesSpherePenetrate(
                center, FixedQuaternion.Identity, halfExtents, sphere.Center, sphere.ScaledRadius);

        var capsule = (LSCapsuleCollider)spatial;
        return WideOrientedBox.DoesCenteredCapsulePenetrate(
            center, FixedQuaternion.Identity, halfExtents, capsule.Center, capsule.Rotation,
            Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius);
    }
}
