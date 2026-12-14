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

/// <content>Classifies cross-dimensional penetration before solver contact rounding.</content>
public static partial class CollisionDetectionMixed
{
    /// <summary>Checks for strict penetration between two committed shapes without building a contact manifold.</summary>
    /// <remarks>
    /// Exact touching is clear. This geometry-only check uses the last committed poses and slab thickness,
    /// including compound parts. It ignores triggers, layers, activity, and other pair filters.
    /// Serialize the call with collider mutation.
    /// </remarks>
    /// <param name="collider3D">The spatial collider.</param>
    /// <param name="collider2D">The planar collider with its finite slab.</param>
    /// <param name="budget">Only the geometry allowance is consumed for a supplied pair.</param>
    /// <param name="penetrates">True for positive penetration, false for touch or separation, or null on incomplete execution.</param>
    /// <param name="work">Work charged, including on incomplete execution.</param>
    /// <returns>Completed when the penetration result is authoritative.</returns>
    /// <exception cref="ArgumentNullException">Either collider is null.</exception>
    /// <exception cref="InvalidOperationException">Either collider is unbound.</exception>
    /// <exception cref="ArgumentException">The contexts differ or the committed slab exceeds the Mixed geometry envelope.</exception>
    public static PhysicsQueryExecutionStatus CheckPenetration(
        LSCollider collider3D, LSCollider2D collider2D, in PhysicsQueryBudget budget,
        out bool? penetrates, out PhysicsQueryWork work)
    {
        ChronicleGuard.ThrowIfNull(collider3D, nameof(collider3D));
        ChronicleGuard.ThrowIfNull(collider2D, nameof(collider2D));
        ChronicleGuard.ThrowIfArgument(collider3D.Context != collider2D.Context,
            nameof(collider2D), "Both colliders must belong to the same context.");
        collider2D.ValidateCommittedMixedGeometry();

        var meter = new PhysicsQueryMeter(budget);
        var status = CheckPenetration(collider3D, collider2D, ref meter, out bool hit);
        penetrates = status == PhysicsQueryExecutionStatus.Completed ? hit : null;
        work = meter.Work;
        return status;
    }

    internal static PhysicsQueryExecutionStatus CheckPenetration(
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
                var status = CheckPenetration(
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
                var status = CheckPenetration(
                    spatial, compound2D.GetPartCollider(i), ref meter, out penetrates);
                if (status != PhysicsQueryExecutionStatus.Completed || penetrates)
                    return status;
            }
            return PhysicsQueryExecutionStatus.Completed;
        }

        return CheckLeafPenetration(spatial, planar, ref meter, out penetrates);
    }

    private static PhysicsQueryExecutionStatus CheckLeafPenetration(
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
                penetrates = DoesSlabPenetrateAlignedBox(capsule, box);
                return PhysicsQueryExecutionStatus.Completed;
            case LSCapsuleCollider2D capsule:
                return CheckCapsuleSlabPenetration(spatial, capsule, ref meter, out penetrates);
            case LSAABBoxCollider2D slab when spatial is LSSphereCollider or LSCapsuleCollider:
                penetrates = DoesRoundShapePenetrateBoxSlab(spatial, slab);
                return PhysicsQueryExecutionStatus.Completed;
            default: // AABB or convex polygon prism
                return spatial is LSCuboidCollider or LSMeshCollider
                    ? CheckFlatPolyPenetration(spatial, planar, ref meter, out penetrates)
                    : CheckCurvedPrismPenetration(spatial, planar, ref meter, out penetrates);
        }
    }

    private static PhysicsQueryExecutionStatus CheckCapsuleSlabPenetration(
        LSCollider spatial, LSCapsuleCollider2D slab, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        Vector3d center = GetEmbeddedCenter3D(slab);
        if (spatial is LSSphereCollider or LSCapsuleCollider)
        {
            Fixed64 coreLength = spatial is LSCapsuleCollider capsule ? capsule.AxisLength : Fixed64.Zero;
            penetrates = WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCapsule(
                center, slab.Rotation, slab.AxisLength, slab.ScaledRadius, slab.MixedHalfThickness,
                spatial.Center, spatial.Rotation, coreLength, spatial.ScaledRadius);
        }
        else if (spatial is LSCylinderCollider or LSConeCollider)
        {
            // These targets see an admitted planar posture or a validated
            // committed pair. The Mixed reach limit bounds the full height.
            Fixed64 height = spatial is LSCylinderCollider cylinder ? cylinder.Height : ((LSConeCollider)spatial).Height;
            penetrates = WideFiniteAxisIntersection.DoesCapsuleSlabPenetrateCircularSolid(
                center, slab.Rotation, slab.AxisLength, slab.ScaledRadius, slab.MixedHalfThickness,
                spatial.Center, spatial.Rotation, height, spatial.ScaledRadius, spatial is LSConeCollider);
        }
        else if (spatial is LSCuboidCollider box)
        {
            Span<Vector3d> vertices = stackalloc Vector3d[8];
            WideOrientedBox.GetBoxHullVertices(box.OrientedBox.HalfExtents, vertices);
            penetrates = WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(
                ScaledRigidFrame3d.Rigid(box.Center, box.Rotation), vertices, WideOrientedBox.BoxHullTriangles,
                true, center, slab.Rotation, slab.AxisLength, slab.ScaledRadius, slab.MixedHalfThickness);
        }
        else
        {
            PhysicsMesh mesh = ((LSMeshCollider)spatial).Mesh;
            // Charge the finite triangles and, for a filled hull, one containment scan.
            bool closed = mesh.Mode == MeshColliderMode.Convex && mesh.IsClosedSurface;
            if (!meter.ChargeGeometry((ulong)mesh.Triangles.Length / 3 * (closed ? 2UL : 1UL)))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (BoundsOnlyTouch(spatial.Bounds, slab.MixedBounds3D))
                return PhysicsQueryExecutionStatus.Completed;
            penetrates = WideOrientedBox.DoesConvexHullPenetrateCapsuleSlab(
                mesh.GeometryFrame, mesh.GeometryVertices, mesh.Triangles, closed,
                center, slab.Rotation, slab.AxisLength, slab.ScaledRadius, slab.MixedHalfThickness);
        }
        return PhysicsQueryExecutionStatus.Completed;
    }

    // An open surface can have zero extent inside the slab. Only opposing
    // outer faces at a common, unclipped coordinate prove separation here.
    private static bool BoundsOnlyTouch(in FixedBoundBox mesh, in FixedBoundBox slab)
    {
        static bool Touch(Fixed64 upper, Fixed64 lower) =>
            upper == lower && upper != Fixed64.MaxValue && upper != Fixed64.MinValue;

        return Touch(mesh.Max.X, slab.Min.X) || Touch(slab.Max.X, mesh.Min.X)
            || Touch(mesh.Max.Y, slab.Min.Y) || Touch(slab.Max.Y, mesh.Min.Y)
            || Touch(mesh.Max.Z, slab.Min.Z) || Touch(slab.Max.Z, mesh.Min.Z);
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

    private static bool DoesSlabPenetrateAlignedBox(LSCollider2D planar, LSCuboidCollider box)
    {
        Vector3d halfExtents = box.OrientedBox.HalfExtents;
        Signed192 yOffset = WideArithmetic.SubtractSigned192(
            Signed192.Raw(planar.MixedSlabCenterY), Signed192.Raw(box.Center.Y));
        Signed192 yReach = WideArithmetic.AddSigned192(
            Signed192.Raw(planar.MixedHalfThickness), Signed192.Raw(halfExtents.Y));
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
        Vector2d center = new(box.Center.X, box.Center.Z);
        if (planar is LSCapsuleCollider2D capsule)
            return FixedSegment2d.DoesCenteredCapsulePenetrateConvex(
                capsule.Center, capsule.Rotation, capsule.AxisLength, capsule.ScaledRadius,
                center, Fixed64.Zero, offsets);

        Span<Vector2d> slab = stackalloc Vector2d[4];
        return WideConvex2dRelations.DoConvexesOverlap(center, Fixed64.Zero, offsets,
            planar.Center, planar.ConvexRotation, GetConvexPrismOffsets(planar, slab));
    }

    private static PhysicsQueryExecutionStatus CheckCurvedPrismPenetration(
        LSCollider spatial, LSCollider2D planar, ref PhysicsQueryMeter meter, out bool penetrates)
    {
        penetrates = false;
        // A sphere scans the interior and edges. Other solids also test
        // winding, face visibility and the finite boundary triangles.
        ulong passes = spatial is LSSphereCollider ? 2UL : 7UL;
        if (!meter.ChargeGeometry(passes * (ulong)planar.VertexCount))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        Span<Vector2d> boxOffsets = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> offsets = GetConvexPrismOffsets(planar, boxOffsets);
        Vector3d center = GetEmbeddedCenter3D(planar);
        if (spatial is LSSphereCollider)
            penetrates = WideConvexPrismRelations.DoesSpherePenetrateConvexPrism(
                spatial.Center, spatial.ScaledRadius, center, planar.ConvexRotation, offsets, planar.MixedHalfThickness);
        else if (spatial is LSCapsuleCollider capsule)
            penetrates = WideConvexPrismRelations.DoesCenteredCapsulePenetrateConvexPrism(
                capsule.Center, capsule.Rotation, Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius,
                center, planar.ConvexRotation, offsets, planar.MixedHalfThickness);
        else
        {
            Fixed64 height = spatial is LSCylinderCollider cylinder ? cylinder.Height : ((LSConeCollider)spatial).Height;
            penetrates = WideConvexPrismRelations.DoesCenteredCircularSolidPenetrateConvexPrism(
                spatial.Center, spatial.Rotation, height, spatial.ScaledRadius, spatial is LSConeCollider,
                center, planar.ConvexRotation, offsets, planar.MixedHalfThickness);
        }
        return PhysicsQueryExecutionStatus.Completed;
    }

    private static bool DoesRoundShapePenetrateBoxSlab(LSCollider spatial, LSAABBoxCollider2D planar)
    {
        Vector3d center = GetEmbeddedCenter3D(planar);
        Vector2d planarHalfExtents = planar.ScaledHalfExtents;
        Vector3d halfExtents = new(planarHalfExtents.X, planar.MixedHalfThickness, planarHalfExtents.Y);

        if (spatial is LSSphereCollider sphere)
            return WideOrientedBox.DoesSpherePenetrate(
                center, FixedQuaternion.Identity, halfExtents, sphere.Center, sphere.ScaledRadius);

        var capsule = (LSCapsuleCollider)spatial;
        return WideOrientedBox.DoesCenteredCapsulePenetrate(
            center, FixedQuaternion.Identity, halfExtents, capsule.Center, capsule.Rotation,
            Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius);
    }
}
