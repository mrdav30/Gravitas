//=======================================================================
// CollisionDetection2D.PostureClearance.cs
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

/// <content>Tests planar posture and compound-part candidates for exact penetration.</content>
internal static partial class CollisionDetection2D
{
    // The caller has validated the candidate leaf and the physical pair policy.
    // Bounded posture queries use circle or capsule candidates. Explicit
    // compound edits can test any admitted leaf against the registered root.
    internal static PhysicsQueryExecutionStatus CheckPostureCandidatePenetration(LSCollider2D candidate, LSCollider2D other,
        ref PhysicsQueryMeter meter, bool bounded, out bool penetrates)
    {
        penetrates = false;
        if (bounded && !meter.ChargeGeometry(1))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        if (!BoundsOverlap(candidate, other))
            return PhysicsQueryExecutionStatus.Completed;

        if (other is LSCompoundCollider2D compound)
        {
            // Compound definitions contain leaves, not nested compounds.
            for (int i = 0; i < compound.PartCount; i++)
            {
                if (bounded && !meter.ChargeGeometry(1))
                    return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
                LSCollider2D part = compound.GetPartCollider(i);
                if (!BoundsOverlap(candidate, part))
                    continue;
                var status = CheckPostureLeafPenetration(candidate, part, ref meter, bounded, out penetrates);
                if (status != PhysicsQueryExecutionStatus.Completed || penetrates)
                    return status;
            }
            return PhysicsQueryExecutionStatus.Completed;
        }

        return CheckPostureLeafPenetration(candidate, other, ref meter, bounded, out penetrates);
    }

    private static PhysicsQueryExecutionStatus CheckPostureLeafPenetration(LSCollider2D candidate,
        LSCollider2D other, ref PhysicsQueryMeter meter, bool bounded,
        out bool penetrates)
    {
        penetrates = false;
        if (bounded)
        {
            ulong units = 1;
            if (other is not (LSCircleCollider2D or LSCapsuleCollider2D))
            {
                ulong vertices = (ulong)other.VertexCount;
                // Face axes each project all vertices. Up to three additional axes,
                // the face loop, and the closest-vertex scan each cost another pass.
                units += vertices * (vertices + 5);
                if (other is LSAABBoxCollider2D)
                    units += vertices;
            }
            if (!meter.ChargeGeometry(units))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
        }

        penetrates = DoesPostureLeafPenetrate(candidate, candidate.Center, other);
        return PhysicsQueryExecutionStatus.Completed;
    }

    // A recovery certificate tests the proposed center without publishing a
    // transient collider pose, including polygons and all compound blockers.
    internal static bool DoesPostureCandidatePenetrate(LSCollider2D candidate, Vector2d center, LSCollider2D other)
    {
        if (other is not LSCompoundCollider2D compound)
            return DoesPostureLeafPenetrate(candidate, center, other);

        for (int i = 0; i < compound.PartCount; i++)
        {
            if (DoesPostureLeafPenetrate(candidate, center, compound.GetPartCollider(i)))
                return true;
        }

        return false;
    }

    private static bool DoesPostureLeafPenetrate(LSCollider2D candidate, Vector2d center, LSCollider2D other)
    {
        if (candidate is LSCircleCollider2D circle)
            return DoesPostureCapsulePenetrate(candidate, center, Fixed64.Zero, circle.ScaledRadius, other);
        if (candidate is LSCapsuleCollider2D capsule)
            return DoesPostureCapsulePenetrate(candidate, center, capsule.AxisLength, capsule.ScaledRadius, other);
        Span<Vector2d> scratch = stackalloc Vector2d[4], otherScratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> vertices = GetConvexVertexOffsets(candidate, scratch);
        if (other is LSCircleCollider2D otherCircle)
            return FixedSegment2d.DoesCenteredCapsulePenetrateConvex(other.Center, other.Rotation, Fixed64.Zero,
                otherCircle.ScaledRadius, center, candidate.ConvexRotation, vertices);
        if (other is LSCapsuleCollider2D otherCapsule)
            return FixedSegment2d.DoesCenteredCapsulePenetrateConvex(other.Center, other.Rotation, otherCapsule.AxisLength,
                otherCapsule.ScaledRadius, center, candidate.ConvexRotation, vertices);
        return WideConvex2dRelations.DoConvexesOverlap(center, candidate.ConvexRotation, vertices,
            other.Center, other.ConvexRotation, GetConvexVertexOffsets(other, otherScratch));
    }

    private static bool DoesPostureCapsulePenetrate(
        LSCollider2D candidate, Vector2d center, Fixed64 axisLength, Fixed64 radius, LSCollider2D other)
    {
        if (other is LSCircleCollider2D circle)
        {
            return FixedSegment2d.DoCenteredCapsulesOverlapStrict(
                center, candidate.Rotation, axisLength, radius,
                circle.Center, circle.Rotation, Fixed64.Zero, circle.ScaledRadius);
        }
        if (other is LSCapsuleCollider2D capsule)
        {
            return FixedSegment2d.DoCenteredCapsulesOverlapStrict(
                center, candidate.Rotation, axisLength, radius,
                capsule.Center, capsule.Rotation, capsule.AxisLength, capsule.ScaledRadius);
        }

        Span<Vector2d> scratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> vertices = GetConvexVertexOffsets(other, scratch);
        return FixedSegment2d.DoesCenteredCapsulePenetrateConvex(
            center, candidate.Rotation, axisLength, radius,
            other.Center, other.ConvexRotation, vertices);
    }
}
