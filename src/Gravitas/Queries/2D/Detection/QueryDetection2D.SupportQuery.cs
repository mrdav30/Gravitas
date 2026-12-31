//=======================================================================
// QueryDetection2D.SupportQuery.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;

namespace Gravitas.Queries;

/// <content>Finds eligible support hits on planar collider shapes and compound parts.</content>
internal static partial class QueryDetection2D
{
    internal static PhysicsQueryExecutionStatus ReserveSupportGeometry(LSCollider2D collider, ref PhysicsQueryMeter meter)
    {
        if (collider is not LSCompoundCollider2D compound)
            return ReserveLeafSupportGeometry(collider, ref meter);

        int partCount = compound.PartCount;
        // Authored compounds are flat. Reserve one visit here and one in ConsiderSupport for each part.
        if (!meter.ChargeGeometry(2UL * (ulong)partCount))
            return PhysicsQueryExecutionStatus.WorkBudgetExceeded;

        for (int i = 0; i < partCount; i++)
        {
            var status = ReserveLeafSupportGeometry(compound.GetPartCollider(i), ref meter);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
        }
        return PhysicsQueryExecutionStatus.Completed;
    }

    private static PhysicsQueryExecutionStatus ReserveLeafSupportGeometry(LSCollider2D collider, ref PhysicsQueryMeter meter)
    {
        // One fixed centered-axis overlap kernel, then the circle quadratic or
        // capsule's finite side and two cap intervals. Allow a fixed witness step.
        ulong cost = collider switch
        {
            LSCircleCollider2D => 3,
            LSCapsuleCollider2D => 5,
            LSAABBoxCollider2D => ConvexSupportGeometry(4) + 8,
            // Compounds contain only the four native planar leaves.
            _ => ConvexSupportGeometry(((LSPolygonCollider2D)collider).Count)
        };
        return meter.ChargeGeometry(cost)
            ? PhysicsQueryExecutionStatus.Completed
            : PhysicsQueryExecutionStatus.WorkBudgetExceeded;
    }

    private static ulong ConvexSupportGeometry(int vertexCount)
    {
        // Circle contact tests up to N edge axes with N projections each, visits
        // N closest-vertex candidates, and projects N vertices on up to two more
        // axes. Depth refinement is at most 63 steps in the nonnegative raw domain.
        // On contact, support reduction takes at most three passes and containment
        // at most three (including degenerate bounds). Otherwise, the sweep tests
        // N edges: four endpoint sweeps with three features each, plus an axis
        // intersection per edge. Its witness reduction takes at most three passes.
        // Reserve the larger continuation: 17N instead of 6N, plus fixed setup
        // and witness work. The box also writes four offsets per kernel call.
        // N originates in an int-sized span, so N² + 21N + 67 fits in ulong.
        ulong vertices = (ulong)vertexCount;
        return vertices * vertices + 21UL * vertices + 63UL + 4UL;
    }

    internal static void ConsiderSupport(in Physics2DSupportQuery request, Vector2d end,
        LSCollider2D collider, ref Physics2DSupportHit closest)
    {
        if (collider is not LSCompoundCollider2D compound)
        {
            ConsiderLeaf(request, end, collider, collider, default, ref closest);
            return;
        }

        // Rank each part by its owner's registration order. Equal hits keep the first authored part.
        for (int i = 0; i < compound.PartCount; i++)
            ConsiderLeaf(request, end, compound, compound.GetPartCollider(i), compound.GetPartIdAt(i), ref closest);
    }

    private static void ConsiderLeaf(in Physics2DSupportQuery request, Vector2d end,
        LSCollider2D owner, LSCollider2D leaf, CompoundPartId partId, ref Physics2DSupportHit closest)
    {
        if (!TryFindLeafSupport(request, end, leaf, out var hit))
            return;

        Fixed64 dot = Vector2d.Dot(hit.Normal, request.Up);
        if (dot < request.MinimumNormalDot)
            return;

        var current = closest.Hit;
        if (current.Collider != null && !ComesBefore(request, owner, hit.Distance, dot, current))
            return;

        // The owner supplies registration and motion. Only the selected leaf knows its material.
        closest = new Physics2DSupportHit(
            new Physics2DHit(owner, hit.Anchor, hit.Normal, hit.Distance),
            owner.Context.FrameCount, leaf.Material, partId);
    }

    private static bool ComesBefore(in Physics2DSupportQuery request, LSCollider2D owner,
        Fixed64 distance, Fixed64 dot, in Physics2DHit current)
    {
        if (request.PreferredNormalDot != request.MinimumNormalDot)
        {
            int tier = PhysicsHitSelectionPolicy.PreferSupport(
                dot, Vector2d.Dot(current.Normal, request.Up), request.PreferredNormalDot);
            if (tier != 0)
                return tier < 0;
        }

        return PhysicsHitSelectionPolicy.SupportComesBefore(distance, owner, current.Distance, current.Collider);
    }

    private static bool TryFindLeafSupport(in Physics2DSupportQuery request, Vector2d end,
        LSCollider2D collider, out Physics2DHit hit)
    {
        // The public generic sweep intentionally rejects tiny segments. Support has
        // an authored direction/distance and must also recognize stationary contact.
        if (collider is LSAABBoxCollider2D box
            && TryGetCircleBoxFaceHit(request.Center, -request.Up, segmentLength: null, request.Radius, box, out hit))
        {
            // A compound's bounds can admit a part beyond the probe's endpoint.
            return hit.Distance <= request.Distance;
        }

        bool found = TryOverlapCircle(request.Center, request.Radius, collider, out hit);
        if (found)
            hit = new Physics2DHit(collider, hit.Anchor, hit.Normal, Fixed64.Zero);
        else
        {
            found = collider switch
            {
                LSCircleCollider2D circle => TrySweepCircleCircle(request.Center, end, request.Distance,
                    request.Radius, circle, circle.Center, out hit),
                LSCapsuleCollider2D capsule => TrySweepCircleCapsule(request.Center, end, request.Distance,
                    request.Radius, capsule, capsule.Center, out hit),
                _ => TrySweepCircleConvex(request.Center, -request.Up, request.Distance,
                    request.Radius, collider, out hit)
            };
        }
        return found;
    }
}
