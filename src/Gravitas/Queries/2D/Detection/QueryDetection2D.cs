//=======================================================================
// QueryDetection2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;

namespace Gravitas.Queries;

/// <summary>
/// Deterministic pure 2D shape checks used by query services.
/// </summary>
/// <content>Owns overlap, raycast and circle-sweep detection for pure 2D shapes.</content>
internal static partial class QueryDetection2D
{
    internal static bool TryOverlapCircle(
        Vector2d center,
        Fixed64 radius,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        ChronicleGuard.ThrowIfArgument(radius < Fixed64.Zero, nameof(radius), "2D query radius cannot be negative.");

        if (collider is LSCompoundCollider2D compound)
            return TryOverlapCircleCompound(center, radius, compound, out hit);
        if (collider is LSCircleCollider2D circle)
            return TryOverlapCircleCenteredCapsule(
                center,
                radius,
                circle.Center,
                circle.Rotation,
                Fixed64.Zero,
                circle.ScaledRadius,
                Vector2d.Right,
                circle,
                out hit);
        if (collider is LSCapsuleCollider2D capsule)
            return TryOverlapCircleCenteredCapsule(
                center,
                radius,
                capsule.Center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                capsule.WorldAxis.RotatedRight,
                capsule,
                out hit);
        if (collider is not IConvexVertexSource2D)
        {
            hit = default;
            return false;
        }

        Span<Vector2d> scratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> vertexOffsets =
            GetConvexVertexOffsets(collider, scratch);
        if (!FixedConvex2dRelations.TryGetCircleContact(
                center,
                Fixed64.Zero,
                radius,
                collider.Center,
                collider.ConvexRotation,
                vertexOffsets,
                out _,
                out FixedPointAnchor2d contactAnchor,
                out Vector2d circleToColliderNormal,
                out Fixed64 depth,
                out _))
        {
            hit = default;
            return false;
        }

        bool containsCenter = FixedConvex2dRelations.ContainsPoint(
            center,
            collider.Center,
            collider.ConvexRotation,
            vertexOffsets);
        Fixed64 distance = Fixed64.Zero;
        Vector2d normal = -circleToColliderNormal;
        if (!containsCenter)
            distance = radius - depth;

        hit = new Physics2DHit(
            collider,
            new ContactAnchor2D(contactAnchor),
            normal,
            distance);
        return true;
    }

    private static bool TryOverlapCircleCenteredCapsule(
        Vector2d queryCenter,
        Fixed64 queryRadius,
        Vector2d targetCenter,
        Fixed64 targetRotation,
        Fixed64 targetAxisLength,
        Fixed64 targetRadius,
        Vector2d targetFallbackNormal,
        LSCollider2D target,
        out Physics2DHit hit)
    {
        // Point cores can reject AABB corner misses without constructing
        // capsule witnesses. Retain the wide path if the radius sum overflows.
        bool pointCore = targetAxisLength == Fixed64.Zero;
        if (pointCore && Fixed64.TryAdd(queryRadius, targetRadius, out Fixed64 reach)
            && !queryCenter.CheckDistance(targetCenter, reach))
        {
            hit = default;
            return false;
        }

        if (!FixedSegment2d.TryGetCenteredCapsulesContact(
                queryCenter,
                Fixed64.Zero,
                Fixed64.Zero,
                queryRadius,
                targetCenter,
                targetRotation,
                targetAxisLength,
                targetRadius,
                -targetFallbackNormal,
                out FixedContactAnchors2d contact))
        {
            hit = default;
            return false;
        }

        // For two point cores the raw centre distance is the square root of an
        // integer, never a half-raw tie. Subtracting the rounded depth therefore
        // preserves the surface distance. A finite axis can produce exact ties.
        Fixed64 distance = pointCore
            ? FixedMath.Max(Fixed64.Zero, queryRadius - contact.Depth)
            : FixedSegment2d.GetDistanceToCenteredCapsule(
                queryCenter, targetCenter, targetRotation, targetAxisLength, targetRadius);

        hit = new Physics2DHit(
            target,
            new ContactAnchor2D(contact.SecondAnchor),
            -contact.Normal,
            distance);
        return true;
    }

    internal static bool TryOverlapPolygon(
        ReadOnlySpan<Vector2d> vertices,
        Vector2d center,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        return TryOverlapConvexArea(center, vertices, collider, out hit);
    }

    internal static Vector2d ValidateAabbSize(Vector2d size)
    {
        ChronicleGuard.ThrowIfArgument(
            size.X <= Fixed64.Zero || size.Y <= Fixed64.Zero,
            nameof(size),
            "2D AABB query size components must be greater than zero.");
        Vector2d halfExtents = size * Fixed64.Half;
        ColliderGeometryPolicy.ValidateReach(halfExtents, nameof(size));
        return halfExtents;
    }

    internal static void ValidateConvexQueryPolygon(ReadOnlySpan<Vector2d> vertices)
    {
        ChronicleGuard.ThrowIfArgument(vertices.Length < 3, nameof(vertices), "2D polygon query must contain at least three vertices.");
        ChronicleGuard.ThrowIfArgument(
            !FixedConvex2dRelations.IsStrictlyConvex(vertices),
            nameof(vertices),
            "2D polygon query vertices must form a strictly convex boundary.");
        ColliderGeometryPolicy.ValidateWorldPolygonReach(vertices);
    }

    internal static Vector2d CalculateAverageCenter(ReadOnlySpan<Vector2d> vertices) =>
        Vector2d.GetAverage(vertices);

    internal static bool TryRaycast(Vector2d start, Vector2d end, LSCollider2D collider, out Physics2DHit hit)
    {
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment))
        {
            hit = default;
            return false;
        }

        if (segment == Vector2d.Zero || !SegmentBoundsOverlap(start, end, collider))
        {
            hit = default;
            return false;
        }

        if (!Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength))
        {
            hit = default;
            return false;
        }

        return TryRaycastPrepared(start, end, segment, segmentLength, collider, out hit);
    }

    // The caller has admitted the exact endpoint difference and its positive,
    // representable length. Keep shape bounds checks local to each compound part.
    internal static bool TryRaycast(
        Vector2d start, Vector2d end, Vector2d segment, Fixed64 segmentLength,
        LSCollider2D collider, out Physics2DHit hit)
    {
        if (!SegmentBoundsOverlap(start, end, collider))
        {
            hit = default;
            return false;
        }

        return TryRaycastPrepared(start, end, segment, segmentLength, collider, out hit);
    }

    private static bool TryRaycastPrepared(
        Vector2d start, Vector2d end, Vector2d segment, Fixed64 segmentLength,
        LSCollider2D collider, out Physics2DHit hit)
    {
        if (collider is LSCompoundCollider2D compound)
            return TryRaycastCompound(start, end, segment, segmentLength, compound, out hit);

        if (ContainsPointExact(collider, start))
        {
            // A contained ray has no entry normal. Reuse point/shape geometry
            // to describe an actual separating surface without contact anchors,
            // while retaining the ray's zero-distance/start-point contract.
            if (!TryGetContainedRayNormal(start, collider, out Vector2d normal))
            {
                hit = default;
                return false;
            }
            hit = new Physics2DHit(
                collider,
                start,
                normal,
                Fixed64.Zero);
            return true;
        }

        if (collider is LSCircleCollider2D circle)
            return TryRaycastCircle(start, end, segmentLength, circle, out hit);
        if (collider is LSCapsuleCollider2D capsule)
            return TryRaycastCapsule(start, end, segmentLength, capsule, out hit);
        if (collider is not LSAABBoxCollider2D
            && collider is not LSPolygonCollider2D)
        {
            hit = default;
            return false;
        }

        return TryRaycastConvex(start, segment, segmentLength, collider, out hit);
    }

    internal static bool TrySweepCircle(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment))
        {
            hit = default;
            return false;
        }

        if (segment == Vector2d.Zero || !SweepBoundsOverlap(start, end, radius, collider))
        {
            hit = default;
            return false;
        }

        if (!Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon)
        {
            hit = default;
            return false;
        }

        return TrySweepCirclePrepared(start, end, segment, segmentLength, radius, collider, out hit);
    }

    // Generic sweeps admit travel greater than Epsilon. Authored support queries
    // retain their separate distance domain and stationary-contact semantics.
    internal static bool TrySweepCircle(
        Vector2d start, Vector2d end, Vector2d segment, Fixed64 segmentLength,
        Fixed64 radius, LSCollider2D collider, out Physics2DHit hit)
    {
        if (!SweepBoundsOverlap(start, end, radius, collider))
        {
            hit = default;
            return false;
        }

        return TrySweepCirclePrepared(start, end, segment, segmentLength, radius, collider, out hit);
    }

    private static bool TrySweepCirclePrepared(
        Vector2d start, Vector2d end, Vector2d segment, Fixed64 segmentLength,
        Fixed64 radius, LSCollider2D collider, out Physics2DHit hit)
    {
        if (collider is LSCompoundCollider2D compound)
            return TrySweepCircleCompound(start, end, segment, segmentLength, radius, compound, out hit);

        if (collider is LSAABBoxCollider2D box
            && TryGetCircleBoxFaceHit(start, segment, segmentLength, radius, box, out hit))
            return true;

        if (TryOverlapCircle(start, radius, collider, out Physics2DHit overlapHit))
        {
            hit = new Physics2DHit(collider, overlapHit.Anchor, overlapHit.Normal, Fixed64.Zero);
            return true;
        }

        if (collider is LSCircleCollider2D or LSCapsuleCollider2D)
        {
            // These interval solvers use endpoints. Translate only the axes on
            // which the relative endpoint exceeded the coordinate domain.
            Vector2d center = collider.Center;
            ContinuousCollisionSweepRange.RebaseSweepAxis(ref start.X, ref end.X, segment.X, ref center.X);
            ContinuousCollisionSweepRange.RebaseSweepAxis(ref start.Y, ref end.Y, segment.Y, ref center.Y);
            return collider is LSCircleCollider2D circle
                ? TrySweepCircleCircle(start, end, segmentLength, radius, circle, center, out hit)
                : TrySweepCircleCapsule(start, end, segmentLength, radius, (LSCapsuleCollider2D)collider, center, out hit);
        }

        if (collider is not LSAABBoxCollider2D
            && collider is not LSPolygonCollider2D)
        {
            hit = default;
            return false;
        }

        return TrySweepCircleConvex(start, segment, segmentLength, radius, collider, out hit,
            authoredDisplacement: true);
    }

    // SweepBoundsOverlap has checked reach. Support supplies a unit direction
    // and checks its own travel limit. Only segments can take the oblique path.
    private static bool TryGetCircleBoxFaceHit(
        Vector2d start, Vector2d travel, Fixed64? segmentLength,
        Fixed64 radius, LSAABBoxCollider2D box, out Physics2DHit hit)
    {
        hit = default;
        int axis = travel.X.Abs() >= travel.Y.Abs() ? 0 : 1;
        int tangent = 1 - axis;
        Vector2d center = box.Center;
        Vector2d half = box.ScaledHalfExtents;
        Fixed64 lateral = start[tangent] - center[tangent];
        Fixed64 clearance = half[tangent] - radius;
        if (radius <= Fixed64.Zero || lateral.Abs() >= clearance)
            return false;

        // Subtract the two supports without rounding or clipping a world point.
        // An unrepresentable gap returns zero and takes the overlap path too.
        bool forward = travel[axis] > Fixed64.Zero;
        _ = Fixed64.TrySubtractSums(forward ? center[axis] : start[axis], -half[axis],
            forward ? start[axis] : center[axis], radius, out Fixed64 distance);
        if (distance <= Fixed64.Zero || !TryProjectBoxFaceHit(
                travel[axis].Abs(), travel[tangent], segmentLength, clearance, ref distance, ref lateral))
            return false;

        Vector2d normal = Vector2d.Zero;
        normal[axis] = forward ? -Fixed64.One : Fixed64.One;
        Vector2d offset = Vector2d.Zero;
        offset[axis] = normal[axis] * half[axis];
        offset[tangent] = lateral;
        hit = new Physics2DHit(box, new ContactAnchor2D(center, offset), normal, distance);
        return true;
    }

    private static bool TryProjectBoxFaceHit(
        Fixed64 advance, Fixed64 drift, Fixed64? segmentLength, Fixed64 clearance,
        ref Fixed64 distance, ref Fixed64 lateral)
    {
        if (drift == Fixed64.Zero)
            return advance == (segmentLength ?? Fixed64.One);

        // Strict clearance at both ends excludes every corner along the chord.
        // A near-unit length can snap below the axial component. In that case
        // let the general solver reconstruct the normal at the rounded distance.
        if (segmentLength is not Fixed64 length || advance > length || (lateral + drift).Abs() >= clearance)
            return false;

        // Bounds admission proves gap <= advance, so both ratios fit. Match the
        // convex solver: round the distance, then translate at that distance.
        _ = Fixed64.TryMultiplyDivide(distance, length, advance, out distance);
        _ = Fixed64.TryMultiplyDivide(drift, distance, length, out Fixed64 shift);
        lateral += shift;
        return true;
    }

    internal static bool TrySweepMoverShape(
        LSCollider2D mover,
        Vector2d displacement,
        LSCollider2D target,
        out Physics2DHit hit)
    {
        ChronicleGuard.ThrowIfNull(mover, nameof(mover));
        ChronicleGuard.ThrowIfNull(target, nameof(target));

        if (!Vector2d.TryGetMagnitude(displacement, out Fixed64 displacementLength)
            || displacementLength <= Fixed64.Epsilon)
        {
            hit = default;
            return false;
        }

        if (mover is LSCompoundCollider2D moverCompound)
            return TrySweepMoverCompound(moverCompound, displacement, target, out hit);

        if (target is LSCompoundCollider2D targetCompound)
            return TrySweepMoverAgainstCompound(mover, displacement, targetCompound, out hit);

        // Only the bounds may saturate. The exact sweep keeps the full relative chord.
        if (mover is LSCircleCollider2D circle)
            return TrySweepCircle(circle.Center, circle.Center + displacement, displacement,
                displacementLength, circle.ScaledRadius, target, out hit);
        if (mover is LSCapsuleCollider2D moverCapsule)
            return TrySweepCapsuleMover(
                moverCapsule,
                displacement,
                displacementLength,
                target,
                out hit);

        if (target is LSCircleCollider2D targetCircle)
            return TrySweepConvexMoverAgainstCircle(mover, displacement, displacementLength, targetCircle, out hit);
        if (target is LSCapsuleCollider2D targetCapsule)
            return TrySweepConvexMoverAgainstCapsule(
                mover,
                displacement,
                displacementLength,
                targetCapsule,
                out hit);

        return TrySweepConvexMoverAgainstConvex(
            mover,
            displacement,
            displacementLength,
            target,
            out hit);
    }

    private static bool TryRaycastCircle(
        Vector2d start,
        Vector2d end,
        Fixed64 segmentLength,
        LSCircleCollider2D circle,
        out Physics2DHit hit)
    {
        var query = new FixedSegment2d(start, end);
        if (!query.TryGetCircleIntersectionDistanceInterval(
                new FixedBoundCircle(circle.Center, circle.ScaledRadius),
                segmentLength,
                out Fixed64 distance,
                out _))
        {
            hit = default;
            return false;
        }

        Vector2d point = query.GetPointAtDistance(distance, segmentLength);
        Vector2d normal = Vector2d.GetDirection(circle.Center, point);
        hit = new Physics2DHit(
            circle,
            new ContactAnchor2D(
                circle.Center,
                normal * circle.ScaledRadius),
            normal,
            distance);
        return true;
    }

    private static bool TrySweepCircleCircle(
        Vector2d start,
        Vector2d end,
        Fixed64 segmentLength,
        Fixed64 radius,
        LSCircleCollider2D circle,
        Vector2d center,
        out Physics2DHit hit)
    {
        var query = new FixedSegment2d(start, end);
        if (!query.TryGetCircleIntersectionDistanceInterval(
                new FixedBoundCircle(center, circle.ScaledRadius),
                radius,
                segmentLength,
                out Fixed64 distance,
                out _,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        Vector2d sweptCenter = query.GetPointAtDistance(distance, segmentLength);
        Vector2d normal = Vector2d.GetDirection(center, sweptCenter);
        hit = new Physics2DHit(
            circle,
            new ContactAnchor2D(
                circle.Center,
                normal * circle.ScaledRadius),
            normal,
            distance);
        return true;
    }

    private static bool TryRaycastCapsule(
        Vector2d start,
        Vector2d end,
        Fixed64 segmentLength,
        LSCapsuleCollider2D capsule,
        out Physics2DHit hit)
    {
        var query = new FixedSegment2d(start, end);
        if (!query.TryGetCapsuleIntersectionDistanceInterval(
                capsule.Center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                Fixed64.Zero,
                segmentLength,
                out Fixed64 distance,
                out _,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        Vector2d pointOnRay = query.GetPointAtDistance(distance, segmentLength);
        Vector2d normal = capsule.GetNormalFromCenteredAxis(pointOnRay);
        hit = new Physics2DHit(
            capsule,
            ContactAnchor2D.FromWorldPoint(pointOnRay),
            normal,
            distance);
        return true;
    }

    private static bool TrySweepCircleCapsule(
        Vector2d start,
        Vector2d end,
        Fixed64 segmentLength,
        Fixed64 radius,
        LSCapsuleCollider2D capsule,
        Vector2d center,
        out Physics2DHit hit)
    {
        var query = new FixedSegment2d(start, end);
        if (!query.TryGetCapsuleIntersectionDistanceInterval(
                center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                radius,
                segmentLength,
                out Fixed64 distance,
                out _,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        Vector2d sweptCenter = query.GetPointAtDistance(distance, segmentLength);
        Vector2d normal = capsule.GetNormalFromCenteredAxis(sweptCenter, center);
        ContactAnchor2D anchor = TryOffsetPoint(sweptCenter, -normal, radius, out Vector2d point)
            ? ContactAnchor2D.FromWorldPoint(point)
            : new ContactAnchor2D(sweptCenter, -normal * radius);
        if (center != capsule.Center)
        {
            // Rebase after the fused offset calculation so half-raw ties round
            // exactly as they do for an in-domain sweep. Shape reach bounds the offset.
            _ = anchor.TryGetOffsetFrom(center, out Vector2d offset);
            anchor = new ContactAnchor2D(capsule.Center, offset);
        }

        hit = new Physics2DHit(capsule, anchor, normal, distance);
        return true;
    }

    private static bool TryOverlapCircleCompound(
        Vector2d center,
        Fixed64 radius,
        LSCompoundCollider2D compound,
        out Physics2DHit hit)
    {
        bool found = false;
        Physics2DHit best = default;

        for (int i = 0; i < compound.PartCount; i++)
        {
            LSCollider2D part = compound.GetPartCollider(i);
            if (!TryOverlapCircle(center, radius, part, out Physics2DHit candidate))
                continue;

            TryKeepEarlierHit(candidate, ref found, ref best);
        }

        if (!found)
        {
            hit = default;
            return false;
        }

        hit = new Physics2DHit(compound, best.Anchor, best.Normal, best.Distance);
        return true;
    }

    private static bool TryOverlapConvexArea(
        Vector2d center,
        ReadOnlySpan<Vector2d> vertices,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        if (collider is LSCompoundCollider2D compound)
            return TryOverlapConvexAreaCompound(center, vertices, compound, out hit);

        return collider switch
        {
            LSCircleCollider2D circle =>
                TryOverlapConvexAreaCircle(center, vertices, circle, out hit),
            LSCapsuleCollider2D capsule =>
                TryOverlapConvexAreaCapsule(center, vertices, capsule, out hit),
            _ => TryOverlapConvexAreaConvex(center, vertices, collider, out hit)
        };
    }

    private static bool TryOverlapConvexAreaCompound(
        Vector2d center,
        ReadOnlySpan<Vector2d> vertices,
        LSCompoundCollider2D compound,
        out Physics2DHit hit)
    {
        bool found = false;
        Physics2DHit best = default;
        for (int i = 0; i < compound.PartCount; i++)
        {
            LSCollider2D part = compound.GetPartCollider(i);
            if (!TryOverlapConvexArea(center, vertices, part, out Physics2DHit candidate))
                continue;

            TryKeepEarlierHit(candidate, ref found, ref best);
        }

        if (!found)
        {
            hit = default;
            return false;
        }

        hit = new Physics2DHit(compound, best.Anchor, best.Normal, best.Distance);
        return true;
    }

    private static bool TryOverlapConvexAreaCircle(
        Vector2d center,
        ReadOnlySpan<Vector2d> vertices,
        LSCircleCollider2D circle,
        out Physics2DHit hit)
    {
        if (!FixedConvex2dRelations.TryGetCircleContact(
                circle.Center,
                circle.Rotation,
                circle.ScaledRadius,
                Vector2d.Zero,
                Fixed64.Zero,
                vertices,
                out _,
                out _,
                out _,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        return TryBuildCenteredCapsuleAreaHit(
            center,
            circle.Center,
            circle.Rotation,
            Fixed64.Zero,
            circle.ScaledRadius,
            circle,
            out hit);
    }

    private static bool TryOverlapConvexAreaCapsule(
        Vector2d center,
        ReadOnlySpan<Vector2d> vertices,
        LSCapsuleCollider2D capsule,
        out Physics2DHit hit)
    {
        if (!FixedSegment2d.TryGetCenteredCapsuleConvexMinimumTranslation(
                capsule.Center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                Vector2d.Zero,
                vertices,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        return TryBuildCenteredCapsuleAreaHit(
            center,
            capsule.Center,
            capsule.Rotation,
            capsule.AxisLength,
            capsule.ScaledRadius,
            capsule,
            out hit);
    }

    private static bool TryOverlapConvexAreaConvex(
        Vector2d center,
        ReadOnlySpan<Vector2d> vertices,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        Span<Vector2d> targetScratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> targetOffsets =
            GetConvexVertexOffsets(collider, targetScratch);
        Span<FixedPointAnchor2d> queryContacts =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> targetContacts =
            stackalloc FixedPointAnchor2d[2];
        if (!FixedConvex2dRelations.TryGetConvexContacts(
                Vector2d.Zero,
                Fixed64.Zero,
                vertices,
                collider.Center,
                collider.ConvexRotation,
                targetOffsets,
                queryContacts,
                targetContacts,
                out _,
                out _,
                out _,
                out _))
        {
            hit = default;
            return false;
        }

        return TryBuildConvexAreaHit(
            center,
            collider,
            targetOffsets,
            out hit);
    }

    private static bool TryBuildCenteredCapsuleAreaHit(
        Vector2d queryCenter,
        Vector2d targetCenter,
        Fixed64 targetRotation,
        Fixed64 targetAxisLength,
        Fixed64 targetRadius,
        LSCollider2D target,
        out Physics2DHit hit)
    {
        bool containsCenter = FixedSegment2d.ContainsPointInCenteredCapsule(
            queryCenter,
            targetCenter,
            targetRotation,
            targetAxisLength,
            targetRadius,
            Fixed64.Zero);
        if (containsCenter)
        {
            hit = new Physics2DHit(
                target,
                ContactAnchor2D.FromWorldPoint(queryCenter),
                ResolveQueryFallbackNormal(queryCenter, targetCenter),
                Fixed64.Zero);
            return true;
        }

        Vector2d normal = FixedSegment2d.GetDirectionFromCenteredAxis(
            queryCenter,
            targetCenter,
            targetRotation,
            targetAxisLength);

        hit = new Physics2DHit(
            target,
            new ContactAnchor2D(
                GetCenteredCapsuleSurfaceAnchor(
                    queryCenter,
                    targetCenter,
                    targetRotation,
                    targetAxisLength,
                    targetRadius,
                    normal)),
            normal,
            FixedSegment2d.GetDistanceToCenteredCapsule(
                queryCenter,
                targetCenter,
                targetRotation,
                targetAxisLength,
                targetRadius));
        return true;
    }

    private static FixedPointAnchor2d GetCenteredCapsuleSurfaceAnchor(
        Vector2d point,
        Vector2d center,
        Fixed64 rotation,
        Fixed64 axisLength,
        Fixed64 radius,
        Vector2d worldNormal)
    {
        // A unit rotation preserves the admitted normalized direction.
        _ = Vector2d.TryRotate(
            worldNormal,
            -rotation,
            out Vector2d localNormal);
        return FixedSegment2d.GetSurfaceAnchorOnCenteredCapsule(
            point,
            center,
            rotation,
            Vector2d.Forward,
            axisLength,
            radius,
            localNormal.Normalized);
    }

    private static bool TryBuildConvexAreaHit(
        Vector2d queryCenter,
        LSCollider2D target,
        ReadOnlySpan<Vector2d> targetVertexOffsets,
        out Physics2DHit hit)
    {
        if (FixedConvex2dRelations.ContainsPoint(
                queryCenter,
                target.Center,
                target.ConvexRotation,
                targetVertexOffsets))
        {
            hit = new Physics2DHit(
                target,
                ContactAnchor2D.FromWorldPoint(queryCenter),
                ResolveQueryFallbackNormal(queryCenter, target.Center),
                Fixed64.Zero);
            return true;
        }

        FixedPointAnchor2d targetAnchor =
            FixedConvex2dRelations.GetClosestPointAnchor(
                queryCenter,
                target.Center,
                target.ConvexRotation,
                targetVertexOffsets);

        var anchor = new ContactAnchor2D(targetAnchor);
        if (!anchor.TryGetOffsetFrom(queryCenter, out Vector2d centerToTarget)
            || !Vector2d.TryGetMagnitude(centerToTarget, out Fixed64 distance))
        {
            hit = default;
            return false;
        }

        Vector2d normal = -centerToTarget / distance;
        hit = new Physics2DHit(target, anchor, normal, distance);
        return true;
    }

    private static bool TryRaycastConvex(
        Vector2d start,
        Vector2d direction,
        Fixed64 segmentLength,
        LSCollider2D collider,
        out Physics2DHit hit)
    {
        Span<Vector2d> scratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> vertexOffsets =
            GetConvexVertexOffsets(collider, scratch);
        if (!FixedConvex2dRelations.TryGetSweptCenteredCapsuleFirstDistanceCore(
                start,
                Vector2d.Right,
                Fixed64.Zero,
                Fixed64.Zero,
                direction,
                segmentLength,
                collider.Center,
                collider.ConvexRotation,
                vertexOffsets,
                out Fixed64 distance,
                out Vector2d normal,
                out Vector2d contactOffset,
                authoredDisplacement: true))
        {
            hit = default;
            return false;
        }

        hit = new Physics2DHit(
            collider,
            new ContactAnchor2D(new FixedPointAnchor2d(collider.Center, collider.ConvexRotation, contactOffset)),
            normal,
            distance);
        return true;
    }

    private static bool TrySweepCircleConvex(
        Vector2d start,
        Vector2d direction,
        Fixed64 segmentLength,
        Fixed64 radius,
        LSCollider2D collider,
        out Physics2DHit hit,
        bool authoredDisplacement = false)
    {
        Span<Vector2d> scratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> vertexOffsets =
            GetConvexVertexOffsets(collider, scratch);
        if (!FixedConvex2dRelations.TryGetSweptCenteredCapsuleFirstDistanceCore(
                start,
                Vector2d.Right,
                Fixed64.Zero,
                radius,
                direction,
                segmentLength,
                collider.Center,
                collider.ConvexRotation,
                vertexOffsets,
                out Fixed64 distance,
                out Vector2d normal,
                out Vector2d contactOffset,
                authoredDisplacement))
        {
            hit = default;
            return false;
        }

        hit = new Physics2DHit(
            collider,
            new ContactAnchor2D(new FixedPointAnchor2d(collider.Center, collider.ConvexRotation, contactOffset)),
            normal,
            distance);
        return true;
    }

    private static bool TrySweepConvexMoverAgainstCircle(
        LSCollider2D mover,
        Vector2d displacement,
        Fixed64 displacementLength,
        LSCircleCollider2D target,
        out Physics2DHit hit)
    {
        if (CollisionDetection2D.TryCollide(mover, target, out Contact2D overlap))
        {
            Vector2d normal = -overlap.Normal;
            hit = new Physics2DHit(
                target,
                overlap.AnchorB,
                normal,
                Fixed64.Zero);
            return true;
        }

        if (!TrySweepCircle(target.Center, target.Center - displacement, -displacement,
                displacementLength, target.ScaledRadius, mover, out Physics2DHit reverseHit))
        {
            hit = default;
            return false;
        }

        Vector2d hitNormal = -reverseHit.Normal;
        hit = new Physics2DHit(
            target,
            new ContactAnchor2D(
                target.Center,
                hitNormal * target.ScaledRadius),
            hitNormal,
            reverseHit.Distance);
        return true;
    }

}
