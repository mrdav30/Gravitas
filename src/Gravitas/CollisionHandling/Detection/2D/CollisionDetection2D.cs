//=======================================================================
// CollisionDetection2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Deterministic pure 2D narrow-phase collision checks.
/// </summary>
/// <content>Owns planar shape dispatch, contact generation and pair-level recovery admission.</content>
internal static partial class CollisionDetection2D
{
    internal static bool TryCollide(LSCollider2D colliderA, LSCollider2D colliderB, out Contact2D contact)
    {
        ChronicleGuard.ThrowIfNull(colliderA, nameof(colliderA));
        ChronicleGuard.ThrowIfNull(colliderB, nameof(colliderB));

        CollisionType2D collisionType = ColliderSettings2D.GetCollisionType(colliderA.Shape, colliderB.Shape);
        return TryCollide(new CollisionWorkItem2D(colliderA, colliderB, collisionType), out contact);
    }

    internal static bool TryCollide(CollisionPair2D pair, ContactManifold2D manifold, long frame)
    {
        ChronicleGuard.ThrowIfNull(pair, nameof(pair));
        ChronicleGuard.ThrowIfNull(manifold, nameof(manifold));
        var previous = pair.BeginCollisionLayerUpdate(manifold);
        bool overlaps = TryCollidePairCore(pair, manifold, frame);
        pair.CompleteCollisionLayerUpdate(manifold, previous);
        return overlaps;
    }

    private static bool TryCollidePairCore(CollisionPair2D pair, ContactManifold2D manifold, long frame)
    {
        pair.ClearRecovery();
        bool overlaps = TryCollide(CollisionWorkItem2D.Create(pair), manifold, frame);
        if (!overlaps || !manifold.NeedsSurfaceRecovery) return overlaps;
        LSCollider2D member = pair.ColliderA.StaticSurface != null ? pair.ColliderA : pair.ColliderB;
        LSCollider2D mover = member == pair.ColliderA ? pair.ColliderB : pair.ColliderA;
        if (mover.Body is not { HasSolverMobility: true }) return overlaps;
        StaticSurface2D surface = member.StaticSurface!;
        // Noncarriers retain their overlap events; only the genuine carrier can recover the body.
        if (mover is LSCompoundCollider2D || !surface.TryGetRecovery(mover, out Vector2d center))
            throw new InvalidOperationException("Pure 2D static-surface overlap has no exposed response constraint or certified recovery.");
        pair.SetRecovery(mover, center);
        return true;
    }

    internal static bool TryCollide(CollisionWorkItem2D item, ContactManifold2D manifold, long frame)
    {
        ChronicleGuard.ThrowIfNull(manifold, nameof(manifold));
        manifold.BeginUpdate(frame);
        return TryCollide(item, manifold);
    }

    internal static bool TryCollide(CollisionWorkItem2D item, out Contact2D contact)
    {
        LSCollider2D colliderA = item.ColliderA;
        LSCollider2D colliderB = item.ColliderB;
        if (!BoundsOverlap(colliderA, colliderB))
        {
            contact = default;
            return false;
        }

        switch (item.CollisionType)
        {
            case CollisionType2D.Circle_Circle:
                return TryCircleCircle((LSCircleCollider2D)colliderA, (LSCircleCollider2D)colliderB, out contact);
            case CollisionType2D.Circle_Convex:
                return TryCircleConvex((LSCircleCollider2D)colliderA, colliderB, out contact);
            case CollisionType2D.Convex_Circle:
                bool result = TryCircleConvex((LSCircleCollider2D)colliderB, colliderA, out Contact2D reversed);
                contact = result
                    ? new Contact2D(
                        reversed.AnchorB,
                        reversed.AnchorA,
                        -reversed.Normal,
                        reversed.Depth,
                        reversed.DepthIsClamped)
                    : default;
                return result;
            case CollisionType2D.Convex_Convex:
                return TryConvexConvex(colliderA, colliderB, out contact);
            case CollisionType2D.Capsule_Circle:
                return TryCapsuleCircle((LSCapsuleCollider2D)colliderA, (LSCircleCollider2D)colliderB, out contact);
            case CollisionType2D.Circle_Capsule:
                bool circleCapsule = TryCapsuleCircle((LSCapsuleCollider2D)colliderB, (LSCircleCollider2D)colliderA, out Contact2D circleCapsuleReversed);
                contact = circleCapsule
                    ? new Contact2D(
                        circleCapsuleReversed.AnchorB,
                        circleCapsuleReversed.AnchorA,
                        -circleCapsuleReversed.Normal,
                        circleCapsuleReversed.Depth,
                        circleCapsuleReversed.DepthIsClamped)
                    : default;
                return circleCapsule;
            case CollisionType2D.Capsule_Convex:
                return TryCapsuleConvex((LSCapsuleCollider2D)colliderA, colliderB, out contact);
            case CollisionType2D.Convex_Capsule:
                bool convexCapsule = TryCapsuleConvex((LSCapsuleCollider2D)colliderB, colliderA, out Contact2D convexCapsuleReversed);
                contact = convexCapsule
                    ? new Contact2D(
                        convexCapsuleReversed.AnchorB,
                        convexCapsuleReversed.AnchorA,
                        -convexCapsuleReversed.Normal,
                        convexCapsuleReversed.Depth,
                        convexCapsuleReversed.DepthIsClamped)
                    : default;
                return convexCapsule;
            case CollisionType2D.Capsule_Capsule:
                return TryCapsuleCapsule((LSCapsuleCollider2D)colliderA, (LSCapsuleCollider2D)colliderB, out contact);
            case CollisionType2D.Compound:
                return TryCompound(colliderA, colliderB, out contact);
            default:
                contact = default;
                return false;
        }
    }

    private static bool TryCollide(CollisionWorkItem2D item, ContactManifold2D manifold)
    {
        LSCollider2D colliderA = item.ColliderA;
        LSCollider2D colliderB = item.ColliderB;
        if (!BoundsOverlap(colliderA, colliderB))
            return false;

        if (!colliderA.IsTrigger && !colliderB.IsTrigger && item.CollisionType != CollisionType2D.Compound)
        {
            StaticSurface2D? surface = colliderB.StaticSurface ?? colliderA.StaticSurface;
            if (surface != null && (colliderA.StaticSurface == null || colliderB.StaticSurface == null))
            {
                bool reverse = colliderA.StaticSurface != null;
                if (!HasSurfaceOverlap(reverse ? colliderB : colliderA, reverse ? colliderA : colliderB)) return false;
                surface.Reduce(reverse ? colliderB : colliderA, reverse ? colliderA : colliderB, manifold, reverse);
                return true;
            }
        }

        return item.CollisionType switch
        {
            CollisionType2D.Circle_Circle => TryCircleCircle((LSCircleCollider2D)colliderA, (LSCircleCollider2D)colliderB, manifold),
            CollisionType2D.Circle_Convex => TryCircleConvex((LSCircleCollider2D)colliderA, colliderB, manifold),
            CollisionType2D.Convex_Circle => TryCircleConvexReversed((LSCircleCollider2D)colliderB, colliderA, manifold),
            CollisionType2D.Convex_Convex => TryConvexConvex(colliderA, colliderB, manifold),
            CollisionType2D.Capsule_Circle => TryCapsuleCircle((LSCapsuleCollider2D)colliderA, (LSCircleCollider2D)colliderB, manifold),
            CollisionType2D.Circle_Capsule => TryCapsuleCircleReversed((LSCapsuleCollider2D)colliderB, (LSCircleCollider2D)colliderA, manifold),
            CollisionType2D.Capsule_Convex => TryCapsuleConvex((LSCapsuleCollider2D)colliderA, colliderB, manifold),
            CollisionType2D.Convex_Capsule => TryCapsuleConvexReversed((LSCapsuleCollider2D)colliderB, colliderA, manifold),
            CollisionType2D.Capsule_Capsule => TryCapsuleCapsule((LSCapsuleCollider2D)colliderA, (LSCapsuleCollider2D)colliderB, manifold),
            CollisionType2D.Compound => TryCompound(colliderA, colliderB, manifold),
            _ => false
        };
    }

    // Declared pieces are committed convex filled polygons. Overlap truth needs
    // exact classification, not discarded ordinary normals/depths/anchors.
    internal static bool HasSurfaceOverlap(LSCollider2D mover, LSCollider2D member)
    {
        if (!BoundsOverlap(mover, member)) return false;
        Span<Vector2d> targetBox = stackalloc Vector2d[4], movingBox = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> target = GetConvexVertexOffsets(member, targetBox);
        if (mover is LSCircleCollider2D or LSCapsuleCollider2D)
        {
            Fixed64 core = mover is LSCapsuleCollider2D capsule ? capsule.AxisLength : Fixed64.Zero;
            Fixed64 radius = mover is LSCircleCollider2D circle ? circle.ScaledRadius : ((LSCapsuleCollider2D)mover).ScaledRadius;
            Vector2d axis = Vector2d.Forward;
            if (core != Fixed64.Zero) _ = Vector2d.TryRotate(axis, mover.Rotation, out axis);
            return WideCenteredCapsule2dRelations.DoesCapsuleOverlapConvex(mover.Center, axis, core, radius,
                member.Center, member.ConvexRotation, target, strict: false);
        }
        return WideConvex2dRelations.DoConvexesOverlap(mover.Center, mover.ConvexRotation, GetConvexVertexOffsets(mover, movingBox),
            member.Center, member.ConvexRotation, target, strict: false);
    }

    private static bool TryCircleCircle(LSCircleCollider2D colliderA, LSCircleCollider2D colliderB, out Contact2D contact)
    {
        // Circles are zero-core capsules. Keep classification and depth wide,
        // and retain exact radial anchor terms rather than rounded offsets.
        // A zero core needs no rotated axis; rotation still owns its anchor frame.
        if (!FixedSegment2d.TryGetCenteredCapsulesContact(
                colliderA.Center,
                colliderA.Rotation,
                Vector2d.Forward,
                Fixed64.Zero,
                colliderA.ScaledRadius,
                colliderB.Center,
                colliderB.Rotation,
                Vector2d.Forward,
                Fixed64.Zero,
                colliderB.ScaledRadius,
                Vector2d.Right,
                out FixedContactAnchors2d fixedContact))
        {
            contact = default;
            return false;
        }

        contact = new Contact2D(
            new ContactAnchor2D(fixedContact.FirstAnchor),
            new ContactAnchor2D(fixedContact.SecondAnchor),
            fixedContact.Normal,
            fixedContact.Depth,
            fixedContact.DepthIsClamped);
        return true;
    }

    private static bool TryCircleCircle(
        LSCircleCollider2D colliderA,
        LSCircleCollider2D colliderB,
        ContactManifold2D manifold)
    {
        if (!TryCircleCircle(colliderA, colliderB, out Contact2D contact))
            return false;

        AddContact(manifold, contact, colliderA, colliderB);
        return true;
    }

    private static bool TryCircleBoxFaceContact(
        LSCircleCollider2D circle, LSAABBoxCollider2D box, out Contact2D contact)
    {
        // Bounds overlap already proves reach and keeps the center difference
        // within the sum of the two admitted extents, even at the world limits.
        Vector2d offset = circle.Center - box.Center;
        Vector2d half = box.ScaledHalfExtents;
        int axis = offset.X.Abs() > half.X ? 0 : 1;
        int tangent = 1 - axis;
        Fixed64 gap = offset[axis].Abs() - half[axis];
        if (gap <= Fixed64.Zero || offset[tangent].Abs() >= half[tangent])
        {
            contact = default;
            return false;
        }

        // The center projects strictly inside one face. Keep the radial term
        // separate from the zero-length circle core, as in the convex solver.
        Vector2d normal = Vector2d.Zero;
        normal[axis] = offset[axis] > Fixed64.Zero ? -Fixed64.One : Fixed64.One;
        offset[axis] = -normal[axis] * half[axis];
        contact = new Contact2D(
            new ContactAnchor2D(FixedSegment2d.GetCenteredCapsuleSupportAnchor(
                circle.Center, Fixed64.Zero, Vector2d.Right, Fixed64.Zero, circle.ScaledRadius, normal)),
            new ContactAnchor2D(box.Center, offset),
            normal,
            circle.ScaledRadius - gap);
        return true;
    }

    private static bool TryCircleConvex(LSCircleCollider2D circle, LSCollider2D convex, out Contact2D contact)
    {
        if (convex is LSAABBoxCollider2D box && circle.Rotation == Fixed64.Zero
            && TryCircleBoxFaceContact(circle, box, out contact))
            return true;

        Span<Vector2d> convexOffsets = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> convexVertexOffsets =
            GetConvexVertexOffsets(convex, convexOffsets);
        if (!FixedConvex2dRelations.TryGetCircleContact(
                circle.Center,
                circle.Rotation,
                circle.ScaledRadius,
                convex.Center,
                convex.ConvexRotation,
                convexVertexOffsets,
                out FixedPointAnchor2d circleAnchor,
                out FixedPointAnchor2d convexAnchor,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            contact = default;
            return false;
        }

        contact = new Contact2D(
            new ContactAnchor2D(circleAnchor),
            new ContactAnchor2D(convexAnchor),
            normal,
            depth,
            depthIsClamped);
        return true;
    }

    private static bool TryCircleConvex(
        LSCircleCollider2D circle,
        LSCollider2D convex,
        ContactManifold2D manifold)
    {
        if (!TryCircleConvex(circle, convex, out Contact2D contact))
            return false;

        AddContact(manifold, contact, circle, convex);
        return true;
    }

    private static bool TryCircleConvexReversed(
        LSCircleCollider2D circle,
        LSCollider2D convex,
        ContactManifold2D manifold)
    {
        if (!TryCircleConvex(circle, convex, out Contact2D contact))
            return false;

        manifold.AddContact(
            contact.AnchorB,
            contact.AnchorA,
            contact.Depth,
            -contact.Normal,
            convex.Material,
            circle.Material,
            contact.DepthIsClamped);
        return true;
    }

    private static bool TryCapsuleCircle(LSCapsuleCollider2D capsule, LSCircleCollider2D circle, out Contact2D contact)
    {
        Vector2d fallbackNormal = capsule.GetNormalFromCenteredAxis(circle.Center);
        if (!FixedSegment2d.TryGetCenteredCapsulesContact(
                capsule.Center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                circle.Center,
                circle.Rotation,
                Fixed64.Zero,
                circle.ScaledRadius,
                fallbackNormal,
                out FixedContactAnchors2d fixedContact))
        {
            contact = default;
            return false;
        }

        contact = new Contact2D(
            new ContactAnchor2D(fixedContact.FirstAnchor),
            new ContactAnchor2D(fixedContact.SecondAnchor),
            fixedContact.Normal,
            fixedContact.Depth,
            fixedContact.DepthIsClamped);
        return true;
    }

    private static bool TryCapsuleCircle(
        LSCapsuleCollider2D capsule,
        LSCircleCollider2D circle,
        ContactManifold2D manifold)
    {
        if (!TryCapsuleCircle(capsule, circle, out Contact2D contact))
            return false;

        AddContact(manifold, contact, capsule, circle);
        return true;
    }

    private static bool TryCapsuleCircleReversed(
        LSCapsuleCollider2D capsule,
        LSCircleCollider2D circle,
        ContactManifold2D manifold)
    {
        if (!TryCapsuleCircle(capsule, circle, out Contact2D contact))
            return false;

        manifold.AddContact(
            contact.AnchorB,
            contact.AnchorA,
            contact.Depth,
            -contact.Normal,
            circle.Material,
            capsule.Material,
            contact.DepthIsClamped);
        return true;
    }

    private static bool TryCapsuleCapsule(LSCapsuleCollider2D colliderA, LSCapsuleCollider2D colliderB, out Contact2D contact)
    {
        Vector2d fallbackNormal = colliderB.AxisLength <= Fixed64.Epsilon
            ? colliderA.GetNormalFromCenteredAxis(colliderB.Center)
            : colliderA.AxisLength <= Fixed64.Epsilon
                ? -colliderB.GetNormalFromCenteredAxis(colliderA.Center)
                : OrientCoincidentCapsuleNormal(colliderB.Center - colliderA.Center);
        if (!FixedSegment2d.TryGetCenteredCapsulesContact(
                colliderA.Center,
                colliderA.Rotation,
                colliderA.AxisLength,
                colliderA.ScaledRadius,
                colliderB.Center,
                colliderB.Rotation,
                colliderB.AxisLength,
                colliderB.ScaledRadius,
                fallbackNormal,
                out FixedContactAnchors2d fixedContact))
        {
            contact = default;
            return false;
        }

        contact = new Contact2D(
            new ContactAnchor2D(fixedContact.FirstAnchor),
            new ContactAnchor2D(fixedContact.SecondAnchor),
            fixedContact.Normal,
            fixedContact.Depth,
            fixedContact.DepthIsClamped);
        return true;
    }

    private static bool TryCapsuleCapsule(
        LSCapsuleCollider2D colliderA,
        LSCapsuleCollider2D colliderB,
        ContactManifold2D manifold)
    {
        if (!TryCapsuleCapsule(colliderA, colliderB, out Contact2D contact))
            return false;

        AddContact(manifold, contact, colliderA, colliderB);
        return true;
    }

    private static bool TryCapsuleConvex(LSCapsuleCollider2D capsule, LSCollider2D convex, out Contact2D contact)
    {
        Span<FixedPointAnchor2d> capsuleAnchors =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> convexAnchors =
            stackalloc FixedPointAnchor2d[2];
        if (!TryGetCapsuleConvexContacts(
                capsule,
                convex,
                capsuleAnchors,
                convexAnchors,
                out _,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            contact = default;
            return false;
        }

        contact = new Contact2D(
            new ContactAnchor2D(capsuleAnchors[0]),
            new ContactAnchor2D(convexAnchors[0]),
            normal,
            depth,
            depthIsClamped);
        return true;
    }

    private static bool TryGetCapsuleConvexContacts(
        LSCapsuleCollider2D capsule,
        LSCollider2D convex,
        Span<FixedPointAnchor2d> capsuleAnchors,
        Span<FixedPointAnchor2d> convexAnchors,
        out int contactCount,
        out Vector2d normal,
        out Fixed64 depth,
        out bool depthIsClamped)
    {
        Span<Vector2d> vertexOffsets = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> convexVertexOffsets =
            GetConvexVertexOffsets(convex, vertexOffsets);
        return FixedSegment2d.TryGetCenteredCapsuleConvexContacts(
            capsule.Center,
            capsule.Rotation,
            Vector2d.Forward,
            capsule.AxisLength,
            capsule.ScaledRadius,
            convex.Center,
            convex.ConvexRotation,
            convexVertexOffsets,
            capsuleAnchors,
            convexAnchors,
            out contactCount,
            out normal,
            out depth,
            out depthIsClamped);
    }

    private static ReadOnlySpan<Vector2d> GetConvexVertexOffsets(
        LSCollider2D convex,
        Span<Vector2d> scratch)
    {
        if (convex is LSPolygonCollider2D polygon)
            return polygon.ScaledLocalVertices;

        int vertexCount = convex.VertexCount;
        for (int i = 0; i < vertexCount; i++)
            scratch[i] = convex.GetScaledLocalVertexUnchecked(i);
        return scratch.Slice(0, vertexCount);
    }

    private static bool TryCapsuleConvex(
        LSCapsuleCollider2D capsule,
        LSCollider2D convex,
        ContactManifold2D manifold)
    {
        Span<FixedPointAnchor2d> capsuleAnchors =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> convexAnchors =
            stackalloc FixedPointAnchor2d[2];
        if (!TryGetCapsuleConvexContacts(
                capsule,
                convex,
                capsuleAnchors,
                convexAnchors,
                out int contactCount,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            return false;
        }

        for (int i = 0; i < contactCount; i++)
        {
            manifold.AddContact(
                new ContactAnchor2D(capsuleAnchors[i]),
                new ContactAnchor2D(convexAnchors[i]),
                depth,
                normal,
                capsule.Material,
                convex.Material,
                depthIsClamped);
        }
        return true;
    }

    private static bool TryCapsuleConvexReversed(
        LSCapsuleCollider2D capsule,
        LSCollider2D convex,
        ContactManifold2D manifold)
    {
        Span<FixedPointAnchor2d> capsuleAnchors =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> convexAnchors =
            stackalloc FixedPointAnchor2d[2];
        if (!TryGetCapsuleConvexContacts(
                capsule,
                convex,
                capsuleAnchors,
                convexAnchors,
                out int contactCount,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            return false;
        }

        for (int i = 0; i < contactCount; i++)
        {
            manifold.AddContact(
                new ContactAnchor2D(convexAnchors[i]),
                new ContactAnchor2D(capsuleAnchors[i]),
                depth,
                -normal,
                convex.Material,
                capsule.Material,
                depthIsClamped);
        }
        return true;
    }

    private static bool TryConvexConvex(LSCollider2D colliderA, LSCollider2D colliderB, out Contact2D contact)
    {
        Span<Vector2d> firstVertexScratch = stackalloc Vector2d[4];
        Span<Vector2d> secondVertexScratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> firstVertexOffsets =
            GetConvexVertexOffsets(colliderA, firstVertexScratch);
        ReadOnlySpan<Vector2d> secondVertexOffsets =
            GetConvexVertexOffsets(colliderB, secondVertexScratch);
        Span<FixedPointAnchor2d> firstContactAnchors =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> secondContactAnchors =
            stackalloc FixedPointAnchor2d[2];
        if (!FixedConvex2dRelations.TryGetConvexContacts(
                colliderA.Center,
                colliderA.ConvexRotation,
                firstVertexOffsets,
                colliderB.Center,
                colliderB.ConvexRotation,
                secondVertexOffsets,
                firstContactAnchors,
                secondContactAnchors,
                out _,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            contact = default;
            return false;
        }

        // Keep a matched finite witness pair; support endpoints can lie outside
        // the overlap and give sweep/rotational CCD an unrelated lever arm.
        contact = new Contact2D(
            new ContactAnchor2D(firstContactAnchors[0]),
            new ContactAnchor2D(secondContactAnchors[0]),
            normal,
            depth,
            depthIsClamped);
        return true;
    }

    private static bool TryConvexConvex(
        LSCollider2D colliderA,
        LSCollider2D colliderB,
        ContactManifold2D manifold)
    {
        Span<Vector2d> firstVertexScratch = stackalloc Vector2d[4];
        Span<Vector2d> secondVertexScratch = stackalloc Vector2d[4];
        ReadOnlySpan<Vector2d> firstVertexOffsets =
            GetConvexVertexOffsets(colliderA, firstVertexScratch);
        ReadOnlySpan<Vector2d> secondVertexOffsets =
            GetConvexVertexOffsets(colliderB, secondVertexScratch);
        Span<FixedPointAnchor2d> firstContactAnchors =
            stackalloc FixedPointAnchor2d[2];
        Span<FixedPointAnchor2d> secondContactAnchors =
            stackalloc FixedPointAnchor2d[2];
        if (!FixedConvex2dRelations.TryGetConvexContacts(
                colliderA.Center,
                colliderA.ConvexRotation,
                firstVertexOffsets,
                colliderB.Center,
                colliderB.ConvexRotation,
                secondVertexOffsets,
                firstContactAnchors,
                secondContactAnchors,
                out int contactCount,
                out Vector2d normal,
                out Fixed64 depth,
                out bool depthIsClamped))
        {
            return false;
        }

        for (int i = 0; i < contactCount; i++)
        {
            manifold.AddContact(
                new ContactAnchor2D(firstContactAnchors[i]),
                new ContactAnchor2D(secondContactAnchors[i]),
                depth,
                normal,
                colliderA.Material,
                colliderB.Material,
                depthIsClamped);
        }

        return true;
    }

    private static bool TryCompound(LSCollider2D colliderA, LSCollider2D colliderB, out Contact2D contact)
    {
        if (colliderA is LSCompoundCollider2D compoundA)
        {
            if (colliderB is LSCompoundCollider2D compoundB)
                return TryCompoundCompound(compoundA, compoundB, out contact);

            return TryCompoundOther(compoundA, colliderB, compoundIsA: true, out contact);
        }

        if (colliderB is LSCompoundCollider2D compound)
            return TryCompoundOther(compound, colliderA, compoundIsA: false, out contact);

        contact = default;
        return false;
    }

    private static bool TryCompoundCompound(
        LSCompoundCollider2D compoundA,
        LSCompoundCollider2D compoundB,
        out Contact2D contact)
    {
        bool found = false;
        Contact2D best = default;

        for (int i = 0; i < compoundA.PartCount; i++)
        {
            LSCollider2D partA = compoundA.GetPartCollider(i);
            for (int j = 0; j < compoundB.PartCount; j++)
            {
                LSCollider2D partB = compoundB.GetPartCollider(j);
                if (!TryCollide(partA, partB, out Contact2D candidate))
                    continue;

                if (ContactSelectionPolicy.ShouldReplaceWithDeeper(candidate, found, best))
                {
                    best = candidate;
                    found = true;
                }
            }
        }

        if (!found)
        {
            contact = default;
            return false;
        }

        contact = best;
        return true;
    }

    private static bool TryCompoundOther(
        LSCompoundCollider2D compound,
        LSCollider2D other,
        bool compoundIsA,
        out Contact2D contact)
    {
        bool found = false;
        Contact2D best = default;

        for (int i = 0; i < compound.PartCount; i++)
        {
            LSCollider2D part = compound.GetPartCollider(i);
            Contact2D candidate;
            bool collided = compoundIsA
                ? TryCollide(part, other, out candidate)
                : TryCollide(other, part, out candidate);

            if (!collided)
                continue;

            if (ContactSelectionPolicy.ShouldReplaceWithDeeper(candidate, found, best))
            {
                best = candidate;
                found = true;
            }
        }

        if (!found)
        {
            contact = default;
            return false;
        }

        contact = best;
        return true;
    }

    private static bool TryCompound(
        LSCollider2D colliderA,
        LSCollider2D colliderB,
        ContactManifold2D manifold)
    {
        if (colliderA is LSCompoundCollider2D compoundA)
        {
            if (colliderB is LSCompoundCollider2D compoundB)
                return TryCompoundCompound(compoundA, compoundB, manifold);

            return TryCompoundOther(compoundA, colliderB, compoundIsA: true, manifold);
        }

        if (colliderB is LSCompoundCollider2D compound)
            return TryCompoundOther(compound, colliderA, compoundIsA: false, manifold);

        return false;
    }

    private static bool TryCompoundCompound(
        LSCompoundCollider2D compoundA,
        LSCompoundCollider2D compoundB,
        ContactManifold2D manifold)
    {
        bool found = false;
        ContactManifold2D scratch = compoundA.PartManifoldScratch;
        for (int i = 0; i < compoundA.PartCount; i++)
        {
            LSCollider2D partA = compoundA.GetPartCollider(i);
            for (int j = 0; j < compoundB.PartCount; j++)
            {
                LSCollider2D partB = compoundB.GetPartCollider(j);
                CollisionType2D collisionType = ColliderSettings2D.GetCollisionType(partA.Shape, partB.Shape);
                scratch.BeginUpdate(manifold.LastUpdatedFrame);
                if (!TryCollide(new CollisionWorkItem2D(partA, partB, collisionType), scratch))
                    continue;

                found = true;
                AddCompoundPartContacts(
                    manifold,
                    scratch,
                    featureNamespaceA: i + 1,
                    featureNamespaceB: -(j + 1));
            }
        }

        return found;
    }

    private static bool TryCompoundOther(
        LSCompoundCollider2D compound,
        LSCollider2D other,
        bool compoundIsA,
        ContactManifold2D manifold)
    {
        bool found = false;
        ContactManifold2D scratch = compound.PartManifoldScratch;
        for (int i = 0; i < compound.PartCount; i++)
        {
            LSCollider2D part = compound.GetPartCollider(i);
            LSCollider2D colliderA = compoundIsA ? part : other;
            LSCollider2D colliderB = compoundIsA ? other : part;
            CollisionType2D collisionType = ColliderSettings2D.GetCollisionType(colliderA.Shape, colliderB.Shape);
            scratch.BeginUpdate(manifold.LastUpdatedFrame);
            if (!TryCollide(new CollisionWorkItem2D(colliderA, colliderB, collisionType), scratch))
                continue;

            found = true;
            AddCompoundPartContacts(
                manifold,
                scratch,
                featureNamespaceA: compoundIsA ? i + 1 : 0,
                featureNamespaceB: compoundIsA ? 0 : -(i + 1));
        }

        return found;
    }

    private static void AddCompoundPartContacts(
        ContactManifold2D destination,
        ContactManifold2D source,
        int featureNamespaceA,
        int featureNamespaceB)
    {
        destination.NeedsSurfaceRecovery |= source.NeedsSurfaceRecovery;
        for (int groupIndex = 0; groupIndex < source.GroupCount; groupIndex++)
        {
            ref ContactGroup2D group = ref source.GetGroup(groupIndex);
            for (int i = 0; i < group.Count; i++)
            {
                ManifoldContact2D contact = group[i];
                destination.AddContact(
                    contact.AnchorA,
                    contact.AnchorB,
                    contact.Depth,
                    contact.Normal,
                    contact.MaterialA,
                    contact.MaterialB,
                    contact.DepthIsClamped,
                    featureNamespaceA,
                    featureNamespaceB,
                    group.Key);
            }
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void AddContact(
        ContactManifold2D manifold,
        Contact2D contact,
        LSCollider2D colliderA,
        LSCollider2D colliderB) =>
        manifold.AddContact(
            contact.AnchorA,
            contact.AnchorB,
            contact.Depth,
            contact.Normal,
            colliderA.Material,
            colliderB.Material,
            contact.DepthIsClamped);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool BoundsOverlap(LSCollider2D colliderA, LSCollider2D colliderB) =>
        colliderA.MinX <= colliderB.MaxX
        && colliderA.MaxX >= colliderB.MinX
        && colliderA.MinY <= colliderB.MaxY
        && colliderA.MaxY >= colliderB.MinY;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector2d OrientCoincidentCapsuleNormal(Vector2d direction) =>
        direction.MagnitudeSquared > Fixed64.Epsilon && direction.X < Fixed64.Zero
            ? -Vector2d.Right
            : Vector2d.Right;

}
