//=======================================================================
// SolidBody2D.ContinuousCollision.Helpers.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Selects planar sweep modes and proxy radii and filters eligible continuous collision hits.</content>
public sealed partial class SolidBody2D
{
    private bool IsEligibleDynamicContinuousCollisionTarget(SolidBody2D target)
    {
        return (IsKinematic || !target.ShouldOwnContinuousCollisionMovingPair(
                HasContinuousCollisionRotationalMotion))
            && !ContinuousCollisionCandidateOrdering.IsIgnoredTarget(
                target.Collider,
                _continuousCollisionHandoffIgnoredCollider2D)
            && ContinuousCollisionTargetPolicy.AllowsIndexed2DTarget(
                ReferenceEquals(target, this),
                target.Active,
                target.IsDynamic,
                target.IsKinematic,
                target.IsKinematic && target.HasContinuousCollisionMotion,
                target.Collider.IsTrigger,
                Context.Physics2D.RequireCollisionPair(Collider, target.Collider));
    }

    private bool IsEligibleDynamicMixed3DTarget(SolidBody target)
    {
        return (IsKinematic || !target.ShouldOwnContinuousCollisionMovingPair(
                HasContinuousCollisionRotationalMotion))
            && !ContinuousCollisionCandidateOrdering.IsIgnoredTarget(
                target.Collider,
                _continuousCollisionHandoffIgnoredCollider3D)
            && ContinuousCollisionTargetPolicy.AllowsMixedIndexedTarget(
                target.Active,
                target.IsDynamic,
                target.IsKinematic,
                target.IsKinematic && target.HasContinuousCollisionMotion,
                target.Collider.IsTrigger,
                Context.MixedCollisions.RequireCollisionPair(target.Collider, Collider));
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool ShouldUseContinuousCollision(out ContinuousCollisionMode mode)
    {
        mode = ResolveContinuousCollisionMode();
        return mode == ContinuousCollisionMode.Continuous || mode == ContinuousCollisionMode.Auto;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private ContinuousCollisionMode ResolveContinuousCollisionMode()
    {
        ContinuousCollisionMode mode = _continuousCollisionMode;
        if (mode != ContinuousCollisionMode.Inherit)
            return mode;

        SolidBody2D? parentBody = Collider.TopParent2D?.Body;
        if (parentBody != null && parentBody._continuousCollisionMode != ContinuousCollisionMode.Inherit)
            return parentBody._continuousCollisionMode;

        mode = Context.Settings.DefaultContinuousCollisionMode;
        return mode == ContinuousCollisionMode.Inherit
            ? ContinuousCollisionMode.Discrete
            : mode;
    }

    internal Fixed64 ResolveContinuousCollisionProxyRadius()
    {
        Fixed64 radius = Collider.CanonicalPivotProxyRadius;
        Vector2d pivot = MotionPivot;
        if (pivot == Vector2d.Zero || HasRotationInvariantCollider || !HasContinuousCollisionRotationalMotion)
            return radius;

        // Indexing and source queries use authored origin endpoints. The
        // rotated offset can depart from its endpoint chord by up to two
        // pivot lengths. Include the planar sin/cos and rounding envelope.
        Fixed64 orbit = ColliderGeometryPolicy.RotatedReach(ColliderGeometryPolicy.Magnitude(pivot), planar: true);
        return ColliderGeometryPolicy.Add(radius, ColliderGeometryPolicy.Add(orbit, orbit));
    }

    // A circle sweeps only its center. The intrinsic radius contributes
    // to broad-phase admission but not to angular closing speed.
    internal Fixed64 ResolveAngularMotionRadius(Fixed64? proxyRadius = null) =>
        HasContinuousCollisionRotationalMotion && Collider is LSCircleCollider2D circle
            && Vector2d.TrySubtract(circle.ScaledLocalOffset, MotionPivot, out Vector2d arm)
            ? ColliderGeometryPolicy.Magnitude(arm)
            : proxyRadius ?? ResolveContinuousCollisionProxyRadius();

    internal Fixed64 ResolveMixedContinuousCollisionProxyRadius() =>
        ColliderGeometryPolicy.Mixed(ResolveContinuousCollisionProxyRadius(), Collider.MixedHalfThickness);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private bool IsValidContinuousCollisionHit(Physics2DHit hit) =>
        IsValidContinuousCollisionTarget(hit.Collider);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsClosingContinuousCollisionHit(Vector2d displacement, Vector2d normal) =>
        Vector2d.Dot(displacement, normal) < -Fixed64.Epsilon;

    private bool IsValidContinuousCollisionTarget(LSCollider2D hitCollider)
    {
        SolidBody2D? hitBody = hitCollider.Body;
        if (hitBody?.IsKinematic == true)
        {
            hitBody.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
            if (hitBody.HasContinuousCollisionMotion)
                return false;
        }

        return ContinuousCollisionTargetPolicy.AllowsStaticOrKinematic2DTarget(
            ReferenceEquals(hitCollider, Collider),
            ContinuousCollisionCandidateOrdering.IsIgnoredTarget(hitCollider, _continuousCollisionHandoffIgnoredCollider2D),
            hitCollider.IsTrigger,
            Context.Physics2D.RequireCollisionPair(Collider, hitCollider),
            hitCollider.IsStatic,
            hitBody != null && hitBody.IsKinematic);
    }

    private bool IsValidMixedContinuousCollisionHit(LSCollider hitCollider)
    {
        SolidBody? hitBody = hitCollider.Body;
        if (hitBody?.IsKinematic == true)
        {
            hitBody.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
            if (hitBody.HasContinuousCollisionMotion)
                return false;
        }

        return ContinuousCollisionTargetPolicy.AllowsMixedStaticOrKinematicTarget(
            ContinuousCollisionCandidateOrdering.IsIgnoredTarget(hitCollider, _continuousCollisionHandoffIgnoredCollider3D),
            hitCollider.IsTrigger,
            Context.MixedCollisions.RequireCollisionPair(hitCollider, Collider),
            hitCollider.IsStatic,
            hitBody != null && hitBody.IsKinematic);
    }

}
