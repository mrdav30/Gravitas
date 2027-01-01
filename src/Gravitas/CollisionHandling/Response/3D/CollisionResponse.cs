//=======================================================================
// CollisionResponse.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Solves deterministic contact response for one collision pair manifold.
/// </summary>
/// <content>
/// Streams deterministic warm starts, independent normal rows and translation correction.
/// </content>
public static partial class CollisionResponse
{
    /// <summary>
    /// Penetration depth below this value is treated as contact slop and does not
    /// produce positional correction.
    /// </summary>
    public static readonly Fixed64 PenetrationSlop = (Fixed64)0.01f;

    /// <summary>
    /// Fraction of penetration above slop corrected per solver call.
    /// </summary>
    public static readonly Fixed64 PenetrationCorrectionPercent = (Fixed64)0.8f;

    private static readonly Fixed64 WarmStartNormalCompatibilityThreshold = Fixed64.FromFraction(63, 64);

    /// <summary>
    /// Applies positional correction, normal impulses, and Coulomb friction for
    /// the collision pair's current deterministic contact manifold.
    /// </summary>
    /// <exception cref="System.OverflowException">A corrected body position cannot be represented.</exception>
    /// <param name="pair">Collision pair whose participants and manifold are used by this operation.</param>
    public static void CalculateImpulse(CollisionPair pair)
    {
        PrepareSolve(pair);
        bool seededNormals = TrySeedFlatSupportNormals(pair);
        int iterations = pair.Manifold.Count > 1 ? pair.Context.Settings.DiscreteSolverIterations : 1;
        for (int iteration = 0; iteration < iterations; iteration++)
            CalculateImpulse(pair, applyCachedImpulse: iteration == 0 && !seededNormals,
                applyPositionCorrection: iteration == 0 && !seededNormals);
        pair.ResponseSnapshot = default;
    }

    internal static void PrepareSolve(CollisionPair pair)
    {
        pair.ResponseSnapshot = default;
        // Also cover callers that author the public manifold without narrow phase.
        pair.RetainWarmStarts();
        if (CanSolve(pair))
        {
            var first = pair.ColliderA.Body;
            var second = pair.ColliderB.Body;
            var incoming = new ContactResponseSnapshot(first, second,
                ResolveLinearVelocity(first), ResolveAngularVelocity(first),
                ResolveLinearVelocity(second), ResolveAngularVelocity(second));
            pair.ResponseSnapshot = new ContactSolveState3D(pair, incoming);
        }
    }

    // True only for a single compact row with no normal or tangent change.
    internal static bool CalculateImpulse(
        CollisionPair pair,
        bool applyCachedImpulse,
        bool applyPositionCorrection)
    {
        if (!CanSolve(pair))
            return false;

        if (!pair.ResponseSnapshot.IsValid) PrepareSolve(pair);
        ref ContactSolveState3D impact = ref pair.ResponseSnapshot;
        if (impact.CanRetainNormalImpulse & !applyCachedImpulse & !applyPositionCorrection)
        {
            var bodyA = pair.ColliderA.Body;
            var bodyB = pair.ColliderB.Body;
            ref readonly ContactGroup row = ref pair.Manifold.GetGroup(0);
            Vector3d normal = row.FirstNormal;
            Vector3d linearA = ResolveLinearVelocity(bodyA);
            Vector3d angularA = ResolveAngularVelocity(bodyA);
            Vector3d linearB = ResolveLinearVelocity(bodyB);
            Vector3d angularB = ResolveAngularVelocity(bodyB);
            if (ContactNormalImpulse3D.HasNoNormalMotion(normal, linearA, angularA, linearB, angularB))
                return true;

            // A neighboring constraint can change motion but not this row's levers
            // or material. Reuse only a stored, compact, frictionless, inelastic row.
            // Unresolved normals and wide arithmetic still need full contact setup.
            // A missing warm start has zero load, as in TryCreateContact.
            pair.TryGetWarmStartImpulse(row.Key, row.FirstContactId, out var cached);
            if (normal.IsNormalized()
                && ContactNormalImpulse3D.TryRefineNormal(
                    bodyA, linearA, angularA, impact.CenterA.First.Vector,
                    bodyB, linearB, angularB, impact.CenterB.First.Vector,
                    normal, cached.NormalImpulse, out var result)
                && TryApplyNormalImpulse(pair, bodyA, bodyB, normal, result))
            {
                if (result.ImpulseScalar == Fixed64.Zero)
                    return true;

                pair.StoreWarmStartImpulse(row.Key, row.FirstContactId, normal,
                    cached.NormalImpulse + result.ImpulseScalar, Fixed64.Zero, Fixed64.Zero);
                return false;
            }
        }

        return SolveContacts(pair, applyCachedImpulse, applyPositionCorrection);
    }

    private static bool SolveContacts(CollisionPair pair, bool applyCachedImpulse, bool applyPositionCorrection)
    {
        // Capture inverse masses once for the general pass. A retained row
        // can settle without reading either mass.
        var bodyA = ResponseBody3D.Create(pair.ColliderA);
        var bodyB = ResponseBody3D.Create(pair.ColliderB);
        ref ContactSolveState3D impact = ref pair.ResponseSnapshot;
        // Re-establish eligibility only after a successful store.
        impact.CanRetainNormalImpulse = false;
        Vector3d responsePositionA = impact.CenterA.Origin;
        Vector3d responsePositionB = impact.CenterB.Origin;

        // Warm every admitted row before solving. Updating one cache must not
        // change which impulse another row uses for this warm-start pass.
        bool single = pair.Manifold.Count == 1;
        bool reuse = false;
        SolverContact3D contact = default;
        if (applyCachedImpulse || applyPositionCorrection)
        {
            for (int group = 0; group < pair.Manifold.GroupCount; group++)
            {
                for (int point = 0; point < pair.Manifold.GetGroup(group).Count; point++)
                {
                    if (!TryCreateContact(pair, bodyA, bodyB, group, point, out contact))
                        continue;
                    if (applyPositionCorrection && (single || IsCorrectionOwner(pair, contact)))
                        ApplyPositionCorrection(contact, Fixed64.One);
                    if (applyCachedImpulse && !TryApplyCachedImpulse(pair, contact,
                            responsePositionA, responsePositionB))
                        ClearWarmStartImpulse(pair, contact);
                    else
                        reuse = single;
                }
            }
        }

        Fixed64 threshold = pair.Context.Settings.RestitutionVelocityThreshold;
        for (int group = 0; group < pair.Manifold.GroupCount; group++)
        {
            for (int point = 0; point < pair.Manifold.GetGroup(group).Count; point++)
            {
                // A lone row keeps its incoming geometry. Rebuild after a rejected
                // warm start so the solver sees the cleared impulse cache.
                if (!reuse && !TryCreateContact(pair, bodyA, bodyB, group, point, out contact))
                    continue;
                ContactNormalImpulseResult3D normalResult = default;
                bool resolved = !contact.RelativeA.IsExact && !contact.RelativeB.IsExact
                    && ContactNormalImpulse3D.TryCalculateAccumulatedDeltaWithImpact(
                        bodyA.Body, ResolveLinearVelocity(bodyA.Body), ResolveAngularVelocity(bodyA.Body),
                        contact.RelativeA.Vector, bodyB.Body, ResolveLinearVelocity(bodyB.Body),
                        ResolveAngularVelocity(bodyB.Body), contact.RelativeB.Vector,
                        contact.Normal, contact.Restitution, threshold, contact.CachedNormalImpulse,
                        impact.LinearA, impact.AngularA, impact.LinearB, impact.AngularB, out normalResult);
                bool compact = resolved;
                if (!resolved)
                    resolved = TryCalculateExactNormalResult(pair, contact, responsePositionA,
                        responsePositionB, threshold, Fixed64.One, out normalResult);
                if (!resolved || !TryApplyNormalImpulse(
                        pair, bodyA.Body, bodyB.Body, contact.Normal, normalResult))
                {
                    RejectResponse(pair, contact);
                    continue;
                }
                Fixed64 normalImpulse = contact.CachedNormalImpulse + normalResult.ImpulseScalar;
                Fixed64 tangentImpulse = default, secondaryTangentImpulse = default;
                bool frictionless = compact && contact.IsFrictionless;
                if (!frictionless && !TrySolveFrictionImpulse(pair, contact, responsePositionA, responsePositionB,
                        normalImpulse, out tangentImpulse, out secondaryTangentImpulse))
                {
                    RejectResponse(pair, contact);
                    continue;
                }
                pair.StoreWarmStartImpulse(pair.Manifold.GetGroup(group).Key, contact.ContactId,
                    contact.Normal, normalImpulse, tangentImpulse, secondaryTangentImpulse);
                // Only the compact solver guarantees zero velocity deltas
                // from a zero scalar. Exact deltas can exceed that projection.
                if (single)
                {
                    impact.CanRetainNormalImpulse = frictionless & contact.Restitution == Fixed64.Zero
                        & normalImpulse >= Fixed64.Zero;
                    return frictionless && normalResult.ImpulseScalar == Fixed64.Zero;
                }
            }
        }
        return false;
    }

    private static bool IsCorrectionOwner(CollisionPair pair, in SolverContact3D contact)
    {
        // Position correction is translational: repeated samples of the same
        // direction must not multiply it. Velocity rows keep their own levers.
        // ponytail: quadratic scan over bounded group samples; index directions
        // only if measured large multi-surface workloads justify that scratch.
        for (int group = 0; group < pair.Manifold.GroupCount; group++)
        {
            ref ContactGroup current = ref pair.Manifold.GetGroup(group);
            for (int point = 0; point < current.Count; point++)
            {
                ManifoldContact other = current[point];
                if (ResolveContactNormal(other.Normal, pair.ColliderB.Center - pair.ColliderA.Center) != contact.Normal) continue;
                if (other.Depth > contact.Depth) return false;
                if (other.Depth == contact.Depth && (group < contact.GroupIndex
                    || group == contact.GroupIndex && point < contact.PointIndex)) return false;
            }
        }
        return true;
    }

    private static bool CanSolve(CollisionPair pair) =>
        !pair.ColliderA.IsTrigger && !pair.ColliderB.IsTrigger && pair.Manifold.HasContact
        && (pair.ColliderA.Body?.HasSolverMobility == true || pair.ColliderB.Body?.HasSolverMobility == true);

    private static bool TryCreateContact(
        CollisionPair pair,
        ResponseBody3D bodyA,
        ResponseBody3D bodyB,
        int groupIndex,
        int pointIndex,
        out SolverContact3D contact,
        bool requireMatchingTangentBasis = false)
    {
        contact = default;
        ref ContactGroup group = ref pair.Manifold.GetGroup(groupIndex);
        ref readonly var manifoldContact = ref ContactGroup.ReadUnchecked(group, pointIndex);
        Vector3d normal = ResolveContactNormal(manifoldContact.Normal, pair.ColliderB.Center - pair.ColliderA.Center);
        if (normal == Vector3d.Zero)
            return false;
        // A bodyless static endpoint has no torque arm or mutable solver state.
        bool first = groupIndex == 0 && pointIndex == 0;
        ContactLever3D relativeA = bodyA.Body == null ? default
            : pair.ResponseSnapshot.CenterA.Resolve(manifoldContact.AnchorA, first);
        ContactLever3D relativeB = bodyB.Body == null ? default
            : pair.ResponseSnapshot.CenterB.Resolve(manifoldContact.AnchorB, first);
        PhysicsMaterial materialA = manifoldContact.HasMaterialOverride
            ? manifoldContact.MaterialA
            : pair.ColliderA.Material;
        PhysicsMaterial materialB = manifoldContact.HasMaterialOverride
            ? manifoldContact.MaterialB
            : pair.ColliderB.Material;

        Fixed64 cachedNormalImpulse = Fixed64.Zero;
        Fixed64 cachedTangentImpulse = Fixed64.Zero;
        Fixed64 cachedSecondaryTangentImpulse = Fixed64.Zero;
        if (pair.TryGetWarmStartImpulse(group.Key, manifoldContact.ContactId, out ContactWarmStartImpulse cached))
        {
            if (IsWarmStartCompatible(cached.Normal, normal))
            {
                cachedNormalImpulse = cached.NormalImpulse;
                if (!requireMatchingTangentBasis || cached.Normal == normal)
                {
                    cachedTangentImpulse = cached.TangentImpulse;
                    cachedSecondaryTangentImpulse = cached.SecondaryTangentImpulse;
                }
            }
        }

        contact = new SolverContact3D(
            groupIndex,
            pointIndex,
            manifoldContact.ContactId,
            bodyA,
            bodyB,
            relativeA,
            relativeB,
            manifoldContact.Depth,
            normal,
            materialA,
            materialB,
            cachedNormalImpulse,
            cachedTangentImpulse,
            cachedSecondaryTangentImpulse);
        return true;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool TryCalculateExactNormalResult(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 contactShare,
        out ContactNormalImpulseResult3D result)
    {
        result = default;
        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        return ContactNormalImpulse3D.TryCalculateAccumulatedDeltaExact(
            contact.A.Body,
            ResolveLinearVelocity(contact.A.Body),
            ResolveAngularVelocity(contact.A.Body),
            exactA,
            contact.B.Body,
            ResolveLinearVelocity(contact.B.Body),
            ResolveAngularVelocity(contact.B.Body),
            exactB,
            contact.Normal,
            contact.Restitution,
            restitutionVelocityThreshold,
            contact.CachedNormalImpulse,
            contactShare,
            Fixed64.One,
            out result, pair.ResponseSnapshot.Impact);
    }

    private static void ApplyPositionCorrection(in SolverContact3D contact, Fixed64 contactShare)
    {
        Fixed64 correctionDepth = contact.Depth - PenetrationSlop;
        if (correctionDepth <= Fixed64.Zero)
            return;

        Fixed64 weightedDepth = correctionDepth * PenetrationCorrectionPercent * contactShare;
        CollisionPositionCorrection.GetCorrections(weightedDepth, contact.Normal,
            contact.A.InverseMass, contact.A.Body?.ProjectLinearMotion(contact.Normal) ?? default,
            contact.B.InverseMass, contact.B.Body?.ProjectLinearMotion(contact.Normal) ?? default,
            out Vector3d correctionA, out Vector3d correctionB);
        // Prepare both endpoints before publishing either participant's correction.
        Vector3d positionA = contact.A.Body?.PrepareCollisionPositionCorrection(correctionA) ?? default;
        Vector3d positionB = contact.B.Body?.PrepareCollisionPositionCorrection(correctionB) ?? default;
        contact.A.Body?.ApplyCollisionPositionState(positionA);
        contact.B.Body?.ApplyCollisionPositionState(positionB);
    }

    private static bool TryApplyCachedImpulse(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB)
    {
        if (contact.CachedTangentImpulse == Fixed64.Zero && contact.CachedSecondaryTangentImpulse == Fixed64.Zero)
        {
            if (contact.CachedNormalImpulse == Fixed64.Zero)
                return true;

            // A signed basis through both centers has no moment. With a
            // positive load its scaled vector and its negation both fit.
            if (contact.CachedNormalImpulse > Fixed64.Zero
                && !contact.RelativeA.IsExact && !contact.RelativeB.IsExact
                && ContactNormalImpulse3D.IsCentralAxis(contact.Normal, contact.RelativeA.Vector, contact.RelativeB.Vector))
            {
                Vector3d impulse = contact.Normal * contact.CachedNormalImpulse;
                if (TryGetLinearVelocityDelta(contact.A, -impulse, out Vector3d linearA)
                    && TryGetLinearVelocityDelta(contact.B, impulse, out Vector3d linearB)
                    && TryApplyVelocityDeltas(contact, linearA, default, linearB, default))
                    return true;

                return TryApplyContactImpulseExact(pair, contact, responsePositionA, responsePositionB, impulse);
            }
        }

        return TryApplyContactImpulseCombination(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            contact.Normal,
            contact.CachedNormalImpulse,
            contact.Tangent,
            contact.CachedTangentImpulse,
            contact.SecondaryTangent,
            contact.CachedSecondaryTangentImpulse);
    }

    private static bool TryApplyContactImpulseCombination(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        Vector3d firstAxis,
        Fixed64 firstScale,
        Vector3d secondAxis,
        Fixed64 secondScale,
        Vector3d thirdAxis,
        Fixed64 thirdScale)
    {
        if (ContactResponseArithmetic3D.TryLinearCombination(
                firstAxis,
                firstScale,
                secondAxis,
                secondScale,
                thirdAxis,
                thirdScale,
                out Vector3d impulse)
            && CanNegate(impulse))
        {
            return TryApplyContactImpulse(
                pair,
                contact,
                responsePositionA,
                responsePositionB,
                impulse);
        }

        return TryApplyContactImpulseCombinationExact(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            firstAxis,
            firstScale,
            secondAxis,
            secondScale,
            thirdAxis,
            thirdScale);
    }

    private static bool TryApplyContactImpulse(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        Vector3d impulse)
    {
        if (!contact.RelativeA.IsExact
            && !contact.RelativeB.IsExact
            && TryApplyCompactImpulse(contact, impulse))
        {
            return true;
        }

        return TryApplyContactImpulseExact(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            impulse);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool TryApplyContactImpulseExact(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        Vector3d impulse)
    {
        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        return TryApplyExactImpulse(
            contact,
            exactA,
            exactB,
            impulse);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool TryApplyContactImpulseCombinationExact(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        Vector3d firstAxis,
        Fixed64 firstScale,
        Vector3d secondAxis,
        Fixed64 secondScale,
        Vector3d thirdAxis,
        Fixed64 thirdScale)
    {
        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        if (!ExactContactLever3D
                .TryGetImpulseCombinationVelocityDeltas(
                    contact.A.Body,
                    exactA,
                    contact.B.Body,
                    exactB,
                    firstAxis,
                    firstScale,
                    secondAxis,
                    secondScale,
                    thirdAxis,
                    thirdScale,
                    out Vector3d linearA,
                    out Vector3d angularA,
                    out Vector3d linearB,
                    out Vector3d angularB))
        {
            return false;
        }

        return TryApplyVelocityDeltas(
            contact,
            linearA,
            angularA,
            linearB,
            angularB);
    }

    private static bool TryApplyNormalImpulse(
        CollisionPair pair,
        SolidBody? bodyA,
        SolidBody? bodyB,
        Vector3d normal,
        in ContactNormalImpulseResult3D result)
    {
        if (result.LinearVelocityDeltaA == Vector3d.Zero
            && result.AngularVelocityDeltaA == Vector3d.Zero
            && result.LinearVelocityDeltaB == Vector3d.Zero
            && result.AngularVelocityDeltaB == Vector3d.Zero)
        {
            return true;
        }

        if (!TryPrepareVelocityStates(
                bodyA, bodyB,
                result.LinearVelocityDeltaA,
                result.AngularVelocityDeltaA,
                result.LinearVelocityDeltaB,
                result.AngularVelocityDeltaB,
                out Vector3d linearA,
                out Vector3d angularA,
                out Vector3d linearB,
                out Vector3d angularB))
        {
            return false;
        }

        if (result.HasRepresentableAppliedImpulse
            && result.HasRepresentableNormalVelocity
            && result.AppliedImpulseScalar != Fixed64.Zero)
        {
            pair.Context.Diagnostics.EmitResponseImpulse(
                pair,
                normal,
                result.AppliedImpulseScalar,
                result.NormalVelocity);
        }
        ApplyVelocityStates(
            bodyA, bodyB,
            linearA,
            angularA,
            linearB,
            angularB);
        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector3d ResolveLinearVelocity(SolidBody? body) =>
        body == null ? Vector3d.Zero : body.ProjectLinearMotion(
            body.IsKinematic
                ? body.SampleContinuousCollisionLinearVelocity(Fixed64.One)
                : body.LinearVelocity);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector3d ResolveAngularVelocity(SolidBody? body) =>
        body == null ? Vector3d.Zero : body.ProjectAngularMotion(
            body.IsKinematic
                ? body.SampleContinuousCollisionAngularVelocity(Fixed64.One)
                : body.AngularVelocity);

    private static bool TryApplyExactImpulse(
        in SolverContact3D contact,
        in ExactLever3D exactA,
        in ExactLever3D exactB,
        Vector3d impulseB)
    {
        Vector3d impulseA = -impulseB;
        bool linearAResolved = TryGetLinearVelocityDelta(
            contact.A,
            impulseA,
            out Vector3d linearA);
        bool angularAResolved =
            ExactContactLever3D.TryGetAngularVelocityDelta(
            contact.A.Body,
            exactA,
            impulseA,
            out Vector3d angularA);
        bool linearBResolved = TryGetLinearVelocityDelta(
            contact.B,
            impulseB,
            out Vector3d linearB);
        bool angularBResolved =
            ExactContactLever3D.TryGetAngularVelocityDelta(
            contact.B.Body,
            exactB,
            impulseB,
            out Vector3d angularB);
        if (!(linearAResolved
            & angularAResolved
            & linearBResolved
            & angularBResolved))
        {
            return false;
        }

        return TryApplyVelocityDeltas(
            contact,
            linearA,
            angularA,
            linearB,
            angularB);
    }

    private static bool TryApplyCompactImpulse(
        in SolverContact3D contact,
        Vector3d impulseB)
    {
        Vector3d impulseA = -impulseB;
        bool linearAResolved = TryGetLinearVelocityDelta(
            contact.A,
            impulseA,
            out Vector3d linearA);
        bool angularAResolved = ContactNormalImpulse3D.TryComputeAngularVelocityDelta(
            contact.A.Body,
            contact.RelativeA.Vector,
            impulseA,
            out Vector3d angularA);
        bool linearBResolved = TryGetLinearVelocityDelta(
            contact.B,
            impulseB,
            out Vector3d linearB);
        bool angularBResolved = ContactNormalImpulse3D.TryComputeAngularVelocityDelta(
            contact.B.Body,
            contact.RelativeB.Vector,
            impulseB,
            out Vector3d angularB);
        if (!(linearAResolved
            & angularAResolved
            & linearBResolved
            & angularBResolved))
        {
            return false;
        }

        return TryApplyVelocityDeltas(
            contact,
            linearA,
            angularA,
            linearB,
            angularB);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool CanNegate(Vector3d value) =>
        value.X != Fixed64.MinValue
        && value.Y != Fixed64.MinValue
        && value.Z != Fixed64.MinValue;

    private static bool TryGetLinearVelocityDelta(
        ResponseBody3D body,
        Vector3d impulse,
        out Vector3d velocityDelta)
    {
        if (!body.HasSolverMobility || !body.Body!.CanTranslate)
        {
            velocityDelta = Vector3d.Zero;
            return true;
        }

        // The impulse is already resolved. Apply inverse mass once, with
        // the same checked scaling as a newly solved normal impulse.
        return ContactResponseArithmetic3D.TryScale(
            body.Body.ProjectLinearMotion(impulse), body.InverseMass, out velocityDelta);
    }

    private static bool TryPrepareVelocityStates(
        SolidBody? bodyA,
        SolidBody? bodyB,
        Vector3d linearA,
        Vector3d angularA,
        Vector3d linearB,
        Vector3d angularB,
        out Vector3d preparedLinearA,
        out Vector3d preparedAngularA,
        out Vector3d preparedLinearB,
        out Vector3d preparedAngularB)
    {
        preparedLinearA = preparedAngularA = preparedLinearB = preparedAngularB = default;
        bool firstPrepared =
            bodyA == null || bodyA.TryPrepareCollisionVelocityState(
                linearA,
                angularA,
                out preparedLinearA,
                out preparedAngularA);
        bool secondPrepared =
            bodyB == null || bodyB.TryPrepareCollisionVelocityState(
                linearB,
                angularB,
                out preparedLinearB,
                out preparedAngularB);
        return firstPrepared & secondPrepared;
    }

    private static bool TryApplyVelocityDeltas(
        in SolverContact3D contact,
        Vector3d linearA,
        Vector3d angularA,
        Vector3d linearB,
        Vector3d angularB)
    {
        if (!TryPrepareVelocityStates(
                contact.A.Body, contact.B.Body,
                linearA,
                angularA,
                linearB,
                angularB,
                out Vector3d preparedLinearA,
                out Vector3d preparedAngularA,
                out Vector3d preparedLinearB,
                out Vector3d preparedAngularB))
        {
            return false;
        }

        ApplyVelocityStates(
            contact.A.Body, contact.B.Body,
            preparedLinearA,
            preparedAngularA,
            preparedLinearB,
            preparedAngularB);
        return true;
    }

    private static void ApplyVelocityStates(
        SolidBody? bodyA,
        SolidBody? bodyB,
        Vector3d linearA,
        Vector3d angularA,
        Vector3d linearB,
        Vector3d angularB)
    {
        bodyA?.ApplyCollisionVelocityState(linearA, angularA);
        bodyB?.ApplyCollisionVelocityState(linearB, angularB);
    }

    private static void GetExactLevers(
        CollisionPair pair,
        in SolverContact3D contact,
        Vector3d responsePositionA,
        Vector3d responsePositionB,
        out ExactLever3D exactA,
        out ExactLever3D exactB)
    {
        ManifoldContact manifoldContact =
            pair.Manifold.GetGroup(contact.GroupIndex)[contact.PointIndex];
        exactA = contact.A.Body == null
            ? ExactLever3D.Zero
            : manifoldContact.AnchorA.GetLeverFrom(new ContactAnchor(responsePositionA,
                contact.A.Body.Rotation, contact.A.Body.MotionPivot));
        exactB = contact.B.Body == null
            ? ExactLever3D.Zero
            : manifoldContact.AnchorB.GetLeverFrom(new ContactAnchor(responsePositionB,
                contact.B.Body.Rotation, contact.B.Body.MotionPivot));
    }

    private static void RejectResponse(CollisionPair pair, in SolverContact3D contact)
    {
        ClearWarmStartImpulse(pair, contact);
        GravitasLogger.Channel.Error($"Contact response is outside the representable velocity domain.");
    }

    private static void ClearWarmStartImpulse(
        CollisionPair pair,
        in SolverContact3D contact) =>
        pair.RemoveWarmStartImpulse(pair.Manifold.GetGroup(contact.GroupIndex).Key, contact.ContactId);

    private static bool IsWarmStartCompatible(Vector3d cachedNormal, Vector3d normal) =>
        Vector3d.Dot(cachedNormal, normal) >= WarmStartNormalCompatibilityThreshold;

    private static Vector3d ResolveContactNormal(Vector3d normal, Vector3d fallbackDirection) =>
        normal.MagnitudeSquared > Fixed64.Epsilon ? normal
            : fallbackDirection.MagnitudeSquared > Fixed64.Epsilon ? fallbackDirection.Normalized
            : Vector3d.Zero;
}
