//=======================================================================
// CollisionResponse2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Deterministic pure 2D manifold contact response.
/// </summary>
public static partial class CollisionResponse2D
{
    /// <summary>Penetration tolerated before positional correction is applied.</summary>
    public static readonly Fixed64 PenetrationSlop = (Fixed64)0.01f;

    /// <summary>Fraction of excess penetration corrected by the solver.</summary>
    public static readonly Fixed64 PenetrationCorrectionPercent = Fixed64.One;

    internal static ContactSolveState2D CaptureIncoming(CollisionPair2D pair)
    {
        pair.RetainWarmStart();
        SolidBody2D? a = pair.ColliderA.Body, b = pair.ColliderB.Body;
        return pair.Manifold.HasContact
            ? new ContactSolveState2D(pair, ReadContactMotion(a), ReadContactMotion(b)) : default;
    }

    private static Vector3d ReadContactMotion(SolidBody2D? body)
    {
        Vector2d velocity = ResolveLinearVelocity(body);
        return new Vector3d(velocity.X, velocity.Y, ResolveAngularVelocity(body));
    }

    internal static void Resolve(CollisionPair2D pair) =>
        ResolvePrepared(pair, CaptureIncoming(pair), applyCachedImpulse: true,
            applyPositionCorrection: true, standalone: true);

    internal static void Resolve(CollisionPair2D pair, bool applyCachedImpulse, bool applyPositionCorrection) =>
        ResolvePrepared(pair, CaptureIncoming(pair), applyCachedImpulse, applyPositionCorrection);

    // True only for a single compact row with no normal or tangent change.
    internal static bool ResolvePrepared(CollisionPair2D pair, in ContactSolveState2D incoming,
        bool applyCachedImpulse, bool applyPositionCorrection, bool standalone = false)
    {
        if (applyPositionCorrection) pair.ApplyRecovery();
        if (!TryCreateBodyPair(pair, out ResponseBody2D a, out ResponseBody2D b))
            return false;

        // A lone refinement row needs no group buffer. Rebuild it from the
        // live centers and cached load because another constraint can move
        // either endpoint or reverse the direction of the contact.
        if (!applyCachedImpulse && !applyPositionCorrection && pair.Manifold.Count == 1)
            return TryCreateContact(pair, a, b, incoming, 0, 0, out SolverContact2D row)
                && ResolveRow(pair, row, incoming, exactFallback: false);

        int groups = pair.Manifold.GroupCount;
        int iterations = standalone && pair.Manifold.Count > 1
            ? pair.ColliderA.Context.Settings.DiscreteSolverIterations : 1;

        // All groups must be warmed before any row changes their solution.
        // A single group can consume its prepared contacts immediately.
        if (groups > 1 && (applyCachedImpulse || applyPositionCorrection))
        {
            for (int g = 0; g < groups; g++)
                PrepareGroup(pair, a, b, incoming, g, applyCachedImpulse, applyPositionCorrection);
        }

        for (int iteration = 0; iteration < iterations; iteration++)
        {
            for (int g = 0; g < groups; g++)
            {
                bool prepare = groups == 1 && iteration == 0;
                SolverContactBuffer2D contacts = PrepareGroup(pair, a, b, incoming, g,
                    prepare && applyCachedImpulse, prepare && applyPositionCorrection);
                if (contacts.Count == 2 && TrySolveFace(pair, contacts, incoming, out bool frictionChanged))
                {
                    if (groups == 1 && !frictionChanged)
                        return false;
                    continue;
                }
                for (int i = 0; i < contacts.Count; i++)
                {
                    bool unchanged = ResolveRow(pair, contacts.GetContact(i), incoming, contacts.Count == 2);
                    if (pair.Manifold.Count == 1)
                        return unchanged;
                }
            }
        }
        return false;
    }

    private static SolverContactBuffer2D PrepareGroup(CollisionPair2D pair, ResponseBody2D a,
        ResponseBody2D b, in ContactSolveState2D incoming, int groupIndex, bool warm, bool correct)
    {
        SolverContactBuffer2D contacts = BuildContactBuffer(pair, a, b, incoming, groupIndex);
        if (!(warm || correct)) return contacts;

        bool rebuild = false;
        for (int i = 0; i < contacts.Count; i++)
        {
            SolverContact2D contact = contacts.GetContact(i);
            if (correct && (pair.Manifold.Count == 1 || IsCorrectionOwner(pair, contact)))
                ApplyPositionCorrection(contact);
            if (warm && !TryApplyCachedImpulse(pair, contact, incoming.CenterA.Origin, incoming.CenterB.Origin))
            {
                pair.RemoveWarmStartImpulse(contact.Group, contact.ContactId);
                rebuild = true;
            }
        }
        return rebuild ? BuildContactBuffer(pair, a, b, incoming, groupIndex) : contacts;
    }

    private static bool ResolveRow(CollisionPair2D pair, in SolverContact2D contact,
        in ContactSolveState2D incoming, bool exactFallback)
    {
        Vector2d linearA = ResolveLinearVelocity(contact.A.Body), linearB = ResolveLinearVelocity(contact.B.Body);
        Fixed64 angularA = ResolveAngularVelocity(contact.A.Body), angularB = ResolveAngularVelocity(contact.B.Body);
        Fixed64 threshold = pair.ColliderA.Context.Settings.RestitutionVelocityThreshold;
        Vector2d positionA = incoming.CenterA.Origin, positionB = incoming.CenterB.Origin;
        ContactNormalImpulseResult2D normal = default;
        bool resolved = !exactFallback && !contact.RelativeA.IsExact && !contact.RelativeB.IsExact
            && CanUseCompactAxisResponse(contact, contact.Normal, linearA, angularA, linearB, angularB)
            && (TryGetBounceTarget(contact, incoming, threshold, out Fixed64 target)
                & ContactNormalImpulse2D.TryCalculateAccumulatedDelta(
                    contact.A.Body, linearA, angularA, contact.RelativeA.Vector,
                    contact.B.Body, linearB, angularB, contact.RelativeB.Vector,
                    contact.Normal, target, contact.CachedNormalImpulse, Fixed64.One, Fixed64.One, out normal));
        bool compact = resolved;
        if (!resolved)
            resolved = TryCalculateExactNormalResult(pair, contact, positionA, positionB,
                linearA, angularA, linearB, angularB, threshold, out normal, incoming.Impact);

        if (!resolved || !TryApplyNormalImpulse(contact, normal))
        {
            RejectResponse(pair, contact);
            return false;
        }
        Fixed64 load = contact.CachedNormalImpulse + normal.ImpulseScalar;
        ResolveFriction(pair, contact, incoming, load, normal.HasRepresentableAccumulatedImpulse,
            linearA, angularA, linearB, angularB);
        return compact && normal.ImpulseScalar == Fixed64.Zero && contact.IsFrictionless;
    }

    private static bool TryGetBounceTarget(in SolverContact2D contact, in ContactSolveState2D incoming,
        Fixed64 threshold, out Fixed64 target)
    {
        target = Fixed64.Zero;
        if (contact.Restitution == Fixed64.Zero)
            return true;

        // Round once across both bodies. Two half-unit yaw contributions
        // can together put a contact strictly over the bounce threshold.
        Vector2d normal = contact.Normal;
        Vector3d a = incoming.MotionA, b = incoming.MotionB;
        bool valid;
        Fixed64 approach;
        if (a.Z == Fixed64.Zero & b.Z == Fixed64.Zero)
        {
            valid = Fixed64.TrySubtract(b.X, a.X, out Fixed64 x)
                & Fixed64.TrySubtract(b.Y, a.Y, out Fixed64 y)
                & Fixed64.TryAddProducts(x, normal.X, y, normal.Y, out approach);
        }
        else
            valid = TryProjectSpinningImpact(contact, a, b, out approach);
        Fixed64 restitution = approach < -threshold ? contact.Restitution : Fixed64.Zero;
        return valid & Fixed64.TryMultiplyDivide(approach, -restitution, Fixed64.One, out target);
    }

    private static bool TryProjectSpinningImpact(in SolverContact2D contact, Vector3d a, Vector3d b,
        out Fixed64 approach)
    {
        Vector2d normal = contact.Normal;
        bool valid = Fixed64.TrySubtractProducts(contact.RelativeA.Vector.X, normal.Y,
                contact.RelativeA.Vector.Y, normal.X, out Fixed64 torqueA)
            & Fixed64.TrySubtractProducts(contact.RelativeB.Vector.X, normal.Y,
                contact.RelativeB.Vector.Y, normal.X, out Fixed64 torqueB);
        Signed192 speed = WideArithmetic.AddSigned192(
            WideArithmetic.AddSigned192(ProductDifference(b.X, normal.X, a.X, normal.X),
                ProductDifference(b.Y, normal.Y, a.Y, normal.Y)),
            ProductDifference(b.Z, torqueB, a.Z, torqueA));
        return valid & Fixed64.TryGetSignedRawRatio(speed, Signed192.Raw(Fixed64.One), out approach);
    }

    private static bool ResolveFriction(CollisionPair2D pair, in SolverContact2D contact,
        in ContactSolveState2D incoming, Fixed64 load, bool representableLoad,
        Vector2d linearA = default, Fixed64 angularA = default,
        Vector2d linearB = default, Fixed64 angularB = default, bool coupled = false)
    {
        Fixed64 tangent = default;
        if (!contact.IsFrictionless
            && !TrySolveFrictionImpulse(pair, contact, incoming.CenterA.Origin, incoming.CenterB.Origin,
                linearA, angularA, linearB, angularB, pair.ColliderA.Context.Settings.RestitutionVelocityThreshold,
                representableLoad, load, out tangent, coupled ? default : incoming))
        {
            RejectResponse(pair, contact);
            return false;
        }
        pair.StoreWarmStartImpulse(contact.Group, contact.ContactId, load, tangent);
        return tangent != contact.CachedTangentImpulse;
    }

    private static bool IsCorrectionOwner(CollisionPair2D pair, SolverContact2D contact)
    {
        // Translation is shared by equal-normal samples; retain every velocity
        // row, but apply the deepest directional correction only once.
        for (int g = 0; g < pair.Manifold.GroupCount; g++)
        {
            ref ContactGroup2D group = ref pair.Manifold.GetGroup(g);
            for (int point = 0; point < group.Count; point++)
            {
                ManifoldContact2D other = group[point];
                if (ResolveContactNormal(pair, group.Key, other.Normal) != contact.Normal) continue;
                if (other.Depth > contact.Depth
                    || other.Depth == contact.Depth
                    && (g < contact.GroupIndex || g == contact.GroupIndex && point < contact.PointIndex)) return false;
            }
        }
        return true;
    }

    private static bool TryCreateBodyPair(
        CollisionPair2D pair,
        out ResponseBody2D bodyA,
        out ResponseBody2D bodyB)
    {
        bodyA = default;
        bodyB = default;

        if (pair.ColliderA.IsTrigger || pair.ColliderB.IsTrigger || !pair.Manifold.HasContact)
            return false;

        bodyA = ResponseBody2D.Create(pair.ColliderA);
        bodyB = ResponseBody2D.Create(pair.ColliderB);
        return bodyA.HasSolverMobility || bodyB.HasSolverMobility;
    }

    private static SolverContactBuffer2D BuildContactBuffer(
        CollisionPair2D pair,
        ResponseBody2D bodyA,
        ResponseBody2D bodyB,
        in ContactSolveState2D incoming,
        int groupIndex)
    {
        SolverContactBuffer2D contacts = default;
        for (int i = 0; i < pair.Manifold.GetGroup(groupIndex).Count; i++)
        {
            if (TryCreateContact(
                    pair,
                    bodyA,
                    bodyB,
                    incoming,
                    groupIndex, i,
                    out SolverContact2D contact))
                contacts.Add(contact);
        }

        return contacts;
    }

    private static bool TryCreateContact(
        CollisionPair2D pair,
        ResponseBody2D bodyA,
        ResponseBody2D bodyB,
        in ContactSolveState2D incoming,
        int groupIndex,
        int pointIndex,
        out SolverContact2D contact)
    {
        contact = default;
        ref ContactGroup2D surface = ref pair.Manifold.GetGroup(groupIndex);
        ManifoldContact2D manifoldContact = surface[pointIndex];
        ContactGroupKey group = surface.Key;
        Vector2d normal = ResolveContactNormal(pair, group, manifoldContact.Normal);
        if (normal == Vector2d.Zero)
            return false;
        bool first = groupIndex == 0 && pointIndex == 0;
        ContactLever2D relativeA = bodyA.Body == null ? ContactLever2D.Zero
            : incoming.CenterA.Resolve(manifoldContact.AnchorA, first);
        ContactLever2D relativeB = bodyB.Body == null ? ContactLever2D.Zero
            : incoming.CenterB.Resolve(manifoldContact.AnchorB, first);
        PhysicsMaterial materialA = manifoldContact.HasMaterialOverride
            ? manifoldContact.MaterialA
            : pair.ColliderA.Material;
        PhysicsMaterial materialB = manifoldContact.HasMaterialOverride
            ? manifoldContact.MaterialB
            : pair.ColliderB.Material;

        Fixed64 cachedNormalImpulse = Fixed64.Zero;
        Fixed64 cachedTangentImpulse = Fixed64.Zero;
        if (pair.TryGetWarmStartImpulse(group, manifoldContact.ContactId, out ContactWarmStartImpulse cached))
        {
            cachedNormalImpulse = cached.NormalImpulse;
            cachedTangentImpulse = cached.TangentImpulse;
        }

        contact = new SolverContact2D(
            groupIndex, pointIndex,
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
            cachedTangentImpulse, group);
        return true;
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool TryCalculateExactNormalResult(
        CollisionPair2D pair,
        SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB,
        Vector2d linearVelocityA,
        Fixed64 angularVelocityA,
        Vector2d linearVelocityB,
        Fixed64 angularVelocityB,
        Fixed64 restitutionVelocityThreshold,
        out ContactNormalImpulseResult2D result,
        in ContactResponseSnapshot impact)
    {
        // CCD may already have stopped the approach. Prove zero speed term by
        // term before building exact levers. A rounded dot can hide motion,
        // and restitution can still produce bounce from the incoming velocity.
        if (contact.Restitution == Fixed64.Zero
            & angularVelocityA == Fixed64.Zero & angularVelocityB == Fixed64.Zero
            & (contact.Normal.X == Fixed64.Zero | linearVelocityA.X == linearVelocityB.X)
            & (contact.Normal.Y == Fixed64.Zero | linearVelocityA.Y == linearVelocityB.Y)
            & contact.CachedNormalImpulse >= Fixed64.Zero
            & ExactContactLever2D.ToSpatial(contact.Normal).IsNormalized())
        {
            result = ContactNormalImpulse2D.Zero(Fixed64.Zero);
            return true;
        }

        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        return ContactNormalImpulse2D.TryCalculateAccumulatedDeltaExact(
            contact.A.Body,
            linearVelocityA,
            angularVelocityA,
            exactA,
            contact.B.Body,
            linearVelocityB,
            angularVelocityB,
            exactB,
            contact.Normal,
            contact.Restitution,
            restitutionVelocityThreshold,
            contact.CachedNormalImpulse,
            Fixed64.One,
            Fixed64.One,
            out result, impact);
    }

    private static void ApplyPositionCorrection(SolverContact2D contact)
    {
        Fixed64 correctionDepth = contact.Depth - PenetrationSlop;
        if (correctionDepth <= Fixed64.Zero)
            return;

        Fixed64 weightedDepth = correctionDepth * PenetrationCorrectionPercent;
        CollisionPositionCorrection.GetCorrections(weightedDepth, ExactContactLever2D.ToSpatial(contact.Normal),
            contact.A.InverseMass, ExactContactLever2D.ToSpatial(contact.A.Body?.ProjectLinearMotion(contact.Normal) ?? default),
            contact.B.InverseMass, ExactContactLever2D.ToSpatial(contact.B.Body?.ProjectLinearMotion(contact.Normal) ?? default),
            out Vector3d spatialA, out Vector3d spatialB);
        Vector2d correctionA = spatialA.ToVector2d();
        Vector2d correctionB = spatialB.ToVector2d();
        // Prepare both endpoints before publishing either participant's correction.
        Vector2d positionA = contact.A.Body?.PrepareCollisionPositionCorrection(correctionA) ?? default;
        Vector2d positionB = contact.B.Body?.PrepareCollisionPositionCorrection(correctionB) ?? default;
        contact.A.Body?.ApplyCollisionPositionState(positionA);
        contact.B.Body?.ApplyCollisionPositionState(positionB);
    }

    private static bool TryApplyCachedImpulse(
        CollisionPair2D pair,
        SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB)
    {
        if (contact.CachedNormalImpulse == Fixed64.Zero && contact.CachedTangentImpulse == Fixed64.Zero)
            return true;

        return TryApplyContactImpulseCombination(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            contact.Normal,
            contact.CachedNormalImpulse,
            contact.Tangent,
            contact.CachedTangentImpulse, requireUnclipped: true);
    }

    private static bool TryApplyNormalImpulse(
        in SolverContact2D contact,
        ContactNormalImpulseResult2D result)
    {
        if (result.LinearVelocityDeltaA == Vector2d.Zero
            && result.AngularVelocityDeltaA == Fixed64.Zero
            && result.LinearVelocityDeltaB == Vector2d.Zero
            && result.AngularVelocityDeltaB == Fixed64.Zero)
        {
            return true;
        }

        return TryApplyVelocityDeltas(
            contact,
            result.LinearVelocityDeltaA,
            result.AngularVelocityDeltaA,
            result.LinearVelocityDeltaB,
            result.AngularVelocityDeltaB);
    }

    private static void ApplyVelocityDelta(
        ResponseBody2D body,
        Vector2d linearVelocityDelta,
        Fixed64 angularVelocityDelta)
    {
        if (!body.HasSolverMobility)
            return;

        if (body.CanTranslate)
            body.Body!.ApplyCollisionLinearVelocityDelta(linearVelocityDelta);
        if (body.CanRotate)
            body.Body!.ApplyCollisionAngularVelocityDelta(angularVelocityDelta);
    }

    private static bool TrySolveFrictionImpulse(
        CollisionPair2D pair,
        in SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB,
        Vector2d normalLinearVelocityA,
        Fixed64 normalAngularVelocityA,
        Vector2d normalLinearVelocityB,
        Fixed64 normalAngularVelocityB,
        Fixed64 restitutionVelocityThreshold,
        bool representableLoad,
        Fixed64 normalImpulseScalar,
        out Fixed64 accumulated,
        in ContactSolveState2D incoming)
    {
        accumulated = default;

        // Sample again for friction. The normal impulse may have changed either body.
        Vector2d linearA = ResolveLinearVelocity(contact.A.Body), linearB = ResolveLinearVelocity(contact.B.Body);
        Fixed64 angularA = ResolveAngularVelocity(contact.A.Body), angularB = ResolveAngularVelocity(contact.B.Body);
        if (contact.RelativeA.IsExact | contact.RelativeB.IsExact
            || !representableLoad
            || !CanUseCompactAxisResponse(contact, contact.Tangent, linearA, angularA, linearB, angularB)
            || !Fixed64.TryMultiplyDivide(
                normalImpulseScalar,
                contact.StaticFriction,
                Fixed64.One,
                out Fixed64 staticFrictionLimit)
            || !Fixed64.TryMultiplyDivide(
                normalImpulseScalar,
                contact.DynamicFriction,
                Fixed64.One,
                out Fixed64 dynamicFrictionLimit))
        {
            return TrySolveFrictionImpulseExact(
                pair,
                contact,
                responsePositionA,
                responsePositionB,
                normalLinearVelocityA,
                normalAngularVelocityA,
                normalLinearVelocityB,
                normalAngularVelocityB,
                restitutionVelocityThreshold,
                normalImpulseScalar,
                out accumulated, incoming);
        }

        Fixed64 impulseScalar = Fixed64.Zero;
        if (staticFrictionLimit > Fixed64.Zero || dynamicFrictionLimit > Fixed64.Zero)
        {
            Vector3d spatialTangent =
                ExactContactLever2D.ToSpatial(contact.Tangent);
            Fixed64 tangentVelocity = default;
            bool tangentVelocityResolved =
                ContactResponseArithmetic3D.TryGetRelativePointVelocity(
                    ExactContactLever2D.ToSpatial(linearA),
                    new Vector3d(Fixed64.Zero, -angularA, Fixed64.Zero),
                    ExactContactLever2D.ToSpatial(contact.RelativeA.Vector),
                    ExactContactLever2D.ToSpatial(linearB),
                    new Vector3d(Fixed64.Zero, -angularB, Fixed64.Zero),
                    ExactContactLever2D.ToSpatial(contact.RelativeB.Vector),
                    spatialTangent,
                    out Vector3d relativeVelocity)
                && ContactResponseArithmetic3D.TryDot(
                    relativeVelocity,
                    spatialTangent,
                    out tangentVelocity);
            bool denominatorResolved =
                ContactNormalImpulse2D.TryComputeDenominator(
                    contact.A.Body,
                    contact.RelativeA.Vector,
                    contact.B.Body,
                    contact.RelativeB.Vector,
                    contact.Tangent,
                    out Fixed64 denominator);
            if (!(tangentVelocityResolved & denominatorResolved))
            {
                return TrySolveFrictionImpulseExact(
                    pair,
                    contact,
                    responsePositionA,
                    responsePositionB,
                    normalLinearVelocityA,
                    normalAngularVelocityA,
                    normalLinearVelocityB,
                    normalAngularVelocityB,
                    restitutionVelocityThreshold,
                    normalImpulseScalar,
                    out accumulated, incoming);
            }
            if (tangentVelocity.Abs() > Fixed64.Epsilon
                && denominator > Fixed64.Zero
                && !Fixed64.TryMultiplyDivide(
                    -tangentVelocity,
                    Fixed64.One,
                    denominator,
                    out impulseScalar))
            {
                return TrySolveFrictionImpulseExact(
                    pair,
                    contact,
                    responsePositionA,
                    responsePositionB,
                    normalLinearVelocityA,
                    normalAngularVelocityA,
                    normalLinearVelocityB,
                    normalAngularVelocityB,
                    restitutionVelocityThreshold,
                    normalImpulseScalar,
                    out accumulated, incoming);
            }
        }

        if (!Fixed64.TryAdd(
                contact.CachedTangentImpulse,
                impulseScalar,
                out Fixed64 desiredAccumulated))
        {
            return TrySolveFrictionImpulseExact(
                pair,
                contact,
                responsePositionA,
                responsePositionB,
                normalLinearVelocityA,
                normalAngularVelocityA,
                normalLinearVelocityB,
                normalAngularVelocityB,
                restitutionVelocityThreshold,
                normalImpulseScalar,
                out accumulated, incoming);
        }
        accumulated = desiredAccumulated >= -staticFrictionLimit
            && desiredAccumulated <= staticFrictionLimit
            ? desiredAccumulated
            : FixedMath.Clamp(
                desiredAccumulated,
                -dynamicFrictionLimit,
                dynamicFrictionLimit);
        if (!Fixed64.TrySubtract(
                accumulated,
                contact.CachedTangentImpulse,
                out impulseScalar))
        {
            return TrySolveFrictionImpulseExact(
                pair,
                contact,
                responsePositionA,
                responsePositionB,
                normalLinearVelocityA,
                normalAngularVelocityA,
                normalLinearVelocityB,
                normalAngularVelocityB,
                restitutionVelocityThreshold,
                normalImpulseScalar,
                out accumulated, incoming);
        }
        return impulseScalar == Fixed64.Zero
            || TryApplyContactImpulseCombination(
                pair,
                contact,
                responsePositionA,
                responsePositionB,
                contact.Normal,
                Fixed64.Zero,
                contact.Tangent,
                impulseScalar);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static bool TrySolveFrictionImpulseExact(
        CollisionPair2D pair,
        SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB,
        Vector2d normalLinearVelocityA,
        Fixed64 normalAngularVelocityA,
        Vector2d normalLinearVelocityB,
        Fixed64 normalAngularVelocityB,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 normalImpulseScalar,
        out Fixed64 accumulated,
        in ContactSolveState2D incoming)
    {
        ContactResponseSnapshot impact = incoming.IsValid ? incoming.Impact : default;
        accumulated = default;
        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        Vector3d spatialNormal =
            ExactContactLever2D.ToSpatial(contact.Normal);
        var normalConstraint = new ExactNormalConstraint3D(
            ExactContactLever2D.CreateResponseOperand(
                contact.A.Body,
                normalLinearVelocityA,
                normalAngularVelocityA,
                exactA,
                -spatialNormal),
            ExactContactLever2D.CreateResponseOperand(
                contact.B.Body,
                normalLinearVelocityB,
                normalAngularVelocityB,
                exactB,
                spatialNormal),
            spatialNormal,
            contact.Restitution,
            restitutionVelocityThreshold,
            // A coupled face supplies the completed normal load. Do not
            // recompute an independent row when friction needs wide math.
            impact.IsValid ? contact.CachedNormalImpulse : normalImpulseScalar,
            impact.IsValid ? Fixed64.One : Fixed64.Zero,
            impact.IsValid ? Fixed64.One : Fixed64.Zero);
        Vector3d spatialTangent =
            ExactContactLever2D.ToSpatial(contact.Tangent);
        if (!ExactContactResponseKernel.TryGetCoulombLineResponse(
                normalConstraint,
                ExactContactLever2D.CreateResponseOperand(
                    contact.A.Body,
                    ResolveLinearVelocity(contact.A.Body),
                    ResolveAngularVelocity(contact.A.Body),
                    exactA,
                    -spatialTangent),
                ExactContactLever2D.CreateResponseOperand(
                    contact.B.Body,
                    ResolveLinearVelocity(contact.B.Body),
                    ResolveAngularVelocity(contact.B.Body),
                    exactB,
                    spatialTangent),
                spatialTangent,
                contact.CachedTangentImpulse,
                contact.StaticFriction,
                contact.DynamicFriction,
                out ExactCoulombResponse3D response, impact))
        {
            return false;
        }

        accumulated = response.TryGetPrimaryAccumulatedImpulse(
                out Fixed64 projectedAccumulated)
            ? projectedAccumulated
            : Fixed64.Zero;
        return !response.HasAppliedImpulse
            || TryApplyVelocityDeltas(
                contact,
                ExactContactLever2D.ToPlanar(
                    response.FirstLinearVelocityDelta),
                ExactContactLever2D.ToPlanarAngular(
                    response.FirstAngularVelocityDelta),
                ExactContactLever2D.ToPlanar(
                    response.SecondLinearVelocityDelta),
                ExactContactLever2D.ToPlanarAngular(
                    response.SecondAngularVelocityDelta));
    }

    private static bool CanUseCompactAxisResponse(
        in SolverContact2D contact,
        Vector2d axis, Vector2d linearA, Fixed64 angularA, Vector2d linearB, Fixed64 angularB) =>
        !(HasPartialProjection(contact.A, axis) | HasPartialProjection(contact.B, axis))
        && ExactContactLever2D.CanUseCompactResponse(
            contact.A.Body, linearA, angularA, contact.RelativeA.Vector,
            contact.B.Body, linearB, angularB, contact.RelativeB.Vector, axis);

    private static bool TryApplyContactImpulseCombination(
        CollisionPair2D pair,
        SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB,
        Vector2d firstAxis,
        Fixed64 firstScale,
        Vector2d secondAxis,
        Fixed64 secondScale, bool requireUnclipped = false)
    {
        if (!contact.RelativeA.IsExact
            && !contact.RelativeB.IsExact
            && Vector3d.TryLinearCombination(
                ExactContactLever2D.ToSpatial(firstAxis),
                firstScale,
                ExactContactLever2D.ToSpatial(secondAxis),
                secondScale,
                Vector3d.Zero,
                Fixed64.Zero,
                out Vector3d spatialImpulse)
            && TryApplyCompactImpulse(
                contact,
                ExactContactLever2D.ToPlanar(spatialImpulse), requireUnclipped))
        {
            return true;
        }

        GetExactLevers(
            pair,
            contact,
            responsePositionA,
            responsePositionB,
            out ExactLever3D exactA,
            out ExactLever3D exactB);
        return ExactContactLever2D.TryGetImpulseVelocityDeltas(
                contact.A.Body,
                exactA,
                contact.B.Body,
                exactB,
                firstAxis,
                firstScale,
                secondAxis,
                secondScale,
                out Vector2d linearA,
                out Fixed64 angularA,
                out Vector2d linearB,
                out Fixed64 angularB)
            && TryApplyVelocityDeltas(
                contact,
                linearA,
                angularA,
                linearB,
                angularB, requireUnclipped);
    }

    private static bool TryApplyCompactImpulse(
        SolverContact2D contact,
        Vector2d impulseB, bool requireUnclipped)
    {
        Vector2d impulseA = -impulseB;
        bool linearAResolved = TryGetLinearVelocityDelta(
            contact.A,
            impulseA,
            out Vector2d linearA);
        bool angularAResolved = TryGetAngularVelocityDelta(
            contact.A,
            contact.RelativeA.Vector,
            impulseA,
            out Fixed64 angularA);
        bool linearBResolved = TryGetLinearVelocityDelta(
            contact.B,
            impulseB,
            out Vector2d linearB);
        bool angularBResolved = TryGetAngularVelocityDelta(
            contact.B,
            contact.RelativeB.Vector,
            impulseB,
            out Fixed64 angularB);
        return linearAResolved
            & angularAResolved
            & linearBResolved
            & angularBResolved
            && TryApplyVelocityDeltas(
                contact,
                linearA,
                angularA,
                linearB,
                angularB, requireUnclipped);
    }

    private static bool TryGetLinearVelocityDelta(
        ResponseBody2D body,
        Vector2d impulse,
        out Vector2d velocityDelta)
    {
        if (!body.CanTranslate)
        {
            velocityDelta = Vector2d.Zero;
            return true;
        }

        return ContinuousCollisionImpulsePolicy.TryResolveVelocityDelta(
            body.Body!.ProjectLinearMotion(impulse),
            Fixed64.One,
            body.InverseMass,
            Fixed64.One,
            out velocityDelta);
    }

    private static bool TryGetAngularVelocityDelta(
        ResponseBody2D body,
        Vector2d relativeContactPoint,
        Vector2d impulse,
        out Fixed64 velocityDelta)
    {
        velocityDelta = Fixed64.Zero;
        if (!body.CanRotate)
            return true;

        return ContactResponseArithmetic3D.TryCross(
                ExactContactLever2D.ToSpatial(relativeContactPoint),
                ExactContactLever2D.ToSpatial(impulse),
                out Vector3d torque)
            && Fixed64.TryMultiplyDivide(
                -torque.Y,
                body.InverseMoment,
                Fixed64.One,
                out velocityDelta);
    }

    private static bool FitsSpeedLimit(ResponseBody2D endpoint, Vector2d linear, Fixed64 angular)
    {
        SolidBody2D? body = endpoint.Body;
        return body == null || TryPreparePublishedSupportMotion(ReadMotion(body),
            new Vector3d(linear.X, linear.Y, angular), body.Context.Environment.MaxSpeed, out _);
    }

    private static bool TryApplyVelocityDeltas(
        in SolverContact2D contact,
        Vector2d linearA,
        Fixed64 angularA,
        Vector2d linearB,
        Fixed64 angularB, bool requireUnclipped = false)
    {
        // A clamped warm start would leave unapplied impulse in the cache.
        if (requireUnclipped && !(FitsSpeedLimit(contact.A, linearA, angularA)
            & FitsSpeedLimit(contact.B, linearB, angularB)))
            return false;
        bool firstFits = contact.A.Body?.CanApplyCollisionVelocityDeltas(
                linearA,
                angularA)
            ?? true;
        bool secondFits = contact.B.Body?.CanApplyCollisionVelocityDeltas(
                linearB,
                angularB)
            ?? true;
        if (!(firstFits & secondFits))
            return false;

        ApplyVelocityDelta(contact.A, linearA, angularA);
        ApplyVelocityDelta(contact.B, linearB, angularB);
        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Vector2d ResolveLinearVelocity(SolidBody2D? body) =>
        body == null
            ? Vector2d.Zero
            : body.ProjectLinearMotion(
                body.IsKinematic
                    ? body.SampleContinuousCollisionLinearVelocity(Fixed64.One)
                    : body.LinearVelocity);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static Fixed64 ResolveAngularVelocity(SolidBody2D? body) =>
        body == null
            ? Fixed64.Zero
            : body.IsKinematic
                ? body.SampleContinuousCollisionAngularVelocity(Fixed64.One)
                : body.AngularVelocity;

    private static Vector2d ResolveContactNormal(CollisionPair2D pair,
        in ContactGroupKey group, Vector2d normal) =>
        ResolveContactNormal(normal, group.SourceIdA != 0 || group.SourceIdB != 0
            ? Vector2d.Zero : pair.ColliderB.Center - pair.ColliderA.Center);

    private static Vector2d ResolveContactNormal(Vector2d normal, Vector2d fallbackDirection)
    {
        Vector2d resolved = normal.MagnitudeSquared > Fixed64.Epsilon
            ? normal.Normalized
            : fallbackDirection.MagnitudeSquared > Fixed64.Epsilon
                ? fallbackDirection.Normalized
                : Vector2d.Zero;

        if (resolved == Vector2d.Zero)
            return resolved;

        return fallbackDirection.MagnitudeSquared > Fixed64.Epsilon
            && Vector2d.Dot(resolved, fallbackDirection) < Fixed64.Zero
                ? -resolved
                : resolved;
    }

    private static void GetExactLevers(
        CollisionPair2D pair,
        SolverContact2D contact,
        Vector2d responsePositionA,
        Vector2d responsePositionB,
        out ExactLever3D exactA,
        out ExactLever3D exactB)
    {
        ManifoldContact2D manifoldContact =
            pair.Manifold.GetGroup(contact.GroupIndex)[contact.PointIndex];
        ContactAnchor2D zero =
            ContactAnchor2D.FromWorldPoint(Vector2d.Zero);
        exactA = contact.A.Body == null
            ? zero.GetXZLeverFrom(zero)
            : manifoldContact.AnchorA.GetXZLeverFrom(
                new ContactAnchor2D(
                    responsePositionA,
                    contact.A.Body.Rotation,
                    contact.A.Body.MotionPivot));
        exactB = contact.B.Body == null
            ? zero.GetXZLeverFrom(zero)
            : manifoldContact.AnchorB.GetXZLeverFrom(
                new ContactAnchor2D(
                    responsePositionB,
                    contact.B.Body.Rotation,
                    contact.B.Body.MotionPivot));
    }

    private static void RejectResponse(CollisionPair2D pair, SolverContact2D contact)
    {
        pair.RemoveWarmStartImpulse(contact.Group, contact.ContactId);
        GravitasLogger.Channel.Error(
            $"2D contact response is outside the representable velocity domain.");
    }
}
