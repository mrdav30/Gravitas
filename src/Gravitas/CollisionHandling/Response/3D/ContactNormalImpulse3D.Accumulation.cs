//=======================================================================
// ContactNormalImpulse3D.Accumulation.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <content>Owns accumulated unilateral impulses and frozen incoming restitution targets.</content>
internal static partial class ContactNormalImpulse3D
{
    internal static ContactNormalImpulseResult3D CalculateAccumulatedDelta(
        SolidBody? bodyA,
        Vector3d linearVelocityA,
        Vector3d angularVelocityA,
        Vector3d relativeContactPointA,
        SolidBody? bodyB,
        Vector3d linearVelocityB,
        Vector3d angularVelocityB,
        Vector3d relativeContactPointB,
        Vector3d normal,
        Fixed64 restitution,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 accumulatedImpulse,
        Fixed64 positiveImpulseScale,
        Fixed64 negativeImpulseScale)
    {
        _ = TryCalculateAccumulatedDelta(
            bodyA,
            linearVelocityA,
            angularVelocityA,
            relativeContactPointA,
            bodyB,
            linearVelocityB,
            angularVelocityB,
            relativeContactPointB,
            normal,
            restitution,
            restitutionVelocityThreshold,
            accumulatedImpulse,
            positiveImpulseScale,
            negativeImpulseScale,
            out ContactNormalImpulseResult3D result);
        return result;
    }

    internal static bool TryCalculateAccumulatedDelta(
        SolidBody? bodyA,
        Vector3d linearVelocityA,
        Vector3d angularVelocityA,
        Vector3d relativeContactPointA,
        SolidBody? bodyB,
        Vector3d linearVelocityB,
        Vector3d angularVelocityB,
        Vector3d relativeContactPointB,
        Vector3d normal,
        Fixed64 restitution,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 accumulatedImpulse,
        Fixed64 positiveImpulseScale,
        Fixed64 negativeImpulseScale,
        out ContactNormalImpulseResult3D result)
    {
        result = default;
        if (!TryComputeNormalVelocity(
                linearVelocityA,
                angularVelocityA,
                relativeContactPointA,
                linearVelocityB,
                angularVelocityB,
                relativeContactPointB,
                normal,
                out Fixed64 normalVelocity)
            || !TryComputeDenominator(
                bodyA,
                relativeContactPointA,
                bodyB,
                relativeContactPointB,
                normal,
                out ContactEffectiveMassTerms3D denominator))
        {
            return false;
        }

        if (denominator.SaturatedSum <= Fixed64.Zero)
        {
            result = Zero(normalVelocity);
            return true;
        }

        if (!TryCalculateAccumulatedImpulseDelta(
                normalVelocity,
                denominator,
                restitution,
                restitutionVelocityThreshold,
                accumulatedImpulse,
                positiveImpulseScale,
                negativeImpulseScale,
                out Fixed64 impulseScalar))
        {
            return false;
        }

        return TryCreateAccumulatedResult(bodyA, relativeContactPointA,
            bodyB, relativeContactPointB, normal, normalVelocity, impulseScalar, out result);
    }

    private static bool TryCreateAccumulatedResult(SolidBody? bodyA,
        Vector3d relativeContactPointA, SolidBody? bodyB, Vector3d relativeContactPointB,
        Vector3d normal, Fixed64 normalVelocity, Fixed64 impulseScalar,
        out ContactNormalImpulseResult3D result)
    {
        result = default;
        if (impulseScalar == Fixed64.Zero)
        {
            result = Zero(normalVelocity);
            return true;
        }

        Vector3d impulseB = normal * impulseScalar;
        Vector3d impulseA = -impulseB;
        bool linearAResolved = TryComputeLinearVelocityDelta(
            bodyA,
            impulseA,
            out Vector3d linearVelocityDeltaA);
        bool angularAResolved = TryComputeAngularVelocityDelta(
            bodyA,
            relativeContactPointA,
            impulseA,
            out Vector3d angularVelocityDeltaA);
        bool linearBResolved = TryComputeLinearVelocityDelta(
            bodyB,
            impulseB,
            out Vector3d linearVelocityDeltaB);
        bool angularBResolved = TryComputeAngularVelocityDelta(
            bodyB,
            relativeContactPointB,
            impulseB,
            out Vector3d angularVelocityDeltaB);
        if (!(linearAResolved
            & angularAResolved
            & linearBResolved
            & angularBResolved))
        {
            return false;
        }

        result = new ContactNormalImpulseResult3D(
            normalVelocity,
            impulseScalar,
            linearVelocityDeltaA,
            angularVelocityDeltaA,
            linearVelocityDeltaB,
            angularVelocityDeltaB);
        return true;
    }

    // With no spin and a signed coordinate normal through both centers,
    // neither the unit direction nor the scaled impulse can produce torque.
    // A rounded zero moment would not prove this. Use the same compact load
    // and checked signed velocity changes in both dimensions.
    internal static bool TryCalculateCentralDelta(
        Vector3d normal, Vector3d leverA, Vector3d leverB,
        Vector3d linearA, Vector3d linearB, Fixed64 inverseMassA, Fixed64 inverseMassB,
        Fixed64 cached, out ContactNormalImpulseResult3D result)
    {
        result = default;
        if (!IsCentralAxis(normal, leverA, leverB)
            || !Vector3d.TrySubtract(linearB, linearA, out Vector3d relative)
            || !ContactResponseArithmetic3D.TryDot(relative, normal, out Fixed64 velocity)
            || !Fixed64.TryAdd(inverseMassA, inverseMassB, out Fixed64 sum)
            || sum == Fixed64.Zero)
            return false;

        // Central motion has no angular terms. Reuse the checked mass sum
        // and round the requested impulse once. For two unit masses, halve
        // before negating so even MinValue is representable.
        bool unitMasses = inverseMassA == Fixed64.One & inverseMassB == Fixed64.One;
        Fixed64 requested;
        if (unitMasses)
            requested = -(velocity * Fixed64.Half);
        else if (!Fixed64.TryMultiplyDivide(velocity, -Fixed64.One, sum, out requested))
        {
            // A separating overflow can only release the entire cached load.
            if (velocity < Fixed64.Zero)
                return false;
            requested = -cached;
        }

        if (!Fixed64.TryAdd(cached, requested, out Fixed64 load))
            return false;
        Fixed64 delta = load < Fixed64.Zero ? -cached : requested;
        if (delta == Fixed64.Zero)
        {
            result = Zero(velocity);
            return true;
        }

        Vector3d impulse = normal * delta;
        if (unitMasses)
        {
            result = new ContactNormalImpulseResult3D(velocity, delta, -impulse, default, impulse, default);
            return true;
        }

        if (!(ContactResponseArithmetic3D.TryScale(-impulse, inverseMassA, out Vector3d changeA)
            & ContactResponseArithmetic3D.TryScale(impulse, inverseMassB, out Vector3d changeB)))
            return false;

        result = new ContactNormalImpulseResult3D(velocity, delta, changeA, default, changeB, default);
        return true;
    }

    internal static bool IsCentralAxis(Vector3d normal, Vector3d a, Vector3d b)
    {
        bool x = normal.X == Fixed64.Zero & a.X == Fixed64.Zero & b.X == Fixed64.Zero;
        bool y = normal.Y == Fixed64.Zero & a.Y == Fixed64.Zero & b.Y == Fixed64.Zero;
        bool z = normal.Z == Fixed64.Zero & a.Z == Fixed64.Zero & b.Z == Fixed64.Zero;
        return (x & y & IsUnit(normal.Z)) | (x & z & IsUnit(normal.Y)) | (y & z & IsUnit(normal.X));
    }

    private static bool IsUnit(Fixed64 value) => value == Fixed64.One | value == -Fixed64.One;

    // Each component along the normal must agree. A rounded dot product
    // could hide a small difference. Unresolved witness normals fall back.
    internal static bool HasNoNormalMotion(Vector3d normal, Vector3d linearA, Vector3d angularA,
        Vector3d linearB, Vector3d angularB) =>
        angularA == Vector3d.Zero & angularB == Vector3d.Zero
        & (normal.X == Fixed64.Zero | linearA.X == linearB.X)
        & (normal.Y == Fixed64.Zero | linearA.Y == linearB.Y)
        & (normal.Z == Fixed64.Zero | linearA.Z == linearB.Z)
        && normal.IsNormalized();

    // Inelastic contacts have no incoming bounce target. Neighboring rows
    // can still change spin, so recheck central motion on every refinement.
    internal static bool TryRefineNormal(
        SolidBody? bodyA, Vector3d linearVelocityA, Vector3d angularVelocityA, Vector3d relativeContactPointA,
        SolidBody? bodyB, Vector3d linearVelocityB, Vector3d angularVelocityB, Vector3d relativeContactPointB,
        Vector3d normal, Fixed64 accumulatedImpulse, out ContactNormalImpulseResult3D result)
    {
        if (accumulatedImpulse >= Fixed64.Zero && angularVelocityA == Vector3d.Zero && angularVelocityB == Vector3d.Zero
            && bodyA != null && bodyB != null
            && ((bodyA.FreezeAxes | bodyB.FreezeAxes) & BodyFreezeAxes3D.Position) == 0
            && TryCalculateCentralDelta(normal, relativeContactPointA, relativeContactPointB,
                linearVelocityA, linearVelocityB, bodyA.EffectiveInverseMass, bodyB.EffectiveInverseMass,
                accumulatedImpulse, out result))
            return true;

        return TryCalculateAccumulatedDelta(bodyA, linearVelocityA, angularVelocityA,
            relativeContactPointA, bodyB, linearVelocityB, angularVelocityB,
            relativeContactPointB, normal, Fixed64.Zero, Fixed64.Zero,
            accumulatedImpulse, Fixed64.One, Fixed64.One, out result);
    }

    internal static bool TryCalculateAccumulatedDeltaWithImpact(
        SolidBody? bodyA, Vector3d linearVelocityA, Vector3d angularVelocityA,
        Vector3d relativeContactPointA, SolidBody? bodyB, Vector3d linearVelocityB,
        Vector3d angularVelocityB, Vector3d relativeContactPointB, Vector3d normal,
        Fixed64 restitution, Fixed64 restitutionVelocityThreshold, Fixed64 accumulatedImpulse,
        in Vector3d incomingLinearA, in Vector3d incomingAngularA,
        in Vector3d incomingLinearB, in Vector3d incomingAngularB,
        out ContactNormalImpulseResult3D result)
    {
        // CCD may already have stopped the approach. Check each term so
        // rounding cannot hide motion. Friction still uses the cached load.
        bool inelastic = restitution == Fixed64.Zero & accumulatedImpulse >= Fixed64.Zero;
        if (inelastic && HasNoNormalMotion(normal, linearVelocityA, angularVelocityA, linearVelocityB, angularVelocityB))
        {
            result = Zero(Fixed64.Zero);
            return true;
        }

        if (restitution == Fixed64.Zero)
            return TryRefineNormal(bodyA, linearVelocityA, angularVelocityA, relativeContactPointA,
                bodyB, linearVelocityB, angularVelocityB, relativeContactPointB, normal,
                accumulatedImpulse, out result);
        result = default;
        if (!TryComputeNormalVelocity(linearVelocityA, angularVelocityA, relativeContactPointA,
                linearVelocityB, angularVelocityB, relativeContactPointB, normal, out Fixed64 velocity)
            || !TryComputeNormalVelocity(incomingLinearA, incomingAngularA, relativeContactPointA,
                incomingLinearB, incomingAngularB, relativeContactPointB, normal, out Fixed64 incoming)
            || !TryComputeDenominator(bodyA, relativeContactPointA, bodyB,
                relativeContactPointB, normal, out ContactEffectiveMassTerms3D denominator))
            return false;
        if (denominator.SaturatedSum <= Fixed64.Zero)
        {
            result = Zero(velocity);
            return true;
        }
        Fixed64 bounce = incoming < -restitutionVelocityThreshold ? restitution : Fixed64.Zero;
        // Fuse v_current + e*v_incoming before division. Materializing a rounded
        // bounce speed here would add another rounding to the completed impulse.
        Signed320 numerator = WideArithmetic.Negate(WideArithmetic.AddSigned320(
            WideArithmetic.MultiplySigned192(Signed192.Raw(velocity), Signed192.One),
            WideArithmetic.MultiplySigned192(Signed192.Raw(incoming), Signed192.Raw(bounce))));
        Signed192 sum = WideArithmetic.AddSigned192(
            WideArithmetic.AddSigned192(Signed192.Raw(denominator.LinearA), Signed192.Raw(denominator.LinearB)),
            WideArithmetic.AddSigned192(Signed192.Raw(denominator.AngularA), Signed192.Raw(denominator.AngularB)));
        Fixed64 impulse;
        if (!Fixed64.TryGetSignedRawRatio(Signed832.ExtendValue(Signed576.ExtendValue(numerator)), Signed832.ExtendValue(sum), 0, out Fixed64 delta))
        {
            if (numerator.Sign >= 0) return false;
            impulse = -accumulatedImpulse;
        }
        else if (!Fixed64.TryAdd(accumulatedImpulse, delta, out Fixed64 accumulated)
            || !Fixed64.TrySubtract(FixedMath.Max(Fixed64.Zero, accumulated), accumulatedImpulse, out impulse))
            return false;
        return TryCreateAccumulatedResult(bodyA, relativeContactPointA, bodyB,
            relativeContactPointB, normal, velocity, impulse, out result);
    }

    internal static bool TryCalculateAccumulatedDeltaExact(
        SolidBody? bodyA,
        Vector3d linearVelocityA,
        Vector3d angularVelocityA,
        in ExactLever3D relativeContactPointA,
        SolidBody? bodyB,
        Vector3d linearVelocityB,
        Vector3d angularVelocityB,
        in ExactLever3D relativeContactPointB,
        Vector3d normal,
        Fixed64 restitution,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 accumulatedImpulse,
        Fixed64 positiveImpulseScale,
        Fixed64 negativeImpulseScale,
        out ContactNormalImpulseResult3D result,
        in ContactResponseSnapshot impact = default)
    {
        result = default;
        if (!ExactContactLever3D.TryGetAccumulatedNormalResponse(
                bodyA,
                linearVelocityA,
                angularVelocityA,
                relativeContactPointA,
                bodyB,
                linearVelocityB,
                angularVelocityB,
                relativeContactPointB,
                normal,
                restitution,
                restitutionVelocityThreshold,
                accumulatedImpulse,
                positiveImpulseScale,
                negativeImpulseScale,
                out ExactNormalResponse3D response, impact))
        {
            return false;
        }

        bool hasNormalVelocity =
            response.TryGetNormalVelocity(out Fixed64 normalVelocity);
        bool hasAppliedImpulse =
            response.TryGetAppliedImpulse(out Fixed64 appliedImpulse);
        Fixed64 impulseScalar;
        if (response.TryGetAccumulatedImpulse(
                out Fixed64 newAccumulatedImpulse))
        {
            // Both values are nonnegative, so their difference is always in
            // [-Fixed64.MaxValue, Fixed64.MaxValue].
            impulseScalar = newAccumulatedImpulse - accumulatedImpulse;
        }
        else
        {
            impulseScalar = -accumulatedImpulse;
        }

        result = new ContactNormalImpulseResult3D(
            normalVelocity,
            impulseScalar,
            appliedImpulse,
            response.FirstLinearVelocityDelta,
            response.FirstAngularVelocityDelta,
            response.SecondLinearVelocityDelta,
            response.SecondAngularVelocityDelta,
            hasNormalVelocity,
            hasAppliedImpulse);
        return true;
    }

    private static bool TryCalculateAccumulatedImpulseDelta(
        Fixed64 normalVelocity,
        in ContactEffectiveMassTerms3D denominator,
        Fixed64 restitution,
        Fixed64 restitutionVelocityThreshold,
        Fixed64 accumulatedImpulse,
        Fixed64 positiveImpulseScale,
        Fixed64 negativeImpulseScale,
        out Fixed64 impulseDelta)
    {
        Fixed64 appliedRestitution =
            normalVelocity < -restitutionVelocityThreshold
                ? restitution
                : Fixed64.Zero;
        Fixed64 responseFactor = -(Fixed64.One + appliedRestitution);
        Fixed64 impulseScale = normalVelocity < Fixed64.Zero
            ? positiveImpulseScale
            : negativeImpulseScale;
        // With unit scale and an exact sum, the two-factor quotient has
        // the same single rounding as the wide four-term calculation.
        bool resolved = impulseScale == Fixed64.One && denominator.TryGetValue(out Fixed64 sum)
            ? Fixed64.TryMultiplyDivide(normalVelocity, responseFactor, sum, out Fixed64 scaledImpulse)
            : Fixed64.TryMultiplyDivideBySum(
                normalVelocity,
                responseFactor,
                impulseScale,
                Fixed64.One,
                denominator.LinearA,
                denominator.LinearB,
                denominator.AngularA,
                denominator.AngularB,
                out scaledImpulse);
        if (!resolved)
        {
            impulseDelta = default;
            return normalVelocity >= Fixed64.Zero
                && responseFactor <= Fixed64.Zero
                && impulseScale >= Fixed64.Zero
                && accumulatedImpulse >= Fixed64.Zero
                && Fixed64.TrySubtract(
                    Fixed64.Zero,
                    accumulatedImpulse,
                    out impulseDelta);
        }

        if (!Fixed64.TryAdd(
                accumulatedImpulse,
                scaledImpulse,
                out Fixed64 accumulated))
        {
            impulseDelta = default;
            return false;
        }

        return Fixed64.TrySubtract(
            FixedMath.Max(Fixed64.Zero, accumulated),
            accumulatedImpulse,
            out impulseDelta);
    }

}
