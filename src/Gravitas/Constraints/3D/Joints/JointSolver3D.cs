//=======================================================================
// JointSolver3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.CollisionHandling;

namespace Gravitas.Constraints;

/// <summary>
/// Builds and solves spatial joint rows, applying cached impulses and recording solve metrics.
/// </summary>
internal static class JointSolver3D
{
    internal const int MaxRowsPerJoint = 12;
    // 0..2 hold the world-space anchor rows. Slots stay fixed when limits appear or disappear.
    private const int AngularSlot = 3;
    private const int MotorSlot = 6;
    // Fraction of structural error targeted by the next fixed step.
    private static readonly Fixed64 BiasFactor = Fixed64.FromFraction(2, 5);
    private static readonly Fixed64 RowEpsilon = Fixed64.Epsilon;
    // 4,096 raw Q32.32 units, approximately 9.536743e-7 radians.
    private static readonly Fixed64 QuaternionTwistVectorEpsilon = Fixed64.FromRaw(4_096);

    internal static void Solve(Joint3D joint, bool applyCachedImpulse, Fixed64 linearCorrectionRate)
    {
        Span<JointConstraintRow3D> rows = stackalloc JointConstraintRow3D[MaxRowsPerJoint];
        int rowCount = BuildRows(
            joint,
            rows,
            out Fixed64 linearAnchorErrorMagnitude,
            out Fixed64 angularLimitErrorMagnitude,
            out Fixed64 motorErrorMagnitude);
        if (!TryPrepareBiasVelocities(joint, rows[..rowCount], linearCorrectionRate))
        {
            joint.LastSolvedRowCount = 0;
            joint.LastSolveMetrics = default;
            return;
        }

        Fixed64 incrementalImpulseMagnitude = Fixed64.Zero;
        Fixed64 motorImpulseMagnitude = Fixed64.Zero;
        Fixed64 impulseMagnitude = Fixed64.Zero;
        int activeSlots = 0;
        int clampedRowCount = 0;
        for (int i = 0; i < rowCount; i++)
        {
            JointConstraintRow3D row = rows[i];
            if (applyCachedImpulse)
            {
                // A stop may have switched sides since this slot was last solved.
                Fixed64 warm = FixedMath.Clamp(joint.GetCachedImpulse(row.CacheIndex), row.LowerImpulse, row.UpperImpulse);
                row.AccumulatedImpulse = ApplyImpulse(joint.BodyA, joint.BodyB, row, warm);
            }

            Fixed64 impulse = SolveRow(joint.BodyA, joint.BodyB, row, out bool clamped);
            row.AccumulatedImpulse += impulse;
            activeSlots |= 1 << row.CacheIndex;
            impulseMagnitude += row.AccumulatedImpulse.Abs();
            joint.SetCachedImpulse(row.CacheIndex, row.AccumulatedImpulse);
            Fixed64 rowImpulseMagnitude = impulse.Abs();
            incrementalImpulseMagnitude += rowImpulseMagnitude;
            if (row.Kind == JointConstraintRowKind3D.Motor)
                motorImpulseMagnitude += rowImpulseMagnitude;
            if (clamped)
                clampedRowCount++;
        }

        for (int i = 0; i < MaxRowsPerJoint; i++)
        {
            if ((activeSlots & (1 << i)) == 0)
                joint.SetCachedImpulse(i, Fixed64.Zero);
        }

        joint.LastSolvedRowCount = rowCount;
        joint.AccumulatedImpulseMagnitude += incrementalImpulseMagnitude;
        joint.LastSolveMetrics = new JointSolveMetrics3D(
            rowCount,
            linearAnchorErrorMagnitude,
            angularLimitErrorMagnitude,
            impulseMagnitude,
            incrementalImpulseMagnitude,
            motorImpulseMagnitude,
            motorErrorMagnitude,
            clampedRowCount);
        if (incrementalImpulseMagnitude > Fixed64.Zero)
            joint.Context.Diagnostics.EmitJointImpulse(joint, joint.LastSolveMetrics);
    }

    private static bool TryPrepareBiasVelocities(Joint3D joint, Span<JointConstraintRow3D> rows,
        Fixed64 linearCorrectionRate)
    {
        foreach (ref JointConstraintRow3D row in rows)
        {
            // Structural error is corrected per fixed step. Motor gains already target velocity.
            if (row.Kind != JointConstraintRowKind3D.Motor && !Fixed64.TryMultiplyDivide(
                    row.BiasVelocity,
                    row.Kind == JointConstraintRowKind3D.Linear ? linearCorrectionRate : joint.Context.InvDeltaTime,
                    Fixed64.One, out row.BiasVelocity))
            {
                if (ComputeDenominator(joint.BodyA, joint.BodyB, row) <= RowEpsilon)
                {
                    row.BiasVelocity = Fixed64.Zero;
                    continue;
                }
                GravitasLogger.Channel.Write(DiagnosticLevel.Error,
                    "A 3D joint's correction velocity cannot be represented.", nameof(JointSolver3D));
                return false;
            }
        }
        return true;
    }

    internal static bool TryGetLinearCorrectionDistance(Joint3D joint, out Fixed64 distance)
    {
        distance = Fixed64.Zero;
        if (!TryPrepareAnchors(joint, out Vector3d relativeA, out Vector3d relativeB, out Vector3d error))
            return false;
        var row = new JointConstraintRow3D
        {
            Kind = JointConstraintRowKind3D.Linear,
            RelativeAnchorA = relativeA,
            RelativeAnchorB = relativeB
        };
        for (int axis = 0; axis < 3; axis++)
        {
            row.Axis = axis == 0 ? Vector3d.Right : axis == 1 ? Vector3d.Up : Vector3d.Forward;
            // Frozen, unresponsive errors cannot consume the connected island's repair budget.
            if (ComputeDenominator(joint.BodyA, joint.BodyB, row) <= RowEpsilon)
                error[axis] = Fixed64.Zero;
        }
        return Vector3d.TryGetMagnitude(error, out distance);
    }

    private static bool TryPrepareAnchors(Joint3D joint, out Vector3d relativeAnchorA,
        out Vector3d relativeAnchorB, out Vector3d anchorError)
    {
        relativeAnchorA = relativeAnchorB = anchorError = default;
        SolidBody bodyA = joint.BodyA, bodyB = joint.BodyB;
        return bodyA.Rotation.TryRotate(joint.LocalFrameA.Position, out Vector3d anchorOffsetA)
            && bodyB.Rotation.TryRotate(joint.LocalFrameB.Position, out Vector3d anchorOffsetB)
            && bodyA.TryGetOffsetFromCenterOfMass(new ContactAnchor(bodyA.Position3d, anchorOffsetA), out relativeAnchorA)
            && bodyB.TryGetOffsetFromCenterOfMass(new ContactAnchor(bodyB.Position3d, anchorOffsetB), out relativeAnchorB)
            && Vector3d.TrySubtractSums(bodyB.Position3d, anchorOffsetB, bodyA.Position3d, anchorOffsetA, out anchorError);
    }

    private static int BuildRows(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        out Fixed64 linearAnchorErrorMagnitude,
        out Fixed64 angularLimitErrorMagnitude,
        out Fixed64 motorErrorMagnitude)
    {
        int count = 0;
        angularLimitErrorMagnitude = Fixed64.Zero;
        motorErrorMagnitude = Fixed64.Zero;
        SolidBody bodyA = joint.BodyA;
        SolidBody bodyB = joint.BodyB;

        FixedQuaternion worldRotationA = (bodyA.Rotation * joint.LocalFrameA.Rotation).Normalized;
        FixedQuaternion worldRotationB = (bodyB.Rotation * joint.LocalFrameB.Rotation).Normalized;
        if (!TryPrepareAnchors(joint, out Vector3d relativeAnchorA,
                out Vector3d relativeAnchorB, out Vector3d anchorError))
        {
            linearAnchorErrorMagnitude = Fixed64.Zero;
            GravitasLogger.Channel.Write(
                DiagnosticLevel.Error,
                "A 3D joint's anchors cannot be represented in response space.",
                nameof(JointSolver3D));
            return 0;
        }

        linearAnchorErrorMagnitude = anchorError.Magnitude;

        AddLinearAnchorRow(rows, ref count, Vector3d.Right, anchorError, relativeAnchorA, relativeAnchorB);
        AddLinearAnchorRow(rows, ref count, Vector3d.Up, anchorError, relativeAnchorA, relativeAnchorB);
        AddLinearAnchorRow(rows, ref count, Vector3d.Forward, anchorError, relativeAnchorA, relativeAnchorB);

        // Enforce angular locks and active limits after drives, including on the final pass.
        AddMotorRows(joint, rows, ref count, worldRotationA, worldRotationB, out motorErrorMagnitude);
        AddAngularRows(joint, rows, ref count, worldRotationA, worldRotationB, ref angularLimitErrorMagnitude);
        return count;
    }

    private static void AddLinearAnchorRow(
        Span<JointConstraintRow3D> rows,
        ref int count,
        Vector3d axis,
        Vector3d anchorError,
        Vector3d relativeAnchorA,
        Vector3d relativeAnchorB)
    {
        Fixed64 error = Vector3d.Dot(anchorError, axis);
        rows[count] = new JointConstraintRow3D(
            JointConstraintRowKind3D.Linear,
            axis,
            relativeAnchorA,
            relativeAnchorB,
            error * BiasFactor,
            Fixed64.MinValue,
            Fixed64.MaxValue,
            count);
        count++;
    }

    private static void AddAngularRows(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        ref int count,
        FixedQuaternion worldRotationA,
        FixedQuaternion worldRotationB,
        ref Fixed64 angularLimitErrorMagnitude)
    {
        switch (joint.Type)
        {
            case JointType3D.Fixed:
                Vector3d error = GetAngularError(worldRotationA, worldRotationB);
                rows[count++] = AngularRow(AngularSlot, Vector3d.Right, error.X);
                rows[count++] = AngularRow(AngularSlot + 1, Vector3d.Up, error.Y);
                rows[count++] = AngularRow(AngularSlot + 2, Vector3d.Forward, error.Z);
                break;
            case JointType3D.Hinge:
                AddHingeRows(joint, rows, ref count, worldRotationA, worldRotationB, ref angularLimitErrorMagnitude);
                break;
            case JointType3D.ConeTwist:
                AddConeTwistRows(joint, rows, ref count, worldRotationA, worldRotationB, ref angularLimitErrorMagnitude);
                break;
        }
    }

    private static void AddMotorRows(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        ref int count,
        FixedQuaternion worldRotationA,
        FixedQuaternion worldRotationB,
        out Fixed64 motorErrorMagnitude)
    {
        motorErrorMagnitude = Fixed64.Zero;
        JointMotor3D motor = joint.Motor;
        if (!motor.IsEnabled)
            return;

        if (joint.Type == JointType3D.Hinge)
        {
            Vector3d axis = (worldRotationA * Vector3d.Right).Normalized;
            Fixed64 current = GetSignedTwistAngle(worldRotationA, worldRotationB, axis);
            Fixed64 target = GetSignedTwistAngle(FixedQuaternion.Identity, motor.TargetLocalRotation, Vector3d.Right);
            Fixed64 twistError = NormalizeAngle(current - target);
            motorErrorMagnitude = twistError.Abs();
            rows[count++] = MotorRow(MotorSlot, axis, twistError, motor);
            return;
        }

        FixedQuaternion targetWorldB = (worldRotationA * motor.TargetLocalRotation).Normalized;
        Vector3d error = GetAngularError(targetWorldB, worldRotationB);
        motorErrorMagnitude = error.Magnitude;
        rows[count++] = MotorRow(MotorSlot, Vector3d.Right, error.X, motor);
        rows[count++] = MotorRow(MotorSlot + 1, Vector3d.Up, error.Y, motor);
        rows[count++] = MotorRow(MotorSlot + 2, Vector3d.Forward, error.Z, motor);
    }

    private static void AddHingeRows(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        ref int count,
        FixedQuaternion worldRotationA,
        FixedQuaternion worldRotationB,
        ref Fixed64 angularLimitErrorMagnitude)
    {
        Vector3d axisA = (worldRotationA * Vector3d.Right).Normalized;
        Vector3d axisB = (worldRotationB * Vector3d.Right).Normalized;
        AddAlignmentRows(rows, ref count, axisA, axisB, (worldRotationA * Vector3d.Up).Normalized,
            (worldRotationA * Vector3d.Forward).Normalized, AngularSlot + 1);

        if (joint.Limits.Kind == JointLimitKind3D.Hinge)
        {
            Fixed64 twist = GetSignedTwistAngle(worldRotationA, worldRotationB, axisA);
            AddTwistLimitRow(joint, rows, ref count, AngularSlot + 2, axisA, twist, joint.Limits.MaxHingeAngle,
                ref angularLimitErrorMagnitude);
        }
    }

    private static Fixed64 AddAlignmentRows(
        Span<JointConstraintRow3D> rows, ref int count,
        Vector3d axisA, Vector3d axisB, Vector3d first, Vector3d second, int secondSlot)
    {
        // Resolve swing in A's transverse basis even at zero error. Opposing axes
        // have no distinguished shortest arc, so choose the first basis direction.
        Fixed64 angle = GetSwing(axisA, axisB, first, out Vector3d axis);
        Vector3d swing = axis * angle;
        rows[count++] = AngularRow(AngularSlot, first, Vector3d.Dot(swing, first));
        rows[count++] = AngularRow(secondSlot, second, Vector3d.Dot(swing, second));
        return angle;
    }

    private static void AddConeTwistRows(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        ref int count,
        FixedQuaternion worldRotationA,
        FixedQuaternion worldRotationB,
        ref Fixed64 angularLimitErrorMagnitude)
    {
        if (joint.Limits.Kind != JointLimitKind3D.ConeTwist)
            return;

        Vector3d forwardA = (worldRotationA * Vector3d.Forward).Normalized;
        Vector3d forwardB = (worldRotationB * Vector3d.Forward).Normalized;
        Fixed64 limit = joint.Limits.MaxConeAngle;
        Fixed64 swingError = Fixed64.Zero;
        if (limit == Fixed64.Zero)
        {
            swingError = AddAlignmentRows(rows, ref count, forwardA, forwardB,
                (worldRotationA * Vector3d.Right).Normalized, (worldRotationA * Vector3d.Up).Normalized, AngularSlot + 2);
        }
        else if (limit < Fixed64.Pi)
        {
            Fixed64 swing = GetSwing(forwardA, forwardB, default, out Vector3d swingAxis);
            if (swing >= limit)
            {
                swingError = swing - limit;
                rows[count++] = StopRow(AngularSlot, swingAxis, swingError, upper: true);
            }
        }
        if (swingError > Fixed64.Zero)
        {
            angularLimitErrorMagnitude += swingError;
            joint.Context.Diagnostics.EmitJointLimitReached(joint, swingError);
        }

        Fixed64 twist = GetSignedTwistAngle(worldRotationA, worldRotationB, forwardA);
        AddTwistLimitRow(joint, rows, ref count, AngularSlot + 1, forwardA, twist, joint.Limits.MaxTwistAngle,
            ref angularLimitErrorMagnitude);
    }

    private static void AddTwistLimitRow(
        Joint3D joint,
        Span<JointConstraintRow3D> rows,
        ref int count,
        int slot,
        Vector3d axis,
        Fixed64 twist,
        Fixed64 limit,
        ref Fixed64 angularLimitErrorMagnitude)
    {
        if (limit >= Fixed64.Pi || twist.Abs() < limit)
            return;

        Fixed64 limitedError = twist > Fixed64.Zero ? twist - limit : twist + limit;
        angularLimitErrorMagnitude += limitedError.Abs();
        rows[count++] = limit == Fixed64.Zero
            ? AngularRow(slot, axis, limitedError)
            : StopRow(slot, axis, limitedError, twist > Fixed64.Zero);
        if (limitedError != Fixed64.Zero)
            joint.Context.Diagnostics.EmitJointLimitReached(joint, limitedError);
    }

    private static JointConstraintRow3D AngularRow(int slot, Vector3d axis, Fixed64 error) =>
        new(JointConstraintRowKind3D.Angular, axis, default, default,
            error * BiasFactor, -Fixed64.MaxValue, Fixed64.MaxValue, slot);

    private static JointConstraintRow3D StopRow(int slot, Vector3d axis, Fixed64 error, bool upper) =>
        new(JointConstraintRowKind3D.Angular, axis, default, default, error * BiasFactor,
            upper ? -Fixed64.MaxValue : Fixed64.Zero, upper ? Fixed64.Zero : Fixed64.MaxValue, slot);

    private static JointConstraintRow3D MotorRow(int slot, Vector3d axis, Fixed64 error, JointMotor3D motor) =>
        new(JointConstraintRowKind3D.Motor, axis, default, default,
            JointMotorDrive.Bias(error, motor.AngularDriveStrength, motor.AngularDriveDamping),
            -motor.MaximumMotorImpulse, motor.MaximumMotorImpulse, slot);

    private static Vector3d GetAngularError(FixedQuaternion reference, FixedQuaternion current)
    {
        FixedQuaternion error = (current * reference.Inverse()).Normalized;
        // Pick the short arc. At a half turn, the first nonzero axis component breaks the tie.
        Fixed64 sign = error.W;
        if (sign == Fixed64.Zero)
            sign = error.X != Fixed64.Zero ? error.X : error.Y != Fixed64.Zero ? error.Y : error.Z;
        return FixedQuaternion.QuaternionLog(sign < Fixed64.Zero ? -error : error);
    }

    private static Fixed64 GetSignedTwistAngle(
        FixedQuaternion worldRotationA,
        FixedQuaternion worldRotationB,
        Vector3d twistAxis)
    {
        FixedQuaternion relative = (worldRotationB * worldRotationA.Inverse()).Normalized;
        if (relative.W < Fixed64.Zero)
            relative = -relative;
        Vector3d relativeVector = new(relative.X, relative.Y, relative.Z);
        Fixed64 projectedTwist = Vector3d.Dot(relativeVector, twistAxis);
        if (projectedTwist.Abs() < QuaternionTwistVectorEpsilon
            && relative.W.Abs() < QuaternionTwistVectorEpsilon)
        {
            return Fixed64.Zero;
        }

        return relative.W == Fixed64.Zero
            ? -Fixed64.Pi
            : NormalizeAngle(Fixed64.Two * FixedMath.Atan2(projectedTwist, relative.W));
    }

    private static Fixed64 NormalizeAngle(Fixed64 angle)
    {
        angle %= Fixed64.TwoPi;
        if (angle < -Fixed64.Pi)
            angle += Fixed64.TwoPi;
        else if (angle >= Fixed64.Pi)
            angle -= Fixed64.TwoPi;
        return angle;
    }

    private static Fixed64 GetSwing(Vector3d from, Vector3d to, Vector3d fallback, out Vector3d axis)
    {
        // Squaring a narrow swing can round away its direction. Only collinear
        // axes need a tie break. A cone stop retains its world-axis convention.
        Vector3d cross = Vector3d.Cross(from, to);
        Fixed64 sine = cross.Magnitude;
        Fixed64 cosine = Vector3d.Dot(from, to);
        if (sine == Fixed64.Zero)
        {
            axis = fallback;
            if (axis == Vector3d.Zero && cosine < Fixed64.Zero)
            {
                Vector3d candidate = Vector3d.Cross(from, Vector3d.Up);
                axis = (candidate.MagnitudeSquared > RowEpsilon
                    ? candidate : Vector3d.Cross(from, Vector3d.Right)).Normalized;
            }
            return cosine < Fixed64.Zero ? Fixed64.Pi : Fixed64.Zero;
        }

        axis = cross / sine;
        return FixedMath.Atan2(sine, cosine);
    }

    private static Fixed64 SolveRow(
        SolidBody bodyA,
        SolidBody bodyB,
        JointConstraintRow3D row,
        out bool clampedToBounds)
    {
        clampedToBounds = false;
        // Warm starts already respect this row's bounds. A satisfied row
        // needs no change, even when its cached impulse is nonzero.
        Fixed64 residual = ComputeRelativeVelocity(bodyA, bodyB, row) + row.BiasVelocity;
        if (residual == Fixed64.Zero)
            return Fixed64.Zero;

        Fixed64 denominator = ComputeDenominator(bodyA, bodyB, row);
        if (denominator <= Fixed64.Epsilon)
            return Fixed64.Zero;

        Fixed64 lambda = -residual / denominator;
        Fixed64 unclamped = row.AccumulatedImpulse + lambda;
        Fixed64 clamped = FixedMath.Clamp(unclamped, row.LowerImpulse, row.UpperImpulse);
        clampedToBounds = clamped != unclamped;
        lambda = clamped - row.AccumulatedImpulse;
        if (lambda == Fixed64.Zero)
            return Fixed64.Zero;

        return ApplyImpulse(bodyA, bodyB, row, lambda);
    }

    private static Fixed64 ComputeRelativeVelocity(SolidBody bodyA, SolidBody bodyB, JointConstraintRow3D row)
    {
        if (row.Kind == JointConstraintRowKind3D.Linear)
        {
            Vector3d velocityA = bodyA.LinearVelocity + Vector3d.Cross(bodyA.AngularVelocity, row.RelativeAnchorA);
            Vector3d velocityB = bodyB.LinearVelocity + Vector3d.Cross(bodyB.AngularVelocity, row.RelativeAnchorB);
            return Vector3d.Dot(velocityB - velocityA, row.Axis);
        }

        return Vector3d.Dot(bodyB.AngularVelocity - bodyA.AngularVelocity, row.Axis);
    }

    private static Fixed64 ComputeDenominator(SolidBody bodyA, SolidBody bodyB, JointConstraintRow3D row)
    {
        if (row.Kind != JointConstraintRowKind3D.Linear)
        {
            Vector3d angularA = bodyA.ApplyConstrainedInverseInertia(row.Axis);
            Vector3d angularB = bodyB.ApplyConstrainedInverseInertia(row.Axis);
            return Vector3d.Dot(row.Axis, angularA + angularB);
        }

        Fixed64 inverseMass = bodyA.GetConstrainedInverseMass(row.Axis) + bodyB.GetConstrainedInverseMass(row.Axis);
        Vector3d torqueA = Vector3d.Cross(row.RelativeAnchorA, row.Axis);
        Vector3d torqueB = Vector3d.Cross(row.RelativeAnchorB, row.Axis);
        Vector3d linearAngularA = bodyA.ApplyConstrainedInverseInertia(torqueA);
        Vector3d linearAngularB = bodyB.ApplyConstrainedInverseInertia(torqueB);
        return inverseMass
            + Vector3d.Dot(torqueA, linearAngularA)
            + Vector3d.Dot(torqueB, linearAngularB);
    }

    private static Fixed64 ApplyImpulse(SolidBody bodyA, SolidBody bodyB, JointConstraintRow3D row, Fixed64 lambda)
    {
        if (lambda == Fixed64.Zero)
            return Fixed64.Zero;
        bool negative = lambda < Fixed64.Zero;
        if (!Fixed64.TryMultiplyDivide(lambda, negative ? -Fixed64.One : Fixed64.One, Fixed64.One, out Fixed64 magnitude))
            return Fixed64.Zero;

        // Limit the shared impulse, then prepare again from that exact scalar before publishing either body.
        for (int attempt = 0; attempt < 2; attempt++)
        {
            bool prepared = ContactResponseArithmetic3D.TryScale(row.Axis, lambda, out Vector3d impulse)
                & Vector3d.TrySubtract(Vector3d.Zero, impulse, out Vector3d opposite);
            prepared &= TryPrepareImpulseBody(bodyA, row, row.RelativeAnchorA, opposite, out Vector3d linearA, out Vector3d angularA)
                & TryPrepareImpulseBody(bodyB, row, row.RelativeAnchorB, impulse, out Vector3d linearB, out Vector3d angularB);
            if (!prepared)
                return Fixed64.Zero;

            Fixed64 limit = bodyA.Context.Environment.MaxSpeed;
            Fixed64 allowed = FixedMath.Min(
                FixedMath.Min(JointImpulseLimit.GetAllowedMagnitude(bodyA.LinearVelocity, linearA, limit, magnitude),
                    JointImpulseLimit.GetAllowedMagnitude(bodyB.LinearVelocity, linearB, limit, magnitude)),
                FixedMath.Min(JointImpulseLimit.GetAllowedMagnitude(bodyA.AngularVelocity, angularA, limit, magnitude),
                    JointImpulseLimit.GetAllowedMagnitude(bodyB.AngularVelocity, angularB, limit, magnitude)));
            if (allowed == magnitude)
            {
                bodyA.ApplyCollisionVelocityState(linearA, angularA);
                bodyB.ApplyCollisionVelocityState(linearB, angularB);
                return lambda;
            }
            if (allowed == Fixed64.Zero)
                return Fixed64.Zero;
            magnitude = allowed;
            lambda = negative ? -allowed : allowed;
        }
        return Fixed64.Zero;
    }

    private static bool TryPrepareImpulseBody(SolidBody body, JointConstraintRow3D row, Vector3d relativeAnchor,
        Vector3d impulse, out Vector3d linear, out Vector3d angular)
    {
        Vector3d linearDelta = default, torque = impulse;
        bool prepared = true;
        if (row.Kind == JointConstraintRowKind3D.Linear)
            prepared = ContactResponseArithmetic3D.TryScale(impulse, body.EffectiveInverseMass, out linearDelta)
                & Vector3d.TryCross(relativeAnchor, impulse, out torque);
        prepared &= Fixed3x3.TryTransformDirection(body.GetConstrainedInverseInertiaTensor(), torque, out Vector3d angularDelta);
        return prepared & body.TryPrepareCollisionVelocityState(linearDelta, angularDelta, out linear, out angular);
    }
}
