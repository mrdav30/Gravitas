//=======================================================================
// CollisionResponse2D.Face.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <content>Solves the normal loads at both ends of a planar face together.</content>
public static partial class CollisionResponse2D
{
    private static bool TrySolveFace(CollisionPair2D pair, in SolverContactBuffer2D contacts,
        in ContactSolveState2D incoming, out bool frictionChanged)
    {
        frictionChanged = false;
        SolverContact2D first = contacts.GetContact(0), second = contacts.GetContact(1);
        if (first.Normal != second.Normal)
            return false;

        Span<SupportNormal> rows = stackalloc SupportNormal[2];
        Span<Fixed64> targets = stackalloc Fixed64[2];
        Span<Fixed64> loads = stackalloc Fixed64[2];
        Vector3d a = ReadContactMotion(first.A.Body), b = ReadContactMotion(first.B.Body);
        if (!TryPrepareFace(contacts, incoming, a, b, rows, targets, loads,
                pair.ColliderA.Context.Settings.RestitutionVelocityThreshold))
            return false;

        Fixed64 delta0 = loads[0] - first.CachedNormalImpulse;
        Fixed64 delta1 = loads[1] - second.CachedNormalImpulse;
        bool prepared = Vector3d.TryScaledLinearCombination(rows[0].LowerResponse, delta0,
            rows[1].LowerResponse, delta1, default, Fixed64.Zero, Fixed64.One, out Vector3d deltaA)
            & Vector3d.TryScaledLinearCombination(rows[0].UpperResponse, delta0,
                rows[1].UpperResponse, delta1, default, Fixed64.Zero, Fixed64.One, out Vector3d deltaB);
        Fixed64 limit = pair.ColliderA.Context.Environment.MaxSpeed;
        prepared &= TryPrepareContactMotion(a, deltaA, out Vector3d nextA)
            & TryPrepareContactMotion(b, deltaB, out Vector3d nextB);
        if (!(prepared & SupportsFaceTargets(rows, nextA, nextB, loads, targets)))
            return false;

        // Apply the speed cap once to the combined motion. Capping one
        // endpoint before solving the other would introduce spurious yaw.
        bool clipped = !FitsMotionLimit(nextA, limit) | !FitsMotionLimit(nextB, limit);
        ApplyVelocityDelta(first.A, new Vector2d(deltaA.X, deltaA.Y), deltaA.Z);
        ApplyVelocityDelta(first.B, new Vector2d(deltaB.X, deltaB.Y), deltaB.Z);
        for (int i = 0; i < 2; i++)
        {
            SolverContact2D contact = contacts.GetContact(i);
            frictionChanged |= ResolveFriction(pair, contact, incoming, loads[i], representableLoad: true, coupled: true);
            if (clipped)
                pair.RemoveWarmStartImpulse(contact.Group, contact.ContactId);
        }
        return true;
    }

    private static bool TryPrepareFace(in SolverContactBuffer2D contacts,
        in ContactSolveState2D incoming, Vector3d a, Vector3d b, Span<SupportNormal> rows,
        Span<Fixed64> targets, Span<Fixed64> loads, Fixed64 threshold)
    {
        SolverContact2D first = contacts.GetContact(0), second = contacts.GetContact(1);
        Span<Fixed64> matrix = stackalloc Fixed64[4];
        Span<Fixed64> speeds = stackalloc Fixed64[2];
        if (!(TryReadNormalRow(first, out rows[0]) & TryReadNormalRow(second, out rows[1])
            & TryBuildNormalSystem(rows, a, b, matrix, speeds)))
            return false;

        // A nearly locked direction can magnify one unit of projection
        // error even on a later sweep that appears to be at rest.
        if (matrix[0] <= Fixed64.Epsilon | matrix[3] <= Fixed64.Epsilon
            | HasPartialProjection(first.A, first.Normal) | HasPartialProjection(first.B, first.Normal))
            return false;

        // Solve for total unilateral loads. Remove the previous normal
        // contribution from live velocity but retain friction and other rows.
        for (int i = 0; i < 2; i++)
        {
            bool valid = TryGetBounceTarget(contacts.GetContact(i), incoming, threshold, out targets[i]);
            valid &= Fixed64.TrySubtract(speeds[i], targets[i], out Fixed64 residual);
            valid &= Fixed64.TryAddProducts(residual, Fixed64.One,
                matrix[i * 2], -first.CachedNormalImpulse, matrix[i * 2 + 1], -second.CachedNormalImpulse, out speeds[i]);
            if (!valid)
                return false;
        }

        return TrySolveFaceLoads(matrix, speeds[0], speeds[1], loads);
    }

    private static bool HasPartialProjection(ResponseBody2D body, Vector2d axis)
    {
        if (!body.CanTranslate)
            return false;
        Vector2d projected = body.Body!.ProjectLinearMotion(axis);
        return projected != Vector2d.Zero & projected != axis;
    }

    // Rounded effective mass can amplify motion near a locked axis.
    // Check the published velocities, allowing one raw unit per rounded
    // component (two translations and yaw on each body) and two projections.
    private static bool SupportsFaceTargets(ReadOnlySpan<SupportNormal> rows, Vector3d a, Vector3d b,
        ReadOnlySpan<Fixed64> loads, ReadOnlySpan<Fixed64> targets)
    {
        Fixed64 tolerance = Fixed64.FromRaw(8);
        for (int i = 0; i < rows.Length; i++)
        {
            bool valid = TryProjectSupportSpeed(rows[i], a, b, out Fixed64 speed);
            valid &= Fixed64.TrySubtract(speed, targets[i], out Fixed64 error);
            if (!(valid & (error >= -tolerance) & (loads[i] == Fixed64.Zero | error <= tolerance)))
                return false;
        }
        return true;
    }

    // For K = [a b; b c], both the loads and the residual speeds
    // K * loads + (u,v) must be nonnegative, with zero residual at each
    // loaded end. Test the empty and single-end solutions first, including
    // redundant rows (locked yaw). Use exact products for the active set.
    private static bool TrySolveFaceLoads(ReadOnlySpan<Fixed64> matrix, Fixed64 u, Fixed64 v,
        Span<Fixed64> loads)
    {
        loads.Clear();
        if (u >= Fixed64.Zero && v >= Fixed64.Zero)
            return true;

        Fixed64 a = matrix[0], b = matrix[1], c = matrix[3];
        Signed192 second = ProductDifference(b, u, a, v);
        if (u < Fixed64.Zero & second.Sign <= 0)
            return Fixed64.TryMultiplyDivide(u, -Fixed64.One, a, out loads[0]);
        Signed192 first = ProductDifference(b, v, c, u);
        if (v < Fixed64.Zero & first.Sign <= 0)
            return Fixed64.TryMultiplyDivide(v, -Fixed64.One, c, out loads[1]);

        Signed192 determinant = ProductDifference(a, c, b, b);
        return (determinant.Sign > 0 & first.Sign > 0 & second.Sign > 0)
            && (Fixed64.TryGetSignedRawRatio(WideArithmetic.ShiftLeftSigned192By32(first), determinant, out loads[0])
                & Fixed64.TryGetSignedRawRatio(WideArithmetic.ShiftLeftSigned192By32(second), determinant, out loads[1]));
    }

    private static Signed192 ProductDifference(Fixed64 x, Fixed64 y, Fixed64 z, Fixed64 w) =>
        WideArithmetic.SubtractSigned192(Fixed64.GetExactRawProduct(x, y), Fixed64.GetExactRawProduct(z, w));
}
