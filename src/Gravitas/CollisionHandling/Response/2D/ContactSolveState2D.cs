//=======================================================================
// ContactSolveState2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>Incoming planar motion and lever frames before any island impulse or correction.</summary>
internal readonly struct ContactSolveState2D
{
    internal readonly ContactAnchor2D CenterA, CenterB;
    internal readonly Vector3d MotionA, MotionB;
    internal readonly bool IsValid;

    internal ContactSolveState2D(ContactAnchor2D centerA, ContactAnchor2D centerB,
        Vector3d motionA, Vector3d motionB)
    {
        CenterA = centerA;
        CenterB = centerB;
        MotionA = motionA;
        MotionB = motionB;
        IsValid = true;
    }

    // The compact solver packs X/Z translation and signed yaw in one row.
    // Only the exact response kernel needs the spatial representation.
    internal ContactResponseSnapshot Impact => new(
        ExactContactLever2D.ToSpatial(CenterA.Origin),
        ExactContactLever2D.ToSpatial(CenterB.Origin), default, default,
        new Vector3d(MotionA.X, Fixed64.Zero, MotionA.Y), default,
        new Vector3d(MotionB.X, Fixed64.Zero, MotionB.Y), default,
        planarAngularB: MotionB.Z, planarAngularA: MotionA.Z);
}
