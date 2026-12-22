//=======================================================================
// ContactSolveState3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>Incoming spatial velocities and lever frames before warm start and correction.</summary>
internal readonly struct ContactSolveState3D
{
    internal readonly ContactLeverFrame3D CenterA, CenterB;
    internal readonly Vector3d LinearA, AngularA, LinearB, AngularB;
    internal readonly bool IsValid;

    internal ContactSolveState3D(CollisionPair pair, in ContactResponseSnapshot incoming)
    {
        ManifoldContact first = pair.Manifold.GetGroup(0)[0];
        CenterA = new ContactLeverFrame3D(pair.ColliderA.Body, incoming.CenterA, first.AnchorA);
        CenterB = new ContactLeverFrame3D(pair.ColliderB.Body, incoming.CenterB, first.AnchorB);
        LinearA = incoming.LinearA;
        AngularA = incoming.AngularA;
        LinearB = incoming.LinearB;
        AngularB = incoming.AngularB;
        IsValid = true;
    }

    // Exact response gets the witness levers separately and needs only the incoming motion.
    internal ContactResponseSnapshot Impact => new(CenterA.Origin, CenterB.Origin,
        default, default, LinearA, AngularA, LinearB, AngularB);
}
