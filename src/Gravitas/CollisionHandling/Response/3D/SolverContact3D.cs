//=======================================================================
// SolverContact3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Solver-ready 3D contact data, including the deterministic tangent frame and cached impulses.
/// </summary>
internal readonly struct SolverContact3D
{
    public SolverContact3D(
        int groupIndex,
        int pointIndex,
        ulong contactId,
        ResponseBody3D bodyA,
        ResponseBody3D bodyB,
        ContactLever3D relativeA,
        ContactLever3D relativeB,
        Fixed64 depth,
        Vector3d normal,
        PhysicsMaterial materialA,
        PhysicsMaterial materialB,
        Fixed64 cachedNormalImpulse,
        Fixed64 cachedTangentImpulse,
        Fixed64 cachedSecondaryTangentImpulse)
    {
        GroupIndex = groupIndex;
        PointIndex = pointIndex;
        ContactId = contactId;
        A = bodyA;
        B = bodyB;
        RelativeA = relativeA;
        RelativeB = relativeB;
        Depth = depth;
        Normal = normal;
        PhysicsMaterial.CombineFriction(materialA, materialB, out Fixed64 staticFriction, out Fixed64 dynamicFriction);
        StaticFriction = staticFriction;
        DynamicFriction = dynamicFriction;
        Restitution = PhysicsMaterial.CombineRestitution(materialA, materialB);

        CachedNormalImpulse = cachedNormalImpulse;
        CachedTangentImpulse = cachedTangentImpulse;
        CachedSecondaryTangentImpulse = cachedSecondaryTangentImpulse;

        // Exact response validates both axes. Even a frictionless contact can
        // carry an old tangential impulse that must be applied or unwound.
        if (relativeA.IsExact || relativeB.IsExact || !IsFrictionless)
        {
            Tangent = CreateTangent(normal);
            SecondaryTangent = Vector3d.Cross(normal, Tangent).Normalized;
        }
    }

    internal int GroupIndex { get; }

    internal int PointIndex { get; }

    public ulong ContactId { get; }

    public ResponseBody3D A { get; }

    public ResponseBody3D B { get; }

    public ContactLever3D RelativeA { get; }

    public ContactLever3D RelativeB { get; }

    public Fixed64 Depth { get; }

    public Vector3d Normal { get; }

    public Fixed64 StaticFriction { get; }

    public Fixed64 DynamicFriction { get; }

    public Fixed64 Restitution { get; }

    public Vector3d Tangent { get; }

    public Vector3d SecondaryTangent { get; }

    public Fixed64 CachedNormalImpulse { get; }

    public Fixed64 CachedTangentImpulse { get; }

    public Fixed64 CachedSecondaryTangentImpulse { get; }

    internal bool IsFrictionless => StaticFriction == Fixed64.Zero && DynamicFriction == Fixed64.Zero
        && CachedTangentImpulse == Fixed64.Zero && CachedSecondaryTangentImpulse == Fixed64.Zero;

    internal static Vector3d CreateTangent(Vector3d normal)
    {
        Vector3d absolute = Vector3d.Abs(normal);
        Vector3d reference = absolute.X <= absolute.Y && absolute.X <= absolute.Z
            ? Vector3d.Right
            : absolute.Y <= absolute.Z
                ? Vector3d.Up
                : Vector3d.Forward;

        return Vector3d.Cross(reference, normal).Normalized;
    }
}
