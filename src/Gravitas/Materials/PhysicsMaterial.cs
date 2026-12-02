//=======================================================================
// PhysicsMaterial.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using System.Text.Json.Serialization;
using FixedMathSharp;
using MemoryPack;

namespace Gravitas.Materials;

/// <summary>
/// Deterministic surface material coefficients used by contact response.
/// </summary>
/// <remarks>
/// Static and dynamic friction are non-negative Coulomb coefficients.
/// Restitution is the bounce coefficient in the inclusive range [0, 1].
/// Dynamic friction cannot exceed static friction.
/// </remarks>
[Serializable]
[MemoryPackable]
public readonly partial struct PhysicsMaterial : IEquatable<PhysicsMaterial>
{
    /// <summary>
    /// The release default surface: unit friction, half restitution, geometric
    /// friction combine, and minimum restitution combine.
    /// </summary>
    [JsonIgnore]
    [MemoryPackIgnore]
    public static PhysicsMaterial Default =>
        new(Fixed64.One, Fixed64.One, Fixed64.Half);

    /// <summary>
    /// A surface with no contact friction and no restitution.
    /// </summary>
    [JsonIgnore]
    [MemoryPackIgnore]
    public static PhysicsMaterial Frictionless =>
        new(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);

    /// <summary>
    /// A high-restitution surface that keeps the default friction values.
    /// </summary>
    [JsonIgnore]
    [MemoryPackIgnore]
    public static PhysicsMaterial Bouncy =>
        new(Fixed64.One, Fixed64.One, Fixed64.One);

    /// <summary>
    /// Creates a deterministic surface material.
    /// </summary>
    /// <param name="staticFriction">Nonnegative coefficient limiting static friction.</param>
    /// <param name="dynamicFriction">Nonnegative sliding coefficient, at most the static coefficient.</param>
    /// <param name="restitution">Coefficient of restitution from zero through one.</param>
    /// <param name="frictionCombine">Policy used to combine the corresponding coefficients at contact.</param>
    /// <param name="restitutionCombine">Policy used to combine the corresponding coefficients at contact.</param>
    /// <exception cref="System.ArgumentOutOfRangeException">A coefficient is outside its documented range, dynamic friction exceeds static friction, or a combine policy is undefined.</exception>
    [JsonConstructor]
    public PhysicsMaterial(
        Fixed64 staticFriction,
        Fixed64 dynamicFriction,
        Fixed64 restitution,
        PhysicsMaterialCombine frictionCombine = PhysicsMaterialCombine.GeometricMean,
        PhysicsMaterialCombine restitutionCombine = PhysicsMaterialCombine.Minimum)
    {
        ValidateFriction(staticFriction, nameof(staticFriction));
        ValidateFriction(dynamicFriction, nameof(dynamicFriction));
        if (dynamicFriction > staticFriction)
            throw new ArgumentOutOfRangeException(
                nameof(dynamicFriction),
                dynamicFriction,
                "Dynamic friction cannot exceed static friction.");
        if (restitution < Fixed64.Zero || restitution > Fixed64.One)
            throw new ArgumentOutOfRangeException(
                nameof(restitution),
                restitution,
                "Restitution must be between zero and one inclusive.");
        ValidateCombine(frictionCombine, nameof(frictionCombine));
        ValidateCombine(restitutionCombine, nameof(restitutionCombine));

        StaticFriction = staticFriction;
        DynamicFriction = dynamicFriction;
        Restitution = restitution;
        FrictionCombine = frictionCombine;
        RestitutionCombine = restitutionCombine;
    }

    /// <summary>
    /// Gets the friction coefficient used while tangential contact motion can be
    /// fully resisted by Coulomb static friction.
    /// </summary>
    /// <value>Nonnegative. Values larger than one are allowed.</value>
    public Fixed64 StaticFriction { get; }

    /// <summary>
    /// Gets the friction coefficient used after tangential motion exceeds the
    /// static friction limit.
    /// </summary>
    /// <value>Between zero and the static friction coefficient, inclusive.</value>
    public Fixed64 DynamicFriction { get; }

    /// <summary>
    /// Gets the restitution coefficient. Zero removes closing velocity without
    /// bounce; one is fully elastic before the context restitution threshold is
    /// applied.
    /// </summary>
    /// <value>Unitless coefficient from zero through one.</value>
    public Fixed64 Restitution { get; }

    /// <summary>
    /// Gets this surface's preferred combine policy for static and dynamic
    /// friction coefficients.
    /// </summary>
    public PhysicsMaterialCombine FrictionCombine { get; }

    /// <summary>
    /// Gets this surface's preferred combine policy for restitution.
    /// </summary>
    public PhysicsMaterialCombine RestitutionCombine { get; }

    /// <summary>
    /// Resolves effective static and dynamic friction coefficients for a pair of
    /// contacting surfaces.
    /// </summary>
    /// <param name="left">Material of one contact participant.</param>
    /// <param name="right">Material of one contact participant.</param>
    /// <param name="staticFriction">Effective static friction coefficient for the pair.</param>
    /// <param name="dynamicFriction">Effective sliding friction coefficient for the pair.</param>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static void CombineFriction(
        PhysicsMaterial left,
        PhysicsMaterial right,
        out Fixed64 staticFriction,
        out Fixed64 dynamicFriction)
    {
        PhysicsMaterialCombine policy = ResolveDominantPolicy(left.FrictionCombine, right.FrictionCombine);
        staticFriction = CombineScalar(left.StaticFriction, right.StaticFriction, policy);
        dynamicFriction = CombineScalar(left.DynamicFriction, right.DynamicFriction, policy);
    }

    /// <summary>
    /// Resolves the effective restitution coefficient for a pair of contacting
    /// surfaces.
    /// </summary>
    /// <param name="left">Material of one contact participant.</param>
    /// <param name="right">Material of one contact participant.</param>
    /// <returns>Effective restitution for the contact pair.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static Fixed64 CombineRestitution(PhysicsMaterial left, PhysicsMaterial right)
    {
        PhysicsMaterialCombine policy = ResolveDominantPolicy(left.RestitutionCombine, right.RestitutionCombine);
        return FixedMath.Clamp(
            CombineScalar(left.Restitution, right.Restitution, policy),
            Fixed64.Zero,
            Fixed64.One);
    }

    /// <summary>
    /// Combines two scalar coefficients with one explicit deterministic policy.
    /// </summary>
    /// <param name="left">Scalar coefficient from one surface.</param>
    /// <param name="right">Scalar coefficient from one surface.</param>
    /// <param name="policy">Policy selecting the calculation for these inputs.</param>
    /// <returns>The coefficient produced by the selected combine policy.</returns>
    /// <remarks>GeometricMean produces zero if either operand is nonpositive. Equal positive operands retain their value.</remarks>
    public static Fixed64 CombineScalar(
        Fixed64 left,
        Fixed64 right,
        PhysicsMaterialCombine policy)
    {
        return policy switch
        {
            PhysicsMaterialCombine.Minimum => FixedMath.Min(left, right),
            PhysicsMaterialCombine.Maximum => FixedMath.Max(left, right),
            PhysicsMaterialCombine.Average => FixedMath.Midpoint(left, right),
            PhysicsMaterialCombine.Multiply => left * right,
            PhysicsMaterialCombine.GeometricMean => GeometricMean(left, right),
            _ => throw new ArgumentOutOfRangeException(
                nameof(policy),
                policy,
                "Unsupported physics material combine policy.")
        };
    }

    /// <summary>
    /// Resolves the contact policy when two surfaces specify different combine
    /// policies. The order is deterministic and independent of collider order.
    /// </summary>
    /// <param name="left">Combine policy requested by one surface.</param>
    /// <param name="right">Combine policy requested by one surface.</param>
    /// <returns>The higher-priority policy, in ascending order of Average, Minimum, GeometricMean, Multiply, and Maximum.</returns>
    /// <exception cref="System.ArgumentOutOfRangeException">One of the policies is undefined.</exception>
    public static PhysicsMaterialCombine ResolveDominantPolicy(
        PhysicsMaterialCombine left,
        PhysicsMaterialCombine right)
    {
        int leftPriority = GetPolicyPriority(left, nameof(left));
        int rightPriority = GetPolicyPriority(right, nameof(right));
        return leftPriority >= rightPriority ? left : right;
    }

    /// <summary>Compares the stored values for equality.</summary>
    /// <param name="other">Value to compare.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public bool Equals(PhysicsMaterial other) =>
        StaticFriction == other.StaticFriction
        && DynamicFriction == other.DynamicFriction
        && Restitution == other.Restitution
        && FrictionCombine == other.FrictionCombine
        && RestitutionCombine == other.RestitutionCombine;

    /// <summary>Compares the stored values for equality.</summary>
    /// <param name="obj">Object to compare, or null.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public override bool Equals(object? obj) =>
        obj is PhysicsMaterial other && Equals(other);

    /// <summary>Computes a hash from the stored values.</summary>
    /// <returns>Hash derived from the values used for equality.</returns>
    public override int GetHashCode()
    {
        unchecked
        {
            int hash = StaticFriction.GetHashCode();
            hash = (hash * 397) ^ DynamicFriction.GetHashCode();
            hash = (hash * 397) ^ Restitution.GetHashCode();
            hash = (hash * 397) ^ FrictionCombine.GetHashCode();
            hash = (hash * 397) ^ RestitutionCombine.GetHashCode();
            return hash;
        }
    }

    /// <summary>Determines whether two materials have equal coefficients and combine policies.</summary>
    /// <param name="left">Value from the corresponding operand.</param>
    /// <param name="right">Value from the corresponding operand.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public static bool operator ==(PhysicsMaterial left, PhysicsMaterial right) =>
        left.Equals(right);

    /// <summary>Determines whether two materials differ in any coefficient or combine policy.</summary>
    /// <param name="left">Value from the corresponding operand.</param>
    /// <param name="right">Value from the corresponding operand.</param>
    /// <returns>True when the authored values differ.</returns>
    public static bool operator !=(PhysicsMaterial left, PhysicsMaterial right) =>
        !left.Equals(right);

    private static void ValidateFriction(Fixed64 value, string paramName)
    {
        if (value < Fixed64.Zero)
            throw new ArgumentOutOfRangeException(paramName, value, "Friction cannot be negative.");
    }

    private static void ValidateCombine(PhysicsMaterialCombine value, string paramName)
    {
        if (value > PhysicsMaterialCombine.GeometricMean)
            throw new ArgumentOutOfRangeException(
                paramName,
                value,
                "Unsupported physics material combine policy.");
    }

    private static Fixed64 GeometricMean(Fixed64 left, Fixed64 right)
    {
        if (left <= Fixed64.Zero || right <= Fixed64.Zero)
            return Fixed64.Zero;
        return left == right
            ? left
            : FixedMath.Sqrt(left) * FixedMath.Sqrt(right);
    }

    private static int GetPolicyPriority(PhysicsMaterialCombine policy, string paramName) =>
        policy switch
        {
            PhysicsMaterialCombine.Average => 0,
            PhysicsMaterialCombine.Minimum => 1,
            PhysicsMaterialCombine.GeometricMean => 2,
            PhysicsMaterialCombine.Multiply => 3,
            PhysicsMaterialCombine.Maximum => 4,
            _ => throw new ArgumentOutOfRangeException(
                paramName,
                policy,
                "Unsupported physics material combine policy.")
        };
}
