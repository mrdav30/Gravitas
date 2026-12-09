//=======================================================================
// LSCollider.MassProperties.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;

namespace Gravitas.Colliders;

/// <content>Derives frontal area, center of mass, and inertia inputs from collider geometry.</content>
public abstract partial class LSCollider
{
    /// <summary>Gets the frontal-area estimate for a world-space direction; the base implementation returns <see cref="Area"/>.</summary>
    /// <param name="direction">Direction in world coordinates.</param>
    /// <returns>Projected area estimate in square world units.</returns>
    public virtual Fixed64 GetFrontalArea(Vector3d direction) => Area;

    // Called when the empirical estimate reaches MaxValue. Primitive and
    // custom scalar estimates already carry all available precision.
    internal virtual Signed192 GetWideFrontalArea(Vector3d direction, Fixed64 scalarArea) => Signed192.Raw(scalarArea);

    // The caller supplies unit travel direction. Aggregates retain the sum of
    // their committed Q32 area estimates without narrowing to a scalar.
    internal virtual Signed192 GetQuadraticDragArea(Vector3d direction) => Signed192.Raw(GetFrontalArea(direction));

    /// <summary>
    /// Calculates the body-local center of mass offset implied by this collider's current shape state.
    /// </summary>
    /// <returns>Offset from the body origin to its center of mass, in body-local coordinates.</returns>
    /// <exception cref="System.InvalidOperationException">The collider's body-local center of mass is outside the Fixed64 coordinate domain.</exception>
    public virtual Vector3d CalculateLocalCenterOfMassOffset()
    {
        ExactMassPoint3D point = CalculateLocalMassPoint();
        ChronicleGuard.ThrowIfTrue(
            !point.TryGetPoint(out Vector3d center),
            nameof(CalculateLocalCenterOfMassOffset),
            "The collider's body-local center of mass is outside the Fixed64 coordinate domain.");
        return center;
    }

    internal virtual ExactMassPoint3D CalculateLocalMassPoint() =>
        TransformRelativeMassPropertyPointExact(Vector3d.Zero);

    internal virtual ExactMassPoint3D CalculatePreparedLocalMassPoint() =>
        TransformPreparedRelativeMassPropertyPointExact(Vector3d.Zero);

    /// <summary>
    /// Calculates the deterministic relative measure used to distribute mass
    /// when this shape is owned by a compound collider.
    /// </summary>
    /// <remarks>
    /// Solid shapes return volume. Explicit surface-approximation shapes may
    /// return a documented shell measure instead.
    /// </remarks>
    internal abstract ExactMassWeight CalculateMassPropertyWeight();

    internal abstract ExactMassWeight CalculatePreparedMassPropertyWeight();

    internal virtual bool SupportsMassProperties => true;

    /// <summary>Calculates inertia for a mass about a body-local reference point.</summary>
    /// <param name="mass">Mass in simulation mass units. The inertia result scales with this value.</param>
    /// <param name="localCenterOfMassOffset">Body-local point about which to calculate the inertia tensor.</param>
    /// <returns>Inertia tensor expressed along local axes about the requested reference point.</returns>
    /// <exception cref="System.InvalidOperationException">The requested inertia tensor is outside the Fixed64 scalar domain.</exception>
    public virtual Fixed3x3 CalculateInertiaTensor(
        Fixed64 mass,
        Vector3d localCenterOfMassOffset)
    {
        if (mass <= Fixed64.Zero)
            return Fixed3x3.Zero;

        Fixed3x3 centerTensor =
            CalculateCenterOfMassInertiaTensor(mass);
        ExactMassPoint3D massPoint = CalculateLocalMassPoint();
        if (massPoint.TryAddParallelAxisTensor(
                centerTensor,
                mass,
                localCenterOfMassOffset,
                out Fixed3x3 tensor))
        {
            return tensor;
        }

        // Explicit body center overrides historically use the collider's
        // saturating public tensor contract. Semantic child centers have no
        // scalar fallback and must remain checked.
        if (!massPoint.TryGetPoint(out Vector3d center))
        {
            ChronicleGuard.ThrowIfTrue(
                true,
                nameof(localCenterOfMassOffset),
                "The requested inertia tensor is outside the Fixed64 scalar domain.");
        }

        return InertiaTensorMath.AddParallelAxisTensor(
            centerTensor,
            mass,
            localCenterOfMassOffset - center);
    }

    internal abstract Fixed3x3 CalculateCenterOfMassInertiaTensor(
        Fixed64 mass);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ExactMassPoint3D TransformRelativeMassPropertyPointExact(
        Vector3d partRelativePoint) =>
        _compoundOwner == null
            ? ExactMassPoint3D.CreateScaledLocalComposition(
                LocalOffset,
                GetCurrentOwnerScale(),
                Vector3d.Zero,
                Vector3d.One,
                partRelativePoint,
                FixedQuaternion.Identity)
            : ExactMassPoint3D.CreateScaledLocalComposition(
                _compoundOwner.LocalOffset,
                GetCurrentOwnerScale(),
                LocalOffset,
                GetCurrentOwnerScale(),
                partRelativePoint,
                _compoundLocalRotation);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ExactMassPoint3D TransformPreparedRelativeMassPropertyPointExact(
        Vector3d partRelativePoint) =>
        _compoundOwner == null
            ? ExactMassPoint3D.CreateScaledLocalComposition(
                _preparedSnapshot.LocalOffset,
                _preparedSnapshot.OwnerScale,
                Vector3d.Zero,
                Vector3d.One,
                partRelativePoint,
                FixedQuaternion.Identity)
            : ExactMassPoint3D.CreateScaledLocalComposition(
                _compoundOwner._preparedSnapshot.LocalOffset,
                _preparedSnapshot.OwnerScale,
                _preparedSnapshot.LocalOffset,
                _preparedSnapshot.OwnerScale,
                partRelativePoint,
                _preparedCompoundLocalRotation);

    internal FixedQuaternion CompoundLocalRotation => _compoundLocalRotation;
}
