//=======================================================================
// SolidBody2D.CenterOfMass.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.CollisionHandling;

namespace Gravitas;

/// <content>Maintains the planar center-of-mass offset and resolves it in world space.</content>
public sealed partial class SolidBody2D
{
    /// <summary>
    /// Gets or sets the authoritative body-local center-of-mass offset in the X/Z simulation plane.
    /// </summary>
    /// <remarks>
    /// Edit between fixed steps. Changing the offset or taking explicit ownership keeps the
    /// authored pose and velocities, refreshes inertia, clears solver and CCD caches and wakes
    /// the body. Repeating the same explicit value is a no-op.
    /// </remarks>
    /// <exception cref="InvalidOperationException">A live edit requires current registration and a closed fixed step.</exception>
    public Vector2d LocalCenterOfMassOffset
    {
        get => _localCenterOfMassOffset;
        set
        {
            if (_localCenterOfMassOffset == value && _centerOfMassOffsetExplicit)
                return;

            ChangeCenterOfMass(value);
        }
    }

    /// <summary>
    /// Gets the authoritative world-space center of mass in the X/Z simulation plane.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// The center lies outside the representable coordinate domain. Use
    /// <see cref="TryGetWorldCenterOfMass(out Vector2d)"/> when that is possible.
    /// </exception>
    public Vector2d WorldCenterOfMass
    {
        get
        {
            bool succeeded = TryGetWorldCenterOfMass(out Vector2d center);
            ChronicleGuard.ThrowIfTrue(
                !succeeded,
                nameof(WorldCenterOfMass),
                "The world center of mass is outside the representable coordinate domain.");
            return center;
        }
    }

    /// <summary>
    /// Attempts to materialize the authoritative world-space center of mass
    /// without saturation.
    /// </summary>
    /// <param name="center">Center in world coordinates.</param>
    /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
    public bool TryGetWorldCenterOfMass(out Vector2d center)
        => Vector2d.TryTransformPoint(
            _position,
            _localCenterOfMassOffset,
            _rotation,
            out center);

    // Kinematic velocity follows the authored host origin, even when the
    // collider would place a dynamic body's mass center elsewhere.
    internal Vector2d MotionPivot => IsKinematic ? Vector2d.Zero : _localCenterOfMassOffset;

    internal ContactAnchor2D GetMotionAnchor() => new(_position, _rotation, MotionPivot);

    internal bool TryGetOffsetFromCenterOfMass(
        ContactAnchor2D anchor,
        out Vector2d offset)
        => anchor.TryGetOffsetFrom(GetCenterOfMassAnchor(), out offset);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ContactAnchor2D GetCenterOfMassAnchor() =>
        new(
            _position,
            _rotation,
            _localCenterOfMassOffset);

    /// <summary>
    /// Clears an explicit center-of-mass override and derives the offset from the bound collider again.
    /// </summary>
    /// <remarks>
    /// Uses the same mutation boundary as <see cref="LocalCenterOfMassOffset"/>.
    /// Already derived offsets are unchanged.
    /// </remarks>
    /// <exception cref="InvalidOperationException">A live edit requires current registration and a closed fixed step.</exception>
    public void ResetCenterOfMassFromCollider()
    {
        if (_centerOfMassOffsetExplicit)
            ChangeCenterOfMass(null);
    }

    private void ChangeCenterOfMass(Vector2d? explicitOffset)
    {
        if (Active)
            PreflightMassPropertyChange();

        // Custom collider calculations can throw. Keep the old offset and its
        // ownership until both the proposed center and inertia are ready.
        Vector2d center = explicitOffset ?? Collider.CalculateLocalCenterOfMassOffset();
        if (Active)
            RefreshMomentOfInertia(_mass, center);

        _localCenterOfMassOffset = center;
        _centerOfMassOffsetExplicit = explicitOffset.HasValue;
        if (Active)
            CompleteMassPropertyChange();
    }
}
