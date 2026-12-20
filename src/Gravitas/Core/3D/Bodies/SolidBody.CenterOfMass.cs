//=======================================================================
// SolidBody.CenterOfMass.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.CollisionHandling;

namespace Gravitas;

/// <content>Maintains the spatial center-of-mass offset and resolves it in world space.</content>
public partial class SolidBody
{
    private Vector3d _localCenterOfMassOffset;
    private bool _centerOfMassOffsetExplicit;

    /// <summary>
    /// Gets or sets the authoritative body-local center-of-mass offset used by response and inertia.
    /// </summary>
    /// <remarks>
    /// Edit between fixed steps. Changing the offset or taking explicit ownership keeps the
    /// authored pose and velocities, refreshes inertia, clears solver and CCD caches and wakes
    /// the body. Repeating the same explicit value is a no-op.
    /// </remarks>
    /// <exception cref="InvalidOperationException">A live edit requires current registration and a closed fixed step.</exception>
    public Vector3d LocalCenterOfMassOffset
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
    /// Gets the authoritative world-space center of mass.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// The center lies outside the representable coordinate domain. Use
    /// <see cref="TryGetWorldCenterOfMass(out Vector3d)"/> when that is possible.
    /// </exception>
    public Vector3d WorldCenterOfMass
    {
        get
        {
            bool succeeded = TryGetWorldCenterOfMass(out Vector3d center);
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
    public bool TryGetWorldCenterOfMass(out Vector3d center)
        => Rotation.TryTransformPoint(
            Position3d,
            _localCenterOfMassOffset,
            out center);

    // The host prescribes a kinematic origin path. A dynamic path is
    // integrated about the mass center regardless of translation locks.
    internal Vector3d MotionPivot => IsKinematic ? Vector3d.Zero : _localCenterOfMassOffset;

    internal ContactAnchor GetMotionAnchor() => new(Position3d, Rotation, MotionPivot);

    internal bool TryGetOffsetFromCenterOfMass(
        ContactAnchor anchor,
        out Vector3d offset)
        => anchor.TryGetOffsetFrom(GetCenterOfMassAnchor(), out offset);

    [System.Runtime.CompilerServices.MethodImpl(
        System.Runtime.CompilerServices.MethodImplOptions.AggressiveInlining)]
    internal ContactAnchor GetCenterOfMassAnchor() =>
        new(
            Position3d,
            Rotation,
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

    private void ChangeCenterOfMass(Vector3d? explicitOffset)
    {
        if (Active)
            PreflightMassPropertyChange();

        // Custom collider calculations can throw. Keep the old offset and its
        // ownership until both the proposed center and inertia are ready.
        Vector3d center = explicitOffset ?? Collider.CalculateLocalCenterOfMassOffset();
        if (Active)
            PublishInertiaState(CalculateInertiaState(Collider, _mass, center));

        _localCenterOfMassOffset = center;
        _centerOfMassOffsetExplicit = explicitOffset.HasValue;
        if (Active)
            CompleteMassPropertyChange();
    }
}
