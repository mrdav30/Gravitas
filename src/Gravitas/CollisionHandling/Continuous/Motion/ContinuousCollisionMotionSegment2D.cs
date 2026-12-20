//=======================================================================
// ContinuousCollisionMotionSegment2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>
/// One immutable, normalized-time piece of a 2D body's prepared CCD trajectory.
/// </summary>
internal readonly struct ContinuousCollisionMotionSegment2D
{
    public ContinuousCollisionMotionSegment2D(
        Fixed64 startFraction,
        Fixed64 endFraction,
        Vector2d startPosition,
        Vector2d endPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularVelocity)
    {
        StartFraction = startFraction;
        EndFraction = endFraction;
        StartPosition = startPosition;
        EndPosition = endPosition;
        Displacement = displacement;
        StartRotation = startRotation;
        AngularDelta = angularDelta;
        AngularVelocity = angularVelocity;
    }

    public Fixed64 StartFraction { get; }
    public Fixed64 EndFraction { get; }
    public Vector2d StartPosition { get; }
    public Vector2d EndPosition { get; }
    // Positions are authored origins. Displacement follows the pivot,
    // which is the dynamic center of mass or the kinematic host origin.
    public Vector2d Displacement { get; }
    public Fixed64 StartRotation { get; }
    public Fixed64 AngularDelta { get; }
    public Fixed64 AngularVelocity { get; }
    public Fixed64 AngularDistance => AngularDelta.Abs();

    internal Vector2d SampleDisplacement(Fixed64 frameFraction) =>
        Displacement * ResolveLocalFraction(frameFraction);

    // The analytic sweep holds the collider at its segment start rotation.
    // Body sampling restores the actual pose for contact and response.
    public Vector2d SamplePosition(Fixed64 frameFraction) =>
        AngularDelta == Fixed64.Zero
            ? Vector2d.Lerp(StartPosition, EndPosition, ResolveLocalFraction(frameFraction))
            : SolidBody2D.AddPositionDisplacement(StartPosition, SampleDisplacement(frameFraction));

    public Fixed64 SampleRotation(Fixed64 frameFraction) =>
        StartRotation + AngularDelta * ResolveLocalFraction(frameFraction);

    public bool TryResolveMotionBound(
        Fixed64 lowerFraction,
        Fixed64 upperFraction,
        Fixed64 pivotRadius,
        out Fixed64 motionBound)
    {
        Fixed64 segmentSpan = EndFraction - StartFraction;
        Fixed64 localSpan = (upperFraction - lowerFraction) / segmentSpan;
        Vector2d exactDisplacement = Displacement;
        if (AngularDelta == Fixed64.Zero
            && !Vector2d.TrySubtract(EndPosition, StartPosition, out exactDisplacement))
        {
            motionBound = default;
            return false;
        }

        return ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
            exactDisplacement,
            AngularDistance,
            pivotRadius,
            localSpan,
            out motionBound);
    }

    private Fixed64 ResolveLocalFraction(Fixed64 frameFraction)
    {
        Fixed64 span = EndFraction - StartFraction;
        return FixedMath.Clamp01((frameFraction - StartFraction) / span);
    }
}
