//=======================================================================
// JointImpulseLimit.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;

namespace Gravitas.Constraints;

/// <summary>Limits a joint row's common impulse before either endpoint is published.</summary>
internal static class JointImpulseLimit
{
    // Match each body's speed measurement, including scalar yaw near unit speed.
    internal static Fixed64 GetAllowedMagnitude(Vector3d current, Vector3d prepared, Fixed64 limit, Fixed64 magnitude) =>
        current == prepared || prepared.Magnitude <= limit
            ? magnitude
            : GetExitMagnitude(current, prepared, limit, magnitude);

    internal static Fixed64 GetAllowedMagnitude(Vector2d current, Vector2d prepared, Fixed64 limit, Fixed64 magnitude) =>
        current == prepared || !SolidBody2D.ExceedsSpeedLimit(prepared, limit)
            ? magnitude
            : GetExitMagnitude(current.ToVector3d(Fixed64.Zero), prepared.ToVector3d(Fixed64.Zero), limit, magnitude);

    internal static Fixed64 GetAllowedMagnitude(Fixed64 current, Fixed64 prepared, Fixed64 limit, Fixed64 magnitude) =>
        current == prepared || prepared.Abs() <= limit
            ? magnitude
            : GetExitMagnitude(Vector3d.Up * current, Vector3d.Up * prepared, limit, magnitude);

    private static Fixed64 GetExitMagnitude(Vector3d current, Vector3d prepared, Fixed64 limit, Fixed64 magnitude)
    {
        var bound = new FixedBoundSphere(Vector3d.Zero, limit);
        var segment = new FixedSegment(current, prepared);
        if (!segment.TryGetSphereIntersectionDistanceInterval(bound, magnitude, out _, out Fixed64 exit))
            return Fixed64.Zero;
        // The interval rounds half to even. Retreat one impulse LSB and recheck the materialized endpoint.
        return exit > Fixed64.Zero ? exit - Fixed64.FromRaw(1) : Fixed64.Zero;
    }
}
