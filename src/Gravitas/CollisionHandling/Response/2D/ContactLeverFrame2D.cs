//=======================================================================
// ContactLeverFrame2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Stores the first manifold point's lever for all passes of one solve.
/// Additional points use the same pre-correction body motion anchor,
/// which consists of the origin, yaw and local pivot.
/// </summary>
internal readonly struct ContactLeverFrame2D
{
    internal readonly Vector2d Origin;
    private readonly Fixed64 _rotation;
    private readonly Vector2d _pivot;
    private readonly ContactLever2D _first;

    internal ContactLeverFrame2D(SolidBody2D? body, in ContactAnchor2D first)
    {
        if (body == null)
            return;

        ContactAnchor2D center = body.GetMotionAnchor();
        Origin = center.Origin;
        _rotation = center.Rotation;
        _pivot = center.LocalPoint;
        _first = ContactLever2D.Create(first, center);
    }

    internal ContactLever2D Resolve(in ContactAnchor2D point, bool first) =>
        first ? _first : ContactLever2D.Create(point, new ContactAnchor2D(Origin, _rotation, _pivot));
}
