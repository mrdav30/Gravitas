//=======================================================================
// ContactLeverFrame3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>Captures the motion frame and first lever for a fixed spatial manifold.</summary>
internal readonly struct ContactLeverFrame3D
{
    internal readonly Vector3d Origin;
    private readonly FixedQuaternion _rotation;
    private readonly Vector3d _pivot;
    private readonly ContactLever3D _first;

    internal ContactLeverFrame3D(SolidBody? body, in ContactAnchor center, in ContactAnchor first)
    {
        if (body == null)
            return;

        // A body's motion anchor contains only its origin, orientation and pivot.
        // Witness anchors may carry additional exact terms and must stay intact.
        Origin = center.Origin;
        _rotation = center.Rotation;
        _pivot = center.LocalPoint;
        _first = ContactLever3D.Create(first, center);
    }

    internal ContactLever3D Resolve(in ContactAnchor point, bool first) =>
        first ? _first : ContactLever3D.Create(point, new ContactAnchor(Origin, _rotation, _pivot));
}
