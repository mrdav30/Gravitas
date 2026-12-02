//=======================================================================
// ColliderShapeDefinition2DKind.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Colliders;

/// <summary>
/// Identifies data-only pure 2D collider shape definitions.
/// </summary>
public enum ColliderShapeDefinition2DKind : byte
{
    /// <summary>No authored shape.</summary>
    Undefined = 0,
    /// <summary>An authored circle.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    Circle = 1,
    /// <summary>An authored axis-aligned box.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    AABBox = 2,
    /// <summary>An authored convex polygon.</summary>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    ConvexPolygon = 3,
    /// <summary>An authored capsule.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    Capsule = 4
}
