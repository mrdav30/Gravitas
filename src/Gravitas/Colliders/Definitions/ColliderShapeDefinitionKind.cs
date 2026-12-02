//=======================================================================
// ColliderShapeDefinitionKind.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Colliders;

/// <summary>
/// Identifies a data-only collider shape definition that can be materialized
/// into a runtime collider.
/// </summary>
public enum ColliderShapeDefinitionKind : byte
{
    /// <summary>No authored shape.</summary>
    Undefined = 0,
    /// <summary>An authored sphere.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    Sphere = 1,
    /// <summary>An authored capsule.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    Capsule = 2,
    /// <summary>An authored cuboid.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    Cuboid = 3,
    /// <summary>An authored finite cylinder.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    Cylinder = 4,
    /// <summary>An authored finite cone.</summary>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    Cone = 5,
    /// <summary>An authored convex triangle mesh.</summary>
    /// <exception cref="System.ArgumentException">The vertex or index counts are outside the supported range, the index count is not divisible by three, or an index is outside the vertex array.</exception>
    /// <exception cref="System.ArgumentNullException">A vertex or triangle array is null.</exception>
    ConvexMesh = 6
}
