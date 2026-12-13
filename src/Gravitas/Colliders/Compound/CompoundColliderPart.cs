//=======================================================================
// CompoundColliderPart.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.Colliders;

/// <summary>
/// Declares one data-only geometry part owned by an
/// <see cref="LSCompoundCollider"/>.
/// </summary>
public readonly struct CompoundColliderPart
{
    /// <summary>Creates a part from an authored 3D shape.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart(ColliderShapeDefinition shape)
        : this(shape, Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One, null)
    { }

    /// <summary>Creates a part with a compound-local offset.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart(ColliderShapeDefinition shape, Vector3d localOffset)
        : this(shape, localOffset, FixedQuaternion.Identity, Vector3d.One, null)
    { }

    /// <summary>Creates a part with a compound-local pose.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart(ColliderShapeDefinition shape, Vector3d localOffset, FixedQuaternion localRotation)
        : this(shape, localOffset, localRotation, Vector3d.One, null)
    { }

    /// <summary>Creates a part with a compound-local transform and optional material override.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <param name="material">Optional part override. Null uses the authored shape material.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized. All local scale components must be positive.</exception>
    public CompoundColliderPart(
        ColliderShapeDefinition shape,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale,
        PhysicsMaterial? material = null)
    {
        shape.EnsureDefined();
        ValidateScale(localScale);

        Shape = shape;
        LocalOffset = localOffset;
        LocalRotation = localRotation.Normalized;
        LocalScale = localScale;
        _material = material ?? PhysicsMaterial.Default;
        _hasMaterial = material.HasValue;
    }

    private readonly PhysicsMaterial _material;
    private readonly bool _hasMaterial;

    /// <summary>
    /// Gets the authored data-only shape definition for this part.
    /// </summary>
    public ColliderShapeDefinition Shape { get; }

    /// <summary>
    /// Gets the deterministic local center offset applied relative to the
    /// owning compound collider.
    /// </summary>
    public Vector3d LocalOffset { get; }

    /// <summary>Gets the local rotation applied to this part.</summary>
    /// <value>Normalized orientation relative to the compound root. A zero quaternion resolves to identity.</value>
    public FixedQuaternion LocalRotation { get; }

    /// <summary>
    /// Gets the deterministic local scale applied relative to the owning
    /// compound collider.
    /// </summary>
    /// <value>Positive component-wise scale. The convenience constructors use unit scale.</value>
    public Vector3d LocalScale { get; }

    /// <summary>
    /// Gets the authored material for this part, or the shape/default material
    /// when no part-level material was supplied.
    /// </summary>
    /// <value>Explicit part override when present, followed by the shape material and then PhysicsMaterial.Default.</value>
    public PhysicsMaterial Material => TryGetMaterial(out PhysicsMaterial material)
        ? material
        : PhysicsMaterial.Default;

    internal bool HasMaterial
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _hasMaterial || Shape.HasMaterial;
    }

    internal PhysicsMaterial? MaterialOverride => _hasMaterial ? _material : null;

    /// <summary>Creates a sphere part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Sphere(Fixed64 radius, Vector3d localOffset) =>
        new(ColliderShapeDefinition.Sphere(radius), localOffset);

    /// <summary>Creates a sphere part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Sphere(
        Fixed64 radius,
        Vector3d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition.Sphere(radius), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed sphere part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Sphere(
        Fixed64 radius,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale) =>
        new(ColliderShapeDefinition.Sphere(radius), localOffset, localRotation, localScale);

    /// <summary>Creates a capsule part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart Capsule(Fixed64 radius, Fixed64 height, Vector3d localOffset) =>
        new(ColliderShapeDefinition.Capsule(radius, height), localOffset);

    /// <summary>Creates a capsule part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart Capsule(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition.Capsule(radius, height), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed capsule part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart Capsule(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale) =>
        new(ColliderShapeDefinition.Capsule(radius, height), localOffset, localRotation, localScale);

    /// <summary>Creates a cuboid part.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cuboid(Vector3d size, Vector3d localOffset) =>
        new(ColliderShapeDefinition.Cuboid(size), localOffset);

    /// <summary>Creates a cuboid part with a material override.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cuboid(
        Vector3d size,
        Vector3d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition.Cuboid(size), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed cuboid part.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cuboid(
        Vector3d size,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale) =>
        new(ColliderShapeDefinition.Cuboid(size), localOffset, localRotation, localScale);

    /// <summary>Creates a cylinder part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cylinder(Fixed64 radius, Fixed64 height, Vector3d localOffset) =>
        new(ColliderShapeDefinition.Cylinder(radius, height), localOffset);

    /// <summary>Creates a cylinder part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cylinder(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition.Cylinder(radius, height), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed cylinder part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cylinder(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale) =>
        new(ColliderShapeDefinition.Cylinder(radius, height), localOffset, localRotation, localScale);

    /// <summary>Creates a cone part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cone(Fixed64 radius, Fixed64 height, Vector3d localOffset) =>
        new(ColliderShapeDefinition.Cone(radius, height), localOffset);

    /// <summary>Creates a cone part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cone(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition.Cone(radius, height), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed cone part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart Cone(
        Fixed64 radius,
        Fixed64 height,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale) =>
        new(ColliderShapeDefinition.Cone(radius, height), localOffset, localRotation, localScale);

    /// <summary>Creates a convex-mesh part.</summary>
    /// <param name="vertices">Authored local vertices copied in source order.</param>
    /// <param name="triangles">Flat array of vertex-index triples copied in winding order.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="inertiaPolicy">Policy used when deriving mass properties from the mesh topology.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertex or index counts are outside the supported range, the index count is not divisible by three, or an index is outside the vertex array.</exception>
    /// <exception cref="System.ArgumentNullException">A vertex or triangle array is null.</exception>
    public static CompoundColliderPart ConvexMesh(
        Vector3d[] vertices,
        int[] triangles,
        Vector3d localOffset,
        MeshInertiaPolicy inertiaPolicy = MeshInertiaPolicy.RequireClosedVolume) =>
        new(ColliderShapeDefinition.ConvexMesh(vertices, triangles, inertiaPolicy), localOffset);

    /// <summary>Creates a convex-mesh part with a material override.</summary>
    /// <param name="vertices">Authored local vertices copied in source order.</param>
    /// <param name="triangles">Flat array of vertex-index triples copied in winding order.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <param name="inertiaPolicy">Policy used when deriving mass properties from the mesh topology.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertex or index counts are outside the supported range, the index count is not divisible by three, or an index is outside the vertex array.</exception>
    /// <exception cref="System.ArgumentNullException">A vertex or triangle array is null.</exception>
    public static CompoundColliderPart ConvexMesh(
        Vector3d[] vertices,
        int[] triangles,
        Vector3d localOffset,
        PhysicsMaterial material,
        MeshInertiaPolicy inertiaPolicy = MeshInertiaPolicy.RequireClosedVolume) =>
        new(ColliderShapeDefinition.ConvexMesh(vertices, triangles, inertiaPolicy), localOffset, FixedQuaternion.Identity, Vector3d.One, material);

    /// <summary>Creates a transformed convex-mesh part.</summary>
    /// <param name="vertices">Authored local vertices copied in source order.</param>
    /// <param name="triangles">Flat array of vertex-index triples copied in winding order.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Compound-local orientation, normalized on construction. A zero quaternion selects identity.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <param name="inertiaPolicy">Policy used when deriving mass properties from the mesh topology.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertex or index counts are outside the supported range, the index count is not divisible by three, or an index is outside the vertex array.</exception>
    /// <exception cref="System.ArgumentNullException">A vertex or triangle array is null.</exception>
    public static CompoundColliderPart ConvexMesh(
        Vector3d[] vertices,
        int[] triangles,
        Vector3d localOffset,
        FixedQuaternion localRotation,
        Vector3d localScale,
        MeshInertiaPolicy inertiaPolicy = MeshInertiaPolicy.RequireClosedVolume) =>
        new(ColliderShapeDefinition.ConvexMesh(vertices, triangles, inertiaPolicy), localOffset, localRotation, localScale);

    internal bool IsDefault
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => Shape.Kind == ColliderShapeDefinitionKind.Undefined;
    }

    internal bool TryGetMaterial(out PhysicsMaterial material)
    {
        if (_hasMaterial)
        {
            material = _material;
            return true;
        }

        if (Shape.HasMaterial)
        {
            material = Shape.Material;
            return true;
        }

        material = PhysicsMaterial.Default;
        return false;
    }

    internal PhysicsMaterial ResolveMaterial(PhysicsMaterial ownerMaterial) =>
        TryGetMaterial(out PhysicsMaterial material) ? material : ownerMaterial;

    internal bool MatchesAuthoredPart(in CompoundColliderPart other) =>
        LocalOffset == other.LocalOffset
        && LocalRotation == other.LocalRotation
        && LocalScale == other.LocalScale
        && _hasMaterial == other._hasMaterial
        && (!_hasMaterial || _material == other._material)
        && Shape == other.Shape;

    private static void ValidateScale(Vector3d localScale)
    {
        ChronicleGuard.ThrowIfArgument(
            localScale.X <= Fixed64.Zero || localScale.Y <= Fixed64.Zero || localScale.Z <= Fixed64.Zero,
            nameof(localScale),
            "Compound collider part scale components must be greater than zero.");
    }
}
