//=======================================================================
// CompoundColliderPart2D.cs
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
/// <see cref="LSCompoundCollider2D"/>.
/// </summary>
public readonly struct CompoundColliderPart2D
{
    /// <summary>Creates a part from an authored pure 2D shape.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart2D(ColliderShapeDefinition2D shape)
        : this(shape, Vector2d.Zero, Fixed64.Zero, Vector2d.One, null)
    { }

    /// <summary>Creates a part with a compound-local offset.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart2D(ColliderShapeDefinition2D shape, Vector2d localOffset)
        : this(shape, localOffset, Fixed64.Zero, Vector2d.One, null)
    { }

    /// <summary>Creates a part with a compound-local pose.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized.</exception>
    public CompoundColliderPart2D(
        ColliderShapeDefinition2D shape,
        Vector2d localOffset,
        Fixed64 localRotation)
        : this(shape, localOffset, localRotation, Vector2d.One, null)
    { }

    /// <summary>Creates a part with a compound-local transform and optional material override.</summary>
    /// <param name="shape">Authored shape carried by this part.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <param name="material">Optional part override. Null uses the authored shape material.</param>
    /// <exception cref="System.ArgumentException">The shape definition is uninitialized. All local scale components must be positive.</exception>
    public CompoundColliderPart2D(
        ColliderShapeDefinition2D shape,
        Vector2d localOffset,
        Fixed64 localRotation,
        Vector2d localScale,
        PhysicsMaterial? material = null)
    {
        shape.EnsureDefined();
        ValidateScale(localScale);

        Shape = shape;
        LocalOffset = localOffset;
        LocalRotation = localRotation;
        LocalScale = localScale;
        _material = material ?? PhysicsMaterial.Default;
        _hasMaterial = material.HasValue;
    }

    private readonly PhysicsMaterial _material;
    private readonly bool _hasMaterial;

    /// <summary>
    /// Gets the authored data-only shape definition for this part.
    /// </summary>
    public ColliderShapeDefinition2D Shape { get; }

    /// <summary>
    /// Gets the deterministic local center offset applied relative to the
    /// owning compound collider.
    /// </summary>
    public Vector2d LocalOffset { get; }

    /// <summary>
    /// Gets the deterministic local rotation applied relative to the owning
    /// compound collider.
    /// </summary>
    /// <value>Local yaw in radians.</value>
    public Fixed64 LocalRotation { get; }

    /// <summary>
    /// Gets the deterministic local scale applied relative to the owning
    /// compound collider.
    /// </summary>
    /// <value>Positive component-wise scale. The convenience constructors use unit scale.</value>
    public Vector2d LocalScale { get; }

    /// <summary>
    /// Gets the authored material for this 2D part, or the shape/default
    /// material when no part-level material was supplied.
    /// </summary>
    /// <value>Explicit part override when present, followed by the shape material and then PhysicsMaterial.Default.</value>
    public PhysicsMaterial Material => TryGetMaterial(out PhysicsMaterial material)
        ? material
        : PhysicsMaterial.Default;

    internal PhysicsMaterial? MaterialOverride => _hasMaterial ? _material : null;

    internal bool HasMaterial
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _hasMaterial || Shape.HasMaterial;
    }

    /// <summary>Creates a circle part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D Circle(Fixed64 radius, Vector2d localOffset) =>
        new(ColliderShapeDefinition2D.Circle(radius), localOffset);

    /// <summary>Creates a circle part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D Circle(
        Fixed64 radius,
        Vector2d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition2D.Circle(radius), localOffset, Fixed64.Zero, Vector2d.One, material);

    /// <summary>Creates a transformed circle part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D Circle(
        Fixed64 radius,
        Vector2d localOffset,
        Fixed64 localRotation,
        Vector2d localScale) =>
        new(ColliderShapeDefinition2D.Circle(radius), localOffset, localRotation, localScale);

    /// <summary>Creates a capsule part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart2D Capsule(Fixed64 radius, Fixed64 height, Vector2d localOffset) =>
        new(ColliderShapeDefinition2D.Capsule(radius, height), localOffset);

    /// <summary>Creates a capsule part with a material override.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart2D Capsule(
        Fixed64 radius,
        Fixed64 height,
        Vector2d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition2D.Capsule(radius, height), localOffset, Fixed64.Zero, Vector2d.One, material);

    /// <summary>Creates a transformed capsule part.</summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static CompoundColliderPart2D Capsule(
        Fixed64 radius,
        Fixed64 height,
        Vector2d localOffset,
        Fixed64 localRotation,
        Vector2d localScale) =>
        new(ColliderShapeDefinition2D.Capsule(radius, height), localOffset, localRotation, localScale);

    /// <summary>Creates an axis-aligned box part.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D AABBox(Vector2d size, Vector2d localOffset) =>
        new(ColliderShapeDefinition2D.AABBox(size), localOffset);

    /// <summary>Creates an axis-aligned box part with a material override.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D AABBox(
        Vector2d size,
        Vector2d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition2D.AABBox(size), localOffset, Fixed64.Zero, Vector2d.One, material);

    /// <summary>Creates a transformed axis-aligned box part.</summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static CompoundColliderPart2D AABBox(
        Vector2d size,
        Vector2d localOffset,
        Fixed64 localRotation,
        Vector2d localScale) =>
        new(ColliderShapeDefinition2D.AABBox(size), localOffset, localRotation, localScale);

    /// <summary>Creates a convex-polygon part.</summary>
    /// <param name="vertices">Authored local vertices copied in source order around the convex boundary.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    /// <exception cref="System.ArgumentNullException">The vertex array is null.</exception>
    public static CompoundColliderPart2D ConvexPolygon(Vector2d[] vertices, Vector2d localOffset) =>
        new(ColliderShapeDefinition2D.ConvexPolygon(vertices), localOffset);

    /// <summary>Creates a convex-polygon part with a material override.</summary>
    /// <param name="vertices">Authored local vertices copied in source order around the convex boundary.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="material">Surface material override for this part.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    /// <exception cref="System.ArgumentNullException">The vertex array is null.</exception>
    public static CompoundColliderPart2D ConvexPolygon(
        Vector2d[] vertices,
        Vector2d localOffset,
        PhysicsMaterial material) =>
        new(ColliderShapeDefinition2D.ConvexPolygon(vertices), localOffset, Fixed64.Zero, Vector2d.One, material);

    /// <summary>Creates a transformed convex-polygon part.</summary>
    /// <param name="vertices">Authored local vertices copied in source order around the convex boundary.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="localRotation">Yaw relative to the compound root in radians.</param>
    /// <param name="localScale">Strictly positive scale along each local axis.</param>
    /// <returns>A new authored part with the specified geometry and local transform.</returns>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    /// <exception cref="System.ArgumentNullException">The vertex array is null.</exception>
    public static CompoundColliderPart2D ConvexPolygon(
        Vector2d[] vertices,
        Vector2d localOffset,
        Fixed64 localRotation,
        Vector2d localScale) =>
        new(ColliderShapeDefinition2D.ConvexPolygon(vertices), localOffset, localRotation, localScale);

    internal bool IsDefault
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => Shape.Kind == ColliderShapeDefinition2DKind.Undefined;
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

    internal bool MatchesAuthoredPart(in CompoundColliderPart2D other) =>
        LocalOffset == other.LocalOffset
        && LocalRotation == other.LocalRotation
        && LocalScale == other.LocalScale
        && _hasMaterial == other._hasMaterial
        && (!_hasMaterial || _material == other._material)
        && Shape == other.Shape;

    private static void ValidateScale(Vector2d localScale)
    {
        ChronicleGuard.ThrowIfArgument(
            localScale.X <= Fixed64.Zero || localScale.Y <= Fixed64.Zero,
            nameof(localScale),
            "2D compound collider part scale components must be greater than zero.");
    }
}
