//=======================================================================
// ColliderShapeDefinition2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.Colliders;

/// <summary>
/// Describes authoritative pure 2D collider shape input without runtime
/// collider lifecycle state such as IDs, bodies, partitions, pairs, or events.
/// </summary>
public readonly struct ColliderShapeDefinition2D : IEquatable<ColliderShapeDefinition2D>
{
    private readonly Vector2d[]? _polygonVertices;
    private readonly PhysicsMaterial _material;
    private readonly bool _hasMaterial;

    private ColliderShapeDefinition2D(
        ColliderShapeDefinition2DKind kind,
        Fixed64 radius,
        Vector2d size,
        Vector2d[]? polygonVertices,
        PhysicsMaterial? material)
    {
        Kind = kind;
        Radius = radius;
        Size = size;
        _polygonVertices = polygonVertices;
        _material = material ?? PhysicsMaterial.Default;
        _hasMaterial = material.HasValue;
    }

    /// <summary>
    /// Gets the shape family represented by this definition.
    /// </summary>
    public ColliderShapeDefinition2DKind Kind { get; }

    /// <summary>
    /// Gets the unscaled radius used by circle definitions.
    /// </summary>
    /// <value>Authored radius before applying collider or body scale.</value>
    public Fixed64 Radius { get; }

    /// <summary>
    /// Gets the unscaled size used by sized definitions.
    /// </summary>
    public Vector2d Size { get; }

    /// <summary>
    /// Gets the authored surface material used when this definition creates a
    /// runtime 2D collider directly.
    /// </summary>
    /// <value>The authored material when supplied, otherwise the default physics material.</value>
    public PhysicsMaterial Material => _hasMaterial ? _material : PhysicsMaterial.Default;

    internal bool HasMaterial => _hasMaterial;

    /// <summary>
    /// Gets the number of local polygon vertices held by this definition.
    /// </summary>
    public int PolygonVertexCount
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _polygonVertices?.Length ?? 0;
    }

    /// <summary>
    /// Creates a circle shape definition.
    /// </summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="material">Optional surface material. Null selects the default material.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static ColliderShapeDefinition2D Circle(Fixed64 radius, PhysicsMaterial? material = null)
    {
        ValidateRadius(radius);
        Fixed64 diameter = radius * (Fixed64)2;
        return new(
            ColliderShapeDefinition2DKind.Circle,
            radius,
            new Vector2d(diameter, diameter),
            null,
            material);
    }

    /// <summary>
    /// Creates a vertical local-axis capsule shape definition.
    /// </summary>
    /// <param name="radius">Positive authored radius in local length units.</param>
    /// <param name="height">Full authored height in local units. Includes both caps and must be at least the diameter.</param>
    /// <param name="material">Optional surface material. Null selects the default material.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive. Capsule height must also be at least its diameter.</exception>
    public static ColliderShapeDefinition2D Capsule(Fixed64 radius, Fixed64 height, PhysicsMaterial? material = null)
    {
        ValidateCapsule(radius, height);
        return new(
            ColliderShapeDefinition2DKind.Capsule,
            radius,
            new Vector2d(radius * (Fixed64)2, height),
            null,
            material);
    }

    /// <summary>
    /// Creates an axis-aligned box shape definition.
    /// </summary>
    /// <param name="size">Full local dimensions, positive along every axis.</param>
    /// <param name="material">Optional surface material. Null selects the default material.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentException">An authored dimension is not positive.</exception>
    public static ColliderShapeDefinition2D AABBox(Vector2d size, PhysicsMaterial? material = null)
    {
        ValidateSize(size);
        return new(ColliderShapeDefinition2DKind.AABBox, Fixed64.Zero, size, null, material);
    }

    /// <summary>
    /// Creates a convex polygon shape definition.
    /// </summary>
    /// <param name="vertices">Authored local vertices copied in source order around the convex boundary.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    /// <exception cref="System.ArgumentNullException">The vertex array is null.</exception>
    public static ColliderShapeDefinition2D ConvexPolygon(params Vector2d[] vertices) =>
        ConvexPolygon(null, vertices);

    /// <summary>
    /// Creates a convex polygon shape definition.
    /// </summary>
    /// <param name="material">Optional surface material. Null selects the default material.</param>
    /// <param name="vertices">Authored local vertices copied in source order around the convex boundary.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentNullException">The vertex array is null.</exception>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    public static ColliderShapeDefinition2D ConvexPolygon(PhysicsMaterial? material, params Vector2d[] vertices)
    {
        ChronicleGuard.ThrowIfNull(vertices, nameof(vertices));
        LSPolygonCollider2D.ValidateConvexPolygon(vertices);

        var vertexSnapshot = new Vector2d[vertices.Length];
        Array.Copy(vertices, vertexSnapshot, vertices.Length);
        return new(
            ColliderShapeDefinition2DKind.ConvexPolygon,
            Fixed64.Zero,
            Vector2d.Zero,
            vertexSnapshot,
            material);
    }

    /// <summary>
    /// Creates a triangle authoring definition backed by the convex-polygon runtime shape.
    /// </summary>
    /// <param name="a">Triangle vertex in local planar coordinates.</param>
    /// <param name="b">Triangle vertex in local planar coordinates.</param>
    /// <param name="c">Triangle vertex in local planar coordinates.</param>
    /// <param name="material">Optional surface material. Null selects the default material.</param>
    /// <returns>A new authored shape definition with the supplied geometry.</returns>
    /// <exception cref="System.ArgumentException">The vertices do not form a valid strictly convex boundary.</exception>
    public static ColliderShapeDefinition2D Triangle(Vector2d a, Vector2d b, Vector2d c, PhysicsMaterial? material = null) =>
        ConvexPolygon(material, a, b, c);

    /// <summary>
    /// Gets a local polygon vertex by stable source order.
    /// </summary>
    /// <param name="index">Zero-based authored vertex index, less than PolygonVertexCount.</param>
    /// <returns>Authored local vertex at the specified source index.</returns>
    /// <exception cref="System.ArgumentOutOfRangeException">The index is negative or greater than the buffer length.</exception>
    /// <exception cref="System.IndexOutOfRangeException">The index equals the buffer length.</exception>
    /// <exception cref="System.ArgumentException">The definition is uninitialized or has a different shape kind.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public Vector2d GetPolygonVertex(int index)
    {
        EnsurePolygonDefinition();
        ChronicleGuard.ThrowIfArrayIndexInvalid(index, _polygonVertices!.Length, nameof(index));
        return _polygonVertices[index];
    }

    /// <summary>
    /// Creates a new unbound runtime 2D collider from this shape definition.
    /// </summary>
    /// <returns>A new detached collider ready to bind to an agent or body.</returns>
    /// <exception cref="ArgumentException">The definition is uninitialized.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public LSCollider2D CreateCollider() => CreateRuntimeCollider();

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal LSCollider2D CreateRuntimeCollider()
    {
        return Kind switch
        {
            ColliderShapeDefinition2DKind.Circle => new LSCircleCollider2D(this),
            ColliderShapeDefinition2DKind.AABBox => new LSAABBoxCollider2D(this),
            ColliderShapeDefinition2DKind.ConvexPolygon => new LSPolygonCollider2D(this),
            ColliderShapeDefinition2DKind.Capsule => new LSCapsuleCollider2D(this),
            _ => throw new ArgumentException(
                "2D collider shape definition cannot be default.",
                nameof(ColliderShapeDefinition2D))
        };
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal Vector2d[] GetPolygonVerticesForRuntime()
    {
        EnsurePolygonDefinition();
        return _polygonVertices!;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void EnsureDefined()
    {
        ChronicleGuard.ThrowIfArgument(
            Kind == ColliderShapeDefinition2DKind.Undefined,
            nameof(ColliderShapeDefinition2D),
            "2D collider shape definition cannot be default.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal void EnsureKind(ColliderShapeDefinition2DKind expectedKind)
    {
        EnsureDefined();
        ChronicleGuard.ThrowIfArgument(
            Kind != expectedKind,
            nameof(ColliderShapeDefinition2D),
            $"2D collider shape definition must be {expectedKind}.");
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private void EnsurePolygonDefinition() =>
        EnsureKind(ColliderShapeDefinition2DKind.ConvexPolygon);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ValidateRadius(Fixed64 radius) =>
        ChronicleGuard.ThrowIfArgument(
            radius <= Fixed64.Zero,
            nameof(radius),
            "2D collider radius must be greater than zero.");

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ValidateSize(Vector2d size) =>
        ChronicleGuard.ThrowIfArgument(
            size.X <= Fixed64.Zero || size.Y <= Fixed64.Zero,
            nameof(size),
            "2D collider size components must be greater than zero.");

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void ValidateCapsule(Fixed64 radius, Fixed64 height)
    {
        ValidateRadius(radius);
        ChronicleGuard.ThrowIfArgument(
            height < radius * (Fixed64)2,
            nameof(height),
            "2D capsule height must be at least the capsule diameter.");
    }

    /// <summary>Compares the stored values for equality.</summary>
    /// <param name="other">Value to compare.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public bool Equals(ColliderShapeDefinition2D other)
    {
        if (Kind != other.Kind
            || Radius != other.Radius
            || Size != other.Size
            || _hasMaterial != other._hasMaterial
            || (_hasMaterial && _material != other._material)
            || PolygonVertexCount != other.PolygonVertexCount)
        {
            return false;
        }

        for (int i = 0; i < PolygonVertexCount; i++)
        {
            if (_polygonVertices![i] != other._polygonVertices![i])
                return false;
        }

        return true;
    }

    /// <summary>Compares the stored values for equality.</summary>
    /// <param name="obj">Object to compare, or null.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public override bool Equals(object? obj) =>
        obj is ColliderShapeDefinition2D other && Equals(other);

    /// <summary>Computes a hash from the stored values.</summary>
    /// <returns>Hash derived from the values used for equality.</returns>
    public override int GetHashCode()
    {
        unchecked
        {
            int hash = 17;
            hash = hash * 31 + Kind.GetHashCode();
            hash = hash * 31 + Radius.GetHashCode();
            hash = hash * 31 + Size.GetHashCode();
            hash = hash * 31 + _hasMaterial.GetHashCode();
            if (_hasMaterial)
                hash = hash * 31 + _material.GetHashCode();

            for (int i = 0; i < PolygonVertexCount; i++)
                hash = hash * 31 + _polygonVertices![i].GetHashCode();

            return hash;
        }
    }

    /// <summary>Determines whether two authored 2D shape definitions are equal.</summary>
    /// <param name="left">Value from the corresponding operand.</param>
    /// <param name="right">Value from the corresponding operand.</param>
    /// <returns>True when the values have equal authored data.</returns>
    public static bool operator ==(ColliderShapeDefinition2D left, ColliderShapeDefinition2D right) =>
        left.Equals(right);

    /// <summary>Determines whether two authored 2D shape definitions are not equal.</summary>
    /// <param name="left">Value from the corresponding operand.</param>
    /// <param name="right">Value from the corresponding operand.</param>
    /// <returns>True when the authored values differ.</returns>
    public static bool operator !=(ColliderShapeDefinition2D left, ColliderShapeDefinition2D right) =>
        !left.Equals(right);
}
