//=======================================================================
// CompoundPartStateEntry2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Materials;
using MemoryPack;

namespace Gravitas.Colliders;

// Rebuild through the authored factories so loaded geometry follows the same
// admission and ownership rules as a newly authored planar part.
[MemoryPackable]
internal partial struct CompoundPartStateEntry2D
{
    public ulong Serial { get; set; }
    public ColliderShapeDefinition2DKind Kind { get; set; }
    public Fixed64 Radius { get; set; }
    public Vector2d Size { get; set; }
    public Vector2d[]? PolygonVertices { get; set; }
    public PhysicsMaterial? ShapeMaterial { get; set; }
    public Vector2d LocalOffset { get; set; }
    public Fixed64 LocalRotation { get; set; }
    public Vector2d LocalScale { get; set; }
    public PhysicsMaterial? MaterialOverride { get; set; }

    internal static CompoundPartStateEntry2D Capture(in CompoundColliderPart2D part, ulong serial)
    {
        ColliderShapeDefinition2D shape = part.Shape;
        return new CompoundPartStateEntry2D
        {
            Serial = serial,
            Kind = shape.Kind,
            Radius = shape.Radius,
            Size = shape.Size,
            PolygonVertices = shape.Kind == ColliderShapeDefinition2DKind.ConvexPolygon
                ? (Vector2d[])shape.GetPolygonVerticesForRuntime().Clone()
                : null,
            ShapeMaterial = shape.HasMaterial ? shape.Material : null,
            LocalOffset = part.LocalOffset,
            LocalRotation = part.LocalRotation,
            LocalScale = part.LocalScale,
            MaterialOverride = part.MaterialOverride
        };
    }

    internal readonly CompoundColliderPart2D RestorePart()
    {
        ColliderShapeDefinition2D shape = Kind switch
        {
            ColliderShapeDefinition2DKind.Circle => ColliderShapeDefinition2D.Circle(Radius, ShapeMaterial),
            ColliderShapeDefinition2DKind.Capsule => ColliderShapeDefinition2D.Capsule(Radius, Size.Y, ShapeMaterial),
            ColliderShapeDefinition2DKind.AABBox => ColliderShapeDefinition2D.AABBox(Size, ShapeMaterial),
            ColliderShapeDefinition2DKind.ConvexPolygon => ColliderShapeDefinition2D.ConvexPolygon(ShapeMaterial, PolygonVertices!),
            _ => throw new ArgumentException("The checkpoint contains an unsupported 2D compound part shape.", nameof(Kind))
        };
        return new CompoundColliderPart2D(shape, LocalOffset, LocalRotation, LocalScale, MaterialOverride);
    }
}
