//=======================================================================
// CompoundPartStateEntry.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Materials;
using MemoryPack;

namespace Gravitas.Colliders;

// Wire data for the checkpoint. Reconstruct through the authored factories so
// shape and material ownership stay with the existing geometry definitions.
[MemoryPackable]
internal partial struct CompoundPartStateEntry
{
    public ulong Serial { get; set; }
    public ColliderShapeDefinitionKind Kind { get; set; }
    public Fixed64 Radius { get; set; }
    public Fixed64 Height { get; set; }
    public Vector3d Size { get; set; }
    public MeshInertiaPolicy MeshInertiaPolicy { get; set; }
    public Vector3d[]? MeshVertices { get; set; }
    public int[]? MeshTriangles { get; set; }
    public PhysicsMaterial? ShapeMaterial { get; set; }
    public Vector3d LocalOffset { get; set; }
    public FixedQuaternion LocalRotation { get; set; }
    public Vector3d LocalScale { get; set; }
    public PhysicsMaterial? MaterialOverride { get; set; }

    internal static CompoundPartStateEntry Capture(in CompoundColliderPart part, ulong serial)
    {
        ColliderShapeDefinition shape = part.Shape;
        var entry = new CompoundPartStateEntry
        {
            Serial = serial,
            Kind = shape.Kind,
            Radius = shape.Radius,
            Height = shape.Height,
            Size = shape.Size,
            MeshInertiaPolicy = shape.MeshInertiaPolicy,
            ShapeMaterial = shape.HasMaterial ? shape.Material : null,
            LocalOffset = part.LocalOffset,
            LocalRotation = part.LocalRotation,
            LocalScale = part.LocalScale,
            MaterialOverride = part.MaterialOverride
        };
        if (shape.Kind == ColliderShapeDefinitionKind.ConvexMesh)
        {
            entry.MeshVertices = (Vector3d[])shape.GetMeshVerticesForRuntime().Clone();
            entry.MeshTriangles = (int[])shape.GetMeshTrianglesForRuntime().Clone();
        }
        return entry;
    }

    internal readonly CompoundColliderPart RestorePart()
    {
        ColliderShapeDefinition shape = Kind switch
        {
            ColliderShapeDefinitionKind.Sphere => ColliderShapeDefinition.Sphere(Radius, ShapeMaterial),
            ColliderShapeDefinitionKind.Capsule => ColliderShapeDefinition.Capsule(Radius, Height, ShapeMaterial),
            ColliderShapeDefinitionKind.Cuboid => ColliderShapeDefinition.Cuboid(Size, ShapeMaterial),
            ColliderShapeDefinitionKind.Cylinder => ColliderShapeDefinition.Cylinder(Radius, Height, ShapeMaterial),
            ColliderShapeDefinitionKind.Cone => ColliderShapeDefinition.Cone(Radius, Height, ShapeMaterial),
            ColliderShapeDefinitionKind.ConvexMesh => ColliderShapeDefinition.ConvexMesh(
                MeshVertices!, MeshTriangles!, MeshInertiaPolicy, ShapeMaterial),
            _ => throw new ArgumentException("The checkpoint contains an unsupported compound part shape.", nameof(Kind))
        };
        return new CompoundColliderPart(shape, LocalOffset, LocalRotation, LocalScale, MaterialOverride);
    }
}
