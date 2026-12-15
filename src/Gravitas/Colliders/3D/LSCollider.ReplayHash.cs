//=======================================================================
// LSCollider.ReplayHash.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Chronicler.Hashing;
using FixedMathSharp.Chronicler;
using Gravitas.Materials;

namespace Gravitas.Colliders;

/// <content>Writes authoritative 3D collider state and hierarchy references in replay order.</content>
public abstract partial class LSCollider
{
    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode)
    {
        writer.WriteSection("collider.3d", 4);
        writer.WriteInt32(_replayOrdinal);
        writer.WriteBool(_active);
        writer.WriteBool(_isTrigger);
        writer.WritePhysicsLayer(_layer);
        writer.WritePhysicsLayerMask(_ignoredCollisionLayers);
        WriteMaterial(ref writer, _material);
        writer.WriteEnum(Shape);
        writer.WriteInt32(Priority);
        writer.WriteVector3d(_offset);
        writer.WriteFixed64(_radius);
        writer.WriteVector3d(_size);
        writer.WriteVector3d(Position);
        writer.WriteQuaternion(Rotation);
        writer.WriteVector3d(_committedOwnerScale);
        writer.WriteVector3d(_committedPartScale);
        writer.WriteVector3d(Center);
        writer.WriteInt32(HierarchyChildCount);
        WriteReplayHierarchyKey(ref writer, HierarchyKey);
        WriteReplayHierarchyKey(ref writer, ParentKey);
        WriteReplayHierarchyKey(ref writer, TopParentKey);

        ContributeShapeReplayHash(ref writer);

        if (mode != GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            return;

        writer.WriteSection("collider.3d.caches", 1);
        writer.WriteVector3d(BoundsMin);
        writer.WriteVector3d(BoundsMax);
        writer.WriteUInt32(RuntimeShapeVersion);
        writer.WriteBool(IsPartitioned);
        writer.WriteBool(IsMixedPartitioned);
        writer.WriteInt32(PartitionKind);
        writer.WriteInt32(MixedPartitionKind);
        writer.WriteUInt32(BroadPhaseVersion);
        writer.WriteUInt32(RaycastVersion);
        writer.WriteUInt32(CircleQueryVersion);
        writer.WriteInt32(CollisionPairCount);
        writer.WriteInt32(CollisionPairHolderCount);
    }

    private void ContributeShapeReplayHash(ref ChronicleHashWriter writer)
    {
        writer.WriteSection("collider.3d.shape", 3);
        switch (this)
        {
            case LSCapsuleCollider capsule:
                writer.WriteVector3d(capsule.Center);
                writer.WriteFixed64(capsule.AxisLength);
                writer.WriteFixed64(capsule.ScaledRadius);
                break;

            case LSCylinderCollider cylinder:
                writer.WriteVector3d(cylinder.Center);
                writer.WriteFixed64(cylinder.Height);
                writer.WriteFixed64(cylinder.ScaledRadius);
                break;

            case LSConeCollider cone:
                writer.WriteVector3d(cone.Center);
                writer.WriteFixed64(cone.Height);
                writer.WriteFixed64(cone.ScaledRadius);
                break;

            case LSCuboidCollider cuboid:
                writer.WriteVector3d(cuboid.OrientedBox.Center);
                writer.WriteQuaternion(cuboid.OrientedBox.Orientation);
                writer.WriteVector3d(cuboid.OrientedBox.HalfExtents);
                break;

            case LSMeshCollider mesh:
                writer.WriteEnum(mesh.Mode);
                writer.WriteEnum(mesh.InertiaPolicy);
                writer.WriteInt32(mesh.Mesh.VertexCount);
                for (int i = 0; i < mesh.Mesh.LocalVertices.Length; i++)
                    writer.WriteVector3d(mesh.Mesh.LocalVertices[i]);
                writer.WriteInt32(mesh.Mesh.Triangles.Length);
                for (int i = 0; i < mesh.Mesh.Triangles.Length; i++)
                    writer.WriteInt32(mesh.Mesh.Triangles[i]);
                break;

            case LSCompoundCollider compound:
                writer.WriteSection("collider.3d.compound.identity", 2);
                writer.WriteUInt64(compound.LastIssuedPartSerial);
                writer.WriteInt32(compound.PartCount);
                ReadOnlySpan<CompoundColliderPart> parts = compound.Parts;
                for (int i = 0; i < parts.Length; i++)
                {
                    writer.WriteUInt64(compound.GetPartIdAt(i).Serial);
                    ContributeCompoundPartReplayHash(ref writer, parts[i]);
                }
                break;

            default:
                writer.WriteFixed64(Area);
                break;
        }
    }

    private void WriteReplayHierarchyKey(ref ChronicleHashWriter writer, ColliderHierarchyKey key)
    {
        if (!TryResolveReplayHierarchyOrdinal(key, out int replayOrdinal))
        {
            writer.WriteUInt64(0UL);
            return;
        }

        writer.WriteUInt64(((ulong)key.Dimension << 32) | (uint)replayOrdinal);
    }

    private bool TryResolveReplayHierarchyOrdinal(ColliderHierarchyKey key, out int replayOrdinal)
    {
        replayOrdinal = -1;
        if (!key.IsValid || _context == null)
            return false;

        if (key.Is3D)
        {
            _context.Physics.TryGetColliderById(key.Id, out LSCollider? collider);
            replayOrdinal = collider!.ReplayOrdinal;
            return replayOrdinal >= 0;
        }

        _context.Physics2D.TryGetColliderById(key.Id, out LSCollider2D? collider2D);
        replayOrdinal = collider2D!.ReplayOrdinal;
        return replayOrdinal >= 0;
    }

    private static void ContributeCompoundPartReplayHash(
        ref ChronicleHashWriter writer,
        CompoundColliderPart part)
    {
        writer.WriteVector3d(part.LocalOffset);
        writer.WriteQuaternion(part.LocalRotation);
        writer.WriteVector3d(part.LocalScale);
        // Ordered edits distinguish an explicit override from the same
        // material inherited from the shape definition below.
        PhysicsMaterial? partOverride = part.MaterialOverride;
        writer.WriteBool(partOverride.HasValue);
        if (partOverride is PhysicsMaterial material)
            WriteMaterial(ref writer, material);
        ContributeShapeDefinitionReplayHash(ref writer, part.Shape);
    }

    private static void ContributeShapeDefinitionReplayHash(
        ref ChronicleHashWriter writer,
        ColliderShapeDefinition definition)
    {
        writer.WriteEnum(definition.Kind);
        writer.WriteBool(definition.HasMaterial);
        if (definition.HasMaterial)
            WriteMaterial(ref writer, definition.Material);
        writer.WriteFixed64(definition.Radius);
        writer.WriteFixed64(definition.Height);
        writer.WriteVector3d(definition.Size);
        writer.WriteEnum(definition.MeshInertiaPolicy);
        writer.WriteInt32(definition.MeshVertexCount);
        for (int i = 0; i < definition.MeshVertexCount; i++)
            writer.WriteVector3d(definition.GetMeshVertex(i));
        writer.WriteInt32(definition.MeshTriangleIndexCount);
        for (int i = 0; i < definition.MeshTriangleIndexCount; i++)
            writer.WriteInt32(definition.GetMeshTriangleIndex(i));
    }

    private static void WriteMaterial(ref ChronicleHashWriter writer, PhysicsMaterial material)
    {
        writer.WriteFixed64(material.StaticFriction);
        writer.WriteFixed64(material.DynamicFriction);
        writer.WriteFixed64(material.Restitution);
        writer.WriteEnum(material.FrictionCombine);
        writer.WriteEnum(material.RestitutionCombine);
    }
}
