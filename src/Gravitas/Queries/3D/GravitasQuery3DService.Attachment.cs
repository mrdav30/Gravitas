//=======================================================================
// GravitasQuery3DService.Attachment.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using GridForge.Grids;
using GridForge.Utility;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.Queries;

/// <content>Samples native 3D overlaps for body-relative attachments.</content>
public sealed partial class GravitasQuery3DService
{
    private static readonly IComparer<LSCollider> AttachmentTargetComparer = new ReplayOrderComparer<LSCollider>();

    internal void CollectAttachmentOverlaps(Vector3d center, Fixed64 radius, PhysicsLayerMask mask,
        LSCollider owner, SwiftList<LSCollider> results)
    {
        results.Clear();
        var sphere = new FixedBoundSphere(center, radius);
        Vector3d extent = new(radius, radius, radius);
        var bounds = new FixedBoundVolume(center - extent, center + extent);
        _redundantColliderCheck.Clear();
        _redundantVoxelCheck.Clear();

        try
        {
            ResidentGridTracer.GetCoveredVoxelsInto(_context.World, bounds.Min, bounds.Max, _coveredVoxels, _traceScratch);
            foreach (Voxel voxel in _coveredVoxels.AsReadOnlySpan())
            {
                if (!GridTraversal.TryGetUniquePartition(voxel, _redundantVoxelCheck, out PhysicsPartition? partition))
                    continue;

                CollectAttachmentOverlapCandidates(partition!.ContainedDynamicObjects, sphere, bounds, mask, owner, results);
                CollectAttachmentOverlapCandidates(partition.ContainedKinematicObjects, sphere, bounds, mask, owner, results);
                CollectAttachmentOverlapCandidates(partition.ContainedStaticObjects, sphere, bounds, mask, owner, results);
            }
            results.SortInPlace(AttachmentTargetComparer);
        }
        finally
        {
            EndQuery();
        }
    }

    private void CollectAttachmentOverlapCandidates(SwiftSortedList<int>? colliderIds,
        in FixedBoundSphere sphere, in FixedBoundVolume bounds,
        PhysicsLayerMask mask, LSCollider owner, SwiftList<LSCollider> results)
    {
        if (colliderIds == null)
            return;

        foreach (int id in colliderIds)
        {
            if (_redundantColliderCheck.Add(id) && _context.Physics.TryGetColliderById(id, out LSCollider? target)
                && target!.IsActive && !target.IsDeactivationInProgress && !ReferenceEquals(owner, target)
                && mask.Includes(target.Layer) && target.Bounds.Intersects(sphere)
                && OverlapsSphere(target, sphere, bounds))
            {
                results.Add(target);
            }
        }
    }

    private bool OverlapsSphere(LSCollider target, in FixedBoundSphere sphere, in FixedBoundVolume bounds,
        bool includeUnsupported = false)
    {
        Vector3d center = sphere.Center;
        Fixed64 radius = sphere.Radius;
        switch (target)
        {
            case LSSphereCollider ball:
                return WideGeometry.CompareDistanceToRadiusSum(center, ball.Center, radius, ball.ScaledRadius) <= 0;
            case LSCuboidCollider box:
                return box.OrientedBox.TryGetSphereContact(center, FixedQuaternion.Identity, radius, out _);
            case LSCapsuleCollider capsule:
                return WideOrientedBox.DoCenteredRigidCapsulesOverlap(
                    center, FixedQuaternion.Identity, Vector3d.Up, Fixed64.Zero, radius,
                    capsule.Center, capsule.Rotation, Vector3d.Up, capsule.AxisLength, capsule.ScaledRadius, strict: false);
            case LSCylinderCollider cylinder:
                return WideFiniteAxisIntersection.DoesCenteredFiniteCylinderOverlapSphere(
                    cylinder.Center, cylinder.Rotation, cylinder.Height, cylinder.ScaledRadius, center, radius);
            case LSConeCollider cone:
                return WideFiniteAxisIntersection.DoesCenteredFiniteConeOverlapSphere(
                    cone.Center, cone.Rotation, cone.Height, cone.ScaledRadius, center, radius);
            case LSCompoundCollider compound:
                for (int i = 0; i < compound.PartCount; i++)
                {
                    if (OverlapsSphere(compound.GetPartCollider(i), sphere, bounds))
                        return true;
                }
                return false;
            case LSMeshCollider mesh:
                return MeshOverlapsSphere(mesh, sphere, bounds);
            default:
                // CCD defers unsupported pairs to the collision type filter. Attachments require a known overlap.
                return includeUnsupported;
        }
    }

    private bool MeshOverlapsSphere(LSMeshCollider collider, in FixedBoundSphere sphere, in FixedBoundVolume bounds)
    {
        PhysicsMesh mesh = collider.Mesh;
        if (collider.Mode == MeshColliderMode.Convex && collider.IsClosedSurface)
        {
            return WideOrientedBox.TryGetConvexHullCenteredCapsuleContact(
                mesh.GeometryFrame, mesh.Origin, mesh.GeometryVertices, mesh.Triangles, mesh.ConvexSatEdgeVertexPairs,
                sphere.Center, FixedQuaternion.Identity, Vector3d.Up, Fixed64.Zero, sphere.Radius, out _);
        }

        // Open convex and concave meshes contribute their authored triangle surfaces.
        collider.GetTrianglesInBounds(bounds, _meshTriangleCandidates);
        foreach (int index in _meshTriangleCandidates.AsReadOnlySpan())
        {
            mesh.GetGeometryTriangleVertices(index, out Vector3d a, out Vector3d b, out Vector3d c);
            var triangle = new FixedTriangle(a, b, c);
            // The exact frame path also preserves rigid rotations without rounding the sphere center into mesh space.
            if (WideFiniteAxisIntersection.TryGetScaledCenteredCapsuleTriangleContact(
                    triangle, mesh.GeometryFrame, sphere.Center, FixedQuaternion.Identity,
                    Fixed64.Zero, sphere.Radius, Vector3d.Up, out _, out _, out _))
            {
                return true;
            }
        }
        return false;
    }
}
