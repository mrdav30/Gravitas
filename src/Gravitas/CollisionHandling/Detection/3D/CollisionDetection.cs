//=======================================================================
// CollisionDetection.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;

namespace Gravitas.CollisionHandling;

/// <summary>Provides deterministic 3D narrow-phase collision checks.</summary>
/// <content>Owns 3D pair manifold refresh and narrow-phase shape dispatch.</content>
public static partial class CollisionDetection
{
    /// <summary>Rebuilds and tests the contact manifold for a collision pair.</summary>
    /// <param name="pair">Collision pair whose participants and manifold are used by this operation.</param>
    /// <returns>True when narrow-phase testing finds a contact.</returns>
    public static bool DoCollisionCheck(CollisionPair pair)
    {
        var previous = pair.BeginCollisionLayerUpdate();
        pair.Manifold.BeginUpdate(pair.Context.FrameCount);
        bool collided = DoCollisionCheck(CollisionWorkItem.Create(pair));
        pair.CompleteCollisionLayerUpdate(previous);
        // Regeneration retires vanished features even if sleeping/frozen bodies
        // skip response. A later reappearing feature must not revive an old load.
        pair.RetainWarmStarts();
        pair.ResponseSnapshot = default;
        return collided;
    }

    internal static bool DoCollisionCheck(CollisionWorkItem pair)
    {
        return pair.CollisionType switch
        {
            CollisionType.Sphere_Sphere => DoSpheresCheck(pair),
            CollisionType.Capsule_Sphere => DoCapsuleSphereCheck(pair),
            CollisionType.Capsule_Capsule => DoCapsulesCheck(pair),
            CollisionType.Cuboid_Sphere => DoCuboidSphereCheck(pair),
            CollisionType.AABox_Capsule => DoCuboidCapsuleCheck(pair),
            CollisionType.OBBox_Capsule => DoCuboidCapsuleCheck(pair),
            CollisionType.Cuboid_Cuboid => DoCuboidsCheck(pair),
            CollisionType.Cylinder_Sphere => DoCylinderSphereCheck(pair),
            CollisionType.Cylinder_Capsule => DoCylinderCapsuleCheck(pair),
            CollisionType.Cylinder_Cylinder => DoCylindersCheck(pair),
            CollisionType.Cuboid_Cylinder => DoCuboidCylinderCheck(pair),
            CollisionType.Cone_Sphere => DoConeSphereCheck(pair),
            CollisionType.Cone_Convex => DoConeConvexCheck(pair),
            CollisionType.Mesh_Sphere => DoMeshSphereCheck(pair),
            CollisionType.Mesh_Capsule => DoMeshCapsuleCheck(pair),
            CollisionType.Mesh_Cuboid => DoMeshCuboidCheck(pair),
            CollisionType.Mesh_Cylinder => DoMeshCylinderCheck(pair),
            CollisionType.Mesh_Cone => DoMeshConeCheck(pair),
            CollisionType.Mesh_Mesh => DoMeshesCheck(pair),
            CollisionType.Compound => DoCompoundCheck(pair),
            _ => false,
        };
    }

}
