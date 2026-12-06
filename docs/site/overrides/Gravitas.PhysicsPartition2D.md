---
uid: Gravitas.PhysicsPartition2D
summary: *content
---

Stores the pure 2D collider IDs assigned to one GridForge voxel.

<a id="Gravitas_PhysicsPartition2D_IsPartitioned"></a>
<a id="Gravitas_PhysicsPartition2D_IsPartitioned_"></a>
<a id="Gravitas_PhysicsPartition2D_WorldIndex"></a>
<a id="Gravitas_PhysicsPartition2D_WorldIndex_"></a>
<a id="Gravitas_PhysicsPartition2D_SetParentIndex_"></a>
<a id="Gravitas_PhysicsPartition2D_SetParentIndex_GridForge_Spatial_WorldVoxelIndex_"></a>

Starting in Gravitas 3.0.0, `IsPartitioned` and `WorldIndex` are read-only
properties inherited from GridForge's `VoxelPartition`. The owning voxel sets
`WorldIndex` during attachment. Use the voxel's partition API in place of
`SetParentIndex`. Discard a physics partition reference after the voxel removes
it because the physics service can reuse the instance.
[Attachment and removal](../guides/HOST_INTEGRATION.md#context-and-grid)
