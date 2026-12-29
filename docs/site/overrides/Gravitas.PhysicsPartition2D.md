---
uid: Gravitas.PhysicsPartition2D
summary: *content
---

Stores the pure 2D collider IDs assigned to one GridForge scan cell.

<a id="Gravitas_PhysicsPartition2D_IsPartitioned"></a>
<a id="Gravitas_PhysicsPartition2D_IsPartitioned_"></a>
<a id="Gravitas_PhysicsPartition2D_WorldIndex"></a>
<a id="Gravitas_PhysicsPartition2D_WorldIndex_"></a>
<a id="Gravitas_PhysicsPartition2D_SetParentIndex_"></a>
<a id="Gravitas_PhysicsPartition2D_SetParentIndex_GridForge_Spatial_WorldVoxelIndex_"></a>

GridForge's `ScanCellPartition` supplies the read-only `IsPartitioned` and
`WorldIndex` properties. The scan cell publishes the full `WorldScanCellIndex`
during attachment. Resolve that identity through the world before lookup.
Discard the reference on removal because the service can reuse the payload.
[Attachment and removal](../guides/HOST_INTEGRATION.md#context-and-grid)
