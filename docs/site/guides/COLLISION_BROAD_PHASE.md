# Collision Broad Phase

The broad phase decides which collider pairs are worth checking. Gravitas
groups resident voxels into GridForge scan cells. Sharing a cell nominates
a pair. The pair must share a physical voxel, and even then
its shapes may be separated. Filters and a shape test decide the result.

Physics uses resident voxel coverage for both partition membership and query
discovery in 2D, 3D and mixed mode. A higher-priority grid can hide a floor
or report a sparse hole to gameplay while a collider in the lower grid still
participates in physics. A ray that finds that collider through any resident
partition tests its whole shape. Hosts composing terrain across grids must
author the visible collision shapes at their simulation boundary. Publish grid
changes together between fixed steps. The first eligible physics query or step
after the batch rebuilds native memberships for registered colliders, including
stationary ones, and invalidates mixed memberships. Mixed simulation or a mixed
query rebuilds the memberships it needs. A seam-spanning wall can then receive
a discrete contact on one side and stop a continuous mover on the other, even
where gameplay reports a hole.

## Quick Read

Imagine a sphere moving across a floor. Its bounds cover cells A and B at
first, then B and C. The labels stand for full world scan-cell identities.
Gravitas updates only the changed memberships.

| Cell | Before the move | After the move | Membership update |
| --- | --- | --- | --- |
| A | Covered | Clear | Remove the sphere ID |
| B | Covered | Covered | Keep the sphere ID |
| C | Clear | Covered | Add the sphere ID |

If the sphere and floor share both B and C, the pair is routed through
its first eligible physical address in stable order. [Duplicate suppression](#duplicate-suppression)
keeps the extra shared cell from producing a second shape check. If the
sphere sleeps, it remains available to queries. Only awake dynamic
membership activates [solver pair distribution](#active-partitions-and-pair-distribution).

## Partition Owners

| Domain | Partition type          | Owner service                   |
| ------ | ----------------------- | ------------------------------- |
| 3D     | `PhysicsPartition`      | `GravitasCollisionService`      |
| 2D     | `PhysicsPartition2D`    | `GravitasCollision2DService`    |
| Mixed  | `PhysicsMixedPartition` | `GravitasMixedCollisionService` |

Partition ownership must flow through the owning service. Do not manually return
the same partition through a second path; that risks double-release and stale
activation state.

Membership storage is internal and grows with local collider population rather
than global collider ID magnitude. Partition mutation methods maintain role,
awake and retained-empty state together. Hosts can inspect role counts or copy
sorted IDs into their own reusable buffers; see the
[migration guide](https://github.com/mrdav30/Gravitas/blob/main/docs/MIGRATION.md#partition-membership-ownership)
for the removed mutable fields and inspection replacements.

Movement traces exact new voxel coverage. Shared memberships survive unchanged;
departed memberships are removed in their prior coordinate order, and new
memberships follow tracer order. Mobility changes replace the old role even in
shared cells. Geometry/bounds versions still advance when membership is
unchanged, so queries and support caches see shape changes normally. Coverage
comparison uses full scan-cell identities, including the world and grid
generations and the materialization sequence of a recreated sparse cell.

### Inspect a region

Given a live GridForge `voxel` and its owning `grid`, use the voxel's local key
to find its region. Replace `voxel.TryGetPartition<PhysicsPartition>(out ...)`
with the following lookup.

```csharp
if (grid.TryGetScanCell(voxel.ScanCellKey, out var cell)
    && cell!.TryGetPartition<PhysicsPartition>(cell.WorldIndex, out var partition))
{
    int regionalDynamics = partition!.DynamicObjectCount;
}
```

Use `PhysicsPartition2D` for planar roles. Counts include every member of the
region, so use a physics query for a hit at a particular location. A cell
can hold physics roles with zero navigation occupants. Keep the captured
`WorldScanCellIndex` across calls and resolve it with `world.TryGetScanCell`.
Release references to detached payloads immediately. Rebuild registrations
on restore. Local keys alone cannot distinguish reuse.

The default scan dimensions group eight addresses per axis. For unit
voxels with shorter vertical groups, pass
`new GridLayout(new GridDimensions(8, 3, 8), GridStorageKind.Sparse, 16)`
as the third argument to `GridConfiguration`. The last number controls sparse
storage blocks independently. Each attaching context asks GridForge to
reserve the first two typed slots on resident and future cells. This also
affects borrowed worlds and survives normal world reset. It reserves no
collider memberships, so warm up the expected peak population and crossings.

### Sparse edits

An internal voxel guard blocks removal only at covered sparse addresses.
Sleeping, static, kinematic and mixed roles share it. The last departure
releases it immediately, even when the empty regional partition stays
attached. Other unguarded voxels in the same cell remain editable subject
to GridForge's own restrictions. After edits, refresh at a stable boundary
before issuing bounded queries.

## 3D Partitioning

### Update Coverage

When a collider initializes, moves, rotates, changes scale, or changes local
shape inputs, `LSCollider` rebuilds runtime shape data and asks
`GravitasCollisionService` to repartition it. Shape inputs are tracked by an
internal snapshot so several local edits before a simulation call collapse into
one bounds/shape rebuild.

For an offset collider bound to a body, a matching snapshot lets Gravitas
reuse the exact center. The comparison includes the body origin, orientation,
scale, local shape inputs and published center. A bodyless collider uses the
host matrix instead. Switching to a body requires fresh placement because the
two transforms can round differently.

During dynamic motion, rotation alone preserves the local mass properties.
Gravitas updates world inertia before grounding callbacks. A geometry or
scale change published during a collision query still requires a mass refresh
when motion resumes.

Prepared canonical geometry, analytical conservative bounds, and mass properties
commit atomically. Bounds clipped to the representable coordinate domain exist
only for partition coverage; narrow phase always consumes the canonical shape.

`GravitasCollisionService.PartitionObject(...)`:

1. validates that the collider belongs to the service context.
2. obtains topology-aware coverage across all resident grids in both
   build modes.
3. uses GridForge traversal state and topology metrics for conservative
   voxel-position padding.
4. keeps voxels whose centers pass the padded bounds check, in tracer order.
5. records exact coverage using box corners, axial row intervals or
   individual addresses.
6. publishes one role per distinct `WorldScanCellIndex` in trace order.

When slot zero holds the only grid and storage is dense, 3D collider
publication can skip the voxel list. Rectangular grids use
`GridTracer.Resident.TryGetDenseVoxelRange` for the corners. Hex prisms
use `GridTracer.Resident.TryGetDenseHexCoverage` with the collider's
padded center bounds. Both hex orientations visit Q, layer, then R.
Each Q can cover a different R interval, even within one scan cell.
The service keeps the grid identity alongside the intervals and checks
exact addresses before accepting a shared voxel. Other layouts use
`GridTracer.Resident.GetCoveredVoxelsInto` to preserve resident layers
and sparse holes.

For a complete rectangular box from either path, Gravitas intersects the
center bounds with the trace before snapping inward. This removes any
number of outer planes and leaves no membership for an empty cut.
The service visits scan cells in first-encounter order, stepping to the
end of each GridForge range.

On a move, the service removes departures before adding arrivals. It can
skip role writes when mobility, ordered cell identities and the published
awake state match. Direct removal, detachment or an awake-bit edit
invalidates that record. The next bounds refresh repairs the membership.

Projected bounds still follow the current pose. Moving within a cell can
change a circle query result even when membership stays fixed. The publication
record is derived, scoped to the 3D collider and omitted from checkpoints.

During fixed-step preparation, translation preserves a dynamic body's local
center of mass and inertia. Motion updates world inertia on rotation. If a
continuous collision sample commits a geometry edit while deferring the mass
calculation, the next mass-enabled shape rebuild still accounts for that edit.

### Reuse Empty Partitions

When a collider leaves a scan cell, Gravitas removes the collider ID from the
partition but keeps the empty `PhysicsPartition` attached to that cell. Empty
partitions are inactive and query-invisible. `PhysicsSettings`
`RetainedPartitionTimeToKillFrames` controls the deterministic retention window,
and `RetainedPartitionRetirementSweepBudget` bounds how many retained partitions
the collision service checks per distribution step.

An explicit dense list tracks eligible empty payloads. If the inactive pool is
empty, rental takes the last eligible entry in constant time. Reoccupation and
release remove eligibility immediately. Expiry keeps its bounded sweep. A new 3D
payload reserves list capacity before adding its first role. It only needs to
join the empty list if that insertion fails or the last role later leaves.

For 2D, 3D and mixed partitions, departure and retirement each resolve the cell
against the full live identity. Retirement checks that the same
payload is still attached before detaching it. Pure 2D and 3D refreshes
supply the body's awake state when adding or revisiting a dynamic ID. A direct
duplicate add preserves the existing awake state. Collision and query ordering
still use sorted spatial identities and collider IDs.

`GravitasWorldContext.Reset()` is a stronger session boundary: it detaches
retained Gravitas partition payloads from GridForge scan cells, clears retained
tracking, and clears partition pools. The collider registry can reuse IDs
within a session. A reset starts a fresh context-local allocation sequence.

## 2D Partitioning

`PhysicsPartition2D` mirrors the same ID-first model for 2D. `LSCollider2D`
rebuilds its `FixedBoundArea`, then `GravitasCollision2DService` maps X/Z bounds
into GridForge voxels on the internal Y=0 storage plane.

That Y=0 plane is broad-phase identity only. It is not physical thickness and
does not imply mixed collision. Mixed collision uses separate embedded 2D slab
state owned by `LSCollider2D` and `GravitasMixedCollisionService`.

2D partitions retain and retire empty payloads through the same deterministic
TTK settings and return them to the 2D collision service's pool.

## Mixed Partitioning

Mixed mode uses `PhysicsMixedPartition` payloads attached to GridForge scan cells.
The service refreshes mixed 3D and 2D membership after 3D and 2D body
integration. Embedded 2D membership uses `LSCollider2D.MixedBounds3D`: 2D X/Z
bounds plus a positive Y half-thickness centered on the host transform's Y
position.

Mixed candidate links are dimension-tagged. Plain 2D and 3D collider IDs are not
comparable because the services intentionally own separate ID spaces.

## Mobility Buckets

Membership is explicit:

| Collider or body state | Partition bucket |
| --- | --- |
| Bodyless collider | static |
| `PhysicsMobilityType.Static` | static |
| `PhysicsMobilityType.Kinematic` | kinematic |
| `PhysicsMobilityType.Dynamic` | dynamic |
| Awake dynamic body with solver mobility | dynamic plus awake-dynamic |

Freeze axes never change the partition role. Partial freezes and fully locked
dynamic bodies remain in dynamic membership; the solver constrains their degrees
of freedom through effective mass and inertia. A fully locked dynamic body does
not seed awake pair distribution because it has no solver mobility, but it
remains available to contacts, queries, wake propagation, and an awake
counterpart's candidate traversal.

Only awake dynamic membership activates pair distribution for solver work.
Sleeping bodies remain in normal dynamic membership so queries, wake
propagation, pair cleanup, and contact lifecycle retain access to them.

Each collision service counts static and kinematic memberships across its
native partitions. A collider in three scan cells contributes three entries.
When the count is zero, static-only 2D bounds queries and the 3D rotational
CCD sphere overlap can skip voxel traversal. They still perform their usual
query preparation, advance versions and clear results. A single occupied
static or kinematic bucket restores the normal search. Dynamic candidates
and Mixed contacts follow their own paths.

## Active Partitions And Pair Distribution

A pure 2D or 3D partition stays active as long as it contains a dynamic
collider, even if every member sleeps. Pair generation checks for an awake
dynamic when the ordered traversal reaches the voxel. An earlier contact can
wake a body during the same pass.

Both dimensions resolve each cell's members into a reusable list.
Dynamic IDs come first, followed by the sorted kinematic and static IDs.
Each dynamic source visits the remaining entries. Only IDs and the
physical address travel to dispatch.

Spatial distribution orders touching bounds and retained pairs by grid and
physical X/Y/Z address, then by source ID, dynamic before static-style
partner, and target ID. A third awake body can admit two sleeping neighbors
only at a voxel all three cover. A scan cell alone cannot prove contact.

If both memberships are intact, the source is awake throughout its
footprint and both footprints are complete boxes, only the cell holding
the first shared voxel nominates the pair. At that address the source's
published awake state and exact coverage are sufficient. Otherwise the
gate reads the current partition and checks for another awake member.
A direct edit can make a later cell the first eligible one, so incomplete
publication retains the per-cell checks.

When all sources have been considered, spatial distribution orders
contiguous runs of nominations by voxel. One cell owns each voxel and
already visits partners in the required order. Breaking ties by original
run position preserves that order even when other addresses intervene.
With deferred sources the service sorts individual nominations so it
can merge new work as bodies wake.

A sleeping cell can wait until its first wake. In a partly awake cell,
a sleeping source can start at its earliest intersection with an awake
member if the partner covers that voxel too. A retained contact can wake
another body and bring a pair forward. Before publishing the wake, the
service adds the sleeping sources' remaining possibilities to the ordered
traversal. It samples the gate once per physical address and never reopens
an earlier address. Spatial contact notifications follow distribution.

In planar distribution the first real shared
X/Z/Y address per grid determines where to visit the pair. Taking the
minimum of each axis independently could point into a sparse hole.
Dispatch resolves the IDs again and checks overlap at the visit.

Planar response runs after distribution. When no member of any active
cell has a planar contact or trigger listener, separated bounds can be
rejected before searching for a shared voxel. Even one listener anywhere
in those cells keeps the live path for the whole pass. It can move an
unrelated partner within a voxel or activate a member at a later address.
Finish the current address before collecting again after a coverage
change. Mixed pairs use their own dimension-tagged ID order.

## Pair Filters

Candidate pairs are rejected before exact shape work when any required filter
fails:

| Filter                        | Notes                                                                                                                                                     |
| ----------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Context                       | Colliders must belong to the same context.                                                                                                                |
| Active state                  | Inactive colliders do not produce pairs.                                                                                                                  |
| Same agent                    | Host-owned same-agent collisions are suppressed.                                                                                                          |
| Explicit hierarchy            | Parent/child and sibling filters use dimension-tagged hierarchy keys.                                                                                     |
| Collision matrix              | Context-wide physical layer matrix must allow the pair.                                                                                                   |
| Collider-local ignored layers | Either collider can reject the other collider's layer.                                                                                                    |
| Trigger policy                | Bodyless trigger volumes skip physical response and emit trigger events only when exactly one collider is a trigger and the other collider is body-owned. |
| Bounds                        | Broad bounds must overlap before narrow phase.                                                                                                            |
| Awake/resting policy          | Sleeping/sleeping fresh links exit; retained resting links can keep island state.                                                                         |

Collider-local ignored layer masks affect collision pairs, trigger pairs,
internal CCD target eligibility, and grounding/support acceptance. Public query
services use caller-owned include masks instead.

## Duplicate Suppression

A collider can cover many voxels. Traversal suppresses repeated voxel
visits when collecting coverage or query candidates. Pair distribution
preserves the first eligible visit so sharing more voxels does not repeat
the shape check or the contact notification.

The 3D service stamps a pair only after it passes the live awake gate.
Planar and mixed services record accepted pair keys. Sharing additional
cells cannot cause a second response in that pass. A regional neighbor
alone cannot wake a dormant pair across a sparse hole.

Before expanding the planar response to connected neighbors, the service
checks whether every live pair key has already been processed. Matching
counts alone would miss a retained neighbor if a different candidate
passed the bounds check but failed the shape test.

Planar discovery and replay look up existing pairs through either
collider's local links. If a listener could have run, the solver verifies
each queued pair against the service dictionary and rechecks eligibility
and contact dependencies. Expanding to retained neighbors always requires
this verification because a neighbor outside the original cells can
notify a listener. Without either source of callbacks the original
admission remains valid. Triggers and pairs without a response are still
excluded from the solve.

Planar cleanup snapshots keys in the original dictionary order. If all
pairs were visited, cleanup ends there. Otherwise it checks each key
again because a separation callback can retire a later pair.

## Pair Culling

New 3D discrete pairs require inclusive overlap of the current collider
bounds. Exact touching remains eligible for narrow phase. Retained pairs
still run through their normal update and retirement paths so separation
and exit notifications can reach both endpoints.

Before spatial distribution, each dynamic source summarizes its existing
partners in a 64-bit mask. Both ownership directions contribute. For
separated bounds, a clear bit rules out a retained pair. A set bit still
requires an exact lookup because IDs 64 apart share a bit. When scanning
the partner tables would exceed the slot budget, the service checks
ownership directly. Removed entries can leave holes, so the budget uses
physical slots rather than the number of live pairs.

Pair culling may delay checks only for non-colliding retained pairs according to
stable distance, velocity, age, and size scores. It must not skip active
contacts or nearby candidate pairs because a host considers an object less
important.

Authoritative collision detection is not asynchronous. Hosts may run independent
contexts on separate threads, but one context's collision and response phases
must keep stable observable order.

## Large Scene Policy

Large object counts are handled through deterministic broad-phase and solver
ownership:

- GridForge scan-cell partitions and exact physical coverage.
- retained `PhysicsPartition`, `PhysicsPartition2D`, and `PhysicsMixedPartition`
  payloads.
- mobility buckets and awake-dynamic sets.
- duplicate pair suppression.
- hierarchy, layer, and local physical filtering.
- retained collision pairs and warm-start caches.
- deterministic sleep state.
- CCD frame caches and bounded handoff queues.

Collision LOD is authored data, not camera-distance runtime mutation. A host or
offline tool may choose simpler fixed collision shapes for a simulation, but
Gravitas does not change authoritative collision geometry during a run based on
renderer distance or presentation priority.

## Deactivation Cleanup

`LSCollider.Deactivate()`:

1. clears partition membership through the owning collision service.
2. removes owned collision-pair references.
3. removes holder references from opposite colliders.
4. clears explicit parent binding.
5. deactivates and pools pairs when pooling is enabled.
6. unregisters the collider ID from the context-local physics service.
7. marks the collider inactive.

2D and mixed cleanup follow the same ownership principle through their owning
services.

With pooling enabled, the spatial service keeps up to 1,024 cleared compact
pair buffers per context and the planar service keeps up to 256. Only
the reference slots are reserved at setup. The first contact
can reuse a buffer even when the host creates a new actor. Larger tables
and buffers beyond the limit stay with their original collider. Disabling
pooling bypasses the cache. Reset releases its references.

## Source Map

- [3D partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
- [2D partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Services/GravitasCollision2DService.cs)
- [Mixed partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/Mixed/GravitasMixedCollisionService.Partitioning.cs)
- [Partition payloads](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Partitions)
- [Collider partition state](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Colliders/State)
- [Local filtering](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/CollisionHandling/Filtering/ColliderCollisionFilter.cs)
- [Partition coverage tests](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/Partitions/PartitionDeltaRefreshTests.cs)
