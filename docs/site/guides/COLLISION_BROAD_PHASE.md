# Collision Broad Phase

The broad phase decides which collider pairs are worth checking. Gravitas
uses GridForge voxels as a spatial index. A pair can share a voxel even when
its shapes are separated, so candidates still pass filters and a shape test.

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
first, then B and C. The labels stand for full world voxel identities.
Gravitas updates only the changed memberships.

| Cell | Before the move | After the move | Membership update |
| --- | --- | --- | --- |
| A | Covered | Clear | Remove the sphere ID |
| B | Covered | Covered | Keep the sphere ID |
| C | Clear | Covered | Add the sphere ID |

If the sphere and floor share both B and C, the pair is routed through
its first shared partition in stable order. [Duplicate suppression](#duplicate-suppression)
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
shared voxels. Geometry/bounds versions still advance when membership is
unchanged, so queries and support caches see shape changes normally. Coverage
comparison uses full world voxel identities, including grid spawn tokens.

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
2. collects topology-aware voxel coverage across all resident grids with
   `GridTracer.Resident.GetCoveredVoxelsInto(...)` in both build modes.
3. uses GridForge traversal state and topology metrics for conservative
   voxel-position padding.
4. keeps voxels whose centers pass the padded bounds check, in tracer order.
5. removes departed memberships and handles changes of mobility.
6. records each full `WorldVoxelIndex` in tracer order and publishes the ID
   to the appropriate mobility bucket wherever needed.

For unchanged mobility, the service compares full voxel identities in tracer
order. If the old list is a subsequence of the new one, no voxel departed.
If the new list is a subsequence of the old one, only the gaps leave, in
their original order.

For a crossing with up to 64 new coverage entries, the service can merge
the two lists. It first verifies that both are strictly increasing in 3D
partition order. A bit per entry in the new list marks a surviving membership
only after full identity comparison, including the world generation.
Departures still happen in the old order before arrivals in the new order.
A larger or unordered crossing, a mobility change or a new maximum coverage
uses a membership set. Filling the set on growth reserves its storage for
later moves. The 64-entry limit only determines which algorithm runs.

The spatial service keeps the coordinate list and skips the per-voxel writes
when mobility, ordered identities and the published awake state all match.
The merge can also skip writes to marked survivors if that state was valid
before the service removed departures. The service records the awake state
only after a complete publication. Removing a tracked
role, detaching its payload or directly setting a member's awake bit invalidates
the record for that collider. The next bounds refresh then visits every
current voxel to repair missing payloads or IDs and synchronize awake state.
This also handles direct edits that preserve the total membership count.

Projected bounds still follow the current pose. Moving within a cell can
change a circle query result even when membership stays fixed. The publication
record is derived, scoped to the 3D collider and omitted from checkpoints.

During fixed-step preparation, translation preserves a dynamic body's local
center of mass and inertia. Motion updates world inertia on rotation. If a
continuous collision sample commits a geometry edit while deferring the mass
calculation, the next mass-enabled shape rebuild still accounts for that edit.

### Reuse Empty Partitions

When a collider leaves a voxel, Gravitas removes the collider ID from the
partition but keeps the empty `PhysicsPartition` attached to that voxel. Empty
partitions are inactive and query-invisible. `PhysicsSettings`
`RetainedPartitionTimeToKillFrames` controls the deterministic retention window,
and `RetainedPartitionRetirementSweepBudget` bounds how many retained partitions
the collision service checks per distribution step.

An explicit dense list tracks eligible empty payloads. If the inactive pool is
empty, rental takes the last eligible entry in constant time. Reoccupation and
release remove eligibility immediately. Expiry keeps its bounded sweep. A new 3D
payload reserves list capacity before adding its first role. It only needs to
join the empty list if that insertion fails or the last role later leaves.

For 2D, 3D and mixed partitions, departure and retirement each resolve the voxel
against the live world and grid generations. Retirement checks that the same
payload is still attached before detaching it. An arrival skips the typed lookup
only when the voxel has no partitions of any type. Pure 2D and 3D refreshes
supply the body's awake state when adding or revisiting a dynamic ID. A direct
duplicate add preserves the existing awake state. Collision and query ordering
still use sorted spatial identities and collider IDs.

`GravitasWorldContext.Reset()` is a stronger session boundary: it detaches
retained Gravitas partition payloads from GridForge voxels, clears retained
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

Mixed mode uses `PhysicsMixedPartition` payloads attached to GridForge voxels.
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
native partitions. A collider in three voxels contributes three entries.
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

Spatial distribution sorts only active voxels with a second dynamic or a
static or kinematic partner. Spatial notifications run after distribution.
Planar contact callbacks run during distribution and can activate a partner
in a later voxel. The planar service therefore keeps the full active list
in order whenever any voxel can start a pair. If every active voxel contains
only one dynamic and nothing else, it skips the pass.

Both services retain the original partition memberships for queries and
subsequent steps.

Candidate generation must be deterministic:

- voxel and partition traversal order is explicit.
- collider ID ordering is explicit.
- pair keys are stable.
- duplicate-pair suppression is applied before narrow phase.
- retained sleeping pairs can keep contact state without forcing fresh narrow
  phase every frame.

If every dynamic body in a partition is sleeping, pair generation is skipped
until a deterministic wake reason changes a body or collider shape state.

Pure 2D candidate routing rejects disjoint bounds before physical-pair admission
and canonical shared-partition ownership. Bounds-accepted pairs still pass the
full physical filters. Three-dimensional retained-pair culling has a different
lifecycle boundary; do not assume the same rejection order applies there.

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

In 3D, suppose cell B contained spheres 1 and 3 and the next cell C
contains 1, 2 and 3. C checks 1 against 2 and 2 against 3. It can skip
1 against 3 because B already considered that pair. C then supplies
the reference list for the next cell. A cell that adds no new dynamic
IDs leaves the reference list in place.

Many bodies also span several heights. The service uses the local Z
coordinate to look up a previously processed cell. If that cell alone
contained every dynamic ID in the current cell, all dynamic pairs here
have already been considered. Sharing a coordinate proves nothing by
itself. A floor or kinematic platform in the current cell still gets
checked against every dynamic member.

Only a cell that passed its live awake check can establish coverage.
Waking a sleeper changes the awake set while membership, bounds and
filters stay fixed. Both checks start fresh each pass. Pair versions
still suppress duplicate updates across other shared voxels.

## Pair Culling

New 3D discrete pairs require inclusive overlap of the current collider
bounds. Exact touching remains eligible for narrow phase. Retained pairs
still run through their normal update and retirement paths so separation
and exit notifications can reach both endpoints.

For a dynamic collider with compact pair storage, distribution can identify
a lone existing partner even when the other collider owns the pair. Only
that partner needs a separation check. All other candidates must overlap
because response waits until distribution finishes. With several links or
larger pair tables, the service checks ownership in both directions.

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

- GridForge-backed voxel partitioning.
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

## Source Map

- [3D partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
- [2D partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Services/GravitasCollision2DService.cs)
- [Mixed partition service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/Mixed/GravitasMixedCollisionService.Partitioning.cs)
- [Partition payloads](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Partitions)
- [Collider partition state](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Colliders/State)
- [Local filtering](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/CollisionHandling/Filtering/ColliderCollisionFilter.cs)
- [Partition coverage tests](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/Partitions/PartitionDeltaRefreshTests.cs)
