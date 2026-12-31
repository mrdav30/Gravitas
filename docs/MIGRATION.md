# Gravitas Migration Guide

## Unreleased

### Read the surface that supports a walker

Rebuild consumers that pass `Physics2DSupportHit` or `Physics3DSupportQuery`
by value. For compound floors read `support.Material` and `support.PartId`
in either dimension. Keep `support.Registration` for carrier identity and
resample after geometry or material changes. Use `IsSupportSource` on
the matching query service before submitting physical motion.

If a callback runs before you commit the result, capture
[`Physics2DSupportState` or `Physics3DSupportState`](site/guides/QUERY_SERVICES.md#check-support-after-a-callback)
immediately after the probe. Check `IsCurrent` on return. Keep this
value local to the resolved frame and out of saved data.

Controllers using slope angles can opt into
[`Physics3DSupportQuery.PreferAngle`](site/guides/QUERY_SERVICES.md#physical-3d-support).
Existing dot thresholds still work. Update peers together when changing
selection or friction. No saved records change.

### Resolve physics partitions on the scan cell

`PhysicsPartition` and `PhysicsPartition2D` now derive from
`ScanCellPartition`. Their `WorldIndex` is a `WorldScanCellIndex`.
Replace voxel lookups with the [regional inspection example](site/guides/COLLISION_BROAD_PHASE.md#inspect-a-region).
GridForge still supports host-owned voxel attachments. Keep those separate
from regional physics roles. An empty retained region no longer delays
removing its last unprotected sparse address.

Recreate grid settings using the new GridForge layout. For a former
sparse edge of four, pass `new GridLayout(new GridDimensions(4),
GridStorageKind.Sparse, 4)` to preserve both groupings. Use
`new GridDimensions(1)` for one address per partition. Rebuild derived
attachments after loading and compare authoritative replay across layouts.
Mixed cache hashes include regional counts and pool state, so compare
those only within the same layout and build.

If bounded queries drive gameplay, match layouts, host attachments and
work limits across peers. Changing scan dimensions can change the
[work needed to complete a query](site/guides/QUERY_SERVICES.md#bounded-support-queries).
Compare physical hits with ample budget first. Then check the exact
budget and one unit below it for each layout before setting host limits.

Planar colliders spanning gaps in sparse or hex coverage now use the
first **existing** shared voxel. A pair previously missed at an absent
corner can emit a contact and change subsequent motion. Upgrade peers
together and review affected replays.

### Update direct MemoryPack pins

Standard Gravitas now requires MemoryPack 1.22.0 or later. If your host
pins an older version, raise the pin to avoid NuGet downgrade error
`NU1605`. `Gravitas.Lean` still uses `Chronicler.MemoryPackShim` and
requires no MemoryPack update.

### Recheck planar handoffs and oblique contacts

Remove compensating endpoint trigger or overlap checks for planar CCD
receivers. Grid membership now follows the accepted pose even when the
receiver stops at impact. An affected step can produce new contact or
trigger callbacks and different query results. Fast pass-through alone
still does not ensure a trigger notification.

Check constrained stacks and Mixed slab rims against the
[bounded correction rule](site/guides/COLLISION_RESPONSE.md#position-correction-limits).
The same axis lock previously reduced both the mass share and the
resulting displacement. Upgrade lockstep peers together and regenerate
affected trajectory and solver-cache expectations. The public API and
checkpoint layout are unchanged.

### Recheck riders and moving slabs in Mixed mode

A landing can now transfer horizontal momentum and yaw to a dynamic
2D slab. Remove any compensating host impulse. Use a kinematic slab
for a prescribed platform path or a static surface for fixed support.
Y remains constrained. Recheck sleeping neighbors, stacks and fast
cap or rim impacts from both dimensions. The mixed impulse diagnostic
continues to report the normal component only.

Upgrade lockstep peers together and regenerate affected trajectories
and replay expectations. The checkpoint and hash layouts are unchanged
by this correction. See [Mixed response](site/guides/COLLISION_RESPONSE.md#mixed-response).

### Remove StepOffset and check grounding filters

Remove reads and writes of `SolidBody.StepOffset`. It had no effect on
motion. Existing keyed saves still load and discard it. Choose
`GroundDownDistanceOnAir` and `GroundedDistanceRay` for probe reach.
Neither setting implements stair climbing. Author a spatial feet origin
and clear `BodyFreezeAxes3D.PositionY` if height snapping is required.

Check the [support rules](site/guides/DIMENSIONS.md#3d-bodies-and-colliders).
Automatic support follows physical collision exclusions even for sleeping
bodies. Use manual grounding for host-selected support. Upgrade all peers
together. Regenerate spatial hashes and affected trajectories in both
dimensions. The `body.3d` section advances from v10 to v11.
Older saves lack `PendingAirborneSnap` and use grounded reach for
an already grounded body. To reproduce a landing captured between
a longer airborne probe and its snap, replay from before the probe.

### Review joint configurations and retune drives

Check authored ragdolls and saved joint records against the
[compatibility table](site/guides/DIMENSIONS.md#joint-limits-and-drives).
Remove unused limits on welds and non-angular limits on pins. Clear
enabled angular drives on planar welds, sliders and spatial fixed joints.
A spatial hinge uses only the local X twist of its motor target. A
transverse target can still brake twist. Clear the motor for free spin.

Retune for [implicit damping](site/guides/COLLISION_RESPONSE.md#joint-motors-and-stops).
At the target, an enabled drive now brakes relative motion even in 3D.
The cap applies per axis per iteration. Recheck projected distance
impulses, rotating slider anchors, angular stops and off-center impacts.
Both dimensions now process contacts before joints in each island sweep.
Aligned velocity locks stay active and warm impulses follow row meaning.
Upgrade peers together and regenerate affected trajectories and replay
hashes. The joint record layout and hash section versions are unchanged.

### Recheck planar impacts and stacks

Upgrade lockstep peers together and regenerate affected trajectory and
replay expectations. Planar faces now distribute normal load across both
endpoints and preserve incoming restitution across solver iterations.
Remove extra rebound impulses or per-sample penetration compensation.
Check sliding, stacking and later contact events as well as the first
impact. The public API, checkpoint format and hash schema are unchanged
by this correction. Saved motion and cached impulses can still lead to
different subsequent frames under the new solver.

### Recheck spinning bodies and live mass edits

Upgrade simulation peers together and regenerate affected trajectories.
Dynamic linear velocity and translation locks now apply at the center of
mass. An offset origin moves during free spin. Remove host compensation
that previously moved the origin to keep COM fixed. Kinematic poses still
specify the host origin. Contact timing, impulses, events and subsequent
hashes can change without a record format change.

Move COM overrides and resets to closed step boundaries. A change of
ownership refreshes inertia, wakes the body and invalidates cached
responses even at the same numeric offset. Preserve the recorded ownership
when loading a checkpoint. See the
[host contract](site/guides/HOST_INTEGRATION.md#center-of-mass-and-motion).

### Rebuild checkpoint and replay baselines

Start a new comparison set for all peers together. The replay root stays
at v3, but spatial and planar body sections advance from v9/v6 to v11/v7.
Both dimensions advance constraint, joint and extended joint cache sections
from v1 to v2. Earlier hashes are incomparable. Compare resumed chains with
equally cold controls because joint warm impulses now affect both hashes.

Follow the [restore order](site/guides/SERIALIZATION.md#replay-workflow).
Prepare matching registration and retirement histories. Load joint records
after bodies and before ragdolls. Ensure active links are dynamic and
inactive links kinematic. Ragdoll population no longer activates links or
resets disabled joints. Repair contradictory motion or role data at the
source and reload the complete checkpoint. For an older checkpoint taken
during manual grounding, replay the command from a prior boundary to recover
the pending transition. Older records assume no pending capture.

Copy `PoolingEnabled` into the settings saver. Omission still enables pooling.
Standard readers accept the previous MemoryPack layout. Upgrade writers and
readers together before relying on a disabled policy.

Automatic support in both dimensions and planar `QuerySupport` now prefer
the earliest live registration at equal distance within the same normal
preference tier. Recheck expectations that
picked the lowest recycled collider ID. Ordinary geometry queries keep
their existing ID tie break.

### Register complete articulations between steps

Move `RegisterRagdoll` calls outside the `Simulate()` to `LateSimulate()`
interval, even when every link already has the requested role. Use distinct
host transforms and valid joint policies under every self-collision policy.
A rejection leaves the articulation unpublished. Correct the input and
retry without removing joints or undoing filters.

A standalone native physics reset now retires its joints and ragdolls.
Discard those handles and register against the replacement bodies. IDs
continue within the same context session. No checkpoint conversion is
required. See [registration and activation](site/guides/HOST_INTEGRATION.md#registering-a-ragdoll).

### Change settings between complete steps

Finish `LateSimulate()` before calling either `context.SetFrameRate(rate)` or
`context.Settings.SetFrameRate(rate)`. Both update the clock and notify once.
Elapsed waits keep the time already accrued. Configure an unbound settings
object before passing it to `ApplySettings`.

Move Mixed exit handling to the mode change itself. A setter or replacement
can now wake bodies and call observers synchronously. If a handler fails,
the change has already committed. A standalone `Physics.Reset()` or
`Physics2D.Reset()` now rejects while a Mixed pair still references its
registrations. Use `context.Reset()` for a new session or leave Mixed
before clearing one registry. See [settings and environment](site/guides/HOST_INTEGRATION.md#settings-and-environment).

Recheck trajectories with competing CCD relays in `Both`. Each dimension
now gets its full handoff limit. Refresh replay expectations for those
relays and for children of suspended parents. All peers should upgrade
together. The checkpoint format and replay section layouts are unchanged.

### Retire handles at a session boundary

After `Reset()`, discard the interrupted step and initialize the next
session before stepping again. After `Dispose()`, attach the borrowed
world to a new context. The old context cannot register new colliders.
Both operations invalidate prior registrations even when the same
numeric IDs are issued again. If you rebind a collider as bodyless after
reset, use the new registration for edits. Role changes, pose changes
and new attachments through the retired body now reject. No checkpoint
conversion is required. See [session recovery](site/guides/HOST_INTEGRATION.md#reset-or-end-a-session).

### Prefer a surface in a planar support query

Existing `Physics2DSupportQuery` calls keep nearest-hit selection. To replace
two probes that differ only in their normal threshold, pass the lower value as
`minimumNormalDot` and the higher as `preferredNormalDot` before `layers`. Both
[support queries](site/guides/QUERY_SERVICES.md#physical-2d-support) rank
preferred hits first in one pass. Rebuild callers using the new overload. No
checkpoint conversion is needed.

<a id="updating-from-gravitas-v300"></a>

## Updating from Gravitas v3.0.0 to v4.0.0

### Update upstream dependencies

If you pin packages directly, use the following versions in the same profile
as Gravitas. For `Gravitas.Lean`, choose the corresponding `.Lean` packages.

- `FixedMathSharp` and `FixedMathSharp.Chronicler` 9.2.0
- `SwiftCollections` and `SwiftCollections.FixedMathSharp` 9.1.2
- `GridForge` 12.0.2
- `Chronicler.Core` 2.0.1

Both profiles use `Chronicler.Diagnostics` 2.0.1. Lean also uses
`Chronicler.MemoryPackShim` 2.0.1. Hosts that bundle DLLs should refresh the
entire set together and rebuild the adapter. Gravitas uses internal geometry
operations from FixedMathSharp 9.2.0, so keeping an older DLL can cause
missing-method failures at runtime.

### Check planar speed limits

`SolidBody2D` now honors `PhysicsEnvironment.MaxSpeed` for both linear and
angular motion in `TwoD`, `Both` and `Mixed`. At the default limit of 7,
a planar body driven to 10 units per second now sweeps 7 units in a clear
one-second step. Set a suitable limit before driving fast bodies. To retain
the previous unrestricted planar range, set `MaxSpeed` to `Fixed64.MaxValue`.
This setting also affects 3D bodies sharing the context. Negative limits now
throw `ArgumentOutOfRangeException`.

The checkpoint format is unchanged. Restoring either dimension preserves
saved motion until the next velocity refresh, even if the host just lowered
the limit. Regenerate replay baselines for scenes whose trajectories change.
See [dynamic body speed limits](site/guides/HOST_INTEGRATION.md#dynamic-body-speed-limits).

### Use compound part indices directly

`LSCompoundCollider.GetPartId(int)` and `LSCompoundCollider2D.GetPartId(int)`
have been removed. This breaks source and binary compatibility. Use the
zero-based index directly and read the authored part with
`compound.Parts[index]`. If the old call validated an external index, check it
against `PartCount` before using it. Rebuild assemblies that called either
method.

When editing a registered compound, reacquire the parts after the edit. Removing
a part shifts subsequent slots down. Use `GetPartIdAt(index)` to retain a stable
ID for a part and `TryRemoveCompoundPart` to remove it by ID. Replay hashes for
scenes with 2D or 3D compounds now include part IDs, the last issued serial
and explicit part material overrides. Regenerate stored hash baselines for
those scenes when upgrading. Save the [membership checkpoint](site/guides/SERIALIZATION.md#compound-part-checkpoints)
alongside the body to preserve IDs through restore.

### Read the dimension of a compound edit blocker

Hosts using the development API now receive a shared `CompoundPartEditResult`
in both dimensions. For a blocked append, check `Blocker.Dimension` before
reading `Blocker.Collider3D` or `Blocker.Collider2D`. Native blockers take
precedence, and the first eligible penetrating root in registration order
wins within each dimension. The same rule applies after removing a collider.
See [3D compound editing](site/guides/HOST_INTEGRATION.md#editing-a-registered-3d-compound)
and
[2D compound editing](site/guides/HOST_INTEGRATION.md#editing-a-registered-2d-compound).

### Configure body dissipation

`SolidBody.LinearDragCoefficient` is now a validated property. Ordinary reads,
writes, and object initializers keep their syntax. Rebuild assemblies that used
the field. Replace `ref` or `out` field access with a local value and assign the
result through the property.

New 3D bodies still use `0.75` for both drag coefficients.
`AngularDragCoefficient` is now public, and `AngularDampingScale` defaults to
`1`. The three body properties and the environment's `AirDensity` and
`DampingFactor` throw on negative assignments. Replace negative settings or
edited record values before loading. A zero value disables the corresponding
term.

3D body saves retain both drag keys and their missing-key default of zero. A
missing `AngularDampingScale` loads as one, including when populating an already
configured body. The dissipation parity work advanced the `body.3d` replay hash
to version 8. Replay comparisons need matching builds and hash expectations.

`SolidBody2D` now exposes the same three controls for pure and mixed 2D bodies.
All default to zero, and older planar saves load those defaults when the keys
are absent. The dissipation parity work advanced the `body.2d` replay hash to
version 5.

When populating an existing 3D body, Gravitas preserves the saved linear and
angular acceleration along the restored unfrozen axes.

### Opt in to quadratic linear drag

Existing 3D bodies and older records use `LinearDragMode.Empirical`. To opt in,
set `LinearDragMode` to `Quadratic` and set a nonnegative, dimensionless
`QuadraticDragCoefficient`. Missing quadratic tuning loads as zero. The new
settings advance the `body.3d` replay hash from v8 to v9. Update stored 3D
replay digests when updating your build. The shared default physical fixtures
retain the same trajectories.

For a planar body, set `LinearDragMode` to `Quadratic` and supply a positive
`QuadraticDragCoefficient` and `QuadraticDragReferenceDepth` to enable drag.
Depth is in world units and independent of `Mixed2DHalfThickness` and collider
thickness overrides. Older planar records restore empirical mode and zero
quadratic coefficient and depth. The `body.2d` replay hash advances from v5 to
v6. Update stored digests for replay scenes containing planar bodies.

### Restore grounding skips

`SolidBody.SkipGrounding` now saves its pending duration or active deadline.
Restore the body at the matching simulation clock time. A v3.0.0 save still
loads, but an active `SkipGroundingCheck` flag alone resumes automatic probes at
the next eligible check. If you need to reproduce the old skip from that save,
replay the jump input from before it began.

Negative durations now throw from `SkipGrounding` before it clears support.
Overlapping calls replace the previous wait. Replay comparisons that include
pending or active skips need matching builds and new expectations. Existing
hashes without skip state retain their layout.

## Migrating from Gravitas v2 to v3.0.0

### Update the dependency set

Keep one package profile across Gravitas and the LSF stack.

| Dependency       | Standard                                                       | Lean                                                                                    |
| ---------------- | -------------------------------------------------------------- | --------------------------------------------------------------------------------------- |
| Gravitas         | `Gravitas` 3.0.0                                               | `Gravitas.Lean` 3.0.0                                                                   |
| FixedMathSharp   | `FixedMathSharp` and `FixedMathSharp.Chronicler` 9.1.1         | Corresponding Lean packages at 9.1.1                                                    |
| SwiftCollections | `SwiftCollections` and `SwiftCollections.FixedMathSharp` 9.1.0 | Corresponding Lean packages at 9.1.0                                                    |
| GridForge        | `GridForge` 12.0.0                                             | `GridForge.Lean` 12.0.0                                                                 |
| Chronicler       | `Chronicler.Core` and `Chronicler.Diagnostics` 2.0.0           | `Chronicler.Core.Lean`, `Chronicler.Diagnostics`, and `Chronicler.MemoryPackShim` 2.0.0 |

GridForge 12.0.0 requires FixedMathSharp 9.1.1. Update direct package pins in
hosts and adapters, and rebuild them together with Gravitas. Gravitas uses
release-coupled FixedMathSharp internals. For DLL-bundling hosts, replace the
full output for the target framework and profile together, including the
matching Chronicler, FixedMathSharp, SwiftCollections, and GridForge assemblies
and the Standard MemoryPack runtime or Lean shim.

For existing element access and copy starts, replace direct calls to the removed
`ChronicleGuard.ThrowIfArrayIndexInvalid` with the appropriate guard.

```csharp
ChronicleGuard.ThrowIfElementIndexInvalid(index, items.Length);

ChronicleGuard.ThrowIfCopyOffsetInvalid(offset, destination.Length);
if (count < 0 || count > destination.Length - offset)
    throw new ArgumentOutOfRangeException(nameof(count));
```

An empty copy can start at the end of the destination. Rebuild every assembly
that called the removed method to avoid `MissingMethodException`.
[Chronicler guard migration](https://github.com/mrdav30/Chronicler/blob/v2.0.0/docs/MIGRATION.md#migrating-to-v200)

These dependency upgrades require no additional Gravitas snapshot conversion.
Re-run save/load and deterministic replay checks because physics and grid fixes
can change outcomes. If the host persists collection owners, voxel partitions,
or raw structs directly, follow the corresponding migration instructions.
[SwiftCollections migration](https://github.com/mrdav30/SwiftCollections/blob/v9.1.0/docs/MIGRATION.md)
·
[GridForge migration](https://github.com/mrdav30/GridForge/blob/v12.0.0/docs/MIGRATION.md)

### Voxel partition ownership

`PhysicsPartition` and `PhysicsPartition2D` now inherit the read-only
`WorldIndex` and `IsPartitioned` properties from GridForge's `VoxelPartition`.
Replace direct property writes and lifecycle callback calls with the owning
voxel's `TryRemovePartition<T>()` when detaching. Discard the reference when
removal succeeds because the collision service can immediately reuse it.
`PhysicsPartition` is now sealed. For custom voxel data, derive a separate
partition type from `VoxelPartition` and attach it alongside the physics
partition. For host-owned partitions, replace manual `SetParentIndex` calls with
`voxel.TryAddPartition(partition)`. `OnAddToVoxel` and `OnRemoveFromVoxel` are
protected lifecycle hooks invoked by the voxel. Read `WorldIndex` after
attachment and use `IsPartitioned` to check whether it is still attached.
Restore host-owned partition payloads by rebuilding the partition object and
attaching it to the live voxel.
[Context and grid](site/guides/HOST_INTEGRATION.md#context-and-grid)

```csharp
if (voxel.TryRemovePartition<PhysicsPartition>())
    partition = null; // The physics service may now reuse the old instance.
```

### Collider element indices

Mesh, polygon, and compound element accessors throw
`ArgumentOutOfRangeException` for any index below zero or at or above the
corresponding count. If your code caught `IndexOutOfRangeException` at the end
of a vertex or triangle buffer, iterate only while `index < count`. In v3.0.0,
both compound colliders also rejected `GetPartId(PartCount)`. For later
upgrades, see [the compound API removal](#use-compound-part-indices-directly).

For `ColliderShapeDefinition.GetMeshTriangleIndex`, the bound is
`MeshTriangleIndexCount`, the number of entries in the flat index buffer. For
`PhysicsMesh.GetTriangleVertices`, the bound is `TriangleCount`. The world-space
`TryGet` accessors still return `false` when a valid element's coordinates
cannot be represented.

### Saved collision layers

`PhysicsLayer` remains a mutable value type. Copies can be changed
independently, and the default value selects layer 0. It now contains a managed
reference so MemoryPack validates indices before restoring them. Rebuild hosts
and regenerate serializers that embed the type. Use a signed 32-bit index in
native interop, raw memory layouts, `stackalloc` buffers and APIs constrained to
`unmanaged`. Construct a `PhysicsLayer` from that index at the managed boundary.

Valid standalone JSON layers keep the `_index` member and the configured naming
policy. Standard MemoryPack keeps the original four-byte index for a layer and
the count followed by four-byte indices for a layer array. Both transports
accept 0 through 31 inclusive. Existing Gravitas collider snapshots store the
layer in its own field and can be read directly.

Version host-owned binary layouts separately. In particular, an old standalone
`PhysicsLayer?` used the unmanaged nullable layout. Decode that payload as
`int?` with MemoryPack, preserve null, and construct a layer for a present index
before writing the new format. For an enclosing struct previously dumped as
unmanaged bytes, read it with a legacy DTO matching the old field layout,
alignment and padding, then convert its indices. Select the reader by the host's
saved schema version. Old and new nullable or aggregate payloads can overlap and
a successful read alone cannot identify the encoding.

### FixedMathSharp v9 dependencies

FixedMathSharp v9 corrects math and geometry behavior. Verify saved-state round
trips and investigate changed replay results before accepting a new baseline.
Use the matching `FixedMathSharp.FluentAssertions` package in tests. Seed
`DeterministicRandom` before bounded draws in host code because 9.1.1 throws on
unseeded bounded draws. The body rotation contract and schema-1 compatibility
rule are described below.

### SwiftCollections v9 dependencies

Applications that persist SwiftCollections comparer-owning collections directly
must upgrade JSON and Standard MemoryPack readers and writers together. The new
owner format preserves comparison rules and rejects old state-only owner
records; custom comparers require registered codecs and factories. This does not
introduce a Gravitas body-record schema change.

BVH insertion now owns one leaf per key: reinsertion updates bounds and returns
`false`, while a new key returns `true`; null keys throw before mutation. Mesh
BVHs continue to use unique triangle indices, so no triangle-key migration is
required. See the
[SwiftCollections v9 migration guide](https://github.com/mrdav30/SwiftCollections/blob/v9.0.0/docs/MIGRATION.md#migrating-from-v8-to-v9)
for the affected owner formats and comparison registration contracts.

### Zero spatial rotations

Supply `FixedQuaternion.Identity` for an unchanged pose. The 3D body rejects
explicit zero quaternions at initialization and when setting, updating,
resetting, or presenting a rotation. For an identity reset, call
`ResetPosition(position)`. Rebuild callers that omitted the previous optional
rotation because an already compiled call passes zero to the two-argument
method. Body schema 1 still loads a saved zero body rotation as identity.

## From v1 to v2

Use this guide when upgrading from Gravitas v1.x to v2.0, including
`Gravitas.Lean`. Update Gravitas and its host adapters together and rebuild
consuming assemblies. Before deploying, check
[saved state and clock handling](#shared-simulation-timing), regenerate
[replay hash baselines](#byte-backed-enums-and-replay-hashes), and validate any
shapes or queries near the [geometry limits](#supported-effective-geometry).

### Body mobility enum

Replace `BodyMotionType` with `PhysicsMobilityType` in both 2D and 3D host code,
including calls to `Initialize(...)` and `SetMotionType(...)`. For example,
`BodyMotionType.Kinematic` becomes `PhysicsMobilityType.Kinematic`. The
`MotionType` property and recorded field retain their names, and the `Dynamic`,
`Kinematic`, and `Static` values retain their numeric meanings.

### Byte-backed enums and replay hashes

Replay hash schema 3 writes the byte-backed hash mode, 3D shape definition kind,
mesh inertia policy, and material combine policies as one byte each. Regenerate
saved replay hash baselines and use the same Gravitas build across peers when
comparing hashes.

`PhysicsMaterialCombine` now uses `byte`. Rebuild consumers against the new enum
definition. MemoryPack payloads containing `PhysicsMaterial` use the new binary
field layout.

### Shared diagnostics extraction

Shared logging and exception guards now come from the independent
`Chronicler.Diagnostics` package (v1.0.0), in both standard and Lean builds.
Replace imports of `SwiftCollections.Diagnostics` for shared types with
`Chronicler.Diagnostics`. Rename `SwiftThrowHelper` to `ChronicleGuard` and
`SwiftThrowInterpolatedStringHandler` to `ThrowInterpolatedStringHandler`.
`SwiftCollections.Diagnostics.SwiftCollectionDiagnostics.Shared` stays in
SwiftCollections; library-specific logger facades and channel names stay intact.

Rebuild consumers and adapters together: moved types have new CLR identities,
including types exposed in logger signatures. There are no forwarding wrappers.
This extraction does not change recorded fields or record-hash identities. Use
the Chronicler.Diagnostics version required by the v2 package when your host or
adapter references it directly.

### Supported effective geometry

Runtime colliders, standalone meshes and context query sources share an
inclusive `4,096`-world-unit conservative reach budget. Effective scale is
applied before admission, so large authored geometry can still be scaled down.
World position and swept travel are independent of this size budget. The
[supported geometry contract](site/guides/DIMENSIONS.md#supported-geometry)
lists the shape formulas, attachment frames and mixed-thickness rule.

Split oversized terrain into admitted, recentered chunks or adopt consistent
host length units. Do not group widely separated chunks under one body and
expect their attachment offsets to disappear from the budget. Chunks retain
separate contacts and finite mesh rims; validate seam crossings and pair/event
costs against your intended workload. This is an admission guarantee, not a
guarantee that chunked response equals one continuous mesh or that the maximum
supported geometry is a real-time workload target.

### Query geometry and settings ownership

Numeric query sources and explicit ground-probe radii enforce the supported
`4,096`-unit reach budget. Validate authored workloads before issuing queries;
oversized geometry now throws instead of tracing. Long rays and travel of small
sources retain their existing contracts. See
[query geometry admission](site/guides/QUERY_SERVICES.md#query-geometry-admission)
for polygon, cone and mixed-slab measurements and batch failure semantics.

Use a separate mutable `PhysicsSettings` instance for each simultaneous context.
`ApplySettings` rejects an instance already bound elsewhere; replacement or
disposal releases it. Apply settings and change dimensional mode/mixed thickness
between fixed steps. Invalid mixed envelopes reject before configuration
changes. Recorded schemas and field keys are unchanged.

### Runtime mass changes

`SolidBody.Mass` is now a property instead of a public field. Rebuild consuming
assemblies. Assignments and object initializers remain source-compatible;
replace `ref`/`out` field access with a local value followed by an assignment,
and update reflection consumers to use a property. The `"Mass"` serialization
key and body schemas are unchanged.

Both `SolidBody` and `SolidBody2D` now treat an actual active mass change as a
mutation between fixed steps: refresh inertia, invalidate contact/joint caches
and CCD state, wake, and synchronize pure/mixed awake membership. No-op
assignments preserve sleep. Changed values reject during simulation callbacks,
an open fixed step, or after a registration reset. Non-positive mass has zero
applicable inverse mass/inertia and retains the explicit body role. Mass set
before initialization or after deactivation is configuration; inertia is derived
at initialization. Saved-state loading preserves recorded sleep.

Existing velocities and accepted accelerations are preserved. Inputs already
converted to acceleration are not rescaled. See
[host integration](site/guides/HOST_INTEGRATION.md#runtime-mass-changes) for the
complete contract.

### Partition membership ownership

`PhysicsPartition`, `PhysicsPartition2D` and `PhysicsMixedPartition` no longer
expose mutable `Contained*Objects` fields. Local membership storage now scales
with the number of IDs in a voxel instead of the highest context-wide collider
ID. Storage is internal so direct collection edits cannot bypass activation,
awake membership or retained-empty bookkeeping. Rebuild consuming assemblies.

Use the existing partition `Add*Object`, `Remove*Object` and `SetDynamic*Awake`
methods for an intentional membership change; normal collider registration and
movement remain owned by the collision service. For inspection:

| Previous access                                                                                          | Replacement                                                                                                                                     |
| -------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| 2D/3D `ContainedDynamicObjects.Count`, `ContainedKinematicObjects.Count`, `ContainedStaticObjects.Count` | `DynamicObjectCount`, `KinematicObjectCount`, `StaticObjectCount`                                                                               |
| 2D/3D `ContainedAwakeDynamicObjects.Count`                                                               | `AwakeDynamicObjectCount`                                                                                                                       |
| Mixed `ContainedDynamic3DObjects.Count`, etc.                                                            | `Dynamic3DObjectCount`, `Kinematic3DObjectCount`, `Static3DObjectCount` and the corresponding `2D` properties                                   |
| Mixed awake membership counts                                                                            | `AwakeDynamic3DObjectCount`, `AwakeDynamic2DObjectCount`, or total `AwakeDynamicObjectCount`                                                    |
| Membership enumeration                                                                                   | `CopyAllColliderIds(destination)` for pure dimensions; `Copy3DColliderIds(destination)` / `Copy2DColliderIds(destination)` for mixed partitions |

Copy methods clear and fill a caller-owned `SwiftList<int>` in ascending
collider ID order. Reuse that buffer for allocation-free inspection after its
capacity has warmed. Role counts include sleeping dynamic bodies; awake counts
do not.

Partition refresh retains memberships in voxels that remain covered, while
geometry and version updates still occur. Empty-payload reuse now selects the
last entry in a deterministic dense eligibility list instead of searching
through occupied payloads. Swap-back removal does not preserve chronological
emptying order. Payload identity and reuse order are runtime cache details;
candidate traversal and query hit selection retain explicit spatial/ID ordering.
Recorded body and collider schemas are unchanged. Cache-inclusive replay hashes
and hashes from different library versions should not be compared as
compatibility guarantees.

### Chronicler v1.0.0

Gravitas v2 uses Chronicler v1.0.0 for its Core, Lean, and shim dependencies.
Update any direct Chronicler package references in your host to match.

When building Gravitas with Chronicler v1.0.0, import `Chronicler.Hashing` for
`ChronicleHash` returned by `GravitasWorldContext.ComputeReplayHash()` and for
`ChronicleHashWriter` extensions. Import `Chronicler.Serialization` for JSON and
MemoryPack serializers, converters, and payload editing. Recording contracts,
helpers, and `DefaultSaver` remain in `Chronicler`; timing remains in
`Chronicler.Timing`. Rebuild consuming assemblies together because the moved
types have new CLR identities.

Replace removed `SerializationPayloadEditor` convenience methods with typed
transport calls: `JsonRecordSerializer.Serialize` / `Populate`,
`MemoryPackRecordSerializer.Serialize` / `Populate`, and the editor's
`SetJsonValue`, `RemoveJsonProperty`, `SetMemoryPackValue`, or
`RemoveMemoryPackEntry`. JSON payloads are strings; MemoryPack payloads are byte
arrays and require the standard package. Pass `writeIndented: true` to JSON
serialization to preserve the old convenience method's formatting.

This namespace migration preserves Gravitas's recorded schemas, type names, and
replay hash stream. Existing payloads and unchanged replay vectors need no
conversion. The timing schema changes described below are a separate migration.
See the
[Chronicler migration guide](https://github.com/mrdav30/Chronicler/blob/main/docs/MIGRATION.md)
for the complete API mapping.

### Shared simulation timing

When upgrading from the narrow-clock API, update host code and stored data
together. The integration step remains Fixed64; the absolute timeline does not.

| Previous contract                                | Current contract                                                             |
| ------------------------------------------------ | ---------------------------------------------------------------------------- |
| `int FrameCount` and absolute frame/phase stamps | `long`; retain the full width in host logs, diagnostics and replay data      |
| `Fixed64 TotalTime`                              | `Chronicler.Timing.ChronicleTimestamp ElapsedTime`                           |
| `GetFrameFromTime(timestamp)`                    | `GetFrameCountForDuration(duration)`, a long count of complete current steps |

Subtract timestamps from the same simulation origin before converting a bounded
duration through `FixedMathSharp.Chronicler.FixedChronicleTime`. Do not cast
absolute time or frame counts back to narrow types. Ordinary integration still
uses `DeltaTime` and `InvDeltaTime`. Duration counts use exact raw-unit
division, rounded down, not reciprocal multiplication or a historical frame
lookup.

Rate changes affect future steps without recalculating elapsed history. Built-in
seconds waits preserve their elapsed-time deadline across a rate change; frame
waits count advances. Reset invalidates old waits even when the new run reaches
the same numeric frame. Recreate them for the new lifetime.

The 3D body requires `BodySchemaVersion = 1` and a long `LastGroundCheckFrame`.
Unversioned narrow-frame snapshots reject; recreate them using the new schema
rather than guessing an epoch. The 2D body rebuilds its grounding cache after
population and does not persist that frame stamp. Neither body restores the
containing world's clock. Coordinate runtime state and time origins through the
host lifecycle; standalone Chronicler clock recording is not a live-world rewind
API.

Replay hashes include the widened timing fields under the new domain schema. Old
and new hashes are not comparable; regenerate expected traces from verified
simulation inputs, not by replacing failing hash literals blindly.

See [Runtime Architecture](site/guides/RUNTIME_ARCHITECTURE.md#clock-state),
[Host Integration](site/guides/HOST_INTEGRATION.md), and
[Serialization And Replay](site/guides/SERIALIZATION.md) for the current
contracts.
