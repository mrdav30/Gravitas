# Gravitas Migration Guide

## Upcoming release

### Voxel partition ownership

`PhysicsPartition` and `PhysicsPartition2D` now inherit the read-only
`WorldIndex` and `IsPartitioned` properties from GridForge's `VoxelPartition`.
Replace direct property writes and lifecycle callback calls with the owning
voxel's `TryRemovePartition<T>()` when detaching. Discard the reference when
removal succeeds because the collision service can immediately reuse it.
`PhysicsPartition` is now sealed. For custom voxel data, derive a separate
partition type from `VoxelPartition` and attach it alongside the physics partition.
Build Gravitas against the GridForge version that provides `VoxelPartition`.
See [Context and grid](api/guides/HOST_INTEGRATION.md#context-and-grid).

### Collider element indices

Mesh, polygon, and compound element accessors throw `ArgumentOutOfRangeException`
for any index below zero or at or above the corresponding count. If your code
caught `IndexOutOfRangeException` at the end of a vertex or triangle buffer,
iterate only while `index < count`. In both dimensions, `GetPartId(PartCount)`
now throws. Use indices from zero through `PartCount - 1` to obtain part IDs.

For `ColliderShapeDefinition.GetMeshTriangleIndex`, the bound is
`MeshTriangleIndexCount`, the number of entries in the flat index buffer.
For `PhysicsMesh.GetTriangleVertices`, the bound is `TriangleCount`.
The world-space `TryGet` accessors still return `false` when a valid element's
coordinates cannot be represented.

Upgrade Gravitas and SwiftCollections together with the version of
`Chronicler.Diagnostics` that provides `ThrowIfElementIndexInvalid` and
`ThrowIfCopyOffsetInvalid`. Older Gravitas and SwiftCollections binaries can
throw `MissingMethodException` when they call the removed `ThrowIfArrayIndexInvalid`.
Until the coordinated packages are published, build the sibling sources with
`UseLocalLsfStack=true`. Before releasing Gravitas, raise its minimum versions
of `Chronicler.Diagnostics`, `SwiftCollections`, and `SwiftCollections.Lean`
to the compatible releases.

### Saved collision layers

`PhysicsLayer` remains a mutable value type. Copies can be changed independently,
and the default value selects layer 0. It now contains a managed reference so
MemoryPack validates indices before restoring them. Rebuild hosts and regenerate
serializers that embed the type. Use a signed 32-bit index in native interop,
raw memory layouts, `stackalloc` buffers and APIs constrained to `unmanaged`.
Construct a `PhysicsLayer` from that index at the managed boundary.

Valid standalone JSON layers keep the `_index` member and the configured naming
policy. Standard MemoryPack keeps the original four-byte index for a layer and
the count followed by four-byte indices for a layer array. Both transports
accept 0 through 31 inclusive. Existing Gravitas collider snapshots store the
layer in its own field and can be read directly.

Version host-owned binary layouts separately. In particular, an old standalone
`PhysicsLayer?` used the unmanaged nullable layout. Decode that payload as
`int?` with MemoryPack, preserve null, and construct a layer for a present
index before writing the new format. For an enclosing struct previously dumped
as unmanaged bytes, read it with a legacy DTO matching the old field layout,
alignment and padding, then convert its indices. Select the reader by the host's
saved schema version. Old and new nullable or aggregate payloads can overlap
and a successful read alone cannot identify the encoding.

### FixedMathSharp v9 dependencies

Use matching v9.0.0 `FixedMathSharp` and `FixedMathSharp.Chronicler` packages,
including their Lean variants. Tests use the matching
`FixedMathSharp.FluentAssertions` package. Rebuild consuming assemblies against
the same dependency family: Gravitas also consumes release-coupled
FixedMathSharp internals.

FixedMathSharp v9 corrects math and geometry behavior, so verify saved-state
round trips and deterministic replay results when upgrading. Investigate changed
results before accepting a new replay baseline. The body rotation contract and
schema-1 compatibility rule are described below.

### SwiftCollections v9 dependencies

Use SwiftCollections 9.0.0 and its matching FixedMathSharp companion, including
their Lean variants. Rebuild hosts and adapters against the same dependency
family and verify released packages separately from local-source builds.

The bounded physics-query implementation also requires the newer GridForge
voxel-discovery contracts. Release that GridForge provider before releasing
Gravitas against it, then update dependent adapters. The
[released-chain recheck](https://github.com/mrdav30/Trailblazer/blob/develop/docs/feature-work/done/physicsQueryBudgetPlan.md#2026-11-24---released-package-dependency-chain-recheck)
records the existing package prerequisite separately from this SwiftCollections
dependency update.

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
[supported geometry contract](api/guides/DIMENSIONS.md#supported-geometry) lists
the shape formulas, attachment frames and mixed-thickness rule.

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
[query geometry admission](api/guides/QUERY_SERVICES.md#query-geometry-admission)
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
[host integration](api/guides/HOST_INTEGRATION.md#runtime-mass-changes) for the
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

See [Runtime Architecture](api/guides/RUNTIME_ARCHITECTURE.md#clock-state),
[Host Integration](api/guides/HOST_INTEGRATION.md), and
[Serialization And Replay](api/guides/SERIALIZATION.md) for the current
contracts.
