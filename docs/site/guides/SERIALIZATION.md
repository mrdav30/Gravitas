# Serialization And Replay

To resume a Gravitas simulation from a record, create the context and physics
objects in your host first. Chronicler writes saved physics values into those
existing objects, including their bodies and concrete collider shapes. Use the
resulting state for save-state testing, replay, or rollback-style validation.

## Quick Read

Advance a 3D crate through four fixed steps. Queue a torque for its next step,
then save its body record. To replay from that point, prepare another crate with
the same collider shape in a world on the matching frame and timeline.
Populating the body record restores values such as mass and the queued torque
into that existing crate. Step both worlds with the same subsequent commands.

```mermaid
flowchart TB
    accTitle: Restore a crate at a replay checkpoint
    accDescr: Save a body record and prepare a matching host world and crate. Populate the prepared body, then continue stepping with the same commands.
    Save["Saved record"] --> Load["Populate the body"]
    Shell["Prepared crate"] --> Load
    Load --> Replay["Continue stepping"]
```

The host supplies the timeline and object bindings. Compare replay hashes only
once the worlds have equivalent continuation state, including any live contact
caches that affect the next step. See the [restore order](#replay-workflow) and
[hash comparison rules](#replay-hashes).

## Ownership Contract

| Host-created shell                                         | Serialized state                                                                                                                                              |
| ---------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `GravitasWorldContext` and `GridWorld`                     | Settings that affect deterministic execution.                                                                                                                 |
| `IMatterAgent`, `FixedTransform`, engine wrappers          | Body position, rotation, motion type, velocities, force/torque stores, gravity scale, sleep, CCD, freeze axes.                                                |
| `SolidBody`, `SolidBody2D`                                 | 3D grounding state and 2D planar support state.                                                                                                               |
| Concrete `LSCollider` and `LSCollider2D` types             | Active/trigger state for bodyless trigger volumes, layer, local ignored physical layers, material, local offset, shape inputs, mixed half-thickness override. |
| Compound collider with its ordered authored parts          | Common collider fields. The host saves membership and stable IDs separately in `CompoundPartState` or `CompoundPartState2D`. |
| Existing registered `Joint3D`, `Joint2D`, ragdoll runtimes | Joint enabled state, type, frames, limits, motors, linked collision policy, ragdoll activation state.                                                         |
| Existing `StaticSurface`, `StaticSurface2D` handles        | Declared membership through typed links to registered collider lifetimes.                                                                                     |
| Body-owned `BodyColliderAttachment2D` and `BodyColliderAttachment3D` handles | Identity, local geometry, target layers, last sampled center, and overlap history linked to registered targets. |
| Renderer, ECS, networking, pooling, editor state           | Nothing. These remain host-owned.                                                                                                                             |

### Derived State And Host Bindings

The following values stay outside the record. The runtime rebuilds derived state
as needed, and the host supplies bindings and callbacks.

- context-local collider IDs and service indices.
- GridForge partition coordinate lists and active partition payloads.
- collision pairs, pair holder references, warm runtime pair caches, query
  buffers, diagnostic buffers, and pooled collections.
- derived collider bounds and transformed mesh caches. Absolute endpoints,
  corners, and contact/query witnesses are materialized on demand from canonical
  rigid-frame and local geometry rather than stored as runtime authority.
- context-local joint IDs, ragdoll IDs, articulation suppression tables, and
  service-owned joint/ragdoll arrays.
- lifecycle hooks, delegates, renderer callbacks, and event subscribers.
- host transform object identity.
- 3D visual interpolation buffers and presentation-only rotation speed state.

Restore the same `PhysicsEnvironment` configuration, including `MaxSpeed`,
on the destination context. Loading a body preserves its recorded velocities
and speeds when the frozen axes leave them unchanged. If the host lowered the
limit just before saving, the next velocity refresh applies it to the combined
motion, just as in uninterrupted simulation. Loading still projects motion
onto the allowed axes and rebuilds missing speed values.

<a id="planar-collider-attachment-checkpoints"></a>

### Collider Attachment Checkpoints

At a fixed-step boundary, record the owning `SolidBody2D` or `SolidBody` with
a Chronicler context that maps retained overlap targets to typed links. On restore,
register the destination bodies and colliders, attach the destination shells
with the matching host-assigned IDs, and bind the destination callbacks before
continuing the simulation. The record restores each attachment's configuration
and last sampled center. Typed links allow the destination to use different
context-local collider IDs while retaining target identity.

An overlap retained across the checkpoint continues with stay on the next
overlapping step. A target disabled between steps can still owe an exit.
Legacy body records load into the host's authored attachment shells with
empty overlap history. Callbacks remain host-owned.

### Compound Part Checkpoints

Capture a compound's membership with `compound.CapturePartState()` at
the same fixed-step boundary as its body record. The snapshot contains the
ordered authored parts, their IDs, and the last issued serial, even if the
part with that serial has been removed. Serialize it as a separate record
under the same persistent host key as the body.

For example, the JSON transport restores the membership before the host binds
the collider to its destination body. The Standard package also supports
the MemoryPack record transport.

```csharp
string membership = JsonRecordSerializer.Serialize(compound.CapturePartState());

var partState = new CompoundPartState();
JsonRecordSerializer.Populate(partState, membership);
LSCompoundCollider restored = LSCompoundCollider.FromPartState(partState);
```

For a planar compound, populate a `CompoundPartState2D` and pass it to
`LSCompoundCollider2D.FromPartState` before registering the destination body.
Restoring the body also updates parts that inherit the root material. A
part override takes precedence over a shape material, which takes precedence
over the root.

Store `CompoundPartId.Serial` with the host's compound key in commands and
gameplay records. Resolve the compound and reconstruct the ID with
`new CompoundPartId(serial)` before using it. A rollback restores the saved
serial sequence. Discard queued commands from the abandoned future, where
those serials might have referred to different parts. For legacy saves
that contain only ordered descriptors, construct the compound normally to
assign IDs in that order.

### Validation And Publication

On load, bodies publish restored authoritative position and rotation into their
existing host transform. A restored 3D quaternion is scale-safely normalized
before any runtime shape or host state observes it; a zero quaternion resolves
to identity. 3D visual interpolation buffers reset from that authoritative state
instead of being treated as replay truth.

Continuous-collision modes are validated at the settings and body publication
boundaries. `Inherit`, `Discrete`, `Continuous`, and `Auto` load normally;
undefined byte-cast values throw `ArgumentOutOfRangeException`. A rejected body
value does not replace its previously valid mode, and a rejected
`PhysicsSettingsSaver` does not replace the context's existing settings.

The `MotionType` field records the body's `PhysicsMobilityType` and defaults to
`Dynamic` when the field is absent. The runtime validates motion type and freeze
masks before publishing loaded body state. Loading a different role into an
already registered shell reconciles simulated-body membership, partitions, CCD
state, and solver caches through the same atomic lifecycle invariants as a
public role transition. Undefined roles or freeze bits fail without partially
publishing the new state.

Mass retains its existing `"Mass"` record key. Loading writes backing state and
refreshes derived inertia and awake membership at the final load commit; it
preserves recorded sleep and motion rather than invoking the public mass
setter's wake policy. Restoring an active body clears contact and
connected-joint impulse caches and prepared CCD state while retaining pair and
joint identity.

Loaded geometry passes the same effective-size admission as initialization,
including host-scale compensation and complete body/compound attachment reach.
An unsupported candidate cannot publish new runtime geometry or partitions.
Optional mixed thickness must remain positive; its mixed-size budget applies
when the slab is used. Successful loads retain saved sleep rather than invoking
the waking geometry setters.

This protects geometry publication, not arbitrary payload application as a
whole. Chronicler can write authored or body fields before a nested geometry
load fails. After a rejected record, restore a known valid payload or discard
the affected shell before resuming simulation; do not assume the entire record
rolled back.

## Recordable Types

The 3D body record starts with `BodySchemaVersion = 1` and a signed 64-bit
`LastGroundCheckFrame`. A nonnegative value is an absolute simulation frame;
`-1` means no cached probe. Missing or unsupported schema versions and invalid
negative stamps reject before any body fields are changed, consistently in JSON
and MemoryPack. Unversioned narrow-frame body snapshots are not accepted. Schema
1 loads a legacy zero body rotation as identity before publishing the restored
pose.

Both body records include `LinearDragCoefficient`, `AngularDragCoefficient`,
and `AngularDampingScale`. Missing drag keys load as zero. A missing damping
scale loads as one for a 3D body and zero for a planar body. Population validates
all three before assigning them and preserves recorded sleep. Hosts restore
context environment values separately for matching continuation.
3D body population also retains the last step's recorded acceleration along
the restored unfrozen axes.

Spatial records also store `LinearDragMode` and `QuadraticDragCoefficient`.
Missing keys restore `Empirical` and zero, including when populating a
previously configured body. The reader rejects an unsupported mode or a
negative coefficient before applying body fields. Both settings affect the
`body.3d` v11 replay hash, including dormant quadratic tuning.

Legacy `SolidBody.StepOffset` keys are ignored. New records omit the key.
The keyed body schema stays at v1. Spatial body hashes changed at v11
even when the old value was the default. The optional `PendingAirborneSnap`
key records an airborne probe awaiting its first height update when
the two reaches differ. Older saves default to false and resume at
grounded reach. Rebuilding retained support preserves the saved probe
clock. Filter versions and probe owner references are derived locally and rebuilt after population.

Planar records also store `LinearDragMode`, `QuadraticDragCoefficient`, and
`QuadraticDragReferenceDepth`. An older record restores empirical mode and
zero coefficient and depth. All three fields contribute to the `body.2d` v7
hash, including dormant tuning. The load validates them before applying body
fields and preserves saved sleep.

Both dimensions record `GroundedTransitionCapturedForStep`. A manual change
between steps can already have captured `WasGrounded` for the next refresh.
Older records default the flag to false even on a reused shell. They cannot
recover a pending capture from the two visible grounded values alone.

Velocity determines motion. A missing or zero speed is rebuilt on load.
A nonzero speed must agree with its velocity, allowing for fixed-point
rounding at the cap that produced the motion. Lowering a limit after the
last impulse does not retroactively clip that velocity during restore.
For a moving 3D channel a missing or zero direction is derived from velocity.
A conflicting direction fails validation. At rest, the last direction is
history and survives the round trip.

The 2D body does not persist its ground-check frame: its support lookup cache is
invalidated on population and rebuilt by simulation. Neither body record
restores the containing world's clock. Hosts must coordinate matching timeline
and runtime-shell state before continuation; there is no live-world rewind API.

`SolidBody.SkipGrounding` records a pending duration before the first simulation
step or an exact elapsed-time deadline after that step. Restore the body into
the matching simulation timeline to keep the same first eligible ground probe.
Older saves that contain only `SkipGroundingCheck` carry no deadline. A body
with automatic grounding enabled resumes on its next eligible probe.

| Type                                    | What it records                                                                                                                                                                                         | What it does not own                                             |
| --------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------------------------------------------------- |
| `SolidBody`                             | 3D position/height, rotation, motion type, freeze axes, motion stores, mass, COM, gravity scale, sleep, CCD, grounding/probe state, owned collider state.                                               | `FixedTransform` identity, service IDs, partitions, pairs.       |
| `SolidBody2D`                           | X/Z position, scalar rotation, motion type, freeze axes, planar motion stores, scalar angular state, mass, COM, scalar moment policy, gravity, grounding/probe state, sleep, CCD, owned collider state. | Host transform identity, runtime service IDs, query buffers.     |
| `LSCollider`                            | 3D active state, bodyless trigger state, layer/filter state, local ignored physical mask, material, shape state.                                                                                        | Context-owned collider ID, partition identity, pairs/events.     |
| `LSCollider2D`                          | 2D active state, bodyless trigger state, layer/filter state, material, shape-local values, mixed half-thickness override.                                                                               | Context-owned collider ID, private runtime pair/partition state. |
| `ColliderShapeDefinition`               | Data-only 3D authoring/import values for primitive, mesh, and compound part inputs.                                                                                                                     | Runtime body, context, collider ID, pairs, hierarchy, events.    |
| `ColliderShapeDefinition2D`             | Data-only 2D authoring/import values for circle, capsule, AABB, convex polygon, triangle convenience, and compound parts.                                                                               | Runtime body, context, collider ID, pairs, hierarchy, events.    |
| `PhysicsSettingsSaver`                  | Frame rate, collision matrix, ground mask, CCD settings, restitution threshold, retained partition cleanup, runtime mode, mixed 2D thickness, pooling.                                                           | Runtime service state.                                           |
| `Joint3D` / `Joint2D`                   | Mutable joint continuation state: enabled flag, type, frames/anchors, limits, motors, linked-collider policy.                                                                                           | Body link construction, service joint IDs, solver caches.        |
| `RagdollRuntime3D` / `RagdollRuntime2D` | Runtime activation state for existing handles.                                                                                                                                                          | Definitions, link bodies, colliders, joint ownership.            |
| `StaticSurface` / `StaticSurface2D`     | Versioned membership and typed member links through `IRecordable`.                                                                                                                                      | Collider construction, derived joins, contacts, spatial indexes. |
| `PhysicsLayer` / `PhysicsLayerMask`     | JSON/MemoryPack-friendly value fields.                                                                                                                                                                  | Chronicler graph identity.                                       |

Collider geometry can derive default COM/mass properties for new shells, but
populated snapshots restore body-owned COM state directly where that state is
authoritative.

Both body records retain the authored origin, rotation, linear and angular
motion, local COM offset and explicit override flag. Load these together.
Reapplying a public COM setter after load can change ownership and wake a
sleeping body. The next dynamic step advances the restored mass center
and recovers the origin from the rotated arm. Capture at a closed step
boundary. In-flight CCD segments are transient.

A successful `SolidBody.TryReconfigureCollider(...)` becomes ordinary
authoritative body/collider state: the published body root, local offset, and
primitive geometry are recorded by the existing serialization paths. The
operation itself, detached fit candidate, returned blocker, invalidated pairs,
and refreshed partition coordinates are not serialized. A blocked or invalid
attempt publishes nothing, so its serialized payload and authoritative replay
hash remain unchanged.

Set `PhysicsSettingsSaver.PoolingEnabled` from the source settings when
building the saver. An omitted or null value selects the enabled default.
Applying the saver replaces the settings, including a saved false value.

A joint owns its enabled flag (default true) and linked collision policy.
Loading updates the service counts and filters without waking endpoints.
The 3D default motor retains its zero target when all motor fields are zero.
A missing target with nonzero motor tuning uses identity.

A ragdoll record describes activation (default inactive). Its host-created
links must already be dynamic for active or kinematic for inactive. Both
saving and loading reject a mismatch. Loading keeps the bodies' sleep
state and each joint's enabled flag. Use the activation API for a live
role transition.

Retained contacts and pair-local warm-start impulses affect the next response
and contribute to the authoritative replay hash. They belong to the live
context. Populating body records clears the affected warm starts and joint
impulses, as described above. Loading a joint also clears its signed warm
impulses. These impulses contribute to both hash modes because rounding in
a coupled chain can change even the first resumed velocity. The extended
`GravitasReplayHashMode.AuthoritativeWithSolverCaches` adds diagnostic state
such as joint solve metrics and additional solver bookkeeping.

Warm impulses have stable slots per joint type. A limit appearing or
disappearing cannot move a motor impulse into another row. Inactive
slots clear after a solve. The slot values affect replay even when the
array length and hash section version stay the same. A load checks
[limit and motor compatibility](DIMENSIONS.md#joint-limits-and-drives)
before replacing the live joint configuration.

Retained manifold witnesses and witnesses in diagnostic cache sections are
hashed as the canonical `Origin`, `Rotation`, `LocalPoint`, and
`LocalDisplacement` components of their `ContactAnchor` or `ContactAnchor2D`
frame. A clipped or unavailable rotated offset or absolute world point is not
replay truth. Derived bounds and other rebuildable shape caches remain outside
the authoritative shape hash and are covered only by their dedicated cache
section.

Joint and ragdoll handles are valid serialization targets only while registered
with their owning constraint service. Endpoint teardown removes dependent joints
and any owning ragdoll before collider identity release; removed handles reject
save and load operations instead of applying state to a later pooled body or
collider lifetime. Context reset and disposal invalidate those handles by the
same rule.

## Static Surface Membership

The host creates
[surface handles](HOST_INTEGRATION.md#continuous-static-surfaces) through the
owning dimensional physics service and supplies Chronicler's typed links to
existing registered collider lifetimes. `RecordData(...)` records
`SurfaceSchemaVersion = 1`, the member count, and those links. Restore body and
collider state first, then populate the existing surface handle between fixed
steps. An empty handle can serve as the reconstruction target.

Loading resolves and validates the complete candidate membership before
publishing it. Missing, foreign, stale, duplicate, ineligible, or already-owned
members reject without replacing the previous declaration. Context reset,
disposal, and disposed handles cannot be restored into a new lifetime; create a
new handle and resolve links to the reconstructed colliders. Reactivation alone
does not restore lost membership.

Membership affects authoritative replay hashes through canonical live
registration identity, independently of input member order or recycled collider
IDs. Derived adjacency, surface geometry caches, and contact ownership caches
are rebuilt rather than recorded. A recorded declaration does not reconstruct
its collider geometry or host objects.

## Replay Workflow

For a scene with more objects than the single crate, restore dependencies in
this order.

1. Prepare the matching world, timeline and environment. Apply saved settings
   between steps before populating any objects.
2. Bind agents, transforms, bodies and colliders in stable order. Reconstruct
   compounds from `CompoundPartState` or `CompoundPartState2D` to keep part IDs.
3. Recreate the same attachment, joint and ragdoll graph and supply typed
   links to current lifetimes. Register articulations before restoring sleep.
4. Populate bodies and colliders, then joints, then ragdolls. Restore surface
   membership against the populated colliders.
5. Resume ordered commands only after the entire graph validates. After a
   failure, repopulate from a known good checkpoint or rebuild affected shells.

Match dynamic registrations **and retirement order** if subsequent commands
can spawn bodies. Dynamic IDs and peak counts contribute to the hash. The
free-slot stack does not. Reversing two retirements can leave equal hashes
until the next registration returns a different ID. Preserve joint and
ragdoll issuance history too. Resolve commands against the intended live
handles, never against another world's recycled collider slots.

For dynamic replay tests, compare authoritative body/collider values and
observable collision/query behavior at the checkpoint. Advance the matching
host-created shell and timeline with the same subsequent inputs. When loading
clears a cache that affects response, compare exact replay against a control
with equivalent live continuation state. Measure the recovery against the
uninterrupted warm run separately.

## Replay Hashes

`GravitasWorldContext.ComputeReplayHash()` is the preferred compact conformance
signal for checking replay and rollback continuation.

Apply ordered host commands before each fixed step, call `Simulate()` and then
`LateSimulate()` exactly once, and compute the frame hash after both phases
complete. `Simulate()` advances the clock, coroutines and simulate hooks;
`LateSimulate()` completes physics and late hooks. A late-only trace omits part
of the authoritative host lifecycle. Presentation phases may run between fixed
steps and must leave the authoritative hash unchanged.

Compare relevant host events and coroutine effects separately: a physics-state
hash does not include arbitrary host state.

Compare peers using identical initial state, settings, ordered commands and
replay-hash schema versions. Record OS/CPU architecture, runtime and dependency
versions separately from authoritative state so differences can be diagnosed
without changing the equality contract. Native execution provides evidence for
the workloads and platforms exercised; repeated agreement on one machine does
not establish agreement across all platforms.

Contexts with equivalent continuation state and ordered inputs should produce
the same per-frame `ChronicleHash` sequence after population. Equivalence
includes replay-relevant live state such as retained contacts and warm-start
impulses.

### What The Hash Covers

Each read assigns live collider ordinals in both dimensions before writing
references. A running child can therefore identify its suspended parent
without an earlier hash. Both constraint services contribute in every mode.
Only the native dimensions selected by the mode write their body, collider
and pair sections. Only `Mixed` writes cross-dimensional contacts. A native
service selected by the mode still contributes when its `SimulatePhysics`
flag is false.

A pure-mode hash cannot establish equality of all suspended motion. Keep
the suspended graph on each peer and compare again after resume. The
following rules apply to the sections included by the current mode.

- serialized continuation state is included.
- host-owned bindings are excluded.
- derived shape caches are excluded from the authoritative shape hash.
- live pair identity, retained contact state, and pair warm starts are included.
- active cross-frame CCD handoff state is included because it can affect the
  next fixed step.
- runtime collider IDs are context-local lookup and pair keys; replay hashes use
  canonical live registration order with dense replay ordinals for collider,
  hierarchy, pair and joint endpoint identity. Temporary bodyless collider
  slots do not identify live endpoints. Extended diagnostics can still
  reflect allocator history.
- joint IDs, ragdoll IDs, ordered link membership, owned joints and collision
  policies identify the graph and its suppression relationships. Joint warm
  impulses are authoritative even when solve metrics are excluded.
- additional solver cache state and diagnostic counters are included in
  `AuthoritativeWithSolverCaches` mode for RCA.

### Pair Ordering And Temporary Storage

Both hash modes write retained pairs in registration order. Native pairs
sort by the earlier endpoint and then the later one. Mixed pairs sort by
the 3D endpoint and then the 2D endpoint. Sorting preserves the original
contact orientation and ignores recycled collider IDs.

Each nonempty pair section rents a temporary array of eight-byte ordering
keys, one per retained pair. The pool rounds capacity up and can allocate
on first use, growth or after trimming. To measure a scheduled hash, include
representative contacts in rehearsal and check the whole tick at the intended
cadence. An empty world skips this rental.

### Hash Schema

Replay hashes use `Chronicler.Hashing.ChronicleHash` and Chronicler's
hash-writer mechanics. Gravitas owns the physics-specific inclusion policy and
deterministic ordering. The root `gravitas.replay` section is version 3. The
hash mode, 3D shape definition kind, mesh inertia policy, and material combine
policies each contribute one byte. Frame and late-phase stamps are signed 64-bit
values, and elapsed time is ordered whole seconds (`long`) then fractional
seconds (`uint`). Affected body, pair, manifold, and cache sections are
versioned independently for their widened stamps. The following versions apply independently of
the body transport schema.

| Section | Version | Continuation data |
|---|---|---|
| `body.3d` | 11 | Spatial motion, drag tuning, support policy and pending grounding capture |
| `body.2d` | 7 | Planar motion, drag tuning, support policy and pending grounding capture |
| `constraints.3d`, `constraints.2d` | 2 | Joint slots, next ragdoll ID, ordered links, ownership and policies |
| `joint.3d`, `joint.2d` | 2 | Canonical endpoint ordinals, joint configuration and signed warm impulses |
| `joint.3d.caches`, `joint.2d.caches` | 2 | Extended solve metrics and counters |

A pending or active 3D skip adds the independently versioned `body.3d.grounding-skip`
section, which records the pending duration or deadline. The `pair.mixed`
section is version 9 and records retained contact-geometry freshness without
hashing historical publication counters or poses. Hashes from older schema
versions are not comparable.

The `collider.3d.compound.identity` and `collider.2d.compound.identity`
sections use version 2. They include the last issued serial and each live
part's ID and authored descriptor in source order. An explicit part material
override affects prefix matching even when it equals the shape material,
so the hash distinguishes those two inputs.

Sparse transports that omit a default-valued `MotionType` deterministically
resolve it to `Dynamic`. Both body recorders validate `GroundMinNormalDot` in
`[0, 1]` before publishing loaded state and default missing values to one half.
2D restores gravity and support policy through backing state to preserve saved
sleep, then rebuilds its transient support ownership and probe timing.

## Transport Notes

Import `Chronicler.Serialization` for `JsonRecordSerializer`,
`MemoryPackRecordSerializer`, converters, and `SerializationPayloadEditor`.
Recording contracts and helpers remain in `Chronicler`; replay hash values and
writers use `Chronicler.Hashing`. Rebuild consuming assemblies together when
updating these imports. See the
[migration guide](https://github.com/mrdav30/Gravitas/blob/main/docs/MIGRATION.md#chronicler-v100)
for the payload-editor replacements and hash compatibility notes.

Standard `Release` builds include MemoryPack support through the standard
dependency chain. `ReleaseLean` defines `GRAVITAS_DISABLE_MEMORYPACK`, excludes
the direct MemoryPack package, and relies on shim attributes needed for the same
core API to compile without built-in MemoryPack support.

Both transports validate a restored `PhysicsLayer` before assigning it. An index
outside 0 through 31 throws `ArgumentOutOfRangeException`. During collider
population the previous layer survives a rejected index. Other fields read
earlier in the record may already have been applied. JSON uses `_index` under
the configured naming policy. Standard MemoryPack stores one signed 32-bit
index per layer, including elements of layer arrays. See the
[migration guide](https://github.com/mrdav30/Gravitas/blob/main/docs/MIGRATION.md#saved-collision-layers) for host-owned
nullable values and unmanaged aggregates.

When changing serialized fields, defaults, or load behavior:

- add or update save/populate tests under `tests/Gravitas.Tests/Serialization`.
- cover JSON and MemoryPack in standard builds.
- keep the same source compiling under `ReleaseLean`.
- run focused replay tests that serialize, restore into a fresh shell, and
  continue simulation.
- document whether the field is authoritative simulation state, host-owned
  binding, or runtime cache.

## Rules That Matter

- Do not turn Chronicler loading into a construct-from-data object factory.
- Do not serialize host bindings such as engine objects, renderers, or external
  transform object identity.
- Do not serialize context-local IDs as portable identity.
- Keep JSON and MemoryPack behavior aligned when both are supported.
- Treat presentation-only data and runtime caches as rebuildable.
- Add replay-continuation tests when state affects deterministic continuation.

## Source Map

- [3D body serialization](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/SolidBody.Serialization.cs)
- [2D body serialization](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/SolidBody2D.Serialization.cs)
- Collider recording and restore in [3D](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/3D/LSCollider.Serialization.cs) and [2D](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/2D/LSCollider2D.Serialization.cs)
- Compound membership and part IDs in [3D](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/Compound/CompoundPartState.cs) and [2D](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/Compound/CompoundPartState2D.cs)
- [Attachment overlap history](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/Attachments/ColliderAttachmentRecording.cs)
- [3D collider replay hashing](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/3D/LSCollider.ReplayHash.cs)
- [2D collider replay hashing](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Colliders/2D/LSCollider2D.ReplayHash.cs)
- [Settings saver](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Settings/PhysicsSettingsSaver.cs)
- [Replay ordering](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Determinism/ReplayOrderComparer.cs)
- [Replay hash service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Determinism/GravitasReplayHashService.cs)
- [Serialization tests](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Tests/Serialization)
- [Replay conformance tests](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Tests/Determinism)
