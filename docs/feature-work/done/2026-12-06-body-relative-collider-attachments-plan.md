# Body-Relative Collider Attachments

**Status** — Completed 2026-12-10. Implementation, review, and closeout verified.
Circular attachments are implemented for pure 2D bodies and
spherical attachments for pure 3D bodies. Both use the same event lifecycle
and checkpoint logic.

The body owns rigid-body motion and its solid collider. An overlap attachment
follows a body-local pose through turns, has its own filter, and identifies
which attachment caused an overlap event. Compound parts share their collider's
filters and events. Bodyless triggers have an independent host pose and lifetime.
[Compound ownership](../../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)
· [Bodyless geometry](../../site/guides/HOST_INTEGRATION.md#bodyless-geometry)

Adding or removing solid parts on a registered compound is tracked in the
[Runtime Compound Editing plan](../2026-12-09-runtime-compound-editing-plan.md).

## Phase 1 — 2D rover comparison

### Workload

At 32 Hz, one or 16 rovers followed square routes in pure 2D. Each circular
chassis had radius 1/2 and followed corners `(-2,-2)`, `(2,-2)`, `(2,2)`,
`(-2,2)` in that order. Advance 1/2 unit per frame and yaw one quarter turn at
each corner. Lane `i` starts at route tick `3i`, with its origin at `(0,16i)`.
Each of the four outgoing edges has two target carts at its endpoint plus two
units in the direction of travel, offset sideways by ±3/4, and a decoy between
them. All targets and decoys had radius 1/4. Bodies had mass one and automatic
sleep was disabled. Gravity, air density, and damping were zero. The planar
grid used 2-unit cells and spanned `(-12,-12)` to `(12,16(n−1)+12)` in X/Z.

Each sensor was a radius-2 circle centered at chassis-local `(9/4,0)`. Layer 0
contained carts and chassis, layer 1 contained decoys, and layer 2 was the
trigger layer, with physical pairs enabled only against layer 0. The trigger
used `SetParent` to exclude its chassis. The query used a reusable result
buffer, a layer-0 mask, and explicit chassis exclusion. Query hit differencing
and trigger callbacks produced enter, stay, and exit events keyed by stable
host target IDs. An entry also produced a stay on the same frame in both paths.

The host published chassis pose before `Simulate` and `LateSimulate`. It used
the same committed center for trigger transform publication before the step
and `OverlapCircleAll` after it. The no-sensor control stepped the same scene
and issued the same chassis commands. The timed step included steering, pose
publication, both simulation phases, and host overlap processing.

### Results

In Release and ReleaseLean, each approach matched an integer circle-overlap
oracle for 128 frames per scale. Per-frame event sets, body poses, and
velocities agreed between approaches. One rover produced 32 enters, 128
stays, and 30 exits. Sixteen produced 524 enters, 2,048 stays, and 508 exits.
Repeated runs matched raw event order and context replay hashes within each
approach. The existing trigger, planar query, and planar serialization
regressions passed (229 Release and 197 ReleaseLean).

On Windows x64 (i7-9700K, one pinned core, .NET 10.0.11), each profile used
four process launches per scale. Each launch warmed all three scenes for 256
frames, then rotated scene order over 33 paired samples of 64 frames for one
rover or 32 frames for 16. The table gives ranges of launch medians of paired
full-step differences in µs per frame. Warm allocation was 0 B in every lane.
Taking each lane’s full-step median independently sometimes changed the
ranking. The paired differences compare the two lanes in the same batch.

| Profile | Rovers | Query over control | Trigger over control | Trigger savings vs. query |
| --- | ---: | ---: | ---: | ---: |
| Release | 1 | 41.9–43.0 | 38.9–40.1 | 2.5–3.5 |
| Release | 16 | 409.7–509.0 | 360.2–444.9 | 33.2–57.8 |
| ReleaseLean | 1 | 42.3–43.0 | 38.6–39.4 | 2.4–4.1 |
| ReleaseLean | 16 | 436.7–529.4 | 385.2–476.7 | 39.3–72.7 |

The runtime revision was `1ff49259` with local FixedMathSharp `6266656`,
SwiftCollections `6c5efc6`, GridForge `7aa6a3e`, and Chronicler `59569c4`.
Disposable sources and raw captures are under `artifacts/rover-attachments-phase1`.
Build `tests/Gravitas.Benchmarks` with `UseLocalLsfStack=true`, then build the
probe against that profile’s output and run `verify 1`, `verify 16`,
`lifecycle`, and `time <rover-count> <launch-ordinal>`.

### Behavior that guides the attachment design

- A post-step query saw a fresh isolated sleeping, kinematic, or static
  target. A moved bodyless trigger reported none of those three overlaps and
  did report the awake dynamic control.
- A linear impulse moved the rover 1/2 unit during the step. The committed-pose
  query saw two target hits on that frame. The trigger staged from the old pose
  emitted no entries. `SetParent` establishes collision exclusion. Pose
  publication remains a host responsibility.
  [Bodyless pose contract](../../site/guides/HOST_INTEGRATION.md#explicit-body-pose-changes)
- After JSON restore into matching shells, both paths reproduced 32 frames of
  occupancy and chassis motion from empty and active checkpoints. The query
  restored the host’s previous hit set and preserved events. The cold trigger
  at the active checkpoint emitted two new enters on the first step where the
  uninterrupted world emitted only stays. Later events matched.
- Removing the chassis left the bodyless sensor active. Explicit sensor
  removal delivered both exits to the sensor and targets, and re-registering
  the sensor with its parent filter produced two fresh enters.

The rover is the first host use case for a body-owned overlap attachment. The
query is the reference for committed-pose overlap and target eligibility. The
bodyless trigger is the reference for registered event delivery and cost. It
saved around 2–5 µs per rover in the measured separated lanes. Phase 2
measured the attachment against both baselines.

## Phase 2 — Body-relative 2D overlap attachments

`SolidBody2D.AttachCollider` creates a `BodyColliderAttachment2D` with a host
ID, a local offset, a radius, and an independent target mask. The first slice
uses a circular attachment in a pure 2D context. The rover is the workload
for checking geometry, event delivery, and full-step cost.

- The body owns motion, mass, and inertia. The attachment applies zero
  impulse, contributes zero mass, and excludes its owner collider.
- The attachment samples the committed body pose after the step publishes
  planar positions and partitions. The Phase 1 query provides the overlap
  oracle, including sleeping, kinematic, static, and bodyless targets.
- Attach, detach, and reconfigure operate at fixed-step boundaries. Teardown
  retires overlap state before returning callback failures. Restore resolves
  retained targets through typed links and continues with stay for an overlap
  that survives the checkpoint.

[Host contract](../../site/guides/HOST_INTEGRATION.md#body-relative-collider-attachments)
· [Checkpoint contract](../../site/guides/SERIALIZATION.md#collider-attachment-checkpoints)

### Phase 2 workload and timings

Repeat the Phase 1 scene with an attachment lane alongside the no-overlap,
query, and bodyless trigger lanes. Use the same local circle, filter, command
tape, and event checksums. The attachment matched the Phase 1 occupancy oracle
and event sets over 128 frames at both scales in both profiles. End-to-end tests
also cover integrated translation and yaw, post-contact pose correction, target
retirement, and resumed active overlaps through typed links.

On the same Windows x64 host and local stack revisions as Phase 1, each
profile used four pinned-core launches per scale. Each launch warmed all four
lanes for 1,024 frames, then rotated lane order across 33 paired samples, using
64 frames per sample for one rover and 32 for 16. The values are ranges of
launch medians of paired full-step differences, in µs per frame. Negative
values indicate time saved by the attachment. All lanes allocated 0 B after
warmup. The 16-rover Release comparison against the query varied across
launches, and tail timings varied across lanes.

| Profile | Rovers | Attachment over no overlap | Attachment vs. query | Attachment vs. bodyless trigger |
| --- | ---: | ---: | ---: | ---: |
| Release | 1 | 29.1–36.6 | −13.8 to −10.4 | −8.2 to −5.7 |
| Release | 16 | 71.3–109.6 | −36.6 to +5.7 | −23.2 to −10.4 |
| ReleaseLean | 1 | 30.2–34.4 | −16.4 to −11.4 | −13.3 to −8.0 |
| ReleaseLean | 16 | 73.9–108.7 | −53.3 to −35.0 | −30.2 to −21.9 |

The source baseline was `1ff49259` with the Phase 2 worktree changes. The
disposable probe and raw output are under `artifacts/body-relative-attachments-phase2`.
Build the probe against the matching profile output and run `verify 1`,
`verify 16`, and `time <rover-count> <launch-ordinal>`.

### Phase 2 verification

Release passed 8,840 tests and ReleaseLean passed 8,742, both with full
reported line, branch, and executable-method coverage. Each profile matched
all 63 existing replay frames from the issue 170 closeout. The repeated rover
probe matched attachment event order and replay hashes in both profiles.
DocFX built with warnings treated as errors.

## Phase 3 — Body-relative 3D overlap attachments

`SolidBody.AttachCollider` creates a `BodyColliderAttachment3D` in
`ThreeD` mode. It mirrors the planar API with a `Vector3d` local offset,
world-unit radius, target layer mask, and `LSCollider` event targets.
`Both` and `Mixed` need their own mode and target semantics before support
expands to them.

Native spatial targets include spheres, cuboids, capsules, cylinders, cones,
compounds, and meshes. Closed convex meshes contribute their volume.
Open and concave meshes contribute their authored triangle surfaces. A
compound contributes one event target under its registered root. The exact
finite cylinder and cone checks use new inclusive FixedMathSharp internals.
FixedMathSharp `1e1c8fa` supplies these predicates and is pinned by Gravitas
`8dbcaa74` in the develop build-and-test workflow.

### Implementation order

1. **Pin the planar contract.** Use `464b2bd1` as the compatibility and
   performance baseline. Keep the 2D public API, callback order, checkpoint
   keys, and replay hash sequence. Keep existing no-attachment saves and
   replay fixtures compatible in both dimensions.
2. **Share the attachment lifecycle.** Move registration ordering, overlap
   diffing, teardown, and callback failure handling out of the planar
   implementation into shared internals used by both dimensions. Prepare all
   samples, publish all overlap histories, then dispatch in owner registration,
   attachment ID, and target registration order. Preserve enter followed by
   stay on a new overlap, immediate exits on unregister or detach, and silent
   retirement on reset or disposal. Use typed target lifetimes and share the
   checkpoint mechanics where the formats agree. Leave pose math, shape
   tests, query buffers, and collider types with their dimensional owners.
   Review the extracted slice once both callers use it, before adding more
   shapes or runtime modes.
3. **Implement and verify the 3D overlap path.** Derive the center from the
   committed body position and quaternion. Use native 3D partitions and exact
   shape classification. Visit active dynamic, sleeping, kinematic, static,
   and bodyless geometry through the attachment mask, and exclude the owner
   collider. The existing projected-circle query discards Y. The internal
   static sphere helper only visits static-style targets and tests distance
   to a surface, which can miss a small sphere fully contained in a solid.
   Reuse the applicable candidate and shape routines and prove filled-solid
   containment separately. Freeze the supported target-shape list before
   publishing the API. Check compounds and mesh modes explicitly so a
   surface-only target follows its declared geometry semantics.
4. **Wire the committed-pose step and checkpoints.** Sample after native
   collision position and partition publication, through both
   `GravitasWorldContext.LateSimulate` and the direct dimensional service
   entry point. Apply the existing fixed-step mutation boundaries and guard
   registration, step, and restore reentry during attachment callbacks. Restore
   into host-created attachment handles with matching IDs and typed target
   links. Rebuild overlap history with destination registrations and hash it
   using canonical replay ordinals. An overlap retained at the checkpoint
   resumes with stay even after collider slot reuse.

### Acceptance checks

- In 3D, rotate a nonzero local offset about more than one axis and verify a
  contact or CCD correction changes the overlap on that same step. Use
  targets separated only along Y, exact touches, containment, and geometry
  just outside the sphere to distinguish a true spatial overlap. Verify no
  impulse or mass-property change and an independent target layer mask.
- Exercise matching lifecycle cases in both dimensions, including multiple
  owners and attachments, filter changes, owner and target removal, slot
  reuse, callback failures, and restore during an active overlap. Check mode
  changes with live attachments and keep old checkpoint fixtures readable.
- Measure full fixed steps with one and 16 owners in 3D against matched
  no-attachment, overlap-query, and bodyless-trigger controls. Compare
  equivalent occupancy and event sets before timing. Repeat the planar
  workload against `464b2bd1` to catch costs introduced by sharing the code.
  Record paired deltas and allocation in Release and ReleaseLean, including
  a no-attachment control. Keep steady-state allocation at 0 B in the matched
  workloads and resolve any repeatable regression before closeout.
- Pass both build, test, and full coverage profiles. Compare the existing
  replay fixtures and run an attachment replay with a restored continuation.

### Phase 3 workload and checkpoint evidence

The 3D rover repeats the planar square path in X/Z at 32 Hz, with sphere
targets at different heights. Each rover has a body plus eight eligible
and four layer-excluded moving targets. The attachment is a radius-2 sphere
offset 2.25 world units from the chassis. The attachment and host query sample
the committed pose. The bodyless trigger uses the same commanded pose and
native collision events. All four lanes use the same fixed-step inputs.
An independent fixed-point sphere-distance oracle matched the 128-frame
occupancy and event sets. The one-rover scene produced 32 enters, 128 stays,
and 30 exits. The 16-rover scene produced 524 enters, 2,048 stays, and 508
exits. Each event lane reproduced its own callback order and replay hashes.

On Windows x64 with .NET SDK 10.0.400 and an i7-9700K, the probe warmed each
lane for 1,024 fixed steps, then measured 33 paired batches of 64 steps for one
rover and 32 steps for 16. It pinned the process to one core, rotated lane
order, and repeated each profile in three processes. The table shows the
median of the three paired medians in µs per fixed step. Negative deltas mean
the attachment completed sooner. Each warmed lane used 0 B of managed
allocation on the measured thread.

| Profile | Rovers | Attachment over no overlap | Attachment vs. query | Attachment vs. bodyless trigger |
| --- | ---: | ---: | ---: | ---: |
| Release | 1 | +27.9 µs | −5.3 µs | −112.7 µs |
| Release | 16 | +96.1 µs | −39.4 µs | −413.0 µs |
| ReleaseLean | 1 | +32.1 µs | +3.0 µs | −126.9 µs |
| ReleaseLean | 16 | +116.7 µs | −1.6 µs | −361.0 µs |

The bodyless trigger comparison favored the attachment in every launch.
The query comparison was closer and varied by build and launch. These
timings cover spherical targets in the rover scene.

The planar rerun used the same probe for `464b2bd1` and Phase 3, alternating
the runtime launch order. The deltas below are Phase 3 minus Phase 2.
The attachment-over-control column subtracts the paired no-overlap cost
within each runtime before comparing revisions.

| Profile | Rovers | No-overlap step | Attachment step | Attachment over control |
| --- | ---: | ---: | ---: | ---: |
| Release | 1 | +2.6 µs | +2.0 µs | −1.5 µs |
| Release | 16 | −1.8 µs | −10.2 µs | −8.7 µs |
| ReleaseLean | 1 | +2.7 µs | +0.4 µs | −1.2 µs |
| ReleaseLean | 16 | −17.0 µs | −24.0 µs | −2.8 µs |

The planar differences were within launch variability, with 0 B of warmed
allocation and identical occupancy and event checksums. The probe sources
and raw timings are under `artifacts/body-relative-attachments-phase3`.

The 2D compatibility probe saved two attached handles with three linked
targets, one of which still owed an exit. The Phase 2 and Phase 3 builds
produced byte-identical JSON in Release and ReleaseLean and byte-identical
MemoryPack in Release. Each restored the other's payload with a different
destination target slot and matched the checkpoint hash, four continuation
hashes, and ordered callbacks.

The eight existing replay fixtures matched all 63 frames against Phase 2
and the checked-in expectations in each profile. The 3D checkpoint tests
exercise typed overlap links, slot reuse, and continuation through the
public step entry point.

Gravitas passed 8,868 Release tests and 8,769 ReleaseLean tests with full
reported line, branch, and executable-method coverage in both profiles.
FixedMathSharp passed 7,522 Release and 7,500 ReleaseLean core tests with
full coverage in both profiles, plus 49 Chronicler tests per profile.
Validation used the coordinated local stack, with Gravitas at `ca4e51b9`
and FixedMathSharp at `6266656` plus the Phase 3 working-tree changes.
DocFX built with warnings treated as errors.

## Phase 4 — Review and closeout

Review covered the initial scope and link updates (`1602a945`, `13e48cbb`,
`1d944ed0`), the native 2D feature and rover evidence (`464b2bd1`), the split
of runtime compound editing (`ca4e51b9`), and native 3D and shared state
(`8dbcaa74`). Independent reviews traced lifecycle, native geometry, and
checkpoint/replay behavior, including FixedMathSharp `1e1c8fa`.

- Direct 3D body integration, native collider simulation, and native
  collision-service resets now reject calls during attachment callbacks.
  Regressions exercised the public entry points in both dimensions.
- When a later attachment's world center overflows, cleanup now discards
  earlier pending samples before propagating the exception. The last
  committed centers and overlaps remain intact. A subsequent valid step
  samples and publishes normally.
- A native contact or trigger exit exception can interrupt collider
  teardown. The same failure reproduced before attachments existed.
  [GRV-Issue-171](../issue-tracker.md#grv-issue-171) tracks the native
  teardown fix.

The closeout passed 8,871 Release tests and 8,772 ReleaseLean tests with
full reported line, branch, and executable-method coverage. Each profile
matched all 63 existing replay frames against Phase 3 and the checked-in
expectations. The 3D rover replay reproduced the overlap sets, callback
order, and body motion at both scene sizes. The planar cross-version probe
still matched JSON, Release MemoryPack, replay hashes, and restored callback
order. DocFX built with warnings treated as errors.

The representative rover measurements remain the basis for the performance
decision. The existing mesh kernels can build contact data that attachment
queries discard. A mesh-heavy host trace would establish whether dedicated
boolean overlap predicates are worth adding. The phase timings cover
spherical targets.

The develop workflow pins the attachment-aware FixedMathSharp source.
The [hosted matrix for `8dbcaa74`](https://github.com/mrdav30/Gravitas/actions/runs/48477941323)
passed on Linux and Windows, x64 and ARM64, in both profiles.
Package-based Gravitas builds still require a FixedMathSharp release with
that implementation and updated Standard and Lean package references. Solid
compound membership changes stay with the separate runtime compound plan.
