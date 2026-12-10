# Body-Relative Collider Attachments

**Status** — Phase 1 evaluation and Phase 2 implementation verified
2026-12-09. Circular overlap attachments are available for pure 2D bodies.
Solid attachments remain evidence-gated.

The body owns rigid-body motion and its solid collider. An overlap attachment
follows a body-local pose through turns, has its own filter, and identifies
which attachment caused an overlap event. Compound parts share their collider's
filters and events. Bodyless triggers have an independent host pose and lifetime.
[Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)
· [Bodyless geometry](../site/guides/HOST_INTEGRATION.md#bodyless-geometry)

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
  [Bodyless pose contract](../site/guides/HOST_INTEGRATION.md#explicit-body-pose-changes)
- After JSON restore into matching shells, both paths reproduced 32 frames of
  occupancy and chassis motion from empty and active checkpoints. The query
  restored the host’s previous hit set and preserved events. The cold trigger
  at the active checkpoint emitted two new enters on the first step where the
  uninterrupted world emitted only stays. Later events matched.
- Removing the chassis left the bodyless sensor active. Explicit sensor
  removal delivered both exits to the sensor and targets, and re-registering
  the sensor with its parent filter produced two fresh enters.

The rover is the first host use case for a body-owned overlap attachment. The
query is the reference for committed-pose overlap and target eligibility. The bodyless
trigger is the reference for registered event delivery and cost. It saved
around 2–5 µs per rover in the measured separated lanes. Phase 2 will measure
the attachment against both baselines.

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
- Expand to 3D or Mixed when a host workload warrants it.

[Host contract](../site/guides/HOST_INTEGRATION.md#body-relative-collider-attachments)
· [Checkpoint contract](../site/guides/SERIALIZATION.md#planar-collider-attachment-checkpoints)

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

## Phase 3 — Solid attachments if needed

A rigid limb grown during play or a module bolted to the rover may need
collision geometry that can be added and removed at runtime. Current compound
membership is authored at construction. Compare adding runtime compound
editing with separately identified attachments. Separate identity earns its
cost when the part needs its own filters or events. Articulating limbs use
separate bodies and joints.

For an adopted solid attachment, define mass and center-of-mass changes, overlap
admission, and atomic publication of geometry, partitions, and CCD state. Verify
that contacts from all solid parts resolve through the one body and that detach
retires the part's contacts deterministically. Coordinate publication with the
[registered-body reconfiguration contract](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body)
and its
[runtime-mode closeout](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md).
