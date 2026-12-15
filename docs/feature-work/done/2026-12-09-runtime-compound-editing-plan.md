# Runtime Compound Editing

**Status** — Completed 2026-12-14. Native 3D, native 2D, `Both` and `Mixed`
compound editing are implemented and verified. The phase notes below retain
their historical scope, including the retired prototype and superseded APIs.
See the [closeout review](#closeout-review) for the final results.

A body can grow or lose a rigid solid part during play while keeping the same
registered compound collider. Compound parts share body response, layer
filtering, and collider-level events.
[Compound ownership](../../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)

For the current API, see [editing in 3D](../../site/guides/HOST_INTEGRATION.md#editing-a-registered-3d-compound),
[editing in 2D](../../site/guides/HOST_INTEGRATION.md#editing-a-registered-2d-compound),
[Mixed clearance](../../site/guides/HOST_INTEGRATION.md#editing-compounds-in-mixed-worlds)
and [membership checkpoints](../../site/guides/SERIALIZATION.md#compound-part-checkpoints).

## Phase 1 — Native 3D feasibility

Start with a registered `LSCompoundCollider` containing one capsule part. Add
an offset spherical part at a fixed-step boundary, let it make contact, then
remove it. Preserve the body and compound collider identities.

1. **Prepare and publish the edit.** Stage the candidate parts, bounds, center
   of mass, inertia, and external clearance before committing. Use the existing
   compound mass distribution with the same authored total mass for the
   prototype. Reuse the publication and blocker semantics from
   [registered-body reconfiguration](../../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body).
   A blocked edit leaves the body unchanged. An accepted edit publishes
   geometry and mass properties together, refreshes partitions and CCD data,
   and retires affected contact state before reporting callback failures.
2. **Prove one add/remove cycle.** Compare against an equivalent compound
   authored with both parts. Check a part-first hit, a fast approach that
   requires the new part in CCD, removal during contact, and checkpoint
   continuation. Append and remove the added part so the original part's
   source-order ID stays stable. Decide surviving-part identity before
   allowing arbitrary removal or reordering.
3. **Measure and decide.** Measure publication, the first following step, and
   the warmed two-part step. Use the authored two-part compound and an unedited
   one-part compound as controls. Record the prototype's live-motion and
   total-mass policy for the production design.
4. **Review and harden Phase 1.** Review the complete Phase 1 diff and commits
   against the pre-feature baseline. Check clearance and rollback, retained
   part identity, mass and motion policy, callback reentrancy, and checkpoint
   continuation. Trace runtime entry points to their callers. Capture the cost
   of rebuilding retained parts, identify which work can be removed from the
   production transaction, and verify the production tree after removing
   the experiment.

### Prototype contract at `ee4191f3`

The prototype appended a sphere or removed the trailing sphere between fixed
steps on a registered body with committed pose and scale. Append checked the
new sphere against eligible registered colliders with exact native clearance.
Removal could proceed while that sphere was touching another collider.

An accepted edit kept the body, root collider, total mass, root pose, and
linear and angular velocities. It recomputed the automatic center of mass
and inertia, retained an explicit center of mass, and woke the body. An
inertia change could change angular momentum under this policy. Pair
retirement ran for the entire collider because mass properties affect every
contact. Exits observed the committed geometry and partitions. The
notification error was reported separately from acceptance.

For checkpoint continuation, the host saves the current ordered part
descriptors alongside the body record and constructs the matching compound
before populating it. [Restore order](../../site/guides/SERIALIZATION.md#replay-workflow)

### Initial prototype measurements

The Windows x64 probe ran at 60 Hz on one i7-9700K core with .NET 10.0.16.
A capsule touched one cuboid support. The offset sphere touched a second
support in the edited and authored two-part worlds. Fresh worlds isolated
publication and the first complete step. Three default-runtime launches used
24 warmups, 65 samples, and 32 complete steps per warmed sample.

| Operation | Launch median range | Allocated bytes per operation |
| --- | ---: | ---: |
| Append sphere | 89–93 µs | 25,040 |
| Remove sphere during contact | 66–70 µs | 4,632 |
| First step, edited two parts | 206–224 µs | 9,648 |
| First step, authored two parts | 198–213 µs | 9,648 |
| First step, authored one part | 131–137 µs | 5,832 |
| Warm step, edited two parts | 342–367 µs | 0 |
| Warm step, authored two parts | 279–319 µs | 0 |
| Warm step, authored one part | 177–190 µs | 0 |

Edited and authored two-part worlds matched pose, velocities, mass properties,
and contact counts in the probe. The fresh-world comparison showed an edited
warm-step gap. A follow-up warmed both worlds for 2,048 steps and alternated
65 paired batches of 64 steps. With tiered compilation disabled and creation
order varied, paired edited-minus-authored medians ranged from −2.5 to +2.5 µs.
Two separately authored two-part worlds differed by +3.0 and +10.7 µs in the
same protocol. The follow-up did not isolate a sustained edit-specific
slowdown. All warmed samples allocated 0 bytes. The edit allocations remain
a cost of the prototype and matter if a host starts editing frequently.

### Initial prototype verification

The prototype passed the authored compound comparison, blocked rollback,
exact touching, CCD, contact removal and callback failure, and surviving
convex-mesh checks. Checkpoint continuation matched with host-authored part
descriptors over JSON and Standard MemoryPack, including after part removal.
Release and ReleaseLean passed 8,906 and 8,806 tests with full reported line,
branch, and executable-method coverage. Both matched the 63 shared replay
frames from the pre-edit captures and checked-in fixtures. DocFX built with
warnings treated as errors. The recorded tests are
`SolidBodyCompoundEditingTests` and `RuntimeCompoundEditingCheckpointTests`
in `ee4191f3`.

### Phase 1 closeout review

Both internal mutation entry points served the experiment. Their implementation
and behavior tests are preserved in `ee4191f3`. The current runtime tree
continues to author compound membership at construction until Phase 2.

The detached candidate rematerialized every retained child, including convex
mesh storage, before checking the new sphere for a blocker. A blocked
append only needs the proposed geometry and the existing root's clearance
policy. Preserving retained child geometry also avoids unnecessary mesh
buffer publication on accepted edits. Use the authored controls and a
mesh-backed case to check both changes in Phase 2.

The review probe retried the same blocked sphere append against a bodyless
sphere concentric with the proposed part. On Windows x64 with .NET 10.0.16
and tiered compilation disabled, each of three launches used one i7-9700K
core, 24 warmups, and 65 recorded attempts. The retained one-part capsule
cost 20.7–21.0 µs and 6,120 B per attempt. Substituting a retained unit
convex cube with 12 triangles raised that to 155.2–164.6 µs and 29,144 B.
Every attempt returned the expected blocker and left membership unchanged.
Use this blocked workload as a Phase 2 staging baseline.

After removing the prototype, runtime source and tests matched `082d379a`,
the pre-prototype revision. Release and ReleaseLean passed 8,894 and 8,795
tests with full reported line, branch, and executable-method coverage.
Both matched the 63 shared replay frames against the pre-edit captures and
checked-in fixtures.

## Phase 2 — Host-facing native 3D implementation

Use a registered rover chassis with an optional solid bumper as the first
host workflow. Publish one supported membership transaction that can install
the bumper, report clearance blockers, and remove it after a hit. Start with
an append and trailing removal while preserving at least one retained part.
Document which shape kinds are admitted and how the host distinguishes an
unchanged request, a blocked request, a committed edit, and a callback error.

1. **Set the contract.** Decide the total-mass and live-motion policy before
   exposing the operation. Specify the preserved part IDs, tail slot reuse,
   how to reread the part list after an edit, and the host's responsibility
   for saving the active ordered descriptors at a checkpoint.
2. **Implement and verify the host workflow.** Keep clearance exact and
   validate the candidate before changing live state. Reuse existing
   publication and notification behavior. Cover blocked rollback, queries,
   CCD, removal during contact, reentrant callbacks, and restored continuation
   through the same operation a host calls.
3. **Review and measure before parity.** Check that a blocked append avoids
   rebuilding retained parts and that an accepted edit preserves unchanged
   mesh geometry. Compare append, removal, first-step, and warmed costs to
   the Phase 1 and authored controls. Review the complete 3D diff for dead
   paths, allocations, and lifetime hazards. Rerun Release and ReleaseLean
   tests, coverage, and replay.

### Initial sphere-append implementation

`SolidBody.TryReconfigureCompoundParts` takes the desired ordered parts.
The caller can submit the current list, append one sphere, or remove one
trailing part. All retained descriptors must agree, including transform and
material overrides. The body and collider keep their registration. Retained
parts keep their source-order IDs and committed geometry. A later append can
reuse a removed tail slot.

Phase 2 keeps the prototype's total-mass and live-motion policy. An accepted
edit preserves pose, linear and angular velocities, total mass, and any
explicit center of mass. It derives automatic center of mass and inertia
from the proposed membership before publishing. Angular momentum can
change with inertia. The edit wakes the body and retires old contacts
after updating native partitions and CCD data.

Append prepares only the proposed sphere before exact clearance. After
clearance succeeds, the edit borrows the retained parts' committed shapes
to stage bounds and mass properties. This preserves retained convex meshes
and their BVHs. Checkpoint restore uses the host's saved ordered descriptors.
[Rover example](../../site/guides/HOST_INTEGRATION.md#editing-a-registered-3d-compound)

### Initial sphere-append measurements

The public API repeated the Phase 1 blocked tests on Windows x64 with
.NET 10.0.16, one i7-9700K core, tiered compilation disabled, 24 warmups,
and 65 attempts per launch. All three launches measured a 2.9 µs median
and 1,336 B per blocked append with either retained shape. The expected
blocker and original membership matched in every attempt.

| Retained part | Phase 1 blocked median | Phase 2 blocked median | Allocated bytes, Phase 1 → Phase 2 |
| --- | ---: | ---: | ---: |
| Capsule | 20.7–21.0 µs | 2.9 µs | 6,120 → 1,336 |
| Convex cube, 12 triangles | 155.2–164.6 µs | 2.9 µs | 29,144 → 1,336 |

The 60 Hz rover control again used two bodyless cuboid supports, three
launches, 24 warmups, and 65 samples. Caller-authored arrays were prepared
outside the timed calls. Median append was 78–80 µs and 23,184 B. Removal
during contact was 56–58 µs and 2,992 B. The first following step took
200–205 µs after editing and 200–202 µs in the equivalent authored
two-part world. Both allocated 9,648 B. The one-part control took
135–139 µs and allocated 5,832 B.

The edited and authored two-part worlds agreed on pose, velocities,
mass properties, and contact counts. All warmed steps allocated 0 B.
The short samples had edited and authored median ranges of 223–266 µs
and 240–284 µs respectively, with variable tails. After 2,048 warmup
steps, alternating 65 pairs of 64 steps with tiered compilation disabled
gave paired edited-minus-authored medians of −2.1 to +5.6 µs. Reversing
world creation order changed the sign. Authored-versus-authored controls
ranged from −2.3 to +4.6 µs. These runs did not isolate a sustained
edit-specific slowdown.

### Initial sphere-append verification

The public transaction passed 16 focused Release cases, including unchanged
and blocked state, composed reach validation, transformed clearance,
retained mesh and BVH identity, CCD, removal during contact, nested edits,
and checkpoint continuation through JSON and Standard MemoryPack.
Independent review covered the transaction and its lifetime boundaries.
Release and ReleaseLean passed 8,910 and 8,810 tests with full reported
line, branch, and executable-method coverage. Both matched the 63 shared
replay frames. DocFX built with warnings treated as errors.

### Phase 2 Part 1 — Direct edits and expanded clearance

Hosts append one authored part with `TryAddCompoundPart` and remove one
current slot with `TryRemoveCompoundPartAt`. Both use the existing exact
transaction for publication, mass properties, and contact retirement.
`TryReconfigureCompoundParts` remains available for a complete desired
list with the same ordered-prefix rules. An append preserves the current
indices. Indexed removal preserves survivor order and compacts later slots,
so a part index describes a current slot and can be reused. Continue storing
the active ordered authored descriptors for checkpoint reconstruction.

Reuse the existing strict sphere, capsule, and cylinder tests in either
pair order. Cuboid and mesh pairs use exact separating-axis overlap before
contact rounding. Closed convex meshes represent solids, and open or concave
meshes use their finite triangles. Either path blocks positive penetration
and admits exact touching. Prepared appends still classify only the
introduced part, and retained child and BVH objects survive accepted edits.

The reentrancy regression reproduced a stale warm start on a later pair
during the first contact exit. Membership edits now clear existing contact
warm starts with the mass-dependent joint and CCD state before delivering
callbacks. Compaction tests also rebuild the contact namespace for a part
that shifts slots, and checkpoint tests continue through the direct APIs.

#### Part 1 timing controls

On the same pinned Windows x64 core and .NET 10.0.16, the direct blocked
sphere request still measured 2.9 µs median and 1,336 B with either a
retained capsule or convex cube. A separate blocked unit cuboid against a
concentric unit cuboid rotated by π/7 measured 91.7–92.6 µs and 1,480 B.
Each workload used three launches with tiered compilation disabled,
24 warmups, and 65 recorded attempts.

The three 60 Hz rover launches measured 67.5–72.1 µs and 23,184 B for
direct append, and 51.6–56.2 µs and 2,992 B for removal during contact.
First edited steps measured 183.9–193.6 µs against 176.1–195.7 µs for
authored equivalents. Both allocated 9,648 B and agreed on the recorded
pose, velocity, mass properties, and contacts. Warmed steps allocated 0 B.
After 2,048 warmup steps, paired warm medians differed by +2.5 and +3.4 µs
across creation orders, with +3.2 µs in the authored-versus-authored control.
This workload did not isolate an edit-specific steady-step cost.

#### Part 1 verification

The 195 focused tests passed. Release and ReleaseLean passed 8,937 and
8,837 tests with full reported line, branch, and executable-method coverage.
Both matched all 63 shared replay frames. The independent review's retained
warm-start finding was reproduced and fixed. DocFX built with warnings
treated as errors.

### Phase 2 Part 2 — Complete exact cone clearance

Native 3D append now classifies cones against cuboids, closed convex meshes,
open convex and concave triangle surfaces, and other cones. The existing
sphere, capsule, and cylinder predicates still handle their cone counterparts.
An eligible registered collider is reported as the blocker on positive
penetration. Exact touching is accepted through the normal edit transaction.

FixedMathSharp classifies triangle entry into the open cone from the clipped
edge quadratics and a finite test of the triangle's plane section. Cuboids
reuse the triangle predicate on their faces. Gravitas traverses mesh candidates
in their committed geometry frame and checks containment for closed convex
meshes. Parallel cone pairs compare the maximum sum of radii over their shared
open axial interval. Skew pairs test cap entry and partition the lateral
generator parameter by exact polynomial signs. Clearance runs before solver
contact rounding and before the append publishes geometry or mass properties.

#### Part 2 timing controls

A host probe measured `TryAddCompoundPart` on a registered rover with one
retained capsule, one appended cone, and one eligible obstacle. On Windows
x64 with an i7-9700K and .NET 10.0.16, three launches per variant ran in
interleaved order with tiered compilation disabled, 40 warmups, and 101
attempts per launch. Each accepted edit was removed outside the measured
interval. The skew cones had perpendicular axes, height 5/4, radius 3/4,
and exact side contact at a center separation of 15/16. Moving one raw unit
on either side exercised penetration and separation within overlapping bounds.

| Skew append result | Initial exact kernel | Reduced kernel | Initial → reduced allocation |
| --- | ---: | ---: | ---: |
| Blocked at one-raw penetration | 439–444 µs | 397–405 µs | 33,336 B → 20,496 B |
| Applied at exact touch | 736–744 µs | 432–445 µs | 123,496 B → 13,704 B |
| Applied at one-raw separation | 750–753 µs | 528–550 µs | 128,056 B → 71,624 B |

Blocked sphere, cuboid, open triangle, and parallel-cone controls in the
reduced build measured about 8, 54–57, 16–17, and 8–12 µs respectively, each at
1,408 B per request. The skew cost is paid during an explicit append with
an eligible cone blocker candidate.

#### Part 2 verification

The coordinated local source runs passed 7,578 FixedMathSharp and 8,949
Gravitas tests in Release, and 7,556 FixedMathSharp and 8,848 Gravitas tests in
ReleaseLean. Both repositories passed the full line, branch, and executable
method coverage gates in both configurations. Focused Gravitas runs against
the final FixedMathSharp kernel matched all shared replay fixtures and
continued edited cone compounds through checkpoint restore. The local
`netstandard2.1` build and DocFX passed with zero warnings. The independent
geometry review checked the cap and apex reduction and exact event width. The
reduced skew predicate agreed with the version that evaluates the clipped
endpoints on 1,200 varied pairs in both orders.

Update the Gravitas CI dependency pin after the FixedMathSharp commit lands,
then validate against the released package before releasing Gravitas.

#### Part 2 skew clearance follow-up

For equal-slope skew cones, an exact separating-plane certificate can resolve
touching and separation from the apex projections before the cap and lateral
tests. Equal slopes also cover uniformly scaled copies. The general kernel
uses both cap tests and scans the second cone's lateral boundary. If the
first center is outside the second cone's interior, a segment from that
center to any shared interior point crosses the second boundary inside the
first cone.

The chart scan now stays inside the interval used to certify constant
Bernstein signs. The prior kernel falsely blocked a skew rim touching the
other cone's base plane when it combined signs from opposite sides of a chart
endpoint. The regression checks touching, separation, and penetration in
both kernel argument orders and checks blocked rollback followed by an
accepted touch through the registered append API. The classifier also
matched the committed kernel on 4,800 additional seeded pairs, including
3,600 equal-slope pairs, in both argument orders.

The same host probe compared FixedMathSharp `16e3d49` with the follow-up in
three interleaved launches per variant at 40 warmups and 101 attempts per
launch. The unequal-slope control reduced the obstacle radius by one raw
unit at the equal-slope one-raw gap placement. All values are ranges of
per-launch medians.

| Skew append result | Committed kernel | Follow-up | Allocation before → after |
| --- | ---: | ---: | ---: |
| Equal slopes, exact touch | 424–460 µs | 62–63 µs | 13,704 B → 4,336 B |
| Equal slopes, one-raw gap | 531–555 µs | 66–67 µs | 71,624 B → 4,336 B |
| Unequal-slope gap | 566–586 µs | 471–479 µs | 76,984 B → 37,704 B |
| Equal slopes, one-raw penetration | 394–413 µs | 390–407 µs | 20,496 B → 20,496 B |

The equal-slope touch and gap measured the same allocation as the accepted
cone–cuboid edit. The skew penetration timing ranges overlap.

The local source graph passed 7,587 FixedMathSharp and 8,950 Gravitas tests
in Release, and 7,565 FixedMathSharp and 8,849 Gravitas tests in ReleaseLean.
Both configurations passed the full line, branch, and executable-method
coverage gates and matched the shared replay fixtures. The local
`netstandard2.1` build passed. Update the Gravitas CI source pin after the
FixedMathSharp follow-up lands.

### Phase 2 Part 3 — Stable part IDs

Give each part a `CompoundPartId` scoped to its logical compound. A host can
store a bumper's ID when it installs the part and later remove it even if
earlier parts have been removed. Use the host's persistent compound or body
key together with the part ID in commands and saved gameplay state. Two
compounds can issue the same numeric ID, so resolve the owner before looking
up the part. Identical authored descriptors can have distinct IDs.

#### Host API

Native 3D uses these additions to `LSCompoundCollider` and `SolidBody`.
`CompoundPartId` is a typed value with `default` reserved for no part. Its
serial can be saved alongside the persistent owner key.

```csharp
CompoundPartId GetPartIdAt(int index);
bool TryGetPartIndex(CompoundPartId partId, out int index);

CompoundPartEditResult TryAddCompoundPart(CompoundColliderPart part);
CompoundPartEditResult TryRemoveCompoundPart(CompoundPartId partId);
CompoundPartEditResult TryRemoveCompoundPartAt(int index);
```

- Use `Parts` to inspect the current authored order and `GetPartIdAt` to retain
  an authored part's identity. An out-of-range index throws. `TryGetPartIndex`
  returns `false` and `-1` for an absent ID. Reacquire spans and indices after
  a membership edit.
- The named edit result carries `Status`, `PartId`, `Blocker`, and
  `NotificationFailure`. An applied append returns its issued ID, even if an
  exit callback removes it before the call returns. On a blocked append,
  `PartId` is the default ID and `Blocker` identifies the registered collider.
- Both removal methods report `Applied` and the removed ID when the edit
  commits. A missing ID, an out-of-range index, or a request to remove the
  last live part reports `Unchanged`. Use the index for an immediate edit and
  the ID for commands that may run after slots have compacted. Both methods
  throw outside the supported lifecycle.
- The ordered-list API keeps its existing prefix rules. Every append and
  removal path updates identity through the same transaction. Contacts and
  queries continue to report the root collider. A host can remove a part it
  already knows by ID, while identifying which part a hit struck would need
  additional result data.

#### Compaction and publication

Store an ordered array of IDs alongside the existing dense descriptors and
child colliders. Assign authored parts `1` through `PartCount` in source
order, then assign each committed append the next checked `ulong` after the
last issued ID. On exhaustion, fail before publication. Survivors keep their
IDs when removal shifts slots. The IDs stay in ascending order, so lookup
can use binary search. A removed ID stays retired along the current timeline.
Registration and deactivation of the same logical compound preserve its
membership and allocator state.

Stage IDs and the last issued ID with candidate membership. Failed, blocked,
and unchanged requests leave both intact. Publish them with geometry and mass
properties before contact-exit callbacks. Keep slot-based contact feature
numbering and traversal order. Use existing retirement and cache invalidation
when a surviving part moves to another slot.

SwiftCollections v8 renamed `SwiftBucket<T>` to `SwiftSlotMap<T>`. It can keep
a sparse slot in place, but a later insert can reuse that slot. `SwiftTicketMap<T>`
adds a generation and persists slot-allocation history. Either layout would
still need to preserve the compound's dense source order. Start with ordered
IDs and binary search. Measure identity lookup and edit allocation at realistic
part counts before adding a separate index.

#### Checkpoint and replay

Have the compound capture an owned, versioned membership snapshot containing
each `(ID, descriptor)` in current order and the last issued ID. The host
saves that snapshot alongside the body record under the same persistent owner
key. `CapturePartState()` returns the snapshot as a Chronicler record.
`LSCompoundCollider.FromPartState(state)` validates the
version, descriptors, nonempty membership, strictly increasing positive IDs,
and IDs bounded by the last issued ID, then builds a detached compound.
Reconstruct before populating body state, following the existing
[restore order](../../site/guides/SERIALIZATION.md#replay-workflow).

For example, from `[1, 2, 3]`, removing `2` shifts `3` to index `1`. Remove `3`
as well and save `[1]` with last issued ID `3`. After restore, ID `3` still
misses and the next append returns `4`. A legacy descriptor-only checkpoint
starts an ID history in source order. Restoring a checkpoint with IDs restores
its allocator state so replayed commands receive the same IDs. The host must
discard commands from the abandoned future when rolling back, since a serial
issued after the checkpoint can be issued again during replay.

Include ordered IDs and the last issued ID in the versioned authoritative
replay hash. Verify both JSON and Standard MemoryPack restore, including a
removed highest ID and a fresh append. Check that identical live geometry with
different live IDs or allocator state yields different hashes. Cover authored
duplicates, middle-slot compaction, stale removals, blocked and unchanged
requests, allocator exhaustion, and reentrant exits. Compare contact and CCD results
for equivalent geometry, and confirm that steady steps and queries gain no
per-part lookup or allocation. Finish both this contract and exact cone
clearance before 2D parity.

#### Part 3 timing controls

The host probe used a registered native 3D compound with 1, 8, or 32 retained
spheres. Each iteration appended the middle part's descriptor and removed
that middle slot to preserve the geometry while exercising compaction. On
Windows x64 with .NET 10.0.16 and tiered compilation disabled, three interleaved
launches per build used 64 warmups and 101 timed attempts per part count. The
step probe used 256 warmups and 101 timed steps after the edits.

| Retained parts | Append allocation before → after | Indexed removal allocation before → after | Warmed step allocation |
| --- | ---: | ---: | ---: |
| 1 | 4,264 B → 4,320 B | 2,544 B → 2,592 B | 0 B |
| 8 | 6,952 B → 7,064 B | 5,232 B → 5,336 B | 0 B |
| 32 | 16,168 B → 16,472 B | 14,448 B → 14,744 B | 0 B |

The deltas match the new ID array. At 32 parts, append medians were 378–385 µs
before and 379–383 µs after. Middle removal medians were 362–369 µs before and
363–365 µs after. The warmed step medians overlapped in both builds. Timing
differences fell within the variation across launches.

#### Part 3 verification

Release passed 8,970 tests and ReleaseLean passed 8,866. Both configurations
passed full line, branch, and executable-method coverage and matched the
shared replay fixtures. Both `netstandard2.1` builds and DocFX passed.

The checkpoint tests cover all six authored shape families, part order,
transforms and materials, malformed membership, and allocator exhaustion.
Separate JSON and MemoryPack restore processes recovered live ID 2 from a
checkpoint that had retired ID 3. Their next append issued ID 4. Independent
review covered reentrant publication, restored-array ownership, and the
compound-only replay section.

## Phase 3 — Pure 2D parity

In `TwoD`, the capsule chassis can append an offset circle, make contact
through the same planar body, then remove the part by its stable ID.
`SolidBody2D` exposes the same direct and ordered-list edits as `SolidBody`.
Clearance uses the existing exact planar classifiers for circle, capsule,
AABB, and convex polygon leaves and reports the registered root as blocker.
Mass distribution, scalar moment, partitions, and CCD stay with their planar
owners. Contact warm starts are cleared before any exit callback can reenter.

Both compound colliders share ordered membership storage, ID allocation,
lookup, and compaction. `CompoundPartState2D` records authored membership and
the issued serial high-water mark. A versioned planar compound-only replay
section records the ID history in source order.

### Phase 3 timing controls

The 60 Hz host probe started with a capsule and appended a circle touching
the obstacle exactly. The next impulse established contact through the circle.
The probe removed that part during contact and compared the edited compound
with an authored capsule-and-circle compound and a capsule-only control.
Both two-part scenes agreed on pose, velocity, bounds, mass properties, and
the first contact. Their replay hashes reflect their different ID histories.

Three process launches used .NET 10.0.16 on one Windows x64 logical processor,
with tiered compilation disabled, 64 edit warmups, 256 step warmups, and 101
samples per arm. The second launch reversed the measurement order.

| Operation | Edited | Authored two-part control |
| --- | ---: | ---: |
| Append at exact touch | 16.8–21.5 µs, 3,120 B | |
| Remove during contact | 10.7–12.4 µs, 1,944 B | |
| First following step | 42.3–48.9 µs, 0 B | 36.4–39.2 µs, 0 B |
| Warmed step | 11.1–12.1 µs, 0 B | 10.7–11.7 µs, 0 B |

The paired first-step medians differed by 5.5–9.7 µs. Warmed medians differed
by −0.2 to +0.6 µs. Reusing the live compound's contact manifold scratch saved
624 B on both append and removal.

The 3D control repeated append, middle removal, and warmed steps at 1, 8,
and 32 retained spheres before and after extraction of the shared membership
owner. Allocation matched at every count. At 32 parts, append medians were
366–399 µs before and 366–379 µs after. Removal medians were 350–380 µs
before and 350–362 µs after. Warmed steps allocated 0 B in both builds.

### Phase 3 verification

Release passed 9,044 tests and ReleaseLean passed 8,936. Both passed the
full line, branch, and executable-method coverage gate. All 63 shared replay
frames matched the fixtures and matched byte-for-byte across the two local
Windows x64 captures. Both `netstandard2.1` builds and DocFX passed.

The native 2D tests cover all 16 ordered leaf-pair combinations at exact
touch and one raw unit on either side, transformed blocking and authored
mass properties, contact retirement and cached impulse invalidation, and a
CCD impact that the capsule chassis alone misses. JSON and Standard
MemoryPack checkpoints cover all four planar part families and continue the
same replay after compaction and serial retirement. Independent review
checked the shared membership owner and planar publication boundary.

## Phase 4 — Both and Mixed

### Part 1 — Both

Use the native edit transaction in each dimension. `Both` runs two independent
simulations. Check clearance, publish partitions and CCD state, and retire
contacts through the edited body's native services. An overlapping collider in
the other dimension has no effect on the edit. The regression verifies
native blockers, accepted edits with opposite-dimension overlaps, and
native query visibility, contact creation, and pair retirement in both
lanes. Release passed 9,044 tests and ReleaseLean passed 8,936, each with
full coverage. Their local captures matched all 63 shared replay frames.

### Part 2 — Strict Mixed clearance kernels

Require exact clearance for every admitted planar and spatial leaf pair
before enabling Mixed compound edits. Stage that work in separate changes.

1. **Sphere against a polygon prism.** Compare exact squared distance to the
   finite vertical interval and yawed polygon footprint against the squared
   radius. Use the bounded Mixed sphere posture request as the first
   production caller. This first kernel covers sub-raw rim penetration,
   face and vertex touch, a yawed footprint at a large translation, and
   a one-unit work shortfall with unchanged body state.
2. **Flat prisms, complete.** AABB and native-yaw polygon prisms support all
   spatial leaves. Upright capsules use footprint and vertical interval
   distances. Other capsules, cylinders and cones share a visible-face
   traversal. When the solid center is outside the prism, any segment from
   that center to a shared interior point crosses a face visible from the
   center. Test those finite triangles before rounding. Keep odd raw core
   lengths and fractional rim distances through the final comparison.

   Aligned cuboids use strict planar and vertical overlap. Rotated cuboids
   use the exact signed exit from the contact axis search. Mesh tests stream
   prism axes against the authored geometry frame without building prism
   topology. Closed convex hulls have a filled interior. Open or concave
   meshes use each finite triangle independently.
3. **Nonzero-axis capsule slabs, complete.** Preserve the native planar
   yaw, both fractional core endpoints and the independent vertical interval.
   Spheres and capsules use core distance to the straight section and the
   two finite end cylinders. Cylinders and cones check visible faces and
   finite rims of the straight section, then any reachable end cylinders.
   Tilted cuboids and meshes use finite triangles in their authored frames.
   Preserve the aligned cuboid shortcut and closed convex containment.

For every group, verify symmetry where callers can swap the edited
dimension, exact touch, sub-raw penetration, finite separation, shape
transforms, and admitted scale limits. Use the existing rounded contacts
only for response after classification. Reuse the existing strict
circular-slab kernels and add any missing coverage around them.

FixedMathSharp owns the exact distance predicate. Its Release and Lean
core suites passed 7,598 and 7,576 tests with full coverage, and the
Chronicler companion passed 49 tests in each configuration. Gravitas
validated the internal API against the local stack and passed 9,047 Release
and 8,939 Lean tests with full coverage. Both configurations matched all 63
shared replay frames. Both `netstandard2.1` builds and DocFX passed. Land
the provider first and update the Gravitas CI dependency pin to the provider
commit.

#### Capsule and polygon prism verification

Five host cases returned `UnsupportedGeometry` before the capsule route.
The exact route distinguishes a one-raw-unit gap, touch, and sub-raw
penetration on a compound polygon rim, and recognizes a horizontal core
that reaches a cap away from its center. A one-unit work shortfall leaves
the body and its replay hash intact. The conservative work charge is seven
units per footprint vertex.

The host probe compared a square polygon and an AABB with identical geometry
in 60 Hz Mixed scenes. A capsule of radius 13/16 with a one-unit core reached a
rim with planar and vertical gaps of 5/16 and 12/16. It used three launches on
one Windows x64 logical processor, tiered compilation disabled, with 24 warmup
and 65 timed requests per case. The middle launch reversed the lane order.

| Request | Polygon square | AABB control |
| --- | ---: | ---: |
| Upright rim penetration | 5.2–5.4 µs | 46.4–46.9 µs |
| Upright touch or separation | 57.2–62.9 µs | 100.5–107.2 µs |
| Horizontal rim penetration | 116.5–117.6 µs | 56.3–57.9 µs |
| Horizontal touch or separation | 503.6–511.3 µs | 119.9–126.6 µs |

Rejecting hidden faces cut the horizontal polygon touch and separation
requests from 1.34–1.40 ms. A larger 13-unit-radius control measured
183.6–184.7 µs for upright penetration with the original triangle scan
and 4.9–5.0 µs with the vertical interval shortcut. Requests and their
following steps allocated 0 B after warmup. Accepted compact steps took
10.1–14.0 µs in the final polygon lanes.

FixedMathSharp passed 7,615 Release and 7,593 Lean core tests, and the
Chronicler companion passed 49 in each configuration. Gravitas passed
9,052 Release and 8,944 Lean tests against the local stack. Both repositories
passed the full coverage gates. All 63 shared replay frames matched the
sphere-prism baseline in both configurations. Both `netstandard2.1` builds,
DocFX, and independent review passed. Land FixedMathSharp first and update
the Gravitas CI dependency pin to its commit.

#### Flat prism verification

The [read-only pair check](../../site/guides/COLLISION_PIPELINE.md#checking-mixed-penetration)
shares the metered classifier with posture clearance. It accepts committed
shapes independently of the families supported for posture replacement.
Exercising the new entry point against the original dispatcher exposed
four unsupported polygon pairs and four invalid AABB casts. These pairs
were unreachable through posture replacement. Regressions cover exact touch, one raw
unit either side, a 5/13 raw intrusion at a translated oblique wall, odd
heights, yawed and tilted shapes, finite surface edges, containment, work
shortfalls, and unchanged replay state.

The 60 Hz Mixed host probe used one kinematic unit-square footprint
(AABB or polygon, half-thickness 1) and one bodyless spatial shape. A
one-unit box, cylinder, cone, closed cube or single vertical triangle met
the wall at X = 1/2. Each lane timed strict penetration separately from
the following `Simulate` and `LateSimulate` step. Three Windows x64 Release launches
on one logical processor used .NET 10.0.16 with tiering disabled, 24 warmups
and 65 samples. The middle launch reversed the order. Ranges span the
launch medians for both footprints. Checks and following steps allocated
0 B after warmup. Following steps took 5.2–6.7 µs.

| Pair check | One raw unit inward | Touch |
| --- | ---: | ---: |
| Aligned cuboid | 20.4–21.4 µs | 20.2–21.0 µs |
| Cylinder | 8.0–8.3 µs | 21.3–21.6 µs |
| Cone | 12.6–12.8 µs | 20.7–21.0 µs |
| Closed cube | 99.2–99.9 µs | 24.1–24.8 µs |
| Open triangle | 37.4–38.1 µs | 4.8–5.0 µs |

In the initial implementation, the full cuboid axis search took 58–60 µs
for aligned boxes. Skipping redundant horizontal and vertical edge crosses
reduced the closed cube intrusion check from 236 µs. Routing cylinders and
cones through the same prism traversal for both footprints reduced the AABB
wall intrusion checks from 47 and 84 µs respectively. The equivalent routes
also agreed on a cap touch, rim crossing and three tilted placements.
The compact horizontal capsule posture control measured 487–489 µs for
polygon rim touch or separation versus 492–501 µs on Gravitas `58dd2914`
and FixedMathSharp `de203cd`, with the same results and work charges.

Local stack verification passed 9,071 Release and 8,963 Lean Gravitas tests,
7,637 Release and 7,615 Lean FixedMathSharp core tests, and 49 Chronicler
companion tests per configuration. Both repositories passed full line,
branch and executable-method coverage. All 63 shared replay frames matched
the preceding capsule-prism captures byte for byte in both configurations.
Both `netstandard2.1` builds, DocFX and independent review passed. Land
FixedMathSharp first and update the Gravitas CI pin to that commit.

#### Nonzero-axis capsule slab verification

The bounded pair check now handles every spatial leaf against a capsule
slab. Planar capsule growth reports the registered tilted cuboid blocker.
In the opposite direction, a spatial capsule at a compound slab rim
distinguishes exact touch from a sub-raw crossing with a 5-12-13 distance
control. One unit short of the geometry budget leaves no result or blocker
and preserves the replay hash. Tests also cover both fractional ends under
tilt and yaw, long-side tangency, cap and rim contact, large translations,
the Mixed reach boundary and closed hull versus open surface semantics.

A separate host check matched all 2,016 classifications against the union
of a 1×4 AABB and two radius-1/2 circles centered at Z = ±2. All slabs
had half-thickness 1. The spatial fixtures were a sphere, capsule, cuboid,
cylinder, cone, closed cube and single triangle. Each used rotations of
0.7 radians about X, Z and the normalized (1, 2, 2) axis. For i from 0
through 95, the three position components were fixed-point fractions
`((37i mod 31)-15)/13`, `((43i mod 47)-23)/14` and `((53i mod 73)-36)/12`.

The Windows x64 Release probe used Gravitas `34ecbb7c` and FixedMathSharp
`6b3f614` with the Step 3 edits, .NET 10.0.16, one logical processor and
tiering disabled. A 60 Hz Mixed scene paired a kinematic capsule slab
(radius 1/2, full length 5, half-thickness 1) with a bodyless spatial
collider at X = 1 or one raw unit inward. The spatial shapes had half-unit
X reach, with tilt of 1/2 radian about X where indicated. Three launches
used 24 warmups and 65 timed calls per case, reversing order on the middle
launch. The probe called `CheckPenetration` with a geometry budget of
1,000,000 and asserted the expected result on every call. Its Release
Gravitas and FixedMathSharp binaries matched the local test outputs by
SHA-256. These ranges cover launch medians for the pair check alone.
Checks and the separately timed following steps allocated 0 B after
warmup. The steps took 6.6–10.2 µs across the side and tip workloads.

| Straight side | One raw unit inward | Touch |
| --- | ---: | ---: |
| Sphere, upright capsule or upright cylinder | 1.1–1.3 µs | 1.1–1.3 µs |
| Tilted capsule | 9.3–9.5 µs | 39.0–39.5 µs |
| Tilted cylinder | 10.3–10.5 µs | 47.6–47.9 µs |
| Tilted cone | 10.4–10.6 µs | 51.8–52.3 µs |
| Tilted cuboid | 10.8–11.1 µs | 102.0–102.7 µs |
| Tilted closed cube | 9.8–9.9 µs | 102.2–103.1 µs |
| Tilted open triangle | 8.7–8.8 µs | 9.2 µs |

The first development probe measured 1,289 µs for tilted cuboid touch.
An exact separating plane or a vertex strictly inside the slab can decide
a triangle before the full support search. A conservative projection also
skips unreachable end cylinders, reducing tilted cylinder and cone touch
from 256 and 304 µs respectively. These comparisons measure the new
classification path. Previously these overlapping pairs were unsupported.

The rounded-end control placed the upright shape at Z = 3 or one raw
unit inward. Testing the end planes as well as the sides brought exact
touch for a closed 12-triangle cube from 492–495 µs to 77–78 µs, with
about 4 µs added to the tilted side touch. The one-raw crossing through
the cube face still required the full finite triangle test and measured
208–209 µs. The equivalent aligned cuboid took 1.5 µs for touch and
7.7–7.8 µs for intrusion. Use the primitive for a box-shaped blocker.

With `UseLocalLsfStack=true`, Release and ReleaseLean passed 9,093 and
8,985 Gravitas tests, 7,699 and 7,677 FixedMathSharp core tests and 49
FixedMathSharp.Chronicler tests each. Both core suites passed full line,
branch and executable-method coverage. All 63 frames in eight shared
fixtures matched the pre-Step 3 captures byte for byte in both builds.
Both `netstandard2.1` builds, DocFX with warnings as errors and independent
review passed. Land FixedMathSharp first and update the Gravitas CI pin
to its commit.

### Part 3 — Publish Mixed compound edits

Both bodies now support [Mixed compound editing](../../site/guides/HOST_INTEGRATION.md#editing-compounds-in-mixed-worlds).
An append checks only the new leaf. Eligible native roots take precedence,
then the Mixed service visits opposite-dimension registrations in order,
including roots outside loaded voxels. It uses the strict Mixed posture
classifier. Exact touch succeeds. A positive overlap reports the registered
root through the shared dimension-tagged blocker. See the
[development API migration](../../MIGRATION.md#read-the-dimension-of-a-compound-edit-blocker).
Removal skips clearance and preserves survivor IDs.

Planar admission includes the root and part offsets, shape reach, committed
height and thickness override. An overlapping slab that still exceeds the
admission limit after a mode change must be synchronized before a spatial
append can use it. Compound edits run synchronously with the maximum
candidate and geometry allowances. Incomplete checks abort before publication.

Publish membership, mass properties, native and Mixed partitions and CCD
state before dispatching exits. Clear stale solver and manifold data and
capture sorted Mixed pair lifetimes **before native exits**. With the old
ordering a native callback could edit again, step and create a fresh Mixed
pair that the outer edit would then retire. All four direction and pooling
combinations reproduced the failure. Retirement now checks the captured
lifetime, including when a pooled pair object has been reused.

#### Mixed verification

- Exercised all 4 planar × 6 spatial part combinations in both directions at
  exact touch and one raw unit to either side. Covered filtering, root order,
  offsets, vertical reach, out-of-grid blockers and rejection without mutation.
- Verified publication and ordered exits, reentrant stepping with a removed
  contact, callback failures and disposal. Edited and restored compounds
  matched authored controls through opposite-dimension CCD. Those controls
  set the speed limit to 16 for an eight-unit sweep. The pre-existing
  [speed limit discrepancy](../issue-tracker.md#grv-issue-173) was fixed separately.
- With the local stack, Release passed 9,265 tests and ReleaseLean passed
  9,153. Both reached 100% reported line, branch and executable-method
  coverage and matched the previous eight replay captures byte for byte
  across 63 frames. Both `netstandard2.1` builds passed. A fresh DocFX build
  passed with warnings as errors. The local Pages check covered 548 rendered
  pages and 27 required files. Independent review found no remaining blockers.

#### Mixed compound edit batches

The 2026-12-14 Release host probe used Gravitas `43676bda` plus Part 3,
FixedMathSharp `78ec558`, Windows x64 and .NET 10.0.16. Run a single-threaded
host pinned to one logical processor with `DOTNET_TieredCompilation=0`
and `dotnet Probe.dll`. Reverse target order on the middle of three launches.
After 24 warmups, record the median of 65 batches using `Stopwatch` and
`GC.GetAllocatedBytesForCurrentThread`. Ranges below span launch medians
in µs **per 16 edits**. Time one `Simulate` and `LateSimulate` after the
requests, then remove successful additions by ID and step again to reset.
Check each result, blocker identity, removed ID and callback outcome.

In a zero-gravity 60 Hz Mixed world with half-thickness 1, place 16 kinematic
roots at (6 × column, 0, 7 × row − 4) on a 4 × 4 grid. Use identity poses.
Each planar circle or spatial sphere has radius 1/2. Append at local Z = 4.
Pair a planar capsule (radius 1/2, full length 5) with a bodyless unit cuboid
or the closed convex cube from `MeshTestFixtures.CreateConvexCube()`. Pair a
spatial sphere (radius 1/2) with the equivalent capsule slab. Place each
target at Z = 7 relative to its root, subtracting one raw unit for intrusion.

| Append vs target | Intrusion, blocked | Step after block | Touch, applied | Step after touch | Remove after touch |
| --- | ---: | ---: | ---: | ---: | ---: |
| Capsule vs cuboid | 205–210 | 55–58 | 576–635 | 97–119 | 270–296 |
| Capsule vs closed cube | 3,575–4,294 | 100–131 | 1,907–2,271 | 114–168 | 287–345 |
| Sphere vs capsule slab | 76–147 | 75–216 | 549–625 | 104–138 | 346–396 |

Planar batches allocated 17,536 B blocked, 50,816 B applied and 28,672 B
removed. Spatial batches allocated 21,376 B, 69,120 B and 41,472 B
respectively. Every measured following step allocated 0 B.

With 1/4 unit of penetration the closed cube batch took 3,383–5,271 µs.
Moving the one-raw intrusion sideways by 1/4 unit took 2,126–2,503 µs.
At a 1/4-unit gap the cube took 556–805 µs and the cuboid 533–2,308 µs.
The spread in clear runs makes their relative cost inconclusive.

#### Mesh clearance follow-up

[GRV-Benchmark-046](../benchmark-signal-hardening-backlog.md#grv-benchmark-046)
first measured 207.7–209.4 µs per penetrating cube and 77.4–78.0 µs at
touch with Gravitas `9dacc305` and FixedMathSharp `78ec558`. The aligned
cuboid took 7.7–7.8 µs and 1.5 µs. Two exact early exits address the
different causes of those costs.

- FixedMathSharp reuses the triangle vertices' exact projections. If two
  vertices lie strictly between the slab caps and the tip planes, their
  entire edge does too. Opposite sides of the core line then prove an
  interior point. All inconclusive cases retain the full support search.
- Gravitas skips the mesh traversal if opposing conservative bounds meet
  on an unclipped plane. A flat surface inside the slab can still penetrate.
  Equality at a fixed-point limit falls through to exact classification.
  The check runs after charging the mesh work.

The 2026-12-14 comparison used Gravitas `638b7efe` and FixedMathSharp
`78ec558` before and after both changes. The [16-edit workload](#mixed-compound-edit-batches)
ran on Windows x64, Core i7-9700K, SDK 10.0.405 and .NET 10.0.16 with local
Release builds. For the isolated pair, center the same capsule at the origin
and place the cube at (0, 0, 3) plus the Z gap. Call
`CollisionDetectionMixed.CheckPenetration` with a geometry budget of
1,000,000, then time the next step separately. Both disposable probes used
`DOTNET_TieredCompilation=0`, processor affinity mask 16 and `dotnet Probe.dll`.
Run baseline A and candidate B in ABBA then BAAB order, adding `--reverse`
to reverse shape order on launches 3, 4, 7 and 8. Each range spans four
launch medians in µs with 24 warmups and 65 samples per case.

| Closed cube workload | Baseline | Optimized |
| --- | ---: | ---: |
| One pair, one raw unit inside | 209.2–211.4 | 8.2–8.4 |
| One pair, touch | 77.2–78.2 | 0.1 |
| 16 appends, one raw unit inside | 3,513–3,556 | 208–219 |
| 16 appends, 1/4 unit inside | 3,348–3,423 | 208–216 |
| 16 appends, shallow intrusion shifted 1/4 along X | 2,085–2,133 | 209–213 |
| 16 appends, touch | 1,869–1,898 | 548–562 |
| 16 appends, 1/4-unit gap | 528–555 | 531–550 |

The blocked batch's per-launch sample p95 fell from 3,835–4,692 to
216–578 µs. The aligned cuboid control ranged from 204–208 to 206–262 µs
at the median. Control timings varied, so these runs establish no small
difference between the optimized mesh and box. Touch is near timer
resolution in the isolated pair. The initial bounds test still rejects
the one-raw gap. Touch and penetration each cost 26 geometry units.
Pair checks and following steps allocated 0 B. Blocked and applied batches
retained the same allocations as above.

Separate untimed counters recorded one triangle visit per blocked append.
Centered shallow and deep batches originally made 16 support searches and
16 edge solves each. The offset batch made 16 searches and no edge solves.
All three now bypass both operations. Touch fell from 192 triangle visits
to zero.

An additional 4,096 pair checks matched the baseline results and work
charges in Release and both `netstandard2.1` builds hosted on .NET 10.
Use a capsule of full length 5 plus one raw unit, radius 1/2 and
half-thickness 1. For each yaw (identity or 0.5 radians about Y), check
the closed cube and a triangle with vertices (−2, −1, 0), (1, 0, 1) and
(0, 2, −1) tilted 0.5 radians about X. Repeat with scale (1/2, 2, 1 plus
one raw unit). With one `Random(46)`, draw 512 positions per case in
integer eighths within ±(12, 14, 26), adding −1, 0 or 1 raw unit after
each coordinate. The baseline reported 2,054 penetrations.

Release and ReleaseLean passed 7,704 and 7,682 FixedMathSharp tests,
49 Chronicler integration tests each, and 9,274 and 9,162 Gravitas tests.
Both repositories retained full line, branch and executable-method coverage.
All 63 shared replay frames matched the pre-optimization captures byte for
byte in both configurations.

Reopen if representative oblique or vertically clipped faces still
spend a material share of the edit budget in the full search.

## Closeout review

Reviewed the Gravitas history from the `082d379a` baseline through `d578655d`
and the supporting FixedMathSharp changes from `63b8f59` through `aa6b616`.
The review covered the prototype and its removal, direct edits, all native
part shapes, exact cone clearance, stable identity, planar parity, the
independent and cross-dimensional runtime modes, mesh clearance and the
separate speed-limit correction. The development CI pin now selects the same
FixedMathSharp revision as the local checks.

The production transaction keeps the registered root and borrows retained
child geometry. Dense source order still serves contacts and queries. IDs
remain ordered and scoped to the compound, so lookup needs no secondary
index. Failed appends allocate no ID. The host can distinguish a rejected
edit from a committed edit whose exit notification failed.

Independent reviews and a focused run against `d578655d` exposed three
defects in 24 cases across the two dimensions.

- Removing an unrelated registration could move a newer blocker ahead of
  an older one in dense storage. All appends now walk registration order
  within each dimension. Native roots still take precedence.
- Loading the root material bypassed inheritance on existing parts. Restore
  now updates those parts without waking the body. Explicit overrides and
  shape materials keep their precedence.
- An explicit override equal to the shape material hashed like an inherited
  value, even though ordered edits distinguish them. Version 2 of each
  compound identity hash includes the authored override, each live serial
  and the allocator state. Regenerate compound replay baselines. The
  membership checkpoint format is unchanged.

### Closeout measurements

[GRV-Benchmark-048](../benchmark-signal-hardening-backlog.md#grv-benchmark-048)
compares `d578655d` with the closeout changes, both using FixedMathSharp
`aa6b616`. Windows x64, Core i7-9700K, SDK 10.0.405, .NET 10.0.16, local
Release builds, affinity mask 16 and `DOTNET_TieredCompilation=0`.
Run the same disposable host using `dotnet Probe.dll` in ABBA then BAAB
order. Verify the loaded provider and target binaries and check each edit
outcome. Times are ranges of launch medians, measured with `Stopwatch`.
Allocations are medians from `GC.GetAllocatedBytesForCurrentThread`.

**Mass properties.** The candidate had already evaluated the local center
and inertia for the exact membership being published. Dropping its cache
forced the body to repeat that work. Transfer the values and their keys
together. Share only the temporary mass workspace. Every evaluation writes
the live prefix before reading it, and capacity shrinks when fewer than
half the slots remain. Membership arrays stay independently owned.

Use the [middle-slot workload](#part-3-timing-controls) with unit mass and
radius-1/2 circles or spheres on a unit grid eight columns wide. At 60 Hz
with gravity off, check the center after each append and middle removal.
For the mass-change control, time setting mass to 2 immediately after
append, then remove and restore mass 1 outside that interval. The following
figures use 32 retained parts and measure repeated edits after warmup.

| Operation | 2D before → after | 3D before → after |
| --- | ---: | ---: |
| Append | 12,048 → 8,040 B | 16,472 → 11,144 B |
| Middle removal | 10,720 → 6,832 B | 14,744 → 9,576 B |
| Mass change after append | 99.2–100.4 → 61.6–62.4 µs | 336.3–338.2 → 178.2–180.8 µs |

Growth beyond capacity still allocates new scratch. The native edits show
an allocation win. Timing was less decisive. For example, 3D removal took
360.4–361.0 µs before and 361.3–366.2 µs after, with overlapping ranges
in the earlier mass-only comparison. Settled steps and mass changes allocated
0 B at all three counts.

In the [planar contact control](#phase-3-timing-controls), start a unit-mass
capsule of radius 1/2 and length 3 at the origin. Place the radius-1/2 bumper
at X = 3 and a static circle of the same radius at X = 4. Apply a unit impulse
along +X. Reverse scene order on launches 3, 4, 7 and 8. The first edited
step fell from 42.4–43.7 to 36.9–38.2 µs. Previously the edited step cost
5.6–7.5 µs more than its authored control. The final difference ranged from
−0.3 to +1.8 µs.
Pose, velocity, bounds, moment and contacts matched.

**Clearance.** In the [Mixed batches](#mixed-compound-edit-batches), the
initial revision showed a slower spatial append. Reversing target order
changed the comparison. Culling only opposite-dimension roots also gave
inconsistent timings. The final code tests the existing conservative bounds
before hierarchy, linked-body and layer checks in both registries during
compound edits. Bounded posture queries retain their original work charges.

Run the 16-edit workload in both shape orders, reversing launches 3, 4, 7
and 8 with `--reverse`. For the scaling control, use an 8×8 layout with
the same spacing and a grid extending to 64 on X and Z. Run baseline,
mass changes alone, then both changes, followed by the reverse order with
spatial targets first. The 64-edit figures span two launches per build.

| Mixed batch, µs | Before | Final |
| --- | ---: | ---: |
| 16 planar appends blocked by closed cubes | 213–223 | 205–209 |
| 16 spatial appends blocked by capsule slabs | 73–83 | 75–77 |
| 16 planar appends touching closed cubes | 545–556 | 526–530 |
| 16 spatial appends touching capsule slabs | 545–554 | 537–566 |
| 64 planar appends blocked by closed cubes | 1,028–1,035 | 947–950 |
| 64 spatial appends blocked by capsule slabs | 431–441 | 338–358 |

The spatial touch timings overlap. The strongest effect was on larger
blocked batches. Successful 16-edit batches allocated 50,816 → 46,208 B
in 2D and 69,120 → 63,232 B in 3D. Blocked allocations were unchanged and
the following steps allocated 0 B. Registry scans still scale with the
number of live roots. Reopen if frequent large batches dominate a host
step or if retained workspace grows beyond twice the live count.

### Closeout verification

The final local stack passed 555 focused compound and replay tests, followed
by 9,305 Release and 9,193 ReleaseLean tests. Both configurations reached
100% reported line, branch and executable-method coverage (6,075 and 6,072
methods respectively). Both `netstandard2.1` builds passed. The eight shared
captures matched all 63 baseline frames byte for byte in each configuration.
Separate compound tests verify the intentional hash distinction, restored
continuation, material precedence, registration order and mass changes after
compaction and regrowth. DocFX passed with warnings as errors. The local
Pages check covered 550 rendered pages and 27 required files.

The closeout added one runtime type shared by both dimensions for temporary
mass storage and removed duplicate material resolution paths. Independent
review found no remaining blocker. The registered root keeps its shape family
throughout the transaction. Conversion stays in the separate plan below.

## Related work

[Registered Collider Shape Conversion](../2026-12-13-registered-collider-shape-conversion-plan.md)
covers replacing a registered shape across families, including upgrading a
primitive to a compound. Evaluate independent part registration if a part
needs its own filters or events.

[Body-Relative Collider Attachments](2026-12-06-body-relative-collider-attachments-plan.md)
covers overlap attachments and their event lifecycle.
