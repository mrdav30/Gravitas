# Issue Tracker

Track reproducible Gravitas bugs and correctness risks outside active feature
plans. Send measured timing and allocation signals to the
[benchmark backlog](benchmark-signal-hardening-backlog.md).

## Tracker Rules

- Assign the next permanent `GRV-Issue-NNN` ID at intake. The next ID is
  `GRV-Issue-221`. Check Git history before correcting the counter and leave
  historical gaps reserved.
- Record priority, impact, affected revision, minimal reproduction, observed and
  expected behavior, and next action. Put reproducible inputs and unique
  evidence in tracked files. Link owning plans when an issue spans a feature.
- Order active issues by severity and impact. Address wrong results, state
  corruption, and determinism failures first. Group related fixes while
  preserving each ID and its regression.
- On closure, keep the ID and anchor, date, disposition, verification, and
  recheck or reopening context. Distinguish verified fixes, mitigations, and
  unreproduced investigations. Confirm any release claim separately.

## Active Issues

None.

## Resolved Issues

Dates retain the recorded resolution/closure, which may precede the commit date.
Outcomes include documented later superseding corrections; in particular, 021
and 044 retain their original closure dates. Verification and remaining limits
are historical, not a claim of a fresh rerun or package release.

**Closeout** links point to maintained completion records or pin pre-compaction
entries in committed Git history, preserving reproducers, root causes,
validation, tradeoffs and links to focused records.

<a id="grv-issue-220"></a>

### GRV-Issue-220 — Returning CCD handoffs reset the body's impact budget

**P1 · Fixed 2027-01-01.** On `a5b74042`, let A hit B, then let a
second hit send motion back to A. A final continuation without a hit
erased A's first impact in both dimensions. With one allowed impact,
send a moving handoff back to a body stopped at a wall. It traveled
from X = −0.55 to −1.1875 despite having spent its allowance.
Eight of ten focused cases failed on the reference.

Translational reentry reset the counters. Reset them only at the body's
own turn. A spent receiver keeps recoil at the impact pose and skips
both predicted travel and requeueing. Ignore prior counts before the
current turn. All ten focused `HandoffQueue` cases passed,
including sliding, checked endpoint overflow and the next step.
Recheck on changes to [handoff ownership](../site/guides/CONTINUOUS_COLLISION_DETECTION.md)
or queue limits. The separate service limit can still stop packed ranks.

Review of `7cd15b19` exposed three related cases. A callback lowering
the limit let a receiver pass a second wall. A hit after a stop could
lose recoil when the trajectory was full. A later source could change
a 3D stop without notifying the host. Nine focused cases failed on that
revision. Freeze the limit for the step, reuse an unchanged stationary
tail in both dimensions and publish corrected 3D stops after the handoffs
commit. Two additional response tests caught a hit along X erasing four
units of sideways velocity when recoil used the stationary path's zero
velocity. Resolve impacts on that tail with the body's retained momentum.
All 51 focused cases passed, including mixed queue draining and receiver
deactivation.

Re-review of `116a320e` reproduced eight failures. Paused mixed targets
inherited the previous step's spent status, a second movement report
cleared presentation flags, spinning stops retained a moving arc and
earlier hits read later recoil. Bind processed membership to the late
step, merge corrected poses into the current presentation buffer and
freeze stopped orientations. Keep recoil history separate from the path.
Two additional 32 Hz checks exposed rounding at three fifths of a frame.
Use elapsed fixed-step time for both history lookup and commit. All 61
focused cases passed, including equal-time and out-of-order strikes.

Independent review of `10b214ee` reproduced six gaps. Fourteen of 25
probes failed. A paused mixed receiver could ignore its previous driver
on resuming. Equal-time hits at 30 and 32 Hz could lose recoil, a hit at
the step boundary could restore approach velocity and a tiny slide could
leave the sampled path ahead of the body. A 3D rewind could retain stale
support or omit the corrected movement report when the new hit cancelled
motion with budget left.

Expire ignored partners with their step. Round elapsed time once and keep
the stop time and recoil even when no usable travel time remains. With
time and budget left, a small impulse advances only for the remaining
duration. The frozen-axis controls now check both registration orders.
Their halfway hits previously gave an unprocessed receiver a full step
of travel. Recheck the accepted path against the committed pose with one
and four allowed impacts. Refresh automatic support before reporting
corrected movement, preserve earlier presentation changes and respect
retirement in the grounding callback.

The 111 focused regression and control cases plus all 25 independent
probes passed. Against `10b214ee`, all 640 replay ticks matched across
512-body planar and spatial melee, open battles and the 512-shot spatial
volley. Both 256-body packed battles still reject frame 29 after 128
handoffs. That separate queue limit remains a capacity boundary.

The 2027-01-02 re-review of `dd978242` reproduced three more endpoint
cases. Rotating sources could publish travel after stopping. A full
trajectory rejected an endpoint hit that needed no new segment. Direct
body steps could reuse an earlier stop. Freeze the path before computing
the endpoint, admit strikes at exactly the step duration and refresh
preparation on the body's next direct turn. Check the opposite order
too. A later source still needs the completed approach, and a pending
handoff still owns its remaining time.

Eight targeted cases failed on `0bce405b`. A stationary approach could
expose a frame-end impulse to an earlier hit. A 32 Hz impact could round
to the step duration while leaving the sampled endpoint 16 raw units
past the wall. Direct turns could lose recoil or reset the impact count.
Gate retained recoil by elapsed time, correct the final segment at the
actual hit and count a completed direct turn only with its current path.
All 39 focused cases passed in both dimensions.

<a id="grv-issue-219"></a>

### GRV-Issue-219 — Coverage startup affected the empty pair allocation check

**P2 · Fixed 2027-01-01.** The first instrumented Gravitas call could
initialize Coverlet's counters inside the zero-byte assertion. On Windows
x64, run the core ReleaseLean tests in a fresh process with
`--filter FullyQualifiedName~PairState_FirstContact_ShouldPrepareBothRoles`,
`--collect:"XPlat Code Coverage"` and the project's `coverlet.runsettings`.
The first empty read reported 276,888 bytes on `fe52c010` and 277,008
on `050e7cf3`. Both cases passed on both revisions without coverage.

Read the count on a separate default state before measuring. Construction
of the fresh state, its first cursor reads and the later opposite-role
insertion retain their zero-byte checks. Both isolated cases passed with
coverage in Release and ReleaseLean. Reopen on any allocation in these
windows after counter initialization.

<a id="grv-issue-218"></a>

### GRV-Issue-218 — NativeAOT spatial melee failed a floor support check

**P1 · Investigation closed 2027-01-01 · Not reproduced.** A Windows
x64 NativeAOT process using `4175c049` failed the quality gate at frame 691
during [058](done/capacity-melee-evidence.md#spatial-melee-clash).
This was a caught benchmark exception. No evidence links it to
[217](#grv-issue-217). Keep the quality gate and exclude the incomplete
pair from timings.

Use the same source revisions and SDK as 217. The standalone Release
host calls `SustainedRun.Execute` directly. Set
`GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0`
and `GRAVITAS_STRATEGY_SOAK_CYCLES=12`. Run
`Gravitas.Benchmarks.exe sustain measure melee-3d 1024` in a fresh
process. Expect 768 rows, work `732fcb71d23242bd02395392b9b0c0cf`
and terminal `fd26a306ccbf57c12d2c98536241f720`. The failing log
ends with `Frame 691: unit lost floor support` before row output.
The executables, symbols, logs, source and hashes are local in
`artifacts/melee-clash-4175c049/support/`.

Encounter 11 had returned home horizontally. On its tenth settling
tick, `MeleeWorkload.Observe` requires the center to be within 1/16
of height 1/2. An awake unit also needs an active floor pair on
either owner with current frame and a nonempty manifold. The failure
does not identify the unit or which condition failed. The reported
pair count excludes floor pairs.

Seven further timing pairs passed. Six additional launches of the
same `4175c049` executable and six with failure-only logging of the slot,
raw height, sleep and both pair lookups matched the reference work
and terminal hash. Two separate replay launches per build agreed
on all 768 rows and replay `73360df976f1c65fb99fc9151a706d00`.
The failed check remains unexplained.

**Disposition.** [26 debugger launches and separate floor checks](done/capacity-melee-evidence.md#spatial-incident-checks)
on the archived build and `868d98b0` passed. All 1,024 bodies had
current floor contact at frame 691 in the instrumented runs.
Cause unknown. No fix claimed. Keep the independent Windows check
in [Phase 15](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).

Reopen before tuning on one support failure, inconsistent pair
lookup, stale awake contact or replay mismatch. Break on the caught
exception. Capture slot, raw height, velocity and sleep state,
both owner lookups, endpoints, active
state, contact and dispatch stamps, partition version, awake
coverage and manifold. Compare frames 681–691 with the equivalent
withdrawal and settling ticks in earlier encounters.

<a id="grv-issue-217"></a>

### GRV-Issue-217 — Spatial melee exited while checking an active pair

**P1 · Investigation closed 2027-01-01 · Not reproduced.** One unmodified
Windows x64 Release process exited during [058](done/capacity-melee-evidence.md#spatial-melee-clash).
At 01:11:53 local, stderr and .NET Runtime event 1026 reported an
unhandled `NullReferenceException` in `GravitasPhysicsService.RequireCollisionPair`
(line 51), called by `ProcessActiveCollisionPairs` (line 251) during
`LateSimulate`. Exit code `0xC0000005`. `SustainedRun.Capture` line 143
places it in the match after rehearsal. The optimized line spans several
reference reads. No dump, tick or null operand was captured. Keep distinct
from [215](#grv-issue-215) and [216](#grv-issue-216) pending evidence.

Use Gravitas `4175c049`, FixedMathSharp `d35a8113`, SwiftCollections
`825ac4dd`, GridForge `f5d025eb` and Chronicler `9cf9296f`, SDK 10.0.405,
runtime 10.0.16 and default JIT. In a fresh process set
`GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520`
and `GRAVITAS_STRATEGY_SOAK_CYCLES=32`. Run
`dotnet Gravitas.Benchmarks.dll sustain measure melee-3d 1024`.
Expect 2,048 rows, work `f99235bfbec05960706b59750ded335d` and terminal
`0ba1e9151f0cb18f0c52bde754100d90`. The failed launch followed another
run of the same build. The original and screening payloads, symbols, event, logs
and hashes are local in `artifacts/melee-clash-4175c049/incident/`.

The original five-launch order and 18 more launches of `4175c049` passed
with first-chance access violation capture enabled. A deliberate
caught fault verified the dump setup.
Two additional instrumented matches on that revision checked all 8,868,424 active
pair visits per match against the captured endpoint identities, live
registrations and context. Each reused 10,710 pairs. Two diagnostic
matches without reuse agreed on physical rows and work. Their terminal
hash differed consistently. The [version check](done/capacity-melee-evidence.md#spatial-incident-checks)
isolated that difference to active `PairVersion` values. The pool
count contributes only in the optional solver-cache mode.

**Disposition.** The archived build and `868d98b0` passed 30 debugger
launches in this investigation. In separate builds on each revision,
every queued pair passed the lifetime, endpoint and reciprocal link
checks, including under forced compaction. Cause unknown. No fix claimed.
Keep the independent Windows check in [Phase 15](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).

Reopen before tuning on one recurrence, a broken live pair invariant
or a replay mismatch with unchanged settings and reuse policy.
At the fault record the instruction, registers, match frame, lifetime
token, pair endpoints, live registry slots, layer matrix and constraint
state. Preserve the original payload. A missing contact would change
the simulation, so do not suppress the exception or skip the pair.

<a id="grv-issue-216"></a>

### GRV-Issue-216 — Planar melee exited during dynamic candidate collection

**P1 · Investigation closed 2026-12-31 · Not reproduced.** One Windows
x64 Release process exited during the [058 scalar recheck](done/capacity-melee-evidence.md#melee-scalar-recheck).
At 02:14:49 local, stderr and .NET Runtime event 1026 reported an
unhandled `NullReferenceException` at the dynamic `Nominate` call in
`PhysicsPartition2D.CollectCandidates` (line 89), via
`GravitasCollision2DService.CheckAndDistributeCollisions` (line 287).
`MeleeWorkload.Verify` line 191 places it in the first verification
world, before measurement. No tick or null operand was captured.
The exit code was `0xC0000005`. There is no dump from that launch.
Keep this distinct from [215](#grv-issue-215) unless evidence links them.

Use Gravitas `896546c4` with FixedMathSharp `fb518366`, SwiftCollections
`a2e6b27f`, GridForge `f5d025eb` and Chronicler `9cf9296f`. Neither
targeting edit was present. Use SDK 10.0.405, runtime 10.0.16 and default
JIT. In a fresh process set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0` and
`GRAVITAS_STRATEGY_SOAK_CYCLES=250`. Run
`dotnet Gravitas.Benchmarks.dll melee-2d 512 shared sync`. Expect
65 matched frames with trace `a4c0e268d477c0cdcf5144ba62534fcd`.
The eighth launch of this variant failed. Discard the incomplete
comparison and repeat its launch order.

Local evidence under `artifacts/targets-fb51836/incident/` includes
the payload, symbols, hashes, event and stderr. Eight additional runs
and four fresh CDB runs with first-chance access violation capture
matched the trace without a fault. These checks do not establish the cause.

**Disposition.** [253 debugger launches and separate lookup checks](done/capacity-melee-evidence.md#planar-incident-checks)
matched, including the original launch sequence and the identical
Gravitas binary on `13911fc0`. The optimized loop can inline several
reference reads at line 89. A failed ID lookup already skips nomination.
No evidence supports skipping a live contact or changing arithmetic.
No fix claimed. A second Windows host remains untested.

Reopen on recurrence, missing or inconsistent live membership, or a trace
mismatch. Capture the verification world, frame, scan cell, sorted IDs,
both registry slots, coverage and candidate buffer at the fault.

<a id="grv-issue-215"></a>

### GRV-Issue-215 — One planar melee process exited in contact response

**P1 · Opened 2026-12-30 · Investigation closed 2026-12-31 · Not reproduced.** One Windows
x64 Release process terminated with `0xC0000005` during the
[256-body control](done/capacity-melee-evidence.md#sustained-melee-512).
The process used `433693fa` plus the first experiment, which changed
the planar processed-set hash and checked membership before live
lookup. The hash-only change in `5527d590` omitted that early check.
The .NET Runtime event 1026 at 15:09:22 and stderr report
`System.AccessViolationException` in `CollisionResponse2D.ResolvePrepared`
from `SolvePreparedIslandRange`. There was no native dump. The runner
had printed only its header, so the tick and whether it was rehearsing
or measuring are unknown. Exclude this launch from timings.

Use FixedMathSharp `142a0ddc`, SwiftCollections `a2e6b27f`, GridForge
`f5d025eb`, Chronicler `9cf9296f`, SDK 10.0.405, .NET 10.0.16 and
default JIT. In a fresh process set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520` and
`GRAVITAS_STRATEGY_SOAK_CYCLES=250`. Run
`dotnet Gravitas.Benchmarks.dll sustain measure melee-2d 256`. Expect
16,000 measured ticks, work `8a9e75f87c852344a45a32abba690e1a` and
terminal state `dd55b164becdcb530c20366c0691e724`.

The failed Gravitas assembly's SHA-256 was
`79CB546AA3AAFF566199770244AC09E0AD3FD0B0D7A4DA4EF9C95F06F1C4C2F1`.
Four more full runs and twelve ten-cycle checks **per build** completed
with matching work and terminal state in fresh processes, up to four
at a time. The original timed command also completed on retry.
CDB then ran two full first-experiment processes and one HEAD process
with first-chance access violation capture enabled. All three completed
without a fault. Local payloads, symbols and the event are under
`artifacts/melee-433693fa/incident/`. These checks establish neither
a cause nor a fix.

The hash-only build completed the 256-body control and both replay
starts. It shares the comparer, so this does not rule out a connection.

**Disposition.** [36 full and 168 shortened debugger launches](done/capacity-melee-evidence.md#planar-incident-checks)
matched their respective controls. The separate lifetime checks found no
stale row or invalid endpoint. No fix claimed. A second Windows host
remains untested. [125](done/2026-10-30-benchmark-host-and-native-crash-closeout.md#grv-issue-125)
is capture precedent only.

Reopen on recurrence, invalid contact state or work/state divergence.
Capture `SustainedRun.Rehearsing`, the last completed frame, context
frame, island range, incoming span, contact index, pair lifetime and
both endpoints before isolating the solver or pair lookup.

<a id="grv-issue-214"></a>

### GRV-Issue-214 — Coincident planar circles miss a sparse diagonal contact

**P1 · Fixed locally 2026-12-29** · The voxel implementation at `e009af32`
reproduced this during GridForge Phase 4 with the layout-only migration.
Populate just (0, 0, 1) and (1, 0, 0) on a unit grid. Put a dynamic and
a static circle of radius 0.5 at X/Z (0.5, 0.5). The old planar traversal
combined the independent minima into (0, 0, 0), which does not exist.
It emitted zero contacts despite two shared addresses.

**Closeout.** Use the first real shared address per grid in planar order.
[Regression](../../tests/Gravitas.Tests/Physics2D/Physics2DPartitionCandidateTransitionTests.cs)
requires one candidate and one enter with scan edges one and eight.
Recheck when changing sparse coverage, planar order or deduplication.

<a id="grv-issue-213"></a>

### GRV-Issue-213 — Spatial raycasts lose a tangent hit at maximum distance

**P2 · Fixed locally 2026-12-28** · Windows x64 Release on `f64701b1` with
workflow pins. This is separate from [sphere sweeps](#grv-issue-209).

1. In a fresh `PhysicsScenarioBuilder.Create()` world, register a
   bodyless unit-radius sphere at `Vector3d.Up`. Set `length` to
   `Fixed64.MaxValue` and `start` to `Vector3d.Left * length`.
2. Prepare `RaycastSegmentWorker` from `start` to zero. For the equivalent
   `FixedBoundSphere`, `CheckSphereOverlaps` reports one point at zero.
3. With `PhysicsLayerMask.All`, `Query3D.RaycastAll` on the same segment
   returns no hits. `Query3D.Raycast` from `start` along `Vector3d.Right`
   for `length` returns false. Both should report the endpoint. Reducing
   `length` by one raw unit and recomputing `start` restores both hits.

**Closeout.** On `9d0098dd` the worker still returned the point and both
queries discarded it. This reproduced with the committed FixedMathSharp
pin `b0bc6db5` and with `f038d792`. Two colliders tangent at the same
endpoint also returned no hits. A diagonal batch exposed a second cause.
Two distinct distances one and two raw units below the maximum both
rounded to the maximum when the squared distances saturated.

[`TryBuildHit`](../../src/Gravitas/Queries/3D/GravitasQuery3DService.Raycast.cs)
now tracks hit presence separately. When the squared distance saturates,
it uses `Vector3d.TryGetDistance` on the original points. This keeps
distinct long hits in order and rejects an unrepresentable distance.
An empty buffer still produces a miss. Equal distances retain the first
point in reverse buffer order and use collider ID across colliders.
Recheck the [raycast regressions](../../tests/Gravitas.Tests/Queries/GravitasQuery3DServiceRaycastTests.cs)
when changing distance rounding or selection in single and batch queries.

The first fix added time on long rays. The segment worker now validates
each chord once for endpoint and batch queries and computes its direction
on first use. Each preparation resets that direction. Directional queries
still report the normalized input direction. A forward and reverse
[batch test](../../tests/Gravitas.Tests/Queries/GravitasQuery3DBatchTests.cs)
checks that consecutive requests use their own directions.

Six alternating Windows Release process pairs compared `9d0098dd` and
the final fix with `f038d792` on both sides and tiering disabled.
Each process used six timed batches after one warmup. Median time per
sphere query went from 2.005 to 1.949 µs for a short tangent, 2.502 to
2.486 µs for a crossing and 2.681 to 2.593 µs for all hits. A 65,536-unit
tangent took 1.991 then 1.964 µs. The diagonal from (−65,536, 0, −65,536)
to zero took 4.569 then 4.428 µs. All measured batches allocated zero
managed bytes on the calling thread. These controls already hit on HEAD.

Windows x64 and Linux x64 (Ubuntu under WSL) each passed 10,267 Release
and 10,128 ReleaseLean tests with full reported line, branch and executable
method coverage. All 14 replay fixtures agreed across the four runs.
ARM64 awaits CI.

<a id="grv-issue-209"></a>

### GRV-Issue-209 — Sphere sweep discards first contact at maximum distance

**P2 · Fixed locally 2026-12-28** · Reported 2026-12-25 · Windows x64 Release on `3ac79877` with
workflow pins. Both endpoints fit. This affects exact endpoint contact
in the public sphere worker independently of [208](#grv-issue-208).

1. Initialize a bodyless unit cuboid at `(1, 0, 0)` with identity rotation.
   Prepare `SweptSphereQueryWorker` from `Vector3d.Left * Fixed64.MaxValue`
   to `Vector3d.Zero` with radius `Fixed64.Half`.
2. `TrySweep` returns the expected endpoint touch at distance
   `Fixed64.MaxValue`. Replace the target with a single-part compound
   containing the same centered cuboid, then a convex unit cube mesh
   (`MeshTestFixtures.CreateConvexCube()`). Both report a miss.
3. Shorten the path by one raw unit. The compound now hits. The public
   mesh sweep rejects both starts during local coordinate conversion
   before comparing hits. Only the compound isolates the equality error.

**Closeout.** On `f64701b1` with its workflow pins, the primitive hit
and the compound missed. With both local endpoints representable, a
point cast ending inside a triangle face and tangent sphere casts to
its edge and vertex all missed at maximum distance. Both shared-edge
admission cases failed. Relative CCD also missed the translated cube.
A separate face at X = 1 with radius 1 returned a hit almost one unit
early because the initial offset to the plane saturated. A slanted face
on 3x + 4y = 25 with radius 5 had a similar error even with representable
components. The projection of the offset was too large.

Gravitas now checks whether a hit has been accepted before comparing
distances. Equal distances retain the first accepted witness. Rejecting
a triangle leaves the next one eligible. Triangle features contribute
distances directly and the worker reconstructs the winning center on
the original chord. The worker uses the wide triangle solver if the
initial offset to the first vertex does not fit or if travel plus radius
reaches or exceeds `Fixed64.MaxValue`. At equality this prevents a rounded
projection from admitting a slanted face one raw unit beyond the endpoint.
Public sweeps still require both local endpoints to fit. Relative CCD can
use the wide solver for a synthetic endpoint outside the local frame.

FixedMathSharp `520905f9` independently failed all three maximum-distance
feature tests. Its wide solver now records root and feature presence
independently of the minimum distance. Land that change first and update
the Gravitas workflow pin. Recheck the
[endpoint regressions](../../tests/Gravitas.Tests/Queries/SphereSweepEndpointTests.cs)
when changing local frame conversion, triangle admission or root selection.

Nine of twelve Gravitas cases failed on the committed baseline. All twelve
and all three FixedMathSharp regressions now pass. Windows x64 and Linux
x64 (Ubuntu under WSL) each passed 10,262 Release and 10,123 ReleaseLean
Gravitas tests with full reported line, branch and executable method
coverage. All 14 replay fixtures agreed across those four runs. ARM64
awaits CI. FixedMathSharp passed 7,747 Release and 7,725 ReleaseLean tests
on Windows with full reported coverage, plus 49 Chronicler tests per build.
Both Linux builds passed the 87 focused geometry tests.

Six alternating Windows Release process pairs with tiering disabled
checked paths that already hit on HEAD. Median warm time per sweep went
from 115.4 to 113.8 ns for the compound and 46.80 to 46.78 µs for the
cube mesh over four units. The relative mesh sweep one raw unit below
maximum took 239.65 and 239.45 µs respectively. Each process used the
median of six batches after one warmup. All measured batches allocated
zero managed bytes on the calling thread. These controls do not measure
the cost of switching from local to wide arithmetic at the boundary.

<a id="grv-issue-212"></a>

### GRV-Issue-212 — Ground callbacks can invalidate an earlier CCD entry during preparation

**P1 · Fixed locally 2026-12-26** · Windows x64 Release on `2f13e0c9` with its
workflow pins. Register the target before the ground probe. Use a one-second
step with gravity, damping, air density and minimum speed zero.

1. In `SolidBody2DGroundingTests`, create a circle at (0, 5), then a ray
   selection probe at (0, 2) and a static floor. In
   `ContinuousCollisionDetectionTests.CreateCcdScenario`, use a sphere at (0,
   0, 5) with ground checks disabled, a sphere at (0, 2, 0) with both ground
   reaches set to 3 and an immovable sphere at the origin.
2. Call `CheckGround` on the probe and confirm support. On `OnGrounded(false)`,
   apply a +4 X impulse to the target. Set `GroundedDistanceRay` and
   `GroundDownDistanceOnAir` to zero.
3. No callback fires during `Simulate`. One fires during `LateSimulate`. The
   target reaches (4, 5) or (4, 0, 5), but the native point lookup at the
   endpoint returns no IDs. It should return the target once. Reversing
   registration order passes in both dimensions.

**Closeout.** Reproduced both misses on `80fc857f` with its workflow pins. The
probe changed a target whose original path was already in the candidate index.
All eight physical crossings also missed. The services now publish edits to
prepared paths before subsequent searches. Later bodies still prepare once on
their own turn. Support rechecks preserve completed motion.

Of 21 regression cases, 16 failed on the committed runtime. All 21 now pass. See
the
[crossing tests](../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.MovementCallbacks.cs)
and
[verification and costs](done/capacity-volleys-evidence.md#ground-callback-ccd-paths).
Reopen if a grounding edit makes a crossing depend on registration order,
changes a completed segment or integrates the same input twice.

<a id="grv-issue-211"></a>

### GRV-Issue-211 — Movement callbacks can leave an unobstructed path outside the CCD index

**P1 · Fixed locally 2026-12-26** · Windows x64 Release on `0cd1275f` with its
CI pins. A body reaches its new endpoint but a later CCD candidate lookup at
that point omits it. This occurs without an impact, independently of
[redirected collision response](#grv-issue-210).

1. In the original
   [3D](../../tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.TrajectoryPreparation.cs)
   and
   [2D](../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.TrajectoryPreparation.cs)
   `StopOutsidePreparedPath` cases, remove the wall. Keep the trigger sphere at
   (0, 0, 4) moving along +X. The mover starts at rest at the origin. In the
   trigger's `OnMoved` callback apply an impulse of 8 along +X, with and without
   first resetting the mover to Z = 8.
2. After the one-second step check X = 8 in 3D and X = 7 in 2D (the planar
   fixture keeps the default speed limit). Query the native candidate index at
   the committed endpoint. All four cases return no IDs. The mover must be
   discoverable once.
3. Reproduced on `2f13e0c9` with its workflow pins. A continuous source and a
   discrete target crossing at right angles also missed each other in 3D, planar
   and Mixed simulation. See the
   [callback regressions](../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.MovementCallbacks.cs).

**Closeout.** Immediate edits after preparation left the stored trajectory and
its lookup bounds stale. Publish the remaining path when `OnMoved` returns,
refresh affected candidate and partition entries, and retain the approach to
impact. Reopen on a missed crossing, duplicate ID, lost approach or repeated
integration. See
[verification and costs](done/capacity-volleys-evidence.md#callback-ccd-paths).
[Ground callbacks during preparation](#grv-issue-212) have a separate
reproducer.

<a id="grv-issue-210"></a>

### GRV-Issue-210 — Deflected continuous bodies pass through each other

**P1 · Fixed locally 2026-12-26** · Reproduced on clean `6f1374de` with its
workflow pins, Windows x64 Release, in pure 2D and pure 3D. A glancing static
hit changes a moving body's trajectory. Another mover can miss the redirected
segment when their original paths were disjoint. Reproduced on `0cd1275f` with
FixedMathSharp `520905f9` after the 059 changes. Both single-lane controls
passed.

1. Use a one-second step with gravity, drag, damping, minimum speed and ground
   queries disabled. Use mass 1, with maximum speed 16 in 3D and
   `Fixed64.MaxValue` in 2D. For signs −1 then +1, register a static circle of
   radius 1 at `(3/4, 3 × sign)` and a dynamic circle of radius 1/4 at
   `(-2, 2 × sign)`. Give both movers continuous detection and velocity
   `(8, 0)`. In 3D use spheres in X/Z at Y = 0. Use default materials.
2. Run `Simulate` and `LateSimulate`. The negative lane on its own deflects to
   approximately `(3.84, 0.88)`. With both lanes present, each records one
   impact. They finish at transverse coordinates +0.88 and −0.88, having
   crossed. Their mirrored tails must collide before they exchange sides.
   Discrete end poses are already separate.

Both translational fallbacks appended the redirected segment without replacing
its candidate bounds. Later movers searched the original lane. At the 3D
iteration limit, inserting the clamped path without reserving its slot also
returned the body twice. The original publication probe restored transverse
order (−0.815 and +0.815). The receiver handoff reset its own iteration count,
so collision order and outgoing velocities are the regression oracles.

Publish the clipped approach and new path together. Reserve the spatial slot to
suppress its original entry. The planar service already reserves and refreshes
both planar and Mixed candidates. A first straight stop can keep conservative
coverage only under the
[containment conditions](../site/guides/CONTINUOUS_COLLISION_DETECTION.md).
Recheck when changing candidate lifetime, movement callbacks, handoffs or
iteration limits. See the
[regression and timing results](done/capacity-volleys-evidence.md#redirected-ccd-paths).

<a id="grv-issue-208"></a>

### GRV-Issue-208 — Oblique sphere sweep against a moving cuboid reports a late impact

**P1 · Fixed locally 2026-12-25** · Found on `83c4d8bd` during the
[planar check](#grv-issue-207). Reproduced on clean `3ac79877`
with the workflow pins in Windows x64 Release.

1. In `ContinuousCollisionDetectionTests.DynamicRelativeSphereHit_ShouldNotConstructSyntheticEndpoint`,
   replace only the target sphere with
   `new LSCuboidCollider { Size = new Vector3d(1, 2, 2) }`.
   Set the target velocity to `new Vector3d(-3, 3, 0)`.
2. Keep the 1 Hz step, zero gravity, half-unit source sphere moving
   one unit right and the target at X = `Fixed64.MaxValue - 3/2`,
   two units ahead. The relative path is `(4, -3, 0)`. The source
   reaches the near face at one quarter of the step, with a lateral
   offset of 3/4 inside the face.
3. The hit reports source travel of `0.26341555593535304` instead
   of `0.25`. The original sphere-pair control passes.

The temporary endpoint shortened X travel to 3.5 units. In reverse,
travel was `1.1175775553565472` instead of `1.0606601717881858`.
A later sphere at 33/128 won the ordering comparison. At target velocity
`(-7, 6, 0)` the complete step missed the crossing. Separately, the
target's collider offset disappeared from the contact point even near
the origin. A 1/4-unit mount moved the reported X from −1.25 to −1.5.

`SolidBody` now translates the sphere and sampled geometry together
when needed in either direction. Contact offsets follow the target
body origin. Mesh casts use the wide triangle solver if the segment
cannot fit the local frame. [Regressions](../../tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.PiecewiseMovingPairs.cs)
cover ordering, both limits, offsets, shape restoration, multiple axes
and the full step. Recheck on changes to shape sampling, relative motion
or mesh coordinate conversions. See [verification](done/capacity-volleys-evidence.md#spatial-relative-endpoint)
and the separate [maximum-distance case](#grv-issue-209).

<a id="grv-issue-207"></a>

### GRV-Issue-207 — Moving planar box missed near the coordinate limit

**P1 · Fixed locally 2026-12-25** · Found on `e5ee1d05` during
[moving-box profiling](done/capacity-volleys-evidence.md#moving-box-admission).
Reproduced on clean `83c4d8bd` with its workflow pins, including
FixedMathSharp `22902693`, Windows x64 Release.

At 1 Hz with zero gravity, place a 1 × 2 moving box at X =
`Fixed64.MaxValue - 3/2` and a half-unit circle two units to its left.
Move the circle one unit right and the box three left. The gap closes
after 1/4 unit of source travel, with a left normal. The old sweep
rejected a relative endpoint half a unit above the limit. The complete
step recorded zero impacts for the circle. A reverse box sweep along
`(-4, 3)` returned `1.3170777796767652` instead of `1.25`.

`QueryDetection2D` keeps displacement and length through convex sweeps
in both directions. Circle and capsule intervals translate overflowing
axes by even raw counts to retain ties-to-even rounding. Contact points
return to the target frame after rounding. The [regressions](../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.PiecewiseMovingPairs.cs)
cover a full step, the circle control, boxes, polygons, capsules,
compound parts, initial overlap, misses and translated oblique contacts.
Recheck on changes to sweep bounds, interval interpolation or contact
rounding. [Verification](done/capacity-volleys-evidence.md#planar-relative-endpoint)
passed on Windows and Linux x64. The [spatial case](#grv-issue-208)
has its own regression and verification record.

<a id="grv-issue-206"></a>

### GRV-Issue-206 — Rejected compound inertia leaves the body moved

**P1 · Fixed locally 2026-12-24** · Found during the
[impact profile](done/capacity-volleys-evidence.md#impact-tick)
on `6c64edd9`. Reproduced on clean `d5851592` with its CI pins, Windows x64 Release.

1. Initialize a dynamic planar body at the origin. Use one compound circle
   of radius one at zero offset and unit scale. Set `Mass = Fixed64.MaxValue`.
2. Double the agent's local scale on all axes. Call
   `body.SetPosition(Vector2d.Right)` between steps.
3. Catch `InvalidOperationException` for the unrepresentable moment of inertia.
   The body had already moved to `(1, 0)`. It should stay at the origin.

The old code committed pose and geometry before applying mass to the new
shape. A failed calculation could leave stale inertia and partition membership.
All eight baseline cases failed across `SetPosition`, `SetRotation` and
`ResetPosition` in both dimensions, plus spatial `SetHeight` and
`UpdateRotation` with a compound unit sphere.

[Explicit pose changes](../site/guides/HOST_INTEGRATION.md#explicit-body-pose-changes)
now validate the required compound moment or local tensor using the candidate
geometry and effective pivot before waking the body or clearing motion.
Publication reuses that result and rotates spatial inertia into the accepted
orientation. Host-supplied scale remains the caller's responsibility.

[Regression tests](../../tests/Gravitas.Tests/Core/ExplicitPoseMassTests.cs)
check rejection, preserved motion or sleep, mass properties, geometry, pure
and mixed registration, queries and successful retry. In Windows x64 Release,
19 of 23 cases failed on the baseline and four controls passed. All 23 pass
with the fix. Keep the separate
[failed-scale test](../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.CenterOfMassMotion.cs)
for simulation-time rebuilds with an invalid scale still present.

Windows and Linux x64 each passed 10,068 Release and 9,929 ReleaseLean tests
with full reported line, branch and executable-method coverage. All 14 replay
fixtures matched across the four runs. ARM64 was not run locally.

Four alternating Windows x64 Release pairs against `d5851592` with tiering off
checked valid moves. In a gridless world with both dimensions enabled, move
unit-mass compounds with a single unit circle or sphere between X = 1 and 2.
Warm up 8,192 calls, then time four equal batches per launch. Median
`SetPosition` cost at unit scale was 1.54 → 1.54 µs planar and 8.42 → 8.23 µs
spatial. Alternating uniform scale between 1 and 2 took 3.94 → 2.53 µs and
12.00 → 10.85 µs respectively, with zero measured allocations throughout.
Four launch pairs of `volley-2d 1024 sync continuous` matched all 136 frames,
work and allocation counts. First impact still straddled the 10 ms budget.
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) remains active.

<a id="grv-issue-205"></a>

### GRV-Issue-205 — Planar strategy verifier stops before the projectile step

**P2 · Fixed locally 2026-12-21** · [Capacity Phase 1](done/capacity-reference-evidence.md#phase-1)

First seen on `1fb4fbd4`. Reproduced on clean `7d4f90b0` in Windows x64
Release with the [local-stack build](benchmark-signal-hardening-backlog.md#grv-benchmark-055).
Run `dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-2d 1024`.
Both the 256- and 1,024-actor verifier and soak runs stopped at the frame
44 launch check. Free travel would not clear the wall.

After [173](#grv-issue-173), [planar impulses](../../src/Gravitas/Core/2D/Bodies/SolidBody2D.Motion.cs)
honor the environment speed limit immediately. The planar scene inherited
7 units/s. A disposable probe measured 7 units/s after the unit-mass
projectile received +900 along X. At 60 Hz that allowed 0.117 units
against the required travel of more than 8.75. Changing only the scene
limit to 1,024 restored 900 units/s and about 15 units of free travel.
Both projectiles stopped at local X = 7.25 with zero X velocity in one
time-of-impact iteration each. All encounter impulses from +69 to −69
produced the intended velocities.

The [two strategy scenes](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-2d-strategy-workload)
now share their speed limit. The common configuration used by other
workloads and the runtime defaults are unchanged. Both dimensions passed
verification and recovery at 256 and 1,024 actors. Recheck free travel,
wall stops and encounter timing if the rate, impulse or speed policy changes.

<a id="grv-issue-204"></a>

### GRV-Issue-204 — Spatial rotational CCD can miss an enclosing solid sphere

**P2 · Fixed locally 2026-12-20** · [Rotational candidates](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#choose-rotational-candidates)

First reproduced on `18403411` on 2026-12-20 in Windows x64 Release.

Changing the authored origin can change whether an existing overlap
reaches rotational CCD. The discrete solver still responds, but the final
pose differs. Found while investigating [Benchmark 053](benchmark-signal-hardening-backlog.md#grv-benchmark-053).

**Reproduce.** Use a rectangular grid from (−8,−4,−8) to (8,4,8) at
32 Hz in ThreeD. Disable gravity, air density, damping and sleep. Use a
unit-mass dynamic sphere of radius ½, identity rotation, manual grounding,
continuous CCD, zero linear velocity and angular velocity +Y rad/s.
Register the source first and a bodyless solid sphere of radius 2 at
(1,0,0) second. Run Simulate and LateSimulate once per fresh world.

| Body origin | Shape offset | Explicit local COM | TOI iterations | Limit reached | Final sphere center (X, Z), rounded |
| --- | --- | --- | ---: | --- | --- |
| Zero | Zero | +X | 1 | Yes | (−1.192000, 0.000008) |
| +X | −X | Zero | 0 | No | (−1.190930, 0.068483) |

Both start with the same occupied sphere at zero and mass center at +X.
The corresponding planar circles both took one iteration and finished at
the same center.

**Isolation.** In the second world, call `OverlapSphereAgainstStaticAll`
at +X with all layers, excluding the source and triggers. Radius 1½
returned zero hits. Radius 2 returned one. Both query volumes intersect
the solid. [TryBuildSurfaceOverlapHit](../../src/Gravitas/Queries/3D/GravitasQuery3DService.Circle.cs)
rejected the first because the nearest surface is two units away.
Admitting just that concentric target in a disposable build restored
the first world's iteration count, limit flag and center exactly.

**Correction.** The static search used distance to the nearest surface
as a rejection test even inside a solid. The preliminary radius check
could also discard the ends of tall shapes. Use bounds and solid overlap
for admission, then rank hits by relative surface anchors. A rotated box
can reuse a face witness safely inside the search radius. Containment
and borderline cases use the exact box test. Open and concave meshes
retain triangle semantics.

**Recheck.** On committed `e1d854c4` the probe reproduced both rows and
five regression cases failed before runtime edits. Both layouts now
return one hit at radius 1½ and reproduce the first row exactly. The
same physical result holds with a stationary kinematic target. Replay
hashes repeat within each authored layout. Tests also cover off-center
ordering, tangency and one-raw-unit separation, rotated corners, tall
primitives, compound gaps, closed hulls, triangle surfaces and a witness
outside the representable world range.

**Cost.** Windows x64 Release, .NET 10.0.16, tiering off. In the second
layout query radius ½ at +X, excluding the source and triggers. Place 16
bodyless targets together ¾ unit farther along X, or at +X for enclosing
spheres. Use radius ½ for spheres and height-6 capsules, unit boxes
aligned or rotated 45° about Y, and radius 2 for enclosing spheres.
Prime once, warm 40 calls and measure 512 per process in baseline,
fix, fix, baseline order, reversing workload order for the last two.

| Query | Baseline median (µs) | Fixed median (µs) |
| --- | ---: | ---: |
| Sphere | 161–164 | 86–87 |
| Enclosing sphere (0 → 16 hits) | 78–82 | 92–96 |
| Aligned box | 28 | 31–32 |
| Rotated box | 54 | 54–56 |
| Capsule | 163–166 | 130–135 |

All measured queries allocated zero bytes on the calling thread. With
eight radius-½ spheres 1¾ units above +X, full steps took 194–195 µs
before and 155–161 µs after (medians). A 4,096-step recheck after
the same warmup found one 304-byte allocation on measured step 43 in
both builds and zero bytes on every other measured step. These local
controls do not settle Benchmark 053.

**Verification, 2026-12-21.** Windows x64 passed 9,955 Release and
9,816 ReleaseLean tests with full reported line, branch and executable
method coverage. Linux x64 under WSL passed 1,338 and 1,336 focused
tests respectively. The extra rotated-edge assertions passed separately
in both configurations on both systems. With Chronicler pinned to
`c3158ce9`, all four x64 captures matched each other and the committed
runtime across 14 shared fixtures and 79 frames. ARM64 was outside this
local comparison.

Reopen if an enclosing solid disappears from rotational candidate
selection or these equivalent starts diverge. Keep search-bound
optimization and ambiguous interval stops under Benchmark 053.

<a id="grv-issue-202"></a>

### GRV-Issue-202 — Exhausted replay order leaves a failed collider in lookup

**P2 · Fixed locally 2026-12-20** · [Host contract](../site/guides/HOST_INTEGRATION.md#collider-registration-capacity)

First reproduced on `13c135c2` on 2026-12-19 with an accelerated counter.

In a fresh TwoD world register one body, then advance the private
`ColliderRegistry._nextReplayOrder` to `int.MaxValue` in a disposable
probe. This substitutes for the preceding registration churn. Register
two bodyless circles at X = −½ and +½. The first takes slot 1. The next
throws for `replayOrder = -2147483648` after reserving slot 2.
`TryGetById(2)` returns true for the failed collider whose ID is −1.
With the ordinary seed both registrations succeed.

**Recheck.** On committed `19a59d6f`, both the circle and sphere
reproducers failed before runtime edits on Windows x64 Release. Lookup
returned the failed instance in slot 2 while the live count stayed at
two. The shared registry reserved a slot before the collider rejected
the wrapped order. Body initialization could also publish a dynamic slot
before reaching that check.

**Resolution.** The shared registry reserves `int.MaxValue` for exhaustion.
The last issued order is `int.MaxValue - 1`, one earlier than the old
unchecked boundary, so one-based supplier keys fit. Renumbering live
colliders would change retained contact keys. Both dimensional preflights
now reject exhaustion before committing body or collider state. The
registry checks again before inserting into a new or recycled slot.
Retry throws `OverflowException` until the owning registry resets.

[Regression tests](../../tests/Gravitas.Tests/Core/ColliderReplayOrderTests.cs)
accelerate only the counter. They verify live order and lookup, body
counts and pose, lifetime, static-surface links, ordered attachment stays,
solver-cache hashes, recycled slot retries and recovery after a world
reset. Reopen if a rejection publishes state, alters a retained identity
or changes the outcome of a subsequent retry.

**Local verification · 2026-12-20.** Windows x64 passed 9,947 Release
and 9,808 ReleaseLean tests with no skips and 100% reported line, branch
and executable-method coverage. Windows and Linux x64 each passed 696
focused Release and 690 focused ReleaseLean tests. All four replay
captures matched the committed baseline across 79 frames in 14 fixtures.
Hosted ARM64 verification remains open for this fix.

On Windows x64 Release, a reused circle or sphere completed 1,024
registration, step and deactivation cycles after 256 warmups with
0 B peak allocation per cycle on the calling thread for both baseline
and fix. Timings for cold 64-body registration varied across runs,
so no throughput conclusion was drawn.

### Dimensional physics audit — 2026-12-19

The audit used `60712f33` on develop. The follow-up probes for 175 and
198–200 used `1d545e34` with identical runtime source and the same
in-memory Lean compilation method.
The [hardening plan](2026-12-19-dimensional-physics-parity-and-hardening-plan.md) owns sequencing.
The [audit evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#audit-evidence) distinguishes
in-memory source probes and existing Release binaries. The source probes
used a rectangular grid from (−8,−4,−8) to (16,4,16), 4 Hz, zero gravity,
air density, damping, minimum speed and restitution velocity threshold
unless specified. A step runs Simulate then LateSimulate. Decimal results
summarize Q32.32 observations.
Use raw inputs and physics-derived bounds for regressions.

### Dimensional physics closures — 2026-12-20

The [native verification table](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#native-verification)
links each parity phase below to its develop push. The eight native test jobs and replay
comparison passed for each commit. Reopen an issue if its reproducer
fails on any supported lane. Later phase checks for support selection
still apply.

<a id="grv-issue-201"></a>

### GRV-Issue-201 — A planar CCD receiver misses a trigger at its final pose

**P1 · Fixed and CI verified 2026-12-20** · [Phase 10 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-evidence)

On Windows x64 Release at `53561e89` and with the Phase 2 fixes, run the
planar relay from issue 176 in TwoD or Both with no 3D population. Use
a rectangular grid from (−16,−16,−16) to (16,16,16). After the three
circles, add a bodyless radius-½ trigger at X = 4½, Z = ¾. Count the
receiver's OnTriggerEnter calls. After one complete step the awake
receiver has raw X 19864223747 and Z zero. It overlaps the trigger but
receives no enter. No swept trigger behavior is needed to see this miss.

For a discrete control, leave the relay awake, omit the force and call
ResetPosition on the receiver at that exact raw X before the step. It
receives one enter. The equivalent sphere relay with manual grounding at
Y zero also receives one, both moving and stationary.

On `4bda373c` the moving receiver also missed the trigger in Mixed,
a tangent solid contact and a ray through only the final cells. A
stopped or budget-clipped handoff could lose the same enter. Shape
publication had consumed the pose change before the full rebuild
could detect stale grid membership. The collider now carries the
refresh forward to discrete pair discovery. Require one enter,
continued stay, exit on separation and matching query results.

<a id="grv-issue-203"></a>

### GRV-Issue-203 — Oblique position correction loses free-axis separation

**P1 · Fixed and CI verified 2026-12-20** · [Phase 10 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-evidence)

On `4bda373c`, overlap two unit-mass radius-3 circles or spheres at
X/Z (0,0) and (3,4). Lock the second body's Z translation (planar
PositionY), use manual grounding, disable gravity and start at rest.
Project the relative displacement onto the original normal after one
step. Planar separation increased by 0.822282 instead of 0.99 and
spatial separation by 0.657826 instead of 0.792. The same loss occurs
with a radius-6 sphere at (0,4½,0) and a radius-1 planar slab at
(4,0), half-thickness ½. A lighter second body increases the deficit.

The solvers used directional inverse mass for the displacement and
then projected the displacement again. The shared correction uses
the permitted normal and the body's inverse mass, with one common
travel limit for both participants. Require the requested normal
repair where feasible, locked-axis stability, free-axis center of
mass, no added velocity and bounded grazing travel in either order.

<a id="grv-issue-188"></a>

### GRV-Issue-188 — Spatial grounding moves a frozen vertical axis

**P1 · Fixed and CI verified 2026-12-20** · [Phase 8 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8-evidence)

At 4 Hz put a 12×2×12 static floor at (0,−1,0), with gravity zero.
Use a sphere of radius ⅛, offset +⅛ Y, origin height ¼, PositionY
frozen, Ray mode and both distances one. The grounded origin moves to
zero after one frame. On `6cf88498` both the ray and swept sphere moved
the locked origin. The height write now respects PositionY for automatic
and manual support. The witness survives and the unlocked control snaps.

<a id="grv-issue-191"></a>

### GRV-Issue-191 — StepOffset persists without affecting motion

**P2 · Fixed and CI verified 2026-12-20** · [Phase 8 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8-evidence)

The audit found a discarded endpoint calculation. By `6cf88498` that
arithmetic was gone, but the public field still changed checkpoints and
hashes. At X/Y translations zero and six, values zero and one gave identical
quarter-unit descents and different replay hashes. The field is removed.
Legacy keyed records load without it and new saves omit it. Migrate
[spatial hashes and probe settings](../MIGRATION.md#remove-stepoffset-and-check-grounding-filters).

<a id="grv-issue-196"></a>

### GRV-Issue-196 — Automatic grounding and explicit support disagree on eligibility

**P2 · Fixed and CI verified 2026-12-20** · [Phase 8 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8-evidence)

In TwoD disable layer 0 against itself with a 1×1 false matrix.
Place an 8×1 static box at (0,−½) and a radius-½ circle at (0,1).
Use probe distances two, up +Y in planar coordinates and minimum dot ½.
Automatic grounding succeeds while QuerySupport returns NoSupport.
On `6cf88498` automatic probes in both dimensions bypassed the matrix,
hierarchy and linked suppression. They now require physical pair admission.
Sleep and restore regressions cover both losing the current support and
admitting an earlier one. Automatic probes still reduce one witness per
owner. Explicit planar support can select another eligible part.

<a id="grv-issue-185"></a>

### GRV-Issue-185 — Planar joint impulse projects inverse mass twice

**P1 · Fixed and CI verified 2026-12-20** · [Phase 7 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-7-evidence)

At 4 Hz use a static anchor at zero and a unit-mass body at (1,1)
with PositionY frozen. Register a distance-one joint at both origins,
suppress linked collision and run one solver iteration. Applied magnitude
1.3254833985 gave X velocity −0.4686291497 instead of −J/√2 ≈ −0.9372583.

On `2874ea60` the impulse used directional mobility again after the row
denominator. The solver now applies inverse mass and projects free
velocity once. Diagonal, axial, fully locked, off-center torque and
rotating slider regressions cover the change.

<a id="grv-issue-186"></a>

### GRV-Issue-186 — Aligned spatial fixed and hinge joints lose angular constraints

**P1 · Fixed and CI verified 2026-12-20** · [Phase 7 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-7-evidence)

At 4 Hz align a side-two cube and a static radius-⅛ sphere at zero with
identity frames, suppressed linked collisions and manual grounding.
Drive a radius-½ sphere from (−2.5,0,0.75) with +16 X force, unit masses,
zero friction and gravity. Both Fixed and local-X Hinge solved three rows
and left forbidden Y angular speed ≈ 2.436063. Direct aligned solves also
retained unit Y spin.

Reproduced on `2874ea60`. Keeping velocity rows at alignment still left
0.181 rad/s after a late contact. Each pure island now solves contacts
before joints. The five locked-axis impacts stop and free hinge twist
survives. Recheck exact opposition, quaternion sign and striker
registration order when changing island ordering.

<a id="grv-issue-193"></a>

### GRV-Issue-193 — Planar joints accept irrelevant limits

**P2 · Fixed and CI verified 2026-12-20** · [Phase 7 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-7-evidence)

Register Pin with Slider(1,1). The payload survives but the solver
emits pin rows only. Weld with Distance also registered on `2874ea60`.

Registration and loading now reject incompatible limits. Pin accepts
angular limits, Weld accepts only unrestricted limits. The same
[compatibility rules](../site/guides/DIMENSIONS.md#joint-limits-and-drives)
govern ragdoll assembly and motor edits. Migrate invalid records before
loading. A rejected update preserves the joint cache and sleeping state.

<a id="grv-issue-200"></a>

### GRV-Issue-200 — Planar motor damping amplifies spin at the target

**P1 · Fixed and CI verified 2026-12-20** · [Phase 7 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-7-evidence)

Pin a dynamic unit-mass radius-½ circle to an identical static anchor at
zero with coincident identity frames and linked collisions suppressed.
Set angular target zero, drive strength 1, maximum impulse 100 and initial
dynamic angular velocity +1 rad/s. Call JointSolver2D.Solve repeatedly
without applying cached impulses or advancing pose. At damping 2 the first
two solves gave −2 then +4 rad/s. At 1 the sign alternated at unit speed
through six solves. At ½ the first two results were −½ and +¼.

Reproduced directly and in full steps on `2874ea60`. The old row fed
current velocity back twice. Spatial motors could skip braking entirely.
Both dimensions now damp the requested velocity implicitly. With an
adequate cap, gains ½, 1 and 2 stop the isolated row at one, two and six
sweeps, including a subsequent warm solve. Retain the per-row,
per-iteration cap when changing the drive.

<a id="grv-issue-175"></a>

### GRV-Issue-175 — Reattaching an external GridWorld loses collisions

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 1](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-1)

Attach without ownership to a grid from (-8,-4,-8) to (8,4,8). Step two
unit-radius, unit-mass dynamic shapes at X = 0 and 1 with gravity off.
Deactivate both, dispose, reattach to the same world and repeat. The first
body moved to X ≈ −0.495 for two circles and −0.396 for two spheres or a
sphere and a planar circle. On reuse all three stayed at zero and cleanup
threw ObjectDisposedException. Reset before disposal prevented the failure
in the spatial control.

**Live registration variant.** Use the grid bounds above and default
settings except for TwoD or ThreeD. Register a bodyless unit circle or
sphere at zero. Step and dispose while it is live. Reattach and register its
replacement before stepping. Both handles report ID 0. Deactivating the
old handle threw ObjectDisposedException in both dimensions, but the
replacement still reported active while its voxel's static count fell
from one to zero.

**Verification.** Reproduced on committed runtime `d2b608b3`. Disposal now
uses the same service cleanup as reset before releasing world ownership.
The [regressions](../../tests/Gravitas.Tests/Runtime/BorrowedWorldRecoveryTests.cs)
compare fresh and reattached contacts, then check stale removal, queries,
wake and slot reuse. Retained bodies cannot edit or evict a replacement
after their collider is rebound as bodyless. Recheck both dimensions and
Mixed if registration, voxel removal or pool ownership changes.
See [Phase 1 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-1-evidence--2026-12-19).

<a id="grv-issue-176"></a>

### GRV-Issue-176 — Both can starve planar CCD handoffs

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 2](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-2)

At 1 Hz in Both, set maximum speed 30, restitution threshold zero and TOI
budget 2. Register continuous unit-mass radius-½ circles at X = 0, 2, −5
in that order. Sleep the first two and drive the last with +10 X force.
The receiver ended at raw X 19864223747 after two planar iterations.
Adding the equivalent independent sphere relay consumed both iterations
in 3D. Planar iterations fell to zero, the limit flag was set and raw X
stayed 8589934592. Give each independent service its full budget in
ProcessQueuedContinuousCollisionHandoffs. Retain the shared Mixed limit
from GRV-Issue-007.

**Verification.** The two-iteration controls reproduced the loss on `53561e89`.
[Relay tests](../../tests/Gravitas.Tests/Runtime/ContinuousCollisionIsolationTests.cs)
compare each native budget, limit flag, position, velocity, trigger count
and ray distance with its isolated control at limits one and two. Mixed
keeps the shared causal limit. The Both fixture passed the native comparison.

<a id="grv-issue-177"></a>

### GRV-Issue-177 — Mixed pairs still act after switching to Both

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 2](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-2)

In Mixed place a radius-½ sphere at Y = ¾ on a bodyless 4×4 planar
box at Y = 0 with half-thickness ½. Step, sleep the sphere, step, switch
to Both and step again. Removing the box emits a Mixed exit and wakes
the still sleeping sphere. Inactive Mixed pairs are absent from the
authoritative hash. Retire them in deterministic order at the mode
transition. Check both RuntimeMode assignment and ApplySettings, then
verify fresh entry on reactivation and no subsequent cross-mode effects.

**Verification.** Both paths left one live pair on `53561e89`. The
[transition tests](../../tests/Gravitas.Tests/MixedDimensions/MixedResponseTests.ModeTransition.cs)
cover ordered exits, wake effects, observer errors, removal, ID reuse
and fresh entry across repeated departures. An independent review probe
also delivered a stale exit to slot zero after a standalone service reset
and rebind. Both native physics services now reject unilateral resets
while Mixed pairs are live.

<a id="grv-issue-178"></a>

### GRV-Issue-178 — Rejected ragdoll registration leaves collision suppression

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 3](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-3)

In TwoD register dynamic and static unit circles at X = 0 and 1.
Between Simulate and LateSimulate register those links, no joints and
SuppressAllLinks. Activation throws on the role change. RegisteredRagdollCount
is zero but ShouldExcludeLinkedCollision returns true. Both constraint
services publish suppression and owned joints before activation can fail.
Preflight the entire operation, including aggregate ID capacity and pose
admission. Verify failed registration leaves filters, links, joints, IDs and
hash unchanged. GRV-Issue-167 covered individual joint capacity.

On `a6a90d00` both dimensions leaked the filter without joints and
retained one joint with a valid first edge. The
[registration tests](../../tests/Gravitas.Tests/Constraints/AtomicRagdollRegistrationTests.cs)
cover rejection, retry, overlapping suppression owners, retiring endpoints,
capacity and slot reuse. The
[activation tests](../../tests/Gravitas.Tests/Constraints/RagdollActivationAdmissionTests.cs)
cover failed parent conversions and projected geometry. The runtime
checks the entire batch before publishing host poses or constraints.

<a id="grv-issue-179"></a>

### GRV-Issue-179 — Replay omits ragdoll collision topology

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

In TwoD register unit dynamic circles A, B, C at X = 0, 1, 6.
Compare jointless SuppressAllLinks ragdolls on A/B and A/C. Both initially
hashed to 297c9777130bb5a8cc1e76e6673af30b in the audit setup. A stayed
at zero versus moving to X ≈ −0.495 on the next frame. Spatial spheres
at X = 0, ½, 4 also gave equal then divergent hashes in Release.
Hash ordered live link and owned joint identities in the constraint
services. Test actual suppression and distinguish topology before stepping.

**Verification against `13c135c2`.**
The baseline also missed ownership differences between identical joints.
Both native services now hash ordered live link ordinals, owned joint IDs
and policies. Jointless graphs differ before contact and suppression
matches their actual membership.

<a id="grv-issue-180"></a>

### GRV-Issue-180 — Manual grounding transition disappears on resume

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

SetManualGrounding then ClearManualGrounding on a sphere or planar
circle. Save into a fresh matching shell. WasGrounded is true and both
hashes agree immediately. One frame later only the uninterrupted body
retains true and the hashes differ. Reproduced in JSON and independently
in Release with JSON and MemoryPack. Preserve the pending capture flag in
both body records and hashes. Extend Populate_ShouldRestoreWasGroundedTransitionState
through the next steps and cover an already edited destination.

**Verification against `13c135c2`.**
The pending capture now survives JSON and Standard MemoryPack in both
dimensions. Fresh and reused destinations match the next steps. Missing
keys clear a previous capture. The shared JSON fixture also checks
`WasGrounded` against uninterrupted motion.

<a id="grv-issue-181"></a>

### GRV-Issue-181 — Ragdoll hydration wakes restored links

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

Register an active jointless ragdoll, sleep a link, then serialize and
populate the unchanged ragdoll. The link wakes. Observed on two planar
links with JSON and a single spatial link in Release with both transports.
RagdollRuntime.RecordData in both dimensions runs activation, also
overwriting joint enablement and imposing roles. Separate hydration from
activation. Preserve valid saved sleep, roles and disabled joints, and
reject contradictory compositions before resuming.

**Verification against `13c135c2`.**
Bodies own roles and sleep. Joint population restores counts and filters
without waking endpoints. Ragdoll records validate roles without activating
the graph. Tests cover disabled and enabled destinations, stale handles and
the disabled 3D motor's zero target, previously changed to identity on load.

<a id="grv-issue-182"></a>

### GRV-Issue-182 — Free rotation translates an offset center of mass

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 5](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-5)

At 4 Hz use a unit circle and sphere of mass one, each offset +1 X,
with no drive, gravity or drag. Apply angular impulse equal to the planar
moment of inertia or one about spatial Y. Linear velocities stayed zero
but world COM moved from +X to approximately (0.968912, 0.247404) and
(0.822064, 0, −0.569395). Advance the free COM and derive the authored
origin throughout discrete and swept rotation. Assert stationary COM to
the justified fixed-point rounding bound.

**Verification against `7dcab6ad`.**
In free spin the dynamic mass center now stays fixed to the rounding
bound. Translation, repeated turns, locks and restored spins use the
same pivot. Centered shapes with an offset mass hit intermediate arc
obstacles as movers and targets in pure and Mixed paths. Offset round
shapes that spin in place miss those obstacles. Kinematic commands
continue to move the host origin.

<a id="grv-issue-183"></a>

### GRV-Issue-183 — Symmetric planar face collision leaves closing velocity

**P1 · Fixed and CI verified 2026-12-20** · [Phase 6](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-6)

At 4 Hz use side-two squares at X = 0 and 3, the second static.
Set mass one, free yaw, zero friction and bounce threshold, then apply
+16 X force. Incoming speed 4 became +2.4 for restitution zero and +0.8
for unit restitution, both with zero spin. Rotation-locked controls gave
the expected 0 and −4.

Reproduced on `8f59937b` through direct response and full frames. The
coupled solve now returns 0 and −4 with zero spin for both yaw settings.
Regression coverage includes asymmetric loads, one-end lift, repeated
impacts, constrained motion and scalar friction. See
[Phase 6 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-6-evidence--2026-12-20).

<a id="grv-issue-184"></a>

### GRV-Issue-184 — Planar island iterations erase elastic rebound

**P1 · Fixed and CI verified 2026-12-20** · [Phase 6](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-6)

At 4 Hz drive a unit circle of mass one from the origin with force
(16,16) into static side-two boxes at (3,1) and (1,3). Set restitution
one, friction and threshold zero. One iteration returned (−4,−4).
Two and six returned (0,0).

Reproduced on `8f59937b` with both wall orders. All planar pairs now
capture motion and arms before island warm starts, support seeding and
joints. Both orders return (−4,−4) at one, two and six iterations and
separate on the next frame. See
[Phase 6 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-6-evidence--2026-12-20).

<a id="grv-issue-187"></a>

### GRV-Issue-187 — Contradictory recorded direction changes drag

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

At 4 Hz move a mass-one 4×1×1 cuboid at +1 X with gravity off and
empirical linear drag ½. Save with density zero. Change only LinearDirection
from +X to +Y in JSON, populate and set density one. Both loads show
velocity (1,0,0), then X speed becomes 0.875 versus 0.5. Reject inconsistent
moving state or derive it unambiguously before drag. Check both transports,
angular direction and speed signs, preserving valid capped values and
rest history from GRV-Issue-173.

**Verification against `13c135c2`.**
Both transports now reject contradictory moving directions and inconsistent
speeds, including an overflowing spatial diagonal. Missing moving directions
derive from velocity. Rounded caps, lower pending limits, valid rest history
and the next driven step have matching controls.

<a id="grv-issue-198"></a>

### GRV-Issue-198 — Hashing before dimension suspension changes later replay hashes

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 2](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-2) · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

In two identical Mixed contexts register a bodyless unit sphere at
(−1,0,0) and unit circle at zero. Set the circle as the sphere's parent.
Call ComputeReplayHash in only one context, switch both to ThreeD without
stepping and hash both twice. Each result repeated, but the contexts
disagreed. Reversing parentage and switching to TwoD also failed.

At the audit baseline GravitasReplayHashService prepared ordinals only for running dimensions.
An active child can therefore hash a suspended parent's previously assigned
ordinal or the missing-reference value. Both constraint services also write
unconditionally. Define suspended graph inclusion in Phase 2 and prepare
every referenced identity consistently. Require equal hashes regardless
of earlier reads, then compare resumed frames. Repeat with suspended joint
endpoints and recycled slots after canonicalizing their representation.

**Verification.** All four Mixed or Both to pure transitions disagreed on
`53561e89`. [Suspension tests](../../tests/Gravitas.Tests/Determinism/SuspendedDimensionReplayTests.cs)
now agree across read histories, suspended joints, slot reuse and resumed
steps. Phase 4 repeated all four controls with canonical joint endpoints.
Both phases passed the shared fixtures on all eight native lanes.

<a id="grv-issue-199"></a>

### GRV-Issue-199 — Equal replay hashes conceal different support winners

**P1 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4) · [Phase 8](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8) · [Phase 11](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11)

Initialize a unit-mass radius-½ circle at planar (0,2) with GroundedDistanceRay
and GroundDownDistanceOnAir both 3. Register bodyless unit circles at X = −½
then +½, height zero. In one run add a temporary support at X = 8 before
the left one and deactivate it before adding the right. Live order matches
but the left/right IDs change from 1/2 to 2/1. Starting hashes matched.
One step produced ground normal X ≈ +⅓ versus −⅓ and different hashes.
QuerySupport with up +Y, reach 3 and minimum dot ½ also reversed the winner.

Repeat in ThreeD with spheres, body origin (0,2,0), local offset +½ Y,
identity rotation, Ray mode and supports on the X axis. Hash before calling
CheckGround, then step. Starting hashes matched again, but normal X was
+½ versus −½ and subsequent hashes differed.

Use canonical live order for authoritative ties after physical ranking.
Compare selected support, normal, ordered events and subsequent frames after
churn and restore. Review documented collider-ID ties separately for public
queries and record any migration. Keep this distinct from joint endpoint
encoding in [194](#grv-issue-194) and pair eligibility in [196](#grv-issue-196).

**Verification against `13c135c2`.**
After slot reuse the nearest eligible tie now follows live registration
order in both dimensions, including planar contact ties after physical
ranking. Planar support queries share the new order. Ordinary geometry
queries retain ID ties. Phase 8 repeated the tie checks after exclusions,
readmission, ID reuse and restore. The [Phase 11 checks](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11-evidence)
repeat the ID reuse case with synchronous and bounded spatial support.
Both dimensions agree with automatic grounding under matching probe policy.

<a id="grv-issue-189"></a>

### GRV-Issue-189 — Reset retains an interrupted fixed step

**P2 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 1](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-1)

On a fresh context call Simulate, Reset, then set RuntimeMode to TwoD.
The clock resets to zero but the change rejects because _fixedStepOpen
remains true. Reproduced on committed runtime `d2b608b3`.

**Verification.** Reset closes the interrupted step and discards pending
topology work for retired registrations. The
[context tests](../../tests/Gravitas.Tests/Runtime/GravitasWorldContextTests.cs)
replace settings and register immediately while preserving the nested
callback guard. A [bounded sweep](../../tests/Gravitas.Tests/Queries/BoundedSweepSphereTests.cs)
now sees a newly registered floor without a preliminary frame. Recheck
these boundaries and [cleanup failures](../../tests/Gravitas.Tests/Support/Coroutines/GravitasCoroutineServiceHardeningTests.cs)
if phase or callback ordering changes. See [Phase 1 evidence](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-1-evidence--2026-12-19).

<a id="grv-issue-190"></a>

### GRV-Issue-190 — Bound settings can disagree with the simulation clock

**P2 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 2](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-2)

Set a context to 4 Hz, then call context.Settings.SetFrameRate(32).
Settings reports 32 while the context still runs at 4. Both values feed
replay. Route bound changes through one context operation and preserve
standalone settings setup. Check step-boundary rejection and one change
notification with synchronized rate and delta.
The existing [elapsed-wait test](../../tests/Gravitas.Tests/Runtime/GravitasWideClockTests.cs)
changes rate between Simulate calls without LateSimulate. Document the
breaking change, retain its elapsed-time assertions across complete steps
and verify rejection through both context and bound settings during a step.

**Verification.** On `53561e89` the clock stayed at 4 Hz and both setters
accepted mid-step edits. [Bound rate tests](../../tests/Gravitas.Tests/Runtime/BoundFrameRateTests.cs)
cover clock publication, hook ordering, isolated contexts, released
settings and both rejection paths. The wait now spans complete 4, 2 and
4 Hz steps.

<a id="grv-issue-192"></a>

### GRV-Issue-192 — COM edits bypass mass-property publication safeguards

**P2 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 5](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-5)

On the baseline the explicit setter assigned the offset in both dimensions
and woke the body before inertia refresh. ResetCenterOfMassFromCollider changed
the override without the matching wake path. Compare change and reset
on a sleeping constrained body, including failed inertia preparation.
Apply the mass mutation boundary to both operations. Check rejected edits
leave inertia, pose, wake state and caches intact.

**Verification against `7dcab6ad`.**
Throwing inertia calculations exposed changed offsets after failed
assignment and reset in both dimensions. Both operations now prepare
inertia before publishing ownership, invalidate contact, joint and CCD
state, then wake and synchronize membership. Tests cover rejected edits,
sleeping changes, repeated explicit values, retained pose and registration
and checkpoint ownership.

<a id="grv-issue-194"></a>

### GRV-Issue-194 — Joint replay includes allocator-local collider identities

**P2 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

On the baseline Joint2D and Joint3D ContributeReplayHash wrote BodyA.Collider.Id and
BodyB.Collider.Id despite the canonical ordinal contract. Compare equal
live registrations and endpoint order after different temporary collider
lifetimes. Encode canonical endpoints, audit dynamic and joint ID semantics
separately and version the affected sections. Verify equivalent next frames.

**Verification against `13c135c2`.**
After temporary bodyless registration, both dimensions now agree on joint
endpoints and subsequent frames. Joint and ragdoll issuance history still
distinguishes future command targets. Match dynamic retirement order as
well. Equal current hashes cannot predict the next free body slot.

<a id="grv-issue-195"></a>

### GRV-Issue-195 — Settings saver cannot represent hashed pooling policy

**P2 · Fixed 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

PhysicsSettings.ContributeReplayHash includes PoolingEnabled.
The baseline PhysicsSettingsSaver.CreateSettings could not represent false and defaulted to
true. Compare a disabled-pooling context with an otherwise identical
restored context. Preserve the policy through a compatible optional field
or justify moving it out of authoritative identity. Check legacy defaults.

**Verification against `13c135c2`.**
The baseline ignored a false JSON value. The appended nullable field
preserves false in both transports. Omitted JSON and an eleven-member
MemoryPack payload captured on the baseline retain the enabled default.

<a id="grv-issue-197"></a>

### GRV-Issue-197 — Serialization guide lists stale body hash versions

**P3 · Corrected 2026-12-19, CI verified 2026-12-20** · [Phase 4](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-4)

Compare the Hash Schema section in SERIALIZATION.md with
SolidBody.ReplayHash.cs and SolidBody2D.ReplayHash.cs. The baseline guide listed
8 and 5 while the writers used 9 and 6 respectively. Recheck the record
table, hash summary and migration guidance at each schema change.

**Verification against `13c135c2`.**
The guide and migration notes now distinguish the previous emitted
versions (9 and 6) from the new spatial and planar versions (10 and 7).
The replay root stays at 3. Constraint, joint and joint cache sections
advance to 2 in both dimensions.

<a id="grv-issue-174"></a>

### GRV-Issue-174 — Release ZIPs can contain local assemblies and stale frameworks

**P1 — Fixed 2026-12-15.** At `f852f3d0` on Windows x64 with SDK 10.0.405,
the helper used GitVersion for filenames but inherited the shell's source
mode for compilation. It archived every directory under the normal build
output, including files left by older target frameworks. Consumers could
receive development assemblies under a stable version.

To reproduce, use a disposable checkout named `Gravitas` on `develop` with
siblings Chronicler `0f0b7e4`, FixedMathSharp `d261756`, SwiftCollections
`0f3a534` and GridForge `8bea20e`. In a fresh PowerShell process, run

```powershell
$env:UseLocalLsfStack = 'true'
$env:DisableTransitiveProjectReferences = 'true'
$env:DOTNET_PROCESSOR_COUNT = '1'
$env:BuildInParallel = 'false'
New-Item -ItemType Directory -Force src/Gravitas/bin/Release/net8.0 | Out-Null
Set-Content src/Gravitas/bin/Release/net8.0/stale.txt 'obsolete marker'
./.assets/scripts/set-version-and-build.ps1
```

The script exited successfully. All four supported ZIPs labeled 4.0.0
contained `Gravitas/0.0.0-grv-local-lsf` in `Gravitas.deps.json`. A fifth
ZIP contained the obsolete marker.

The [release helper](../../.assets/scripts/set-version-and-build.ps1) now
builds isolated profiles with published dependencies and validates both
frameworks before copying archives. With conflicting source, MemoryPack,
version and output settings, it produced four ZIPs and restored the caller's
settings. The 14 Standard and 13 Lean dependency DLLs bundled for .NET
Standard matched the restored package hashes. Suppressing the Lean dependency
manifest with `GenerateDependencyFile=false` stopped validation and preserved
the four previous ZIP hashes. Reopen if an unsupported framework, local
identity or mismatched profile ships, or a failed build replaces prior ZIPs.

<a id="grv-issue-173"></a>

### GRV-Issue-173 — Planar bodies ignore the environment speed limit

**P2 — Fixed 2026-12-14.** Present at `43676bda` and reproduced at `eb3468dd`.
In separate 1 Hz Mixed worlds, place a unit-mass sphere or circle at X = −4
with a clear path, continuous collision enabled, gravity, air density and
damping zero, and the default `MaxSpeed` of 7. Apply force 8 along +X and
run `Simulate` and `LateSimulate` once. The sphere reached X = 3. The circle
reached X = 4 because planar speed refresh only applied a low-speed cutoff.
Both now reach X = 3. High-speed CCD fixtures now set their limits explicitly.

Planar motion limits the combined velocity after drive and dissipation,
including immediate impulses and response. The exact squared-length check
and inward rounding keep the result inside the disk on repeated refresh.
Yaw has its own signed clamp. Handoff validation uses the same endpoints.
Joint rows limit one shared impulse before either body changes and cache
the applied value. An infeasible support seed falls back to ordinary sweeps.
See the [migration notes](../MIGRATION.md#check-planar-speed-limits).

Loading also used to apply a newly reduced limit early in 3D. Save at speed
5 after lowering the limit to 2, then add −3 on that axis. Uninterrupted
motion reached +2 while restored motion reached −1. Both dimensions now
retain recorded motion until refresh unless frozen axes change the velocity
or the record lacks a populated speed. The checkpoint format is unchanged.

**Verification.** With local FixedMathSharp `aa6b616`, Release passed 9,295
tests and ReleaseLean passed 9,183, both with 100% reported line, branch
and executable method coverage. Both built for `netstandard2.1`. All eight
replay captures (63 frames per configuration) matched the baseline byte for
byte. [Body speed tests](../../tests/Gravitas.Tests/Core/BodySpeedLimitTests.cs)
cover the original sweep, impulses, extreme components, rounding, restore
and handoffs. Reopen for a limit overrun, repeated clamping drift, or a
different post-load trajectory under matching settings.

**Step cost.** Compared `eb3468dd` with the fix on Windows x64, i7-9700K,
.NET 10.0.16 Release, local stack, affinity mask 16, tiering disabled.
Run a 60 Hz TwoD world with 64 awake unit-mass unit circles, sleep disabled,
an 8×8 grid at four-unit spacing and zero gravity, air density and damping.
Each step apply a linear impulse equal to target minus current velocity,
alternating target sign, then call `Simulate` and `LateSimulate`. Measure
that entire sequence with `Stopwatch` and thread allocation counters.
After 64 warmups take the median of 257 steps, then the median across
four launches per build in ABBA BAAB order.

| Target | Before | After |
| --- | ---: | ---: |
| (3, 4) within the limit | 392.0 µs | 393.4 µs |
| 32 coincident pin pairs, opposing ±1 X, linked collisions suppressed, eight solver iterations | 732.0 µs | 738.2 µs |
| (6, 8) on all 64 bodies, now limited to speed 7 | 391.0 µs | 412.5 µs |

Median warm allocation was 0 B in every launch. The last workload deliberately
changes every trajectory. A separate run before the final restore-only changes
measured 389.5–409.2 µs before and 411.9–414.5 µs after for the saturated
case. The smaller control differences varied between runs. Revisit scaling
if hosts frequently saturate large populations.

<a id="grv-issue-172"></a>

### GRV-Issue-172 — Rotated Mixed join trips the interval assertion in Debug

**Resolved** — 2026-12-11. P3. Both cuboid and hull variants reproduced on
Windows x64 at Gravitas `23955639` and FixedMathSharp `1e1c8fa` before and
after the runtime upgrade from .NET 10.0.11 to 10.0.16. They reproduced
again at Gravitas `deaca11b` and FixedMathSharp `63b8f59` on .NET 10.0.16.

```powershell
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj -c Debug -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1 -p:BuildInParallel=false --filter 'FullyQualifiedName~RotatedPartialJoin_ShouldRetainFiniteSupportsAndReplayFreeAngularMotion'
```

A height band covering the entire vertical edge yields the unit interval
`[0, 1]`. FixedMathSharp represents that interval as its default unclipped
value. `StaticSurface2D.MixedHeightContains` passed it to `Contains`, whose
Debug assertion requires clipped bounds. With assertions compiled out, the
default zero bounds made both comparisons zero and admitted the point.
Gravitas now accepts the whole interval directly and uses exact rational
comparison for clipped bands. Reopen if a full band asserts, a partial band
admits an out-of-band witness, or either rotated replay diverges.
[Rotated and unequal-height regressions](../../tests/Gravitas.Tests/CollisionHandling/JoinedStaticSolidMixedTests.cs)

The local-stack Debug run passed 346 joined-solid and shared-replay tests,
including finite support and repeated eight-frame motion for both shapes.
Release and ReleaseLean passed 8,894 and 8,795 tests respectively with full
reported line, branch, and executable-method coverage. All three profiles
matched the 63 shared replay frames from the pre-fix Release captures and
the checked-in fixtures.

<a id="grv-issue-171"></a>

### GRV-Issue-171 — Native exit callback exceptions interrupt collider removal

**Resolved** — 2026-12-11. P2. Confirmed without attachments against the
frozen pre-feature Release build at `1ff49259` and with attachments at
`8dbcaa74`. See the
[attachment closeout](done/2026-12-06-body-relative-collider-attachments-plan.md#phase-4--review-and-closeout).

In a pure 2D or pure 3D context at 4 Hz with zero gravity and air density,
register a dynamic radius-½ circle or sphere and a concentric bodyless target
of the same shape. Use a trigger for one run and a static collider for another.
Run one fixed step to establish a native pair. Subscribe to the target's
`OnTriggerExit` or `OnContactExit` with a handler that throws a known
`InvalidOperationException`, then call `Deactivate()` on the dynamic body.

In all four runs, the call propagated the handler's exception while the
body's collider stayed active, queryable, and registered at its original ID.
The 2D service's dynamic body count fell from one to zero while the body
still reported active. The 3D count stayed at one after the pair was
removed. A second `Deactivate()` completed teardown in each run.

A native exit handler previously unwound pair retirement before body,
collider, and partition registration cleanup. Removal now collects callback
failures, attempts the remaining eligible native and Mixed exits in
deterministic order, and retires attachment overlaps after clearing the
registration. It then rethrows the first exception with its original stack.
Lifetime checks protect replacement registrations and pairs when a callback
resets the world. Reopen if a throwing exit leaves a stale registration or
pair, reorders valid exits, or alters a replacement registration.
[Removal regressions](../../tests/Gravitas.Tests/CollisionHandling/ColliderRemovalNotificationTests.cs) ·
[Notification contract](../site/guides/COLLISION_PIPELINE.md)

All four original regressions reproduced at `4e339086`. The final Release
and ReleaseLean runs passed 8,894 and 8,795 tests, respectively, with full
reported line, branch, and executable-method coverage. Both profiles
matched all 63 replay frames against the checked-in fixtures and the
attachment closeout captures. DocFX passed with warnings treated as errors.

On Windows x64 with .NET 10.0.16, a paired spot check against `4e339086`
timed only `Physics2DBenchmarks.DeactivateOverlappingPairOwners`. Each
of three baseline/candidate launch pairs had 40 warmups and 61 measured
iterations per launch on one i7-9700K core. Launch medians were 232–233 µs
before and 230–246 µs after for 64 owners, and 1,389–1,499 µs before and
1,455–1,525 µs after for 1,024 owners. The median paired changes were
+2.7% and +0.9%, respectively, with variable tails. Both builds returned
the expected survivor counts and measured 0 B allocated on the calling
thread throughout the timed intervals.

### GRV-Issue-170 — Final tensor damping rounding can raise rotational energy

**Resolved** — 2026-12-09. Reproduced on pre-feature `9e1b3e3a` and on
`1d944ed0` using the local LSF stack on Windows x64, .NET 10.0.11.

Use a spatial cuboid of size (1, 32, 1) and mass 3/2, rotated about +Z by
π/12, with Z rotation frozen. Set 64 Hz, zero gravity and air density, and
ambient damping to raw 64. Set angular velocity to (+1, 0, 0) using the
internal collision velocity update and prepare one motion token before
gyroscopic integration. The baseline produced raw (4,294,967,296, 1, 0).
Evaluating ωᵀIω with the actual world tensor and integer raw values gives a
Q96 increase of 1,179,438,696,738,113,023,019.

The impulse is one raw unit. Coordinate rounding removed none of the +X
spin and introduced +Y spin along a coupled inertia axis. The same failure
occurred in unconstrained 3D, on a 3D body in Mixed, and with ground angular
friction. Four raw units could also increase energy. A two-raw-unit impulse
provided a control that already reduced energy and kept its exact velocity.

The shared angular tensor response now checks the exact energy of the
rounded candidate against the incoming velocity. An energy-increasing
candidate leaves the incoming velocity in place. The check uses the stored
tensor and covers ordinary and wide impulses. Reopen if the exact energy
increases across tensor dissipation or a valid ordinary candidate changes.
[Tensor response](../../src/Gravitas/Core/3D/Bodies/SolidBody.Motion.cs) ·
[Exact energy regressions](../../tests/Gravitas.Tests/Core/SolidBodyDissipationTests.cs)

Release (8,812 tests) and ReleaseLean (8,715 tests) passed with complete
reported line, branch, and executable-method coverage. Both profiles matched
all 63 replay frames from the issue 169 captures. The v3 default trajectory
and ordinary damping controls passed.

The 64-body reset-and-step comparison used baseline–candidate–candidate–baseline
launch order, 1,536 warmup frames after setup, and 31 samples of 32 frames on a
single core of a Windows x64 i7-9700K. Baseline and final candidate launch
medians were 2.048–2.076 and 2.015–2.045 ms for `DefaultDamping`,
2.174–2.204 and 2.134–2.139 ms for `GroundedCombined`, and 4.658–4.685 and
4.622–4.692 ms for `FrozenAnisotropic`. All velocity outputs matched and warm
allocation was 0 B. Tails varied, including one 8.15 ms candidate p95 for
`FrozenAnisotropic`. The comparisons cover the ordinary paths.
[Workload](../../tests/Gravitas.Benchmarks/Core/BodyDissipationBenchmarks.cs)

### GRV-Issue-169 — Legacy 3D drag loses representable decay before bounding

**Resolved** — 2026-12-08. Reproduced on pre-feature `9e1b3e3a` and again
on `7bff58e1` using the local LSF stack on Windows x64, .NET 10.0.11.

Use 4 Hz, zero gravity and ambient damping, a mass-one spatial body, and
unit initial +X velocity. Step once through `Simulate` and `LateSimulate`.

- A compound with 64 coincident radius-4096 spheres, unit density, and a
  linear coefficient of one raw unit returns `Fixed64.MaxValue` from
  `GetFrontalArea`. X speed was raw 3,758,096,384 (7/8). The complete
  additive area gives decay π/16 and X speed raw 3,451,652,440.
- A single radius-4096 sphere with density 2⁻¹⁷ and coefficient 2⁻¹⁶
  retained its full X speed of raw 4,294,967,296. The coefficient-density
  product rounds to zero when staged. The complete decay π/2048 gives X
  speed raw 4,288,378,899.

The shared spatial empirical drag path recovers oversized compound and mesh
area internally and evaluates the complete product when staged rounding loses
the decay. The public scalar area and ordinary staged rounding are preserved,
including when an aggregate area or coefficient-density product is exactly
`Fixed64.MaxValue`. The regressions also cover a 2 Hz final-step rounding loss
and a mesh with 192 facing sheets of area 2²⁴ each. Reopen if these exact
retentions change, public area stops saturating, or ordinary v3 and replay
controls diverge. The 2D path already retains wide measures. This issue covers
empirical drag, including the shared radial angular term.
[Drag path](../../src/Gravitas/Core/3D/Bodies/SolidBody.Motion.cs) ·
[Regressions](../../tests/Gravitas.Tests/Core/SolidBodyDissipationTests.cs)

Release (8,805 tests) and ReleaseLean (8,708 tests) passed with complete
reported line, branch, and executable-method coverage. Each profile preserved
all 63 replay frames from the collider reconfiguration closeout. The v3
default-trajectory regression and the exact-`MaxValue` controls passed.

The ordinary 64-body `LinearDrag` and `AngularDrag` reset-and-step workloads
kept identical velocity output and allocated 0 B after warmup. Linear launch
medians varied in both directions. In a quiet single-core angular rerun, the
baseline launch medians were 2.34–2.47 ms and the candidate was 2.33–2.43 ms.
Each launch used 3,000 warmup frames and 31 samples of 96 frames. The timings
cover ordinary decay on the local Windows x64 i7-9700K host.
[Workload](../../tests/Gravitas.Benchmarks/Core/BodyDissipationBenchmarks.cs)

### GRV-Issue-168 — Timed grounding suppression does not survive restore

**Resolved** — 2026-12-06. Reproduced against v3.0.0 (`58771f9b`) on Windows x64
with .NET 10 and published dependencies in both profiles.

`SolidBody.SkipGrounding` recorded and hashed the flag that disabled automatic
grounding. Its expiry lived in a pending coroutine outside both the record and
replay hash. This left automatic probes disabled after restore and let equal
replay hashes conceal different future grounding results.
[Grounding code](../../src/Gravitas/Core/3D/Bodies/SolidBody.Grounding.cs) ·
[Recording code](../../src/Gravitas/Core/3D/Bodies/SolidBody.Serialization.cs) ·
[Replay hash](../../src/Gravitas/Core/3D/Bodies/SolidBody.ReplayHash.cs)

1. Create two identical 3D worlds at 1 Hz with zero gravity. In each, use
   `World.TryAddGrid` to register a grid from `(-16, -16, -16)` to
   `(16, 16, 16)`. Put a default sphere body at the origin and a static cuboid
   of size `(8, 1, 8)` at `(0, -0.5, 0)`. Give the cuboid layer 1 and set the
   ground check mask to layer 1. Verify both bodies start grounded.
2. Call `SkipGrounding(Fixed64.One)` on the source. Run `Simulate` and
   `LateSimulate` once in each world, then use `JsonRecordSerializer` to
   serialize the source body and populate the matching body.
3. Step both worlds and call `CheckGround()` on both bodies. At frame 2 the
   source is grounded and the restored body remains airborne through frame 10.
   Both should resume probing at the same time.

Two related probes used the same setup. One- and two-second skips produced equal
replay hashes after frame 1 and different grounding results at frame 2. A
negative duration cleared grounding immediately, then threw `ArgumentException`
from the next step and left probes suppressed with no pending coroutine.

The body now records and hashes pending durations and active deadlines. Negative
durations reject before changing support. A new request replaces the previous
wait, and manual grounding, teardown, and context reset cancel it. Old flag-only
snapshots resume probes at the next eligible check. The fix is independent of
[shared timing evaluation](2026-12-06-shared-simulation-timing-evaluation.md).
Reopen if the same timeline and ordered inputs produce different probe timing
after restoration.

Release and ReleaseLean passed their full test and coverage gates on Windows
x64 using published dependencies. JSON and Standard MemoryPack preserve pending
and fractional deadlines. Existing replay fixtures without skips still match.
[Grounding regressions](../../tests/Gravitas.Tests/Core/SolidBodyGroundingTests.cs)
·
[Timing record validation](../../tests/Gravitas.Tests/Serialization/BodyTimingSerializationTests.cs)

### Earlier resolutions

| Issue                                                                                                                                                                                           | Resolved/closed | Outcome                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        | Evidence                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                        |
| ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="grv-issue-167"></a>GRV-Issue-167 | 2026-12-06 | Fixed. The joint table and endpoint index now reject IDs at or above `1 << 30` before publishing registration state. At that boundary, the old capacity-doubling loop wrapped to zero and stopped making progress. | [Timeout regression](../../tests/Gravitas.Tests/Constraints/ConstraintEndpointJointIndexTests.cs). With ID `1 << 30`, this test timed out after 5 seconds on `a307fbbb` on Windows x64. It now expects an `OverflowException` and checks both endpoints remain unregistered. |
| <a id="grv-issue-166"></a>GRV-Issue-166 | 2026-12-03 | Fixed in GridForge. Voxel attachment rejects an already attached partition before its parent or callbacks can change. This preserves 3D, 2D and mixed memberships and pool counts across worlds, including voxels with identical indices. After removal completes the collision service can reuse the instance. On Windows x64, releasing add and removal state separately reduced the cost of ownership versus the original unguarded code to about 4–5 ns per plain attach/remove and 3–6 ns per pooled physics cycle across both targets. Attaching 4,096 preconstructed partitions allocated 0 B. | [Attachment and reuse regressions](../../tests/Gravitas.Tests/Partitions/PhysicsPartitionAttachmentTests.cs), [host contract](../site/guides/HOST_INTEGRATION.md#context-and-grid) and [original reproducer](https://github.com/mrdav30/Gravitas/blob/f46313f81236446faf742c3d241381fdcfafd2db/docs/feature-work/issue-tracker.md#grv-issue-166). |
| <a id="grv-issue-165"></a>GRV-Issue-165 | 2026-12-03 | Fixed. All three projected-circle queries follow live 3D partition memberships across role edits, detachment and collider ID reuse. Removing the last membership hides the collider. Restoring a membership publishes its current X/Z bounds. On Windows x64, a last-membership remove/re-add followed by a point query in a 200-collider scene took 6.10 µs versus 5.34 µs on `9b43f612`. The measured cost was accepted. The complete moving-body step plus query took 211.62 µs versus 211.66 µs, with zero warm allocations. | [Membership regressions](../../tests/Gravitas.Tests/Queries/ProjectedCircleMembershipTests.cs), [host contract](../site/guides/QUERY_SERVICES.md#3d-queries) and [original reproducer](https://github.com/mrdav30/Gravitas/blob/9b43f61292f7a77ec2153ba94ddf6651fafa66d9/docs/feature-work/issue-tracker.md#grv-issue-165). |
| <a id="grv-issue-164"></a>GRV-Issue-164 | 2026-12-02 | Closed by decision. Maintain `net10.0` and `netstandard2.1` in Standard and Lean. .NET 8 and 9 hosts are outside the support matrix. On those targets the standard package can restore successfully and throw `TypeLoadException` before `new PhysicsLayer(7)` returns. | [Original package reproducer](https://github.com/mrdav30/Gravitas/blob/ba02ce400d4aa915ca63c984c8153242dd22cae5/docs/feature-work/issue-tracker.md#grv-issue-164) and [host compatibility](../site/guides/GETTING_STARTED.md#1-install-a-package). Reopen if the supported host matrix expands to .NET 8 or 9, or if the formatter failure reproduces on .NET 10 or with matching .NET Standard 2.1 assets. |
| <a id="grv-issue-163"></a>GRV-Issue-163 | 2026-12-02 | Fixed. Mesh, polygon and compound lookups use Chronicler's element-index guard. Negative indices and indices at or above the element count throw `ArgumentOutOfRangeException` with the caller's argument name and rejected value. On `09f242cd`, both compound colliders returned a nonexistent ID for `GetPartId(PartCount)`, and reading a vertex at its count reached the backing array. | [Shape and compound regressions](../../tests/Gravitas.Tests/Colliders/ColliderElementAccessTests.cs), [mesh regressions](../../tests/Gravitas.Tests/Colliders/PhysicsMeshTests.cs) and [migration notes](../MIGRATION.md#collider-element-indices). |
| <a id="grv-issue-162"></a>GRV-Issue-162 | 2026-12-02 | Fixed. A lifecycle hook handle removes only the entry created by its registration. Removing a hook by owner frees the name immediately, and keeping its old handle alive does not retain the removed callback. | [Registration regressions](../../tests/Gravitas.Tests/Runtime/LifecycleHookHandlerTests.cs). On `5303f09b`, disposing the old handle suppressed an identical replacement (zero calls instead of one). The replacement now runs until its own handle is disposed. |
| <a id="grv-issue-161"></a>GRV-Issue-161 | 2026-12-02 | Fixed. JSON and standard MemoryPack validate restored indices before assigning a layer. Invalid values such as -1 and 32 can no longer alias layer 31 or 0. Valid scalar and array payloads retain their wire format. Hosts using unmanaged or nullable binary layouts must migrate. | [Regression tests](../../tests/Gravitas.Tests/Serialization/PhysicsLayerSerializationTests.cs), [host migration](../MIGRATION.md#saved-collision-layers) |
| <a id="grv-issue-160"></a>GRV-Issue-160 | 2026-12-02 | Fixed. Both 3D raycasts test colliders in resident cells whose closed bounds touch the segment, including shared grid faces and edges. Sparse holes contribute no candidates. Seven seam cases failed on `f10a2561`. The initial 2.60 µs increase for a warm oblique hex all-hit ray on .NET Standard 2.1 was accepted for complete cell coverage. Sharing the exact product comparison with FixedMathSharp then reduced candidate traversal from 4.61 to 3.70 µs on that ray. In six paired Windows x64 runs, the final public query measured 20.62 µs versus 20.61 µs on the original code. All measured queries allocated zero bytes after warmup. | [Raycast regressions](../../tests/Gravitas.Tests/Queries/GravitasQuery3DServiceRaycastTests.cs), [query contract](../site/guides/QUERY_SERVICES.md#3d-queries) and [original reproducer](https://github.com/mrdav30/Gravitas/blob/f10a25612ffc3d77b3f02f885e389ddfd942d8ac/docs/feature-work/issue-tracker.md#grv-issue-160). |
| <a id="grv-issue-159--positive-scalar-face-fixtures-request-unrepresentable-grid-centers"></a><a id="grv-issue-159"></a>GRV-Issue-159                                                           | 2026-11-28      | Fixed. On GridForge `878be646abf5`, 44 Gravitas tests failed during grid registration at the positive scalar face. Fixtures now request representable centers. Grid-backed queries and simulations that need the outermost positions use a near-unit X spacing with a last center one raw unit below `Fixed64.MaxValue`. Original poses, endpoints and expected witnesses are preserved. Local Release (8,576) and ReleaseLean (8,499) passed strict coverage. The 62 affected cases and controls passed in both configurations on the develop CI source pins. | [Near-face lattice](../../tests/Gravitas.Tests/Support/ScalarFaceGrid.cs), [surface and closest-point assertions](../../tests/Gravitas.Tests/Colliders/ColliderSurfaceDomainTests.cs), [public sweep, candidate and host CCD assertions](../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.CurvedScalarLimits.cs)                                                                                                                                                                                                   |
| <a id="grv-issue-158"></a>GRV-Issue-158                                                                                                                                                         | 2026-11-23      | Mitigated. Skip redundant VSTest session-artifact postprocessing only on Linux ARM64 until the SDK ships the upstream directory-open flag fix. Exact-pin local Release/Lean coverage and replay pass. Hosted run 45312541465 passes all eight native validation lanes and the full replay comparison.                                                                                                                                                                                                                                                          | [RCA, validation and removal criteria](done/2026-11-23-linux-arm64-vstest-artifacts-rca.md)                                                                                                                                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-157"></a>GRV-Issue-157                                                                                                                                                         | 2026-11-13      | Fixed. Pure 2D kinematic bodies preserve accepted scalar yaw when the host orientation still represents it. At 16 Hz the former quaternion round trip changed raw yaw from 123456789 to 123456772 on the first idle step. Native coverage includes translation and angular clipping, parent edits, and restore.                                                                                                                                                                                                                                                | [Native stationary and host rotation regressions](../../tests/Gravitas.Tests/Physics2D/Physics2DSimulationTests.cs)                                                                                                                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-156"></a>GRV-Issue-156                                                                                                                                                         | 2026-11-10      | Fixed. Connected movable bodies sleep together after their individual quiet thresholds in pure 2D, pure 3D, and coupled mixed contacts. Wake propagation and queued motion remain effective.                                                                                                                                                                                                                                                                                                                                                                   | [Reproducer, regressions, duration results, and timing](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-156-implementation)                                                                                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-155"></a>GRV-Issue-155                                                                                                                                                         | 2026-11-10      | Fixed. Timestep-aware joint correction and a shared spatial impulse ceiling restore all original six-link ragdoll duration bounds at 32/60 Hz and six passes, with replay and warm allocation checks.                                                                                                                                                                                                                                                                                                                                                          | [Regressions, workload results, and cost](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-155-implementation)                                                                                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-154"></a>GRV-Issue-154                                                                                                                                                         | 2026-11-10      | Fixed. Coupled flat cuboid response preserves both original supports and upper-floor clearance in the centered 100:1 spatial stacks at 32 and 60 Hz.                                                                                                                                                                                                                                                                                                                                                                                                           | [Trace, regressions, and validation](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-154-implementation)                                                                                                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-153"></a>GRV-Issue-153                                                                                                                                                         | 2026-11-10      | Fixed. Coupled positional translation keeps both planar support depths within bounds during settling and connected wakes at 32 and 60 Hz.                                                                                                                                                                                                                                                                                                                                                                                                                      | [Trace, regressions, and validation](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-153-implementation)                                                                                                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-152"></a>GRV-Issue-152                                                                                                                                                         | 2026-11-09      | Fixed. Coupled normal loads preserve both planar support interfaces for centered and offset 10:1 and 100:1 top loads.                                                                                                                                                                                                                                                                                                                                                                                                                                          | [Reproduction, implementation, and validation](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-152-implementation)                                                                                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-151"></a>GRV-Issue-151                                                                                                                                                         | 2026-11-09      | Fixed. Finite cuboid face witnesses and coupled support response preserve both interfaces under the 100:1 top load.                                                                                                                                                                                                                                                                                                                                                                                                                                            | [Implementation and validation](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-151-implementation)                                                                                                                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-150"></a>GRV-Issue-150                                                                                                                                                         | 2026-11-09      | Fixed. 3D pair shells release endpoints on return to the pool after separation notifications. The service clears pair snapshots and solver work lists after use, and grounding releases temporary query hits after selecting support.                                                                                                                                                                                                                                                                                                                          | [Live-context regression](../../tests/Gravitas.Tests/CollisionHandling/CollisionPairLifecycleHardeningTests.cs) fails on `c0b055e0` and passes with pooling on and off. The 1,024-actor 3D soak replay and all 10,240 frame allocation records match Phase 3. Warm mesh steps and 64-body ray and swept-sphere probes allocated 0 B before and after.                                                                                                                                                                           |
| <a id="grv-issue-149"></a>GRV-Issue-149                                                                                                                                                         | 2026-11-09      | Fixed: Clear the occupied body and pair snapshot slots after the outer 2D grounding refresh. Reusable capacity and nested callback ranges are preserved.                                                                                                                                                                                                                                                                                                                                                                                                       | [Live-context regression](../../tests/Gravitas.Tests/Physics2D/SolidBody2DGroundingTests.cs), [soak finding](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#retained-managed-memory). The retired body, collider and agent are collectible after 1,024 empty steps. Both 2D strategy traces and the 1,024-actor soak replay and per-frame allocations match their baselines. The 64- and 1,024-pair warm step probes allocated 0 B before and after, with overlapping timing ranges across three launches per variant. |
| <a id="grv-issue-125---isolated-native-access-violation-during-mesh-inertia-benchmarking"></a><a id="grv-issue-125"></a>GRV-Issue-125                                                           | 2026-10-30      | Investigation closed, not reproduced: Retained the existing raw-output mitigation; bounded frozen/current inertia and separate CLR-host replays pass. Historical native causes remain unproved.                                                                                                                                                                                                                                                                                                                                                                | [Closeout](done/2026-10-30-benchmark-host-and-native-crash-closeout.md#grv-issue-125)                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-111---local-stack-benchmark-hosts-can-omit-fixedmathsharp-compile-references"></a><a id="grv-issue-111"></a>GRV-Issue-111                                                      | 2026-10-30      | Fixed: Canonical project discovery and exact local dependency references preserve stock validation and CLI choices. Enabled diagnostics optimization in its declared Lean configuration; source/package launcher probes and real Release/Lean jobs pass.                                                                                                                                                                                                                                                                                                       | [Closeout](done/2026-10-30-benchmark-host-and-native-crash-closeout.md#grv-issue-111)                                                                                                                                                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-148---closed-convex-mesh-containment-is-missed-for-mixed-circle-and-capsule-slabs"></a><a id="grv-issue-148"></a>GRV-Issue-148                                                 | 2026-10-30      | Fixed: Select exact whole-hull contact for contained mixed circles and complete capsule slabs, preserving finite witnesses, materials, compound identity, query/CCD admission and existing planar mobility.                                                                                                                                                                                                                                                                                                                                                    | [Closeout](done/2026-10-30-mixed-curved-slab-containment-closeout.md), [host-step and witness regressions](../../tests/Gravitas.Tests/CollisionHandling/ConvexMeshCurvedSlabContainmentTests.cs)                                                                                                                                                                                                                                                                                                                                |
| <a id="grv-issue-147---closed-convex-mesh-containment-is-missed-for-cylinders"></a><a id="grv-issue-147"></a>GRV-Issue-147                                                                      | 2026-10-30      | Fixed: Select exact whole-hull finite-cylinder contact for interior/boundary centers, preserving exterior and open/Concave surface behavior. Exact early certification reduces common contained-step cost; mixed curved-slab containment remains tracked as #148.                                                                                                                                                                                                                                                                                              | [Closeout](done/2026-10-30-convex-mesh-cylinder-containment-closeout.md), [host-step and witness regressions](../../tests/Gravitas.Tests/CollisionHandling/ConvexMeshCylinderContactTests.cs)                                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-146---joined-mixed-capsule-contacts-can-eject-a-body-along-an-unrelated-axis"></a>GRV-Issue-146                                                                                | 2026-10-28      | Fixed: Choose coherent exact native/finite-cut responses for capsules, spheres and zero-core capsules; retain independent regions, actual suppliers, overlap events and selected-only recovery. The small measured warm correctness cost was explicitly accepted.                                                                                                                                                                                                                                                                                              | [Closeout](done/2026-10-15-static-surface-continuity-and-heightfield-plan.md#grv-issue-146-closeout)                                                                                                                                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-144---context-reset-retains-ended-collider-references-in-reusable-storage"></a><a id="grv-issue-144"></a>GRV-Issue-144                                                         | 2026-10-29      | Fixed: Reset releases registry, response, grounding and CCD reference tails across 2D/3D/Mixed while preserving reusable capacity and the existing 24-byte clock-token allocation. Normal-step clearing is unchanged.                                                                                                                                                                                                                                                                                                                                          | [Closeout](done/2026-10-29-context-reset-reference-closeout.md), [lifetime regressions](../../tests/Gravitas.Tests/Runtime/ContextResetLifetimeTests.cs)                                                                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-145---post-step-3d-queries-can-read-the-pre-response-collider-pose"></a><a id="grv-issue-145"></a>GRV-Issue-145                                                                | 2026-10-29      | Fixed: Publish corrected 3D poses and spatial membership after response bookkeeping; remove repeated coverage checks while preserving solver snapshots, replay observations and zero warm allocations. Remaining measured cost retained under delegated judgment. Light follow-up aligns 2D membership publication while retaining immediate recovery geometry.                                                                                                                                                                                                | [Closeout](done/2026-10-29-post-step-query-pose-closeout.md), [3D query regressions](../../tests/Gravitas.Tests/Queries/PostResponseQueryPoseTests.cs), [2D publication regressions](../../tests/Gravitas.Tests/Physics2D/ResponsePosePublication2DTests.cs)                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-143---completed-3d-queries-retain-their-last-excluded-collider"></a><a id="grv-issue-143---query-services-retain-retired-colliders-through-reusable-scratch"></a>GRV-Issue-143 | 2026-10-26      | Fixed: Released query source/exclusion, 2D/mixed candidates, all-dimensional batch-hit and 3D trace references at completion/reset, including exceptions. Replacing outputs releases prior hits without hidden tails; current caller results, batch preparation, counters and capacity remain intact.                                                                                                                                                                                                                                                          | [Buffer lifetime regressions](../../tests/Gravitas.Tests/Queries/QueryBufferLifetimeTests.cs), [source lifetime regressions](../../tests/Gravitas.Tests/Queries/QuerySourceLifetimeTests.cs): 48 GC/ownership cases; exact full coverage, unchanged replay and zero warm allocation. Detailed validation follows Phase 8 in the continuity plan.                                                                                                                                                                                |
| <a id="grv-issue-142---single-mesh-cylinder-response-can-select-a-covered-triangle-diagonal"></a>GRV-Issue-142                                                                                  | 2026-10-19      | Fixed: Reused exact filled-surface cylinder reduction for trusted patches, rejecting covered diagonals while preserving real perimeters, independent surfaces and isolated-triangle behavior.                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-142---single-mesh-cylinder-response-can-select-a-covered-triangle-diagonal)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-141---recentered-rotated-mesh-pieces-lose-exact-authored-shared-vertices"></a>GRV-Issue-141                                                                                    | 2026-10-18      | Fixed: Preserved exact authored mesh frames across collision, queries, CCD, bounds and mass; the documented ordinary-contact cost was explicitly accepted.                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-141---recentered-rotated-mesh-pieces-lose-exact-authored-shared-vertices)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-140---convex-2d-single-contacts-discard-finite-witnesses-consumed-by-shape-sweeps"></a>GRV-Issue-140                                                                           | 2026-10-18      | Fixed: Reused paired finite manifold anchors in 2D single contacts and shape sweeps, preserving classification, normals, depths and deterministic order.                                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-140---convex-2d-single-contacts-discard-finite-witnesses-consumed-by-shape-sweeps)                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-139---adjacent-2d-convex-pieces-introduce-frictionless-join-resistance"></a>GRV-Issue-139                                                                                      | 2026-10-29      | Fixed: Public StaticSurface2D joins exact filled-piece boundaries through pure/mixed response and CCD, with independent events/materials, certified recovery and transactional restore. Undeclared pieces remain independent.                                                                                                                                                                                                                                                                                                                                  | [Closeout](done/2026-10-15-static-surface-continuity-and-heightfield-plan.md#phase-14-closeout)                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-138---explicit-drag-and-angular-damping-can-reverse-motion-and-add-energy"></a>GRV-Issue-138                                                                                   | 2026-10-16      | Fixed: Bounded drag at rest and damping at its tensor-aware energy minimum after driving inputs; dissipative guarantees require nonnegative coefficients.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-138---explicit-drag-and-angular-damping-can-reverse-motion-and-add-energy)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-137---angular-ground-friction-can-reverse-rotation-and-add-energy"></a>GRV-Issue-137                                                                                           | 2026-10-16      | Fixed: Bounded grounded linear/angular friction after driving inputs, preventing reversal and energy injection while preserving constrained anisotropic residual spin.                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-137---angular-ground-friction-can-reverse-rotation-and-add-energy)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-136---query-only-automatic-grounding-can-retain-an-unsupported-sleeping-body"></a>GRV-Issue-136                                                                                | 2026-10-15      | Fixed: Validated cached query-only support before skipping sleeping motion, waking on lost/changed witnesses while preserving callback ownership and accepting the shared measured cost.                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-136---query-only-automatic-grounding-can-retain-an-unsupported-sleeping-body)                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-135---sleeping-dynamic-bodies-can-remain-suspended-after-static-support-disappears"></a>GRV-Issue-135                                                                          | 2026-10-15      | Fixed: Woke sleeping bodies when established physical support dependencies changed or vanished, preserving legitimate sleep; the measured correctness cost was accepted.                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-135---sleeping-dynamic-bodies-can-remain-suspended-after-static-support-disappears)                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-134---untouched-3d-pairs-retain-stale-contact-notifications-after-separation"></a>GRV-Issue-134                                                                                | 2026-10-15      | Fixed: Revalidated stale contacts and delivered separation after culled checks; late-step tokens also repair late-only 2D/mixed cleanup without replay-clock changes.                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-134---untouched-3d-pairs-retain-stale-contact-notifications-after-separation)                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-133---adjacent-mesh-collider-rims-alter-frictionless-seam-crossing-response"></a>GRV-Issue-133                                                                                 | 2026-10-29      | Fixed: Public StaticSurface removes artificial rims only across declared exact eligible mesh joins. Native response/CCD preserve finite boundaries, actual suppliers and member identity; lifecycle, replay and restore are verified.                                                                                                                                                                                                                                                                                                                          | [Closeout](done/2026-10-15-static-surface-continuity-and-heightfield-plan.md#phase-14-closeout)                                                                                                                                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-132---bodyless-3d-static-geometry-does-not-receive-discrete-blocking-response"></a>GRV-Issue-132                                                                               | 2026-10-15      | Fixed: Enabled discrete response against bodyless 3D geometry using existing immobile-endpoint impulse math, while keeping unrelated dynamic islands separate.                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-132---bodyless-3d-static-geometry-does-not-receive-discrete-blocking-response)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-131---generic-3d-cylinder-sweep-reports-early-entry-at-supported-scale"></a>GRV-Issue-131                                                                                      | 2026-10-15      | Fixed: Certified 3D GJK tetrahedra and convergence with exact signs/gaps, correcting cylinder sweep entry and normals within the existing contact tolerance.                                                                                                                                                                                                                                                                                                                                                                                                   | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-131---generic-3d-cylinder-sweep-reports-early-entry-at-supported-scale)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-130---rotated-body-attachments-can-under-enclose-the-published-ccd-proxy"></a>GRV-Issue-130                                                                                    | 2026-10-14      | Fixed: Published rotation-independent pivot enclosures accounting for rounded attachments and vertices, repairing CCD proxy non-enclosure without claiming previously missed collisions.                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-130---rotated-body-attachments-can-under-enclose-the-published-ccd-proxy)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-129---detached-polygon-compound-reports-a-zero-conservative-proxy-radius"></a>GRV-Issue-129                                                                                    | 2026-10-15      | Fixed: Measured effective authored polygon vertices for detached compound proxies, retaining overflow sentinels and runtime geometry-admission limits.                                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-129---detached-polygon-compound-reports-a-zero-conservative-proxy-radius)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-128---projected-capsule-sweep-entry-error-grows-with-supported-geometry-scale"></a>GRV-Issue-128                                                                               | 2026-10-14      | Fixed: Retained exact projected simplex ranking and separating normals, restoring supported-scale sweep accuracy without changing iteration budgets or contact tolerance.                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-128---projected-capsule-sweep-entry-error-grows-with-supported-geometry-scale)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-127---tiny-mass-planar-positional-correction-consumes-penetration-slop"></a>GRV-Issue-127                                                                                      | 2026-10-14      | Fixed: Computed bounded weighted correction distances before normal application, preserving slop, dimensional policies and paired position-validation semantics for tiny masses.                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-127---tiny-mass-planar-positional-correction-consumes-penetration-slop)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-126---pending-compensated-authoring-mixes-ccd-proxy-geometry-epochs"></a>GRV-Issue-126                                                                                         | 2026-10-14      | Fixed: Published coherent pending geometry and rotation-safe CCD proxies before frame preparation, eliminating mixed geometry epochs and refreshing early 2D partitions.                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-126---pending-compensated-authoring-mixes-ccd-proxy-geometry-epochs)                                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-124---standalone-polygon-reference-shifts-omit-the-centroid-residual"></a>GRV-Issue-124                                                                                        | 2026-10-14      | Fixed: Included polygon centroid first-moment residual in complete reference shifts, rounding after mass application and preserving existing overflow policy.                                                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-124---standalone-polygon-reference-shifts-omit-the-centroid-residual)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-123---detached-compound-meshes-omit-authored-part-scale-in-mass-properties"></a>GRV-Issue-123                                                                                  | 2026-10-13      | Fixed: Prepared effective owner/part mesh scale before detached compound mass reads, preserving candidate rollback and detached/committed parity.                                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-123---detached-compound-meshes-omit-authored-part-scale-in-mass-properties)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-122---standalone-mesh-inertia-amplifies-rounded-unit-coefficients"></a>GRV-Issue-122                                                                                           | 2026-10-13      | Fixed: Applied runtime mesh mass/reference shifts to retained integrals before rounding; published unit-tensor projections and standalone saturation remain unchanged.                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-122---standalone-mesh-inertia-amplifies-rounded-unit-coefficients)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-121---box-inertia-rounds-separate-axis-terms-before-their-sum"></a>GRV-Issue-121                                                                                               | 2026-10-13      | Fixed: Rounded complete box moments once across 2D/3D, preserving primitive saturation and checked compound overflow.                                                                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-121---box-inertia-rounds-separate-axis-terms-before-their-sum)                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-120---3d-inertia-tensor-transport-reverses-the-geometry-rotation"></a>GRV-Issue-120                                                                                            | 2026-10-13      | Fixed: Corrected tensor transport to the active geometry rotation for compound, world/inverse inertia and sampled rotational CCD poses.                                                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-120---3d-inertia-tensor-transport-reverses-the-geometry-rotation)                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-119---compound-inertia-quantizes-child-masses-before-applying-geometry"></a>GRV-Issue-119                                                                                      | 2026-10-13      | Fixed: Normalized compound moments after preserving homogeneous child geometry weights, eliminating early child-mass quantization while retaining COM and checked final overflow.                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-119---compound-inertia-quantizes-child-masses-before-applying-geometry)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-118---sphere-inertia-rounds-small-mass-before-radius-squared"></a>GRV-Issue-118                                                                                                | 2026-10-13      | Fixed: Preserved primitive inertia geometry, coefficients and mass until final rounding, including capsule component weights and planar semicircle moments.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-118---sphere-inertia-rounds-small-mass-before-radius-squared)                                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-117---detached-compound-cone-mass-weights-disagree-with-committed-geometry"></a>GRV-Issue-117                                                                                  | 2026-10-13      | Fixed: Unified detached and committed effective primitive geometry for compound mass properties, correcting cone radial scale and other cached-default inconsistencies.                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-117---detached-compound-cone-mass-weights-disagree-with-committed-geometry)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-116---cone-overlap-gjk-loses-scale-and-rotation-invariance"></a>GRV-Issue-116                                                                                                  | 2026-10-13      | Fixed: Hardened GJK simplex decisions against intermediate saturation with exact signs and region identities; conservative iteration-budget behavior remains.                                                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-116---cone-overlap-gjk-loses-scale-and-rotation-invariance)                                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-115---cone-volume-saturates-before-final-division"></a>GRV-Issue-115                                                                                                           | 2026-10-13      | Fixed: Rounded cone volume after complete product/division, preserving compensated geometry and reserving saturation for genuine final overflow.                                                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-115---cone-volume-saturates-before-final-division)                                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-114---polygon-moment-integrals-saturate-before-normalization"></a>GRV-Issue-114                                                                                                | 2026-10-13      | Fixed: Cached exact polygon area and moment integrals, applying mass before final moment rounding while preserving existing final-overflow saturation.                                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-114---polygon-moment-integrals-saturate-before-normalization)                                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-113---authored-closed-mesh-integrals-saturate-before-normalization"></a>GRV-Issue-113                                                                                          | 2026-10-13      | Fixed: Retained exact closed-mesh volume, centroid and inertia integrals until final normalization, retrying final scaled geometry when source caches cannot represent it.                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-113---authored-closed-mesh-integrals-saturate-before-normalization)                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-112---arm64-mesh-discovery-crashes-on-a-packed-vertex-index"></a>GRV-Issue-112                                                                                                 | 2026-10-12      | Mitigated: Masked packed indices to avoid confirmed ARM64 Tier0 miscompilation and reject zero-test runs; closure validation used emulation, not native CI.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-112---arm64-mesh-discovery-crashes-on-a-packed-vertex-index)                                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-110---mixed-curved-target-sweeps-can-miss-contained-starts-near-scalar-limits"></a>GRV-Issue-110                                                                               | 2026-10-12      | Fixed: Used target-relative projected support near scalar limits, preserving contained/entering curved-target sweeps without broadening unsupported local envelopes.                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-110---mixed-curved-target-sweeps-can-miss-contained-starts-near-scalar-limits)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-109---mixed-circle-segment-sweeps-can-turn-exact-grazing-into-closing-contact"></a>GRV-Issue-109                                                                               | 2026-10-12      | Fixed: Retained authored sweep chords through detection and CCD movement, preserving grazing hits without false closing constraints and admitting shallow entries.                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-109---mixed-circle-segment-sweeps-can-turn-exact-grazing-into-closing-contact)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-108---initial-capsule-sweeps-can-select-a-covered-coplanar-mesh-seam"></a>GRV-Issue-108                                                                                        | 2026-10-11      | Fixed: Certified actual finite filled surfaces before retaining initial sweep seam witnesses, preserving true perimeters, holes and independent owners.                                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-108---initial-capsule-sweeps-can-select-a-covered-coplanar-mesh-seam)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-107---contained-spheres-miss-closed-convex-mesh-volume-contacts"></a>GRV-Issue-107                                                                                             | 2026-10-11      | Fixed: Unified closed convex mesh/sphere volume contacts with zero-core capsules; open convex and concave meshes retain surface semantics.                                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-107---contained-spheres-miss-closed-convex-mesh-volume-contacts)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-106---accepted-mixed-winding-coplanar-meshes-retain-covered-seam-contacts"></a>GRV-Issue-106                                                                                   | 2026-10-11      | Fixed: Certified covered seams on mixed-winding planar meshes using exact coplanarity and geometric interiors, while retaining ambiguity and volume-winding checks.                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-106---accepted-mixed-winding-coplanar-meshes-retain-covered-seam-contacts)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-105---curved-contacts-share-a-sample-cap-across-disconnected-planar-overlap-regions"></a>GRV-Issue-105                                                                         | 2026-10-11      | Fixed: Retained independent sphere/capsule sample capacities and hemisphere selection per connected face region, preventing disconnected overlaps from disappearing.                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-105---curved-contacts-share-a-sample-cap-across-disconnected-planar-overlap-regions)                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-104---crossing-capsule-cores-understate-concave-mesh-exit-depth"></a>GRV-Issue-104                                                                                             | 2026-10-11      | Fixed: Used exact capsule-boundary ray maxima per connected face region for correct crossing-core exit depths and matched anchors.                                                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-104---crossing-capsule-cores-understate-concave-mesh-exit-depth)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-103---contained-mixed-circle-sweeps-can-report-inward-solid-target-normals"></a>GRV-Issue-103                                                                                  | 2026-10-12      | Fixed: Preserved outward contained mixed-sweep normals and actual target anchors, including conceptual witnesses when absolute coordinates cannot materialize.                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-103---contained-mixed-circle-sweeps-can-report-inward-solid-target-normals)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-102---collision-position-correction-silently-saturates-at-scalar-coordinate-limits"></a>GRV-Issue-102                                                                          | 2026-10-12      | Fixed: Rejected unrepresentable body positions during integration, correction and CCD; paired publication is prevalidated, without whole-step rollback.                                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-102---collision-position-correction-silently-saturates-at-scalar-coordinate-limits)                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-101---rotational-ccd-can-freeze-separated-motion-inside-a-concave-meshs-aggregate-bounds"></a>GRV-Issue-101                                                                    | 2026-10-12      | Fixed: Added finite mesh/compound separation certificates so rotational CCD reaches real impacts; unresolved intervals remain conservative.                                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-101---rotational-ccd-can-freeze-separated-motion-inside-a-concave-meshs-aggregate-bounds)                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-100---contained-cylinder-and-cone-sphere-sweeps-invert-outward-surface-normals"></a>GRV-Issue-100                                                                              | 2026-10-10      | Fixed: Retained outward cylinder/cone normals for contained sphere starts, allowing escape while blocking deeper motion.                                                                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-100---contained-cylinder-and-cone-sphere-sweeps-invert-outward-surface-normals)                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-099---cone-mesh-reduction-omits-independent-wall-constraints"></a>GRV-Issue-099                                                                                                | 2026-10-10      | Fixed: Preserved independent cone/mesh wall groups through response and correction, removing the pair-wide four-contact ceiling.                                                                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-099---cone-mesh-reduction-omits-independent-wall-constraints)                                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-098---mixed-curved-slab-mesh-contacts-can-select-a-covered-seam"></a>GRV-Issue-098                                                                                             | 2026-10-12      | Fixed: Retained grouped mixed slab manifolds across connected regions, with certified whole-owner fallback; single-contact inspection remains representative, not globally minimum.                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-098---mixed-curved-slab-mesh-contacts-can-select-a-covered-seam)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-097---sphere-and-capsule-mesh-manifolds-retain-internal-seam-constraints"></a>GRV-Issue-097                                                                                    | 2026-10-10      | Fixed: Removed covered internal-seam constraints from sphere/capsule mesh manifolds while retaining exposed features and independent surfaces.                                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-097---sphere-and-capsule-mesh-manifolds-retain-internal-seam-constraints)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-096---extreme-scale-capsule-initial-mesh-sweep-can-miss-a-genuine-overlap"></a>GRV-Issue-096                                                                                   | 2026-10-15      | Mitigated: Enforced inclusive 4,096-unit supported geometry reach rejects the original extreme capsule before publication; supported far-position and recentered geometry remain admitted.                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-096---extreme-scale-capsule-initial-mesh-sweep-can-miss-a-genuine-overlap)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-095---discrete-mesh-cone-contacts-can-choose-an-artificial-triangulation-seam-exit"></a>GRV-Issue-095                                                                          | 2026-10-10      | Fixed: Surface manifolds use admitted faces and true boundaries with exact connectivity, excluding covered triangulation seams from physical constraints.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-095---discrete-mesh-cone-contacts-can-choose-an-artificial-triangulation-seam-exit)                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-094---non-sphere-convex-ccd-can-block-separation-from-the-back-of-a-mesh-face"></a>GRV-Issue-094                                                                               | 2026-10-07      | Fixed: Generic convex mesh CCD retains geometric initial normals and admits closing features before reduction, allowing separation without hiding blocking siblings.                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-094---non-sphere-convex-ccd-can-block-separation-from-the-back-of-a-mesh-face)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-093---2d-initial-overlap-ray-fallback-normals-can-classify-a-wall-as-sloped-support"></a>GRV-Issue-093                                                                         | 2026-10-07      | Fixed: Contained-start 2D rays use geometric outward normals; changed scaled polygon boundaries validate before publication instead of silently collapsing.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-093---2d-initial-overlap-ray-fallback-normals-can-classify-a-wall-as-sloped-support)                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-092---2d-ground-normal-policy-admits-non-support-normals-and-retains-stale-probe-eligibility"></a>GRV-Issue-092                                                                | 2026-10-07      | Fixed: 2D grounding shares one upward-normal policy across probes, contacts and motion, invalidating stale eligibility and revalidating callback changes.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-092---2d-ground-normal-policy-admits-non-support-normals-and-retains-stale-probe-eligibility)                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-091---initially-overlapping-mesh-sphere-sweeps-can-classify-an-overhead-surface-as-support"></a>GRV-Issue-091                                                                  | 2026-10-07      | Fixed: Initially overlapping mesh sphere sweeps retain geometric sphere-side normals and target anchors independent of travel; grounding can reject overhead surfaces.                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-091---initially-overlapping-mesh-sphere-sweeps-can-classify-an-overhead-surface-as-support)                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-090---3d-automatic-swept-ground-probes-accept-vertical-wall-contacts"></a>GRV-Issue-090                                                                                        | 2026-10-07      | Fixed: 3D grounding requires eligible upward normals, continues to farther support, and invalidates automatic probe caches when support policy changes.                                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-090---3d-automatic-swept-ground-probes-accept-vertical-wall-contacts)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-089---runtime-mass-changes-leave-inertia-or-awake-membership-stale"></a>GRV-Issue-089                                                                                          | 2026-10-04      | Fixed: Runtime mass changes refresh inertia, caches, CCD and awake membership transactionally while preserving roles, constraints and restored sleep state.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-089---runtime-mass-changes-leave-inertia-or-awake-membership-stale)                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-088---mixed-capsulenonzero-core-capsule-slab-contact-retains-incomplete-directions"></a>GRV-Issue-088                                                                          | 2026-09-30      | Fixed: Nonzero-core capsule-slab contacts use complete stadium-slab support geometry, preserving signed classification, canonical anchors and exact tiny-core extent.                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-088---mixed-capsulenonzero-core-capsule-slab-contact-retains-incomplete-directions)                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-087---cone-volume-queries-reject-an-intersecting-mesh-when-the-apex-cannot-enter-its-scalar-frame"></a>GRV-Issue-087                                                           | 2026-09-29      | Fixed: Cone-volume queries preserve the mesh frame through shared minimum-axial triangle reduction, avoiding apex materialization and rounded inverse-rotation rejection.                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-087---cone-volume-queries-reject-an-intersecting-mesh-when-the-apex-cannot-enter-its-scalar-frame)                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-086---meshcone-contact-uses-incomplete-triangle-sampling-and-scalar-frame-rejection"></a>GRV-Issue-086                                                                         | 2026-09-29      | Fixed: Mesh/cone contacts consume complete canonical-frame triangle/cone geometry and matched metadata, eliminating incomplete sampling and scalar-frame rejection.                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-086---meshcone-contact-uses-incomplete-triangle-sampling-and-scalar-frame-rejection)                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-085---mixed-capsulecircle-slab-contact-bypasses-the-complete-upstream-query"></a>GRV-Issue-085                                                                                 | 2026-09-29      | Fixed: Capsule contacts against circle and exactly zero-core capsule slabs share complete cylinder/capsule penetration with full-width slab length.                                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-085---mixed-capsulecircle-slab-contact-bypasses-the-complete-upstream-query)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-084---mixed-cylindercircle-slab-contact-duplicates-incomplete-directions"></a>GRV-Issue-084                                                                                    | 2026-09-26      | Fixed: Cylinder/circle-slab contacts delegate to complete cylinder-pair geometry with exact full slab height, replacing the incomplete direction set.                                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-084---mixed-cylindercircle-slab-contact-duplicates-incomplete-directions)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-083---2d-circle-contacts-compare-saturated-squared-distances"></a>GRV-Issue-083                                                                                                | 2026-09-30      | Fixed: Circle contacts reuse exact zero-core capsule geometry, preserving full-domain classification, anchors, tangency and conceptual-depth clamping instead of saturated scalar squares.                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-083---2d-circle-contacts-compare-saturated-squared-distances)                                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-082---cylinder-contact-can-miss-a-triangle-crossing-below-its-cap"></a>GRV-Issue-082                                                                                           | 2026-09-28      | Fixed: Complete triangle/cylinder contacts select paired witnesses and depth/normal together; cap enrichment preserves primary depth/clamp metadata and successful geometric admission.                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-082---cylinder-contact-can-miss-a-triangle-crossing-below-its-cap)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-081---rounded-contact-depth-is-insufficient-for-strict-posture-clearance"></a>GRV-Issue-081                                                                                    | 2026-09-24      | Fixed: Posture admission uses exact strict geometry before depth rounding, rejecting sub-raw penetration across supported 2D/3D candidate families.                                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-081---rounded-contact-depth-is-insufficient-for-strict-posture-clearance)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-080---reconfiguration-callbacks-can-invalidate-fresh-3d-pair-ownership"></a>GRV-Issue-080                                                                                      | 2026-09-24      | Fixed: Reconfiguration retires exact old pair ownership using registration-lifetime guards and invocation-local snapshots that survive reset and nested callbacks.                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-080---reconfiguration-callbacks-can-invalidate-fresh-3d-pair-ownership)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-079---physical-grid-changes-can-leave-unmoved-colliders-undiscoverable"></a>GRV-Issue-079                                                                                      | 2026-09-24      | Fixed: Physical grid changes reconcile committed collider membership at owning boundaries, restoring discovery without per-query registry scans or premature geometry publication.                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-079---physical-grid-changes-can-leave-unmoved-colliders-undiscoverable)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-078---planar-restore-conformance-test-selected-the-static-wall"></a>GRV-Issue-078                                                                                              | 2026-09-23      | Closed: Restore conformance tests now select and assert the dynamic body, so mutation and hash continuation exercise restored moving-body state.                                                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-078---planar-restore-conformance-test-selected-the-static-wall)                                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-077---local-stack-benchmark-child-fails-while-the-launcher-reports-success"></a>GRV-Issue-077                                                                                  | 2026-09-27      | Fixed: Benchmark launcher rejects empty or failed executions and propagates source configuration, explicit dependency protection and serialized builds to generated children.                                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-077---local-stack-benchmark-child-fails-while-the-launcher-reports-success)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-076---narrow-simulation-time-breaks-long-running-lifecycle-work"></a>GRV-Issue-076                                                                                             | 2026-09-23      | Fixed: Wide timestamps, long absolute stamps and checked reset-owned deadlines preserve lifecycle work beyond narrow time/frame limits.                                                                                                                                                                                                                                                                                                                                                                                                                        | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-076---narrow-simulation-time-breaks-long-running-lifecycle-work)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-075---centerline-circlecapsule-queries-disagree-on-the-surface-side"></a>GRV-Issue-075                                                                                         | 2026-09-21      | Fixed: Circle/capsule centerline queries share a radial fallback, keeping target surface witnesses and outward normals consistent.                                                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-075---centerline-circlecapsule-queries-disagree-on-the-surface-side)                                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-074---initially-overlapping-circle-sweeps-discard-the-target-witness"></a>GRV-Issue-074                                                                                        | 2026-09-21      | Fixed: Initial-overlap circle sweeps preserve the target's rigid-frame anchor and normal while reporting zero sweep travel, including unmaterializable witnesses.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-074---initially-overlapping-circle-sweeps-discard-the-target-witness)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-073---rotational-static-stops-use-the-inward-contact-normal"></a>GRV-Issue-073                                                                                                 | 2026-09-20      | Fixed: Same-dimensional rotational static stops convert contact normals to target-outward orientation before removing closing velocity; canonical ordering and mixed signs remain intact.                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-073---rotational-static-stops-use-the-inward-contact-normal)                                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-072---centered-sphere-and-circle-turning-can-freeze-support-motion"></a>GRV-Issue-072                                                                                          | 2026-09-20      | Fixed: Centered spheres/circles contribute no geometric angular travel; non-closing static primitive contacts no longer freeze tangential motion or pure turning.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-072---centered-sphere-and-circle-turning-can-freeze-support-motion)                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-071--local-stack-outputs-selected-published-math-binaries"></a>GRV-Issue-071                                                                                                   | 2026-09-15      | Fixed: Local-stack library, test and benchmark-parent outputs exclude competing math package assets and load the intended sibling binaries.                                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-071--local-stack-outputs-selected-published-math-binaries)                                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-070--collider-reconfiguration-exit-failure-could-interrupt-publication"></a>GRV-Issue-070                                                                                      | 2026-09-08      | Fixed: Reconfiguration publishes accepted physical and synchronized state before notifications, retires every captured pair, and reports callback failures separately from acceptance.                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-070--collider-reconfiguration-exit-failure-could-interrupt-publication)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-069--shape-exact-3d-ccd-could-treat-separating-start-contacts-as-closing"></a>GRV-Issue-069                                                                                    | 2026-09-06      | Fixed: Shape-exact CCD uses target-outward start-contact normals for stationary and moving targets, rejecting tangential or separating motion.                                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-069--shape-exact-3d-ccd-could-treat-separating-start-contacts-as-closing)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-068--scaled-mesh-query-faces-used-authored-unscaled-normals"></a>GRV-Issue-068                                                                                                 | 2026-08-01      | Fixed: Mesh ray and sphere-sweep face queries consume normals matching transactionally committed scaled vertices; the obsolete authored-normal cache was removed.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-068--scaled-mesh-query-faces-used-authored-unscaled-normals)                                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-067--mesh-triangle-triangle-sat-could-saturate-before-axis-classification"></a>GRV-Issue-067                                                                                   | 2026-08-01      | Fixed: Mesh triangle-pair contacts use shared full-domain rigid-triangle geometry, removing saturated scalar SAT and synthetic witnesses.                                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-067--mesh-triangle-triangle-sat-could-saturate-before-axis-classification)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-066--radial-segment-parameters-could-collapse-spatially-distinct-query-hits"></a>GRV-Issue-066                                                                                 | 2026-07-31      | Fixed: Radial queries and CCD retain authored trajectories through physical-distance ordering, avoiding parameter collapse and normalized-chord precision loss.                                                                                                                                                                                                                                                                                                                                                                                                | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-066--radial-segment-parameters-could-collapse-spatially-distinct-query-hits)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-065--3d-closest-surface-and-overlap-circle-classification-are-not-full-domain"></a>GRV-Issue-065                                                                               | 2026-07-31      | Fixed: Closest-surface queries retain semantic full-domain witnesses; projected-circle queries use exact X/Z geometry and a synchronized conservative planar candidate index.                                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-065--3d-closest-surface-and-overlap-circle-classification-are-not-full-domain)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-064--solidbody-point-transforms-can-saturate-before-their-final-world-or-local-coordinate"></a>GRV-Issue-064                                                                   | 2026-07-30      | Fixed: Transform and body point conversions retain complete scaled affine expressions until final rounding, preserving representable coordinates and atomic overflow rejection.                                                                                                                                                                                                                                                                                                                                                                                | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-064--solidbody-point-transforms-can-saturate-before-their-final-world-or-local-coordinate)                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-063--extreme-friction-accumulation-and-cone-clamping-are-not-full-domain"></a>GRV-Issue-063                                                                                    | 2026-07-30      | Fixed: Friction accumulation, Coulomb limits and final response retain exact intermediates; true final overflow rejects atomically without partial body or tangent-cache updates.                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-063--extreme-friction-accumulation-and-cone-clamping-are-not-full-domain)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-062--true-unrepresentable-contact-lever-arms-preserve-physical-response"></a>GRV-Issue-062                                                                                     | 2026-07-28      | Fixed: Semantic levers and mass points preserve complete physical expressions through unrepresentable intermediates; truly unrepresentable final body deltas still reject atomically.                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-062--true-unrepresentable-contact-lever-arms-preserve-physical-response)                                                                                                                                                                                                                                                                                                              |
| <a id="grv-issue-061--finite-axis-collider-geometry-uses-canonical-rigid-frames"></a>GRV-Issue-061                                                                                              | 2026-07-27      | Fixed: Finite-axis colliders retain canonical rigid frames and semantic anchors; exact decisions no longer depend on reconstructed world endpoints.                                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-061--finite-axis-collider-geometry-uses-canonical-rigid-frames)                                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-060--oriented-cuboids-use-one-canonical-fixedorientedbox"></a>GRV-Issue-060                                                                                                    | 2026-07-27      | Fixed: Cuboids retain one canonical center/orientation/half-extents representation across consumers; only derived broad-phase bounds clip at scalar-domain faces.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-060--oriented-cuboids-use-one-canonical-fixedorientedbox)                                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-059--collider-scale-composition-is-exact-and-transactional"></a>GRV-Issue-059                                                                                                  | 2026-07-27      | Fixed: Exact collider-scale composition validates final geometry before publication and rejects invalid mutations without partial host, partition, mass or collider changes.                                                                                                                                                                                                                                                                                                                                                                                   | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-059--collider-scale-composition-is-exact-and-transactional)                                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-058--2d-convex-geometry-retains-local-boundary-authority"></a>GRV-Issue-058                                                                                                    | 2026-07-27      | Fixed: 2D boxes and polygons retain canonical scaled-local boundaries and rotation; collision and query decisions no longer consume clipped or cached world vertices.                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-058--2d-convex-geometry-retains-local-boundary-authority)                                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-057--finite-slab-projection-support-math-is-full-domain"></a>GRV-Issue-057                                                                                                     | 2026-07-22      | Fixed: Finite-slab support construction and reciprocal start classification use exact wide geometry; Gravitas retains sweep/GJK ownership.                                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-057--finite-slab-projection-support-math-is-full-domain)                                                                                                                                                                                                                                                                                                                              |
| <a id="grv-issue-056--swept-sphere-cuboid-dilation-uses-exact-rounded-features"></a>GRV-Issue-056                                                                                               | 2026-07-22      | Fixed: Swept-sphere cuboid queries solve exact rounded edges and corners with one final physical-distance rounding, eliminating sharp-box false and early hits.                                                                                                                                                                                                                                                                                                                                                                                                | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-056--swept-sphere-cuboid-dilation-uses-exact-rounded-features)                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-055--swept-sphere-finite-extrusions-use-exact-spherical-dilation"></a>GRV-Issue-055                                                                                            | 2026-07-22      | Fixed: Cylinder and mixed finite-extrusion sphere sweeps use exact spherical dilation, including rounded cap rims, instead of sharp overexpanded proxies.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-055--swept-sphere-finite-extrusions-use-exact-spherical-dilation)                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-054--cone-triangle-face-interiors-are-reduced-without-edge-crossings"></a>GRV-Issue-054                                                                                        | 2026-07-22      | Fixed: Finite-cone triangle queries include face interiors alongside stable edge candidates, replacing Gravitas's incomplete edge-plus-axis fallback.                                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-054--cone-triangle-face-interiors-are-reduced-without-edge-crossings)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-053--conic-query-quadratics-remain-full-domain-until-final-hit-narrowing"></a>GRV-Issue-053                                                                                    | 2026-07-21      | Fixed: Cone segment queries share full-domain axial clipping, quadratics and final distance/witness rounding; scalar-frame saturation no longer hides valid crossings.                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-053--conic-query-quadratics-remain-full-domain-until-final-hit-narrowing)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-052--explicit-body-roles-preserve-independent-angular-mobility"></a>GRV-Issue-052                                                                                              | 2026-07-20      | Fixed: Explicit dynamic, kinematic and static roles separate body identity from independent angular/translational mobility, with transactional transitions and lifecycle reconciliation.                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-052--explicit-body-roles-preserve-independent-angular-mobility)                                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-051--translational-ccd-preserves-piecewise-target-trajectories"></a>GRV-Issue-051                                                                                              | 2026-07-20      | Fixed: Translational CCD consumes canonical target trajectories piecewise, preserving source-time slices, successor-owned boundaries and deterministic cross-dimension ordering.                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-051--translational-ccd-preserves-piecewise-target-trajectories)                                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-050--derived-bound-centers-and-extents-were-not-full-domain"></a>GRV-Issue-050                                                                                                 | 2026-07-20      | Fixed: Derived bounds use exact centers and conservative scopes; unrepresentable extents reject atomically, while explicitly clipped factories serve spatial proxies.                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-050--derived-bound-centers-and-extents-were-not-full-domain)                                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-049--sphere-construction-and-merge-paths-were-not-full-domain"></a>GRV-Issue-049                                                                                               | 2026-07-20      | Fixed: Sphere factories and merges retain full-domain arithmetic, round required radii outward, and reject unrepresentable results instead of publishing under-bounds.                                                                                                                                                                                                                                                                                                                                                                                         | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-049--sphere-construction-and-merge-paths-were-not-full-domain)                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-048--finite-axis-capsule-cylinder-and-mesh-edge-projections-can-saturate-before-solving"></a>GRV-Issue-048                                                                     | 2026-07-19      | Fixed: exact finite-axis interval arithmetic replaces saturating capsule/cylinder and mesh-edge projections, preserving authored-segment reconstruction and rejecting collapsed cylinders before registration.                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-048--finite-axis-capsule-cylinder-and-mesh-edge-projections-can-saturate-before-solving)                                                                                                                                                                                                                                                                                              |
| <a id="grv-issue-047--rotational-ccd-omits-dynamic-and-mixed-targets"></a>GRV-Issue-047                                                                                                         | 2026-07-19      | Fixed: rotational CCD includes dynamic and mixed targets using stable trajectories, angular contact response, candidate lifetime checks and atomic handoffs.                                                                                                                                                                                                                                                                                                                                                                                                   | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-047--rotational-ccd-omits-dynamic-and-mixed-targets)                                                                                                                                                                                                                                                                                                                                  |
| <a id="grv-issue-046--3d-ccd-handoff-callback-failure-could-abandon-queue-cleanup"></a>GRV-Issue-046                                                                                            | 2026-07-18      | Fixed: CCD drains commit iteration state before callbacks and finalize both dimensional queues on failure, discarding unread and requeued continuations.                                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-046--3d-ccd-handoff-callback-failure-could-abandon-queue-cleanup)                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-045--full-domain-radial-bounds-and-query-intervals-were-incomplete"></a>GRV-Issue-045                                                                                          | 2026-07-18      | Fixed: exact radial predicates, bounded intervals and cross-sections preserve authored radii/endpoints; sphere-segment APIs no longer accept ambiguous pre-squared radii.                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-045--full-domain-radial-bounds-and-query-intervals-were-incomplete)                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-044--relative-ccd-quadratic-saturation-could-miss-extreme-range-crossings"></a>GRV-Issue-044                                                                                   | 2026-07-18      | Fixed: shared exact radial solvers preserve extreme crossings and authored trajectories; later distance-based closure removed the intermediate normalized-frame admission helper.                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-044--relative-ccd-quadratic-saturation-could-miss-extreme-range-crossings)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-043--convex-mesh-mode-accepted-invalid-topology-and-could-collide-in-empty-bounds-space"></a>GRV-Issue-043                                                                     | 2026-07-18      | Fixed: convex mesh admission validates connected convex topology; exact authored-surface queries replace empty-bounds AABB fallbacks and preserve deterministic feature ties.                                                                                                                                                                                                                                                                                                                                                                                  | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-043--convex-mesh-mode-accepted-invalid-topology-and-could-collide-in-empty-bounds-space)                                                                                                                                                                                                                                                                                              |
| <a id="grv-issue-042--rotational-ccd-could-miss-contacts-between-bounded-pose-samples"></a>GRV-Issue-042                                                                                        | 2026-07-18      | Fixed: rotational CCD traverses conservative time intervals with pivot-centered bounds and candidate-local witnesses, preventing missed between-sample contacts while bounding work.                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-042--rotational-ccd-could-miss-contacts-between-bounded-pose-samples)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-041--3d-angular-impulse-scaled-immediate-velocity-by-frame-delta"></a>GRV-Issue-041                                                                                            | 2026-07-18      | Fixed: impulses change velocity immediately without timestep scaling or pose advancement; 2D gains matching linear impulses and mobility-aware force admission.                                                                                                                                                                                                                                                                                                                                                                                                | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-041--3d-angular-impulse-scaled-immediate-velocity-by-frame-delta)                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-040--solidbody-point-transforms-used-collider-dimensions-as-transform-scale"></a>GRV-Issue-040                                                                                 | 2026-07-18      | Fixed: body point transforms use host scale rather than collider dimensions; inverse transforms reject zero world-scale components.                                                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-040--solidbody-point-transforms-used-collider-dimensions-as-transform-scale)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-039--ccd-handoff-dedupe-could-strand-a-same-frame-requeued-body"></a>GRV-Issue-039                                                                                             | 2026-07-18      | Fixed: dequeued bodies leave CCD deduplication immediately, allowing budgeted same-frame requeue; terminal updates discard superseded continuations.                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-039--ccd-handoff-dedupe-could-strand-a-same-frame-requeued-body)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-038--3d-exit-callback-failure-duplicated-reentrant-separation-notifications"></a>GRV-Issue-038                                                                                 | 2026-07-18      | Fixed: 2D/3D/mixed pair dispatch consumes exit admission before callbacks, retains reentrancy guards and delivers ordered failures without duplicate exits.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-038--3d-exit-callback-failure-duplicated-reentrant-separation-notifications)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-037--continuous-collision-modes-accepted-undefined-enum-values"></a>GRV-Issue-037                                                                                              | 2026-07-17      | Fixed: settings, 2D/3D bodies and replay loads reject undefined CCD enum values before publishing invalid modes.                                                                                                                                                                                                                                                                                                                                                                                                                                               | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-037--continuous-collision-modes-accepted-undefined-enum-values)                                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-036--non-unit-quaternion-admission-can-collapse-runtime-shape-axes"></a>GRV-Issue-036                                                                                          | 2026-07-17      | Fixed: public body rotations, replay loads and compound descriptors normalize admitted quaternions, keeping authoritative geometry coherent while direct mesh APIs remain strict.                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-036--non-unit-quaternion-admission-can-collapse-runtime-shape-axes)                                                                                                                                                                                                                                                                                                                   |
| <a id="grv-issue-035--registered-joints-can-outlive-their-body-and-collider-lifetimes"></a>GRV-Issue-035                                                                                        | 2026-07-17      | Fixed: joint/ragdoll registrations follow endpoint lifetimes, remove exact suppression ownership, and invalidate stale handles through teardown, reset and disposal.                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-035--registered-joints-can-outlive-their-body-and-collider-lifetimes)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-034--gridforge-reuses-grid-spawn-tokens-across-pooled-generations"></a>GRV-Issue-034                                                                                           | 2026-07-17      | Fixed: exact world/grid generation identities prevent pooled replacement grids and hash collisions from reviving stale voxel coordinates or suppressing traversal.                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-034--gridforge-reuses-grid-spawn-tokens-across-pooled-generations)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-033--extreme-convex-sweeps-can-normalize-to-non-unit-directions"></a>GRV-Issue-033                                                                                             | 2026-07-14      | Fixed: shared full-domain arithmetic, adaptive GJK coordinates and winning-feature normals correct extreme convex sweeps; relative CCD quadratics remained separately tracked.                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-033--extreme-convex-sweeps-can-normalize-to-non-unit-directions)                                                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-032--extreme-collider-bounds-underestimated-ccd-proxy-radius"></a>GRV-Issue-032                                                                                                | 2026-07-13      | Fixed: robust magnitudes and saturation-aware distance fallbacks prevent underestimated CCD proxy radii and incorrect automatic-mode gating.                                                                                                                                                                                                                                                                                                                                                                                                                   | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-032--extreme-collider-bounds-underestimated-ccd-proxy-radius)                                                                                                                                                                                                                                                                                                                         |
| <a id="grv-issue-031--fixedmathsharp-rays-now-treat-only-exact-zero-slab-directions-as-parallel"></a>GRV-Issue-031                                                                              | 2026-07-13      | Fixed: ray slab clipping treats only exact-zero direction components as parallel, retaining one-raw endpoint intersections.                                                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-031--fixedmathsharp-rays-now-treat-only-exact-zero-slab-directions-as-parallel)                                                                                                                                                                                                                                                                                                       |
| <a id="grv-issue-030--fixedmathsharp-vector-midpoints-saturated-before-halving"></a>GRV-Issue-030                                                                                               | 2026-07-13      | Fixed: shared overflow-safe nearest-even midpoints preserve extreme vector values and replace duplicate material-average arithmetic.                                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-030--fixedmathsharp-vector-midpoints-saturated-before-halving)                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-029--overlong-settings-collision-matrix-rows-were-silently-truncated"></a>GRV-Issue-029                                                                                        | 2026-07-13      | Fixed: collision-matrix loading requires exact square rows and explicitly rejects short, overlong or missing rows.                                                                                                                                                                                                                                                                                                                                                                                                                                             | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-029--overlong-settings-collision-matrix-rows-were-silently-truncated)                                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-028--pending-ccd-replay-hashes-depended-on-deleted-collider-id-history"></a>GRV-Issue-028                                                                                      | 2026-07-13      | Fixed: pending CCD hashes use dense replay ordinals rather than recyclable collider IDs; redundant solver-cache reference writes were removed.                                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-028--pending-ccd-replay-hashes-depended-on-deleted-collider-id-history)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-027--mesh-cone-triangle-containment-used-contact-oriented-normals"></a>GRV-Issue-027                                                                                           | 2026-07-13      | Fixed: mesh/cone containment uses winding normals; contact orientation derives from the actual triangle witness, preserving back-face and disconnected-mesh contacts.                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-027--mesh-cone-triangle-containment-used-contact-oriented-normals)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-026--small-ccd-proxy-radii-could-turn-tangency-into-a-closing-hit"></a>GRV-Issue-026                                                                                           | 2026-07-13      | Fixed: exact-nonzero CCD impact deltas use scale-safe normalization, preserving small-radius tangency instead of inventing closing hits.                                                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-026--small-ccd-proxy-radii-could-turn-tangency-into-a-closing-hit)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-025--mesh-scale-and-surface-shell-mass-did-not-match-authored-geometry"></a>GRV-Issue-025                                                                                      | 2026-07-12      | Fixed: meshes apply authored affine scale to geometry and physical shell properties, validating checked mass and transform state before publication.                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-025--mesh-scale-and-surface-shell-mass-did-not-match-authored-geometry)                                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-024--3d-compound-mass-and-geometry-used-incompatible-frames-and-measures"></a>GRV-Issue-024                                                                                    | 2026-07-12      | Fixed: compound mass measures, rotated tensors, centers and conservative radii match authored owner/part transforms, with deterministic residual mass assignment.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-024--3d-compound-mass-and-geometry-used-incompatible-frames-and-measures)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-023--3d-motion-state-could-leak-across-reuse-and-apply-incorrect-rotational-dynamics"></a>GRV-Issue-023                                                                        | 2026-07-12      | Fixed: complete motion resets, correctly signed gyroscopic integration and angular friction prevent reused-state leaks and duplicate queued-handoff angular updates.                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-023--3d-motion-state-could-leak-across-reuse-and-apply-incorrect-rotational-dynamics)                                                                                                                                                                                                                                                                                                 |
| <a id="grv-issue-022--synchronous-2d-contact-callbacks-could-corrupt-pair-teardown-and-reuse"></a>GRV-Issue-022                                                                                 | 2026-07-12      | Fixed: 2D response snapshots pair ownership and revalidates after callbacks, preventing reentrant teardown from corrupting enumeration, pooling or response.                                                                                                                                                                                                                                                                                                                                                                                                   | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-022--synchronous-2d-contact-callbacks-could-corrupt-pair-teardown-and-reuse)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-021--fixed-point-sphere-tangency-could-be-rejected-by-normalization-residue"></a>GRV-Issue-021                                                                                 | 2026-07-12      | Fixed: exact authored-segment sphere intervals replace the historical discriminant clamp, retaining true tangency and rejecting stored-value near misses.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-021--fixed-point-sphere-tangency-could-be-rejected-by-normalization-residue)                                                                                                                                                                                                                                                                                                          |
| <a id="grv-issue-020--context-disposal-ordering-could-admit-inactive-worlds-and-invalidate-disabled-ccd-handoffs"></a>GRV-Issue-020                                                             | 2026-07-11      | Fixed: world attachment/disposal serialize ownership through world disposal; disabled dimensional services no longer invalidate pending CCD frame tokens.                                                                                                                                                                                                                                                                                                                                                                                                      | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-020--context-disposal-ordering-could-admit-inactive-worlds-and-invalidate-disabled-ccd-handoffs)                                                                                                                                                                                                                                                                                      |
| <a id="grv-issue-019--partition-teardown-logged-errors-after-host-grid-removal"></a>GRV-Issue-019                                                                                               | 2026-07-11      | Fixed: partition cleanup and awake refresh skip removed grids and stale voxel/partition addresses without spurious error logs.                                                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-019--partition-teardown-logged-errors-after-host-grid-removal)                                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-018--repeated-bodyless-initialization-could-orphan-collider-registrations"></a>GRV-Issue-018                                                                                   | 2026-07-11      | Fixed: bodyless initialization rejects registered colliders and foreign bindings before mutation; reset reuse requires the original host until explicit teardown.                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-018--repeated-bodyless-initialization-could-orphan-collider-registrations)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-017--deactivation-duplicated-teardown-and-allowed-stale-collider-ownership"></a>GRV-Issue-017                                                                                  | 2026-07-11      | Fixed: physics services own teardown; body/collider lifetimes, bindings and inactive loads reconcile consistently, preventing stale hosts from removing rebound colliders.                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-017--deactivation-duplicated-teardown-and-allowed-stale-collider-ownership)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-016--cuboid-frontal-area-selected-the-wrong-face-and-ignored-diagonal-projection"></a>GRV-Issue-016                                                                            | 2026-07-11      | Fixed: cuboid frontal area sums all direction-weighted face projections; obsolete geometry caches and mutable public topology exposure were removed.                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-016--cuboid-frontal-area-selected-the-wrong-face-and-ignored-diagonal-projection)                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-015--capsule-drag-and-inertia-ignored-direction-and-hemisphere-centroids"></a>GRV-Issue-015                                                                                    | 2026-07-12      | Fixed: capsule drag uses directional projection; inertia includes hemisphere centroid offsets, with a thin-rod fallback for quantized zero-volume geometry.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-015--capsule-drag-and-inertia-ignored-direction-and-hemisphere-centroids)                                                                                                                                                                                                                                                                                                             |
| <a id="grv-issue-014--inactive-solidbody2d-loads-could-preserve-or-invent-runtime-activity"></a>GRV-Issue-014                                                                                   | 2026-07-11      | Fixed: inactive 2D body loads remove runtime ownership; active payloads cannot revive unregistered shells without explicit initialization.                                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-014--inactive-solidbody2d-loads-could-preserve-or-invent-runtime-activity)                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-013--2d-collider-teardown-and-load-paths-could-preserve-invalid-runtime-ownership"></a>GRV-Issue-013                                                                           | 2026-07-11      | Fixed: 2D collider teardown reconciles registry ownership and delegates body-owned removal; unbound and inactive loads preserve valid initialization state.                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-013--2d-collider-teardown-and-load-paths-could-preserve-invalid-runtime-ownership)                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-012--2d-query-version-reuse-could-suppress-live-colliders"></a>GRV-Issue-012                                                                                                   | 2026-07-11      | Fixed: 2D query reset and rollover clear live collider stamps before counter reuse.                                                                                                                                                                                                                                                                                                                                                                                                                                                                            | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-012--2d-query-version-reuse-could-suppress-live-colliders)                                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-011--3d-collider-active-state-transitions-could-leave-invalid-partition-ownership"></a>GRV-Issue-011                                                                           | 2026-07-11      | Fixed: 3D collider activation and loading reconcile primary/mixed partitions, validate registration, and support idempotent cleanup and shell reuse.                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-011--3d-collider-active-state-transitions-could-leave-invalid-partition-ownership)                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-010--3d-query-version-reuse-could-suppress-live-colliders"></a>GRV-Issue-010                                                                                                   | 2026-07-11      | Fixed: 3D query reset and version rollover invalidate live collider stamps before reuse, preserving query visibility.                                                                                                                                                                                                                                                                                                                                                                                                                                          | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-010--3d-query-version-reuse-could-suppress-live-colliders)                                                                                                                                                                                                                                                                                                                            |
| <a id="grv-issue-009--ccd-rejected-finite-heavy-body-response-as-zero-inverse-mass"></a>GRV-Issue-009                                                                                           | 2026-07-10      | Fixed: CCD response admits representable heavy-body mobility and computes bounded per-body velocity ratios without saturating a shared impulse.                                                                                                                                                                                                                                                                                                                                                                                                                | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-009--ccd-rejected-finite-heavy-body-response-as-zero-inverse-mass)                                                                                                                                                                                                                                                                                                                    |
| <a id="grv-issue-008--exhausted-ccd-budget-left-pending-body-handoffs-alive"></a>GRV-Issue-008                                                                                                  | 2026-07-10      | Fixed: CCD queues track body identity and discard pending continuations on budget exhaustion or deactivation, preventing stale ID reuse.                                                                                                                                                                                                                                                                                                                                                                                                                       | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-008--exhausted-ccd-budget-left-pending-body-handoffs-alive)                                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-007--context-driven-mixed-ccd-handoffs-could-drain-per-service-before-the-shared-budget"></a>GRV-Issue-007                                                                     | 2026-07-06      | Fixed: context late simulation integrates both dimensions before draining one shared CCD handoff budget, preserving standalone service ownership.                                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-007--context-driven-mixed-ccd-handoffs-could-drain-per-service-before-the-shared-budget)                                                                                                                                                                                                                                                                                              |
| <a id="grv-issue-006--2d-active-state-toggle-preserved-mixed-partition-membership"></a>GRV-Issue-006                                                                                            | 2026-07-06      | Fixed: toggling bodyless 2D collider activity refreshes or clears mixed partition membership alongside primary membership.                                                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-006--2d-active-state-toggle-preserved-mixed-partition-membership)                                                                                                                                                                                                                                                                                                                     |
| <a id="grv-issue-005--reduced-sat-helper-could-false-positive-rotated-cuboid-and-convex-mesh-mesh-paths"></a>GRV-Issue-005                                                                      | 2026-07-06      | Fixed: oriented cuboid and convex mesh contacts use full SAT, including edge-cross axes; obsolete reduced SAT machinery was removed.                                                                                                                                                                                                                                                                                                                                                                                                                           | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-005--reduced-sat-helper-could-false-positive-rotated-cuboid-and-convex-mesh-mesh-paths)                                                                                                                                                                                                                                                                                               |
| <a id="grv-issue-004--mesh-cuboid-fallback-sat-could-false-positive-without-edge-cross-axes"></a>GRV-Issue-004                                                                                  | 2026-07-06      | Fixed: convex mesh/cuboid fallback uses complete face and edge-cross SAT axes, retaining containment and rejecting rotated false positives.                                                                                                                                                                                                                                                                                                                                                                                                                    | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-004--mesh-cuboid-fallback-sat-could-false-positive-without-edge-cross-axes)                                                                                                                                                                                                                                                                                                           |
| <a id="grv-issue-003--rotated-cuboid-raycast-clipped-the-enclosing-aabb-instead-of-local-slabs"></a>GRV-Issue-003                                                                               | 2026-07-06      | Fixed: rotated cuboid raycasts clip the authored segment in local slabs and transform accepted points back to world space.                                                                                                                                                                                                                                                                                                                                                                                                                                     | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-003--rotated-cuboid-raycast-clipped-the-enclosing-aabb-instead-of-local-slabs)                                                                                                                                                                                                                                                                                                        |
| <a id="grv-issue-002--3d-direct-collider-inactive-load-preserved-stale-partition-state"></a>GRV-Issue-002                                                                                       | 2026-07-06      | Fixed: inactive 3D collider loads clear primary and mixed partition flags and cached coordinates.                                                                                                                                                                                                                                                                                                                                                                                                                                                              | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-002--3d-direct-collider-inactive-load-preserved-stale-partition-state)                                                                                                                                                                                                                                                                                                                |
| <a id="grv-issue-001--mixed-discrete-response-can-reverse-restitution-heavy-kinematic-ccd-handoff-velocity"></a>GRV-Issue-001                                                                   | 2026-06-25      | Fixed: mixed discrete response reads current-frame kinematic displacement velocity, preserving restitution-heavy CCD handoffs.                                                                                                                                                                                                                                                                                                                                                                                                                                 | [Closeout](https://github.com/mrdav30/Gravitas/blob/071b25ac2b758f6c1992a769e0713ed27b2c34dc/docs/feature-work/issue-tracker.md#grv-issue-001--mixed-discrete-response-can-reverse-restitution-heavy-kinematic-ccd-handoff-velocity)                                                                                                                                                                                                                                                                                            |
