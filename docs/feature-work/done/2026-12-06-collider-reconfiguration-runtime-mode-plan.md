# Collider Reconfiguration Across Runtime Modes

**Status** — Completed 2026-12-08. Native clearance in `Both` and bounded
Mixed clearance are implemented and verified.
**Baseline** — Gravitas v3.0.0.

Hosts can change a registered 2D actor's posture in `TwoD` and in the
independent `Both` mode. The bounded spatial overload accepts `ThreeD` and
`Both`. The explicit bounded `TryReconfigureColliderMixed` methods check
eligible blockers in both dimensions. The synchronous 3D API refreshes mixed
membership after its native 3D clearance check. See the
[reconfiguration contract](../../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body).

## Closeout

Phase 1 landed in `059d9671`. Native 2D posture changes and bounded 3D
posture changes work in `Both` with the owning dimension's clearance.
Phase 2 landed in `bb7c483a`. The explicit Mixed operation reports the
first proven blocker by dimension, shares one budget across clearance,
and publishes geometry and both memberships before callbacks. The phase
evidence below covers incomplete requests, throwing or reentrant
notifications, restored continuation, CCD and query visibility.

Closeout reproduced a false blocker when an exit callback requested a
posture overlapping the departing planar collider. Native planar and Mixed
pair eligibility now exclude colliders during deactivation, including the
exit callback window before unregistering. Public regressions exercise this
in `TwoD`, `Both` and `Mixed`. An inactive, still-registered target is
also covered by the Mixed eligibility tests.

The closeout passed 224 focused tests. With `UseLocalLsfStack=true`, both
solution profiles built cleanly. Release passed 8,798 tests and ReleaseLean
passed 8,701. Both met the full reported line, branch and executable-method
coverage gates. Each Windows x64 profile reproduced all 63 shared replay
frames from the previous posture capture and the committed fixtures.

[Hosted CI on published develop `e5bed2bb`](https://github.com/mrdav30/Gravitas/actions/runs/48220203542)
passed all eight Windows and Linux x64/ARM64 Release and ReleaseLean test
and coverage lanes and the shared replay comparison. Local closeout
validation used FixedMathSharp `62666566`, pinned in Gravitas `cd6a91bf`.
Publish that FixedMathSharp commit before the downstream pin so hosted CI
can fetch it.

Further exact clearance shape pairs remain evidence-gated. An eligible pair
with overlapping bounds and no supported exact classifier returns an
incomplete result and leaves the current posture intact. Partition tuning
is parked under [GRV-Benchmark-045](../benchmark-signal-hardening-backlog.md#grv-benchmark-045)
until a representative host profile shows posture bursts affecting its
frame budget.

## Phase 1 — Native clearance in Both

- Start with a 2D capsule changing from crouching to standing. Support the
  existing synchronous and bounded 2D operations in `Both`, using the same
  native clearance as `TwoD`. Check bounded 3D admission in `Both` against the
  same independence rule.
- Compare the same scene in `Both` and the corresponding pure mode. Exercise
  touching, a native blocker, an overlapping shape in the other dimension,
  exhausted budget, and a throwing notification. Preserve registration, stable
  blocker order, and the existing publication contract from
  [GRV-Issue-070](../issue-tracker.md#grv-issue-070--collider-reconfiguration-exit-failure-could-interrupt-publication).
- Cover successful changes and blocked attempts through the public entry points.
  Verify restored shape and pose, replay observations, and warmed bounded time
  and allocation against the pure-mode control.

### Phase 1 evidence

The new regressions failed at the old mode gates on `c4e16aa9`. In the
candidate, synchronous and bounded planar calls use the same native registry
in `TwoD` and `Both`, and bounded spatial calls do the same in `ThreeD` and
`Both`. Explicit mode checks keep both bounded overloads and the planar
synchronous overload out of `Mixed`.

The planar capsule and spatial sphere tests put a partitioned collider from
the opposite dimension inside the proposed shape. Native exact touching is
accepted, one raw unit of native penetration is blocked, and the first native
blocker and bounded work match the corresponding pure mode. Exhausted budgets
leave authoritative and solver-cache hashes intact. The registration-reuse
test retains the original native first blocker. The 2D notification test
verifies that an accepted transaction remains visible and all captured pairs
retire despite throwing callbacks. Accepted planar and spatial postures restore
shape and pose through JSON and MemoryPack and then match four authoritative
frames in a fresh `Both` context.

Both solutions built with `UseLocalLsfStack=true`. Release passed 8,766 tests
and covered 55,053 lines, 22,931 branches and 5,851 executable methods.
ReleaseLean passed 8,670 tests and covered 55,046 lines, 22,927 branches and
5,848 executable methods. Both reached 100% reported coverage. DocFX built
with zero warnings. On native
Windows x64, both configurations reproduced all 63 shared fixture frames and
their hashes from `c69e24ad`. The closeout records the subsequent hosted
matrix covering both phases.

#### Warm bounded transaction comparison

The disposable probe builds from `artifacts/phase1-native-posture/Probe.csproj`
in Release with `UseLocalLsfStack=true`, then launches `Probe.dll` twice, the
second time with `reverse`. Run from the repository root. It uses a published
64 Hz world, one registered kinematic capsule and 32 native obstacles, then
adds 40 opposite-dimensional colliders only in `Both`, including one at the
capsule. Applied trials alternate same-family heights 1 and 3 at radius 0.5,
moving the tall center one world unit along the capsule axis. Blocked trials
repeat the tall request with a native radius-0.5 blocker centered 2.75 world
units along the axis. Work, result, blocker, shape and registration are checked
for every transaction. The probe reuses scratch and times the posture call
including accepted publication, with the simulation step outside the sample.

The Windows x64 Core i7-9700K host used SDK 10.0.400 and runtime 10.0.11.
Two process launches used opposite scenario order, at least two seconds of
warmup per case, and 16 alternating
AB/BA pairs per case per launch. Each timed sample contained 160 calls. The
128 pairs are under `artifacts/phase1-native-posture/launch-1.csv` and
`launch-2.csv`. This table shows the native control and `Both` medians in
microseconds, with percentage changes calculated from each paired sample.

| Bounded posture | Pure median | Both median | Paired change | Warm B/call, pure and Both |
| --- | ---: | ---: | ---: | ---: |
| Planar applied | 4.957 | 4.987 | −0.30% | 0 |
| Planar blocked | 3.631 | 3.644 | +0.65% | 0 |
| Spatial applied | 14.476 | 14.493 | +0.19% | 40 |
| Spatial blocked | 6.140 | 6.115 | −0.68% | 0 |

Work was identical across modes. Each call charged 2 discovery and 33 candidate
units, with 33 geometry units for applied postures and 34 for blocked ones.
All four paired interquartile ranges crossed zero. The existing 40 B spatial
accepted-publication cost is recorded under
[GRV-Benchmark-044](../benchmark-signal-hardening-backlog.md#grv-benchmark-044).

## Phase 2 — Mixed clearance and publication

- Start with a 2D capsule posture change underneath a 3D overhang within the 2D
  collider's slab. Reuse the mixed query geometry and committed slab rules.
  Include the reverse case of a 3D posture change blocked by an embedded planar
  collider.
- Before expanding the existing API, settle how callers identify a blocker in
  either dimension. Preserve the dimensional return types and documented blocker
  scope of existing overloads. Evaluate a dimension-tagged result for callers
  requesting mixed clearance. Define native/mixed blocker order and a single
  bounded work budget that accounts for both searches.
- Prove the full candidate against eligible blockers before publishing. Keep
  touching admissible, honor physical filters, and preserve state on blocked or
  incomplete work. On success, refresh native and mixed memberships and retire
  affected pairs in stable order. Expose callback failures after physical
  acceptance.
- Validate both directions, disabled/self/trigger pairs, thickness overrides,
  blocker ordering, budget exhaustion, CCD/query visibility, restored
  continuation, and full-step time and allocation. Update the host and query
  guides and run the applicable Release and ReleaseLean coverage gates before
  accepting each slice.

### Phase 2 decisions

`TryReconfigureColliderMixed` on either body needs `PhysicsRuntimeMode.Mixed`
and accepts the same families as the native bounded overloads. The first
proven blocker is a dimension-tagged registered root. Native checks run first,
then the opposite registry in registration order, using the same work meter.
Triggers, same-agent colliders and physically filtered pairs do not block.
The registry scan includes colliders outside voxel coverage. An unchanged
request confirms the existing state without scanning for blockers.

The exact classifier uses committed slab geometry, including per-collider
thickness. It distinguishes exact touching from positive penetration before
contact-depth rounding. Circular slabs use the native finite-cylinder exact
tests. Nonzero-axis capsule slabs support spatial cuboids with identity
rotation, and planar AABB slabs support spatial sphere and capsule
candidates. Compound parts are charged before they are tested. Unsupported
leaf pairs with intersecting bounds make the result incomplete. Tilted cuboids
against nonzero-axis capsule slabs, other stadium pairs, and planar polygon
prisms need additional exact classifiers.

Incomplete or blocked work leaves live state intact. Acceptance refreshes
both memberships and invalidates CCD state before the publisher. Native exits
precede Mixed exits, and Mixed pair retirement snapshots stable pair keys.
Notification failures are reported after acceptance. A context reset during
retirement discards remaining old pairs. The native exit paths also recognize
reset and disposal before continuing retirement.

### Phase 2 validation

Both directions cover touching and positive penetration, blocker identity and
ordering, compound accounting, policy exclusions, and atomic budget failure.
An adversarial mode switch exercises a retained pure-mode slab too large to
double into a scalar. A parented planar host test exercises a one-raw-unit Y
round trip. Accepted postures publish membership before callbacks, and restored
postures match the next fixed step with CCD moving against the resized target.

Both solution profiles built with `UseLocalLsfStack=true`. Release passed
8,791 tests and covered 55,212 lines, 23,057 branches, and 5,868 executable
methods. ReleaseLean passed 8,694 tests and covered 55,205 lines, 23,053 branches,
and 5,865 executable methods. Both reached 100% reported coverage. The library
also built in both profiles against the released packages, and DocFX built
with warnings treated as errors. Both Windows x64 replay captures reproduced
all 63 shared fixture frames and their hashes from Phase 1. The closeout
records the subsequent hosted matrix covering both phases.

### Warm Mixed posture and full-step comparison

The disposable probe measured the Phase 2 worktree based on `059d9671`.
Build it with
`dotnet build artifacts/phase2-mixed-posture/Probe.csproj -c Release -p:UseLocalLsfStack=true`.
Run `Probe.dll` from the repository root twice, supplying `reverse` to the
second run. The probe uses a 64 Hz Mixed
world with zero gravity and default pooling, one actor, 32
bodyless colliders per dimension, and one opposite-dimension obstacle.
The remote colliders are on an eight-by-four grid at five-unit spacings
starting at X/Z (8, 8). The planar actor alternates capsule heights 1 and 4
at radius 0.5, with a unit spatial cuboid obstacle along Z. The spatial actor
alternates sphere radii 0.5 and 1.5, with a planar circle of radius 0.5 along X.
Both keep the origin as their root and use a slab half-thickness of 0.5.
The actor is kinematic for disjoint and blocked trials. The obstacle is 6 units
out for accepted replacements and 1.75 units out for repeated blocked expansions.
The trigger workload uses a dynamic actor with the trigger at the origin. It
checks exactly one Mixed exit during each accepted call and one enter when the
next step recreates the pair.

For each workload, the control runs `Simulate()` and `LateSimulate()` on the
same scene without a posture request. The treatment issues one bounded
request immediately before each step. API-only rows time the request and
any accepted publication without stepping. The probe checks the status
and blocker on every attempt, reuses scratch, and reads per-thread allocated
bytes around each sample. Two opposite launch orders used at least 0.9 s of
per-case warmup and 13 samples of 200 operations each per launch, alternating
the control and treatment order. The host was Windows x64 Core i7-9700K with
SDK 10.0.400 and runtime 10.0.11.

| Workload | API median (µs) | Control step median (µs) | Step with posture median (µs) | Paired step delta (µs) | Warm B/step with posture |
| --- | ---: | ---: | ---: | ---: | ---: |
| Planar applied | 13.67 | 38.63 | 55.78 | +15.98 | 0 |
| Planar blocked | 10.53 | 38.98 | 52.28 | +11.78 | 0 |
| Planar applied with one trigger pair | | 41.23 | 198.09 | +150.60 | 448 |
| Spatial applied | 31.15 | 43.31 | 79.43 | +35.18 | 40 |
| Spatial blocked | 3.01 | 46.85 | 52.03 | +4.92 | 0 |
| Spatial applied with one trigger pair | | 45.01 | 118.00 | +66.08 | 488 |

Controls measured 0 B/step. Each request charged 2 discovery and 66 candidate
units. Geometry charges were 66 for disjoint accepted changes, 67 for blocked
changes, and 65 when the opposite obstacle was a trigger. The full-step
trigger rows include waking the actor, exiting the old pair, and building the
new pair. Paired deltas stayed positive in both launches, with trigger median
deltas of +146.00 to +166.99 µs for planar and +63.25 to +69.27 µs for spatial
postures. Raw samples are in `artifacts/phase2-mixed-posture/observed-1.csv`
and `observed-2.csv`.

The no-pair spatial result matches the 40 B accepted-publication signal in
[GRV-Benchmark-044](../benchmark-signal-hardening-backlog.md#grv-benchmark-044).
Both one-trigger workloads added another 448 B per cycle. The Mixed pair
snapshot was the likely allocation source in this first comparison. The
trigger timing includes the narrow-phase work to recreate the pair.
[GRV-Benchmark-045](../benchmark-signal-hardening-backlog.md#grv-benchmark-045)
tracks that repeated retirement workload.

### Mixed pair retirement follow-up

The follow-up on `bb7c483a` split each cycle into the posture request and
the following full fixed step. It reused the same body counts, grid, sizes,
pose, and 64 Hz settings as above. Both the trigger and disjoint trials used
dynamic actors. The disjoint obstacle was 6 units away. Each measured trigger
cycle verified exactly one exit during the request and one enter during the
step. Controls stepped the compact actor in the matching scene without a request.

Build `artifacts/mixed-posture-retirement/Probe.csproj` in Release using the
released dependencies. Preserve the baseline and candidate binaries in separate
directories and run baseline, candidate, candidate, baseline, reversing case
order for half the launches. Each case warmed for at least one second and each
launch captured 15 alternating sample pairs of 240 operations. The host was
Windows x64 Core i7-9700K with SDK 10.0.400 and runtime 10.0.11. Timings below
show the range of launch medians or paired median deltas. The allocation column
measures the posture call. All following steps and controls measured 0 B.

| Workload | Baseline B/call | Candidate B/call | Baseline call (µs) | Candidate call (µs) | Candidate next-step paired delta (µs) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Planar, disjoint | 0 | 0 | 15.13–20.57 | 13.37–21.16 | +3.02 to +5.12 |
| Planar, one trigger | 448 | 0 | 16.27–18.29 | 16.04–17.00 | +121.44 to +124.32 |
| Spatial, disjoint | 40 | 0 | 37.69–38.58 | 36.29–36.63 | +14.49 to +15.47 |
| Spatial, one trigger | 488 | 0 | 38.39–67.71 | 38.53–65.89 | +21.49 to +34.16 |

The same allocation results repeated in both matched launches. An earlier
baseline launch order yielded 40 B for the disjoint planar call before the
paired captures. The empty native-snapshot guard removed that allocation as
well. Raw split samples are `artifacts/mixed-posture-retirement/paired-*.csv`.
The timings did not establish a repeatable latency improvement.

The source and split allocation readings isolate the 448 B in Mixed retirement.
On x64 the list and its first eight-slot array account for 40 + 24 + 8 × 48 B.
The context now keeps one cleared idle snapshot. An invocation checks it out
through callbacks, then returns it only while its context lifetime is current.
Nested calls can allocate another snapshot while the outer invocation holds
its own. Empty native snapshots are skipped for both body dimensions. The
warmed allocation test failed on the baseline and passed with the fix, and a
primed nested-call test checks independent snapshots and ordered exits.
Rerunning the Phase 1 spatial applied capsule probe against the candidate
confirmed 0 B per accepted call in both `ThreeD` and `Both` across 32 paired
samples in two opposite launch orders. This closes the measured no-pair cost
in [GRV-Benchmark-044](../benchmark-signal-hardening-backlog.md#grv-benchmark-044).
The native path still takes a snapshot when native pairs need retiring.

To attribute the planar timing, run
`dotnet-trace collect --profile dotnet-sampled-thread-time -- dotnet Probe.dll profile-planar`
with the baseline binary and repeat with `profile-spatial`. Version 10.0.750501
captured about 46% of the sampled planar main-thread time in
`WideOrientedBox.TryGetCenteredCapsuleSlabContact`, called during Mixed
candidate processing. Trigger events keep the contact details that diagnostics
and replay consume. A boolean overlap check would change that contract. Exact
duplicate-axis elimination in the geometry owner has a narrower proof surface.
A vertical box's upper and lower corners can generate identical planar axes,
and the two capsule core endpoints coincide at zero length. The spatial trace
instead gave substantial weight to 3D partition work during publication.
The backlog keeps both timings attached to their measured shape pairs.

Release passed 8,794 tests and ReleaseLean passed 8,697 against the released
dependency graph. Both met the full reported line, branch, and executable-method
coverage gate and reproduced the 63 Windows x64 shared replay frames from
Phase 2.

<a id="cuboid-capsule-slab-contact-rebuild"></a>

### Cuboid–capsule slab contact rebuild

The follow-up measured Gravitas `548df65d` against FixedMathSharp
`c2d7b88` and the same provider with the axis-deduplication patch. The
upper and lower box corners produce identical candidate axes when the exact
local Y basis has zero X/Z projection. A zero-length capsule core likewise
produces two identical endpoint axes. The solver retains the first occurrence
of each axis in its original order. A tilted box and even a one-raw-unit core
keep their distinct features. After world up passes, later pure vertical
axes scale their projected rational depth and exact integer axis length
equally. They have no radial term and cannot separate or replace an earlier
tie. Pruning them in a separate paired run saved about 6 µs per planar cycle
on top of the corner and endpoint deduplication. Reusing a planar projection
square in the axis pass produced overlapping timing ranges and was dropped.

The existing split workload used the same 64 Hz scene, trigger pair, shape
sequence, and sample layout. Build the probe at
`artifacts/mixed-capsule-sat/Probe.csproj` in Release with
`UseLocalLsfStack=true`. The balanced launches used baseline, candidate,
candidate, baseline, with reversed case order in the second pair. The
Gravitas binaries had identical SHA-256 hashes and the geometry binaries
had distinct hashes. Each process captured 15 samples of 240 operations
per case after at least one second of warmup.

| Planar one-trigger workload | Baseline launch medians | Candidate launch medians |
| --- | ---: | ---: |
| Posture request and following step (µs) | 167.99–173.87 | 118.32–124.16 |
| Paired request and step delta (µs) | +130.68 to +136.29 | +82.43 to +85.13 |
| Following step alone (µs) | 152.73–157.73 | 103.74–107.94 |
| Paired following-step delta (µs) | +115.59 to +119.97 | +67.82 to +68.28 |
| Warm allocation per cycle (B) | 0 | 0 |

This reduces the complete planar cycle by about 29% and its incremental cost
by about 37%. The spatial sphere–circle workload serves as a control for
run-order variance. The patch only changes the cuboid–capsule slab solver.
Accepted and blocked mixed clearance use their existing strict geometry.
Raw data are in `artifacts/mixed-capsule-sat/baseline-5.csv`,
`baseline-6.csv`, `vertical-3.csv`, and `vertical-4.csv`. Intermediate
`final-3.csv`, `final-4.csv`, `vertical-1.csv`, and `vertical-2.csv`
isolate vertical pruning. The `dedup-*.csv` and `reuse-*.csv` captures
retain the discarded arithmetic comparison.

The separate geometry probe compared all raw outputs for 8,210 identical
queries, including vertical and tilted boxes, zero and odd capsule cores,
touching, one-raw separation, and clamped depth. Both produced 6,046 hits,
including 7 zero-depth contacts and 327 clamped depths. The output comparison
includes both anchors' exact internal terms, normal, depth, and clamping flag.
Its SHA-256 is
`81DECD192EACFB18FB927EC5012CA9223D6AFDC7B90001CDA53F3DF5F859067C`.

The Mixed workload also reproduced all 256 authoritative-with-solver-caches
hashes. The probe captured one hash after the posture request and one after
the following step, across 64 cycles per dimension. Each cycle checked the
expected trigger exit and enter.

On 2026-12-08, FixedMathSharp Release and ReleaseLean passed 7,475 and 7,453
core tests, respectively, plus 49 Chronicler tests per profile. Gravitas
passed 8,794 and 8,697 tests with `UseLocalLsfStack=true`. Both libraries
met their full line, branch, and executable-method coverage gates in both
profiles. Both Gravitas profiles reproduced all 63 shared Windows x64 replay
frames.

<a id="remaining-mixed-contact-rebuild-cost"></a>

### Remaining Mixed contact rebuild cost

The next profile used Gravitas `7abd9e5c` and its pinned FixedMathSharp
`0f75be4`. The sampled-thread traces compared the overlapping trigger resize,
the same resize with a disjoint obstacle, and the trigger scene stepped without
requests. The baseline trigger trace included the exact cuboid–capsule slab
solver on 29.8% of samples and its radial comparator on 23.1%. The candidate
recorded 19.6% and 12.1% respectively. These are inclusive shares of sampled
time. Grounding was present in all three scenarios, including the quiet
control, and the matched disjoint resize added only about 2–4 µs to its
following step in the confirmation run.

The solver now skips its later box and cross axes when the box quaternion is
exactly identity and the rotated capsule direction has exactly one zero
component. World up, the capsule axis, and its normal have already tested
all three cardinals. Along a cardinal, axis length and the radial square root
scale exactly. The later axes therefore have identical separation, depth,
and tie results, including clamping, and the previously selected witnesses
retain their original precedence. A one-raw-unit oblique component keeps the
full box pass. Selectively skipping cardinals for arbitrary box orientations
performed similarly on this workload, and a shared two-radical comparison
shortcut gave inconsistent timings. The local box-pass reduction is the
retained change.

The split probe in `artifacts/mixed-posture-residual/Probe.csproj` used
Release and `UseLocalLsfStack=true`, with the same 64 Hz world and sample
layout as the preceding follow-up. The baseline and candidate used bit-identical
Gravitas assemblies and distinct FixedMathSharp assemblies. The confirmation
launches used baseline, candidate, candidate, baseline, with opposite case
orders. These ranges show launch medians and paired median deltas.

| Planar one-trigger workload | Baseline | Candidate |
| --- | ---: | ---: |
| Posture request and next step (µs) | 121.21–124.44 | 98.03–103.04 |
| Paired request and step delta (µs) | +83.91 to +85.67 | +61.66 to +65.21 |
| Posture request alone (µs) | 15.35–16.25 | 14.72–15.91 |
| Next step alone (µs) | 105.82–108.01 | 83.46–87.25 |
| Paired next-step delta (µs) | +68.56 to +69.47 | +47.09 to +48.80 |
| Warm allocation per cycle (B) | 0 | 0 |

All four matched orders reduced the trigger cycle's paired delta. The earlier
comparison ranged from 4.51 to 23.62 µs of improvement with larger variation
in the disjoint controls. Its CSVs are `baseline-3.csv`,
`baseline-4.csv`, `final-1.csv`, and `final-2.csv`. Confirmation data are
`baseline-5.csv`, `baseline-6.csv`, `final-5.csv`, and `final-6.csv` in the
residual probe directory.

Use `dotnet-trace collect --profile dotnet-sampled-thread-time -- dotnet Probe.dll profile-planar`
with each frozen binary. The baseline variants `profile-control` and
`profile-disjoint` isolate the cached trigger and disjoint resize scenes.
The geometry probe compared raw fields across 8,231 queries, with both
cardinal signs and one-raw oblique axes, rotated boxes, short cores, and
scalar-boundary fixtures. All output bytes matched, including exact anchor
terms, normals, depth, and clamping. The workloads also matched all 256
authoritative-with-solver-caches hashes around posture publication and the
next fixed step.

FixedMathSharp passed 7,477 Release and 7,455 ReleaseLean core tests plus
49 Chronicler tests per profile. Gravitas passed 8,794 and 8,697 tests with
`UseLocalLsfStack=true`. Both libraries met the full reported line, branch,
and executable-method coverage gates in both profiles. Both Gravitas profiles
reproduced all 63 shared Windows x64 replay frames.

<a id="capsule-slab-exact-rebuild"></a>

### Capsule–slab exact rebuild

The follow-up compared Gravitas `cf349f8a` with FixedMathSharp `c586f464`
against the same Gravitas binary with the upstream solver change. In the
baseline sampled-thread trace, the exact solver appeared on 19.1% of samples
for the repeating planar trigger cycle. In the isolated solver trace,
the general radial comparator appeared on 68.0% of samples and radial depth
materialization on 17.5%. These are inclusive shares of sampled time.

FixedMathSharp now cancels the common normalized radius when two planar axes
tie on rounded depth. Against a vertical axis it subtracts that radius from
the other numerator at the vertical axis's exact scale. The same comparison
also works with zero radius and a tilted incumbent. Other tilted comparisons
retain the general comparator. For an identity box and a cardinal capsule
whose center is inside the closed X/Z footprint, each corner axis's normalized
margin is bounded below by the smaller cardinal margin. Both cardinal margins
are nonnegative, so flooring the roots cannot lower a corner depth below
the already tested cardinal depths. The corner axes can neither separate the
shapes nor replace the earlier witness, including on the footprint boundary.
The shortcut requires exact signed differences that fit in Fixed64.

The Release probe in `artifacts/mixed-posture-axis-screen` used the same
64 Hz world as the preceding comparison, with two alternating capsule heights
(1 and 4 units at radius 0.5), a centered identity cube trigger (half extent
0.5 on each axis), and 32 quiet colliders per dimension. The planar slab
uses a half thickness of 0.5. Each cycle checks for one exit during the
request and one enter during the following step. The isolated probe alternates
the same core lengths (0 and 3 units) and checks the depth and normal on every
solve. Build the probe with
`dotnet build artifacts/mixed-posture-axis-screen/Probe.csproj -c Release -p:UseLocalLsfStack=true`.
Run `dotnet Probe.dll` with and without `reverse` for the full cycle and
`dotnet Probe.dll kernel` for the isolated solve. Sample separately with
`dotnet-trace collect --profile dotnet-sampled-thread-time -- dotnet Probe.dll profile-planar`
or `kernel-profile` in place of `profile-planar`.

The confirmation used baseline, candidate, candidate, baseline launch order
on Windows x64 (Core i7-9700K, .NET SDK 10.0.400 and runtime 10.0.11).
Only the FixedMathSharp assembly changed. Each launch warmed the workload,
then collected 15 samples of 240 cycles per case with alternating treatment
and control order. The isolated solve used 15 samples of 2,048 calls. Ranges
show launch medians. Paired deltas subtract the no-request step within each
sample before taking the median.

| Planar one-trigger workload | Baseline | Upstream candidate |
| --- | ---: | ---: |
| Isolated exact solve (µs) | 37.94–38.10 | 7.64–7.68 |
| Posture request and next step (µs) | 98.50–101.97 | 65.11–67.36 |
| Paired request and step delta (µs) | +61.86 to +64.09 | +28.47 to +29.51 |
| Posture request alone (µs) | 14.86–15.55 | 13.77–14.98 |
| Next step alone (µs) | 83.55–86.41 | 51.32–52.54 |
| Paired next-step delta (µs) | +46.92 to +48.77 | +14.38 to +14.67 |
| Paired next-step delta with disjoint obstacle (µs) | +2.76 to +3.03 | +2.90 to +4.04 |
| Warm allocation per solve or cycle (B) | 0 | 0 |

The exact tie change alone cut about 5–8 µs from the paired next step in
the screening runs. The footprint check accounts for most of the combined
gain. Confirmation samples are `baseline-7.csv`, `baseline-8.csv`,
`matched-final-1.csv`, and `matched-final-2.csv`, with companion
`*-kernel-*.csv` files. The sphere–circle control exercises different
geometry and showed no repeatable gain from this change.

The two assemblies produced byte-identical results for 10,279 direct
queries, including classification, clamping, normal, depth, and exact anchor
terms. The probe uses seed 45 for the 8,192 varied pairs and adds 2,048
identity-box cases with cardinal directions, raw-unit offsets on both sides
of the footprint boundary, and zero radius every seventeenth case. Another
39 cases check exact contact and one raw unit to either side. The raw records
contain 7,783 hits, including 42 touches and 335 clamped depths, and share
SHA-256
`309C08738C349E2D325458CC30F3210D576BD9D696FEF24711EF0830F8874D68`.
The repeating contact fixture also matched all 256 authoritative hashes
with solver caches included, captured after the request and after its fixed
step.

FixedMathSharp passed 7,490 Release and 7,468 ReleaseLean core tests plus
49 Chronicler tests per profile. Gravitas passed 8,794 and 8,697 tests
with `UseLocalLsfStack=true`. Both libraries met their line, branch, and
executable-method coverage gates in both profiles. All 63 shared Windows x64
replay frames matched the committed capture and fixtures in each profile.

<a id="split-mixed-publication-and-rebuild"></a>

### Split Mixed publication and contact rebuild

The follow-up used Gravitas `e5bed2bb` and FixedMathSharp `65d9a91` as the
baseline. The same 64 Hz probe wrapped the posture API and its next fixed step
in separate frames for sampled-thread profiling. The posture scope includes
clearance, publication, and pair exit callbacks. The step scope includes the
next `Simulate` and `LateSimulate`, including contact rebuild and re-entry.

| Inclusive share of phase samples | Repeated trigger | Disjoint resize | Trigger step without a request |
| --- | ---: | ---: | ---: |
| Mixed planar partition refresh during the posture API | 43.9% | 45.8% | — |
| Native planar partition publication during the posture API | 28.0% | 25.8% | — |
| Mixed contact processing during the step | 32.4% | 7.8% | 11.2% |
| Automatic grounding during the step | 42.7% | 55.9% | 60.7% |

Grounding was also a substantial cost in the no-request step. The disjoint
resize isolated publication from trigger pair recreation. Reusing the
accepted voxel prefix in both planar scans gave inconsistent cycle timings.
Avoiding inactive manifold row writes saved about 0.1 µs in an isolated
single-row insertion and copy, and its full-cycle results varied as well.
Both Gravitas experiments were discarded.

The retained FixedMathSharp change uses the existing identity-box, cardinal
direction, inside-footprint test to compare the three axis depths as exact
integer numerators over twice the Q32.32 unit. This cancels the cardinal axis
length and avoids square roots for this case. The axial contribution uses the
represented direction component and core length, so non-unit cardinal input
and half-raw depths retain their exact ordering. The vertical comparison still
classifies separation, ties keep world up before the capsule axis and its
normal, and the same support code materializes the winning witnesses. Other
orientations and exterior footprints use the general solver.

The Release comparison swapped only the FixedMathSharp assembly in the
same Gravitas and probe binaries. The host was Windows x64 (Core i7-9700K,
.NET SDK 10.0.400 and runtime 10.0.11). The launches alternated case order and
ran baseline, candidate, candidate, baseline. As before, each case recorded
15 samples of 240 request/step cycles and matched no-request steps. Each
isolated kernel launch recorded 15 samples of 2,048 calls. Ranges show
launch medians; paired deltas subtract the no-request step within each
sample before taking the median.

| Planar one-trigger workload | Baseline | Upstream candidate |
| --- | ---: | ---: |
| Isolated exact solve (µs) | 7.81–8.09 | 1.04–1.06 |
| Posture request alone (µs) | 16.80–17.47 | 15.50–16.31 |
| Next step alone (µs) | 59.46–60.01 | 48.39–48.91 |
| No-request control step (µs) | 41.02–41.39 | 39.01–39.71 |
| Paired next-step delta (µs) | +18.31 to +18.94 | +8.30 to +10.39 |
| Paired request and step delta (µs) | +34.98 to +35.54 | +23.53 to +26.50 |
| Warm allocation per solve or cycle (B) | 0 | 0 |

The baseline cycle ran slower than in the previous session. The matched
launches saved 8.5–12.0 µs of paired cycle overhead. The complete posture
request still took roughly 16 µs in the trigger case and varied on the
disjoint control. The spatial sphere–circle control had larger timing
variation and exercised different geometry.

Build `artifacts/mixed-posture-phase-split/Probe.csproj` in Release with
`-p:UseLocalLsfStack=true`. Use `dotnet Probe.dll` with and without
`reverse`, `dotnet Probe.dll kernel` for isolated timing, and
`dotnet-trace collect --profile dotnet-sampled-thread-time -- dotnet Probe.dll profile-planar`
for the trigger trace. Use `profile-disjoint` and `profile-control` for its
two controls. Timing captures are `matched-baseline-{1,2}.csv`,
`matched-final-{1,2}.csv`, and the companion `matched-kernel-*.csv` files.

All 10,279 direct geometry records matched byte for byte. So did the live
Mixed records across four scenes covering planar and spatial changes against
an overlapping trigger or a disjoint obstacle. Those records include active
manifold rows and their raw anchors, pair keys, ordered voxel coordinates,
callback counts, and charged query work. Each scene ran 64 cycles, with one
authoritative hash after the request and one after its fixed step. All 512
hashes matched with solver caches included.

FixedMathSharp passed 7,500 Release and 7,478 ReleaseLean core tests plus
49 Chronicler tests per profile. Gravitas passed 8,794 and 8,697 tests
with `UseLocalLsfStack=true`. Both libraries met their line, branch, and
executable-method coverage gates in both profiles. All 63 shared Windows x64
replay frames matched the committed capture and fixtures in each profile.

<a id="batched-posture-partition-refresh"></a>

### Batched posture partition refresh

The batch probe used Gravitas `cd6a91bf` with its pinned FixedMathSharp
`62666566` on Windows x64 (Core i7-9700K, SDK 10.0.400, runtime 10.0.11).
It held the population fixed while varying the number of serial posture
requests before each 64 Hz step. Sixteen planar actors were laid out in
a 4-by-4 grid at seven-unit spacing. Commands alternated a radius-0.5
capsule between heights 1 and 4 at its unchanged body position. Another
32 colliders per dimension were placed outside the lanes. Sleep and gravity
were disabled in both arms, so sleep transitions did not affect the paired
measurements.

The main case placed a unit spatial trigger cube at each actor's center and
checked the expected exits before the step and enters during it. A disjoint
trigger control shifted the same cubes three units along X, preserving
the registry population and charged work without pair retirement. A second
disjoint control used solid cubes. The native control used the bounded
2D call in `Both` with the same solid layout. Matched control steps used
the same scene without requests. For the batches of eight and sixteen,
half the changed actors occupy each posture in either batch direction, and
the no-request control starts with that same mix.

At sixteen changes the trigger trace attributed 46.0% of the API samples to
Mixed planar partition refresh and 26.4% to native planar voxel publication.
Pair retirement accounted for 2.1%. The disjoint trigger trace recorded
48.5% and 27.3% in those partition paths. These are inclusive sampled shares
within the API, which also includes preparation, clearance and callbacks.
For either trigger layout, the sixteen requests charged 32 discovery, 1,536
candidate and 1,280 geometry units per batch. The solid control charged 1,536
geometry units.

The fresh-process runs used baseline, candidate, candidate, baseline order
and reversed case order for the second launch of each. Each warmed case
collected 17 samples of 96 batches. Ranges below are medians from the two
baseline launches. The paired step delta subtracts the no-request step in
each sample before taking the median.

| Scene | Requests per step | Request batch (µs) | Paired following-step delta (µs) |
| --- | ---: | ---: | ---: |
| Mixed, overlapping triggers | 1 | 27–64 | +25 to +63 |
| Mixed, overlapping triggers | 8 | 179–196 | +28 to +46 |
| Mixed, overlapping triggers | 16 | 393–443 | +67 to +106 |
| Mixed, disjoint triggers | 8 | 167–170 | +11 to +31 |
| Mixed, disjoint triggers | 16 | 331–351 | +33 to +36 |
| Mixed, disjoint solids | 16 | 354–381 | +27 to +33 |
| Both, native 2D request | 16 | 124–134 | +10 to +17 |

The batch of sixteen overlapping triggers used roughly 2.5–2.8% of the
15.625 ms interval for requests, with 0 B of warm allocations in the request
and following step. The single-request timings fluctuated across launches
and describe this larger scene.

The prototype passed the body’s known awake state into native and Mixed
dynamic insertion. This removed the fresh-member registry lookup and let
insertion reconcile retained members' awake flags without a second dynamic
membership check. All 384 request and step snapshots matched, including
authoritative replay with solver caches, planar trigger callback order, ordered
voxel coordinates and charged query work.

In three confirmation launches the two frozen builds ran in alternating
order within the same process, isolated by assembly load contexts. Each
launch recorded 149 paired samples of sixteen batches per case. For the
sixteen-trigger batch, the prototype's median paired request difference was
26.3 µs faster, 16.7 µs faster, and 7.6 µs slower. Thread-cycle differences
changed direction as well. The disjoint trigger cases ranged from 1.7 to
14.4 µs slower by wall time. The native control ranged from 5.9 µs faster to
4.5 µs slower. Two comparison launches using byte-identical baseline
binaries produced apparent trigger request savings of 1.4 and 14.1 µs. The
variance and the reversal in the optimized case left no repeatable batch
win, so the runtime change was discarded.

Native planar publication traces X/Z coverage at storage Y=0. Mixed
publication traces the finite slab with its own padding. A shared trace would
need to preserve those different admission rules, resident layers and
synchronous publication boundaries. Defer further tuning until a host
profile shows that serial posture bursts are material to its frame budget.

Build `artifacts/mixed-posture-batch/Batch.csproj` in Release with
`-p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true`. Use
`dotnet Gravitas.Benchmarks.dll` with and without `reverse` for the timings,
`replay` for the snapshot comparison, and
`dotnet-trace collect --profile dotnet-sampled-thread-time -- dotnet Gravitas.Benchmarks.dll profile trigger 16`
for the split profile. Replace `trigger` with `disjoint` or `both` for
the trace controls. The interleaved runs use
`dotnet Interleave.dll <probe-directory> forward baseline awake`, with
`reverse` for the reversed launch and `baseline-copy` in place of `awake`
for the identical-build comparison. Captures are `matched-*.csv`, `interleaved-*.csv`,
`null-*.csv` for the identical-build comparison, the phase traces and the
two replay files in that probe directory.
