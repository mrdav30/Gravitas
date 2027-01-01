# Projectile volleys and continuous collision detection

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[Planar](#planar-circle-sweeps) · [Pairs](#compact-pair-storage) · [Spatial](#spatial-volley-distribution) · [Launch](#spatial-launch-preparation) · [Impact](#spatial-impact-profile) · [Density](#volley-density)

<a id="planar-circle-sweeps"></a>

#### Planar circle sweeps before Phase 6

**2026-12-22 · [GRV-Benchmark-059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
On clean `bfedd23e`, repeat the [Phase 5](capacity-reference-evidence.md#phase-5) pinned Windows x64
Release profile with tiering off. In fresh processes run `volley-2d control`,
then 128 and 512 sync continuous, 128 and 512 spread continuous, 128
sync Auto and 1,024 sync continuous. First and reused synchronized
impacts took 33.25 / 29.15 ms at 128 and 116.77 / 116.54 ms at 512.
The disposable Phase 5 probe again counted 96 and 384 repeated
circle sweeps per impact. All reproduced the collected hit fields.

**Change.** A centered circle with the current scaled radius already
swept the same fixed-point segment against the static target. Keep
the full hit, including its anchor. Compound parts have no individual
registration IDs, so both reductions retain the first part on a tie.
Keep refinement for offset circles, radius mismatches, other movers
and kinematic targets whose frame preparation can change geometry.
Dynamic and kinematic sources share this decision. Eligibility,
ordering, closing checks and declared surface admission still run.
There is no new cache, public API or replay state.

**Comparison.** Run the candidate in the original order, HEAD twice
in reverse, then the candidate in the original order. Each cell gives
the two launches in ms. Sync rows measure impact ticks 30 and 94.
For spread, take the median of four impact ticks in each passage.
The no-fire control uses the median over each corresponding 20-tick
window. Keep the same 256-unit march, firing lanes and support settings.

| Shots and schedule | HEAD first | Candidate first | HEAD repeat | Candidate repeat |
| --- | ---: | ---: | ---: | ---: |
| No fire | 0.74 / 0.75 | 0.73 / 0.82 | 0.75 / 0.75 | 0.73 / 0.78 |
| 128 sync | 29.52 / 28.23 | 22.39 / 18.99 | 27.36 / 28.82 | 18.70 / 19.09 |
| 128 sync Auto | 27.68 / 27.65 | 19.02 / 19.16 | 27.40 / 27.79 | 22.05 / 18.94 |
| 128 spread | 8.10 / 7.59 | 5.41 / 5.59 | 7.65 / 7.59 | 5.76 / 5.39 |
| 512 sync | 113.91 / 117.26 | 104.75 / 78.95 | 113.57 / 111.46 | 84.12 / 77.32 |
| 512 spread | 29.03 / 28.74 | 19.44 / 20.43 | 27.73 / 27.89 | 19.40 / 19.68 |
| 1,024 sync | 234.30 / 231.09 | 168.77 / 165.86 | 235.17 / 233.24 | 161.96 / 163.79 |

All rows use continuous detection except the Auto row and control.
The median of the four 128-shot synchronized impacts fell from 28.52
to 19.04 ms. With four groups of 32, candidate physics peaks were
6.28 and 6.12 ms. All 16 spread impacts at 512 still missed the 10 ms
physics cap. At 1,024 the median impact fell from 233.77 to 164.82 ms.
Peak scenario backlog fell from 203.97 / 202.03 to 137.56 / 134.66 ms.
Flight alone still missed the cap. These short runs give no sustained
capacity guarantee.

**Order check.** Another test launch overlapped the first candidate
512-shot synchronized run. Keep its 104.75 ms first impact in the table. After the
other suites finished, repeat continuous sync in fresh processes,
HEAD then candidate twice then HEAD. Run 128 before 512 for HEAD and
512 before 128 for the candidate. The four-impact median fell from
29.47 to 18.99 ms at 128 and from 116.57 to 81.88 ms at 512. Neither
synchronized tier fits the 10 ms physics cap.

All 43 uninstrumented runs matched HEAD per configuration on replay,
ordered queries and contacts, flight, hit and TOI counts, and both
allocation columns across all 5,504 measured frames. The 128 sync reuse
window still allocated 872 physics bytes versus 152 without fire.
The trajectory and work checks also matched in both probe builds.

**Attribution.** In the two probe builds the mean time for refinement
and admission on frames 30 and 94 fell from 8.94 to 0.15 ms at 128
and from 35.84 to 0.44 ms at 512. The number of convex sweeps in
this stage fell to zero in both cases. Collection still ran 128 or
512 sweeps and dynamic search 32 or 128. The candidate spent 12.60
and 48.52 ms respectively in collection alone. Probe times include
instrumentation. Next separate broad-phase traversal from the cost of
testing the candidate shapes.

**Validation.** The added checks passed on HEAD and the candidate.
They cover separating from initial overlap before a later impact and
refining offset and resized circles with and without a declared surface.
Windows x64 passed 9,984 Release and 9,845 ReleaseLean tests with full
reported line, branch and executable-method coverage. Linux x64 under WSL
passed 292 and 291 focused tests respectively and reproduced the 128 sync
and 512 spread continuous traces and work in Release. All 14 replay fixtures
matched across the four x64 lanes. ARM64 was outside this run. The
[CCD guide](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md#which-targets-can-block-a-sweep)
built without warnings. The local capture includes the runtime and test
diff against HEAD, logs, frame data, stage summaries and replay captures
under `artifacts/benchmark-059-circle-bfedd23e/`.

<a id="planar-static-collection"></a>

#### Planar static collection before Phase 6

**2026-12-22 · [GRV-Benchmark-059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
On clean `2d3f3654`, repeat the [circle reuse protocol](#planar-circle-sweeps)
with the same four pins, Windows x64 Release build and tiering off.
First and reused synchronized impacts took 18.89 / 19.37 ms at 128
and 117.41 / 78.07 ms at 512. The first trial of the change took
7.90 / 11.41 and 30.94 / 32.40 ms. Keep these individual spikes
separate from the paired comparison.

**Profile.** Time the static collection call inside planar CCD, then
measure candidate gathering, per-candidate bounds, starting overlap and
the convex sweep inside it. The table shows means in ms over ticks 30
and 94 with probe overhead. The total also includes filtering, sorting,
result handling and instrumentation.

| Shots | Collection | Gathering | Bounds | Overlap | Convex sweep |
| ---: | ---: | ---: | ---: | ---: | ---: |
| 128 | 11.734 | 0.224 | 0.002 | 0.291 | 11.142 |
| 512 | 49.007 | 0.972 | 0.009 | 1.187 | 46.445 |

Every gathered candidate passed its bounds check. About 95% of
collection time went to the exact convex sweep. FixedMathSharp tested
all four edges and reconstructed a target anchor. These particular
shots meet the interior of a box face at right angles.

**Change.** In the shared planar segment sweep, compute the positive
gap between the leading circle support and the near box face directly.
Bounds already establish reach. Require axis-aligned travel whose
magnitude equals the segment length and a positive radius strictly
inside the transverse clearance. Keep the transverse coordinate in
the scaled box's local frame. Corner approaches, oblique travel,
rounded length mismatches, initial contact and all other shapes
keep their existing geometry. The direct calculation also serves
eligible relative-motion sweeps and public queries. Support queries
use a separate distance contract. No grid, dependency or API change.

**Repeat profile.** The same 128 and 512 candidates all hit the
face directly. Static collection averaged 0.302 and 1.197 ms per
impact tick, down about 97% at both sizes. Gathering accounted for
0.225 and 0.794 ms. The separate moving-target search still ran
32 and 128 general sweeps because lateral motion makes the relative
path oblique. It averaged 3.84 and 16.95 ms, compared with 3.57 and
16.29 ms on HEAD. Both profiles matched the uninstrumented traces,
work and allocations. Use the runs below for end-to-end timing.

**Comparison.** Run the candidate in the same order as the baseline,
then HEAD twice in reverse and the candidate again in the original
order. Each cell gives first / reused physics time in ms. Compare
frames 30 and 94 for sync and the median of four impact frames per
passage for spread. No fire uses the median over the corresponding
20-tick windows. Use continuous detection unless marked Auto.

| Shots and schedule | HEAD first | Candidate first | HEAD repeat | Candidate repeat |
| --- | ---: | ---: | ---: | ---: |
| No fire | 0.75 / 0.77 | 0.81 / 0.82 | 0.81 / 0.73 | 0.78 / 0.81 |
| 128 sync | 18.77 / 22.45 | 8.98 / 7.42 | 18.75 / 24.41 | 7.68 / 7.25 |
| 128 sync Auto | 19.88 / 20.06 | 7.55 / 7.67 | 19.09 / 19.55 | 7.48 / 7.52 |
| 128 spread | 5.42 / 5.76 | 2.50 / 2.48 | 5.42 / 5.48 | 2.42 / 2.39 |
| 512 sync | 79.31 / 84.17 | 31.75 / 30.69 | 77.27 / 78.11 | 29.53 / 30.79 |
| 512 spread | 19.04 / 19.68 | 7.49 / 7.52 | 19.13 / 19.61 | 7.20 / 7.43 |
| 1,024 sync | 162.96 / 161.18 | 69.79 / 70.63 | 159.51 / 157.79 | 69.87 / 64.43 |

**Reverse check.** Repeat synchronized continuous shots with HEAD,
candidate, candidate, HEAD. Run 128 then 512 on HEAD, 512 then 128 on
the candidate. Across these and the paired comparison, eight impacts
per build at 128 had a median of 19.17 ms on HEAD and 7.44 ms after
the change. All four candidate launches met the 10 ms physics cap.
The earlier 11.41 ms trial shows the limit of these short samples.

At 512 the corresponding median fell from 79.65 to 31.79 ms. The
largest candidate impact took 44.94 ms in a launch that also missed
the physics cap on four other ticks outside impact. Five of eight
impacts exceeded the full 31.25 ms scenario interval. Peak scenario
backlog was 13.74 ms and cleared on the next tick. With four groups
of 128, all 16 impacts passed the physics screen in the paired runs.
The last group fires 469 ms later than the first. The 1,024 sync
impact median fell from 160.34 to 69.83 ms. Flight still missed the
physics cap.

**Quality.** The 45 uninstrumented runs agreed with HEAD within each
configuration across 5,760 measured frames. The trace, ordered hits,
queries, work counts, TOI iterations and both allocation columns matched.
The 128 sync reuse window still used 872 physics bytes against 152
without fire. A disposable public
`SweepCircle` comparison on a translated box with seed 592 gave
byte-identical raw output on 10,000 segments, including 7,158 hits.
It compared hit status, distance, normal, anchor origin, local point and
world point across both axes and signs, near-unit lengths, near-corner
paths, starting contacts and endpoint perturbations.

**Validation.** The 241 focused tests passed against both HEAD and
the change, including six added cases covering the four approach
directions, scaled local anchors, endpoints, a corner miss and a
rounded near-unit segment. Windows x64 passed 9,990 Release and
9,851 ReleaseLean tests with full reported line, branch and executable
method coverage. Linux x64 under WSL passed 506 and 503 focused tests
respectively and reproduced the 128 sync and 512 spread continuous
traces and work in Release. All 14 replay fixtures matched across
the four x64 configurations. ARM64 was outside this run.
The [query guide](../../site/guides/QUERY_SERVICES.md) built without
warnings. Local logs, source diff, frame data, stage summaries,
differential outputs and replay captures are under
`artifacts/benchmark-059-collection-2d3f3654/`.

<a id="planar-relative-sweeps"></a>

#### 2026-12-24 · Planar moving targets

**Question.** Does sideways target motion still explain the cost of
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) after the
[first-use work](capacity-startup-evidence.md#volley-tiers)? Build an isolated Release archive of `c4989ab1`
with its four CI source pins. Repeat with only the Gravitas runtime DLL changed.
Use Windows x64, i7-9700K, .NET 10.0.16, `DOTNET_TieredCompilation=0` and frame
CSV. Run
[`sustain measure volley-2d`](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
with a 31-frame rehearsal. Keep all 256 marchers, the 128 simultaneous shots, 96
ordered hits, 32 misses and the plate ahead of the rear box.

**Attribution.** Time the relative search and its nested convex sweeps in a
disposable build. Use 32 cycles and take the median of the 31 reused impacts.
Change only the alternating target offset from ±1/16 to ±1/32 and ±1/8 unit.
These give 4, 2 and 8 units/s at 32 Hz. All three produced 32 relative searches
and 32 general sweeps per impact. At 4 units/s, 3.06 of 3.39 ms went to the
general solver. The other speeds spent 3.10 and 3.16 ms there. A first probe of
the face calculation removed all 32 general sweeps at each speed and brought the
entire search to 0.17–0.18 ms. Work and terminal hashes matched each
corresponding control.

**Change.** Extend the existing circle path in
[`QueryDetection2D`](../../../src/Gravitas/Queries/2D/Detection/QueryDetection2D.cs).
After bounds admission, require a positive gap and strict clearance for the full
circle across the face at both endpoints. Linear motion then excludes corner
hits throughout the segment. For an oblique crossing, use FixedMathSharp's fused
ratios to round physical distance once and translate the local anchor at that
rounded distance. Keep the full solver for uncertain normals, initial contacts
and possible corners. Support probes have a separate travel limit and retain
their perpendicular shortcut only. No public API, dependency, trajectory,
ordering or host policy changed.

**Uninstrumented results.** Compare first and reused physics frames in ms with
the
[volley runner](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz)
and continuous detection. The spawn columns measure physics on frames 27 and 91.
Commands and registration precede physics and count toward the scenario window.
At 1,024 shots the new spawn ticks cost 23.47 / 19.34 ms including commands. The
two impact frames are 30 and 94.

| Synchronized shots  |    HEAD spawn |     New spawn |   HEAD impact |    New impact |
| ------------------- | ------------: | ------------: | ------------: | ------------: |
| 128 planar          |   2.51 / 3.07 |   1.62 / 1.56 |   7.33 / 7.19 |   4.39 / 3.85 |
| 512 planar          |   6.53 / 7.76 |   7.48 / 6.36 | 31.96 / 31.20 | 16.23 / 16.91 |
| 1,024 planar        | 19.06 / 17.57 | 16.74 / 15.75 | 68.92 / 66.27 | 37.81 / 37.01 |
| 128 spatial control |   4.82 / 5.24 |   4.82 / 4.82 |   7.17 / 6.63 |   6.48 / 6.44 |

With four groups, peak planar impact physics went from 3.01 to 2.05 ms at 128
and from 9.32 to 4.28 ms at 512. The seven short comparisons including no fire
matched traces, frame work and both allocation columns. Treat spawn and spatial
timings as controls. Neither path was the target of this change.

**Sustained comparison.** At 128 synchronized shots the 250-impact physics p50 /
p95 / p99 / maximum fell from 8.295 / 10.414 / 15.400 / 16.870 to 4.003 / 5.377
/ 6.344 / 7.859 ms. Impacts over 10 ms fell from 18 to zero. The first impact
allocated 296,808 bytes in each run and every reused impact allocated zero. All
16,000 measured ticks matched work, event order and allocation counts. Both
ended at `a3b5410409eaba777c00fe8a445efa7b`. The 3,424 physics bytes after cycle
one remain outside impact. One march frame on HEAD took 39 ms. The candidate
stayed under the tick ceiling in this run. Scheduling and the integrated host
budget remain separate questions.

**Checks.** The separate 32-cycle replay matched every state and occupancy
sample. A disposable comparison of 32,000 circle sweeps against equivalent boxes
and polygons matched hit status, distance, normal, anchor and point, including
one-raw offsets around corners and travel near the scalar limits. Tests cover
half-even distance ties in four directions, moving anchors, a snapped length, a
corner miss and a support probe that travels beyond a face. Treating the probe
direction as a unit segment in a temporary build produced a false hit and failed
the new assertion. Restoring the direction contract passed all 104 focused
tests.

On Windows and Linux x64 (Ubuntu under WSL), Release passed 10,014 tests and
ReleaseLean passed 9,875 per platform. Both configurations had full reported
line, branch and method coverage. All 14 shared fixtures matched across those
four lanes. ARM64 was not run locally. Captures and the source patch are in
`artifacts/relative-059-c4989ab1/`.

**Decision.** Keep synchronized shots. The 512-shot impact still exceeds 10 ms
and 1,024 exceeds the entire 31.25 ms step. Profile the remaining impact work at
512 before changing another solver. For corner-heavy scenes, check whether
coincident capsule endpoints repeat sweeps in FixedMathSharp only if general
sweeps dominate there.

<a id="planar-burst-impact"></a>

#### 2026-12-24 · 512-shot planar impacts

**Question.** Where does time go on frames 30 and 94 after the
[moving-target change](#planar-relative-sweeps)? Run
`volley-2d 512 sync continuous` on an isolated Release archive of `888a48c5` and
its four CI pins. Keep 256 marchers, 32 moving targets, the thin plate and rear
box, 384 hits, 128 misses and 384 time-of-impact iterations. Use Windows x64,
i7-9700K, .NET 10.0.16, tiering off and frame CSV. The short run includes eight
warmup frames and checks its own replay. Assess [cold entry](capacity-startup-evidence.md#volley-tiers)
separately.

**Attribution.** Time nested calls in disposable builds. Read each pair as first
/ reused milliseconds. The original distribution pass took 7.52 / 9.64,
including 5.78 / 7.99 in 384 circle–box contacts. The continuous sweeps had
already placed those circles against the boxes. Constructing the discrete
contacts still used the general convex solver. Candidate searches took 4.39 /
4.76, partition preparation 1.99 / 2.72, discrete response 3.28 / 4.37 and
untouched pair cleanup 0.02 / 0.02. These inclusive samples overlap and include
timer overhead.

**Changes.** For an unrotated circle frame projecting strictly inside one box
face, use the face gap and normal to construct both
[finite anchors](../../site/guides/COLLISION_PIPELINE.md#planar-contact-samples).
That left 0.07 / 0.05 ms in the contact calculation. In the shared exact solver,
skip effective mass only at exactly zero normal speed with no possible bounce.
Retain the load for friction. The 384 exact normal calculations fell from 1.72 /
1.74 to 0.99 / 0.92 ms in separate probes.

**Comparison.** A first uninstrumented HEAD run during concurrent tests took
25.71 / 27.29 ms. Repeat after that load cleared. Interleave four launches per
build with only `Gravitas.dll` changed. Report medians in physics ms, with range
and misses across the eight impacts per build.

| Build         | First | Reused | Pooled median |       Range | Over 10 ms |
| ------------- | ----: | -----: | ------------: | ----------: | ---------: |
| HEAD          | 18.60 |  17.48 |         18.13 | 16.67–19.29 |        8/8 |
| Face contacts | 13.02 |  12.32 |         12.76 | 11.84–15.53 |        8/8 |
| Both changes  | 11.84 |  11.81 |         11.84 | 11.17–12.50 |        8/8 |

Work, hit order, replay trace and allocation counts matched every measured
frame. First impact allocated 1,038,736 physics bytes and reuse allocated zero.
Firing remained separate. Physics on frames 27 and 91 took 6.43–8.57 ms with
both changes. In a separate probe of the command window, registering bodies and
colliders took 0.82 / 0.62 ms within 3.25 / 1.42 ms of launch work. At 1,024 it
took 1.47 / 1.42 within 9.00 / 3.28 ms. Launch includes creation or
reinitialization and impulse. These times sit outside the physics budget.

**Controls.** Single paired runs at 128 synchronized shots went from 3.85 / 3.95
to 2.70 / 2.71 ms planar and 7.04 / 8.18 to 7.91 / 6.97 ms spatial. The latter
moved in both directions. Planar spread at 128 and 512 and the no-fire control
also matched their traces, work and allocation counts. At 1,024 synchronized
planar shots, impacts fell from 40.71 / 38.02 to 28.17 / 26.02 ms, while firing
still cost 17.38 / 16.97 ms in physics. All four flight frames also exceeded the
cap at 16.58–17.58 ms. Registration alone cannot explain those misses. One
paired run below 31.25 ms cannot establish room for the host.

For 128 simultaneous shots over 250 cycles of `sustain measure volley-2d` with a
disposable 31-frame rehearsal, impact p50 / p99 fell from 4.06 / 6.15 to 2.63 /
4.20 ms. No impact exceeded 10 ms. HEAD missed once on a march frame. All 16,000
measured frames matched work and allocation counts, with equal terminal state. A
separate 32-cycle replay matched all 2,048 frame hashes.

**Checks.** A disposable comparison of 8,000 circles against boxes and
equivalent polygons matched hit status and the complete contact. Vary face
direction, size, radius, gap and one-raw offsets near corners. The 203 focused
tests passed against both HEAD and the changed runtime. They include reversed
anchors, rotated frames, saved bounce, retained loads and a closing speed below
one raw unit.

On Windows and Linux x64 (Ubuntu under WSL), Release passed 10,026 tests and
ReleaseLean passed 9,887 per platform with full reported line, branch and
executable method coverage. All 14 shared fixtures matched across those four
lanes. ARM64 was not run locally. Logs, probes, the source patch and captures
are in `artifacts/burst-059-888a48c5/`.

**Remaining cost.** In the instrumented build the updated reused impact spent
3.56 ms in 1,024 planar candidate searches. Each shot checked for rotating
targets before the translational search. The original and dirty indexes together
took 3.10 ms across 2,048 tree queries, with 0.08 ms sorting.

In a disposable build alternate four launches per setting. In the control, fail
if the rotational check ever finds a target. In the other setting assume the
same negative answer. Both matched the original work, allocations and replay.
Compare within this experiment because its control ran slower than the
uninstrumented comparison. At 512, median impact fell from 13.77 to 11.94 ms,
still over budget on six of eight frames. At 1,024, median flight fell from
19.03 to 14.68 ms and impact from 31.02 to 24.91 ms. The bypass is unsafe in
general and stays out of the runtime.

**Decision.** Keep both measured contact changes and keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. The
median fell 35%, leaving roughly 1.84 ms over budget. Test whether the first
search can be ruled out safely when no eligible target turns. Include a target
that starts turning after a handoff and a mixed target. Preserve ownership,
filtering, candidate order and refresh after trajectory changes.

<a id="planar-candidate-reuse"></a>

#### 2026-12-24 · Planar candidate reuse

**Question.** Can the [512-shot volley](#planar-burst-impact) avoid a second
tree search without assuming the targets keep moving in a straight line? A
handoff can start or stop a turn mid-step. A kinematic pose reset can also
change motion without changing the bounds of the search.

**Change.** Keep both rotation and translation decisions. Reuse the previous
[planar lookup](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md) when all four
fixed-point bounds match. The service checks current lifetimes and removes
superseded entries again, including the previous list of updated paths. It then
appends the current updates in index order. Rebuilds, index edits, mixed use of
the buffers and loss of an inactive ID invalidate reuse. This requires one
optional bounds value per service and no extra result buffer. The spatial and
mixed searches keep their existing behavior.

**Attribution.** In disposable builds, count lookups and time nested tree
queries. At 512, both impact frames still made 1,024 requests. Each fresh lookup
visits the frame-start and updated indexes. The first prototype reused only
untouched lists and reduced tree queries from 2,048 to 1,216. Rechecking updated
bodies reduced that to 1,024. At 1,024 shots the corresponding counts were
4,096, 2,496 and 2,048. On frame 94, time in the two index queries, including
sorting, fell from 3.91 to 2.06 ms at 512 and 9.32 to 5.14 ms at 1,024. Use
uninstrumented processes for acceptance.

**Comparison.** Start with an isolated Release archive of `9e9c4193` and its
four CI pins on Windows x64, i7-9700K, .NET 10.0.16. Disable tiered compilation
and enable frame CSV. Alternate four pairs of fresh
`volley-2d <shots> sync continuous` processes, changing only `Gravitas.dll`.
Compare median physics ms across eight firing, sixteen flight and eight impact
frames per build and size. Keep the moving targets, thin plate, rear box, shot
schedule and order. At 512, 384 shots hit and 128 missed. At 1,024 the counts
doubled.

| Shots |        Firing |        Flight |        Impact | Updated impact range | Impacts over 10 ms |
| ----: | ------------: | ------------: | ------------: | -------------------: | -----------------: |
|   512 |   7.08 → 5.29 |   6.86 → 5.14 |  11.58 → 9.42 |           8.81–11.80 |              8 → 2 |
| 1,024 | 19.06 → 12.88 | 17.57 → 12.98 | 29.30 → 23.35 |          21.09–24.59 |              8 → 8 |

At 512, firing and flight stayed below 10 ms with the change. At 1,024, all
three stages exceeded 10 ms every time. No short scenario crossed 31.25 ms. The
host remains unmeasured. Across four paired 512-shot spread runs after a slower
first spread sample (2.66 → 3.82 ms), median impact fell from 2.94 to 2.50 ms
across 32 impacts per build. The 128-shot planar synchronized and spread
controls, spatial synchronized control and no-fire run also matched their work,
ordering, replay traces and allocations.

**Sustained play.** Repeat `sustain measure volley-2d` three times per build
with a 31-frame rehearsal and 250 cycles per launch. Across 750 128-shot impacts
per build, median physics moved from 2.70 to 2.56 ms. The pooled p99 went the
other way, from 4.64 to 5.82 ms. The three p99 pairs were 4.52 → 6.38, 5.10 →
4.67 and 4.50 → 3.49 ms. HEAD stayed within budget. The changed runs missed 12
times across 48,000 ticks, including one 17.03 ms impact and one 37.10 ms march.
All work, allocation counts and terminal states matched. A separate replay
matched all 2,048 frame hashes.

A separate 250-cycle comparison measured simulation-thread cycles on Windows.
Median / p99 impact work fell from 10.61 / 15.11 to 9.74 / 13.40 million cycles.
The changed run's slowest march took 13.17 ms but used only 3.84 million cycles.
Elapsed outliers did not consistently follow the change. These samples cannot
establish a tail improvement or explain the earlier 17 ms impact.

**Verification.** All 295 focused tests passed on HEAD. Added cases check a
target starting and stopping a turn after a handoff or pose reset, one-raw
changes at each bound, reactivation, shared mixed scratch and the order of
unchanged and redirected targets. On Windows x64 and Linux x64 (Ubuntu under
WSL), Release passed 10,030 tests and ReleaseLean passed 9,891 per platform. All
four runs reported full line, branch and executable method coverage. All 14
shared replay fixtures agreed across those runs. ARM64 was not run locally.
Logs, the source patch and captures are in `artifacts/turn-059-9e9c4193/`.

**Decision.** Keep the lookup reuse. Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Check how
many nodes each remaining tree traversal visits as the shot count doubles.
Compare tree shape, candidate counts and update cost with the same actors and
valid trajectories. Recheck sustained tails separately.

<a id="planar-tree-scaling"></a>

#### 2026-12-24 · Planar tree scaling

**Why the search grew.** After [candidate reuse](#planar-candidate-reuse), a
source still queried two trees. Instrument the frame-start tree separately from
the tree of same-frame updates. At the first synchronized impact, depth stayed
at 13 on HEAD across all three loads. Yet each lookup visited 173, 419 and 606
nodes on average for little more than one to three returned paths. Overlapping
branches made even a shallow tree expensive. At 1,024 shots the update tree
accounted for another 23,024 visits.

| Shots | Frame-start paths | Flight visits, frame 28 | Impact visits, frame 30 | New individual checks at impact | Returned paths, both builds |
| ----: | ----------------: | ----------------------: | ----------------------: | ------------------------------: | --------------------------: |
|   128 |               416 |          22,022 → 3,270 |          22,206 → 3,270 |                           2,592 |                         160 |
|   512 |               800 |        214,838 → 26,436 |        214,308 → 26,436 |                          10,928 |                       1,408 |
| 1,024 |             1,312 |        622,548 → 71,176 |        621,044 → 72,012 |                          22,496 |                       3,072 |

**Change.** The planar service captures frame-start paths as before. The first
lookup sorts them in candidate order. Up to 16 paths are checked directly. For
larger frames, each leaf of the existing SwiftCollections tree contains a group
of up to 16 neighboring paths. Each matching group still requires an inclusive
bounds check per path. Sorting matching groups restores the exact original
order. This works because the service tracks later movement in a separate
mutable tree. The same-frame updates, projected queries and 3D searches keep
their individual leaves. No host, replay format or dependency change is
required.

**Alternatives.** In disposable builds, finer area scoring still took 621,848
visits at 1,024. Relaxing the upstream balance rule cut visits to 159,208 but
increased depth to 23. Reordering individual inserts reduced visits further but
added 40,984 B at first firing at 512. Grouping limits tree storage. Compare
groups of 8, 16 and 32 on both uniform and clustered X layouts. Sixteen gave
near-best time on both at 128 pairs. Paths with nearby X and distant Z can still
produce broad groups. A prototype reading the sparse map by key added 1,360,320
B on the first 512-shot impact. The retained version sorts dense offsets and
reads the backing arrays for the lifetime of the build.

**Comparison.** Start from the Release archive of `fed23c12` with the four CI
pins on Windows x64, i7-9700K, .NET 10.0.16. Disable tiered compilation and
enable frame CSV. Alternate four pairs of uninstrumented
`volley-2d <shots> sync continuous` launches per size. Include path collection,
tree construction and exact checks in physics time. Compare medians across eight
firing, sixteen flight and eight impact ticks per build and size.

| Shots |    Firing ms |    Flight ms |     Impact ms | New impact range, ms | Impacts over 10 ms |
| ----: | -----------: | -----------: | ------------: | -------------------: | -----------------: |
|   512 |  5.02 → 3.53 |  4.92 → 3.35 |   8.94 → 7.22 |            6.66–8.07 |              0 → 0 |
| 1,024 | 11.49 → 6.49 | 11.24 → 6.38 | 20.23 → 15.07 |          13.79–18.58 |              8 → 8 |

At 1,024, firing and flight went from 24 budget misses to zero. No short
scenario crossed 31.25 ms. These times exclude host work. First firing used
112,008 / 336,144 fewer physics bytes at 512 / 1,024. All other tick allocations
matched. Each 512-shot impact retained 384 hits and 128 misses. Both counts
doubled at 1,024. Work and traces also matched on planar spread at 128 and 512,
planar and spatial synchronized at 128 and the no-fire control.

The spatial control's two impact samples were slower on the changed build. In
four further pairs of launches, median 3D impact went from 5.99 to 6.16 ms. Two
launches were faster and two slower. The ranges overlapped at 5.72–6.42 and
5.78–6.80 ms. This control does not use the grouped index. Recheck across fresh
launches before attributing a 3D timing change.

**Small frames.** Time the existing `PlanarCcdFrameBenchmarks.RunFrame` after 24
settling frames and verify the results. Grouping without a shortcut added about
0.3 µs to a single pair in a three-way comparison across all six launch orders.
The direct check avoided the extra work. In eight final pairs of launches pinned
to one CPU, one pair took 33.09 → 33.16 µs on a uniform grid and 33.41 → 32.75
µs on clustered X. In the unpinned frame checks, results at one pair varied by
layout. At 128 pairs, uniform fell from 2.97 to 2.68 ms and clustered X from
3.03 to 2.65 ms. All measured batches at 1, 32 and 128 pairs allocated zero
bytes.

**Sustained play.** Repeat `sustain measure volley-2d` three times per build
with 31 rehearsal frames and 250 cycles. Across 750 impacts of 128 shots, median
/ pooled p99 fell from 2.32 / 2.79 to 2.10 / 2.63 ms. Neither build missed
budget in 48,000 ticks. Work, allocations and terminal states matched, as did
all 2,048 replay frames. An earlier grouped prototype had one 10.67 ms march. In
a separate 250-cycle pair on the final builds, median impact work fell from 8.45
to 7.70 million simulation-thread cycles while p99 rose from 9.76 to 10.20
million. Keep measuring the tail across launches.

**Verification.** The focused checks cover permuted IDs, touching endpoints,
repeat admission, first-query allocation with reserved output and a transition
from 16 to 17 paths and back to one. On Windows x64 and Linux x64 (Ubuntu under
WSL), Release passed 10,035 tests and ReleaseLean passed 9,896 per platform. All
four runs reported full line, branch and executable method coverage. All 14
shared replay fixtures agreed. ARM64 was not run locally. The profiles and
experiments are under `artifacts/tree-059-fed23c12/`. See `final/` there for the
acceptance results, source patch and replay captures.

**Decision.** Keep the grouped tree and leave
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Profile
the remaining 1,024-shot impact, starting with the cost of waking independent
islands. Retain the 512-shot tail check and the 128-shot and spatial controls.

<a id="island-wake"></a>

#### 2026-12-24 · Island wake-up during synchronized impacts

**Why doubling the volley hurt.** Each solver island checked the prefix of the
entire node list up to its first awake member, then scanned the whole list again
to wake that island. In the planar volley each hit produced a separate island
with one movable body. For N such islands the two scans read N(N + 1)/2 + N²
nodes. The same pattern appeared in
[spatial formation movement](capacity-movement-evidence.md#spatial-formation-cost) with one floor contact per
actor.

**Change.** Finish the contact and joint rows before grouping the nodes. The
pure 2D and 3D solvers consume the same root keys in ascending order. Check
current wake eligibility immediately before each solve. Keep the single-pair
shortcut and the
[mixed wake and friction passes](../../site/guides/COLLISION_PIPELINE.md) separate.
The union pass skips both node lookups if either endpoint cannot move. The row
still participates in response. No host, dependency or replay changes are
required.

**Profile.** Use disposable counters in both response services and the shared
graph utility. Count node inspections to find an awake body and calls to wake
members separately from grouping and range selection. Include grouping in build
time and range selection in wake time. The times below are physics milliseconds
spent inside wake-up, including timer overhead. Use the median of the two
impacts or the 144 formation ticks with 1,024 independent islands.

| Workload             | Islands | HEAD node inspections + wake scan | New eligibility checks + wake calls |       Wake ms |
| -------------------- | ------: | --------------------------------: | ----------------------------------: | ------------: |
| 128 planar shots     |      96 |                     4,656 + 9,216 |                             96 + 96 | 0.019 → 0.005 |
| 512 planar shots     |     384 |                  73,920 + 147,456 |                           384 + 384 | 0.254 → 0.023 |
| 1,024 planar shots   |     768 |                 295,296 + 589,824 |                           768 + 768 | 1.021 → 0.074 |
| 128 spatial shots    |     352 |                  62,128 + 123,904 |                           352 + 352 | 0.232 → 0.032 |
| 1,024 spatial actors |   1,024 |               524,800 + 1,048,576 |                       1,024 + 1,024 | 1.682 → 0.120 |

In a separate comparison, skipping the searches for endpoints that cannot
connect two islands reduced median formation build time from 0.365 to 0.292 ms.
The final run measured 0.341 ms. Treat that smaller saving as diagnostic.

**Comparison.** Build Release from `f5f47854` and its four CI pins on Windows
x64, i7-9700K, .NET 10.0.16. Disable tiered compilation and enable frame CSV.
Alternate six pairs of fresh `volley-2d <shots> sync continuous` launches per
size. Keep the 128-shot spatial control, spread and no-fire cases, and compare
`scale-formation-3d 1024 shared mass 16` in both orders.

**Tradeoff.** Compare grouping against a prototype that reused compressed parent
indices as circular member lists. The two were close on independent impacts.
Keep the ordered ranges. They leave the union representation alone until all
searches are finished. A linear order check skips sorting when bodies are
already grouped. Interleaved memberships require one in-place sort by root and
body key, O(N log N), followed by a forward scan. This is separate from sorting
the constraints. Mixed response still needs the original parent links for its
friction pass.

Under concurrent machine load, a 512-shot HEAD flight tick reached 108.11 ms and
an impact reached 278.70 ms. Keep the raw medians below as observations under
contention. A single pair of earlier HEAD impacts took 8.46 and 8.25 ms at 512
and 16.31 and 15.28 ms at 1,024. Compare like-for-like process pairs only. The
10 ms budget covers physics alone.

| Workload             | Impact or passage ticks per build | Median physics ms | Above 10 ms |
| -------------------- | --------------------------------: | ----------------: | ----------: |
| 512 planar shots     |                                12 |     16.15 → 15.31 |     12 → 11 |
| 1,024 planar shots   |                                12 |     25.43 → 22.75 |     12 → 12 |
| 128 spatial shots    |                                 8 |     11.55 → 12.23 |       5 → 5 |
| 1,024 spatial actors |                               132 |     24.30 → 21.26 |   132 → 132 |

The firing and flight controls varied too. At 1,024 planar shots median flight
went from 12.34 to 13.00 ms. Work, ordered traces and physics allocations agreed
across all four workloads. Scenario allocation on formation respawn tick 137
varied by up to 1,328 bytes with zero in physics. Warm passage after reset
matched across all 44 samples per build.

**Simulation thread.** In four further pairs of launches on one CPU, sample
`QueryThreadCycleTime` around `Simulate` and `LateSimulate`. Across eight
impacts per build, median work fell from 33.32 to 32.99 million cycles at 512
and 70.56 to 65.60 million at 1,024. The spatial control moved from 28.62 to
27.94 million. Individual launch pairs overlapped. Elapsed impact medians went
from 9.61 to 9.84 ms at 512, 35.29 to 21.69 ms at 1,024 and 8.66 to 8.37 ms for
the spatial control. A thread-cycle sample can still reflect cache contention
and CPU placement.

The uninstrumented repeat on that CPU under heavy load reversed the planar
elapsed result. Across four paired launches, median impact rose from 14.81 to
22.47 ms at 512 and 29.70 to 32.42 ms at 1,024. All eight impacts per size and
build missed 10 ms. The 128-shot spatial control fell from 17.81 to 11.45 ms.
Flight, which has no projectile impacts, also rose from 6.98 to 7.99 ms at 512
and 11.50 to 15.04 ms at 1,024. These measurements support removing the repeated
scans but do not establish a whole-frame speedup or a budget change. Repeat on
an otherwise idle host.

**Sustained play.** Run three `sustain measure volley-2d` launches per build
with a 31-frame rehearsal and 250 cycles. Across 750 impacts of 128 shots per
build, median physics moved from 3.26 to 3.21 ms and pooled p99 from 18.79 to
10.26 ms. The full 48,000 ticks had 164 → 17 physics misses. Do not attribute
these tails to the change. HEAD also recorded a 185 ms flight tick. A separate
250-cycle thread measurement went the other way. Median impact rose from 10.72
to 11.54 million cycles while flight rose from 6.98 to 7.58 million. Work,
allocations and terminal states matched, as did all 2,048 frames from
`sustain replay volley-2d`.

**Interleaved controls.** In a disposable copy of `PlanarCcdFrameBenchmarks`,
register all left bodies before the right bodies and retain the same commands,
full steps and post-step queries. At 128 pairs the unpinned median moved from
3.80 to 4.42 ms, while adjacent registration moved from 3.87 to 3.75 ms. Repeat
on one CPU in six balanced launch pairs, reversing layout order. The interleaved
median moved from 3.67 to 3.57 ms and from 11.50 to 11.42 million thread cycles.
Adjacent pairs took 3.37 → 3.30 ms. All verification checks passed and timed
batches at 1, 32 and 128 pairs allocated zero bytes. The slower interleaved
result did not repeat.

**Verification.** The new public-step tests pass on HEAD and the changed build.
Interleave the IDs of three joint islands with a gap, register joints in reverse
order, and switch which islands sleep on the next tick. Check that dormant
bodies stay put while an awake peer wakes its connected root. A graph test
checks the actual order of wake calls across a transitive union, missing keys
and a skipped root.

Windows x64 and Linux x64 (Ubuntu under WSL) each passed 10,038 Release and
9,899 ReleaseLean tests with full line, branch and executable method coverage.
All 14 shared replay fixtures matched across the four runs. ARM64 was not run
locally. The source patch, logs, disposable probes and replay captures are under
`artifacts/wake-059-f5f47854/`.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. At 1,024
shots the two instrumented planar solves still took 3.32 and 3.23 ms after
wake-up. Separate contact preparation, impulse calculation and position
correction inside the single-contact solve. Keep the target motion, hit count,
projectile schedule and controls fixed. For
[056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056), keep the 3D
floor contacts and check the remaining cost of pair distribution.

<a id="single-contact-response"></a>

#### 2026-12-24 · Planar single-contact response

**Finding.** CCD had already stopped the projectile's motion into the surface.
All 768 contacts in each 1,024-shot impact still took the exact normal path. The
small circles have high inverse inertia, outside the compact solver's range.
Neither participant was spinning. Each nonzero component of the normal saw equal
velocities. There was no bounce, friction, cached load or depth beyond the
penetration allowance. Every normal solve returned zero change. Both smaller
volleys showed the same pattern.

**Change.** In the planar exact fallback, skip building exact levers and solving
for a normal impulse only when each velocity term is individually zero,
restitution is zero, the normal is valid and the cached load is nonnegative. A
rounded projection can lose a small approach. Cancellation between terms, any
spin or possible bounce still goes through the full calculation. The shortcut
returns a representable zero delta. Recovery, position correction, warm starts,
friction and cache writes keep their order. Solver rows retain the combined
material coefficients and drop the two unused material copies.

**Profile.** Build Windows x64 Release from `7d992207` and the four CI pins on
the i7-9700K with .NET 10.0.16, tiering off and frame CSV enabled. Time the
standalone planar solve in disposable copies of
`volley-2d <shots> sync continuous`. Each cell shows median milliseconds across
ticks 30 and 94, including timer overhead. Preparation includes the position
correction check. Total includes friction and cache writes.

| Shots | Contacts | Incoming capture |   Preparation | Normal impulse |   Total solve |
| ----: | -------: | ---------------: | ------------: | -------------: | ------------: |
|   128 |       96 |    0.102 → 0.104 | 0.031 → 0.028 |  0.246 → 0.017 | 0.410 → 0.177 |
|   512 |      384 |    0.551 → 0.416 | 0.197 → 0.111 |  1.453 → 0.065 | 2.402 → 0.706 |
| 1,024 |      768 |    0.902 → 0.850 | 0.304 → 0.226 |  1.923 → 0.127 | 3.409 → 1.432 |

At 1,024 shots the correction check took 0.019 → 0.021 ms and friction plus
cache writes took 0.116 → 0.100 ms. The shortcut alone measured 1.42 ms for the
total solve. Dropping the unused copies reduces row size without a separate
measurable timing win. Capture was unchanged in code. Use the full-step runs
below to judge the budget.

**Full steps.** Alternate six pairs of fresh launches per planar size, three in
each order, with the probes removed. Retain the same 256 units, 32 moving
targets, projectile schedule and one miss in four. Use four launch pairs for the
spatial control. Report median physics milliseconds on the impact ticks. The 10
ms budget excludes scenario and host work.

| Workload           | Impacts per build | HEAD ms | Changed ms | Over 10 ms |
| ------------------ | ----------------: | ------: | ---------: | ---------: |
| 512 planar shots   |                12 |    7.92 |       6.99 |      1 → 0 |
| 1,024 planar shots |                12 |   16.15 |      14.81 |    12 → 12 |
| 128 spatial shots  |                 8 |    6.62 |       6.91 |      0 → 0 |

The median of each launch's two planar impacts fell in all six pairs at both
sizes. At 1,024 shots median firing time rose from 7.50 to 8.10 ms and flight
from 7.86 to 7.93 ms. One changed flight tick reached 10.43 ms. The initial HEAD
launch before profiling took 22.78 and 20.39 ms on impact. Compare the paired
launches to limit the effect of changes in machine load.

**Simulation thread.** In four further pairs of launches pinned to one CPU,
sample `QueryThreadCycleTime` around `Simulate` and `LateSimulate`. Across eight
impacts per build the median fell from 28.81 to 25.91 million cycles at 512 and
from 56.13 to 49.61 million at 1,024. Median elapsed physics in those runs was
8.85 → 7.90 ms and 16.21 → 14.48 ms respectively. The spatial control moved from
24.25 to 24.46 million cycles. The saving is specific to the planar response.

**Controls.** Work, ordered traces and frame allocation counts matched in the
synchronized, spread, no-fire and spatial cases. The first planar impact
allocated 1,038,736 bytes at 512 and 2,125,576 bytes at 1,024 on both builds.
The second allocated zero. Repeat the adjacent and interleaved
`PlanarCcdFrameBenchmarks` controls with 1, 32 and 128 pairs. All timed batches
allocated zero bytes. At 128 pairs the median went from 2.91 to 2.92 ms with
adjacent IDs and from 3.08 to 3.07 ms with interleaved IDs.

**Sustained play.** Run three `sustain measure volley-2d` launches per build
with 31 rehearsal frames and 250 cycles each. At 128 shots, across 750 impacts
per build, median physics fell from 2.26 to 2.01 ms and pooled p99 from 3.66 to
3.48 ms. Every one of the 48,000 ticks per build met both budgets. The worst
tick rose from 6.84 ms on impact to 7.79 ms in flight. A separate 250-cycle
sample measured 8.08 → 7.31 million median thread cycles on impact and 4.96 →
5.09 in flight. Work and allocations matched. All 2,048 frames of the 32-cycle
`sustain replay volley-2d` run matched HEAD.

**Verification.** Run the focused response, CCD, island and mixed tests against
both HEAD and the candidate. The 893 cases include a sliding projectile with
exactly zero or one raw unit of closing speed. A cached impulse that stops the
approach must still supply load for friction and allow bounce from the incoming
speed. With incoming speed 1, cached impulse 1 and unit restitution the shot
leaves at speed 1 in the opposite direction and stores impulse 2.

Windows x64 and Linux x64 (Ubuntu under WSL) each passed 10,042 Release and
9,903 ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 shared replay fixtures matched across the four runs. ARM64 was
not run locally. The source patch, logs, probes and replay captures are under
`artifacts/scalar-059-7d992207/`.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Incoming
capture accounts for 0.85 of the remaining 1.43 ms in the 1,024-shot solve.
Separate the cost of retaining cached impulses, sampling motion and constructing
the first contact levers. Check whether the exact offset calculation is
necessary for common unrotated anchors. Preserve composite offsets, rotation,
pivots, overflow handling and pre-correction geometry. Even removing all capture
work would leave the 1,024-shot impact over budget. Keep the full-step controls.

<a id="contact-capture"></a>

#### 2026-12-24 · Planar contact offsets

**Finding.** For a single contact, the solver records incoming motion and two
levers before applying position correction. Each lever is the offset from the
body's motion pivot to its contact point. In each 1,024-shot impact all 1,536
point and pivot pairs shared an origin within the pair. Both angles were zero
and neither anchor carried an exact residual. Half the contact points carried a
separate local displacement.

**Profile.** Start with Gravitas `d1b6cea6` and its four CI pins. Use Windows
x64, i7-9700K, SDK 10.0.405, .NET 10.0.16, Release, tiering off and frame CSV.
Add disposable timers inside the standalone planar solve. Median milliseconds
across frames 30 and 94 include timer overhead and anchor classification. The
three components are inside capture. Compare each row with the same probes on
both builds.

| Shots | Warm-start retention |        Motion |  First levers |       Capture |   Whole solve |
| ----: | -------------------: | ------------: | ------------: | ------------: | ------------: |
|   128 |        0.002 → 0.002 | 0.015 → 0.007 | 0.087 → 0.007 | 0.120 → 0.028 | 0.185 → 0.088 |
|   512 |        0.009 → 0.008 | 0.028 → 0.025 | 0.351 → 0.029 | 0.458 → 0.126 | 0.701 → 0.368 |
| 1,024 |        0.027 → 0.015 | 0.044 → 0.040 | 0.723 → 0.051 | 0.951 → 0.228 | 1.488 → 0.688 |

**Change.** FixedMathSharp can cancel a shared origin before forming either
world point. Inside the existing residual-free path, when both angles are zero,
use `Vector2d.TrySubtractSums` on the two local points and their displacements.
Only the final difference must fit. Different origins, nonzero rotations and
exact residuals retain the existing calculation. No change to Gravitas capture
order, solver state, host API or spatial anchor math. Only `FixedMathSharp.dll`
differed between the two benchmark builds.

In FixedMathSharp's `PointAnchorBenchmarks`, the unrotated case took 466.1 →
18.84 ns per call and the rotated control 800.0 → 786.3 ns. All eight measured
child processes reported zero raw allocated bytes. The provider's benchmark
backlog records the command and controls.

**Whole steps.** Alternate six launch pairs per size, three in each order, of
`volley-2d <shots> sync continuous` without probes. Keep 256 units, 32 moving
targets and one miss in four. Run four pairs of the spatial control. Measure the
complete physics step on impact against 10 ms.

| Workload           | Impacts per build | Median physics ms | Over 10 ms |
| ------------------ | ----------------: | ----------------: | ---------: |
| 512 planar shots   |                12 |       6.47 → 5.88 |      0 → 0 |
| 1,024 planar shots |                12 |     12.48 → 11.98 |    12 → 12 |
| 128 spatial shots  |                 8 |       5.96 → 6.18 |      0 → 0 |

The two-impact median fell in all six launch pairs at 512 and five of six at
1,024. At 1,024 median flight was 6.84 → 6.82 ms. The first baseline launch
before profiling took 14.78 and 12.08 ms on impact. Compare paired runs within
this session.

**Simulation thread.** Repeat on one CPU in four further pairs per size with
`QueryThreadCycleTime` around `Simulate` and `LateSimulate`. Across eight
impacts per build, median work went from 46.26 to 44.01 million cycles at 1,024.
The 512-shot median was nearly flat at 23.04 → 23.12. The spatial control rose
from 22.03 to 22.83 million and 1,024-shot flight also rose from 24.71 to 26.28
million.

**Controls.** Work, ordered traces and allocations matched in the short runs,
including spread fire, no fire, the 128-shot case and the spatial control. As on
HEAD, the first 1,024-shot impact allocated 2,125,576 bytes and the second
allocated zero. In the adjacent and interleaved registration controls, all timed
batches of 1, 32 and 128 CCD pairs allocated zero. The 128-pair medians were
2.64 → 2.58 and 2.77 → 2.69 ms respectively.

**Sustained play.** Use three launches of `sustain measure volley-2d` per build
with 31 rehearsal frames and 250 cycles each. Across 750 128-shot impacts per
build, median physics fell from 1.88 to 1.80 ms. Pooled p99 went from 2.25 to
2.27 ms. The worst tick rose from 3.92 to 8.76 ms, during settling in cycle 248
of the second changed launch. All 48,000 ticks per build met both budgets. A
separate 250-cycle run measured 6.85 → 6.50 million median thread cycles on
impact. Work and allocations matched. All 2,048 frames of
`sustain replay volley-2d` matched HEAD.

**Repeat and attribution.** Reverse the pinned workload order and launch order.
Median impact cycles rose from 23.30 to 23.83 million at 512 and 46.07 to 47.74
million at 1,024. Flight at 1,024 rose from 24.21 to 27.55 million. Spatial
impact rose from 22.00 to 24.71 million and a separate unpinned spatial repeat
took 6.54 → 6.69 ms.

Two more 250-cycle launches per build gave a 128-shot impact median of 1.97 →
1.82 ms and pooled p99 of 2.77 → 2.54 ms. Each build missed 10 ms once in 32,000
ticks, during rest on HEAD (19.67 ms) and settling on the changed build (10.33
ms). HEAD also exceeded the 31.25 ms scenario ceiling once during marching.

Count calls to the planar anchor offset operation in a separate build. Only the
two impact ticks used it in the 1,024-shot run. All 128 measured spatial ticks
had zero calls. In 16,000 sustained ticks each impact used the shortcut 192
times and all other ticks had zero calls, including the frames of both misses.
The direct offset saving is clear. The conflicting controls leave the size of
the whole-step gain uncertain. Repeat under stable load before changing capacity
guidance.

**Verification.** All 180 focused math cases passed against both revisions,
including overflowing intermediate sums with a representable difference,
one-axis overflow with default output, a quarter turn on either side and
rounding a hidden half-unit residual after subtraction. An independent `Int128`
check agreed on 100,000 shared-origin pairs per build, including 65,988
unrepresentable offsets. The integrated build passed 893 focused Gravitas cases.

Windows x64 and Linux x64 (Ubuntu under WSL) each passed 10,042 Release and
9,903 ReleaseLean Gravitas tests. All 14 replay fixtures agreed across those
four runs. Validate FixedMathSharp separately with its Chronicler pin
`9cf9296f`. Each platform passed 7,726 Release and 7,704 ReleaseLean core tests
plus 49 bridge tests per configuration. Both repositories passed their full
reported line, branch and executable method coverage gates. ARM64 was not run
locally. See `artifacts/offset-059-d1b6cea6/` for probes, the source patch, logs
and captures.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Land the
FixedMathSharp change first, then update its pin in Gravitas's build and test
workflow. The remaining standalone solve is smaller than the 1,024-shot budget
gap. Reprofile a full impact and the preceding flight tick, separating
continuous sweeps, partition refresh, discrete pair distribution and response.
Compare first use with reuse before choosing the next change.

<a id="impact-tick"></a>

#### 2026-12-24 · Complete planar impact tick

**Question.** With the [contact offset](#contact-capture) change pinned, where
does a 1,024-shot tick spend its time? Start at `6c64edd9` with its CI
revisions, including FixedMathSharp `41afd2ca`. Use Windows x64, i7-9700K, SDK
10.0.405, .NET 10.0.16, Release, `UseLocalLsfStack=true`,
`DOTNET_TieredCompilation=0` and `GRAVITAS_STRATEGY_FRAME_CSV=1`. Run
`volley-2d 1024 sync continuous` with 256 units and 32 moving targets. Before
instrumentation, impacts 30 and 94 took 12.86 and 11.86 ms.

**Profile.** Time consecutive stages from `Simulate` through `LateSimulate`.
Alternate four launch pairs with both orders. Each cell gives median
milliseconds on HEAD → candidate. Flight covers frames 28, 29, 92 and 93. The
total includes grounding, cleanup, sleep and other bookkeeping. Stage medians
need not sum to the median tick.

| Stage                            |      Flight |  First impact | Repeat impact |
| -------------------------------- | ----------: | ------------: | ------------: |
| CCD preparation                  | 0.88 → 0.52 |   0.91 → 0.41 |   0.66 → 0.51 |
| Body motion, sweeps and handoffs | 3.24 → 2.65 |   6.69 → 5.24 |   6.20 → 5.30 |
| Partition preparation            | 2.67 → 1.44 |   2.77 → 1.48 |   2.57 → 1.48 |
| Pair distribution                | 0.48 → 0.51 |   1.76 → 1.66 |   1.11 → 1.09 |
| Pair expansion                   |  <0.01 both |   0.34 → 0.28 |   0.20 → 0.19 |
| Discrete solve                   |  <0.01 both |   1.09 → 1.06 |   1.01 → 1.03 |
| Instrumented tick                | 7.40 → 5.35 | 14.04 → 10.30 |  11.86 → 9.79 |

**What changed.** Nested probes on HEAD counted 1,760 calculations of local
center of mass and inertia per impact, taking 1.08 ms. Using contact
invalidation to decide when to recalculate still left 480. A kinematic pose can
invalidate contacts while the mass distribution stays fixed.
[Planar shape rebuilds](../../../src/Gravitas/Colliders/2D/LSCollider2D.Geometry.cs)
now refresh mass properties on a local shape or owner-scale change. The next
actual rebuild also honors a pending refresh from a CCD handoff or a failed
inertia calculation. Mass and pivot setters retain their own updates. All 1,760
shape publications remained, with zero mass refreshes on these impacts.

For a root transform with identity rotation and unit scale,
[planar capture](../../../src/Gravitas/Colliders/Geometry/ColliderScalePolicy.cs)
uses the exact translation, including mixed height. Other transforms keep the
hierarchy checks. The 5,794 snapshot captures per impact took 1.42 / 1.56 ms on
HEAD and 0.47 / 0.42 ms with both changes. Nested probes include timer overhead
and overlap the stages above.

**Safety.** A blanket skip failed two cases that passed on HEAD. After a scale
change during handoff, resumed motion kept the old pivot. After an
unrepresentable compound moment, the next move silently used stale inertia. Both
pass with the pending refresh. The separate
[206 fix](../issue-tracker.md#grv-issue-206) now rejects an invalid compound
inertia before an explicit pose change can commit in either dimension.

**Whole steps under load.** Alternate six fresh launch pairs per planar size,
three in each order, and four pairs of `volley-3d 128 sync continuous`. Measure
both impacts per launch without probes. A separate four pairs per size pinned to
logical CPU 4 measured simulation-thread cycles with `QueryThreadCycleTime`.
Trailblazer tests overlapped this series. The first two numeric columns are
unpinned and the last is pinned.

| Shots        | Median impact ms |    Over 10 ms | Median million cycles |
| ------------ | ---------------: | ------------: | --------------------: |
| 512 planar   |      6.90 → 5.18 |   0 → 0 of 12 |         24.83 → 19.09 |
| 1,024 planar |    15.26 → 11.99 | 12 → 10 of 12 |         48.80 → 38.87 |
| 128 spatial  |      6.10 → 6.73 |    0 → 0 of 8 |         26.16 → 24.20 |

All six paired launch medians and all four paired cycle averages improved at
both planar sizes. One changed 1,024-shot flight tick took 57.20 ms and a
spatial tick outside impact took 34.78 ms. Spatial impact moved in opposite
directions across the two series. Treat the tails as unresolved.

**Sustained play.** Three `sustain measure volley-2d` launches per build, 31
rehearsal frames and 250 cycles each, gave 750 impacts at 128 shots. Median
physics was 1.96 → 1.38 ms, pooled p99 3.76 → 2.81 ms. No impact exceeded 10 ms.
Across all 48,000 ticks per build the physics cap was exceeded 23 → 3 times and
the 31.25 ms scenario ceiling 4 → 0 times. Separate 250-cycle runs measured 6.58
→ 4.83 million median thread cycles on impact. These runs shared the machine
too.

**Controls.** Ordered traces, work and allocations matched, including spread, no
fire, 128 planar shots and the spatial control. At 1,024 the first impact still
allocated 2,125,576 bytes and the second zero. Timed batches of 1, 32 and 128
CCD pairs allocated zero in both registration orders. Adjacent and interleaved
128-pair medians were 3.10 → 2.53 and 3.15 → 2.67 ms. All 2,048 frames of
`sustain replay volley-2d` matched HEAD.

**Repeat without concurrent test runs.** Interleave four fresh launch pairs per
size, reversing the starting build. No Gravitas or Trailblazer test process was
observed at launch boundaries. Each impact column gives the median physics time
in ms across four launches per build.

| Shots        |  First impact | Repeat impact |  Both pooled | Over 10 ms |
| ------------ | ------------: | ------------: | -----------: | ---------: |
| 512 planar   |   6.24 → 5.04 |   5.72 → 4.10 |  6.05 → 4.38 | 0 → 0 of 8 |
| 1,024 planar | 12.53 → 10.38 |  11.16 → 8.50 | 11.63 → 9.38 | 8 → 4 of 8 |
| 128 spatial  |   6.24 → 6.63 |   6.09 → 6.04 |  6.11 → 6.20 | 0 → 0 of 8 |

At 1,024 all four first impacts still missed the cap (10.16–10.56 ms). Every
repeat passed (8.39–8.60 ms). Median flight fell from 6.74 to 4.89 ms. All eight
paired planar launch medians improved. No scenario tick exceeded 31.25 ms. This
sample does not establish a 1,024-shot capacity guarantee or a spatial gain.

**Remaining cost.** In three further instrumented launches, the six impacts
spent a median 1.38 ms deciding whether rotational CCD was needed, including the
shared candidate search. Static candidate collection took 0.90 ms. Across 256
sweeps against 32 moving boxes per impact, the conservative circle interval took
0.59 ms including 0.13 ms deriving discarded impact data. The exact mover sweep
took 0.05 ms. Keep inclusive costs separate.

**First-impact allocations.** Measure thread allocations at stage boundaries,
then inside pair creation, registration and sweep result writes. Of 2,125,576
bytes at 1,024, distribution accounted for 1,301,856. Creating 768 pairs used
724,992 and registering them used 576,864. Motion used 806,072 including 706,560
in static sweep result writes. Partition preparation used 1,240 and grounding
used 16,408. At 512, distribution and result writes used 620,616 and 353,280
respectively. The repeat reused and registered 768 pairs at 1,024 and allocated
zero. Attribution of bytes alone cannot establish the time saved by reuse.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. With
[206](../issue-tracker.md#grv-issue-206) fixed locally, isolate the first-use cost of
pair construction and registration from static sweep result growth. Compare a
fresh world with reuse of each resource separately. Measure setup, retained
memory, impact and recovery together before recommending any host warmup.
Preserve pair lifetime, callback order and replay. For repeated impacts, time
candidate traversal separately from the rotational decision and keep moving-box
admission as a secondary lead.

**Verification.** The 1,779 focused cases passed. Windows x64 and Linux x64
(Ubuntu under WSL) each passed 10,045 Release and 9,906 ReleaseLean tests with
full reported line, branch and executable method coverage. All 14 replay
fixtures agreed across the four runs. ARM64 was not run locally. Local logs,
disposable probes, patch and captures are in `artifacts/tick-059-6c64edd9/`.

<a id="first-impact-storage"></a>

#### 2026-12-24 · First-impact pair and sweep storage

**Baseline.** Start at `6f527da2` with the CI revisions and the same Windows
x64 Release settings as the [impact profile](#impact-tick). Run
`volley-2d 1024 sync continuous` before instrumentation. Physics took 9.54 ms
and 2,125,576 B on frame 30, then 8.16 ms and zero bytes on frame 94.
At 512 shots the corresponding figures were 4.72 ms and 1,038,736 B, then
4.19 ms and zero bytes.

**Isolation.** Use the untimed reference to record collider IDs and storage
capacities at first impact. In fresh worlds after frame 27, independently
prepare three resources. At 1,024 shots the switches work as follows.

- Seed the existing pool with 768 unregistered pairs without collision
  detection or notifications.
- Reserve the global pair table and both local roles for 96 owners and 768
  holders. Each owner has eight contacts and each holder has one.
- Reserve eight `Physics2DHit` slots on each of the 768 projectiles that need
  static sweep results.

Combine the switches in all eight ways, using eight rotated orders per size
in one process. Use normal GC for this series and measure retained heap
separately with forced collections. Charge preparation separately from the
measured tick. This probe assumes knowledge of future contacts and changes
the temporary pool count. Use it only to estimate costs.

Median times in ms at 1,024 shots. Retirement includes the host command.
The last column sums scenario time over frames 27–32 plus preparation before
taking the median.

| Prepared        |   Setup B | Setup ms |  Impact B | Impact ms | Repeat ms | Retire ms | Burst ms |
| --------------- | --------: | -------: | --------: | --------: | --------: | --------: | -------: |
| None            |         0 |     0.00 | 2,125,576 |      9.86 |      8.84 |      1.67 |    41.94 |
| Pair objects    |   724,992 |     0.18 | 1,400,584 |      9.57 |      9.05 |      1.58 |    37.15 |
| Registration    |   539,928 |     0.15 | 1,548,712 |      9.48 |      8.94 |      1.55 |    35.66 |
| Both pair costs | 1,264,920 |     0.17 |   823,720 |      9.17 |      8.81 |      1.63 |    37.82 |
| Sweep arrays    |   706,560 |     0.29 | 1,419,016 |      9.80 |      8.84 |      1.61 |    35.41 |
| All three       | 1,971,480 |     0.76 |   117,160 |      8.83 |      9.05 |      1.63 |    36.36 |

Each switch removed exactly its attributed bytes in every combination.
Direct reservation avoided 36,936 B of intermediate table growth. All three
together retained 1,971,264 extra live bytes after spawn and zero extra after
retirement. At 512 shots, preparation spent 970,008 B to leave 64,840 B at
impact. Across the 32 matched comparisons per switch at 1,024 shots, median
impact savings were 0.27 ms for construction, 0.36 ms for registration and
0.16 ms for sweeps. Of 32 comparisons, 18, 21 and 18 respectively improved.
Timing depends on GC placement. Forcing a collection before each fresh run
changed the 1,024-shot burst comparison from 41.94 → 36.36 to 33.58 → 33.71 ms.
The byte split is much more reliable than the time split.

**Change.** The
[linear sweep](../../../src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Hits.cs)
consumes its sorted static hits before response or handoff. Reuse one planar
service list for these dynamic sweeps and clear it in `finally`. Keep
body-owned storage for kinematic pushes and rotational refinement. Once that
storage has grown, reuse it on linear sweeps too so old references are
cleared. A first rotational gather can still allocate its own array after
linear sweeps. Preserve each body's last gather count for solver-cache replay.
Mixed and spatial result buffers retain their own lifetimes. No host changes.

At 1,024 shots this replaces 768 first-use arrays of 920 B with one. First
impact falls to 1,419,936 B without moving any allocations to the spawn
frame. Median live heap on frame 136 falls by 705,512 B. At 512 shots impact
falls to 686,376 B. Both sizes retained zero repeat-impact allocations.
A separate four-launch trial skipping redundant resets in new pairs saved
no bytes and gave overlapping times. Leave pair initialization and pooling
unchanged.

**Whole steps.** Alternate fresh uninstrumented launch pairs, reversing the
starting build. Each entry is the median in ms on HEAD → candidate. The last
column counts first impacts above the 10 ms physics budget.

| Shots | Pairs | First impact | Repeat impact | Scenario frames 27–32 | Over budget |
| ----- | ----: | -----------: | ------------: | --------------------: | ----------: |
| 512   |     6 |  4.71 → 4.69 |   4.25 → 4.18 |         16.57 → 17.83 |       0 → 0 |
| 1,024 |    10 | 10.36 → 9.66 |   9.04 → 8.73 |         34.45 → 33.50 |       8 → 2 |

At 1,024, nine first-impact pairs improved. At 512 all six changed launches
spent longer spawning shots (median scenario 5.46 → 6.46 ms) despite identical
spawn allocations. Two additional instrumented pairs on logical CPU 4 placed
a generation-zero collection in warmup frame 1 on HEAD and spawn frame 27
on the candidate. The verifier runs two untimed worlds before timing a third.

In six more pairs per size, collect after frame 8 in both builds and sample
`QueryThreadCycleTime`. The 512-shot spawn no longer collected and used
16.05 → 16.02 million cycles through physics. First impact used 16.79 → 16.90
million at 512 and 40.89 → 38.52 million at 1,024. At 1,024 both builds
collected during spawn. Burst scenario time was 36.37 → 36.32 ms. Retain the
uncontrolled spawn result as a timing risk. Avoid prescribing GC or warmup.

**Controls.** Replay, contact order and work matched across the synchronized
volleys, a 1,024-shot spread, no fire and 128-shot planar and spatial controls.
The 32-cycle sustained replay matched all 2,048 frames. Three 250-cycle
`sustain measure volley-2d` launches with 31 rehearsal frames per build gave
750 impacts each at 128 shots. The first impact allocated 296,808 → 209,408 B.
Median impact took 1.36 → 1.34 ms and pooled p99 was 2.42 → 2.82 ms. One
changed impact took 23.49 ms with zero measured allocations. Across 48,000
ticks per build this was the only physics miss. No scenario exceeded 31.25 ms.

**Sustained timing control.** Pin four further alternating pairs to logical
CPU 4, recording thread cycles in a preallocated array. Across 1,000
impacts per build, median and p99 cycles fell from 5.46 to 4.96 million and
9.29 to 7.73 million. Median and p99 wall time were 1.55 → 1.40 ms and
8.01 → 4.54 ms. Impact budget misses reversed direction (5 → 0). No measured
collections occurred. One baseline flight frame took 35.82 ms. The samples
do not establish a predictable tail or a 1,024-shot capacity guarantee.

**Verification.** At 1,024 shots, `AuthoritativeWithSolverCaches` matched
HEAD at both impacts and retirements (frames 30, 31, 94 and 95).
Windows x64 and Linux x64 (Ubuntu under WSL) each
passed 10,069 Release and 9,930 ReleaseLean tests with full reported line,
branch and executable-method coverage. All 14 replay fixtures matched across
the four lanes. ARM64 was not run locally. The
[per-body replay test](../../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.cs)
passed on HEAD and the candidate. Local logs, disposable probes, patch and
captures are in `artifacts/first-impact-6f527da2/`.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.
Pair creation and registration now account for 1,301,856 of 1,419,936 B at
1,024 shots. Start with the 768 holders that each store just one owner ID.
Measure the cost of both local roles separately from global table growth.
Protect allocation-free role reversal, enumeration and callback order,
separation and pooled reuse before changing storage. Keep rotational search
as a separate repeat-impact investigation.

<a id="compact-pair-storage"></a>

#### 2026-12-24 · Compact storage for collider pairs

**Baseline.** Start at `30d456ba` with the CI revisions and the
[previous Windows x64 Release settings](#first-impact-storage). Before
instrumentation, `volley-2d 1024 sync continuous` used 1,419,936 B and
13.61 ms on frame 30, then zero bytes and 11.37 ms on frame 94. At 512 shots
the figures were 686,376 B and 7.02 ms, then zero bytes and 4.94 ms.
Meter the three writes in `RegisterPair` separately in disposable
builds. The 96 owners take four or eight contacts each. Every holder needs
one owner ID. All three writes cost zero bytes on repeat impact.

| Shots | New pairs | Global table B | Owner B | Holder B | First impact B |
| ----: | --------: | -------------: | ------: | -------: | -------------: |
| 512 | 384 | 16,200 | 48,384 → 18,432 | 193,536 → 73,728 | 686,376 → 536,616 |
| 1,024 | 768 | 65,376 | 124,416 → 103,680 | 387,072 → 147,456 | 1,419,936 → 1,159,584 |

**Experiments.** Keeping just one neighbor inline saved all 387,072 holder
bytes but added 504 B in two previously allocation-free planar ragdoll
runs and shifted 2,016 B into the following melee tick. A collider can
change roles or gain another neighbor after first touch. A shared small
buffer with metadata on every collider saved 294,912 B at impact but
added 24 B per projectile on spawn. Discard both versions.

**Change.** Allocate the [pair buffer](../../../src/Gravitas/Colliders/State/ColliderPairState.cs)
on first use in pure 2D and 3D. The buffer and its wrapper total 192 B,
down from 504 B for two tables. Each direction has room for six entries.
The buffer preserves Swift slot order through collisions, removals,
duplicate adds and independent growth. The
[order tests](../../../tests/Gravitas.Tests/Colliders/ColliderRuntimeStateTests.cs)
compare directly with the dependency. Recheck this contract at pin changes.
Services still resolve reverse links by ID and snapshot lifetimes before
notifications. Mixed pairs, host configuration and save formats are unchanged.

**Growth.** At the first expansion, the owner dictionary costs 96 B and
the holder set costs 72 B beyond their backing arrays. HEAD allocated
both objects on first contact. After both directions expand, the collider
releases the small array and retains a 40 B wrapper. Cumulative per-collider
allocations through both expansions fall by 144 B (504 − 192 − 96 − 72).

In 32 cycles of `sustain measure melee-3d 128`, frame 9 saved 40,152 B
and frame 17 spent 2,232 B more (443,344 → 445,576 B). A separate
two-cycle probe counted 31 holder expansions and no owner expansions
on frame 17. Subsequent impacts stayed at zero. Planar melee saved
39,936 B on frame 16 without increasing any other tick. Both melee runs
matched all 2,048 frames of work. Strict ragdoll duration, chain and
work-energy reports matched HEAD exactly.

**Time.** Alternate six fresh launch pairs per size, reversing which build
starts. Other tests overlapped the initial launches. At 512 shots all six
first impacts were slower with the change (median 5.55 → 6.47 ms).
At 1,024 shots medians were 13.37 → 13.58 ms and all first impacts missed
10 ms. Repeat with six more pairs per size pinned to logical CPU 4, recording
thread cycles in a preallocated array. Both builds collected during spawn.
Medians below are HEAD → candidate. Burst spans scenario frames 27–32.

| Shots | First ms | Repeat ms | Burst ms | First million cycles | Repeat million cycles |
| ----: | -------: | --------: | -------: | -------------------: | --------------------: |
| 512 | 5.87 → 5.59 | 5.79 → 6.30 | 23.65 → 20.89 | 19.17 → 18.65 | 18.84 → 18.98 |
| 1,024 | 12.27 → 12.49 | 11.62 → 11.17 | 43.41 → 43.52 | 39.60 → 39.82 | 37.15 → 36.20 |

The 512-shot slowdown did not repeat under affinity. The 1,024-shot first
impact used fewer cycles in three of six comparisons. The runs establish
allocation savings only. Spawn allocations held. At 1,024 shots, median
live heap on frame 136 fell from 13,849,360 to 13,609,824 B.

**Controls.** Traces and ordered work matched for both sizes, the 1,024-shot
spread, no fire and 128-shot planar and spatial controls. Both 128-shot
impacts saved 59,904 B. Replay matched for all 2,048 sustained frames.
Three 250-cycle `sustain measure volley-2d` launches per build with 31
rehearsal frames used 209,408 → 149,504 B on the first impact and zero
on later impacts. Among 750 impacts per build, median and p99 were
1.40 → 1.38 ms and 2.81 → 2.90 ms. No impact exceeded 10 ms. Each build
missed twice outside impacts across 48,000 ticks. No scenario missed 31.25 ms.

Two additional pinned 250-cycle runs per build gave median and p99 impact
costs of 4.96 → 4.85 and 7.31 → 7.33 million cycles. One changed impact
took 14.85 ms with 7.22 million cycles and zero allocated bytes. These
samples do not establish reliable tail timing.

**Fresh-world timing check, 2026-12-25.** After other tests finished,
repeat six uninstrumented launch pairs. Median first impact rose from
5.67 to 7.18 ms at 512 and from 11.81 to 12.90 ms at 1,024. All six bursts
at each size took longer, including work before contact. Keep this as a
timing risk.

Use the same benchmark binary with each runtime, timing 12 fresh worlds
per launch after two untimed worlds. In six alternating launch pairs per
size, 512-shot median first impact rose from 6.18 to 6.79 ms. Misses rose
from 1 to 10 of 72. The seventh measured world in each changed launch
collected on frame 30 and spent 6,504 B above the usual 536,616 B. At 1,024
the median fell from 12.77 to 12.31 ms. All repeat impacts allocated zero.

In four more pairs per size on CPU 4, force a collection after frame 8
in both builds. No impact collected. Median first-impact cycles at 512
rose from 15.96 to 16.55 million (4.44 → 4.64 ms). All 48 first impacts
per build met 10 ms. At 1,024, cycles were 36.01 → 35.97 million
(10.69 → 10.83 ms), with 35 → 36 misses. This control changes both
affinity and collection timing. It cannot isolate the cause of the
whole-tick differences or prescribe a host GC policy.

**Registration alone.** In three additional pinned launch pairs with the
same collection control, sum elapsed ticks inside `RegisterPair` across
each impact. Medians over 36 worlds per build include the timer overhead.

| Shots | First registration ms | Repeat registration ms | First whole tick ms |
| ----: | --------------------: | ---------------------: | ------------------: |
| 512 | 0.0708 → 0.0529 | 0.0713 → 0.0582 | 4.93 → 4.85 |
| 1,024 | 0.1707 → 0.1545 | 0.1340 → 0.1299 | 10.64 → 10.60 |

Registration took less time in each comparison of launch medians. The
whole-tick result changed direction under instrumentation.

**512 shots in one world.** In a disposable copy of the sustained planar
volley, raise the shot count from 128 to 512 and require 384 hits and
128 misses per cycle. Record thread cycles without forcing collections.
Use 31 rehearsal frames and four alternating pairs of 64-cycle launches
per scheduling mode. Each row covers 256 impacts per build. Burst sums
scenario time from spawn through the tick after retirement.

| Scheduling | Spawn ms | Flight tick ms | Impact ms | Impact p99 ms | Impact misses | Burst ms |
| ---------- | -------: | -------------: | --------: | ------------: | ------------: | -------: |
| Default | 4.13 → 4.06 | 2.83 → 2.80 | 5.09 → 5.06 | 8.98 → 8.00 | 1 → 0 | 16.89 → 16.79 |
| CPU 4 | 4.03 → 4.05 | 2.74 → 2.72 | 4.85 → 4.77 | 9.66 → 9.43 | 2 → 1 | 17.44 → 17.25 |

Work and terminal hashes matched. No measured collections occurred.
Only the first impact of each launch allocated (686,376 → 536,616 B).
Those eight first impacts per build had medians of 4.77 → 5.49 ms.
The first-use timing risk remains. It did not extend to the median cost
of sustained volleys. These small samples cannot guarantee tail latency.

**Verification.** All 536 focused tests passed. The
[exit callback cases](../../../tests/Gravitas.Tests/Physics2D/Physics2DPairLifecycleHardeningTests.cs)
also passed against the committed runtime. At 1,024 shots,
`AuthoritativeWithSolverCaches` matched HEAD at frames 30, 31, 94 and 95.
On 2026-12-25, Windows x64 and Linux x64 (Ubuntu under WSL) each passed
10,075 Release and 9,936 ReleaseLean tests with full reported line, branch
and executable-method coverage. All 14 replay fixtures matched across the
four lanes. ARM64 was not run locally. DocFX built without warnings and the
Pages check passed. The 30 whitespace diagnostics in two benchmark files
matched HEAD. Local logs, probes, patch and captures are in
`artifacts/pair-storage-30d456ba/`.

**Decision.** Keep
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.
Local pair registration fell from 511,488 to 251,136 B at 1,024 shots.
Preserve the 512-shot first-use and sustained comparisons separately.
Avoid tuning to the verifier's world creation schedule.
Fresh pair construction still accounts for 724,992 B (944 B per pair).
Separate the [pair](../../../src/Gravitas/CollisionHandling/Pairs/2D/CollisionPair2D.cs)
from its [contact manifold](../../../src/Gravitas/CollisionHandling/Contacts/2D/ContactManifold2D.cs)
and warm-start storage before changing their layout. Protect two-contact
and multi-surface response, pooling, callback lifetimes and replay.
Keep rotational search separate for repeat impacts.

<a id="planar-pair-construction"></a>

#### 2026-12-25 · Planar pair construction and manifold reuse

**Baseline.** Before editing, build `2b5e7f4d` with the workflow pins on
Windows x64, Release, .NET 10, tiering off. Run `volley-2d N sync continuous`
with frame CSV. At 1,024 shots the first impact took 10.98 ms and allocated
1,159,584 B. The repeat took 10.02 ms and allocated nothing. At 512 the
same ticks took 13.12 and 5.82 ms. These are single runs.

**Where the bytes went.** In a disposable build, measure current-thread
allocation around new [pairs](../../../src/Gravitas/CollisionHandling/Pairs/2D/CollisionPair2D.cs)
and their nested [manifolds](../../../src/Gravitas/CollisionHandling/Contacts/2D/ContactManifold2D.cs).
At 1,024 shots, 768 new pairs cost 724,992 B. Of the 944 B per pair, 624 B
belonged to the manifold and 320 B to the pair itself, including 176 B of
inline warm-start storage. No new pairs were needed on frame 94.

Each planar [warm-start row](../../../src/Gravitas/CollisionHandling/Contacts/2D/ContactWarmStartGroup2D.cs)
now holds the contact ID, normal impulse and one signed tangent impulse.
Reading the shared impulse restores the zero spatial normal and second
tangent. Both rows stay inline. This reduces the cache to 112 B and the
pair with its manifold to 880 B. Spatial and mixed contacts retain their
own impulse data.

| Shots | New pairs | Construction B | First impact B | Saved B |
| ----: | --------: | -------------: | -------------: | ------: |
| 128 | 96 | 90,624 → 84,480 | 149,504 → 143,360 | 6,144 |
| 512 | 384 | 362,496 → 337,920 | 536,616 → 512,040 | 24,576 |
| 1,024 | 768 | 724,992 → 675,840 | 1,159,584 → 1,110,432 | 49,152 |

**Manifold reuse.** The first group holds two 264 B samples. Deferring
storage for the second could move allocation into a later two-point
contact. Keep both inline. On each 1,024-shot impact, the probe counted
1,536 clears and 768 additions, all first points. Clear the active counts
and overwrite the key and first sample on insertion. The inactive samples
contain only values. A second point still uses the existing ordering and
reduction rules. The manifold still costs 479,232 B across all new pairs.

**Isolated cost.** Pin a disposable probe to CPU 4. Traverse 768
manifolds or caches 256 times per batch. Use prebuilt contacts and
check the sum of contact IDs or signed impulse matches per batch. Rotate
the order over four launches per build. Discard the first two of eight batches
and take the median of launch medians. Each column adds one change.
Values are thread cycles per operation. No sampled loop allocated.

| Operation | HEAD | Smaller cache | Reset counts | Direct first add |
| --------- | ---: | ------------: | -----------: | ---------------: |
| Clear, add one, read | 158 | 156 | 115 | 97 |
| Clear, add two in reverse ID order, read | 362 | 362 | 315 | 289 |
| Clear cache, set one, read | 179 | 166 | 167 | 166 |
| Update two cached rows, read one | 270 | 244 | 242 | 238 |

**Timing controls.** Other tests ran during the initial instrumented
1,024-shot comparison (first-impact medians 16.96 → 28.08 ms). The
first six fresh launch pairs also overlapped other work at the start.
First-impact medians were 5.54 → 6.35 ms at 512 and 14.67 → 14.59 ms
at 1,024. Retain those readings as evidence of variability.

After the other tests finished, alternate ten fresh launch pairs per size,
reversing order each time. Physics columns show median tick times. Misses
count first and repeat ticks over 10 ms separately. Burst sums scenario
time for frames 27–32. All work and traces matched. Only frame 30 changed
allocation.

| Shots | First ms | Repeat ms | First misses | Repeat misses | Burst ms |
| ----: | -------: | --------: | -----------: | ------------: | -------: |
| 512 | 4.604 → 4.469 | 4.377 → 4.378 | 0 → 0 | 0 → 0 | 17.63 → 17.72 |
| 1,024 | 9.819 → 9.445 | 9.477 → 8.981 | 4 → 3 | 2 → 2 | 35.78 → 36.20 |

The first impact improved in five of ten pairs at 512 and seven at
1,024. Neither size showed a consistent whole-burst speedup.

In a separate 1,024-shot control, alternate four launch pairs with
12 measured worlds per launch and force collection after frame 8.
Use default scheduling. No impact collected. Median first impact fell
from 33.94 to 33.26 million thread cycles (9.58 → 9.27 ms, 15 → 12
misses out of 48). Repeats took 32.87 → 32.44 million cycles
(9.17 → 9.05 ms, 9 → 8 misses). All four solver-cache hashes at
frames 30, 31, 94 and 95 matched HEAD in the reference runs.

**Sustained volleys.** Repeat the [512-shot control](#compact-pair-storage)
with 31 rehearsal frames and four alternating pairs of 64-cycle worlds
per scheduling mode. Require 384 hits and 128 misses per cycle. Each row
covers 256 impacts per build. No measured collections occurred.

| Scheduling | Median ms | p99 ms | Median million thread cycles | Over 10 ms |
| ---------- | --------: | -----: | ---------------------------: | ---------: |
| Default | 4.26 → 4.24 | 5.77 → 5.50 | 15.25 → 15.21 | 0 → 0 |
| CPU 4 | 4.43 → 4.20 | 9.07 → 6.74 | 15.86 → 15.09 | 1 → 0 |

Across both modes the eight first impacts per build took 4.33 → 4.23 ms
at the median. The 504 repeats took 4.35 → 4.23 ms and allocated zero.
Work and terminal hashes matched. At 128 shots, three uninstrumented
250-cycle worlds per build gave 750 impacts with medians of
1.31 → 1.30 ms and p99 of 2.26 → 2.18 ms. No impact exceeded 10 ms.
Four other ticks on HEAD exceeded 10 ms. Neither build exceeded the
31.25 ms scenario ceiling across 48,000 ticks.

In four further pairs on CPU 4, median impact cycles at 128 shots
were 4.62 → 4.60 million. The p99 rose from 2.00 to 2.69 ms.
All 1,000 impacts per build met the budget.

**Controls.** All 2,048 sustained volley replay rows matched HEAD.
At 1,024 shots spread over four waves, only frame 30 saved bytes
(12,288 B). No-fire and 128-shot spatial traces and allocations held.
Across 2,048 melee ticks, planar allocation fell by 12,032 B on frame
16 and 2,112 B on frame 17. Spatial allocation held. Melee work and
terminal hashes matched, as did strict ragdoll duration, chain and
work-energy results.

**Verification.** All 546 focused tests passed. The new cases cover signed
impulses moving with their IDs, empty and reused manifolds, copying and
allocation-free second points. Windows x64 and Linux x64 (Ubuntu under WSL)
each passed 10,078 Release and 9,939 ReleaseLean tests with full reported
line, branch and executable-method coverage. All 14 replay fixtures matched
across the four lanes. ARM64 was not run locally. Local probes and logs
are in `artifacts/construction-2b5e7f4d/`.

**Decision.** Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. Retain both inline points and the smaller planar cache. New pairs
use 6.8% fewer bytes and the first impact allocates 4.2% less at 1,024 shots.
Later impacts already allocate zero. Reprofile the time spent searching
rotating targets on those ticks before another storage change.

<a id="planar-ordered-ranges"></a>

#### 2026-12-25 · Rotational preflight and ordered planar paths

**Baseline.** Run the committed `ce145a59` archive before editing.
Use Release on Windows x64 (i7-9700K, .NET 10), the workflow pins,
tiering off and frame CSV. In `volley-2d 1024 sync continuous` the first
and repeat impacts took 20.57 and 21.86 ms and allocated 1,110,432 and
0 B. At 512 shots they took 9.69 and 6.08 ms. These single readings
varied considerably from the paired measurements below.

**Where the time went.** On the repeat impact at 1,024 shots, the
rotation check and the subsequent sweep made 2,048 requests but already
[shared 1,024 spatial lookups](#planar-candidate-reuse). No shot needed
rotational sampling. Skipping the check would still leave the lookup for
translation and risk missing a target that starts turning after a handoff.

**Change.** Keep the [frame-start paths](../../../src/Gravitas/CollisionHandling/Continuous/Candidates/PlanarCcdFrameIndex.cs)
in their existing bounds and ID order. The first query divides the sorted
groups of up to 16 paths in half until each leaf holds one group. Store
each range before its children, with its combined bounds and the index
after its descendants. On a miss, jump to that index. On a hit, descend
in order. This removes mutable tree insertion and the second sort of
matching groups. Within each leaf, stop once minimum X exceeds the query
maximum. Keep touching paths and check both axes for every candidate.

The frame index reserves space during admission. The build depth is
bounded by 28 levels for 32-bit path counts. Queries walk iteratively.
[Same-frame changes](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md)
retain their separate mutable tree, lifetime checks and shadowing rules.
Spatial and mixed indexes keep their existing traversal.

**Attribution.** Alternate four pairs of disposable instrumented builds
with identical timer placement. Compare medians at frame 94. Timings are
inclusive and overlap. Both builds returned the same work and traces.

| Work at 1,024 shots | Calls | HEAD ms | Changed ms |
| ------------------- | ----: | ------: | ---------: |
| Rotation check including lookup | 1,024 | 1.365 | 0.850 |
| Spatial lookup inside that check | 1,024 | 1.214 | 0.722 |
| Frame-start index including build | 1,024 | 0.770 | 0.301 |
| Build sorted paths and groups | 1 | 0.108 | 0.095 |
| Updated path index | 1,024 | 0.173 | 0.166 |
| Merge and lifetime checks | 2,048 | 0.252 | 0.231 |
| Static hit search | 1,024 | 1.151 | 1.139 |
| Moving-box circle interval | 256 | 0.581 | 0.570 |
| Exact mover sweep | 256 | 0.046 | 0.048 |

The frame-start search took less time in all four pairs. The rotation
decision excluding lookup took 0.155 → 0.128 ms. Earlier, a prototype
with a single-group hierarchy reduced index time from 0.81 to 0.42 ms
but whole-tick time rose from 11.03 to 12.39 ms. The final version checks
small frames directly, reads ranges by reference and stops at the X bound.

**Isolated index.** On CPU 4, rebuild the frame index and issue one
query per path. Check the ordered result checksum and zero warm
allocation. Across 12 alternating launch pairs, compare medians of
launch medians in thread cycles per query, including the rebuild share.
At 1,312 paths the spread-X case fell from 2,010 to 690 cycles, equal X
from 2,099 to 806, permuted Z from 2,026 to 668 and all hits from
36,577 to 32,468. The 16-path all-hit case rose from 603 to 634 in the
first four pairs. Across all twelve it was 603 → 586, faster in six
of twelve. That small case is inconclusive.

**Fresh processes.** Initial comparisons overlapped other test activity.
Across ten alternating pairs, repeat medians at 512 and 1,024 shots were
4.65 → 4.71 ms and 11.19 → 11.05 ms respectively. Both builds missed
seven of ten repeats at 1,024. Exclude a separate stale incremental build
that loaded HEAD twice. Rebuild and verify the runtime DLL against the
focused tests and each uninstrumented or cycle-counting benchmark.

Repeat with no competing tests observed. Alternate ten fresh launch
pairs per size, reversing order each time. Physics columns show median
impact ticks. Each burst sums scenario time over six frames from spawn
through the tick after retirement. All work, ordering and traces matched.

| Shots | First impact ms | Repeat impact ms | First burst ms | Repeat burst ms |
| ----: | --------------: | ---------------: | -------------: | --------------: |
| 512 | 4.40 → 4.26 | 4.15 → 3.87 | 16.89 → 16.41 | 13.76 → 13.00 |
| 1,024 | 9.17 → 8.69 | 8.54 → 7.88 | 33.09 → 31.56 | 27.52 → 25.77 |

At 1,024, all ten first impacts and nine repeats improved. Two first
impacts and one repeat exceeded 10 ms on HEAD. All 20 changed impacts
met the budget. At 512 all 20 impacts met it on both builds. No scenario
tick exceeded 31.25 ms. Only the first spawn changed allocation, saving
5,704 B at 512 and 17,040 B at 1,024. Repeat impacts allocated zero.

**Controlled 1,024-shot comparison.** Pin to CPU 4 and force a collection
after frame 8 as in the [earlier control](#compact-pair-storage).
Alternate four launch pairs of 12 measured worlds each. No impact
collected. Median first-impact time fell from 8.73 to 7.89 ms and
thread cycles from 31.37 to 28.29 million. On the repeat, time fell
from 8.34 to 7.66 ms and cycles from 29.92 to 27.46 million. Each
launch pair used fewer median impact cycles. Misses fell from six to
zero on the first impact and five to one on the repeat. Reference
solver-cache hashes matched at frames 30, 31, 94 and 95. This isolates
work under one scheduling and collection policy.

**Sustained 512-shot worlds.** Use the [same 64-cycle probe](#compact-pair-storage)
with four alternating launch pairs each under default scheduling and
on CPU 4. Work and terminal hashes matched. Neither build collected in
measurement. At the median, eight first impacts took 4.28 → 3.93 ms and
504 repeat impacts took 4.17 → 3.91 ms. Repeat work fell from 14.99 to
14.06 million thread cycles. Across all 512 impacts per build, p99
was 5.56 → 5.60 ms. Each build exceeded 10 ms once. The default p99
improved (5.56 → 5.22 ms) and the pinned p99 rose (5.80 → 6.25 ms).

**Smaller workloads.** During other test activity, three 250-cycle
128-shot worlds per build gave 750 impacts. Their median rose from
1.30 to 1.36 ms and p99 from 2.08 to 3.27 ms. Both stayed within
budget on impact. Across 48,000 ticks each, physics misses rose from
four to seven, including a 17.01 ms flight tick. Scenario misses fell
from two to one. Two additional pinned launch pairs under load missed
28 → 19 times in 500 impacts per build.

After other tests finished, repeat the three 250-cycle launches.
Neither build missed either budget in 48,000 ticks. Impact median
fell from 1.30 to 1.28 ms and p99 rose from 1.66 to 1.75 ms. Flight
p99 also rose, from 1.13 to 1.22 ms. In four further pairs on CPU 4,
median impact cycles fell from 4.89 to 4.62 million, p99 time fell
from 2.11 to 1.98 ms and misses fell from one to zero in 1,000 impacts
per build. These measurements do not establish a tail-latency gain.

**Verification.** The new 97-path case checks separated hits across
skipped groups, a partial tail, one-raw misses and path replacement.
All 26 index tests passed against HEAD. The verified candidate passed
4,128 focused tests. All 2,048 sustained volley replay rows matched.
The 128-shot planar, no-fire and spatial controls kept their work,
traces and allocations. Spreading 1,024 shots saved 5,704 B at spawn.
Melee work, allocations and terminal hashes matched across 2,048 ticks
per dimension. Strict ragdoll duration, chain and work-energy results
matched too.

Windows x64 and Linux x64 (Ubuntu under WSL) each passed 10,079 Release
and 9,940 ReleaseLean tests with full reported line, branch and
executable-method coverage. All 14 replay fixtures agreed across those
four lanes. ARM64 was not run locally. Formatting, DocFX and the Pages
check passed. Local probes, logs and captures are in
`artifacts/rotsearch-ce145a59/`.

**Decision.** Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. Retain the ordered ranges. The rotation check still protects
against mid-frame turns and the frame index now takes less time than
moving-box proxy admission. Before changing the exact shape sweep,
measure how much of the proxy cost comes from finding distances and
constructing impact data that only the circle-pair path consumes.

<a id="moving-box-admission"></a>

#### 2026-12-25 · Moving-box proxy admission

**Question.** Can we reject misses before rebuilding the moving shapes
without computing contact data that the exact sweep immediately replaces?

**Baseline.** Run committed Gravitas `e5ee1d05` with its four workflow
pins, including FixedMathSharp `41afd2ca`, before editing. Use Windows x64
(i7-9700K, .NET 10, Release), local source references, tiering off and
frame CSV. In `volley-2d 1024 sync continuous`, frames 30 and 94 took
9.70 and 7.94 ms. At 512 shots they took 4.24 and 3.99 ms. In
`volley-3d 512 sync continuous` they took 19.39 and 19.04 ms.
The first planar repeat profile spent 0.617 ms on 256 circle intervals,
including 0.139 ms constructing impact data. The 256 exact sweeps
that followed took 0.047 ms.

**Decision.** Use FixedMathSharp's existing wide capsule containment
test to decide whether a relative segment reaches the combined radius.
Compare the projection with the two ends and use the perpendicular
distance for an interior closest point. Include equality. Neither the
relative endpoint nor the radius sum has to fit in one `Fixed64`.

Gravitas still checks each real endpoint, relative travel range, motion
threshold and radii. Only pairs going on to an exact shape sweep take
this path. The sweep owns distance, normal and closing speed. Two
circles, two spheres, mixed contacts and conservative 3D fallback
retain their interval logic. There is no new public API or stored
state. Land FixedMathSharp first, then update the Gravitas workflow pin
to the landed revision with the consumer change.

**Attribution.** Median times at frame 94 in four alternating instrumented
pairs. For 1,024 planar shots the 256 proxy checks took 0.620 → 0.062 ms.
HEAD included a nested timer for impact data (0.136 ms). The exact sweeps
took 0.046 → 0.044 ms. A separate series gave 0.733 → 0.062 ms for the
proxy. At 512 spatial shots, 128 checks took 0.321 → 0.051 ms. All
candidates in both scenarios still reached the shape sweep.

**Upstream check.** At scales 1 and 100,000, run FixedMathSharp's
`all --filter "*FiniteAxisIntersectionBenchmarks.*Displacement*"`
with three warmups, six 120 ms iterations and one launch. For the
same central crossings, circle means fell from 1,238 to 66 ns and
1,490 to 70 ns. Sphere means fell from 1,245 to 73 ns and 1,490 to
79 ns. Neither operation allocated. These kernel timings exclude
host scheduling and shape refinement.

**Full impacts.** Alternate HEAD and candidate in fresh processes,
reversing order each pair. Report median physics ms, first / repeat.
The first series overlapped other activity, including tests near
the start. Other tests started again during the third series. Keep
all three because wall time varied considerably.
The slowest candidate first impact was 121.50 ms in the first series.

| Series | Workload | Pairs | HEAD | Candidate | Over 10 ms, both frames |
| ------ | -------- | ----: | ---: | --------: | ----------------------: |
| Initial | 2D 512 | 8 | 5.82 / 6.12 | 5.56 / 6.13 | 1 → 0 |
| Initial | 2D 1,024 | 8 | 13.92 / 14.82 | 15.42 / 16.34 | 16 → 15 |
| Initial | 3D 512 | 6 | 26.67 / 27.74 | 26.24 / 25.62 | 12 → 12 |
| Repeat | 2D 512 | 6 | 5.79 / 5.78 | 5.34 / 6.61 | 0 → 1 |
| Repeat | 2D 1,024 | 8 | 15.13 / 11.92 | 10.79 / 9.66 | 15 → 9 |
| Repeat | 3D 512 | 4 | 18.71 / 18.60 | 17.92 / 18.14 | 8 → 8 |
| Under load | 2D 512 | 6 | 5.32 / 6.39 | 5.78 / 5.00 | 0 → 0 |
| Under load | 2D 1,024 | 8 | 15.83 / 15.91 | 15.41 / 14.20 | 16 → 15 |
| Under load | 3D 512 | 4 | 22.27 / 22.39 | 19.97 / 19.94 | 8 → 8 |

**Thread work.** Repeat the [CPU 4 control](#planar-ordered-ranges)
with 12 measured worlds per process, collecting after warmup. Compare
median million thread cycles for the physics step. World counts are
per build. The last column counts misses across first and repeat impacts.

| Workload | Worlds | First | Repeat | Repeat ms | Over 10 ms |
| -------- | -----: | ----: | -----: | --------: | ---------: |
| 2D 512 | 48 | 16.01 → 14.50 | 15.35 → 14.80 | 4.27 → 4.16 | 0 → 0 |
| 2D 1,024 | 48 | 35.80 → 30.23 | 33.47 → 28.79 | 9.48 → 8.09 | 48 → 7 |
| 3D 512 | 36 | 72.44 → 72.26 | 66.74 → 65.91 | 19.09 → 18.60 | 72 → 72 |

Median repeat cycles fell in all four planar launch pairs at each size.
Spatial results varied by launch. Both builds collected on every spatial
first impact. No repeat impact collected or allocated. First impacts
still allocated 512,040 and 1,110,432 B in 2D and 1,365,000 B in 3D.
Work, physics allocations and solver-cache hashes at frames 30, 31, 94
and 95 matched. Five spatial launch frames differed in scenario bytes
at frame 27. Both medians were 17,406,264 B including 914,264 B of
physics work on every launch.

**Sustained play.** Repeat the [512-shot probe](#compact-pair-storage)
in four alternating pairs of 64-cycle worlds per scheduling policy.
No measured collections occurred. Median repeat impact work fell
from 16.09 to 15.99 million cycles under default scheduling and from
18.05 to 16.76 million on CPU 4. Across 256 impacts each, default
p99 rose from 8.67 to 10.76 ms and misses rose from two to eight.
On CPU 4 p99 fell from 26.96 to 13.29 ms and misses fell from 48 to
nine. Other activity affected this machine. In three 250-cycle
`sustain measure volley-2d` launches per build during competing tests,
128-shot impact misses rose from five to 22 of 750 and overall misses
from 21 to 224 of 48,000 ticks.

Repeating the 128-shot series reversed the direction. Impact misses
fell from five to one, and overall misses fell from 60 to two.
Competing workloads resumed during a further six default 512-shot
pairs. Median repeat cycles fell from 23.14 to 21.60 million, but
impact p99 rose from 20.29 to 80.35 ms. No host capacity or tail
latency guarantee follows from these measurements.

**Quieter comparison.** After validation, use default scheduling. Poll
for other Windows tests, build processes and recent .NET launches
before each run and every 350 ms. None were detected. Keep the same
alternating order, with the same runtime binaries and no change to
shot timing.

- In two 125-cycle 128-shot pairs, the median over 250 impacts
  fell from 1.28 to 1.19 ms and p99 from 1.64 to 1.60 ms.
- In four 64-cycle 512-shot pairs, the median of 252 repeat impacts
  fell from 4.05 to 3.64 ms and from 14.54 to 13.08 million cycles.
  First impacts took 4.01 → 3.67 ms. Across 256 impacts p99 fell
  from 5.14 to 4.42 ms. Neither build missed either budget in
  16,384 ticks at 512 or 16,000 ticks at 128.
- In four fresh pairs at 1,024 planar shots, median first / repeat
  fell from 9.95 / 8.62 to 9.08 / 8.27 ms. HEAD missed 10 ms twice
  on first impact. The candidate stayed under 10 ms in all eight
  impacts.
- In four fresh spatial pairs at 512 shots, median first / repeat
  moved from 17.20 / 17.38 to 16.98 / 17.07 ms. Every impact
  missed 10 ms. Work, traces and physics bytes matched. One HEAD
  run allocated 864 B more in the launch scenario at frame 27.

**Verification.** Tests cover endpoint and interior tangencies, misses
one raw unit outside, large radius sums, tiny transverse motion and
near-threshold travel across a box face in each dimension. A disposable
arbitrary-precision closest-point check agreed on 100,000 paths per
dimension. The existing interval solver agreed on all 148,462 paths
with representable nonzero length. All 2,048 sustained volley replay rows
matched. The no-fire, spread-fire and 128-shot controls retained
their work, allocations and traces. Both 2,048-tick melee workloads
matched on work, allocations and terminal hashes. Strict ragdoll
duration, chain and work-energy results matched as well.

Windows x64 and Linux x64 (Ubuntu under WSL) passed 10,081 Release
and 9,942 ReleaseLean Gravitas tests each. FixedMathSharp passed
7,729 and 7,707 core tests respectively, plus 49 adapter tests in
each configuration with its own Chronicler pin (`9cf9296f`).
All coverage gates passed with full reported line,
branch and executable-method coverage. All 14 replay fixtures matched
across the four lanes. ARM64 was not run locally. Formatting, DocFX
and rendered site checks passed. Local inputs, probes, logs and
captures are in `artifacts/proxy-e5ee1d05/`.

**Follow-up.** Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. The proxy work fell without a reliable bound on full-tick latency.
The proxy admitted a [planar contact](../issue-tracker.md#grv-issue-207)
that exact refinement then missed near the upper coordinate limit.

<a id="planar-relative-endpoint"></a>

#### 2026-12-25 · Planar relative motion at the coordinate limit

[207](../issue-tracker.md#grv-issue-207) reproduced on `83c4d8bd`. The
fix retains the full displacement and length through planar circle
refinement. A first attempt used a second capsule sweep and changed
rounded normals or anchors by one raw unit. The final path reuses the
ordinary interval solvers in translated coordinates and applies the same
fused contact calculation before restoring the target frame. Real motion
and public query validation remain unchanged.

Eight planar regressions failed on the baseline, including the full
step. The candidate passed 265 focused tests. Windows x64 and Linux x64
(Ubuntu under WSL) each passed 10,094 Release and 9,955 ReleaseLean
tests with full reported line, branch and executable-method coverage.
All 14 replay fixtures agreed across those four lanes. ARM64 was not
run locally. Formatting, DocFX and rendered site checks passed. Local
captures are in `artifacts/issue207-83c4d8bd/`.

Four alternating fresh-process pairs ran `volley-2d` with synchronized
continuous shots. Median first and repeat impact times at 512 shots went
from 4.815 / 4.366 ms to 4.720 / 5.012 ms. At 1,024 shots they went
from 10.083 / 9.231 ms to 10.268 / 9.380 ms, with 3 of 8 impacts over
10 ms on HEAD and 5 of 8 on the candidate. Work, traces and managed
allocations matched at both sizes. Repeat impacts allocated zero bytes.

A pinned-thread check measured 12 worlds after two warmups per process
across four pairs. At 512 shots the repeat median went from 3.538 to
3.593 ms (12.727 to 12.910 million thread cycles). At 1,024 it went
from 6.961 to 6.939 ms (25.012 to 24.933 million). The larger 512-shot
gap did not repeat. Keep checking fresh-process timing under 059.

<a id="spatial-relative-endpoint"></a>

#### 2026-12-25 · Spatial relative motion at the coordinate limit

[208](../issue-tracker.md#grv-issue-208) reproduced on `3ac79877` with the
workflow pins. Both sphere dispatch orders lost motion when a temporary
endpoint saturated. A full step missed an oblique crossing. A separate
offset check found that the hit followed the target's body position
after subtracting its collider center. Measure both from the body origin.

The planar and spatial paths now share the axis translation that preserves
rounding ties. The spatial worker samples the non-sphere geometry without
advancing shape versions. Review caught a case where translating the
world segment made its far endpoint too large for a mesh's local frame.
A sphere at `(2, 3, 0)` moving `Fixed64.MaxValue - 2` units right toward
a quad on `x = y` moving two units left reaches the face almost immediately.
Shifting both one unit left also missed on HEAD. Both placements now
use the existing wide triangle solver when necessary. The independent
[maximum-distance miss](../issue-tracker.md#grv-issue-209) was fixed separately.

On Windows x64 and Linux x64 (Ubuntu under WSL), each OS passed
10,115 Release and 9,976 ReleaseLean tests with full reported line,
branch and executable-method coverage. The 835 focused Windows tests
include the public endpoint rejection control. All 14 fixtures matched
across the four x64 replay runs. ARM64 was not run locally. Formatting,
DocFX and the rendered site checks passed.

Six alternating Windows x64 Release pairs ran
`volley-3d 512 sync continuous` with tiering disabled. Work, traces and
managed allocations matched across each 128-frame measurement. The
first and repeat impact medians went from 16.695 / 16.687 ms on HEAD
to 16.633 / 16.586 ms. These small differences do not establish a
speedup. First impacts allocated 1,365,000 bytes and repeats allocated
zero. All 12 impacts per build exceeded the 10 ms physics budget.
Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. Local captures are in `artifacts/issue208-3ac79877/`.

<a id="spatial-volley-distribution"></a>

#### 2026-12-25 · Spatial volley pair distribution

**Baseline.** Run `volley-3d 512 sync continuous` on clean `81127d66`
and its four workflow pins, Core i7-9700K, Windows x64 Release,
.NET 10, tiering off, frame CSV enabled. The 32 Hz scenario includes
256 units and 32 moving targets. Before editing, four processes gave median
first and repeat physics times of 17.37 and 17.99 ms. All eight impacts
exceeded 10 ms. Each impact recorded 384 hits, 128 misses and 384 TOI
iterations. First impact allocated 1,365,000 B and repeat allocated zero.

**Profile.** Three disposable instrumented runs per build. Median
milliseconds for frames 30 and 94. Stages are inclusive, with nested
timers and counters. Use the separate uninstrumented comparisons for
the overall effect.

| 512 shots | First, HEAD → candidate | Repeat, HEAD → candidate |
| --- | ---: | ---: |
| CCD frame preparation | 0.83 → 0.85 | 0.74 → 0.84 |
| Static search | 4.88 → 4.92 | 4.94 → 4.91 |
| Moving pair search | 2.00 → 2.07 | 2.03 → 2.01 |
| Partition refresh | 2.74 → 2.97 | 2.89 → 3.17 |
| Discrete distribution | 5.24 → 2.35 | 5.41 → 2.48 |
| Discrete solve | 1.53 → 1.51 | 1.44 → 1.57 |
| Whole instrumented tick | 20.18 → 18.01 | 20.32 → 18.40 |

**What repeated.** At frame 94, 103,504 dynamic-to-static or
kinematic visits represented 12,656 distinct pairs. The existing
[voxel hints](capacity-arena-evidence.md#arena-repeated-visits) proved only dynamic coverage.
Keep the partition references and compare the other role lists too.
One earlier awake partition must cover the whole group. A second check
intersects the dynamic colliders' ignored layer masks. When those masks
all exclude the union of dynamic layers, omit the dynamic pairs only.
Stop at the first missing ID or failed proof.

| Frame | Dynamic visits | Static and kinematic visits | Deferred updates |
| --- | ---: | ---: | ---: |
| Flight, 29 and 93 | 40,512 → 12,752 | 105,024 → 35,744 | 256 both |
| Impact, 30 and 94 | 41,440 → 13,680 | 103,504 → 17,648 | 640 both |

Both impacts still created 384 pairs each. The first-use allocation
remains separate from this CPU cost. In two prototype launches per
variant on CPU 4, median repeat cycles in millions were 65.72 on
HEAD, 56.93 with coverage alone and 52.13 with layer filtering too.
Replacing the adjacent hint on equal dynamic lists suppressed more
flight visits but gave 52.06 on repeat and raised first-impact cost
from 56.14 to 59.18. Retain the existing replacement rule.
Planar distribution already selects a canonical shared voxel and Mixed
uses dimension-specific candidate keys. Neither path changes.

**Comparison.** Fresh uninstrumented processes alternated order
each pair. Omit and retry timings that overlapped another detected
build, test or benchmark. Median full physics step in ms. First and
repeat are frames 30 and 94. Wins count faster candidate runs.

| Synchronized shots | Pairs | First | Repeat | Wins, first / repeat | First bytes, both |
| --- | ---: | ---: | ---: | ---: | ---: |
| 512 | 6 | 17.72 → 16.42 | 19.19 → 14.88 | 4 / 6 | 1,365,000 |
| 1,024 | 4 | 36.28 → 29.94 | 36.42 → 29.64 | 4 / 4 | 2,525,448 |

Every impact still exceeded 10 ms physics. All eight 1,024-shot
candidate impacts came in under 31.25 ms scenario time, the slowest
at 31.20 ms. That leaves little room for the host. All 128 measured
frames matched on physics bytes, work and trace in each comparison.
Repeat impact allocated zero. One 1,024-shot launch at frame 27 used
832 B more outside physics. Spawn bytes varied in both directions
in the separate processor-affinity checks.

**CPU check.** Pin to logical processor 4 and measure thread cycles
around physics in a disposable harness. Two warmup worlds, then four
measured worlds per launch with collection at frame 8. Four paired
launches at 512 and two at 1,024. Median repeat cost fell from 69.29
to 56.19 million cycles at 512 and 135.37 to 107.10 million at 1,024.
Solver-inclusive replay hashes matched on the reference runs at frames
30, 31, 94 and 95. Elapsed times varied, including a 31.27 ms repeat
at 512 with affinity. The timing spread precludes a latency guarantee.

**Repeated play.** Adapt the planar sustained driver in the disposable
copy to the spatial 512-shot fixture and require 384 hits and 128
misses. After 31 rehearsal frames, run two pairs on CPU 4, each
16 cycles of 64 ticks after warmup. Across 2,048 measured ticks per
build, ordered work, terminal state and per-tick physics allocations
matched. All 30 repeats per build allocated zero and exceeded 10 ms.
Median repeat time fell from 21.42 to 16.43 ms and median thread
cycles from 68.94 to 55.88 million. Physics budget misses fell from
131 to 90. The scenario exceeded 31.25 ms three times on HEAD and
five times on the candidate. Both had two first spawns and one
impact over that ceiling. The two additional candidate march spikes
spent 35.86 and 37.16 ms in physics but used only 19.22 and 20.36
million thread cycles. Check scheduling alongside physics work before
attributing the elapsed spikes to collision processing.

**Other spatial workloads.** Two fresh pairs each at 128 shots,
128 players on the objective and 256 units in synchronized melee
matched traces, work and bytes. Impact medians were 6.86 → 5.92,
4.09 → 3.80 and 18.11 → 18.52 ms respectively. The smaller volley
had four candidate spikes above 10 ms after the second volley.
In two further pairs on CPU 4, 128-shot repeat cost fell from 22.79
to 20.82 million cycles, with one candidate repeat at 18.49 ms.
Two eight-cycle melee pairs showed 45.61 → 43.05 million cycles on
repeat but two candidate hold frames exceeded 31.25 ms. Treat these
as controls. Neither tail latency nor a general melee win is settled.

**Verification, 2026-12-26.** The same 112 focused tests passed
against baseline and candidate behavior. New cases cover partial
membership across rows, layer 31, stale IDs, retained static and
kinematic contacts, and exit and reentry after changing masks.
Windows and Linux x64 each passed 10,118 Release and 9,979 ReleaseLean
tests with full reported line, branch and executable-method coverage.
All 14 replay fixtures agreed across those four lanes. ARM64 requires
native CI. Formatting and DocFX passed, including 562 rendered pages
and 27 required files. Local captures are in `artifacts/impact-81127d66/`.
Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.

<a id="spatial-box-sweeps"></a>

#### 2026-12-26 · Spatial box sweeps and candidate bounds

**Baseline.** Use Gravitas `b933784d` and FixedMathSharp `b2cf420`, both
clean HEADs. The math checkout was one commit ahead of the CI pin
`22902693`. Freeze both and use the other three Gravitas workflow pins
for both builds. Windows x64 i7-9700K, .NET 10.0.16, SDK 10.0.405,
Release, `UseLocalLsfStack=true`, `DOTNET_TieredCompilation=0` and
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Four fresh processes before editing
gave median first and repeat physics times of 18.28 and 17.16 ms
for `volley-3d 512 sync continuous`. All eight impacts missed 10 ms.

**Geometry.** Each impact had 512 static-style cuboid tests and 128
moving-relative tests. All 640 segments stayed inside both unexpanded
transverse spans, including the 128 with lateral travel. FixedMathSharp
can solve the remaining face crossing as one exact ratio, multiplying
by the supplied travel length before rounding. Preserve the general
edge, corner and rotated paths. With 60,000 seeded full-range face
cases, HEAD and both optimized math targets agreed with an independent
integer oracle on hit and raw distance. The face benchmark went from
1.77–2.02 µs to about 41 ns. The edge control was up under 1% with
overlapping error ranges in the reverse comparison.

**Traversal.** Gravitas still counts each eligible collider once.
Scan the sorted membership spans and check prepared bounds before
requesting a hit. This keeps raw kinematic results, diagnostics and
the worker's own checks for direct and compound callers. A separate
worker variant that skipped the second check and changed compound
dispatch did not improve the isolated result. Discard it.

| 512 shots, repeat impact | HEAD | Math only | Combined |
| --- | ---: | ---: | ---: |
| All cuboid sweeps, ms | 1.431 | 0.150 | 0.148 |
| Static-style query, ms | 4.904 | 3.772 | 2.874 |
| Moving search, ms | 2.025 | 1.706 | 1.723 |
| Prepared static hit attempts | 12,288 | 12,288 | 512 |

Medians of three disposable instrumented processes per build. Timers
overlap. Avoided probes also remove their timing overhead. In a separate
CPU 4 control, replay the 512 impact chords through public sphere queries
on layer 1. All variants counted 12,288 candidates, 512 hits and the
same distance sum with zero warm bytes. Across four alternating
launches the median cost in millions of thread cycles was 10.42 on
HEAD, 7.02 with math alone, 6.93 adding only spans, 6.78 adding only
bounds and 6.31 with both. Moving the guard within the worker gave 7.07.

**Full ticks.** Alternate fresh processes and reverse order each pair.
Compare the same command at 512 and 1,024 shots. Median physics ms
at frames 30 and 94. Wins count faster candidate runs.

| Shots | Pairs | First | Repeat | Wins, first / repeat | First bytes, both |
| --- | ---: | ---: | ---: | ---: | ---: |
| 512 | 6 | 16.72 → 14.42 | 16.31 → 15.19 | 6 / 5 | 1,365,000 |
| 1,024 | 4 | 30.55 → 27.25 | 30.65 → 27.39 | 4 / 4 | 2,525,448 |

All 128 measured frames per pair matched on work, trace and bytes.
Repeat impacts allocated zero. Every impact still exceeded 10 ms.
Two of eight 1,024-shot impacts per build exceeded the 31.25 ms
scenario ceiling. The slowest candidate impact was 34.54 ms. At
512 shots a candidate frame before the second launch reached 31.29 ms.

**Repeatability.** Pin to CPU 4. Three paired launches of four
measured worlds each, after two warmups, gave 56.27 → 49.95 million
median repeat thread cycles. Reference hashes including solver caches
matched at frames 30, 31, 94 and 95. Keep this evidence separate
from fresh process elapsed times.

In the disposable spatial adaptation of the sustained driver, use
31 rehearsal frames, then two alternating process pairs of 16 cycles
each. Across 2,048 measured ticks per build the 30 repeats went from
16.25 to 14.56 ms and 54.98 to 48.85 million cycles at the median.
All repeats missed 10 ms and allocated zero. Each build had 91 physics
budget misses and two scenario misses, both first launches. Work,
terminal state, collections and physics bytes matched. First launch
bytes outside physics varied by up to 4,240 B.

**Controls.** A dense public-query control reached 6,144 hits from
6,656 candidates. With the math shortcut held constant, median cycles
in millions were 26.11 before and 25.82 after the traversal change.
One of three pairs was slower. Keep the worker guard for direct calls
and compound children. Two paired planar controls on CPU 4 saw 512-shot
repeat medians of 3.88 → 3.96 ms, with opposite cycle directions between
launches. The 128-shot sustained planar control ran 2,048 measured
ticks per build without a physics or scenario miss. Repeat medians were
1.22 → 1.25 ms. No planar code changed.

**Verification.** Both x64 platforms passed 10,119 Release and
9,980 ReleaseLean Gravitas tests. All 14 replay fixtures agreed
across all four lanes. Linux used SDK 10.0.203 for the full suites.
After matching Windows on 10.0.405, both Linux profiles passed all
169 focused sweep and replay tests and the comparison again.
FixedMathSharp on SDK 10.0.405 passed 7,742 Release and 7,720 Lean
tests per platform plus 49 Chronicler tests per configuration. Both
repositories passed the full line, branch and executable-method gates
and formatting checks. Native ARM64 remains a CI check. No public API
or host change. Update the Gravitas CI pin after committing the
FixedMathSharp change. Keep [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. Local captures are in `artifacts/box-b933784d/`.

<a id="spatial-first-launch"></a>

#### 2026-12-26 · Projectile construction and first launch

**Reproduction.** On clean `c48eba06` and its workflow pins, including
FixedMathSharp `736ae411`, run `volley-3d 1024 sync continuous` on
Windows x64 Release with the [box sweep settings](#spatial-box-sweeps).
Four launches before edits gave 61.43 ms at frame 27 and 24.39 ms at
frame 91. The physics steps were close at 17.02 and 16.82 ms. Neither
frame runs scheduled queries. Both register 1,024 bodies, initialize
poses and apply impulses. Only the first constructs the objects.

**Attribution.** In a disposable build, sample the thread allocation
counter and timestamp at the collider and callback, agent, body,
manual grounding, initialization and impulse boundaries. On HEAD the
body alone took 29.10 MB of 35.44 MB. In three processes, all seven
generation-zero collections during the measured launch command
occurred in body creation. Sharing the temporary storage reduces
each spatial body from 28,416 to 3,904 B, or 29.10 → 4.00 MB per
volley. The colliders and callbacks cost 1.47 MB, the agents 0.15 MB,
registration 2.72 MB and first-step physics 2.00 MB. Compare whole
frames because a collection can move between stages.

**Ownership.** The 3D query service can refine one target after traversal
with its existing sphere and convex workers. Clear the convex source in
`finally`. Reserve ground, native and mixed results with the first
spatial body. Grounding releases results before callbacks. Kinematic
pushes consume sorted hits before queued motion resumes. Rotation
keeps its candidates across refinements. Clear hit lists on exit and
keep each body's gather and contact counts for solver-cache replay,
even when a later step skips mixed queries.

Both dimensions borrow the world's two mixed contact manifolds, first
created with a body. Keep the candidate separate from the selected
impact and from the sample under evaluation. A separate shared manifold
holds the current native sample. Body trajectories, rotational candidate
IDs and persistent impulses remain local.
For identity rotation, world and local inertia already coincide. Keep
the zero-tensor check first and transport both tensors for other poses.

**Alternatives.** Sharing just the sweep workers and ground list brought
first launch to 26.26 MB. Reserving mixed storage per body on entry
to Mixed reached 15.72 MB but charged 14.53 MB when the populated
spatial world first enabled Mixed. Discard that version. With shared
storage, switching after impact and repeating the transition each cost
0 B.

The intermediate build with body-local 3D hits and sample manifold
allocated 15.92 MB at launch. All six first impacts slowed. In three
timed probes a collection moved to impact and paused it for 2.38–2.79 ms.
The slowdown disappeared in a diagnostic no-collection region. Sharing
both buffers removed that impact pause. Leave GC policy to the host.

**Inertia control.** Before sharing the last two buffers, alternate
four process pairs on CPU 4 with and without the identity shortcut.
After two warmups, run four worlds per process and eight retire and
relaunch cycles per world. Median registration and launch command time
on reuse fell from 6.38 to 5.91 ms and thread cycles from 22.91 to
21.15 million. The shortcut won all four pairs.

**1,024 spatial shots.** Alternate six fresh process pairs, reversing
order each pair. The table shows medians with 1–17% CPU load sampled
before each process. Use identical driver and dependency binaries,
changing only Gravitas. All 128 measured frames matched on trace, work
and physics bytes. Scenario bytes changed only on the first launch.

| Frame | Scenario ms | Physics ms | Scenario bytes |
| --- | ---: | ---: | ---: |
| 27 · first launch | 48.08 → 27.98 | 14.57 → 16.23 | 35,436,312 → 10,335,976 |
| 30 · first impact | 24.58 → 24.71 | 24.54 → 24.67 | 2,525,448 both |
| 91 · reuse | 21.33 → 21.20 | 14.22 → 14.62 | 0 both |
| 94 · repeat impact | 23.86 → 23.46 | 23.83 → 23.43 | 0 both |

All six first launches missed 31.25 ms on HEAD. All six finished
in 27.23–28.95 ms after the change. Live managed heap at frame 136
fell from 50.95 to 16.37 MB. Both builds missed 10 ms on 48 physics
steps. Each impact resolved 768 hits and 256 misses.

A separate six-pair series with rising background load gave
63.29 → 31.67 ms on first launch. Three changed launches and three
impacts exceeded 31.25 ms. Repeat physics at impact went from 26.86
to 28.70 ms in that series. Keep the signal active. Neither series
establishes an impact speedup or a guaranteed host budget.

**Scale controls.** Alternate four fresh Release pairs at each size,
reversing order each pair. Use the original driver and replace only
Gravitas. Median first-launch ms and decimal MB. Both reuse and impact
columns are elapsed ms, with only physics counted for impacts.

| Volley | First launch | First MB | Reuse | First impact | Repeat impact |
| --- | ---: | ---: | ---: | ---: | ---: |
| Spatial 512 | 20.13 → 14.28 | 17.40 → 4.85 | 13.03 → 11.19 | 12.66 → 12.37 | 13.57 → 12.18 |
| Planar 1,024 | 12.12 → 9.92 | 8.96 → 5.24 | 7.10 → 6.66 | 8.34 → 7.54 | 8.40 → 7.72 |

First launch improved in every pair for both workloads. All 512-shot impacts still
missed 10 ms. A separate CPU 4 control measured 168 B more per empty
world. Setup including the formation and range fell from 13.45 to
3.98 MB spatial and 3.28 to 1.89 MB planar.

**Host control.** In a disposable version of the changed build, construct
the 1,024 projectiles before play. Register them on the same tick as
usual. This shifts 5.62 MB into setup and leaves 4.72 MB on launch.
Across four alternating pairs, median frame 27 went from 27.65 to
26.20 ms. Three pairs improved. The physics portion rose from 15.86
to 19.06 ms. With both versions under 31.25 ms in this series and
both over 10 ms for physics, keep prebuilding optional.

**Where the time went.** In three CPU 4 process pairs, measure
collection and pause deltas at the command and physics boundaries.
Median launch pauses went from 13.81 ms in the command and zero in
physics to 2.04 and 0.91 ms respectively. Both parts run on frame 27.
Neither build collected at first impact, reuse or repeat impact.
In four more pairs with collection suppressed only in the disposable
driver, first launch went from 31.69 to 23.32 million command cycles
and 50.35 to 49.13 million physics cycles. The observed physics time
includes a shifted pause. Count that cost against the 10 ms budget.
Solver-cache hashes agreed at frames 27, 30, 31, 91, 94 and 95.

**Sustained 512.** On CPU 4 use the same spatial adaptation and
31-frame rehearsal as the box sweep comparison. Two pairs of 16 cycles
gave 2,048 ticks per build. The 30 repeat impacts took 11.67 → 11.42
ms and 41.90 → 40.97 million cycles at the median. All impacts missed
10 ms. One additional flight miss on HEAD versus two spawn and three
flight misses after the change brought physics misses to 33 → 37.
Scenario misses went from one to zero. Work, terminal state and physics
bytes matched. Repeat launches and impacts allocated zero.

In four additional pairs (4,096 ticks per build), physics misses went
from 73 to 66, scenario misses from three to zero and median repeat
impact from 11.88 to 11.89 ms. First impact went from 11.64 to 13.13 ms.
Flight misses fell from nine to two. Recheck those near-budget frames
under sustained host load.

**Verification.** On SDK 10.0.405, Windows and Linux x64 each passed
10,123 Release and 9,984 ReleaseLean tests. Both profiles passed the
full line, branch and executable-method checks. All 14 replay fixtures
agreed across the four lanes. Native ARM64 remains a CI check. The
changed files passed formatting and the site built with warnings as
errors. No public API, host requirement or dependency change.
Local captures are in `artifacts/launch-c48eba06/`.

<a id="spatial-partition-refresh"></a>

#### 2026-12-26 · Spatial partition refresh

**Reproduction.** On clean `b1ed9367` and workflow pins (GridForge
`f0cad8e9`), run `volley-3d 1024 sync continuous` and its 512-shot
counterpart with the [box sweep settings](#spatial-box-sweeps).
Before edits, three processes gave median 1,024-shot first launch
29.71 ms including 17.15 ms of physics. Flight took 14.21 and
15.41 ms of physics. Repeat impact took 24.94 ms, or 12.71 ms at 512.

**Ownership.** GridForge scans one range per resident grid. Cells cannot
repeat inside that range. Keep distinct layers at the same position,
drop redundant voxel hashing and use direct intersection when there is
only one grid slot. In GridForge `GF-Benchmark-019`, replaying the four
sets of projectile bounds eight times against upstream `5666c1e` took
21.68 → 12.31 ms with zero warm allocation. Gravitas still filters
by topology. For unchanged mobility, a full-identity subsequence
proves which memberships survive. Remove any gaps in the old order.
Keep the set for other moves, role changes and warming larger coverage.
Revisit every current cell to repair membership and awake state.
Continue publishing X/Z query bounds.

**Profile.** Separate registration commands from physics. Disposable
timers and counters, four alternating pairs at 1,024 shots and three
at 512 under concurrent validation. Medians in ms include instrumentation.
The two middle columns are parts of the last column.

| Frame at 1,024 | Calls | Coverage | Find and remove departures | Partition total |
| --- | ---: | ---: | ---: | ---: |
| 27 · register | 1,024 | 0.92 → 0.51 | 0.34 → 0.04 | 7.58 → 6.13 |
| 27 · simulate | 1,568 | 1.39 → 0.83 | 0.79 → 0.29 | 7.67 → 6.15 |
| 91 · register | 1,024 | 0.84 → 0.54 | 0.30 → 0.11 | 4.07 → 3.78 |
| 91 · simulate | 1,568 | 1.35 → 0.90 | 0.80 → 0.30 | 5.28 → 4.61 |
| 92 · flight | 1,568 | 1.21 → 0.76 | 1.63 → 1.18 | 5.30 → 4.27 |
| 93 · flight | 1,568 | 1.42 → 0.84 | 0.81 → 0.32 | 5.54 → 4.19 |
| 94 · impact | 1,568 | 1.21 → 0.73 | 1.53 → 1.05 | 5.14 → 4.00 |

Registration added 12,288 memberships. Expansion visited 24,960
memberships, removed 384 and added 6,144. Contraction visited 19,584
and reversed the counts. The same work took 1,088 set rebuilds per
physics step on HEAD and zero in this warmed volley. At 512, repeat
impact refreshed 1,056 colliders in 2.97 → 2.40 ms. First registration
alone varied in the other direction (1.96 → 3.85 ms). Check the full
frame below before attributing time to any one component.

**Full frames.** Windows x64 Release, .NET 10.0.16, tiering off.
Alternate the pinned baseline with both changes on GridForge `5666c1e`,
keeping the same benchmark executable and other providers. Six pairs
at 1,024 shots, four at 512. Median ms. Work and traces agreed.

| Frame | 1,024 scenario | 1,024 physics | 512 physics |
| --- | ---: | ---: | ---: |
| 27 · launch | 29.42 → 26.98 | 17.29 → 15.72 | 8.92 → 8.22 |
| 28 · flight | 14.61 → 13.14 | 14.57 → 13.10 | 9.03 → 7.65 |
| 29 · flight | 15.87 → 14.48 | 15.83 → 14.43 | 9.30 → 8.26 |
| 30 · impact | 25.93 → 24.83 | 25.89 → 24.80 | 13.40 → 11.92 |
| 91 · launch | 22.37 → 20.06 | 15.47 → 13.88 | 8.46 → 7.86 |
| 92 · flight | 15.03 → 13.43 | 14.99 → 13.39 | 8.15 → 7.58 |
| 93 · flight | 16.34 → 14.78 | 16.30 → 14.74 | 8.84 → 8.30 |
| 94 · impact | 25.23 → 24.09 | 25.19 → 24.05 | 12.63 → 11.94 |

All spatial scenarios fit 31.25 ms. At 1,024, all eight burst steps
still exceeded 10 ms. At 512, only the impacts exceeded 10 ms.
Repeat impact improved in five of six pairs at 1,024 and two of four
at 512. First launch allocated 536 B less at both sizes. Other measured
frames matched and repeat launch through impact allocated zero.

**Controls.** On CPU 4, four pairs at 1,024 gave 245.93 → 223.51
million median physics thread cycles summed across frames 91–94.
Impact alone took 86.04 → 81.19 million. Four planar pairs at 1,024
matched work, trace and allocations with no budget misses. Planar
first launch took 9.66 → 9.83 ms overall and repeat impact took
7.76 → 6.81 ms of physics. No planar service changes.

**Isolation.** Hold GridForge at its newer committed HEAD and rotate
four builds on CPU 4. Median physics cycles for frames 91–94 in
millions across four processes per build were 245.92 unchanged,
228.18 with GridForge alone, 239.74 with Gravitas alone and 226.47
with both. Individual ticks varied. Impact alone took 86.75, 82.24,
85.28 and 84.04 million respectively. Under concurrent validation,
the combined four-frame sum fell from 267.38 to 258.37 million while
impact rose from 92.78 to 94.70. Six solver-cache hashes matched
across all 40 cycle runs.

**Sustained 512.** Repeat the [spatial adaptation](#spatial-first-launch)
on CPU 4, 31 rehearsal frames and two pairs of 16 cycles. Across
2,048 ticks per build, median physics on the 30 repeat launches took
8.64 → 7.39 ms and repeat impacts took 12.38 → 11.42 ms
(44.40 → 41.03 million cycles). Both allocated zero. The two
first launches rose from 14.22 to 14.81 ms overall. Physics misses
went from 38 to 33, including all 32 impacts on both builds.
Scenario misses stayed at zero. Work and terminal hashes matched.

**Decisions.** Pre-sizing collider coordinates saved 352,256 B but
increased first-launch command cycles in the trial. Keep incremental
growth. Unlocked partition lookup could race another payload's removal.
A synchronized first-slot cache added a reference to every voxel.
Keep the monitor and current storage. No API or host policy change.

**Verification.** On SDK 10.0.405, Windows and Linux x64 each passed
10,124 Release and 9,985 ReleaseLean Gravitas tests plus 1,701 GridForge
tests per profile. All reported lines, branches and executable methods
were covered. All 14 replay fixtures matched across four lanes.
Native ARM64 remains a CI check. Both sites built with warnings as
errors and changed C# files passed formatting. Use the resulting
GridForge revision for CI after committing upstream. Local captures
are in `artifacts/refresh-b1ed9367/`.

<a id="spatial-flight-impact"></a>

#### 2026-12-26 · Spatial flight and impact at 512 shots

**Baseline.** Use `6f1374de` and its four CI pins with the
[box sweep settings](#spatial-box-sweeps). Four fresh processes running
`volley-3d 512 sync continuous` before edits gave median physics times of 7.99
and 12.68 ms at frames 28 and 30. Repeat flight and impact (frames 92 and 94)
took 7.39 and 11.84 ms. Both repeat ticks remove 3,072 memberships and add 384.
The gate count rises from 32 to 64. Impact adds 384 hits, 128 misses and 384
time-of-impact iterations.

**Where the time goes.** Four separate processes timed individual operations on
the baseline. Median elapsed ms include nested timers, especially per-pair
instrumentation in distribution. Compare rows individually. The uninstrumented
runs measure the whole step.

| Work                                                   | Flight 92 | Impact 94 |
| ------------------------------------------------------ | --------: | --------: |
| Static sweep collection, 512 searches                  |     1.245 |     1.828 |
| Dynamic search, 0 then 128 relative tests              |     0.206 |     1.564 |
| Continuous response dispatch, 0 then 384 calls         |         0 |     0.242 |
| Partition refresh, 1,056 calls                         |     1.942 |     1.936 |
| Discrete distribution, 32,648 then 31,328 pair lookups |     2.390 |     3.097 |
| Discrete response                                      |     0.605 |     1.380 |
| Active pair maintenance                                |     0.028 |     0.105 |

**Moving targets.** Three alternating pairs with finer timers isolated the 128
relative tests. They took 1.277 → 0.435 ms with the two FixedMathSharp bounds
changes alone. Publishing poses took 0.440 → 0.070 ms and restoring them took
0.529 → 0.075 ms. Actual shape sweeps took 0.133 → 0.126 ms. The 384 pair
creations took 0.190 → 0.184 ms. An aligned box can clip its world endpoints
directly. In identical frames, local corners need no projection. Retain
validation and wide math for other orientations and frame changes.

**Shared work.** Within one all-hit sphere sweep, skip an identical ordered
collider list for the same role. Partial overlap still uses the per-collider
visit stamp. Candidate ID visits fell from 53,760 to 43,776 in flight and from
101,376 to 43,776 at impact. In discrete distribution, equal dynamic lists avoid
per-ID searches. Static and kinematic coverage still require their own checks.
During refresh, equal awake and dynamic counts prove that a surviving member is
awake. In the compact normal solver, skip the effective mass calculation when
every velocity term along a unit normal is zero, neither body spins, restitution
is zero and cached load is nonnegative. Friction still uses that load.

**Whole ticks.** Alternate fresh processes and reverse order each pair. Median
physics ms from six 512-shot and four 1,024-shot pairs against `6f1374de`. All
impact pairs improved at both sizes.

| Shots |     Flight 28 |     Impact 30 |     Flight 92 |     Impact 94 |
| ----: | ------------: | ------------: | ------------: | ------------: |
|   512 |   7.09 → 6.75 |  11.46 → 9.94 |   7.07 → 6.97 |  11.03 → 9.76 |
| 1,024 | 11.72 → 10.85 | 22.37 → 19.13 | 12.18 → 11.41 | 21.50 → 17.76 |

At 512, physics misses fell from 12 to 5, three first impacts and two repeats.
First launch took 12.46 → 13.04 ms overall despite physics falling from 7.80 to
7.24 ms. At 1,024 all 32 launch, flight and impact ticks still missed 10 ms.
First launch took 25.69 → 23.81 ms overall. Neither size missed the 31.25 ms
scenario ceiling. Work, traces, per-frame allocations and collection counts
matched in every pair.

**Sustained 512.** Repeat the [spatial adaptation](#spatial-first-launch) on CPU
4 with 31 rehearsal frames. Four pairs of 16 cycles give 4,096 measured ticks
per build. All 64 baseline impacts exceeded 10 ms. With the changes, four repeat
impacts missed, one per run. Worst impact fell from 14.61 to 10.56 ms. One
additional baseline flight missed. Neither build missed 31.25 ms. Work and
terminal hashes matched, as did allocations on every frame. First impact still
allocated 1,365,000 B. All subsequent launches, flights and impacts allocated
zero.

| Physics       | Samples per build |    Median ms | Median million thread cycles |
| ------------- | ----------------: | -----------: | ---------------------------: |
| Repeat launch |                60 |  7.10 → 6.77 |                25.54 → 24.27 |
| Repeat flight |               120 |  7.20 → 6.79 |                25.89 → 24.40 |
| Repeat impact |                60 | 10.77 → 9.37 |                38.71 → 33.63 |

Repeat impact p95 (nearest rank) fell from 11.66 to 10.02 ms. Three additional
sustained pairs comparing the other changes with and without the solver shortcut
gave 9.90 → 9.46 ms on repeat impact. Flight also varied by 0.27 ms, so the
difference cannot be attributed entirely to the shortcut. In four shorter pairs
on CPU 4, all six solver-cache hashes matched. Median frame 94 physics cost fell
from 38.60 to 33.66 million cycles.

**Planar control.** Three pairs of `volley-2d 512 sync continuous` gave 3.22 →
3.36 ms for repeat impact. Eight more gave 3.18 → 3.19 ms, with first impact at
3.31 → 3.35 ms. The initial gap narrowed. Both builds stayed within budget with
matching work, trace and allocations. Keep the planar control in future
comparisons.

**Verification.** Windows and Linux x64 each passed 10,128 Release and 9,989
ReleaseLean Gravitas tests. All 14 replay fixtures matched across the four
lanes. FixedMathSharp passed 7,744 and 7,722 core tests, plus 49 adapter tests
per profile on each OS using its own Chronicler pin. Full reported line, branch
and executable method coverage in both repositories. Both sites built with
warnings as errors. Changed C# passed formatting. ARM64 remains a hosted check.
Update the Gravitas CI pin after committing FixedMathSharp. Captures are under
`artifacts/impact-6f1374de/`.

<a id="redirected-ccd-paths"></a>

#### 2026-12-26 · Redirected CCD paths

**[GRV-Issue-210](../issue-tracker.md#grv-issue-210).** On `0cd1275f` with its
workflow pins, two quarter-radius movers deflected from separate obstacles and
passed through each other. Both registration orders produced a signed gap of
−1.76 instead of at least 0.50. Fourteen of 16 new cases failed on the
unmodified runtime. All passed after publication, including the
[3D](../../../tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.TrajectoryPreparation.cs)
and
[2D](../../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.TrajectoryPreparation.cs)
stationary kinematic, iteration cap and movement callback cases. The
[dimension control](../../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.PiecewiseMovingPairs.cs)
allows the movers to cross in Both and requires a collision in Mixed.

**Admission cost.** Refreshing every fallback added 132,288 B on the first
512-shot planar impact in both pairs. In three spatial pairs, repeat impact took
10.04 → 10.68 ms. Keep the clipped trajectory and reuse the original bounds only
for an exact first stop inside them without spin, pivot offset, prior response
or handoff. Containment matters because an earlier movement callback can change
the cast after preparation. A reset can also replace the entire trajectory. Only
service insertion marks the original path as indexed. Clearing, replacing or
appending segments removes that proof. See [211](../issue-tracker.md#grv-issue-211)
for unobstructed callback motion. Publish redirected motion through the existing
dirty index, including both planar and Mixed views. Preserve continuation and
iteration limits.

**Single obstacle.** On CPU 4 a disposable host reset one mover per step,
applied the impulse and ran `Simulate` and `LateSimulate` with the
[210 setup](../issue-tracker.md#grv-issue-210) and a maximum speed of 16 in both
modes. For a straight stop place the obstacle in the mover's lane. For a
deflection move it one unit outward. Six alternating pairs, 256 warmup and 2,048
measured steps per case. Median process means in µs, HEAD → fix. The terminal
transverse sums matched and measured steps allocated zero bytes on the
simulation thread.

| Source | Straight stop |  Glancing hit |
| ------ | ------------: | ------------: |
| Sphere | 33.63 → 33.84 | 47.26 → 48.00 |
| Circle | 38.64 → 37.67 | 18.05 → 18.57 |

Glancing hits now publish the previously missing path. Both medians rose by less
than one µs, with overlapping ranges. One mover cannot establish the cost of
hundreds of simultaneous deflections.

**Volleys.** Repeat the [flight and impact comparison](#spatial-flight-impact)
with the same [Windows x64 settings](#spatial-box-sweeps) and alternating fresh
processes. Median physics ms against `0cd1275f`.

| Synchronized continuous | Pairs |  First impact | Repeat impact |
| ----------------------- | ----: | ------------: | ------------: |
| 512 spatial             |     6 |   9.49 → 9.61 |   9.60 → 9.39 |
| 512 planar              |     6 |   3.36 → 3.35 |   3.20 → 3.26 |
| 1,024 spatial           |     3 | 19.07 → 18.75 | 17.54 → 17.58 |

All traces, counters, collections and per-frame allocations matched. The
512-shot spatial runs each missed 10 ms once across 12 impacts. All 1,024-shot
impacts still missed. In three more spatial pairs at 512 on CPU 4 all six
solver-cache hashes matched.

**Sustained 512.** Use the [spatial adaptation](#spatial-first-launch) with 31
rehearsal frames. Alternate order within each series. The first four 16-cycle
pairs recorded 6 → 9 impact misses. Six more starting in the opposite order
recorded 6 → 11. Extend to 64 cycles and compare CPU 4 with the normal Windows
scheduler. Median and nearest-rank p95 are repeat impact physics in ms. Miss
counts include the first impact.

| Scheduling            | Pairs × cycles |      Median |           p95 | Impacts over 10 ms |
| --------------------- | -------------: | ----------: | ------------: | -----------------: |
| CPU 4                 |        10 × 16 | 9.37 → 9.40 | 10.22 → 10.78 |     12 → 20 of 160 |
| CPU 4                 |         4 × 64 | 9.34 → 9.36 | 10.01 → 10.82 |     16 → 23 of 256 |
| Normal                |         4 × 64 | 9.52 → 9.50 | 11.17 → 11.14 |     49 → 39 of 256 |
| CPU 4, reversed start |         4 × 64 | 9.36 → 9.37 | 10.16 → 10.02 |     16 → 13 of 256 |

Across the eight longer pinned pairs, median thread cycles on repeat impact were
33.57 → 33.61 million. The p95 rose from 10.05 to 10.29 ms. The direction of the
miss count changed with order and scheduling. No consistent timing change was
established. Keep 059 active and repeat these controls before attributing tail
latency to a specific phase. All sustained pairs matched work, terminal hashes
and per-frame allocations. None missed the 31.25 ms scenario ceiling.

**Verification.** Windows and Linux x64 passed 10,144 Release and 10,005
ReleaseLean tests each. Full reported line, branch and executable method
coverage. All 14 fixtures matched across four native replay lanes. ARM64 remains
a hosted check. Changed C# passed formatting and the guide built with warnings
as errors. Local captures are under `artifacts/issue210-0cd1275f/`, including
final test results in `final/`.

<a id="callback-ccd-paths"></a>

#### 2026-12-26 · Movement callbacks and remaining CCD motion

**[GRV-Issue-211](../issue-tracker.md#grv-issue-211).** On `2f13e0c9` with its
workflow pins, all four unobstructed endpoints were missing from the index. The
bodies still reached X = 8 in 3D and X = 7 in 2D. To check the effect on
gameplay, start a continuous source at (0, −3) moving along +Z at 6 units/s. In
an earlier sphere's `OnMoved` callback, send a resting discrete target from
(−3, 0) along +X at 6 units/s. Without gravity or dissipation they meet halfway
through the one-second step. The original source passed straight through in 3D,
planar and Mixed mode. The independent `Both` control correctly passed through.
On the committed runtime 23 of 32 callback cases failed.

**Publication.** Both services begin the frame before either starts stepping
bodies. Otherwise a previous step can make a planar receiver look processed when
a spatial mover reaches it. The world collects immediate edits to other bodies
during `OnMoved`. A successful outer return publishes each edited path once per
dimension in first-edit order. The sets grow on demand and are cleared even on
exceptions. Hosts should treat a failed step as failed. Cleanup does not roll
back host mutations.

Replace only unconsumed motion in the existing dirty index. Keep force
integration, past segments, queue ownership and iteration limits intact. A
stopped receiver releases its handoff. An initial version retained a separate
elapsed time, adding 4,096 bytes to each 512-shot first launch in both
dimensions. Instead, recover elapsed time from the retained tail's start
fraction. With a step shorter than one second, multiplying the rounded fraction
by the step leaves less than half a raw unit of error before final rounding. A
one-second step is exact. The 7 Hz control recovers exactly 1/19 s of remaining
time in both dimensions. A stop at the endpoint has no tail, so a flag
distinguishes it from a fresh path. This keeps the replay and checkpoint formats
intact. Stationary kinematics can be found through a partition sweep. A
relocated planar obstacle in an already queried Mixed partition originally let
the sphere reach Z = 3. Refreshing its membership stops the sphere at Z = −1.

The
[callback cases](../../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.MovementCallbacks.cs)
cover both registration orders, an earlier step, kinematic moves, consumed and
pending paths, stopped receivers, nested notifications and failed callbacks. Two
additional local controls applied sleep or an axis lock in a second callback.
Both suppressed the old path while preserving unrelated edits in the spatial,
planar and Mixed views. Keep
[ground callbacks during preparation](../issue-tracker.md#grv-issue-212) separate.

**One edit per step.** On Windows x64 Release with tiering disabled and CPU 4
affinity, reset a sphere at (−4, 0, 5) and a continuous target at the origin.
Move the sphere one unit along +X. Give the target a +6 X impulse before
`Simulate` or in the sphere's `OnMoved`. Use a one-second step, speed limit 16,
no gravity, minimum speed, air density or damping. Measure the resets, inputs,
`Simulate` and `LateSimulate` together. Each fresh process warmed 256 steps and
measured 2,048. Alternate order within 12 pairs and reverse the starting order
after six. Median µs per step against `2f13e0c9`.

| Target               | Before simulation | Inside callback |
| -------------------- | ----------------: | --------------: |
| 3D sphere            |     58.39 → 57.97 |   57.46 → 57.92 |
| Circle in Mixed mode |     67.50 → 67.99 |   67.93 → 69.64 |

Every measured block allocated zero bytes on the calling thread and ended each
step at X = 6. The callback medians include publishing paths the baseline
missed. The ranges overlap. This does not establish the cost of a callback
editing hundreds of bodies.

**Volleys without callbacks.** Repeat the
[flight and impact controls](#spatial-flight-impact) on the same pinned
dependency graph with fresh processes in alternating order. For planar shots the
small timing differences reversed with starting order. The table combines both
series. Median physics ms against `2f13e0c9`.

| Synchronized continuous | Pairs |  First impact | Repeat impact |
| ----------------------- | ----: | ------------: | ------------: |
| 512 spatial             |     6 | 11.08 → 11.22 | 11.37 → 10.71 |
| 512 planar              |    12 |   3.76 → 3.75 |   3.67 → 3.56 |
| 1,024 spatial           |     3 | 21.38 → 20.79 | 20.44 → 21.15 |

All per-frame allocations, work counters, collections and traces matched. Three
additional 512-shot spatial pairs on CPU 4 matched all six solver-cache hashes.
In four pairs of 16 cycles with 31 rehearsal frames using the
[spatial adaptation](#spatial-first-launch), median repeat impact took 10.88 →
10.65 ms and 38.61 → 37.95 million thread cycles. Repeat launches, flight and
impacts still allocated zero bytes. Including the first impact, 63 → 64 of 64
impacts exceeded 10 ms. Neither build missed the 31.25 ms scenario ceiling. Both
were slower than the [previous comparison](#redirected-ccd-paths). Use paired
results for this change. Keep 059 active without claiming a timing improvement
or a budget pass.

**Verification.** All 32 callback cases passed. Windows and Linux x64 each
passed 10,171 Release and 10,032 ReleaseLean tests, with full reported line,
branch and executable method coverage. All 14 shared replay fixtures agreed
across the four runs. ARM64 requires the hosted matrix. No expectation or
dependency pin changed. Changed C# passed formatting. DocFX built with warnings
as errors and 562 rendered pages passed the Pages check. Final test and replay
captures are in `artifacts/issue211-2f13e0c9/result/`.

<a id="ground-callback-ccd-paths"></a>

#### 2026-12-26 · Ground callbacks during CCD preparation

**[GRV-Issue-212](../issue-tracker.md#grv-issue-212).** On `80fc857f` with its
workflow pins, losing support pushed a previously indexed target to X = 4. Both
native endpoint searches missed it. Registering the probe first passed. With the
probe last, repeat the [perpendicular crossing](#callback-ccd-paths) on the
second step using `OnGrounded(false)` to launch the target. All eight crossings
missed, covering both source orders in 2D, 3D and both Mixed directions.
Independent `Both` correctly passed through. Of 21 regression cases, 16 failed
before changing the runtime.

**When to refresh.** Clear the previous step's processed bodies before
preparation. Collect edits to paths already prepared this step, then publish
them through the [movement callback mechanism](#callback-ccd-paths) once the
service has sorted its index. A later body sees edits when it prepares.
Refreshing that body again sampled a kinematic host destination twice in an
early trial, ending at X = 4 instead of the captured X = 2.

A support recheck before motion can still edit the probe or reset an earlier
body. Refresh the probe's future and retain the earlier body's trajectory
(midpoint X = −3 even after a reset to −5). A 3D landing after motion also
retains the probe's approach. Tests cover single force integration, slot reuse,
exception cleanup and both Mixed directions. No new iteration budget, host
setting or checkpoint field is needed.

**One edit per step.** Windows x64 Release, tiering off, CPU 4, workflow pins.
In a disposable host at 1 Hz reset the target to (0, 5) in X/Z. Place a probe
two units above a static support along its ground axis. Use spheres in 3D and
circles in Mixed. Acquire support with reach 3, then zero both reaches. Give the
target a +6 X impulse before simulation or from the probe's loss of support.
Time reset, probe, simulation and late simulation together. Alternate order in
six fresh process pairs, each warming 256 steps and measuring 2,048. Median µs
per step against `80fc857f` follow.

| Target               | Before simulation | Inside callback |
| -------------------- | ----------------: | --------------: |
| 3D sphere            |     44.42 → 43.84 |   43.85 → 44.59 |
| Circle in Mixed mode |     24.27 → 24.18 |   24.13 → 25.20 |

Every measured block allocated zero bytes on the calling thread and summed to
12,288 X units. The callback medians include the missing path update. Ranges
overlap. The host edited one target per step. Larger bursts remain unmeasured.

**Volleys without callbacks.** Repeat the
[flight and impact controls](#spatial-flight-impact) with the same graph and
alternating fresh processes. Median physics ms against `80fc857f` follow.

| Synchronized continuous | Pairs |  First impact | Repeat impact |
| ----------------------- | ----: | ------------: | ------------: |
| 512 spatial             |     6 | 10.64 → 10.72 | 10.39 → 10.15 |
| 512 planar              |     6 |   3.50 → 3.48 |   3.43 → 3.44 |
| 1,024 spatial           |     3 | 19.52 → 20.40 | 19.59 → 18.37 |

Per-frame work, allocations, traces and collection counts matched. First and
repeat impact times moved in opposite directions in each workload. Three
additional 512-shot spatial pairs on CPU 4 matched all six solver-cache hashes.
Repeat impact used 35.17 → 36.48 million thread cycles in those short runs. In
four pairs of 16 cycles with 31 rehearsal frames using the
[spatial adaptation](#spatial-first-launch), the median went the other way,
35.50 → 35.20 million cycles and 9.89 → 9.83 ms. Repeat launch, flight and
impact allocated zero bytes. Including the first impacts, 25 → 26 of 64 exceeded
10 ms. One baseline flight frame also missed. Neither build missed the 31.25 ms
scenario ceiling. Keep 059 active. These controls establish matching work and
allocations, with no clear timing change.

**Verification.** All 21 ground callback cases passed. Windows and Linux x64
each passed 10,192 Release and 10,053 ReleaseLean tests with full reported line,
branch and executable method coverage. All 14 replay fixtures agreed across the
four runs. ARM64 requires hosted CI. No dependency pin or expectation changed.
Changed C# passed formatting. DocFX built with warnings as errors. The Pages
check passed for 562 rendered pages and 27 required files. Local captures are in
`artifacts/issue212-80fc857f/result/`.

<a id="volley-spatial-distribution"></a>

#### 2026-12-26 · Spatial volley distribution and response

**Baseline.** On Windows x64 Release with tiering disabled, build `3ea07081` and
its workflow pins from clean archives using `UseLocalLsfStack=true`. Run
`volley-3d 512 sync continuous` with frame CSV enabled. Three fresh processes
before changes gave median physics times of 12.45 ms at first impact, 7.31 ms in
repeat flight and 10.93 ms at repeat impact. Each impact registered 384 hits and
128 misses. Use paired timings below for comparison.

**What the solver needs.** During repeat impact, distribution looked up 13,680
dynamic and 17,648 static or kinematic candidates. Of those, 26,884 were
separated along X alone. Only 640 needed a deferred update. Skipping all
disjoint pairs would miss separation on a retained contact. Instead, read a
source's compact links once per nonempty partner row. Keep its one existing
partner eligible in either ownership direction. Other pairs can only be created
on inclusive bounds overlap. Response waits until the end of distribution, so a
pair created during this row cannot separate during it. Keep ordinary lookup for
multiple links and promoted tables. A trial that enumerated even a single
remaining dictionary entry could scan vacant slots after a crowd dispersed. The
final check reads at most eight compact slots, with no extra retained storage.

**Response.** The island builder already picks the minimum movable body ID and
sorts the final constraints. Remove the preliminary 3D pair sort. Planar
ordering also serves grounding and stays intact. Each of the 640 spatial
responses in this impact has a single row. Reuse the warm-start contact for the
velocity solve and skip comparing its correction with itself. A rejected warm
start rebuilds the row after clearing its impulses. Several contacts still warm
together before solving.

**Attribution.** Count operations separately from timing. Time distribution
including deferred updates and time discrete response in two alternating pairs
of eight cycles of the [spatial adaptation](#spatial-first-launch) on CPU 4 with
31 rehearsal frames. Medians in ms over 14 repeat cycles per build. Full pair
lookups count service calls after the bounds filter.

| Frame within volley | Full pair lookups | Deferred updates | Distribution |    Response |
| ------------------- | ----------------: | ---------------: | -----------: | ----------: |
| Flight 92           |      32,648 → 960 |              256 |  1.30 → 0.77 | 0.60 → 0.55 |
| Flight 93           |      48,496 → 840 |              256 |  1.60 → 0.83 | 0.61 → 0.56 |
| Impact 94           |    31,328 → 1,644 |              640 |  2.13 → 1.55 | 1.30 → 1.14 |

Resolving only the source once or scanning occupied slots with a bit operation
still left most lookups intact. Neither was as useful as excluding disjoint
candidates. An early trial with the enumerating version had a 137.68 ms baseline
repeat impact. Keep those captures separate. The final comparison uses fresh
processes and the bounded lookup.

**Whole ticks.** Alternate order in fresh processes. Median physics ms against
`3ea07081` for synchronous continuous fire. Timing columns use the first and
repeat impacts at frames 30 and 94.

| Shots                            | Pairs |  First impact | Repeat impact |
| -------------------------------- | ----: | ------------: | ------------: |
| 512 spatial                      |     6 | 11.15 → 11.46 | 10.66 → 10.34 |
| 512 spatial, CPU 4 with counters |     3 |  11.00 → 9.30 |  10.56 → 9.12 |
| 1,024 spatial                    |     4 | 20.28 → 19.32 | 19.51 → 17.88 |
| 512 planar                       |     3 |   3.64 → 3.52 |   3.41 → 3.40 |

The unpinned 512-shot series improved five repeat impacts but only two first
impacts. Run four on the changed build also missed the 31.25 ms scenario ceiling
at frames 33 and 117. With counters on CPU 4, all six solver-cache hashes
matched and median physics cycles fell from 39.29 to 32.96 million at first
impact and 37.94 to 32.66 million at repeat impact. With CPU 4 affinity on the
uninstrumented runner and the starting order reversed, the two stalls did not
recur. First impact remained inconclusive at 10.71 → 10.75 ms with four of six
improving. One first impact reached 21.83 ms. Repeat impact took 9.87 → 9.70 ms
and split evenly. The sum of launch, two flights and impact on the repeat volley
improved in all six pairs, from 31.65 to 29.91 ms. No scenario exceeded 31.25 ms
in this series. At 1,024 all eight impacts improved, but launch, flight and
impact still missed 10 ms on both builds.

For three pairs each of `melee-3d 256 shared sync` and `arena-3d 128 objective`,
median summed physics time across measured frames was 226.84 → 226.02 ms and
149.71 → 143.81 ms respectively. Melee had three versus four frames over 10 ms.
Arena and planar stayed within budget. On CPU 4, the 512-shot planar repeat
impact took 3.53 → 3.30 ms. Across four pinned melee pairs, summed physics took
216.10 → 212.39 ms but first impact rose from 12.36 to 13.08 ms and was slower
in all four. The unpinned impact median had fallen from 13.96 to 13.56 ms. In a
separate quiet window, reversing the starting order for six more CPU 4 pairs
gave 12.36 → 12.60 ms at melee impact (four slower), with 896,776 physics bytes
on both builds. Four pairs of eight cycles of `sustain measure melee-3d 256`
with 31 rehearsal frames gave 14.36 → 14.48 ms and 50.17 → 50.53 million cycles
at first impact. Two pairs used fewer cycles and two used more. Repeat impacts
improved from 10.38 to 10.14 ms and 37.30 to 36.44 million cycles. Work and
allocations matched. Keep the first-use result open under
[058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058). All short
comparisons matched work, traces, per-frame allocations and collection counts.

**Sustained load.** Four alternating pairs of 32 cycles on CPU 4 at 512 shots,
using the same rehearsal. Work and terminal hashes, every counter and all
per-frame allocations matched across 8,192 measured frames per build. Repeat
launches, flight and impacts allocated zero bytes. Each build had 124 repeat
impacts after the first cycle of each run.

| Repeat stage | Median physics ms | Median million thread cycles |
| ------------ | ----------------: | ---------------------------: |
| Launch       |       7.46 → 6.84 |                26.73 → 24.51 |
| Flight       |       7.45 → 6.67 |                26.61 → 23.91 |
| Impact       |      10.27 → 9.54 |                36.79 → 34.22 |

Including the first impact, 94 → 29 of 128 exceeded 10 ms. Total physics misses
fell from 99 to 31. Neither build exceeded the 31.25 ms scenario ceiling. Every
paired run improved median impact time and cycles, but repeat impact p95 moved
only from 11.38 to 11.32 ms and the worst repeat impact rose from 12.30 to 12.88
ms. The updated runtime used a median 36.82 million cycles on repeat misses
versus 33.70 million within budget. Four of the five slowest impacts came from
one process. Keep 059 active. Time the individual phases of those slower impacts
in thread cycles before attributing the remaining misses to one phase or to
scheduling.

**Verification.** Tests covered separation with either endpoint owning the pair,
unregistered partition members, compact and promoted storage, failed warm starts
and multi-contact islands. Windows and Linux x64 each passed 10,196 Release and
10,057 ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 replay fixtures agreed across four runs. ARM64 requires hosted
CI. Changed C# passed formatting. DocFX built with warnings as errors and the
Pages check passed. Captures are in `artifacts/dist-3ea07081/` with the final
comparisons under `result/`.

<a id="volley-impact-variation"></a>

#### 2026-12-26 · Spatial impact variability at 512 shots

**Reproduce.** Use clean Release archives of `f94ac10b` and its workflow pins
with `UseLocalLsfStack=true` on Windows x64. Disable tiering and enable frame
CSV. Before edits, three fresh runs of `volley-3d 512 sync continuous` gave a
median 10.44 ms of physics on frame 94. On CPU 4, the
[spatial adaptation](#spatial-first-launch) with 31 rehearsal frames took a
median 10.00 ms at impact. Including the first cycle, 16 of 32 impacts exceeded
10 ms and the worst took 17.10 ms.

**Where the variation appears.** In a separate 48-cycle run, sample thread
cycles around the fixed-step phases. Exclude the first volley and rank the
remaining 47 impacts by elapsed physics time. The fastest 23 and slowest eight
took medians of 9.33 and 10.94 ms. Median million cycles per phase follow. The
phase medians need not sum to the whole tick.

| Work                                            | Faster 23 | Slowest 8 |
| ----------------------------------------------- | --------: | --------: |
| CCD preparation                                 |      2.09 |      2.49 |
| Body motion including sweeps                    |     13.05 |     14.74 |
| Partition refresh                               |      6.71 |      7.45 |
| Distribution including deferred contact updates |      5.27 |      5.77 |
| Island grouping                                 |      0.77 |      0.94 |
| Wake and solve                                  |      3.10 |      3.72 |
| Active pairs                                    |      0.41 |      0.69 |
| Whole physics tick                              |     33.56 |     37.65 |

Extra cycles span several phases. In a separate 24-cycle probe, median deferred
updates took 0.83 and 0.84 ms in the faster half and slowest eight. Thread
cycles measure work while running. They cannot by themselves explain the worst
elapsed stall.

**Changes.** Retain both rotation and translation decisions. Reuse an intact
[frame-start candidate list](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md)
only on exact bounds equality. Check changed paths and lifetimes every time. For
all-hit sphere sweeps, a sorted role list can repeat a prefix or suffix of the
previous list. Retain that wider list as the comparison and keep the normal
stamp for other overlaps. Skip unit scale arithmetic, full matrix decomposition
for translated identity roots and spin arithmetic at rest. Keep quaternion
normalization and all motion state publication.

For an awake body in an entirely awake partition, check the sorted IDs directly
before attempting insertion. Missing members and stale awake bits still take the
repair path. In the absence of joints or contacts between movable bodies, use
the sole movable body ID as the
[island key](../../site/guides/COLLISION_RESPONSE.md#response-islands). Keep the
final constraint order, sleep gate and multi-contact solve.

**Attribution.** A disposable counter trial on frame 94 counted 1,024 requests
and 608 frame-start searches. Sphere sweeps visited 17,344 IDs versus
[43,776 previously](#spatial-flight-impact). All 640 deferred updates ran. All
640 constraints belonged to single-body islands. The trial deferred 12,240 B of
graph scratch from frame 9 to frame 16 in `melee-3d 256 shared sync`. The final
build reserves one node per movable endpoint after the empty-list check.
Ascending partition appends remain constant-time when storage is available.

In three alternating pairs of 12 cycles before the empty-list guard, median
million thread cycles across 33 repeat impacts per build fell from 2.16 to 1.69
in preparation, 13.21 to 12.23 in motion, 6.32 to 5.65 in partition refresh and
0.77 to 0.35 in island grouping. Distribution including deferred updates moved
from 5.19 to 5.15 and the wake and solve phase from 3.14 to 3.02. Median impact
improved in all three pairs, from 32.79 to 30.10 million cycles overall. Early
isolated experiments overlapped other validation work. Use the paired
comparisons in the quiet window for conclusions.

**Sustained load.** Alternate fresh processes in four pairs of 32 cycles on
CPU 4. Repeat with the other build starting first. Each comparison covers 8,192
measured frames per build and 124 repeat impacts. Physics times are in ms. Count
misses over 10 ms across all 128 impacts.

| Series        | Median repeat |   Repeat p95 |  Worst repeat | Median million cycles | Impact misses |
| ------------- | ------------: | -----------: | ------------: | --------------------: | ------------: |
| HEAD starts   |   8.97 → 8.08 | 10.06 → 9.16 | 11.41 → 10.62 |         32.18 → 28.97 |         8 → 2 |
| Change starts |   8.76 → 7.99 | 10.41 → 8.67 |  11.99 → 9.97 |         31.43 → 28.74 |         9 → 0 |

Median repeat time and cycles improved in every pair. Across 248 repeats, median
time fell from 8.82 to 8.03 ms and nearest-rank p95 from 10.14 to 9.00 ms.
Median thread cycles fell from 31.69 to 28.79 million and p95 from 36.01 to
32.22 million. Including first impacts, 17 → 2 of 256 exceeded 10 ms. No other
physics tick exceeded 10 ms and no scenario exceeded 31.25 ms. Repeat launch,
flight and impact allocated zero bytes. Work and terminal hashes and every
per-frame work counter agreed. Initial graph storage saved 6,072 B at frame 17
and 12,312 B at frame 30. Other frame allocations matched.

**Variability.** The preceding trial, before guarding the empty graph
reservation and removing a redundant awake check, had 30 → 12 misses in the same
design. Repeat p95 fell from 10.77 to 9.99 ms, but the worst impact rose from
15.53 to 21.83 ms. In that process launch at frame 1,371 took 46.03 ms of
physics for 25.63 million cycles, three ticks before the 21.83 ms impact.
Compare builds within each window. HEAD also ran faster in the final window. A
scheduling trace would help explain long elapsed delays with little extra thread
work.

**Short controls.** Median physics ms in alternating fresh processes. Use the
stock runner except for the CPU 4 series with thread counters and solver hashes.

| Shots              | Pairs |  First impact | Repeat impact |
| ------------------ | ----: | ------------: | ------------: |
| 512 spatial        |     6 |   9.67 → 8.50 |   9.16 → 8.47 |
| 512 spatial, CPU 4 |     6 |   8.76 → 7.96 |   8.70 → 7.98 |
| 1,024 spatial      |     4 | 17.78 → 17.31 | 16.44 → 16.30 |
| 512 planar         |     3 |   3.32 → 3.32 |   3.19 → 3.38 |

At 512 shots, both spatial impacts improved in all twelve pairs. All six solver
hashes agreed across the pinned runs. At 1,024 shots, first launch still took
22.74 ms of scenario time including 11.84 ms of physics, down from 25.07 and
13.16 ms respectively. The small change in repeat impact at 1,024 is
inconclusive.

The planar repeat was slower in two of three pairs. Reversing the starting order
and pinning the stock runner to CPU 4 for eight more pairs gave 3.33 → 3.24 ms
at first impact and 3.27 → 3.10 ms at repeat, with both improving in every pair.
Three pairs each of `melee-3d 256 shared sync` and `arena-3d 128 objective` took
median summed physics times of 202.10 → 190.34 and 135.38 → 122.75 ms. Melee
exceeded 10 ms on frame 17 in all runs. Frame 9 saved 6,072 B and all later
allocations matched. Arena stayed within budget. All short controls matched
work, traces and collection counts.

**Decision.** Keep 059 active. At 1,024 shots isolate host registration and
physics preparation at launch. Check impact separately. At 512, capture
scheduling alongside phase cycles if the long stalls recur.

**Verification.** Windows and Linux x64 each passed 10,202 Release and 10,063
ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 replay fixtures matched across the four lanes. ARM64 requires
hosted CI. Changed C# passed formatting. DocFX built with warnings as errors and
the Pages check passed. Captures are under `artifacts/var-f94ac10b/`. Use
`accepted/` for the phase comparison, `verified/` for coverage and replay, and
`decision/` for the final whole-tick timings.

<a id="spatial-launch-preparation"></a>

#### 2026-12-26 · Spatial launch registration and physics preparation

**Reproduce.** On Windows x64 Release, run `volley-3d 1024 sync continuous` with
tiering off and frame CSV enabled. Use `530238a0` and its workflow pins. Before
edits, the median of three fresh processes was 26.38 ms for launch including
14.35 ms of physics. Reuse took 18.37 ms including 11.39 ms of physics. Frame 27
creates and registers the bodies. Frame 91 reuses and registers them again.

**Where it went.** Time the registration calls separately from the fixed step in
a disposable build. On CPU 4 the 1,024 collider initializations took 6.59 ms at
first launch and 3.55 ms on reuse. These include initial partitioning and any
collection pauses. The separate mass refresh took 2.01 and 1.95 ms. In the step,
motion and partition refresh were the largest costs at 15.69 and 15.37 million
thread cycles on first launch, 16.25 and 12.73 million on reuse. Preparing CCD
candidates took 4.16 and 4.07 million. These probes include timing overhead.

**Changes.** Only the inner displacement rotates in a composed mass point. When
it is zero, sum the exact scaled offsets and shift once to retain all 96
fractional bits. Convert plain coordinates by shifting as well. Keep quaternion
validation and the full rational path for a rotated displacement. The mass-only
trial measured 0.44 and 0.42 ms. The boundary test compares the full stored
point for a 129-bit signed sum, a sub-raw remainder and exact cancellation.

Both dimensions test positive mass directly for translation. Even the largest
positive mass has a reciprocal of two raw units. Spatial insertion reads awake
state once per collider and only refreshes empty eligibility for a partition on
the empty list. The first linear CCD segment reuses its validated endpoint and
length. Recompute both after every response or conservative continuation.
Normalize an all-hit sphere sweep's direction once per request when the first
candidate passes the bounds check.

**Discarded trials.** A sorted awake list cut first-launch scenario allocation
to 8,989,080 B but made arbitrary wake changes sensitive to list shifts. A
separate trial shared rotational candidate lists across bodies and reached
9,499,856 B. Both put a collection on first impact in the exploratory runs. Keep
the hash set and body-owned candidates. The machine was shared during
exploration. Use the separate alternating runs below for the timing comparison.

**First-launch allocation experiment.** Reserving coordinate storage from the
admitted voxel count saved 352,256 B at launch, with no change to retained
capacity. Six alternating stock pairs measured 26.29 → 24.86 ms for first launch
but the non-physics part was nearly flat at 12.20 → 12.12 ms. In six separate
pairs pinned to CPU 4, the median command collection pause grew from 2.52 to
7.47 ms. Command cycles rose from 41.27 to 43.87 million on first use despite
falling from 22.16 to 14.69 million on reuse. Test ordinary list growth with the
other changes held fixed.

Across four 32-cycle pairs of the [spatial adaptation](#spatial-first-launch)
with 31 rehearsal frames, the reservation trial reduced median repeat launch
from 9.62 to 8.19 ms at 512 shots. Repeat impacts measured 9.34 → 9.27 ms.
Including first impacts, 32 → 37 of 128 exceeded 10 ms. One changed flight took
30.47 ms of physics.

**Keep ordinary list growth.** Repeat on the same source with just the two
coordinate reservations removed. In four new alternating pairs on CPU 4, median
first-launch command pause returned to 2.13 ms against 2.22 on HEAD. Command
work fell from 39.42 to 32.35 million thread cycles on first use and 21.38 to
14.76 million on reuse. Physics took 45.31 → 42.60 and 38.64 → 36.33 million
cycles respectively. Each build still collected once during commands and once
during physics on first launch. Neither collected at impact. Solver hashes
matched at launch, impact and retirement for both volleys.

**Stock comparison at 1,024 shots.** Alternate four fresh pairs, then six
starting in the opposite order. Median ms across all ten, with no affinity
override. Scenario includes physics. Measure time outside physics per sample
before taking its median.

| Frame              |      Scenario | Outside physics |       Physics | Physics over 10 ms |
| ------------------ | ------------: | --------------: | ------------: | -----------------: |
| 27 · first launch  | 24.73 → 21.69 |    11.14 → 9.12 | 13.38 → 12.34 |            10 → 10 |
| 30 · first impact  | 18.45 → 18.46 |               — | 18.40 → 18.42 |            10 → 10 |
| 91 · reuse         | 17.34 → 14.65 |     6.00 → 4.32 | 11.22 → 10.37 |             10 → 8 |
| 94 · repeat impact | 17.29 → 17.08 |               — | 17.26 → 17.04 |            10 → 10 |

First launch improved in all ten pairs, reuse in nine. First launch ranged from
23.37–32.06 to 20.44–23.65 ms. Median scenario totals through retirement fell
from 72.27 to 69.10 ms and 60.59 to 57.11 ms. In the initial four pairs the
combined physics time of the four flight ticks rose from 42.72 to 44.26 ms. In
the reversed six it fell from 42.90 to 41.03 ms. The pinned repeat impact rose
from 16.23 to 16.84 ms. Flight and impact differences remain inconclusive. The
trace stayed `ed423d3e9434db40a95740ba8d6e152a`. First launch still allocated
10,335,440 B including 1,999,984 B of physics. Reuse allocated zero.

**Sustained 512.** Across four more pairs of 32 cycles on CPU 4, repeat launch
took 9.26 → 7.85 ms including 6.39 → 5.95 ms of physics. Repeat flight took 6.25
→ 5.96 ms of physics and repeat impact 9.06 → 8.85 ms with p95 at 10.85 → 10.18
ms. Including first impacts, 16 → 10 of 128 exceeded the physics cap. Worst
repeat impacts reached 37.17 and 13.76 ms. Three changed ticks outside the
volley took 15.24–23.69 ms against only 2.16–8.39 million thread cycles. All
four pairs matched frame work, allocation, ordered work and terminal state.
Repeat launch, flight and impact allocated zero bytes.

**Controls.** Four stock 512-shot spatial pairs gave 6.68 → 6.26 ms of physics
at launch and 9.49 → 9.17 at repeat impact. In two pairs each, median summed
physics took 213.22 → 198.02 ms for `melee-3d 256 shared sync` and 137.92 →
131.24 for `arena-3d 128 objective`. Melee still missed on frame 17. Planar 512
rose from 47.87 to 50.18 ms but six more pairs on CPU 4 gave 47.37 → 46.97. All
final controls matched work, trace and per-frame allocation.

**Decision.** Keep 059 active. Check spatial motion and voxel refresh across
launch and flight before pursuing another change to registration. Capture
scheduler activity alongside thread cycles for long stalls at 512.

**Verification.** Windows and Linux x64 each passed 10,207 Release and 10,068
ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 replay fixtures agreed across these four lanes. ARM64 remains a
hosted CI check. Captures under `artifacts/shot-530238a0/` include the baseline
and probes, `result/` for the reservation trial, `decision/` for final
measurements and `verified/` for coverage and replay.

<a id="spatial-motion-refresh"></a>

#### 2026-12-26 · Spatial motion and voxel refresh

**Baseline.** Run `volley-3d 1024 sync continuous` on Windows x64 Release with
`DOTNET_TieredCompilation=0` and `GRAVITAS_STRATEGY_FRAME_CSV=1`. Use `8c2974f7`
and its workflow pins. Before edits, three fresh processes gave median physics
times of 13.08, 12.82 and 11.27 ms on frames 27–29 and 12.23, 10.42 and 10.46 ms
on 91–93. Compare changes with alternating pairs below. Machine load varied
between runs.

**Where it went.** In a disposable build on CPU 4, bracket body motion and
partition preparation with thread cycle reads. Count sweep visits and dynamic
membership updates separately. On launch and flight, motion took 15.9–17.5
million cycles per tick and partition preparation 12.3–15.6 million. Each tick
visited 18,432 sweep voxels and read 34,688 candidate IDs. After filtering,
24,576 reached the bounds test. None passed until impact, when 1,024 passed.
Skipping the misses would lose query version updates recorded in replay.

The expanding footprint needed 24,576 dynamic membership checks. The all-awake
shortcut handled 18,432. When coverage shrank it handled 18,816 of 19,200.
Filtering and retiring cells took about 1.43 ms on contraction against 0.75 ms
on expansion. Probing the awake hash set directly cost more in the contraction
samples. A partition lookup cache, a per-partition search cursor and alternate
removal searches did not establish enough benefit to justify additional state or
special cases.

**Changes.** Reuse the validated linear displacement and length for spatial and
mixed dynamic searches on each CCD segment. Both dimensions use the segment
start directly at zero elapsed fraction and skip offset multiplication for unit
scale or zero offset. The registry delegates missing and out-of-range IDs to the
slot map. In 3D, pad the collider bounds once per run of equal cell edges.
Resolve every voxel's edge, preserve inclusive comparisons and repair surviving
memberships in tracer order.

**1,024 shots.** Run six alternating pairs of fresh processes pinned to CPU 4
with phase counters removed. In separate processes run the stock command for six
alternating pairs, then six with the starting order reversed. Sum physics within
each run before taking the median.

| Frames                             | CPU 4, million thread cycles |     Stock, ms | Stock over 10 ms |
| ---------------------------------- | ---------------------------: | ------------: | ---------------: |
| First launch (27)                  |                54.32 → 47.25 | 14.50 → 13.59 |          12 → 12 |
| Reuse (91)                         |                41.42 → 39.69 | 12.00 → 12.23 |          12 → 11 |
| Four flight ticks (28–29, 92–93)   |              169.72 → 159.64 | 49.91 → 48.53 |          47 → 46 |
| Both launches and all flight ticks |              265.31 → 245.63 | 74.85 → 74.52 |          71 → 69 |
| Both impacts (30, 94)              |              142.25 → 131.08 | 40.86 → 40.09 |          24 → 24 |

Launch and flight together used fewer cycles in all six pinned pairs. Stock
elapsed time fell in eight of twelve pairs, with flight improving in nine. The
two launches alone split six apiece. First launch scenario time fell from 25.23
to 24.40 ms, but one changed launch took 33.42 ms. The cycle savings did not
translate into a reliable launch time win. The six sampled state hashes matched
across pinned pairs. Stock trace stayed `ed423d3e9434db40a95740ba8d6e152a`.

**Sustained 512.** Run the [spatial adaptation](#spatial-first-launch) on CPU 4
for four alternating pairs of 32 cycles and four more with the starting order
reversed. Both sets reduced repeat medians and physics misses on launch, flight
and impact. Exclude the first cycle from the timing columns and count every
cycle for misses.

| Stage  | Median physics, ms |       p95, ms | Median million thread cycles |       Over 10 ms |
| ------ | -----------------: | ------------: | ---------------------------: | ---------------: |
| Launch |        7.89 → 7.09 | 10.97 → 10.68 |                24.43 → 23.44 |   38 → 18 of 256 |
| Flight |        7.59 → 6.77 | 11.26 → 10.38 |                24.11 → 23.20 |   84 → 40 of 512 |
| Impact |      11.32 → 10.85 | 14.90 → 14.45 |                35.41 → 34.67 | 202 → 180 of 256 |

Physics misses overall fell from 350 to 294. March misses rose from 11 to 37,
including 23 in a single changed run. Five changed scenario ticks in two
processes exceeded 31.25 ms against none on HEAD. The longest settling tick
spent 69.60 ms in physics for 10.88 million cycles. The longest impact took
44.08 ms and 50.02 million cycles. Repeat launch, flight and impact allocated
zero. Frame counters, allocations, ordered work and terminal state matched.

**Unpinned 512.** Repeat six alternating pairs, then six in reverse order,
without setting affinity. Across 384 cycles per build, median repeat physics
fell on launch (6.24 → 6.11 ms), flight (6.16 → 6.03) and impact (9.36 → 9.16).
Repeat flight p95 fell from 7.82 to 7.52 ms. Overall physics misses went from 71
to 60 in the first set and 25 to 34 in the second. The combined change from 96
to 94 is inconclusive.

Two adjacent changed flight ticks in one process took 35.53 and 36.29 ms for
25.12 and 27.67 million cycles. In the reversed set only HEAD exceeded the frame
budget, taking 40.50 ms of physics for 39.58 million cycles on impact. Both
builds can stall. Cycle counts alone do not identify the cause. Frame work,
allocations and final state matched throughout.

**Controls.** Four stock spatial 512-shot pairs gave 6.86 → 6.90 ms of first
launch physics, 7.67 → 8.06 on reuse and 10.85 → 10.68 on repeat impact. Physics
misses increased from seven to ten. The launch direction differs from the
sustained comparison. In three pairs each, median summed physics took 49.79 →
48.27 ms for `volley-2d 512 sync continuous`, 243.72 → 239.19 for
`melee-3d 256 shared sync` and 154.99 → 156.16 for `arena-3d 128 objective`.
Treat small differences as inconclusive. Each comparison matched trace, frame
work and allocation.

**Next.** Keep 059 active. Isolate the contribution of projected circle query
bookkeeping to spatial partition refresh. A changed membership updates the count
for its collider ID, even when other voxels still contain that ID. Measure
additions and departures separately, preserving first and last membership,
direct role edits, awake repair and query visibility. Capture scheduler activity
around the 512-shot stalls.

**Verification.** A disposable build that kept the first grid's padding dropped
the entire coarse side of the new seam test. With the change, Windows and Linux
x64 each passed 10,211 Release and 10,072 ReleaseLean tests with full reported
line, branch and executable method coverage. All 14 replay fixtures matched
across the four lanes. ARM64 remains a hosted CI check. See
`artifacts/air-8c2974f7/` for baseline and probes, and `result/` for paired
comparisons, coverage logs and replay.

<a id="projected-membership-refresh"></a>

#### 2026-12-27 · Projected circle membership during spatial refresh

**Baseline.** On Windows x64 Release, run `volley-3d 1024 sync continuous` with
`DOTNET_TieredCompilation=0` and `GRAVITAS_STRATEGY_FRAME_CSV=1`. Use `664af58c`
and the dependency revisions in its workflow. Before edits, three fresh
processes gave median first launch of 22.66 ms including 13.41 ms of physics.
The two flight ticks took 11.58 and 11.00 ms of physics. Reuse took 15.25 ms
including 11.11 ms of physics.

**Where it went.** Count successful role changes, transitions through zero and
calls to publish projected bounds separately in the launch command and fixed
step. In the step, expanding footprints added 6,144 memberships and removed 384.
Contraction reversed those counts. None of those 6,528 edits crossed zero.
Timing the calls in the baseline probe gave about 0.16 ms total for the count
changes and 0.22–0.24 ms for the 1,568 bounds updates. Both include timer
overhead. The volley never called the projected circle query itself, so use the
separate public host below to check the query cost.

**What changed.** Each launch adds 12,288 memberships for 1,024 projectiles.
Bounds publications fell from 2,048 to 1,024 during registration. Retirement
still removes 12,288 memberships and 1,024 candidates. The first role already
publishes the collider's bounds. Checking for an existing or pending entry
before refresh lets us skip a duplicate publication, while still updating the
pose if the last geometric membership disappears. A direct role can remain
elsewhere or come back before the next query.

The 3D collision service updates an existing count in one dictionary lookup.
Dense collider IDs often occupy the matching slot. Verify the stored key and
occupancy every time, and use ordinary probing on a miss. First and last
memberships still go through the collection's insert and remove operations. No
retained slot cache, additional per-ID storage or deferred counting. The change
applies to 3D projected circles. Pure 2D and mixed query services do not own
this index.

**Query control.** Use a disposable external Release host with 200 bodyless
spheres of radius 0.25 on a unit lattice. A separate sphere above the grid has
only the roles added directly by the host. Alternate eight fresh pairs. Warm the
timer and each operation, take seven samples per process, then compare the
medians. All measured operations allocated zero on both builds and returned
matching results.

| Operation                                                               | Calls per sample |       Median µs | Faster pairs |
| ----------------------------------------------------------------------- | ---------------: | --------------: | -----------: |
| Add one ID as kinematic in 12 voxels, then remove it from all 12        |           25,000 |   0.545 → 0.406 |          8/8 |
| Add one role, query, remove it, query again                             |            5,000 |   3.025 → 3.077 |          4/8 |
| Add then remove one role before querying                                |            5,000 |   1.450 → 1.465 |          5/8 |
| Move all 200 spheres by alternating half-unit X offsets, step and query |               96 | 573.70 → 558.65 |          7/8 |

Use `OverlapCircleAll` at (0, 20, 0) with radius 0.25 after each indicated
change. `Simulate` and `LateSimulate` precede the last row's query. The 12-voxel
edit used 25.6% fewer cycles. The moving step used 2.7% fewer cycles and
improved in all eight cycle comparisons. Single-voxel differences are
inconclusive. In exploration the single-probe version without the validated slot
check saved about 18% of edit cycles against 25% with it.

**Stock 1,024.** Alternate eight fresh process pairs, then another eight
starting in reverse order. Sum each run before taking medians. Across frames
27–31 and 91–95, scenario time fell from 140.53 to 137.84 ms in aggregate and
improved in 11 of 16 pairs. Omitting the first two reverse pairs that could
overlap the end of another project's tests gave 139.54 → 137.44 ms and ten wins
in fourteen. The trace stayed `ed423d3e9434db40a95740ba8d6e152a`.

| Physics, ms       |   First eight | Reversed eight |      Combined | Faster pairs |
| ----------------- | ------------: | -------------: | ------------: | -----------: |
| Both launches     | 25.75 → 24.97 |  24.64 → 24.12 | 25.50 → 24.43 |        11/16 |
| Four flight ticks | 45.48 → 46.12 |  45.17 → 43.25 | 45.29 → 44.81 |        10/16 |
| Both impacts      | 38.58 → 40.41 |  38.79 → 37.22 | 38.70 → 39.15 |         7/16 |

Total physics across the ten ticks took 115.00 → 114.62 ms. The non-physics
portion of both retirement frames fell from 9.33 to 8.57 ms. Flight and impact
changed direction between batches. The clearest savings are in the membership
operation itself.

**CPU 4.** Other benchmark work overlapped part of the initial six-pair batch
and the first sustained attempt. Use eight fresh pairs for the 1,024-shot
comparison and restart the sustained set. Across the ten ticks median thread
cycles were nearly flat at 440.23 → 440.42 million. First launch rose from 75.25
to 78.25 million, including a longer command collection pause (2.33 → 2.60 ms).
Reuse fell from 51.67 to 49.95 million. All six sampled state hashes matched.
The first launch still allocated 10,335,440 B with 1,999,984 B inside physics.
Reuse allocated zero.

**Sustained 512.** In four CPU 4 pairs of 32 cycles of the
[spatial adaptation](#spatial-first-launch), repeat launch physics was 6.00 →
6.00 ms, flight 5.89 → 5.82 ms and impact 8.86 → 8.79 ms. The repeat flight p95
fell from 8.16 to 7.24 ms. Physics misses across all ticks increased from 20 to
26, including 17 → 20 of 128 impacts. No scenario tick exceeded 31.25 ms. Repeat
launch, flight and impact allocated zero. Frame counters, allocations, ordered
work and terminal state matched.

Four more pairs starting in reverse order ran under a different load. Physics
misses fell from 155 to 111. The two batches combined gave repeat physics
medians of 6.33 → 6.21 ms on launch, 6.29 → 6.14 ms in flight and 9.69 → 9.30 ms
on impact. One baseline flight tick exceeded 31.25 ms. Miss counts varied
substantially with the run window, so these timings do not establish a new
capacity limit.

**Controls.** Four stock 512-shot spatial pairs gave first launch physics of
6.39 → 6.48 ms, reuse 6.18 → 5.82 and repeat impact 8.57 → 9.14. Three pairs
each gave median physics totals of 47.25 → 46.11 ms for
`volley-2d 512 sync continuous`, 134.29 → 129.04 ms for `arena-3d 128 objective`
and 198.95 → 204.75 ms for `melee-3d 256 shared sync`. All matched frame work,
allocation and trace.

**Melee check.** Six additional stock pairs starting in reverse order gave
227.71 → 239.53 ms of summed physics and six → ten physics misses. The change
ran slower in eight of nine stock pairs across both sets. In twelve additional
pairs, bracket each measured physics step with thread cycle reads. Summed
physics time was 229.07 → 226.00 ms, with five faster pairs. Median work was
775.09 → 778.69 million cycles, with four faster pairs. All frame work, traces
and per-frame bytes matched. The size and cause of the timing difference remain
uncertain. Retain this control and separate partition work from contact solving
in the next comparison.

**Next.** Keep 059 active. Isolate the remaining voxel departure cost during
flight and retirement. Compare looking up the previous voxel by its full world
identity, removing its sorted role ID and retiring its awake membership.
Preserve the no-error path for retired grids and check direct removal, missing
IDs and generation reuse. Capture scheduler activity alongside cycles if long
512-shot stalls recur.

**Verification.** In a disposable build, bypassing the stored key check made all
three projected circle queries miss the target in the new collision test. With
the check, Windows and Linux x64 each passed 10,212 Release and 10,073
ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 replay fixtures agreed across the four lanes. ARM64 remains a
hosted CI check. Captures under `artifacts/proj-664af58c/` include the baseline,
operation counts and public host runs. See `result/` for the paired comparisons,
coverage logs and replay.

<a id="spatial-voxel-departures"></a>

#### 2026-12-27 · Spatial voxel lookup and membership removal

**Baseline.** Start from `c49164a3` and its workflow dependency revisions. Use
Windows x64 Release with `DOTNET_TieredCompilation=0` and
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Before edits, three fresh processes running
`volley-3d 1024 sync continuous` gave 13.73 and 13.14 ms of physics on the first
flight ticks. First retirement took 9.99 ms including 2.89 ms of physics. The
`melee-3d 256 shared sync` control gave 238.96 ms of summed physics. Rerun HEAD
alongside each candidate to account for machine load.

**Where to look.** Each contraction in flight and at impact removed 6,144
memberships. The host retired 12,288 more before the next physics step. All were
in fully awake partitions. First retirement always removed the lowest dynamic
ID. Only 102 of 12,288 repeat removals took the lowest ID. Melee removed 192
memberships on frame 17, including 66 from the front.

**Separate trials.** In four alternating rounds on logical CPU 4, the two
retirement commands cost a median 27.58 million thread cycles. Probing the grid
slot once gave 25.83 million. Checking the ends of the sorted list before an
integer binary search gave 25.34 million. Together they took 25.24 million. The
four contracting steps spent 43.96 → 41.62 million cycles in partition
preparation. The corresponding expansion total rose from 47.21 to 50.68 million.
These probes include instrumentation.

**Awake IDs.** Members from different rows can share low bits, starting their
searches in the same bucket. Tracking only sleepers with reserved storage added
685,744 scenario bytes to the volley. A standard `HashSet<int>` saved 329,688
but added 62,160 physics bytes on melee frame 17. Keep the existing set and
change only how awake IDs pick a bucket. Multiply by the 32-bit golden-ratio
constant and rotate right by 12 to move higher bits into the bucket index.
Equality remains exact and the sorted list still determines collision order. The
grid lookup still requires a live world, both generation tokens, an existing
voxel and its attached partition. Mixed worlds also use this 3D path. The planar
and cross-dimensional partition implementations are unchanged.

**Probe counts.** In disposable builds count slots visited by awake-set
insertion and removal, including a search past deleted entries. The final
rotation cut average probes per first launch insert from 4.97 to 1.74. Removals
on contraction and retirement fell from 1.74 to 1.00–1.01. The 384 inserts on
repeat flight contraction went from 4.41 to 5.40. At melee frame 17 the mean
insertion fell from 4.32 to 2.26 and the maximum rose from 6 to 12. An earlier
version folding the two product halves averaged 2.11 for first launch inserts
and 1.12 for first retirement removals.

**Public partition control.** In four process pairs, repeatedly add 128 dynamic
IDs to an attached partition and remove them in ascending, descending or
shuffled order. With consecutive IDs the median cycles per add and removal fell
from 328 to 269, 323 to 258 and 412 to 373 respectively. With stride 128 they
fell from 2,588 to 2,154, 2,221 to 1,824 and 2,744 to 2,392. Awake inspection
alone cost 15.6 → 16.4 cycles for consecutive IDs and 118.5 → 16.4 for strided
IDs. All warm batches allocated zero bytes.

**1,024 shots.** Alternate the order of HEAD and the final build across eight
fresh process pairs. In a separate eight pairs on logical CPU 4, bracket host
commands and physics with thread cycle reads. Use the existing instrumented
driver with the benchmarked runtime and matching GridForge, SwiftCollections and
FixedMathSharp binaries. Both sides retain the driver's Chronicler and recording
adapter binaries from the same sources. Median sums in millions of cycles are
per process. Lower counts are better.

| Work across both volleys   |   HEAD |  Final | Fewer cycles |
| -------------------------- | -----: | -----: | -----------: |
| Launch commands            |  46.69 |  47.03 |          4/8 |
| Flight physics, four steps | 145.41 | 141.78 |          7/8 |
| Impact physics, two steps  | 122.27 | 121.98 |          3/8 |
| Retirement commands        |  27.50 |  24.70 |          8/8 |
| Retirement physics         |  16.52 |  16.82 |          2/8 |
| All ten commands and steps | 437.93 | 428.80 |          7/8 |

The stock runs gave 12.21 → 11.55 ms for both retirement ticks, lower in seven
pairs. The four flight steps took 39.85 → 40.18 ms of physics, lower in four.
The cycle improvement was concentrated in first flight (75.10 → 69.99 million).
Repeat flight went from 70.77 to 72.88 million. All ten ticks took 122.11 →
121.63 ms of scenario time. Over the full workload, physics exceeded 10 ms on 42
→ 47 ticks. Neither build exceeded 31.25 ms. The stock live heap after both
volleys was 16,335,216 → 16,335,320 bytes. Collection counts and measured
per-frame allocations matched, with zero bytes on the five repeat ticks. All six
replay samples agreed.

**512 shots.** Four stock pairs gave repeat impact physics of 9.18 → 8.62 ms.
Both repeat flight steps were slower by median. In four pairs of the
[32-cycle spatial driver](#spatial-first-launch), 8,192 ticks per build, repeat
physics medians were 5.75 → 5.66 ms at launch, 5.64 → 5.59 in flight and 8.50 →
8.54 at impact. The 10 ms miss count was 13 → 15. Neither build exceeded the
full tick ceiling. Work, terminal state and per-frame allocation matched, with
zero repeat launch, flight and impact allocations.

**Isolating the flight result.** In six more alternating pairs per size, read
thread cycles around partition preparation. Median sums in millions exclude
command time and include the cost of the probes.

| Partition preparation                     | 512 HEAD → final | 1,024 HEAD → final |
| ----------------------------------------- | ---------------: | -----------------: |
| First flight, both steps                  |    10.34 → 10.67 |      20.92 → 20.43 |
| Repeat flight, both steps                 |    10.87 → 10.49 |      21.23 → 19.33 |
| Contracting flight steps                  |    10.86 → 10.19 |      21.91 → 20.08 |
| Expanding flight steps                    |    10.35 → 10.95 |      21.29 → 20.26 |
| Both impacts                              |    11.29 → 10.40 |      21.71 → 20.82 |
| All eight launch, flight and impact steps |    43.65 → 42.96 |      90.90 → 87.14 |

The eight-step total fell in five of six pairs at 512 and all six at 1,024. At
512, the expansion total rose in five pairs even though mean insertion probes
fell from 2.64 to 1.44 on first flight and 3.69 to 2.01 on repeat. Fewer hash
probes alone cannot predict the complete refresh cost.

**512-shot recheck.** During a ten-round comparison another build interrupted
rounds 1–4. Report the six complete rounds after the machine cleared separately.
Expansion took 9.63 million cycles on HEAD, 9.80 in the earlier lookup and
sorted-removal prototype and 9.66 in the final build. The final build was slower
on expansion in four of those six rounds. Across the eight preparation steps it
took 39.86 → 38.73 million cycles and both retirement commands took 9.07 → 7.78
million, each lower in five rounds. Across the two quiet sets the expansion
medians vary with load. Keep watching this slice separately from the improvement
in contraction.

**Melee and other controls.** Eight stock melee pairs gave 199.58 → 201.14 ms of
summed physics, faster in three pairs, with eight misses each. Ten more pairs
metering only the physics step gave 718.04 → 720.15 million cycles, lower in
four. In six pairs with finer instrumentation, partition preparation went from
70.23 to 69.12 million cycles, distribution from 281.03 to 280.52 and response
through cleanup from 243.35 to 246.51. The late step through partition refresh
took 718.23 → 718.55 million cycles. These measurements do not resolve a
consistent whole-melee gain or loss. Three stock pairs each of
`arena-3d 128 objective` and `volley-2d 512 sync continuous` gave summed physics
of 127.65 → 128.99 and 46.32 → 46.43 ms. All controls matched frame work, bytes
and traces.

**Next.** Keep 059 active. At 512 shots the repeat impact spent 11.99 million
cycles in `BeginLateSimulateBodies`, up from 6.49 on the preceding flight tick.
Separate motion integration, CCD candidate collection and exact sweeps on those
same ticks before tuning. Keep the expansion and melee controls. The timing
spread and remaining impact misses preclude raising the capacity estimate.

**Verification.** Disabling both generation checks in a disposable build failed
the replacement-grid and foreign-world tests. All 97 focused tests passed with
the checks. Windows and Linux x64 each passed 10,216 Release and 10,077
ReleaseLean tests with full reported line, branch and executable method
coverage. All 14 fixtures matched across the four lanes. ARM64 remains a hosted
CI check. Captures under `artifacts/exit-c49164a3/` include the HEAD runs, slot
counters, flight and melee breakdowns and public partition controls. See
`result/` for the stock, cycle, sustained, coverage and replay comparisons.

<a id="spatial-ccd-lookup"></a>

#### 2026-12-27 · Body motion and CCD at 512 shots

**Baseline.** Use `e7863738` and its four workflow pins, Windows x64 Release,
`DOTNET_TieredCompilation=0` and `GRAVITAS_STRATEGY_FRAME_CSV=1`. Before edits,
three fresh processes running `volley-3d 512 sync continuous` gave median
physics times of 5.08, 5.66 and 8.72 ms at frames 28–30 and 5.38, 5.32 and 8.27
ms at 92–94. Each impact had 384 hits and 128 misses.

**Where time goes.** In four separate baseline processes, time each method with
`Stopwatch.GetTimestamp` and sum by frame. These median milliseconds include
nested calls and timer overhead. Compare each row across ticks.

| Work per tick                         | Flight 29 | Impact 30 | Flight 93 | Impact 94 |
| ------------------------------------- | --------: | --------: | --------: | --------: |
| Body late simulation, 800 calls       |     2.071 |     3.568 |     2.051 |     3.782 |
| Rotational CCD, 768 calls             |     0.330 |     0.424 |     0.298 |     0.517 |
| Translational motion, 768 calls       |     1.441 |     2.863 |     1.456 |     2.921 |
| First hit search, 512 calls           |     1.353 |     2.358 |     1.365 |     2.412 |
| Static sweep collection, 512 calls    |     1.020 |     1.459 |     1.027 |     1.484 |
| Dynamic search, 512 calls             |     0.123 |     0.613 |     0.123 |     0.622 |
| Relative tests, 0 then 128            |         0 |     0.413 |         0 |     0.418 |
| Dynamic response attempts, 0 then 384 |         0 |     0.206 |         0 |     0.199 |

**Candidate order.** Flight and impact each run 1,024 spatial candidate queries.
During impact, successive searches sort newly changed trajectories into the same
range. Queries read sorted bounds and IDs. Only an update or removal of an
existing ID needs its current slot. Keep keys live, remember the earliest shift
and repair through the sorted prefix on the first such mutation. Appends already
have valid slots. Clearing the index discards pending work. This also applies to
spatial bounds in Mixed mode. Pure planar queries use their own index.

**Deferred work.** Count reverse lookup writes from sorting and repair through
the next retirement command. At 512 shots the two impacts went from 4,064 and
4,320 writes to zero, with 128 at each retirement. At 1,024 shots the counts
went from 16,064 and 17,088 to 256 at each retirement. At 512 shots, four runs
with fewer timers put candidate queries at 289 → 242 µs on frame 30 and 283 →
242 µs on frame 94 in the prototype. Reusing results across dirty searches added
no consistent gain. Reject the combined sweep and stopped-trajectory shortcut.
It preserved the workload trace but changed both impact replay hashes, and
skipping kinematic sweep hits would change query diagnostics.

**Index control.** In a disposable driver, reserve the index and results for 128
or 256 point bounds at integer X equal to ID. Insert IDs in order
`(73 * i) % count`, query each new point and remove all IDs in ascending order.
Use four alternating process pairs on logical CPU 4, each with two warm and five
measured batches of 256 passes. Taking the median of process medians, thread
cycles per pass fell from 182k to 77k at 128 and 615k to 199k at 256. Reverse
insertion saved 69% and 77%. Ordered insertion, one bulk query and updating each
ID immediately after its query all stayed within 2%. Results matched with zero
measured allocations.

**Complete steps.** Alternate HEAD and candidate in eight fresh process pairs.
Sum ticks within each run before taking medians. On the stock 512-shot driver,
flight physics across 28–29 and 92–93 took 21.52 → 21.46 ms. The two impacts
took 16.80 → 16.22 ms, lower in five pairs. Repeat impact alone took 8.28 → 8.11
ms, lower in seven. Retirement outside physics took 2.44 → 2.47 ms. All ten
ticks from launch through retirement took 63.13 → 62.76 ms, lower in five.
Neither build missed either budget here.

In eight separate pairs with the [thread cycle driver](#spatial-first-launch) on
CPU 4, impact physics took 57.67 → 57.40 million cycles and both retirement
commands took 8.67 → 8.26 million. The ten ticks took 226.90 → 221.13 million,
lower in four pairs. All six replay hashes including solver caches matched. The
reduction in slot repairs is consistent. Whole-step timings vary.

**Sustained 512.** Four pairs of the same
[spatial adaptation](#spatial-first-launch) ran 32 cycles each after a 31-frame
rehearsal. Across 124 repeat impacts per build, median physics took 8.184 →
8.053 ms and 29.31 → 28.96 million cycles. Two impacts on HEAD and one on the
candidate exceeded 10 ms. Both builds missed the 31.25 ms ceiling once outside
the volley. A march tick on HEAD took 177.28 ms with 8.07 million physics
cycles. A settling tick on the candidate took 47.98 ms with 10.14 million.
Neither allocated. Capture scheduling before assigning either stall to
simulation. Work and terminal hashes matched and repeat launches, flights and
impacts allocated zero bytes.

**Expansion.** Four stock pairs of `volley-3d 1024 sync continuous` gave 15.20 →
15.63 ms at repeat impact, higher in all four. Both impacts together took 31.14
→ 31.34 ms. Both builds had 13 physics misses.

Eight more alternating stock pairs gave 16.68 → 16.23 ms on first impact and
15.72 → 15.42 ms on repeat, lower in four and six pairs respectively. Both
impacts together took 32.53 → 31.71 ms, lower in seven. The ten ticks took
115.64 → 114.22 ms. Keep the 39.97 ms repeat tick on HEAD in pair eight. The
median paired repeat physics difference was only −0.07 ms.

In eight more pairs on CPU 4, repeat impact took 55.52 → 56.13 million cycles,
lower in four. Both impacts together took 114.37 → 117.33 million, also lower in
four. The mean difference across both impacts was +5.43 million cycles when the
candidate ran first and −1.49 million when it ran second. The ten ticks took
412.50 → 417.03 million. All six replay hashes matched. These series do not
establish a consistent change at 1,024. Every impact exceeded 10 ms.

**Controls.** Four stock pairs of `melee-3d 256 shared sync` gave summed physics
of 192.10 → 192.11 ms. Six pairs metering only the physics steps gave 680.04 →
674.62 million cycles, lower in four. Three pairs each of
`arena-3d 128 objective` and `volley-2d 512 sync continuous` gave summed physics
of 134.68 → 125.58 and 45.21 → 44.33 ms. Frame work, allocations and traces
matched throughout. These controls do not establish a general speedup.

**Memory.** First impact still allocated 1,352,688 bytes at 512 shots and
2,513,136 at 1,024. Repeat volley frames remained allocation-free. The final
live heap reading at 512 was usually 64 bytes higher in stock runs and varied in
12,288-byte steps across processes. To isolate construction, measure 512
update-capable indexes at capacity 16 and 128 owned worlds after warmup with
`GC.GetAllocatedBytesForCurrentThread`. Both builds allocated 1,392 bytes per
index and 323,120 per world.

**Next.** Keep 059 active and retain the current capacity estimate. The 512
static sweeps took about a millisecond even in flight, when none called
`TryBuildSweepHit`. Separate voxel collection, role-list visits and bounds
rejection on the same ticks. Preserve diagnostics, moving-target selection and
the melee and expansion controls.

**Verification.** Both new tests failed when a disposable mutation kept only the
most recent shift. All 1,047 focused tests passed with the earliest shift. A
separate reference model checked 100,000 operations including 25,003 ordered
queries. Windows and Linux x64 each passed 10,218 Release and 10,079 ReleaseLean
tests with full reported line, branch and executable method coverage. All 14
fixtures matched across the four lanes. ARM64 remains a hosted CI check. See
`artifacts/fly-e7863738/` for the baseline, timers, write counts and controls
and `result/` within it for paired timings, coverage and replay captures.

<a id="spatial-static-sweep-collection"></a>

#### 2026-12-27 · Spatial static sweep collection

**Baseline.** Use `3b0544e8` and its four workflow pins on Windows x64 Release
with `DOTNET_TieredCompilation=0` and `GRAVITAS_STRATEGY_FRAME_CSV=1`. A
concurrent test overlapped the initial series. Before editing, rerun three fresh
processes per workload with load checks. At `volley-3d 512 sync continuous`
median physics took 5.05, 5.19 and 7.91 ms on frames 28–30 and 5.89, 5.52 and
8.32 ms on 92–94. At 1,024 shots the two impacts took 15.78 and 14.68 ms.

**What repeats.** Each 512-shot flight and impact tick runs 512 static sphere
sweeps. Both builds make 9,216 voxel visits and check 18,432 kinematic and
static role lists including empty ones. The lists contain 53,760 IDs on frame 28
and 101,376 on 29 and 30. Skipping repeated lists leaves 2,528 lists and 17,344
ID visits per tick. Filtering and visit stamps leave 12,288 candidates. None
pass bounds in flight. At impact, 512 reach exact testing, including kinematic
targets that still need a relative test for CCD. Frames 92–94 repeat these
counts.

**Cost.** Inspect the Release JIT output with
`DOTNET_JitDisasm=*TraceSweepForAllHits*`. On this machine, the old list visitor
reserved 1,080 stack bytes and cleared an 864-byte region in a loop before
checking for a missing list. The revised collider loop reserves 56 bytes. Only
the hit helper contains the large clearing loop. Keep the last sorted span for
each role local to this traversal. Inline the small list check, send only new
lists to the collider loop and keep the large hit temporary in a separate
function reached only after bounds admission. Candidate counts, moving targets,
hit order and diagnostics retain their existing rules. Public and batched
all-hit sphere sweeps share the change. Bounded queries, planar queries and
GridForge ownership stay unchanged.

**Alternatives.** Extending the overlap check by walking sorted IDs did little
for total collection time. Forcing candidate filters inline also gave mixed
results. Isolate the list and hit work in a disposable public `SweepSphereAll`
driver on CPU 4. Use 128 columns from the volley range, 8 × 4 × 8 cells, a floor
and a sphere of radius 1/32 moving from Z 44 to 48 or 48 to 52. In four
alternating process pairs the flight query took 6,826 thread cycles on HEAD,
4,325 with a separate list check and span hints, 4,324 separating only hit
construction and 3,979 combining the two. The corresponding impact measurements
were 9,001, 6,680, 6,635 and 6,365 cycles. Use the median of process medians
over seven batches of 4,096 queries after 100 warmups.

**Public confirmation.** In six fresh pairs with the retained code, flight fell
from 6,849 to 4,109 cycles per query and impact from 9,147 to 6,701. Both
improved in every pair. Long cross-range, empty and floor controls also improved
in all six. With default .NET tiering, four short pairs gave 26,217 → 23,516
cycles in flight and 40,408 → 37,676 at impact. These batches include JIT warmup
effects. They do not predict a long-running host's tiered throughput. Hit counts
matched and measured loops allocated zero bytes.

**Collection timing.** Four alternating pairs with nested timers gave the
following median milliseconds. Compare each row separately. The timers log
variable-length text inside the step, so use the uninstrumented pairs for
allocations. The gain is in handling role lists before the ID loop. The loop
itself took slightly longer in flight. Voxel coverage and exact hit work changed
little.

| Work                   |     Flight 29 |     Impact 30 |     Flight 93 |     Impact 94 |
| ---------------------- | ------------: | ------------: | ------------: | ------------: |
| Static collection      | 1.110 → 0.929 | 1.524 → 1.378 | 1.102 → 0.958 | 1.647 → 1.396 |
| GridForge coverage     | 0.226 → 0.224 | 0.235 → 0.243 | 0.227 → 0.230 | 0.251 → 0.239 |
| ID loop including hits | 0.303 → 0.315 | 0.689 → 0.720 | 0.298 → 0.320 | 0.737 → 0.727 |
| Exact hit construction |             0 | 0.307 → 0.307 |             0 | 0.316 → 0.310 |

**Full 512-shot workload.** Alternate eight fresh HEAD and candidate process
pairs. Sum frames before taking medians. In the stock driver, launch physics
(frames 27 and 91) took 11.38 → 10.77 ms. Flight (28–29 and 92–93) took 20.88 →
19.96 ms, lower in seven pairs. Impacts together took 16.51 → 15.67 ms, lower in
six. First impact took 7.92 → 7.61 ms and repeat took 8.50 → 7.65 ms. Including
commands and both retirement ticks, the ten ticks took 61.86 → 58.99 ms, lower
in seven. Only frame 33 on HEAD exceeded 10 ms. No full tick exceeded 31.25 ms.

Eight separate [CPU 4 pairs](#spatial-first-launch) gave 77.29 → 71.64 million
thread cycles for flight physics and 59.20 → 55.03 million for both impacts. The
ten ticks took 225.93 → 210.69 million, lower in all eight. All six replay
hashes including solver caches matched.

**Sustained 512.** Run four pairs of the
[spatial adaptation](#spatial-first-launch) on CPU 4 with 32 cycles and 31
rehearsal frames. Across 124 repeat volleys per build the median flight step
took 5.293 → 4.899 ms and repeat impact 8.019 → 7.615 ms. Repeat impact took
28.82 → 27.24 million thread cycles. HEAD missed 10 ms on one flight and two
impacts. The candidate missed none during volleys and peaked at 9.51 ms on
repeat impact. Seven other misses on HEAD and one on the candidate occurred
during march or quiet steps. Those stalls need scheduling evidence. Neither
build exceeded 31.25 ms. Work and terminal hashes matched. Repeat launch, flight
and impact allocated zero bytes.

**Expansion.** In four stock pairs of `volley-3d 1024 sync continuous`, flight
physics fell from 37.69 to 33.65 ms across four ticks. First impact took 16.81 →
15.46 ms and repeat took 15.25 → 14.26 ms. All three measurements fell in every
pair. The ten ticks took 115.63 → 106.39 ms. Physics misses fell from 15 to 12.
First launch and both impacts still exceeded 10 ms every time. No full tick
exceeded 31.25 ms.

In four separate CPU 4 pairs, flight took 122.89 → 113.18 million cycles and the
two impacts took 106.09 → 99.57 million. Retirement ticks including commands
rose from 36.13 to 37.80 million, higher in three pairs. Stock retirement time
was 10.99 → 10.70 ms. The ten ticks took 377.23 → 361.86 million cycles, lower
in all four. All six replay hashes matched.

**Controls.** Four stock pairs of `melee-3d 256 shared sync` gave summed physics
of 190.54 → 193.34 ms. Frame 17 rose in all four from a median 12.12 to 12.54
ms. In eight more pairs metering only the physics steps, the sum was 670.00 →
670.37 million cycles, lower in six. Frame 17 took 11.58 → 11.70 ms, lower in
three. Melee uses circle overlaps. These results do not establish a consistent
whole-workload change. Three pairs each of `arena-3d 128 objective` and
`volley-2d 512 sync continuous` took 123.15 → 122.54 and 43.64 → 43.91 ms of
summed physics. Frame work, bytes and traces matched in the stock comparisons.

**Verification.** In a disposable build, treating equal list lengths as
identical membership lost one of the four hits in
`SweepSphereAll_ShouldVisitChangedRolesAcrossRepeatedVoxelLists`. The retained
code passed all 2,040 focused tests. Windows and Linux x64 each passed 10,218
Release and 10,079 ReleaseLean tests with full reported line, branch and
executable method coverage. All 14 replay fixtures matched across these lanes.
ARM64 remains a hosted CI check. See `artifacts/trace-3b0544e8/` for the clean
baseline (`free*`), query driver, JIT listings and individual trials. See
`result/` within it for final pairs, phase timings, coverage and replay.

<a id="spatial-impact-profile"></a>

#### 2026-12-27 · Spatial impact at 512 and 1,024 shots

**Baseline.** Start with Gravitas `4c7b67fb` and the four workflow revisions,
built from clean archives with `UseLocalLsfStack=true`. Use Windows x64
(i7-9700K, .NET 10, Release), tiering off and frame CSV. In three stock
processes per size, `volley-3d 512 sync continuous` took 7.81 and 8.76 ms of
physics on frames 30 and 94. At 1,024 shots the medians were 15.53 and 15.08 ms.
The same 256 actors march behind both volleys.

**Where the tick goes.** Five alternating processes per size on CPU 4. Read
thread cycles at phase boundaries in the
[spatial driver](#spatial-first-launch). Each entry is a median in millions of
cycles. The complete physics measurement includes the probe output. Rows have
independent medians.

| Work                                | 512 first | 1,024 first | 512 repeat | 1,024 repeat |
| ----------------------------------- | --------: | ----------: | ---------: | -----------: |
| Commands                            |      0.12 |        0.13 |       0.12 |         0.14 |
| Simulate                            |     0.003 |       0.004 |      0.004 |        0.004 |
| Preparation including CCD           |      1.79 |        3.22 |       1.94 |         3.31 |
| Body motion including sweeps        |     10.68 |       22.92 |      10.72 |        22.93 |
| Handoffs                            |     0.003 |       0.003 |      0.003 |        0.003 |
| Collision partitions                |      5.23 |        9.29 |       5.17 |         9.75 |
| Discrete distribution and detection |      7.14 |       11.67 |       5.17 |         9.14 |
| Response and scratch cleanup        |      3.78 |        5.34 |       3.28 |         5.68 |
| Retire retained partitions          |     0.008 |       0.008 |      0.008 |        0.010 |
| Active pairs                        |      0.56 |        0.71 |       0.34 |         0.75 |
| Sleep                               |      0.09 |        0.16 |       0.07 |         0.17 |
| Publication through query refresh   |      1.28 |        1.38 |       1.25 |         1.36 |
| Complete physics                    |     31.23 |       54.83 |      27.91 |        53.81 |

**Shot spacing.** In 128 lanes the outer shots move from 3/32 to 7/32 off
center. Relative tests against moving boxes rise from 128 to 384. At 512 shots
all 128 hit. At 1,024 shots 256 hit, with 128 extra checks against neighboring
lanes. Sphere admission rejected 32 neighbors and exact sweeps rejected 96.
Total hits were 384 → 768.

Four runs per size with nested timers put repeat static collection at 1.24 →
2.56 ms and moving-target search at 0.58 → 1.49 ms, including 0.42 → 1.07 ms in
relative tests. Body motion accounts for 43% of repeat physics cycles at 1,024.
Skipping moving boxes in the static query would change the hit count recorded
for replay.

**Decision.** Pass the existing readonly `SolverContact3D` by `in` through
private response helpers. The solver still constructs each row locally and owns
warm starts, correction, friction and rejection. Planar and Mixed keep their own
row types. No API, state, dependencies or host settings change.

With `DOTNET_JitDisasm=*:CalculateImpulse`, the three-argument solver lost nine
`rep movsq` sites copying 240 bytes each. The paths taken depend on the contact.
Stack reservation fell from 3,288 to 1,928 bytes on Windows and 2,744 to 1,480
on Linux x64 under WSL. These figures depend on JIT code generation.

**Screening.** In four alternating pairs, nested timers around 1,024 calls to
`CalculateImpulse` gave 1.52 → 1.29 ms at first impact and 1.49 → 1.31 ms at
repeat. In the earlier six-pair screen, the sum of both impact steps rose from
104.91 to 109.73 million cycles, lower in only two pairs. Neither separating
rotational admission nor changing the unfrozen-axis check gave a consistent
whole-step gain. Omit those changes and the mixed selection and snapshot
experiments.

**Prepared pairs.** Reuse `CollisionResponseBenchmarks` in a disposable CPU 4
driver. Set 64 fresh pairs, default materials and four solver iterations. Time
only `CalculateImpulseForPreparedPairs`. Take the median of 25 batches after
five warmups, then the median across eight processes per build with reversed run
order on alternate rounds. The table shows thread cycles per pair. Exclude the
pilot that overlapped other tests.

| Case                |    HEAD | Candidate | Lower runs |
| ------------------- | ------: | --------: | ---------: |
| SingleContact       |  20,036 |    19,308 |        7/8 |
| GroupSingle         |  10,561 |     9,953 |        6/8 |
| GroupIndependent    |  68,445 |    64,476 |        8/8 |
| FaceManifold        | 217,586 |   212,130 |        8/8 |
| RestingFaceManifold | 349,127 |   343,763 |        7/8 |

The measured loops allocated zero bytes. Passing the normal impulse result by
reference as well gave 19,271 cycles for SingleContact and 62,958 for
GroupIndependent. The contact-only build always ran in the middle of this
three-way comparison. Keep the simpler change until a direct comparison
establishes the additional gain in a full step.

**Response in context.** In six alternating pairs at 1,024 shots, the response
phase fell from 5.94 → 5.59 million cycles on first impact and 5.24 → 4.87
million on repeat, lower in five pairs each. The two impacts summed to 11.53 →
10.63 million. At 512 shots they rose from 3.47 → 3.79 and 3.45 → 3.62 million,
lower in three pairs each. Median paired changes were +0.035 and +0.002 million.
The preceding warm pass gave 3.65 → 3.35 and 3.54 → 3.44 million. The smaller
workload is inconclusive.

**Short runs.** Use eight alternating stock process pairs per size and another
eight pairs on CPU 4 with thread-cycle counters. Each cell is the median on HEAD
→ candidate. Sum frames 30 and 94 within each process before taking the median.
The full tick includes commands and scheduled queries. Neither impact tick
issues a host query.

| Shots | Stock first physics, ms | Stock repeat physics, ms | Both complete ticks, ms | Both complete ticks on CPU 4, million cycles |
| ----: | ----------------------: | -----------------------: | ----------------------: | -------------------------------------------: |
|   512 |             7.95 → 7.55 |              8.05 → 8.03 |           15.97 → 15.58 |                                55.15 → 55.84 |
| 1,024 |           15.52 → 15.62 |            14.38 → 14.75 |           30.27 → 31.21 |                              109.29 → 106.29 |

The two stock ticks together fell in four pairs at 512 and two at 1,024. CPU 4
cycles fell in three and six respectively. At 1,024 the two ticks on CPU 4 took
30.51 → 29.67 ms. All ten launch, flight, impact and retirement ticks together
took 106.83 → 109.94 ms stock and 107.32 → 106.95 ms on CPU 4. Stock physics
misses across all frames were 0 → 0 at 512 and 25 → 28 at 1,024. All 1,024-shot
impacts missed 10 ms. No stock tick exceeded 31.25 ms. Work, frame allocations,
traces and six CPU 4 replay samples per workload matched. First impact allocated
1,352,688 bytes at 512 and 2,513,136 at 1,024. Repeat impact allocated zero.

**Sustained at 512.** Use the same 32-cycle spatial driver and 31-frame
rehearsal as the [static sweep comparison](#spatial-static-sweep-collection).
Four pairs gave repeat physics of 7.61 → 7.71 ms at impact. Six more pairs
starting in reverse order gave 7.69 → 7.74 ms. The second series split three
each way on process median impact cycles.

Across all 310 repeats per build, impact took 7.66 → 7.73 ms (27.50 → 27.70
million cycles), flight 4.92 → 4.92 ms and launch 5.02 → 5.09 ms. HEAD missed 10
ms twice at impact. The candidate missed once at impact and once in flight. The
latter took 11.69 ms and 20.59 million cycles. No complete tick missed 31.25 ms.
Work and terminal hashes matched. Repeat launches, flights and impacts allocated
zero bytes. Retain the small increase in the pooled median when assessing the
budget.

**Sustained at 1,024.** Run six alternating pairs on CPU 4 with the original
Release binaries. In a disposable copy of `VolleyWorkload.Sustain`, select the
spatial path and 1,024 shots, require 768 hits and 256 misses, rehearse 31
frames and measure 20 cycles. Read thread cycles around `Simulate` and
`LateSimulate` together. Record the impact sample after the step. Compare 114
repeat impacts per build.

Median physics took 14.60 → 14.54 ms and 52.15 → 51.84 million cycles. The full
tick took 14.63 → 14.57 ms. All three process medians fell in five of six pairs.
Every repeat impact still exceeded 10 ms. Each build missed 31.25 ms once. HEAD
took 35.24 ms during march on frame 680 in pair three. The candidate took 32.63
ms at impact on frame 670 in pair two with 56.11 million physics cycles. Neither
tick allocated. Capture scheduling before attributing the stalls.

**Isolate the solver.** In separate builds, time only
`SolveDiscreteResponsePairs`, stopping before scratch cleanup. Run four pairs
per size with the same 20-cycle schedule. Across 76 repeat impacts per build,
median solver cycles fell in all four pairs at each size. At 512 shots the
median fell from 3.15 to 2.89 million and at 1,024 from 4.89 to 4.49 million.
Work and terminal hashes matched and repeat impacts allocated zero bytes
throughout.

**Decision for 059.** Keep the contact change and the current capacity estimate.
The measured response reduction is about 8% at both sizes. Full-step differences
are small and change direction between runs. Separate shot density from total
count next. Keep 512 shots in 128 lanes, then compare 1,024 in 128 and 256
lanes. Count exact static sweeps and neighboring moving-box admissions. Check
target count and partition work separately since widening the range adds boxes.

**Controls.** Four stock pairs of `melee-3d 256 shared sync` took 191.74 →
184.79 ms of summed physics. Six pairs measuring cycles only around the physics
steps gave 697.19 → 669.53 million cycles, lower in five pairs. Melee still
missed 10 ms on one tick per run. Three pairs each of `arena-3d 128 objective`
and `volley-2d 512 sync continuous` gave 124.87 → 122.45 and 44.64 → 44.26 ms.
The planar solver is unchanged.

**Verification.** All 364 focused response, manifold and warm-start tests
passed. On Windows and Linux x64, Release passed 10,218 tests and ReleaseLean
passed 10,079 per OS with full reported line, branch and method coverage. Four
native lanes agreed on all 14 replay fixtures. ARM64 was not run. Formatting,
DocFX and 562 rendered pages passed. Local captures are under
`artifacts/double-4c7b67fb/` and its `result/` directory. Probes and driver
changes stay outside the source tree.

<a id="volley-density"></a>

#### 2026-12-27 · Volley density and box contacts

**Question.** How much of the [impact cost](#spatial-impact-profile) comes from
eight shots per lane instead of four?

**Baseline.** Build clean archives of Gravitas `798c3cf7` and its four workflow
pins with `UseLocalLsfStack=true`. Use Windows x64 (i7-9700K, .NET 10, Release),
tiering off and frame CSV. Three initial runs of `volley-3d 512 sync continuous`
gave 8.07 / 7.81 ms of physics on frames 30 / 94. At 1,024 shots they gave 16.26
/ 14.90 ms. Trailblazer was also building during the initial investigation. Use
the quiet paired runs below for acceptance.

**Density control.** In a disposable [spatial volley](#spatial-impact-profile)
driver on CPU 4, use a common grid from X −144 to +144. Double the columns to
keep four shots per lane. That also doubles the moving targets from 32 to 64.
Separately halve the shot spacing from 1/16 to 1/32 in the original 128 columns
to retain the same targets. Shots ignore each other. Use this compressed layout
only to isolate the extra searches. Three alternating runs of nine cycles gave
24 repeat impacts per case. Times are medians in ms with nested timers.

| Shots | Columns | Spacing | Relative tests | Exact relative sweeps | Moving search | Static collection | Static hit construction |
| ----: | ------: | ------: | -------------: | --------------------: | ------------: | ----------------: | ----------------------: |
|   512 |     128 |    1/16 |            128 |                   128 |          0.60 |              1.30 |                    0.32 |
| 1,024 |     128 |    1/16 |            384 |                   352 |          1.46 |              2.59 |                    0.64 |
| 1,024 |     256 |    1/16 |            256 |                   256 |          1.21 |              2.64 |                    0.64 |
| 1,024 |     128 |    1/32 |            320 |                   256 |          1.38 |              2.59 |                    0.64 |

Static hit construction is included in static collection. All three 1,024-shot
layouts visited 18,432 voxels, tested 1,024 static sweep candidates and
delivered 768 impacts. With the original spacing and columns, the last flight
tick cost 1.63 ms for static collection alone, with the same voxel count and
zero hit builds. The wider range removed 128 relative tests but required 32 more
kinematic refreshes. The full physics step took 54.40 → 54.24 million cycles.
Narrower spacing removed all 96 extra exact relative sweeps but left 64 extra
proxy checks. The full step took 55.66 million physics cycles. Changing the shot
pattern alone gave little relief.

**Simplify the math.** The surface normal for an axial offset depends only on
its sign. Use FixedMathSharp's vector normalization for this case, including
coincident endpoints. Keep exact component ratios for multi-axis offsets. Reuse
committed cuboid area when the half-extents match, just as for the proxy radius.
When both scale factors are one, multiply by one half for box half-extents in
both dimensions. Preserve single ties-to-even rounding and positive-size checks.
Pose samples and restoration still publish in order. No change to query counts,
host APIs, replay data or dependencies.

**First experiment.** Use the
[static sweep probe](#spatial-static-sweep-collection) with 4,096 public sphere
sweeps per batch. Also sample a unit-scale ¾ × 1 × 1 kinematic box 16,384 times,
alternating X between 0 and ⅛. Measure 32,768 exterior face anchors and 8,192
edge anchors separately. After 100 warmups, take the median thread cycles per
call over seven batches, then the median across four processes per variant on
CPU 4.

| Change       | Box pose | Face |  Edge | Impact sweep |
| ------------ | -------: | ---: | ----: | -----------: |
| HEAD         |    1,285 |  500 | 1,066 |        6,625 |
| Axial normal |    1,276 |  141 | 1,063 |        5,841 |
| Unit scale   |      903 |  500 | 1,104 |        6,435 |
| Area reuse   |      757 |  503 | 1,054 |        6,618 |
| Together     |      417 |  143 | 1,101 |        5,751 |

These three changes cut median repeat impact physics from 13.45 to 13.01 ms at
1,024 shots (152 samples per build). The last two flight frames at 512 shots
rose from 9.27 to 9.66 ms combined in eight stock pairs. Eight pairs starting in
reverse order gave 9.56 → 9.48 ms. Edge anchors cost more in all eight follow-up
pairs (1,041 → 1,071 cycles per call). This prompted a second experiment.

**Final normal calculation.** For multi-axis offsets with representable absolute
components, use FixedMathSharp's `Vector3d.GetScaleNormalized` directly. Its
first division gives the same nearest-even ratios as the wide path. The largest
ratio has magnitude one, so rescaling the ratios again cannot change them. Keep
the original wide calculation on subtraction overflow or a component equal to
`MinValue`. Its positive magnitude cannot fit. For example, a perpendicular
component of ¼ then gives exactly half a raw unit, which rounds to zero.

Eight alternating pairs reduced median cycles per call in every pair for pose
samples (1,241 → 390), face anchors (483 → 138), edge anchors (1,043 → 644) and
public impact sweeps (6,250 → 5,610). Misses took 3,925 → 3,923 and initial
floor overlaps 9,446 → 9,543 cycles. All checksums matched and timed batches
allocated zero bytes.

**Sustained impact.** After competing builds and timings finished, alternate
HEAD and the candidate, reversing order each pair. Use the
[20-cycle spatial driver](#spatial-impact-profile) on CPU 4, recording thread
cycles around physics. The 128-column reference uses the stock grid. Both
controls use the wider grid. Compare pooled medians for the last 19 impacts per
process. Compare builds within each layout.

| 1,024 shots  | Pairs |    Physics ms | Million cycles |  Full tick ms |
| ------------ | ----: | ------------: | -------------: | ------------: |
| Reference    |     8 | 13.59 → 13.17 |  48.68 → 47.16 | 13.62 → 13.21 |
| 256 columns  |     4 | 13.19 → 12.83 |  47.38 → 46.02 | 13.22 → 12.86 |
| Half spacing |     4 | 14.00 → 13.21 |  50.16 → 47.40 | 14.03 → 13.24 |

All three measures improved on process medians in six of eight reference pairs
and all eight control pairs. The half-spacing control varied most, with savings
of 0.04 to 1.65 ms across pairs. All 304 repeat impacts per build exceeded 10
ms. Work, terminal hashes and physics allocations matched per layout. Repeat
launches, flights and impacts allocated zero bytes.

Reference launches took 8.19 → 8.23 ms of repeat physics and flight 7.93 → 7.99
ms. Launch misses rose from one to three of 152. Flight misses rose from three
to five of 304. Neither change was consistent across layouts. Only the first
HEAD reference launch exceeded 31.25 ms for the whole tick (37.00 ms, including
9.77 ms of physics). It also allocated 368 extra bytes outside physics compared
with the other 15 reference launches on frame 27.

**Sustained at 512.** Four 32-cycle pairs on CPU 4 with a 31-frame rehearsal
gave 124 repeat impacts per build. Median impact physics fell from 7.13 to 6.96
ms (25.61 → 25.01 million cycles). All four process medians fell in elapsed
time. The full impact tick took 7.17 → 6.99 ms. Repeat launch physics took 4.76
→ 4.77 ms and flight 4.61 → 4.63 ms. Neither build missed either budget in this
set. Work and terminal hashes matched. Repeat launches, flights and impacts
allocated zero bytes.

**Stock workloads.** Eight alternating pairs per size, without affinity or
internal timers. Median physics times in ms for the first and second impacts
follow. The last column counts all ticks exceeding 10 ms.

| Shots |      Frame 30 |      Frame 94 |  Misses |
| ----: | ------------: | ------------: | ------: |
|   512 |   7.39 → 7.01 |   7.51 → 7.06 |   0 → 1 |
| 1,024 | 14.55 → 13.81 | 14.04 → 13.07 | 23 → 19 |

In each column of impact times, seven of eight pairs improved at each size. The
512-shot miss took 10.26 ms at frame 94 in pair three without allocating. No
stock scenario tick exceeded 31.25 ms. First impact allocated 1,352,688 and
2,513,136 bytes respectively. The second allocated zero. Work, traces and
allocations matched. Eight more pairs per size on CPU 4 agreed on six
solver-cache replay samples each. At 1,024 shots, combined physics cycles for
both impacts fell in every pinned pair (99.77 → 96.39 million).

**Controls.** Summed physics in four stock pairs of `melee-3d 256 shared sync`
took 179.76 → 178.14 ms with one miss per run. Eight pairs measuring physics
thread cycles split evenly (645.90 → 641.58 million cycles). Three pairs each of
`arena-3d 128 objective` and `volley-2d 512 sync continuous` gave 117.33 →
118.12 and 42.92 → 43.68 ms. Eight more planar pairs starting in reverse order
gave 43.28 → 42.93 ms. Neither control missed a budget. Work and allocations
matched in all controls.

**Decision.** Keep the collider changes and the current capacity estimate. The
1,024-shot reference still needs about 3.2 ms off the median to reach 10 ms.
Even eliminating the measured cost of building static hits alone would leave
most of that gap. Pause further local tuning of 059 and prioritize the matched
discrete control for
[055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055). Revisit the
larger volley if a host needs this burst size.

**2026-12-28 update.** The [horde combat goal](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#horde-combat-and-scale-targets)
supersedes this pause. Keep 059 active. The [previous solver comparison](#spatial-impact-profile)
reduced solver cycles at both sizes but complete steps gave mixed results.
The box changes above improved both repeat impact medians. Verify the
transfer to 512 shots for each new change.

**Verification.** All 2,780 focused tests passed against HEAD and the candidate.
In a disposable build, the tests caught three deliberate errors — truncating
halves, reusing stale area after resizing and narrowing multi-axis offsets at
extreme coordinates. A separate driver (seed 2759) compared raw values against
HEAD for 262,144 halvings around zero, both signed limits and across random
inputs. It also checked 65,536 sphere and cuboid normals at (1, −2, 3) with all
eight combinations of equal coordinates, plus area and extents across 4,096
poses and 1,024 sizes. All outputs matched byte for byte.

On Windows and Linux x64, Release passed 10,222 tests per OS and ReleaseLean
passed 10,083 with full reported line, branch and method coverage. All 14 replay
fixtures agreed across the four lanes. ARM64 was not run. Formatting, DocFX and
checks of 562 rendered pages passed. Local captures are under
`artifacts/density-798c3cf7/` with final comparisons in `ratio/result/`. Drivers
and probes remain outside the source tree.
