# Dense melee and contact response

See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
and [058 decision](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
for current priorities. The [dense combat boundary](#dense-combat-boundary)
updates the earlier evidence through `192612c5` below.

[Response](#melee-solve) · [Islands](#melee-refinement) · [512 bodies](#sustained-melee-512) · [Planar](#planar-melee-distribution) · [Spatial](#spatial-melee-clash) · [Compilation](#spatial-distribution-compilation)

<a id="melee-solve"></a>

#### Dense melee response before Phase 5

**2026-12-22 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Built and ran clean `73da8bcf` first with the [Phase 4](capacity-reference-evidence.md#phase-4) pins,
commands and Windows x64 profile. Shared synchronous impact took 11.19 ms
at 256 in 2D and 10.26 ms at 128 in 3D. Hold medians at 512 were 19.18
and 35.71 ms respectively. Both dimensions reproduced the 10 ms miss.

**Attribution.** Disposable timers around the connected island solve at
256 shared units. Times are ms per frame, averaged over the hold. The
first pass includes the correction column. Planar preparation includes
buffer reservation and motion capture. Spatial preparation includes
`PrepareSolve`. Direct solves and broad phase are outside these spans.

| Dimension and frame | Preparation | First pass | Of which correction | Passes 2–6 |
| --- | ---: | ---: | ---: | ---: |
| 2D allied contact 16 | 0.040 | 1.022 | 0.009 | 4.612 |
| 2D impact 17 | 0.067 | 1.629 | 0.068 | 5.827 |
| 2D hold 18–33 | 0.030 | 1.058 | 0.071 | 4.293 |
| 3D allied contact 16 | 0.175 | 2.171 | 0.056 | 6.526 |
| 3D impact 17 | 0.236 | 2.935 | 0.064 | 8.413 |
| 3D hold 18–33 | 0.168 | 1.889 | 0.058 | 5.669 |

A separate per-row probe adds timer overhead. Each hold tick built 2,664
planar contacts (2.83 ms) and 4,900 spatial contacts (2.42 ms including
warm start). Of 3.63 ms evaluating 4,200 spatial normals, angular
denominator work took 1.78 ms. During the hold all 2,220 planar and 3,500
spatial normal impulse increments in passes 2–6 were zero. At impact
2,220 increments **in each dimension** changed. Keep all six passes.

**Changes.** Reuse the first planar point's levers across solver passes.
Preserve the incoming origin, yaw and local pivot for other rows,
including grouped manifolds. Recompute live response and retain exact
anchor fallback. In 3D, skip inertia work only after the checked cross
product proves zero torque. Warm starts share the same angular velocity
calculation. All 6,864 rotating endpoint checks for the spatial normal
denominator per hold tick were central here. Off-center contacts still
need inertia. No host settings, dependencies or replay data changed.

**Paired comparison.** Windows x64 Release with tiering disabled and
byte-identical dependency DLLs. Run each command in fresh processes,
HEAD then candidate, then reverse both command and build order. An
initial batch overlapped other builds and served only as a work check.
For the repeats, start below 20% sampled system CPU use and rerun both
processes if either averaged 35% or more. This limits contention without
eliminating it. Retain every frame in each accepted run. An earlier
3D-only prototype measured 17.02 ms at 256 against 16.66 on HEAD,
so use the paired runs to judge direction.

Nineteen pairs met the load screen. Single values have one pair only.
Ongoing concurrent tests prevented five reverse-order repeats under
the same load limit. Two values give both orders, HEAD-first and then
candidate-first. Physics times are in ms. Peak covers the full measured
encounter. Use `sync` except where noted.

| Melee command | Impact HEAD | Impact changed | Hold p50 HEAD | Hold p50 changed | Peak changed |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D 128 narrow spread | 4.98 / 4.97 | 4.01 / 3.94 | 3.55 / 3.71 | 2.62 / 2.55 | 5.23 / 5.29 |
| 2D 256 shared | 10.15 | 9.03 | 7.86 | 5.53 | 9.03 |
| 2D 256 split | 9.78 | 7.93 | 7.32 | 5.36 | 7.93 |
| 2D 512 shared | 21.35 / 22.47 | 17.72 / 17.77 | 16.56 / 16.87 | 13.08 / 12.98 | 17.72 / 17.77 |
| 2D 512 split | 22.77 / 22.36 | 18.83 / 18.36 | 15.85 / 16.32 | 12.48 / 12.72 | 18.83 / 18.36 |
| 3D 128 shared | 10.22 | 8.59 | 7.87 | 6.93 | 8.59 |
| 3D 256 shared track | 20.48 / 20.27 | 17.73 / 17.48 | 16.42 / 16.80 | 14.72 / 14.62 | 19.31 / 19.28 |
| 3D 256 shared | 20.37 | 20.68 | 15.91 | 15.26 | 20.79 |
| 3D 256 split | 18.52 | 16.73 | 14.56 | 14.12 | 18.65 |
| 3D 512 shared | 42.96 / 45.07 | 34.81 / 42.87 | 33.02 / 33.69 | 29.81 / 32.26 | 34.81 / 42.87 |
| 3D 512 split | 39.31 / 39.36 | 36.81 / 34.93 | 31.06 / 31.83 | 30.45 / 29.77 | 36.81 / 34.93 |

The shared 256 planar and 128 spatial cases each passed both windows
once. Keep their capacity provisional. Shared 3D impact at 256 moved
the other way (20.37 to 20.68 ms). Repeat this case in reverse order before
inferring a change at impact. The 512-unit shared hold medians fell
about 22% in 2D and 7% in 3D, comparing the means of the two medians.

At 512, neither layout met 10 ms. Shared 3D scenario peaks including
attacks were 46.10 / 46.99 ms on HEAD and 44.95 / 53.99 ms after the
change. The second candidate peaked on a scan at frame 22 with 42.01 ms
in physics. The lower hold medians do not establish better tails.

For `scale-formation-3d 256 shared mass 8`, reset passage medians were
6.13 / 6.21 ms on HEAD and 6.22 / 6.08 ms after. The ordering reversed
with launch order. All 22 passage ticks stayed under 10 ms with zero
physics bytes in every run. The second HEAD launch allocated 552 fewer
bytes on frame 24 than the other three.

State and ordered target traces, work counts and physical checks matched
across the 12 commands, including the initial batch. All 544 hold ticks
in the accepted pairs allocated zero physics bytes. At 256 shared, 2D
allocated 3,040 fewer bytes at first touch and 7,104 fewer at impact.
At 512 shared the reductions were 6,112 and 14,272 bytes. The 3D melee
allocation counts matched in the accepted pairs. The initial batch
showed frame 16 variability even between HEAD runs. Keep the local
logs, `load.csv`, `frames.csv` and `stats.csv` under
`artifacts/benchmark-058-73da8bcf/`.

**Longer hold.** In two disposable builds extend `MeleeWorkload.Hold`
to `Impact + 256` and update the synchronous scan and strike checks to
64 volleys. The 305-frame runs on HEAD and the candidate agreed on each
trace, all measured work and return to sleep. Across eight seconds of
pressure the planar 256 and spatial 128 scenes delivered 16,384 and
8,192 strikes. Both allocated zero physics bytes. The first scan still
allocated 3,080 and 2,112 scenario bytes. Concurrent tests limit timing
inference. Planar misses went from 0 to 2 of 256 and spatial misses
from 6 to 3. Repeat under controlled load before drawing conclusions
about tails. [Phase 7](capacity-reference-evidence.md#phase-7) owns the full session test.

**Validation.** Windows x64 Release and ReleaseLean passed 9,976 and
9,837 tests with full reported line, branch and executable-method
coverage. The focused tests also passed separately on HEAD and the
candidate with the final per-point load assertions. Linux x64 under WSL
passed 2,114 collision and response cases per configuration. All 14
replay fixtures matched across the four local x64 lanes. Linux Release
matched both 256 shared traces and work counts. ARM64 remains outside
this local comparison. The response guide built without warnings.

<a id="spatial-contact-construction"></a>

#### Spatial contact construction before Phase 5

**2026-12-22 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
The largest repeated expense inside contact construction was finding the
levers from the pre-correction motion anchors. Capture the first point's
two levers once per solve. Keep the original rigid frames for other points
and groups. Rebuild the row with live velocities, material overrides and
cached impulses. A compact row needs no tangent axes if both friction
coefficients and both cached tangential impulses are zero. Exact levers
still need both axes. The shared Mixed and CCD snapshot is unchanged.

**Reference.** Ran clean `d2b250aa` before edits. Use the [Phase 4](capacity-reference-evidence.md#phase-4)
Windows x64 Release profile and source pins, tiering off. Initial shared
3D hold medians were 6.99 / 15.76 / 31.14 ms at 128 / 256 / 512 units.
At 256, skipping unused tangent work and dropping two unused material
copies measured 14.46 ms. Including first-point lever reuse measured
13.10 ms. Passing incoming velocities by readonly reference measured
13.07 ms, too close to attribute a further timing gain.

**Attribution.** Disposable timers in `TryCreateContact` and around
distribution and solving. Mean ms per hold tick at 256. Distribution
subtracts the time spent in `UpdateCollisionDeferred`. It includes
enumeration, filtering, lookup and version checks. Construction is a
subset of solve time. The timings include probe overhead.

| Front | Pair visits | Rejected / duplicate / dispatched | Row builds | Distribution HEAD → changed | Solve HEAD → changed | Construction HEAD → changed |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Shared | 113,730 | 97,650 / 15,002 / 1,078 | 4,900 | 4.22 → 4.32 | 6.48 → 5.09 | 2.38 → 0.83 |
| Split | 84,150 | 68,574 / 14,528 / 1,048 | 4,816 | 3.09 → 3.07 | 6.19 → 4.63 | 2.27 → 0.72 |

These are the adjacent HEAD and candidate probes. Other shared HEAD
launches measured 2.59 and 3.21 ms for construction. In a separate
per-operation probe, shared lever resolution took 1.36 ms on HEAD and
0.12 ms after reuse. Tangent construction took 0.52 ms on HEAD. All
4,900 rows had compact levers, zero combined friction and no tangential
load. Row count, warm starts and all six iterations stayed intact.
Other materials and off-center geometry can have different costs.

**Uninstrumented comparison.** Run [the melee commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
with synchronous attacks. Each pair ran in fresh processes, reversing
build and scene order in the second round. Repeat both orders at 256
in 3D. Dependency DLLs matched byte for byte. Values are ms, HEAD →
candidate. Take the median across launches of each impact tick, hold
p50 and peak. The scenario includes commands and target selection.

| Scene | Pairs | Physics impact | Physics hold p50 | Physics peak | Scenario peak |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3D 128 shared | 2 | 8.63 → 7.87 | 7.13 → 6.31 | 8.72 → 7.87 | 9.97 → 9.30 |
| 3D 256 shared | 4 | 17.74 → 16.11 | 14.63 → 13.01 | 19.66 → 17.96 | 20.72 → 19.18 |
| 3D 256 split | 4 | 16.51 → 19.32 | 13.37 → 11.69 | 18.38 → 19.32 | 19.25 → 19.40 |
| 3D 512 shared | 2 | 38.23 → 33.95 | 31.73 → 27.24 | 38.23 → 33.95 | 45.08 → 39.88 |
| 3D 512 split | 2 | 36.27 → 33.08 | 29.55 → 26.11 | 36.27 → 33.08 | 42.63 → 39.13 |
| 2D 256 shared | 2 | 8.02 → 8.07 | 5.49 → 5.47 | 8.02 → 8.07 | 8.25 → 8.49 |

The 128 spatial and 256 planar controls passed both windows twice.
Every 256 and 512 spatial hold tick missed 10 ms. At 512 the entire
scenario still exceeded 31.25 ms. For `scale-formation-3d 256 shared mass 8`
reset passage p50 moved from 6.21 to 6.07 ms. All four passages stayed
under 10 ms with zero physics bytes. First traversal shifted allocations
on frames 24 and 26, including up to 1,136 more bytes on 26. Total
physics allocation fell by about 40 KB per run.

**Split impact.** Three of four 256 split pairs got slower on frame 17.
The worst physics tick rose from 18.91 to 19.41 ms. The median sum of
frames 16 and 17 fell from 34.79 to 32.17 ms. In two separate diagnostic
pairs, `GC.GetTotalPauseDuration` showed 4.32 / 4.30 ms of pauses on
frame 16 on HEAD and 5.37 / 4.22 ms on frame 17 with the change.
With a temporary 128 MiB no-GC region around the measured run, impact
fell from 16.08 / 18.06 to 15.43 / 14.83 ms. Smaller pair allocations
can move a collection onto the busier tick. Keep that peak visible.
Gravitas leaves collection policy with the host.

**Storage and continuity.** The pure 3D solve state occupies 328 bytes
per pair here, down from 472. Shared 256 allocated 155,232 fewer physics
bytes across the encounter and shared 512 saved 311,904. Extending
the shared 256 hold to 256 ticks gave 14.63 → 12.90 ms p50 and
16.67 → 14.75 ms p99. All 16,384 strikes and the return to sleep
matched. The 32 short melee runs and two longer runs allocated zero
physics bytes on all 1,024 hold ticks. Traces and measured work agreed
with HEAD including floor support, groups, penetration, displacement,
ordered targets and the independent movement control.

**Repeat encounter.** In a disposable runner, play 256 split through
withdrawal, idle through world frame 320 and run the same 65 frames
again without resetting the world. After normal eight-second pair
retirement there were 792 pooled pairs and 256 active floor pairs.
The second encounter used the entire pool. Both orders matched HEAD
on replay and work, with no collections and zero physics bytes across
all measured stages. Impact fell from 15.97 / 16.05 to 15.15 / 14.36 ms.
Keep the first-encounter spike separate from these reuse results.

**Validation.** Windows x64 Release and ReleaseLean passed 9,980 and
9,841 tests with full reported line, branch and executable-method
coverage. The new behavior checks also passed on HEAD. Linux x64 under
WSL passed 2,118 collision and response tests per configuration and
matched both 256 spatial traces in Release. All 14 shared replay fixtures
agreed across the four x64 lanes. ARM64 was outside this local run.
The guide built without warnings. Local logs and frame data are under
`artifacts/benchmark-058-rows-d2b250aa/`.

<a id="spatial-distribution"></a>

#### Spatial collision distribution before Phase 5

**2026-12-22 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
The same two units often share many voxels. At 256 on the shared
3D front, frame 18 had 81 active partitions with just 27 distinct
dynamic membership lists. All 97,650 rejected visits per hold tick
were disjoint candidates with no existing pair. None failed a filter.
Another 15,002 visits found a pair already updated in this pass.

**Reference and trials.** Ran clean `a113fb2b` first with the
[Phase 4](capacity-reference-evidence.md#phase-4) pinned Windows x64 Release profile and tiering off.
Initial shared 3D hold medians were 6.41 / 13.38 / 28.00 ms at 128 /
256 / 512. Checking bounds for missing pairs before filters gave
12.48 ms at 256. Skipping repeated dynamic pairs across partially
overlapping partitions gave 10.03 ms alone and 10.28 ms with the
bounds change. These single launches guided selection. Exclude trials
that overlapped other builds. Keep the existing filter and lookup order.

**Why skipping is safe.** Remember one processed partition's sorted
dynamic IDs only during distribution. Visit a dynamic pair if either
endpoint is new to that list. Otherwise both appeared together earlier.
Every skipped visit is covered by that earlier work, including a stable
rejection. A subset keeps the previous list. Other processed partitions
replace it. Combining lists would be wrong. Seeing A with B and B with
C says nothing about A with C.

Check each partition's live awake gate before using it. Deferred contact
updates can wake sleepers. Membership, bounds and filters stay fixed
until the pass ends. Keep local static and kinematic visits in order,
including on subsets. Pair versions still handle other duplicates.
The existing scratch list reserves space for the full local membership.
This adds no pair index and leaves 2D and Mixed routing unchanged.

**Attribution.** Disposable counters and timers on both builds at 256.
Subtract nested deferred updates from distribution. Mean ms per hold
tick include instrumentation. Each row compares HEAD with the change.

| Front | Visits | Disjoint misses | Version duplicates | Updates | Distribution | Deferred updates | Solve |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Shared | 113,730 → 18,282 | 97,650 → 13,145 | 15,002 → 4,059 | 1,078 | 4.34 → 0.93 | 1.91 → 1.99 | 4.62 → 4.69 |
| Split | 84,150 → 13,167 | 68,574 → 8,168 | 14,528 → 3,951 | 1,048 | 3.18 → 0.73 | 1.85 → 1.91 | 4.39 → 4.53 |

Ordered endpoint checksums agreed on every measured frame in both
layouts and the independent movement control. The same 190 shared
and 184 split pairs were created at impact. No new pairs were needed
during either hold.

**Uninstrumented comparison.** Use [the melee commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
with synchronized attacks. Run fresh processes in both orders. Reverse
the scene order on the second round and repeat both orders at 256 in 3D.
Run 1,024 shared separately in both orders.
Dependency DLLs matched byte for byte. Values are ms, HEAD → candidate.
Take the median across launches for opposing impact, hold p50 and each
peak. Scenario time includes commands and target selection.

| Scene | Pairs | Physics impact | Physics hold p50 | Physics peak | Scenario peak |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3D 128 shared | 2 | 7.95 → 6.63 | 6.36 → 4.90 | 7.95 → 6.63 | 9.32 → 7.92 |
| 3D 256 shared | 4 | 16.18 → 13.49 | 13.24 → 10.15 | 18.37 → 17.20 | 19.52 → 17.22 |
| 3D 256 split | 4 | 17.31 → 15.05 | 12.27 → 9.97 | 18.56 → 17.06 | 18.95 → 17.14 |
| 3D 512 shared | 2 | 35.66 → 28.32 | 29.07 → 21.35 | 35.66 → 28.32 | 42.13 → 34.37 |
| 3D 512 split | 2 | 32.28 → 27.96 | 25.98 → 20.08 | 32.28 → 27.96 | 39.06 → 32.97 |
| 3D 1,024 shared | 2 | 73.32 → 57.37 | 59.26 → 43.82 | 77.20 → 61.31 | 87.60 → 73.15 |
| 2D 256 shared | 2 | 7.90 → 8.11 | 5.44 → 5.42 | 7.90 → 8.11 | 8.15 → 8.25 |

Only 128 spatial and 256 planar passed both windows twice. The 256
spatial hold missed 10 ms on 38 of 64 shared ticks and 24 of 64 split
ticks, down from all 64 each. At 512 the synchronized scenario still
exceeded 31.25 ms in every launch. Do not promote a tier based on
median hold time.

**First encounter.** Split impact at 256 rose in one of four pairs.
The median sum of frames 16 and 17 fell from 32.81 to 28.76 ms.
The worst observed physics tick rose from 20.06 to 22.53 ms on one
post-withdrawal frame (45) with zero physics bytes. The other three
candidate launches took 4.86–5.65 ms on that frame. The cause is unknown.

**Movement control.** In `scale-formation-3d 256 shared mass 8`,
reset passage p50 improved from 6.20 to 5.39 ms. All four passages met
the cap with zero physics bytes. Frame 26 on the first traversal used
360 / 1,960 more physics bytes than the paired references. The initial
HEAD run also differed from both paired HEAD runs on this frame.

**First-use allocations.** Melee physics bytes matched by frame through
512 units. At 1,024 only frame 16 differed. The two candidate runs
allocated 1,008 / 4,976 more bytes than their paired references out of
roughly 7.87 MB. The two references themselves differed by 1,128 bytes.
The source of this variation remains unconfirmed. If these differences
or the withdrawal spike recur, compare per-frame GC pauses and allocation
stacks against the same frames on HEAD before attributing them to physics.

**Second encounter.** Repeat the [pair reuse control](#spatial-contact-construction)
at 256 split in both orders. After frame 320, 256 floor pairs remained
active and all 792 retired pairs were reused. Impact fell from
15.12 / 14.79 to 13.06 / 12.72 ms with zero physics bytes and no
collections in any measured second encounter.

**Sustained load.** Extending the shared 256 hold to 256 ticks gave
13.61 → 10.43 ms p50 and 14.51 → 11.91 ms p99. Every tick exceeded
10 ms in both launches. All 16,384 strikes and the return to sleep
matched. Across the 36 short melee runs and two extended runs,
all 1,088 hold ticks allocated zero physics bytes. Every matched run
preserved the trace and per-frame work, including floor support, group
sizes, penetration, displacement, ordered targets and sleep.

**Validation.** All 168 focused tests passed with both runtimes. The
contact-order test covers disjoint ID sets, a sleeping partition, a
subset with its own static partner, a kinematic partner and a second pass.
Windows x64 Release and ReleaseLean passed 9,981 and 9,842 tests with
full reported line, branch and executable-method coverage. Linux x64
under WSL passed 2,212 partition, collision and response tests per
configuration and reproduced both 256 spatial traces in Release.
All 14 shared replay fixtures agreed across the four x64 lanes.
ARM64 was outside this run. The guide built without warnings.
Local logs, raw frames and launch statistics are under
`artifacts/benchmark-058-distribution-a113fb2b/`.

<a id="melee-refinement"></a>

#### Dense melee — building islands and refining motion

**2026-12-29 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
The [32 Hz melee fixture](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
keeps the authored 8 × 4 × 8 spatial voxels, supported spheres, planar
circles, frictionless materials, six-pass budget and attack schedule.
Allow 10 ms for physics within a 31.25 ms tick. The combined host stays
deferred.

**Reference.** Before edits, spatial `melee-3d 256 shared sync` on
`668fd12f` took 9.36 ms at first impact and 5.24 ms at median hold.
At 512 those were 21.52 and 12.21 ms with 16/16 holds over budget.
Use isolated Release builds with GridForge `f5d025eb`, FixedMathSharp
`f038d792`, SwiftCollections `a2e6b27f` and Chronicler `9cf9296f`.
Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16. Swap only Gravitas
under the same runner in each comparison. Reverse launch order for the
second pair. Times below are nearest-rank physics milliseconds.

**Where the work goes.** A disposable 256 shared HEAD probe separated
distribution from response. The latter includes island construction.

| Phase | Distribution | Response | Building islands | Nonzero normal increments on pass six |
| --- | ---: | ---: | ---: | ---: |
| Spatial clash, tick 17 | 2.45 | 6.04 | 0.23 | 444 |
| Spatial hold, ticks 18–33 mean | 2.41 | 2.35 | 0.24 | 0 |
| Planar clash | 2.26 | 5.56 | 0.15 | 444 |
| Planar hold | 2.01 | 3.04 | 0.15 | 0 |

Both dimensions still applied 444 nonzero normal increments on the
last impact pass. During each hold tick, passes two through six had 3,500 spatial or 2,220 planar
zero increments. The [solver](../../site/guides/COLLISION_RESPONSE.md#iteration-budget-and-joint-repair)
can stop after a complete unchanged refinement pass in this case. That
saves 2,800 spatial and 1,776 planar row visits per tick. No tolerance
or iteration setting changed.

At impact the old graph gathered 1,144 spatial or 888 planar endpoints
for 256 movable bodies. Index each once as contacts and joints arrive.
Validate suggested indices by range and body reference. Consume them
before grouping by root and body ID. Keep dimension-tagged Mixed keys.
Derive the constraint kind from the joint reference instead of storing
it twice. This also shrinks the scratch arrays.

**Sustained combat.** Use `sustain measure melee-3d 512` and
`sustain replay melee-3d 512`, then repeat with `melee-2d`. Both now
accept 512 using the existing shared synchronized front. Use that runner
with both assemblies. Set `GRAVITAS_STRATEGY_SOAK_CYCLES=10` and disable
tiering for scale. Check 256 separately for 16 cycles with stock tiering.
Match every work and terminal hash and compare every detailed replay
row. Exclude the first encounter from the following repeat statistics.
Include the four attack ticks in each 16-tick hold.

| Bodies | Final approach tick p50 | Clash p50 | Hold p50 | Hold p95 | Hold misses | All repeat misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 256 spatial | 6.23 → 6.08 | 7.76 → 7.69 | 4.68 → 3.65 | 5.55 → 4.22 | 0 → 0 of 480 | 1 → 0 of 1,920 |
| 256 planar | 6.18 → 6.07 | 7.67 → 7.46 | 5.57 → 3.75 | 6.09 → 4.28 | 0 → 0 of 480 | 0 → 0 of 1,920 |
| 512 spatial | 13.32 → 12.93 | 16.53 → 16.28 | 10.24 → 8.19 | 11.66 → 9.79 | 255 → 10 of 288 | 291 → 46 of 1,152 |
| 512 planar | 14.55 → 14.24 | 17.29 → 16.85 | 13.08 → 9.43 | 14.50 → 10.58 | 288 → 47 of 288 | 324 → 83 of 1,152 |

At 512 every last approach tick and every clash missed 10 ms in both
builds. The maximum repeat impact rose from 19.72 to 20.36 ms spatial
and from 18.33 to 20.76 ms planar. No repeat scenario exceeded 31.25 ms
and no repeat physics tick allocated. First use remains separate under
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061). In the
first spatial cycle, tick 16 alone took 59.09 and 61.47 ms and tick 17 took
24.28 and 28.61 ms on the candidate.

**Fresh encounter.** Run `melee-3d 512 shared sync` and the size, layout
and dimension controls with `DOTNET_TieredCompilation=0`. Each invocation
measures a fresh world after two untimed replays. The table shows both
impact samples and all 32 hold ticks. Measurements use the final compact
constraint records. Earlier trials that overlapped other heavy jobs
remain separate in the captures.

| Front | Impact ms HEAD → change | Hold p50 ms HEAD → change | Hold misses HEAD → change |
| --- | ---: | ---: | ---: |
| Spatial 128 shared | 3.74, 3.90 → 3.76, 3.75 | 2.23 → 1.70 | 0 → 0 |
| Spatial 256 shared | 9.56, 7.99 → 7.76, 8.08 | 4.83 → 3.70 | 0 → 0 |
| Spatial 256 split | 7.88, 7.78 → 7.95, 7.68 | 4.61 → 3.64 | 0 → 0 |
| Spatial 512 shared | 17.31, 17.26 → 18.89, 17.61 | 10.31 → 8.52 | 31 → 2 |
| Spatial 512 split | 17.29, 18.39 → 15.60, 15.84 | 10.36 → 7.69 | 18 → 0 |
| Planar 512 shared | 16.64, 17.93 → 16.55, 17.23 | 13.19 → 9.47 | 32 → 3 |

**Cold variation at 512.** Before compacting constraints, spatial shared
approach and impact cost roughly 1 and 0.7 ms more in a four-pair check.
Suppressing collection in a disposable runner reversed both impact
comparisons. Compacting the heap before measurement gave mixed results.
The first collection was on tick 17, too late to explain tick 16.

The smaller records saved another 32,704 B. With stock tiering, tick 16
fell from 11.95 and 12.01 to 11.70 and 11.75 ms. Impact fell from 17.90
and 17.57 to 17.69 and 17.52 ms. With tiering off, tick 16 took 12.13
and 11.92 versus 11.90 and 11.77 ms on HEAD. Keep the slower untiered
shared impacts in the table. Both runtime configurations recorded two
gen 0 and two gen 1 collections instead of one each. The entire measured
encounter improved in both orders under both configurations. Attribute
no impact gain to the solver without separating heap history, distribution
and genuinely changing rows.

At 1,024 spatial, median hold fell from 26.12 to 19.12 ms. All 32 holds
still missed the physics budget. Three candidate hold scenarios and
both impacts exceeded the full 31.25 ms tick.

**Allocation.** At 256 spatial on HEAD, tick 17 allocated 738,800 B in
distribution and 49,176 B in graph construction. At 256 planar, distribution
used 106,376 B and other response scratch used 81,720 B. Include approach,
impact and recovery together. Across ticks 9–65, spatial shared fell from
3,691,576 to 3,589,168 B. Shared and split saved 102,408 B each at 256
and 204,808 B at 512. Planar shared at 256 fell from 1,601,864 to
1,564,952 B. Holds used zero physics bytes. The index hint costs an integer per body.
In the spatial 512 detailed replay, allocation through tick 8 rose by
4,104 B including the floor. In planar 512, preallocated constraint
storage also shrank and the same window fell by 12,288 B.

The [056 variation](capacity-movement-evidence.md#formation-layouts) of 24,624 B remains unassigned.
In 12 diagnostic trials on HEAD and the intermediate build, the runtime
cast cache length stayed constant across tick 9 at either 3,078 or 6,150
integers. Each charged 812,664 B. The final smaller arrays saved 4,032 B
on this tick. Keep recording cache transitions if the extra bytes recur.

At 256 planar with stock tiering the second candidate run allocated
24,624 B less during load and exactly that much more on tick 16.
Load through warmup plus
first-cycle physics was identical at 3,321,392 B versus 3,339,936 B on
HEAD. In spatial 512 measure mode, setup grew by 28,728 B, including
24,624 B beyond the detailed replay delta. The first cycle still saved
204,920 B in physics. None of these comparisons identifies an allocator.

**Movement control.** The independent `unit-world-3d` cases at 512 and
1,024 matched both 200-tick traces. No physics tick exceeded 10 ms.
Median march times were 3.06 → 2.70 and 6.58 → 6.05 ms. These controls
ran at different times under different background loads. Use them to
check for regressions. Each run saved 8,128 and 16,320 B respectively.

**Verification.** The 65-tick traces and measured work matched across
11 melee variants including narrow fronts and both alternative attack
schedules. The four-body test reproduces HEAD velocities when a later row
changes a previously idle neighbor. Use the fixture speed limit of 32.
The default 7 prevented contact in the first test setup. A direct wake
test covers input 9, 1, 7 within one root, where the old helper relied
on already sorted nodes.

Windows x64 Release and ReleaseLean passed 10,337 and 10,198 tests
with full line, branch and executable-method coverage. The 14 shared
fixtures agreed across profiles and with the prior captures. Both final
profiles replayed all 640 ticks at 512 against HEAD in each dimension.
Local evidence is under `artifacts/melee-668fd12f`. Use the `compact`
results for the selected version.

<a id="melee-impact"></a>

#### Dense melee — the last approach and the first clash

**2026-12-29 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Keep the [same front, host and dependency revisions](#melee-refinement).
Benchmark committed `4677e846` first. With tiering disabled the initial
512-body run took 13.24/19.64 ms in 3D and 14.49/19.07 ms in 2D at ticks
16/17. The armies already have 764 allied contacts on tick 16. Tick 17
adds 128 across the front and joins the two islands.

**Why all six passes matter.** In the instrumented repeat, 508 normal
impulses still changed in each refinement pass at approach and 892 at
impact. The same 4,584 and 5,352 body-to-body calculations occurred in
both dimensions. Spatial support added 512 floor contacts per pass. Every
body-to-body normal pointed along a coordinate axis through both centers.
With zero spin, no bounce and unrestricted translation, the solvers can
omit the angular terms while recalculating the current velocity and load.
Use the shared [normal response](../../site/guides/COLLISION_RESPONSE.md)
only on eligible compact rows. Keep the general solver for a one-raw-unit
sideways offset, projection, wide intermediates and scaled impulses.

**Distribution.** The spatial single-partner shortcut stopped helping once
a body had multiple neighbors. Summarize up to eight compact slots in a
local mask, including owners and holders. Check possible matches exactly
to retain separation updates. Promoted tables bypass rejection. In 2D
reject disjoint published voxel ranges before computing the first shared
address. Keep [live shape checks](../../site/guides/COLLISION_PIPELINE.md)
at dispatch because callbacks can move subsequent partners.

**Where time went.** In disposable builds use `Stopwatch.GetTimestamp`
around distribution, island solve, each refinement pass, contact creation
and normal calculation through application. Count nominations before and
after filtering. Compare the median at each tick in cycles 2–6 against
identically instrumented HEAD and verify both work and terminal hashes
against the uninstrumented six-cycle run. The probes add overhead. Contact
creation and normal response are inside the solve.

| Physics ms | Distribution | Solve | Contact creation | Normal through application |
| --- | ---: | ---: | ---: | ---: |
| 3D approach | 4.81 → 3.37 | 7.34 → 6.45 | 0.95 → 0.98 | 4.37 → 3.37 |
| 3D clash | 4.99 → 3.68 | 10.30 → 8.94 | 1.09 → 1.20 | 6.24 → 4.69 |
| 2D approach | 5.55 → 4.91 | 7.22 → 4.69 | 0.63 → 0.61 | 4.41 → 1.91 |
| 2D clash | 5.17 → 4.33 | 10.06 → 6.51 | 0.76 → 0.71 | 6.07 → 2.52 |

The clash still examined 67,140 spatial and 53,276 planar combinations
and queued 2,166 and 9,744 candidates respectively on both builds.
Spatial collection before dispatch fell from 2.24 to 0.99 ms. Planar
collection before sorting fell from 1.42 to 0.92 ms. Planar sorting alone
took 0.98 ms. A cheaper cross product alone failed to show a consistent
whole-encounter gain. The selected central calculation handles unequal
masses and reuses the existing accumulated impulse calculation.

**Comparison.** Use the same Release runner with `UseLocalLsfStack=true`,
`GRAVITAS_STRATEGY_FRAME_CSV=1` and only the Gravitas assembly changed.
Alternate fresh processes in both orders. Exclude exploratory runs during
other suites. Times below are physics milliseconds with
`DOTNET_TieredCompilation=0`. The short runner verifies two worlds before
timing a third. For `sustain measure melee-3d 512` and `melee-2d` set
`GRAVITAS_STRATEGY_SOAK_CYCLES=10`. Run two processes per build and
dimension. Exclude the first cycle of each for 18 repeats. Compare with
`sustain replay` separately.

| 512 shared sync | Last approach | Clash | Hold | Physics total |
| --- | ---: | ---: | ---: | ---: |
| 3D short | 11.79 → 10.76 | 17.34 → 14.27 | 8.16 → 6.77 | 313.53 → 252.87 |
| 2D short | 14.31 → 11.04 | 16.88 → 12.98 | 9.44 → 8.32 | 258.44 → 217.16 |
| 3D repeat | 13.04 → 10.81 | 16.00 → 13.35 | 8.20 → 7.19 | 344.37 → 284.58 |
| 2D repeat | 14.32 → 11.18 | 17.04 → 12.93 | 9.68 → 8.32 | 264.74 → 220.40 |

Short values are medians over four pairs, using the median hold per run
and the sum over ticks 9–65. Each short encounter improved overall.
Both spatial ticks improved in three pairs and both planar ticks in all
four. Repeat values use nearest-rank medians and mean totals per 64 ticks.
All 18 approaches and clashes in each dimension missed 10 ms. Hold misses
fell from 27 to 3 spatial and 91 to 4 planar per 288 ticks. The largest
repeat scenarios took 16.19 and 15.95 ms respectively, within 31.25 ms.

**First use and allocation.** Keep [061](capacity-startup-evidence.md#phase-9) separate. In the
single-world candidate runs, tick 9 took 157–158 ms spatial and 26–28 ms
planar. The first cycle’s last approach tick (16) took 58–62 ms spatial and
128–136 ms planar. First-cycle physics allocated the
same 7,238,128 B spatial and 3,070,880 B planar on both builds. Through
warmup, spatial HEAD varied from 4,614,576 to 4,639,200 B. The candidate
recorded the higher value twice. This reproduces the unexplained 24,624 B
variation on unchanged code. Planar warmup used 3,052,976 B on both.
The repeated scenarios and physics allocated zero bytes.

**Other workloads.** All 65-tick traces and measured work matched across
11 melee variants. Keep both early spatial reversals in the record.
On the 512-body shared front one candidate pair took 13.63/17.49 ms
versus 11.93/17.40 on HEAD. At 1,024 the first two pairs had opposite
approach results (medians 29.88 → 31.16). Four additional pairs favored
the candidate on both ticks, 32.24 → 28.47 and 37.80 → 29.05 ms.
One candidate clash reached 31.97 ms for the scenario. All 64 holds
still exceeded 10 ms in physics. Keep 1,024 as a stress case.

The 512-body split clash fell from 16.40 to 13.04 ms. Shared clashes
at 256 fell from 7.99 to 6.58 ms spatial and 7.51 to 5.57 ms planar.
At 128 spatial the clash fell from 3.74 to 3.20 ms. The 256-body narrow
front and both alternative attack schedules also improved overall.
Synchronized continuous volley controls at 512 in both dimensions and
1,024 spatial preserved the trace, shots, hit order and allocations.
Spatial repeat impacts measured 7.70 → 7.55 ms at 512 and 15.00 → 14.48
at 1,024. These short checks do not change the status of 059.

**Movement sensitivity.** The independent 200-tick `unit-world-3d`
traces and allocations matched. At 512 the median commanded-tick time
rose from 2.64 to 2.70 ms in the initial two pairs and 2.64 to 2.70 ms
in four more. At 1,024 it measured 5.75 → 5.74 ms. No normally scheduled
movement tick exceeded 10 ms. In four diagnostic comparisons pinned to
CPU 4 at 512, HEAD measured 2.82 ms, the spatial mask alone 2.65 ms,
the central response alone 2.64 ms and the final build 2.65 ms. Pinning
also pushed first wake over budget on three HEAD and four candidate
runs. The direction changed with scheduling. Keep the small unpinned
difference visible and repeat on a quiet host before attributing it
to either change.

**Default .NET compilation.** Remove the tiering override regardless of
case and verify the child environment. An earlier Windows script retained
the uppercase key. Exclude those runs from the default comparison.
Use four fresh processes per build and dimension at 512. Across cycles
2–10, median physics times and misses changed as follows.

| 512 shared sync | Approach ms | Clash ms | Hold misses / 576 | Physics misses / 2,304 | Scenario misses / 2,304 |
| --- | ---: | ---: | ---: | ---: | ---: |
| 3D | 11.66 → 9.84 | 14.01 → 12.21 | 75 → 51 | 149 → 107 | 4 → 5 |
| 2D | 11.75 → 10.13 | 13.98 → 10.99 | 55 → 77 | 132 → 134 | 9 → 6 |

Every clash exceeded 10 ms. Approach misses fell from 36 to 16 spatial
and 36 to 20 planar. The worst scenario fell from 37.14 to 34.30 ms
spatial and 50.68 to 40.06 ms planar. In cycles 6–10 alone, only 3 of
20 spatial and 4 of 20 planar approaches missed on the candidate.
No hold missed 10 ms or scenario missed 31.25 ms in that subset on
either build. This split describes when variation occurred. It does
not establish its cause or a required warmup duration.

At 256, six processes per build and dimension across cycles 2–16 gave
70 → 53 spatial and 140 → 129 planar physics misses per 5,760 ticks.
Planar scenario misses rose from 4 to 8, all in cycles 2–5. With tiering
disabled one spatial candidate tick reached 12.82 ms. No physics miss
recurred in the 1,920-tick follow-up. Repeat allocations stayed at zero.

**Verification.** The boundary tests cover odd raw quotients, clipping,
unequal masses, both signs, off-axis moments and compact arithmetic limits.
Both the unit and doubled separation scales release only the retained load
when the requested reduction overflows. The same behavioral checks passed
on HEAD. The spatial tests exercise both ownership directions, shared mask
bits 64 IDs apart, removal and promoted tables. Planar callbacks can still
move initially separated partners into contact.

Windows x64 Release and ReleaseLean passed 10,349 and 10,210 tests,
respectively, with all reported lines, branches and executable methods
covered. The 14 shared replay fixtures agree across profiles and with the
prior captures. All 640 melee frames matched HEAD in each dimension
and both profiles. The tested Release assembly matched the measured binary.
Local evidence is under `artifacts/melee-4677e846`.

**Next.** At 512, separate checking velocity changes from applying them
inside the spatial normal response. Check the cost of processing floor
contacts after the first pass. In 2D separate candidate sorting from
live dispatch. Keep the full front, all changing rows, separation events
and the exact arithmetic fallback. Recheck 256, independent movement and
the first five cycles with normal runtime settings.

<a id="melee-refinement-cost"></a>

#### Dense melee — spatial impulse application and planar candidate order

**2026-12-29 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Benchmark committed `55bd7775` first on the [same front](#melee-impact).
The initial short 3D run recorded a 48.02 ms clash and two collections
during concurrent work. Exclude discovery from the comparison. Use fresh
Windows x64 Release processes in alternating order, SDK 10.0.405 and
`UseLocalLsfStack=true` with the CI revisions. Change only `Gravitas.dll`
in the committed benchmark payload. Use `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_SOAK_CYCLES=10`, `sustain measure melee-3d 512` and
its 2D counterpart. Check replay separately. Keep the six solver passes,
the exact fallback and the individual 10 ms physics cap.

**Spatial motion.** The clash updated linear direction thousands of
times. Combining magnitude and normalization still repeated the work
after each impulse. Apply speed limits and update acceleration on every
change. Derive direction from the rounded velocity for drag, hashing and
recording. Preserve the last moving direction on transition to rest and
clear it on sleep.

**Refinement.** Only 512 of 3,072 floor evaluations changed an impulse
on the spatial clash. After storing one compact frictionless, inelastic
contact, [recheck both bodies](../../site/guides/COLLISION_RESPONSE.md)
on every pass before retaining the load. Keep that decision inside the
current solve. A new closing velocity or spin requires the ordinary
calculation. The planar scene has no floor. Bypassing its two-point buffer
on single refinements gave inconsistent additional benefit and was dropped.

**Planar dispatch.** Each scan cell already nominates pairs in canonical
order within a voxel. [Sort contiguous runs](../../site/guides/COLLISION_PIPELINE.md)
by address and original offset. Finish the entire address through
callbacks before gathering again. A separate run list grew late during
arena and formation controls. Reuse the static ID buffer after nomination
and reserve one index per pair at peak to cover any grouping. Spatial
wakes still append to a live queue and need per-candidate ordering.

**Where the work went.** Separate instrumented builds with tiering off
measured cycles 2–6. At clash the spatial solver rebuilt 5,864 contacts
instead of 8,424, including 512 floor evaluations. All 512 floor impulse
changes remained. Median impulse application fell from 3.59 to 2.11 ms,
including linear motion refresh at 3.21 to 1.56 ms. Planar ordering fell
from 1.02 to 0.04 ms for 9,744 nominations in 236 runs. The last approach
had 11,632 nominations in 404 runs. All 5,352 planar clash normal
evaluations remained. These nested timings include probes.

In a separate spatial experiment with the same motion change, call
`ComputeReplayHash()` after every measured tick. With tiering disabled,
hashing alone took 448–451 ms per 64 ticks. Mean combined scenario and
hash time across cycles 2–6 fell from 747.86 to 740.59 ms and 741.13 to
731.32 ms in opposite orders. Full hashing at this rate still consumes a
substantial share of the host budget.

**512 shared sync.** Use nearest-rank medians in ms for the last
approach, clash and hold. The total is mean physics time per 64 ticks.
Compare cycles 2–10 across four fresh processes per build and dimension
with default .NET settings. Use two for the diagnostic with
`DOTNET_TieredCompilation=0`.

| Setting | Last approach | Clash | Hold | Total | Clashes over 10 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Default 3D | 9.58 → 8.00 | 11.62 → 9.79 | 5.84 → 5.49 | 249.92 → 238.62 | 36 → 15 of 36 |
| Default 2D | 9.09 → 8.14 | 10.65 → 9.93 | 6.65 → 5.91 | 208.41 → 171.12 | 36 → 18 of 36 |
| Tiering off 3D | 10.74 → 8.70 | 13.25 → 10.94 | 6.74 → 6.37 | 267.78 → 255.48 | 18 → 18 of 18 |
| Tiering off 2D | 11.22 → 10.01 | 12.79 → 11.88 | 8.28 → 7.34 | 217.22 → 181.04 | 18 → 18 of 18 |

Every default pair improved total time. Physics misses per 2,304 ticks
fell from 103 to 78 spatial and 122 to 93 planar. Approach misses changed
from 13 to 5 and 16 to 17 per 36 ticks. Hold misses changed from 50 to 53
and 70 to 56 per 576. Clash p95 fell from 26.32 to 24.09 ms and 39.83 to
33.80 ms. Scenario misses above 31.25 ms fell from 5 to 4 and 9 to 5.
The worst scenario rose from 35.27 to 36.86 ms spatial and fell from
40.68 to 38.40 ms planar.

In cycles 6–10 alone, each dimension improved from 21 to 3 physics
misses per 1,280 ticks. Each still missed two clashes and one approach.
Neither build missed the scenario budget in that subset. These timings do
not establish a required warmup duration. With tiering disabled,
approach misses fell from 18 to 2 spatial and 18 to 10 planar. Both
dimensions went from two hold misses to zero per 288 ticks.

**First use.** With default settings first clashes still took 65–67 ms
spatial and 64–67 ms planar. The first awake planar dispatch now creates
the list, even for an isolated dynamic body. Load through warmup saved
40 B in each dimension. First-cycle physics stayed at 7,238,128 B
spatial and fell from 3,070,904 to 2,907,360 B planar. The intermittent
24,624 B difference appeared during load with tiering off. All repeat
physics ticks allocated zero bytes. Each default spatial process recorded
one generation-zero collection over the full run. Planar recorded none.

**256-body control.** Use 16 cycles. With default compilation the
first two spatial pairs recorded 13 → 26 repeat physics misses. Include
six more pairs in both orders. Across cycles 2–16 mean physics time per
cycle fell from 136.46 to 134.03 ms. Four pairs improved and four slowed.
Misses rose from 71 to 91 per 7,680 ticks and p99 from 9.81 to 10.58 ms.
Neither build missed 31.25 ms for the scenario.

Cycles 2–3 accounted for 60 → 85 misses. Their combined physics time
varied from 535–582 ms on HEAD and 516–677 ms on the candidate. In
cycles 6–16 mean time fell from 108.84 to 102.19 ms, with 0 → 4 misses.
With tiering off two pairs gave 124.00 → 117.58 ms per repeat cycle and
zero misses on either build across 1,920 ticks. The early difference
is sensitive to runtime settings. Correlate slow holds with method
promotion and thread scheduling before attributing the cause. At 256
planar the two default pairs went from 65 to 35 repeat physics misses
and two to zero scenario misses per 1,920 ticks.

**Short controls with tiering off.** In four pairs of
`melee-3d 512 shared sync` and its planar counterpart, median clash
times fell from 14.08 to 12.34 ms spatial and 12.78 to 11.84 ms planar.
The measured third world includes first growth. Total physics fell in
three spatial pairs and all four planar pairs.

At 512 spatial with a split front, total physics rose from 243.81 to
253.22 ms in the first two pairs. One candidate run took 276.70 ms and
the other 229.74 ms. Four further pairs improved in both orders, with
median total time falling from 247.40 to 231.47 ms. The clash improved
in all six comparisons.

Use two pairs in opposite orders for the following checks. In
`melee-3d 1024 shared sync` the clash fell from 28.65 to 23.59 ms, but
all 16 holds still missed in each run. The median commanded tick in
`unit-world-3d` fell from 2.67 to 2.54 ms at 512 and 5.83 to 5.51 ms
at 1,024. Neither build missed a movement tick. Allocations matched.

At 512 continuous synchronized shots total physics
fell from 115.68 to 85.31 ms planar and 178.99 to 173.55 ms spatial.
Spatial 1,024-shot impacts still exceeded budget. The planar 256-body
shared mass formation at edge 8 fell from 108.91 to 79.80 ms total.
Neither the formation nor the 64-body dispersed and 128-body objective
arenas allocated physics storage in the second half of the run.

**Verification.** Recheck a contact after another constraint changes
translation or spin. Round-trip a stop after capped diagonal motion.
Exercise interleaved planar addresses with a lower-ID wall and a callback
introducing a later partner. The behavior tests also passed against HEAD.
Windows x64 Release and ReleaseLean passed 10,355 and 10,215 tests with
all reported lines, branches and executable methods covered. All 14
shared fixtures matched both profiles and prior captures. All 640 frames
per dimension matched HEAD in both profiles. The Release assembly was
identical between tests and timings. Local evidence is under
`artifacts/melee-55bd7775`. Use `timings/` for the final comparisons.

<a id="melee-central-response"></a>

#### Changing impulses and live contact dispatch

**2026-12-29 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Benchmark committed Gravitas `1e6e3fba` and FixedMathSharp `f038d792` first.
Use the [same front and runner](#melee-refinement-cost), CI dependencies
and separate Release processes on Windows x64 with .NET SDK 10.0.405.
Keep the committed benchmark payload and replace only the two
library assemblies. Run opposite orders and check replay outside timing. Exclude
the initial six-cycle discovery and instrumented runs from wall times.

**Where the work went.** On the 512-body clash each dimension made
1,654 circle or sphere contact calls. The 892 contacts each changed
their normal impulse on all six passes. All 5,352 changes were central
with unit inverse masses. The spatial floor added 512 separate changes.
The planar service dispatched 9,744 nominations in 236 runs. On the
instrumented baseline, live dispatch took 3.09 ms including 1.12 ms
in circle geometry. These nested probes cover cycles 2–6 with tiering off.

**Response.** [Halve the signed speed](../../site/guides/COLLISION_RESPONSE.md)
before negating for two unit masses. For other central contacts divide
once by the checked inverse mass sum. A first version rebuilt the
denominator and added about nine thread cycles to an unequal-mass
control. Check the new load and allow a separating pair to release the
old one. Reuse the live velocities for the planar range check and its
calculation. Sample again for friction after the normal impulse.
Check inverse yaw inertia directly. Skip the tangent
solve only when the row has no friction or cached tangent to release.

**Dispatch.** Keep the pair cache, ordering and callbacks intact.
A narrow-phase miss still contributes to the processed pair count in
replay, even when the service recycles the pair before registration.
Reusing the pair key alone gave no clear benefit. In FixedMathSharp,
two point cores with identity frames and one differing coordinate can
supply the signed normal and both local radial offsets directly. Require
a representable span and radius sum. Preserve the wide calculation for
separation, coincident centers, general orientations and nonzero cores.

**Miss cost.** The first shortcut increased median separated circle
cost from 671 to 693 thread cycles and coincident circles from 1,950 to
1,993. When the distance denominator is one, square the unsigned radius
sum directly. Even the largest two radii sum to only 2^64 − 2 raw units.
The squared distance still uses the full comparison width. Test strict
and inclusive contact at the maximum radius sum and one raw unit on
either side.

**Isolated cost.** Use median Windows thread cycles per call with
tiering disabled. Alternate HEAD and candidate, discarding warmup.
Both probes allocated zero bytes in their timed loops.

| Call | HEAD | Candidate |
| --- | ---: | ---: |
| Central impulse, inverse masses 1 and 1 | 525 | 358 |
| Central impulse, inverse masses 1 and ½ | 528 | 477 |
| Axial circle contact | 3,120 | 256 |
| Axial sphere contact | 3,826 | 1,041 |
| Separated circle | 681 | 393 |
| Coincident circle | 2,060 | 1,766 |

For the impulse probe use four processes per build, each with 16 batches
of 262,144 calls. Use X, opposite unit levers, a 64-raw-unit cache and
relative speeds cycling from −600 to 423 raw units. Compare sums of
impulse and second-body X change. Another build overlapped part of this
diagnostic. All four process medians improved for both inputs.

For geometry, invoke the existing FixedMathSharp `zero-core-contact`
fixture in separate load contexts. Reverse load order and alternate
invocation order over 24 batches of 16,384 calls per case. Both axial
cases improved in every batch, including the large-coordinate versions.
Other sphere medians varied from −0.2% to +2.4% and generally reversed
with load order. Keep those differences inconclusive.

**Which library helped?** Change one assembly at a time with tiering off.
Use a diagnostic runner that samples `QueryThreadCycleTime` around
`Simulate` on logical processor 6. Each entry is the median clash cost
in millions of thread cycles over cycles 2–6. Run the four builds in
table order, then reverse order. The two values show run-to-run variation.

| Dimension | HEAD | Gravitas only | FixedMathSharp only | Both |
| --- | ---: | ---: | ---: | ---: |
| 3D | 46.73 / 43.59 | 46.70 / 41.33 | 43.23 / 45.38 | 39.38 / 41.24 |
| 2D | 47.90 / 45.18 | 42.39 / 43.17 | 45.11 / 43.48 | 38.64 / 38.29 |

The combined change reduced clash cost in both orders. The planar
improvement was visible for each library separately. Individual spatial
effects varied too much to assign a share to each change.

**512 shared sync.** Run `sustain measure melee-3d 512` and its planar
counterpart with ten 64-tick cycles and frame CSV enabled. Use four
fresh processes per build and dimension at .NET defaults and two with
tiering off. Alternate order and repeat runs with detected concurrent
.NET work. Desktop load varied between pairs. Compare within this run.
Keep first growth separate. Values below are nearest-rank medians
in ms over cycles 2–10 and mean physics time per 64 ticks.

| Runtime | Approach end | Clash | Hold / strike | Total | Clashes over 10 ms |
| --- | ---: | ---: | ---: | ---: | ---: |
| Default 3D | 9.33 → 8.28 | 12.11 → 10.55 | 6.81 → 5.88 | 290.42 → 267.00 | 33 → 23 of 36 |
| Default 2D | 9.12 → 9.16 | 11.54 → 9.35 | 6.67 → 5.46 | 193.51 → 167.17 | 33 → 15 of 36 |
| Tiering off 3D | 10.34 → 9.08 | 12.87 → 11.18 | 7.68 → 6.77 | 305.22 → 277.42 | 18 → 18 of 18 |
| Tiering off 2D | 10.67 → 9.03 | 12.82 → 11.34 | 7.93 → 6.77 | 195.92 → 175.39 | 18 → 18 of 18 |

**Repeat physics.** Compare all ticks at default settings before
and after the fifth cycle. Use p50 / p95 / p99 / worst in ms. Check
individual ticks against 10 ms even when the median fits.

| Bodies | Cycles | HEAD | Candidate | Misses | Clash misses |
| --- | --- | ---: | ---: | ---: | ---: |
| 512 3D | 2–5 | 4.33 / 13.30 / 20.25 / 32.60 | 4.35 / 11.77 / 17.82 / 47.73 | 123 → 91 of 1024 | 16 → 14 of 16 |
| 512 3D | 6–10 | 3.89 / 8.27 / 11.10 / 32.02 | 3.72 / 7.11 / 9.76 / 14.03 | 25 → 10 of 1280 | 17 → 9 of 20 |
| 512 2D | 2–5 | 1.17 / 14.24 / 26.35 / 39.18 | 1.21 / 11.27 / 23.49 / 41.59 | 104 → 78 of 1024 | 16 → 13 of 16 |
| 512 2D | 6–10 | 0.99 / 7.86 / 10.74 / 15.75 | 0.98 / 6.19 / 8.78 / 11.24 | 23 → 3 of 1280 | 17 → 2 of 20 |
| 256 3D | 2–5 | 2.31 / 9.68 / 13.51 / 21.29 | 2.58 / 8.85 / 13.43 / 19.37 | 49 → 30 of 1024 | 6 → 5 of 16 |
| 256 3D | 6–16 | 1.66 / 3.63 / 5.05 / 31.28 | 1.63 / 3.10 / 4.38 / 7.81 | 3 → 0 of 2816 | 0 → 0 of 44 |
| 256 2D | 2–5 | 1.00 / 12.55 / 20.14 / 33.66 | 0.85 / 11.56 / 18.74 / 36.86 | 73 → 72 of 1024 | 7 → 7 of 16 |
| 256 2D | 6–16 | 0.44 / 3.21 / 4.71 / 22.81 | 0.45 / 2.74 / 3.98 / 24.90 | 4 → 3 of 2816 | 0 → 0 of 44 |

The candidate reduced total physics time in all eight paired 512-body
runs at default settings. Across 2,304 repeat ticks per dimension, misses
fell from 148 to 101 spatial and 127 to 81 planar. The last planar
approach was effectively flat overall. In cycles 6–10 it fell from
8.42 to 7.14 ms. Clash medians in those later cycles were 11.06 → 9.87 ms
spatial and 10.69 → 8.68 ms planar.

The slowest early holds and clashes still matter. A spatial hold took
47.73 ms and a planar clash took 41.59 ms. Scenario misses above
31.25 ms went from six to seven spatial and eleven to four planar.
All candidate scenario misses occurred before cycle six. The first
clash was slower still at 64.68–68.21 ms spatial and 59.77–65.43 ms
planar. Keep [first use](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
separate from pooled combat. First-cycle physics allocated 7,238,128 B
spatial on both builds and 2,907,360 → 2,907,216 B planar.

**Controls.** Repeat at 256 bodies for 16 cycles with four default
pairs per dimension. The first two spatial pairs recorded 19 → 20
misses. Across all four the count fell from 52 to 30. Total physics
per 64 repeat ticks fell from 137.67 to 130.54 ms spatial and 97.31 to
88.06 ms planar. Both dimensions improved in every pair. The earlier
intermittent 24,624 B difference did not recur in these default samples.

Use two opposite-order pairs with tiering off for short melee. On the
512-body spatial split front, total physics fell from 292.38 to 257.51 ms
and the initial clash from 11.95 to 10.65 ms. At 1,024 shared, total
physics fell from 624.97 to 588.50 ms. Clash order was mixed. The median
hold fell from 16.72 to 14.80 ms, still over budget on all 16 ticks in
both runs. The planar 256-body mass formation at edge 8 recorded
83.19 → 82.06 ms total. Short melee and formation allocation totals
matched their baselines.

Across six tiering-off pairs, median total physics time for each
128-body objective arena and 512-shot continuous volley was 0.5–0.8%
higher. The first spatial arena pairs included a 12.41 ms tick. The
next four pairs favored the candidate. With default tiering the planar
arena total was 116.13 → 129.38 ms across six pairs, with four ticks
over budget per build. Each build ranged from about 89 to over 130 ms.
Spatial volley total was 252.15 → 255.92 ms with 48 misses per build.
The last four pairs favored the candidate. Keep these short controls
inconclusive. All matched traces and had zero second-half physics growth.

**Movement.** Four tiering-off pairs at 512 recorded median commanded
ticks of 2.73 → 2.76 ms with no misses. At 1,024 the candidate took
longer in all four runs. Median total physics was 975.87 → 1,004.76 ms,
commanded ticks 6.51 → 6.70 ms and misses one → seven. In the pinned
diagnostic the measured world's 192 ticks took fewer simulation-thread
cycles in both orders, 3.79 → 3.62 and 3.76 → 3.56 billion.
With default tiering one pair improved from 1,070 to 999 ms and
the other went from 845 to 926 ms. Total misses were 13 → 12. All
movement traces and allocation totals matched. Recheck 1,024 under
[formation movement](capacity-movement-evidence.md#formation-layouts) on an idle host with the
same CPU placement for wall time and thread cycles. The contradictory
movement controls leave the effect on this workload open.

**Verification.** The new boundary cases passed on the committed
sources before acceptance. Windows x64 Release and ReleaseLean passed
10,357 and 10,217 Gravitas tests, 7,766 and 7,744 FixedMathSharp core
tests and 49 Chronicler integration tests in each profile. Both libraries
covered all reported lines, branches and executable methods. The 14
shared fixture captures matched both profiles and the previous run.
All 640 sustained frames per dimension matched HEAD in Release and Lean.
Repeat physics allocated zero bytes. Keep the patches, manifests, raw
frames and probe settings together under `artifacts/melee-1e6e3fba`.
The manifests identify the source bases. The patches identify changes
relative to those revisions.

<a id="melee-motion"></a>

#### Spatial velocity application and motion refresh

**2026-12-30 · [GRV-Benchmark-058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Measure Gravitas `8dbdf7e3` with its pinned FixedMathSharp `e6f8fd3d`
before editing. Use the [same melee front](#melee-central-response),
Windows x64, .NET SDK 10.0.405 and CI source dependencies. Keep the
Release runner and swap only the two library assemblies. Alternate
process order. Exclude exploration, counters and replay from wall times.

**What changed.** In the 512-body spatial clash, all 13,256 prepared
velocity changes had zero projected angular delta. Of those, 12,744
changed linear velocity. Return unrestricted vectors directly, preserve
spin when the projected angular delta is zero and prepare both endpoints
before committing either. Pass the normal result by reference, skip
normalization checks on ineligible axes and build diagnostic vectors
only for enabled events. Keep the six passes and [immediate speed
limits](../../site/guides/COLLISION_RESPONSE.md).

The tick made 13,768 speed calculations including integration. It saw
2,333 distinct squared speeds. No velocity cache was added.
FixedMathSharp now starts integer Newton iteration with a shift, stops
on the floor root and recovers any remaining 16 bits from the remainder.
Keep the large-remainder adjustment and strict rounding threshold. A
first version slowed exact squares. Skipping the extension division
on a zero remainder addressed that cost.

**Arithmetic controls.** In an isolated raw-value probe with tiering
off, replay the clash inputs and separately cycle exact squares of
integers 1–128. Compare the median of five batches of about 400,000
calls after warmup, reversing order. The clash sample took 65.59 → 28.51 ns
per call, exact squares 26.98 → 22.68 ns and a constant input of one 21.24 → 9.87 ns.
These include delegate overhead. BenchmarkDotNet's default
`Fixed64ArithmeticBenchmarks.Sqrt` job over 256 positive inputs took
20.29 → 5.345 µs without managed allocation. Repeat on other CPU
architectures before extrapolating integer division costs.

**Spatial attribution.** Compare medians within cycles 6–10 in two
opposite orders with tiering off. The instrumented clash had 5,864
normal evaluations in both builds. Speed and limit work across the
tick took 1.49–1.51 → 0.92–0.93 ms. Preparing both endpoint velocities
took 0.32 → 0.22–0.23 ms. Applying normal impulses took 2.75–2.78 →
2.08–2.10 ms. The full discrete response took 7.60–7.64 → 6.67–6.74 ms.
These counters overlap.

Change one assembly at a time on logical processor 6 with tiering
off. Use the median of four process medians over cycles 2–6 in millions
of thread cycles per clash. Run HEAD, math alone, Gravitas alone and
both, then reverse. Repeat with Gravitas alone, HEAD, both and math
alone, then reverse. Costs were 38.06 on HEAD, 37.25 with math alone,
37.75 with Gravitas alone and 34.14 combined. The combined clash
improved in all four pairs. Whole-cycle costs changed direction with
run order. Treat the components as overlapping contributions.

**Sustained fights.** Run `sustain measure melee-3d 512` and the
planar counterpart for ten cycles, then replay separately. Use ten
default-runtime pairs and two pairs with tiering off. At 256 bodies
use four default pairs of 16 cycles. Separate the first encounter.
Times are nearest-rank medians in ms except mean total physics per
64-tick cycle. Misses count individual physics ticks above 10 ms.

| Bodies and runtime | Last approach | Clash | Strike and hold | Cycle | Clash misses | All misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 512 spatial, cycles 2–10 | 7.14 → 6.92 | 9.30 → 8.32 | 5.17 → 5.20 | 236.36 → 242.29 | 32 → 21 / 90 | 163 → 201 / 5,760 |
| 512 planar, cycles 2–10 | 9.12 → 8.59 | 8.92 → 8.32 | 5.22 → 5.18 | 159.60 → 160.69 | 31 → 29 / 90 | 171 → 200 / 5,760 |
| 512 spatial, cycles 6–10 | 6.92 → 6.49 | 8.75 → 7.99 | 4.84 → 4.85 | 207.82 → 204.46 | 5 → 1 / 50 | 5 → 1 / 3,200 |
| 512 planar, cycles 6–10 | 7.01 → 6.57 | 8.36 → 7.79 | 4.91 → 4.97 | 126.52 → 125.26 | 0 → 0 / 50 | 1 → 0 / 3,200 |
| 512 spatial, tiering off, cycles 2–10 | 8.47 → 7.69 | 10.50 → 9.52 | 6.04 → 6.04 | 258.77 → 252.05 | 18 → 4 / 18 | 22 → 5 / 1,152 |
| 512 planar, tiering off, cycles 2–10 | 8.94 → 8.60 | 10.68 → 9.98 | 6.51 → 6.50 | 168.22 → 165.92 | 18 → 9 / 18 | 19 → 9 / 1,152 |
| 256 spatial, cycles 2–16 | 3.52 → 3.15 | 4.53 → 3.84 | 2.49 → 2.33 | 132.41 → 120.55 | 6 → 5 / 60 | 32 → 25 / 3,840 |
| 256 planar, cycles 2–16 | 3.58 → 3.42 | 3.90 → 3.60 | 2.06 → 2.06 | 87.59 → 85.58 | 10 → 8 / 60 | 71 → 79 / 3,840 |

**Timing tradeoff.** In the unpaced 512-body spatial runs, the first
clash median fell from 62.89 to 51.88 ms. Mean first-cycle physics fell
from 947 to 886 ms and the second cycle rose from 378 to 438 ms. The
first two cycles together took about 1,324 ms on both builds. All ten
pairs lost time in cycles 2–5. Nine gained in cycles 6–10. Including
first use, the average cycle took 307.39 → 306.69 ms spatial and
216.19 → 215.52 ms planar.

Across cycles 2–10 spatial p95/p99/max went from 8.63/12.83/28.22
to 8.76/14.66/28.28 ms. Planar went from 8.32/17.22/43.38 to
8.63/14.43/39.11 ms. Strike and hold accounted for 107 → 141 spatial
and 109 → 144 planar misses. Scenario overruns above 31.25 ms fell
from 16 to 9 and 18 to 13 respectively. The timing shift is consistent
with [runtime promotion](capacity-startup-evidence.md#phase-9). The measurements do not identify
a compilation event.

**32 Hz check.** Use four fresh process pairs per dimension at default
settings for six cycles of 512 bodies. Keep all eight warmup ticks.
Before each command, sleep to an absolute tick schedule from frame one,
rounding positive waits up to the next millisecond. Never skip late
steps. Record completion against the next deadline after observation.
The modified runner reproduced all work rows and terminal hashes.
The following counts cover cycles 2–6.

| Dimension | Median clash (ms) | Clash misses / 20 | All physics misses / 1,280 | Physics per cycle (ms) | Late finishes / 1,280 |
| --- | ---: | ---: | ---: | ---: | ---: |
| Spatial | 9.58 → 8.55 | 6 → 2 | 23 → 18 | 248.58 → 245.94 | 3 → 6 |
| Planar | 8.87 → 8.30 | 3 → 2 | 16 → 14 | 151.82 → 150.52 | 9 → 5 |

Spatial first-cycle physics averaged 837 → 794 ms and second-cycle
physics 266 → 264 ms. The unpaced second-cycle loss did not recur.
First-cycle late finishes went from 102 to 93 spatial and stayed at
96 planar out of 256. Deadline misses include the wake delay. This
synthetic loop omits host gameplay and cannot establish capacity.

**Controls.** In two opposite-order short comparisons with tiering off,
split-front impact at 512 averaged 10.20 → 9.16 ms. Shared impact at
1,024 averaged 24.83 → 21.47 ms, still more than double the cap.
Planar volley totals averaged 88.45 → 86.87 ms, planar arena
79.10 → 79.43 ms, spatial arena 90.33 → 88.60 ms and planar
formation 83.30 → 82.87 ms. The first two 512-shot spatial volleys
averaged 183.62 → 192.29 ms total. Across six pairs with tiering
off the median was 183.50 → 182.42 ms and neither build missed.
At runtime defaults the median of twelve short runs rose from
193.50 to 221.52 ms and misses rose from 44 to 90. Keep this
[volley control](capacity-volleys-evidence.md#volley-density) separate from steady projectile
work. In four of those launches include the individual library
swaps. Median totals were 197, 209, 188 and 223 ms for HEAD,
math alone, Gravitas alone and both. Each run matched the trace
and 2,284,944 physics bytes, all in the first half.

In a separate inlining trial, run all six orders of HEAD, the candidate
and a variant without the square-root inlining hint. Short volley totals
reversed direction (248, 227 and 221 ms median respectively) but misses
still rose from 32 to 40 and 48. Over ten spatial fights per process,
including first use, those builds missed 318, 361 and 342 physics ticks
out of 3,840. Removing the hint did not resolve both losses. Keep the
original hint.

Recheck propagation with four default-runtime pairs of
`sustain measure volley-3d 512` for ten cycles and a separate
`sustain replay volley-3d 512` pair. In cycles 2–10 mean physics per
cycle was 182.46 → 181.17 ms, median impact 16.88 → 16.68 ms and
total misses 160 → 143 out of 2,304. Repeat physics allocated zero
bytes and replay matched. Keep the short-launch tradeoff open under
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).
The longer runs still exceed budget.

For 1,024 moving actors, measure the same 192 steps on logical
processor 6 with tiering off. Simulation-thread cycles fell
from 3.31 to 3.23 and 3.29 to 3.26 billion. Mean elapsed physics fell
from 931 to 912 ms. Misses across the two runs fell from two to one.
With normal placement and tiering the two totals were 767 → 759
and 791 → 758 ms. Neither build missed the cap. At 512 with tiering
off the total averaged 402 → 397 ms with one candidate miss.
Keep movement as a control.

**Verification.** Both FixedMathSharp targets matched the committed
raw results on 9,240,608 inputs, including the three sampled ticks.
Windows x64 Release and ReleaseLean passed 10,358 and 10,218 Gravitas
tests, 7,779 and 7,757 FixedMathSharp tests and 49 Chronicler integration
tests per profile. Both libraries covered every reported line, branch
and executable method. The 14 shared replay fixtures matched prior
captures and each other. Every one of the 640 sustained frames in
each dimension matched HEAD across Release and Lean. Repeat physics
allocated zero bytes. At 512 the initial six default pairs matched setup and
first-cycle physics allocations at 4,615,072 and 7,238,128 B spatial,
3,028,848 and 2,907,216 B planar.
Local evidence is under `artifacts/melee-8dbdf7e3/`.

<a id="sustained-melee-512"></a>

#### Sustained melee at 512 bodies

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Start with `433693fa` and its CI source revisions (FixedMathSharp
`142a0ddc`, SwiftCollections `a2e6b27f`, GridForge `f5d025eb` and
Chronicler `9cf9296f`). Use Windows x64 Release, SDK 10.0.405, .NET
10.0.16, i7-9700K, High performance, default JIT and normal scheduling.
Check the loaded modules. For the planar comparison replace only
`Gravitas.dll` in a copy of the original runner.

**Protocol.** Follow [sustained load](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery).
Set `GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES=250`
and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES` to 0 or 520. Run
`sustain measure melee-2d 512` and `sustain measure melee-3d 512` in fresh
processes. Repeat with `replay` in place of `measure`. At 256 bodies,
time only rehearsed entry and replay both starts. Rehearsal runs
eight encounters in a disposable world. Each
new match has eight quiet ticks, then 16,000 ticks at a simulated
32 Hz without pacing. Keep one shared front, synchronized strikes,
movement and six solver passes. Physics has 10 ms. The scenario adds
commands and queries, with the entire 31.25 ms available. Observation,
replay and host gameplay sit outside those windows.

**Budget comparison.** Each row is one 16,000-tick launch with rehearsal.
Report nearest-rank p99 for 1,000 strike and 3,000 hold ticks, including
the opening encounter. The 250 clashes are a burst sample. Times are
milliseconds. The last column shows scenario overruns, peak backlog and
the longest recovery in ticks. Every completed run cleared its backlog.

| Bodies and build | Physics p99 / max | Misses / longest | Clash median / max / misses | Strike / hold p99 | Scenario misses / peak / recovery |
| --- | ---: | ---: | ---: | ---: | ---: |
| 512 spatial HEAD | 10.21 / 38.09 | 177 / 4 | 9.71 / 19.76 / 99 | 10.90 / 10.30 | 4 / 37.91 / 4 |
| 512 spatial HEAD | 9.26 / 78.96 | 106 / 3 | 8.47 / 16.95 / 35 | 10.94 / 9.80 | 10 / 47.81 / 3 |
| 512 planar HEAD, pair 1 | 9.56 / 52.27 | 107 / 6 | 9.46 / 21.26 / 66 | 9.89 / 9.38 | 3 / 21.05 / 2 |
| 512 planar hash, pair 1 | 9.68 / 42.50 | 132 / 5 | 9.06 / 14.25 / 83 | 9.90 / 9.68 | 4 / 15.65 / 2 |
| 512 planar HEAD, pair 2 | 8.44 / 42.22 | 43 / 3 | 8.16 / 15.29 / 14 | 9.44 / 8.75 | 3 / 13.52 / 1 |
| 512 planar hash, pair 2 | 9.57 / 55.15 | 123 / 9 | 9.09 / 29.62 / 84 | 9.19 / 9.47 | 6 / 64.17 / 5 |
| 512 planar HEAD, pair 3 | 8.39 / 59.11 | 27 / 1 | 8.29 / 13.69 / 15 | 8.52 / 8.12 | 2 / 37.35 / 3 |
| 512 planar hash, pair 3 | 8.85 / 26.51 | 80 / 3 | 7.93 / 21.10 / 36 | 10.43 / 9.41 | 0 / 0 / 0 |
| 512 planar HEAD, pair 4 | 9.66 / 42.83 | 116 / 8 | 9.28 / 42.83 / 58 | 10.86 / 10.69 | 6 / 18.35 / 3 |
| 512 planar hash, pair 4 | 8.41 / 29.42 | 40 / 5 | 8.13 / 19.63 / 17 | 9.14 / 8.32 | 0 / 0 / 0 |
| 512 planar HEAD, pair 5 | 9.35 / 17.43 | 74 / 2 | 9.47 / 12.84 / 62 | 8.86 / 8.52 | 0 / 0 / 0 |
| 512 planar hash, pair 5 | 7.10 / 9.46 | 0 / 0 | 7.23 / 9.32 / 0 | 6.26 / 5.89 | 0 / 0 / 0 |
| 512 planar HEAD, pair 6 | 9.75 / 19.46 | 131 / 2 | 9.83 / 13.52 / 109 | 9.59 / 8.94 | 0 / 0 / 0 |
| 512 planar hash, pair 6 | 7.94 / 15.28 | 13 / 2 | 7.82 / 11.32 / 6 | 7.67 / 7.56 | 0 / 0 / 0 |

**Decision.** Keep the planar hash change for lower typical cost.
Leave 058 open in both dimensions. Across 96,000 ticks per build,
mean physics per 64-tick encounter fell from 143.34 to 128.81 ms.
Mean scenario time fell from 160.82 to 147.18 ms. Median strike and
hold times improved in every pair. Overall physics p99 fell from
9.22 to 8.64 ms. Physics misses fell from 498 to 388 and scenario
overruns from 14 to 10. The worst backlog rose from 37.35 to 64.17 ms,
clearing in five ticks instead of three.

Across 1,500 planar clashes the median fell from 8.95 to 7.91 ms and
misses fell from 324 to 226. Clash p99 stayed near 12.8 ms (12.81 →
12.87). Spatial strike p99 also exceeded 10 ms on both runs. A good
overall p99 can hide a recurring missed budget at first contact.

Run HEAD first on odd pairs and the change first on even pairs.
Exclude detected concurrent .NET jobs from timings. Polling every
two seconds can miss shorter jobs and other load. The first three
pairs had more physics misses with the change and higher sampled
machine utilization (48–52% versus 31–40%). The last three had fewer
misses with similar or lower utilization. In pair 4 both averaged
42.7%. Mean physics fell from 145.90 to 125.16 ms. Treat differences
in rare stalls as unresolved. The initial two planar HEAD references
before profiling had 159 and 33 misses, including 67 and 13 clashes.

**Recovery and first use.** Rehearsed 512-body physics allocated
2,906,592 B planar and 7,237,800 B spatial in the first encounter.
Physics and scenario allocated zero bytes in encounters 2–250.
Measured collections were 0/0/0 planar and 1/0/0 spatial. The shared
comparer added 24 B once during startup. Rehearsal through match
warmup took 2.61–3.13 seconds planar and 4.02–4.16 seconds spatial.
At 256, planar physics p99 fell from 3.62 to 3.29 ms. Spatial HEAD
recorded 4.71 and 3.77 ms. One earlier experimental 256-body run
terminated in contact response. See [215](../issue-tracker.md#grv-issue-215).

With direct entry, spatial HEAD missed 137 and 61 times. The planar
16,000-tick controls missed 421 times on HEAD and 73 with the hash.
Those launches were separated by other jobs and had different loads.
For a closer first-use check, set `GRAVITAS_STRATEGY_SOAK_CYCLES=3`
and rehearsal to zero. The first encounter improved in all six paired
comparisons (median physics 754 → 672 ms). Both builds still missed
a median of 20 ticks out of 64. Keep [first use](capacity-startup-evidence.md#early-combat) separate.

**Choosing a planar change.** Run `melee-2d 512 shared sync` in
fresh processes with alternating order. This times 57 ticks in the
third world after two checks. Keep that result separate from one long
match. Each row uses its own HEAD control. The columns give median
total physics time in milliseconds, faster comparisons, physics misses
and scenario overruns across twelve pairs.

| Planar experiment | HEAD → change | Faster | Physics misses | Scenario overruns |
| --- | ---: | ---: | ---: | ---: |
| Hash and early duplicate check | 181 → 215 | 3/12 | 27 → 82 | 7 → 1 |
| Also use collider links and skip visited cleanup prefix | 201 → 263 | 3/12 | 56 → 124 | 3 → 1 |
| Hash alone, retained | 205 → 143 | 10/12 | 46 → 4 | 6 → 2 |

The first two variants cut mean rehearsed physics per encounter from
132.53 to 104.80 ms over four paired launches and from 137.12 to
103.87 ms over two respectively. The second also improved the first
direct encounter (755 to 586 ms). Both slowed the short shared case
on confirmation. Three diagnostic pairs with tiering disabled reversed
the first variant's result (170 to 129 ms). This does not isolate a
compiler cause. Leave deployment settings with the host.

Screening changes separately over ten rotating comparisons favored
the hash alone (9 wins), followed by the cleanup skip (7) and
collider lookup (6). Keep dispatch, registration, response validation
and cleanup unchanged. Revisit those costs only with a new
early-execution control and the same long runs.

**Why the planar hash changed.** Sample the stepping thread in a
separate 64-cycle run after rehearsal. Use the [early combat](capacity-startup-evidence.md#early-combat)
EventPipe method, counting the innermost resolved Gravitas frame.
During hold, 374 of 2,154 planar samples landed in
`TryAddExistingResponsePair`. A body can revisit a contact that its
neighbor and the broad phase have already processed.

In disposable builds, count slot reads inside the processed set's
insert and lookup loops and the live dictionary's `FindEntry`.
Reset after each cleanup. On the second encounter's first strike
(tick 82), the 1,654 processed keys included misses as well as 892 contacts.
All 1,784 visits during response expansion were repeats. The default
integer hash folds the packed IDs together with XOR, so pairs like
(0, 1) and (2, 3) start in the same slot.

| Frame 82 | Calls before → after | Slots examined before → after | Longest probe before → after |
| --- | ---: | ---: | ---: |
| Processed set | 3,438 → 3,438 | 443,162 → 6,217 | 536 → 21 |
| Active dictionary lookups | 5,222 → 5,222 | 512,132 → 512,132 | 311 → 311 |

Use SwiftCollections' two-integer hash only for the processed set.
That set answers membership questions and replay records its count.
Compare the complete 64-bit key for equality. Leave the live dictionary
alone because separation callbacks can observe its slot order.

**Spatial follow-up.** At impact, `CalculateImpulse` accounted for
57 of 315 stepping-thread samples. During hold,
`CalculateCullScore` accounted for 357 of 2,334, candidate distribution
351 and voxel coverage 293. Count calls to `GetCullDistanceStep`
on non-contact pairs. Across three encounters each impact and first
strike repeated the calculation 762 times, always returning 10.
Measure the share due to grid selection and step arithmetic before
considering reuse. Preserve changes to the first active grid or
distance maximum, distributor order and every recorded cull counter.

**Work and replay.** At 512, each of 1,000 strike ticks scanned all
512 actors, returned 1,276 ordered overlaps and resolved 512 strikes.
During strikes and holds, all 512 received commands and stayed awake,
256 faced opponents directly and none changed X/Z position between ticks.
Every quiet sample had zero awake bodies and zero unit contacts. Direct
and rehearsed replay agreed in both dimensions. At 256 and 512 bodies,
the planar change matched every HEAD row, including cell occupancy
and query order. The 512-body replay
digests were `67c690f289d998c147339877e2399643` planar and
`70d92d9c3a1d6956ed34464b557a8f90` spatial. Peak residual and slot
displacement stayed below 0.01844 and 0.01063 units respectively.
Spatial floor checks passed, including contact while awake.

At the first, middle and final recovery checkpoints, the original
rehearsed matches retained about 8.17 MB planar and 14.15 MB spatial
after forced collections, including observation storage. Both retained
three active partitions, with one additional retained partition in 3D.
Each replay released its worlds and reproduced the opening cycle in a
fresh context. Keep these checks outside timing.

**Short controls.** Median total physics across the 57 measured
ticks is in milliseconds. At 512 the first four split comparisons
were inconclusive (212 → 231 ms, two wins). Twelve new comparisons
favored the change (202 → 172 ms, eight wins). Physics misses fell
from 29 to 19 in that repeat. Both had three scenario overruns.

At 1,024 the two opposite-order planar comparisons per front gave
461 → 408 ms shared and 453 → 390 ms split. On spatial HEAD, shared
and split clashes took 11.35/11.77 and 8.48/9.70 ms at 512, then
22.12/24.43 and 19.06/32.20 ms at 1,024. Keep 1,024 as a stress test.
The neighboring `volley-2d 128 sync continuous` median was close
(94 → 92 ms, two wins in six, no scenario overruns).

**Validation.** Windows Release and ReleaseLean passed 10,358 and
10,218 tests with full reported coverage. Linux x64 under WSL passed
199 focused tests per profile. The 14 shared fixtures agreed across
those four x64 lanes. ARM64 remains outside this local comparison.
Local logs, launch summaries, probes and the isolated process failure
are under `artifacts/melee-433693fa/`.

<a id="spatial-culling"></a>

#### Spatial culling during dense melee

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Start with `5527d590` and the same CI revisions, Windows x64 Release
runner and default JIT as the [512-body comparison](#sustained-melee-512).
Run HEAD first. Exclude the first 16,000-tick timing from comparisons
because it overlapped another .NET job. Use it to check work. Replace
only `Gravitas.dll` in a copy of the runner for the measured change.

**What the profile meant.** On HEAD, 331 of 2,095 hold samples landed
in `CalculateCullScore`. Across the trace, most of its samples returned
from monitor entry. Sampling there can overstate the cost. It does
not establish lock contention. The [pair dispatch contract](../../site/guides/COLLISION_BROAD_PHASE.md#pair-culling)
already serializes checks within one world. Keep the 0, +1, −1 sequence
on that world's collision service and advance it once per enabled
distance check, including shortcuts. Independent worlds share no counter.

**What can be skipped.** In a disposable build count scoring calls,
signed integer distance deltas, biases, distance steps and relative
velocity components. Over 18 encounters all 306 impact, strike and hold
ticks scored 762 separated pairs apiece. Every step was 10.

- A nonpositive delta divided by any positive step, plus a nonpositive
  bias, clamps to zero. This avoids 508 grid selections and step
  calculations per tick. Read the live grid and limit on the other 254.
- If each relative velocity component has magnitude at most 0.5,
  squared speed is at most 0.75. Integer speed is zero. This skips
  508 magnitudes per tick. Retain the exact magnitude for larger
  components. Time since contact can still contribute to the counter.

The split probe put grid selection near the cost of reading the timer.
The fixed-point step arithmetic cost more. A separate trial caching
the step by grid edge and distance maximum saved about another 9 ns
per score under load. That would be around 0.007 ms over 762 calls.
Keep the simpler calculation without cache state.

**Isolated cost.** Repeat both scores 30 times on every 53rd pair
within each tick, alternating which runs first. Thirty calls return
each distributor to its starting position. Then score the pair normally.
After four of 24 encounters, take the median per-call time across ticks
with samples. It fell from 81.67 to 41.67 ns overall, 81.43 to 45.48 ns
at impact and 81.67 to 42.14 ns during strikes and holds. Repeating
one input favors hot data. Keep these estimates separate from tick time.

In two more disposable processes, switch the implementation for whole
encounters in ABBA then BAAB order, inverting the order on the second
launch. Discard 16 of 96 encounters. Mean stepping-thread cycles fell
2.00% and 2.32% overall. The clash alone rose 2.02% in one and fell
5.43% in the other. Both runs produced the same work and terminal state.

**Sustained comparison.** Run `sustain measure melee-3d 512` with
520 rehearsal frames and 250 encounters. Alternate HEAD first and
change first in separate processes. Exclude the pair if either process
overlaps another detected .NET job. Two-second polling can miss short
jobs and other load. Each row compares HEAD → change over 16,000 ticks
per build. Times are milliseconds. Misses use 10 ms for physics and
31.25 ms for the scenario.

| First build | Mean physics per encounter | Physics p99 | Physics misses | Clash median | Clash misses | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| HEAD | 199.34 → 191.33 | 7.56 → 7.42 | 8 → 5 | 7.66 → 7.49 | 4 → 2 | 0 → 1 |
| Change | 197.23 → 199.05 | 7.62 → 7.66 | 4 → 7 | 7.71 → 7.73 | 3 → 3 | 0 → 0 |
| HEAD | 216.32 → 204.46 | 8.24 → 7.93 | 49 → 26 | 8.09 → 7.91 | 21 → 10 | 0 → 1 |
| Change | 197.70 → 206.38 | 7.61 → 7.99 | 2 → 19 | 7.68 → 7.99 | 2 → 6 | 0 → 0 |

Across 64,000 ticks per build, mean physics per encounter was
202.65 → 200.31 ms. Physics misses went from 63 to 57 and clash
misses from 30 to 21 out of 1,000. In all four pairs the second
process ran faster with lower sampled machine utilization. Only
the change exceeded the scenario ceiling, once on a strike (65.45 ms)
and once during withdrawal (36.27 ms). Backlogs cleared within two
ticks. Keep the simpler scoring work. A repeatable gain in whole
fights or a change in rare stalls remains unproven.

Opening physics allocated 7,237,800 B on both builds. Physics and
scenario allocated zero bytes in encounters 2–250. Load through match
warmup fell 64 B across two worlds in each timed comparison. The
separate replay showed the intermittent 24,624 B spread during match
warmup, partly offset by that 64 B saving. Keep it separate from
recurring physics costs.

**Controls.** Use fresh processes and reverse the order after each
comparison. At 256 bodies with rehearsal and 48 encounters, mean physics
per encounter fell from 101.76 to 93.83 ms and 98.16 to 91.25 ms.
At 512 without rehearsal, eight pairs of four encounters showed
similar mean physics per encounter (462.88 → 463.30 ms, three faster
comparisons). Physics misses rose from 473 to 492 out of 2,048 ticks
per build, including 20 → 24 of 32 clashes. Scenario overruns fell
from 69 to 62. Both builds missed every clash in the first two
encounters. In the third the median was 10.16 → 10.46 ms (four → seven
misses) and in the fourth 8.96 → 8.44 ms (zero → one). Compare the
same encounter on each launch when revisiting [early execution](capacity-startup-evidence.md#early-combat).

For `melee-3d <size> <front> sync`, the median total physics time
across 57 ticks changed as follows. All traces and work matched.

| Bodies and front | HEAD → change (ms) | Faster comparisons |
| --- | ---: | ---: |
| 512 shared | 212.74 → 208.73 | 3/6 |
| 512 split | 239.95 → 224.09 | 1/2 |
| 1,024 shared | 445.95 → 435.27 | 5/6 |
| 1,024 split | 480.39 → 426.56 | 2/2 |

At 1,024 the first two shared-front clashes cost more (17.68 → 19.31
and 21.72 → 22.31 ms). Four more pairs brought the comparison to three
faster clashes out of six, median 18.78 → 18.32 ms. Both builds missed
the physics budget on all six clashes. Keep 1,024 as a stress test.

**Correctness.** Compare the old and new counters on every scored pair
using separate distributors in a disposable build. All 1,550,872 decisions
matched across 24 encounters. Separately run `sustain replay melee-3d 512`
with 520 rehearsal frames and 250 encounters. Every recorded row matched
HEAD, including order and state, with replay digest
`70d92d9c3a1d6956ed34464b557a8f90`. Windows Release and ReleaseLean
passed 10,362 and 10,222 tests with full reported line, branch and
executable method coverage. Linux x64 under WSL passed 145 focused tests
per profile. All 14 shared fixtures matched across the four x64 lanes.
ARM64 and NativeAOT were outside this comparison. Local evidence is
under `artifacts/melee-5527d590/`.

**Next.** On HEAD, impulse calculation accounted for 62 of 268 clash
samples. Candidate distribution accounted for 297 of 2,095 hold samples.
Time each directly before deciding which work to remove.

<a id="spatial-refinement"></a>

#### Spatial partner filtering and impulse refinement

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Run `cd60337b` first using the [same stack](#spatial-culling). On
Windows x64 Release with default JIT, run `sustain measure melee-3d 512`
with 520 rehearsal frames, eight warmup frames and 250 encounters of
64 ticks. The initial run missed the 10 ms physics budget on 10 of
250 clashes. The median was 7.87 ms and p99 was 11.47 ms. Repeat in
alternating process order, replacing only `Gravitas.dll` in a copy of
the runner. Exclude a pair if another active .NET job is detected.

**Where the time went.** In a separate 64-encounter trace, 38 of 280
clash samples landed in impulse calculation and 24 in contact creation.
During the hold, 389 of 2,118 landed in candidate dispatch, 252 in voxel
publication and 241 in collection and distribution outside dispatch.
In a disposable build, time these stages separately. At the clash,
collection took about 0.62 ms, dispatch 1.74 ms including 0.20 ms of
sorting, and island solving 4.70 ms including 2.85 ms of refinement.
Use these instrumented medians to select work only.

- **Partner checks.** After a seventh link in either direction, the
  old filter sent every separated candidate to an exact lookup. Include
  both directions in the [mask](../../site/guides/COLLISION_BROAD_PHASE.md#pair-culling)
  while each table fits its initial 32-slot scan budget. Count holes
  and keep the conservative fallback above that limit. A possible
  match still needs an exact check. At the clash and during pressure,
  64,688 separated candidates led to 2,850 exact partner checks
  instead of 14,582. All 2,166 nominations remained. Grouping targets
  in blocks of four, eight or sixteen added scratch and bounds work
  for little further gain.
- **Changing contacts.** The [spatial solver](../../site/guides/COLLISION_RESPONSE.md)
  already knew when a single row had compact moment arms, no friction
  and no bounce. Reuse those arms and read the latest velocities and
  stored impulse on every refinement. Keep the existing impulse math,
  paired velocity checks, fallback for wide arithmetic and all six
  passes. Full preparations at the clash fell from 5,864 to 1,404 and
  on the preceding tick from 3,816 to 1,276. Strike and hold stayed
  at 1,404. These are median counts over encounters 5–24.

**Isolate the two changes.** In a disposable build rotate the four
variants once per encounter, with all four in every group of four.
Reverse the starting order in a second process. Drop the first 16 of
96 encounters in each. Median stepping-thread cycles per clash, in
millions, were as follows. The two processes matched work and final state.

| Run | Reference | Partner mask only | Refinement only | Both |
| --- | ---: | ---: | ---: | ---: |
| 1 | 27.51 | 26.76 | 25.77 | 25.09 |
| 2 | 27.76 | 26.60 | 26.65 | 25.34 |

Together they saved about 9% at the clash. Across all ticks the
mask alone had the lowest mean cycle count in both processes.
Refinement alone cost slightly more across the encounter. Keep both
for the clash reduction and compare the combined change with the
unmodified runner below.

**Sustained 512.** Exclude the first pair because both runs overlapped
other .NET jobs. The next two pairs each measured 16,000 ticks per
build with no such overlap. Times below are physics milliseconds,
reference → change. Misses count ticks over 10 ms.

| First process | Mean per encounter | Last approach median | Clash median / p99 | Clash misses | All misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Reference | 211.79 → 186.13 | 6.41 → 5.62 | 8.03 / 10.74 → 6.92 / 8.50 | 7 → 1 | 18 → 2 |
| Change | 192.55 → 184.70 | 6.17 → 5.63 | 7.65 / 9.98 → 6.95 / 9.05 | 2 → 1 | 2 → 3 |

Across 500 clashes per build, pooled p99 fell from 10.43 to 8.63 ms.
Strike and hold p99 fell from 6.96 to 6.20 and 6.64 to 6.17 ms.
Mean physics per encounter fell 8.3% overall. The first reference ran
under higher CPU load. In reverse order the saving was 4.1% and hold
p99 rose from 6.05 to 6.15 ms. The change still missed twice on
approach, twice at impact and once during the hold. Neither build
exceeded the 31.25 ms scenario ceiling. Both allocated 7,237,800
physics bytes in the opening encounter and zero physics or scenario
bytes thereafter. The second reference allocated an extra 24,624 B
during load through match warmup. Keep that intermittent cost separate.

**Short fights.** For `melee-3d <size> <front> sync`, time the third
world after two trace checks. Compare median physics milliseconds
across 57 ticks and on the clash alone. All work and traces matched.

| Bodies and front | Total | Clash | Faster totals |
| --- | ---: | ---: | ---: |
| 512 shared | 207.45 → 199.02 | 9.47 → 8.78 | 4/4 |
| 512 split | 199.65 → 196.47 | 8.20 → 7.83 | 1/2 |
| 1,024 shared | 436.62 → 418.19 | 19.12 → 16.16 | 4/4 |
| 1,024 split | 431.07 → 406.66 | 17.34 → 15.10 | 2/2 |

Every 1,024-body clash missed 10 ms. In all twelve 1,024-body runs
the only scenario overrun came on frame 22, the second synchronized
strike. Across builds and fronts the median time outside the physics
step was 10.81, 27.97, 9.68 and 9.63 ms on frames 18, 22, 26 and 30.
Each scan had 1,024 requests and the same hit count within its front.
Separate commands, overlap queries and runtime activity on those four
frames before attributing the spike. Keep 1,024 as a stress workload.

**Controls.** At 256 bodies over 48 rehearsed encounters, mean physics
per encounter fell from 90.25 to 87.60 ms and 92.92 to 88.08 ms.
For `volley-3d 512 sync auto`, total physics over 128 measured ticks
fell from 231.45 to 227.72 ms and 253.85 to 212.25 ms. The first peak
rose from 20.28 to 20.98 ms and the second fell from 21.69 to 14.45 ms.
The volley trace and 2,284,944 physics bytes matched in all four runs.

**Cold entry.** At 512 with no rehearsal and four encounters per
launch, scenario overruns rose from 32 to 33 after four pairs and
61 to 66 after eight. Extend to 24 pairs (6,144 ticks per build).
Mean physics per encounter was 457.31 → 457.00 ms. Clash misses fell
from 72 to 62 of 96, but total physics misses rose from 1,395 to
1,469. The first withdrawal and settle accounted for 67 extra misses.
The change had fewer physics misses in 12 pairs and more in 12.
It averaged 0.67 fewer running second and 6.83 more running first.
Scenario overruns were 177 → 178. Median peak backlog fell from
110.83 to 105.59 ms and the longest recovery grew from 19 to 20 ticks.
Both cleared all debt. Keep cold performance inconclusive. Compare
the first withdrawal and settle against tier promotion and scheduling
under [early execution](capacity-startup-evidence.md#early-combat) before claiming a startup gain.

**Verification.** All 16,000 rows of `sustain replay melee-3d 512`
matched the reference, including state and order. Replay digest
`70d92d9c3a1d6956ed34464b557a8f90` was unchanged. Windows Release and
ReleaseLean passed 10,369 and 10,229 tests with full reported line,
branch and executable method coverage. Linux x64 under WSL passed 442
focused tests per profile. All 14 shared fixtures agreed across the
four x64 lanes. ARM64 and NativeAOT were outside this comparison.
Local evidence is under `artifacts/melee-cd60337b/`.

<a id="planar-refinement"></a>

#### Planar clashes and retained neighbors

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Start at `48c5309a` with the [spatial comparison](#spatial-refinement)
runner, CI revisions and default JIT. Run `sustain measure melee-2d 512`
with 520 rehearsal frames, eight warmup ticks and 250 encounters of
64 ticks. The first reference missed 10 ms on one of 250 clashes.
Clash p99 was 9.17 ms, well below the [earlier 12.8 ms](#sustained-melee-512).
Use matched runs to separate the effect of the change from host load.

**Where the work repeats.** In a separate 64-encounter trace, 121 of
247 clash samples landed in the prepared island solve. During the hold,
201 of 1,718 landed in `TryAddExistingResponsePair`. Count calls at
each stage in two disposable builds over eight encounters. Check the
recorded work, final state and per-tick candidate, registration, live
pair, queue, contact preparation and solve counts against the reference.

| Operation at the second clash (frame 81) | Reference | Change |
| --- | ---: | ---: |
| Processed candidates | 1,654 | 1,654 |
| New pairs | 128 | 128 |
| Live contacts | 892 | 892 |
| Neighbor visits during expansion | 1,784 | 0 |
| Cleanup lookups after the snapshot | 892 | 0 |
| Two-point buffer builds | 5,352 | 892 |
| Contact rows rebuilt and solved | 5,352 | 5,352 |

Keep the existing pair lookup and callback checks. Skip expansion only when
every live key is in the processed set. A bounds overlap can miss
the shape and hide a different unvisited contact in a count comparison.
Keep the cleanup snapshot for replay. If any visit stamp is missing,
recheck every entry in order. On withdrawal at frame 98 both builds
checked all 892 entries.

During single-point refinement, rebuild the row directly. A correction
can reverse its live normal. Keep incoming arms, refreshed load, paired
velocity checks, friction and exact fallback in the same solver. Leave
warm starts, corrections and multi-point groups on the buffered path.
The broader single-point rewrite offered no clear advantage over this
small branch. Removing additional velocity checks gave mixed results.

**Rejected combinations.** Also looking up contacts via the two
colliders cut rehearsed physics time by 21% across 64,000 ticks per
build. On the short 512-body shared front it won 19 of 32 comparisons
but median total physics rose from 143.91 to 161.29 ms. Seven scenario
overruns appeared on the second strike scan against zero on HEAD.
At 1,024 split, total physics improved in all ten comparisons, but
median clash rose from 16.22 to 25.10 ms. Separating the buffered
solver into another method reduced the latter spike in four of six
pairs but lost ten of twelve short 512-body fights against HEAD.

**Default JIT, sustained.** Run two pairs in opposite order, in
fresh processes, with the same benchmark binaries and only the Gravitas
assembly changed. Exclude pairs overlapping other active .NET work.
Pool 500 encounters per build for nearest-rank p99. Both pairs improved
on total physics, last approach and clash median.

| 512 shared, milliseconds | HEAD | Retained |
| --- | ---: | ---: |
| Mean physics per 64 ticks | 104.09 | 87.08 |
| Last approach p99 | 6.60 | 5.46 |
| Clash median / p99 | 6.67 / 7.91 | 5.33 / 6.57 |
| Strike p99 | 4.98 | 4.14 |
| Hold p99 | 4.78 | 3.80 |
| Physics p99 across 32,000 ticks | 6.63 | 5.29 |

Two hold ticks exceeded 10 ms on HEAD. The change missed once on a
10.31 ms clash. Neither build exceeded 31.25 ms for the scenario.
Opening physics allocated 2,906,592 → 2,881,992 B. Both physics and
scenario allocated zero after the first encounter. The small number of
misses does not establish a reliable change in miss rate.

**Early play.** With no rehearsal and four encounters per process,
median opening physics fell from 654.31 to 567.69 ms, including
49.91 → 42.99 ms on the first clash. Across 14 pairs all four fights
together improved in every pair. Physics misses fell from 574 to 507
and scenario overruns from 130 to 105 per 3,584 ticks. Peak backlog
fell from 144.59 to 103.00 ms. Keep [first use](capacity-startup-evidence.md#early-combat) open.

The short command times 57 ticks in a third world after two checks.
Across 28 alternating pairs of `melee-2d 512 shared sync`, median
physics fell from 188.52 to 131.20 ms (21 wins). Median clash fell
from 14.61 to 9.02 ms (23 wins). Physics misses rose from 11 to 36
in the first 12 pairs, then totaled 70 → 56 over all 28. Two candidate
processes alone contributed 31 misses. Keep the early result separate
from sustained capacity.
Median total scenario time fell from 222.94 to 196.91 ms, but its
per-tick p99 rose from 24.07 to 27.31 ms. Overruns rose from zero
to three in 1,596 ticks. Frame 22 took 35.62 and 32.16 ms and
frame 30 took 33.83 ms. All recovered on the next tick. Each spent
10.10–10.85 ms in physics. Track the command and scan portion too.
This triggered the [targeting investigation](#melee-targeting) comparing
the same third-world workload with a single-world run.

**Controls.** At 256 over two pairs of 16,000 rehearsed ticks, mean
physics per encounter fell from 44.28 to 38.95 ms, clash p99 from
3.69 to 3.03 ms and scenario overruns from two to zero. The short
`volley-2d 128 sync continuous` control stayed within both budgets in
all four pairs with unchanged physics allocation.

For the remaining short `melee-2d` controls use synchronized attacks
and report median physics in milliseconds. All 1,024-body clashes
exceeded 10 ms. Every run at that size overran on frame 22. The
additional misses were on the last approach. Keep 1,024 as a stress
workload pending longer runs.

| Bodies and front | Total | Clash | Faster totals | Scenario overruns |
| --- | ---: | ---: | ---: | ---: |
| 512 split | 163.34 → 130.74 | 25.47 → 20.16 | 3/4 | 1 → 0 |
| 1,024 shared | 291.81 → 238.61 | 16.53 → 12.88 | 4/4 | 8 → 5 |
| 1,024 split | 268.71 → 224.32 | 16.75 → 13.41 | 8/8 | 8 → 8 |

**Where an early spike can come from.** In four metered runs of the
discarded collider lookup on the 1,024-body split front, the slowest
clash took 25.34 ms. The stepping thread spent 12.64 ms compiling one
method with no collection during physics. The other three clashes took
11.53–13.45 ms. Instrumentation changed when compilation happened.
Do not assign that cause to every spike.

The second strike scan also showed up in the [spatial runs](#spatial-refinement).
In separate planar split traces, align the third world's physics windows
with EventPipe method loads on the simulation thread. After physics on
frame 22 the runtime compiled optimized versions of two loops while they
were running. Repeat with the unchanged runner, using the runtime provider
`Microsoft-Windows-DotNETRuntime:0x19:5`. Match `Method/JittingStarted`
to `OptimizedTier1OSR` loads by thread and method. Across two traces
each of HEAD and the retained build, `MeleeWorkload.Query` took
15.76–17.15 ms to compile and `OverlapCircleAllBatch` took
15.52–15.97 ms. Repeat at 1,024 in a single world to separate early
compilation from recurring scan cost.

Moving cleanup outside the request loop reduced split-front overruns
from eight to six in eight 1,024-body pairs. At 512 shared, median
physics rose from 151.08 to 167.22 ms and scenario overruns from one
to three in 16 pairs. It also delayed release of internal hit references.
Keep the per-request lifetime. An earlier prototype runner omitted
the query file. Exclude those runs and check the assembly and source
for each variant. A five-way screen with verified builds
also showed a 26.15 ms median split clash for the physics change against
16.27 ms on HEAD over three trials. The short split gain varied with
launch conditions.

**Attribution.** In two disposable 96-encounter processes, rotate
through four configurations, once each per four encounters. Reverse
the order every 16 encounters and start the second process in reverse.
Discard the first 16 in each. The table gives median stepping-thread
cycles in millions per tick, with 20 encounters per configuration per
process. Both processes matched the reference workload and state.

| Stage | Reference | Pair changes | Single row | Both |
| --- | ---: | ---: | ---: | ---: |
| Last approach | 19.85 / 19.82 | 17.57 / 17.21 | 18.50 / 18.67 | 15.99 / 16.12 |
| Clash | 23.18 / 23.29 | 20.31 / 20.06 | 21.58 / 21.58 | 18.71 / 18.71 |
| Hold | 13.71 / 13.90 | 10.76 / 10.70 | 13.32 / 13.60 | 10.56 / 10.51 |

**Verification.** In a separate `sustain replay melee-2d 512` run all
16,000 rows matched, including state and query order. Both builds
produced replay digest `67c690f289d998c147339877e2399643`.
Windows Release and ReleaseLean passed 10,371 and 10,231 tests with
full reported line, branch and executable method coverage. Linux x64
under WSL passed 1,589 Release tests. The [spatial pool guard](../benchmark-signal-hardening-backlog.md#grv-benchmark-063)
reported 24 B in ReleaseLean on both HEAD and the change. After a fresh
build of the change, all 1,583 tests passed twice. All 14 shared fixtures
matched across the four x64 lanes. ARM64 and NativeAOT were outside
this comparison. Local evidence is under `artifacts/melee-48c5309a/`.

<a id="melee-targeting"></a>

#### Synchronized melee targeting

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Reopen the [planar comparison](#planar-refinement) under the revised
[budget contract](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#budget-contract). In its 28 pairs, scenario p99 rose
from 24.07 to 27.31 ms. Headroom fell from 7.18 to 3.94 ms with three
new overruns. Subtract physics on each scan tick. Time outside physics
rose on 106 of 112 comparisons, from a mean 41.87 to 62.90 ms summed
over all four scans. Treat the recurring cost and the second scan's
extra delay separately.

**Controls.** Use Windows x64, i7-9700K, SDK 10.0.405, runtime 10.0.16,
Release, default JIT and the unchanged
`melee-2d` and `melee-3d` short verifier. Compare `48c5309a`, `05ce8445`
and the change with identical benchmark and dependency binaries within
each comparison. Use the latter revision's CI graph (FixedMathSharp
`13911fc0`, SwiftCollections `a2e6b27f`, GridForge `f5d025eb`, Chronicler
`9cf9296f`). Also repeat 512 planar with the original runner and
FixedMathSharp `142a0ddc`. Rotate and reverse fresh process order.
Run `dotnet Gravitas.Benchmarks.dll melee-2d 512 shared sync` with
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Vary dimension, count and front.
Record frames 9–65 after two verification worlds. Retain all six
passes, synchronous commands, ordered hits, strikes and state checks.
The 10 ms physics cap and 31.25 ms scenario ceiling exclude any
additional host work.

**Attribution.** In separate builds sample elapsed time and stepping-thread
`JitInfo.GetCompilationTime(true)` before commands, on both sides of
physics, after request construction, after the batch and after selection.
In a second probe time collection, shape checks, sorting and range copies.
At 512 planar, copying took about 0.1 ms per scan. The batch checked
3,804 candidates for 1,276 hits. At 1,024 it checked 7,644 for 2,556.
The second scan in the third world incurred 18.74 and 40.23 ms of
compilation during request construction and batch execution in two
HEAD probes. A two-second pause before that world still left 31.84 ms
of compilation in another run.

At 1,024 planar, the optimized code generated mid-loop for the host's
`Query` and the planar `OverlapCircleAllBatch` shrank from 11,119 and
11,374 bytes to 2,018 and 1,194. In separate probes the stepping
thread's compilation time from request construction through selection
on frame 22 fell from 36.18 to 5.65 ms in 2D and 21.39 to 5.55 ms in
3D. These probes explain a mechanism. Use uninstrumented timings below
for the size of the improvement.

Keep the 2D masked overlap and 3D batch request as separate calls.
The compiler could otherwise inline the unused spatial traversal into
the planar host and duplicate the planar traversal in the batch loop.
Keep per-request cleanup and the internal static sweep path intact.
For point cores, reject separated circles with FixedMathSharp's exact
distance comparison when the summed radius fits. Reuse contact depth
for accepted hits. A finite capsule axis admits half-raw ties and
still needs independent surface rounding. No runtime switch, extra
rehearsal or attack rescheduling is required.

**Short planar checks.** Each triple is `48c5309a` / `05ce8445` / change.
Use nearest-rank p99 over all measured ticks. Count every tick above
its budget. The scan column is the median full scenario time on frame
22, in ms. Keep that separate from the overall scenario percentile.

| Bodies, front and launches per build | Second scan | Physics p99 | Physics misses | Scenario p99 | Scenario misses |
| --- | --- | --- | --- | --- | --- |
| 512 shared, 12 | 26.74 / 25.96 / 17.48 | 11.49 / 20.04 / 15.08 | 11 / 77 / 85 | 26.23 / 26.00 / 22.27 | 2 / 1 / 0 |
| 1,024 shared, 6 | 52.93 / 52.39 / 18.11 | 41.12 / 32.64 / 32.16 | 107 / 34 / 28 | 56.19 / 51.81 / 32.22 | 15 / 12 / 5 |
| 512 split, 3 | 21.82 / 24.66 / 17.89 | 28.89 / 21.72 / 22.45 | 5 / 3 / 3 | 28.96 / 24.66 / 22.57 | 0 / 0 / 0 |
| 1,024 split, 3 | 50.15 / 47.66 / 17.71 | 29.68 / 24.93 / 17.26 | 54 / 12 / 11 | 50.15 / 47.66 / 17.71 | 4 / 4 / 0 |

Shared 512 headroom rose from 5.25 to 8.98 ms against `05ce8445`.
In six comparisons with the original dependencies the three p99s
were 30.21 / 27.39 / 18.61 ms with 3 / 1 / 0 overruns. The original
ordering between the baselines reversed. The dependency change alone
does not explain the earlier loss. At 1,024 all five remaining misses
were on frame 16, before targeting. The worst took 40.17 ms and the
next tick cleared the backlog. The worst targeting tick took 21.96 ms.

**Early physics remains variable.** In the 12 shared 512-body comparisons
against `05ce8445`, median total physics rose from 187.48 to 197.29 ms.
The change won six pairs. Hold misses rose from 56 to 72. In six more
triples the median fell from 175.51 to 148.60 ms but physics misses
rose from 3 to 20. Scenario p99 fell from 27.48 to 18.22 ms.
The three 512 split pairs all took longer in physics, with unchanged
miss counts. Both short 256-body spatial checks took longer in physics
too. Repeat those controls with the combined change.

In eight pairs on `ce8a78e6` the 512 shared workload missed the physics
budget on 41 / 95 ticks. Median physics on the last approach rose
from 10.02 to 16.65 ms across eight launches. The difference was already
visible before the first timed scan. Earlier verification worlds
had executed both queries and physics. Scenario p99 fell from 28.69 to
20.36 ms. At 1,024, four planar pairs reduced scenario misses from eight
to four. Six spatial triples with the projected sphere change below
reduced them from seven to one.

Record method loads with the [same tracing procedure](#planar-refinement)
and align them with the start of the first timed batch. In nine separate
traces the optimized `IsCurrentResponsePair` loaded before that batch in
four of the five faster holds and none of the four slower holds.
The two fastest first scans were on `48c5309a`. Both had optimized
`OverlapCircleAllCore` before the batch. This illustrates different
startup histories. It cannot assign each slow tick to a particular method.

**Single-world planar checks.** Run `sustain measure melee-2d 512`
and repeat at 1,024 with `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520`.
Set `GRAVITAS_STRATEGY_SOAK_CYCLES` to the encounter count. Use two
balanced pairs at each size. Each launch
records 250 encounters at 512 and 64 at 1,024. The scan column is
median same-tick time outside physics across the four targeting ticks.
Each pair is `05ce8445` / change. Both runs at both sizes recorded
zero recurring physics and scenario bytes after the first encounter.

| Bodies and ticks per build | Scan (ms) | Physics p99 (ms) | Physics misses | Scenario p99 (ms) | Scenario misses |
| --- | --- | --- | --- | --- | --- |
| 512 · 32,000 | 3.66 / 2.12 | 6.23 / 5.88 | 18 / 10 | 8.56 / 6.72 | 0 / 1 |
| 1,024 · 8,192 | 7.77 / 4.51 | 13.69 / 12.25 | 406 / 319 | 17.85 / 13.94 | 8 / 0 |

The new 512 overrun was a 31.54 ms impact on frame 3,089, including
31.48 ms of physics. It recovered in one tick. At 1,024 the baseline
maximum reached 132.79 ms. Keep both outliers. With zero rehearsal
and two 12-encounter launches, scenario misses fell from 18 to 11 at
512 and stayed at 44 at 1,024. At 1,024 physics misses rose from 164
to 198 while targeting misses fell from 19 to 12. Keep cold entry
under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Spatial tradeoff.** At 1,024 the Gravitas changes alone reduced the
median second scan tick from 41.16 to 26.84 ms in four shared runs.
Frames 26 and 30 were slower outside physics in all four. Two 32-cycle
rehearsed pairs confirmed the median scan cost rose from 9.50 to
10.08 ms. At 512, five scenario overruns replaced one, including
three during settling. In two zero-rehearsal 1,024-body runs of
12 encounters, physics misses rose from 554 to 656 and scenario misses
from 49 to 52. Keep that result separate from the follow-up.

**2026-12-31 · Projected spheres.** FixedMathSharp used the full
zero-length capsule calculation for each separated projected sphere
within reach. Reuse the rounded center distance minus its radius,
retaining exact admission, containment and the wide fallback when
the center distance exceeds scalar range. Compare `05ce8445` /
Gravitas alone / both libraries. Change only the FixedMathSharp binary
between the latter two. Repeat the short shared fight four times and
reverse the order in two rehearsed runs per size. Keep short and
rehearsed results separate.

| 3D bodies | Median frame 22 (ms), short | Median outside physics per scan (ms), rehearsed | Scenario p99 (ms), rehearsed | Physics / scenario misses for both changes |
| --- | --- | --- | --- | --- |
| 512 · 4,096 rehearsed ticks | 16.83 / 12.72 / 11.63 | 3.95 / 4.29 / 3.03 | 10.44 / 11.05 / 9.71 | 5 / 0 |
| 1,024 · 2,048 rehearsed ticks | 44.29 / 29.18 / 27.84 | 10.61 / 11.50 / 8.26 | 25.41 / 26.61 / 22.44 | 606 / 0 |

The four short 1,024-body launches still had one targeting overrun
with both changes (31.99 ms). The next tick recovered. Median total
physics rose from 532.15 to 548.06 ms in this set. Mean physics per
encounter fell from 515.30 to 510.64 ms in the longer runs.
Do not infer a physics speedup from cheaper queries.

**Fresh check on `896546c4`.** Compare its committed graph with both
edits. Keep synchronized attacks in the short third-world verifier.

| Bodies, dimension and launches per build | Physics p99 (ms) | Physics misses | Scenario p99 (ms) | Scenario misses |
| --- | --- | --- | --- | --- |
| 512 · 2D shared, 24 | 11.72 / 14.19 | 28 / 88 | 30.43 / 19.63 | 9 / 0 |
| 512 · 2D split, 8 | 26.27 / 24.48 | 11 / 35 | 29.43 / 24.58 | 0 / 0 |
| 1,024 · 2D shared, 6 | 39.51 / 35.97 | 69 / 71 | 51.89 / 36.05 | 12 / 6 |
| 256 · 3D shared, 6 | 8.40 / 9.63 | 1 / 3 | 10.98 / 11.14 | 0 / 0 |
| 512 · 3D shared, 4 | 10.15 / 10.09 | 3 / 3 | 16.64 / 12.31 | 0 / 0 |
| 1,024 · 3D shared, 6 | 39.27 / 27.64 | 171 / 143 | 70.54 / 32.40 | 18 / 4 |

At 512 planar every shared launch improved the second scan. Four
launches accounted for 69 of 88 physics misses including 61 of the
62 hold misses. Non-targeting hold misses rose from 4 to 45. Disabling
tiering only in a disposable comparison host left one versus three
physics misses over four pairs. This small control does not establish
the cause. Keep the default runtime for decisions.

At 1,024, four pairs with no rehearsal and 12 encounters each reduced
targeting overruns from 42 to 28 in 2D and 41 to 30 in 3D. Scenario
overruns moved from 91 to 99 in 2D and 101 to 95 in 3D. Physics
misses rose from 325 to 385 and 1,000 to 1,028 respectively.

**Smaller controls.** Repeat the 256-body 3D check in 14 pairs.
Each build won seven on total physics. Physics p99 fell from 8.46 to
7.69 ms and scenario p99 from 14.56 to 11.88 ms, with no scenario
misses. In four `volley-2d 128 sync continuous` pairs, physics p99
fell from 5.17 to 4.04 ms with one miss on the baseline and none
with the change.

Using the 16 requests in `QueryBatchBenchmarks` against 64 colliders,
time individual masked planar circles. Use a separate probe for
FixedMathSharp's projected sphere relation. Warm eight blocks and
measure seven per launch, using 20,000 calls per block for individual
queries and 80,000 for the relation. Across four reversed comparisons
changing Gravitas alone reduced the median of launch medians from
7.75 to 4.08 microseconds per query. Holding that build fixed and
changing only FixedMathSharp reduced the relation from 1.35 to 0.34
microseconds. Hit counts and distance checksums matched with zero
measured bytes.

**Contact ordering.** Keep the sorted pair snapshot used by grounding.
The island rows often inherit this order when the front stays connected.
Compare adjacent rows with the existing comparer, including the root,
kind, collider IDs and joint ID. Skip the second sort only if the full
sequence is strictly increasing. A tie or inversion still takes the
original sort. A late inversion costs almost one extra pass.

In 16 rotating four-way comparisons at 512 on `896546c4`, the complete
targeting change alone had fewer physics misses this time. Dropping
the early circle rejection gave no consistent advantage. Check the
ordering change on a fresh sample before attributing fewer misses to it.

| Shared 2D workload | Physics p99 (ms) | Hold misses | All physics misses | Scenario p99 (ms) | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Baseline | 14.83 | 29 | 50 | 30.16 | 9 |
| Targeting | 12.95 | 23 | 41 | 19.22 | 2 |
| Targeting without early rejection | 13.78 | 30 | 45 | 19.12 | 0 |
| Targeting and ordering | 11.10 | 5 | 15 | 18.63 | 0 |

Reject the ordering variant for this change. In eight fresh shared
pairs it missed the physics cap 92 times against 24, including 79
hold ticks against 16. Scenario p99 fell from 26.61 to 20.93 ms.
Six split pairs had three scenario misses each and physics p99 rose
from 23.43 to 26.14 ms. At 1,024 in six pairs the second scan
improved every time but physics misses rose from 44 to 50.
In four zero-rehearsal pairs, scenario misses rose from 80 to 88.
In a separate counting build, all 54 shared sorts across three worlds
had strictly increasing keys at each size. At 512 the first hold
needed 891 comparisons in place of 6,186. On the split front all
54 checks fell back to sorting. Comparisons on the first hold rose
from 7,452 to 7,832. Keep the original sort.

**Separating compilation from planar geometry.** Keep both overlap
call boundaries and the projected sphere change. Restore the original
planar geometry code. Over 20 shared pairs at 512, the second scan
improved outside physics in 19 pairs and the complete tick improved
in 17. Scenario p99 fell from 29.83 to 26.48 ms.
Two overruns replaced six, but the worst tick rose from 36.68 to
57.52 ms. Physics misses rose from 16 to 66, including 44 hold
misses against one. At 1,024 in six pairs, scenario p99 fell from
53.31 to 33.69 ms and physics misses from 41 to 39. In two
zero-rehearsal pairs at 1,024, scenario misses fell from 48 to 39
but physics misses rose from 196 to 219. At 512 in two rehearsed
32-encounter pairs, median time outside physics on scan ticks was
3.85 / 3.79 ms. Removing the planar shortcut alone did not resolve
early physics variability.

**2026-12-31 · Provisional acceptance.** The owner accepted the early
planar tradeoff for the targeting changes in Gravitas and FixedMathSharp.
Keep the original solver order. The recurring scan savings and shorter
second scan justify retaining the change while Gravitas investigates
the 512-body physics misses on both fronts and the 1,024-body cold
scenario misses under 058. Neither population has cleared all budgets.

Use the [matched scalar recheck](#melee-scalar-recheck) to compare
the same workloads with and without targeting on each scalar revision.
Revisit acceptance if extra misses persist, recovery worsens or the
sustained gains disappear. Keep 058 active until the affected stages
are explained and the remaining limits have an explicit decision.

**NativeAOT control.** Use the [Windows x64 probe](../2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
with two reversed launches per build, 520 rehearsal frames and 32 or
16 encounters per launch. Compare `05ce8445` with the Gravitas change
in 2D and both changes in 3D. The disposable host retains trimming
warnings. Compare ordered work and terminal state here. Keep replay
and package readiness separate.

| Bodies and dimension | Median outside physics per scan (ms) | Physics p99 (ms) | Physics misses | Scenario p99 (ms) | Scenario misses |
| --- | --- | --- | --- | --- | --- |
| 512 · 2D | 5.26 / 3.08 | 9.18 / 9.39 | 23 / 27 | 12.12 / 10.31 | 0 / 0 |
| 1,024 · 2D | 11.24 / 6.61 | 20.85 / 21.48 | 576 / 576 | 25.83 / 22.17 | 1 / 0 |
| 512 · 3D | 6.91 / 5.25 | 12.73 / 12.21 | 261 / 141 | 17.07 / 14.88 | 0 / 0 |
| 1,024 · 3D | 18.99 / 15.72 | 28.66 / 23.98 | 1,523 / 1,199 | 40.51 / 35.16 | 136 / 103 |

Both planar physics tails rose slightly in this sample. At 1,024 in 3D,
97 of the 103 remaining scenario misses were targeting ticks. All four
workloads recorded zero recurring bytes after the first encounter.

**Verification.** Against `05ce8445` the separate planar replay runs
matched all 16,000 and 4,096 ticks at 512 and 1,024. Spatial replay
matched all 4,096 and 2,048 ticks with Gravitas alone and again with
both changes. Compare per-tick work, state, order and final digests.
Keep replay outside the timing window.

The support-query commits landed during measurement. Repeating verification
on `896546c4` with both changes, Windows x64 Release and ReleaseLean
passed 10,389 and 10,249 tests with full reported line, branch and
executable method coverage. Focused Linux x64 runs under WSL passed
2,940 and 2,931. All 14 replay fixtures agreed across the four lanes.
ARM64 was outside this check. FixedMathSharp passed 7,789 and 7,767
core tests and 49 Chronicler tests in each profile on Windows, with
full reported core coverage.

Local evidence is under `artifacts/targets-05ce8445/`. See `README.md`
for the workload key, `overview.csv` for complete windows and
`stage.csv` for per-launch timings, misses, allocations and headroom.
Keep the raw overlapping runs out of the tables and repeat each
affected set.

<a id="melee-scalar-recheck"></a>

#### Melee after the FixedMathSharp scalar changes

**2026-12-31 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Hold Gravitas at `896546c4`. Repeat the [targeting comparison](#melee-targeting)
with FixedMathSharp `13911fc0` and `fb518366`. On each revision compare
the committed runtime with the full proposal, including the projected
sphere change. Keep the runner and all other dependencies identical.
Use Windows x64 Release and default JIT. Rotate and reverse launch order
in fresh processes. Compare within each set before interpreting the
difference between scalar revisions.

One 512-body launch on `fb518366` without targeting exited during
candidate collection in the first verification world. Exclude the
incomplete set and repeat its order. [GRV-Issue-216](../issue-tracker.md#grv-issue-216)
owns the failure independently of the performance decision. Prioritize
a recurrence over tuning.

**Short planar verifier.** Each entry compares targeting off / on.
Count ticks over 10 ms in physics and over 31.25 ms for the whole
scenario. Compute p99 over all 57 measured ticks per launch pooled
within each build. The scan column is the median full tick on frame 22.

| Bodies, front and launches per build | Scalars | Scan (ms) | Physics p99 (ms) | Physics misses | Scenario p99 (ms) | Scenario misses |
| --- | --- | --- | --- | --- | --- | --- |
| 512 shared, 24 | `13911fc0` | 26.78 / 16.33 | 10.74 / 12.89 | 29 / 125 | 26.91 / 20.51 | 3 / 0 |
| 512 shared, 24 | `fb518366` | 26.67 / 18.98 | 11.21 / 13.56 | 23 / 205 | 26.67 / 21.35 | 1 / 0 |
| 512 split, 8 | `13911fc0` | 25.32 / 14.38 | 20.50 / 20.08 | 11 / 21 | 25.60 / 20.92 | 1 / 0 |
| 512 split, 8 | `fb518366` | 25.96 / 14.63 | 19.00 / 19.55 | 19 / 16 | 25.38 / 19.62 | 2 / 0 |
| 1,024 shared, 6 | `13911fc0` | 45.59 / 17.07 | 30.01 / 30.34 | 26 / 27 | 45.03 / 30.40 | 7 / 2 |
| 1,024 shared, 6 | `fb518366` | 47.03 / 16.60 | 29.21 / 28.81 | 30 / 23 | 47.00 / 28.90 | 7 / 1 |

On the new scalars, 512 shared gained scenario headroom at p99
from 4.58 to 9.90 ms. Time outside physics fell on all 96 scans.
But median total physics per fight rose from 132.96 to 209.80 ms.
Eleven launches with targeting had at least ten physics misses,
against one without. The longest burst reached 18 consecutive ticks.
Of the 205 misses, 170 were in the hold, including 126 on ticks
without a scan. The median last approach rose from 8.18 to 12.76 ms.
The split result did not reproduce the earlier increase in miss count.
At 1,024 the sole remaining scenario overrun was frame 16 (35.73 ms).
The next tick cleared the debt.

**First world.** At 512 on `fb518366`, start one world per process
with zero rehearsal. Run eight reversed pairs of 12 encounters.
Scenario p99 fell from 28.54 to 26.29 ms, scenario misses from 54
to 44 and the longest run of late ticks from 17 to 13. Physics
misses rose from 244 to 303 in 6,144 ticks per build.

| Encounter | Physics misses off / on | Scenario misses off / on |
| --- | --- | --- |
| First | 156 / 163 | 47 / 43 |
| Second | 63 / 96 | 7 / 1 |
| Third | 8 / 28 | 0 / 0 |
| Fourth through twelfth | 17 / 16 | 0 / 0 |

The second and third encounters account for 53 of the 59 extra physics
misses. During those encounters the hold ticks without scans contributed
37 of the extra misses (34 / 71). The early cost also occurs without
constructing three worlds. Keep the two startup histories separate.

At 1,024, use four launches per build, 12 planar
encounters each, with zero rehearsal. Scenario misses fell from 83 to
62 on the earlier scalars and 88 to 67 on the new ones. The earlier
91 to 99 increase did not recur. Physics misses rose on both revisions,
240 to 254 and 252 to 267 respectively. On `fb518366` scenario p99
fell from 48.75 to 44.27 ms and the longest run of late ticks fell
from 32 to 31. In encounters two and three, hold misses without scans
rose from 45 to 58. In encounters four through twelve, all 36 last
approaches and all 36 impacts exceeded 10 ms in both builds.

**Rehearsed controls.** On `fb518366`, compare targeting off / on
after 520 rehearsal frames in two launches per build. Use 32
encounters per launch at 512 and 16 at 1,024. The scan column
measures median time outside physics on targeting ticks. These short
controls do not replace the 16,000-tick session check.

| Bodies and dimension | Scan (ms) | Physics p99 (ms) | Physics misses | Scenario p99 (ms) | Scenario misses |
| --- | --- | --- | --- | --- | --- |
| 512 · 2D | 3.47 / 1.92 | 5.16 / 5.20 | 0 / 0 | 6.91 / 5.47 | 0 / 0 |
| 512 · 3D | 3.71 / 2.70 | 6.46 / 6.59 | 0 / 0 | 8.52 / 7.63 | 0 / 0 |
| 1,024 · 2D | 6.99 / 4.21 | 11.60 / 11.61 | 69 / 68 | 14.91 / 12.54 | 2 / 0 |
| 1,024 · 3D | 8.90 / 8.04 | 14.85 / 14.30 | 303 / 207 | 20.37 / 19.14 | 2 / 0 |

All four controls recorded zero recurring physics and scenario bytes
after the first encounter. The 3D controls used only the new scalars.
Do not attribute differences between sessions to arithmetic alone.

**Disposition.** Keep the provisional acceptance and 058 active.
The scalar change did not clear the early shared-front physics losses.
Profile the second and third encounters before further optimization.
On the same binary compare hold ticks with and without scans. Align
stepping-thread CPU time, compilation, method promotions and scheduling
with each physics window. Compare with encounters four through twelve
and an uninstrumented repeat. The measurements do not establish a
compiler or scalar arithmetic defect. Keep the independent 1,024-body
approach and impact costs visible even if startup improves.

**Verification.** On `fb518366` with targeting, Windows x64 Release
and ReleaseLean passed 10,389 and 10,249 tests with full reported
coverage. The focused WSL runs passed 2,940 and 2,931. All 14 replay
fixtures matched across the four x64 lanes. Separate replay runs
compared the former scalar control with both changes on the new scalars.
All 2,048 rows at 512 and 1,024 rows at 1,024 matched in each dimension,
including state and query order. This scalar recheck covers default JIT.
The earlier NativeAOT results use the prior scalars.
Local evidence under `artifacts/targets-fb51836/` includes `windows.csv`,
`stage.csv`, `encounters.csv`, binary hashes and the incident capture.

<a id="planar-incident-checks"></a>

#### Planar melee process investigations

**2026-12-31 · Closed separately as unreproduced.** Neither failure
recurred on the original Windows x64 machine. The cause of each remains
unknown. Keep both failed launches out of timing evidence. Resume 058
without a solver change, a skipped contact or a runtime setting change.
The targeting decision remains provisional.

Start with clean `17ce79a0` and its CI pins, including FixedMathSharp
`3c2ec5cb`. Both tracker commands matched in fresh Release processes
on SDK 10.0.405, .NET 10.0.16 and default JIT. The original logs
put both exits within roughly two seconds of startup. For 215 this still
leaves both rehearsal and the start of measurement possible.

**Windows x64 debugger runs.** Each count is a fresh process. Checks
covered loaded module paths, DLL hashes, completion, expected hashes
and every reported frame field except time and bytes. Shortened sessions
matched the earlier ten-cycle control with the same 520-frame rehearsal.

| [215 · 256 bodies](../issue-tracker.md#grv-issue-215) | 16,000 ticks | 640 ticks |
| --- | ---: | ---: |
| Archived early lookup and hash experiment | 12 | 56 |
| Original `433693fa` control | 4 | 0 |
| Hash only | 10 | 56 |
| `17ce79a0` | 10 | 56 |

Both replays of the original experiment, control, control, experiment
sequence passed. The original and hash-only controls each change only
`Gravitas.dll` among the archived DLLs.
Separate diagnostic builds of the experiment and current source checked
4,941,216 prepared row visits **each** across rehearsal and measurement.
The probes checked the incoming index and validity, pair reference and
lifetime, live endpoints and single-contact manifold. Each forced 214
compacting collections between capture and solve. All 4,902 prepared
ranges used the context array (190–444 rows), outside the 32-row stack path.

| [216 · 512 bodies](../issue-tracker.md#grv-issue-216) | 65-frame verifications |
| --- | ---: |
| Archived `896546c4` on `fb518366` | 80 |
| Same Gravitas DLL on `13911fc0` | 79 |
| Targeting comparison on each scalar revision | 15 + 15 |
| `17ce79a0` | 64 |

The original 29-launch sequence included consecutive starts of the
failing variant. All launches matched the trace and 57 measured
rows. A successful optimized `CollectCandidates` loop inlined the dynamic
lookup and coverage reads. The source line cannot identify a null operand.
Separate checks on the incident revision and current source each verified
76,464 source and 7,737,960 target lookups against live service entries,
including ID order, active state, context and access to coverage.
Each produced 1,128,960 nominations across the three worlds. The fixture
keeps all 512 colliders registered and dispatches after collection.

**Limits.** Of 457 launches, 361 covered serial order checks and startup
stress with up to four processes at once, all on default JIT.
Another 96 compared compilation with 24 launches each at defaults and
with `DOTNET_TieredPGO=0`, `DOTNET_TieredCompilation=0` or
`DOTNET_TC_QuickJit=0` separately. The first pass in each group
captured disassembly. No first-chance access violation or unhandled
exception appeared in these runs. The instrumented state checks above
are separate. Totals for `17ce79a0` combine two builds of the same
pinned sources. Linux x64 on WSL also matched on .NET 10.0.16 using
the second build and the archived controls, one run per table row
except the targeting variants. This exercises
another platform on the same hardware. The second Windows x64 host
comparison remains outstanding for [Phase 15](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).

**Recheck.** Local `artifacts/planar-incidents-17ce79a0/` contains
`windows-inputs.zip` with symbols, hashes and launch orders, plus
`runs.csv` and `logs.zip`. A separate extraction check verified the
manifest and ran all eight workload directories successfully.
Use the tracker settings and a fresh x64 CDB session per launch.
For example, use this command file with
`cdb -G -cf <file> dotnet.exe Gravitas.Benchmarks.dll <arguments>`
from the payload directory. Choose a writable, unique dump path per
launch with forward slashes and no spaces.

```text
sxe -c ".dump /ma C:/captures/run-av.dmp; .exr -1; r; u @rip L8; k; lm; gn" av
sxd -c2 ".dump /ma C:/captures/run-clr.dmp; .exr -1; k; lm; gn" clr
g
```

Verify capture first with a deliberately caught null read. Here the
reopened full-memory dump showed the faulting read at address 8 and
the managed catch completed. On a workload failure stop the batch,
reopen the relevant issue before tuning, preserve the full native
method, registers, managed state, module hashes, compilation settings
and launch order. Keep dumps private. A clean retry cannot explain a
prior crash.

<a id="planar-early-holds"></a>

#### Planar physics during the second and third encounters

**2026-12-31 · 512 bodies.** Keep the existing solver and the provisional
targeting decision. The slowdown reproduced without scans. Running
steps back to back exposed sustained stretches of slower code during
startup. At 32 Hz the excess narrowed to isolated compilation spikes.
None of the lookup or solver changes improved both conditions reliably.

**Reference.** Start from `49b578b5` and its CI pins
(FixedMathSharp `3c2ec5cb`). Use Windows x64 Release, SDK 10.0.405,
.NET 10.0.16 and default JIT. Run `sustain measure melee-2d 512`
with `GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES=12`
and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0`. Each fresh process runs
one world with eight opening ticks and 768 measured ticks. Alternate
process order. For the old targeting control restore only
`QueryDetection2D.cs` and `GravitasQuery2DService.Overlap.cs` from
`896546c4`. Both builds still make the same queries.

Each encounter has 64 ticks. At phases 18, 22, 26 and 30, targeting
runs **after** physics. The other 12 ticks through phase 33 hold
contact without scans. Early holds are those in encounters two and
three. Both eight-pair series reproduced the [provisional targeting
tradeoff](#melee-scalar-recheck). Even before the first scan in each
of those encounters, last approach and impact cost a median 14.19 /
19.68 ms in the first series.

| Old targeting / HEAD | First series | Repeat |
| --- | ---: | ---: |
| Early holds over 10 ms (192) | 20 / 76 | 69 / 91 |
| Early scan ticks over 31.25 ms (64) | 5 / 0 | 12 / 2 |
| Holds in encounters 4–12 over 10 ms (864) | 9 / 8 | 6 / 8 |
| All physics misses (6,144 ticks) | 241 / 326 | 296 / 337 |
| All scenario misses | 52 / 53 | 58 / 50 |
| Peak backlog (ms) | 97.15 / 123.82 | 100.13 / 88.17 |
| Longest stretch with backlog (ticks) | 16 / 22 | 18 / 15 |

**Where the time went.** Use separate diagnostic runs. Align Windows
stepping-thread counters and EventPipe samples to the physics interval
by thread ID and performance counter timestamp. Resolve each sampled
instruction against its loaded code version. Count the innermost
resolved LSF library frame. Samples estimate where the thread spent time.

| HEAD holds without scans | Mean stepping-thread cycles per tick, four launches | Instrumented quick-JIT samples / total, three traces |
| --- | ---: | ---: |
| Encounter 2 | 45.00 million | 114 / 194 |
| Encounter 3 | 17.39 million | 49 / 117 |
| Encounters 4–12 | 12.05 million | 36 / 590 |

The stepping thread recorded no compilation or collections during the
96 early holds. Process-wide compilation overlapped them. The extra
CPU work and changing code versions are consistent with tier promotion.
Scheduler delay alone cannot explain the cycles. Instrumentation changed
the comparison itself, with 43 / 32 early hold misses in four pairs.
Use uninstrumented launches for acceptance.

**Time between steps matters.** In a disposable runner, wait before
commands until each absolute 32 Hz deadline through tick 200, including
the opening ticks. Never skip a step. With four launches each, the old
code / HEAD missed 10 ms on 5 / 4 of the 96 early holds. Median
physics was 3.36 / 3.51 ms. Neither exceeded 31.25 ms in either
encounter. The wait sits outside the measured scenario. On HEAD,
physics started up to 14.34 ms later than the nominal schedule on
engagement ticks relative to the first physics start. This is a
diagnostic control. It cannot establish host headroom.

All eight paced launches paid for compilation on the stepping thread
at frame 156. On HEAD this consumed 11.71–12.78 ms of a 14.98–16.51 ms
hold. In two separate paced traces per build, match
`Method/JittingStarted` to `OptimizedTier1OSR` by method ID and
stepping thread inside physics. Compiling `SolvePreparedIslandRange`
while the loop ran took 11.65–12.55 ms on frame 150 or 155. In three
unpaced HEAD traces it moved to frames 222, 273 and 284. Trace timing
varied, so the frame 156 counters alone cannot identify the method.
With tiering disabled only as a control, both builds stayed below 10 ms
through encounters two and three in four pairs. Both still missed
31.25 ms 12 times during their first encounter.

Two paced HEAD traces also caught `OrderCandidateRuns` and
`DispatchCandidates` compiling on the simulation thread at frame 73 or 74.
Check this earlier approach cost alongside the last approach at 1,024.

**Pair lookup.** Count `SwiftDictionary<ulong, CollisionPair2D>` slot
reads in `FindEntry` separately during distribution and solve. Both
targeting builds produced identical counts across all 776 ticks.
On every engagement tick in encounters 2–12, distribution made 1,654
lookups reading 103,404 slots. Validating 892 queued pairs read another
102,182 slots. The longest search took 311 slots. Many packed keys
hash alike when the two IDs are XORed. This cost remains after promotion.
Changing the live dictionary's hash would also change separation order.

**Discarded lookup experiments.** The collider links used by replay
can find a pair in either direction. They cannot replace the live
registration check after callbacks. The removed and replaced contact
tests both failed when the solver trusted the link alone.

- Using links only for discovery lowered the median hold from 3.14
  to 2.93 ms in encounters 4–12 across 12 pairs. After 520 rehearsal
  ticks, mean physics per encounter fell from 88.19 to 84.55 ms
  in two 64-encounter pairs. In four Windows x64 NativeAOT pairs,
  total physics fell 2.4% with no misses. But early hold misses
  were 104 / 106 and encounters two and three exceeded 31.25 ms
  on 2 / 5 ticks. Short shared physics rose from 186 to 210 ms
  on average despite improving in seven of twelve pairs. In four
  1,024-body split pairs one impact reached 31.66 ms against a
  26.10 ms maximum on HEAD.
- Combining discovery through links with a dense scan of live
  registrations reduced total physics 2.9% over ten pairs. The
  extra flag cost 7,144 bytes during the first approach and clash.
  Early holds took 200 / 213 ms per launch. Later hold misses doubled
  from 6 to 12.
  Keep the original registration and validation paths.

**Discarded solver split.** Extracting one sweep kept the ordered
constraint span and contact snapshots intact. In two paced traces,
the optimized sweep loaded on another thread around frame 94 or 95.
The step no longer paid for a replacement loop at frame 156. On
HEAD the original loop also cost 13.45 and 13.68 ms to compile on
frame 18. Exclude pairs with detected concurrent .NET work and
repeat in the same order. Keep all other results including spikes.

| HEAD / split | Early hold misses | All physics misses in encounters 2–3 | Opening scenario misses |
| --- | ---: | ---: | ---: |
| Paced, four pairs with counters | 6 / 0 | 10 / 3 | 14 / 17 |
| Paced, six pairs without counters | 6 / 3 | 10 / 11 | 22 / 28 |
| Unpaced, twelve pairs | 82 / 155 | 153 / 277 | 64 / 67 |

Unpaced, encounters two and three exceeded 31.25 ms ten times
against zero. Session scenario p99 rose from 25.93 to 29.29 ms,
leaving 1.96 ms of headroom. Worst recovery improved from 16 to
13 ticks and physics misses after encounter three fell from 28 to 3.
Reject the split despite identical 16,000-tick replay and passing
x64 tests.

**Discarded combined solver.** The alternative kept preparation,
sweeps and correction together in `SolveDiscreteIslandRange`. It used
one read-only slice of the sorted constraints, preserving joint and
contact order, snapshot lifetimes and the convergence test.
Both paced traces showed a single optimized compilation of this
method at frame 16, taking about 1.5 ms.

In four 32 Hz pairs without counters, physics misses in encounters
two and three fell from 12 to 6 in 512 ticks. Holds alone fell from
4 to 1. Across both encounters, physics p99 fell from 14.64 to 10.28 ms
and the maximum rose from 16.98 to 18.07 ms. Neither build missed
31.25 ms in these encounters. Opening scenario misses rose from
16 to 17. Worst accumulated delay fell from 81.77 to 65.71 ms
and longest recovery from 12 to 9 ticks.

Use the short `melee-2d <count> <front> sync` checks separately.
They time the third world after two verifications. All four
comparisons stayed within 31.25 ms. Lower p99 did not always
reduce total cost, especially on the split front at 512.

| Bodies / front | Pairs | Mean physics per 57 ticks (ms) | Physics misses | Scenario p99 (ms) |
| --- | ---: | ---: | ---: | ---: |
| 512 shared | 8 | 190.54 / 175.39 | 70 / 21 | 22.48 / 20.04 |
| 512 split | 6 | 171.79 / 177.34 | 19 / 9 | 19.88 / 18.25 |
| 1,024 shared | 4 | 243.33 / 226.19 | 16 / 14 | 29.45 / 17.32 |
| 1,024 split | 6 | 234.00 / 231.58 | 28 / 24 | 20.11 / 18.71 |

At 512, two 48-encounter pairs after 520 rehearsal ticks split
on total physics. Physics p99 was 5.31 / 5.53 ms with 1 / 0 misses.
In four Windows x64 NativeAOT pairs without rehearsal, mean physics
per 12 encounters was 1,620.94 / 1,621.17 ms with 0 / 1 misses.
Neither control exceeded 31.25 ms or allocated after the opening
encounter. Use the disposable sustained runner, published with
`PublishAot=true`. It retains trimming and AOT warnings in the
host and MemoryPack. This is workload evidence only.

**Decision.** Retain `49b578b5`. Unpaced, the combined solver reduced the
first scan's median physics from 36.88 to 24.73 ms in eight pairs
at 512. All 16 complete ticks still exceeded 31.25 ms. Scenario
p99 worsened in both series. Recovery and the larger control changed
direction in the repeat. Compare HEAD / combined with 12 encounters
per launch. Physics misses below cover encounters two and three only.
Scenario columns cover all 768 ticks per launch.

| Bodies · pairs | Physics misses | Scenario p99 (ms) | Scenario misses | Peak backlog (ms) | Recovery (ticks) |
| --- | ---: | ---: | ---: | ---: | ---: |
| 512 · 8 | 111 / 110 | 26.04 / 27.23 | 43 / 42 | 85.66 / 117.94 | 13 / 16 |
| 512 · 8 repeat | 103 / 160 | 26.81 / 28.83 | 41 / 46 | 88.67 / 75.62 | 13 / 13 |
| 1,024 · 4 | 107 / 75 | 43.57 / 46.31 | 69 / 81 | 367.68 / 370.79 | 32 / 32 |
| 1,024 · 4 repeat | 77 / 73 | 47.43 / 46.35 | 79 / 70 | 433.47 / 424.17 | 33 / 32 |

At 1,024 the first series added ten scenario misses on opening
holds alone. At 256 over four pairs both builds missed 31.25 ms
eight times and recovered within three ticks. The combined solver
matched all 16,000 replay rows at 512 after 520 rehearsal ticks.
All 14 fixtures matched across Windows and Linux x64 Release and
ReleaseLean. Keep targeting provisional and 058 active. Carry the
paced and unpaced controls into the 1,024-body comparison.

Local evidence in `artifacts/melee-49b578b5/` includes per-launch
and per-stage headroom, misses and recovery, module hashes, timing
order and the disposable probes. No product or runner changes retained.

<a id="planar-melee-distribution"></a>

#### 2026-12-31 · Planar distribution and response at 1,024 bodies

**Reference.** Start from `49b578b5` on Windows x64, i7-9700K, SDK
10.0.405, .NET 10.0.16, Release and default JIT. Build isolated archives
with `UseLocalLsfStack=true`, FixedMathSharp `3c2ec5cb`, SwiftCollections
`a2e6b27f`, GridForge `f5d025eb` and Chronicler `9cf9296f`. Change only
Gravitas in each paired runner. Alternate launch order. Verify module
hashes, non-timing trace, ordered query results and terminal state.
Exclude two overlapping paced reference launches and repeat separately.

Use the [synchronized shared front](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
at 32 Hz with six solver passes, four ranks, unit diameter, eight-unit
horizontal voxels and default scan cells. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`.
Run `sustain measure melee-2d 1024` or `melee-3d` with
`GRAVITAS_STRATEGY_SOAK_CYCLES=12` and
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0`. For paced launches wait outside
the sample before commands until each absolute 32 Hz deadline through
frame 200. Never skip steps. After eight warmup ticks, each encounter
spans 64 ticks. The first final approach and impact are frames 16 and
17. Targeting runs on 18, 22, 26 and 30.

**Where time went.** Across two paced HEAD launches, planar physics took
a median 12.00 ms at the last approach and 12.70 ms at impact during
encounters 4–12. Even with 520 rehearsal frames, all 42 later approaches
and all 42 impacts in two 24-encounter launches exceeded 10 ms. Medians
were 11.21 and 11.92 ms. Neither rehearsed run missed 31.25 ms.

In separate service probes time collection, ordering, dispatch, expansion
and response. Compare matching work and terminal hashes. Medians below
cover encounters 4–12 after rehearsal. Use for attribution only.

| Dimension and tick | Nominations | Response pairs | Collect / order (ms) | Dispatch (ms) | Solve (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| Planar last approach | 23,664 | 1,532 | 1.29 / 0.14 | 3.80 | 5.07 |
| Planar impact | 19,728 | 1,788 | 1.17 / 0.09 | 2.18 | 7.78 |
| Planar hold | 19,728 | 1,788 | 1.18 / 0.10 | 1.92 | 2.95 |
| Spatial impact | 4,342 | 2,812 | 0.99 / 0.41 | 3.16 | 8.72 |
| Spatial hold | 4,342 | 2,812 | 1.01 / 0.41 | 3.18 | 3.52 |
| Spatial targeting | 4,342 | 2,812 | 1.00 / 0.41 | 3.11 | 3.69 |

**Planar changes.** If no active cell has a planar contact or trigger
listener, reject separated bounds before looking for a shared voxel.
One listener anywhere keeps dispatch live across all cells. Resolve
members once per cell in role and ID order. Keep IDs for dispatch.
Look up pairs through either collider's links and preserve dictionary
order for separation. Fully revalidate the queue whenever callbacks
or expansion could have changed a contact. See the
[distribution contract](../../site/guides/COLLISION_BROAD_PHASE.md#active-partitions-and-pair-distribution).

A count-only probe reduced nominations from 23,664 to 2,552 on
the last approach and 19,728 to 3,318 at impact. Installing an
empty contact listener on every body restored the original counts.
Both traces matched the same physical and query work.

In four fresh 12-encounter comparisons mean physics fell from 3,573 ms
on HEAD to 3,095 ms with bounds rejection, 2,852 ms with local links
and 2,629 ms with conditional revalidation. In two rehearsed pairs,
resolving members once reduced 1,586 to 1,444 ms. Hoisting the service
lookup alone took 1,568 ms and split the wins.

**Why change the solver loop too?** Distribution alone reduced mean
physics per 57 ticks from 246.63 to 160.66 ms in six short
`melee-2d 1024 shared sync` pairs. But median impact rose from 13.63
to 22.25 ms. Two impacts missed 31.25 ms against zero on HEAD.
Split-front scenario p99 rose from 17.92 to 22.48 ms. These checks
time a third world after two verification runs.

Keep capture and refinement in one method with indexed constraint
reads and the original stack and overflow storage. Two constraints
and two captured contacts suffice to try the support seed. A joint
still prevents early convergence. This differs from the [earlier
solver trial](#planar-early-holds) that borrowed a span of constraints.

Rotate launch order across HEAD, distribution alone and the combined
change. Over six shared fronts at 1,024, median last approach took
30.08 / 15.08 / 14.08 ms. Median impact took 13.55 / 22.66 / 10.97 ms.
Scenario p99 was 30.10 / 22.67 / 16.00 ms. Over four split fronts,
impact took 13.30 / 17.80 / 11.10 ms. Four shared fronts at 512
showed higher scenario p99 at 16.71 / 16.29 / 17.85 ms without misses.

Measure `JitInfo.GetCompilationTime(currentThread: true)` around physics
in four more short 1,024-body shared launches per build. The stepping
thread compiled for 11.00–11.88 ms at the final approach on HEAD and
10.75–21.50 ms at impact with distribution alone. Of a 32.85 ms impact,
21.50 ms went to compilation. With the combined change three impacts had
no stepping-thread compilation and one had 7.68 ms. Three runs still
paid over 10 ms on frame 19. These counters cannot identify a specific
compiled method. No runtime settings changed in the library.

**Default JIT, HEAD / combined.** Use 12 encounters per fresh launch,
without rehearsal. Pool ticks for percentiles and misses. Report the
worst launch for peak accumulated scenario delay and recovery. The
10 ms physics and 31.25 ms partial scenario budgets do not measure
the entire host.

| Bodies · schedule · pairs | Mean physics per launch (ms) | Physics misses | Scenario p99 (ms) | Scenario misses | Peak delay (ms) | Recovery (ticks) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 256 · unpaced · 4 | 1,235 / 1,065 | 62 / 26 | 17.01 / 13.41 | 8 / 8 | 17.90 / 19.41 | 3 / 3 |
| 512 · unpaced · 8 | 1,930 / 1,512 | 318 / 293 | 27.68 / 26.53 | 44 / 39 | 87.03 / 60.05 | 13 / 7 |
| 1,024 · unpaced · 6 | 3,441 / 2,484 | 394 / 289 | 44.31 / 35.65 | 102 / 66 | 395.73 / 237.61 | 31 / 24 |
| 512 · paced · 4 | 1,591 / 1,058 | 98 / 75 | 22.57 / 18.34 | 19 / 12 | 77.41 / 49.74 | 12 / 5 |
| 1,024 · paced · 4 | 3,287 / 2,037 | 218 / 103 | 47.28 / 34.07 | 58 / 35 | 407.73 / 184.64 | 31 / 22 |

**Encounters two and three.** In the unpaced pairs at 1,024,
scenario p99 rose from 38.57 to 42.06 ms. The second approach and
impact together missed 5 / 10 times, while targeting misses across
both encounters fell from 11 to 3. At 512, median impact rose from
18.56 to 22.86 ms. Scenario misses across both encounters fell from
3 to 1. At 32 Hz neither build missed 31.25 ms over these encounters.
Physics misses fell from 38 to 11 at 1,024 and 13 to 6 at 512.

**Short controls.** In the final third-world checks, six pairs per
front at 256 and 1,024 and ten at 512, no tick exceeded 31.25 ms.
Mean physics over 57 ticks fell on both fronts. Scenario p99 at 512
fell from 20.71 to 16.43 ms shared and 20.89 to 15.53 ms split.
Shared impact still peaked at 16.52 ms against 13.81 ms on HEAD.
At 1,024 scenario p99 fell from 30.02 to 18.29 ms shared and
21.57 to 17.49 ms split. Only the shared front has sustained coverage.

**First-use storage.** The reusable member list added 48 B through
match warmup at 1,024. Physics allocated 5,901,464 / 2,976,928 B in
the first encounter at 1,024 and 2,882,616 / 1,424,448 B at 512.
Most candidate storage previously grew on frames 9 and 11. Rejecting
separated bounds delays growth to frame 16, increasing that tick by
409,480 B at 1,024 and 208,776 B at 512. Median physics there fell
from 107.14 to 96.47 ms and 65.20 to 64.71 ms respectively.

**Repeat the early checks.** Alternate another six pairs at 256 and
512 and eight at 1,024. The final approach in the first encounter at
256 took 48.57 / 50.27 ms in the original four pairs and 48.40 /
50.25 ms in the repeat. It allocated 443,432 / 545,664 B. Peak debt
rose to 19.52 / 21.68 ms in the repeat. Recovery stayed at three ticks
and both builds missed 31.25 ms twice per launch.

At 512 the second impact took 24.07 / 26.75 ms initially and 21.15 /
26.57 ms in the repeat. Overall scenario p99 reversed to 26.15 /
27.79 ms, with 32 / 28 overruns and 13 / 7 ticks to recover. At
1,024 the second approach and impact together missed 2 / 4 times
in the repeat, giving 7 / 14 misses across 28 ticks per build in
the two sets. Scenario p99 across encounters two and three reversed
to 35.93 / 31.71 ms. Both 1,024 series improved total scenario time
in every pair.

A separate four-pair probe places frame 80 at 1,217–1,232 / 934–1,030
ms after measured play began at 1,024. In the slowest combined sample
frames 80–81 took 92.81 ms, 334 million stepping-thread cycles, 2.97 ms
of compilation on that thread, one context switch and no collections.
Faster starts change the compilation time available before contact.
The counters do not establish which code versions ran.

In four more runs per condition, rotate both builds with and without
a single wait outside the measured step before frame 80. At 1,024,
with no wait, median combined physics on frames 80–81 was 71.97 /
81.65 ms. With 250 ms requested it was 47.04 / 36.62 ms. Stepping
thread cycles fell from 258 / 292 million to 168 / 131 million.
At 512, requesting 150 ms changed 49.57 / 47.17 ms to 40.12 /
44.24 ms. The direction depends on size and startup timing.
Use these waits only to diagnose sensitivity.

**Sustained shared fronts.** Two paired launches per size with 520
rehearsal ticks and `GRAVITAS_STRATEGY_SOAK_CYCLES=250` gave 32,000
measured ticks per build at each size. Both builds allocated zero
measured bytes after the first encounter. At 512, mean physics fell
from 21.67 to 14.22 seconds per launch. Each build missed 10 ms twice.
Neither exceeded 31.25 ms. At 1,024, physics fell from 50.83 to 30.40
seconds and misses fell from 1,038 to 173. Scenario maximum fell from
34.29 to 24.79 ms. One withdrawal overrun cleared on the next tick on
HEAD. The candidate had none.

| 1,024 bodies | Ticks per build | Physics median (ms) | Physics p99 (ms) | Headroom at p99 (ms) | Physics misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Final approach | 500 | 11.43 / 8.25 | 13.53 / 9.94 | −3.53 / +0.06 | 500 / 4 |
| Impact | 500 | 12.30 / 9.79 | 15.21 / 11.86 | −5.21 / −1.86 | 500 / 164 |
| Targeting | 2,000 | 7.31 / 4.53 | 10.14 / 6.95 | −0.14 / +3.05 | 23 / 2 |
| Other holds | 6,000 | 7.20 / 4.45 | 9.15 / 6.07 | +0.85 / +3.93 | 14 / 2 |

Each build missed once outside the listed ticks. HEAD spent 34.05 ms
withdrawing on frame 9,314. The candidate spent 21.47 ms earlier in
the approach on frame 6,026.

Impact accounts for 164 of 173 remaining physics misses. The overall
physics p99 of 9.69 ms hides that concentration. Keep the 1,024 tier
open. The scenario excludes game logic and networking.

**With listeners.** In a disposable runner attach an empty `OnContact`
handler to every body. Use 12 encounters after 520 rehearsal frames.
In four pairs at 512 mean physics fell from 1,061 to 965 ms with zero
misses. At 1,024 across four pairs it fell from 2,453 to 2,114 ms.
One candidate launch missed the scenario ceiling on quiet frame 453
and approach frame 464, peaking at 33.11 ms. Both recovered the next
tick. Four repeat pairs took 2,455 / 2,121 ms and neither build missed.
Keep both outliers. The cause is unresolved. Empty listeners exercise
live dispatch without measuring game code or mutation.

**Compilation controls.** In four Windows x64 NativeAOT pairs per size
without rehearsal, mean physics time across 12 encounters fell from
1,631 to 990 ms at 512 and 3,677 to 2,116 ms at 1,024. At 1,024 physics
misses fell from 711 to 97. Scenario maximum rose from 20.69 to 23.92
ms without overruns. The disposable runner published with
`PublishAot=true` retains trimming and AOT warnings in the host and
MemoryPack. This measures the workload only.

At 1,024 the second impact took a median 18.07 / 14.37 ms under
NativeAOT and 18.13 / 11.84 ms in four diagnostic pairs with
`DOTNET_TieredCompilation=0`. Neither control missed 31.25 ms in
encounters two or three. With tiering off, the worst opening scenario
tick rose from 106.49 to 114.83 ms. Treat compilation history as a
factor and keep runtime policy with the host.

**2026-12-31 · Provisional acceptance.** The owner accepted the
startup tradeoff subject to tracking the spikes. Keep first approach
and growth under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
Under [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
keep the second 512-body impact, the second 1,024-body approach
and impact, and listener outliers. Repeat frames 16, 80 and 81
at default settings against both this reference and current HEAD.
Include the actual host cadence, direct entry, load time and recovery.
Revisit if extra misses persist at 32 Hz, spread into sustained play,
extend recovery or erase the sustained gains. Keep the earlier
targeting decision provisional too.

**Verification.** Both sizes matched every row of a separate 16,000-tick
replay against HEAD. Managed memory at frame 16,008 was 8.15 / 7.41 MB
at 512 and 12.72 / 11.23 MB at 1,024, within 300 B of frame 72 in
each launch. The overlap tests cover late listeners, stale IDs,
retained neighbors outside the active cells and equal local indices
in different grids. Windows x64 Release / ReleaseLean passed 10,396 /
10,256 tests with full reported line, branch and executable method
coverage. Linux x64 passed 3,552 / 3,531 focused tests. All 14 shared
fixtures agreed across those four lanes. ARM64 was untested here.
DocFX passed with warnings treated as errors.

Local evidence in `artifacts/melee-1024-49b578b5/` includes launch
order, module hashes, per-stage headroom, individual misses, recovery
and disposable probes. The benchmark and host defaults are unchanged.

<a id="spatial-melee-dispatch"></a>

#### 2026-12-31 · Spatial contact geometry at 1,024

**Question.** How much of the clash comes from finding pairs, building
contacts and refining their impulses? Compare Gravitas `aece0034` with
FixedMathSharp `3c2ec5cb` against the same Gravitas binary with only
FixedMathSharp replaced. Hold GridForge `f5d025eb`, SwiftCollections
`a2e6b27f` and Chronicler `9cf9296f` fixed. Use Windows x64, i7-9700K,
SDK 10.0.405, .NET 10.0.16, Release and default runtime settings unless
specified. Reverse launch order in successive pairs. Repeat a pair if
another dotnet job overlaps a timed sample.

**Where the time went.** A disposable instrumented build separated
collection, ordering, dispatch and response. On impact, targeting
and ordinary holds it dispatched 4,342 candidates, checked 3,318
sphere pairs and 1,024 sphere contacts against the floor and admitted
2,812 pairs. The first HEAD probe measured 0.32 ms in lookup, 1.51 ms
in sphere checks and 1.05 ms in floor checks inside 3.60 ms of impact
dispatch. Instrumentation adds overhead. Use uninstrumented launches
for budget decisions.

Impact needed all six passes. Of 14,060 visits after the first pass,
8,940 changed the normal impulse. On ordinary holds all 2,812 second
visits found the normal motion unchanged and the existing solver
stopped at its fixed point. This explains why faster contact geometry
helps every occupied tick while a separate impact spike remains.

**What changed.** FixedMathSharp computes exact signed clearance for
identity-oriented boxes. It rejects gaps beyond the radius before
narrowing the difference and keeps face ties in X, Y, Z order.
Edges, corners and rotated boxes keep the wide geometry path.
A second change shares the unit-length check across vectors and
quaternions. Each square still rounds separately. Bounding its integer
part at two is safe for this predicate because every term is nonnegative
and two already exceeds the tolerance. Magnitudes and normalization
results keep their existing contract.

A shortcut for the identity quaternion alone slowed other rotations,
so it was discarded. The shared check improved both. In four paired
microbenchmark launches, median time across the last three passes
fell from 10.51 to 6.41 ns for identity and 10.61 to 6.40 ns for a
rotated quaternion. Sphere tangency against a box face fell from
548 to 180 ns and a one-raw-unit miss from 365 to 91 ns. The rotated
box and edge controls measured 2.11 / 1.89 and 2.52 / 2.38 µs.
All stored fields of the results matched HEAD across 12,000 seeded
cases, including extreme coordinates. Reading contact samples by
reference, splitting solver setup and changing impulse capture gave
mixed screening results. Keep Gravitas dispatch, response and
simulation order unchanged.

**Paired profiles.** In two reversed pairs, floor checks fell from
1.05–1.07 to 0.51–0.52 ms on impact. Dispatch fell from 3.74–3.85
to 2.82–3.04 ms. On holds it fell from 3.66–3.75 to 3.00 ms
and on targeting ticks from 3.72–3.76 to 3.01–3.04 ms. The five
later solver passes on impact still consumed 4.83–5.55 ms. Candidate,
pair and impulse counts agreed. The floor
accounts for the most repeatable saving. The response work remaining
after the first pass is larger than all dispatch.

**Rehearsed reference.** The lower-load comparison used
`sustain measure melee-3d 1024` and `512` with
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520` and
`GRAVITAS_STRATEGY_SOAK_CYCLES=32`. Two reversed pairs per size
give 4,096 measured ticks per build at each size. Rehearsal uses
another world. The measured world still grows on first use.

| Spatial bodies | Mean total physics per launch | Physics p99 | Physics misses across both launches | Scenario misses across both launches |
| --- | ---: | ---: | ---: | ---: |
| 1,024 | 13,718 / 12,418 ms | 15.50 / 14.89 ms | 1,080 / 571 | 2 / 2 |
| 512 | 5,892 / 5,413 ms | 6.86 / 6.44 ms | 0 / 1 | 0 / 0 |

At 1,024, total physics fell 9.5%. The median ordinary hold fell
from 10.76 to 9.86 ms and targeting from 10.85 to 9.97 ms. They
still exceeded 10 ms on 318 and 123 candidate ticks respectively.
All 64 final approaches and 64 impacts exceeded 10 ms in both
builds. Median impact fell from 15.67 to 15.00 ms. The first impact
in each launch exceeded 31.25 ms on both builds and recovered on
the next tick. At 512, total physics fell 8.1%. The candidate's
single physics miss was a 10.13 ms first approach. Neither build
allocated scenario bytes after the first encounter at either size.
These are timing samples, distinct from the longer replay checks.
Keep 058 open.

**Default runtime.** Use `sustain measure melee-3d 1024` with 12
encounters, no rehearsal and the normal eight opening ticks before
measurement. Times are HEAD / candidate. Across four pairs, all four
fights used less physics time. Other applications were active during
the experiment. Compare within paired series only. These measurements
cannot establish a quiet-machine capacity boundary.

| Spatial workload | Mean total physics per launch | Physics misses across four launches | Scenario misses across four launches |
| --- | ---: | ---: | ---: |
| 1,024, all 768 ticks | 7,848 / 7,346 ms | 1,327 / 1,110 | 91 / 89 |
| 1,024, encounters 4–12 | 5,069 / 4,707 ms | 897 / 727 | 0 / 0 |
| 512, all 768 ticks | 3,990 / 3,855 ms | 279 / 276 | 47 / 45 |
| 512, encounters 4–12 | 2,224 / 2,090 ms | 25 / 14 | 0 / 0 |

At 1,024 the median impact without rehearsal took 20.90 / 19.94 ms, targeting
14.66 / 13.62 and ordinary holds 14.21 / 13.35. Physics p99 across
all ticks **rose** from 47.53 to 53.01 ms. Scenario p99 was
69.67 / 68.45 ms and the maximum was 160.57 / 172.72 ms. The worst
opening backlog reached 733 / 764 ms with 57 consecutive ticks in
debt on both builds. Encounters two and three missed the scenario
ceiling 13 / 17 times. Keep this separate from later play.

**Short fronts.** The 57-tick benchmark times a third world after
two verification worlds. At 1,024 spatial bodies, mean total physics
fell from 549 to 518 ms on the shared front and from 525 to 492 ms
on the split front. At 512 it fell from 276 to 236 and from 218 to
201 ms. Each comparison used four pairs. Neither build missed the
scenario ceiling. Split-front scenario p99 at 1,024 rose from
26.36 to 27.75 ms.

At 256, eight pairs per layout exposed the risk of a short sample.
The first two shared-front pairs cost 123 / 170 ms and the next six
147 / 148 ms. Across all eight, shared averaged 141 / 154 ms and
split 129 / 127 ms. Neither build missed either budget. Across two
12-encounter pairs at 256, mean total physics fell from 2,235 to 2,152
ms and scenario misses from seven to six.

**Planar controls.** The 512-body shared front initially took
120 / 135 ms across 17 pairs. In the next pair and six three-build
comparisons, the direction changed. Across all 24 pairs it took
137 / 131 ms. The candidate won 13 pairs and neither build missed
31.25 ms. In the 12-encounter planar control at 512, mean physics
rose 1.8% while scenario misses fell from 31 to 20. At 1,024 the
candidate used less total physics time in four of four continuous
fights, with 65 / 66 scenario misses, all during the first three
encounters. The two sizes need separate early checks.

At 1,024 the first 16 short shared-front pairs favored HEAD in 11
cases. Mean physics took 180 / 201 ms, with 57 / 84 physics misses
and 0 / 1 scenario misses. Six of these pairs included the box
change alone as a third build. In those six the three means were
186 / 194 / 204 ms for HEAD / box / both. In four diagnostic
comparisons with `DOTNET_TieredCompilation=0`, the means were
172.74 / 172.23 / 172.94 ms. Neither the geometry-only control
nor the compilation control isolates a repeatable arithmetic cost.
The box path does not execute in the pure planar fight. Keep runtime
configuration with the consuming host.

In eight subsequent 1,024-body shared-front pairs with lower CPU
load, total planar physics averaged 158 / 161 ms. The candidate won
five pairs. Physics misses were 29 / 30 and scenario misses 0 / 0.
The busy-host penalty deserves a separate repeat. Its size and
direction were not stable across execution histories. At 512 the
control with tiering disabled took 76 / 80 ms across four pairs. Keep both
populations and the short three-world sequence as controls.

**Opening and cadence.** A second set of four fresh 1,024-body
spatial pairs, limited to three encounters, reversed the increase
in scenario misses during encounters two and three (19 / 12).
Worst first-encounter debt still rose from 548 to 613 ms. A disposable
host scheduled the first 200 frames at 32 Hz, including the eight
opening ticks. All times below cover encounters two and three, with
the normal runtime and no rehearsal.

| Dimension and bodies | Pairs | Mean physics across 128 ticks | Physics misses across pairs | Scenario misses across pairs |
| --- | ---: | ---: | ---: | ---: |
| Spatial 1,024 | 4 | 1,188 / 1,198 ms | 208 / 190 | 5 / 5 |
| Spatial 512 | 4 | 476 / 442 ms | 10 / 8 | 0 / 0 |
| Planar 1,024 | 4 | 352 / 350 ms | 18 / 19 | 0 / 0 |
| Planar 512 | 3 | 211 / 211 ms | 9 / 6 | 0 / 0 |

First encounters remain costly. In the paced 1,024-body spatial
runs the worst opening backlog rose from 531 to 699 ms and the
longest stretch with debt rose from 50 to 54 ticks. In the planar
runs first-encounter scenario misses rose from 36 to 39 while
peak debt fell from 206 to 193 ms. Some timing windows crossed
changes in background load. Keep the opening and short-front
results provisional under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
and [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).
Repeat at fixed load and record thread cycles and tier transitions
before attributing the spikes to a particular change. The normal
benchmark and consuming applications retain their runtime policy.

In four more 32 Hz spatial pairs at 1,024 under lower load,
mean total physics over three encounters fell from 2,366 to
2,164 ms and worst opening backlog from 505 to 489 ms. Both builds
missed 58 opening deadlines and eight more in encounters two and
three. In three pairs the second clash spike moved a tick earlier.
Frame 80 took 32–33 ms on the candidate versus 14–15 ms on HEAD,
while frame 81 took 16 ms versus 36–37 ms. Check both adjacent
ticks. In the third encounter, frame 145 stayed below 19 ms of
physics on both builds. Pacing is outside the measured interval.

**NativeAOT.** The disposable Windows x64 host ran the same
12-encounter workload. Three complete pairs at 1,024 and four at
512 favored the candidate for total physics (8,120 / 7,644 and
3,612 / 3,316 ms respectively). At 1,024, scenario misses fell
from 143 to 93. Two targeting spikes at frames 146 and 150 in one
candidate launch extended the worst recovery from two to ten
ticks. Of the 63.23 ms maximum, 27.91 ms was physics. At 512 neither
build exceeded 31.25 ms, although the scenario maximum rose from
22.43 to 24.52 ms. Publishing emitted trimming and AOT warnings in
the runner and dependencies. This is a workload comparison only.

**Correctness and repeatability.** The new tangent, tie, clamping and
normalization boundary cases passed against the original library
before final verification. Separate 16,000-tick spatial replays at
512 and 1,024 matched every row, work digest and terminal hash.
At frame 16,008 the candidate retained 14.15 and 24.53 MB of managed
memory respectively, within 300 bytes of frame 72. Four million
predicate comparisons per target agreed with the previous arithmetic
on .NET 10 and .NET Standard 2.1 assemblies running on .NET 10.

Windows x64 Release / ReleaseLean passed 10,396 / 10,256 Gravitas
tests and 7,804 / 7,782 FixedMathSharp tests, plus 49 Chronicler adapter
tests per profile. The two core suites reported full line, branch
and executable method coverage in both profiles. Linux x64 passed
5,209 / 5,188 focused Gravitas tests and 844 / 842 focused math tests.
All 14 shared replay fixtures matched across those four lanes. ARM64
was untested here.

Local evidence in `artifacts/melee-3d-aece0034/` includes module hashes,
per-launch rows, missed ticks, recovery, rejected runs, candidate
sources and disposable probes. The simulation, benchmark and host
defaults are unchanged. Recheck with the committed dependency pin
before claiming a release capacity.

<a id="spatial-melee-warm-start"></a>

#### Spatial warm starts and changing impulses

**2026-12-31 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Measured `e3ea74b4` first with FixedMathSharp `d35a8113`. Isolated
Windows x64 Release builds on the i7-9700K used .NET 10.0.16, the
same runner and pinned dependency binaries. Alternate launch order
in fresh processes. Compare physics (10 ms) separately from the
partial scenario (31.25 ms). Values below give HEAD then candidate.

**What repeated.** At 1,024, passes two through six changed 5,100
normal loads on the last approach and 8,940 on impact. All were cache
hits. The full impact solve refreshed linear motion 25,544 times.
None of the 11,752 nonzero normal updates added spin. On targeting
and ordinary holds there were no changes in the second pass, but
applying stored impulses still refreshed linear motion 1,536 times.
The instrumented run overlapped other work. Use its counts only.

**Decision.** A positive cached push along a signed coordinate axis
through both centers has zero torque. For compact levers with both
tangent loads zero, apply the checked linear deltas directly. Prepare
both bodies before publishing either, preserving freeze axes, speed
limits, wake, diagnostics and exact retry. The cache reads, replaces
or retains a single point by full group key and feature ID. Replacement
includes the normal and both tangent loads. Multiple points and groups
keep the ordered search. Mixed shares the cache. Solver passes and
restitution, body ownership and host defaults stay unchanged.

A separate linear-only body path cut median impact by 0.15 ms but
increased total physics 2% in three screening pairs. A larger version
also changed inelastic refinement. Over ten warmed 32-encounter pairs
at 1,024 it cut median impact from 14.06 to 13.62 ms but won only
three complete fights. Mean physics rose from 11,877 to 12,074 ms.
Scenario misses rose from five to 17, including 11 in one launch.
Discarded both experiments.

**Isolated work.** Four alternating pairs used 2,812 inline points
visited 250 times per pass. Across the last five of ten passes,
median lookup and replacement fell from 23.30 to 15.19 ns per point.
With two retention checks the cost fell from 47.11 to 28.88 ns.
Every pair improved with identical checksums and zero measured bytes.

Four separate 12-encounter pairs with phase timers and 520 rehearsal
ticks kept 2,812 rows and six passes at impact. In encounters 4–12 the
first impact pass fell from 2.23 to 2.14 ms while the five later passes
rose from 3.93 to 4.03 ms. The median solve took 7.80 / 7.79 ms
on impact, 5.46 / 5.60 ms on approach, 3.18 / 3.23 ms on holds and
3.25 / 3.30 ms on targeting. Timers and per-tick logging perturb
the solve. The cache result alone cannot predict total physics cost.

**Warmed fights.** Rehearse 520 frames in a disposable world, then
measure 32 encounters in a fresh world after eight opening ticks.
Totals are means per launch. Percentiles and misses pool ticks.

| Bodies | Pairs | Ticks per build | Physics total | Median impact | Physics p99 | Physics misses | Scenario p99 | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,024 | 4 | 8,192 | 11,615 → 11,527 ms | 13.70 → 13.49 ms | 13.69 → 13.45 ms | 598 → 545 | 18.36 → 17.43 ms | 3 → 3 |
| 512 | 2 | 4,096 | 5,208 → 5,184 ms | 6.29 → 6.09 ms | 6.29 → 6.11 ms | 0 → 0 | 7.31 → 7.62 ms | 0 → 0 |

At 1,024 the candidate won three of four pairs on both totals.
Main-thread cycles including startup, rehearsal and reporting averaged
67.63 / 67.00 billion. All 128 last approaches and all 128 impacts
still exceeded 10 ms per build. The 53 fewer physics misses came
from targeting (112 / 84) and ordinary holds (230 / 203), offset by
two elsewhere. All scenario misses were impacts in the first encounter.
The peak rose from 37.04 to 37.66 ms with recovery on the next tick.
At 512 both total times fell in both pairs. The peak scenario tick rose
from 9.62 to 9.67 ms. Neither size allocated measured scenario bytes
after encounter one. These samples do not establish a capacity limit.

**Startup without rehearsal.** Four 12-encounter pairs per size.
At 1,024 mean physics fell from 5,738 to 5,467 ms per launch and
scenario misses fell from 76 to 68 across 3,072 ticks. Scenario p99
rose from 53.43 to 59.34 ms. Peak opening debt rose from 441 to
547 ms. In encounters two and three physics p99 fell from 29.35 to
22.02 ms, yet scenario misses rose from 7 to 11. At frame 82
median time outside physics rose from 8.28 to 37.59 ms. At 512
mean physics fell from 2,970 to 2,908 ms. Scenario misses fell from
38 to 34, including 4 / 1 in encounters two and three. Six
separate three-encounter pairs at 512 had three / two misses after
the opener.

**32 Hz startup.** Wait outside the measured ticks. Across eight
three-encounter pairs at 1,024, both builds missed 126 deadlines.
Opening misses rose from 114 to 116 and peak debt from 440 to 482 ms.
Encounters two and three missed 12 / 10 times. The last approach
missed 4 / 2 times and the clash met every scenario deadline.
All 16 launches missed frame 82, the first targeting tick after that
clash. Median physics took 17.67 / 17.65 ms with another 17.05 /
16.85 ms outside physics. The worst scenario tick in these encounters
rose from 37.21 to 53.71 ms, including 37.00 ms of physics. That
peak did not recur in the second four pairs (35.01 / 35.88 ms).
At 512, four pairs met every scenario deadline after the opening
encounter, which missed 27 / 26 times.

**Windows x64 NativeAOT.** Four pairs per size, 12 encounters without
rehearsal. At 1,024 the candidate won all four on total physics
(6,605 / 6,580 ms). Median impact fell from 20.47 to 20.34 ms, but
peak physics rose from 24.60 to 29.43 ms. Scenario p99 fell from
30.46 to 30.25 ms. All 17 / 15 misses were targeting ticks and
recovered on the next tick. At 512, physics took 2,884 / 2,873 ms
with 8 / 4 physics misses and no scenario misses. The
disposable publication emitted trimming and AOT warnings. Keep
[062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062) separate.

**Repeat checks.** In six fresh three-encounter pairs without pacing
at 1,024, physics rose from 2,149 to 2,213 ms and was slower in all
six. Eight further pairs reversed the mean (2,116 / 2,099 ms) with
11.07 / 10.98 billion main-thread cycles per process, but scenario
misses rose from 133 to 143. Across the 14 pairs, physics in encounters
two and three rose from 920 to 936 ms and was slower in 12. Scenario
misses in those encounters rose from 33 to 35. Keep this early
execution concern open under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

A second set of four 12-encounter pairs reversed the early slowdown
(985 / 959 ms for encounters two and three). Across all eight longer
pairs, the candidate won five on physics in those two encounters
and all eight on complete fights. Mean total physics fell from 5,718 to
5,554 ms, with 1,166 / 1,026 physics misses and 140 / 127 scenario
misses. Scenario p99 rose from 57.08 to 57.93 ms. Across the 22
unpaced pairs, encounters two and three had 732 / 733 physics misses
and 49 / 52 scenario misses. The candidate was slower on physics in
15 pairs, averaging 934 / 937 ms.

**Which change matters at startup?** Eight additional unpaced
three-encounter comparisons rotated HEAD, cache only, both changes
and velocity only. Mean physics in encounters two and three took
973, 956, 986 and 960 ms respectively. The cache alone won four
of eight and velocity alone won six. The combination won two,
with 18 / 14 scenario misses against HEAD. Neither individual
change reproduced the combined slowdown in this small screen.

In four separate 12-encounter comparisons after 520 rehearsal ticks,
those same builds averaged 4,320, 4,298, 4,302 and 4,371 ms of physics
respectively. Median impact took 13.63, 14.01, 13.39 and 13.78 ms.
Physics misses were 204, 203, 194 and 221. No scenario missed.
The combination had the fewest physics misses. The cache alone had
the lowest mean total but gave up the impact improvement.

Counting the 14 short pairs above and the eight four-way checks,
the combination lost 18 of 22 on physics in encounters two and
three. Mean physics rose from 939.51 to 954.22 ms per 128 ticks
(+0.11 ms per tick). Physics p99 rose from 25.65 to 26.09 ms and
misses from 734 to 761. Mean scenario time took 1,069 / 1,070 ms,
p99 fell from 47.40 to 38.39 ms and misses fell from 51 to 49.
The owner provisionally accepted the short startup tradeoff in
`b8067cd0` under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
Reopen it before a startup capacity claim or if the cost repeats
at 32 Hz or after rehearsal. Compare tier transitions and scheduling
against the single-change controls. The cause remains open.

At 256, six 12-encounter pairs took 1,840 / 1,842 ms of physics
and missed 12 scenario deadlines each.

**Short controls.** Mean total physics in ms over a third 57-tick
world after two verification worlds. No scenario misses.

| Dimension and bodies | Shared front (pairs) | Split front (pairs) |
| --- | ---: | ---: |
| Spatial 256 | 134 → 116 (2) | 136 → 119 (2) |
| Spatial 512 | 165 → 165 (2) | 167 → 162 (6) |
| Spatial 1,024 | 368 → 368 (4) | 355 → 354 (4) |
| Planar 256 | 98 → 96 (2) | 121 → 132 (2) |
| Planar 512 | 122 → 122 (20) | 129 → 137 (6) |
| Planar 1,024 | 154 → 154 (4) | 168 → 148 (2) |

The first eight shared planar pairs at 512 rose from 120 to 135 ms.
Twelve more fell from 123 to 114 ms. Over all 20, physics misses
fell from 20 to 15. The split comparison divided three wins each at
512 with nine physics misses per build. At 256 one more planar split
tick missed physics in two pairs. Pure planar response does not use this cache.

**Verification.** Three new characterization tests passed on HEAD first.
They cover replacement of both tangents, recycled supplier identity,
second-body overflow, frozen axes and preserved spin. Separate spatial
replays at 512 and 1,024 matched every row, work digest and terminal
hash over 16,000 ticks each. Managed memory at frame 16,008 remained
within 400 bytes of frame 72 in both runs. Windows x64 Release /
ReleaseLean passed 10,399 / 10,259 tests with full reported line,
branch and executable-method coverage. Linux x64 passed 7,648 / 7,547
focused tests. All 14 shared fixtures agreed across those four lanes.
ARM64 was untested locally.

Local evidence in `artifacts/melee-response-e3ea74b4/` includes source
and module hashes, per-launch timings, recovery, allocations and raw
traces. Use the Y series for the proposed version. The R series
measures the discarded refinement experiment.

<a id="spatial-melee-targeting"></a>

#### 2026-12-31 · Spatial melee targeting after the second clash

**Decision.** Keep 058 open. Retain the 1,024 synchronized attackers,
six response passes and the host's runtime choices. Under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
the owner provisionally accepted [the previous change](#spatial-melee-warm-start)
and separately accepted retaining this revision with its opening
and physics cost on 2027-01-01. Recheck frame 33 before claiming
startup capacity. The 10 ms physics target stays open under 058.

**Reference.** Use Gravitas `b8067cd0`, SwiftCollections `a2e6b27f`,
FixedMathSharp `d35a8113`, GridForge `f5d025eb` and Chronicler `9cf9296f`,
Release on Windows x64, i7-9700K, SDK 10.0.405, runtime 10.0.16.
In two initial unpaced launches, median frame 82 took 52.22 ms versus
19.14 ms one encounter later. Paced at 32 Hz it took 36.07 ms versus
18.52 ms at frame 86. Frame 82 is the fifth targeting round, just
after the second clash.

**Where the time went.** A separate instrumented frame 82 spent
0.10 ms preparing requests, 42.72 ms inside the batch and 0.15 ms
resolving strikes. Within the batch, traversal took 30.35 ms and
sorting 18,860 candidates by bounds took 4.01 ms and 86,702
comparisons. The timers themselves add overhead.

- Ordered fronts forced distant neighbors into the same subtrees.
  SwiftCollections' two planar BVH wrappers now choose by growth cost
  and repair splits exceeding 2:1 leaves after an edit. This cut
  visits from 826,774 to 107,464 per round on the instrumented tree.
  All 12 rounds kept 7,644 filtered candidates and 2,556 ordered hits.
  Generic and 3D trees retain the original selection rule.
- Gravitas skips the preliminary bounds sort only for projected
  circles. The closest and directional reductions and all-hit sort
  still order by distance then collider ID. CCD and static surfaces
  keep their existing candidate order.
- In two four-way 32 Hz comparisons, median time outside physics at
  frame 86 measured 7.15 ms on HEAD, 5.79 with sorting removed,
  3.89 with the tree alone and 2.72 together. At frame 82 the
  same figures were 16.20, 16.13, 13.30 and 13.46 ms.

**Why the first version needed another pass.** In ten paced pairs
the first combination cut frame 82 misses from eight to three but
introduced seven at frames 75–76. Both builds missed 156 deadlines
across 1,920 ticks. Median insertion cost in a separate default JIT
probe rose from 0.987 to 1.664 ms for 4,096 random squares.
The revised tree expands ancestors while descending and uses
existing scratch to revisit only splits at risk of imbalance.
See [SC-Benchmark-012](https://github.com/mrdav30/SwiftCollections/blob/develop/docs/feature-work/benchmark-signal-hardening-backlog.md#sc-benchmark-012).

**Compilation.** Three separately instrumented pairs found about
9 ms of synchronous compilation in commands and 6 ms in physics on
frame 82, with none in the query batch. One late-attached runtime
trace identified `MeleeWorkload.Command` and
`PublishCollisionPositionStates` in those windows. It also saw
`BeginLateSimulateBodies` and `PrepareCollisionPartitions` compile
on frame 71 and `DistributeCandidates` on frame 75. Tracing changed
when these bursts occurred. Two diagnostic pairs with Quick JIT
disabled showed no synchronous compilation in those three windows.
No application settings changed.

Gravitas keeps the shared motion and collider refresh routines out
of the compiled body loops with two `NoInlining` annotations.
The final diagnostic comparison reduced the optimized
on-stack replacement code in the body, partition and publication
loops from 9,752 / 9,918 / 7,132 to 1,402 / 395 / 312 bytes.
In three new instrumented pairs, median synchronous compilation
in physics on frame 82 fell from 6.27 to 0.50 ms. Commands still
spent 9.06 → 9.34 ms compiling. The batch had no synchronous
compilation in either median. The host owns command code and timing.

**Revised proposal.** Alternate fresh HEAD and proposed builds.
Repeat both sides on detected dotnet process overlap. Each launch
starts with eight steps followed by 64 ticks per encounter. Rehearsal uses 520 ticks in a
separate world. At 32 Hz wait until each frame is due, catching up
when late. Otherwise advance immediately. Measure physics against
10 ms and the complete scenario against 31.25 ms. Subtract physics
within each tick before taking the outside median. All times are ms.

| Paced 1,024 | Median physics | Median outside | Median scenario | Scenario misses / 20 |
| --- | ---: | ---: | ---: | ---: |
| 80 last approach | 22.90 → 12.97 | 0.22 → 0.21 | 23.09 → 13.16 | 7 → 0 |
| 81 clash | 15.25 → 15.35 | 0.26 → 0.28 | 15.52 → 15.60 | 1 → 0 |
| 82 targeting | 17.99 → 12.42 | 16.99 → 12.26 | 35.14 → 25.03 | 20 → 0 |
| 86 targeting | 10.18 → 10.36 | 7.75 → 2.70 | 18.35 → 13.11 | 0 → 0 |

Across two sets of ten pairs, the revised build met the scenario
deadline for **every tick of encounters two and three**, including
75–76. Frame 75 median rose from 18.14 to 22.47. Its only miss
was on HEAD. Across those 2,560 ticks per build, scenario p99 fell
from 32.33 to 23.46, peak from 41.01 to 27.23 and misses from 30
to zero. Total scenario time including startup fell in all 20 pairs.
Worst backlog fell from 450.95 to 297.96 and longest recovery from
43 to 38 ticks.

**Opening tradeoff.** At 1,024 the first encounter missed 144 → 151
times, then 143 → 147 on repeat. Frame 33 is a hold with no targeting.
It missed 4 → 7 times, then 0 → 3. Its combined scenario median
rose from 19.01 to 32.31. First targeting (frame 18) fell from 127.84
to 80.47 and missed in all runs. Overall misses fell 317 → 298.

Three additional pairs with runtime event tracing observed 25
synchronous compilations in frame 33 physics for both builds.
They consumed 2.03–2.14 ms per launch. The first was
`SleepIslands.Begin`. Physics took 21.57–32.45 ms, of which
16.97–27.94 elapsed **before** that event. The remaining span
varied only from 4.50 to 4.81. In the earlier counter-only
pairs, frame 33 physics medians were 23.38 → 20.42. These probes
change timing. The first sleep-island compilation alone cannot
explain the swing. Next compare motion, collision distribution,
response and simulation-thread cycles before the sleep pass
across frames 27–37, alongside background compilation.

Physics totals split evenly. Over all 3,840 ticks per build its
p99 fell from 69.07 to 68.13 and peak fell from 88.12 to 81.22.
Physics misses rose from 1,122 to 1,214 including 549 → 610
in the first encounter. Keep 10 ms as a separate gate.

At 512, frame 82 median fell from 13.80 to 12.24. All six improved
total scenario time. Across 1,152 ticks per build, scenario p99 fell
from 51.93 to 40.14 and misses fell from 39 to 24, all in the first
encounter. Physics misses fell from 183 to 180, though only two of
six improved total physics time.

**Rehearsal and NativeAOT.** Each rehearsed set measured four
pairs of 32 encounters (8,192 ticks per build) after 520 practice
ticks. The repeat used identical settings. NativeAOT used four
pairs of 12 encounters with no rehearsal on Windows x64 and
eight more pairs at 512. Both
disposable native publishes retained host trimming warnings.

| Mode and bodies | Physics p99 | Physics misses | Scenario p99 | Scenario peak | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| Rehearsed 512 | 6.43 → 6.92 | 1 → 12 | 7.89 → 7.20 | 10.64 → 50.24 | 0 → 1 |
| Rehearsed 512 repeat | 6.42 → 6.19 | 0 → 1 | 7.74 → 6.45 | 11.53 → 14.85 | 0 → 0 |
| Rehearsed 1,024 | 14.49 → 14.53 | 968 → 1,066 | 18.68 → 15.02 | 38.08 → 62.66 | 3 → 6 |
| Rehearsed 1,024 repeat | 14.57 → 14.47 | 1,023 → 1,010 | 19.14 → 14.85 | 59.08 → 33.42 | 8 → 1 |
| NativeAOT 512 | 9.63 → 10.97 | 20 → 54 | 12.36 → 11.60 | 50.35 → 56.75 | 1 → 3 |
| NativeAOT 512 repeat | 9.53 → 9.44 | 43 → 29 | 12.12 → 9.83 | 19.74 → 39.29 | 0 → 1 |
| NativeAOT 1,024 | 20.81 → 20.06 | 1,091 → 999 | 31.16 → 20.67 | 46.64 → 25.14 | 30 → 0 |

At 512, one 50.24 ms hold exceeded the scenario budget. In the
repeat all four pairs improved total physics and scenario time.
The one new physics miss was a 14.80 ms hold at frame 1,368.

At 1,024, seven of eight rehearsed pairs improved total scenario
time. Three improved total physics. All 256 last approaches and all
256 clashes on each build exceeded 10 ms. The first set included
a 62.66 ms targeting tick on the revised build. In the repeat,
the only revised miss was the first clash, while HEAD peaked at
59.08 ms. CPU samples sometimes exceeded 80% during long runs.
Keep both comparisons. Load samples cannot identify the cause
of individual misses.

At 1,024, NativeAOT improved total physics and scenario in every
pair. Median targeting time outside physics fell from 14.78 to
4.28 ms. Of the 30 previous misses, 28 came during targeting and
two during ordinary holds. At 512 all three new misses clustered
in frames 145–151 of one launch. In the repeat, frame 147 took 39.29 ms
on the revised build. Both clusters were in the second pair with
the revised process first. None of those four ticks allocated.
Across the twelve 512 pairs, total scenario time improved in eleven,
scenario p99 fell 12.14 → 10.40 and misses rose 1 → 4. The earlier
HEAD miss was on frame 16. Keep this unresolved under 058. Reverse
the starting order and compare thread cycles with wall time at
frames 145–151. No per-tick scheduling evidence establishes a cause.

**First-clash control.** An earlier probe held six encounters
and 520 rehearsal ticks fixed and changed only the disposable
`SustainedRun` recording array from 392 to 2,056 rows. It sampled
`GC.CollectionCount(2)` either side of frame 17 physics. Across three
pairs per size, no small-buffer launch recorded a generation-2
collection there. Every large-buffer launch did. Physics medians
with the small → large buffer were 19.28 → 40.79 on HEAD and
17.16 → 28.22 with the earlier tree and sort changes alone.
The work digest and replay rows agreed.
Recording capacity can influence this comparison. Keep it fixed
under 061. The production library and committed runner are unchanged
by the probe.

**Unpaced starts.** At 1,024, five fresh pairs cut frame 82 median
from 54.82 to 26.57 and six repeats cut it from 55.47 to 28.98.
All eleven HEAD launches missed at 82. The revision met that
deadline in every launch. Total scenario time improved in ten
of eleven pairs. Across 2,112 ticks, scenario misses fell 195 → 189
and physics misses rose 794 → 925. Peak scenario rose 149.80 → 168.56,
with worst backlog rising 605.22 → 689.66. The slowest revised
launch had 61–89% CPU samples. In the repeat, scenario misses held
at 100 per build and worst backlog fell 493.54 → 383.36.

**Short controls.** Run `melee-{2d|3d} {256|512|1024} {shared|split} sync`
in two alternating pairs each, plus four split spatial pairs at
512. Preserve the two verification worlds before 57 timed ticks.
The first 28 pairs had no scenario misses. In split spatial 512
five of six improved total physics and scenario. Physics p99 rose
8.08 → 8.59 and scenario p99 fell 17.21 → 9.43. In split planar 512,
both pairs cost more in physics (mean total 96.55 → 149.31).
Eight more split planar 512 pairs raised mean physics from 107.57
to 119.07 with six physics misses per build. Across the ten split
pairs, scenario p99 rose 14.22 → 15.65. All six shared planar
512 comparisons improved total scenario time and scenario p99 fell
19.02 → 15.67. At 1,024, five additional planar pairs per front
left seven per layout. Scenario p99 was 16.16 → 16.31 split and
16.51 → 19.05 shared. None of the 22 extra pairs missed the
scenario deadline. Keep the third-world startup checks under 061.
Planar targeting does not use the projected 3D circle path.

**Allocation.** At paced 1,024, both builds allocated 14,473,568 B
during the first measured encounter in the original ten pairs.
Across paced, unpaced, rehearsed and NativeAOT sustained timings,
both builds recorded zero physics and scenario bytes after the first
encounter. Memory observations in the separate replay mode include
the cost of the recorder.

**Reproduction.** Use the Release benchmark DLL with
`sustain measure melee-3d 1024` or `512`, set
`GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES`
to the encounter count above and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES`
to 0 or 520. For the paced driver, wait before commands until
(frame − 1) / 32 seconds after frame 1. Sample after the wait.
For attribution, bracket commands, physics, request preparation,
batch and resolution with timestamps and per-thread `JitInfo`
counters. Trace JIT start and method load events in separate launches.
Use `sustain replay` separately for the long comparisons.

**Verification · 2027-01-01.** New tests for separated runs and removal balance
failed on committed SwiftCollections and passed with the change.
The projected-circle characterization passed on both versions. It
covers ties, directions, masks, empty and populated batch ranges,
candidate counts, removal and restoration. A separate fixed 3D
comparison matched node links and raw query order over 16,384
seeded edits and probes. Treat raw planar order as topology dependent.

Windows x64 Release / ReleaseLean passed 10,400 / 10,260 Gravitas
tests and 2,576 / 2,419 SwiftCollections core plus companion tests.
Both profiles reported full line, branch and executable-method
coverage in both repositories. The provider suite used its own
FixedMathSharp pin `f038d792`. Linux x64 passed 7,677 / 7,576
focused Gravitas checks. All 14 shared replay fixtures matched on
the four x64 lanes. ARM64 remains unverified locally.

At 512 and 1,024, independent spatial replays over 250 encounters
matched HEAD on all 16,000 measured rows, work digests and terminal
hashes. Managed memory at frame 16,008 stayed within 300 bytes of
frame 72 in each proposed replay. The 1,024-body planar replay
matched over 768 ticks.

For local evidence see `artifacts/melee-targeting-b8067cd0/`.
Use Z for the revised comparison. Stage tables include signed p99
headroom, maxima, misses, allocation, longest run and recovery.
The launch log retains discarded overlaps. The traces, input hashes,
source patches, module manifest and diagnostic drivers are local.

<a id="spatial-melee-clash"></a>

#### 2027-01-01 · Sustained spatial approach and impact

**[058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
Benchmarked `4175c049` first on Windows x64, i7-9700K, SDK 10.0.405,
runtime 10.0.16, Release and default JIT. Isolated source builds used
FixedMathSharp `d35a8113`, SwiftCollections `825ac4dd`, GridForge
`f5d025eb` and Chronicler `9cf9296f`. The first 32 shared encounters
at 1,024 after 520 rehearsal ticks put every last approach and first
clash above the 10 ms physics budget. Medians were 13.36 and 16.75 ms.
The corresponding 12-encounter reference at 512 gave 5.65 and 7.41 ms.
Keep the 31.25 ms partial scenario separate from physics and host cost.

**Investigation.** On the original build both ticks nominated 4,342
candidates. The response queue grew from 2,556 to 2,812 pairs.
The biggest change was in passes two through six. On the following
targeting tick those passes settled in 0.60 ms. Separate process
screens counted simulation-thread cycles. Resolving members once
and ordering voxel runs helped throughout the encounter. Deferring
mass reads and simplifying refinement added most on the clash.
Changing the shared signed-axis arithmetic, moving normalization to
the first pass and skipping the live wake lookup did not justify
the extra assumptions.

**Decision.** Resolve registered members into cell-local order in
service scratch. Preserve separated retained pairs and check the live
awake gate at the physical address. When a wake can extend the queue,
keep the full sort and heap. Otherwise order contiguous voxel runs,
breaking ties by original position. A physical voxel belongs to one
cell, where nominations already follow source, partner role and ID.
The high bit of the unsigned target key encodes role. The remaining
31 bits retain every nonnegative collider ID.

Borrow each active manifold sample while its group is stable.
Capture incoming motion before correction. Only the general pass
needs response wrappers for correction and warm starting. A retained
frictionless, inelastic row uses the same checked inelastic calculation
as a new contact after testing current motion. Keep spin, freeze,
overflow, exact retry, warm loads and all six solver passes intact.

**Storage.** Reuse the static ID buffer for run offsets once collection
is closed. Reserve for eligible cells, sleeping supports and the largest
cell. Cap member references at registered colliders and release those
references after dispatch. Sizing only for the largest cell introduced
152 B during distributed movement. The retained version removed that
growth. Short shared-front physics allocations at 1,024 fell from
14,436,616 to 14,371,912 B across the fight, including first use.

**Measurement.** Run `dotnet Gravitas.Benchmarks.dll sustain measure melee-3d 1024`
and repeat at 512. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_SOAK_CYCLES=32` and
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520`. Alternate launch order
in fresh processes. Keep all 2,048 measured ticks per run for totals
and tails. Compare frames 16 and 17 of encounters 4–32 separately.
Use zero rehearsal for three-encounter startup checks. The paced host
waits before each tick against a 32 Hz schedule and catches up when late.

**Sustained results.** Two sets of four pairs per size, 16,384 ticks
per build per size. Times in ms. Medians use 232 later encounters.
Mean physics totals per launch fell in eight of eight pairs at 1,024
and six of eight at 512. Both sizes allocated zero scenario bytes
after the first encounter. CPU load varied even outside known jobs.

| Bodies | Last approach | Clash | Ordinary hold | Mean physics total | Physics p99 / misses |
| --- | ---: | ---: | ---: | ---: | --- |
| 1,024 | 15.09 → 14.10 | 19.41 → 17.87 | 12.93 → 12.24 | 16,884 → 15,884 | 19.96 / 5,306 → 18.11 / 4,912 |
| 512 | 6.08 → 5.39 | 7.71 → 6.64 | 5.08 → 4.54 | 6,776 → 6,199 | 8.62 / 50 → 8.19 / 49 |

| Bodies | Scenario p99 | Headroom | Maximum | Misses | Worst backlog | Longest recovery |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 1,024 | 20.84 → 19.00 | +10.41 → +12.25 | 84.89 → 59.73 | 22 → 16 | 53.64 → 41.83 | 4 → 5 ticks |
| 512 | 9.08 → 8.69 | +22.17 → +22.56 | 38.63 → 41.72 | 3 → 1 | 7.38 → 10.47 | 1 → 1 tick |

At 1,024 **every** later last approach and clash exceeded 10 ms.
Later approach physics p99 rose 21.35 → 24.38 and clash p99 rose
26.66 → 26.87. Frames 2,000–2,001 took 44.60 and 59.73 scenario ms
in one candidate process. The second set had no later approach or clash
scenario misses on the candidate. Its opening encounter missed both in
one launch. The original build missed every opening clash across the
two sets. At 512, scenario p99 initially rose 8.32 → 8.67, then fell
9.58 → 8.77. The single new 41.72 ms miss was during withdrawal.
Later clash physics misses fell from 23 to 13 at 512.

**Quieter repeat.** Two further pairs per size with lower background
load are separate from the eight above. Over 4,096 ticks per build
at 1,024, mean total physics fell 8.6% and physics misses 570 → 246.
Later approach and clash medians fell 11.89 → 10.66 and 14.57 → 13.04.
The revised build exceeded 10 ms on 55 of 58 later approaches and
every later clash. Ordinary holds fell 9.85 → 9.07. Scenario p99 fell
14.99 → 13.50, but opening clash misses rose 1 → 2. Each recovered
next tick. At 512 both builds met both budgets on every tick. Physics
p99 fell 6.44 → 5.62 and scenario p99 fell 6.61 → 5.96.

**Attribution.** Separate timers on three paired 12-encounter runs
gave 27 later samples per frame. These are independent medians in ms.
The first response pass includes correction and cached impulse use.
The graph column includes preparation and traversal outside the passes.

| 1,024 bodies | Motion | Partition prep | Collect | Order | Dispatch | Graph | First pass | Later passes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Last approach | 0.24 → 0.25 | 0.60 → 0.61 | 1.11 → 0.97 | 0.43 → 0.11 | 2.50 → 2.47 | 1.70 → 1.72 | 1.90 → 1.87 | 2.74 → 2.15 |
| First clash | 0.26 → 0.24 | 0.67 → 0.61 | 1.11 → 1.00 | 0.43 → 0.10 | 2.78 → 2.76 | 1.92 → 1.91 | 2.62 → 2.51 | 4.96 → 4.14 |
| Next targeting | 0.27 → 0.25 | 0.65 → 0.62 | 1.11 → 0.96 | 0.43 → 0.10 | 2.73 → 2.81 | 1.93 → 1.89 | 2.62 → 2.62 | 0.44 → 0.32 |

Two separate pairs counted simulation-thread cycles. Across 58
later encounters per build the medians fell from 43.28 to 38.69
million cycles on approach and 53.27 to 47.25 million on impact.
The largest approach sample rose 53.92 → 55.12 million. These
measurements support a reduction in work but cannot explain the
wall-clock outliers in other processes.

**Startup.** At 1,024, twenty paced pairs reduced total scenario
time in 18 launches. Total scenario misses rose 302 → 303 despite
opening misses falling 302 → 301. In encounters
two and three, 19 pairs improved but scenario p99 rose 21.98 → 23.87.
Frame 82 took 34.77 ms once and 85 took 33.71 once. Both recovered
next tick. Neither build missed those encounters in the second set
of twelve. Worst backlog rose 440 → 462 ms and longest recovery
46 → 47 ticks across all launches. The revised peak was 139.96 ms
on frame 17. Frames 75–76 stayed within the scenario budget.

| Frame | Median physics | Median scenario | Slower physics / 20 | Scenario misses |
| --- | ---: | ---: | ---: | ---: |
| 16 | 77.26 → 74.00 | 77.57 → 74.35 | 5 | 20 → 20 |
| 17 | 66.82 → 71.83 | 67.38 → 72.41 | 18 | 20 → 20 |
| 33 | 30.70 → 27.69 | 30.94 → 27.95 | 10 | 8 → 8 |
| 75 | 19.87 → 23.65 | 20.11 → 23.89 | 19 | 0 → 0 |
| 81 | 16.94 → 15.42 | 17.27 → 15.63 | 2 | 0 → 0 |
| 82 | 13.06 → 12.22 | 25.28 → 24.60 | 5 | 0 → 1 |

Twelve unpaced pairs missed 192 → 181 scenario deadlines overall
and 13 → 6 in encounters two and three. Frame 17 still took longer
in nine pairs. Frame 75 moved both ways. One candidate frame 20
took 186.96 ms. Maximum backlog rose 436 → 608 ms and recovery
47 → 52 ticks. Keep first use separate under
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

At 512, eight paced pairs missed 43 → 41 deadlines, all in the
opening encounter. Peak backlog fell 40.55 → 34.22 ms. Scenario
p99 in encounters two and three moved 13.37 → 13.45 ms.

Four paced diagnostic pairs at 1,024 put median simulation-thread
compilation inside physics at 2.14 → 8.85 ms on frame 17 and
11.10 → 15.12 on 75. Both builds recorded two collections on 17.
Frame 81 had zero median thread compilation on either build. Two
separate event traces caught `DistributeCandidates` compiling on
the candidate simulation thread on 17 in both launches and on 75
in one. Tracing changed timing. Test separating closed runs from
the deferred wake loop while sharing the live contact visit. Keep
the host runtime defaults and repeat the uninstrumented controls.

**Short controls.** The separate `melee-3d 1024 shared sync` case
times a third world after two verification runs. In ten pairs, median
frame 16 physics rose 20.05 → 30.61 ms and frame 17 fell 19.81 → 14.30.
Scenario p99 rose 24.16 → 30.19 and misses rose 0 → 4. Eight split
pairs moved p99 from 22.20 to 24.31 and misses from 0 to 2. All six
misses occurred on 16 and recovered next tick. Both sets showed the
regression despite total scenario time improving in 15 of 18 pairs.
The planar shared case at 1,024 moved 163.83 → 167.33 ms mean
physics in six pairs with no scenario misses. The repeat set split
evenly. Pure 2D code was unchanged.

At 256 split, the short frame 17 physics median rose 8.12 → 12.55 ms,
adding seven physics misses in eight pairs. At 512 shared it rose
8.60 → 10.13, adding two in four pairs. Neither dimension exceeded
the scenario budget on either front at 256 or 512. Include these
smaller cases in the startup decision.

**Movement controls.** All work traces agreed. Three pairs per
workload gave mixed results. Unit-world mean physics totals moved
289 → 304 ms at 512 and 886 → 898 at 1,024. Distributed wake moved
117 → 126 on unit voxels and 179 → 161 on the older layout. Each
had runs in both directions. Supported mass movement at 1,024 fell
981 → 850 ms. Its only scenario miss was a candidate frame 137 at
33.68 ms, with 1.17 inside physics. Recheck before changing a
movement boundary. Keep the separate replacement investigation.

**Windows x64 NativeAOT.** The separate standalone host used the same
workloads and pins for 12 encounters without rehearsal. Mean total
physics fell 11.2% at 1,024 and 14.8% at 512, winning every complete
pair. Later approach and impact medians at 1,024 fell 19.23 → 16.78
and 24.20 → 20.89 ms. No recurring scenario allocations appeared.

| Bodies | Pairs | Physics p99 / misses | Scenario p99 / max / misses | Worst backlog / recovery ticks |
| --- | ---: | --- | --- | --- |
| 1,024 | 10 | 24.56 / 4,417 → 21.68 / 3,010 | 25.52 / 50.20 / 10 → 23.09 / 49.00 / 10 | 21.64 / 4 → 21.22 / 5 |
| 512 | 4 | 10.99 / 56 → 8.99 / 16 | 11.22 / 32.73 / 1 → 9.70 / 47.05 / 1 | 1.48 / 1 → 15.80 / 1 |

At 512 the original miss was on frame 373 and the new one was on
670. Both recovered in one tick. The earlier 145–151 cluster did
not recur in this sample. Keep the larger peak visible.

**Correctness.** One original build exited in the measured match
during screening. Discard the incomplete pair. See
[217](../issue-tracker.md#grv-issue-217) for the payload, debugger
repeats and separate pooling checks. A separate committed NativeAOT
launch failed the [floor support gate](../issue-tracker.md#grv-issue-218)
on frame 691. Exclude that pair and the overlapped pair. Neither
incident has an established cause or fix.

Separate `sustain replay` processes with 250 encounters matched every
row, work digest and terminal hash on both spatial sizes. The 768-tick
planar control at 1,024 also matched. Both library targets built.
Windows x64 passed 10,404 Release and 10,264 ReleaseLean tests with
full reported line, branch and executable method coverage. Linux x64
passed 10,403 and 10,263, then all 37 response invariants per profile
including the added bodyless case. All 14 shared replay fixtures agreed
across those four lanes. ARM64 remains unverified for this change.

**Disposition.** Retain the change provisionally for review and
track startup costs under 061. Resolve or explicitly accept those
costs before claiming startup capacity.
Reopen this tradeoff if the extra misses recur after rehearsal or
spread to later encounters. The [incident checks](#spatial-incident-checks)
cleared the way for the [distribution compilation comparison](#spatial-distribution-compilation).

**Evidence.** Local captures in `artifacts/melee-clash-4175c049/`
include run order and exclusions, inputs, module hashes, stage
headroom, peak, recovery and allocation tables, control data, probe
sources and the original incident payloads. See `readme-local.md`.
Keep 058 active. No new capacity claim follows from these results.

<a id="spatial-incident-checks"></a>

#### 2027-01-01 · Spatial melee incident checks

Close [217](../issue-tracker.md#grv-issue-217) and
[218](../issue-tracker.md#grv-issue-218) as **unreproduced on one machine**.
Neither original failure identified the bad reference or body.
Keep both quality gates and exclude the failed comparisons. Reopen
on any recurrence, broken pair invariant or unexpected replay difference.

**Controls.** Both tracker workloads ran first on clean `868d98b0`
with the same dependency revisions as `4175c049`, SDK 10.0.405 and
runtime 10.0.16. Both matched the successful archived work rows and
terminal hashes. Verified the original Windows files against their
SHA-256 manifests and reran them directly. Rebuilt DLLs have different
file hashes. These are correctness checks only.

| Windows x64 debugger launches per revision | Default scheduling | One per logical processor | Further unpinned repeats | Separate JIT controls |
| --- | ---: | ---: | ---: | ---: |
| 217 · JIT · 520 rehearsal frames then 2,048 measured ticks | 1 | 8 | 4 | 2 |
| 218 · NativeAOT · 768 measured ticks without rehearsal | 1 | 8 | 4 | — |

All 56 fresh launches matched work, order and terminal hashes.
The JIT controls disabled tiering and tiered PGO separately.
Use the [first-chance capture procedure](#planar-incident-checks).
For the native executable load its matching PDB with `-y .` and
insert `bp /1 Gravitas_Benchmarks!RhpThrowEx ".dump /ma C:/captures/native.dmp; r; k; lm; gc"`
and `bl` before `g`. Verify the breakpoint and use unique dump paths.
The caught null control and four deliberate native failures produced
dumps. No workload fault triggered either capture.

**Active pairs.** Separate probes on both revisions checked 8,868,424
queued visits per match before eligibility testing, with 10,710 reuses
and a peak of 4,342 pairs. No stale tokens, duplicate dispatch entries,
missing registrations or inconsistent owner and holder links appeared.
Repeating with forced compacting collections before selected snapshots
gave the same results. A deliberate null endpoint in the probe stopped
at frame 691, slot 0. That frame was chosen for the control. The
original fault frame remains unknown.

Bypassing pair reuse on `868d98b0` preserved every physical work row
but changed the authoritative terminal hash to
`c5f2b42bb27a26e065411f851d8873c4`. Both endpoint ordinals matched
in order for all 4,342 active pairs. Of those pairs, 1,530 had version
9 under reuse and 2 with fresh allocation. In a second diagnostic hash,
changing only the [PairVersion](../../../src/Gravitas/CollisionHandling/Pairs/3D/CollisionPair.ReplayHash.cs)
input to 2 reproduced the fresh result exactly. The [pool count](../../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.ReplayHash.cs)
enters only the optional solver-cache hash. This explains the diagnostic
difference and leaves the original exception unexplained.

**Floor support.** Native probes on both revisions inspected 786,432
floor links per match, including 589,824 awake visits. Pair lifetimes,
owner lookups and reciprocal links held. Awake contacts had the current
frame and partition stamps and a nonempty manifold. At frames 681–691
and at phase 51 of each of the 12 encounters, all 1,024 bodies had
raw height 2,094,257,932 and zero vertical velocity. Repeating with
24 forced compacting collections agreed. In separate controls at frame
691, slot 511, the probe distinguished a missing lookup, empty manifold,
stale frame and out-of-range height. These were injected faults.

**Replay and limits.** Separate measure and replay processes on
`868d98b0` agreed across JIT and NativeAOT on Windows and Ubuntu 24.04
x64 under WSL. Each archived Windows build also matched its workload's
replay frame by frame, including peak and state. The replay digests
were `a6a0b60609ebfd955e54e56a5d2a5019` for 217 and
`73360df976f1c65fb99fc9151a706d00` for 218.
All runs shared one processor. Keep independent Windows verification
in [Phase 15](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).
Local `artifacts/spatial-incidents-868d98b0/` contains `runs.csv`,
`logs.zip` with probe scripts and `windows-inputs.zip` with binaries,
symbols, hashes and launch instructions. All four extracted builds passed.

<a id="spatial-distribution-compilation"></a>

#### 2027-01-01 · Spatial distribution during startup

**Decision.** The owner provisionally accepted the combined dispatch
and solver revision for review. Keep [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
open through [Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10). Revisit before claiming startup
capacity or if late misses recur after rehearsal. Separate the paced
voxel sort on frame 47 from unpaced p99 on 16–18. The sustained
[058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
contact work can proceed independently. No dependency, host setting
or budget changes.

**Question.** How much of the [early clash cost](#spatial-melee-clash)
comes from compiling the loops that order and visit physical voxel runs?
Start from `0a792ccd` with the [incident check](#spatial-incident-checks)
pins. Use Windows x64 Release, SDK 10.0.405 and runtime 10.0.16.
Use fresh processes, the default JIT and the same benchmark DLL per
comparison. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_SOAK_CYCLES=3` and
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0` for
`dotnet Gravitas.Benchmarks.dll sustain measure melee-3d 1024`.
Keep the eight warmup ticks and 192 recorded ticks. Pace before commands
from the first tick at 32 Hz, catching up when late. Run unpaced
separately. Keep timing, compilation probes and replay in separate processes.

**Dispatch prototype.** Frame 16 ordered 3,576 candidates in 464 runs. Frame
17 ordered 4,342 in 972. When the runtime replaced code inside the
running loops, it compiled inlined parts of sorting and contact dispatch on the
stepping thread. Separating closed runs from deferred wakes still took
5.13 and 7.95 ms to compile on those frames. Processing one run per
helper call moved both compilations to frame 47 in a trace. Physics
there rose above 21 ms in all three instrumented repeats.

Instead, separate the scan for run starts from the sort and keep
the shared contact visit out of the three calling loops. Preserve
the same run indices, deferred wake heap, live awake checks, version
stamps and pair updates. A closed queue can still contain a sleeping
source when dynamic layers ignore each other. The [trigger cases](../../../tests/Gravitas.Tests/Partitions/SpatialTriggerWakeTests.cs)
require admission at a later shared awake voxel and reject an observer
outside the shared footprint.

| Diagnostic build | Frame 16 scan compilation (ms) | Frame 17 dispatch compilation (ms) |
| --- | ---: | ---: |
| `0a792ccd` | 5.17 | 6.80 |
| Separate scan only | 0.83 | 6.75 |
| Prevent contact visit inlining only | 5.28 | 1.49 |
| Both dispatch boundaries | 0.80 | 1.47 |

Each row is one trace. Match runtime events 145 and 143 by method on the
simulation thread within the physics window. Use separate
`DOTNET_JitDisasm=Gravitas.GravitasCollisionService:*` runs to identify
on-stack replacement. In the unpaced pilot the first replacement
code shrank from 3,955 to 470 bytes for scanning and from 3,384 to
420 for distribution, excluding separate callees. Sample
`JitInfo.GetCompilationTime(currentThread: true)` around physics
in a separate process to measure the full stepping-thread cost.

**Rejected tradeoff.** The two dispatch boundaries alone reduced
the opening spike but slowed later ticks. Over 20 pairs at 32 Hz,
median physics on 16–17 fell 147.67 → 138.42 ms. Scenario p99
fell 73.67 → 69.05 ms but misses rose 283 → 284, and physics
misses rose 1,018 → 1,082. The prototype was slower on 24–28 in 16 of 20 pairs
at each pace. Mean scenario time rose 182.76 → 189.31 ms paced
and 164.32 → 178.20 unpaced. Unpaced scenario misses rose
278 → 289 overall, including 59 → 69 on these five frames.
Short shared 512 physics rose 156.83 → 165.41 ms across eight
pairs. Sustained JIT and NativeAOT totals differed by less than
1% at 1,024 without a consistent winner.

**Check upstream.** The simulation thread spent about 2.5 ms
compiling during frames 24–28 in the median probe on either build.
Event traces showed `CollectCandidates` itself compiling for
6.6–7.4 ms on different ticks between 23 and 28. Background
method loads for pair lookup and contact response also spanned
the slowdown. This timing overlap does not establish causation.
Keep traces separate from acceptance times.

Four unpaced screens per variant tested an inlining boundary on
SwiftCollections' constrained introsort, FixedMathSharp default
zero vectors and exact zero checks, and caching source bounds
for FixedMathSharp's inclusive box test. None reliably cleared
the later spike. In six more paced triples, adding the box test
to the solver experiment below raised mean scenario time on
24–28 from 183.44 to 191.30 ms against 185.96 on the baseline.
Keep the existing dependencies and bounds comparisons.

**Revised proposal.** Borrow each sorted island as a read-only
span from SwiftCollections. Iterate by reference in the same order
through preparation, every solver pass and cleanup. During preparation
record whether the island contains a joint. A contact-only island
cannot consume a joint correction rate, so skip its extra pass.
Keep the correction calculation after support seeding for islands
with joints. The [joint test](../../../tests/Gravitas.Tests/Constraints/Constraint3DStressTests.cs)
requires a separated ball socket to pull two supported bodies
together on a frictionless floor. Inverting the joint check in a
disposable build left X velocity zero and failed only the new case
among the three contact-and-joint checks.

**Measure the revised solver and dispatch together.** Four paced
counter pairs put simulation-thread compilation during physics at
26.97 → 17.72 ms for frames 16–17 and 18.59 → 8.42 for 73–82.
Across all 192 ticks it fell 170.70 → 153.77 ms. Median thread cycles
barely changed at 6,428 → 6,414 million. On frames 24–28 compilation
was 2.29 → 2.32 ms while cycles rose 506 → 514 million. The
compilation counters alone do not explain the later slowdown.

Run two sets of ten pairs per pace, reversing which build starts the
second set. The table shows pooled deadlines and per-launch medians.
Match work, terminal state and every non-timing, non-allocation column
before comparing. Repeat both halves on detected concurrent .NET work.

| 1,024 bodies, 3 encounters | Paced at 32 Hz | Unpaced |
| --- | ---: | ---: |
| Median physics on frames 16–17 (ms) | 146.60 → 136.49 | 202.24 → 194.92 |
| Median physics on frames 73–82 (ms) | 107.39 → 94.09 | 110.38 → 107.98 |
| Median total scenario per launch (ms) | 2,113.15 → 2,099.95 | 2,274.68 → 2,235.32 |
| Physics misses | 907 → 973 | 1,181 → 1,108 |
| Scenario misses | 284 → 284 | 281 → 261 |
| Scenario p99 (ms) | 73.74 → 69.23 | 90.29 → 96.65 |
| Worst backlog (ms) | 274.40 → 263.08 | 423.98 → 387.99 |
| Longest recovery (ticks) | 35 → 34 | 41 → 39 |

The revised build won both paced physics windows in all 20 pairs.
Frames 24–28 still cost 3.81 ms more on average at 32 Hz, slower
in 15 pairs with 61 scenario misses on each build. Across 16–30
the mean scenario saved 8.47 ms. Frames 34–52 and 83–105 added
35 and 33 physics misses. Two scenario misses moved from the first
encounter to last holds 97 and 161, each recovering next tick.
Unpaced, frames 24–28 missed 61 → 52 deadlines, though mean
scenario time on 16–30 rose 9.45 ms. Scenario p99 rose
in the first set of ten and fell in the second. Neither pace met
the scenario budget on the first approach and clash.

**Where the extra physics misses landed.** Of the net increase of
66 paced misses, 65 fell between 10 and 12 ms. Counts above 12 ms
were 672 → 673. Mean total time above the 10 ms allowance per
launch fell 696.35 → 683.32 ms, summing only the excess on each
late tick. Keep the 10 ms limit. Smaller overruns still consume
time the host needs for other work.

Frame 47 had zero recorded pairs but physics rose 8.55 → 10.47 ms
in the median, with 0 → 12 misses. In four separate event pairs,
SwiftCollections' `PickPivotAndPartition` compiled on the stepping
thread during this frame in three revised runs (1.53–1.78 ms) and
no baseline runs. A further pair using
`DOTNET_JitDisasm=SwiftCollections.SwiftArraySortHelper:PickPivotAndPartition`
showed an additional on-stack replacement for the voxel run comparer
(`int, PartitionCandidate.RunOrder`) on the revised build. The
baseline reached optimized code for that sort without replacing
the running loop. Tracing pushed both builds over budget. The
lighter counters detected compilation on frame 47 in one of four
revised runs and could not identify the method. Check the timing
of background promotion against the run sort
before attributing every miss to compilation or changing the shared sort.

**Unpaced p99 is a separate startup check.** All 39 ticks at or above
the pooled scenario p99 in each build came from frames 16–18. Frame
47 missed the physics budget four times on the baseline and twice
after revision when unpaced. With launch order reversed between sets,
scenario p99 moved 87.69 → 93.63 ms in the first ten pairs and
102.43 → 97.89 ms in the second ten. More ticks exceeded 90 ms
(39 → 49) but fewer exceeded 100 ms (34 → 20). Median scenario
time across 16–18 fell 305.31 → 297.43 ms. Preserve the pooled
p99 increase of 6.36 ms as a risk. Compare approach, collision and
targeting separately during unpaced startup, including which frames
run while background compilation is active.

**Test the sort directly.** Rotate four builds through each launch
position twice, reversing order in alternate groups. Compare the
revision with two additional changes in isolated builds. Preventing
inlining of `PartitionCandidate.RunOrder.Compare` shrank the pivot
loop's replacement code from 1,193 to 244 bytes, excluding the callee.
Forcing early optimization of SwiftCollections' constrained
`PickPivotAndPartition` compiled the full method at first use
and avoided that replacement. Neither probe changes the ordering.

| Eight launches per build and pace | Paced frame 47 physics median (ms) | Paced frame 47 misses | Paced scenario misses | Unpaced physics misses | Unpaced scenario misses | Unpaced scenario p99 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `0a792ccd` | 8.53 | 1 | 113 | 466 | 120 | 86.36 |
| Revised | 11.10 | 6 | 117 | 500 | 110 | 84.22 |
| Revised with separate comparison | 9.00 | 2 | 114 | 545 | 111 | 83.59 |
| Revised with early pivot optimization | 8.63 | 1 | 112 | 503 | 112 | 88.28 |

The unpaced p99 increase did not repeat here. All four builds
still set that percentile during frames 16–18. The early pivot
improved paced frame 47, but unpaced median physics on 16–17
rose from 164.82 to 179.01 ms against 173.89 on the baseline.
Keeping the comparison separate added 45 unpaced physics misses
against the revision. Keep these screens separate from acceptance.

Two of the eight revised paced launches also missed deadlines at
110, 171 and 172, peaking at 93.09 ms. The cause is unresolved.
In four repeat pairs neither build missed after the first encounter.
Scenario misses were 60 → 59 and frame 47 physics misses were 1 → 2.

In four groups of 12 encounters after 520 rehearsal ticks, mean
physics time was 4,281 ms on the baseline, 4,294 on the revision,
4,248 with the separate comparison and 4,267 with the early pivot.
Only the separate comparison missed the scenario budget, once each
on frames 417 and 530. Neither sorter experiment justified another
compiler hint. Keep the shared sorter unchanged.

**Smaller alternatives.** Across 12 further paced comparisons,
the solver change alone matched 164 baseline scenario misses and
split the pairs evenly on physics time. Keeping only the scan
boundary with the solver improved physics in eight pairs but missed
167 deadlines. In the eight three-way runs, median frame 75 physics
was 23.98 ms on the baseline, 19.68 with the scan and solver, and
25.45 with the solver alone. Recheck the entire window if changing
the visit boundary again.

**Sustained verification.** Run 32 unpaced encounters after 520
rehearsal ticks on default JIT. For the separate NativeAOT control
publish the same scenario source with `SustainedRun.Execute` and
preserve GridForge's pool clearing hook. Run 12 encounters without
rehearsal. Compare builds within each row. Time is mean total physics
per run in ms. Misses are totals. All runs recorded zero scenario
bytes after the first encounter.

| Runtime and bodies | Pairs | Physics time | Physics misses | Scenario misses |
| --- | ---: | ---: | ---: | ---: |
| JIT 1,024 | 4 | 10,643 → 10,516 | 357 → 292 | 1 → 1 |
| JIT 512 | 8 | 4,770 → 4,743 | 0 → 4 | 0 → 0 |
| NativeAOT 1,024 | 4 | 5,307 → 5,273 | 869 → 878 | 0 → 0 |
| NativeAOT 512 | 4 | 2,415 → 2,401 | 3 → 0 | 0 → 0 |

At 1,024 the revised JIT build saved time in three pairs. Rehearsal
and loading averaged 4,611 → 4,578 ms. Scenario p99 fell 13.09 →
12.57 ms. Both missed on the opening clash in pair four and recovered
on the next tick. Peak time rose 31.39 → 36.43 ms. All 128 final
holds met the scenario budget on both builds. Across encounters
4–32, approach physics misses fell 43 → 26 but all 116 clashes
per build still exceeded 10 ms. At 512 the revised build took
14.08–20.58 ms on ticks 1,361–1,362 and 1,369–1,370 in two runs.
Those overruns did not recur in the next four pairs.

**Short controls.** Run `melee-3d <size> <front> sync` after both
verification worlds. Across six pairs at 1,024 shared, mean physics
rose 350.70 → 362.79 ms and scenario p99 rose 20.32 → 25.77 ms.
Scenario misses fell 2 → 0. In four additional shared comparisons
during the sort check, p99 fell 23.31 → 21.12 ms with one revised
miss on frame 16 (32.24 ms) against zero on the baseline. The
separate comparison also missed once on 16 and the early pivot
had no misses. Four split pairs met the scenario budget.
At 512 shared, eight pairs split evenly on physics time, averaging
160.00 → 163.59 ms. Both budgets held. At 256 shared the revised
build missed the physics budget twice in one launch. Six further
pairs split evenly with no misses and mean physics of 122.65 →
123.01 ms. Keep 256 and 512 on both fronts.

Three pairs each of `unit-world-3d distributed` and
`scale-formation-3d 1024 shared mass 8` improved total physics
every time. Unit-world movement at both sizes and the 1,024-body
shared planar control stayed within the scenario ceiling.

**Correctness.** Both targets built in Release and ReleaseLean.
Windows and Ubuntu x64 under WSL each passed 10,407 and 10,267 tests.
Windows reported full line, branch and executable-method coverage in
both profiles. All 14 shared replay fixtures agreed across those four
lanes. ARM64 was outside this local run. Windows spatial replays using
250 encounters and 520 rehearsal frames matched every recorded row,
work and terminal state on both sizes against `0a792ccd` and the
previous archived results. The 768-tick planar control at 1,024 matched
as well. The spatial replay digests at 512 and 1,024 were
`70d92d9c3a1d6956ed34464b557a8f90` and `859a2137ffac0857d49728dac2f9dd3d`.

The local `artifacts/dispatch-061-0a792ccd/` directory holds the
prototype measurements and the revision's captures. Keep setup,
complete scenario and physics separate. Count misses above 10 ms for
physics and 31.25 ms for the measured scenario. The host remains
unassessed.

## Dense combat boundary

**2027-01-01 · GRV-Benchmark-058.** Start with `a5b74042`. Use the
[Gravitas reference dependencies](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#reference-and-validation),
isolated Release builds, Windows x64, i7-9700K, High Performance,
SDK 10.0.405, runtime 10.0.16 and default JIT. Compare `f46b9b29`
including the [CCD correction](../issue-tracker.md#grv-issue-220).
No solver or dependency change. At 32 Hz, screen physics against
10 ms and the scripted scenario against 31.25 ms. Host reserve,
integrated gameplay and tolerable miss rates remain unverified.

Run [sustained melee](../../../tests/Gravitas.Benchmarks/SCENARIOS.md)
with `GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES`
as specified below and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520`.
For example, run `sustain measure melee-3d 1024 files-2`.
Omit the suffix for the original shared front. Use `melee-2d` for
planar runs. A fresh process rehearses eight encounters in a separate
world and then measures 64 ticks per encounter. Use `sustain replay`
with zero rehearsal for per-frame verification. Keep cold starts separate.

### Contact density at fixed population

Start with 12 shared encounters per size and dimension on the reference.
Check the additional layouts on the unmodified library. Screen 18
encounters per layout on the corrected runtime before the final stopped
receiver endpoint check. This discrete scene uses no CCD handoffs.
The two sides still ask for overlap, resolve six ordered passes and
scan synchronously four times per encounter. At 1,024, the grouped and
shared fronts have 512 opposing endpoints, 1,024 scans, 2,556 hits
and 1,024 successful attacks per strike tick. Changing the gaps also
moves some actors between partitions. The comparison measures the
whole formation change.

Each cell gives median physics milliseconds in 2D / 3D. Count actor
contact pairs at the first clash, excluding the floor. The last column
counts clashes over 10 ms out of 18 in each dimension.

| Layout at 1,024 | Pairs | Last approach | Clash | Hold | Strike | Clash misses |
| --- | ---: | --- | --- | --- | --- | --- |
| files-1 | 768 | 2.09 / 5.05 | 4.43 / 6.65 | 2.38 / 5.15 | 2.38 / 5.29 | 0 / 0 |
| files-2 | 1,280 | 4.12 / 6.46 | 6.69 / 8.61 | 3.46 / 6.69 | 3.46 / 6.85 | 0 / 1 |
| files-4 | 1,536 | 7.23 / 8.39 | 8.47 / 10.37 | 3.98 / 7.50 | 3.97 / 7.56 | 0 / 14 |
| files-8 | 1,664 | 7.92 / 9.37 | 8.84 / 11.07 | 4.18 / 8.00 | 4.21 / 8.14 | 2 / 18 |
| Shared | 1,788 | 8.24 / 10.55 | 9.72 / 13.05 | 4.46 / 8.84 | 4.47 / 9.09 | 5 / 18 |
| Split | 1,776 | 7.57 / 9.72 | 9.37 / 12.23 | 4.44 / 8.63 | 4.55 / 8.56 | 2 / 18 |
| Narrow | 1,912 | 10.45 / 12.79 | 10.58 / 14.16 | 4.76 / 9.63 | 4.94 / 9.99 | 18 / 18 |

Split changes target membership. Narrow doubles rank depth and halves
direct engagement. Neither removed the spatial bottleneck. For the
shared front, same-tick scenario time outside physics on strike ticks
had medians of 4.16 / 2.47 ms. At 256 and 512, shared, split, narrow
and `files-1` cleared every clash. Only one narrow spatial approach at
512 exceeded 10 ms. No scenario missed across the 30 screens.

### Refinement and dispatch

In a separate instrumented run, time the changing and stationary
paths independently. Use the last ten of 14 measured shared clashes
at 1,024. Per-row timestamps perturb the code and some windows nest.
Keep the measurements separate from acceptance timings.

- Across passes 2–6 in 3D, 5,120 floor checks returned early.
  The 8,940 changing rows spent a median 0.34 ms retrieving load and
  checking normalization, 1.16 ms refining impulses and 1.58 ms
  applying velocity. Across all six passes, 11,752 central-axis checks
  took 0.19 ms. An empty timestamp interval repeated 10,728 times cost
  0.13 ms. Even the inclusive axis time is small against the clash gap.
- In 2D, preparing 8,940 rows cost 0.74 ms and resolving them cost
  3.80 ms. Across all passes 12,260 applications spent 0.28 ms
  validating deltas and 1.63 ms updating velocities. A neighboring
  response can change spin between passes. Keep checking live motion.

In a disposable build, defer general normal validation until the
exact central-axis path fails and skip mass addition for two unit masses.
An initial four-pair screen overlapped other CPU work. Both versions
missed every clash. Repeat four pairs of 14 encounters each in alternating
order. The spatial clash median fell from 13.08 to 12.79 ms, physics
misses from 203 to 188 and aggregate physics time from 19.82 to 19.68 s.
All 56 clashes still exceeded 10 ms in both builds. Keep the original
validation order. Less than 1% across the fight and no change in the
limit did not justify changing shared arithmetic.

For a separate dispatch control, subscribe a no-op `OnContact` handler
to every actor before sleep. Compare ten shared encounters with and
without listeners, then reverse the order. Neither run includes game
logic in the callback. The first spatial comparison at 1,024 contained
an unrelated slowdown across multiple stages with listeners off.
Use the quieter repeat to assess the size of the effect.

In the repeat, median clash times with listeners off → on were
4.67 → 5.42 ms at 512 and 10.31 → 11.40 ms at 1,024 in 2D.
In 3D they were 5.63 → 5.76 and 12.96 → 13.03 ms. The planar
increase also appeared in the first screen. Every 512 clash fit.
The 1,024 spatial repeat without callbacks missed one scenario
deadline (31.83 ms). Results and terminal state matched in each pair.

### Sustained sessions

Compare 250 encounters (16,000 measured ticks) per launch, alternating
reference and branch order between sizes. Repeat on the branch in
fresh processes for 160 encounters (10,240 ticks). The two lower
grouped controls use three 160-encounter launches each. Times are ms.
Report counts and maxima for the rare clash, with no sustained p99
claim from 160 or 250 clashes. Physics and scenario tails cover all
ticks. Streak is the longest consecutive physics miss count.

Base is the reference. All other rows use the branch. Overlap marks
runs during other build, client or coverage activity. Exclude them
from the decision and use Check for the quiet rerun.

| Size / front | Revision, encounters | Clash median / max / misses | Physics p99 / max / misses / streak | Scenario p99 / max / misses |
| --- | --- | --- | --- | --- |
| 2D 512 | Base 250 | 4.64 / 6.63 / 0 | 4.62 / 6.63 / 0 / 0 | 4.75 / 6.92 / 0 |
| 2D 512 | Branch 250 | 4.63 / 6.60 / 0 | 4.59 / 6.60 / 0 / 0 | 4.74 / 6.93 / 0 |
| 2D 512 | Repeat 160 | 4.62 / 6.45 / 0 | 4.60 / 7.92 / 0 / 0 | 4.79 / 13.24 / 0 |
| 3D 512 | Base 250 | 5.64 / 10.63 / 1 | 5.69 / 20.88 / 5 / 1 | 6.01 / 20.88 / 0 |
| 3D 512 | Branch 250 | 5.51 / 10.66 / 1 | 5.52 / 12.24 / 3 / 3 | 5.84 / 12.31 / 0 |
| 3D 512 | Overlap 160 | 6.04 / 30.90 / 4 | 7.12 / 47.56 / 39 / 3 | 7.69 / 47.62 / 3 |
| 3D 512 | Check 160 | 5.74 / 7.74 / 0 | 5.74 / 10.16 / 1 / 1 | 6.02 / 10.23 / 0 |
| 2D 1,024 | Base 250 | 9.70 / 13.65 / 62 | 9.63 / 13.65 / 67 / 2 | 10.08 / 15.44 / 0 |
| 2D 1,024 | Branch 250 | 9.19 / 12.36 / 26 | 9.12 / 12.36 / 26 / 1 | 9.74 / 17.15 / 0 |
| 2D 1,024 | Overlap 160 | 11.28 / 92.33 / 152 | 15.32 / 131.18 / 319 / 4 | 17.95 / 131.26 / 47 |
| 2D 1,024 | Check 160 | 9.89 / 13.83 / 61 | 9.82 / 13.83 / 66 / 2 | 10.24 / 15.70 / 0 |
| 3D 1,024 | Base 250 | 12.47 / 29.28 / 250 | 13.43 / 58.92 / 1052 / 27 | 14.22 / 62.29 / 5 |
| 3D 1,024 | Branch 250 | 12.77 / 16.77 / 250 | 12.61 / 16.77 / 718 / 12 | 13.06 / 17.15 / 0 |
| 3D 1,024 | Repeat 160 | 14.14 / 68.52 / 160 | 13.81 / 68.52 / 1381 / 18 | 14.55 / 68.73 / 2 |
| 2D 1,024 files-4 | Branch 250 | 8.68 / 18.87 / 22 | 8.69 / 30.60 / 44 / 4 | 9.59 / 35.51 / 1 |
| 2D 1,024 files-4 | Repeat 160 | 9.17 / 15.64 / 4 | 9.00 / 15.64 / 4 / 1 | 9.80 / 15.75 / 0 |
| 3D 1,024 files-2 | Branch 250 | 8.68 / 13.50 / 17 | 8.97 / 23.51 / 43 / 4 | 10.37 / 23.66 / 0 |
| 3D 1,024 files-2 | Overlap 160 | 9.18 / 13.25 / 29 | 9.51 / 22.63 / 54 / 3 | 11.11 / 22.77 / 0 |
| 3D 1,024 files-2 | Check 160 | 8.62 / 11.73 / 6 | 8.69 / 13.62 / 14 / 3 | 10.00 / 14.99 / 0 |
| 2D 1,024 files-2 | Overlap 160 | 6.70 / 8.62 / 0 | 6.65 / 10.30 / 1 / 1 | 8.30 / 13.05 / 0 |
| 2D 1,024 files-2 | Repeat 160 | 6.81 / 8.28 / 0 | 6.74 / 8.28 / 0 / 0 | 8.45 / 42.64 / 1 |
| 2D 1,024 files-2 | Check 160 | 6.66 / 7.55 / 0 | 6.60 / 7.55 / 0 / 0 | 8.29 / 11.26 / 0 |
| 3D 1,024 files-1 | Overlap 160 | 7.64 / 9.39 / 0 | 8.06 / 42.07 / 8 / 2 | 9.56 / 42.07 / 3 |
| 3D 1,024 files-1 | Repeat 160 | 6.72 / 9.54 / 0 | 6.95 / 34.05 / 3 / 1 | 8.26 / 34.05 / 1 |
| 3D 1,024 files-1 | Check 160 | 6.78 / 8.95 / 0 | 6.80 / 11.42 / 1 / 1 | 8.23 / 12.86 / 0 |

**Decision.** Keep 512 as the shared-front reference. At 1,024 the
highest tested densities that cleared every clash across the two
uncontended runs were **1,280 pairs in 2D** (`files-2`) and **768 in
3D** (`files-1`). Each cleared 320 clashes. The next tested layouts
missed 26 of 410 at 1,536 pairs and 23 of 410 at 1,280 respectively.
These are brackets for these formations. Avoid generalizing them
to arbitrary shapes, contact networks or callback workloads.

Even at the lighter densities, a 2D targeting tick (4.54 ms physics,
42.64 ms scenario) and a 3D settling tick (34.05 ms scenario)
exceeded 31.25 ms. Both recovered next tick. The shared 3D repeat
at 1,024 reached 37.48 ms backlog and recovered within three ticks.
Recheck the tail with [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
at host cadence. No uncontended rehearsed shared 512 launch missed a scenario
deadline. All measured session rows had zero scenario bytes after
the first encounter. Maximum residual penetration stayed below
1/16 and slot displacement below 1/8 unit. In separate two-encounter
replays the original shared layouts at 256, 512 and 1,024 and the six
additional layouts at 1,024 matched the reference per frame in both
dimensions, including attack order. The new layouts used the same
driver on the reference runtime.

The reference and branch matched work, ordered results and terminal state
across all four shared comparisons. The branch's worst shared 3D clash
at 512 used 10.66 ms. At 1,024, all 250 shared 3D clashes exceeded
10 ms on each revision. The branch exceeded it on 206 final approach
ticks, 161 of 3,000 hold ticks and 100 of 1,000 targeting ticks.
In 2D at that size the overall 9.12 ms physics p99 concealed 26 missed
clashes. No discrete solver speedup follows from this comparison.

The reference 3D run at 1,024 slowed across several stages late in
the session. Five scenario misses produced 31.04 ms peak backlog,
cleared within three ticks. The 250-encounter shared branch runs had none.
The 2D `files-4` run missed one targeting deadline at frame 2,522,
with 4.26 ms debt cleared next tick. These are 250-encounter results.
Keep isolated slowdowns without assigning them to the CCD change.

By contrast, four encounters from direct entry without rehearsal
missed 4 / 5 scenario ticks on the reference and 5 / 5 on the branch
at 512 (2D / 3D). At 1,024 the counts were 11 / 15 and 11 / 14.
Peak branch backlog reached 215 / 379 ms with up to 24 / 39 ticks
to recover. One unpaced launch each is a startup diagnostic.
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
owns the paced repeats and loading decision.

The two-cycle replay pass on the shared front at 1,024 retained
8,298,624 / 21,582,984 managed bytes (2D / 3D) after collection at
both frame 72 and frame 136. After the fresh-world disposal checks
the totals were 411,224 / 398,968 bytes. Rehearsal and match warmup
in the 250-encounter branch runs took 2.74 / 4.79 seconds and
14.0 / 31.7 MB. Charge this time and memory to loading.

### Packed receiver handoffs

Reproduce the [rejected battle](capacity-volley-and-replacement-evidence.md#packed-stress)
with `sustain measure battle-2d 256 packed reuse off` and its `battle-3d`
counterpart, one wave and no rehearsal. Both revisions stopped at
world frame 29 (wave tick 21) after 128 queued continuations, and after
64 at 128 fighters. Preserve this rejection. The open layout leaves
1/16 unit between ranks. Packed requests 1/128 unit of compression at
clash, so recoil can immediately involve the next rank.

For a separate trace at 256, record source, target, hit time and both
post-impact forward velocities at each accepted dynamic impulse. Record
the receiver at each dequeue, then inspect unread motion and per-shot
counts before the quality check. The ordered impulses and dequeue IDs
matched the reference in all six comparisons. The 1,024 allowance
below was diagnostic only. The shared setting also raises the individual
body limit in that probe.

| Layout and allowance | Impulses 2D / 3D | Dequeues | Impulses received by shots | Still pending |
| --- | --- | --- | --- | --- |
| Open 128 | 24 / 24 | 24 / 24 | 0 / 0 | 0 / 0 |
| Packed 128 | 512 / 636 | 128 / 128 | 72 / 120 | 92 / 70 |
| Packed 1,024 | 936 / 888 | 504 / 336 | 96 / 168 | 0 / 0 |

All 24 aimed shots hit the right receiver once with initial recoil.
Eight deliberate misses stayed clear. Every unread entry still had
motion pending. Returning as a receiver used to erase the earlier hit
when the shot continued without a new hit. The corrected counters
retain one for each aimed shot. With the higher allowance, 3D finished
one wave. In 2D the first receiver ended at raw −2,146,499,599
(about −0.49977), short of the required travel beyond −0.5. Raising
the allowance alone cannot establish packed support.

Keep the per-step body limit separate from queue throughput. Both
retain the same configuration. On affected replays, corrected counters
can change `AuthoritativeWithSolverCaches` hashes. Stopping at the cap
can also change authoritative motion. Use matching revisions on peers.

### Neighboring workloads

Run `battle-2d` and `battle-3d` at 512 and 1,024 with `open reuse off`
and `volley-3d` at both sizes. In two alternating eight-wave pairs
the open battles met all scenario deadlines. At 512 all refills and
impacts fit. At 1,024 both planar builds fit, but spatial physics
missed 0 → 7 impacts and 10 → 15 refills out of 16. The 512 range
went from zero to one missed impact. Timings also moved on ticks
before firing. Keep these results but repeat under quieter conditions.

Hold the benchmark executable fixed at the branch version, swapping
only `Gravitas.dll`. Four alternating eight-wave pairs gave these
physics results (reference → branch). All checks used 520 rehearsal
frames, matching ordered results and zero measured bytes after wave one.

- At 512 range impacts, medians were 9.02 → 8.73 ms with 5 → 0 misses
  out of 32. At 1,024 they were 12.50 → 12.00 ms with 32 → 28 misses.
  Scenario misses held at zero and two, respectively. Keep the
  [059 boundary](capacity-volley-and-replacement-evidence.md#final-volley-check).
- At 1,024 in the spatial battle, impact was 7.55 → 8.10 ms with
  0 → 1 misses and refill 9.57 → 9.79 ms with 6 → 12 misses. Both
  stayed inside the scenario ceiling. Extend the comparison to
  distinguish startup variation from a change in steady cost.

Extend to 40 waves in each of four alternating pairs. Then reverse
the starting order and repeat from one directory, replacing the DLL
between processes. Count physics misses out of 160 per revision and
separate the first eight waves per launch from the following 32.

| Comparison | Impact misses | Refill median (ms) | Refill misses, first 32 | Refill misses, next 128 | Scenario misses |
| --- | --- | --- | --- | --- | --- |
| Separate directories | 3 → 1 | 9.73 → 9.87 | 11 → 14 | 38 → 55 | 1 → 0 |
| Same directory | 0 → 1 | 9.36 → 9.35 | 6 → 5 | 21 → 12 | 0 → 0 |

In the first comparison one launch pair accounted for 5 → 28
refill misses. The other pairs recorded 32 → 31, 7 → 5 and 5 → 5.
The larger cost did not repeat consistently. Keep the adverse runs
and the [057 boundary](capacity-volley-and-replacement-evidence.md#replacing-actors).
Recheck the first eight waves and subsequent refills at host cadence
with 061. Neither comparison establishes a performance win.

**Validation.** Both profiles built without warnings and reached full
reported line, branch and executable-method coverage on Windows x64.
Release passed 10,413 tests and ReleaseLean passed 10,273. The local
comparison used default JIT. NativeAOT throughput and the integrated
host remain unassessed here.

### Post-merge impact and coverage check

**2027-01-02.** Separate the cost of the [receiver corrections](../issue-tracker.md#grv-issue-220)
from the savings available in ordinary movement. Keep the full stop
timestamp, recoil, rewind and support rules. Both measured scenarios
use manual grounding.

#### Did the accuracy fixes make impacts slower?

On Windows x64 (i7-9700K, SDK 10.0.405, .NET 10.0.16), repeat the
PR check with a single Release harness binary. Swap only `Gravitas.dll`
from `10b214ee` to merged `7583eb0d`. The PR check used the same harness
source in separate builds. The fresh comparison used GridForge `f5d025eb`,
FixedMathSharp `d35a8113`, SwiftCollections `825ac4dd` and Chronicler
`9cf9296f`. Alternate launch order. Run
`dotnet Gravitas.Benchmarks.dll sustain measure battle-3d 512 open reuse off`
and repeat with `volley-3d 512`. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`,
`GRAVITAS_STRATEGY_SOAK_CYCLES=26` and
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES=520`. Use 32 Hz simulation steps
without pacing. Each four-pair comparison covers 6,656 measured ticks
and 104 impacts per build and workload.

| Before → corrected | PR check | Fresh comparison |
| --- | --- | --- |
| Open battle total physics (ms) | 14,646 → 15,312 | 11,997 → 12,250 |
| Open battle ticks over 10 ms | 2 → 9 | 4 → 4 |
| Open battle scenarios over 31.25 ms | 0 → 1 | 1 → 2 |
| Spatial volley impacts over 10 ms | 23 → 15 | 4 → 12 |

The 35.22 ms impact on frame 413 recovered on the next tick. On repeat,
all battle impacts fit. The scenario misses moved to withdrawal on the
old build and approach and hold on the corrected build. In the volley,
after the first eight waves per launch, median impact was 5.26 → 5.25 ms
with 0 → 1 physics misses in 72 impacts. Both builds met all volley
scenario deadlines.

Three separate diagnostics narrowed the explanation.

- Across 4,096 uninitialized instances per type, the additional nullable
  stop time grew each body by 16 bytes. First use added exactly 1,024
  bytes for 64 battle shots and 8,192 for the volley. Adding equivalent
  padding alone slowed just two of four battle pairs with tiering off.
  Keeping a validity bit and the exact elapsed time separately recovers
  eight bytes per body. Planar size went 1,104 → 1,120 → 1,112 bytes
  and spatial size 1,872 → 1,888 → 1,880. A stop at time zero is valid.
- Bracket simulation and late simulation with Windows thread cycle
  counts in four alternating 16-wave pairs. Battle work was 25.45 →
  25.41 billion cycles and volley work 14.78 → 14.85 billion. One
  17.2 ms quiet tick consumed only 1.1 million cycles. Wall time can
  include long pauses. The original frame 413 cause remains unproven.
- In separate ten-wave runtime traces, foreground compilation of
  `SolveDiscreteResponsePairs` and `DistributeCandidates` occupied
  5.73 → 6.91 ms of the 16.42 → 16.58 ms volley impact on frame 94.
  Other slow impacts had no foreground compilation. Keep startup
  under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

#### Work removed from both paths

Samples pointed to resident tracing and partition reads. Count the
actual work in a separate two-wave run without rehearsal, from ready
to report. Use the same instrumented GridForge (`8ee6425f` with the
range API) and FixedMathSharp for all three builds. The pre-correction
and merged builds had identical counts in this table.

| Operation | Battle, either baseline → candidate | Volley, either baseline → candidate |
| --- | --- | --- |
| Voxel references copied from dense rows | 5,874,768 → 13,392 | 844,032 → 73,728 |
| Scan-cell reads reaching the provider lock | 64,512 → 17,120 | 13,234 → 11,058 |
| `Fixed64 / Fixed64` | 832,661 → 832,661 | 482,816 → 482,816 |

Fixed64 multiplication counts changed by less than 0.013% with the
corrections and stayed constant in the candidate. No monitor contention
was recorded. A dense rectangular grid can
return inclusive corners directly. Clip to eligible centers before
publishing scan cells. Preserve the resident trace for holes, overlays
and hex grids. A published awake source covering the nominated voxel
can answer immediately. Otherwise check the live partition, including
other awake members. These savings address work that predated the
receiver fixes.

#### Integrated comparison

Compare the merged build on its pins to the candidate on GridForge
`8ee6425f` plus the range API. Keep the other pins fixed. Use identical
JIT harness binaries and publish the same runner separately for NativeAOT.
Changing only the unmodified GridForge revision in two ten-wave pairs
gave mixed results (battle 2,347 → 2,521 ms, volley 1,422 → 1,391 ms).
Do not assign the combined time savings to that revision. In an earlier
three-pair screen, using the shared range directly instead of normalizing
and remapping corners in Gravitas saved 3.6% of battle thread cycles
and 4.0% of volley cycles.

Use the same 520-frame rehearsal and 26 waves. Compare total physics
time per launch, pooled per-tick p99 and counts above 10 ms. The
scenario includes host commands and bookkeeping in the benchmark.
All four rows met every 31.25 ms scenario deadline. The candidate
used less total physics time in every pair.

| 512 workload | Pairs | Mean physics per launch (ms) | Physics p99 (ms) | Physics misses | Scenario p99 (ms) |
| --- | ---: | ---: | ---: | ---: | ---: |
| JIT battle | 6 | 3,245 → 2,904 | 5.60 → 5.04 | 7 → 0 | 5.88 → 5.16 |
| JIT volley | 6 | 1,724 → 1,621 | 6.27 → 6.36 | 27 → 32 | 7.11 → 6.96 |
| NativeAOT battle | 4 | 3,934 → 3,650 | 5.93 → 5.77 | 0 → 4 | 6.18 → 5.96 |
| NativeAOT volley | 4 | 2,113 → 2,028 | 6.60 → 6.50 | 0 → 0 | 6.66 → 6.54 |

JIT reported zero bytes after wave one. NativeAOT battle physics also
stayed at zero. Both native volley builds still allocated 7,200 physics
bytes per repeat wave. Keep [062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062)
open. The disposable Windows native runner rooted GridForge pool cleanup
for the benchmark. Both publishes reported trim warnings for the
reflective cleanup and MemoryPack.

JIT volley impact misses were 24 → 30 in the first 48 impacts across
launches. Median increased from 10.05 to 10.39 ms, mean fell from
10.16 to 10.08 ms. The subsequent 108 impacts per build all fit and
median fell from 5.38 to 5.30 ms.

Reverse the starting order and run 14 additional ten-wave JIT volley
pairs. The early cost repeated. In the first 112 impacts per build,
median rose from 9.95 to 10.51 ms and misses from 53 to 74. Both
builds cleared all 28 later impacts. Scenario p99 was 9.21 → 9.63 ms
with no misses. Keep these shorter runs separate from the 26-wave set.

Repeat the NativeAOT battle with four more pairs. Across all eight
26-wave pairs the candidate used 5.2% less physics time. It allocated
about 1 MB less through match warmup (39.72 → 38.67 MB), then recorded
one collection per match versus none. The first approach allocated
1,650,424 physics bytes on both builds and exceeded 10 ms in 0 → 7
launches. Physics misses across all stages rose 0 → 17. Four additional
ten-wave pairs showed the same opening shift in
all four launches. One 26-wave candidate run also lost 51.46 ms on
idle frame 710 amid a cluster of slower ticks. Keep that scenario
miss in the totals. Its cause is unknown.

In five disposable diagnostic runs, read `GC.CollectionCount` after
each measured tick. All five first collected on frame 9, the first
approach. Physics took 4.32 ms with a generation 0 collection and
11.67–12.93 ms in the four runs that collected generation 1 too.
Reducing the size of the loading scratch buffers changed when the
process reached a collection. Adding padding or forcing a collection
in the library would leave the first-movement allocation intact.

#### Startup and sustained controls

- With no rehearsal and two waves, JIT battle physics misses rose
  236 → 246 in the first four pairs and fell 366 → 335 in six more.
  Scenario misses fell 51 → 48 combined. Four direct-entry volley
  pairs recorded 39 → 38 physics and 14 → 14 scenario misses.
- With tiered compilation disabled **only for diagnosis**, four
  ten-wave JIT volley pairs after rehearsal cleared all 32 early
  impacts per build (median 5.55 → 5.59 ms). This implicates startup
  timing. It does not identify a single responsible method.
- Two ten-wave JIT pairs after rehearsal lowered total physics by
  6.4% in the planar battle and 8.5% in spatial melee at 512. In the
  1,024-body spatial battle, impact misses fell 2 → 1, refill misses
  fell 19 → 16 and neither build missed a scenario deadline.
- Short volley controls varied. The planar range cost 9.3% more in
  two pairs and 0.9% more in eight further pairs, winning five of
  the latter eight. At 1,024 spatial shots, two pairs showed 32 → 34
  physics misses and one scenario miss each. Six more showed 88 → 83
  physics misses and three scenario misses each.

Extend the JIT range to 50 waves in four alternating pairs. Exclude
the first eight waves **only in this table**. Each build contributes
10,752 ticks and 168 impacts per workload. Physics time and scenario
misses cover all stages in that window.

| Range | Total physics (ms) | Impact median (ms) | Impact p99 (ms) | Impact misses | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| 128 planar | 3,264 → 3,198 | 1.73 → 1.76 | 19.04 → 14.69 | 4 → 3 | 1 → 0 |
| 512 spatial | 9,997 → 9,460 | 5.07 → 5.02 | 7.22 → 6.79 | 0 → 0 | 0 → 0 |
| 1,024 spatial | 12,654 → 11,604 | 10.07 → 9.82 | 18.88 → 12.79 | 92 → 71 | 2 → 0 |

Including startup, the 512-shot physics miss count rose 8 → 19.
All were in the first eight waves. At 1,024 the full count fell
140 → 122, with 3 → 2 scenario misses. Keep 1,024 as a stress case.
The planar total changed direction from the shorter comparisons.
Its small median difference remains inconclusive.

Four pairs of NativeAOT battles without rehearsal ran two waves each.
Both recorded a generation 0 collection and cleared all physics and
scenario deadlines. The fresh-match boundary after rehearsal matters.

For a cadence control, run the 520 rehearsal frames unpaced. After
the fresh world's eight warmup ticks, schedule eight waves at absolute
32 Hz deadlines. Wait outside the measurement after each tick and
retain overdue work. Across four alternating JIT pairs at 512 shots,
impact misses fell 1 → 0 of 32. Impact median was 5.66 → 5.72 ms and
total impact time 194 → 183 ms. Both builds missed the physics budget
twice in 2,048 ticks. Scenario p99 fell 6.18 → 5.82 ms. The candidate
missed one scenario deadline on march frame 89 (33.52 ms, zero bytes,
next tick 2.03 ms). The reference missed none. This isolates pacing
without the rest of a game host.

Four final NativeAOT battle pairs reversed the later miss increase
(8 → 3 after wave eight). Across **all 12** 26-wave pairs, physics
time fell 4.9% but misses rose 8 → 24. First approaches accounted for
0 → 11, other ticks through wave eight 0 → 1 and later ticks 8 → 12.
Nine of the later candidate misses occurred in the single cluster
around frame 710. Later impacts missed once each in 216 strikes.
Scenario p99 was 6.45 → 6.50 ms with 0 → 1 misses. The opening
collection repeated. The late stalls did not reliably favor either
build. Recheck both at host cadence under 061 before claiming reserve.

**Validation.** All paired runs checked per-frame work, order and
terminal state. On both JIT and NativeAOT the candidate matched the
merged reference for 640 replay ticks across both dimensions of melee
and open battle plus the spatial volley. Both 256-body packed cases
still stop at frame 29 with 128 handoffs. Windows x64 Release and
ReleaseLean passed 10,495 and 10,355 Gravitas tests and 1,791 and
1,789 GridForge tests with full reported line, branch and executable
method coverage. Both documentation sites passed. Linux x64 ran
focused tests. All 14 shared fixtures agreed across both profiles
on Windows and Linux x64. ARM64 was outside this run.

### Dense hex coverage before Phase 10

**2027-01-02.** Compare Gravitas `8bed9c84` and GridForge `239e45fe`
with the joint candidate. Keep FixedMathSharp `d35a8113`, SwiftCollections
`825ac4dd` and Chronicler `9cf9296f` fixed. Use the local stack on
Windows x64, SDK 10.0.405, .NET 10.0.16. GridForge already computed
the axial intervals. The opportunity was to avoid copying the voxels
and building a second set of addresses for staggered footprints.

Use a disposable Release host. Alternate process order and keep the
JIT host binary identical. Publish the same source against each
revision for NativeAOT. For a single grid in slot zero, use unit
radius and layer height, 8 × 8 × 8 scan cells and a centered square
formation. Set body gravity scale, air density and damping to zero.
Every 16 ticks reverse the commanded velocity between (8, 0, 4)
and (−8, 0, −4). Time the impulses, `Simulate` and
`LateSimulate` at a 32 Hz step running flat
out. Accumulate a checksum of X + Z and ordered cell keys after each
tick and compare terminal replay hashes. Time first use separately.
Warm for 128 ticks, then measure 256 for small spheres (radius 0.5,
pitch 2) and 192 for large spheres (radius 2, pitch 5) and the sparse
control. Omit every
fifth address by `(11q + 7y + r) % 5` in the sparse pointy-top grid.

The first version stored compact rows but still checked individual
addresses across the enclosing box during pair searches. Intersecting
R intervals once per Q saved a further 10.6% and 14.2% in three
large-sphere screening pairs (pointy and flat). Small-sphere timings
overlapped. Keep the interval intersection and emit every required
sleeping-pair witness in Q, layer, R order.

For a GridForge count-only comparison, move 128 boxes with the same
centers and half-extents. Use half a unit of padding and no extra
center filter. Compare `GetCoveredVoxelsInto` with reused scratch
and output against summing the row lengths times the layer count
from `TryGetDenseHexCoverage`. Across four alternating JIT pairs of
512 measured ticks, totals fell 62–63% for small boxes and 70–74%
for large ones. Both paths returned matching counts and allocated
zero warm bytes. This comparison applies when the caller only needs
addresses. The original voxel API remained within 1% on small pointy
boxes and was faster overall on large flat boxes in six control pairs.

To exercise live pairs, add 64 stationary triggers of radius 9/8 at
the 64 small spheres' starting positions. Check the number and order
of `OnTriggerStay` callbacks. In the first version, short-run median
p99 rose from 8.56 to 11.85 ms (pointy) and 8.41 to 11.03 ms (flat)
despite lower totals in 19 of 20 comparisons. In a separate pointy
trace, the runtime began compiling `PhysicsPartition.CollectCandidates`
on the simulation thread on both slow ticks. With tiering disabled for
diagnosis, neither build crossed 10 ms on ticks 128–319 in four runs.
Extract the inner partner loop and keep the existing mask, separation
checks and nomination order. Leave runtime settings to the host.

One intermediate version still cost about 5% more on NativeAOT in
the rectangular control. Changing only GridForge did not reproduce
it. Moving the hex setup, caching box membership and changing the
clipping rules did not reliably recover it. Discard those experiments.
In five instrumented pairs at 512 bodies the median time per tick
through motion and handoffs rose from 1.73 to 1.86 ms. Partition
preparation followed at 0.331 and 0.325 ms. The moving bodies also
issue automatic ground probes, so the representation check runs for
query candidates before the service publishes new memberships.

Record the current footprint kind directly. For a complete query run,
reject disjoint index bounds before reading grid identity. Require
matching generations for a box and test exact addresses on possible
overlap with hex rows or explicit sets. A run with holes still gets
the exact search. Extending the range calculation to every run,
including a single candidate, slowed the sparse control. Keep the
existing run selection.

**Movement results.** Compute the mean step time and p99 in
milliseconds per run, then take the median of four runs per build.
The last column counts pairs with lower total time.

| Windows x64 | Movers and grid | Mean step, HEAD → revised | p99, HEAD → revised | Faster pairs |
| --- | --- | --- | --- | --- |
| Default JIT | 128 small pointy | 1.38 → 0.76 | 1.94 → 1.35 | 4/4 |
| Default JIT | 128 small flat | 1.41 → 0.88 | 1.79 → 1.63 | 4/4 |
| Default JIT | 64 large pointy | 1.15 → 0.67 | 1.77 → 1.31 | 3/4 |
| Default JIT | 64 large flat | 1.14 → 0.71 | 1.63 → 0.92 | 4/4 |
| Default JIT | 512 small pointy | 7.02 → 2.03 | 8.56 → 2.63 | 4/4 |
| Default JIT | 512 small flat | 7.22 → 2.17 | 9.00 → 3.07 | 4/4 |
| NativeAOT | 128 small pointy | 1.46 → 0.65 | 1.94 → 0.87 | 4/4 |
| NativeAOT | 128 small flat | 1.51 → 0.65 | 1.83 → 0.76 | 4/4 |
| NativeAOT | 64 large pointy | 1.36 → 0.59 | 1.95 → 0.70 | 4/4 |
| NativeAOT | 64 large flat | 1.39 → 0.61 | 1.76 → 0.71 | 4/4 |
| NativeAOT | 512 small pointy | 7.74 → 3.13 | 9.64 → 3.91 | 4/4 |
| NativeAOT | 512 small flat | 8.19 → 3.20 | 10.01 → 4.01 | 4/4 |

At 512 movers, the first JIT step after initialization improved
from 62–63 to 37–38 ms. Both still exceed the 31.25 ms scenario
window. NativeAOT fell from 8.7–8.8 to 3.4 ms. The measured dense
hex movement windows allocated zero bytes on the simulation thread.
These are moving formations with automatic ground checks. They
establish neither a combat capacity nor a requirement to change
grid topology.

With triggers, the final default JIT comparison preserved all 32,660
ordered callbacks through 128 warm and 192 measured ticks. Median
p99 fell from 8.41 to 2.92 ms pointy and 8.25 to 3.16 ms flat. All
12 pairs improved in total. With 1,536 measured ticks, all eight
pairs matched 169,832 callbacks per run. Total time fell 37% and 41%
and median p99 fell from 3.03 to 2.27 and 3.09 to 2.38 ms respectively.

**Controls.** In eight further NativeAOT pairs each, total step time
fell 6.7% for 128 rectangular movers, 8.7% for 512 rectangular movers
and 4.1% for 64 sparse hex movers. Each improved in every pair.
The 512-body rectangular step fell from 2.09 to 1.91 ms
and p99 from 2.75 to 2.54 ms. The 64-body sparse first step moved
from 0.607 to 0.613 ms. The initial four pairs went the other way.

Default JIT showed a timing cost early in the smaller controls. With
128 warmup ticks, step time rose from 1.01 to 1.07 ms for
the rectangular grid and 0.93 to 1.08 ms for sparse hex. Median p99
rose from 2.64 to 2.86 and 1.36 to 1.61 ms respectively. Both
controls lost three of four pairs. With the first 128 ticks included
in ten additional pairs, total time rose 1.1% for rectangular and fell
0.3% for sparse. Extra compiler hints gave mixed results. Keep them out.

With 1,024 warmup ticks, total JIT time fell 4.0% for 128 rectangular
movers, 5.1% for 512 rectangular movers and 3.5% for 64 sparse hex
movers. Measure 768 ticks for the smaller cases and 512 for the larger.
All twelve pairs improved and allocated zero measured bytes. This
longer warmup isolates sustained work and does not set host policy.

Pacing the original 128-tick warmup and measurement at 32 Hz also
changed the result. Total step time fell 3.5% for 128 rectangular
movers and 4.5% for 64 sparse hex movers. Median p99 fell from 0.701
to 0.618 ms and 0.818 to 0.742 ms respectively. All eight pairs
improved with zero measured allocations. Keep the unpaced startup
comparison separate for hosts that run catch-up ticks.

**Game controls.** Run the existing Release JIT benchmark with
`GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES=6`
and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=264`. Use `sustain measure` with
`battle-3d 512 open reuse off`, `melee-3d 512` and `volley-3d 512`.
All paired work counters, order and terminal state matched. Neither
build exceeded 31.25 ms in 9,216 measured ticks per build.

| Workload | Pairs | Change in total physics time | Physics ticks over 10 ms, HEAD → revised |
| --- | ---: | ---: | ---: |
| Open battle | 10 | −0.02% | 43 → 46 |
| Melee | 4 | −0.14% | 0 → 0 |
| Volley | 10 | +4.14% | 50 → 43 |

The volley cost was concentrated in the first two waves, up 17.51
and 6.09 ms on average. Across six waves, march and settle added
19.01 and 9.31 ms per launch while flight saved 6.49 ms. Flight
improved in every pair. Keep the early wave schedule with
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

Extend the volley to 24 waves with the same rehearsal. Across
12 alternating pairs, total physics time improved in eight but the
mean rose 0.32%. Both builds met every scenario deadline in 18,432
ticks each. Physics allocations matched and stopped after wave two.

| Waves | Mean physics ms per launch in window, HEAD → revised | Faster pairs | Physics ticks over 10 ms | Impacts over 10 ms |
| --- | ---: | ---: | ---: | ---: |
| 1–2 | 195.2 → 213.9 | 2/12 | 31 → 24 | 21 → 24 |
| 3–8 | 442.5 → 436.9 | 9/12 | 33 → 29 | 31 → 29 |
| 9–24 | 881.6 → 873.5 | 10/12 | 1 → 3 | 1 → 3 |
| All | 1,519.3 → 1,524.2 | 8/12 | 65 → 56 | 53 → 56 |

March and settle added 12.70 and 7.53 ms per launch in waves 1–2.
The two extra late misses came from impacts in waves 9 and 10 of
one launch. Each build missed once in waves 11–24. The early
cost repeats even though later waves recover most of it. Keep
the impact counts separate from overall physics misses.

**Validation.** Compare exact membership and counts against the
resident trace filtered by voxel center in 60,000 cases with seed
742. Exercise both orientations, translated origins, corners in
either order, offsets of one raw unit, padding of zero or one half
and radii of 3 and 7 raw units, 1/32, 1 and 7. All matched.
Two 64-tick cycles each of battle and melee in both dimensions
and the spatial volley at 512 matched replay, work and final state.
Both builds still reached the 128-handoff limit on frame 29 in
both 256-body packed battles.

Windows x64 Release and ReleaseLean passed 1,793 and 1,791 GridForge
tests and 10,506 and 10,366 Gravitas tests, with full reported line,
branch and executable method coverage. Linux x64 under WSL passed
13 focused GridForge and 76 focused Gravitas tests per profile.
All 14 shared fixtures agreed across the four lanes. ARM64 was
outside this run. Both documentation builds and rendered link
checks passed. The Windows x64 GridForge NativeAOT consumer passed
load and save in both profiles and binary round trips in Release.
