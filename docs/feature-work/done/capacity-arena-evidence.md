# Multiplayer arena

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[Support](#planar-support-cost) · [Follow-ups](#arena-follow-ups) · [Spatial](#spatial-arena-cost) · [CCD](#arena-receiver-continuation) · [Box contacts](#arena-box-sphere)

<a id="planar-support-cost"></a>

#### Planar physical support before Phase 7

**2026-12-22 · [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060).**
At 128 players on the objective, the median scenario tick during
the return fell from about 13.1 to 3.15 ms. Every live player
still probed for support each tick. The saving is in the
game's query work outside the 5 ms physics step.

**Baseline first.** Ran clean `9f3bf8ec` with the [Phase 6](capacity-reference-evidence.md#phase-6)
machine, source pins and Release settings. Run `arena-2d` at 128
then 64, objective then dispersed at each size, with
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Finish with
`volley-2d 128 sync continuous` and `arena-3d 64 objective`.
The first 128-player scenario peaks were 16.69 and 22.26 ms.
Each missed the 60 Hz ceiling once. Both physics peaks fit.

**Where the time went.** A temporary timer around the 128 support
probes measured 10.123 ms per objective return tick. Gathering took
0.121 ms, filtering 0.014, initial overlap 0.321, sweeping four box
edges 8.839 and rebuilding hit points 0.589. These are separate
medians with instrumentation overhead. Every player had one eligible
rail a quarter unit away. Computing the perpendicular face hit
directly removed all 128 general sweeps. Support fell to 0.160 ms
on the objective and from 10.304 to 0.131 ms dispersed.

Reuse the [circle calculation](capacity-volleys-evidence.md#planar-static-collection) only for
an exact unit axis, a positive gap and full clearance from both
corners. A support query checks the gap against its own inclusive
travel limit for each part. A generic segment checks bounds and
length instead. Preserve starting contact, oblique and near-unit
directions on the general path. Keep the original work charges.

**Uninstrumented runs.** Ran the change forward, baseline twice
in reverse, then the change forward again. Each cell gives two
launches in ms. Medians cover the full-roster return ticks 39–68
and 99–128. Peaks cover all 120 measured ticks.

| Planar players and layout | Baseline median | New median | Baseline scenario peak | New scenario peak | New physics peak |
| --- | ---: | ---: | ---: | ---: | ---: |
| 128 objective | 13.182 / 13.074 | 3.156 / 3.136 | 20.037 / 16.668 | 6.775 / 5.874 | 3.092 / 2.734 |
| 128 dispersed | 10.945 / 10.699 | 0.924 / 0.940 | 78.724 / 36.233 | 3.306 / 3.893 | 2.230 / 2.885 |
| 64 objective | 6.622 / 6.840 | 1.829 / 1.713 | 9.637 / 8.626 | 5.198 / 3.503 | 2.176 / 1.672 |
| 64 dispersed | 5.248 / 5.280 | 0.475 / 0.502 | 7.137 / 7.577 | 1.976 / 2.763 | 1.388 / 1.659 |

At 128, baseline scenario misses were 3 / 1 on the objective and
2 / 4 dispersed. The 78.724 ms spike at frame 9 contributed to
14 ticks of unfinished work. Its cause is unknown. Both new launches
cleared every planar tick within both budgets. A 64-player spatial
control hit 5.168 ms physics on the first baseline impact. Treat
64 as a boundary to retest. Keep the [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
volley control and the [arena checks](#arena-follow-ups) in scope.
These short samples cannot establish sustained server capacity.

**Repeatability.** Two further launches with the change gave
128-player objective medians of 3.39 and 3.12 ms. Keep the loaded
runs separate. Other tests and formatting overlapped portions of
the supplemental series. The original objective peaked at 125.27 ms
and the changed objective reached 33.74 ms with three scenario
misses in one launch. The unchanged spatial control also reached
40.17 ms. Retain these samples in the logs. They cannot isolate
a change in query cost. After other jobs finished, a fresh pair
gave 12.87 to 2.96 ms on the objective and 10.67 to 0.89 ms
dispersed. Both new peaks stayed below 6 ms for the scenario.
The original dispersed physics peak reached 13.16 ms.

**Fallback controls.** At 128 on the objective, shift only the
probe a quarter unit toward the rail for contact, or add 0.5 on X
to its up vector before normalization for an oblique sweep. The
first instrumented comparison rose from 2.02 to 2.48 ms touching
and 10.35 to 10.79 ms oblique. Recheck by timing only the public
call and request construction. Across the last four pairs, return
medians were 1.88–1.96 vs 1.89–1.95 ms touching and 9.63–10.57
vs 9.35–10.34 ms oblique. Neither showed a consistent slowdown.
A game that relies on frequent angled probes still pays for edge
tests. Revisit if those probes dominate a representative tick.

**Validation.** The four focused classes passed on the original
and changed runtime with the new cases. A separate 12,000-probe
comparison matched status, work and raw hit geometry across all
four directions, including corner boundaries and tiny gaps.
Traces, work and allocation bytes matched frame by frame within
each workload. The second arena round allocated zero measured bytes.
Windows x64 passed 9,996 Release and 9,857 ReleaseLean tests with
full reported line, branch and executable method coverage. Linux
x64 under WSL passed the focused suites and all 14 replay fixtures
matched across both systems and configurations. Linux Release also
matched the four planar arenas and the volley on trace, work and
allocated bytes. Use Windows Release alone for timing. Local logs,
frame data, stage summaries and probes are under
`artifacts/benchmark-060-support-9f3bf8ec/`.

<a id="arena-follow-ups"></a>

#### Arena follow-ups from Phase 6

Use the [arena driver](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
at 64 and 128 players. Keep both layouts and the two firing orders.
[060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060) owns
the measured budget misses. The remaining host decisions need their
own controls.

- **Sensing and simultaneous impacts.** The
  [spatial comparison](#spatial-arena-cost) holds reach and cadence
  fixed while varying visibility. It compares full fire, a strafe
  without shots and four waves. Retain recoil, impact ownership,
  return motion and both firing orders in follow-up work.
- **CCD limits.** The [receiver controls](#arena-receiver-continuation)
  cover both registration orders through 64. Distinguish the queue
  capacity needed for independent hits from the per-body iteration
  limit needed for chains. The runtime still uses one setting.
- **Glancing hits.** Compare centered, glancing and narrowly missing
  shots against stationary and laterally moving targets. Record the
  pre-step sweep owner, physical recoil, time of impact and discrete
  contact events separately. Determine when a host needs a transient
  impact result. The arena's committed-pose sweep only establishes
  ownership on its scripted lanes.
- **Sustained play.** [Phase 7](capacity-reference-evidence.md#phase-7) checked the heap through
  repeated respawns and the [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
  strategy control. Preserve the first and later firing orders in the
  next comparison. Reserve server conclusions for the integrated host.

<a id="spatial-arena-cost"></a>

#### Spatial arena impact and sensing costs on 2026-12-23

**Reproduction.** Rebuilt clean `d65d8fa6` with the [Phase 7](capacity-reference-evidence.md#phase-7)
pins, machine and Windows x64 Release settings. Ran `arena-3d`
and then six cycles of `sustain measure arena-3d` at 64 and 128 in
both layouts, forward and reverse. Each launch had two opening
impacts and ten more after the first cycle. At 128 all 20 later
impacts per layout exceeded 5 ms physics. The objective missed
5 of 20 full ticks. At 64 neither layout missed the full interval
on impact after cycle one. The last 64-player dispersed control
overlapped another .NET process. Use the isolated pairs below
for comparisons. Track startup in [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Controls.** Use the [arena schedules](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
with `GRAVITAS_STRATEGY_SOAK_CYCLES=6`. Compare the default with
`no-fire` and `stagger` at unchanged reach and query cadence.
The no-fire and synchronized schedules issue identical player
commands through the first impact.
At 128 on the objective, frame 24 has 32 zone occupants and 660
sensed opponents in all three. The staggered run hits 16 victims
while launching the next 16 shots. Sensed counts then fall to 510,
330 and 150. Across a cycle both firing schedules deliver 128 hits,
256 live shot-ticks, 21,760 player-ticks and 43,776 queries.
Registration history, zone stays and queued receiver counts can differ.

**Geometry.** The spatial circle query ranks projected X/Z hits and
also returns a real 3D surface point and normal. The sphere computed
that point as a zero-length capsule, including an exact containment
test even when the caller ignored it. The
[sphere collider](../../../src/Gravitas/Colliders/3D/Shapes/LSSphereCollider.cs)
now works directly from the wide point-to-center differences.
It keeps the existing component ratios, center fallback, exact
radial residual and separately normalized normal. Only callers
requesting containment compare squared distances. No ordering,
query contract, physics settings or replay schema changed.

**Where sensing time went.** In a disposable copy, split each team
between two layers by alternating lanes. Sweeps still include both
enemy layers. Keep all transforms, the 4.25-unit sensor radius,
support and capture checks fixed. Admit zero, one or both enemy
layers for sensing. Independently check expected membership.
World state matched across masks. Full-visibility query hashes
matched the original arena. Timers include their own overhead.

Over 60 full-roster return ticks per short objective run, the
128-player median was 1,740 candidates before filtering. Admitting
both layers left 1,020 candidates and 660 hits. The original
candidate gather including sort took 0.31 / 0.31 ms. Final ordering
took 0.08 / 0.08 ms. Constructing hits dominated, including
4.05 / 3.97 ms just for the sphere surface points and normals. With
direct sphere anchors that part took 0.30 ms in both launches.
Keep the existing index and ordering.

| Visible hits | Sensor ms before | Sensor ms after |
| ---: | ---: | ---: |
| 0 | 0.30 / 0.31 | 0.31 / 0.31 |
| 330 | 3.00 / 3.06 | 1.03 / 1.04 |
| 660 | 5.56 / 5.48 | 1.72 / 1.72 |

**Paired results.** Run the new schedules on the HEAD runtime
and the direct sphere path. Reverse both case order and the
order of the two runtimes on the second pass. Each pair reports the two launches in ms,
excluding cycle one. Compare medians over ten full-roster ticks at
the first impact opportunity and 300 return ticks per launch.
The last column gives the maximum physics time over the 60 ticks
in the burst windows (ticks 15–20 of each round).

| Spatial layout and fire | Impact tick scenario before | Scenario after | Physics after | Burst physics peak after |
| --- | ---: | ---: | ---: | ---: |
| 64 dispersed, together | 4.02 / 4.06 | 3.49 / 3.61 | 2.63 / 2.73 | 2.81 / 3.90 |
| 64 objective, together | 6.97 / 7.05 | 5.05 / 5.12 | 3.38 / 3.46 | 3.43 / 4.05 |
| 128 dispersed, together | 8.46 / 8.54 | 7.61 / 7.52 | 5.86 / 5.81 | 7.76 / 6.17 |
| 128 objective, together | 15.15 / 14.97 | 10.54 / 10.61 | 7.06 / 7.19 | 7.44 / 7.41 |
| 128 objective, four waves | 11.37 / 11.49 | 7.31 / 7.21 | 4.15 / 4.02 | 4.73 / 4.28 |
| 128 objective, no fire | 9.04 / 8.87 | 5.07 / 5.07 | 2.50 / 2.52 | 2.78 / 3.16 |

At 128 on the objective, return medians with synchronized fire
fell from 8.98 / 8.99 to 5.12 / 5.14 ms scenario. Physics at
impact moved from 7.22 / 7.08 to 7.06 / 7.19 ms. All 20 impacts
still missed 5 ms in both layouts. Neither runtime missed a full
tick on reuse in these paired runs. Four waves kept the entire
burst under 5 ms physics in the two new objective runs, at a cost
of up to 50 ms of extra firing delay. The old runtime missed
three burst ticks in the forward run. Keep firing order a host
choice. Use the longer runs below to judge the margin.

**Inside the impact.** In the short full-visibility profile after
the change, launching 64 shots cost 1.55 / 1.42 ms on initial
registration and 0.47 / 0.47 ms on reuse. At the second impact
(frame 84), the host's pre-step sweeps took 0.72 / 0.63 ms. Inside
physics, static collection took 1.28 / 1.21 ms, dynamic hit search
1.32 / 1.28 ms and the dynamic response 0.29 / 0.28 ms. Continuing
the receivers' motion took 1.49 / 1.40 ms across inline and queued
paths. That includes nested searches. Do not add it to the search
times. Track which bodies request each sweep next, including the
21 inline and 43 queued receivers on this frame.

**Sustained objective.** Clear the cycle override. Two 56-cycle
launches at 128 with simultaneous fire matched the recorded Phase 7
work and terminal state. After cycle one, neither run missed the
16.67 ms interval across 9,900 ticks each. All 220 impacts exceeded
5 ms physics. Impact scenario medians were 10.82 / 10.80 ms with
peaks of 13.49 / 14.36 ms. Return scenario p99 over 3,360 ticks
was 6.42 / 6.35 ms. Compare revisions using the pairs above.
Machine load differed between these runs and Phase 7.

Opening impacts still took 95.88 / 98.36 ms scenario. Backlog
lasted up to 11 ticks and cleared in each run. Neither process
reported a collection. The only measured allocation after cycle
one was the same 88 bytes on frame 563 during registration.

**Four-wave check.** Each 56-cycle run repeated all 7,168 hits and
2,451,456 queries. Of the recoiling receivers, 3,756 continued
through the queue versus 3,946 with synchronized fire. Compare the
whole schedule, since inline continuation and opponent visibility
both change. After cycle one, the first wave in each round took a median
4.17 / 4.29 ms. Across 440 impact ticks per launch the 5 ms cap
was exceeded on 4 / 6 ticks. The slowest burst ticks took
6.89 / 5.78 ms physics. Every burst on reuse fit the full interval.

On reuse, the first staggered launch exceeded the full interval
on return frames 6,530, 6,531 and 6,533. The peak was 27.47 ms
and backlog persisted for five ticks. No allocation or collection
explains that cluster. The second run stayed within
the full interval after cycle one. Both charged 88 bytes on frame 625.
Keep the delay and the unresolved tail visible before recommending
a firing policy.

**First-use variability.** In the 64-player dispersed comparison,
one synchronized run after the change and one staggered run before
it allocated an extra 24,624 scenario bytes at the first launch
(frame 23). Physics bytes agreed. Ten additional launches across
HEAD, the controls and the change did not repeat the difference.
All 20 sampled sessions for these two schedules at this layout
and size allocated zero bytes after cycle one. The source of the
cold difference is unresolved. Keep it with [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Verification.** Both six-cycle baseline replays and the candidate
matched on all 12,960 measured frames across 12 spatial configurations,
including ordered work and state. The 48 timed passes matched on work,
terminal state and warm bytes. The original four short cases kept
the same traces, per-frame results and bytes. Both new schedules also
passed two-cycle checks in 2D and 3D on Release and ReleaseLean.
An extra disposable comparison matched the zero-length capsule on
32,768 sphere queries across raw coordinate scales.

Windows x64 passed 9,997 Release and 9,858 ReleaseLean tests with
full reported line, branch and executable method coverage. Windows x64
and Linux x64 under WSL agreed on all 14 shared fixtures in both
configurations. Linux used the same managed builds. ARM64 remains
a native CI check. Local logs, source pins, pending patch, frame
summaries and temporary profiles are in `artifacts/phase-8-d65d8fa6/`.

<a id="spatial-projectile-ccd"></a>

#### Spatial projectile CCD and receiver continuation on 2026-12-23

**Reproduction.** Built clean `d3b24ce9` on the [same Windows x64
setup](#spatial-arena-cost). Ran the four short `arena-3d` cases
in both orders, then `sustain measure arena-3d` for six cycles.
On the 128-player objective, the ten synchronized impacts after
cycle one took a median 7.71 / 7.68 ms physics in the two launches.
At the same point in the strafe with `no-fire`, physics took
2.56 / 2.59 ms. Keep the firing command on its original tick.
The four waves above are a diagnostic control.

**Attribution.** In temporary builds, time the searches separately
for continuous projectiles and receivers continuing after recoil.
The table shows ms on frame 84 of the short objective case. All
64 shots hit. Of the receivers, 21 continued inline and 43 through
the queue. The first impact on frame 24 queued all 64. Each group
issued 128 static searches on each impact. Only the shots reached
eligible dynamic candidates, one per shot. Timers include overhead.

| Work on frame 84 | HEAD | Changed |
| --- | ---: | ---: |
| Projectile static search | 0.25 | 0.25 |
| Projectile dynamic search | 1.30 | 0.74 |
| Of which candidate sorting | 0.75 | 0.19 |
| Of which relative sphere interval | 0.36 | 0.34 |
| Dynamic response | 0.29 | 0.29 |
| Receiver continuation, including both searches below | 1.49 | 0.82 |
| Receiver static search | 1.03 | 0.42 |
| Receiver dynamic search | 0.09 | 0.08 |

**Candidate order.** Hits update trajectories during the same
step. The next search could sort the growing set of changed bounds
again, updating the ID lookup on every heap swap. The
[spatial index](../../../src/Gravitas/CollisionHandling/Continuous/Candidates/DynamicCcdCandidateIndex.cs)
now uses SwiftCollections’ in-place sort and publishes each final
slot once for indexes that support updates. It keeps the same
minimum and maximum coordinates followed by dynamic ID, including
for Mixed queries. Pure planar queries already sort their BVH
results separately. Sorting alone yielded a 7.00 ms objective
impact median in one six-cycle run. Moving and restoring collider
poses together took about 0.03 ms in the frame 84 profile. Keep
the existing relative sweep and response.

**Receiver contact.** The projectile clears the floor. The receiver
starts against it. For an identity-oriented cuboid every point of a
representable segment has the same distance to the original box
and its bounds clipped to the coordinate domain. The
[sphere worker](../../../src/Gravitas/Queries/3D/Sweeps/SweptSphereQueryWorker.cs)
uses FixedMathSharp’s exact rounded box sweep in that case. The
[cuboid](../../../src/Gravitas/Colliders/3D/Shapes/LSCuboidCollider.cs)
clamps exterior points and shares the sphere’s wide direction
calculation. Interior and boundary face ties still use the original
extents. Rotated boxes keep the oriented path. On frame 84 receiver
box sweeps fell from 0.29 to 0.03 ms and contact construction
from 0.50 to 0.04 ms within the static search. The same geometry
serves support queries. No public API, schedule, CCD budget,
handoff rule or replay format changed.

**Controls.** Compare uninstrumented six-cycle runs in both runtime
orders. Use ten impacts per launch after cycle one, or the same
ten ticks with no fire. For the 128-player objective, replace the
first pair because another build started during the HEAD run.

| Players and layout | Median physics ms before | After | Median scenario ms before | After |
| --- | ---: | ---: | ---: | ---: |
| 64 dispersed | 2.74 / 2.76 | 2.32 / 2.25 | 3.62 / 3.65 | 2.90 / 2.81 |
| 64 objective | 3.45 / 3.44 | 3.06 / 2.98 | 5.13 / 5.17 | 4.44 / 4.37 |
| 128 dispersed | 6.13 / 6.13 | 4.88 / 4.89 | 7.92 / 7.89 | 6.07 / 6.08 |
| 128 objective | 7.56 / 7.62 | 6.38 / 6.26 | 11.13 / 11.24 | 9.32 / 9.16 |
| 128 objective, no fire | 2.58 / 2.62 | 2.59 / 2.59 | 5.14 / 5.24 | 4.57 / 4.53 |

At 64 all 20 impacts per layout fit 5 ms physics. At 128 dispersed,
misses fell from 20 to 7. At 128 on the objective, all 20 still
missed. One changed objective impact took 28.88 ms scenario on
frame 744, including 12.76 ms physics. The other 19 fit 16.67 ms.
That process recorded no collections and the tick allocated nothing.
A repeat pair took 11.47 ms on HEAD and 9.75 ms with the change
at frame 744. Neither missed a full tick after cycle one.
Outside impact, each runtime had one full tick miss at 64 on the
objective and one with no fire across the two launches. None of
those four ticks allocated. Extra pairs at 64 on the objective
and 128 without shots did not repeat those misses.

**Sustained objective.** At 128 players, run 56 cycles twice per
build. Compare `LongHead1` with `Long3`, then `Long4` with `LongHead2`.
Exclude `Long1` and `Long2` from timing because they overlapped
other builds and tests. Every launch delivered 7,168 hits with
3,946 queued receivers and 2,451,456 queries. Each recorded zero
collections, zero impact bytes after cycle one and the same
88 scenario bytes during registration at frame 563.

| Per launch, excluding cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 7.61 / 7.65 | 6.32 / 6.33 |
| Median impact scenario ms | 11.16 / 11.24 | 9.23 / 9.26 |
| Impact ticks over 5 ms physics out of 110 | 110 / 110 | 110 / 110 |
| Impact ticks over 16.67 ms scenario out of 110 | 0 / 1 | 0 / 1 |
| All ticks over 16.67 ms scenario out of 9,900 | 0 / 4 | 4 / 9 |

Median impact physics fell about 17%. The tails remain unresolved.
The two slow impacts occurred at different frames, 2,724 on HEAD
and 1,464 with the change. Neither repeated in the other launch
of its build. Some other misses occurred outside physics, including
38.11 ms scenario with 3.38 ms physics on approach at frame 5,062.
Check scheduling and query time alongside physics on the next
capture. The runs establish no improvement in worst-case latency.
The first impact still cost 94.43 / 96.11 ms scenario with the change.

**Next measurement.** In a two-cycle profile the 128-player objective
took 2.45 / 2.56 ms in the discrete collision step at frames 204 and
264. Dispersed fire took 1.27 / 1.20 ms there and the objective
without shots took 1.38 / 1.43 ms. In both firing layouts all
64 receivers continued inline at frame 204 and 51 queued at 264.
Partition preparation took another 1.10 / 0.91 ms in both layouts.
The biggest measured difference between the layouts is now in
discrete collisions. Separate the work of visiting the same
partition, admitting a pair and building a contact before changing
that path. Keep [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060)
active.

**Verification.** The four short traces and per-frame allocations
matched HEAD. Five six-cycle replays matched all 5,400 saved frames
from the preceding arena comparison. Timed passes matched work,
terminal state and warm bytes for their respective commands.
The repeated 24,624-byte first-use variation remains with
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
A disposable comparison against the oriented path matched 32,768
anchors, normals, containment results and sphere sweeps, split
between the origin and a clipped box near the positive scalar limit.

Windows x64 passed 10,000 Release and 9,861 ReleaseLean tests
with full reported line, branch and executable method coverage.
Both library targets built in each configuration. Windows x64 and
Linux x64 under WSL agreed on all 14 shared fixtures in both
configurations using the same managed builds. ARM64 remains a
native CI check. Local evidence, including the source pins, patch,
timings and disposable probes, is in `artifacts/impact-060-d3b24ce9/`.

<a id="arena-discrete-collisions"></a>

#### Discrete collisions during simultaneous impacts on 2026-12-23

**Baseline.** Rebuilt clean `0452913a` with the [same Windows x64
Release settings](#spatial-projectile-ccd). Ran the four short
`arena-3d` cases and six cycles of `sustain measure arena-3d`,
including `128 objective no-fire`. After cycle one, median physics
at impact took 6.37 ms at 128 on the objective and 4.82 ms dispersed.
Without shots the same objective ticks took 2.60 ms.

**Where the difference came from.** The arena’s pair count reports
player contacts with the floor. Count actual candidates in
[partition distribution](../../../src/Gravitas/Partitions/3D/PhysicsPartition.cs).
At frame 264, both layouts delivered 64 hits, created 64 pairs
and queued 128 discrete responses. The objective visited 33,732
candidate pairs in 108 awake partitions. Dispersed play visited
4,263 in 816. Of the objective visits, 27,756 passed filters but
had disjoint bounds and no pair. Filters rejected another 3,456,
including 3,264 with disjoint bounds. Those two groups account
for the 31,020 visits that now skip filtering.

**Change.** The [3D service](../../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.Pairs.cs)
now checks both possible owners first. Only a missing pair with
disjoint bounds can skip eligibility checks. Touching bounds still
qualify. A retained pair still needs a separation update when its
bounds no longer overlap. Current filters still apply. Keep ID
order, awake gating, pair versions, callbacks and the solver unchanged.
Planar and Mixed retain their own candidate and retirement rules.

| Frame 264, 128 players | Objective | Dispersed | Objective without shots |
| --- | ---: | ---: | ---: |
| Eligibility checks before → after | 33,732 → 2,712 | 4,263 → 1,968 | 16,308 → 2,136 |
| Deferred pair updates on either build | 224 | 196 | 160 |
| Distribution excluding deferred updates, ms | 1.45 → 1.04 | 0.33 → 0.32 | 0.54 → 0.41 |
| Partition preparation after, ms | 0.84 | 0.80 | 0.66 |
| Contact checks after, ms | 0.50 | 0.42 | 0.46 |
| Solve after, ms | 0.32 | 0.32 | 0.35 |

Disposable timers include instrumentation. Contact checks are
inside deferred updates. Ordered endpoint checksums, visits, new
pairs, checks, trigger counts and response counts matched over
1,080 profiled ticks. Two separate trials checked empty owner
tables explicitly or delayed ID ordering. Neither showed a clear
advantage over the smaller change.

**Uninstrumented controls.** Reverse runtime order on the second
launch pair. Each value covers ten impact ticks after cycle one
at 60 Hz, or the same ticks of the no-fire strafe.

| Players and layout | Median physics ms on HEAD | Median physics ms after |
| --- | ---: | ---: |
| 64 dispersed | 2.27 / 2.25 | 2.26 / 2.25 |
| 64 objective | 2.97 / 3.00 | 2.85 / 2.78 |
| 128 dispersed | 4.69 / 4.82 | 4.80 / 4.97 |
| 128 objective | 6.10 / 6.18 | 5.80 / 5.77 |
| 128 objective without shots | 2.58 / 2.55 | 2.40 / 2.40 |

The short dispersed runs at 128 favored HEAD. Repeat for 20 cycles
in both orders. The 38 later impacts per launch took 4.92 / 4.81 ms
on HEAD and 4.80 / 4.80 ms after. Physics misses were 13 / 13 before
and 7 / 5 after. No impact exceeded the full interval. The short
slowdown did not repeat. Treat the dispersed difference as inconclusive.

In a disposable 128-player objective build, each player ignored
both teams’ collision layers. The same synchronized impacts took
6.05 / 5.94 ms before and 5.74 / 5.74 ms after. This checks the
cost of doing lookups before masks. Compare within this control
because the masks change recorded state.

Recheck [058](capacity-melee-evidence.md#spatial-distribution) with `melee-3d 256 shared sync`
and `split sync`. Shared hold medians moved from 9.92 / 9.90 to
10.07 / 9.48 ms physics. Split moved from 9.48 / 9.68 to
9.51 / 9.48 ms. These results give no consistent direction.
The 128 shared control and both 256 cases kept identical traces,
per-frame work and allocations.

**Sustained objective.** Repeat 56 cycles twice per build, reversing
the order for the second pair. Each process delivered 7,168 hits
with 3,946 queued receivers. Both builds matched work and terminal
state. After cycle one each allocated the same 88 scenario bytes
at registration on frame 563, with zero physics bytes.

| 128 players, excluding cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 6.29 / 6.48 | 6.01 / 6.05 |
| Median impact scenario ms | 9.15 / 9.44 | 8.92 / 8.95 |
| Impacts exceeding 5 ms physics per 110 | 110 / 110 | 110 / 110 |
| Impacts exceeding 16.67 ms scenario per 110 | 0 / 2 | 0 / 0 |
| All ticks exceeding 16.67 ms scenario per 9,900 | 2 / 6 | 5 / 3 |

The median improved in both orders. The number of full tick misses
across all stages was unchanged in aggregate. No collection was
reported. Opening impact still took 95.35 / 96.88 ms scenario with
the change. One launch of each build again varied by 24,624 cold
scenario bytes. Keep startup under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Remaining visits.** Count distinct unordered pairs of collider IDs
in a separate probe and disregard its timings. On objective frames 204 and 264 there were
6,576 distinct pairs in 33,732 visits per frame. Of 31,020 disjoint
rejections, 29,352 were dynamic visits to just 6,176 pairs. Dispersed
fire visited 514 distinct pairs 4,263 times. The number of repeats
does not predict the time saved by skipping them.

**Verification.** Both builds matched the four short arena traces
and all 5,400 six-cycle replay frames. Timed work, terminal state
and warm allocations matched within each command. Windows x64
passed 10,000 Release and 9,861 ReleaseLean tests with full
reported line, branch and executable method coverage. Both
library targets built in both configurations. Using the same
managed builds, Linux x64 under WSL passed 94 focused tests
per configuration and agreed with Windows x64 on all 14 shared
replay fixtures. ARM64 remains a native CI check. Local captures,
temporary probes, source pins and the patch are in
`artifacts/discrete-060-0452913a/`.

<a id="arena-repeated-visits"></a>

#### Repeated dynamic visits across voxels on 2026-12-23

**Reproduction.** Ran clean `2a9a1db3` first with the [same pinned
Windows x64 Release profile](#spatial-projectile-ccd). The four
short arena cases and three melee traces matched. In six cycles of
`sustain measure arena-3d 128 objective`, later impacts took 5.96 ms
median physics. Dispersed fire took 4.98 ms and the objective strafe
without shots took 2.50 ms.

**Why the same pairs return.** At frame 204 the objective had 108
awake voxels with 36 distinct dynamic lists. Dispersed play had 816
with 136 lists. Traversal often repeats a row at the next height.
The [adjacent coverage check](capacity-melee-evidence.md#spatial-distribution) remembers only
one list, so intervening cells can displace the evidence.

The [3D service](../../../src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
now keeps 32 indices on the stack for one pass. That is the smallest
power of two that fits the longer observed row of 17 cells. Local Z
selects a slot. Only cells that passed the live awake check supply
indices. Even across grids or on a slot collision, the
[partition](../../../src/Gravitas/Partitions/3D/PhysicsPartition.cs)
must find every current dynamic ID together in one earlier list.
Lists never combine. Each source still checks local static and
kinematic IDs in order. No public API, setting or replay change.

**Trial selection.** One launch each gave 5.39 ms for exact list
matches and 5.15 ms including subsets. Both shortcuts could leave
a less useful reference list for the next cell. Visit ABCD and E
on one row, then ABCD, ABC, BCD and ABC on the next. Skipping the second
ABCD while remembering E increases visits from 12 to 13. Keep the
original adjacent decision before suppressing a row repeat. This
trial took 5.28 ms and can only remove visits from the original
sequence. All three shared melee trials were slightly slower than
the first reference. Use the paired controls below for timing.

**Candidate counts.** Record the ordered memberships on frame 204
and count unordered pairs in a separate probe on frames 204 and
264. Both frames gave the same counts. Exclude counter timings.

| 128 players | Dynamic visits before → after | Distinct dynamic pairs | Static and kinematic visits |
| --- | ---: | ---: | ---: |
| Objective | 29,736 → 7,776 | 6,240 | 3,996 |
| Dispersed | 1,824 → 304 | 304 | 2,439 |
| Objective without shots | 13,560 → 3,424 | 2,752 | 2,748 |

Only 1,536 repeat dynamic visits remain on the objective. Avoiding
every one would save far less work than the 21,960 just removed.
Replaying the recorded lists with one through 64 slots in powers
of two preserved the first occurrence of each dynamic pair.

**Attribution.** Separate two-cycle timers on the objective put
distribution excluding deferred updates at 1.00 / 1.06 ms before
and 0.48 / 0.63 ms after on frames 204 / 264. Both kept 224
ordered deferred updates and queued 128 responses. Ordered update
checksums, distinct counts and response counts agreed across 1,080
profiled ticks in the three layouts. At 256 in melee, the new check
saved no visits on frames 17 or 18. Shared stayed at 18,282 visits
and split at 13,167. All 195 profiled melee frames across three
cases kept the same ordered updates.

**Six cycles.** Run the [arena commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
with `GRAVITAS_STRATEGY_SOAK_CYCLES=6` and frame CSV enabled.
Reverse build order in the second comparison. Take ten simultaneous
impacts per launch after cycle one or the same ten ticks without fire.

| Players and layout | Median physics ms before | After | Median scenario ms before | After |
| --- | ---: | ---: | ---: | ---: |
| 64 dispersed | 2.50 / 2.30 | 2.25 / 2.29 | 3.09 / 2.87 | 2.81 / 2.86 |
| 64 objective | 2.90 / 2.82 | 2.50 / 2.49 | 4.27 / 4.18 | 3.87 / 3.85 |
| 128 dispersed | 4.83 / 4.95 | 4.98 / 4.74 | 5.97 / 6.11 | 6.16 / 5.89 |
| 128 objective | 6.01 / 6.00 | 5.20 / 5.13 | 8.97 / 8.88 | 8.08 / 8.04 |
| 128 objective without shots | 2.45 / 2.57 | 2.22 / 2.31 | 4.41 / 4.67 | 4.17 / 4.31 |

At 128 on the objective, 17 of 20 later impacts still exceeded
5 ms physics. Another two dispersed comparisons gave 5.35 → 5.21
and 5.08 → 5.14 ms. Two of four pairs favored each build.
For [058](capacity-melee-evidence.md#spatial-distribution), run `melee-3d 256 shared sync`
and `split sync` four times per build. Shared hold medians ranged
from 10.33 to 11.11 ms before and 10.22 to 11.22 ms after.
Split ranged from 10.28 to 10.60 and 10.17 to 10.59 ms.
Both layouts changed direction. Claim no consistent improvement
or regression for either control.

**Sustained objective.** Use the default 56 cycles with the same
synchronized fire. In each launch both builds delivered 7,168 hits,
queued 3,946 receivers and matched work and terminal state. All
9,900 ticks after cycle one allocated zero physics bytes and a total
of 88 scenario bytes at registration on frame 563. No collections
were reported.

Two reverse-order comparisons overlapped other .NET jobs. Keep their
logs for correctness and allocation checks. Their median impact
physics times were 7.48 → 5.70 and 6.64 → 5.92 ms. Exclude both
from the timing comparison. A third HEAD launch at 6.79 ms also
overlapped another .NET process. Reran that baseline after the
changed run.

| After cycle one, 128 on objective | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 6.08 / 6.74 | 5.29 / 5.67 |
| Median impact scenario ms | 9.01 / 10.09 | 8.36 / 9.00 |
| Impacts over 5 ms physics per 110 | 110 / 110 | 110 / 110 |
| Impacts over 16.67 ms scenario per 110 | 0 / 0 | 0 / 0 |
| All ticks over 16.67 ms scenario per 9,900 | 1 / 6 | 0 / 1 |

Use `LongHead1` and `Long1`, then `Long4` and `LongHead5`. The median
improved in both orders. The changed build still missed a full tick
during settling at frame 4,457. No impact tick exceeded the full
budget after the first cycle. The opening impact
still took 98.17 / 103.10 ms scenario with the change. Keep
[startup](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
separate from the recurring physics miss.

**Verification.** All four short arena traces and five six-cycle
replays matched HEAD. All 5,400 replay frames also matched the
saved reference. The melee controls preserved traces and allocations.
The seven stack dependency DLLs were byte-identical. Both library
targets built in Release and ReleaseLean. Windows x64 passed
10,000 / 9,861 tests with full reported line, branch and executable
method coverage. The guide built without warnings. Linux x64 under WSL
passed 103 focused tests per configuration after restoring the
uninstrumented binaries. All four x64 lanes agreed on 14 shared
replay fixtures. ARM64 remains a native CI check. Local captures,
probes, revision pins and the patch are in
`artifacts/visits-060-2a9a1db3/`.

<a id="arena-partition-preparation"></a>

#### Spatial partition preparation at synchronized impacts on 2026-12-23

**Baseline.** Built committed `ff56bd71` first with the [same pinned
Windows x64 Release profile](#spatial-projectile-ccd). Keep all
shots synchronized. Other projects were testing during the initial
six-cycle runs. Use those runs for work and terminal state only.
Keep instrumented counts separate from uninstrumented timings.

**What changed on impact.** On frames 204 and 264 of the crowded
128-player objective, [preparation](../../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.cs)
refreshed 192 colliders. Tracing returned 2,592 voxels and the
padded bounds check retained 2,496. All 192 lists were unchanged.
The same step recalculated mass properties for 128 translating
bodies. On dispersed frame 203, 64 lists changed and 384 IDs
entered and left voxels. A shortcut still has to handle crossings.

In disposable builds, preparation took 1.50 / 1.02 ms on frames
204 / 264, including 0.39 / 0.35 ms for mass calculations. The
combined change took 0.54 / 0.57 ms for preparation. Other jobs
were running and the probes themselves cost time. Use the counts
to locate the work and the uninstrumented runs below for timing.

| Two cycles, 360 ticks at 128 | Refreshes | Unchanged lists | Entries / departures | Mass recalculations before → after |
| --- | ---: | ---: | ---: | ---: |
| Objective | 32,768 | 32,512 | 768 / 768 | 32,512 → 0 |
| Dispersed | 32,768 | 31,488 | 4,608 / 4,608 | 32,512 → 0 |
| Objective without shots | 34,816 | 34,560 | 768 / 768 | 34,816 → 0 |

Counts cover only preparation after motion. The ordered coordinate
checksums, refreshes and membership changes matched across all
1,080 ticks. The two 256-unit melee controls each retained 1,200
entries and 1,200 departures over 65 ticks.

**Motion and inertia.** Motion already updates world inertia when a
body rotates. Reuse the local mass properties on translation. A
first trial passed the arena and melee traces but failed an extra
test that passed on HEAD. An earlier movement callback doubled
a continuous sphere’s scale. A CCD sample committed the resized
shape while deferring mass calculation. At the final translated
pose, inverse inertia was still about 10 instead of 2.5. The
[collider](../../../src/Gravitas/Colliders/3D/LSCollider.cs) now remembers
that a refresh is due until a mass-enabled rebuild succeeds. No
extra work is published in the middle of a CCD sample.

**Membership.** [Spatial coverage](../../../src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
still uses GridForge tracing, padded bounds and the full ordered
`WorldVoxelIndex`. With unchanged mobility and identical lists it
can skip the departure set and scan. Every retained voxel still
gets a membership check. One sorted lookup handles insertion or
awake repair. Direct duplicate adds preserve the existing awake bit.
Projected queries still receive the updated bounds. Pure planar
and cross-dimensional partitions retain their separate policies.

**Six cycles.** Two uninstrumented pairs per case, reversing launch
order on the second pass. Compare the same ten ticks after cycle
one, including the matching ticks without shots. Values are median
physics ms. Count misses against the 5 ms physics allowance.

| Spatial arena | HEAD | Changed | Misses per 20, HEAD → changed |
| --- | ---: | ---: | ---: |
| 128 objective | 5.38 / 5.20 | 4.79 / 4.67 | 18 → 2 |
| 128 dispersed | 4.74 / 4.73 | 4.23 / 4.57 | 2 → 1 |
| 128 objective without shots | 2.29 / 2.28 | 1.83 / 1.82 | 0 → 0 |
| 64 objective | 2.54 / 2.55 | 2.30 / 2.26 | 0 → 0 |
| 64 dispersed | 2.39 / 2.26 | 2.02 / 2.04 | 0 → 0 |

The no-fire result shows how much work normal movement shares
with impact ticks. At 128 on the objective, median scenario time
fell from 8.32 / 8.16 to 7.82 / 7.57 ms. All later impacts
finished inside a 60 Hz tick. Separate runs under competing test
load still exceeded 5 ms median impact physics on the objective
after the change (5.38 / 5.23 ms).

**Melee controls.** Median physics ms during contact on frames
18–33 fell from 9.74 / 9.47 to 8.93 / 8.62 at 256 split and from
4.73 / 4.72 to 4.25 / 4.24 at 128 shared. The shared 256 case
changed direction (10.31 → 10.43 and 9.85 → 9.04). Keep that
comparison open. Work and traces matched. In a separate 256 split
run under load, frame 17 allocated 4,000 extra physics bytes on
first contact. That launch also reported an extra collection in
each generation. The difference did not repeat in two more pairs
under load or either timed pair. Its cause remains unconfirmed.

**Sustained objective at 128.** Each 56-cycle run reproduced
7,168 hits, 3,946 queued receivers, 2,451,456 queries and the
same terminal state. Compare `Long2` then `LongHead2`, followed by
`LongHead3` then `Long3`. Exclude the first pair because another
.NET process overlapped the baseline. That pair measured 5.42 →
4.83 ms median impact physics with 108 → 32 misses.

| After cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 5.19 / 5.26 | 4.72 / 4.80 |
| Median impact scenario ms | 8.07 / 8.16 | 7.61 / 7.71 |
| Impacts over 5 ms physics per 110 | 107 / 107 | 13 / 27 |
| Impacts over 16.67 ms scenario per 110 | 0 / 0 | 0 / 0 |
| All ticks over 16.67 ms scenario per 9,900 | 0 / 4 | 0 / 6 |

The first impact in each later cycle missed 5 ms on 5 / 13 ticks
with the change, the second on 8 / 14. Only frame 204 had all
receivers continue inline. Those counts cannot isolate queue
cost. The six full misses with the change occurred during approach,
fire and return. The two builds missed different frames. Retain
the raw tails for scheduling and query checks. Opening impact
still took 94.69 / 94.78 ms scenario with the change. Track
[startup](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
separately.

**Allocation tradeoff.** On short arena frame 23 the extra
collider state cost 8 scenario bytes per newly created projectile
on this runtime (256 / 512 bytes at 64 / 128). Physics bytes
matched. The six-cycle 64 objective case instead used 24,368
fewer scenario bytes at first fire in both pairs. Its cause is
unresolved. No later allocation differences appeared. Both builds
reported zero physics bytes and 88 scenario bytes in total on the
9,900 reused ticks per long run, all 88 at registration on frame
563. No measured collections occurred during those runs.

**Verification.** All four short traces matched HEAD. The five
six-cycle replays matched HEAD and the saved reference on all
5,400 frames. A separate rotating box check matched all 384 steps
across discrete and continuous motion in ThreeD and Mixed. The
seven dependency DLLs matched byte for byte. Both library targets
built in Release and ReleaseLean. Windows x64 passed 10,003 /
9,864 tests with full reported line, branch and executable method
coverage. DocFX built without warnings. Linux x64 under WSL passed
145 / 144 focused tests. All four x64 lanes agreed on 14 shared
replay fixtures. ARM64 awaits native CI. Local captures, temporary
probes, comparison scripts and the patch are in
`artifacts/prepare-060-ff56bd71/`.

<a id="arena-receiver-continuation"></a>

#### Controlled CCD receiver continuation on 2026-12-23

**Question.** At the 128-player objective, does the queue itself
account for the cost of 64 simultaneous hits? What movement does a
receiver lose when the queue runs out?

**Baseline first.** Built committed `3fc946a6` with the
[pinned Windows x64 Release setup](#spatial-projectile-ccd).
Both native arenas at 128 queued 64 receivers on frame 24 and
43 on frame 84. The second round reversed the firing team.
Keep the arena's limit of 64, all shots simultaneous and both
teams' inputs unchanged for the timing comparison.

**Control.** In a disposable copy of the driver, vary the dynamic
slots before warmup. Give each lane three successive slots. The
shooter comes first. Putting the victim before its shot queues
its remaining movement. Putting the victim last lets it finish
inline. Check the actual dynamic IDs at launch. Going from four
queued receivers to five swaps only those two slots in one lane.
Run in both lane orders so the fifth receiver changes ends.

For each dimension and order, sweep zero through 64 queued
receivers in single steps at limits 4 and 64. Also match the
limit to the queue at 5, 8, 16, 32 and 48. Include the original
all-players-first layout at both limits. Compare raw positions
and linear velocities by lane at launch and impact. For one
extra step, remove only the shots and let the players coast
instead of retiring victims. Compare replay hashes only within
the same registration order and settings. All 544 cases and
40 repeat checks passed.

**Where motion stops.** The arena's recoil check rejected the fifth
queued receiver at the default limit. It lost forward travel.
For expected stops only, use a diagnostic step with the same
commands and queries in place of the normal full-motion checks. Verify every shot's target, one time-of-impact
iteration per shot, the receiver's velocity and the exact lanes
that lost travel against the same layout at 64.

| Queue demand with limit 4 | Inline | Consumed from queue | Lost remaining motion | Service limit |
| ---: | ---: | ---: | ---: | --- |
| 0 | 64 | 0 | 0 | Clear |
| 4 | 60 | 4 | 0 | Clear |
| 5 | 59 | 4 | 1 | Set |
| 32 | 32 | 4 | 28 | Set |
| 64 | 0 | 4 | 60 | Set |

In both dimensions each unserved victim kept the impact velocity
but lost about 0.04291 units of strafe and 0.02467 units of
forward recoil. The same gap remained after the coast step.
Body limit flags stayed clear. The service flag reset and no
work carried over. With enough queue capacity, every lane's
position and velocity matched the original registration order
at all three samples within its dimension.

**Spatial cost.** Compare only cases that finished every
continuation. Hold the limit at 64. Each launch used three
warmup worlds followed by 14 fresh worlds per case, seven per
lane order. Rotate the case order and reverse the passes on
the second launch. Report medians in ms on frame 24. Each
first impact allocated 199,168 physics bytes. Use separate
instrumented launches for the last two columns.

| Queued | Inline | Full physics step | Receiver simulation | Queue overhead estimate |
| ---: | ---: | ---: | ---: | ---: |
| 0 | 64 | 4.81 / 4.65 | 0.78 / 0.79 | 0.004 / 0.004 |
| 4 | 60 | 4.78 / 4.69 | 0.77 / 0.81 | 0.006 / 0.006 |
| 5 | 59 | 4.77 / 4.63 | 0.79 / 0.79 | 0.006 / 0.007 |
| 32 | 32 | 5.15 / 4.99 | 0.76 / 0.77 | 0.010 / 0.010 |
| 64 | 0 | 4.94 / 4.68 | 0.78 / 0.75 | 0.017 / 0.015 |

Time [queue admission and draining](../../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.ContinuousCollision.cs)
and subtract the time inside queued receiver simulation per
frame. The remainder includes notifications, loop work and
timer overhead. It excludes motion before a receiver was hit.
Receiver simulation sums inline and queued work. With the
setting matched to four or five queued receivers, the full
steps took 4.72 / 4.68 and 4.70 / 4.65 ms respectively.

The 32-queued case was slowest in both initial runs. Shuffle
depths 0, 16, 31, 32, 33, 48 and 64 within each of ten blocks
covering both lane orders. Exclude the first launch because
warmup overlapped another process. In two fresh launches, the
medians at 31, 32 and 33 queued were 4.56, 4.73, 4.70 ms and
4.68, 5.11, 5.27 ms respectively. The slowest depth moved from
48 to 33. This does not isolate a threshold at 32.

**Repeated fire.** In two instrumented six-cycle runs on the
ordinary arena, the ten later impacts per run spent a median
0.80 / 0.84 ms on receiver motion including 0.48 / 0.49 ms
on static searches and 0.067 / 0.069 ms on dynamic searches.
Each impact ran 128 receiver searches of each kind and found
64 static contacts. Queue overhead measured 0.014 / 0.014 ms.
The cost of continuing motion remains even when every receiver
continues inline.

**Decision.** Keep synchronized fire and the arena setting of
64. At that setting every independent receiver can finish in
either order. Keep the library default at four. Raising it
globally also raises the per-body and retained trajectory
limits. Before splitting the settings, compare a four-iteration
body limit and a 64-entry queue allowance against the current
shared setting in a scene with both independent hits and
repeated relays. Check terminal cancellations, requeues,
Both and Mixed service budgets, settings restore and replay.
An independent queue control would address capacity. These
measurements give little reason to optimize queue bookkeeping.

**Repeatability.** The arena now checks each live player’s body
limit outside the timing windows alongside the existing shot
and service checks. Both dimensions matched HEAD on all short
objective traces at 64 and 128 and all 1,080 six-cycle replay
frames each at 128. The controls changed no runtime code,
settings defaults, replay schema or dependency pins.

On the same HEAD runtime, six-cycle spatial objective medians
at 128 ranged from 4.77 to 5.71 ms over four uninstrumented
launches. Two 56-cycle runs reproduced all 7,168 hits, 3,946
queued continuations and 2,451,456 queries per run. Work,
terminal state and allocations matched across 10,080 ticks.
After cycle one, physics allocated zero bytes and the scenario
allocated 88 bytes per run. Median impact physics took 5.98 /
5.18 ms. Of 110 later impacts per run, 97 / 64 exceeded 5 ms
and 2 / 0 exceeded 16.67 ms scenario. Across all 9,900 later
ticks 10 / 0 missed the full interval. The same runtime produced
[lower medians previously](#arena-partition-preparation).
Treat these as timing variation and retain the raw tails.
Local evidence is in `artifacts/receivers-060-3fc946a6/`.

<a id="arena-static-searches"></a>

#### Spatial static searches during receiver continuation on 2026-12-23

**Question.** Can we make the two static searches cheaper while
keeping simultaneous fire and checking the new path after recoil?
Start at `5181fafc` on Windows x64, i7-9700K, .NET SDK 10.0.405,
Release, pinned stack sources and tiering off. Run
`sustain measure arena-3d 128 objective` with
`GRAVITAS_STRATEGY_FRAME_CSV=1` and set
`GRAVITAS_STRATEGY_SOAK_CYCLES` to 6 or 56. Exclude the first
cycle from warm timings. Keep both firing orders and the arena
limit of 64.

**What repeats.** In each of the ten later impacts per six-cycle
profile, 64 receivers swept toward the floor. Together they
made 864 voxel visits and 1,374 partition membership visits.
Each sweep tested the same floor once. All 64 hits qualified.
The redirected sweeps repeated those counts but accepted zero
hits. The floor was no longer blocking motion. Each of the two
projectile passes made 512 voxel visits and 832 membership
visits, tested the same floor 64 times and found no static hits.

**Change.** Keep both searches. A slope can redirect the
receiver into a different obstacle. GridForge already visits
each resident voxel once, and each sweep stamps admitted
colliders before testing geometry. Remove the extra voxel set
from the shared 3D queries and the extra collider set from
sweeps. Reject ineligible entries before constructing a hit.
Pass the checked chord length to the sphere worker and use the
hit’s original direction for reverse refinement. Support probes
keep their requested distance even when the rounded chord differs.
No change to bounded work charges, query order, diagnostics,
CCD limits or host APIs.

**Profile.** Median milliseconds per impact in two paired
launches, reversing runtime order for the second pair. Time
static search through hit selection. The smaller intervals
overlap the totals. Temporary timers add overhead.

| Work | HEAD | Changed |
| --- | ---: | ---: |
| Receiver approach | 0.256 / 0.270 | 0.207 / 0.246 |
| Receiver remainder | 0.220 / 0.228 | 0.170 / 0.184 |
| Both receiver searches | 0.480 / 0.498 | 0.381 / 0.434 |
| Visiting receiver partitions including hit construction | 0.230 / 0.240 | 0.179 / 0.199 |
| Receiver hit selection | 0.055 / 0.056 | 0.021 / 0.025 |
| Both projectile searches | 0.271 / 0.302 | 0.215 / 0.250 |

**Controls.** The 128-frame objective trace and all 1,080 frames
of `sustain replay arena-3d 128 objective` matched HEAD. Work
and terminal hashes matched in six-cycle controls. Median impact
physics moved from 2.36 to 2.23 ms at 64 on the objective and
from 4.86 to 4.59 ms at 128 dispersed. Each is a single pair.
Use the no-fire control for work only because another build
overlapped its changed run.

**Alternating launches.** Reverse the order for each of eight
six-cycle pairs at 128 on the objective. A build overlapped
the changed run of the first pair. Across the remaining seven
pairs, five had lower median impact physics with the change.
Pooling 70 later impacts per build gives 4.63 to 4.49 ms physics
and 7.51 to 7.33 ms scenario. The median paired change in launch
medians was −0.13 ms. Both builds exceeded 5 ms four times and
neither missed the full tick. Including the first pair gives
4.64 to 4.53 ms physics, 11 to 12 physics misses and zero to
one full scenario miss out of 80.

**Sustained load.** At 56 cycles, the initial clean HEAD run and two
changed runs agreed on all 10,080 ticks of work and the terminal
hash. Each had 7,168 hits, 3,946 queued continuations and
2,451,456 queries. First fire used 408 fewer scenario bytes.
After cycle one each run allocated zero physics bytes and 88
scenario bytes in total.

| Per run, excluding cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 5.22 | 5.25 / 5.01 |
| Median impact scenario ms | 8.50 | 8.88 / 8.45 |
| Impact ticks over 5 ms physics out of 110 | 67 | 66 / 57 |
| Impact ticks over 16.67 ms scenario out of 110 | 0 | 2 / 3 |
| All ticks over 16.67 ms scenario out of 9,900 | 0 | 4 / 6 |

Two more HEAD runs overlapped other .NET jobs. They measured
5.29 / 5.93 ms impact physics and missed 12 / 15 full ticks.
Keep these as timing context only. The changed runs' five slow
impacts occurred on different frames.

Repeat the 56-cycle pair after the other test jobs finish.
Median impact physics fell from 4.72 to 4.45 ms and scenario
from 7.64 to 7.21 ms. Physics exceeded 5 ms on 21 versus 10
of 110 later impacts. Both runs missed one full tick outside
impact and matched the earlier work and allocation results.
The variation between HEAD runs exceeds the measured improvement.
Keep 060 active. The direct savings are repeatable, but the
5 ms allowance and worst-case latency remain unresolved.

The projectile dynamic search took 0.68 / 0.69 ms on HEAD
and 0.69 / 0.86 ms after the change in the two instrumented
pairs. The second pair also showed longer geometry and tracing
times. Recheck dynamic work separately before attributing the
difference to the sweep changes.

**Physical controls.** Compare 0, 4, 5, 32 and 64 queued receivers
in both registration orders at limits 4 and 64. All 20 cases
matched HEAD through the next step, including lost travel when
the queue filled. Run a sphere against ramps at 0, ±10 and ±25
degrees in both travel directions, approaching or separating,
with and without a second wall. Lift the fixture’s fall speed
limit so the sphere reaches the ramp. The ten approaches with
a wall each took two impacts. Separating motion only hit the
wall when present. All 80 step hashes, poses, velocities and
iteration counts matched.

**Validation.** Windows x64 passed 10,004 Release and 9,865
ReleaseLean tests with full reported line, branch and executable
method coverage. Linux x64 under WSL passed 652 and 650 focused
tests respectively. All 14 shared replay fixtures matched across
the four runs. On Linux x64, both builds also matched all 1,080
Windows arena replay frames. Local logs, temporary probes and
frame comparisons are in `artifacts/static-060-5181fafc/`.

<a id="arena-dynamic-searches"></a>

#### Spatial projectile dynamic searches on 2026-12-23

**Question.** What does the projectile search pay before and
after striking another player? Compare `85883613` and the
changed runtime using the [static sweep setup](#arena-static-searches).
Keep both firing orders, 64 simultaneous shots, the same
receivers and the same CCD limits.

**Two searches.** Across 64 shots on a later objective impact,
the first searches returned 128 candidate IDs including the
64 projectiles themselves. They ran 64 relative sphere
tests and found 64 hits. The searches over the remaining travel
also returned 128 IDs. None passed target eligibility. Before
each such search the impact had added the projectile and its
receiver to the changed bounds. Sorting 2, 4, …, 128 entries
meant sorting 4,160 entries for 128 additions.

**Change.** The [spatial index](../../../src/Gravitas/CollisionHandling/Continuous/Candidates/DynamicCcdCandidateIndex.cs)
tracks how many leading entries remain ordered. Insert up to
one impact’s two additions into that range and update the ID
lookup from the first affected slot. Larger batches, crossing
updates and removals still use the full sort. Both paths order
by minimum X, Y, Z, then maximum X, Y, Z and dynamic ID. Mixed
queries share this index. Pure planar queries use their own BVH.

For two spheres the [relative sweep](../../../src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.DynamicHits.cs)
already has an exact hit distance, normal and closing speed.
Use them directly and apply the surface offset at the target’s
impact position. Only compute the source direction for a hit
that survives the trajectory and closing checks. Other shapes
retain their exact tests or proxy fallback. No changes to
host settings, trajectories, fixed-point arithmetic or replay
format are required.

**Profile.** Median milliseconds per synchronized impact over
the ten later impacts in each six-cycle launch. Run HEAD, the
index change alone, then both changes. Reverse the combined
comparison. The two parts of a search are nested timings.
Measure the total on each frame before taking the median.

| Work across 64 projectiles | HEAD | Both changes |
| --- | ---: | ---: |
| First dynamic searches | 0.591 / 0.573 | 0.656 / 0.539 |
| Of which the wide sphere interval solver | 0.326 / 0.315 | 0.361 / 0.319 |
| First searches excluding that solver | 0.265 / 0.260 | 0.229 / 0.222 |
| Remaining travel searches | 0.229 / 0.214 | 0.104 / 0.091 |
| Of which restoring candidate order | 0.180 / 0.160 | 0.049 / 0.041 |
| Both searches together | 0.799 / 0.794 | 0.757 / 0.649 |

The index change alone measured 0.049 ms restoring order and
0.695 ms across both searches. The first two entries still
take the ordinary sort. Each of the next 63 pairs goes into
the sorted prefix. The wide solver is unchanged. Its movement
between launches is large enough to obscure the smaller savings
in the first search. Keep its full precision.

**Uninstrumented runs.** Reverse runtime order between six
pairs of six-cycle launches. Four of six pairs had lower median
impact physics after the change. The median paired difference
was −0.14 ms. HEAD alone ranged from 4.64 to 8.42 ms. Across
all 60 later impacts per build the pooled medians went from
5.65 to 5.13 ms physics and 9.86 to 9.62 ms scenario. Physics
exceeded 5 ms on 43 versus 35 impacts. Both builds missed the
full tick twice. The large variation between launches makes
the pooled difference a poor estimate of the change alone.

Each control matched on work, terminal hash and per-tick
allocations. Single pairs of six-cycle runs measured 2.30 to
2.18 ms at 64 on the objective, 3.97 to 3.99 ms at 128 dispersed
and 1.79 to 1.86 ms at the same ticks without fire at 128 on
the objective. Use the repeated controls collected after the
other builds. The initial control launches overlapped .NET jobs.
The 128-frame objective trace matched, as did all 1,080 frames
of `sustain replay arena-3d 128 objective` on both Windows and
Linux x64.

**Thread cycles.** In a separate 12-cycle pair, bracket
`Simulate` and `LateSimulate` with Windows `QueryThreadCycleTime`.
Across 22 later impacts per build, median simulation-thread
cycles fell from 16.55 to 16.10 million and elapsed physics
from 4.61 to 4.53 ms. These are separate readings. The cycle
counter supports a modest reduction in CPU work. It cannot
assign the earlier slow ticks to a specific scheduling cause.

**Sustained load.** At 128 on the objective run 56 cycles
twice per build, reversing launch order for the second pair.
All four runs matched on work, terminal state and per-tick
allocations across 10,080 ticks. Each had 7,168 hits, 3,946
queued continuations and 2,451,456 queries. After cycle one,
physics allocated zero bytes and the scenario allocated 88
bytes in total.

| Per launch, excluding cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms | 4.68 / 4.73 | 4.46 / 4.52 |
| Median impact scenario ms | 7.54 / 7.58 | 7.26 / 7.35 |
| Impact ticks over 5 ms physics out of 110 | 17 / 33 | 16 / 21 |
| Impact ticks over 16.67 ms scenario out of 110 | 0 / 0 | 0 / 0 |
| All ticks over 16.67 ms scenario out of 9,900 | 3 / 7 | 1 / 4 |

Keep 060 active. Restoring order is cheaper, but the host
cannot rely on fitting every burst into 5 ms. The shorter
comparisons also show how much elapsed time can vary at
identical work counts.

**Checks.** The pair and bulk cases cover equal bounds, shifted
IDs, removals and crossing updates. At the positive coordinate
limit, the moving sphere test checks the surface witness,
direction and closing speed as well as distance and normal.
An independent exhaustive scan matched all 599,692 returned IDs
in order across 20,000 queries and 49,991 update or removal
attempts, with zero warm query bytes. The Mixed and pure controls
in `verify-quality-mixed` matched HEAD.

Windows x64 passed 10,006 Release and 9,867 ReleaseLean tests
with full reported line, branch and method coverage. Linux x64
under WSL passed 1,008 focused checks per configuration. All
14 shared replay fixtures agreed across the four runs. Local
logs, temporary probes and per-frame comparisons are in
`artifacts/dynamic-060-85883613/`.

<a id="arena-wide-sphere"></a>

#### Wide sphere intervals on 2026-12-23

**Question.** How much of the [dynamic search](#arena-dynamic-searches)
goes to the calculation shared by both roots? Spatial sphere hits
use the entry distance, while Mixed can use the exit too. Time
the [relative sweep](../../../src/Gravitas/CollisionHandling/Continuous/ContinuousCollisionMath.cs)
on the actual objective impacts before specializing either caller.

**Setup.** Use Gravitas `0915f871` and FixedMathSharp `fb5f164`
in isolated sibling builds with the other Gravitas CI revisions.
The pinned math revision `a759857` has the same solver source.
Use Release on Windows x64 with tiering disabled. Run
`sustain measure arena-3d 128 objective` with synchronized fire
and the [same frame selection](#arena-dynamic-searches).
Each six-cycle profile samples the first impact tick of each
volley after cycle one. On those ten ticks the solver computed
both predicted crossings for 64 relative trajectories. Every
scaled discriminant used 195 bits.

**Decision.** Keep both distances. FixedMathSharp already has a
five-word integer square root. Use it when the scaled discriminant
fits its positive range (at most 319 bits). Larger inputs keep
the eleven-word path. For each crossing, passing the original
five-word coefficient directly selects the existing normalized
division routine. The full numerator, nearest-even rounding and
midpoint checks stay intact. Clipped endpoints retain their
existing calculation.

**Solver profile.** Median µs per 64 intervals in two launches
per build. Temporary probes time the discriminant through both
distances, excluding setup and endpoint admission. Sum intervals
per frame before taking the total median. Each profile matched
HEAD on work and terminal state. Use the repeated comparisons.
Other .NET processes overlapped the initial exploratory runs.

| Work | HEAD | Root dispatch | Root and division |
| --- | ---: | ---: | ---: |
| Discriminant and scaling | 14 / 15 | 14 / 16 | 16 / 16 |
| Integer square root | 170 / 172 | 27 / 30 | 31 / 29 |
| Entry rounding | 46 / 49 | 45 / 46 | 33 / 31 |
| Exit rounding | 42 / 42 | 43 / 43 | 28 / 27 |
| Total | 272 / 278 | 129 / 133 | 108 / 103 |

Exit rounding took about 28 µs per 64 hits at the median.
Keep the shared interval path. A separate entry-only path
would have little room for additional savings here. In the
FixedMathSharp `finite-axis-intersection` benchmark, mean sphere
hit time fell from 3.34 to 1.29 µs at scale 1 and from 5.00
to 1.48 µs at scale 100,000. All raw allocation counts were
zero in the repeated comparison. The provider benchmark
backlog records the controls and confidence intervals.

**Uninstrumented arena.** Alternate which build runs first in
six pairs of six-cycle launches. Five pairs had a lower median
impact cost with the patch. The paired change ranged from
−0.78 to +0.47 ms, with a median of −0.39 ms. Pooling the
60 later impacts per build, median physics went from 4.57
to 4.27 ms and the scenario from 7.75 to 7.31 ms. Physics
exceeded 5 ms on 19 versus 13 impacts. Neither build exceeded
16.67 ms on those ticks. Run-to-run variation exceeds the cost
of the solver itself. Use the profile to estimate arithmetic
savings.

Single six-cycle controls at 128 measured 4.38 to 4.12 ms
physics in the dispersed spatial arena and 2.61 to 2.38 ms
in the planar objective arena. The latter's scenario median
rose from 5.43 to 5.65 ms. Use these as compatibility checks.
Work, terminal state and per-tick allocations matched.

**Sustained load.** Run 56 cycles twice per build, reversing
launch order for the second pair. All four 10,080-tick runs
matched on work, terminal state and per-tick allocations.
Each recorded 7,168 hits, 3,946 queued continuations and
2,451,456 queries. After cycle one physics allocated zero
bytes and the scenario allocated 88 bytes per run in total.

| After cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms per launch | 4.62 / 4.80 | 4.67 / 4.67 |
| Impact ticks over 5 ms physics out of 110 | 24 / 47 | 40 / 33 |
| Pooled median physics ms over 220 impacts | 4.71 | 4.67 |
| Pooled p99 physics ms over 220 impacts | 6.44 | 7.47 |
| Pooled median scenario ms over 220 impacts | 7.82 | 7.60 |
| All ticks over 16.67 ms scenario out of 19,800 | 0 | 0 |

Keep 060 active. The math is cheaper, but the longer runs
do not establish fewer budget misses. The higher p99 and the
increase from 71 to 73 physics misses warrant a closer look.
Even the return ticks varied (median physics 2.04 to 2.10 ms).
Keep simulation work and elapsed time separate in the
next comparison.

**Simulation-thread check.** In two separate 12-cycle pairs
with reversed launch order, measure Windows `QueryThreadCycleTime`
around `Simulate` and `LateSimulate`. Over 22 later impacts per
launch, median cycles fell from 16.10 / 15.93 million to
15.19 / 15.14 million. Median elapsed physics fell from
4.49 / 4.43 to 4.24 / 4.21 ms. This supports lower CPU cost.
It cannot explain individual late ticks in the longer runs.

**Accuracy.** The shared provider tests cover squares, adjacent
integers and the 319/320-bit boundary. Circle and sphere tests
place each distance on both sides of a rounding tie and on
the tie itself for both kernels. A separate integer oracle
compared signs at raw midpoints without taking a square root.
It matched 30,000 sphere and 14,000 circle queries on HEAD
and both changed math targets on .NET 10. The 17,197 sphere
hits included 1,718 tangencies and 6,608 inputs above 319 bits.

Windows x64 passed 7,718 / 7,696 FixedMathSharp core tests,
49 Chronicler bridge tests in each configuration and
10,006 / 9,867 Gravitas tests (Release / ReleaseLean). Both
repositories passed their full coverage gates. Linux x64
under WSL ran the same binaries for 325 focused math and
1,008 focused physics tests per configuration. All 14 shared
fixtures agreed across those four lanes. The pure and Mixed
quality traces matched HEAD. All 1,080 frames of the six-cycle
objective replay matched across both builds and systems.

Local logs and temporary probes are in
`artifacts/wide-060-0915f871/`. The [next comparison](#arena-impact-variability)
uses the updated FixedMathSharp pin. No host setting or public
API changes.

<a id="arena-impact-variability"></a>

#### Spatial impact variability on 2026-12-23

**Baseline.** Gravitas `b079417f` already pins FixedMathSharp
`64b1aba` in [build and test](../../../.github/workflows/build-and-test.yml).
That commit matches the remote develop tip checked for this run.
Rebuild the four pinned siblings and Gravitas in isolation using
the [same settings and impact selection](#arena-wide-sphere).
The first six-cycle HEAD launches measured 4.02 ms median impact
physics at 128 on the objective and 3.79 ms dispersed. All ten
later impacts in each layout fit 5 ms.

**Same frame, different cost.** In disposable Windows probes,
take elapsed time and `QueryThreadCycleTime` at each physics
phase boundary. Compare the same tick across two 56-cycle HEAD
runs. Both overlapped other .NET work, especially the second.
Use these to examine variability only. The work, terminal state
and per-tick bytes agreed. Of 110 later impacts, 94 fell below
the 5 ms allowance in one run and above it in the other. Both
firing orders showed this (45 and 49 ticks).

| Median across those matched ticks | Within budget | Over budget |
| --- | ---: | ---: |
| Physics ms | 4.32 | 6.60 |
| Physics thread cycles, millions | 15.52 | 19.26 |
| Body updates including CCD, ms | 1.47 | 1.88 |
| Collision distribution including contacts, ms | 1.22 | 1.47 |
| Partition preparation, ms | 0.45 | 0.59 |
| Queued continuations, ms | 0.36 | 0.44 |

Multiple phases slowed together. The longest impact physics
step took 219.66 ms and used 23.03 million thread cycles.
Elapsed time can grow much faster than CPU work. These readings
cannot identify the scheduling cause of a given stall.

**Avoided work.** A translated body with unchanged mass properties
has the same world inertia tensor. The [body](../../../src/Gravitas/Core/3D/Bodies/SolidBody.cs)
now tracks a change of orientation separately from presentation.
[Mass property publication](../../../src/Gravitas/Core/3D/Bodies/SolidBody.MassProperties.cs)
already computes both world tensors and clears that flag. Normal
motion and CCD handoffs only need to rotate them again after
a further turn. At zero angular velocity the gyroscopic
correction is zero. Planar inertia is scalar.
Mixed contacts use the same spatial body. No new host setting,
serialized field or change to the timing of impacts is needed.

Over ten later impacts in each six-cycle objective profile,
HEAD recalculated the tensors on all 2,901 requests. The
changed build reused them every time because the bodies moved
without turning. Mass and geometry changes still trigger full
refreshes.

Timing just the inertia update in a separate six-cycle pair
gave 172 µs on HEAD and 4 µs with reuse per later impact at
the median. Gyroscopic checks took 22 µs on HEAD and 2 µs with
the zero guard in two more pairs. These probes include timer
overhead. In the same profiles, 160 cuboid–sphere tests took
0.44–0.45 ms of the 0.53–0.55 ms spent updating 224 discrete
pairs per impact. This is the next contact cost to isolate.

**Uninstrumented arena.** All six pairs of six-cycle launches
improved when alternating which build ran first. The median
paired saving was 0.216 ms per impact (range 0.127–0.240 ms).
Across 60 later impacts per build, median physics fell from
3.97 to 3.74 ms and median scenario time from 6.54 to 6.32 ms.
Both builds stayed within the 5 ms physics allowance.

**Sustained load.** Repeat 56 cycles twice per build, reversing
launch order for the second pair. Each run had 7,168 hits,
3,946 queued continuations and 2,451,456 queries. Work,
terminal state and bytes agreed on every run. After cycle one,
physics allocated zero bytes and the scenario allocated 88
bytes per run.

| After cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms per launch | 4.05 / 4.03 | 3.84 / 3.86 |
| Impact ticks over 5 ms physics out of 110 | 2 / 1 | 0 / 0 |
| Pooled median physics ms over 220 impacts | 4.04 | 3.84 |
| Pooled p99 physics ms over 220 impacts | 5.04 | 4.76 |
| Pooled median scenario ms over 220 impacts | 6.58 | 6.40 |
| All ticks over 16.67 ms scenario out of 19,800 | 1 | 0 |

The changed build stayed within both allowances on all 19,800
later ticks. HEAD also exceeded 5 ms on two settling ticks.
Its sole scenario miss took 40.60 ms on the launch tick
before the slowest impact. The only other .NET process sampled
at two-second intervals was the compiler server. It consumed
about 0.2 CPU seconds across the four runs.
These measurements support a saving under light background
load. They do not establish a worst-case bound or explain all
of the [earlier misses](#arena-wide-sphere).

**Simulation-thread check.** In two 24-cycle pairs with reversed
launch order, median simulation-thread cycles over 46 later
impacts per run fell from 14.40 / 14.63 million to 13.64 / 13.39
million. Most savings were in body updates and queued continuations
combined (6.20 / 6.30 to 5.47 / 5.32 million). Both firing
orders improved. Pooled separately by order, median physics
cycles fell from 14.35 / 14.50 to 13.42 / 13.63 million.

**Controls.** One dispersed spatial pair at 128 went from 3.57
to 3.34 ms median impact physics. Three planar objective pairs
at 128 measured 2.19–2.24 ms on HEAD and 2.21–2.24 ms with
the change. Work and warm bytes matched. Frame 23 varied by
24,624 scenario bytes in one spatial HEAD profile and by the
same amount inside physics in two changed planar launches.
Separate one-cycle planar runs reproduced the latter on both
builds. Keep first use with [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Verification.** Windows x64 passed 10,007 / 9,868 Gravitas
tests and both full coverage gates (Release / ReleaseLean).
Linux x64 under WSL passed 1,084 focused tests per configuration
with the same binaries. All 14 shared fixtures agreed across
the four lanes. The 1,080-frame objective replay matched HEAD
on both systems. Pure and Mixed quality traces, stacks, energy,
ragdolls and continuation controls matched on Windows.

Local measurements, probe scripts and replay captures are in
`artifacts/impact-060-b079417f/`.

<a id="arena-box-sphere"></a>

#### Cuboid–sphere contacts on 2026-12-23

**Baseline.** Use Gravitas `dad8d791`, FixedMathSharp `64b1aba`
and the other pinned siblings. Repeat the [synchronized objective
and dispersed controls](#arena-impact-variability) on Windows x64
Release with tiering off. The first six-cycle HEAD runs at 128
measured 4.00 and 3.48 ms median impact physics respectively.
One of ten later impacts exceeded 5 ms in each layout.

**Where the time goes.** Time only `FixedOrientedBox.TryGetSphereContact`
inside [cuboid detection](../../../src/Gravitas/CollisionHandling/Detection/3D/CollisionDetection.Cuboid.cs).
On each later objective impact, all 128 physical checks hit the
floor with the center outside just one face. Half the spheres
had a nonidentity rotation. The remaining 32 checks were
trigger hits with centers inside the objective box. Dispersed
play had the same floor work and two trigger hits. Both boxes
were axis aligned. Triggers still need their manifold for
diagnostics and replay.

**Decision.** Keep the calculation in FixedMathSharp. When the
center lies outside one face, its signed clearance is negative
and wins the existing nearest-face selection. Adding the radius
gives exact depth before rounding. Reject negative depth and
accept tangency. The outward axis is parallel to the original
center-to-face displacement. Preserve the radial normalization
for exterior contacts and direct axis rounding for containment.
Edges and corners still use the full distance calculation.

An unrotated box already has exact local coordinates after
clamping. If the sphere rotates about the face normal, its
local support direction is unchanged and the radial displacement
has no rounding residual. Other rotations keep the exact
projection into the sphere frame. Pure 2D uses separate geometry.
No public call, save format, shot schedule or CCD limit changes.

**Profile.** In exploratory runs, sharing the face calculation
alone brought the median floor cost from 341 to 233 µs per
impact. Converting the identity box coordinates directly brought
it to 200 µs. Another process overlapped that intermediate
sample. Retaining cardinal support directly brought it to
107 µs. Use the repeated final pairs below to estimate savings.

| Median µs per objective impact, two launch orders | HEAD | Changed |
| --- | ---: | ---: |
| 128 physical floor contacts | 339 / 332 | 102 / 101 |
| 32 objective trigger contacts | 56 / 54 | 27 / 27 |

Each launch sampled the first impact of each volley after
cycle one, ten ticks in total. In the dispersed control the
128 floor contacts went from 337 to 100 µs. These timers
include probe overhead.

**Uninstrumented arena.** Alternate launch order over six
six-cycle pairs. All six had a lower median impact cost. The
paired saving ranged from 0.158 to 0.376 ms with a median of
0.216 ms. Across 60 later impacts per build, median physics
fell from 3.68 to 3.43 ms and median scenario time from 6.19
to 5.96 ms. The maximum physics step on those impacts rose
from 4.02 to 4.18 ms. Both builds fit the 5 ms allowance.

Single six-cycle controls measured 3.32 to 3.07 ms median
impact physics at 128 dispersed, 1.85 to 1.71 ms at 64 on the
objective and 1.66 to 1.54 ms at 64 dispersed. The planar
objective control at 128 measured 2.25 to 2.28 ms. Its
geometry is unchanged. Work and per-tick bytes matched.

**Sustained load.** With 128 on the objective, run 56 cycles
twice per build in opposite launch orders. The median impact
cost improved in both orders, but p99 rose in both. Across 220
impacts, p99 is the third slowest sample. The slowest frames
differed even between repeats of the same binary.

Repeat both orders to check the tail. Pool all four runs
per build below. Each had 7,168 hits, 3,946 queued
continuations and 2,451,456 queries. After cycle one, physics
allocated zero bytes and the scenario allocated 88 bytes per
run.

| Objective at 128 after cycle one | HEAD | Changed |
| --- | ---: | ---: |
| Median impact physics ms over 440 impacts | 3.78 | 3.53 |
| P95 impact physics ms | 4.09 | 3.87 |
| P99 impact physics ms | 4.41 | 4.46 |
| Impacts over 5 ms physics | 1 | 1 |
| Median impact scenario ms | 6.31 | 6.07 |
| P99 physics ms over all 39,600 ticks | 3.68 | 3.43 |
| Ticks over 16.67 ms scenario | 0 | 0 |

Impact p99 moved from 4.17 to 4.36 ms in the first two pairs
and 4.41 to 4.51 ms in the repeat. The maximum rose from
5.19 to 5.50 ms. HEAD missed on frame 2,724 and the changed
build on 5,244. Neither miss repeated on the same frame.
Taking the median across the four launches at each of the
110 impact positions, all 110 improved. Keep the change for
its lower typical cost. The tail remains unresolved.

A single 56-cycle pair at 128 dispersed measured 3.36 to
3.11 ms median impact physics and 4.04 to 3.72 ms p99 over
110 impacts per build. All 9,900 later ticks met both budgets
on each build.

**Thread cycles.** In two 24-cycle pairs with reversed launch
order, 92 later objective impacts per build measured 13.60 to
12.74 million median physics cycles. Collision distribution
including contacts fell from 4.08 to 3.15 million cycles
(1.14 to 0.88 ms). Body motion including CCD and the separate
continuation queue were each within 0.01 ms of HEAD.

**Correctness.** A disposable comparison against the original
contact routine matched 64,000 cases including 26,277 hits and
466 clamped depths. It checked both anchors including their
exact local terms, normal, depth and clamp flag. Direct axis
rounding would have changed 2,140 exterior normals in the
near-tangent sample. The same cases passed on Windows and
Linux x64 under .NET 10 with both math targets. Four tests
cover a one-raw-unit normal difference, a tiny sphere tilt,
tangency across the scalar range and the radial edge boundary.

Windows x64 passed 7,722 / 7,700 FixedMathSharp core tests,
49 bridge tests in each configuration and 10,007 / 9,868
Gravitas tests (Release / ReleaseLean). Both full coverage
gates passed in both repositories. Linux x64 under WSL passed
276 focused math tests per configuration and 1,229 / 1,228
physics tests. All 14 shared fixtures agreed across the four
lanes. The 1,080-frame objective replay matched across both
builds and systems. Windows quality traces matched HEAD.

Local logs and disposable probes are in
`artifacts/cuboid-060-dad8d791/`. Land the FixedMathSharp
change first, then update the Gravitas build-and-test pin.
