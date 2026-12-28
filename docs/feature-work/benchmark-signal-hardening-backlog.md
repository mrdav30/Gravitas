# Benchmark Signal Hardening Backlog

Track measured performance, allocation, scaling, and benchmark-evidence concerns
outside active feature plans. Report correctness defects in the
[issue tracker](issue-tracker.md).

## Intake Rules

- Assign the next permanent `GRV-Benchmark-NNN` ID. The next ID is
  `GRV-Benchmark-062`. Keep IDs and anchors through promotion and closure.
- Require a benchmark, profiler trace, allocation guard, or repeated validation
  run. Record the revision, profile, command, affected workload, measurements,
  impact, and smallest experiment that could change the decision.
- Use **Active Signals** for investigations committed to the work queue
  or assigned to a specific plan phase. Link the owning phase when applicable.
  Use **Experimental Signals** when further work depends on evidence of
  gameplay impact or another stated condition. Record what would justify
  promotion. A plan reference alone does not change the classification.
- Order active work by impact on representative workloads. Promote
  cross-subsystem work to a dated plan once the runtime phase and scope are
  reproducible.
- Close after verification or a documented decision. Keep the outcome, evidence
  link, and reopening condition. Preserve unique evidence in tracked records.

## Active Signals

<a id="grv-benchmark-060"></a>

#### GRV-Benchmark-060 — 128-player arena exceeds 60 Hz budgets

**2026-12-22 · Active · [Phase 6](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-6).**
With the `f74c9f5c` runtime, Windows x64 Release and tiering off, run
[`arena-3d` and `arena-2d`](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
at 64 and 128, dispersed and objective. Repeat in reverse. All 64-player
cases stayed under 5 ms physics and 16.67 ms scenario.

- With 64 simultaneous projectiles at 128 players, all eight spatial
  impact ticks exceeded 5 ms. The objective peaked at 10.93 and 7.25 ms
  physics, 20.11 and 15.74 ms scenario. Dispersed peaks were 6.62 and
  6.04 ms physics. Compare shot processing and receiver continuation
  against matched strafing without shots. Separate the first and
  reused waves. Keep all victims, recoil and CCD limits checked.
- Planar objective physics peaked at 3.45 and 2.65 ms. The scenario
  missed five ticks forward and one in reverse. Five of those six
  misses were outside impact. The longest recovery took two ticks.
  At full strength, rear-cover probes alone took 8.89 ms median on
  the profiled return. Sensing took 2.17 ms versus 0.58 dispersed.
  Spatial sensing rose from 1.00 to 5.68 ms with the same increase
  from 128 to 660 peak results.

**2026-12-22 · [Planar support](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-support-cost).**
On `9f3bf8ec` with the same profile, sweeping four edges per rail
accounted for 8.84 of 10.12 ms of support at 128 on the objective.
Reusing the perpendicular box-face calculation with a per-part
travel check brought support to 0.16 ms. The uninstrumented return
median fell from 13.18 / 13.07 to 3.16 / 3.14 ms. Both planar
layouts at 64 and 128 fit both budgets in both paired launches
with zero second-round allocation. A loaded objective run later
missed three scenario ticks. A fresh repeat cleared both budgets.
Touching and oblique approaches still use general geometry.

**Still active.** The spatial impact and sensing costs remain.
One 64-player spatial objective control also reached 5.17 ms
physics on the original runtime. See the 64- and 128-player
[longer runs](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).
Use the [arena controls](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-follow-ups)
to separate the cost of simultaneous impacts from sensor density
and check receiver continuation and hit ownership.

**2026-12-23 · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** In two 56-cycle launches on
`ce0ed519`, all 220 spatial impacts after cycle one exceeded 5 ms
at 128 in each layout. The objective missed the full tick on
192 of those impacts versus zero dispersed. The slowest objective
impact on reuse reached 76.92 ms in the reverse launch. At 64,
no reused impact in either layout exceeded the full interval.
At 128 on the planar objective, return p99 stayed below 6 ms
scenario but each launch still had one later scenario miss.
The [Phase 8 comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-arena-cost)
checks both the firing schedule and the number of visible opponents.

The only later arena allocation was 88 bytes on the fourth spatial
objective cycle at 128. Both runs charged it to firing at frame 563.
A five-cycle probe located it in `LSCollider.InitialPartition` during
registration. Dispersed firing had no such charge. Recheck after
changes to partition capacity. Keep this separate from impact time.

**2026-12-23 · [Phase 8](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-arena-cost).**
With the `d65d8fa6` runtime and six-cycle controls on Windows x64
Release, both 128-player layouts exceeded 5 ms physics on every
synchronized impact after cycle one. At the objective, building
accurate sphere surface points and normals accounted for about
4 ms per return tick. Direct sphere anchors cut the full sensor
median from 5.56 / 5.48 to 1.72 / 1.72 ms at 660 visible hits.
The synchronized impact scenario fell from 15.15 / 14.97 to
10.54 / 10.61 ms in the paired runs. Replay frames, ordered
results and warm allocations matched within each schedule.

Across two 56-cycle runs with the change, none of the 220 later
synchronized objective impacts missed the full interval. All still
exceeded 5 ms physics. Opening impacts took 95.88 / 98.36 ms
scenario. Keep first-use costs under [061](#grv-benchmark-061).

**Schedule control.** At 128 on the objective, median physics was
2.50 / 2.52 ms without shots and 7.06 / 7.19 ms with 64 shots
hitting together. Four waves delayed the last shots by 50 ms.
Over 56 cycles the four-wave peaks on reuse reached 6.89 / 5.78 ms
physics. Ten of 880 later impact ticks exceeded 5 ms. The first
launch also missed three full ticks during return. Recheck the
cluster at frames 6,530–6,533 before drawing conclusions about tails.

**2026-12-23 · [Spatial projectile CCD](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-projectile-ccd).**
With 64 hits on one tick, candidate sorting cost 0.75 ms on
`d3b24ce9` and 0.19 ms with the in-place sort and one lookup
refresh. Exact axis-aligned cuboid sweeps and exterior surface
points brought receiver continuation from 1.49 to 0.82 ms.
These measurements cover frame 84 at 128 on the objective.

**CCD results.** At 128 dispersed, the six-cycle impact median
fell from 6.13 to 4.88 / 4.89 ms, but 7 of 20 later impacts exceeded
5 ms physics. At the objective, all 20 still exceeded the budget.
Over two 56-cycle launches, median physics at objective impact
fell from 7.61 / 7.65 to 6.32 / 6.33 ms. All 220 impacts after
cycle one exceeded 5 ms on each build. Each build missed one full
impact tick. Across all later ticks the misses rose from 0 / 4
to 4 / 9 at different frames. Recheck those tails with scheduling
and query measurements before attributing them to a runtime change.

**2026-12-23 · [Discrete collisions](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-discrete-collisions).**
On objective frame 264 at 128, rejecting disjoint candidates without
an existing pair before filtering reduced eligibility checks from
33,732 to 2,712. All 224 deferred updates kept their order. Two
56-cycle runs on `0452913a` took 6.29 / 6.48 ms median impact physics
versus 6.01 / 6.05 ms after the change. All 220 later impacts still
exceeded 5 ms. Full tick misses on impact fell from two to zero,
but both builds missed eight full ticks across all later stages.
The dispersed comparison changed direction over longer runs.

**2026-12-23 · [Repeated dynamic visits](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-repeated-visits).**
At 128 players on the objective, a pass-local check reduced
dynamic visits from 29,736 to 7,776 on frames 204 and 264. Both
builds considered the same 6,240 dynamic pairs and kept all 224
deferred updates in order. Over six cycles, median impact physics
fell from 6.01 / 6.00 ms on `2a9a1db3` to 5.20 / 5.13 ms.
Seventeen of 20 later impacts still exceeded 5 ms. Across two
56-cycle comparisons the median fell from 6.08 / 6.74 to
5.29 / 5.67 ms. All 220 later impacts still exceeded 5 ms on
each build. With the change every later impact finished within
16.67 ms scenario. The dispersed and melee timings varied by run.

**2026-12-23 · [Spatial preparation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-partition-preparation).**
On `ff56bd71`, 32,512 of 32,768 refreshes kept the same ordered
coverage during two cycles at the 128-player objective. Each
synchronized impact on frames 204 and 264 recalculated mass
properties for 128 translating bodies. Reuse removed those
calculations. The coverage check preserved all 768 entries and
768 departures while avoiding a second sorted ID lookup per voxel.
Across two 56-cycle comparisons, median impact physics fell
from 5.19 / 5.26 to 4.72 / 4.80 ms. Misses above 5 ms dropped
from 214 to 40 of 220 later impacts. All fit the 16.67 ms
scenario budget. Six other ticks missed it after the change
versus four on HEAD. First fire cost an extra 512 scenario
bytes at 128. Later physics allocations stayed at zero.

**2026-12-23 · [Receiver continuation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-receiver-continuation).**
On `3fc946a6`, moving from four to five queued receivers at
the default limit preserved all 64 hits but cost one receiver
the rest of its movement. Its recoil velocity survived. Only
the service reported the limit. At 64 queued, 60 lost travel.
Both dimensions reproduced this result. The arena limit of 64
preserved all movement in both orders.

With the same runtime, two 56-cycle runs still exceeded 5 ms
on 97 / 64 of 110 later impacts. Two impacts missed the full
tick in the first run and none in the second. The earlier
lower miss counts varied even with matching simulation work.

Across two spatial profiles with 64 queued, queue overhead took
about 0.015–0.017 ms. Receiver motion took 0.75–0.78 ms.

**2026-12-23 · [Spatial static searches](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-static-searches).**
On `5181fafc`, run `sustain measure arena-3d 128 objective`
with the same profile. Both receiver sweeps found the floor,
but only the first blocked travel. Removing redundant traversal
checks and reusing checked motion within each sweep brought
median search and selection for all 64 receivers from
0.480 / 0.498 to 0.381 / 0.434 ms per impact. Both sweeps
still run. Across seven alternating six-cycle pairs, median
impact physics fell from 4.63 to 4.49 ms. Each build exceeded
5 ms on four of 70 later impacts.

The 56-cycle runs matched work and terminal state. In the first set,
67 of 110 later impacts exceeded 5 ms on HEAD and 66 / 57
afterward. Full scenario misses on those impacts rose from
zero to two / three. Two additional HEAD runs overlapped other
jobs and also missed three impacts each. A quieter repeat
measured 4.72 to 4.45 ms and 21 to 10 physics misses out of
110. Both builds missed one full tick outside impact.

**2026-12-23 · [Projectile dynamic searches](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-dynamic-searches).**
On `85883613`, repeat `sustain measure arena-3d 128 objective`
with the same profile. The 64 impacts appended two changed
bounds each and sorted 4,160 entries in total. Inserting the
new pair into the ordered range brought that work from
0.180 / 0.160 to 0.049 / 0.041 ms. With direct sphere hit
construction, both projectile searches together went from
0.799 / 0.794 to 0.757 / 0.649 ms per impact.

Across six alternating pairs the median change in impact
physics was −0.14 ms. The two 56-cycle comparisons measured
4.68 / 4.73 ms on HEAD and 4.46 / 4.52 ms afterward.
The 5 ms allowance was exceeded on 50 versus 37 of 220 later
impacts. All work and per-tick allocations matched.

**2026-12-23 · [Wide sphere intervals](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-wide-sphere).**
The scaled discriminants for 64 simultaneous sphere hits
all fit 195 bits. Reuse FixedMathSharp’s smaller exact root
through 319 bits and divide both crossing numerators by the
original coefficient. Median time from discriminant through
rounding fell from 272–278 to 103–108 µs per impact tick.
The 1,080-frame replay agreed on Windows and Linux x64.

Five of six short pairs improved. Two 12-cycle checks also
measured about 5% fewer simulation-thread cycles at the median
on impact. Across two 56-cycle runs per build, median impact
physics went from 4.71 to 4.67 ms, but p99 rose from 6.44 to
7.47 ms. Physics exceeded 5 ms on 71 versus 73 of 220 later
impacts. All later scenario ticks fit 16.67 ms. Work and
per-tick bytes matched.

**2026-12-23 · [Impact variability](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-impact-variability).**
At `b079417f` with FixedMathSharp `64b1aba`, identical ticks
could cross 5 ms as several phases slowed together under
concurrent load. The largest wall-time spikes far exceeded
the increase in thread cycles. Reuse world inertia during
translation and skip gyroscopic correction at zero angular
velocity. All six short pairs improved with synchronized fire.
Across two 56-cycle runs per build, median impact physics
fell from 4.04 to 3.84 ms and p99 from 5.04 to 4.76 ms.
Three of 220 later impacts exceeded 5 ms on HEAD and none
with the change. All 19,800 later scenario ticks fit 16.67 ms
with the change. Work and per-tick bytes matched.

**2026-12-23 · [Cuboid–sphere contacts](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-box-sphere).**
On `dad8d791` with FixedMathSharp `64b1aba`, 128 floor
contacts and 32 triggers accounted for all 160 checks. Sharing
signed face clearance and retaining exact cardinal support
reduced floor time from 332–339 to 101–102 µs per impact.
All six short pairs improved under synchronized fire.
Across four 56-cycle objective runs per build, median physics
fell from 3.78 to 3.53 ms per impact. Impact p99 rose from
4.41 to 4.46 ms. Both builds exceeded 5 ms once in 440 impacts,
on different frames. All 39,600 later scenario ticks per build
fit 16.67 ms. Work, allocations and replay matched.

**2026-12-23 · [Pinned check](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#first-gameplay-action).**
Gravitas `669a7ab9` pins FixedMathSharp `7aa5c59`.
Both layouts ran with synchronized fire. Keep
[first use](#grv-benchmark-061) separate. Resume warm tuning
on a repeatable miss with an identified phase. Keep
[transient ownership](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-follow-ups)
and the choice of separate queue and per-body limits distinct.

<a id="grv-benchmark-059"></a>

#### GRV-Benchmark-059 — Projectile impacts exceed the 32 Hz physics budget

**2026-12-22 · [Projectile volleys](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-5).**
Use the [volley runner](../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz)
on `5a3b97ae` with the new benchmark driver, pinned develop sources,
Windows x64 Release, i7-9700K, tiering off. Keep 256 moving units and
the range in both runs. Compare `volley-2d control` with
`volley-2d 128 sync continuous` and `volley-2d 128 spread continuous`,
then repeat in 3D and reverse order. Count first use and reuse separately.

Synchronized impacts exceeded 10 ms in both dimensions even after
reuse. At 128 with continuous detection the planar impacts took
27.44–31.52 ms across the two launches. A separate spatial repeat took
15.78 and 15.82 ms. Four groups of 32 reduced peaks but missed in the
reverse run. At 512 even spreading fire missed with either CCD policy.
At 1,024 sync, 3D allocated 38.82 MB in the first firing window and
zero on reuse in the first run. Reused impact alone still took 72.28 ms.
Discrete tunneled at 128 and fails this workload's quality gate.

**2026-12-22 · [Planar circle reuse](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-circle-sweeps).**
Against `bfedd23e`, reusing exact static hits removed all 96 repeated
circle sweeps per synchronized 128-shot impact. Median physics fell
from 28.52 to 19.04 ms. Spread peaks were 6.28 and 6.12 ms. With 512
shots, even four groups missed on every impact. Traces, work counts
and allocations matched frame by frame.

**2026-12-22 · [Planar static collection](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-static-collection).**
Against `2d3f3654`, the exact convex sweep consumed about 95% of
static collection time. Computing perpendicular box-face hits directly
reduced synchronized impact medians from 19.17 to 7.44 ms at 128 and
79.65 to 31.79 ms at 512. Four groups of 128 peaked at 8.59 and
8.17 ms. The first 128 sync trial reached 11.41 ms on reuse. Only
face-interior crossings with an exact axial length qualified in this
pass. Oblique segments still used the general solver.
The [Phase 6 control](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-6)
at `f74c9f5c` took 11.82 ms on reuse and 7.78 ms on repeat. Include
the 128-shot burst in the sustained check. The [060](#grv-benchmark-060)
control on `9f3bf8ec` again reached 10.89 ms on reuse.

**Still active in [Phase 8](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-8).**

Five of eight synchronized impacts at 512 exceeded the 31.25 ms step.
Static collection averaged 1.20 ms there, down from 49.01 ms.
Searching moving targets still averaged 16.95 ms with 128 oblique
sweeps. The [relative sweep comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-relative-sweeps)
below follows up on that cost.
Trace the 872 physics bytes on planar reuse at 128 sync against 152
without fire. The spatial formation control also showed a 1,864-byte
first-use variation on HEAD at frame 26.
Check it alongside [056](#grv-benchmark-056).
Profile spatial registration and flight separately if the host needs
larger bursts. Recheck the spread boundary over sustained play.

**2026-12-23 · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** With `sustain measure volley-2d`
on `ce0ed519`, the opening impact took 403.50 / 388.42 ms physics
in fresh processes with tiering off. Separate [cold entry](#grv-benchmark-061)
from the next 249 impacts. Those peaked at 11.23 / 9.34 ms and
allocated zero bytes on impact. In both launches, scenario work
after cycle one allocated 3,832 bytes including 3,424 in physics.
The last charge was at frame 615. Include formation movement when
isolating these charges from shot registration.

**2026-12-24 ·
[Moving targets](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-relative-sweeps).**
Against `c4989ab1`, solving oblique circle hits inside a box face removed all 32
general polygon sweeps per synchronized planar impact at 128 shots. With tiering
off and a 31-frame rehearsal, physics p99 across 250 impacts fell from 15.40 to
6.34 ms. Work, ordering, allocations and terminal state matched. Keep 059
active. At 512, first and reused impacts still took 16.23 and 16.91 ms. Profile
those frames by phase with the same targets, thin plate and rear box, misses and
hit order. At 1,024, physics on the firing tick also exceeded 10 ms. Keep
[cold start](#grv-benchmark-061) and host reserve separate.

**2026-12-24 ·
[512-shot impacts](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-burst-impact).**
Across eight synchronized planar impacts per build, median physics fell from
18.13 ms on `888a48c5` to 12.76 ms with direct circle–box face contacts and
11.84 ms after also skipping exact normal solves at zero speed without bounce.
The same 384 hits and 128 misses still exceeded 10 ms every time. First impact
allocated 1,038,736 physics bytes and reuse zero, unchanged. At 128, warmed
impact p99 fell from 6.15 to 4.20 ms over 250 cycles. Keep 059 active. A
disposable probe skipped the search for rotating targets and still missed on six
of eight 512-shot impacts. Test a safe way to avoid duplicate searches,
including targets that start turning mid-step. At 1,024, one paired run brought
impacts under 31.25 ms. Firing, flight and impact each still cost over 10 ms.
Flight alone took 16.58–17.58 ms per frame. Host reserve remains unassessed.

**2026-12-24 ·
[Planar candidate reuse](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-candidate-reuse).**
Against `9e9c4193`, rechecking the same candidates halved tree traversals while
preserving both rotation and translation decisions. Across eight synchronized
impacts per size, median physics fell from 11.58 to 9.42 ms at 512 and 29.30 to
23.35 ms at 1,024. Two and eight impacts respectively still exceeded 10 ms.
Work, allocations and replay matched. Over 750 128-shot impacts, pooled p99 rose
from 4.64 to 5.82 ms despite lower median time and lower thread cycles in a
separate probe. Retest that tail. Keep 059 active and profile node visits per
remaining search as the burst doubles.

**2026-12-24 ·
[Planar tree scaling](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-tree-scaling).**
Compared with `fed23c12`, grouping frame-start paths cut first-impact node
visits at 1,024 from 621,044 to 72,012 plus 22,496 individual checks. Both
returned 3,072 paths. Median synchronized impact fell from 8.94 to 7.22 ms at
512 and 20.23 to 15.07 ms at 1,024. All eight larger impacts exceeded 10 ms.
Firing and flight cleared that budget at both sizes. First firing allocated
less, and warm allocations, work and replay matched. The 128-shot impact p99
fell from 2.79 to 2.63 ms. A separate thread-cycle sample had a higher p99. Keep
059 active and isolate island wake-up during synchronized impacts.

**2026-12-24 ·
[Island wake-up](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#island-wake).**
Against `f5f47854`, the 1,024-shot planar impact kept 768 independent islands.
Grouping nodes reduced the measured wake pass from 1.02 to 0.07 ms. Median
whole-impact work fell from 70.56 to 65.60 million thread cycles in a separate
comparison. Elapsed times disagreed under load. At 1,024 the median went from
25.43 to 22.75 ms, then 29.70 to 32.42 ms pinned to one CPU. All impacts missed
10 ms at that size. Work, physics allocations and replay matched. Keep 059
active. Repeat on an idle host and profile the single-contact solve at 512 and
1,024.

**2026-12-24 ·
[Single-contact response](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#single-contact-response).**
Against `7d992207`, all 768 planar contacts at 1,024 shots already had zero
normal speed after CCD. Proving that before building exact levers cut the
measured solve from 3.41 to 1.43 ms. Across 12 impacts per build and size,
median physics fell from 7.92 to 6.99 ms at 512 and from 16.15 to 14.81 ms at
1,024. All 12 larger impacts still missed 10 ms. Sustained 128-shot impact p99
fell from 3.66 to 3.48 ms. Work, allocations and replay matched. Keep 059 active
and split the remaining 0.85 ms of incoming capture at 1,024 into warm-start
retention, motion and lever costs.

**2026-12-24 ·
[Contact offsets](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#contact-capture).**
Against `d1b6cea6`, all 1,536 contact offsets at 1,024 shots qualified for exact
subtraction at a shared origin in FixedMathSharp. Measured capture fell from
0.95 to 0.23 ms. Median impact physics fell from 6.47 to 5.88 ms at 512 shots
and 12.48 to 11.98 ms at 1,024. All 12 larger impacts still exceeded 10 ms.
Pinned repeats also slowed in flight and the spatial control, where the changed
operation never ran. Treat the whole-step gain as uncertain. Work, allocations
and replay matched. Keep 059 active. Update the dependency pin after the math
change lands and separate the remaining impact cost from flight, including
partition and pair work.

**2026-12-24 ·
[Impact tick](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#impact-tick).**
On `6c64edd9` with the FixedMathSharp update, each 1,024-shot impact
recalculated unchanged mass properties 1,760 times. Skip that work during pose
updates and capture translation-only roots directly. Median impact work fell
from 48.80 to 38.87 million thread cycles at 1,024 shots and 24.83 to 19.09
million at 512. Work counts, allocations and replay matched. After concurrent
tests ended, median impact fell from 11.63 to 9.38 ms at 1,024. Every first
impact still missed 10 ms and all four repeats passed. Of 2,125,576 first-impact
bytes, pair creation and registration used 1,301,856 and static sweep result
writes used 706,560. [206](issue-tracker.md#grv-issue-206) is fixed locally.

**2026-12-24 ·
[First-impact storage](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#first-impact-storage).**
Against `6f527da2`, preparing all three resources spent 1,971,480 B before
impact. Sharing short-lived planar sweep results instead removed 705,640 B at
1,024 shots and kept repeat impacts allocation-free. Median first impact fell
from 10.36 to 9.66 ms, with 8 → 2 of 10 over budget. At 512 shots a collection
moved from warmup to spawn. The sustained 128-shot sample had one 23.49 ms
impact. A separate pinned control had 5 → 0 impact misses in 1,000 per
build. Tail timing remains uncertain. The next probe split local collider
registration from global pair table growth.

**2026-12-24 ·
[Compact pair storage](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#compact-pair-storage).**
Against `30d456ba`, the 1,024-shot first impact fell from 1,419,936 to
1,159,584 B. Local registration saved 260,352 B. Global table growth stayed
at 65,376 B. At 512 shots the impact fell from 686,376 to 536,616 B.
Spawn and repeat allocations held. Spatial melee saved 40,152 B on approach
but spent 2,232 B more on the first impact as tables grew. Later impacts
remained allocation-free.

On 2026-12-25, isolated registration fell from 0.0708 to 0.0529 ms at 512
shots and from 0.1707 to 0.1545 ms at 1,024. In six fresh pairs after other
tests finished, median first impact rose from 5.67 to 7.18 ms at 512 and
11.81 to 12.90 ms at 1,024. Additional controls changed collection timing
and narrowed the differences. In eight 64-cycle worlds per build at 512
shots, first-impact medians were 4.77 → 5.49 ms. Across all 512 impacts
per build, misses fell from three to one and later impacts allocated zero.

**2026-12-25 ·
[Planar pair construction and manifold reuse](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-pair-construction).**
Against `2b5e7f4d`, each new planar pair uses 880 B instead of 944 B.
At 1,024 shots, storing only planar impulses saved 49,152 B across 768
pairs. The first impact fell from 1,159,584 to 1,110,432 B. At 512 shots
it fell from 536,616 to 512,040 B. Both points stay inline. Resetting
counts and writing the first point directly reduced isolated update work
without adding a second-point allocation. Repeat impacts allocated zero.

In ten fresh pairs after competing tests finished, median first impact
at 1,024 took 9.819 → 9.445 ms, with 4 → 3 over 10 ms. The six-frame
scenario median rose from 35.78 to 36.20 ms. At 512, the first impact
improved in five of ten pairs. In eight sustained 512-shot worlds per
build, first impacts took 4.33 → 4.23 ms and repeats 4.35 → 4.23 ms
at the median.

**2026-12-25 ·
[Rotational preflight and ordered planar paths](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-ordered-ranges).**
Against `ce145a59`, the 1,024-shot repeat still made 1,024 spatial
lookups shared by the rotation and translation checks. Traversing
ordered ranges brought the frame-start index from 0.770 to 0.301 ms
and the full rotation check from 1.365 to 0.850 ms in four instrumented
pairs. Spawn saved 17,040 B. Repeat impacts remained allocation-free.

In 48 worlds per build on CPU 4 with collection after warmup, median
repeat work fell from 29.92 to 27.46 million thread cycles. Misses
fell from five to one. Across 504 sustained 512-shot repeats, median
time fell from 4.17 to 3.91 ms with little change in p99.

After competing tests finished, ten fresh pairs at 1,024 gave median
first impacts of 9.17 → 8.69 ms and repeats of 8.54 → 7.88 ms.
Three of 20 impacts missed 10 ms on HEAD and none did with the change.
An earlier series during other test activity missed seven of ten repeats
on both builds. At 128, the quieter 48,000-tick sample stayed in budget
but impact p99 rose from 1.66 to 1.75 ms. Keep 059 active. Investigate
moving-box proxy admission separately from exact shape sweeps.

**2026-12-25 ·
[Moving-box proxy admission](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#moving-box-admission).**
Against `e5ee1d05` with FixedMathSharp `41afd2ca`, skip solving proxy
distances only when the exact shape sweep supplies the hit. At the
repeat impact the proxy cost fell from 0.620 to 0.062 ms for 256
planar checks and from 0.321 to 0.051 ms for 128 spatial checks.
Exact sweep counts and physics allocations matched.

On CPU 4 the 1,024-shot planar repeat fell from 33.47 to 28.79
million median thread cycles. Two of 48 repeats missed 10 ms, down
from 20. Fresh process results varied by series. Under default
scheduling, sustained 512-shot impact misses rose from two to eight
of 256 during other activity. In a quieter comparison, the 252 repeat
impacts fell from 4.05 to 3.64 ms at the median and both builds met
both budgets throughout 16,384 ticks. All 36 spatial repeats exceeded
10 ms per build on CPU 4.
Keep 059 active. The [planar sweep fix](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-relative-endpoint)
exposed a separate [spatial mismatch](issue-tracker.md#grv-issue-208).
The [spatial sweep correction](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-relative-endpoint)
preserves the full relative path.

**2026-12-25 ·
[Spatial volley distribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-volley-distribution).**
At 512 synchronized shots, one earlier voxel can certify coverage for
all three roles. Shared layer exclusions can rule out a group of dynamic
pairs. Against `81127d66`, impact visits fell from 144,944 to 31,328.
Both builds ran 640 deferred updates and allocated zero on repeat
impact. Distribution took 5.41 → 2.48 ms in the repeat profile.
Across six alternating pairs the median 512-shot repeat fell from
19.19 to 14.88 ms. At 1,024 it fell from 36.42 to 29.64 ms over four
pairs. Every synchronized impact at both sizes still missed 10 ms.
Keep 059 active.

**2026-12-26 ·
[Spatial box sweeps](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-box-sweeps).**
All 640 cuboid tests in the 512-shot impact qualified for exact face
entry. FixedMathSharp reduced the profiled repeat cost from 1.43 to
0.15 ms. Gravitas skipped 11,776 bounds misses before constructing
hit data. Against `b933784d` and FixedMathSharp `b2cf420`, median
repeat physics time fell from 16.31 to 15.19 ms at 512 shots and
30.65 to 27.39 ms at 1,024. Every impact still missed 10 ms.

**2026-12-26 ·
[Spatial first launch](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-first-launch).**
Sharing temporary query and contact storage reduced first-launch
allocation at 1,024 shots from 35.44 to 10.34 MB against `c48eba06`.
In six alternating pairs with light background load, median launch
fell from 48.08 to 27.98 ms. All six now fit 31.25 ms. Three of six
still missed under higher load. A collection shifted within launch.
The physics portion rose from 14.57 to 16.23 ms in the lighter series.
Reuse allocated zero. First and repeat impacts still exceeded 10 ms
at 512 and 1,024.

**2026-12-26 ·
[Spatial partition refresh](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-partition-refresh).**
GridForge now scans each candidate range once without redundant voxel
hashing. Gravitas skips set construction when one coverage list occurs
in order within the other. Against `b1ed9367` and its pins, median
1,024-shot launch fell from 29.42 to 26.98 ms. Repeat impact physics
fell from 25.19 to 24.05 ms. At 512, sustained repeat impact went from
12.38 to 11.42 ms. All 32 impacts still missed 10 ms. Keep 059 active.

**2026-12-26 ·
[Spatial flight and impact](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-flight-impact).**
Against `6f1374de` with its pins, 512-shot flight and impact took the same time
to refresh partitions. Preparing and restoring moving boxes dominated the extra
relative sweep work. FixedMathSharp now avoids unnecessary projections. Gravitas
skips repeated voxel lists, redundant awake updates and proven zero normal
impulse deltas. In four pairs of 16 cycles, median repeat flight fell from 7.20
to 6.79 ms and repeat impact from 10.77 to 9.37 ms. Impact misses fell from 64
to 4 of 64. Repeat impact p95 still reached 10.02 ms. At 1,024 shots, short-run
repeat impact took 21.50 → 17.76 ms. Keep 059 active. The
[redirected path fix](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#redirected-ccd-paths)
preserves the straight-stop allocation baseline. In eight pairs of 64 cycles,
pinned repeat impact took 9.35 → 9.36 ms and p95 took 10.05 → 10.29 ms. Budget
misses varied with order and scheduling. Keep the
[callback comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#callback-ccd-paths)
as a control. Against `2f13e0c9`, all per-frame allocations matched. Both builds
missed the physics budget on nearly every sustained spatial impact (63 → 64 of
64). For the
[ground callback fix](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#ground-callback-ccd-paths)
against `80fc857f`, impact misses were 25 → 26 of 64 with identical work and
allocations.

**2026-12-26 ·
[Spatial distribution and response](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-spatial-distribution).**
Against `3ea07081`, 512-shot impact pair lookups fell from 31,328 to 1,644 with
all 640 deferred updates preserved. In four pairs of 32 cycles on CPU 4, repeat
impact fell from 10.27 to 9.54 ms and 36.79 to 34.22 million thread cycles.
Including first impacts, 94 → 29 of 128 exceeded 10 ms. Repeat p95 still reached
11.32 ms and the unpinned short runs split on first impact. At 1,024, repeat
impact took 19.51 → 17.88 ms. Keep 059 active and compare thread cycles by phase
for slow and typical 512-shot impacts.

**2026-12-26 ·
[Spatial impact variability](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-impact-variation).**
Against `f94ac10b`, median spatial repeat impact at 512 shots fell from 8.82 to
8.03 ms and p95 from 10.14 to 9.00 ms across eight pairs of 32 cycles on CPU 4.
Median thread cycles fell from 31.69 to 28.79 million. Including first impacts,
17 → 2 of 256 exceeded 10 ms. Repeat volleys allocated zero bytes. The preceding
trial saw 30 → 12 misses and one 21.83 ms impact. Capture scheduling if those
stalls recur. Keep 059 active. At 1,024 shots, separate registration from step
preparation at launch.

**2026-12-26 ·
[Spatial launch preparation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-launch-preparation).**
Against `530238a0`, ten alternating pairs at 1,024 shots gave median first
launch of 24.73 → 21.69 ms and reuse of 17.34 → 14.65 ms. Physics still exceeded
10 ms on all ten first launches and eight repeats. First impact stayed near 18.4
ms. Keep ordinary coordinate growth. Pre-sizing saved 352,256 B but increased
the command collection pause. Across four pairs of 32 cycles at 512 shots,
repeat launch took 9.26 → 7.85 ms and 10 of 128 changed impacts exceeded 10 ms.
Keep 059 active. Separate static sweep traversal from voxel refresh in flight
and capture scheduling for the remaining stalls.

**2026-12-26 ·
[Spatial motion and voxel refresh](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-motion-refresh).**
Against `8c2974f7`, combined launch and flight physics at 1,024 shots fell from
265.31 to 245.63 million thread cycles in six pinned pairs. Stock flight
improved in nine of twelve pairs. Launch timing split evenly and 69 of 72
changed launch and flight ticks still exceeded 10 ms. Across eight pinned pairs
of 32 cycles at 512 shots, launch and flight misses fell from 122 to 58. Five
pinned changed ticks exceeded the full frame budget against none on HEAD. Across
twelve unpinned pairs the median repeat flight fell from 6.16 to 6.03 ms, with
one full frame overrun on HEAD and two after the change. Keep 059 active. Check
projected circle membership updates during voxel refresh and capture scheduler
activity for long stalls.

**2026-12-27 ·
[Projected circle membership](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#projected-membership-refresh).**
Against `664af58c`, a 12-voxel add and remove fell from 0.545 to 0.406 µs.
Moving 200 spheres, stepping and querying took 573.70 → 558.65 µs with zero warm
allocation. Across sixteen 1,024-shot pairs, median scenario time for the ten
launch-through-retirement ticks fell from 140.53 to 137.84 ms. CPU 4 total
cycles were nearly flat. The two four-pair 512-shot sets gave 20 → 26 and 155 →
111 physics misses. Repeat flight across both sets took 6.29 → 6.14 ms. Melee
was slower in eight of nine stock pairs. A separate twelve-pair comparison gave
775.09 → 778.69 million cycles. Keep 059 active. Break down voxel lookup and
removal costs during flight and retirement, retaining the melee control.

**2026-12-27 ·
[Voxel departures](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-voxel-departures).**
Against `c49164a3`, a single grid slot lookup, sorted removal from either end
and a different bucket hash for awake IDs reduced the two 1,024-shot retirement
commands from 27.50 to 24.70 million cycles in eight paired runs. All ten
launch-through-retirement ticks went from 437.93 to 428.80 million cycles. Stock
time was 122.11 → 121.63 ms. Four 32-cycle pairs at 512 shots gave 13 → 15
physics misses, no full tick misses and zero repeat volley allocations. Melee
took 718.04 → 720.15 million cycles across ten pairs. Keep 059 active. Compare
body motion and continuous collision work on the 512-shot flight and impact
ticks, retaining melee and expansion controls.

**2026-12-27 ·
[Flight and impact](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-ccd-lookup).**
Against `e7863738`, updating the spatial CCD lookup only when an existing body
changes or leaves cut slot repairs from 8,384 to 256 across both 512-shot
impacts and retirements. Repeat impact took 8.28 → 8.11 ms in eight pairs, lower
in seven. Across four sustained pairs, repeat impact took 8.18 → 8.05 ms.
Impacts exceeded 10 ms twice on HEAD and once with the change. Each build
exceeded 31.25 ms once outside the volley. At 1,024 shots, repeat impact was
slower in all four initial pairs, faster in six of eight more stock pairs and
split evenly by thread cycles. Every 1,024-shot impact exceeded 10 ms. Keep 059
active. Separate voxel collection and candidate filtering in the static sweep
path, retaining the expansion and melee controls.

**2026-12-27 ·
[Spatial static sweeps](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-static-sweep-collection).**
Against `3b0544e8`, separating role-list checks, candidate filtering and hit
construction kept all sweep work counts intact. Across eight stock pairs at 512
shots, four flight steps took 20.88 → 19.96 ms of physics and both impacts took
16.51 → 15.67 ms. Sustained repeat impact took 8.02 → 7.62 ms with two → zero
impact misses. At 1,024 shots the ten ticks including commands took 115.63 →
106.39 ms. In all four stock pairs, first launch and both impacts still exceeded
10 ms. Keep 059 active. Reprofile the full impact step at both sizes before
choosing between CCD, partition refresh and discrete collision work.

**2026-12-27 ·
[Spatial impact profile](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-impact-profile).**
Against `4c7b67fb`, body motion took 43% of repeat impact at 1,024 shots. Wider
shot patterns added 128 moving-box checks against neighboring columns. Passing
the 240-byte contact by read-only reference reduced solver cycles by about 8% in
repeat impacts at both sizes. Short stock and pinned tick comparisons disagreed.
Sustained repeat physics took 7.66 → 7.73 ms at 512 and 14.60 → 14.54 ms at
1,024. Every 1,024-shot repeat impact exceeded 10 ms. Keep 059 active. Separate
lane density from shot count and preserve replay-visible hit counts.

**2026-12-27 ·
[Volley density](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-density).**
At 1,024 shots, doubling columns removed 128 moving-target tests but added 32
kinematic boxes and barely changed physics cycles. Keep the firing pattern.
Reuse cuboid area at unchanged extents, simplify unit-scale box sizing and use
exact scalar ratios when the offset and its absolute components fit. Against
`798c3cf7`, median repeat impact physics fell from 7.13 to 6.96 ms at 512 shots
and 13.59 to 13.17 ms at 1,024. Repeat impacts allocated zero bytes. All 152
reference repeats per build at 1,024 missed the 10 ms budget. One short 512-shot
run missed at 10.26 ms. Keep the capacity estimate. Pause further local changes
unless a host needs this larger burst. Separate voxel visits from occupant
checks if work resumes.

<a id="grv-benchmark-061"></a>

#### GRV-Benchmark-061 — First gameplay actions stall after initial warmup

**2026-12-23 · Active · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** Use Windows x64 Release
on `ce0ed519` with the [session commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery).
Eight initial ticks leave first use inside the window. In two-cycle
`sustain measure volley-2d` controls the first scenario impact took
434.89 / 413.70 ms with tiering off and 129.22 / 110.11 ms at runtime
defaults. The second took 9.15 / 8.48 and 57.08 / 45.24 ms respectively.
The ordered work and terminal hash agreed across settings.

In one-cycle `formation 32` probes with tiering off, running the
selection and targeting queries on warmup tick eight shifted the cost
earlier. Tick nine fell from 91.64 / 82.95 ms and 33,112 bytes to
5.34 / 3.44 ms and zero bytes. Measured work and terminal state matched.
Warmup work changed. The time still has to be paid somewhere.

At 64 dispersed, frame 23 also varied by 24,624 scenario bytes
in two of 20 six-cycle runs, once before and once after the
[sphere change](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-arena-cost).
Both had unchanged physics bytes. The
[CCD follow-up](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-projectile-ccd)
saw the same extra 24,624 scenario bytes on frame 23 with
64 dispersed on HEAD and 64 on the objective with the change.
One changed 128-player objective launch saw it on frame 24 instead.
Physics bytes still matched. Bracket first registration, pre-step
sweeps and post-step queries separately.

The [impact comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-impact-variability)
also saw the extra 24,624 bytes **inside physics** at frame 23.
Run `sustain measure arena-2d 128 objective` for one cycle per
fresh process on Windows x64 Release with tiering off. Physics
rose from 50,456 to 75,080 bytes once in six launches on
`b079417f` and twice in six with inertia reuse. Scenario bytes
rose by the same amount. Work matched. Trace the allocation
stack on first fire in both dimensions before assuming a
common cause.

The [box contact comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-box-sphere)
on `dad8d791` with the math change still measured 94.15–95.17 ms
for the whole scenario on the first impact tick. Use
`sustain measure arena-3d 128 objective` with eight warmup ticks
as a spatial control.

**2026-12-23 ·
[First-action comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#first-gameplay-action).**
On `669a7ab9` with tiering off, stepping-thread compilation took 90.62 of 97.96
ms on the first spatial impact and 415.31 of 425.47 ms on the first volley
impact. In a separate probe, the 24,624-byte jump coincided with CoreCLR
cast-cache growth during spatial registration or sweeps and during planar
registration or late simulation. Keep those bytes in cold totals.

Use two cycles and compare `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0` with 35 for
either 128-player objective, 31 for the volley and 25 for the 32 Hz formation.
Each prefix runs in a disposable world. Replay, work and terminal state matched
HEAD. On the first two reversed pairs with tiering off, spatial impact fell to
6.07–7.27 ms and volley impact to 7.18–7.83 ms. Loading rose by hundreds of
milliseconds. The new match still allocated storage on first use.

At runtime defaults the same prepared bursts still took
18.34–24.29 and 41.36–49.52 ms respectively. In two shared-machine checks a full
cycle of rehearsal brought spatial impact inside the scenario interval but still
exceeded 5 ms physics. The volley still took 49.50–50.12 ms. Keep recurring
formation replacement under [057](#grv-benchmark-057).

**2026-12-24 ·
[Volley compilation and scheduling](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-tiers).**
On Windows x64 Release `c4989ab1`, both 31 and 72 rehearsal frames fire once.
With .NET 10.0.16 defaults, the stepping thread compiled no methods on match
impacts in eight probes, but early samples still executed quick-compiled code.
Frame 30 needed a median 172 million thread cycles versus 28 million with Quick
JIT off. Switches also varied under load. Waiting alone left both impacts over
budget.

Compare `sustain measure volley-2d` for two cycles after 31 versus 991 rehearsal
frames. Sixteen rehearsed volleys at defaults kept the first two scenario
impacts within 31.25 ms across four launches. Loading took 2.37–3.13 seconds.
With `DOTNET_TC_QuickJit=0` and one rehearsed volley, loading took 1.25–1.71
seconds. Physics still exceeded 10 ms on seven and five of eight impacts
respectively.

**Still active.** Verify loading, early and late bursts, other first actions and
host reserve in the deployment build. Keep compiler policy with the host. Use
warmed comparisons for [059](#grv-benchmark-059).

<a id="grv-benchmark-058"></a>

#### GRV-Benchmark-058 — Dense melee exceeds the physics budget in both dimensions

**2026-12-22 · [Opposing armies](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-4).**
Use the [melee commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
on the `48fe488b` runtime with the Phase 4 runner, pinned develop sources,
Windows x64 Release, i7-9700K, tiering off. At 32 Hz, run
`melee-2d 256 shared sync` and `melee-3d 128 shared sync` twice in fresh
processes. Both missed the 10 ms physics cap at opposing impact alone.
At 512, both dimensions missed on all 16 hold ticks in both launches
with zero physics allocations. Spatial physics alone took 37.97 and
41.92 ms median against 31.25 ms for the entire tick. Dividing the front
into four fights still missed. Rotating attack windows reduced peaks
outside physics while preserving the strike count.

At 256 the profiled shared hold spent 5.35 ms in the planar solve and
8.05 ms in the spatial solve. Wake traversal took under 0.002 ms each.
The [focused investigation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-solve)
on `73da8bcf` attributed 4.29 and 5.67 ms per hold tick to the last five
passes. At impact, those passes still changed 2,220 normal impulses in
each dimension. Preserve all six passes.

**2026-12-22 · Still active.** Reusing planar levers and skipping proven
zero-torque inertia work reduced shared 512 hold medians from
16.56 / 16.87 to 13.08 / 12.98 ms in 2D and from 33.02 / 33.69 to
29.81 / 32.26 ms in 3D. Both layouts still missed the 10 ms cap.
The 256 planar and 128 spatial shared impacts fell below 10 ms in one
pair each. Repeat in reverse order on a quiet machine, including the
256 spatial impact that rose from 20.37 to 20.68 ms. Recheck the longer
hold before treating either smaller tier as reliable.

**2026-12-22 · [Spatial construction](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-contact-construction).**
Compared with `d2b250aa`, the same 4,900 shared rows at 256 took 0.83 ms
to construct, down from 2.38 ms. Reusing first-point levers and skipping
unused tangent frames brought the median of hold medians from 14.63 to
13.01 ms at 256 and from 31.73 to 27.24 ms at 512. All 1,024 short and extended
hold ticks allocated zero physics bytes. Both 128 spatial and 256
planar passed both short screens twice. Keep this signal active.

At 256 split, median impact rose from 16.51 to 19.32 ms. A collection
moved from frame 16 to 17 in both pause probes. With pauses excluded
for diagnosis, impact improved in both orders. Repeating the encounter
after normal retirement reused 792 pairs, allocated zero physics bytes
and improved impact in both orders. Recheck first contact under the
host's actual allocation load.

**2026-12-22 · [Spatial distribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-distribution).**
Against `a113fb2b`, skipping dynamic pairs already considered together
cut shared 256 visits from 113,730 to 18,282 per hold tick. Distribution
fell from 4.34 to 0.93 ms with the same 1,078 updates in order. The
median of hold medians fell from 13.24 to 10.15 ms at 256 and from
29.07 to 21.35 ms at 512. The shared 256 extended hold still missed
10 ms on all 256 ticks. The split 256 short median reached 9.97 ms,
but 24 of 64 ticks missed and one post-withdrawal tick took 22.53 ms.
Both 512 layouts still exceeded 31.25 ms for the scenario.

Keep active. If melee limits the host, profile
velocity refresh and impulse application within the six solver passes
next. Solving took 4.69 ms of the profiled shared 256 hold.
Preserve independent [movement](#grv-benchmark-056),
split fronts, support, replay, displacement, residual penetration, ordered
targets, sleep and warm allocations. Close when the agreed combat tier
meets both windows or a verified host policy bounds this work.

**2026-12-23 · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** Repeat shared synchronized melee
on `ce0ed519` for 250 engagements per launch. At 256 the spatial
impact failed the 10 ms screen every time. Recheck 128 as the spatial
control under isolated load. At 256 planar, 10 / 9 impacts missed the cap. Neither
dimension allocated during reuse. Keep repeated impacts separate
from the first attack scan and the 3,000 sustained hold samples.

**2026-12-26 · [Melee control for 059](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-spatial-distribution).**
Against `3ea07081`, first impact in `melee-3d 256 shared sync` was slower in
eight of ten CPU 4 pairs, with the unpinned median moving the other way.
First-impact cycles split evenly in four sustained pairs. Repeat impact
took 10.38 → 10.14 ms. Check allocation pauses and island construction at
first contact separately from the warmed solve.

<a id="grv-benchmark-056"></a>

#### GRV-Benchmark-056 — Supported 3D formation exceeds the 10 ms physics budget

[Phase 2 budget sheet](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#formation-budget-sheet)
· [Phase 3 wake and scale controls](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3)
· [Phase 8 attribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-8)

On 2026-12-21 the [formation commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#single-formation-at-32-hz)
ran against the unchanged `48e7b788` runtime on Windows x64, i7-9700K,
Release .NET 10.0.16 with tiering off. Repeat `verify-formation-3d` and
`verify-formation-2d` in both orders in fresh processes. All 256 units move
in one world at 32 Hz. This differs from [033](#grv-benchmark-033), where
128 of 1,024 actors were awake across four regions.

Spatial physics missed the provisional 10 ms cap on 205 and 208 of 281
ticks, including 30 and 31 of 31 open march ticks and all 96 passage
ticks in both runs. Passage medians reached 12.436 and 13.779 ms with
256 floor contacts. The worst scenario took 30.371 of 31.25 ms before
host work. Planar passage medians were 0.677 and 0.682 ms. Neither
planar launch missed. The gate alone cannot explain the spatial cost.

Spatial physics allocated 1,015,728 bytes on first wake and another
286,984 during passage. Planar physics allocated 1,872 and 11,128 bytes
respectively. Repeat the same route after sleep in a warm world and
compare simultaneous and staggered wakes. Profile movement, partition
refresh, floor contact and solve work separately before tuning. Preserve
support, occupancy, ordered queries and replay. Track allocation stacks
on first and repeated passage even if timing improves.

**2026-12-21 · [Phase 3](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3).**
On the unchanged `30e4dac1` runtime, run `scale-formation-3d 256 shared mass 8`.
In a separate matched capture, physics allocated 936,208 bytes on the
first wake tick (frame 17) and 1,023,960 over the four-tick wake window.
The 256 new pairs and manifolds accounted for 704,512 bytes. The corresponding tick
after reset used zero. After retirement and respawn frame 145 allocated
129,024 bytes in `GetCollisionPair` for per-collider collections. First
passage allocated 164,784 bytes growing partition membership, including
118,080 bytes in `SetDynamicObjectAwake` entry arrays and 33,312 in
sorted-list resizing. Both repeated passages allocated zero. These are
physics windows only. Respawn itself is charged to scenario entry.

For both [033](#grv-benchmark-033) and 056 use a separate diagnostic
build with EventSource markers bracketing the measured physics steps.
Collect CLR allocation events (EventPipe mask `0x3280039`, verbose)
on the step thread. Group by type and stack within the markers. For
markers spanning multiple ticks, check that stacks came from physics
and totals match uninstrumented physics windows. For 056 inspect frames
17, 81 and 145 and passages 27–48, 91–112 and 155–176. Both traces
retained the expected replay work. No dropped events. Use the
unmodified runner for timing.

**Sustained motion.** With 8-unit cells, at 512 all 144 active ticks
exceeded 10 ms in both mass launches. At 2,048, median physics over
the 22 passage ticks stayed above 150 ms even after reset with zero
passage allocations.
At 256, reducing lateral pitch from 2 to 1.25 increased physics misses
from 1 and 15 to 133 and 130. Preserve full actor progress, rank density
and live floor contacts when profiling. Keep the planar wake control.
In 2D the 256-unit reset wake allocated 1,560 bytes over four ticks,
and the repeated passage still allocated 152 bytes in sorted-list growth.
Trace that membership growth separately from the 3D pair storage.

**2026-12-21 · [focused investigation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-formation-cost) on `db13ac3f`.**
At 8-unit cells, clearing Gravitas coordinate and GridForge trace
scratch after registering the wider floor explained about 70% of the
profiled mean increase from 512 to 1,024. After reset, both open march
and passage incurred the cost with zero physics allocations. Gravity
drives a second refresh on this route. Preserve that correction and floor
support. Test a reset cost proportional to current coverage, including
a large collider introduced after movement starts. Recheck independent
island wake scans and [pair distribution](#grv-benchmark-033) afterward.
Keep 056 open until supported movement meets its budget.

**2026-12-22 · [Bounded clearing](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#bounded-scratch).**
In the local SwiftCollections build, ordinary clear tracks touched slots.
At 1,024 / 8, both clears together averaged 0.44 ms in a separate profile
with all 2,048 refreshes and 1,024 contacts present. The earlier
profile measured 48.89 ms. These are diagnostic runs under different
machine loads. The 10 ms cap still fails.

**2026-12-22 · [Connected front comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-4).**
At 256 actors, independent floor contacts required 98,432 wake node
visits against 257 in one connected fight. Their wake times averaged
0.124 and 0.001 ms, while distribution averaged 2.26 and 4.30 ms.
Prioritize pair distribution over wake scans for movement. Track the
larger connected solve separately in [058](#grv-benchmark-058).

**2026-12-24 ·
[Independent floor contacts](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#island-wake).**
At 1,024 actors and 16-unit cells, the wake pass dropped from 1,573,376 node
visits per tick to 1,024 eligibility checks and 1,024 wake calls, plus a linear
grouping and range scan. Median wake time over 144 active ticks fell from 1.68
to 0.12 ms against `f5f47854`. The 132 passage ticks per build retained all
floor contacts and missed 10 ms under concurrent load. Keep 056 active and
isolate [pair distribution](#grv-benchmark-033).

<a id="grv-benchmark-057"></a>

#### GRV-Benchmark-057 — Replacing a formation in one tick can exhaust the scenario budget

[Phase 3 measurements](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3)
· [Phase 7 churn and recovery](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7)
· [Phase 8 attribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-8)

On 2026-12-21 with the unchanged `30e4dac1` runtime and the Phase 3
Windows profile, run [the scale workload](../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)
using `scale-formation-2d 2048 shared mass 8` in two fresh processes.
All 192 measured physics steps stayed below 10 ms both times. On frame
137 the host retired and recreated 2,048 sleeping actors. That scenario
tick took 25.653 and 34.705 ms and allocated about 14.19 MiB. The slower
launch exceeded 31.25 ms by 3.455 ms and caught up on the next tick.
The two cohort launches also replaced all 2,048 together, taking 27.829
and 33.595 ms. The corresponding simultaneous-wake 3D entry took
158–160 ms and allocated about 60.47 MiB.
These totals include host-side construction. The next wake is frame 145.

Include the quiet steps after respawn. With `scale-formation-3d 512
shared mass 8`, physics allocated 5,984 bytes on frame 139 in one run
and 2,272 on frame 140 in the other despite zero awake actors. In two
matching EventPipe runs the thread counter reported 7,632 and 2,344 bytes
on frame 138. Neither 138–144 marker window contained an allocation
event despite zero dropped events. This does not establish a source or
prove zero allocation. Correlate the counters with GC timing and a
second allocation profiler before attributing the difference.

Separate retirement, body and collider construction, registration and
the next fixed step. Compare the same replacements spread over multiple
ticks with a single burst, plus retained actors reset in place on frame
73. Verify zero residual registrations at full retirement, the intended
population, ordered hits, natural sleep and replay. Report the maximum
tick and catch-up time across repeated cycles before advising a batch
size. The frequency of full-army replacement in a real host is unknown.

**2026-12-23 · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** On `ce0ed519` at 32 Hz, whole
replacement missed 15 of 50 ticks. Four batches of 512 missed one
of 200. Each schedule still allocated about 372 MB per launch.
In a two-cycle replay probe, retiring all units took 13.74 / 15.46 ms
on first use and 2.04 / 1.19 ms on the second whole replacement.
The second spawn still took 12.35 / 13.67 ms, including 7.06 / 8.02 ms
before initialization and 5.01 / 5.39 ms in initialization. Compare
fresh construction with host reuse under the same registration order
and query load. Also isolate 477,784 march bytes at 20 Hz versus
75,304 at 30 and 32 Hz before recommending a rate.

<a id="grv-benchmark-049"></a>

#### GRV-Benchmark-049 — Planar fixed steps slow with retired joint IDs

[Phase 14](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
· Joint traversal

At 4 Hz in TwoD use a rectangular grid from (−8,−4,−8) to (16,4,16). Use two
awake unit-mass circles of radius ½ at X = 0 and 2. Disable sleep and
environmental forces. Register then remove the same origin-anchored distance-two
joint with linked collisions suppressed N times. Leave one such joint live. Step
and consume LastSolvedRowCount. One row solved and the two positions stayed
fixed in every case.

| Removed joints | Median µs |    Range µs |
| -------------: | --------: | ----------: |
|              0 |     11.60 | 11.36–14.74 |
|          1,024 |     14.76 | 14.61–14.99 |
|          8,192 |     38.41 | 37.88–39.54 |

Both response services scan through PeakJointCount for island and sleep work.
The earlier tiered Release 8,192 control moved from 200.17 to 57.82 µs across
blocks. Recheck both dimensions with equal live counts, no live joints and dense
live IDs. Attribute the cost before comparing ordered live traversal, including
removal and re-registration cost. Preserve solve order, events, public IDs and
replay. This concerns fixed steps, separate from collider hash churn in
GRV-Benchmark-009.

**2026-12-20 recheck.** The
[Phase 7 measurements](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#joint-workload-measurements)
repeat the one-live test against `2874ea60` and the joint fixes. At 8,192
retired IDs the candidate took 35.6–36.4 µs in 2D and 52.0–53.1 µs in 3D, up
from 9.6–9.9 and 23.0–24.3 µs respectively. No-live controls stayed near 3 and
10 µs. Retain the dense-live control and profile sleep and island traversal
separately in Phase 14.

<a id="grv-benchmark-050"></a>

#### GRV-Benchmark-050 — Sparse Mixed replay visits the collider cross product

[Phase 14](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
· Replay scaling

At 4 Hz in Mixed use a rectangular grid from (−8,−4,−8) to (100,4,100). For each
i from zero through N−1, set X = 3(i mod 32), Z = 3 floor(i/32). Register a
bodyless sphere at Y = 3 and a bodyless circle at Y = 0, both radius ½, with
default slab half-thickness. No cross contacts are possible. Compare stepping
with a frame-count checksum to stepping followed by ComputeReplayHash and
consuming its hash code.

| N per dimension | Step median µs | Step + hash median µs | Step + hash range µs |
| --------------: | -------------: | --------------------: | -------------------: |
|              64 |          72.62 |                207.30 |        205.99–212.18 |
|             256 |         291.06 |              1,161.87 |    1,108.03–1,244.73 |
|             512 |         623.83 |              3,033.48 |    3,009.58–3,128.91 |

**Attribution limits.** At each N the step-only blocks always ran first,
followed by step plus hash on the same advanced world. The difference between
medians does not isolate hashing. An earlier tiered run at 512 (96 warmups,
three blocks of 96) dropped from 7,267 to 2,757 µs with hash. No JIT trace
establishes the cause.

The Mixed writer probes N² cross-dimensional combinations even with zero live
pairs. Each native writer also scans N(N−1)/2 combinations. At 512 per dimension
that is 262,144 Mixed and 261,632 combined native checks. The timings include
all three writers.

**2026-12-19 schema comparison.** On Windows x64, source Release `13c135c2`
versus Phase 4, the same empty-pair lattice gave fixed-state Mixed authoritative
hash medians of 123.5–123.8, 740.7–744.2 and 2,203–2,218 µs before and
123.8–124.1, 743.4–761.8 and 2,188–2,207 µs after. Each range spans two launches
with tiering off, 40 warmups and 96 samples. Warm hashes allocated zero bytes.
At 512, the direction of the Both timing difference reversed on repeat. See the
[sparse measurements](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#sparse-replay-costs)
for both modes and step controls. No traversal change or occupancy comparison
was attempted. Keep the scaling signal open.

**Next comparison.** Use fresh matched Both and Mixed worlds with N per
dimension. Alternate workload order across independent launches. Measure hash
alone on a fixed post-step state, step alone and step plus hash. Verify native
and Mixed live pair counts after LateSimulate before timing. Hold registrations
fixed and vary occupancy from zero to sparse and dense, including a Mixed
control with verified cross contacts. The existing
[ReplayHashBenchmarks](../../tests/Gravitas.Benchmarks/Core/ReplayHashBenchmarks.cs)
Mixed setup calls only Simulate and checks total collider count. Its
ColliderCount is the total across dimensions. Complete the frame and verify
actual pairs before using it as a populated control.

Profile each writer before comparing a zero-pair fast path or canonical live
traversal. Require identical ordered sections within each runtime mode and
schema against its own baseline, including the solver-cache mode.

**2026-12-23 · Pure planar control · [Phase 7](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).** In a temporary
probe on `ce0ed519`, bracket `ComputeReplayHash` alone in both
200-frame replays of `scale-formation-2d N shared mass 8`. Across
two launches the median rose from 3.71 / 3.57 ms at 1,024 to
14.86 / 14.43 ms at 2,048. Traces matched the original commands.
The [planar pair writer](../../src/Gravitas/Core/2D/Services/GravitasPhysics2DService.ReplayHash.cs)
visits 2,100,225 unordered pairs for 2,050 colliders. Profile its
share separately. Exclude hash time from the step budget and account
for any host digest cadence in the integrated run.

<a id="grv-benchmark-051"></a>

#### GRV-Benchmark-051 — Residual Mixed step cost with one sleeping population

[Phase 14](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
· Empty-dimension control

**Monitor.** Use the existing local-stack Release assembly from the `8a90ecf7`
build. Invoke MixedEmptyDimensionBenchmarks.Setup, SupportedSleepStep and
Cleanup for PlanarPopulation true then false, each with MixedRuntime false then
true. Repeat in reverse. At 16 Hz each case keeps 64 sleeping bodies above
query-only floors with no opposite population. Cleanup checks sleeping poses,
support and absence of contact. Include the workload checksum.

| Population | Native range µs | Mixed range µs | Native / Mixed medians µs |
| ---------- | --------------: | -------------: | ------------------------: |
| Planar     |   302.39–313.61 |  437.14–845.39 |                 309 / 456 |
| Spatial    |   462.19–643.86 |  609.57–716.86 |                 512 / 674 |

The spatial native median of 512.455 µs rounds to 512 µs. The broad spread
includes a planar Mixed outlier and overlapping spatial ranges. Tiered planar
native blocks ran from 708 down to 260 µs.
[GRV-Benchmark-028](#grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension)
remains closed. It removed impossible distribution. If representative Mixed
worlds miss budget, isolate retained-index refresh, sleep and cleanup with equal
active counts before changing them. Check the first opposite registration and
retirement as well as steady sleep.

<a id="grv-benchmark-033"></a>

#### GRV-Benchmark-033 — 1,024-Actor 3D Partition Cost And First-Wake Spike

A first wake took 21.23–34.68 ms and allocated about 5.48 MB at X/Z cell
size 16. The warmed crowded p99 was 12.66 ms. If a representative scene misses
its budget, repeat the alternating fresh-process `verify-strategy-3d 1024 8` and
`1024 16` runs and collect frame-65 allocation stacks. Use the warmed soak and
matched replay as controls.
[Measurements and setup](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#matched-1024-actor-3d-xz-cell-sizes)

**2026-12-21 · Short control.** On the [055 build](#grv-benchmark-055),
run the compiled benchmark DLL with `verify-strategy-3d 1024 8`. All 96
frames matched, trace `facd1c55f121632a513acadd5598a919`. All four
regional chains first completed on frame 67. After eight quiet warmups
the physics step medians were 1.248 ms quiet, 4.553 ms sparse and
14.552 ms crowded with 0, 40 and 128 peak awake actors respectively.
Crowded physics peaked at 16.090 ms. The crowded scenario including
commands and queries took 14.585 ms median and 16.187 ms maximum.
Physics allocated 0, 490,120 and 722,384 B in total across the respective
24, 32 and 32 steps. The short windows make p99 equal to the maximum.
Keep [first wake and sustained load](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3)
separate. This run cannot establish capacity for 1,024 active combatants.

**2026-12-21 · Phase 1 repeat on `7d4f90b0`.** With the same local stack and command,
30 of 32 crowded physics steps exceeded 16.67 ms (20.767 ms median).
Two runs with the strategy scene fix exceeded it 23 and 26 times
(19.377 and 18.148 ms medians). All three spatial traces matched the
earlier run that recorded no misses. A separate package-backed Release
run matched the trace and had no misses (15.358 ms median). These
short runs cannot isolate a dependency effect.
Repeat fresh and warmed runs in [Capacity Phase 3](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3)
before attributing the difference to a setting or revision.

**2026-12-21 · [Phase 3](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3).**
On `30e4dac1` with the standard packages and tiering off, ran the
1,024-actor verifier in X/Z cell order 8, 16, 16, 8 and one timed soak
cycle at each size. The 60 Hz distributed control still peaks at 128
awake. The first crowded step is frame 65.

| Cell | Frame 65 physics (ms) | Frame 65 physics bytes | Crowded median (ms) | Warm crowded median (ms) | Warm crowded physics bytes |
| ---: | --- | ---: | --- | ---: | ---: |
| 8 | 15.904 / 9.550 | 354,712 | 18.404 / 16.604 | 17.599 | 0 |
| 16 | 7.801 / 6.512 | 461,352 | 11.417 / 11.531 | 11.360 | 2,016 |

Separate EventPipe captures of frame 65 accounted for the measured
bytes. `GravitasPhysicsService.CreatePair` allocated 88 vs 114 pairs
with manifolds (242,176 vs 313,728 bytes). These runs did not reproduce
the historical 5.48 MB spike. Larger cells increased first-use allocation
despite lower crowded medians. Compare with [056](#grv-benchmark-056)
before generalizing to all-moving formations. Keep the 60 Hz schedule
and cell-specific replay controls for Phase 8.

**All-moving comparison.** On the [Phase 3 route](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3),
run `scale-formation-3d 1024 shared mass 8` and repeat at 16. With 1,024
simultaneous floor contacts, peak active partitions fell from 396 to 153.
The 8-unit first passage medians were 78.99 and 78.67 ms against 50.07
and 50.44 ms at 16. Both exceeded even the full 31.25 ms interval.
First-passage physics allocations rose from 584,112 to 1,202,800 bytes.
After reset both used zero, while after respawn they used zero and
667,648 respectively. At 256 the larger cells did not consistently improve
passage time. Keep the default unchanged.

**2026-12-21 · [focused investigation](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-formation-cost) on `db13ac3f`.**
At 1,024 moving units, 16-unit cells reduced the combined scratch clear
from 48.89 to 11.20 ms per warm passage tick but raised pair lookup
attempts from 298,702 to 678,133 and distribution from 9.77 to 22.14 ms
(profiled means). Both produced 1,024 unique contacts. After replacement
the same passage allocated 0 vs 667,648 physics bytes at 8 vs 16.
Check both cell sizes after [056](#grv-benchmark-056) scratch changes
and retain the separate 60 Hz distributed control. The formation result
alone cannot explain its first-wake spikes.

**2026-12-22 · [Cell comparison after the scratch change](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#bounded-scratch).**
At 1,024 moving actors, both cell sizes now spent under 0.5 ms on the
two clears in the diagnostic runs. Distribution still handled 298,702
vs 678,133 lookups per tick. Keep 8-unit cells as the default.
The separate 60 Hz distributed checks at 8 and 16 kept the same
traces and 722,384 vs 743,240 crowded physics bytes. Two measured
soak cycles retained the same ordered-query and terminal hashes and
8,064 vs 12,096 measured physics bytes across baseline and candidate.

**2026-12-23 · [Sustained results](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-7).**
On `ce0ed519` with the same pins, two 80-cycle launches at each size
gave crowded physics p99 of 9.79 / 10.38 ms at 8 and 10.41 / 10.54 ms
at 16. Both missed the 5 ms allocation on over 96% of crowded ticks.
At 16, each crowded phase still allocated 2,016 physics bytes. At 8
the crowded stages allocated zero. The 16-unit heap was smaller by
about 4.64 MB at cycle 80. Keep both controls and the original default.
Separate the repeated allocation from first wake before tuning.

<a id="grv-benchmark-055"></a>

#### GRV-Benchmark-055 — Spatial step cost with many off-center rotating bodies

**2026-12-21 · Open** · [Capacity attribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-8)

On `1fb4fbd4`, 1,024 separated rotating spheres with an offset mass
center took over 25 ms per step even with discrete collision. This leaves
less than 6 ms of a 32 Hz tick for other work. The observation is about
the whole workload. The cost attributable to the offset remains unknown.

**Recipe.** Windows x64 .NET 10.0.16 Release, `UseLocalLsfStack=true`,
FixedMathSharp `5bd231eb`, SwiftCollections `bf4613b9`, GridForge `9c7c8035`,
Chronicler `97384a6a`, Gravitas DLL SHA-256 prefix `575BCDA5F64B`.
Set `$env:DOTNET_TieredCompilation='0'`. Run the disposable driver as
`dotnet Gravitas.Benchmarks.dll` and repeat with `reverse` in a fresh
process. Adapt the [053 orbit workload](#grv-benchmark-053) to 32 columns,
8 or 32 rows, pitch 5 and grid (−8,−4,−8) to (168,4,168). Use unit mass,
radius ½, 1 rad/s, 32 Hz, no sleep, gravity, damping, air or static targets,
and manual spatial grounding. For partial participation, enable continuous
collision on one source per 4×4 patch, keeping the offset on all bodies.

After one initial step and 16 warmups, time 48 complete steps. Ranges
span the two upper medians in ms (25th sorted step). Both orders gave
the same final authoritative hash per case and zero measured warm bytes
on the calling thread.

| Layout and collision mode | 256 planar | 256 spatial | 1,024 planar | 1,024 spatial |
| --- | ---: | ---: | ---: | ---: |
| Centered, continuous | 1.01–1.02 | 2.23–2.59 | 7.67–7.88 | 12.38–12.45 |
| COM +X, discrete | 1.29–1.30 | 5.53–5.55 | 6.32–6.57 | 25.58–25.83 |
| COM +X, 1 in 16 continuous | 1.65–1.81 | 5.93–6.19 | 8.37–8.90 | 27.68–27.99 |
| COM +X, continuous | 5.45–5.57 | 9.41–10.19 | 26.88–27.86 | 41.39–42.01 |
| Origin +X, continuous | 2.38–2.46 | 6.94–7.00 | 13.31–14.22 | 31.67–32.07 |

**2026-12-27 ·
[Discrete orbits](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#discrete-orbits).**
On `4dc7b443`, 1,024 separated spatial bodies sorted 27,648 active voxels per
step even when stationary. None could produce a pair. Filtering by membership
before sorting reduced median discrete physics from 22.82 to 14.80 ms for the
offset mass and 24.76 to 16.43 ms for the equivalent shifted origin. Centered
spin fell from 11.19 to 3.66 ms. Both orbits still exceeded 10 ms on every
measured spatial step at 1,024. Planar callbacks require the full traversal when
any pair is possible.

**2026-12-27 ·
[Prepared orbits](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#prepared-orbits).**
On `21a07f0a`, 1,024 discrete bodies with an offset mass center calculated their
origins twice per tick. Reusing the prepared endpoint cut those calls from 2,048
to 1,024. Median physics time fell from 13.49 to 11.02 ms in 3D and from 3.30 to
2.73 ms in 2D. The shifted origin has a zero mass pivot and takes a different
path. Both spatial layouts still exceeded 10 ms on all 288 measured steps per
build.

**2026-12-27 ·
[Orbit publication](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#orbit-publication).**
Compared with `4a532d84`, reusing unchanged collider centers and local mass
properties and filtering traced voxels in place brought the 1,024-body discrete
spatial medians below 10 ms. Offset mass fell from 10.90 to 9.52 ms, shifted
origin from 14.87 to 9.40 ms. Both improved across all six pairs. Over 288
measured steps per layout, the 10 ms miss counts fell from 288 each to 53 and 24
respectively. The voxel loop accounted for about 0.1 ms of the median saving.

**2026-12-27 ·
[Rectangular coverage](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#rectangular-coverage).**
Against `aa9d8c4c` with only GridForge changed, direct index projection and
dense row copies preserved all 49,152 candidates and 27,648 retained voxels per
step. At 1,024 spatial bodies, offset mass improved from 9.51 to 8.70 ms and
shifted origin from 9.30 to 8.52 ms in six paired runs. Their 95th percentiles
fell to 9.27 and 9.49 ms. Steps over 10 ms fell from 66 and 17 to eight each out
of 288. Neither layout exceeded 31.25 ms.

**2026-12-27 ·
[Spatial membership publication](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#membership-publication).**
On `3b11cd75`, all 1,024 bodies kept exactly the same 27 memberships on 47
of 48 measured rectangular steps. The spatial service can preserve the list
when full voxel identities, order, mobility and awake state match. Removing
a role, detaching a payload or setting the awake bit forces repair.
Across four unflagged pairs, median physics fell from 11.08 to 8.93 ms
for offset mass and 11.09 to 8.86 ms for shifted origin. The synchronized
crossing still had 9,216 arrivals and 9,216 departures.

**2026-12-28 · Repeat.** Four further unflagged pairs gave 10.31 → 8.75 ms
and 10.32 → 8.54 ms. All four improved in elapsed time and cycles for both
orbits. The crossing still took about 15 ms. In a separate HEAD probe,
publishing 9,216 arrivals took 3.01–3.53 ms versus 1.34–1.48 ms for 18,432
surviving memberships.

**2026-12-28 ·
[Ordered crossings](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#ordered-crossings).**
On `140fffc9`, renting 9,216 payloads took more time than activation,
role insertion or projected counting. Comparing ordered footprints let
the service skip 18,432 unchanged memberships without changing activation
order. At 32 Hz, crossing time fell from 13.61 to 12.87 ms for offset mass
and 13.02 to 12.21 ms for shifted origin across eight pairs. Six repeat
pairs gave 13.20 → 11.61 and 14.23 → 11.79 ms. Ordinary steps varied.
The crossing still exceeds the 10 ms physics budget.

**2026-12-28 ·
[Departure and reuse](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#partition-reuse).**
On `adc2cfde` all 9,216 rentals revisited just-emptied payloads. Keeping recent
voxel references gave inconsistent results. A single grid slot probe per
resolution, vacant arrival checks and less empty-list bookkeeping reduced
repeated 32 Hz crossings from 11.22 to 10.59 ms for offset mass and 11.16 to
10.69 ms for shifted origin. Eleven of twelve comparisons improved on both
measures. Shared cells had no rentals and little cycle change. Planar refresh
now applies the known awake state once. The planar volley shifted three
allocations of 816 bytes to later frames with the same total and peak. The 2D
orbit results were mixed.

**2026-12-28 ·
[Detachment and reattachment](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#partition-detachment).**
Against `3a27ed0a`, inlining three shared partition operations and folding the
retained-index check into removal reduced repeated 1,024-body crossings from
10.50 to 10.12 and 10.42 to 10.07 ms with tiering off. Steps above 10 ms fell
from 763 to 556 of 768. Offset-mass p95 rose from 11.35 to 11.69 ms. Changing
pool reset or adding a GridForge API gave inconsistent results.

**Next check.** Keep 055 open. Under default tiering, later layouts were close.
In the first 48 measured steps with normal scheduling, the candidate missed 10
ms on 635 steps versus 578 of 1,440 on HEAD. The median change depended on
process order. Capture tier promotion and scheduling in a representative host
across first and sustained crossings. Retain the 2D orbit, shared-cell, volley
and melee controls. Keep rotational candidate admission in 053.

## Experimental Signals

<a id="grv-benchmark-053"></a>

#### GRV-Benchmark-053 — Swept orbit cost depends on origin placement

On 2026-12-19, use the
[Phase 5 cost recipe](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#motion-and-edit-costs)
on Windows x64 Release, `7dcab6ad` plus the Phase 5 motion changes. Run the
disposable driver with tiering off and reverse the order in the second candidate
process. For 16 continuously spinning bodies compare a centered primitive with a
+X mass override against an origin moved +X, shape offset −X and explicit zero
COM. The physical centers follow the same unit orbit. Final centers agreed
exactly in 2D and within five raw units per component in 3D after 297 steps.

Median complete steps took 334–351 vs 182–187 µs planar and 1,589–1,842 vs
613–614 µs spatial, with zero measured warm bytes. The baseline skipped the
first orbit.

**2026-12-20 · Reproduced on `18403411` · Open.** Use the Phase 5 recipe above,
Windows x64 .NET 10.0.16 Release, local siblings as in
[054](#spatial-free-fall-allocation-evidence). Set
`$env:DOTNET_TieredCompilation='0'` and run the disposable orbit driver with
`dotnet Gravitas.Benchmarks.dll`, adding `reverse` for reversed case order. Use
a rectangular grid from (−8,−4,−8) to (100,4,100) and manual 3D grounding. After
one initial step and 40 warmups, measure 256 complete steps. Each cell count
below includes repeated visits across sources.

| 16 bodies at 32 Hz | Median µs/step | Static search voxels/step | Directed dynamic candidates/step | Interval nodes/step |
| ------------------ | -------------: | ------------------------: | -------------------------------: | ------------------: |
| Circle, COM +X     |        326–337 |                       784 |                               30 |                  30 |
| Circle, origin +X  |        172–177 |                       400 |                                0 |                   0 |
| Sphere, COM +X     |    1,251–1,306 |                     5,488 |                               30 |                  30 |
| Sphere, origin +X  |        502–507 |                     2,000 |                                0 |                   0 |

The two uninstrumented launches allocated 0 B on every measured step. Separate
counters around native rotational candidate gathering and interval traversal
showed why the costs differ. The origin-based search radii are about 2½ and 1½.
At five-unit spacing the wider searches admit 15 adjacent pairs in both
directions. Each clears in one node. Both layouts search for static targets and
return none.

**Two disposable experiments.** Run committed, unchanged rebuild, short arc,
empty static search, then reverse process and case order. All warm steps
allocated 0 B. The two COM +X process medians varied with host load, especially
in 3D. These ranges do not establish a general speedup.

| Build                    | Planar µs/step | Spatial µs/step |
| ------------------------ | -------------: | --------------: |
| Committed                |        333–414 |     1,430–1,525 |
| Unchanged rebuild        |        353–390 |     1,448–1,537 |
| Short arc                |        138–149 |         520–874 |
| Skip empty static search |        288–319 |     1,029–1,102 |

For the first native gather at zero elapsed time and zero translation, cap the
diameter padding at twice the existing midpoint motion bound for the mass arm
over the whole interval. Leave target indexing, mixed queries and response
unchanged. This removed all 30 candidates and cut total voxel visits over 256
steps to 37,968 planar and 114,192 spatial. **Reject this version.** It changed
five of 144 one-step results, including
[solid containment](issue-tracker.md#grv-issue-204). Compare both layouts at
angular speeds 1, 8, 32, 64, 64π and 202 rad/s with MaxSpeed 256. Use one source
and five scenes per dimension. Leave it alone, surround it with a unit ball at
zero or a radius-2 ball at +X, or put radius-0.1 targets at (0,0.61) or
(±0.25,0.56) in X/Z. Negate Z for planar spin. Add two spatial scenes with a
vertical capsule of radius 0.1 and height 1 at X = Z = 0.43 or 0.5. All
obstacles are bodyless. The 64π case completes a planar turn. The spatial
integrator normalizes a quaternion increment and does not complete that same
turn.

Even a geometrically clear arc can change the
[conservative stop](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#stop-safely-when-the-budget-runs-out).
At speed 1, place a vertical bodyless capsule of radius 0.1 and height 1 at
(½,0,½). In 2D use a centered square of side ½ against the triangle (2,0),
(2,2), (0,2). With COM +X the baseline hit the CCD limit at the start in both
cases. The smaller search skipped the targets and advanced. With a capsule of
radius 0.05 at (−½,0,½), even the two committed layouts differed on that limit.
Keep these as controls for unresolved intervals.

The second experiment kept the diameter and skipped static voxel traversal only
after verifying that every live collider had a dynamic body. It matched all 144
one-step results. Both experiments matched replay hashes and ordered contact
callbacks on 1,268 frames across the free orbits, overlapping pairs and mobility
changes. For each layout and dimension run 297 free steps, then two fresh
ten-step scenes with odd bodies moved 4.05 units left. In the last scene switch
body 1 to kinematic, static, dynamic and kinematic before steps 1, 4, 7 and 10.
Those matches alone would have missed the short-arc failures.

**2026-12-21 · Empty static searches optimized · Origin cost still open.**
Reproduced after the [containment fix](issue-tracker.md#grv-issue-204) on
`9bbbdfa5`. Each native collision service now counts static and kinematic
[voxel memberships](../site/guides/COLLISION_BROAD_PHASE.md#mobility-buckets).
Bodyless colliders use the static bucket. Zero lets static-only planar bounds
queries and the spatial rotational sphere overlap skip tracing after normal
refresh and version handling. The count follows successful bucket changes and
bulk clearing, including pool reuse. Counting during frame preparation would
expose a partial result to grounding queries. Scanning the registry per source
could make the empty case quadratic.

Repeat the Windows x64 .NET 10.0.16 Release recipe above with
`UseLocalLsfStack=true` and `DisableTransitiveProjectReferences=true`. Use
FixedMathSharp `5bd231eb`, SwiftCollections `bf4613b9`, GridForge `9c7c8035` and
Chronicler `71a24e27`. Extend the row to four rows of 16 at Z = 0, 5, 10 and 15
for 64 bodies. For the distant-target controls add one bodyless radius-½ circle
or sphere at (96,0,96). Run baseline, candidate, candidate, baseline and reverse
case order for the last two. Check the loaded Gravitas DLL hash in each process.

| All dynamic           | Baseline median µs/step | Candidate median µs/step | Static voxels skipped/step | Directed dynamic candidates/step |
| --------------------- | ----------------------: | -----------------------: | -------------------------: | -------------------------------: |
| 16 circles, COM +X    |                 329–332 |                  260–263 |                        784 |                               30 |
| 16 circles, origin +X |                 173–176 |                  125–127 |                        400 |                                0 |
| 16 spheres, COM +X    |             1,303–1,312 |                  849–852 |                      5,488 |                               30 |
| 16 spheres, origin +X |                 499–517 |                  348–381 |                      2,000 |                                0 |
| 64 circles, COM +X    |             2,851–2,869 |              2,504–2,565 |                      3,136 |                              396 |
| 64 circles, origin +X |                 740–748 |                  536–543 |                      1,600 |                                0 |
| 64 spheres, COM +X    |             9,790–9,967 |              7,764–7,843 |                     21,952 |                              396 |
| 64 spheres, origin +X |             2,421–2,509 |              1,679–1,690 |                      8,000 |                                0 |

Separate counters over 48 warm steps counted voxel visits only inside rotational
static gathering. All eight cases now visit zero there. Full steps also include
planar grounding queries that share the shortcut. Directed dynamic candidate
counts stayed the same. Every measured step allocated zero bytes on the calling
thread. An earlier pass had noisier baseline medians, including 1,670 µs for 16
spheres with COM +X.

**Controls.** One distant target keeps traversal enabled. Also move 64 kinematic
bodies in the same lattice one unit along X and back on alternating steps. Set
host transforms before timing 512 complete steps after the same warmup. The
first four launches measured 230 µs before and 235–237 µs after in 2D, 712–728
and 727–746 µs in 3D. The distant 64-sphere origin +X case moved from
2,462–2,467 to 2,528–2,586 µs.

To check run-order effects, load each DLL in a separate assembly load context.
Alternate which runs first per block, then reverse load order, case order and
starting build in a second process. Use 16 measured blocks per process after
three warmup blocks, 16 steps per orbit block and 128 per kinematic block. Check
replay equality after each block.

Across 32 paired blocks per case, median changes in block medians were −11% to
−34% for all-dynamic orbits and −2.4% to +2.2% with one distant target. The
distant 64-sphere origin +X shift reversed to −2.4%. Planar kinematic steps
shifted −0.7% and spatial steps +1.3%. Repeating just the spatial kinematic
workload with four warmup and 64 measured blocks per process gave −0.86% across
128 paired blocks. The controls do not establish a repeatable slowdown or a
general speedup. All paired blocks matched replay hashes and measured zero warm
bytes.

All 1,268 frame hashes and ordered contact logs matched, including 80 frames
with callbacks. Repeat the 144 one-step comparisons above with the planar
triangle and diagonal radius-0.05 capsule at all six speeds and both origins.
All 168 centers, iteration counts, limit flags and hashes matched the corrected
baseline. All 36 enclosing-sphere query observations also matched.

**Verification.** Windows x64 passed 9,957 Release and 9,818 ReleaseLean tests
with full reported line, branch and executable method coverage. Linux x64 under
WSL passed 1,517 and 1,495 focused tests respectively. The four x64 lanes agreed
on all 14 shared replay fixtures. All 79 frames matched the committed runtime.
ARM64 was outside this comparison.

A focused rerun in all four configurations also verified that both membership
counts return to zero when the last targets become dynamic.

**2026-12-21 · Dynamic midpoint checks optimized · Origin cost still open.**
Measured clean `e110cb00` first with the same Release recipe and sibling
revisions above except Chronicler `97384a6a`. In the 64-body COM +X case all 396
directed pairs cleared in one node each. Each node requested three shape
rebuilds, one per midpoint pose and one to restore the target. Separate timing
around rebuilds accounted for 38% of the planar step and 40% of the spatial
step, including work outside the search.

[Root separation](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#prove-that-an-interval-is-clear)
now uses the prepared trajectory and the existing gap and motion bounds before
publishing either pose. Computing the source midpoint separately for each target
left much of the spatial cost in place. Reuse it for one candidate pass only. A
changed segment, including a clipped remainder, starts fresh. Uncertain cases
continue through the regular search.

Repeat the two-process paired comparison above on Windows x64. Check the loaded
DLLs (SHA-256 prefixes `357983007393` and `B035ABBECFAB`). Times are medians of
all measured steps. Changes are medians of the 32 paired block ratios. Rebuild
calls come from separate instrumented runs of the same layouts without static
targets.

| COM +X     | HEAD µs/step | Candidate µs/step | Paired change | Rebuild calls/step before → after |
| ---------- | -----------: | ----------------: | ------------: | --------------------------------: |
| 16 circles |        253.4 |             233.5 |         −7.0% |                          106 → 61 |
| 16 spheres |        801.6 |             652.4 |        −18.6% |                          138 → 48 |
| 64 circles |      2,341.7 |           1,539.9 |        −34.2% |                       1,252 → 253 |
| 64 spheres |      6,911.0 |           4,321.5 |        −37.8% |                       1,380 → 192 |

All four COM +X cases improved in every paired block, including the repeat with
a distant target (−5.5% to −30.7%). Origin +X controls moved −1.4% to +0.8% and
alternating kinematic steps moved −1.0% planar and +0.6% spatial. All paired
hashes agreed and every measured warm step allocated 0 B on the current thread.
Candidate and node counts stayed at 30 for 16 bodies and 396 for 64. In 2D, 63
of the 396 pairs still needed ordinary pose sampling to refresh the target.

**Close pairs.** Time the first step of two fresh COM +X bodies at 32 Hz with
maximum speed 256, excluding setup, disposal and callbacks. Use 0.95 spacing at
1 and 64π rad/s, then five-unit spacing at 64π. Use five fresh worlds per build
per block in the paired recipe. Median changes were −3.1%, −3.6% and −8.2%
planar, +0.6%, +1.6% and +1.3% spatial. The middle block ratios spanned both
directions in all six cases, so these first steps do not establish a repeatable
cost change. All 960 pairs of hashes agreed. First-step allocations matched at
5,176 B planar and 5,776 B spatial for overlap, 2,872 B and 3,720 B for free
motion.

**Correctness.** The four new orbit comparisons at two-unit spacing published
the source shape three times on HEAD versus once with distant neighbors. Both
layouts now publish once and preserve the same pose. All 1,268 frame hashes and
ordered callback logs, 168 one-step outcomes and 36 enclosing queries matched
HEAD. Both enclosing layouts remain required by
[GRV-Issue-204](issue-tracker.md#grv-issue-204).

For both dimensions and origins, set maximum speed to 256. Repeat 15 free steps,
ten overlapping steps and ten with role changes. Repeat the free and overlap
cases for ten steps each at 64π rad/s. All 220 authoritative hashes and ordered
contacts agreed. The cache-inclusive hash repeated exactly within the candidate.
It differed from HEAD only on 30 free COM +X frames. In diagnostic copies of
both builds, replacing only the runtime shape version in the hash with zero
removed all 30 differences. Production hash writers and fixtures are unchanged.

**Verification.** Windows x64 passed 9,965 Release and 9,826 ReleaseLean tests
with full reported line, branch and executable method coverage. Linux x64 under
WSL passed 1,526 and 1,504 focused tests respectively. After strengthening the
pending-scale assertion, all four configurations also passed the nine midpoint
and contact-witness cases. All 14 shared fixtures agreed across these lanes and
all 79 frames matched HEAD. ARM64 was outside this comparison.

**2026-12-21 · Motion bounds and prepared positions optimized.** Measured clean
`b97f62c6` first with the previous Windows x64 Release recipe and the same four
sibling revisions. Local Chronicler `78e6d932` requires MemoryPack 1.22.0 and
failed restore against 1.21.4 with NU1605. Both builds used isolated copies with
Chronicler `97384a6a`.

Instrument 64 steps after 40 warmups separately from the paired runs. For 64
bodies with COM +X and no static targets, timing the prepared target position,
rotation and center validation in the root check accounted for about 19% of the
planar step and 36% of the spatial step. The source radius and root bound
together took about 7.5% and 2.9%. Resolving the target radius took another 10%
and 4%. These approximate shares include timer overhead.

| Work per 64-body step                    | Planar before → after | Spatial before → after |
| ---------------------------------------- | --------------------: | ---------------------: |
| Directed candidates                      |             396 → 396 |              396 → 396 |
| Source root bounds                       |              396 → 64 |               396 → 64 |
| Target interval bounds                   |             396 → 396 |              396 → 396 |
| Off-center trajectory positions computed |              459 → 64 |               396 → 64 |

The 459 samples include 63 ordinary planar resamples. Reuse only the last
[prepared position](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#prove-that-an-interval-is-clear).
The target still resolves its own interval bound and checks current geometry.
Rotating round targets avoid computing unused proxy padding. Spatial body
snapshots with zero offset avoid constructing a rotation basis while retaining
scale and nonzero quaternion checks. FixedMathSharp already handles that case
directly in planar math.

**Storage.** Each body now carries one inline sample, including bodies that
never rotate. Measure construction alone with prebuilt agents and colliders, 512
warmups and 2,048 samples per dimension in each of four processes (baseline,
candidate, candidate, baseline). Median allocations rose from 5,648 to 5,688 B
planar and 28,352 to 28,416 B spatial on x64. The additional 40 B and 64 B per
body are fixed. No storage grows with the number of candidates.

Repeat the 32 paired blocks above with DLL SHA-256 prefixes `9F12244BA467` and
`7C2555932C5F`. Times are pooled medians. Percentages use paired block medians
to reduce sensitivity to other work on the host.

| COM +X     | Baseline µs/step | Candidate µs/step | Paired change | With distant target |
| ---------- | ---------------: | ----------------: | ------------: | ------------------: |
| 16 circles |            254.4 |             222.0 |        −11.7% |               −9.2% |
| 16 spheres |            717.6 |             459.0 |        −35.5% |              −23.6% |
| 64 circles |          1,768.6 |           1,282.2 |        −27.4% |              −23.7% |
| 64 spheres |          5,114.9 |           2,487.8 |        −52.3% |              −37.1% |

All 64-body COM +X blocks improved. Origin +X controls ranged from −1.1% to
+1.3% and varied in both directions. Kinematic churn shifted −1.3% planar and
−19.1% spatial. Every paired hash matched and every measured warm step allocated
0 B on the current thread. Repeat the close-pair controls above with grid
maximum (16,4,16) to reduce setup time. All 960 measured first-step hash pairs
agreed. Peak allocations matched across all 192 paired blocks. Planar overlap
timing varied in both directions. Spatial medians improved 17–31% across the
three cases.

The 1,268-frame, 220-frame and 204-observation logs matched byte for byte,
including ordered contacts and both replay modes where recorded. Four new checks
passed on both builds for same-token trajectory replacement, fraction changes,
derived pivot refresh and spatial timestep changes.

**Verification.** Windows x64 passed 9,969 Release and 9,830 ReleaseLean tests
with full reported line, branch and executable method coverage. Linux x64 under
WSL passed 1,530 and 1,508 focused tests respectively. All four lanes agreed on
all 14 shared replay fixtures and all 79 frames matched `b97f62c6`. ARM64 was
outside this comparison.

**2026-12-21 · Controlled spacing sweep on `1fb4fbd4`.** Measured clean HEAD
first on Windows x64 Release, .NET 10.0.16, tiering off. Used the same local
stack as the preceding run, with FixedMathSharp `5bd231eb`, SwiftCollections
`bf4613b9`, GridForge `9c7c8035` and Chronicler `97384a6a`. The
[rotational-ccd-spacing benchmark](../../tests/Gravitas.Benchmarks/SCENARIOS.md#rotational-ccd-spacing)
uses that runtime (DLL SHA-256 prefix `575BCDA5F64B`). Set both pitches to the
same hundredth of a unit. Use four rows of 16, no static targets, one initial
step, 40 warmups and 96 measured steps per world.

In a separate build, count the dynamic IDs after removing self in each native
rotational gather and the interval nodes visited. Every ID reached the root and
none needed children. Both dimensions gave the same totals. The disposable HEAD
driver reported the upper median in µs per complete step (49th sorted time of
96). BenchmarkDotNet reports block averages. Each cell lists **COM +X / origin
+X**.

| Spacing | Directed candidates per step |     Planar µs |    Spatial µs |
| ------: | ---------------------------: | ------------: | ------------: |
|    2.00 |                    972 / 396 | 1,738 / 2,548 | 2,349 / 3,722 |
|    3.00 |                    396 / 396 | 1,188 / 3,181 | 2,461 / 3,907 |
|    3.01 |                      396 / 0 | 1,312 / 1,347 | 2,993 / 2,118 |
|    5.00 |                      396 / 0 |   1,191 / 578 | 2,274 / 2,286 |
|    5.01 |                   110.66 / 0 |   1,003 / 621 | 2,289 / 2,860 |
|    5.03 |                    20.75 / 0 |     819 / 812 | 1,674 / 2,765 |
|    5.04 |                        0 / 0 |     722 / 698 | 2,748 / 2,406 |
|    6.00 |                        0 / 0 |     427 / 568 | 1,364 / 1,854 |

Additional samples at 2.95, 3.03, 3.04, 3.10, 4.00, 4.90, 4.99 and 5.10 agreed
with the adjoining count plateaus. With a COM override, Gravitas pads each
moving origin by two arm lengths plus uncertainty. Its endpoint motion also
changes the admitted neighbors over a turn. Shifting the origin puts it at the
stationary pivot and includes the arm in the shape radius. Even with equal
counts the work differs, as offset centers require rotation. The counts explain
where extra work starts. Timings vary too much to assign a fixed cost per
candidate.

Repeat the eight listed spacings in forward and reverse order with the compiled
benchmark workload on the same HEAD runtime. Time each 96-step block outside
setup and divide by 96. At 5.00 the planar means were 1,198 / 562 µs forward and
1,316 / 570 µs reverse. Spatial means were 2,516 / 1,978 µs and 2,412 / 1,650
µs. Both orders showed a spatial gap that was absent from the first sample at
this spacing.

**Admission counterexample.** For dynamic sources without translation, cap the
extra diameter padding at twice the full interval’s midpoint motion bound for
the mass arm, only in the dynamic candidate query. Leave the target index and
static queries intact. Place two radius-½ bodies at X = 0 and X = 1, 1.2, 2,
3.1, 3.5, 4, 4.5, 5 or 5.1. Use COM +X on the continuous source, both layouts on
the discrete target, 32 Hz, maximum speed 2²³, source speed 1 and target speeds
1, 32, 201, 32,768 and 2²¹ rad/s. Across both dimensions, 28 of 180 first steps
changed authoritative results and another six changed only the cache-inclusive
hash. At 4.5 units with COM +X on both bodies, HEAD advances at ordinary speed
but stops at the start at 2²¹ rad/s. The narrower query skips the unresolved
pair. All four regression cases passed on HEAD. Both extreme cases failed with
the narrower query while the ordinary cases passed.

**Decision.** Keep the runtime unchanged. Repeat the earlier 32 paired blocks at
five-unit spacing with 64 COM +X bodies and no static targets. Moving the
existing root proof ahead of traversal shifted planar and spatial times by −1.0%
and +3.5%, respectively. Adding an axis shortcut gave −6.41% / −2.05%, but would
require a proof that the shortcut preserves the rounded distance and uncertainty
tests near their thresholds. A separate full-frame target bound cache gave −2.6%
/ −2.2%, with only 17 of 32 spatial blocks faster and 16 extra bytes per body.
None reduced broad-phase admissions safely.

**Verification.** All 32 benchmark cases reproduced the original counts and
final authoritative hashes. See [054](#spatial-free-fall-allocation-evidence)
for first-use partition growth at 2.00. Windows x64 and Linux x64 under WSL each
passed 1,534 focused Release and 1,512 focused ReleaseLean tests. All four lanes
agreed on 14 shared replay fixtures and all 79 frames matched HEAD. ARM64 was
outside this comparison.

**Remaining signal.** Defer further tuning until a host workload at these
densities exceeds its step budget. Start with the axis test if a conservative
fixed-point proof is available. Any smaller envelope must preserve unresolved
stops, full turns, clipped paths, shared-voxel stamps and
[solid containment](issue-tracker.md#grv-issue-204).

<a id="grv-benchmark-052"></a>

#### GRV-Benchmark-052 — Joint registration allocation spikes during churn

On 2026-12-19 a disposable .NET 10 Release probe on Windows x64 ran
`dotnet Probe.dll 1536` with tiering disabled. Use the
[Phase 3 burst recipe](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#articulation-costs)
to rebuild the workload. Four six-link registrations per sample, each followed
by removal, reached 32,320 issued joint IDs with at most 20 live. On `a6a90d00`
and the candidate the median and maximum calling-thread allocations were 8,480
and 1,581,392 B planar and 10,240 and 1,583,152 B spatial. Removals allocated
zero. These bursts can matter for hosts that continually replace actors. Capture
allocation stacks and peak IDs at each growth boundary and compare pre-sized
storage before changing the registration index. Signal 049 measures subsequent
fixed steps separately.

<a id="grv-benchmark-045"></a>

#### GRV-Benchmark-045 — Repeated Mixed posture pair retirement

The warm allocation is resolved in the one-trigger workload. The posture call
went from 448 B to 0 B for planar and from 488 B to 0 B for spatial. The
following fixed step allocated 0 B in both revisions.

The first exact-axis changes reduced the paired planar trigger cycle overhead
from 62–64 µs to 28–30 µs. The split follow-up found that most of the remaining
publication cost was in native and Mixed partition refresh. In that session's
matched runs, the exact cardinal solve fell from about 8 µs to about 1 µs. The
paired next-step delta fell from 18–19 µs to 8–10 µs, and the full paired
overhead fell from 35–36 µs to 24–27 µs. The complete posture request still
takes roughly 16 µs. The cycle measured 0 B of warm allocation and produced
identical raw contact and replay outputs.

The sixteen-request follow-up measured 393–443 µs in the Mixed trigger case,
331–351 µs with disjoint triggers and 124–134 µs for bounded native 2D requests
in `Both`. Warm allocation stayed at 0 B. Partition refresh dominated the
request profile. Passing the known awake state through partition insertion
matched replay and work counts, but the timing direction varied across
confirmation launches. Further tuning is deferred until a host profile shows
that a posture burst materially affects its frame budget. Use disjoint and
no-request controls when revisiting the signal.
[Batch profile, controls and timings](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#batched-posture-partition-refresh)

#### GRV-Benchmark-036 — First Dynamic Membership In A Planar Floor Partition

An eight-second ragdoll drop allocates 384 B on its first dynamic membership in
a floor-only partition. Reproduce on `d749e815` with
`verify-quality-ragdoll-duration --strict`. If representative first-touch bursts
exceed the host budget, compare first and repeated entry before choosing a
reservation policy.
[Reproduction and attribution](done/benchmark-signal-evidence.md#grv-benchmark-036--first-dynamic-membership-in-a-planar-floor-partition)

On 2026-12-19 the Windows x64 Release control measured 304 B once per planar
drop, on frame 40 at 32 Hz and 238 at 60 Hz. The complete strict reports matched
on `a6a90d00` and the Phase 3 candidate.

<a id="grv-benchmark-039"></a>

#### GRV-Benchmark-039 — First-Use Allocation In Spatial Heavy-Tip Chains

The six-pass 100:1 spatial chain allocates 3,024 B once after warmup. Run
`verify-quality-chain-duration` on `bb84d855` in either profile. If first visits
exceed the host budget, capture allocation stacks on frame 156 at 32 Hz and
frame 289 at 60 Hz and compare with repeat visits.
[Duration record](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)

On 2026-12-19 the same spatial workload allocated 2,592 B once at each of those
frames on Windows x64 Release. Planar chains allocated zero. The duration
reports matched exactly across `a6a90d00` and the
[Phase 3 candidate](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-3).

#### GRV-Benchmark-024 — Curved-Contact Workload Frequency And Step Cost

The original synthetic curved contacts cost up to 1.997 ms for one
forced-contact warm reset and step at 0 B/op. The 1,024-actor strategy scene
performed zero work in the instrumented curved paths. Use
`verify-curved-workload` as a geometry control and profile representative pair
frequency and full-step tails before selecting an optimization.
[Workloads and retained measurements](done/benchmark-signal-evidence.md#grv-benchmark-024--curved-contact-workload-frequency-and-step-cost)

The
[Phase 10 comparison](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-measurements)
on 2026-12-20 retained all 16 traces with zero warm physics allocations. The
oblique cone had the highest mean step cost at 2.212 ms on `4bda373c` and 2.017
ms with the correction. These forced contacts still leave representative
frequency open.

#### GRV-Benchmark-014 — Exact Triangle-Pair Contacts Regress Dense Concave-Mesh Throughput

Exact 64-pair concave mesh rows remain about 2.9–3.7× slower than the original
scalar controls after the retained arithmetic optimizations. Re-run the matched
mesh rows if representative dense mesh contacts exceed budget. Investigate
reducing complete exact SAT evaluations through topology or exact
classification.
[Throughput experiments and original baseline](done/benchmark-signal-evidence.md#grv-benchmark-014--exact-triangle-pair-contacts-regress-dense-concave-mesh-throughput)

The
[Phase 10 comparison](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-measurements)
on 2026-12-20 repeated the dense and contact-heavy 64-pair methods against
`4bda373c`. Both returned 64 contacts with no warm allocation. The
exact-versus-scalar cost question remains open.

<a id="grv-benchmark-040"></a>

#### GRV-Benchmark-040 — Persistent Planar BVH Topology Under Relocation

At 128 bodies the selected BVH was 4.3% slower in the measured full
relocation/query frame. Freeze one evolved scene from the documented
lane-permutation workload and compare refitted and rebuilt trees if persistent
queries materialize as a host bottleneck. Check ordered hits, witnesses,
allocations, and total rebuild cost. The
[Phase 11 control](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11-measurements)
retained the 1,224 B relocation peak on both builds.
[Reproduction and measurements](done/benchmark-signal-evidence.md#grv-benchmark-040)

<a id="grv-benchmark-041"></a>

#### GRV-Benchmark-041 — High-Hit Planar Candidate Ordering Cost

Sorting cost is an open attribution question. Start with the six
`planar-ccd-frame` controls and profile a real many-hit consumer. If repeated
bounds lookup is material, compare sorting IDs with resolving bounds once per
candidate and verify ordering, warm allocation and retained memory. The
[Phase 11 controls](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11-measurements)
preserved outputs and warm allocation across all six planar scenes. The paired
32-body medians increased, while a separate repeat overlapped baseline and 128
uniform moved in the other direction. Profile the 32-body case under controlled
load before attributing the difference to sorting.
[Reproduction and decision gate](done/benchmark-signal-evidence.md#grv-benchmark-041)

<a id="closed-signals"></a>

## Resolved Signals

Dates retain the recorded closure, which may precede the commit or package
release. Outcomes include verified fixes and documented no-further-change
decisions; historical validation is not a fresh run or release claim.

The evidence links lead to detailed reproducers, measurements, revisions,
commands and reopening criteria in the owning plans or
[archived records](done/2026-10-31-benchmark-signal-closeouts.md). Existing
signal anchors remain on the rows below.

| Signal                                                                                                                                                                                                    | Closed     | Outcome                                                                                                                                                                                                                        | Evidence                                                                                                                                 |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="grv-benchmark-054"></a>GRV-Benchmark-054 — Spatial free fall allocates on step 240                                                                                                                 | 2026-12-20 | First-use partition and trace storage grew once. Warming an interior pose moved both costs to setup.                                                                                                                           | [Attribution and reopening criteria](#spatial-free-fall-allocation-evidence)                                                             |
| <a id="grv-benchmark-048"></a>GRV-Benchmark-048 — Compound edit mass properties and clearance                                                                                                             | 2026-12-14 | Reusing mass scratch cut warm allocations by 32–36% at 32 retained parts. Transferring evaluated geometry narrowed the planar first-contact gap, and early bounds checks reduced blocked 64-edit batches.                      | [Controls, costs and reopening criteria](done/2026-12-09-runtime-compound-editing-plan.md#closeout-measurements)                         |
| <a id="grv-benchmark-047"></a>GRV-Benchmark-047 — Planar speed limiting                                                                                                                                   | 2026-12-14 | Established a baseline for corrected motion. Driving all 64 circles above the limit changed median step time from 391.0 to 412.5 µs with 0 B median warm allocation. Recheck for sustained saturation at larger counts.        | [Controls, inputs and measurements](issue-tracker.md#grv-issue-173)                                                                      |
| <a id="grv-benchmark-046"></a>GRV-Benchmark-046 — Mixed capsule slab clearance against a closed mesh                                                                                                      | 2026-12-14 | Exact edge crossings reduced 16 blocked appends from 3.51–3.56 ms to 208–219 µs. Unclipped bounds at touch reduced 16 accepted appends from 1.87–1.90 ms to 548–562 µs. Work charges and allocations were unchanged.           | [Pair checks, batches and reopening criteria](done/2026-12-09-runtime-compound-editing-plan.md#mesh-clearance-follow-up)                 |
| <a id="grv-benchmark-044"></a>GRV-Benchmark-044 — Accepted spatial posture publication allocation                                                                                                         | 2026-12-07 | Skipping empty native snapshots removes the measured 40 B per accepted spatial call. The warmed no-pair controls measured 0 B in ThreeD, Both, and Mixed.                                                                      | [Allocation follow-up](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#mixed-pair-retirement-follow-up)                    |
| <a id="grv-benchmark-043"></a>GRV-Benchmark-043 — Opt-in quadratic drag step cost                                                                                                                         | 2026-12-07 | Warm 64-body steps cost +5.09% for 3D spheres, +1.58% for 3D cuboids, +5.84% for pure 2D cargo and +3.46% for Mixed cargo versus empirical drag. Measured warmed allocation was 0 B/op.                                        | [Measurements and reopening criteria](done/2026-12-06-mass-dependent-linear-drag-plan.md#grv-benchmark-043-disposition)                  |
| <a id="grv-benchmark-042"></a>GRV-Benchmark-042 — Opt-in planar dissipation step cost                                                                                                                     | 2026-12-07 | Enabling dissipation at 64 bodies added about 98 µs per pure 2D step and 121 µs per Mixed step at Phase 2. Phase 3 found no repeatable regression in retained 3D or default-disabled planar cases. Warm allocation was 0 B/op. | [Baseline and reopening criteria](done/2026-10-16-body-dissipation-parity-and-configuration-plan.md#grv-benchmark-042-disposition)       |
| <a id="grv-benchmark-037"></a><a id="grv-benchmark-037--finite-duration-of-legacy-constraint-contact-benchmarks"></a>GRV-Benchmark-037 — Finite duration of legacy constraint contact benchmarks          | 2026-11-11 | Documented the legacy rows as finite, strained-anchor controls and established the checked duration fixtures as the supported workload reference.                                                                              | [Disposition](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-037-disposition)                            |
| <a id="grv-benchmark-038"></a><a id="grv-benchmark-038--supported-ragdoll-full-step-tails-at-60-hz"></a>GRV-Benchmark-038 — Supported ragdoll full-step tails at 60 Hz                                    | 2026-11-11 | Factored, bounded exact rounding removes the recurring spatial ragdoll overruns at 32/60 Hz in the matched host runs. Rounding, replay and warm allocations match.                                                             | [Closeout](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-038-closeout)                                  |
| <a id="grv-benchmark-035"></a>GRV-Benchmark-035 — Warm pair growth in rotated cuboid stacks                                                                                                               | 2026-11-09 | Rejects all 20 disjoint acquisitions in the mixed-load stack capture and cuts warm allocation from 66,032 B to 7,752 B.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-035)                                                              |
| <a id="grv-benchmark-034"></a><a id="grv-benchmark-034--rotated-cuboid-support-step-cost"></a>GRV-Benchmark-034 — Rotated cuboid support step cost                                                        | 2026-11-09 | Shared-frame exact levers reduce step cost with matching replay and allocations. The dense stress case remains above the 60 Hz interval.                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-034)                                                              |
| <a id="grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost"></a>GRV-Benchmark-031 — Ordinary open-mesh mixed full step                                                                             | 2026-11-01 | Certified patch/prism contacts reduce the ordinary step from 4.52 ms to 115 us at zero warm allocation; exit/group selection and small-control limits retained.                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost)                     |
| <a id="grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost"></a>GRV-Benchmark-030 — Pure 2D static population refresh                                                                      | 2026-11-01 | Exact unit-basis sampling cuts 64-static 2D full-step time by 46–52% at zero warm allocation; transform freshness and small-control limits retained.                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost)             |
| <a id="grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening"></a>GRV-Benchmark-029 — Dense mesh sweep cost                                                                              | 2026-10-31 | Certified patches/carriers and duplicate reuse cut query time by 96.6–99.9% at 2,048 triangles, with zero warm allocation; finite geometry and small-control limits retained.                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening)         |
| <a id="grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension"></a>GRV-Benchmark-028 — Mixed broad phase with an empty opposite dimension                                             | 2026-10-31 | Skipped impossible distribution while preserving index refresh and cleanup; measured empty-population steps improve 30–42% at zero warm allocation.                                                                            | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension)     |
| <a id="grv-benchmark-027--nonconvex-rotational-ccd-step-cost"></a>GRV-Benchmark-027 — Nonconvex rotational CCD step cost                                                                                  | 2026-10-31 | Deferred exact contact materialization cuts measured cone steps by 59–64% and the pressed-capsule episode by 65%, at zero warm allocation; conservative progress limits remain documented.                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-027--nonconvex-rotational-ccd-step-cost)                          |
| <a id="grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation"></a>GRV-Benchmark-032 — First isolated 2D pair-owner deactivation allocation                                              | 2026-10-30 | Removed first-lookup boxing in SwiftCollections; cold collection queries and unchanged 2D teardown allocate zero bytes.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation)        |
| <a id="grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost"></a>GRV-Benchmark-026 — Initial generic convex mesh contact cost                                                           | 2026-10-30 | Deferred GJK witnesses and certified whole-patch sweeps reduce measured contact costs while retaining query tolerances and zero warm allocation.                                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost)         |
| <a id="grv-benchmark-025--debug-ragdoll-steady-state-allocations"></a>GRV-Benchmark-025 — Debug ragdoll steady-state allocations                                                                          | 2026-10-30 | Restored the warmed ragdoll guard; current runs allocate zero, while the historical 4.3 MB signal remains unattributed.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-025--debug-ragdoll-steady-state-allocations)                      |
| <a id="grv-benchmark-018--complete-trianglecylinder-contact-cost"></a>GRV-Benchmark-018 — Complete triangle/cylinder contact cost                                                                         | 2026-10-06 | Reduced exact triangle/cylinder costs through reciprocal-chart and opposite-direction reuse; warm allocation remains zero.                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-018--complete-trianglecylinder-contact-cost)                      |
| <a id="grv-benchmark-019--complete-trianglecone-contact-cost"></a>GRV-Benchmark-019 — Complete triangle/cone contact cost                                                                                 | 2026-10-06 | Reduced complete triangle/cone costs through measured exact-geometry refinements; scene-capacity evidence remains experimental.                                                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-019--complete-trianglecone-contact-cost)                          |
| <a id="grv-benchmark-020--complete-capsulecircle-slab-contact-cost"></a><a id="capsule-rim-cost-relationship-grv-benchmark-020-and-021"></a>GRV-Benchmark-020 — Complete capsule/circle-slab contact cost | 2026-10-05 | Reduced exact capsule/circle-slab costs through shared root and output refinements; warm allocation remains zero.                                                                                                              | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-020--complete-capsulecircle-slab-contact-cost)                    |
| <a id="grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost"></a>GRV-Benchmark-021 — Complete capsule/stadium-slab curved contact cost                                                     | 2026-10-05 | Reduced exact capsule/stadium-slab costs with root isolation and certified-sign refinements; warm allocation remains zero.                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost)            |
| <a id="grv-benchmark-023--circle-workload-partition-and-grounding-scaling"></a>GRV-Benchmark-023 — Circle workload partition and grounding scaling                                                        | 2026-10-04 | Retained partition, grounding and 2D gathering improvements; published scaling costs support the no-further-change decision.                                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-023--circle-workload-partition-and-grounding-scaling)             |
| <a id="grv-benchmark-022--exact-pure-2d-circle-contact-cost"></a>GRV-Benchmark-022 — Exact pure-2D circle contact cost                                                                                    | 2026-10-02 | Retained the exact 2D circle contact owner after shared normalization improvements; partition and grounding scaling has a separate closeout.                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-022--exact-pure-2d-circle-contact-cost)                           |
| <a id="grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs"></a>GRV-Benchmark-012 — Mixed discrete broad-phase allocation at 32 pairs                                                    | 2026-08-04 | Corrected benchmark lifecycle and layout; independent rotational and broad-phase controls reproduce zero warm allocation.                                                                                                      | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs)           |
| <a id="grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans"></a>GRV-Benchmark-017 — Mixed public sweep traversal on extreme sparse-grid spans                                    | 2026-08-04 | Adopted GridForge's two-tier active-grid index, removing extreme sparse-span traversal cost while retaining deterministic query order.                                                                                         | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans)   |
| <a id="grv-benchmark-013--mesh-scale-rebuild-allocation"></a>GRV-Benchmark-013 — Mesh scale rebuild allocation                                                                                            | 2026-08-03 | Builds convex support topology once and refits mesh scaling transactionally; measured subdivision allocation falls to zero.                                                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-013--mesh-scale-rebuild-allocation)                               |
| <a id="grv-benchmark-015--exact-3d-contact-response-ordinary-throughput"></a>GRV-Benchmark-015 — Exact 3D contact-response ordinary throughput                                                            | 2026-08-03 | Improved exact 3D contact-response throughput with aligned-frame anchors, retaining zero warm allocation.                                                                                                                      | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-015--exact-3d-contact-response-ordinary-throughput)               |
| <a id="grv-benchmark-016--exact-canonical-obb-ordinary-throughput"></a>GRV-Benchmark-016 — Exact canonical OBB ordinary throughput                                                                        | 2026-08-03 | Improved canonical OBB throughput by reusing one exact relative-frame kernel per relation.                                                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-016--exact-canonical-obb-ordinary-throughput)                     |
| <a id="grv-benchmark-011--physics-material-combine-numeric-hardening"></a>GRV-Benchmark-011 — Physics-material combine numeric hardening                                                                  | 2026-07-13 | Hardened material averaging and geometric-mean edge cases without a credible measured response regression.                                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-011--physics-material-combine-numeric-hardening)                  |
| <a id="grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost"></a>GRV-Benchmark-010 — Checked mesh scale and thin-shell cache cost                                                              | 2026-07-12 | Retained checked linear-time mesh rebuilding and cached validated shell/volume properties; repeated reads allocate zero.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost)                |
| <a id="grv-benchmark-009--replay-hash-collider-id-churn-scaling"></a>GRV-Benchmark-009 — Replay hash collider-ID churn scaling                                                                            | 2026-07-05 | Replaced ID-peak replay scans with reusable collider slots, dense live traversal and canonical replay ordinals.                                                                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-009--replay-hash-collider-id-churn-scaling)                       |
| <a id="grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation"></a>GRV-Benchmark-008 — Pure 2D response position-correction repartition allocation                                | 2026-06-28 | Reuses retained partitions and GridForge's inline partition storage for allocation-free response repartitioning.                                                                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation) |
| <a id="grv-benchmark-005--swiftcollections-sort-hot-path-allocation"></a>GRV-Benchmark-005 — SwiftCollections sort hot-path allocation                                                                    | 2026-06-24 | Adopted SwiftCollections allocation-free sorting and sorted-key APIs; removed Gravitas's sorting workaround.                                                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-005--swiftcollections-sort-hot-path-allocation)                   |
| <a id="grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal"></a>GRV-Benchmark-006 — Mixed mesh finite-slab triangle scaling signal                                                          | 2026-06-24 | Added mesh candidate diagnostics and scaling controls; ordered lower-bound candidates improve convex-source mesh sweeps.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal)              |
| <a id="grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry"></a>GRV-Benchmark-001 — Pure 2D dynamic CCD candidate asymmetry                                                                        | 2026-06-23 | Introduced planar CCD candidate indexing and avoided mixed indexing in pure 2D mode.                                                                                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry)                     |
| <a id="grv-benchmark-002--3d-shape-exact-false-positive-cost"></a>GRV-Benchmark-002 — 3D shape-exact false-positive cost                                                                                  | 2026-06-23 | Uses exact-source sweeps before conservative sphere fallback for non-sphere static CCD movers.                                                                                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-002--3d-shape-exact-false-positive-cost)                          |
| <a id="grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal"></a>GRV-Benchmark-007 — 3D dynamic shape-exact BDN allocation signal                                                              | 2026-06-23 | Added exact-sweep bounds rejection to remove the dynamic false-positive allocation/time scaling signal.                                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal)                |
| <a id="grv-benchmark-003--3d-full-runtime-ccd-allocation"></a>GRV-Benchmark-003 — 3D full-runtime CCD allocation                                                                                          | 2026-06-23 | Adopted GridForge's caller-owned, allocation-free line tracing for full-runtime CCD.                                                                                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-003--3d-full-runtime-ccd-allocation)                              |
| <a id="grv-benchmark-004--grounding-raycast-probe-allocation"></a>GRV-Benchmark-004 — Grounding raycast probe allocation                                                                                  | 2026-06-23 | Applied the same tracing fix to eliminate automatic grounding-ray allocation.                                                                                                                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-004--grounding-raycast-probe-allocation)                          |

### Spatial free fall allocation evidence

On Windows x64, the
[Phase 8 falling case](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8-costs)
allocated 3,888 B on step 240 in both `6cf88498` and the grounding changes. The
planar control stayed at 0 B after warmup. Starting the sphere ⅖ unit higher hid
the spike in the original 296 steps.

**Reproduction on `30fedd31`.** Build Release with `UseLocalLsfStack=true`
(GridForge `9c7c803`, SwiftCollections `bf4613b`, FixedMathSharp `5bd231e`,
Chronicler `c3158ce`). The disposable Phase 8 host ran on .NET 10.0.16 with
`$env:DOTNET_TieredCompilation='0'` and `dotnet Gravitas.Benchmarks.dll` from
its own output directory. Use the Phase 8 grid and a single awake radius-½
sphere with local offset +Y. Drop it from body Y = 3 at 240 Hz with unit
gravity, no floor and sleep disabled. Count calling-thread bytes around each
Simulate and LateSimulate pair for 860 steps. Separate first-step startup from
later peaks. Automatic and manual grounding gave the same two peaks. Starting at
Y = 3.4 moved them to steps 322 and 402.

| Step | Bytes | What grew                                                                                                                                               |
| ---: | ----: | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
|  240 | 3,888 | Occupied voxels rose from 18 to 27. Nine new partitions used 1,152 B and their first dynamic and awake memberships used 2,736 B.                        |
|  339 | 2,608 | Padded search candidates rose from 27 to 36 while occupancy held at 27. The results list grew from 32 to 64 slots and the duplicate set from 32 to 128. |

A separate instrumented build traced both to LateSimulate through
`PrepareCollisionPartitions` and `PartitionCoveredVoxels`. The first cost split
between `RentPartition` and `AddObject` in `PartitionVoxel`. The second came
from GridForge's resident coverage trace. The table uses full-step totals from
the unmodified build. Five later crossings added 45 previously unseen voxels at
0 B. Retained partitions stayed at 27. Two more 860-step drops after
`ResetPosition` in that world allocated 0 B on every step.

**Setup control.** Before stepping, call `ResetPosition` at Y = 2.49 and return
to the spawn pose. This moved only the first allocation into setup. Using Y =
1.99 moved all 6,496 B into setup and left steps 2–860 at 0 B. First-step
startup still allocated. Both results held at X = 0 and at X = 4. Only the
latter warmed voxels outside the fall path. All four controls matched the
original replay hash on every frame in a separate comparison.

**Decision.** Close as first-use growth. Hosts can
[warm both capacities](../site/guides/WORKLOAD_TUNING.md#warm-moving-bodies-near-grid-edges)
during scene setup. Reopen if an equal workload allocates again with capacity
retained, or if a representative first-use burst exceeds the host budget.

**2026-12-21 · Orbit control.** On `1fb4fbd4` use [053](#grv-benchmark-053) with
two-unit spacing. Both spatial layouts allocated 41,472 B on step 84 (one
initial step, 40 warmups and measured step 43). Separate calling-thread counters
around partition rental and dynamic insertion attributed 12,288 B to 96 new
partitions and 29,184 B to first memberships. At 2.20 units, step 135 added nine
partitions and 3,888 B. Neither peak recurred through step 461. The reopening
criteria above still apply.

## Watch Items

- **Fresh-context 256-actor planar tails.** Three of 320 active frames exceeded
  16.67 ms in one of five fresh processes, with a 42.45 ms maximum. The warmed
  soak recorded zero misses in 20,480 frames. If misses recur under matched host
  conditions, repeat `verify-strategy-2d` in fresh processes and collect
  frame-level timing, work counts and allocation evidence around the affected
  stages.
  [Baseline and soak record](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#baseline-frame-captures)
- **Sixteen awake rotated stacks.** All 768 six-pass homogeneous steps per side
  in the final #038 retake exceeded 16.67 ms despite matching support and zero
  warm allocation. No 2/6/12 setting met the interval in every earlier launch,
  and two passes lost support in the mixed-load control. If representative
  density exceeds the host's reserved budget, follow [#034](#grv-benchmark-034)
  and isolate the six-pass compact-normal rejections with equal-work replay and
  support checks. Mixed-load membership and scratch growth has its own
  recurrence condition in [#035](#grv-benchmark-035).
  [Density sweep](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#sustained-rotated-stack-density)
  ·
  [#038 retake](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-038-closeout)
- **Long-duration heavy-tip chain travel.** The six-pass 2D and 3D controls
  reach about 1.146–1.151 units against the provisional one-unit tip travel
  bound at 32 and 60 Hz. Anchor gaps and the input-work energy bounds hold. If a
  host needs a tighter travel bound, compare axial and lateral travel with
  actual anchor separation and a zero-input control. The unrestricted chain can
  move about its pinned root.
  [Duration quality results](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)
- Mixed full-runtime CCD rows were heavier than pure 2D or pure 3D rows at
  `1024` bodies. This is expected because mixed mode exercises both dimensions
  and the mixed broad phase. Revisit if the gap grows after the 3D allocation
  RCA or if mixed CCD becomes an immediate release-critical target.
- Pure 3D swept-sphere dense mesh target rows are visible through
  `MeshQuery3DTriangleScalingBenchmarks` and still scale linearly with triangle
  candidate volume: `550.1 us`, `2.145 ms`, and `8.638 ms` at `128`, `512`, and
  `2048` triangles. The lower-bound ordering optimization was adopted only for
  convex-source sweeps against concave mesh targets, where it proved a real
  bottleneck reduction. Revisit swept-sphere mesh pruning if host workloads need
  many analytic sphere casts against dense single-mesh colliders rather than
  partitioned/decomposed mesh geometry.
- Benchmark publishing, external baseline storage, CI gating, and host-visible
  CCD counters are tracked in
  [`2026-06-21-benchmark-publishing-and-ccd-diagnostics-plan.md`](2026-06-21-benchmark-publishing-and-ccd-diagnostics-plan.md).
