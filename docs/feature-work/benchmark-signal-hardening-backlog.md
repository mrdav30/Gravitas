# Benchmark Signal Hardening Backlog

Track independently actionable performance, allocation, scaling and evidence
concerns. Send correctness defects to the [issue tracker](issue-tracker.md).
See [Active Coordination](feature-work-overview.md#active-coordination) for
the work order across plans.

## Intake Rules

- Keep experiments, rejected alternatives and phase results in the owning
  plan. Add a signal when a measured problem needs an independent decision,
  follow-up or reopening condition. This applies whether the problem predates
  the plan or emerges during it. Update an existing signal for another cause
  of the same miss. Resolve any regression introduced by a change within
  that change.
- Assign the next permanent `GRV-Benchmark-NNN` ID. The next ID is
  `GRV-Benchmark-064`. Keep IDs and anchors through promotion and closure.
- Require a benchmark, profiler trace, allocation guard, or repeated validation
  run. Record the revision, profile, command, affected workload, measurements,
  impact, and smallest experiment that could change the decision. Link the
  exact plan section for details. Summarize the current evidence, conflicting
  results, owner and decision here. Keep standalone recipes for findings
  without a detailed owning record.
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

**2026-12-30 review.** Follow [Active Coordination](feature-work-overview.md#active-coordination).
Isolate the intermittent Linux allocation failure in 063 alongside
058. Finish 058, 059 and 057, then check 061 with the integrated host.
Parity Phase 14 retains 049–051. The separate NativeAOT plan owns 062
after those closeouts. Earlier measurements link to the full records before
consolidation. They are also available locally with
`git show 3d321e84:docs/feature-work/benchmark-signal-hardening-backlog.md`.

<a id="grv-benchmark-058"></a>

#### GRV-Benchmark-058 — Dense melee exceeds the physics budget in both dimensions

[Phase 8](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Melee commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)

**Active · 2026-12-31.** In two [16,000-tick runs](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#sustained-melee-512)
on `433693fa`, rehearsed spatial strike p99 reached 10.90 and 10.94 ms
at 512 bodies. Clashes exceeded 10 ms on 99 and 35 of 250 attempts.
Across six paired planar runs (96,000 ticks per build), changing only
the processed-set hash reduced mean physics per encounter from 143.34
to 128.81 ms. Clashes over budget fell from 324 to 226 out of 1,500.
Clash p99 stayed near 12.8 ms. Scenario overruns fell from 14 to 10
but worst recovery grew from three ticks to five. Both dimensions
matched replay and allocated zero physics bytes after the opening
encounter. Exclude the [failed 256-body launch](issue-tracker.md#grv-issue-215)
from the discarded early lookup experiment.

Against `5527d590`, [spatial culling](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-culling)
skipped 508 of 762 distance-step calculations and 508 velocity magnitudes
per clash, strike and hold tick. All 16,000 replay rows matched HEAD.
Over four pairs, clash misses fell from 30 to 21 out of 1,000.
Scenario overruns rose from zero to two. The second process was faster
in every pair, so the effect on whole fights remains uncertain.

Against `cd60337b`, [spatial partner filtering and refinement](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-refinement)
reduced full contact preparations from 5,864 to 1,404 at the clash.
In two rehearsed 512-body comparisons, clash p99 fell from 10.43
to 8.63 ms across 500 clashes per build. Physics misses fell from
20 to 5 in 32,000 ticks with no scenario overruns. The size of the
gain varied with CPU load. Both builds matched replay and allocated
zero recurring physics bytes. Cold physics misses rose from 1,395
to 1,469 across 24 pairs, with 12 wins in each direction. At 1,024
both builds overran the scenario budget on the second strike scan
in every short run.

Against `48c5309a`, [planar response and cleanup](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-refinement)
cut mean physics per 512-body encounter from 104.09 to 87.08 ms.
Clash p99 fell from 7.91 to 6.57 ms over 500 clashes per build. Two
hold ticks missed 10 ms on HEAD and one clash missed with the change.
Neither build exceeded 31.25 ms in 32,000 ticks or allocated after
the first encounter. The short 512-body shared fight improved on
physics in 21 of 28 pairs but recorded three scenario overruns on
targeting ticks against zero on HEAD.

Against `05ce8445`, [targeting](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-targeting)
reduced short planar scenario p99 from 26.00 to 22.27 ms at 512
and 51.81 to 32.22 ms at 1,024. All five remaining 1,024-body misses
came before the first scan. Rehearsed 3D scenario p99 with the
FixedMathSharp projected sphere change fell from 25.41 to 22.44 ms
at 1,024. Physics still exceeded 10 ms on 606 of 2,048 ticks.

On `896546c4` the same proposal eliminated nine scenario overruns
in 24 shared planar fights at 512. Physics misses rose from 28 to 88
there and from 11 to 35 in eight split fights. At 1,024, starting
without rehearsal, planar scenario misses rose from 91 to 99 in
3,072 ticks. The owner provisionally accepted these early execution
costs on 2026-12-31 for the targeting gains. The solver is unchanged.
The [matched scalar recheck](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-scalar-recheck)
on `fb518366` still showed 23 / 205 physics misses in 24 short
shared fights with targeting off / on. Split misses fell from 19 to
16 and cold 1,024-body scenario misses from 88 to 67. In one world
at 512, encounters two and three accounted for 53 of 59 extra physics
misses. The rehearsed checks stayed inside both budgets at 512.
Keep acceptance provisional while Gravitas investigates that early
cost. Reassess if it persists into later encounters, recovery worsens
or sustained gains disappear.
Exclude the [failed candidate collection run](issue-tracker.md#grv-issue-216)
on the committed control. [Both investigations](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-incident-checks)
closed as unreproduced. A recurrence takes priority over timing work.

The [early hold comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-early-holds)
on `49b578b5` reproduced the 512-body cost in two sets of eight pairs.
With old targeting / HEAD, holds without scans in encounters two and
three exceeded 10 ms on 20 / 76 and then 69 / 91 of 192 ticks.
At 32 Hz the counts were 5 / 4 of 96. All eight paced launches
paid for compilation on frame 156. The combined solver reduced
paced physics misses across both encounters from 12 to 6, but
unpaced scenario p99 rose by 1.19 and 2.02 ms in two 512-body
series. That standalone solver experiment was set aside.

Against `49b578b5`, [planar distribution and response](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-melee-distribution)
reduced sustained physics time by 34% at 512 and 40% at 1,024.
Across 32,000 ticks at 1,024, physics misses fell from 1,038 to
173 with no candidate scenario overruns or recurring allocations.
Impact still missed 10 ms on 164 of 500 ticks. With listeners,
two scenario misses in one rehearsed launch did not repeat.

The owner provisionally accepted the startup spikes on 2026-12-31.
Unpaced second impact cost 3–5 ms more at 512. The second approach
and impact at 1,024 missed 31.25 ms on 7 / 14 of 28 ticks per build.
At 32 Hz neither build missed in encounters two or three. Reassess
if the extra misses persist at game cadence, reach later play,
extend recovery or erase the sustained gains. Track first approach
and memory under [061](#grv-benchmark-061).

**2026-12-31 · Spatial contacts.** Against `aece0034`, the
[FixedMathSharp comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-dispatch)
halved floor contact time during a 1,024-body clash. With rehearsal,
physics fell 9.5% over two 32-encounter pairs. Physics misses fell
from 1,080 to 571 in 4,096 ticks. Every impact exceeded 10 ms
(median 15.00 ms). The two scenario misses on each build were first
impacts. At 512, physics fell 8.1% with one new 10.13 ms opening
approach and no scenario misses.

Without rehearsal, mean physics time over 12 encounters fell 6.4%.
Median impact still took 19.94 ms.
Scenario misses fell from 91 to 89 across four pairs, but encounters
two and three rose from 13 to 17. Physics p99 rose from 47.53 to
53.01 ms across all ticks. Retain first-use tracking under
[061](#grv-benchmark-061). Across four more three-encounter
pairs, second and third encounter misses instead fell from 19 to 12.
Keep the short planar shared-front checks at both sizes. The first
16 pairs at 1,024 took 180 / 201 ms total physics per fight. Eight
lower-load pairs took 158 / 161 ms. At 32 Hz both builds met the
scenario ceiling in planar encounters two and three. Repeat the
second spatial approach and impact together. In three of four
lower-load 32 Hz pairs the spike shifted from frame 81 to 80.
Recheck NativeAOT spatial targeting spikes at frames 146 and 150. The
worst recovery stretched from two to ten ticks in one run.

**2026-12-31 · [Spatial warm starts](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-warm-start).**
Against `e3ea74b4`, four warmed 32-encounter pairs at 1,024 cut
physics misses from 598 to 545 across 8,192 ticks. Every last
approach and impact still exceeded 10 ms. Both builds missed three
scenario deadlines, all on the first clash. At 512 neither budget
was exceeded across two pairs. Windows x64 NativeAOT still missed
15 targeting ticks at 1,024, down from 17.

**2026-12-31 · [Spatial targeting](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-targeting).**
Against `b8067cd0`, planar tree visits per round fell from 826,774
to 107,464 with identical ordered hits. Twenty paced pairs at 1,024
cut median frame 82 from 35.14 to 25.03 ms. Encounters two and
three missed 30 → 0 scenario deadlines. The earlier shift to
75–76 disappeared. Four Windows x64 NativeAOT pairs cut targeting
misses from 28 to zero. Across two sets of 8,192 rehearsed ticks,
scenario p99 fell from 18.68 to 15.02 and 19.14 to 14.85 ms.
Physics misses moved both ways. Every last approach and clash
still exceeded 10 ms. Across twelve NativeAOT pairs at 512,
scenario p99 fell 12.14 → 10.40 ms but misses rose 1 → 4.
Recheck launch order and thread cycles during the third clash
at frames 145–151. Neither revised cluster allocated.

**2027-01-01 · [Spatial approach and clash](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-clash).**
Against `4175c049`, resolving cell members once, ordering voxel runs
and simplifying inelastic refinement reduced later approach and clash
medians at 1,024 from 15.09 / 19.41 to 14.10 / 17.87 ms. Both
still exceeded 10 ms every time. Across eight rehearsed pairs,
scenario misses fell 22 → 16 and longest recovery rose 4 → 5 ticks.
At 512, later clash physics misses fell 23 → 13. Both 16,000-tick
replays matched. The original Windows
[pair exit](issue-tracker.md#grv-issue-217) and
[floor support failure](issue-tracker.md#grv-issue-218)
[closed as unreproduced](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-incident-checks).
Exclude the incomplete comparisons and reopen on recurrence.

**2027-01-01 · [Island traversal](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-distribution-compilation).**
The dispatch and solver revision reduced rehearsed 1,024-body
physics misses 357 → 292 across four pairs. All 116 later clashes
per build still exceeded 10 ms. At 512, four physics misses in two
launches near tick 1,360 did not repeat in four more pairs. Retain
the 520-tick rehearsal and 32-encounter control.

**Next.** Separate lever, axis and mass checks from later velocity updates.
Compare against the next targeting tick. Match recording capacity at
both sizes. Keep 75–76 and 82 as [startup controls](#grv-benchmark-061).
Retain the planar controls, 256 and 512, both fronts, all six passes, support,
displacement, ordered hits and replay. Keep [first use](#grv-benchmark-061)
and the intermittent 24,624 B allocation separate.

The [scan-cell handoff](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#standalone-physics-controls)
and [island refinement](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-refinement)
reduced sustained pressure. The [512-body comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-impact)
identified repeated spatial contact work and planar candidate sorting.
[Refinement and ordering](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-refinement-cost)
and [central response](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-central-response)
reduced repeat clashes in both dimensions.

Against `8dbdf7e3`, [velocity and motion refresh](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-motion)
reduced default-runtime repeat clash medians from 9.30 to 8.32 ms
spatial and 8.92 to 8.32 ms planar. Clash misses fell from 32 to 21
and 31 to 29 out of 90. Repeat physics allocated zero bytes.

**Earlier comparison.** Across all 5,760 repeat ticks per build and dimension,
misses rose from 163 to 201 spatial and 171 to 200 planar. Early strike
and hold ticks account for most of the increase. At 32 Hz the
repeat physics misses fell from 23 to 18 spatial and 16 to 14 planar
out of 1,280. The [matched-clock comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#early-combat)
on `199f1fdb` found fewer thread cycles during the second strike and
hold with scheduled ticks in both dimensions. Retain the
[longer reference](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#repeated-melee).

[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-058)

<a id="grv-benchmark-063"></a>

#### GRV-Benchmark-063 — Intermittent allocation in the spatial link pool guard

**Active · 2026-12-30 · Gravitas validation.** On Linux x64 under WSL,
the [1,024-collider replacement test](../../tests/Gravitas.Tests/Colliders/ColliderRuntimeStateTests.cs)
measured 24 B instead of zero while reacquiring pooled holder links.
At `48c5309a` the same ReleaseLean selection passed all 1,581 tests,
then failed only this guard on the second run. The same failure occurred
while verifying [planar melee](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-refinement).
This is distinct from the earlier 24,624 B variation.

Use the linked comparison's CI sources and repeat in fresh test processes
with the default JIT and no coverage collector.

```sh
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj -c ReleaseLean -p:UseLocalLsfStack=true --filter 'FullyQualifiedName~Physics2D|FullyQualifiedName~CollisionResponse2D|FullyQualifiedName~ContactNormalImpulse2D|FullyQualifiedName~ContactManifold2D|FullyQualifiedName~ColliderRuntimeStateTests|FullyQualifiedName~WarmStart|FullyQualifiedName~StaticSurfaceContinuityContract2D|FullyQualifiedName~SharedReplayFixtureTests'
```

**Next.** Compare the selection with
`SpatialPool_ShouldReuseCompactLinksAcrossWholeFormationReplacement`
alone. Count pool misses and locate the first allocating iteration
before deciding whether the source is storage or measurement. Keep
the zero-byte guard and verify both profiles before closing.

<a id="grv-benchmark-059"></a>

#### GRV-Benchmark-059 — Projectile impacts exceed the 32 Hz physics budget

[Phase 8](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Volley commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz)

**Active stretch target.** Compare `volley-3d 1024 sync continuous` with
512 shots at 32 Hz. Against `798c3cf7` the [sustained comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-density)
reduced median repeat impact physics from 13.59 to 13.17 ms at 1,024
and 7.13 to 6.96 ms at 512. Repeat impacts allocated zero bytes.
All 152 reference repeats at 1,024 exceeded 10 ms. One short 512-shot
run reached 10.26 ms. The [previous solver trial](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-impact-profile)
gave mixed complete-step results.

In the [motion refresh comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#melee-motion)
against `8dbdf7e3`, the short 512-shot default-runtime control missed
44 → 90 physics ticks across twelve runs. A separate six-run check
also had more misses despite a lower median total. With tiering off,
both builds stayed under budget. In sustained play, repeat misses
fell from 160 to 143 out of 2,304. The [early execution check](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#early-combat)
found different code running in fresh and third-world volleys.
Keep both controls. Check warmed launch through retirement and the cost
of copying short dense voxel rows at both sizes.

With tiering disabled in the [regional control](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#physical-size-of-a-scan-cell), `sync auto` impacts on coarse
voxels slowed even as allocation fell. Shrinking the scan edge from
eight voxels to one restored the old peak dynamic count at 1,024
(576 → 128). It increased retained memory. With normal compilation the
1,024-shot impact median varied by launch, with a 50.74 ms maximum
on 8³ in the repeat. Keep the regression open.
Repeat both policies at fixed geometry before changing layout defaults.

Recount the original 18,432 voxel visits separately from scan-cell
lookups, repeated candidates and unique checks. Preserve the 768 hits
and 256 misses at 1,024 and measure both sizes from launch through
retirement. Use the [Phase 9](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-9) controls to separate
first-launch capacity from repeated impact cost at both sizes.
Keep first gameplay use under [061](#grv-benchmark-061).
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-059)

<a id="grv-benchmark-057"></a>

#### GRV-Benchmark-057 — Replacing a formation in one tick can exhaust the scenario budget

[Phase 8](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Scale commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)

Run `scale-formation-2d 2048 shared mass 8` and [repeated replacement](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#replacing-a-sleeping-army).
At 32 Hz on `ce0ed519`, whole replacement exceeded 31.25 ms on 15 of
50 ticks. Four batches of 512 missed one of 200. Both schedules allocated
about 372 MB per launch, including host construction.

Compare fresh construction with reuse. Separate retirement, registration,
next wake and recovery while preserving order and query load. The
[056 comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#formation-layouts)
found zero physics bytes on frames 138–144 at 512 on unit voxels.
The spatial pool removed replacement wake allocations through 1,024.
Command entry at 1,024 took longer in all four default pairs even
though total scenario time through wake improved. Profile both.
Keep the earlier physical grid as a separate control. Check march allocation of 477,784 bytes at 20 Hz versus 75,304
at 30 and 32 Hz before recommending a rate.
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-057)

<a id="grv-benchmark-061"></a>

#### GRV-Benchmark-061 — First gameplay actions stall after initial warmup

[Phase 9](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-9) · [Session commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)

On Windows x64 Release `ce0ed519`, two cycles of `sustain measure volley-2d`
at defaults gave first impacts of 129.22 / 110.11 ms and second impacts of
57.08 / 45.24 ms against 31.25 ms. [Cold traces](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#first-gameplay-action)
on `669a7ab9` with tiering off attributed 415.31 of 425.47 ms to compilation
on the stepping thread. Arena probes linked a 24,624-byte allocation
to cast-cache growth. Keep it in cold totals. The same-sized volley
difference needs a separate trace.

With the extended benchmark driver and unchanged `c4989ab1` runtime,
[rehearsing 16 volleys](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#volley-tiers)
at defaults cost 2.37–3.13 seconds of loading. Seven of eight impacts
still exceeded 10 ms physics, even though the scenarios met 31.25 ms.

On `c6e8fb17`, [one rehearsal](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-9) reduced first planar
impact from 52 to 7 ms on Windows and 45 to 7 ms on WSL. Both spatial
sizes still exceeded 31.25 ms after one volley at runtime defaults.
In the [512-shot follow-up](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#early-combat)
on `199f1fdb`, rehearsing 16 volleys in one disposable world kept all
2,560 unpaced physics ticks within budget but cost seconds of loading. Turning off Quick JIT helped
early volleys while increasing later melee costs. Trace the 24,624 B
spread in load allocation before assigning it to a specific cause.
In [Phase 10](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10) verify first and later deadlines,
loading time and memory on the shipping host. Keep runtime policy
with the host and warmed volleys under [059](#grv-benchmark-059).

In the [planar melee comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#planar-melee-distribution)
against `49b578b5`, the first 256-body approach before contact took
about 1.8 ms longer in both unpaced series. Candidate storage grew
later, increasing that tick by 102,232 B. Compare first contact
and loading together at 256, 512 and 1,024. Keep encounters two
and three with [058](#grv-benchmark-058).

In the [spatial contact comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-dispatch)
against `aece0034`, the highest opening debt at 1,024 bodies rose
from 733 to 764 ms at full speed and from 531 to 699 ms in the first
32 Hz comparison. Both paced builds missed 63 opening scenario
deadlines across four launches. Four further 32 Hz pairs under
lower load reversed the debt increase (505 / 489 ms) with 58
opening misses per build. Recheck the distribution of opening
costs, recovery, tier transitions and background load together.

In the [warm-start comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-warm-start)
against `e3ea74b4`, eight spatial 32 Hz pairs at 1,024 missed 114 /
116 opening deadlines. Peak opening debt was 440 / 482 ms. In the
next encounter every launch missed frame 82. Compare simulation
thread time, background compilation and work outside physics on
that targeting tick before attributing the delay. Without pacing,
physics time in encounters two and three rose in 18 of 22 short
comparisons (+0.11 ms per tick, 734 / 761 physics misses and
51 / 49 scenario misses). It fell in five of eight longer pairs.
The owner provisionally accepted the short startup cost of `b8067cd0`
under 061. Reopen before a startup capacity claim or if the slowdown
repeats at 32 Hz or after rehearsal.
Repeat those startup windows with tier and scheduling traces,
retaining uninstrumented and single-change controls.

**2026-12-31 · [Targeting follow-up](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-targeting).**
Three instrumented pairs put synchronous compilation during frame 82
physics at 6.27 → 0.50 ms. Commands still compiled for about 9 ms.
The first proposal moved seven misses to 75–76. After revising the
tree and keeping motion and refresh out of the compiled loops,
twenty 32 Hz pairs at 1,024 had no misses in encounters two and three.
Worst backlog fell from 451 to 298 ms. Opening misses rose 287 → 298,
including 4 → 10 at frame 33, an ordinary hold. Both ten-pair sets
showed the increase. Physics misses across all three encounters rose
1,122 → 1,214. On 2027-01-01 the owner accepted retaining this
revision provisionally. Recheck before claiming startup capacity.
Hold recording capacity fixed. In a separate probe, enlarging the
results buffer alone triggered a generation-2 collection during the
first clash on both builds. In six traced launches the variation on
frame 33 preceded compilation of `SleepIslands.Begin`. Measure motion,
distribution, response and scheduling before that pass over frames
27–37. Retain frames 75–76 and 82.
Recheck short planar split 512 and shared 1,024 after two verification
worlds. Scenario p99 rose from 14.22 to 15.65 and 16.51 to 19.05 ms
respectively. No scenario deadline was missed in these controls.

**2027-01-01 · [Spatial clash](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-melee-clash).**
Against `4175c049`, 20 paced 1,024-body launches improved total
scenario time in 18 pairs but misses rose 302 → 303. Median physics
rose 66.82 → 71.83 ms on frame 17 and 19.87 → 23.65 on 75.
The short three-world control added four shared and two split
scenario misses on frame 16. Frame 17 added seven physics misses
at 256 split and two at 512 shared. Two traces caught synchronous
compilation of `DistributeCandidates` on frame 17.
Retained provisionally for review on 2027-01-01. Revisit before
claiming startup capacity or if the extra misses repeat after
rehearsal or extend into later encounters.

**2027-01-01 · [Spatial distribution](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#spatial-distribution-compilation).**
The dispatch-only prototype slowed frames 24–28. With island traversal
revised as well, median compilation on the stepping thread fell
170.70 → 153.77 ms over three encounters. Against `0a792ccd` at
1,024, the revised build improved frames 16–17 and 73–82 in all
20 paced pairs. Full scenario p99 fell 73.74 → 69.23 ms, but physics
misses rose 907 → 973. Both missed 284 scenario deadlines. Two
misses moved to the last hold on frames 97 and 161. Unpaced
scenario misses fell 281 → 261 but p99 rose 90.29 → 96.65 ms.
The owner provisionally accepted this revision for review on
2027-01-01. Keep 061 open through the host check.

**Unpaced follow-up.** Isolate frames 16–18. They account for all
39 ticks at or above p99 on each build. Repeat both launch orders.
The two sets disagreed on the direction of the p99 change.
In eight more launches per build p99 fell 86.36 → 84.22 ms.

**Paced follow-up.** On frame 47 physics misses rose 0 → 12.
Three traces caught SwiftCollections compiling the voxel run sort.
Compiling it early increased unpaced approach and clash time.
Check background promotion and scheduling on frames 24–28,
34–52 and 83–105. Compare final holds 33, 97 and 161 with the
following withdrawal. Later delays at 110, 171 and 172 in the sort
comparison peaked at 93.09 ms and did not recur in four pairs.
Keep the short shared 1,024 control. Scenario p99 rose 20.32 →
25.77 ms and then fell 23.31 → 21.12 in four more pairs with a
new frame 16 miss. Recheck before a startup capacity claim and
on any repeat after rehearsal.

[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-061)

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

<a id="grv-benchmark-062"></a>

#### GRV-Benchmark-062 — Repeat physics allocations in NativeAOT sessions

[Windows baseline](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#windows-allocation-baseline) · [Phase 9 history](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#native-warm-allocations)

**Active, queued for [Phase 2](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#phase-2--locate-the-repeat-allocations).**
On `30fa7769`, NativeAOT added 7,200 B per repeat spatial volley cycle
at both sizes, 2,208 B planar and 13,056 B per arena cycle even without
fire. Default JIT allocated zero physics bytes in those same cycles.
Gravitas will refresh both OS controls, isolate callbacks and count actual
partition visits before assigning the allocating operation to an owner.

## Experimental Signals

<a id="grv-benchmark-060"></a>

#### GRV-Benchmark-060 — 128-player arena exceeds 60 Hz budgets

**Experimental since 2026-12-28.** [Arena commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
· [Phase 8 controls](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-follow-ups)

Run `sustain measure arena-3d 128 objective` at 60 Hz with synchronized
fire. In the [box contact comparison](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#arena-box-sphere) against
`dad8d791`, median warmed impact physics fell from 3.78 to 3.53 ms.
Impact p99 rose from 4.41 to 4.46 ms. Each build missed 5 ms once in
440 impacts. All 39,600 later scenario ticks per build fit 16.67 ms.
[Shorter controls](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#first-gameplay-action) still recorded occasional
misses. Track the 88 scenario bytes during registration separately.

Promote when a repeatable warmed miss with equivalent work points to a
specific phase. Retain both layouts, both firing orders, 64 players and
planar controls in [host verification](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10). Keep cold entry in
[061](#grv-benchmark-061) and hit ownership and CCD limits in the plan.
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-060)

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
| <a id="grv-benchmark-033"></a>GRV-Benchmark-033 — Distributed spatial wake and first-contact cost | 2026-12-29 | Deferred sleeping cells and compact contact reuse removed the repeated allocation and reduced unit-world first wake from 14,553,952 to 103,120 B. Retain as a 60 Hz control. Reopen on recurring growth, replay drift or repeated physics overruns attributable to distribution. | [Results and remaining tails](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#distributed-wake-closeout) · [Original sizes](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#matched-1024-actor-3d-xz-cell-sizes) |
| <a id="grv-benchmark-055"></a>GRV-Benchmark-055 — Off-center discrete rotation | 2026-12-29 | Synchronized crossings at 1,024 bodies now replace 160 regional memberships per step, down from 9,216 voxel memberships. Keep both pivot layouts and the shifted controls. Reopen on renewed departure cost, repeated motion overruns, warm allocations or replay drift. | [Rotation and remaining tails](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#regional-rotation) · [Earlier evidence](https://github.com/mrdav30/Gravitas/blob/68c5b417ccdba8b376e08d3edbbfb13105036643/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-055) |
| <a id="grv-benchmark-056"></a>GRV-Benchmark-056 — Supported 3D formation movement | 2026-12-29 | Close the repeated coverage and distribution cost. On unit voxels with default scans and compilation, 512 missed 0/768 steps. At 1,024, misses fell from 115 to 6 of 768. Keep host replacement under [057](#grv-benchmark-057). Reopen on a repeatable support or partition bottleneck, new warm allocations or replay drift. | [Formation across layouts](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#formation-layouts) · [Earlier evidence](https://github.com/mrdav30/Gravitas/blob/2011ca82ecdfb6028d6ae530b872f639ae07bbce/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-056) |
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
