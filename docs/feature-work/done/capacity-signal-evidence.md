# Benchmark investigations and reproduction notes

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[058](#grv-benchmark-058) · [059](#grv-benchmark-059) · [057](#grv-benchmark-057) · [061](#grv-benchmark-061) · [049](#grv-benchmark-049) · [050](#grv-benchmark-050) · [051](#grv-benchmark-051) · [053](#grv-benchmark-053)

<a id="grv-benchmark-058"></a>

#### GRV-Benchmark-058 — Dense melee exceeds the physics budget in both dimensions

[Phase 8](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Melee commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)

**Active · 2026-12-31.** In two [16,000-tick runs](capacity-melee-evidence.md#sustained-melee-512)
on `433693fa`, rehearsed spatial strike p99 reached 10.90 and 10.94 ms
at 512 bodies. Clashes exceeded 10 ms on 99 and 35 of 250 attempts.
Across six paired planar runs (96,000 ticks per build), changing only
the processed-set hash reduced mean physics per encounter from 143.34
to 128.81 ms. Clashes over budget fell from 324 to 226 out of 1,500.
Clash p99 stayed near 12.8 ms. Scenario overruns fell from 14 to 10
but worst recovery grew from three ticks to five. Both dimensions
matched replay and allocated zero physics bytes after the opening
encounter. Exclude the [failed 256-body launch](../issue-tracker.md#grv-issue-215)
from the discarded early lookup experiment.

Against `5527d590`, [spatial culling](capacity-melee-evidence.md#spatial-culling)
skipped 508 of 762 distance-step calculations and 508 velocity magnitudes
per clash, strike and hold tick. All 16,000 replay rows matched HEAD.
Over four pairs, clash misses fell from 30 to 21 out of 1,000.
Scenario overruns rose from zero to two. The second process was faster
in every pair, so the effect on whole fights remains uncertain.

Against `cd60337b`, [spatial partner filtering and refinement](capacity-melee-evidence.md#spatial-refinement)
reduced full contact preparations from 5,864 to 1,404 at the clash.
In two rehearsed 512-body comparisons, clash p99 fell from 10.43
to 8.63 ms across 500 clashes per build. Physics misses fell from
20 to 5 in 32,000 ticks with no scenario overruns. The size of the
gain varied with CPU load. Both builds matched replay and allocated
zero recurring physics bytes. Cold physics misses rose from 1,395
to 1,469 across 24 pairs, with 12 wins in each direction. At 1,024
both builds overran the scenario budget on the second strike scan
in every short run.

Against `48c5309a`, [planar response and cleanup](capacity-melee-evidence.md#planar-refinement)
cut mean physics per 512-body encounter from 104.09 to 87.08 ms.
Clash p99 fell from 7.91 to 6.57 ms over 500 clashes per build. Two
hold ticks missed 10 ms on HEAD and one clash missed with the change.
Neither build exceeded 31.25 ms in 32,000 ticks or allocated after
the first encounter. The short 512-body shared fight improved on
physics in 21 of 28 pairs but recorded three scenario overruns on
targeting ticks against zero on HEAD.

Against `05ce8445`, [targeting](capacity-melee-evidence.md#melee-targeting)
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
The [matched scalar recheck](capacity-melee-evidence.md#melee-scalar-recheck)
on `fb518366` still showed 23 / 205 physics misses in 24 short
shared fights with targeting off / on. Split misses fell from 19 to
16 and cold 1,024-body scenario misses from 88 to 67. In one world
at 512, encounters two and three accounted for 53 of 59 extra physics
misses. The rehearsed checks stayed inside both budgets at 512.
Keep acceptance provisional while Gravitas investigates that early
cost. Reassess if it persists into later encounters, recovery worsens
or sustained gains disappear.
Exclude the [failed candidate collection run](../issue-tracker.md#grv-issue-216)
on the committed control. [Both investigations](capacity-melee-evidence.md#planar-incident-checks)
closed as unreproduced. A recurrence takes priority over timing work.

The [early hold comparison](capacity-melee-evidence.md#planar-early-holds)
on `49b578b5` reproduced the 512-body cost in two sets of eight pairs.
With old targeting / HEAD, holds without scans in encounters two and
three exceeded 10 ms on 20 / 76 and then 69 / 91 of 192 ticks.
At 32 Hz the counts were 5 / 4 of 96. All eight paced launches
paid for compilation on frame 156. The combined solver reduced
paced physics misses across both encounters from 12 to 6, but
unpaced scenario p99 rose by 1.19 and 2.02 ms in two 512-body
series. That standalone solver experiment was set aside.

Against `49b578b5`, [planar distribution and response](capacity-melee-evidence.md#planar-melee-distribution)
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
and memory under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**2026-12-31 · Spatial contacts.** Against `aece0034`, the
[FixedMathSharp comparison](capacity-melee-evidence.md#spatial-melee-dispatch)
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
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061). Across four more three-encounter
pairs, second and third encounter misses instead fell from 19 to 12.
Keep the short planar shared-front checks at both sizes. The first
16 pairs at 1,024 took 180 / 201 ms total physics per fight. Eight
lower-load pairs took 158 / 161 ms. At 32 Hz both builds met the
scenario ceiling in planar encounters two and three. Repeat the
second spatial approach and impact together. In three of four
lower-load 32 Hz pairs the spike shifted from frame 81 to 80.
Recheck NativeAOT spatial targeting spikes at frames 146 and 150. The
worst recovery stretched from two to ten ticks in one run.

**2026-12-31 · [Spatial warm starts](capacity-melee-evidence.md#spatial-melee-warm-start).**
Against `e3ea74b4`, four warmed 32-encounter pairs at 1,024 cut
physics misses from 598 to 545 across 8,192 ticks. Every last
approach and impact still exceeded 10 ms. Both builds missed three
scenario deadlines, all on the first clash. At 512 neither budget
was exceeded across two pairs. Windows x64 NativeAOT still missed
15 targeting ticks at 1,024, down from 17.

**2026-12-31 · [Spatial targeting](capacity-melee-evidence.md#spatial-melee-targeting).**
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

**2027-01-01 · [Spatial approach and clash](capacity-melee-evidence.md#spatial-melee-clash).**
Against `4175c049`, resolving cell members once, ordering voxel runs
and simplifying inelastic refinement reduced later approach and clash
medians at 1,024 from 15.09 / 19.41 to 14.10 / 17.87 ms. Both
still exceeded 10 ms every time. Across eight rehearsed pairs,
scenario misses fell 22 → 16 and longest recovery rose 4 → 5 ticks.
At 512, later clash physics misses fell 23 → 13. Both 16,000-tick
replays matched. The original Windows
[pair exit](../issue-tracker.md#grv-issue-217) and
[floor support failure](../issue-tracker.md#grv-issue-218)
[closed as unreproduced](capacity-melee-evidence.md#spatial-incident-checks).
Exclude the incomplete comparisons and reopen on recurrence.

**2027-01-01 · [Island traversal](capacity-melee-evidence.md#spatial-distribution-compilation).**
The dispatch and solver revision reduced rehearsed 1,024-body
physics misses 357 → 292 across four pairs. All 116 later clashes
per build still exceeded 10 ms. At 512, four physics misses in two
launches near tick 1,360 did not repeat in four more pairs. Retain
the 520-tick rehearsal and 32-encounter control.

**Next.** Separate lever, axis and mass checks from later velocity updates.
Compare against the next targeting tick. Match recording capacity at
both sizes. Keep 75–76 and 82 as [startup controls](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
Retain the planar controls, 256 and 512, both fronts, all six passes, support,
displacement, ordered hits and replay. Keep [first use](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
and the intermittent 24,624 B allocation separate.

The [scan-cell handoff](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#standalone-physics-controls)
and [island refinement](capacity-melee-evidence.md#melee-refinement)
reduced sustained pressure. The [512-body comparison](capacity-melee-evidence.md#melee-impact)
identified repeated spatial contact work and planar candidate sorting.
[Refinement and ordering](capacity-melee-evidence.md#melee-refinement-cost)
and [central response](capacity-melee-evidence.md#melee-central-response)
reduced repeat clashes in both dimensions.

Against `8dbdf7e3`, [velocity and motion refresh](capacity-melee-evidence.md#melee-motion)
reduced default-runtime repeat clash medians from 9.30 to 8.32 ms
spatial and 8.92 to 8.32 ms planar. Clash misses fell from 32 to 21
and 31 to 29 out of 90. Repeat physics allocated zero bytes.

**Earlier comparison.** Across all 5,760 repeat ticks per build and dimension,
misses rose from 163 to 201 spatial and 171 to 200 planar. Early strike
and hold ticks account for most of the increase. At 32 Hz the
repeat physics misses fell from 23 to 18 spatial and 16 to 14 planar
out of 1,280. The [matched-clock comparison](capacity-startup-evidence.md#early-combat)
on `199f1fdb` found fewer thread cycles during the second strike and
hold with scheduled ticks in both dimensions. Retain the
[longer reference](capacity-reference-evidence.md#repeated-melee).

[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-058)

<a id="grv-benchmark-059"></a>

#### GRV-Benchmark-059 — Projectile impacts exceed the 32 Hz physics budget

[Phase 8](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Volley commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz)

**Active stretch target.** Compare `volley-3d 1024 sync continuous` with
512 shots at 32 Hz. Against `798c3cf7` the [sustained comparison](capacity-volleys-evidence.md#volley-density)
reduced median repeat impact physics from 13.59 to 13.17 ms at 1,024
and 7.13 to 6.96 ms at 512. Repeat impacts allocated zero bytes.
All 152 reference repeats at 1,024 exceeded 10 ms. One short 512-shot
run reached 10.26 ms. The [previous solver trial](capacity-volleys-evidence.md#spatial-impact-profile)
gave mixed complete-step results.

In the [motion refresh comparison](capacity-melee-evidence.md#melee-motion)
against `8dbdf7e3`, the short 512-shot default-runtime control missed
44 → 90 physics ticks across twelve runs. A separate six-run check
also had more misses despite a lower median total. With tiering off,
both builds stayed under budget. In sustained play, repeat misses
fell from 160 to 143 out of 2,304. The [early execution check](capacity-startup-evidence.md#early-combat)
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
retirement. Use the [Phase 9](capacity-startup-evidence.md#phase-9) controls to separate
first-launch capacity from repeated impact cost at both sizes.
Keep first gameplay use under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-059)

<a id="grv-benchmark-057"></a>

#### GRV-Benchmark-057 — Replacing a formation in one tick can exhaust the scenario budget

[Phase 8](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) · [Scale commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)

Run `scale-formation-2d 2048 shared mass 8` and [repeated replacement](capacity-reference-evidence.md#replacing-a-sleeping-army).
At 32 Hz on `ce0ed519`, whole replacement exceeded 31.25 ms on 15 of
50 ticks. Four batches of 512 missed one of 200. Both schedules allocated
about 372 MB per launch, including host construction.

Compare fresh construction with reuse. Separate retirement, registration,
next wake and recovery while preserving order and query load. The
[056 comparison](capacity-movement-evidence.md#formation-layouts)
found zero physics bytes on frames 138–144 at 512 on unit voxels.
The spatial pool removed replacement wake allocations through 1,024.
Command entry at 1,024 took longer in all four default pairs even
though total scenario time through wake improved. Profile both.
Keep the earlier physical grid as a separate control. Check march allocation of 477,784 bytes at 20 Hz versus 75,304
at 30 and 32 Hz before recommending a rate.
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-057)

<a id="grv-benchmark-061"></a>

#### GRV-Benchmark-061 — First gameplay actions stall after initial warmup

[Phase 9](capacity-startup-evidence.md#phase-9) · [Session commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)

On Windows x64 Release `ce0ed519`, two cycles of `sustain measure volley-2d`
at defaults gave first impacts of 129.22 / 110.11 ms and second impacts of
57.08 / 45.24 ms against 31.25 ms. [Cold traces](capacity-startup-evidence.md#first-gameplay-action)
on `669a7ab9` with tiering off attributed 415.31 of 425.47 ms to compilation
on the stepping thread. Arena probes linked a 24,624-byte allocation
to cast-cache growth. Keep it in cold totals. The same-sized volley
difference needs a separate trace.

With the extended benchmark driver and unchanged `c4989ab1` runtime,
[rehearsing 16 volleys](capacity-startup-evidence.md#volley-tiers)
at defaults cost 2.37–3.13 seconds of loading. Seven of eight impacts
still exceeded 10 ms physics, even though the scenarios met 31.25 ms.

On `c6e8fb17`, [one rehearsal](capacity-startup-evidence.md#phase-9) reduced first planar
impact from 52 to 7 ms on Windows and 45 to 7 ms on WSL. Both spatial
sizes still exceeded 31.25 ms after one volley at runtime defaults.
In the [512-shot follow-up](capacity-startup-evidence.md#early-combat)
on `199f1fdb`, rehearsing 16 volleys in one disposable world kept all
2,560 unpaced physics ticks within budget but cost seconds of loading. Turning off Quick JIT helped
early volleys while increasing later melee costs. Trace the 24,624 B
spread in load allocation before assigning it to a specific cause.
In [Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10) verify first and later deadlines,
loading time and memory on the shipping host. Keep runtime policy
with the host and warmed volleys under [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).

In the [planar melee comparison](capacity-melee-evidence.md#planar-melee-distribution)
against `49b578b5`, the first 256-body approach before contact took
about 1.8 ms longer in both unpaced series. Candidate storage grew
later, increasing that tick by 102,232 B. Compare first contact
and loading together at 256, 512 and 1,024. Keep encounters two
and three with [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).

In the [spatial contact comparison](capacity-melee-evidence.md#spatial-melee-dispatch)
against `aece0034`, the highest opening debt at 1,024 bodies rose
from 733 to 764 ms at full speed and from 531 to 699 ms in the first
32 Hz comparison. Both paced builds missed 63 opening scenario
deadlines across four launches. Four further 32 Hz pairs under
lower load reversed the debt increase (505 / 489 ms) with 58
opening misses per build. Recheck the distribution of opening
costs, recovery, tier transitions and background load together.

In the [warm-start comparison](capacity-melee-evidence.md#spatial-melee-warm-start)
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

**2026-12-31 · [Targeting follow-up](capacity-melee-evidence.md#spatial-melee-targeting).**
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

**2027-01-01 · [Spatial clash](capacity-melee-evidence.md#spatial-melee-clash).**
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

**2027-01-01 · [Spatial distribution](capacity-melee-evidence.md#spatial-distribution-compilation).**
The dispatch-only prototype slowed frames 24–28. With island traversal
revised as well, median compilation on the stepping thread fell
170.70 → 153.77 ms over three encounters. Against `0a792ccd` at
1,024, the revised build improved frames 16–17 and 73–82 in all
20 paced pairs. Full scenario p99 fell 73.74 → 69.23 ms, but physics
misses rose 907 → 973. Both missed 284 scenario deadlines. Two
misses moved to the last hold on frames 97 and 161. Unpaced
scenario misses fell 281 → 261 but p99 rose 90.29 → 96.65 ms.
The owner provisionally accepted this revision for review on
2027-01-01. The [scripted host check](capacity-startup-evidence.md#phase-10)
records the follow-up and scope decision.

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

[Phase 14](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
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
[Phase 7 measurements](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#joint-workload-measurements)
repeat the one-live test against `2874ea60` and the joint fixes. At 8,192
retired IDs the candidate took 35.6–36.4 µs in 2D and 52.0–53.1 µs in 3D, up
from 9.6–9.9 and 23.0–24.3 µs respectively. No-live controls stayed near 3 and
10 µs. Retain the dense-live control and profile sleep and island traversal
separately in Phase 14.

<a id="grv-benchmark-050"></a>

#### GRV-Benchmark-050 — Sparse Mixed replay visits the collider cross product

[Phase 14](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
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

The original Mixed writer probed N² cross-dimensional combinations even with zero live
pairs. Each native writer also scanned N(N−1)/2 combinations. At 512 per dimension
that is 262,144 Mixed and 261,632 combined native checks. The timings include
all three writers.

**2026-12-19 schema comparison.** On Windows x64, source Release `13c135c2`
versus Phase 4, the same empty-pair lattice gave fixed-state Mixed authoritative
hash medians of 123.5–123.8, 740.7–744.2 and 2,203–2,218 µs before and
123.8–124.1, 743.4–761.8 and 2,188–2,207 µs after. Each range spans two launches
with tiering off, 40 warmups and 96 samples. Warm hashes allocated zero bytes.
At 512, the direction of the Both timing difference reversed on repeat. See the
[sparse measurements](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#sparse-replay-costs)
for both modes and step controls. No traversal change or occupancy comparison
was attempted in that comparison.

**2026-12-23 · Pure planar control · [Phase 7](capacity-reference-evidence.md#phase-7).** In a temporary
probe on `ce0ed519`, bracket `ComputeReplayHash` alone in both
200-frame replays of `scale-formation-2d N shared mass 8`. Across
two launches the median rose from 3.71 / 3.57 ms at 1,024 to
14.86 / 14.43 ms at 2,048. Traces matched the original commands.
The [planar pair writer](../../../src/Gravitas/Core/2D/Services/GravitasPhysics2DService.ReplayHash.cs)
visited 2,100,225 unordered pairs for 2,050 colliders.

<a id="scheduled-replay-cost"></a>

#### 2027-01-02 · Scheduled replay and retained pairs

**Reference.** Windows x64, i7-9700K, High Performance, SDK 10.0.405,
.NET 10.0.16. Compare Release at `49e28af4` with the working change.
Use isolated source builds with GridForge `815f971f`, SwiftCollections
`825ac4dd`, FixedMathSharp `d35a8113` and Chronicler `9cf9296f`.
Alternate the starting build in each pair of fresh processes.

**Reproduce.** Follow the [Phase 10 protocol](capacity-startup-evidence.md#phase-10)
with `sustain measure battle-3d 1024 open reuse digest`, 32 Hz from
frame 1, 264 rehearsal frames, two waves and frame CSV enabled.
The script hashes the roster and physics every eighth gameplay tick.
Compare `off`, 512 bodies, `battle-2d`, direct entry and `sustain replay`
separately. A tick allows 10 ms of physics and 31.25 ms overall with
no external reserve. Hashing belongs to the scenario.

**Attribution.** On HEAD the second refill took 30.66 and 31.78 ms
in the initial two launches. In a separate run bracket `WriteRoster`,
`ComputeReplayHash` and the native pair section with Stopwatch timestamps.
At 1,024, frames 32 and 96 spent 0.034 / 0.035 ms on the roster,
10.47 / 20.41 ms hashing physics and 7.36 / 7.62 ms of that on pairs.
At 512 the physics figures were 3.34 / 3.37 ms, including 1.85 / 1.88 ms
on pairs. On direct entry at 1,024 physics hashing took 18.30 / 11.64 ms.
The later spike was not proportional to the retained work.

In two separate instrumented launches, match CLR method events 145 and
143 on the simulation thread to precise timestamps around the hash.
Compiling `GravitasPhysicsService.ContributeReplayHash` occupied
10.65–11.13 ms inside frame 96 on HEAD and 7.47–8.58 ms on frame 24.
Sorting just the retained records cut normal digest time but still
allowed compilation of both spatial loops in a single tick. In the
first prototype these events cost 6.18 ms on frame 96 in one trace
and 8.33 ms on frame 104 in the other. Exclude instrumentation from
the comparisons below.

**Decision.** Replace the two triangular scans and the Mixed cross
product. Sum native ownership counts and return on zero. Otherwise
read each owned link once, including retained noncontacts. Mixed
enumerates its retained dictionary. Sort the replay ordinals as
(smaller, larger) for native pairs and (spatial, planar) for Mixed.
Look up only these pairs and pass the original oriented data to the
unchanged writers. There are no callbacks between selection and
writing. Keep both registries prepared even when one is suspended.

For P retained pairs, sorting costs O(P log P). Native sections scan
the live colliders. Dictionary iteration can include holes after
churn. Registration, retirement and stepping need no new index. A world with nearly every collider touching every other
collider can still have quadratic output. The dense control below
uses local groups. It does not test all-to-all contact.

**Storage and first use.** Per-world lists allocated about 65 KB
on the first two scheduled reads even after disposable practice.
Renting typed SwiftLists removed that repeat growth but the first
read of 512 bodies still took 28.70 ms versus 25.18 on HEAD across
two direct launches. Keeping only packed ordinals halves the bytes
per entry. In the same screen SwiftList of unsigned keys took 26.10 ms
and a bucketed array took 23.31 ms. The first packed runs also had
unusually long loading times. Treat those two launches as screening.
Use a scoped `ArrayPool<ulong>` rental for variable contact counts.
SwiftArrayPool uses exact lengths. One shared set of size classes
can serve all dimensions and holds no actor references. Sort only
the populated prefix and return the rental even if writing fails.
Each key uses eight bytes. First use, a larger bucket, a concurrent
rental or pool trimming can require a new array. The owner accepted
the measured first-use cost subject to zero warm hash allocations.

**Compilation.** On .NET 10 request optimized compilation on first
use only for the two spatial service loops where the traces showed
a later stall. The library leaves application settings alone.
The 2D and Mixed sections use normal compilation.

**NativeAOT check.** The first version used `Array.Sort` on the
populated prefix. After the first two spatial reads it still allocated
48 B on each scheduled digest under Windows NativeAOT. Default JIT
reported zero. To isolate it, warm each operation 64 times and measure
256 calls on the first 1,500 elements of a 2,048-element `ulong` array
using current-thread allocation counters. Default array and span sorts
each allocated 12,288 B. Renting and returning the array alone took
zero bytes. Passing a cached `Comparison<ulong>` directly to the span
sort took zero bytes. Use that overload on .NET 10 for both compilation
models. The .NET Standard 2.1 fallback keeps the array overload.

The earlier version also had separate timing controls. With competing
builds the rehearsed spatial battle at 1,024 missed 4 versus 19 scenario
deadlines. All 19 revised misses fell in the first two launches. A
planar run missed once. In a quiet repeat all four revised spatial
launches met the scenario deadline. Over six further quiet pairs with
the digest disabled, physics misses rose from 4 to 9 while median
scenario totals were 547.80 and 547.66 ms. Keep this uncertainty in
the physics controls. The comparisons below use the final sort and
fresh processes without competing builds.

**Scheduled battle.** Each launch measures 128 ticks after the
eight setup ticks. Times below are medians across launches in ms
except for the worst elapsed tick across all launches. Each arrow compares
HEAD to the revision. The first two times cover frame 96. The digest includes
the roster. Total digest sums all 16 reads in a launch. Count elapsed
physics and scenario misses separately from late finishes on the paced
clock. Practice uses the disposable rehearsal above. Cold starts and
NativeAOT enter directly. The disabled control runs the same battle
without periodic hashing.

| Launch and bodies | Launch pairs | Digest | Full tick | Total digest | Worst tick | Physics misses | Scenario misses | Late finishes |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| AOT 2D 1024 | 2 | 7.99 → 2.03 | 10.54 → 4.56 | 123.01 → 30.83 | 12.10 → 4.76 | 0 → 0 | 0 → 0 | 0 → 0 |
| AOT 3D 1024 | 2 | 13.63 → 4.86 | 25.94 → 15.98 | 210.38 → 77.10 | 26.61 → 19.18 | 5 → 6 | 0 → 0 | 0 → 0 |
| AOT 3D 512 | 2 | 3.90 → 2.42 | 9.53 → 8.04 | 62.01 → 38.50 | 10.16 → 9.39 | 0 → 0 | 0 → 0 | 0 → 0 |
| Practice 2D 1024 | 2 | 4.86 → 2.27 | 6.96 → 4.48 | 92.83 → 41.53 | 19.27 → 14.70 | 2 → 2 | 0 → 0 | 0 → 0 |
| Practice 3D 1024 off | 4 | 0.00 → 0.00 | 9.36 → 10.08 | 0.00 → 0.00 | 15.92 → 16.11 | 3 → 3 | 0 → 0 | 0 → 0 |
| Cold 3D 1024 | 2 | 10.76 → 5.28 | 34.46 → 28.88 | 255.38 → 141.92 | 138.87 → 68.25 | 94 → 96 | 27 → 25 | 80 → 73 |
| Practice 3D 1024 | 4 | 20.11 → 5.14 | 30.47 → 15.40 | 182.66 → 82.68 | 30.89 → 18.05 | 3 → 2 | 0 → 0 | 0 → 0 |
| Cold 3D 512 | 2 | 3.46 → 2.61 | 15.87 → 15.05 | 83.40 → 70.54 | 54.62 → 54.02 | 32 → 33 | 10 → 8 | 13 → 12 |
| Practice 3D 512 | 2 | 3.46 → 2.62 | 8.57 → 7.74 | 62.50 → 41.22 | 15.73 → 10.36 | 1 → 0 | 0 → 0 | 0 → 0 |

**Interpretation.** Across the four rehearsed spatial pairs at
1,024, every second refill improved. HEAD ranged from 29.70 to
30.89 ms and the revision from 15.30 to 15.57 ms. Both builds met
every scenario deadline in this repeat. The initial HEAD misses
were intermittent. Median physics totals were similar at 511.87
and 512.37 ms. Median scenario totals fell from 722.89 to 622.96 ms.
Loading through rehearsal took 3.28 versus 3.23 seconds. The two
revised physics overruns were both refills in the same launch at
12.27 and 10.05 ms. This comparison establishes a saving in scheduled
hashing and leaves the separate physics limits intact.

With scheduled hashing disabled, median scenario totals rose from
482.98 to 507.96 ms. The first pair took 558.1 and 560.6 ms. In the
second pair the revision ran first at 536.4 ms and HEAD followed at
482.8 ms. Both subsequent pairs favored the revision by 3.7–4.7 ms.
The direction changed and both builds exceeded the physics allowance
three times. This control cannot establish a change in step cost.

On direct entry with default JIT the first two spatial digest ticks
together added 13,648 B at 512 and 25,936 B at 1,024 over HEAD. Rehearsed spatial
digest ticks allocated zero on both builds. Planar digest ticks
included 31,704 B of scenario allocations per rehearsed run on both
builds. The fixed reads below isolate hash allocations.

On direct entry, physics misses rose from 32 to 33 at 512 and 94 to
96 at 1,024. Total scenario misses fell by two at each size. In the
first 1,024-body launch the HEAD digest alone took 82.04 ms on frame
32. It did not repeat. Treat cold maxima as observations. Both revised
second refills at 1,024 took less than 30 ms and both HEAD refills
exceeded 34 ms. Keep cold startup under 061.

NativeAOT had six physics misses versus five at 1,024 spatial bodies
and zero scenario misses across the three workloads. After the first
two spatial reads, every scheduled spatial digest tick allocated zero
bytes on the revision.

**Repeat the writer comparison.** In separate Windows x64 processes
run the same Release harness with each Gravitas DLL and identical
dependencies. Reverse build and dimension order on repeat. Disable
tiering for this diagnostic only to compare with the historical lattice.
Each table entry averages two launch medians in ms. First complete
`Simulate` and `LateSimulate`. Time the authoritative and cache-inclusive
hash on fixed state, then a complete step alone and a step with the
authoritative hash. Warm and time each operation separately.

- Run the original bodyless lattice above with 40 warmups and 96
  samples. Verify zero native and cross pairs. N is per dimension.
- At 32 Hz run 256 and 1,024 unit-mass movers per enabled dimension,
  gravity zero, spheres and circles of radius ½. Arrange adjacent
  pairs in 24 columns on a pitch of four. Separate partners by two
  units in X with spheres at Y = 3. For occupied groups set X separation
  to ½ and Y to zero. Occupy none, every sixteenth or all groups.
  Check enters and retained pairs after the first full step. At
  1,024 the native counts per dimension are 0, 32 and 512. Mixed
  adds 0, 128 and 2,048. Use 10 warmups and 20 samples. Advancing
  bodies can separate, so combined time need not equal the sum.
- Invoke all [replay benchmark](../../../tests/Gravitas.Benchmarks/Core/ReplayHashBenchmarks.cs)
  methods at 64 and 256 total colliders. Check post-step pair and
  contact counts before timing. Retire seven populations as a batch
  and check that the last registration uses a lower ID than the first.
  Measure 96 fixed reads after 40 warmups. The cache case uses the
  same spatial contacts as the dense authoritative case.

| Scene | N each | Authoritative | With caches | Step | Step and hash |
| --- | ---: | ---: | ---: | ---: | ---: |
| Both lattice | 512 | 3.70 → 0.80 | 4.01 → 1.17 | 0.14 → 0.14 | 3.79 → 0.96 |
| Mixed lattice | 512 | 4.55 → 0.80 | 4.86 → 1.16 | 0.16 → 0.16 | 4.67 → 0.97 |
| 3D separated | 1024 | 8.78 → 2.82 | 11.05 → 4.67 | 0.42 → 0.48 | 9.50 → 3.21 |
| 3D sparse | 1024 | 9.05 → 2.89 | 10.89 → 4.78 | 0.39 → 0.35 | 9.41 → 3.34 |
| 3D occupied | 1024 | 13.26 → 3.76 | 15.46 → 5.63 | 0.44 → 0.41 | 13.83 → 4.13 |
| 2D separated | 1024 | 7.80 → 1.85 | 8.74 → 2.73 | 0.42 → 0.42 | 8.17 → 2.29 |
| 2D sparse | 1024 | 8.05 → 1.93 | 8.96 → 2.79 | 0.44 → 0.43 | 8.45 → 2.34 |
| 2D occupied | 1024 | 12.16 → 2.53 | 13.19 → 3.40 | 1.17 → 0.95 | 13.44 → 3.49 |
| Both separated | 1024 | 17.04 → 4.77 | 19.85 → 7.54 | 0.89 → 0.88 | 18.38 → 5.72 |
| Both sparse | 1024 | 17.03 → 4.78 | 20.42 → 7.79 | 0.92 → 0.90 | 18.16 → 5.77 |
| Both occupied | 1024 | 25.93 → 6.47 | 28.73 → 9.28 | 1.60 → 1.54 | 27.77 → 7.98 |
| Mixed separated | 1024 | 20.27 → 4.67 | 22.84 → 7.50 | 1.26 → 1.28 | 21.68 → 6.07 |
| Mixed sparse | 1024 | 25.51 → 5.01 | 30.39 → 8.00 | 1.44 → 1.30 | 27.23 → 6.34 |
| Mixed occupied | 1024 | 41.98 → 11.80 | 44.59 → 14.75 | 4.06 → 3.73 | 41.93 → 12.11 |

At 256 total colliders the reused-ID authoritative reads averaged
0.585 → 0.227 ms in 3D, 0.517 → 0.175 ms in 2D and 0.446 → 0.214 ms
in Mixed. These bodyless controls exercise empty sections. The
[ordering tests](../../../tests/Gravitas.Tests/Determinism/ReplayHashBranchCoverageTests.PairOrder.cs)
also cover contacts after slot reuse in both hash modes. All 50
fixed-state cases improved on the two-launch average. Step times
varied in both directions.

**NativeAOT allocation control.** Repeat all 50 cases on Windows x64
with both builds. Use eight warmups and eight measured calls per
operation for the lattice and four of each for the movers. Keep the
benchmark fixture's 40 and 96. Compare the allocation counters only.
Both fixed hash modes reported zero warm bytes. The six moving Mixed
cases allocated even on steps without a hash, identically on both
builds. Four steps allocated 19,584–20,544 B at 256 per dimension and
59,520–63,552 B at 1,024. Both extremes of occupancy had the same
cost. The sparse groups were highest. Four later steps with a digest
allocated 14,688 and 44,640 B respectively. These windows sample
different states. Pure and Both controls reported zero. Include
this comparison under [062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062).

**Verification.** Both builds matched on fixture hashes, initial pair
and contact counts, both fixed-state hash modes and the final advancing
hash. Every measured warm fixed-state hash allocated zero bytes.
The battle runs matched on work, final state and per-frame counters.
Separate replay runs matched across HEAD and revision, default JIT and
Windows NativeAOT for all three populations. NativeAOT here is a local
test host with existing trimming and dynamic-code warnings.

On Windows x64, Release and ReleaseLean passed 10,510 and 10,370 tests
with full reported line, branch and executable method coverage. Linux x64
under WSL passed 263 and 230 focused replay and checkpoint tests.
All 14 shared fixtures matched across those four lanes. ARM64 remains
a CI check. No changes to the replay schema or checkpoint format.

**Close 050.** Reopen for repeated deadline misses attributable to
scheduled hashing, repeat allocations on stable warmed reads or a
new contact-density limit. Keep startup and host cadence separate
under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

<a id="grv-benchmark-051"></a>

#### GRV-Benchmark-051 — Residual Mixed step cost with one sleeping population

[Phase 14](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14)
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
[GRV-Benchmark-028](../benchmark-signal-hardening-backlog.md#grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension)
remains closed. It removed impossible distribution. If representative Mixed
worlds miss budget, isolate retained-index refresh, sleep and cleanup with equal
active counts before changing them. Check the first opposite registration and
retirement as well as steady sleep.

<a id="grv-benchmark-053"></a>

#### GRV-Benchmark-053 — Swept orbit cost depends on origin placement

On 2026-12-19, use the
[Phase 5 cost recipe](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#motion-and-edit-costs)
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
[054](../benchmark-signal-hardening-backlog.md#spatial-free-fall-allocation-evidence). Set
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
[solid containment](../issue-tracker.md#grv-issue-204). Compare both layouts at
angular speeds 1, 8, 32, 64, 64π and 202 rad/s with MaxSpeed 256. Use one source
and five scenes per dimension. Leave it alone, surround it with a unit ball at
zero or a radius-2 ball at +X, or put radius-0.1 targets at (0,0.61) or
(±0.25,0.56) in X/Z. Negate Z for planar spin. Add two spatial scenes with a
vertical capsule of radius 0.1 and height 1 at X = Z = 0.43 or 0.5. All
obstacles are bodyless. The 64π case completes a planar turn. The spatial
integrator normalizes a quaternion increment and does not complete that same
turn.

Even a geometrically clear arc can change the
[conservative stop](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md#stop-safely-when-the-budget-runs-out).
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
Reproduced after the [containment fix](../issue-tracker.md#grv-issue-204) on
`9bbbdfa5`. Each native collision service now counts static and kinematic
[voxel memberships](../../site/guides/COLLISION_BROAD_PHASE.md#mobility-buckets).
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

[Root separation](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md#prove-that-an-interval-is-clear)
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
[GRV-Issue-204](../issue-tracker.md#grv-issue-204).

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
[prepared position](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md#prove-that-an-interval-is-clear).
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
[rotational-ccd-spacing benchmark](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#rotational-ccd-spacing)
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
final authoritative hashes. See [054](../benchmark-signal-hardening-backlog.md#spatial-free-fall-allocation-evidence)
for first-use partition growth at 2.00. Windows x64 and Linux x64 under WSL each
passed 1,534 focused Release and 1,512 focused ReleaseLean tests. All four lanes
agreed on 14 shared replay fixtures and all 79 frames matched HEAD. ARM64 was
outside this comparison.

**Remaining signal.** Defer further tuning until a host workload at these
densities exceeds its step budget. Start with the axis test if a conservative
fixed-point proof is available. Any smaller envelope must preserve unresolved
stops, full turns, clipped paths, shared-voxel stamps and
[solid containment](../issue-tracker.md#grv-issue-204).
