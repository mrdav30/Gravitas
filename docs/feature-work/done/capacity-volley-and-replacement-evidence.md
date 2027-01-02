# Replacement and volley decisions

**Investigation complete · 2027-01-01.** This record covers the measured
limits of 057 and 059. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for decisions. The owner accepted the startup tradeoff for draft review
and kept 061 open.

[Replacement](#replacing-actors) · [Volley experiments](#synchronized-shots) · [Final comparison](#final-volley-check) · [Packed ranks](#packed-stress)

**2027-01-01 · Phase 8.** Start from `fe52c010`, using the [reference](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#reference-and-validation)
Gravitas dependency column and Windows host in the plan. The loaded dependency
DLLs matched byte for byte. The formation screen used `420a1ef4` with
the first box implementation. The volley comparisons use the `fdfc7ab1`
driver with the reference library, the initial two-hint revision
(`e6f19981`) and the final traversal split (`050e7cf3`). Compare Release with default JIT in fresh
processes. For [sustained runs](../../../tests/Gravitas.Benchmarks/SCENARIOS.md),
set `GRAVITAS_STRATEGY_FRAME_CSV=1`, `GRAVITAS_STRATEGY_SOAK_CYCLES`
and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES` as below. Use `sustain measure`
for elapsed time and a separate `sustain replay` without rehearsal for
state, fresh-world checks and live managed memory after collection.
Keep the 10 ms physics and 31.25 ms scenario screens separate. The game
host, scheduled hashing and acceptable miss rate remain unassessed.

## Replacing actors

**Formation.** Run `formation 32` and `formation 32 reuse` in both
orders with 16 cycles and 648 rehearsal frames. Both schedules retire the
same slots before registering anyone. A cycle includes one wave of 2,048
and four consecutive batches of 512, or 204.8 replacements/s averaged
over 20 seconds. All 32 waves and 128 batches per policy fit. Median
and peak **scenario** milliseconds per launch follow.

| Policy | Whole wave | Batch | Subsequent wake | Physics / scenario misses per 10,240 |
| --- | --- | --- | --- | --- |
| Fresh 1 | 10.96 / 25.25 | 2.27 / 21.81 | 2.50 / 5.75 | 2 / 0 |
| Reuse 1 | 4.12 / 15.12 | 1.34 / 2.16 | 2.34 / 4.36 | 0 / 0 |
| Reuse 2 | 3.57 / 13.57 | 1.31 / 2.05 | 2.44 / 4.26 | 0 / 0 |
| Fresh 2 | 10.34 / 24.89 | 2.41 / 23.07 | 2.37 / 3.62 | 0 / 0 |

The two fresh physics misses came on consecutive march ticks.
Reuse allocated zero scenario bytes after cycle one. Fresh construction
allocated about 229 MB per launch over the remaining 15 cycles. The
four-cycle replays matched on every frame and settled near 11.32 MB
live from cycle one to four. The one-cycle replay and four-cycle
measurement screens at 20, 30 and 32 Hz matched work between policies.
The old 20 Hz march disparity did not recur. Each rate had one
20,480-byte march allocation on the first traversal. These short controls
cannot establish a sustained rate across frequencies.

**Open battle.** In eight waves after 520 rehearsal frames on the original 3D runtime at 1,024,
`battle-3d 1024 open fire off` kept the same 128 shots without turnover.
Median physics on wave ticks 23–25 was 8.25 / 7.89 / 5.19 ms.
With 96 vacancies and `reuse` it was 5.00 / 10.91 / 5.34 ms.
`fresh` cost 10.95 ms on refill plus 0.37 ms outside physics versus
0.31 ms for reuse. It allocated 572,928 extra bytes per repeat refill.
All eight refills missed in both modes. Halving the shots and arrivals
still missed five times. Reuse and fresh matched through four replay
waves, including the roster.

A separate instrumented run counted 288 exact normal solves on refill.
The new rank meets settled bodies under gravity. Even the first sampled
normal had a vertical component of −0.01279, enough to require precise
angular response. Keep this response. Equal-mass shortcuts still missed
nine of ten refills. A scratch FixedMathSharp wide division substitution
missed five of ten under variable load. Neither screen justifies shipping
new arithmetic. Recheck exact ratio costs against independent arithmetic
and the same 96 arrivals before changing the solver.

With `e6f19981`, run `battle-2d|battle-3d 512|1024 open reuse off`, 160 waves,
520 rehearsal frames. Compare first and second launches in reverse
size and dimension order. At 512 / 1,024 there were 64 / 128 shots
and 48 / 96 hits and replacements every two seconds. Four replay waves
matched between revisions in both dimensions at both sizes. The first
256 measured ticks matched replay work. Both 10,240-tick launches
matched each other on all work rows and terminal state. No repeat
scenario bytes. The 1,024-body spatial replay
held 39.11 MB live from wave one through four. Loading through warmup
including rehearsal cost 3.70–3.81 s and 75.23–75.26 MB at that size.

Stage columns give median / peak physics ms and misses out of 160.
The last two columns give whole-session tails and counts for each
launch. The host still needs to budget navigation and other work.

| Open battle | Impact | Retirement | Refill | Physics p99 / misses / longest | Scenario p99 / max / misses |
| --- | --- | --- | --- | --- | --- |
| 2D 512 run 1 | 1.51 / 5.59 / 0 | 0.50 / 1.94 / 0 | 0.71 / 1.23 / 0 | 1.50 / 1 / 1 | 1.65 / 12.29 / 0 |
| 2D 512 run 2 | 1.49 / 5.32 / 0 | 0.50 / 0.78 / 0 | 0.71 / 1.15 / 0 | 1.48 / 0 / 0 | 1.56 / 5.37 / 0 |
| 2D 1024 run 1 | 3.17 / 9.41 / 0 | 1.02 / 1.53 / 0 | 1.45 / 2.08 / 0 | 3.14 / 0 / 0 | 3.21 / 16.79 / 0 |
| 2D 1024 run 2 | 3.20 / 9.68 / 0 | 1.02 / 1.80 / 0 | 1.46 / 2.06 / 0 | 3.15 / 0 / 0 | 3.26 / 16.63 / 0 |
| 3D 512 run 1 | 3.26 / 4.51 / 0 | 1.67 / 2.59 / 0 | 4.32 / 7.28 / 0 | 4.28 / 0 / 0 | 4.41 / 8.14 / 0 |
| 3D 512 run 2 | 3.41 / 4.87 / 0 | 1.75 / 2.26 / 0 | 4.45 / 7.96 / 0 | 4.43 / 0 / 0 | 4.56 / 8.12 / 0 |
| 3D 1024 run 1 | 6.95 / 10.20 / 1 | 3.62 / 6.46 / 0 | 8.88 / 12.58 / 11 | 8.81 / 13 / 1 | 9.09 / 14.06 / 0 |
| 3D 1024 run 2 | 7.55 / 15.09 / 2 | 3.87 / 37.23 / 1 | 9.42 / 44.43 / 23 | 9.43 / 41 / 4 | 9.72 / 45.32 / 4 |

**057 decision.** Reusing 48 fighters every two seconds fit all 320
spatial refills at 512. At 1,024, 34 of 320 refills exceeded 10 ms.
In 2D, both replacement loads fit. The 512 planar exception was on
frame 18, outside replacement. No monotonic limit follows from one
reversal. Retain 48 and 96 as tested bursts at their respective
populations. The spatial half-fire screen shows why the replacement
rate alone cannot predict the boundary.

In the second spatial 1,024 run, frames 927–928 missed the scenario
deadline during retirement and refill. Backlog peaked at 20.75 ms and
cleared on frame 930. Frames 2,648 and 9,329 also missed during hold
and settling and recovered in two and one ticks respectively.
The preceding box-only experiment had 89 late physics
refills across two similar sessions and two scenario misses during
settling (36.24 and 44.64 ms). These sessions were not paired.
Do not infer a refill improvement from differing miss counts.

Two more pairs in reversed order measured simulation-thread cycles
around both physics phases with `QueryThreadCycleTime`. Reference and
revision each missed 71 of 320 refills. Both spent a median 34.6 million
cycles there. Three reference scenario stalls and one revised stall
occurred elsewhere. The revised approach took 66.25 ms of physics but
25.75 million cycles, comparable to a 35.68 ms reference settling step
at 25.59 million. Elapsed time includes delays outside thread execution.
The cause of those delays remains unknown.

Close replacement at this measured boundary. Keep 1,024 as an unmet
spatial target. Gravitas should repeat this comparison if contact
arithmetic changes, the game needs faster turnover or the integrated
host loses its reserve.

## Synchronized shots

Compare `volley-3d 512` and `volley-3d 1024` in alternating order.
The first table compares the reference and `e6f19981`. See the
[final check](#final-volley-check) for the traversal split. For each build measure two launches
of 160 waves after 520 rehearsal frames. All work rows and terminal
states matched within each pair. The sustained range allocated zero
scenario bytes after wave one. Loading through match warmup including
rehearsal took 1.94–1.95 s / 12.14 MB at 512 and 2.29–2.34 s /
16.98 MB at 1,024 on the revision.

The original box experiment matched four waves of frame replay at
both sizes and with the 128-shot planar control. Live memory at wave
four reached 8.79 / 13.32 MB for 512 / 1,024. The short `sync` range
matched all 128 measured work rows across builds and both policies
at 128 in both dimensions and 512 / 1,024 in 3D. Hits / misses per
wave stayed 96 / 32, 384 / 128 and 768 / 256. The revised sustained
driver also accepts `auto` on both dimensions.

A disposable counter at 1,024 recorded 1,152 scan runs and 65,664
member visits on both flight and impact. A complete trace and complete
collider coverage in the same live grid can intersect their integer
boxes exactly. Computing extrema over 18,432 trace addresses per tick replaced
766,080 individual checks on the first flight tick and 741,504 on
impact. Both retained 25,728 eligible visits before deduplication and
zero / 1,024 geometry checks. Irregular, incomplete and multi-grid
coverage still requires a matching physical address before stamping.

Each row covers 10,240 ticks, including 160 launches, 320 flight
ticks and 160 impacts. Stage times are physics medians in ms. Record
miss counts for rare bursts. Only whole-session p99 has enough samples.
The last column gives scenario p99 / maximum and misses.
No scenario debt in these pairs. At 1,024 the worst scenario still
left only 0.65 ms for other game work.

| Shots and build | Launch | Flight | Impact | Late impacts over 10 ms after wave 8 | Physics p99 / misses / longest | Scenario p99 / max / misses |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| 512 Reference 1 | 4.37 | 4.26 | 6.02 | 0 / 152 | 6.00 / 13 / 4 | 6.05 / 14.54 / 0 |
| 512 Reference 2 | 4.34 | 4.23 | 6.01 | 0 / 152 | 5.96 / 0 / 0 | 6.00 / 8.99 / 0 |
| 512 Revised 1 | 2.92 | 2.81 | 4.56 | 0 / 152 | 4.54 / 3 / 1 | 4.59 / 12.04 / 0 |
| 512 Revised 2 | 2.90 | 2.79 | 4.54 | 0 / 152 | 4.52 / 1 / 1 | 4.58 / 13.92 / 0 |
| 1024 Reference 1 | 8.22 | 7.83 | 11.70 | 152 / 152 | 11.58 / 165 / 2 | 11.65 / 28.63 / 0 |
| 1024 Reference 2 | 8.03 | 7.72 | 11.48 | 152 / 152 | 11.41 / 163 / 1 | 11.46 / 30.40 / 0 |
| 1024 Revised 1 | 5.16 | 4.86 | 8.78 | 17 / 152 | 8.72 / 30 / 4 | 8.77 / 28.83 / 0 |
| 1024 Revised 2 | 5.11 | 4.81 | 8.64 | 2 / 152 | 8.59 / 11 / 2 | 8.65 / 30.60 / 0 |

At 512, both builds missed four impacts out of 320, all in the first
eight waves. The slower revised physics p99 left 5.46 ms spare.
At 1,024 the smaller margin was 1.28 ms. Impact misses fell from
320 to 33, including 19 after wave eight. The full-session
percentile hides rare stalls. Retain the individual impact gate.

**Separate retirement cost.** At 1,024 the median retirement scenario
was about 2.82 ms on both builds in the first comparison. Counting SwiftCollections `QueryKeyIndexMap` cluster
reinserts during projected BVH removal found 523,776 for ascending IDs
and zero when reuse reversed them. The first half alone caused 392,960.
Investigate deterministic bucket distribution in SwiftCollections if
retirement limits the host. Compare both orders, wraparound deletion,
random keys and all shared map consumers. Preserve simulation ordering.

**First experiment.** Before the compilation changes, two other
160-wave pairs reduced impact misses from 320 to 85 at 1,024.
Both builds missed the opening scenario deadline twice and recovered
on the next tick. Peak backlog grew from 4.17 to 6.92 ms. At 512,
impact misses moved from 12 to 13. The results below explain why
the initial approach changed. Compare within each block because
baseline timing moved between sessions.

**Startup and controls.** The box check alone moved work across the
10 ms threshold. In the first eight waves after 520 rehearsal frames
(four 16-wave pairs plus two 160-wave pairs), 512-shot impact misses
rose from 13 to 33 of 48. Overall physics misses fell from 45 to 35.
A diagnostic one-second wait cleared all 32 impacts on both builds.
A direct single-voxel path, earlier disjoint rejection, indexed member
iteration and passing bounds by reference did not reliably remove the
spike. Keep the comparison immediate. Do not prescribe a host delay.

On .NET 10, request optimized compilation on first use for the member
loop and the sweep filter. One volley can reach these methods tens of
thousands of times. Keep identical logic on both targets. The initial
experiment held the benchmark driver fixed and rotated launch order
across five blocks of eight waves at 512 after the same rehearsal.

| Build | Impact misses / 40 | Median of launch medians (ms) | All physics misses / 2,560 |
| --- | ---: | ---: | ---: |
| Reference | 12 | 11.01 | 45 |
| Box only | 20 | 10.00 | 20 |
| Optimize member lookup too | 5 | 9.28 | 5 |
| Also optimize the sweep filter | 1 | 8.92 | 1 |
| Also optimize address comparison | 5 | 8.84 | 5 |

Retain the two hints and recheck them after runtime upgrades. Ten
further reversed-order pairs cut impact misses from 22 to 4 of 80,
total physics misses from 77 to 4 and worst impact physics from 16.47
to 13.74 ms. Mean impact fell from 9.43 to 8.44 ms. The median moved
the other way in seven pairs. Pooled median rose from 7.76 to 8.94 ms.
Pooling the five-block screen also raised the median, 7.84 to 8.92 ms.
Taking the median per launch first gives the different result in the table.
Eight pairs with thread counters reproduced the higher pooled median
(8.31 to 9.31 ms) and fewer misses (28 to 7 of 64). Both long runs
improved the median.
Neither build missed a scenario deadline in the ten pairs. Keep this
startup variability under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
and compare actual host cadence. No runtime settings changed.

**First eight waves at 1,024.** The sustained runs had longer opening
physics miss streaks, 2 to 4 ticks and 1 to 2. In eight more pairs
with thread counters, flight misses rose from 1 to 35 of 128 despite
a lower mean (8.77 to 7.77 ms). The first flight took a median 30.1
versus 51.6 million cycles. Total physics misses rose from 69 to 113
and scenario misses fell from five to two. One revised impact took
87.35 ms. Without instrumentation, five rotating blocks raised physics
misses from 69 to 74. Three pairs with four more rehearsal waves
reduced them from 25 to 14. Retain the shorter rehearsal for acceptance.

**Direct entry.** Without rehearsal, four alternating five-wave pairs
cut scenario misses from 23 to 12 at 512 and 55 to 37 at 1,024. One
revised first impact took 116.31 ms at 512 against a reference maximum
of 53.48 ms. Its 85.06 ms backlog cleared in five ticks. In six further
pairs the 512 maximum fell from 52.95 to 49.04 ms and misses from 38
to 18. At 1,024 the maximum fell from 88.44 to 79.69 ms and misses
from 93 to 51. Every direct impact still exceeded 10 ms.

**Controls.** With 520 rehearsal frames, two 12-wave `auto` pairs
cut 512 impact misses from 5 to 2 of 24. At 1,024, impact misses fell
from 24 to 20 but overall physics misses rose from 24 to 27 and one
revised scenario reached 32.77 ms. With unit scan cells, three pairs
missed 0 versus 2 of 36 impacts at 512 and all 36 on both builds at
1,024. No scenario misses there. Two eight-wave 1,024-body spatial
melee pairs missed all 16 initial impacts on both builds. Keep dense
contact with 058.

**Windows x64 NativeAOT.** Three paired 12-wave runs after the same
rehearsal reduced the median of impact medians from 8.14 to 6.33 ms
at 512 and 16.07 to 12.43 ms at 1,024. Both builds fit at 512, missed
all 36 larger impacts and exceeded 31.25 ms twice at 1,024. Both still
allocated 7,200 scenario bytes per wave after wave one. Keep this with
[062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062).
The disposable runner explicitly preserved the GridForge pool cleanup
method and emitted trim warnings. This was a timing control only.

## Final volley check

The JIT listing for `PhysicalCandidates.TryNext` showed a call into a
tiered `SharesAddress` method on every candidate. Moving the individual
address loop to a private helper let the JIT inline the common path
from the first invocation. The helper preserves the address order
and early exit. Four rotating eight-wave launches per variant after
520 rehearsal frames compared the split with and without forcing
the inner bounds comparison inline.

| Variant | 512 physics misses | 1,024 physics misses | 1,024 flight misses | 1,024 scenario misses |
| --- | ---: | ---: | ---: | ---: |
| Reference | 45 | 40 | 6 | 2 |
| Two hints | 9 | 51 | 15 | 1 |
| Split | 5 | 36 | 4 | 0 |
| Split and additional inlining | 4 | 41 | 5 | 1 |

Repeat the 160-wave comparison with `050e7cf3`, still alternating
build order, with the same rehearsal and no pause. Work rows and
terminal states matched. No scenario bytes after the first wave.
Show physics medians by stage, impact misses across all 160 and
the last 152 waves, and whole-run tails in ms.

| Shots and build | Launch / flight / impact | Impact misses total / later | Physics p99 / max / misses | Scenario p99 / max / misses |
| --- | --- | --- | --- | --- |
| 512 Reference 1 | 4.89 / 4.64 / 6.64 | 6 / 2 | 6.55 / 47.29 / 12 | 6.73 / 47.32 / 1 |
| 512 Reference 2 | 4.74 / 4.42 / 6.50 | 4 / 2 | 6.43 / 15.44 / 10 | 6.49 / 15.47 / 0 |
| 512 Split 1 | 3.19 / 3.03 / 4.95 | 3 / 0 | 4.95 / 10.87 / 3 | 5.04 / 10.89 / 0 |
| 512 Split 2 | 3.13 / 2.95 / 4.78 | 0 / 0 | 4.76 / 9.47 / 0 | 4.92 / 9.50 / 0 |
| 1024 Reference 1 | 9.07 / 8.83 / 13.10 | 160 / 152 | 13.02 / 32.01 / 232 | 13.14 / 32.03 / 1 |
| 1024 Reference 2 | 8.95 / 8.56 / 12.66 | 160 / 152 | 12.45 / 28.77 / 187 | 12.63 / 28.79 / 0 |
| 1024 Split 1 | 5.48 / 5.11 / 9.28 | 24 / 16 | 9.11 / 31.44 / 27 | 9.24 / 31.47 / 1 |
| 1024 Split 2 | 5.76 / 5.40 / 9.54 | 55 / 50 | 9.41 / 32.73 / 59 | 9.52 / 32.76 / 1 |

The split left at least 5.05 ms of physics reserve at p99 at 512 and
0.59 ms at 1,024. Longest physics miss streaks changed from four
ticks in all reference sessions to one and zero at 512 and one and
two at 1,024. Reference scenario misses on frames 414 at 512 and
5,150 at 1,024 accumulated 16.07 and 0.78 ms of backlog and recovered
in two ticks and one tick respectively. Both split runs at 1,024
missed on frame 30, the first impact. Deficits of 0.22 and 1.51 ms
cleared the following tick. The short checks below repeat that window.

Pool the first eight waves of the four rotating blocks, both long
runs and eight new alternating pairs. Each build has 14 launches per
size, 112 impacts and 7,168 ticks. These include the opening ticks
above. They are not independent follow-up samples.

| Build | Impact mean / median / misses | Physics p99 / misses | Scenario p99 / peak / misses | Total ms over 31.25 |
| --- | --- | --- | --- | ---: |
| 512 Reference | 10.32 / 8.38 / 36 | 10.89 / 131 | 11.32 / 47.32 / 1 | 16.07 |
| 512 Split | 8.94 / 9.18 / 21 | 9.00 / 21 | 9.08 / 14.00 / 0 | 0 |
| 1024 Reference | 16.19 / 13.64 / 112 | 13.71 / 149 | 16.00 / 48.07 / 8 | 46.57 |
| 1024 Split | 15.70 / 12.92 / 107 | 12.44 / 148 | 17.03 / 38.80 / 10 | 29.11 |

At 512, the split removed all 95 early launch and flight misses.
The typical early impact still cost 0.80 ms more. At 1,024 launch
misses rose from 14 to 18 and flight misses fell from 23 to 21.
Seven reference scenario misses and nine split misses were first
impacts. The others were on frame 27 for the reference and 467 for
the split. Worst backlog fell from 16.82 to 7.55 ms, clearing in two
ticks versus one. Recheck the early impact median, first launch,
flight and scenario p99 at host cadence with [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

Three final pairs per control used the split and the reference.
Direct five-wave scenario misses fell from 18 to 9 at 512 and 47 to 24
at 1,024. At 1,024 direct mean impact fell from 54.55 to 43.31 ms
but the median rose from 41.33 to 41.99 ms. With the usual rehearsal,
12-wave `auto` impact misses fell from 7 to 3 at 512 and 36 to 23
at 1,024. At 1,024, launch plus flight misses rose from 7 to 12 and
scenario misses fell from two to one. The same 12-wave NativeAOT
continuous control reduced pooled impact medians from 8.24 to 6.32 ms
at 512 and 15.92 to 12.93 ms at 1,024. Both builds still missed all
36 larger impacts. NativeAOT scenario misses fell from two to zero.
The recurring allocation remained.

**Startup decision, 2027-01-01.** The owner accepted the split for
review with the startup tradeoff open under 061. In the 14 pairs the
512-shot first impact median fell from 14.3 to 9.3 ms. Waves four
through six rose from 9.0/8.1/7.8 to 9.5/9.4/9.0 ms. Requesting early
optimization on the outer sweep loop as well did not clear the tradeoff.
In five paired launches at 512 the pooled early impact median rose
from 8.53 to 8.76 ms. At 1,024 scenario misses rose from one to two.
Discard that extra hint. Keep the default host policy.

**059 decision.** Keep 512 as the tested post-startup spatial control,
with zero impact misses after wave eight in both final range pairs.
At 1,024 the range still exceeded the physics cap on 66 of 304 later
impacts. Both earlier open battles at 512 stayed within the physics
cap in 3D. At 1,024 three of 320 impacts exceeded it. Keep 128 combat
shots distinct from 1,024 on the range. Close on these measured limits.
First use stays with 061. Reopen if a host needs the upper burst,
if its reserve disappears at 512 or if the sustained miss pattern
changes. No claim about packed ranks or the whole game follows.

## Packed stress

The reference and the original box experiment rejected `battle-2d` and `battle-3d`
`256 packed reuse off` at frame 29 after 128 handoffs (half the fighter count). In a separate
reference diagnostic with the cap raised to 1,024, the queues processed
504 / 336 handoffs, including returns to shots. All 32 final per-shot
iteration counts were zero and the impact check rejected both runs.
A new translational pass resets that counter. Verify ordered events,
receiver recoil and cumulative per-source work before treating it as a
whole-tick result. Retain the rejection and the original guard. Do not
infer lost impacts or a supported density from this probe.

[The 058 follow-up](capacity-melee-evidence.md#packed-receiver-handoffs)
traced each return, corrected per-body counts and retained the packed
rejection at the configured allowance.
