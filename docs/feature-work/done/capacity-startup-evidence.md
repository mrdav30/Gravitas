# Runtime compilation, scheduling and rehearsal

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[First use](#first-gameplay-action) · [Tiering](#volley-tiers) · [Early combat](#early-combat) · [Phase 9](#phase-9) · [Native allocations](#native-warm-allocations)

<a id="first-gameplay-action"></a>

#### 2026-12-23 · First gameplay actions and loading

[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061) concerns the
first use of a gameplay path. Eight warmup frames already move and sense in the
arena. They never fire a projectile. A host can pay much of the first-shot cost
during loading by rehearsing the action in a separate world. Keep this optional.
The same policy can cost more in loading than it saves in play.

**Baseline.** Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16, Release.
Archive `669a7ab9` and its CI dependencies, including FixedMathSharp `7aa5c59`.
Build with `UseLocalLsfStack=true`. Use the
[sustained commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
with two cycles, frame CSV and a fresh process per run. On unchanged HEAD, the
first 128-player spatial objective impact took 97.47–99.76 ms across three
launches with tiering off and 53.20–83.94 ms at defaults. The first 128-shot
planar volley took 379.05–478.00 and 105.49–133.48 ms respectively. These are
whole scenario times. The second volley still took 42.68–53.29 ms at defaults,
despite zero impact bytes.

**Attribution.** In a disposable build, sample stepping-thread `JitInfo` time
and method count, timestamp and allocated bytes around commands, each simulation
phase and queries. Split arena registration from pre-step sweeps. With tiering
off, one cold run per scene gave the following results. JIT time falls inside
the elapsed window.

| First action                        | Scenario ms | Thread JIT ms | Methods | Scenario bytes |
| ----------------------------------- | ----------: | ------------: | ------: | -------------: |
| Spatial objective 128, fire on 23   |       54.35 |         47.90 |      56 |      2,031,672 |
| Spatial objective 128, impact on 24 |       97.96 |         90.62 |      84 |        199,168 |
| Planar objective 128, impact on 24  |       71.87 |         66.07 |      69 |        119,016 |
| Planar volley, impact on 30         |      425.47 |        415.31 |     300 |        297,504 |
| Formation 32 Hz, first queries on 9 |       84.81 |         80.44 |      61 |         33,112 |

The first spatial impact spent 32.50 ms compiling during sweeps and 58.11 ms in
late simulation. The 2.03 MB on the previous frame was almost entirely
registration. In the same process after a 16-player rehearsal through respawn,
the fresh 128-player world still allocated 2,031,672 and 199,168 bytes. Both
ticks compiled zero methods on that thread. Return impact in the match allocated
zero bytes. Treat process preparation and world capacity separately.

**Controls.** In two launches per variant, rehearse the same 35 frames with 16
players and enter a new 128-player objective match. Without shots the spatial
impact still took 98.22–98.69 ms. Including shots brought it to 5.74–6.55 ms.
Clearing the benchmark's GridForge and selected SwiftCollections pools after
rehearsal gave 5.92–6.19 ms. The planar equivalents were 71.80–77.24, 4.95–5.75
and 4.90–5.09 ms. This control covers only those pools. A small scene can
exercise the relevant code here, but a different roster may miss a shape, query
or response path.

**Matched runs.** The opt-in `GRAVITAS_STRATEGY_REHEARSAL_FRAMES` setting reuses
each scenario's actual opening schedule and population. Compare zero with 35 for
either objective arena, 31 for the volley and 25 for formation. Count the eight
initial ticks in each prefix. The next match always starts from frame one.
Measure from the start of capture through match frame eight, including
rehearsal, teardown, setup and checks. Process launch and sample array
allocation precede this window. Keep the match's first-use allocations in its
frame CSV.

Two pairs per scene, reversing order, produced these ranges with tiering off.
All times are milliseconds. The action column covers the entire scenario tick,
including queries. The first formation action is a selection and targeting
query, before movement.

| Scene                               | Load cold | Load with rehearsal | First action cold | First action after rehearsal |
| ----------------------------------- | --------: | ------------------: | ----------------: | ---------------------------: |
| Spatial 128 objective, impact 24    |   814–828 |         1,185–1,628 |      96.90–106.20 |                    6.07–7.27 |
| Planar 128 objective, impact 24     |   635–666 |             898–972 |       72.20–81.38 |                    4.91–5.92 |
| Planar volley, impact 30            |   504–512 |         1,056–1,095 |     388.02–421.69 |                    7.18–7.83 |
| Formation 2,048 at 32 Hz, queries 9 |   447–487 |             674–707 |       72.97–76.61 |                    2.41–3.00 |

In the spatial case loading allocations rose from 6.53 to 15.22 MB on the
stepping thread. The first return impact took 6.22–7.64 ms after rehearsal.
Other ticks still missed. One rehearsed spatial session peaked at 18.29 ms in
cycle two, one planar session reached 61.56 ms and a formation march reached
75.85 ms with zero bytes. Replacing the whole formation at frame 169 still took
36.72–37.20 ms and allocated about 14.88 MB. Keep
[057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057) separate.

Two further spatial and volley pairs overlapped other builds. Spatial impact
still fell from 184.43–270.58 ms to 11.28–12.19 ms, but the prepared runs had 48
and 39 scenario misses versus 29 and 36 without preparation. The slowest
prepared return impact reached 54.31 ms. Keep these runs separate from the first
two pairs. They cannot establish a sustained improvement.

**Repeat after the competing builds.** Other applications remained active. Two
more reversed pairs with tiering off reproduced the first-impact drop. Spatial
went from 131.36–148.14 to 6.26–6.95 ms, planar from 93.81–95.74 to 5.52–6.27 ms
and volley from 489.94–498.47 to 8.07–10.91 ms. Two later frames missed. An
unrehearsed spatial run reached 18.60 ms on frame 50 and a rehearsed planar run
reached 35.96 ms on frame 127. Rehearsing just eight ticks still left spatial
impact at 111.92–118.15 ms and volley at 445.73–454.79 ms.

For [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060), compare HEAD
with the 35-frame rehearsal over six cycles at 128 in each spatial layout. All
1,080 measured frames per layout matched work and terminal state. After cycle
one, physics allocated zero bytes, with 88 scenario bytes on the objective and
zero dispersed in each run. Of ten later impacts per run, peak physics was 6.23
/ 5.33 ms on the objective and 4.94 / 4.62 ms dispersed (HEAD / rehearsal). Only
HEAD missed a later scenario interval, at 29.70 ms on frame 317. These small
samples on a shared machine cannot establish a change in sustained performance.

**Runtime controls.** Remove `DOTNET_TieredCompilation` for runtime defaults. In
two reversed pairs the same first spatial impact fell from 67.34–67.93 to
18.34–24.29 ms. The planar volley fell from 111.05–111.13 to 41.36–49.52 ms.
Both still missed the full interval. Planar arena impact fell from 32.66–36.46
to 14.21–14.24 ms. In a separate default-tier volley probe the second impact
spent 40.26 ms with zero stepping-thread compilation. This probe cannot assign
background compilation or scheduling time.

At defaults on the shared machine, two further launches rehearsed a complete
cycle. At 188 frames, loading the spatial objective took 2.58 seconds. The first
impact took 9.31–11.51 ms and both sessions fit the scenario interval, though
first-impact physics still exceeded 5 ms at 5.57–8.22 ms. With 72 frames of
volley rehearsal, loading took 816–833 ms and impacts still missed at
49.50–50.12 ms on frame 30 and 39.77–48.42 ms on frame 94. More rehearsal alone
is unreliable.

A disposable publish comparison used `-f net10.0 -r win-x64`,
`--self-contained false` and `PublishReadyToRun=true` versus `false` without
rehearsal. At defaults, precompilation brought the first volley from 107.02 to
25.31 ms, but spatial impact still took 19.82 ms and the return hit took 18.28
ms. With tiering off, spatial return rose from 5.92 to 13.17 ms. Treat this
single pair per policy as a deployment experiment. Keep the runtime defaults and
packaging decisions with the host.

**The 24,624 bytes.** In a disposable .NET 10.0.16 x64 probe, read the length of
the CoreCLR `CastHelpers.s_table` array and thread bytes at the same phase
boundaries starting on frame 22. In 36 fresh spatial 64 dispersed launches it
grew from 3,078 to 6,150 integers four times during frame 23 registration and
five times during frame 24 pre-step sweeps. In each case that phase gained
exactly 24,624 bytes. The sweep otherwise allocated zero.

The first 36 planar 128 objective launches showed no expansion on those frames.
To vary runtime type layout, resolve 1 through 90 unrelated empty types before
the run, one count per process. Six launches caught the same increase in
registration and two in `LateSimulate` on frame 23. Physics went from 50,456 to
75,080 bytes in those two. Work and terminal hashes matched within each probe
through frame 25. These tests locate the charge. Production frequency remains
unknown. Instrumentation itself can move the expansion.

The
[runtime allocation](https://github.com/dotnet/runtime/blob/v10.0.16/src/coreclr/vm/castcache.cpp#L35)
uses a new array. Its 6,150 four-byte elements plus the x64 array header account
for all 24,624 bytes. Keep the bytes in measurements. No Gravitas pool change or
dependency on private runtime fields is warranted. Historical runs without a
trace cannot be attributed from size alone. The first two cold volley launches
also differed by 24,624 bytes on frame 30 (297,504 and 322,128 bytes). Trace the
volley separately if it recurs outside startup.

**Verification.** Compare `Work`, terminal state and each observed match frame
against HEAD. Separate replay processes also matched every recorded state and
occupancy, including the full digest over the initial eight frames, with the
four prefixes above. Both melee dimensions matched with zero and 18 rehearsal
frames. ReleaseLean also matched the spatial objective and volley replays.
Replay checked disposal and repeated the first cycle in another fresh world.
Local captures are in `artifacts/startup-061-669a7ab9/`.

**Decision.** Use
[action-specific preparation](../../site/guides/WORKLOAD_TUNING.md#check-the-first-gameplay-action)
as a host experiment. Keep the authoritative world untouched and check later
frame tails alongside loading cost. No changes to runtime defaults, collision
response or projectile scheduling. Keep
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061) active for
deployment settings that still miss. The [volley investigation](#volley-tiers)
compares tier promotion and thread scheduling on frames 30 and 94.

<a id="volley-tiers"></a>

#### 2026-12-24 · Planar volley compilation and scheduling

[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061) has two distinct
costs. A single rehearsal moves first-use compilation into loading. The same
thread can still execute slow code for several volleys. Interruptions add
variability on a busy machine.

**Baseline.** Archive `c4989ab1` with its CI pins. Use Windows x64, i7-9700K,
Release, SDK 10.0.405, .NET 10.0.16 and the
[sustained volley](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
at 32 Hz. Run two cycles per fresh process. Compare frame 30 with frame 30 and
94 with 94 across policies. Both have 96 hits and 32 clear lanes. The second
reuses projectiles and allocates zero impact bytes. Report scenario milliseconds
against 31.25 ms and check physics separately against 10 ms. Include disposable
world setup and teardown in loading.

Before edits, four default launches per preparation in balanced order gave these
ranges in milliseconds. Both nonzero prefixes fire exactly once.

| Rehearsal frames | Load through warmup |      Frame 30 |    Frame 94 |
| ---------------: | ------------------: | ------------: | ----------: |
|                0 |             277–416 | 117.03–169.58 | 42.77–54.51 |
|               31 |             558–805 |   40.47–60.36 | 15.31–49.99 |
|               72 |             716–988 |   41.26–55.46 | 14.53–29.96 |

**What executed.** Bracket complete scenario ticks in a disposable copy with
stepping-thread `JitInfo`, Windows dispatch counters, `QueryThreadCycleTime` and
timestamps. Validate dispatch counting with a deliberate sleep outside gameplay.
Across four launches per prefix (31 and 72) and policy (defaults, Quick JIT off,
tiering off), no measured impact compiled a method on the stepping thread or saw
a Gen 0 collection. At defaults, median thread cycles were 172 million on frame
30 and 120 million on 94. Disabling Quick JIT gave 28 and 29 million. Frame 94
at defaults had zero process-wide method completions in all eight probes. A zero
count alone cannot establish which code version was executing.

In separate EventPipe runs, match the sampled instruction pointer on the
stepping thread to native address ranges in earlier verbose method-load events.
In one 31-frame trace all 23 resolved samples on frame 30 and 15 of 16 on 94
were quick-compiled, including instrumented versions. For example,
FixedMathSharp's `ShiftLeftMagnitude` loaded quick code at 550 ms, instrumented
quick code at 1,021 ms and optimized tier 1 at 1,994 ms. Match impacts started
at 870 and 1,109 ms. In a repeat the same method reached tier 1 at 4,962 ms.
Later impacts used a mix of tiers. These sparse samples identify execution
modes. Treat the stacks as leads for follow-up.

In the first trace, 78 of 182 impact samples across 16 match cycles included
both `TryGetDynamicRelativeContinuousCollisionHit` and `TrySweepCircleConvex`.
That includes 14 of 48 samples in the last eight cycles. A 72-frame trace also
showed both calls in 14 of 45 later samples. A second 31-frame trace yielded
just three later samples, none with both. This supports checking
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059) after promotion.
It does not quantify the savings available.

**Scheduling.** Dispatch counts record interruptions without giving their
duration. In two 31-frame controls paced from match frame 9 against absolute 32
Hz deadlines, frame 30 cost 124–127 million thread cycles but took 39–256 ms
with 94–247 switches under load. Across all four paced 31-frame defaults, frame
30 missed every time. A 1.5-second wait after disposal also left both prefixes
over budget in two launches each. Keep cycles and elapsed time separate. Other
builds and tests overlapped portions of this investigation.

**Host settings.** On uninstrumented HEAD, change one process variable at a
time. Reverse policy order for a second pass. The table combines two launches at
31 and two at 72 frames per setting. Values are medians in milliseconds. The
delay override is a diagnostic control.

| Setting                           |  Load | Frame 30 | Frame 94 |
| --------------------------------- | ----: | -------: | -------: |
| Runtime defaults                  |   723 |    50.96 |    33.59 |
| `DOTNET_TieredPGO=0`              |   648 |    38.47 |    22.49 |
| `DOTNET_TC_CallCountingDelayMs=0` |   589 |    31.38 |    29.39 |
| `DOTNET_TC_QuickJitForLoops=0`    |   840 |    27.75 |    25.14 |
| `DOTNET_TC_QuickJit=0`            | 1,166 |     8.37 |     7.77 |
| `DOTNET_TieredCompilation=0`      | 1,200 |     8.49 |     9.04 |

With Quick JIT disabled, both impacts fit both budgets across this four-launch
comparison. The extra loading time matters. Disabling
[Quick JIT](https://learn.microsoft.com/en-us/dotnet/core/runtime-config/compilation#quick-jit)
makes non-precompiled methods optimize on first use. Unrehearsed paths can still
stall. The host owns this process-wide choice.

With 31 rehearsal frames, an initial 32-cycle HEAD comparison gave 8.49 / 7.95
ms median impact over the last 16 cycles at defaults / Quick JIT off. Two
further pairs during contention gave 28.02 / 14.71 and 13.29 / 14.01 ms. A Quick
JIT off impact reached 102.57 ms. Treat these as burst observations. No
sustained gain or guaranteed frame time follows.

**Time or calls?** In a separate disposable control, start the match nine
seconds after starting preparation. Rehearse either one volley through frame 31
or 16 through frame 991 in one world, dispose of it and wait out the difference.
Keep both matches at two cycles under runtime defaults. Nine seconds is an
experimental control. An earlier 4.2-second window proved too short under
contention. All four long prefixes exceeded it before disposal and one return
impact took 37.29 ms.

Four pairs with two in each order gave the following results. Match setup and
eight warmups followed the common deadline. All loads through warmup took
9.008–9.061 seconds. Impact allocations matched at 296,808 bytes on frame 30 and
zero on 94.

| Volleys rehearsed | Frame 30 scenario ms | Frame 94 scenario ms | Median thread cycles on 30 / 94 |
| ----------------: | -------------------: | -------------------: | ------------------------------: |
|                 1 |          57.95–73.42 |          36.35–39.21 |               198 / 123 million |
|                16 |            6.68–9.10 |            6.34–8.25 |                 27 / 25 million |

Waiting alone left both bursts over the tick interval. Repeated use gave the
runtime opportunities to count calls, profile them and execute optimized code.
These probes cannot prescribe a universal number of repetitions.

**Without a timed wait.** Let `GRAVITAS_STRATEGY_REHEARSAL_FRAMES` span multiple
cycles independently of the two measured cycles. Use the existing 4,096-cycle
session limit. The benchmark still stores only match observations. Compare the
same Release benchmark with identical runtime DLLs across four fresh launches
per row on the shared machine, reversing run order. The 991-frame case starts
the match immediately after rehearsal and disposal.

| Preparation              |     Load ms | Frame 30 ms | Frame 94 ms | Impacts over 10 ms physics |
| ------------------------ | ----------: | ----------: | ----------: | -------------------------: |
| Default, 31 frames       |     773–842 | 53.11–58.59 | 36.35–64.45 |                        8/8 |
| Default, 72 frames       |   969–1,035 | 55.97–66.91 | 36.28–43.80 |                        8/8 |
| Default, 991 frames      | 2,373–3,131 |  9.52–18.35 | 11.26–14.46 |                        7/8 |
| Quick JIT off, 31 frames | 1,248–1,708 |  8.01–12.53 |  9.09–27.77 |                        5/8 |

All 512 scenario ticks per row fit 31.25 ms in the last two rows. For the same
31- and 72-frame controls on HEAD the first impact took 47.18–77.89 and
41.09–59.68 ms. All eight still missed. The extra rehearsal changes preparation
only. The 991-frame load allocated 9,296,968 bytes on the stepping thread. The
first actual impact still allocated 296,808 bytes and the second zero.

In one additional 32-cycle run each, median impact over the last 16 cycles was
10.89 ms (default, 31), 10.31 ms (default, 991) and 11.55 ms (Quick JIT off,
31). All three allocated 3,424 physics bytes after cycle one. With Quick JIT off
and no rehearsal, a separate first impact reached 587.71 ms.

**Verification.** Use the same runtime DLLs from HEAD with the changed benchmark
and disposable probes. Compare every match row, ordered work, terminal state and
separate replay captures. Prefixes 0, 31, 72, 73 and 991 matched the original
two-cycle volley replay. ReleaseLean matched at 991 frames. Both melee and arena
dimensions and the 32 Hz formation also matched with rehearsal longer than the
measured session. Invalid and out-of-range inputs failed before play. Captures
are in `artifacts/tier-061-c4989ab1/`. This is Windows x64 evidence only.

**Decision.** For
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061), test one
representative rehearsal with Quick JIT off in a dedicated .NET host that
controls its runtime policy. Where the process is shared or defaults must stay,
compare repeated representative actions during loading. Charge preparation and
check the first unrehearsed action too. Keep clocks, scheduling and compiler
policy outside Gravitas. Verify the actual host reserve in [Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10).
For [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059), profile
moving targets after promotion so startup cannot masquerade as recurring CCD
cost.

<a id="early-combat"></a>

#### Early melee and volley execution

**Keep the math and velocity changes.** The short volley slowdown
reversed on retest. Rehearsing combat reduced early misses while
adding seconds to loading. Turning off Quick JIT helped early fire
but made later melee more expensive. Keep the runtime defaults for
the next comparison.

**2026-12-30 · [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
and [059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
Start with committed `199f1fdb` and its CI source revisions, including
FixedMathSharp `142a0ddc`. For the previous build swap only Gravitas
and FixedMathSharp for `8dbdf7e3` and `e6f8fd3d`. Use Windows x64
Release on an i7-9700K, SDK 10.0.405, .NET 10.0.16 and normal scheduling.
Keep all six solver passes and the same commands. The physics allowance
is 10 ms and the scenario ceiling is 31.25 ms.

**Where to look.** In the [previous comparison](capacity-melee-evidence.md#melee-motion), the
clash improved but the next 16 ticks accounted for most of the added
repeat misses. Separate the second fight's strike and hold (82–97)
from its clash (81). For synchronized fire isolate launch through
impact (91–94). The short `volley-3d 512 sync continuous` times a
third world after two checks. The sustained command starts a fresh
match. Keep the two populations separate.

**Code in use.** In a disposable runner bracket both simulation phases
with QPC, stepping-thread cycles, context switches, thread and process
`JitInfo` deltas and collection counts. In separate EventPipe runs
join sample stacks on the stepping thread to the latest loaded method
range at each timestamp. Count the innermost resolved LSF frame outside
the runner. All eight traces reported zero lost events. Sample counts
show which code ran. Exclude trace timings from comparisons.

- In spatial strike and hold, 52 of 84 samples ran instrumented quick
  code versus 20 of 76 on the previous build. The cull distributor
  getter accounted for 16, with optimized code loaded after this window.
  By cycle six all 43 spatial samples ran optimized code. Planar had
  18 of 47 instrumented samples in cycle two and 2 of 29 in cycle six.
- In the sustained spatial volley, 44 of 47 samples ran instrumented
  code. Twenty were in `SwiftList<T>.AddRange`. The same method ID
  reached optimized code later. In the short command, the most frequent
  frame on the first measured launch through impact was already optimized
  `GridTracer.AddCoveredGridVoxels` on both builds.
- Count dense row copies separately before `AddRange`. Spatial melee
  at frame 82 copied 6,912 rows, equally split between lengths two
  and three. Volley impact at 94 copied 9,600 rows, 5,760 of length
  two and 3,840 of length three. Neither would benefit from a
  single-voxel shortcut.

**Same commands, different clocks.** Run three sustained cycles on
`199f1fdb` in both orders. In one run issue commands back-to-back.
In another, wait only before frames 73 and 137 until 2.25 and 4.25 s
from the first live command. In the third, wait before every command
until `(frame - 1) / 32` seconds from that origin. Round positive
sleeps up to whole milliseconds and keep late commands. Check the
actual start of each cycle separately from process startup. Compare
each against the uninstrumented three-cycle reference.

The table shows **millions of stepping-thread cycles** summed over the
second strike and hold or launch through impact (forward / reverse).
The clock probes included runs under competing CPU load. Use them to
distinguish changes in thread work from off-CPU delay. Reserve timing
comparisons for the separate runs below.

| 512 workload | Back-to-back | Wait at cycle boundaries | Schedule every tick |
| --- | ---: | ---: | ---: |
| Spatial melee | 601 / 532 | 346 / 373 | 345 / 393 |
| Planar melee | 607 / 731 | 395 / 425 | 390 / 408 |
| Spatial volley | 432 / 580 | 618 / 611 | 215 / 193 |

Melee used fewer thread cycles with both schedules. For volleys only
per-tick pacing reduced cycles. All four second-volley ticks still
missed in both paced runs. Gen 0 counts stayed flat in these windows.
The stepping thread spent at most 0.2 ms compiling during the second
burst. It can run expensive intermediate code even while compiling
almost nothing itself.

**Match the launch too.** Boundary waits left only 154–156 ms from
frame 73 to 91 versus 552–553 ms with per-tick pacing. Repeat both
schedules in both orders, also waiting before command 91 until
3.15 s from runner initialization. Physics on that tick started
3.164–3.174 s from initialization. The four ticks used 628 / 631
million cycles with boundary waits versus 178 / 182 paced. The
former now included about 17 ms of stepping-thread compilation.
The extra wait put both runs behind schedule, so the four ticks
ran back-to-back. The difference reflects preceding cadence, even
at similar launch times. The experiment cannot isolate a particular
compiler queue or scheduling delay.

**Stock runner.** Use the [early combat commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#early-combat).
Run four fresh processes per condition, reversing order and rotating the
starting condition halfway through. Use medians for time and totals for
misses. Retry trials with detected overlapping .NET jobs.
Count every physics tick above 10 ms and every
scenario above 31.25 ms across 2,560 ticks per row. Later cost is the
average physics time per 64-tick cycle within cycles 6–10, then the
median across processes. All times are ms. “Quick off” sets only
`DOTNET_TC_QuickJit=0` for the entire benchmark process.

| Workload | Practice cycles | Load | First clash or impact | Later cost | Physics misses | Scenario overruns |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| Spatial melee | 0 | 248 | 52.91 | 212 | 223 | 46 |
| | 1 | 1,422 | 19.87 | 216 | 71 | 11 |
| | 1, Quick off | 1,061 | 10.99 | 270 | 29 | 0 |
| | 8 | 3,471 | 9.01 | 213 | 3 | 0 |
| Planar melee | 0 | 230 | 56.33 | 128 | 159 | 51 |
| | 1 | 1,154 | 22.25 | 127 | 110 | 13 |
| | 1, Quick off | 861 | 12.69 | 171 | 37 | 0 |
| | 8 | 2,634 | 10.10 | 126 | 3 | 0 |
| Spatial volley | 0 | 269 | 57.34 | 114 | 170 | 29 |
| | 1 | 931 | 38.51 | 92 | 86 | 13 |
| | 1, Quick off | 989 | 8.02 | 92 | 2 | 0 |
| | 8 | 2,487 | 16.39 | 78 | 48 | 0 |

**Costs moved into loading.** Eight practice cycles added about 3.22 s
spatial and 2.40 s planar before the match. Across ten fights, median
load plus summed scenario time rose from 3.73 to 5.81 s spatial and
2.83 to 4.06 s planar. The gain is smoother play. With one or eight
practice cycles at defaults, stepping-thread load allocation rose from
4.62 to 16.36 MB spatial, 3.03 to 8.86 MB planar and 3.31 to 12.14 MB
for volleys. Measure retained memory separately. Planar
matches recorded a gen 2 collection in every rehearsed run and none
without practice. Quick off showed a 24,624 B spread in load allocation
for each workload. Keep that variation under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061)
until an allocation trace identifies it. A fresh match still allocates on first use. Repeat physics allocated zero bytes in cycles 2–10.

**How much practice?** In four additional spatial volley pairs
compare 520 and 1,032 rehearsal frames at defaults. Eight versus
16 cycles cost 2,479 versus 3,273 ms of loading, both at 12,144,880 B.
Median first impact fell from 16.01 to 7.21 ms. Misses went from
61 to zero out of 2,560 and scenario overruns from one to zero.
A single exploratory framework-dependent win-x64 ReadyToRun publish
shortened initial melee loading but increased total physics in both
ten-fight runs. Keep precompilation a separate deployment experiment.

**Short command.** In four further pairs, compare the prior build
with `199f1fdb`. Median physics over 128 measured ticks went from
241.30 to 193.82 ms and misses from 32 to 10
out of 512. With tiering disabled, totals were 187.53 and 187.26 ms
with one miss each. The initial two default pairs missed eight ticks
on each build in each run. Keep the [earlier adverse result](capacity-melee-evidence.md#melee-motion).
The direction changed across launches. These comparisons do not
establish a repeatable penalty from either library change.

**32 Hz deadline check.** In a separate disposable runner play three
cycles twice in opposite orders. Rehearse unpaced. Start a fresh
schedule before frame one, sleep as above before each command and
check completion after `SustainedRun.Record` against `frame / 32`.
Count all 384 measured ticks per condition. Late finishes include
wake delay, observation, backlog and the final tick's terminal hash.
The last column isolates that tick within the late counts.

| Workload | Practice cycles | Physics misses | Scenario overruns | Late finishes | Of those, final ticks |
| --- | --- | ---: | ---: | ---: | ---: |
| Spatial melee | 0 | 79 | 15 | 54 | 0 |
|  | 8 | 2 | 0 | 5 | 2 |
|  | 1, Quick off | 7 | 0 | 2 | 2 |
| Planar melee | 0 | 48 | 14 | 53 | 0 |
|  | 8 | 2 | 0 | 2 | 1 |
|  | 1, Quick off | 7 | 0 | 1 | 1 |
| Spatial volley | 0 | 22 | 6 | 15 | 0 |
|  | 8 | 0 | 0 | 2 | 2 |
|  | 16 | 0 | 0 | 0 | 0 |
|  | 1, Quick off | 0 | 0 | 2 | 2 |

**Host decision.** Keep practice duration and runtime policy with the host.
In [Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10), test the smallest useful practice set on the
shipping build with its loading budget, gameplay and real deadlines.
Keep direct entry as a control. Neither isolated workload establishes
combined capacity.

**Verification.** All measured work rows and terminal hashes matched
their references. Separate ten-cycle replays matched all 640 measured
rows and full digests across the prior build, direct entry, one and
eight practice cycles and one with Quick off, plus 16 for spatial fire.
The short run matched trace `26a2b94c2317c8a8e936f07a367b3f21`.
Local evidence is under `artifacts/early-199f1fdb/`.

<a id="phase-9"></a>

### Phase 9 — Runtime execution, warmup and scheduling

**2026-12-28 · Runtime comparison.** The earlier
[055](capacity-movement-evidence.md#partition-detachment) difference did not reproduce reliably.
A real budget problem remains. Even with normal tick pacing the public
loop regularly exceeded the physics allowance. For
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061), rehearsing
the actual action helped more than repeating setup. A single rehearsal
did too little for spatial fire. Keep compilation and loading choices
with the host.

#### Revisiting the crossing result

Windows x64, i7-9700K, .NET 10.0.16, SDK 10.0.405, Release. Start from
`c6e8fb17` and its CI pins (FixedMathSharp `f038d792`, SwiftCollections
`1ea7caf5`, GridForge `0f9b614d`, Chronicler `66e67060`). The historical pair
uses its own pins including FixedMathSharp `520905f9`. Check the loaded
DLLs against each build. Use the same crossing driver in all three.
Run the [1,024-body fixture](https://github.com/mrdav30/Gravitas/blob/68c5b417ccdba8b376e08d3edbbfb13105036643/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-055)
at 32 Hz. Advance 33 ticks, run 16 more, reversing spin before each
except the first, then reverse before each of 48 timed steps. Repeat in
a new world for the other origin layout. Both layouts retained their own
terminal hash. Public inspection in a separate pass counted 27,648
memberships and 9,216 departures each measured tick.

On HEAD the first offset-mass window took 13.99 ms on the 25th sorted
step, then 9.77 ms when that layout returned. Compare parent `3a27ed0a`
(A) and child `3d321e84` (B) in fresh processes. Run AB, BA, BA, AB,
alternating which layout starts each pair. Repeat that block once.
Run a block with identical HEAD binaries and repeat both controls on
logical CPU 4. Below are medians over the first window per process and
pooled miss counts. All measured crossings allocated zero stepping-thread bytes.

| Windows, first 48 | Pairs | Total ms A / B | Billion thread cycles A / B | Over 10 ms A / B | Over 31.25 ms A / B |
| --- | ---: | ---: | ---: | ---: | ---: |
| Parent / child | 8 | 589 / 590 | 2.07 / 2.05 | 233 / 228 | 8 / 7 |
| HEAD / HEAD | 4 | 688 / 594 | 2.17 / 2.08 | 157 / 118 | 16 / 4 |
| Parent / child pinned | 4 | 1,401 / 1,377 | 3.89 / 3.80 | 192 / 192 | 57 / 59 |
| HEAD / HEAD pinned | 4 | 1,442 / 1,294 | 3.66 / 3.76 | 192 / 192 | 64 / 51 |

The normal paired change on the 25th step was +0.04 ms median,
−0.11 when B went second and +0.75 when B went first. Even identical
binaries moved more. Second windows took 476 / 467 ms without pinning,
651 / 663 pinned. The large pinned increase in cycles rules out explaining
that entire slowdown as a thread waiting to run.

**Public loop.** Supply the same spin via `AddAngularImpulse`, checking
exact angular velocity. Reverse layout order on a second launch. Compare
tight execution with sleeping to absolute deadlines from tick one, without
skipping late steps. Both matched the original hashes. Across 192 measured
steps per OS, tight → paced physics misses above 10 ms were 79 → 120 on
Windows and 160 → 168 on Ubuntu x64 under WSL. No paced physics step took
31.25 ms. Including wake lateness (up to 15.44 / 1.09 ms), commands and
physics, two Windows steps and zero Linux steps finished past their deadline.
These are synthetic host loops. Real steering and game work remain unmeasured.

#### Compilation and scheduling

On HEAD, rotate four launch orders and alternate the starting layout.
Run both layouts twice per process. Change one environment variable per
launch. All four comparisons are untraced. Times are medians across
four launches, using the 25th sorted step for each window. Miss counts
pool all 192 steps per window.

| Process setting | First → fourth window, ms | 25th step, first → fourth, ms | First → fourth steps over 10 ms out of 192 |
| --- | --- | --- | --- |
| Defaults | 589 → 474 | 10.41 → 9.68 | 117 → 64 |
| `DOTNET_TC_QuickJit=0` | 523 → 524 | 10.72 → 10.77 | 192 → 192 |
| `DOTNET_TieredPGO=0` | 520 → 521 | 10.69 → 10.75 | 192 → 190 |
| `DOTNET_TieredCompilation=0` | 519 → 520 | 10.69 → 10.72 | 192 → 192 |

Separate EventPipe captures showed quick, instrumented and optimized
Tier 1 loads at defaults. With PGO off, tiering continued without
instrumented loads. With Quick JIT or tiering off, the observed Gravitas
methods loaded optimized code directly. Neither comparison isolates
profiling from code generation. Background compilation continued with
Quick JIT off and stopped with tiering off. The settings event was absent.
Recheck tiers on deployment.

- In a Windows counter pass, the first 48 crossings spent 626 ms elapsed,
  about 578 ms thread CPU and 2.16 billion cycles. The simulation thread
  compiled four methods in 30 ms, three on a single 46 ms step. The next
  window took 481 ms with no simulation-thread compilation. CPU readings
  have 15.625 ms granularity. Use them only over many steps.
- In a separate trace, align QPC step intervals to method IDs, code ranges,
  sampled stacks and collections. During the first window 96 Gravitas,
  GridForge or FixedMathSharp method loads advanced to optimized tiers,
  including partition retirement and voxel removal. In 25 of 198 samples
  on the simulation thread, the innermost matched frame in these
  libraries ran instrumented code.
  The next window had zero such samples in 260 and no further promotions
  in those libraries.
  These counts show changing code during play. They cannot assign the cost
  to one method.
- The pinned counter pass took 1,311 ms, about 1,016 ms thread CPU and
  3.61 billion cycles with 1,079 switches. Process compilation overlapped
  the window (275 ms) but none ran on the simulation thread. Windows
  switch counts cannot separate blocked from runnable time. In WSL,
  `/proc/thread-self/schedstat` recorded under 0.1 ms runnable delay in
  each sampled crossing window. Guest CPU accounting was coarse and missed
  time across sleeps. It cannot measure time withheld from the VM.
- At planar impact 30, the Windows simulation thread compiled 537 methods
  in 41.8 of 51.7 ms, then none at 94 or 158. WSL measured 33.5 of
  44.9 ms. One rehearsal removed first-impact simulation-thread JIT in
  both captures. The 512-shot WSL first impact still spent 12.3 of 48.9 ms
  compiling after rehearsal. No collection overlapped these sampled impacts
  or crossing windows.
- All ten Windows traces reported zero lost events. Tracing changed the
  first crossing total from 626 to 922 ms and planar first impact from
  51.7 to 60.5 ms relative to the counter passes. Compare the uninstrumented
  trials for decisions. A single traced spike cannot explain the earlier order
  effect.

#### What to rehearse during loading

Use [sustained sessions](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
without a preceding replay pass. Start each trial in a fresh process.
For rehearsal, play the prefix in a disposable world, dispose it and start
the match from scratch in the same process. Give practice its own settings,
handlers and random streams. Keep it away from saves, networking and
presentation. Exercise representative code paths without predicting inputs.

Two launches per cell in opposite preparation order on each OS. Use eight
initial ticks, then one formation cycle (four passages), three volley
cycles or two objective arena cycles. Rehearse to the first wake (frame 25),
first retirement (31) or first respawn (35). The formation is 2,048 planar
actors. Spatial volleys also move 256 supported actors. Arena uses 128
players. Record every tick including quiet motion and recovery. Compare
physics to 10 ms at 32 Hz or 5 ms at 60 Hz and scenario to 31.25 or
16.67 ms before reserving any gameplay time.

Default JIT, direct → rehearsed, medians in ms. Load includes disposal,
fresh setup and eight initial match ticks. MB are decimal allocations on
the stepping thread during load, excluding process startup and sample
storage. Action is the scenario window on the first and last wake or
impact, excluding sleep between ticks. Times list Windows / WSL.
Load MB are approximate for both.

| Workload | Load | Load MB | First action | Last action |
| --- | --- | --- | --- | --- |
| Formation | 323 → 540 / 338 → 522 | 10.8 → 21.6 | 25.5 → 18.4 / 22.6 → 18.5 | 4.1 → 3.3 / 3.0 → 5.1 |
| 128 planar shots | 257 → 544 / 296 → 426 | 2.3 → 5.6 | 52.3 → 7.0 / 45.2 → 7.1 | 8.6 → 9.7 / 8.6 → 7.5 |
| 512 spatial shots | 269 → 701 / 290 → 691 | 4.1 → 15.7 | 58.2 → 44.3 / 55.5 → 38.5 | 23.7 → 24.4 / 20.6 → 18.9 |
| 1,024 spatial shots | 275 → 819 / 302 → 808 | 4.1 → 22.7 | 92.8 → 58.7 / 93.7 → 70.9 | 41.2 → 29.0 / 30.3 → 33.5 |
| Arena | 543 → 1,064 / 460 → 982 | 3.3 → 7.2 | 73.9 → 25.6 / 48.3 → 22.5 | 40.8 → 7.7 / 8.6 → 9.0 |

The default spatial launches also exceeded 31.25 ms after rehearsal.
At 512 the first took 39.6 / 44.5 ms. By the third cycle, quiet
scenario ticks peaked at 1.33 / 1.00 ms in rehearsed runs at that size.
In separate replay runs at 1,024, the managed heap after forced
collection at match tick eight grew by only about 3 KB with rehearsal
on both runtimes and systems. Allocation during loading and retained
memory answer different questions.

Eight practice ticks alone left planar first impacts at 50.4 / 44.7 ms.
Four volleys (223 ticks) brought them to 5.2 / 4.2 ms for 793 / 765 ms of
loading. With one volley, switching off Quick JIT, dynamic PGO or tiering
individually gave 1.06 / 1.02, 5.73 / 6.66 or 0.99 / 1.07 ms. Loading
took 778 / 786, 390 / 405 or 760 / 763 ms respectively. These process
settings affect all code. Keep the [earlier slow rehearsals](#volley-tiers)
as conflicting evidence across builds.

At 512 shots four rehearsed volleys cost 2.14 seconds on each platform.
All 768 scenario ticks then met 31.25 ms, but all 12 impacts missed
10 ms physics. With Quick JIT off and one rehearsal, load took 961 / 947 ms.
Peak physics fell to 9.35 / 9.19 ms. At 1,024, even that combination
missed 10 ms on all 12 impacts and one Windows launch took 33.24 ms.
The same setting hurt repeated crossings. Test both workloads in the
target process before considering it.

**Capacity control.** In a separate Windows driver, construct the match's
projectile bodies, colliders and handlers during loading or on demand.
Keep initialization, registration and impulses at launch. Run each option
twice with and without one rehearsal. At 512 / 1,024, allocation at the
first direct launch fell from 4.85 / 10.33 MB to 2.04 / 4.71 MB. The
2.81 / 5.62 MB difference moved into load. Launch took 52.7 → 46.4 and
85.4 → 77.3 ms. First impacts stayed near 57 and 92–94 ms. A disposable
world warms code but cannot reserve the fresh world's storage. Leave
preparation with the host. No new library helper.

#### Native comparison and handoff

We built a temporary console entry point around the same sustained sources
and pinned assemblies for both JIT and NativeAOT. It calls
`SustainedRun.Execute(args)` directly. For native publication, preserve
`GridForge.Grids.Pools.ClearPools` with `DynamicDependency`. The initial
trimmed Windows probe could not find it. The probe still reports reflection
and MemoryPack analysis warnings. This tests individual workloads, without shipping or certifying
an AOT benchmark package. The standalone JIT control retained the cold
spikes, including a noisy 175 ms first Windows impact at 1,024.

NativeAOT direct → one rehearsal, medians in ms, Windows / WSL.
Two trials per cell, extended to four for formation and 512 shots.
Loading allocations were within 0.1 MB of the JIT table.

| Workload | Load | First action | Last action |
| --- | --- | --- | --- |
| Formation | 19 → 59 / 25 → 73 | 3.1 → 3.5 / 4.2 → 4.0 | 3.5 → 3.1 / 3.4 → 3.6 |
| 128 planar shots | 4 → 16 / 10 → 24 | 1.4 → 1.1 / 2.0 → 1.5 | 1.2 → 1.1 / 1.3 → 1.2 |
| 512 spatial shots | 6 → 71 / 7 → 81 | 8.7 → 8.4 / 9.2 → 9.5 | 8.5 → 7.8 / 8.9 → 8.8 |
| 1,024 spatial shots | 6 → 99 / 7 → 112 | 15.6 → 16.0 / 18.4 → 17.3 | 15.4 → 17.0 / 16.5 → 17.0 |
| Arena | 36 → 158 / 43 → 180 | 5.6 → 5.4 / 6.1 → 6.4 | 5.6 → 6.0 / 6.7 → 6.2 |

Native rehearsal added load without a reliable benefit. At 512, five
of 3,072 physics steps still missed 10 ms. At 1,024 every impact missed.
One rehearsed WSL formation run had 89 physics misses and an 85 ms
replacement tick with only 2.58 ms in physics. The other three rehearsed
runs had no physics misses. Keep that outlier unresolved.

<a id="native-warm-allocations"></a>

**Repeat allocations ([062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062)).** Check the
same standalone sources with eight cycles, no rehearsal, in a separate
allocation pass on each OS. Across cycles 2–8, NativeAOT added 15,120
physics bytes per spatial cycle at either size, 65,280 per arena cycle
and 2,448 per planar volley cycle relative to JIT. JIT spatial volleys and
arena allocated zero in these windows. Planar JIT still allocated 0–1,048 bytes per
repeat cycle. Ordered work and terminal hashes agreed. Exclude these
concurrent allocation probes from timing. Isolate callbacks before
assigning the difference to the physics runtime.

The [NativeAOT allocation plan](../2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#windows-allocation-baseline)
records the updated Windows baseline and owns the remaining attribution.

**Verification.** The sustained runner now accepts `volley-3d 512` and
`volley-3d 1024` without a preceding replay pass. Require 384 / 768 hits,
128 / 256 misses and retirement after each impact. Across all five workloads
the direct and rehearsed matches agreed on ordered work, per-frame replay
and terminal state on Windows and WSL, JIT and NativeAOT. Replay also
checked rehearsal world collection and a fresh cycle. Windows ReleaseLean
matched both spatial sizes. Local captures, hashes and temporary probe
sources are under `artifacts/phase9-c6e8fb17/`. Production code and CI pins
are unchanged.

**Decision.** Return to [Phase 8](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work). The [055 comparison](capacity-movement-evidence.md#sustained-crossing-cost)
separates rotation and membership changes after warmup. Keep
[061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061) open until
[Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10) checks startup, memory, pacing and gameplay headroom
in the actual host. No platform setting or supported population follows
from these short sessions.
