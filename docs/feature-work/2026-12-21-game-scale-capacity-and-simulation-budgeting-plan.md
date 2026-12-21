# Game-Scale Capacity and Simulation Budgeting

**2026-12-21 · Phase 2 verified locally · Phase 3 next**

How many units can one strategy match move, bring into contact and wake
together? How many players can an action server support while projectiles,
movement and attacks compete for the same tick? Give hosts a measured
answer for a named scene, machine, tick rate and quality level. Report
the largest passing population tested, the first observed limit and the
work responsible for it. Leave room for the rest of the game.

Continue with [Phase 3](#phase-3). Each phase is independently reviewable.
Record results and decisions here as work lands. Keep the
[parity plan](2026-12-19-dimensional-physics-parity-and-hardening-plan.md)
on hold. Gravitas measurement can proceed independently of Trailblazer.

## Starting evidence

The [completed capacity and soak study](done/2026-10-06-evolving-game-capacity-and-soak-plan.md)
provides the evolving strategy scene, first-wake controls, replay checks
and long-session method. Preserve its 60 Hz schedule as a reference.
Four translated regions of 256 actors answer a distributed-load question.
A single front where hundreds of units affect one another needs its own
workload and identity.

| Evidence from `1fb4fbd4` | What it establishes | Next decision |
| --- | --- | --- |
| [205](issue-tracker.md#grv-issue-205) | Planar strategy verification stops before frame 44 simulation. | Restored in [Phase 1](#phase-1). |
| [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033) | The short 1,024-actor spatial run peaked at 128 awake. Crowded physics alone took 14.55 ms median at 60 Hz. | Measure first wake, sustained movement and concentrated contact separately. |
| [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055) | 1,024 spinning off-center spheres took 25.58–25.83 ms even in discrete mode at 32 Hz. | Isolate the cost with matched discrete controls. |
| [053](benchmark-signal-hardening-backlog.md#grv-benchmark-053) | Origin placement changes rotational candidate counts. A smaller query lost conservative stops. | Revisit only if representative gameplay misses its budget and profiling implicates this search. |

These observations predate the benchmark and test commit `951c794e`.
Capture the current committed baseline before each change. No result here
establishes a supported unit count.

## Budget contract

Use **32 Hz for the first RTS run** and **60 Hz for the first action run**.
These starting allocations are proposals. Before comparing builds, record
the target hardware, host reserve, permitted miss rate, burst tolerance,
physical quality limits and the chosen physics cap within the band.
The lower end is the preferred target. Use the upper end for initial
screening when the host has yet to supply a cap.

| Fixed rate | Tick interval | Proposed physics time | Time left at upper end |
| ---: | ---: | ---: | ---: |
| 20 Hz | 50.00 ms | 10–15 ms | 35.00 ms |
| 30 Hz | 33.33 ms | 7–10 ms | 23.33 ms |
| 32 Hz | 31.25 ms | 6–10 ms | 21.25 ms |
| 60 Hz | 16.67 ms | 3–5 ms | 11.67 ms |

Follow [Workload and Tuning](../site/guides/WORKLOAD_TUNING.md#set-the-host-budget).
Measure three nested windows on the same tick. Never sum their durations.

1. **Physics** includes `Simulate` and `LateSimulate` together, including
   hooks and coroutines executed inside them. Compare to the physics cap.
2. **Scenario** starts before ordered commands and includes registration,
   retirement, physics and scheduled query work. Compare to `1000 / Hz`
   minus the reserve for work outside this window. List what is excluded.
3. **Host** covers the entire authoritative tick with real steering, AI,
   combat, input processing and scheduled state work where present.
   Measure against the full interval, including recovery after bursts.
   Only an integrated run can support a whole-game claim.

For initial screening, flag a stage when its nearest-rank p99 exceeds
its allocation. Report every overrun, the worst consecutive run and maximum,
including first use. Show backlog after each tick as
`max(0, previous backlog + elapsed − interval)` for the outermost measured
window and report ticks to recover. Partial windows give a lower bound.
Use the host's declared tail, burst and recovery limits for acceptance.
Leave a window unassessed when its budget or workload is missing.

For each scene and rate, retain one row per launch, stage and window.
Only count a tier as passing when the required work, physical checks,
replay and declared budgets hold across repeated launches. If higher
tiers pass after a miss, investigate the reversal before reporting a limit.

| Scene, build and host | Stage and window | Registered / awake / moving | Samples | Budget (ms) | p50 / p95 / p99 / max (ms) | Misses / longest run / recovery ticks | Quality and replay | Decision |
| --- | --- | --- | ---: | ---: | --- | --- | --- | --- |

## Measurement rules

- Start from the [strategy scenarios](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-2d-strategy-workload)
  and [shared step](../../tests/Gravitas.Benchmarks/Support/StrategyWorkload.cs).
  Reuse owners for commands, frame observation and soak sampling. Give
  changed schedules distinct identities. Keep timing outside simulation
  decisions and validate the actual workloads directly.
- Record the command, build and loaded dependency revisions, runtime,
  OS, architecture, hardware, power and tiering settings, world bounds,
  grid and cell sizes, mode, solver passes, CCD policy, shapes, materials,
  masks, seed and ordered input stream. Use a pinned Release reference
  machine for comparisons. Repeat in fresh processes with alternating
  baseline and candidate order. Keep conflicting results.
- Use two fresh untimed replays to compare per-frame authoritative hashes,
  ordered queries, impacts, callbacks and work counts. Match timed runs
  on inputs, ordered results and terminal state. Put expensive observation,
  profiling and retained-heap collection in separate matched passes.
  Include gameplay hashing or saving in the host window at its real cadence.
- Count registered, awake, commanded and actually moving actors separately
  from projectiles, attachments, floors and other colliders. Record local
  occupancy, partition changes, candidate and touching pairs, contact
  chains or islands, CCD sources, time-of-impact iterations and limit stops,
  query counts, hits, truncation and churn. Label dimensional differences
  in counters. Reject a run that silently drops required work.
- Report per-stage sample count, p50, p95, p99, worst tick and cause,
  misses and recovery for each window. Include allocation totals, peaks
  and affected frames, collections and retained memory after recovery.
  Separate cold entry from repeated steady work. A 32-frame p99 is the
  maximum. Reserve sustained tail claims for [Phase 7](#phase-7).
- Compare rates over equal simulated time. Schedule commands, volleys and
  cooldowns in simulation time and document tick rounding. Derive deadlines
  from the actual rate. Compare physical outcomes across rates and dimensions,
  and replay hashes within the same configuration. Start with six solver
  passes. A tuning change must retain collision, support, sleep and motion
  quality, stable ordering and deterministic replay.

## Implementation sequence

| Phase | Deliverable |
| --- | --- |
| [1](#phase-1) | Trustworthy planar and spatial strategy controls |
| [2](#phase-2) | Budgeted 256-unit formation moving in one world |
| [3](#phase-3) | Movement, activation and recovery limits through 2,048 units |
| [4](#phase-4) | Opposing armies and sustained melee |
| [5](#phase-5) | Projectile volleys under load |
| [6](#phase-6) | Multiplayer action arena |
| [7](#phase-7) | Sustained capacity and memory evidence |
| [8](#phase-8) | Cost attribution and verified improvements |
| [9](#phase-9) | Host integration and capacity guidance |

<a id="phase-1"></a>

### Phase 1 — Restore the strategy reference

**Verified locally 2026-12-21.** The baseline was clean `7d4f90b0`
on Windows x64 Release with the [055 local stack](benchmark-signal-hardening-backlog.md#grv-benchmark-055)
and tiering off. Both planar sizes failed at frame 44 in the verifier
and the soak. Both spatial sizes passed. A disposable [launch probe](issue-tracker.md#grv-issue-205)
isolated the planar scene limit. Both strategy scenes now use the
existing spatial limit of 1,024 units/s. The v1 schedule, 8-unit spatial
reference and original launch checks are unchanged. The planar wall check
now also requires zero residual X velocity.

Run the [strategy verifiers](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-2d-strategy-workload)
with `verify-strategy-2d` and `verify-strategy-3d`, omitting the count
for 256 or passing `1024` (spatial `1024 8`). For each row repeat with
[the corresponding soak](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
in fresh processes. Set `GRAVITAS_STRATEGY_SOAK_CYCLES=1` and run
`GRAVITAS_STRATEGY_SOAK_HEAP=0` and `1` separately.

| Scene | 96-frame trace | Soak milestone hash |
| --- | --- | --- |
| 2D 256 | `f36089d5fa3e29e9d0748165d36ae751` | `d91c5e273e4ada69fa1ee2014c531a87` |
| 2D 1,024 | `095ef9482ac5958a96df459340e741d0` | `6d69e8cad498ca0cf21dacd8a9c02d94` |
| 3D 256 | `836177598065f92d36597fe577d4ac8a` | `e61cd61721de39bd1cacb3839eea0f7c` |
| 3D 1,024 | `facd1c55f121632a513acadd5598a919` | `b4390e7e961db90803456d098f121c05` |

Each verifier matched both fresh replays, ordered query results and
the measured terminal observation. Each region retired two actors on
frame 40, fired two projectiles on 44, retired them on 57 and refilled
the slots on 65. Both projectiles stopped at local X = 7.25. Each stage
reported eight queries and twelve hits per region. All 23 contacts per
region first connected on frame 67, including 92 across four regions.

Recovery begins on frame 97. Timed and heap passes matched ordered
query and terminal hashes over 640 frames (four warmup cycles plus
one measured cycle). Repeated heap passes matched the milestone hashes
above. After retirement and 1,024 cooldown steps, both body counts were zero.
Spatial verifier traces, ordered queries and terminal hashes matched
HEAD. The aborted planar baseline had no terminal result. The runtime
DLL was identical across the local-stack builds. A separate Release
build using the standard package references reproduced all four
verifier traces, ordered queries, terminal and milestone hashes.

These smoke runs restore the reference. The [crowded spatial misses](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
remain open for Phase 3. Capacity and sustained tails require the
later workloads.

<a id="phase-2"></a>

### Phase 2 — One moving formation and its budget

**Verified locally 2026-12-21.** One formation of 256 moving circles stayed
under the provisional 10 ms physics cap at 32 Hz. With spheres, gravity and
floor support, **every passage tick exceeded 10 ms** in both launches.
Marching already exceeded the cap in open space. Track the spatial result
as [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056).
Neither run establishes a supported player or unit count.

**Reference.** Before edits, built clean `48e7b788` and ran the four
[Phase 1](#phase-1) verifiers and one-cycle timed soaks (heap off). Repeated
after the benchmark changes. Both builds used the same Gravitas binary
(SHA-256 prefix `E35AC9663032`). Work counts, replay, ordered queries,
terminal observations and allocations matched. For 256 registered and
32 peak awake, the 60 Hz crowded physics medians were 0.961 → 0.903 ms
in 2D and 3.540 → 3.511 ms in 3D. These short controls check the shared
step. HEAD had no equivalent all-moving formation command.

**Profile.** Windows x64 10.0.26300, i7-9700K, High performance, SDK
10.0.405, .NET 10.0.16, Release net10.0, tiering off. Standard packages
FixedMathSharp 9.2.0, SwiftCollections 9.1.2, GridForge 12.0.2 and
Chronicler.Core 2.0.1. Run the [single formation](../../tests/Gravitas.Benchmarks/SCENARIOS.md#single-formation-at-32-hz)
with frame CSV enabled. A ran `verify-formation-2d` then `verify-formation-3d`.
B reversed the order. Each used a fresh process, two untimed replays
and one measured run. Linux x64 under WSL (.NET 10.0.7) matched both
289-frame traces using the same build. Timings below are Windows only.

| Workload | State and ordered query trace | Peak active partitions | Peak pair measure |
| --- | --- | ---: | --- |
| `formation-2d-256-v1` | `088ffa7bcd163698a352bd2531741ad3` | 25 | 0 planar candidates |
| `formation-3d-256-v1` | `5f2d32e90d258784ed18e46fdd14c31c` | 108 | 256 current floor contacts |

All 256 started asleep, woke together on frame 33 and moved throughout
march, turn, passage and regroup. Ranks entered four ticks apart.
Gate occupancy peaked at 128 and all cleared by 192. The halt and final
brake commanded 256 with zero horizontal motion. All slept by frame 241.
Each measured run completed 70 selection and targeting queries with 175
ordered hits. Work and allocation counts matched frame by frame across
launches. The prescribed slowdown measures closer spacing. Contention,
unit blocking and combat remain untested.

#### Formation budget sheet

Frames 9–289. Times in ms at p50 / p95 / p99, followed by the worst
frame number. For every individual stage p99 equals the maximum because
there are fewer than 100 samples. Activation and halt each have one.
Overall rows include the separate maximum. Misses and longest streak
refer to physics above 10 ms, including streaks across stage boundaries.
All scenarios stayed within 31.25 ms with zero reserve, zero backlog and
zero recovery ticks. The slowest left just 0.879 ms for other work.
Host budget, burst tolerance and sustained tails remain unassessed.

| 2D stage | Run | Ticks | Physics (ms) @ frame | Misses / longest | Scenario (ms) @ frame |
| --- | --- | ---: | --- | ---: | --- |
| Asleep | A | 24 | 0.208/0.227/0.269 @ 27 | 0 / 0 | 0.208/0.239/0.269 @ 27 |
| Asleep | B | 24 | 0.213/0.269/0.290 @ 19 | 0 / 0 | 0.213/0.290/0.291 @ 19 |
| Activation | A | 1 | 0.815/0.815/0.815 @ 33 | 0 / 0 | 0.902/0.902/0.902 @ 33 |
| Activation | B | 1 | 0.695/0.695/0.695 @ 33 | 0 / 0 | 0.777/0.777/0.777 @ 33 |
| March | A | 31 | 0.721/0.939/1.085 @ 56 | 0 / 0 | 0.742/0.954/1.140 @ 56 |
| March | B | 31 | 0.677/1.115/1.161 @ 39 | 0 / 0 | 0.694/1.146/1.200 @ 39 |
| Turn | A | 32 | 0.701/0.907/0.925 @ 77 | 0 / 0 | 0.721/0.940/0.941 @ 77 |
| Turn | B | 32 | 0.725/1.140/1.367 @ 80 | 0 / 0 | 0.744/1.159/1.417 @ 80 |
| Passage | A | 96 | 0.677/1.029/1.350 @ 144 | 0 / 0 | 0.695/1.049/1.404 @ 144 |
| Passage | B | 96 | 0.682/1.072/1.186 @ 170 | 0 / 0 | 0.704/1.115/1.204 @ 170 |
| Halt | A | 1 | 0.309/0.309/0.309 @ 193 | 0 / 0 | 0.336/0.336/0.336 @ 193 |
| Halt | B | 1 | 0.440/0.440/0.440 @ 193 | 0 / 0 | 0.497/0.497/0.497 @ 193 |
| Regroup | A | 32 | 0.673/0.756/0.814 @ 214 | 0 / 0 | 0.691/0.776/0.830 @ 214 |
| Regroup | B | 32 | 0.690/0.970/1.242 @ 213 | 0 / 0 | 0.707/0.991/1.260 @ 213 |
| Settle | A | 32 | 0.218/0.324/0.326 @ 239 | 0 / 0 | 0.233/0.324/0.326 @ 239 |
| Settle | B | 32 | 0.261/0.302/0.324 @ 233 | 0 / 0 | 0.261/0.302/0.324 @ 233 |
| Recovered | A | 32 | 0.211/0.289/0.512 @ 260 | 0 / 0 | 0.212/0.289/0.512 @ 260 |
| Recovered | B | 32 | 0.211/0.287/0.371 @ 261 | 0 / 0 | 0.212/0.287/0.371 @ 261 |
| Overall | A | 281 | 0.671/0.815/1.231/1.350 @ 144 | 0 / 0 | 0.687/0.878/1.266/1.404 @ 144 |
| Overall | B | 281 | 0.671/0.970/1.186/1.367 @ 80 | 0 / 0 | 0.689/1.020/1.204/1.417 @ 80 |

| 3D stage | Run | Ticks | Physics (ms) @ frame | Misses / longest | Scenario (ms) @ frame |
| --- | --- | ---: | --- | ---: | --- |
| Asleep | A | 24 | 0.167/0.181/0.198 @ 11 | 0 / 0 | 0.168/0.209/0.218 @ 16 |
| Asleep | B | 24 | 0.173/0.294/0.427 @ 25 | 0 / 0 | 0.174/0.297/0.428 @ 25 |
| Activation | A | 1 | 9.531/9.531/9.531 @ 33 | 0 / 0 | 9.973/9.973/9.973 @ 33 |
| Activation | B | 1 | 9.311/9.311/9.311 @ 33 | 0 / 0 | 9.788/9.788/9.788 @ 33 |
| March | A | 31 | 11.051/13.060/13.420 @ 53 | 30 / 24 | 11.081/13.090/13.450 @ 53 |
| March | B | 31 | 11.743/13.286/13.878 @ 42 | 31 / 31 | 11.793/13.306/13.908 @ 42 |
| Turn | A | 32 | 11.050/20.115/30.264 @ 88 | 30 / 15 | 11.069/20.133/30.371 @ 88 |
| Turn | B | 32 | 11.765/13.147/13.361 @ 96 | 32 / 32 | 11.789/13.196/13.449 @ 96 |
| Passage | A | 96 | 12.436/14.058/22.555 @ 139 | 96 / 96 | 12.478/14.098/22.580 @ 139 |
| Passage | B | 96 | 13.779/15.591/17.510 @ 187 | 96 / 96 | 13.799/15.642/17.571 @ 187 |
| Halt | A | 1 | 11.892/11.892/11.892 @ 193 | 1 / 1 | 11.957/11.957/11.957 @ 193 |
| Halt | B | 1 | 14.098/14.098/14.098 @ 193 | 1 / 1 | 14.142/14.142/14.142 @ 193 |
| Regroup | A | 32 | 11.389/13.138/13.477 @ 194 | 32 / 32 | 11.474/13.165/13.548 @ 194 |
| Regroup | B | 32 | 12.128/13.549/13.839 @ 194 | 32 / 32 | 12.146/13.576/13.937 @ 194 |
| Settle | A | 32 | 1.608/12.409/12.556 @ 239 | 16 / 16 | 1.609/12.413/12.556 @ 239 |
| Settle | B | 32 | 0.963/12.398/13.263 @ 230 | 16 / 16 | 0.963/12.398/13.263 @ 230 |
| Recovered | A | 32 | 0.198/0.225/0.284 @ 284 | 0 / 0 | 0.200/0.260/0.284 @ 284 |
| Recovered | B | 32 | 0.194/0.268/0.277 @ 258 | 0 / 0 | 0.195/0.268/0.277 @ 258 |
| Overall | A | 281 | 11.334/13.252/20.115/30.264 @ 88 | 205 / 159 | 11.360/13.278/20.133/30.371 @ 88 |
| Overall | B | 281 | 11.983/14.729/16.510/17.510 @ 187 | 208 / 208 | 12.042/14.840/16.532/17.571 @ 187 |

**Managed bytes.** Neither launch collected during sampling. Both quiet
windows allocated zero. Totals include first use, with no actor churn.

| Scene | Physics total / peak / affected ticks | Scenario total / peak / affected ticks | Physics on wake | Physics in passage |
| --- | ---: | ---: | ---: | ---: |
| 2D | 37,600 / 9,816 / 24 | 46,168 / 10,440 / 24 | 1,872 | 11,128 on 9 ticks |
| 3D | 1,740,280 / 1,015,728 / 51 | 1,872,832 / 1,148,280 / 51 | 1,015,728 | 286,984 on 30 ticks |

Two separate disposable heap passes per mode matched the traces. With
the scene live, repeat the soak's two forced compacting collections
around finalizer draining, then read `GC.GetTotalMemory(false)` after
frames 32 and 289. Managed heap grew by 39,048 bytes in 2D and 1,496,976
in 3D in both repeats. This includes the harness and retained capacity.
Check reuse on repeated wakes in [Phase 3](#phase-3). The extra cost of
the spatial run cannot yet be assigned to support, partitioning or solving.

<a id="phase-3"></a>

### Phase 3 — Formation scale and mass wake-up

Run 256, 512, 1,024 and 2,048 units in pure 2D and 3D. Grow the map to
hold spacing constant first. Then vary frontage and spacing at fixed
population. Compare dispersed groups with a single shared bottleneck.
Command all units to march and verify that all are moving in the open
section. At the choke, measure actual throughput, stalls and local density.

Wake the same population together and in staggered cohorts. Repeat after
sleep and after retirement and respawn. Isolate first-use growth from
retained capacity. Repeat the [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056)
route with the supported 256-unit control before increasing scale. For [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
compare 8 and 16 unit X/Z cells on matched 3D scenes, including fresh
worlds and repeated wakes. Keep the floor and vertical resolution fixed.

**Exit.** Identify the largest tested formation inside budget and the
first missed stage for each layout. Show what changed with active count,
density and first use. Measure actor progress and burst recovery alongside
cost. If no tier fits or all fit, state the tested bound.

<a id="phase-4"></a>

### Phase 4 — Convergence and dense melee

Bring two opposing armies into one encounter with **256, 512 and 1,024
total units**. Separate approach, initial impact, sustained contact and
withdrawal. Compare equal populations fighting in isolated groups.
For **128, 256 and 512 melee participants**, vary frontage, simultaneous
attack windows and target-query cadence. Use physical contacts for body
blocking and the intended query or attachment semantics for attacks.

**Exit.** Demonstrate opposing contacts across the shared front. Record
actual engaged counts, largest connected group, ordered attack targets,
penetration, displacement and recovery. Report the cost of concentrating
actors independently from increasing total population. Repeat the critical
tier in both native dimensions.

<a id="phase-5"></a>

### Phase 5 — Projectile volleys

Layer **128, 512 and 1,024 projectiles** onto a fixed measured formation.
Compare synchronized launch with equal total fire spread over time.
Include moving and stationary targets, thin obstacles, misses and
retirement. Separate spawn, steady flight, impact and cleanup. Check
projectiles in both native dimensions. Keep an otherwise identical
no-volley control.

**Exit.** Confirm simultaneous in-flight counts, ordered hits, misses,
blocking surfaces, time-of-impact limits and successful reuse. Measure
first and repeated volleys. Compare discrete, Auto and continuous policies
only where each preserves the intended impacts. Report any tunneling as
a failed quality check.

<a id="phase-6"></a>

### Phase 6 — Multiplayer action arena

At 60 Hz drive **16, 32, 64 and 128 players** with per-tick movement
inputs, support checks, turns, dashes, attacks, projectiles, sensing,
death and respawn. Contrast dispersed play with one contested objective.
Pin projectile lifetimes, attacks per second, query shapes and concurrent
combatants. Separate player counts from all auxiliary bodies.

Start in 3D. Use a planar counterpart for top-down action. Add explicit
Mixed contacts only for a concrete cross-dimensional mechanic, with
independent pure paths as controls. `Both` does not create mixed contacts.

**Exit.** Validate movement, support, hit ownership, event order and
post-respawn state. Report the busiest tick and recovery for each player
tier. Distinguish scripted server inputs from a measured network host.

<a id="phase-7"></a>

### Phase 7 — Sustained load and recovery

For each game type, select a passing tier and the nearest stressed tier
where available. Include the first failing stage. Compare RTS at 20,
30 and 32 Hz and action at 60 Hz on representative boundary cases.
Extend the [soak protocol](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#soak-protocol)
with repeated movement, combat, wake, spawn, retirement and quiet periods.

Use at least two fresh launches and 10,000 measured ticks per selected
configuration per launch. For matched RTS runs, 500 simulated seconds
gives 10,000, 15,000 and 16,000 ticks at 20, 30 and 32 Hz respectively.
Extend all rates equally for complete cycles or more samples.
Report each launch separately. Accumulate at least 1,000 observations
for each sustained stage used for p99 decisions.
List rare burst counts and maxima separately. Compare first, middle and
last cycles, including return to idle. Keep forced collections outside
timing. Check retained objects after teardown and after a fresh world.

**Exit.** Show repeatable tails, consecutive misses, recovery, allocation
growth or plateau and replay agreement. Report uncertain boundaries where
launches disagree. Stop and investigate divergences, leaks or lost work.

<a id="phase-8"></a>

### Phase 8 — Attribute misses and verify improvements

Profile the earliest repeatable budget miss before changing runtime code.
Use the same commands with one factor changed at a time. Separate command
processing, queries, motion, partition refresh, narrow phase, response,
CCD and host work. Check the profiler's run against the uninstrumented
control. Take these investigations in order of measured host impact.

- For [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055),
  isolate discrete off-center motion first, then vary the share of
  continuous sources on matched paths.
- For [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056),
  profile open movement and passage against the supported wake control.
- For [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033),
  separate first-use allocation stacks from repeated partition work.
- Reopen [053](benchmark-signal-hardening-backlog.md#grv-benchmark-053)
  tuning only on attributed misses. Preserve both origin layouts, strict
  separation thresholds, unresolved stops, clipped motion, full turns,
  query stamps and [solid containment](issue-tracker.md#grv-issue-204).

**Exit.** For each finding, record the owner and either a verified change
or a reason to defer with a reopening condition. Rerun the affected
boundary tiers, neighboring controls and soak after each candidate.
Require comparable work, quality, replay and warm allocations. For runtime
changes run the repository's focused and full validation, including
Release and ReleaseLean and applicable native replay checks. Keep
unverified platforms explicit. Record confirmed defects in the
[issue tracker](issue-tracker.md) and measurements in the
[benchmark backlog](benchmark-signal-hardening-backlog.md).

<a id="phase-9"></a>

### Phase 9 — Integrated host verification and guidance

Repeat one RTS and one action boundary case in a downstream host when
available. Keep the host responsible for the ordered loop. Include
GridForge world updates, Trailblazer movement where used, AI, combat,
command handling, scheduled hashing and checkpoints at real cadences.
Account for work already inside the physics window once. Compare scripted
and integrated inputs and explain changes in actual work. Verify the
resolved provider and consumer revisions together. If upstream changes
land, update downstream CI build and test pins after landing.

**Exit.** Report tested limits by scene, rate, dimension, hardware and
quality settings. Give the last passing and first failing tiers, worst
stage, host reserve, remaining risks and next check. If a real host is
unavailable, leave its budget unverified and name the outstanding run.
Update [host guidance](../site/guides/WORKLOAD_TUNING.md) with verified
choices. Keep dated results here and reconcile tracker entries before
archiving. No release or packaging work is required.
