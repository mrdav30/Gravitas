# Game-Scale Capacity and Simulation Budgeting

**2027-01-01 · Phase 8 active · Dense melee · Phase 9 complete**

How many agents can move, fight and fire together while the host still has
time for the rest of the game? Report the largest passing population tested,
the first observed limit and its cause. Name the scene, machine, tick rate
and quality level for each result.

Follow [Active Coordination](feature-work-overview.md#active-coordination).
The maximum-distance [sphere sweep](issue-tracker.md#grv-issue-209)
and [raycast](issue-tracker.md#grv-issue-213) fixes are in place.
[Dense melee](#spatial-melee-clash) follows the GridForge [standalone handoff](#remaining-phase-8-work)
and [formation comparison across scan layouts](#formation-layouts).
[Phase 10](#phase-10) owns integrated verification. The
[parity plan](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-12) tracks Trailblazer integration separately.

## Closeout order

Finish [Phase 8](#remaining-phase-8-work) with melee (058), followed by
volleys (059) and replacement (057). Improve the simulation under default JIT
settings. Preserve direct entry and compare warmed costs separately.
Keep runtime selection with the host. The [NativeAOT plan](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
owns 062 and its deployment comparisons.

For each signal, record the passing and stressed tiers tested, first
limiting stage, quality, recovery and warm allocations. Use the
[session requirements](#session-requirements) for sustained claims.
Keep 1,024 as a stretch target. A verified limit with a reason to stop,
owner and reopening condition can close an investigation. Resolve any
introduced regression or obtain explicit user acceptance.

Finish [Phase 10](#phase-10) with the strategy and action decisions,
including first use (061). Preserve any unverified host trial with its
workload, owner and next check. Reconcile the full plan against the
tracker, review the cumulative changes and update host guidance before
archiving. Carry verified limits and remaining risks into release planning.

## Horde combat and scale targets

The intended strategy workload is a large zombie horde converging on agents
who can fight the horde or each other. Use the existing movement, melee,
volley and replacement cases to isolate costs. In the integrated trial,
put those actions on the same front. Compare dispersed pursuit with a
crowded choke point, sustained contact under fire and recovery as casualties
are replaced. Count moving and fighting agents separately from registered
bodies, projectiles fired and hits resolved.

Start with 512 and 1,024 active combatants at 32 Hz. These are proposed
comparison points. If both pass, increase the population to find the next
limit. If both miss, add a smaller control to find a passing tier.
Vary shot count independently of population and density. For
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059), protect 512 synchronized shots and
pursue 1,024 as a stretch target. The existing 1,024-shot test expects
768 hits and 256 misses on a separate range. It cannot establish the
capacity of a fight with 1,024 active agents.

Keep a smaller case and a larger target for each investigation. Compare
each against its own committed baseline. Quantify any improvement at both
sizes, including changes in tail latency and memory. A faster large case
does not excuse a regression in ordinary play. Compare the combined effect
of small improvements against the starting revision. Stop tuning a cost when
the agreed budgets hold across repeats. If attribution stalls, record the
gap, uncertainty and evidence needed to resume.
Keep the larger goal visible even if only the smaller case passes.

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
| [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055) | 1,024 spinning off-center spheres took 25.58–25.83 ms even in discrete mode at 32 Hz. | Retain the [matched discrete controls](#regional-rotation). |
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

**Regression check.** Compare against both the last reference before the
suspected change and current HEAD. Match dependencies, runner, inputs and
startup history. Alternate launch order and retain adverse runs. Identify
overlapping jobs and repeat the entire affected comparison separately.
Report signed headroom (window budget minus p99), maxima, miss counts and
recovery for each size and stage. Keep first use, short checks and sustained
play separate. For periodic work, compare each occurrence at the same
point in the cycle. Use same-tick differences to locate time outside
physics and a separate probe to attribute it. Never subtract percentiles.

Investigate new overruns or a material loss of headroom even if p99 fits.
A gain in physics, total time or another size cannot offset a repeatable
regression. Resolve it or record explicit owner acceptance, the affected
workload and the reopening condition. Keep noisy evidence open until
matched repeats distinguish the change from run-to-run variation.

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
| [5](#phase-5) | Projectile volleys measured against matched no-fire controls |
| [6](#phase-6) | Multiplayer action arena |
| [7](#phase-7) | Sustained capacity and memory evidence |
| [8](#phase-8) | Cost attribution and verified improvements |
| [9](#phase-9) | Runtime execution, warmup and scheduling |
| [10](#phase-10) | Integrated host verification and capacity guidance |

<a id="phase-1"></a>

### Phase 1 — Restore the strategy reference

**Verified locally 2026-12-21.** The baseline was clean `7d4f90b0`
on Windows x64 Release with the [055 local stack](https://github.com/mrdav30/Gravitas/blob/68c5b417ccdba8b376e08d3edbbfb13105036643/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-055)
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

**2026-12-21 · Local screen.** At 32 Hz with simultaneous activation,
**1,024 was the largest planar population to fit both budgets in both
launches**. Physics still fit at 2,048. Replacing the entire formation
missed the scenario ceiling once. See [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057).

**No tested 3D tier consistently fit the physics cap.** Even 256 exceeded
it during open movement. At 512 every tick from simultaneous wake through
settling exceeded it. At 1,024 and 2,048, unfinished work carried into
the end of the run despite the quiet recovery periods.

**Controls.** Built clean `30e4dac1` before edits with the Phase 2 Windows
profile and standard packages. Repeated both 256-unit formation controls
and the [033 strategy controls](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
after the changes. The runtime DLL matched (SHA-256 prefix `175DFA225455`).
Replay, ordered queries, workload counts and measured allocations matched.
On `30e4dac1` the original route missed the 10 ms cap once in 2D and 210 times
in 3D. The worst spatial scenario took 47.440 ms with two misses and
16.190 ms peak backlog. This differs from Phase 2's zero scenario misses.
Use the post-edit control runs for correctness only because other suites
were active. The scale routes have separate identities and shorter stages.

**Method.** Run the [formation scale commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)
with frame CSV on and tiering off. Each process checks two fresh full
replays, then measures commands, physics and scheduled queries on a third.
Launch 2D then 3D at ascending population, adding the 16-cell comparison
at 1,024. Follow with 256 narrow, dense, split, cohorts and 3D cell 16.
Reverse the order in fresh processes. Repeat the cohort sweep at 512
through 2,048 in both orders. Screen every stage against 10 ms for
physics and 31.25 ms for the scenario with no reserve. Entry includes an
entire population reset or respawn on one tick. Each stage has fewer
than 100 samples, so stage p99 equals the maximum. Backlog continues
across all three traversals. These short scripted trials exclude host
work and do not establish sustained capacity.

**Repeatability.** The two launches agreed on state and query traces
and all work counters for each configuration. The 24 measured query
frames (30 for narrow) gave 120 ordered hits (150 for narrow) each run.
Linux x64 under WSL (.NET 10.0.7) served as a replay check only.
Both dimensions matched Windows at 256 and 2,048 on the shared mass route.

The initial 1,024-unit 3D comparison gave passage medians of 82.06 and
63.62 ms at cell sizes 8 and 16. Physics peaked at 854.59 ms in the
first run and another test suite started during the second. Both were
rerun together. The tables use the replacement 8 then 16 pair and
the separate reverse-order pair.

#### Movement and wake costs

Entries show the two launches separated by a slash. Identical rounded
values appear once. All use 8-unit X/Z cells unless marked 16. Shared,
dense, narrow and split use a simultaneous wake. Cohorts use the shared
opening. The layout controls vary one factor at 256 only. See the
[command arguments](../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)
for dimensions and orders. Physics times in ms show the activation tick
and the medians for the first six-tick march and each 22-tick passage
(38 ticks for narrow).

| Scene | First wake tick | Open march | First passage | Reset passage | Respawn passage |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D 256 shared | 0.65 / 0.60 | 0.63 / 0.61 | 0.64 / 0.62 | 0.64 / 0.62 | 0.65 / 0.62 |
| 3D 256 shared | 7.19 / 7.48 | 8.89 / 9.91 | 9.12 / 9.65 | 9.16 / 9.49 | 9.17 / 9.36 |
| 2D 512 shared | 1.30 / 1.29 | 1.30 / 1.31 | 1.32 / 1.30 | 1.31 / 1.30 | 1.31 / 1.29 |
| 3D 512 shared | 14.31 / 13.91 | 18.95 / 18.43 | 19.19 / 18.64 | 19.07 / 18.75 | 18.86 / 18.71 |
| 2D 1,024 shared | 3.12 / 2.73 | 2.95 / 3.06 | 3.15 / 2.63 | 3.58 / 2.63 | 3.38 / 2.69 |
| 3D 1,024 shared | 49.48 / 49.98 | 78.25 | 78.99 / 78.67 | 79.25 / 79.23 | 78.99 / 78.51 |
| 2D 2,048 shared | 6.00 / 5.77 | 5.97 / 6.12 | 6.13 / 6.08 | 6.27 / 5.94 | 6.18 / 5.81 |
| 3D 2,048 shared | 112.57 / 105.92 | 158.53 / 154.36 | 160.63 / 154.74 | 159.67 / 157.51 | 157.18 / 168.59 |
| 3D 256 shared 16 | 8.04 / 7.84 | 9.57 / 9.79 | 9.48 / 9.36 | 9.30 / 9.36 | 9.25 / 9.00 |
| 3D 1,024 shared 16 | 40.76 / 41.37 | 51.45 / 53.04 | 50.07 / 50.44 | 50.45 / 52.26 | 49.28 / 50.99 |
| 2D 256 dense | 0.66 / 0.68 | 0.68 / 0.67 | 0.69 / 0.70 | 0.69 / 0.68 | 0.69 / 0.71 |
| 3D 256 dense | 8.31 / 8.36 | 10.31 / 10.59 | 10.85 / 10.68 | 11.16 / 10.58 | 10.67 / 10.60 |
| 2D 256 narrow | 0.66 / 0.69 | 0.63 / 0.65 | 0.64 / 0.63 | 0.64 | 0.65 / 0.63 |
| 3D 256 narrow | 7.54 / 7.47 | 9.74 / 9.16 | 9.75 / 9.43 | 9.58 / 9.53 | 9.72 / 9.38 |
| 2D 256 split | 0.61 | 0.64 | 0.63 | 0.64 / 0.63 | 0.63 |
| 3D 256 split | 9.78 / 9.64 | 9.02 / 8.73 | 9.48 / 9.11 | 9.85 / 9.35 | 8.93 / 8.83 |
| 2D 256 cohorts | 0.32 | 0.64 | 0.65 / 0.63 | 0.65 / 0.63 | 0.65 / 0.62 |
| 3D 256 cohorts | 2.20 / 2.28 | 9.01 / 9.28 | 9.20 / 9.30 | 9.19 / 9.24 | 9.34 / 9.50 |
| 2D 512 cohorts | 0.66 / 0.69 | 1.26 / 1.21 | 1.28 / 1.23 | 1.29 / 1.26 | 1.27 |
| 3D 512 cohorts | 3.98 / 4.19 | 17.83 / 18.04 | 17.95 / 18.02 | 17.69 / 18.16 | 18.10 / 17.90 |
| 2D 1,024 cohorts | 1.31 / 1.33 | 2.54 / 2.61 | 2.53 / 2.60 | 2.56 / 2.65 | 2.53 / 2.56 |
| 3D 1,024 cohorts | 12.99 / 12.49 | 76.43 / 75.79 | 79.41 / 76.45 | 77.19 / 76.58 | 77.38 / 77.01 |
| 2D 2,048 cohorts | 2.79 / 2.84 | 5.42 / 5.59 | 5.54 / 5.56 | 5.51 / 5.57 | 5.43 / 5.49 |
| 3D 2,048 cohorts | 26.86 / 26.70 | 153.37 / 150.98 | 150.74 / 152.01 | 150.00 / 151.53 | 150.25 / 150.81 |

**Progress.** Across all three traversals every actor moved in the open
and cleared the passage. No stall ticks. At eight ranks, 32, 64, 128 or
256 units cleared every two ticks after the lead rank. Peak simultaneous
gate occupancy was half the population. At 256 units, narrowing to 16
ranks cut throughput to 16 every two ticks, with 64 inside and 38 passage
ticks instead of 22. Splitting across four openings kept 32 inside each
at peak. The dense layout placed the same 128 units in 40 units of
frontage instead of 64. This measures prescribed flow. Opposing contact
and blocking belong to [Phase 4](#phase-4).

**Layout.** The planar controls fit at 256, their only tested population.
At the same size the dense spatial formation missed 130–133 ticks
against 1–15 for the shared reference. No spatial layout passed both
launches. At 1,024 the 16-unit cell cut first passage physics from
78.67–78.99 to 50.07–50.44 ms while increasing passage allocations.
Both sizes still accumulated backlog. The same change at 256 gave
no consistent speedup. Keep the default and follow [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
for attribution.

#### Budget limits and recovery

Each launch measures 192 ticks (240 for narrow). A dash means no miss.
Unqualified stages belong to the first traversal. The longest run counts
consecutive ticks with scenario backlog. Where debt remains, that run
is a lower bound on recovery time. The two windows overlap.

| Scene | First physics miss | Physics misses | First scenario miss | Scenario misses | Peak debt (ms) | Longest run (ticks) | Debt left (ms) |
| --- | --- | ---: | --- | ---: | ---: | ---: | ---: |
| 2D 256 shared | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 256 shared | march | 1 / 15 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 512 shared | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 512 shared | wake | 144 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 1,024 shared | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 1,024 shared | wake | 144 | wake | 146 | 5,976.0 / 5,945.3 | 184 | 5,738.2 / 5,706.6 |
| 2D 2,048 shared | — | 0 | — / respawn entry | 0 / 1 | 0.0 / 3.5 | 0 / 1 | 0.0 |
| 3D 2,048 shared | wake | 144 / 145 | wake | 146 | 17,611.3 / 17,788.4 | 184 | 17,389.3 / 17,571.2 |
| 3D 256 shared 16 | march | 15 / 19 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 1,024 shared 16 | wake | 144 | wake | 145 | 1,910.4 / 2,051.3 | 184 | 1,670.8 / 1,815.5 |
| 2D 256 dense | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 256 dense | wake | 133 / 130 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 256 narrow | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 256 narrow | march | 40 / 17 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 256 split | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 256 split | gate / reset gate | 21 / 3 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 256 cohorts | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 256 cohorts | march | 4 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 512 cohorts | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 512 cohorts | wake | 138 | — | 0 | 0.0 | 0 | 0.0 |
| 2D 1,024 cohorts | — | 0 | — | 0 | 0.0 | 0 | 0.0 |
| 3D 1,024 cohorts | wake | 144 | wake | 143 | 5,501.9 / 5,311.0 | 183 | 5,262.0 / 5,071.1 |
| 2D 2,048 cohorts | — | 0 | — / respawn entry | 0 / 1 | 0.0 / 2.3 | 0 / 1 | 0.0 |
| 3D 2,048 cohorts | wake | 144 | wake | 143 | 15,786.2 / 15,832.5 | 183 | 15,559.4 / 15,605.8 |

#### First use and reuse

For each shared mass tier, compare the maximum physics time over the
four wake ticks, including each repeated wake. Allocation columns show
the first listed launch. The last two columns cover scenario entry on
the respawn tick, eight ticks before the final wake.

| Scene | First wake peak (ms) | Reset wake peak (ms) | Respawn wake peak (ms) | First / reset / respawn wake (KiB) | Respawn entry (ms) | Respawn entry (MiB) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 2D 256 shared | 0.65 / 0.70 | 0.97 / 0.69 | 0.72 / 0.62 | 2.3 / 1.5 / 0.3 | 1.10 / 1.07 | 1.77 |
| 3D 256 shared | 9.27 / 9.93 | 9.11 / 9.96 | 9.14 / 9.34 | 1,000.0 / 0.0 / 207.5 | 7.68 / 7.85 | 7.56 |
| 2D 512 shared | 1.32 / 1.29 | 1.41 / 1.34 | 1.31 / 1.36 | 3.5 / 2.7 / 0.3 | 3.75 / 3.52 | 3.55 |
| 3D 512 shared | 19.57 / 18.54 | 19.61 / 18.53 | 18.91 / 19.03 | 2,029.7 / 0.0 / 415.0 | 25.45 / 24.67 | 15.12 |
| 2D 1,024 shared | 3.12 / 3.40 | 3.97 / 2.65 | 3.45 / 2.79 | 5.9 / 5.1 / 0.3 | 8.03 / 7.14 | 7.09 |
| 3D 1,024 shared | 87.73 / 85.85 | 81.21 / 78.79 | 80.27 / 80.05 | 3,997.3 / 0.0 / 830.0 | 54.48 / 57.06 | 30.23 |
| 2D 2,048 shared | 6.58 / 6.60 | 6.22 / 6.08 | 5.98 / 6.26 | 10.6 / 9.8 / 0.3 | 25.65 / 34.70 | 14.19 |
| 3D 2,048 shared | 164.67 / 156.95 | 159.42 / 158.02 | 160.77 / 157.60 | 8,111.3 / 0.0 / 1,660.0 | 160.24 / 157.98 | 60.47 |

**Cohorts.** Staggering the first orders reduced the first 3D tick at
2,048 from 105.92–112.57 ms to 26.70–26.86 ms. The four-tick ramp still
peaked at 139.45–139.91 ms. Changing the launch schedule did not resolve
the sustained overload. In 2D, cohorts also fit both budgets through
1,024 and missed only on one full replacement at 2,048. The same number
of actors retire together regardless of the later wake order.

**Allocation evidence.** Physics allocated zero during the four reset
wake ticks and repeated passages in the shared 3D mass runs with 8-unit
cells. In 2D the corresponding wake allocations rose from 1,560 to
10,072 bytes with population and each repeated passage used 152 bytes.
Across all 24 configurations, 12 of 4,704 paired ticks differed in
allocated bytes by up to 5,984. Some followed respawn while all actors
slept. Keep this variation open under [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057).
The 2,048 shared mass runs recorded 4 / 2 / 1 collections in 2D and
14 / 8 / 1 in 3D (gen 0 / 1 / 2).

In separate 256-unit shared mass runs, a temporary probe forced two
compacting collections around finalizer drain and read managed heap with
the world live after frames 16, 72, 136 and 200. The instrumented
process, including harness, grew from 3,002,384 to 3,017,184, 3,023,600
and 3,023,792 bytes in 2D and from 9,535,680 to 10,844,832, 10,846,880
and 10,849,304 in 3D. See [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056)
for matched allocation stacks. Recheck long-session retention in
[Phase 7](#phase-7).

<a id="phase-4"></a>

### Phase 4 — Convergence and dense melee

**Verified locally 2026-12-22.** At 32 Hz the shared fight passed both
screens at 128 planar units. Impact alone pushed 256 planar and 128
spatial units over the 10 ms physics cap in both launches. No spatial
tier passed both screens twice. At 512 in 3D and 1,024 in 2D the hold
exceeded even the full tick interval. These are short scripted encounters.

**Reference.** Built clean `48fe488b` first with the four develop pins
(FixedMathSharp `a759857`, SwiftCollections `1ea7caf`, GridForge `f0cad8e`,
Chronicler `66e6706`). Run `scale-formation-2d 256 shared mass 8`, then
its 3D counterpart. Reset passage physics p50 was 0.649 and 6.824 ms.
The existing march had no opposing contacts. After the benchmark edits
both 200-frame state and ordered-query traces matched HEAD. A concurrent
test run affected the first post-edit timings, including an 84 ms planar
step. Use that pair only for correctness.

**Method.** Use the [melee commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
with the same pinned source graph and Phase 2 Windows profile. Screen
physics against 10 ms and commands through target selection against
31.25 ms. Reserve zero for work outside this scenario. A stage fails
the screen on one miss because all stage p99 values equal their maxima.
The 16-tick hold represents half a second of continuous pressure. It
excludes pathfinding, damage, casualties and other host work.

**Physical checks.** Allied ranks first touch on frame 16. From 17–33
each opposing file must push both front units back from their orders.
The initial uniform compression could hide missing response. Commanding
1/32 unit of opposing overlap against 1/128 between ranks makes the
outward correction observable on both sides. Count only current actor
contacts, excluding the floor. Every strip must be connected. On the
shared front at 1,024, all 1,024 were awake in one group, 512 directly
engaged and 1,788 actor pairs touching. All 1,024 held their ground
throughout the 16 attack ticks despite fresh orders. Both sides disengaged
on 34, returned home on 41 and slept by 57.

On the shared front, peak committed overlap was 0.01844 unit in 2D and
0.01631 in 3D. Peak horizontal displacement from the commanded position
was 0.01063 and 0.00850 respectively. The checks cap these quantities
at 1/16 and 1/8 unit. A 256-unit shared volley returned 636 ordered hits
and chose 256 targets. Each striker selected the nearest enemy in its
file. At double rank depth the rear half had no target. Their scans
still counted. Dividing the standard front into four fights removes
12 lateral contacts and 12 hits per full scan, preserving every strike.

**Budget comparison.** A runs 128, 256, 512 and 1,024 total units,
2D then 3D at each tier. In order, run shared sync, split sync (256
and up), then narrow sync, shared spread and shared track (through 512).
B reverses the sequence in fresh processes. Tiering off, frame CSV on.
The table gives A / B in milliseconds with synchronized attacks. Impact
is tick 17. Hold columns give physics p50 on 18–33. Misses count all
57 sampled ticks for the shared layout. A dash marks an untested variant.

| Units and mode | Shared impact | Shared hold | Split hold | Narrow hold | Physics misses | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 128 2D | 5.48 / 4.93 | 3.64 / 3.61 | — | 3.70 / 3.68 | 0 / 0 | 0 / 0 |
| 128 3D | 10.99 / 10.69 | 8.68 / 8.08 | — | 8.90 / 9.02 | 1 / 1 | 0 / 0 |
| 256 2D | 10.34 / 11.28 | 7.93 / 7.74 | 7.67 / 7.54 | 7.96 / 7.85 | 1 / 1 | 0 / 0 |
| 256 3D | 27.01 / 21.66 | 18.83 / 16.71 | 15.14 / 15.55 | 19.97 / 20.38 | 23 / 19 | 0 / 0 |
| 512 2D | 22.97 / 24.81 | 17.98 / 17.93 | 17.74 / 17.23 | 21.03 / 19.78 | 18 / 18 | 0 / 1 |
| 512 3D | 46.16 / 50.94 | 37.97 / 41.92 | 36.44 / 41.77 | 46.81 / 50.42 | 49 / 49 | 18 / 19 |
| 1,024 2D | 57.96 / 61.90 | 45.88 / 49.62 | 44.42 / 46.99 | — | 18 / 18 | 18 / 18 |
| 1,024 3D | 99.66 / 106.06 | 79.77 / 92.61 | 80.72 / 81.38 | — | 49 / 49 | 49 / 49 |

**Concentration and recovery.** At 512 the shared group had 892 actor
contacts against 880 in four groups of 128. Both missed the physics
cap on every hold tick in both dimensions. The modest difference in
their medians cannot explain the cost of doubling the population.
Splitting the 1,024-unit spatial fight changed the direction of the
difference between launches. Both layouts still ran behind at the end.

The shared 512-unit spatial fight built 182 / 259 ms of scenario backlog
and cleared it after 30 / 42 consecutive ticks in debt. The 512-unit
planar B run included a 47.54 ms physics tick on 31 with zero allocations
and no queries. It caught up three ticks later. At 1,024 the planar
runs cleared 318 / 405 ms of peak backlog after 29 / 32 ticks in debt.
Spatial debt peaked at 1,151 / 1,546 ms with 919 / 1,316 ms still owed
at the end. No work outside the scenario is charged here.

**Attack timing.** For 512 spatial actors, the maximum scenario time
outside physics fell from 12.83 / 14.17 ms to 4.16 / 6.28 ms by rotating
files. The same 2,048 queries delivered the same 2,048 strikes. Total
nonphysics time across the hold went from 51.86 / 56.69 to 55.96 / 58.56
ms. Tracking every tick cost 225.94 / 229.70 ms for 8,192 queries and no
extra strikes. Spread attacks when the rules allow the delay. This smooths
bursts and leaves the cost of physical response in place.

**Cost attribution.** In a separate matched build, count raw partition
pair visits and calls to `ProcessCandidate` (2D) or `UpdateCollisionDeferred`
(3D). Subtract these nested calls from distribution time. Count node
visits during `WakeIslandBodies` and time each `SolveDiscreteIslandRange`.
The table gives means per tick in ms at 256. Use 91–112 on the reset
passage for independent floor contacts and 18–33 for pressure. The two
dimensions filter at different points. Spatial totals include the floor.

| Scene | Visits / candidate calls | Wake node visits | Distribution | Candidate calls | Wake | Solve | Physics |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 2D shared | 4,800 / 822 | 257 | 0.303 | 0.759 | 0.001 | 5.349 | 7.943 |
| 2D split | 3,760 / 792 | 1,124 | 0.293 | 0.721 | 0.003 | 5.194 | 7.764 |
| 3D passage | 71,810 / 256 | 98,432 | 2.257 | 0.845 | 0.124 | 0.759 | 6.721 |
| 3D shared | 113,730 / 1,078 | 257 | 4.301 | 1.969 | 0.001 | 8.053 | 17.650 |
| 3D split | 84,150 / 1,048 | 1,124 | 3.195 | 1.931 | 0.005 | 7.530 | 16.114 |

The connected front largely removes repeated wake scans. Single floor
contacts can use a direct solve. Connected groups prepare contacts once,
then run six impulse passes over all constraints, including the 256 floor
contacts in 3D.
Solving was the largest measured component in both dimensions.
The [Phase 8 breakdown](#melee-solve) separates preparation, first-pass
correction and repeated impulse work on the committed runner.
Retain the independent movement control for [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056).

**Verification.** All 32 configurations matched across both launches
on state and ordered target traces, work counts and quality. Linux x64
under WSL matched 256 shared sync in both dimensions. The 128 narrow
spread traces also agreed between Linux source and Windows package
Release and ReleaseLean. The final formation control matched HEAD on
replay, work and allocations with reset medians 0.669 and 6.656 ms.
All five diagnostic traces matched the corresponding uninstrumented
controls. Keep the per-launch stage and frame CSVs locally under
`artifacts/phase4-48fe488b/`.

All 1,024 measured pressure ticks after impact allocated zero physics
bytes. The first shared 256 scan added 3,080 scenario bytes in 2D and
2,112 in 3D. First contact on 16 and opposing impact on 17 allocated
1,236,128 and 300,888 physics bytes at 512 in 2D, 4,110,200 and 1,845,040
in 3D. At 1,024 the spatial shared run allocated 2,752 more physics
bytes on tick 16 in B. Attribution of this one difference remains open.

**Memory.** A disposable pass forced two compacting collections around
pending finalizers before frames 9 and 65, keeping the scene alive.
With 1,024 units, managed heap grew from 9.50 to 12.50 MB in 2D and
34.38 to 48.92 MB in 3D. Active partition counts returned to 66 and 315.
Retained counts went from 66 to 99 and stayed at 645 respectively.
These are process snapshots after one encounter. Check reuse over
repeated battles in [Phase 7](#phase-7).

<a id="phase-5"></a>

### Phase 5 — Projectile volleys

**Verified locally 2026-12-22.** [GRV-Benchmark-059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
tracks the projectile budget. The range shares a world with the
marching formation. This measures additional physics and lifecycle
cost without damaging or redirecting the march.

**Baseline first.** Built clean `5a3b97ae` with the [Phase 4](#phase-4)
source pins on the same Windows x64 Release profile, tiering off.
`verify-strategy-2d` and `verify-strategy-3d` each completed 96 frames.
Their sparse stages had only two shots. `scale-formation-2d 256 shared mass 8`
and its spatial counterpart measured reset passage p50 of 0.681 and
5.276 ms, with 152 and zero physics bytes. All four traces matched after
the benchmark changes. The new driver loaded the original runtime
and dependency DLLs. Runtime, CCD defaults and packages are unchanged.

Frame 26 in the original spatial march allocated 108,160 physics
bytes on HEAD and 110,024 on the first repeat. Two more runs of each
driver in alternating order both ways gave 110,024 in all four, with
matching work and zero physics bytes on every reset passage. The
first-use variation also occurs on HEAD. Its cause remains open.

**Method.** Use the [volley commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz).
Take the first two traversals of the 256-unit scale route at 32 Hz.
Keep the same 32 moving targets, 96 static range shapes, supported
3D motion and ordered queries in the no-fire control. Fire on 27
and 91 in sync. For spread, fire quarters five ticks apart starting
on those frames. A shot travels up to four units per tick for four ticks.
Retire it on the fifth. Reinitialize the same bodies and colliders
during the second traversal.

Use one fresh process per case. A runs the controls, then counts
128, 512 and 1,024. Within each count run 2D then 3D, sync then spread,
continuous then Auto. B reverses the sequence. Compare frames 27–46
and 91–110 separately. Keep the 10 ms physics cap and the full 31.25 ms
scenario ceiling. These short windows use the maximum for p99.
Whole-game budgets remain unassessed.

**Quality gate.** With Auto and continuous detection, each quarter of
the volley had its expected outcome. Shots hit a stationary box, a
lateral kinematic box or a thin plate, or passed through a clear lane.
The plate stopped its shot a full unit short of the deeper
target's contact plane. In each configuration, two untimed 136-frame replays
matched. The timed replay matched the ordered contact entries and
queries, live counts, TOI work and terminal state. No body or island reached
its iteration limit. At 1,024 sync this means 768 hits and 256 misses
on each passage. Spread retained those totals with peak flight of 256.
The moving target remains under the shot throughout the impact tick.
This does not test a target entering and leaving the path within a tick.

Discrete failed both 128-shot schedules in both dimensions on frame 30.
Slot 0 crossed its box entirely and reached Z = 52 at launch velocity
instead of stopping at Z = 49.96875. Exclude it from timing comparisons.
Discrete endpoint tests cannot guarantee these crossings.

**Screening results.** Values are A / B for continuous detection.
The first two columns of times are peak physics ms within each
20-tick window. Scenario maximum and miss counts include all 128
measured ticks per launch, including the approaches and recovery.

| Mode and shots | First | Reuse | Scenario max | Physics misses | Scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D control | 0.86 / 1.80 | 0.95 / 1.48 | 1.016 / 2.428 | 0 / 0 | 0 / 0 |
| 2D 128 sync | 27.86 / 30.58 | 27.44 / 31.52 | 27.894 / 31.552 | 2 / 2 | 0 / 1 |
| 2D 128 spread | 7.77 / 12.11 | 7.99 / 9.89 | 8.025 / 12.133 | 0 / 2 | 0 / 0 |
| 2D 512 sync | 114.97 / 130.57 | 111.09 / 126.82 | 115.004 / 130.619 | 2 / 2 | 2 / 2 |
| 2D 512 spread | 27.93 / 30.97 | 27.55 / 31.18 | 27.992 / 31.253 | 8 / 8 | 0 / 1 |
| 2D 1,024 sync | 229.79 / 234.65 | 228.53 / 229.84 | 229.831 / 234.691 | 8 / 8 | 2 / 2 |
| 2D 1,024 spread | 100.73 / 104.84 | 98.58 / 114.16 | 100.841 / 114.211 | 8 / 10 | 8 / 8 |
| 3D control | 11.98 / 8.06 | 7.30 / 8.44 | 12.126 / 9.008 | 1 / 0 | 0 / 0 |
| 3D 128 sync | 33.50 / 15.66 | 55.95 / 14.78 | 99.747 / 15.721 | 17 / 7 | 10 / 0 |
| 3D 128 spread | 7.84 / 11.42 | 7.80 / 10.63 | 9.128 / 13.237 | 0 / 8 | 0 / 0 |
| 3D 512 sync | 33.31 / 35.04 | 34.29 / 38.45 | 34.322 / 38.534 | 8 / 8 | 2 / 2 |
| 3D 512 spread | 11.95 / 15.76 | 12.68 / 13.43 | 29.789 / 31.630 | 8 / 22 | 0 / 1 |
| 3D 1,024 sync | 70.23 / 79.82 | 72.28 / 100.40 | 72.327 / 102.545 | 8 / 13 | 6 / 8 |
| 3D 1,024 spread | 23.34 / 22.81 | 23.91 / 25.73 | 28.264 / 28.475 | 33 / 33 | 0 / 0 |

No synchronized tier met the physics cap. Four groups of 32 passed
both screens in A. In B even those groups exceeded 10 ms with continuous
detection. Planar Auto stayed under 10 ms twice, peaking at 8.06 and
9.88 ms. Every schedule at 512 and above missed in both dimensions with
either policy. The budget for the smallest spread tier remains uncertain.

**Repeat checks.** The machine was shared. We paused launches during
other builds and tests, but some started mid-run. Keep A and B as
observations. The 99.747 ms spatial maximum in A occurred after
retirement on 48. Even the no-fire control missed on 45. B's 128
spatial spread Auto run had 59 physics misses amid build activity.
Exclude those outliers from any estimate of projectile cost.

In fresh processes, 128 continuous sync impacts took 32.08 and
33.14 ms in 2D and 15.78 and 15.82 ms in 3D. With spread, peak
physics reached 10.69 and 10.78 ms respectively. Auto spread also
missed at 10.63 and 11.21 ms. At 512 spread, continuous scenario
maxima were 32.529 and 29.555 ms. At 1,024 planar sync the Auto
peak fell from 484.58 ms in B to 266.22 ms on repeat. Timing
variation precludes ranking the policies. No tested schedule has
reliable headroom on this machine.

**Scheduling.** At 128 shots each spread impact resolves 24 hits
and eight misses. Delaying the last group by 15 ticks (469 ms)
changes the combat cadence. Only use that option where the game
permits it. At 512 total shots each group is already as large as
the smallest synchronized volley. Reuse preserves the cost of
processing those impacts.

**Recovery.** At 512 synchronized shots the scenario backlog peaked
at 83.75 / 99.37 ms in 2D and 3.07 / 7.28 ms in 3D. The longest runs
in debt were 3 / 4 ticks and 1 / 1 tick. With spread, B still exceeded
the interval on 104 in 2D (impact plus queries, 31.253 ms) and 37 in
3D (first registration of group three, 31.630 ms). Both caught up on
the next tick. At 1,024 synchronized shots, physics missed for four
consecutive ticks in both dimensions. Scenario backlog peaked at
198.58 / 203.44 ms in 2D and 71.38 / 135.18 ms in 3D. Recovery took
up to 7 / 7 and 6 / 10 ticks. These figures assume the host needs no
additional time.

**Costs beyond impact.** At 1,024 synchronized shots, the busiest
projectile voxel held 64 dynamic colliders in 2D and 128 in 3D.
With four groups those peaks fell to 16 and 32. Synchronized flight
alone exceeded 10 ms in both dimensions. The table gives individual
ticks in A with continuous detection. Flight is the slower of the
two ticks between spawn and impact. Scenario includes physics.

| Mode | Passage | Spawn scenario | Spawn physics | Flight physics | Impact physics | Cleanup scenario |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 2D | First | 25.18 | 17.64 | 17.72 | 229.79 | 2.47 |
| 2D | Reuse | 18.47 | 15.91 | 16.48 | 228.53 | 2.59 |
| 3D | First | 64.22 | 30.29 | 33.67 | 70.23 | 11.10 |
| 3D | Reuse | 38.53 | 30.75 | 35.80 | 72.28 | 9.71 |

First-window scenario allocations in those runs were 11,487,024 and
38,816,896 bytes in 2D and 3D. Reuse fell to 16,584 and zero bytes.
Both reuse windows allocated zero inside physics. The synchronized
128-shot planar reuse window still allocated 872 physics bytes against
152 without shots. Investigate that difference separately from timing.
Across the full 1,024-shot runs, generation 0/1/2 collections were
2/2/0 and 7/4/1. The untimed live managed heap at frames 8, 72 and
136 was 3.98 / 14.76 / 14.78 MB in 2D and 13.46 / 51.25 / 51.26 MB
in 3D. This includes the whole process and retained scene. Two cycles
cannot establish a plateau.

**Planar impact profile.** In a disposable build, time the static
collector, refinement and admission, and dynamic search separately
inside `SolidBody2D.TryGetFirstContinuousCollisionHit`. Count calls to
`QueryDetection2D.TrySweepCircleConvex`. Two processes each sampled
ticks 30 and 94. Traces and work matched the uninstrumented continuous
runs. Times below are means in ms with probe overhead.

| Sync shots | Physics | Collection | Refinement and admission | Dynamic search | Convex sweeps in those stages |
| ---: | ---: | ---: | ---: | ---: | --- |
| 128 | 30.83 | 13.28 | 9.03 | 4.43 | 128 / 96 / 32 |
| 512 | 131.29 | 55.90 | 39.18 | 19.26 | 512 / 384 / 128 |

At 128 the collector returned 128 candidates, including the boxes
behind the thin plates. All 96 successful refinements reproduced
the same collider, distance, point and normal. All 384 did so at 512.
The matching data makes a second sweep worth investigating. The
measurement includes admission and ordering, so the full 9.03 ms
cannot be assumed recoverable. Collection alone exceeded 10 ms.

**Verification.** All 52 launches and 16 follow-up runs matched
traces and frame-level work within each configuration. All firing runs preserved the
control's formation progress and ordered queries. Auto and continuous
agreed on outcomes and work. The 3D pair count records support for
all 256 actors during the firing windows. The 2D counter measures
broad-phase candidates. On Windows ReleaseLean, 128 planar spread
Auto and spatial sync continuous matched Windows Release. Linux x64
under WSL ran the Release assemblies for 128 planar sync continuous
and spatial spread Auto with matching traces and work. Use these four
checks for correctness only. Keep per-launch logs, frame costs with
scenario backlog and stage summaries in the local capture under
`artifacts/benchmark-059-volleys-5a3b97ae/`.

<a id="phase-6"></a>

### Phase 6 — Multiplayer action arena

**Verified locally 2026-12-22.** At **64 players**, both layouts in 2D and
3D stayed below both budgets in both launches. At 128 players, only
dispersed top-down play did so. The [128-player signal](benchmark-signal-hardening-backlog.md#grv-benchmark-060)
separates spatial impact cost from the time spent on player queries.
These short runs measure scripted inputs and a partial tick. A real
server still needs time for the rest of the game.

**Baseline first.** Built clean `f74c9f5c` with the [Phase 5](#phase-5)
pins on the i7-9700K, Windows x64 High performance, Release .NET
10.0.16, SDK 10.0.405, tiering off. Before edits the crowded medians
in `verify-strategy-3d` and `verify-strategy-2d` were 1.602 and
0.759 ms. The 32 Hz `volley-3d 128 sync continuous` took 11.96 /
11.93 ms on first and reused impact. Its planar counterpart took
7.84 / 11.82 ms, another adverse reuse sample for
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059).
Repeated after the change with the new driver and the original
runtime and dependency DLLs. All four control traces, per-frame work counts
and allocations matched. The planar repeat took 7.79 / 7.78 ms.
The new arena has no earlier timing series.

**Protocol.** Use the [arena commands and input schedule](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz).
Run `arena-3d` first, then `arena-2d`. At each of 16, 32, 64 and
128 players run `dispersed` then `objective` in fresh processes,
then reverse the entire sequence. Each launch has two untimed replays
and one measured pass. Record 120 ticks after eight warmup ticks.
Every live player moves, turns on schedule, dashes, checks support
and senses opponents. Spatial players stand on a floor. Top-down
players probe rear cover. The capture trigger records ordered
occupancy. There is no cross-dimensional interaction.

**Impact checks.** Both 16-player controls with a four-iteration
handoff budget stopped at frame 24. Eight simultaneous shots hit
and the queue completed only four receivers. The arena allows 64,
enough for the largest wave. This also raises the per-body ceiling.
No runtime default changed. Every shot used exactly one time-of-impact
iteration over its two live ticks. A glancing shot can separate
before discrete contact callbacks. No projectile contact entries
fired here. The host selects the victim by a pre-step sweep and
checks physical recoil independently. Reuse changes body order.
At 128 players the first impact queued 64 receivers. The second
queued 43 and the others continued inline. All receivers moved.
The defeated team returned ten ticks after removal and fired the
second wave. No CCD limits fired on accepted runs.

**Peaks.** Read forward / reverse launches in each column. Times are
ms with frame in parentheses. Misses give physics + scenario counts
against 5 ms and 1000/60 ms with no outside reserve. Recovery gives the
longest run of ticks with unfinished scenario work. One means the
next tick cleared it. Apply the p99 screen per stage, including
single-frame events.

| Mode, players and layout | Physics peak | Scenario peak | Misses | Recovery |
| --- | ---: | ---: | ---: | ---: |
| 3D 16 dispersed | 0.69 (24) / 0.70 (84) | 1.05 (84) / 1.07 (84) | 0+0 / 0+0 | 0 / 0 |
| 3D 16 objective | 0.99 (84) / 0.93 (84) | 1.68 (84) / 2.02 (83) | 0+0 / 0+0 | 0 / 0 |
| 3D 32 dispersed | 1.66 (24) / 1.40 (84) | 3.37 (23) / 3.51 (23) | 0+0 / 0+0 | 0 / 0 |
| 3D 32 objective | 2.56 (24) / 2.25 (84) | 5.07 (23) / 4.58 (23) | 0+0 / 0+0 | 0 / 0 |
| 3D 64 dispersed | 3.60 (15) / 2.73 (84) | 5.69 (10) / 4.14 (84) | 0+0 / 0+0 | 0 / 0 |
| 3D 64 objective | 3.48 (84) / 3.32 (84) | 7.27 (84) / 7.22 (24) | 0+0 / 0+0 | 0 / 0 |
| 3D 128 dispersed | 6.62 (84) / 6.04 (24) | 9.64 (24) / 8.92 (24) | 2+0 / 2+0 | 0 / 0 |
| 3D 128 objective | 10.93 (84) / 7.25 (84) | 20.11 (84) / 15.74 (84) | 2+1 / 2+0 | 1 / 0 |
| 2D 16 dispersed | 1.08 (84) / 0.30 (84) | 3.21 (41) / 1.67 (38) | 0+0 / 0+0 | 0 / 0 |
| 2D 16 objective | 0.52 (69) / 0.50 (24) | 2.36 (50) / 1.88 (50) | 0+0 / 0+0 | 0 / 0 |
| 2D 32 dispersed | 0.68 (42) / 0.53 (24) | 3.94 (42) / 3.63 (10) | 0+0 / 0+0 | 0 / 0 |
| 2D 32 objective | 0.96 (84) / 0.97 (24) | 4.00 (35) / 5.01 (60) | 0+0 / 0+0 | 0 / 0 |
| 2D 64 dispersed | 1.11 (24) / 1.08 (24) | 6.25 (108) / 7.46 (74) | 0+0 / 0+0 | 0 / 0 |
| 2D 64 objective | 1.96 (84) / 1.49 (24) | 8.78 (84) / 7.41 (24) | 0+0 / 0+0 | 0 / 0 |
| 2D 128 dispersed | 2.18 (24) / 2.23 (24) | 12.25 (116) / 12.91 (57) | 0+0 / 0+0 | 0 / 0 |
| 2D 128 objective | 3.45 (24) / 2.65 (24) | 20.96 (12) / 18.32 (51) | 0+5 / 0+1 | 2 / 1 |

At 128, all eight spatial impacts exceeded 5 ms. The objective's
second impact also missed the scenario ceiling once. Its 3.44 ms
backlog cleared on the next tick. In 2D the objective missed on
frames 12, 16, 20, 24 and 62 forward and 51 in reverse. Only 24
was an impact. Backlog peaked at 4.29 / 1.65 ms. All runs finished
with zero debt. One dispersed 16-player planar impact took 1.08 ms,
above the 32-player peak. The reverse run took 0.30 ms at 16.
Both sizes stayed well below 5 ms.

**Query cost.** Instrument the two post-step calls separately on a
disposable copy. Median ms per tick over the two full-strength return
stages (60 frames at 128 players, including timer overhead) follow.
Each profile matched the corresponding work, trace and allocations.

| Layout | Support | Sensing | Physics | Scenario |
| --- | ---: | ---: | ---: | ---: |
| 3D dispersed | 0.97 | 1.00 | 2.43 | 4.44 |
| 3D objective | 0.95 | 5.68 | 2.72 | 9.42 |
| 2D dispersed | 9.04 | 0.58 | 0.48 | 10.08 |
| 2D objective | 8.89 | 2.17 | 0.83 | 11.93 |

The objective raised peak sensor results from 128 to 660 and zone
occupancy from 4 to 32. Peak dynamic membership in a player voxel
rose from 4 to 48 in 3D and 3 to 14 in 2D. Planar support tests a
positive gap to a rail. Spatial support starts on the floor. Compare
like geometry before drawing conclusions about dimensional efficiency.
These medians describe recurring work. They cannot explain an
individual outlier in a different process.

**Allocation and validation.** The 128-player objective allocated
253,104 physics bytes within 2,287,184 scenario bytes in 3D and
172,888 within 658,672 in 2D. Moving shot creation to its own method
removed a 32-byte callback allocation per reused projectile. The
second round allocated zero measured bytes in both windows across
all 32 Windows Release launches. The 32-player spatial runs recorded
one generation-zero collection each. Other Windows Release runs
recorded none after warmup. Between rounds, the objective's untimed
live heap rose 7,992 bytes in 3D and 1,968 in 2D at 128 players.
The [Phase 7](#phase-7) soak checks retention over 56 cycles.

The 3,840 measured Windows Release frames matched across repeated
launches on work, per-frame bytes, query and event order and replay.
All 16 configurations reproduced the traces and work on Linux x64
Release under WSL and Windows x64 ReleaseLean. Timing decisions use
Windows Release alone. Logs, frame records, stage percentiles,
misses and recovery are under `artifacts/benchmark-060-arena-f74c9f5c/`.
The [support investigation](#planar-support-cost) revisits these
results on the next runtime. Keep 64 and 128 as the action boundary
cases for Phase 7.

<a id="phase-7"></a>

### Phase 7 — Sustained load and recovery

#### Session requirements

For action, repeat the [64- and 128-player arenas](#phase-6). Carry
the support, sensing, shot lifetime and recoil checks through reuse.
For each game type, select a passing tier and the nearest stressed tier
where available. Include the first failing stage. Compare RTS at 20,
30 and 32 Hz and action at 60 Hz on representative boundary cases.
Extend the [soak protocol](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#soak-protocol)
with repeated movement, combat, wake, spawn, retirement and quiet periods.

For [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057),
compare single-tick replacements and bounded batches after sleep.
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

#### Sustained runs on 2026-12-23

**Baseline first.** Built clean `ce0ed519` with the [Phase 4 source pins](#phase-4),
Windows x64 Release, .NET 10.0.16, SDK 10.0.405, i7-9700K,
High performance and tiering off. Ran the original short commands
before editing the drivers. The 2,048-unit `scale-formation-2d`
shared mass case with 8-unit cells took 34.61 ms on replacement,
including 3.61 ms of physics. The 128-shot continuous planar volley
took 11.16 / 8.07 ms physics on first / reused impact. At 128 on the
objective, the spatial arena peaked at 8.61 ms physics and 17.93 ms
scenario. Planar peaks were 3.76 and 6.97 ms. The 64-player spatial
objective had one physics miss at 5.59 ms.

**Protocol.** Follow the [session commands and schedules](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
on the same runtime. Use two independent untimed replays, then time
each configuration in its own process and reverse the order. Match
per-frame state and work between replays, then work, ordered results
and terminal state on the timed launches. Use the [distributed soak](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
as a separate 60 Hz reference. It checks state at milestones and has
four warmup cycles. Its heap passes also retire the actors and wait
1,024 ticks before disposal.

Each new RTS launch lasts 500 simulated seconds. Compare rates only
on the same formation route. Hold strike and projectile cadence at
32 Hz for the single-rate controls. Use 56 three-second cycles for
action. Arena players keep querying through rest. The volley still
moves its 32 range targets while the formation sleeps. Physics caps
are 15 / 10 / 10 / 5 ms at 20 / 30 / 32 / 60 Hz. Allow the scenario
the entire tick. Leave the integrated host unassessed.

#### First use and retention

The short commands replay before timing. A fresh `sustain measure`
process steps eight warmup ticks and can encounter a query, weapon
or contact path for the first time during play. Keep those costs in
the session and separate them when judging reuse. With runtime defaults
the first volley still took 129.22 / 110.11 ms scenario in two-cycle
controls. Even the second took 57.08 / 45.24 ms. In a separate 32 Hz
control, exercising formation queries on the last warmup tick moved
about 80 ms of work out of the first measured tick. Track loading and
first-command cost together in [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

The following snapshots show scenario ms in launch A. Use the median
within the indicated stage of each cycle. The volley has one impact
per cycle. The middle sample uses cycle 12, 125 or 28 respectively.

| Workload | Stage | First | Middle | Last | Quiet or idle at the same points |
| --- | --- | ---: | ---: | ---: | --- |
| Formation 32 Hz | March | 7.61 | 7.15 | 7.21 | 2.54 / 2.53 / 2.54 |
| Spatial melee 256 | Hold | 11.32 | 12.01 | 11.27 | 0.26 / 0.25 / 0.25 |
| Planar volley | Impact | 403.53 | 8.71 | 7.89 | 0.31 / 0.31 / 0.31 |
| Spatial objective 128 | Return | 10.59 | 10.82 | 10.27 | 7.68 / 7.27 / 7.18 |

In both replays of all 15 new sessions, live managed heap at the
last recovery differed from the middle by at most 392 bytes.
Spatial melee at 256 grew from 12.13 MB after warmup to 15.59 MB
after cycle one. The spatial objective at 128 went from 8.30 to
10.52 MB. Both then leveled off. The 20 Hz formation grew a further
0.08 MB after its first cycle, almost all by the midpoint. All
disposed contexts became collectible. A fresh world repeated the
first cycle exactly. Observation arrays stayed live through both
disposals. This leaves separate retention checks for 1,024 melee
actors and the supported spatial formation open.

#### Replacing a sleeping army

For [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057),
use the same 2,048 planar units over 100 passages per launch.
Compare 25 whole replacements, 100 ticks replacing 512 units each
and 49 resets in place. Both replacement schedules retire and
register 51,200 units each. Resets reuse existing registrations.

Read A / B separately for the two launches. March p99 covers
1,900 / 2,900 / 3,100 ticks at 20 / 30 / 32 Hz respectively.
Replacement columns show scenario misses and maximum ms per launch.

| Hz | Runs | March physics p99 (ms) | Whole misses | Whole peak | Batch misses | Batch peak |
| ---: | --- | ---: | ---: | ---: | ---: | ---: |
| 20 | A / B | 9.81 / 11.08 | 0 / 0 | 38.04 / 45.04 | 0 / 0 | 28.07 / 30.33 |
| 30 | A / B | 9.63 / 19.18 | 7 / 5 | 43.77 / 48.42 | 0 / 2 | 31.18 / 49.37 |
| 32 | A / B | 9.21 / 12.41 | 6 / 9 | 39.17 / 57.12 | 0 / 1 | 30.08 / 33.00 |

Other .NET work overlapped B at 30 Hz. Its slowest batch cost
more than its slowest whole replacement. Repeat C also overlapped
tests. Even quiet physics p99 reached 34.74 ms. March p99 was
62.25 ms and backlog lasted up to 57 ticks. Keep 30 Hz open
until a second isolated run.

At 32 Hz the launches disagree on the 10 ms march budget.
Batching reduced both 32 Hz
peaks, but even a batch of 512 missed a deadline. At that rate
resets peaked at 11.16 / 12.66 ms and allocated just 40,912 bytes
in total per launch. Each replacement schedule allocated about
372 MB per launch. Both 32 Hz sessions recorded 144 / 84 / 25
collections across generations 0 / 1 / 2. After the first cycle,
every scenario overrun at 32 Hz cleared on the following tick.

#### Repeated melee

For [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)
each 32 Hz session includes 250 impacts, 3,000 hold ticks and
1,000 strike ticks. Compare physics in ms with a 10 ms budget.
The last column counts full scenario misses after cycle one.
At 256 in 3D, compare A with repeat C because B overlapped
unrelated builds and tests.

| Units | Runs | Hold p99 | Strike p99 | Impact misses | Impact peak | Later scenario misses |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| 2D 256 | A / B | 7.83 / 7.76 | 7.97 / 8.02 | 10 / 9 | 19.09 / 18.19 | 0 / 2 |
| 3D 128 | A / B | 6.66 / 9.30 | 6.98 / 9.24 | 2 / 5 | 15.39 / 16.21 | 0 / 0 |
| 3D 256 | A / C | 15.61 / 17.59 | 15.07 / 18.17 | 250 / 250 | 31.82 / 46.94 | 3 / 10 |

The loaded B runs had hold p99 of 9.30 ms at 128 and 53.48 ms at
256 in 3D. The first repeat C at 128 also overlapped a build and
tests. Its hold p99 reached 23.53 ms with 51 later scenario misses.
Repeat 128 on an idle machine before treating it as a passing tier.
At 256, B missed 201 later scenario deadlines, with
eight consecutive misses and up to 41 ticks of unfinished work.
At 256 the A / C launches cleared later backlogs within one / five ticks.
The spatial limit persists even without the loaded run. No melee
session allocated in the measured windows after cycle one. Maximum
residual and slot displacement stayed within 0.01844 and 0.01063
units in 2D and 0.01632 and 0.00851 units in 3D.

#### Projectile reuse

The first [128-shot impact](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
in a fresh process took 403.50 / 388.42 ms physics. Both launches
carried scenario work for 13 ticks. After that opening cycle,
each launch delivered 249 more synchronized impacts. Physics
medians were 7.91 / 7.36 ms and peaks were 11.23 / 9.34 ms.
One impact exceeded 10 ms in A and none in B. None exceeded the
31.25 ms scenario interval. All 250 waves per launch delivered
96 hits and 32 clear lanes each.

Reused impacts allocated zero bytes. After cycle one the entire
scenario allocated 3,832 bytes in each run, including 3,424 in
physics. The last allocation was on frame 615. Check allocations
through multiple traversals before judging reuse.

#### Action at 60 Hz

[060](benchmark-signal-hardening-backlog.md#grv-benchmark-060) remains
open. At 128, all 220 reused spatial impacts exceeded 5 ms physics
in **each** layout. The objective also exceeded the full tick on
192 of those impacts. At 64, no reused impact missed the full tick
in either dimension. Individual ticks outside impact can still miss.

Read A / B in ms or counts per launch. Return p99 covers all 3,360
full-roster return ticks. For impacts, separate the first cycle
(two shots per lane, one in each direction) from the remaining
110 impacts. Use counts and peaks for those rare events. The last
column counts **all** scenario misses after the first cycle, including
the impacts in the previous column.

| Mode, players, layout | Return p99 physics | Return p99 scenario | Impact misses physics | Impact misses scenario | All later scenario misses |
| --- | ---: | ---: | ---: | ---: | ---: |
| 2D 64 dispersed | 0.45 / 0.82 | 0.86 / 1.37 | 1 / 0 | 0 / 0 | 0 / 0 |
| 2D 64 objective | 1.20 / 1.84 | 2.61 / 3.69 | 0 / 1 | 0 / 0 | 0 / 0 |
| 2D 128 dispersed | 0.72 / 1.54 | 1.44 / 2.87 | 0 / 5 | 0 / 0 | 0 / 0 |
| 2D 128 objective | 1.62 / 2.23 | 4.60 / 5.71 | 0 / 5 | 0 / 1 | 1 / 1 |
| 3D 64 dispersed | 2.26 / 3.25 | 3.77 / 5.01 | 0 / 3 | 0 / 0 | 0 / 0 |
| 3D 64 objective | 2.45 / 2.05 | 6.64 / 5.86 | 2 / 1 | 0 / 0 | 2 / 0 |
| 3D 128 dispersed | 4.21 / 5.57 | 6.59 / 8.48 | 110 / 110 | 0 / 0 | 0 / 3 |
| 3D 128 objective | 4.51 / 5.67 | 12.50 / 14.15 | 110 / 110 | 97 / 95 | 99 / 131 |

At 128 on the spatial objective, reused impact medians were
17.31 / 18.17 ms scenario. Peaks were 22.04 / 76.92 ms. In B
the worst impact came at frame 9,444. The longest period with
unfinished work during reuse lasted 40 ticks in B versus three
in A. Neither process reported a collection. The additional stall
remains unexplained. Reused scenario misses reached nine in a row
in B versus one in A. Sleeping players still ran their
queries. Over 1,680 idle ticks, scenario p99 was 9.14 / 10.30 ms
versus 3.53 / 4.77 ms dispersed. That makes [sensor density](#arena-follow-ups)
a useful control even outside combat. Check both layouts at fixed
shot volume before adjusting host cadence.

Each 128-player run checked 7,168 hits and recoil responses.
3,946 receivers continued through the queue. Others continued
inline. No CCD limit fired. The arena still uses a 64-iteration
budget. The result does not establish a safe default. The only later
arena allocation was 88 bytes on frame 563 of the 128-player spatial
objective. A separate registration probe traced it to initial partition
placement while firing. See [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060).

#### Distributed strategy reference

Keep [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
separate from the moving army. Four regions contain 1,024 actors but
only 128 wake together at the crowded peak. Each 60 Hz session has
10,240 measured ticks, including 2,560 crowded ticks. Across launches A
and B the crowded scenario missed 3 / 1 deadlines with 8-unit cells
and 1 / 2 with 16. The smaller 5 ms physics allocation was exceeded on
at least 2,483 crowded ticks per launch with either cell size.

| X/Z cell | Crowded physics p50 (ms) | p99 (ms) | Crowded physics bytes | Live heap at cycle 80 (MB) |
| ---: | ---: | ---: | ---: | ---: |
| 8 | 7.16 / 7.48 | 9.79 / 10.38 | 0 / 0 | 41.50 / 41.50 |
| 16 | 7.12 / 7.39 | 10.41 / 10.54 | 161,280 / 161,280 | 36.86 / 36.86 |

The larger cells reduced live heap but increased crowded physics
allocation. Keep the default. All four heap probes drained the actors.
After disposal the process retained about 0.39 MB of managed memory.

#### Verification and limits

The 13 original short cases kept their HEAD traces and per-frame
work. Across 17 configurations the two primary timing launches
covered 412,240 ticks. All matched their corresponding replay
checks. Three repeats brought the total to 459,240 measured ticks
in 37 launches. Every session cleared its scenario backlog before
ending.

Windows x64 Release and ReleaseLean built without warnings. Short
replays of both arenas at 64 on the objective, spatial melee at 128,
planar melee at 256, formation at 20 Hz and the volley agreed on
state, ordered work and terminal hashes across both builds and
Linux x64 Release under WSL. Only Windows x64 Release supplied
timings. The local `artifacts/phase-7-ce0ed519/` records the pins,
logs, work and replay checks, stage and cycle results, overruns,
collections and memory samples.

The [Phase 8 comparison](#spatial-arena-cost) uses 64 players as
the control and measures both 128-player layouts. Keep
the integrated host, replay cadence and network load in the final
capacity decision.

<a id="phase-8"></a>

### Phase 8 — Attribute misses and verify improvements

Jump to [remaining work](#remaining-phase-8-work) for the current order.
Dated decisions below reflect the evidence at the time. Use the
[tracker](benchmark-signal-hardening-backlog.md#active-signals) for current classifications.

| Workload | Investigation records |
| --- | --- |
| Movement and melee | [Scratch clearing](#bounded-scratch), [solver](#melee-solve), [contact construction](#spatial-contact-construction), [distribution](#spatial-distribution), [island wake](#island-wake) |
| Arena | [Planar support](#planar-support-cost), [sensing](#spatial-arena-cost), [receiver continuation](#arena-receiver-continuation), [impact variability](#arena-impact-variability), [box contacts](#arena-box-sphere) |
| First use | [Loading](#first-gameplay-action), [compilation and scheduling](#volley-tiers) |
| Planar volleys | [Circle sweeps](#planar-circle-sweeps), [moving targets](#planar-relative-sweeps), [impact](#impact-tick), [pairs](#planar-pair-construction), [proxy admission](#moving-box-admission) |
| Spatial volleys | [Launch](#spatial-launch-preparation), [motion](#spatial-motion-refresh), [CCD](#spatial-ccd-lookup), [impact](#spatial-impact-profile), [density](#volley-density) |
| Off-center motion | [Orbits](#discrete-orbits), [pose](#orbit-publication), [tracing](#rectangular-coverage), [membership](#membership-publication), [crossings](#ordered-crossings), [reuse](#partition-reuse), [detachment](#partition-detachment) |

<a id="spatial-formation-cost"></a>

#### Why spatial movement jumped from 512 to 1,024 units

**2026-12-21 · Focused investigation before Phase 4.** Registering the wider
floor expanded two reusable sets. Each moving sphere then needed
both sets cleared twice per passage tick. With 8-unit cells the
two clears accounted for about **70% of the increase** in profiled mean
physics time. This is a scene-dependent cost of prior coverage. A map
with 512 actors can trigger the same growth.

**Baseline first.** Built clean `db13ac3f` with the Phase 2 Windows x64
Release profile and standard packages. Follow the [Phase 3 protocol](#phase-3)
with `scale-formation-3d N shared mass C` at 32 Hz. Run (N, C) in order
(512, 8), (1024, 8), (1024, 16), (512, 16), then reverse in fresh processes.
Compare the same 22 passage ticks after sleep and reset (91–112).
The table gives physics ms per tick. The p99 equals the maximum.
Physics allocated zero bytes and exceeded 10 ms on every tick. At
1,024 every scenario tick also exceeded 31.25 ms. At 512 none did.

| Units | X/Z cell | A p50 / p95 / max | B p50 / p95 / max |
| ---: | ---: | ---: | ---: |
| 512 | 8 | 19.180 / 19.896 / 20.072 | 18.709 / 19.346 / 19.414 |
| 1,024 | 8 | 84.067 / 87.196 / 93.972 | 85.698 / 89.672 / 128.078 |
| 512 | 16 | 21.425 / 23.709 / 23.845 | 21.624 / 24.746 / 26.419 |
| 1,024 | 16 | 50.889 / 54.423 / 55.157 | 51.639 / 54.731 / 75.649 |

**Attribution.** In a disposable build, accumulate stopwatch ticks and
work counts per frame. Time the GridForge scratch clear immediately
before tracing so the trace encounters empty scratch. Subtract both
clears from pre-response and post-correction partition work combined.
For distribution subtract deferred pair updates, leaving traversal,
sorting, filtering, lookup and deduplication. Means in ms per tick
include probe overhead. Physics is the total. The other columns show
selected costs without double counting.

| Units / cell | Physics | Coordinate clear | Trace clear | Other partition work | Distribution | Narrow phase | Island wake | Impulse |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 512 / 8 | 19.37 | 3.76 | 1.46 | 4.62 | 4.75 | 1.62 | 0.33 | 1.51 |
| 1,024 / 8 | 82.00 | 33.49 | 15.40 | 12.03 | 9.77 | 3.30 | 1.35 | 3.31 |
| 512 / 16 | 21.28 | 0.88 | 0.46 | 4.21 | 10.80 | 1.69 | 0.34 | 1.55 |
| 1,024 / 16 | 54.25 | 7.42 | 3.78 | 9.81 | 22.14 | 3.40 | 1.32 | 3.22 |

With 8-unit cells, clearing took 43.67 ms of the 62.63 ms increase.
Even on open march (85–90) it grew from 5.20 to 51.56 ms. Preparation and movement
rose from 0.99 to 2.43 ms during passage. CCD indexed the actors with
no continuous sources. Commands and scheduled queries combined averaged
under 0.3 ms per tick outside physics. No host work was measured.

**Mechanism.** The floor width grew from 216 to 344, covering 1,305
then 2,025 voxels at cell size 8. Both sets retained 2,048 then 8,192
slots. In `GravitasCollisionService.PartitionCoveredVoxels` these are
`_nextCoveredCoordinates` and the voxel deduplication set inside
GridForge's `GridTraceScratch`. SwiftCollections 9.1.2 `SwiftHashSet.Clear`
scans through the highest used slot. Sum each nonempty set's
`EnumerationSlotCount` just before clearing. The combined mean scan
bound grew from 3.87 to 31.08 million slots per tick. Calls doubled
from 1,024 to 2,048 with the same 12.95 voxels traced per call.
At 1,024 the first and respawn passages (27–48 and 155–176) also
averaged 31.08 million slots. Clearing took 51.35 and 49.64 ms
respectively. At 16-unit cells all three averaged 7.66 million slots.

- Hold 512 actors and grid half-width 176 fixed. Widen only the floor.
  Both capacities quadrupled. The combined scan bound rose from 3.91
  to 15.32 million with identical lookup counts and contacts. Reversing
  the order confirmed the effect.
- At 512 with an explicit two-layer matrix and 8-unit cells, removing
  gravity retained 512 tangent contacts but removed all 512 post-solve
  refreshes. Filtering actors against scenery as well removed all contacts
  and islands. Mean physics times were 21.20, 15.82 and 11.54 ms respectively.
  These altered workloads diagnose the second refresh and contact cost.
  They cannot qualify as supported movement.
- At 1,024 with 8-unit cells, replace each buffer separately after
  registering the static colliders. Coordinate scans fell from 15.72
  million to 61,820 slots and trace scans from 15.36 million to 62,234.
  The untouched set retained its original scan bound. Other suites
  overlapped some diagnostic runs, so use only counts here.

**Check without timers in physics.** A separate harness loaded HEAD's
original `Gravitas.dll` (SHA-256 prefix `425699E4F8EB`). Use setup-only
reflection to inspect both capacities, either keeping the objects or
replacing just `_nextCoveredCoordinates` and `_traceScratch` with fresh
instances after floor and wall registration, before spawning actors.
At 1,024 with 8-unit cells the latter left 32 slots in each set after
spawn. The four profiles and all same-scene controls matched the
corresponding HEAD 200-frame trace, ordered queries, terminal checks
and per-frame work counts. Physics allocated zero during reset
passage. Outside this window the two HEAD launches at 1,024 differed
by 7,272 physics bytes on frame 18 with 8-unit cells and by 2,880
scenario bytes on frame 137 with 16-unit cells.

In the first 1,024 / 8 pair, keeping then replacing gave warm passage
physics p50 of 85.79 then 31.63 ms. The noisy reverse run gave 101.30
then 237.49 ms, with a 279.57 ms peak in the replacement run and
overlapping controls during the retained run. A serial repeat in
reverse order under shared machine load gave 35.72 then 87.33 ms.
The 512 / 16 replacement p50 also varied from 23.81 to 36.56 ms
before further overlapping runs. Treat these as diagnostic only.
All 22 reset passage ticks still missed 10 ms in each 1,024 / 8
run with fresh buffers.

**Decision.** Keep the cell default. At 16, floor coverage fell to
405 and 621 voxels and capacities to 512 and 2,048. But at 1,024,
mean pair lookup attempts grew from 298,702 to 678,133 per tick.
Both sizes had one unique floor contact and one awake island per
actor, zero new pairs and a direct single-contact solve.
`IslandGraphUtility.WakeBodies` scans a prefix then the full node list
per island, implying 393,472 then 1,573,376 node visits at 512 and
1,024. Recheck that secondary cost after reducing partition work.

The setup experiment discards buffers and leaves later growth unchecked.
For [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056)
test bounding both clears by current coverage, including interleaved
large and small colliders. Check stale membership, order, retention
and cold and warm allocations in each affected dimension. Keep the
runtime and dependency pins unchanged for this investigation.

<a id="bounded-scratch"></a>

#### Bound scratch clearing and remeasure supported movement

**2026-12-22 · Local source validation.** Both scratch sets already
use `SwiftHashSet<T>`. The fix belongs in SwiftCollections. Each slot
joins a linked list on first use. Deletion preserves that link,
and reuse cannot link it twice. Sparse clear walks the touched slots,
including deletions. At one live key per eight slots or denser, bulk
clear stays within eight slots per live key. The explicit full
reference release remains available. There is no extra array or
per-body cache. The low 31 hash bits, slot traversal, serialized
items, host settings and physics phases are unchanged.

**Comparison.** Ran package HEAD `df45fa3f` first using the
[December 21 protocol](#spatial-formation-cost). Its 8-unit reset
passage physics p50 was 19.81 ms at 512 and 82.45 ms at 1,024.
A 69.22 ms 1,024 / 16 launch overlapped other tests. Keep package
and source timings separate.

For the matched comparison, build the benchmark in Release with
`UseLocalLsfStack=true`, `DisableTransitiveProjectReferences=true`
and `-m:1`. Use the [develop pins](../../.github/workflows/build-and-test.yml)
at that commit (FixedMathSharp `d261756`, SwiftCollections `0f3a534`,
GridForge `8bea20e`, Chronicler `0f0b7e4`). The set sources matched
SwiftCollections `6304b93` before the patch. Test the coordinated
source build, then isolate timing by changing only
`SwiftCollections.dll` in a copy of the pinned runner (SHA-256 prefix
`F656D9972489` to `FB845069C117`). Use fresh processes for each launch. Keep the same 22 reset passage
ticks and the same 10 ms physics cap and 31.25 ms scenario ceiling.

**Reset passage.** Physics p50 in ms. For each scene the first
source baseline preceded the patch. A later series ran patched,
baseline, patched with no other test suites observed. At 1,024 / 16 the later
series included one patched launch.

| Units / cell | First baseline | Patched | Repeat baseline | Repeat patched |
| --- | ---: | ---: | ---: | ---: |
| 256 / 8 | 9.13 | 10.28 | 10.09 | 6.89 |
| 512 / 8 | 19.86 | 18.47 | 20.45 | 14.95 |
| 1,024 / 8 | 83.15 | 39.18 | 85.95 | 36.32 |
| 512 / 16 | 20.68 | 23.21 | 22.55 | 20.67 |
| 1,024 / 16 | 51.62 | 51.60 | — | — |
| 1,024 / 8 planar | 3.22 | 3.88 | 3.35 | 3.27 |

The first 1,024 / 8 source baseline overlapped another suite. The
later series alone gives 85.95 ms baseline versus 39.18 and 36.32 ms
patched. Its p95 / max were 89.66 / 91.91, 50.98 / 52.41 and
41.62 / 42.42 ms respectively. Both patched runs missed 10 ms on
all 144 active ticks and 31.25 ms on all 22 reset passage ticks.
At 256 the patched passages missed 10 ms on 14 and zero ticks.
The smaller and planar controls varied. No consistent win at 16.
Exclude the earlier loaded repeats from speedup estimates. At 1,024
and 8 they measured 114.86 and 61.30 ms patched and 120.17 ms baseline.

All matched formations reproduced the corresponding 200-frame
trace, ordered queries, terminal checks and per-frame work counts.
Reset passage physics remained at zero bytes in 3D and 152 bytes
in 2D. First-use and replacement allocations varied, including a
7,272-byte difference between baseline launches on frame 18.
Keep that separate under [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057).

**Distributed controls.** In the later 60 Hz verifier series (1,024
registered, 128 peak awake), crowded p50 at 8 was 12.26 / 15.30 /
10.08 ms in patched / baseline / patched order. At 16 it was
11.72 / 11.15 / 9.16 ms with 1 / 0 / 5 misses. The tails remain
inconclusive. Both cell sizes kept the original traces and byte totals.

Run `soak-strategy-3d 1024 C` at both sizes with
`GRAVITAS_STRATEGY_SOAK_CYCLES=2`, then repeat with
`GRAVITAS_STRATEGY_SOAK_HEAP=1`. The 768-frame runs matched ordered
queries, terminal state and heap-pass checkpoints. Physics allocated
8,064 / 12,096 bytes at 8 / 16 over 256 measured ticks in both builds.
Relative to the before-context sample, managed heap matched after
warmup, cycle two, retirement and disposal. The short probe includes
the harness. Retain the longer [Phase 7](#phase-7) check.

Cold samples varied. At 8 the patched initial managed heap was
10,680 bytes higher before warmup. In a separate probe, bracket
context creation and registration between the two memory reports
using thread allocation counters. Baseline / patched / patched /
baseline all used 42,320,616 bytes at 8. At 16 they used 36,743,536 /
36,772,992 / 36,743,536 / 36,743,528. Check initialization stacks if
this difference repeats consistently.

**Remaining work per tick.** Repeat the disposable stage profile
above with the patched collection. These diagnostic means include
instrumentation and shared machine load. The old enumeration bound
still describes enumeration. A sparse clear follows each touched
slot once, regardless of the highest occupied slot.

| Units / cell | Both clears (ms) | Pair lookups | Distribution (ms) | Narrow phase (ms) | Island wake (ms) | Impulse (ms) |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 512 / 8 | 0.22 | 147,441 | 7.19 | 2.68 | 0.56 | 2.64 |
| 1,024 / 8 | 0.44 | 298,702 | 10.87 | 3.97 | 2.00 | 4.23 |
| 512 / 16 | 0.18 | 329,234 | 13.55 | 2.38 | 0.52 | 1.98 |
| 1,024 / 16 | 0.45 | 678,133 | 26.81 | 4.59 | 2.07 | 4.34 |

At 1,024 and 8, the 2,048 refreshes still ran. Coordinate and trace
clearing took 0.23 and 0.21 ms. All four profiles kept one floor
contact and island per actor. At 512 and 8, also repartitioning the
large floor before driving slot zero raised refreshes from 1,024 to
1,025, retained all work and replay checks and allocated zero bytes
across the reset passage. The earlier setup experiment would have
lost its small buffers on the next large trace.

**Decision.** Keep the default cells. Doubling cell width now more
than doubles pair lookups for the same contacts with little change
in clearing cost. Distribution includes filtering, duplicate checks
and sorting. Isolate those costs before changing candidate rules.
Wake scans remain quadratic on this independent-island route and
smaller than distribution. The [Phase 4 comparison](#phase-4) measures
both on connected groups. Keep
[033](benchmark-signal-hardening-backlog.md#grv-benchmark-033) and
[056](benchmark-signal-hardening-backlog.md#grv-benchmark-056)
open.

**Verification.** The pinned source graph with the patch passed all
9,973 Release and 9,834 ReleaseLean Gravitas tests on Windows x64.
Both coverage gates passed. All 14 shared fixtures matched across
both configurations on Windows x64 and Linux x64 (WSL, .NET 10.0.7,
same managed test binaries). ARM64 remains a CI check. The first WSL
Lean copy contained Windows coverage instrumentation. Repeating with
the clean runtime passed including shutdown.

**Integration (2026-12-22).** The develop build/test pins include bounded
clearing in SwiftCollections `1ea7caf5`, which needs no host code changes.
The package path still uses SwiftCollections 9.1.2 with the previous clear
implementation. Standard builds use [MemoryPack 1.22.0](../MIGRATION.md#update-direct-memorypack-pins)
to match the pinned siblings.

<a id="melee-solve"></a>

#### Dense melee response before Phase 5

**2026-12-22 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Built and ran clean `73da8bcf` first with the [Phase 4](#phase-4) pins,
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
about tails. [Phase 7](#phase-7) owns the full session test.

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

**2026-12-22 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
The largest repeated expense inside contact construction was finding the
levers from the pre-correction motion anchors. Capture the first point's
two levers once per solve. Keep the original rigid frames for other points
and groups. Rebuild the row with live velocities, material overrides and
cached impulses. A compact row needs no tangent axes if both friction
coefficients and both cached tangential impulses are zero. Exact levers
still need both axes. The shared Mixed and CCD snapshot is unchanged.

**Reference.** Ran clean `d2b250aa` before edits. Use the [Phase 4](#phase-4)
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

**Uninstrumented comparison.** Run [the melee commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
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

**2026-12-22 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
The same two units often share many voxels. At 256 on the shared
3D front, frame 18 had 81 active partitions with just 27 distinct
dynamic membership lists. All 97,650 rejected visits per hold tick
were disjoint candidates with no existing pair. None failed a filter.
Another 15,002 visits found a pair already updated in this pass.

**Reference and trials.** Ran clean `a113fb2b` first with the
[Phase 4](#phase-4) pinned Windows x64 Release profile and tiering off.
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

**Uninstrumented comparison.** Use [the melee commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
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

<a id="planar-circle-sweeps"></a>

#### Planar circle sweeps before Phase 6

**2026-12-22 · [GRV-Benchmark-059](benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
On clean `bfedd23e`, repeat the [Phase 5](#phase-5) pinned Windows x64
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
[CCD guide](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#which-targets-can-block-a-sweep)
built without warnings. The local capture includes the runtime and test
diff against HEAD, logs, frame data, stage summaries and replay captures
under `artifacts/benchmark-059-circle-bfedd23e/`.

<a id="planar-static-collection"></a>

#### Planar static collection before Phase 6

**2026-12-22 · [GRV-Benchmark-059](benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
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
The [query guide](../site/guides/QUERY_SERVICES.md) built without
warnings. Local logs, source diff, frame data, stage summaries,
differential outputs and replay captures are under
`artifacts/benchmark-059-collection-2d3f3654/`.

<a id="planar-support-cost"></a>

#### Planar physical support before Phase 7

**2026-12-22 · [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060).**
At 128 players on the objective, the median scenario tick during
the return fell from about 13.1 to 3.15 ms. Every live player
still probed for support each tick. The saving is in the
game's query work outside the 5 ms physics step.

**Baseline first.** Ran clean `9f3bf8ec` with the [Phase 6](#phase-6)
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

Reuse the [circle calculation](#planar-static-collection) only for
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
64 as a boundary to retest. Keep the [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

Use the [arena driver](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
at 64 and 128 players. Keep both layouts and the two firing orders.
[060](benchmark-signal-hardening-backlog.md#grv-benchmark-060) owns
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
- **Sustained play.** [Phase 7](#phase-7) checked the heap through
  repeated respawns and the [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
  strategy control. Preserve the first and later firing orders in the
  next comparison. Reserve server conclusions for the integrated host.

<a id="spatial-arena-cost"></a>

#### Spatial arena impact and sensing costs on 2026-12-23

**Reproduction.** Rebuilt clean `d65d8fa6` with the [Phase 7](#phase-7)
pins, machine and Windows x64 Release settings. Ran `arena-3d`
and then six cycles of `sustain measure arena-3d` at 64 and 128 in
both layouts, forward and reverse. Each launch had two opening
impacts and ten more after the first cycle. At 128 all 20 later
impacts per layout exceeded 5 ms physics. The objective missed
5 of 20 full ticks. At 64 neither layout missed the full interval
on impact after cycle one. The last 64-player dispersed control
overlapped another .NET process. Use the isolated pairs below
for comparisons. Track startup in [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**Controls.** Use the [arena schedules](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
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
[sphere collider](../../src/Gravitas/Colliders/3D/Shapes/LSSphereCollider.cs)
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
cold difference is unresolved. Keep it with [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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
[spatial index](../../src/Gravitas/CollisionHandling/Continuous/Candidates/DynamicCcdCandidateIndex.cs)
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
[sphere worker](../../src/Gravitas/Queries/3D/Sweeps/SweptSphereQueryWorker.cs)
uses FixedMathSharp’s exact rounded box sweep in that case. The
[cuboid](../../src/Gravitas/Colliders/3D/Shapes/LSCuboidCollider.cs)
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
that path. Keep [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060)
active.

**Verification.** The four short traces and per-frame allocations
matched HEAD. Five six-cycle replays matched all 5,400 saved frames
from the preceding arena comparison. Timed passes matched work,
terminal state and warm bytes for their respective commands.
The repeated 24,624-byte first-use variation remains with
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).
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
[partition distribution](../../src/Gravitas/Partitions/3D/PhysicsPartition.cs).
At frame 264, both layouts delivered 64 hits, created 64 pairs
and queued 128 discrete responses. The objective visited 33,732
candidate pairs in 108 awake partitions. Dispersed play visited
4,263 in 816. Of the objective visits, 27,756 passed filters but
had disjoint bounds and no pair. Filters rejected another 3,456,
including 3,264 with disjoint bounds. Those two groups account
for the 31,020 visits that now skip filtering.

**Change.** The [3D service](../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.Pairs.cs)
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

Recheck [058](#spatial-distribution) with `melee-3d 256 shared sync`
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
scenario bytes. Keep startup under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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
The [adjacent coverage check](#spatial-distribution) remembers only
one list, so intervening cells can displace the evidence.

The [3D service](../../src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
now keeps 32 indices on the stack for one pass. That is the smallest
power of two that fits the longer observed row of 17 cells. Local Z
selects a slot. Only cells that passed the live awake check supply
indices. Even across grids or on a slot collision, the
[partition](../../src/Gravitas/Partitions/3D/PhysicsPartition.cs)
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

**Six cycles.** Run the [arena commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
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
For [058](#spatial-distribution), run `melee-3d 256 shared sync`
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
[startup](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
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
128-player objective, [preparation](../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.cs)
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
[collider](../../src/Gravitas/Colliders/3D/LSCollider.cs) now remembers
that a refresh is due until a mass-enabled rebuild succeeds. No
extra work is published in the middle of a CCD sample.

**Membership.** [Spatial coverage](../../src/Gravitas/Core/3D/Services/GravitasCollisionService.cs)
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
[startup](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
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

Time [queue admission and draining](../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.ContinuousCollision.cs)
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

**Change.** The [spatial index](../../src/Gravitas/CollisionHandling/Continuous/Candidates/DynamicCcdCandidateIndex.cs)
tracks how many leading entries remain ordered. Insert up to
one impact’s two additions into that range and update the ID
lookup from the first affected slot. Larger batches, crossing
updates and removals still use the full sort. Both paths order
by minimum X, Y, Z, then maximum X, Y, Z and dynamic ID. Mixed
queries share this index. Pure planar queries use their own BVH.

For two spheres the [relative sweep](../../src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.DynamicHits.cs)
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
the [relative sweep](../../src/Gravitas/CollisionHandling/Continuous/ContinuousCollisionMath.cs)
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
`64b1aba` in [build and test](../../.github/workflows/build-and-test.yml).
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
has the same world inertia tensor. The [body](../../src/Gravitas/Core/3D/Bodies/SolidBody.cs)
now tracks a change of orientation separately from presentation.
[Mass property publication](../../src/Gravitas/Core/3D/Bodies/SolidBody.MassProperties.cs)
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
builds. Keep first use with [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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
inside [cuboid detection](../../src/Gravitas/CollisionHandling/Detection/3D/CollisionDetection.Cuboid.cs).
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

<a id="first-gameplay-action"></a>

#### 2026-12-23 · First gameplay actions and loading

[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061) concerns the
first use of a gameplay path. Eight warmup frames already move and sense in the
arena. They never fire a projectile. A host can pay much of the first-shot cost
during loading by rehearsing the action in a separate world. Keep this optional.
The same policy can cost more in loading than it saves in play.

**Baseline.** Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16, Release.
Archive `669a7ab9` and its CI dependencies, including FixedMathSharp `7aa5c59`.
Build with `UseLocalLsfStack=true`. Use the
[sustained commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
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
[057](benchmark-signal-hardening-backlog.md#grv-benchmark-057) separate.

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

For [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060), compare HEAD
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
[action-specific preparation](../site/guides/WORKLOAD_TUNING.md#check-the-first-gameplay-action)
as a host experiment. Keep the authoritative world untouched and check later
frame tails alongside loading cost. No changes to runtime defaults, collision
response or projectile scheduling. Keep
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061) active for
deployment settings that still miss. The [volley investigation](#volley-tiers)
compares tier promotion and thread scheduling on frames 30 and 94.

<a id="volley-tiers"></a>

#### 2026-12-24 · Planar volley compilation and scheduling

[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061) has two distinct
costs. A single rehearsal moves first-use compilation into loading. The same
thread can still execute slow code for several volleys. Interruptions add
variability on a busy machine.

**Baseline.** Archive `c4989ab1` with its CI pins. Use Windows x64, i7-9700K,
Release, SDK 10.0.405, .NET 10.0.16 and the
[sustained volley](../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) after promotion.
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
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061), test one
representative rehearsal with Quick JIT off in a dedicated .NET host that
controls its runtime policy. Where the process is shared or defaults must stay,
compare repeated representative actions during loading. Charge preparation and
check the first unrehearsed action too. Keep clocks, scheduling and compiler
policy outside Gravitas. Verify the actual host reserve in [Phase 10](#phase-10).
For [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059), profile
moving targets after promotion so startup cannot masquerade as recurring CCD
cost.

<a id="planar-relative-sweeps"></a>

#### 2026-12-24 · Planar moving targets

**Question.** Does sideways target motion still explain the cost of
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) after the
[first-use work](#volley-tiers)? Build an isolated Release archive of `c4989ab1`
with its four CI source pins. Repeat with only the Gravitas runtime DLL changed.
Use Windows x64, i7-9700K, .NET 10.0.16, `DOTNET_TieredCompilation=0` and frame
CSV. Run
[`sustain measure volley-2d`](../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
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
[`QueryDetection2D`](../../src/Gravitas/Queries/2D/Detection/QueryDetection2D.cs).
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
[volley runner](../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz)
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
warmup frames and checks its own replay. Assess [cold entry](#volley-tiers)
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
[finite anchors](../site/guides/COLLISION_PIPELINE.md#planar-contact-samples).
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. The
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
[planar lookup](../site/guides/CONTINUOUS_COLLISION_DETECTION.md) when all four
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Check how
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Profile
the remaining 1,024-shot impact, starting with the cost of waking independent
islands. Retain the 512-shot tail check and the 128-shot and spatial controls.

<a id="island-wake"></a>

#### 2026-12-24 · Island wake-up during synchronized impacts

**Why doubling the volley hurt.** Each solver island checked the prefix of the
entire node list up to its first awake member, then scanned the whole list again
to wake that island. In the planar volley each hit produced a separate island
with one movable body. For N such islands the two scans read N(N + 1)/2 + N²
nodes. The same pattern appeared in
[spatial formation movement](#spatial-formation-cost) with one floor contact per
actor.

**Change.** Finish the contact and joint rows before grouping the nodes. The
pure 2D and 3D solvers consume the same root keys in ascending order. Check
current wake eligibility immediately before each solve. Keep the single-pair
shortcut and the
[mixed wake and friction passes](../site/guides/COLLISION_PIPELINE.md) separate.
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. At 1,024
shots the two instrumented planar solves still took 3.32 and 3.23 ms after
wake-up. Separate contact preparation, impulse calculation and position
correction inside the single-contact solve. Keep the target motion, hit count,
projectile schedule and controls fixed. For
[056](benchmark-signal-hardening-backlog.md#grv-benchmark-056), keep the 3D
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Incoming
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. Land the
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
[Planar shape rebuilds](../../src/Gravitas/Colliders/2D/LSCollider2D.Geometry.cs)
now refresh mass properties on a local shape or owner-scale change. The next
actual rebuild also honors a pending refresh from a CCD handoff or a failed
inertia calculation. Mass and pivot setters retain their own updates. All 1,760
shape publications remained, with zero mass refreshes on these impacts.

For a root transform with identity rotation and unit scale,
[planar capture](../../src/Gravitas/Colliders/Geometry/ColliderScalePolicy.cs)
uses the exact translation, including mixed height. Other transforms keep the
hierarchy checks. The 5,794 snapshot captures per impact took 1.42 / 1.56 ms on
HEAD and 0.47 / 0.42 ms with both changes. Nested probes include timer overhead
and overlap the stages above.

**Safety.** A blanket skip failed two cases that passed on HEAD. After a scale
change during handoff, resumed motion kept the old pivot. After an
unrepresentable compound moment, the next move silently used stale inertia. Both
pass with the pending refresh. The separate
[206 fix](issue-tracker.md#grv-issue-206) now rejects an invalid compound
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active. With
[206](issue-tracker.md#grv-issue-206) fixed locally, isolate the first-use cost of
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
[linear sweep](../../src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Hits.cs)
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
[per-body replay test](../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.cs)
passed on HEAD and the candidate. Local logs, disposable probes, patch and
captures are in `artifacts/first-impact-6f527da2/`.

**Decision.** Keep
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.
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

**Change.** Allocate the [pair buffer](../../src/Gravitas/Colliders/State/ColliderPairState.cs)
on first use in pure 2D and 3D. The buffer and its wrapper total 192 B,
down from 504 B for two tables. Each direction has room for six entries.
The buffer preserves Swift slot order through collisions, removals,
duplicate adds and independent growth. The
[order tests](../../tests/Gravitas.Tests/Colliders/ColliderRuntimeStateTests.cs)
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
[exit callback cases](../../tests/Gravitas.Tests/Physics2D/Physics2DPairLifecycleHardeningTests.cs)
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.
Local pair registration fell from 511,488 to 251,136 B at 1,024 shots.
Preserve the 512-shot first-use and sustained comparisons separately.
Avoid tuning to the verifier's world creation schedule.
Fresh pair construction still accounts for 724,992 B (944 B per pair).
Separate the [pair](../../src/Gravitas/CollisionHandling/Pairs/2D/CollisionPair2D.cs)
from its [contact manifold](../../src/Gravitas/CollisionHandling/Contacts/2D/ContactManifold2D.cs)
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
allocation around new [pairs](../../src/Gravitas/CollisionHandling/Pairs/2D/CollisionPair2D.cs)
and their nested [manifolds](../../src/Gravitas/CollisionHandling/Contacts/2D/ContactManifold2D.cs).
At 1,024 shots, 768 new pairs cost 724,992 B. Of the 944 B per pair, 624 B
belonged to the manifold and 320 B to the pair itself, including 176 B of
inline warm-start storage. No new pairs were needed on frame 94.

Each planar [warm-start row](../../src/Gravitas/CollisionHandling/Contacts/2D/ContactWarmStartGroup2D.cs)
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

**Decision.** Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

**Change.** Keep the [frame-start paths](../../src/Gravitas/CollisionHandling/Continuous/Candidates/PlanarCcdFrameIndex.cs)
in their existing bounds and ID order. The first query divides the sorted
groups of up to 16 paths in half until each leaf holds one group. Store
each range before its children, with its combined bounds and the index
after its descendants. On a miss, jump to that index. On a hit, descend
in order. This removes mutable tree insertion and the second sort of
matching groups. Within each leaf, stop once minimum X exceeds the query
maximum. Keep touching paths and check both axes for every candidate.

The frame index reserves space during admission. The build depth is
bounded by 28 levels for 32-bit path counts. Queries walk iteratively.
[Same-frame changes](../site/guides/CONTINUOUS_COLLISION_DETECTION.md)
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

**Decision.** Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

**Follow-up.** Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
active. The proxy work fell without a reliable bound on full-tick latency.
The proxy admitted a [planar contact](issue-tracker.md#grv-issue-207)
that exact refinement then missed near the upper coordinate limit.

<a id="planar-relative-endpoint"></a>

#### 2026-12-25 · Planar relative motion at the coordinate limit

[207](issue-tracker.md#grv-issue-207) reproduced on `83c4d8bd`. The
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

[208](issue-tracker.md#grv-issue-208) reproduced on `3ac79877` with the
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
[maximum-distance miss](issue-tracker.md#grv-issue-209) was fixed separately.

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
Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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
[voxel hints](#arena-repeated-visits) proved only dynamic coverage.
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
Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059) active.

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
FixedMathSharp change. Keep [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

**[GRV-Issue-210](issue-tracker.md#grv-issue-210).** On `0cd1275f` with its
workflow pins, two quarter-radius movers deflected from separate obstacles and
passed through each other. Both registration orders produced a signed gap of
−1.76 instead of at least 0.50. Fourteen of 16 new cases failed on the
unmodified runtime. All passed after publication, including the
[3D](../../tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.TrajectoryPreparation.cs)
and
[2D](../../tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.TrajectoryPreparation.cs)
stationary kinematic, iteration cap and movement callback cases. The
[dimension control](../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.PiecewiseMovingPairs.cs)
allows the movers to cross in Both and requires a collision in Mixed.

**Admission cost.** Refreshing every fallback added 132,288 B on the first
512-shot planar impact in both pairs. In three spatial pairs, repeat impact took
10.04 → 10.68 ms. Keep the clipped trajectory and reuse the original bounds only
for an exact first stop inside them without spin, pivot offset, prior response
or handoff. Containment matters because an earlier movement callback can change
the cast after preparation. A reset can also replace the entire trajectory. Only
service insertion marks the original path as indexed. Clearing, replacing or
appending segments removes that proof. See [211](issue-tracker.md#grv-issue-211)
for unobstructed callback motion. Publish redirected motion through the existing
dirty index, including both planar and Mixed views. Preserve continuation and
iteration limits.

**Single obstacle.** On CPU 4 a disposable host reset one mover per step,
applied the impulse and ran `Simulate` and `LateSimulate` with the
[210 setup](issue-tracker.md#grv-issue-210) and a maximum speed of 16 in both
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

**[GRV-Issue-211](issue-tracker.md#grv-issue-211).** On `2f13e0c9` with its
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
[callback cases](../../tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.MovementCallbacks.cs)
cover both registration orders, an earlier step, kinematic moves, consumed and
pending paths, stopped receivers, nested notifications and failed callbacks. Two
additional local controls applied sleep or an axis lock in a second callback.
Both suppressed the old path while preserving unrelated edits in the spatial,
planar and Mixed views. Keep
[ground callbacks during preparation](issue-tracker.md#grv-issue-212) separate.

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

**[GRV-Issue-212](issue-tracker.md#grv-issue-212).** On `80fc857f` with its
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
[058](benchmark-signal-hardening-backlog.md#grv-benchmark-058). All short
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
[frame-start candidate list](../site/guides/CONTINUOUS_COLLISION_DETECTION.md)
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
[island key](../site/guides/COLLISION_RESPONSE.md#response-islands). Keep the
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
[055](benchmark-signal-hardening-backlog.md#grv-benchmark-055). Revisit the
larger volley if a host needs this burst size.

**2026-12-28 update.** The [horde combat goal](#horde-combat-and-scale-targets)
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

<a id="discrete-orbits"></a>

#### 2026-12-27 · Discrete orbits and isolated bodies

**Question.** How much of
[055](benchmark-signal-hardening-backlog.md#grv-benchmark-055) comes from
rotating an offset body? At 1,024 bodies the spatial broad phase spent millions
of cycles even when nothing moved.

**Reproduction.** Archive Gravitas `4dc7b443` and its four workflow pins. Build
Release with `UseLocalLsfStack=true` on Windows x64 (.NET 10, i7-9700K) and set
`DOTNET_TieredCompilation=0`. The original 055 driver gave 28.16 and 29.61 ms
for 1,024 spatial bodies with an offset mass center in discrete mode. Other CPU
work overlapped the initial investigation. Use the separate alternating
comparisons below to judge the change.

Use the 055 grid, pitch, radius and 32 Hz setup for four discrete cases. Keep
sleep disabled. Leave the first group stationary and spin the other three at 1
rad/s.

| Case           | Body origin relative to grid point | Local mass center | Local sphere or circle center |
| -------------- | ---------------------------------- | ----------------- | ----------------------------- |
| Still          | 0                                  | 0                 | 0                             |
| Centered spin  | 0                                  | 0                 | 0                             |
| Offset mass    | 0                                  | +X                | 0                             |
| Shifted origin | +X                                 | 0 (explicit)      | −X                            |

The last two rows describe the same orbit. Explicitly set the shifted body's
local mass center to zero after initialization. Otherwise it follows the
collider. Discard the preliminary shifted control that inherited that default.
Comparing every center for 65 steps and 1,024 bodies, those two layouts agreed
exactly in 2D and within two raw units per component in 3D. Each layout matched
HEAD byte for byte in both dimensions.

**Attribution on HEAD.** In a disposable build, record thread cycles around each
stage and nested times and counts for pose and partition work. These are medians
over 48 measured steps, in millions of cycles. The preparation column includes
trajectory construction and indexing before the separate tree sort. The
distribution columns cover the entire active list, even for isolated bodies.

| 1,024 spatial  | Prepare | Body updates | Refresh partitions | Sort voxels | Visit sorted voxels |
| -------------- | ------: | -----------: | -----------------: | ----------: | ------------------: |
| Still          |    2.76 |         1.59 |               1.08 |       21.03 |                4.89 |
| Centered spin  |    3.76 |         7.47 |               1.38 |       22.57 |                5.11 |
| Offset mass    |   13.01 |        19.61 |              17.54 |       19.79 |                5.80 |
| Shifted origin |   10.93 |        18.89 |              24.74 |       19.36 |                5.85 |

All four sorted 27,648 active voxels. None could emit a pair. Both orbit layouts
refreshed partition coverage for 1,024 bodies per step. Only the offset mass
case paid for exact pivot recovery twice per body, once during preparation and
again during movement. The shifted origin instead paid more to rebuild its
offset shape. Planar sorting cost 1.91 million cycles for 4,096 active voxels in
either orbit.

**Change.** Preserve active membership, ordering, version advancement and
scratch space for future contacts. The spatial service sorts only voxels
containing a dynamic and a potential partner. It still checks awake state during
traversal. The planar service skips sorting only when the entire pass has no
possible pairs. A contact callback can introduce a partner to a later voxel. See
[pair distribution](../site/guides/COLLISION_BROAD_PHASE.md#active-partitions-and-pair-distribution).

**Matched comparison.** Use the same uninstrumented Gravitas binaries for the
orbit and gameplay runs. Alternate fresh processes on logical CPU 4, reversing
build and case order. Measure `Simulate` and `LateSimulate` together after one
initial step and 16 warmups. Each cell below is the median across six processes
of the 25th sorted time in 48 steps, in ms. Builds and tests had finished.
Background desktop work still varied. Compare physics thread cycles alongside
elapsed times. Retain all runs.

| Discrete       |  256 planar | 256 spatial | 1,024 planar | 1,024 spatial |
| -------------- | ----------: | ----------: | -----------: | ------------: |
| Still          | 0.40 → 0.16 | 1.30 → 0.21 |  2.65 → 1.03 |   9.00 → 1.49 |
| Centered spin  | 0.41 → 0.17 | 1.69 → 0.68 |  2.76 → 1.07 |  11.19 → 3.66 |
| Offset mass    | 0.89 → 0.78 | 4.66 → 3.43 |  4.71 → 4.36 | 22.82 → 14.80 |
| Shifted origin | 1.28 → 1.20 | 5.11 → 3.92 |  6.39 → 6.21 | 24.76 → 16.43 |

Spatial elapsed time and cycles fell in every pair for every row. At 1,024
bodies the offset mass case took 79.26 → 51.56 million cycles and the shifted
origin 85.18 → 57.20 million. Both still exceeded the 10 ms physics budget on
all 288 steps each. The 31.25 ms full-tick miss counts were 43 → 0 and 43 → 4
respectively. The first HEAD process accounted for many stalls. Treat the counts
as run observations. At 1,024 planar bodies the shifted origin split three pairs
each way on time. Its cycles fell in five of six pairs.

At 1,024 planar bodies the 10 ms miss counts rose from zero to three for the
offset mass and from two to nine for the shifted origin in 288 steps each.
Candidate process two had a 37.42 ms offset step (20.86 million cycles) and a
37.63 ms shifted step (27.45 million cycles). Both exceeded 31.25 ms. These runs
do not establish a latency guarantee.

**Other workloads.** Run four alternating pairs per case at 1,024. With a single
stationary trigger of radius one at +X near the first body, discrete offset mass
took 23.79 → 15.61 ms in 3D and 6.52 → 6.08 ms in 2D. A possible pair keeps the
full planar traversal. With no trigger and continuous collision on one source
per 4 × 4 patch, spatial offset mass took 27.03 → 18.18 ms. Enabling every
source gave 41.43 → 33.13 ms and 28.53 → 20.31 ms for the shifted origin. The
search radius difference remains with
[053](benchmark-signal-hardening-backlog.md#grv-benchmark-053).

**Allocations.** Offset motion and centered spin allocated zero measured bytes
per step for both builds without the trigger. The trigger added 608 B on
measured step 34 in 2D and 2,736 B on step 17 in 3D in every pair, unchanged
from HEAD. Check first dynamic membership in existing static partitions
alongside GRV-Benchmark-036 if these one-time costs matter.

The candidate's 256 stationary spatial bodies reported 3,048 and 3,184 B on two
of 288 steps, both in reverse case order. With `DOTNET_gcConcurrent=0`, matching
the test suite's blocking collection policy, two more reverse-order pairs
reported zero throughout. Twelve isolated repetitions of that case also gave
zero on all 576 steps per build. The two original readings remain unexplained.

**Gameplay controls.** Four unpinned stock pairs gave the following medians for
summed physics time. Eight more pairs starting in reverse order measured thread
cycles around physics on CPU 4.

| Command                         |        Stock ms | Pinned million cycles | Pairs with lower cycles |
| ------------------------------- | --------------: | --------------------: | ----------------------: |
| `melee-3d 256 shared sync`      | 218.70 → 223.11 |       753.66 → 742.81 |                     4/8 |
| `volley-3d 512 sync continuous` | 252.78 → 259.77 |       896.00 → 901.71 |                     3/8 |
| `volley-2d 512 sync continuous` |   50.40 → 52.20 |       173.08 → 173.44 |                     3/8 |

All four stock spatial volleys took longer. Pinned impact cycles split four each
way. Work and traces matched. Spatial allocation fell by 56 B on melee frame 9
and 2,072 B on volley frame 27. Other frame allocations matched.

**Isolate distribution.** In a disposable binary switch only
`CheckAndDistributeCollisions` between HEAD and the candidate. Run two processes
per control on CPU 4 with opposite starting orders. Discard two warmup runs per
process, then alternate in balanced blocks for 16 pairs total. Sum thread cycles
over sampled frames for the pass and for the whole physics step. All traces
matched.

| Control        | Distribution, million cycles | Pairs with lower pass cost | Physics, million cycles |
| -------------- | ---------------------------: | -------------------------: | ----------------------: |
| Spatial melee  |              293.40 → 293.65 |                       9/16 |         732.45 → 735.08 |
| Spatial volley |              210.77 → 210.92 |                       7/16 |         884.49 → 885.46 |
| Planar volley  |                12.39 → 12.48 |                       7/16 |         179.11 → 179.14 |

The distribution medians rose by less than 1% and the direction varied between
pairs. The larger stock volley slowdown did not repeat reliably in the isolated
comparison. Budget these controls separately from the savings for separated
bodies.

**Decision.** Keep the distribution change. Keep 055 open for the remaining
off-center cost. Next measure reuse of the exact endpoint prepared for the
current frame, with a fallback when a callback or handoff changes the motion.
Check pivot, projected travel, angular velocity, pose and step duration. Compare
both layouts and establish their prevalence in host traces before extrapolating
to a game. FixedMathSharp's FMS-Issue-048 records a separate negative-limit
anchor failure found during this investigation. No math or dependency change is
needed for this optimization.

**Verification.** The 24 focused tests passed on both builds. Deliberately
dropping single-dynamic spatial voxels with a static or kinematic partner lost
two contacts. Applying the spatial rule to the planar pass missed the partner
activated by the first callback. Both new tests caught these errors in a
disposable build.

On Windows and Linux x64, Release passed 10,224 tests per OS and ReleaseLean
passed 10,085 with full reported line, branch and method coverage. All 14 replay
fixtures matched across the four lanes. ARM64 was not run. Formatting, DocFX and
562 rendered pages passed. Local captures are under `artifacts/spin-4dc7b443/`.
Driver and timing changes stay outside the source tree.

<a id="prepared-orbits"></a>

#### 2026-12-27 · Reusing prepared motion for off-center bodies

**Cost.** [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055) paid
twice to recover the body origin from its moving mass center. Even discrete
bodies prepare trajectories so continuous sources can test them. Movement
repeated the same calculation.

Repeat the [discrete orbit comparison](#discrete-orbits) on `21a07f0a` with its
four CI pins. The two initial spatial offset-mass runs at 1,024 bodies took
16.54 and 14.19 ms per physics step. Instrumenting HEAD and the first version of
reuse showed 2,048 → 1,024 calls to `ResolveMotionPosition` on each of 48
offset-mass steps per dimension. Median inclusive time fell from 4.74 to 2.35 ms
in 3D and 1.18 to 0.59 ms in 2D. The shifted-origin control kept 2,048 calls to
the cheap zero-pivot path, under 0.05 ms combined.

**Change.** Each body seeds its existing orbit sample with the prepared
endpoint. [Movement](../site/guides/CONTINUOUS_COLLISION_DETECTION.md) checks
the live pose, pivot and projected displacement, plus angular velocity and step
duration in 3D or the signed angular delta in 2D. Sampling another fraction of
the same orbit keeps the original endpoint eligible. A sample with a different
pivot or spatial step duration, a handoff or a path reset clears eligibility. No
change to the solver, sweep admission, replay format or host settings.

**Why retain the endpoint?** The first version cleared eligibility on any new
sample. With 1,024 spatial bodies, movement then reused 1,024 endpoints in
discrete mode, 776 with one continuous source per 4 × 4 patch and only one with
all sources continuous. The first timing series gave 13.42 → 10.96, 15.47 →
13.69 and 28.07 → 28.13 ms respectively. The shifted-origin discrete control
rose 14.60 → 14.76 ms, then split four pairs each way on a reverse repeat. A
competing job overlapped a trigger control. Keep that exploratory series
separate.

Retaining the endpoint across samples of the same orbit allowed all 1,024 bodies
to reuse it in each mode. In the all-continuous probe, total position
calculations per step fell from 5,119 to 4,096 spatial and from 6,142 to 5,119
planar. Intermediate queries still compute the requested positions.

**Comparison.** Windows x64, i7-9700K, .NET 10 Release, tiering off. Gravitas
DLL SHA-256 prefixes `B81E7B129397` → `E33F22BA6E04`. Alternate fresh processes
on logical CPU 4 and reverse case order. Use the same 32 Hz scenarios, 17 warmup
steps and 48 measured steps. Each cell gives the median of six process results
in ms for `Simulate` plus `LateSimulate` (25th sorted step per process).

| Discrete       |    256 planar |   256 spatial |  1,024 planar | 1,024 spatial |
| -------------- | ------------: | ------------: | ------------: | ------------: |
| Still          | 0.154 → 0.157 | 0.196 → 0.190 | 0.746 → 0.727 |   1.15 → 1.12 |
| Centered spin  | 0.169 → 0.169 | 0.629 → 0.604 | 0.807 → 0.763 |   2.87 → 2.86 |
| Offset mass    | 0.732 → 0.588 |   2.90 → 2.21 |   3.30 → 2.73 | 13.49 → 11.02 |
| Shifted origin |   1.10 → 1.09 |   3.20 → 3.16 |   5.04 → 4.97 | 14.64 → 14.66 |

The offset-mass cases took less time and fewer thread cycles in all six pairs at
both scales in both dimensions. For 1,024 spatial bodies, the six process
results ranged from 13.33 to 14.25 ms on HEAD and 10.90 to 11.09 ms with reuse.
Median thread cycles fell from 48.39 to 39.47 million. The shifted-origin
control has a zero pivot. Its cycles split three pairs each way. Both spatial
orbits exceeded 10 ms on all 288 steps each per build. Neither exceeded 31.25
ms. The 256-body planar stationary control rose by about 3 µs, with five of six
pairs slower.

**Other workloads.** Four pairs per row on the same CPU. Use a single static
trigger of radius one at +X near the first body in the first row. The other rows
have no trigger.

| 1,024 bodies                               |        Planar |       Spatial |
| ------------------------------------------ | ------------: | ------------: |
| Discrete offset mass with a static trigger |   4.65 → 4.06 | 13.36 → 10.94 |
| Offset mass, 1 in 16 continuous            |   4.52 → 3.86 | 15.28 → 12.85 |
| Offset mass, all continuous                | 13.29 → 12.68 | 28.13 → 25.49 |
| Shifted origin, all continuous             |   6.83 → 6.85 | 17.42 → 17.41 |

All four spatial pairs improved on both time and cycles for each offset-mass
case. With continuous collision on every spatial source, the 31.25 ms miss count
fell from nine to zero across 192 steps. Treat that as a run observation, not a
bound. The planar trigger and fully continuous offset-mass cases each improved
in three of four pairs.

**Memory.** Warm steps in both orbit layouts without a trigger reported 0 B per
step on the calling thread. With the trigger, both builds reported 608 B once in
2D and 2,736 B once in 3D per process. Placing a flag inside the sample tuple
initially added 8 B per body. Keeping it on the body and updating both fields
together retained the HEAD object sizes in a Windows x64 allocation probe (1,088
B planar and 1,856 B spatial, excluding referenced objects).

The stationary and centered-spin controls had five isolated nonzero allocation
readings on HEAD and six with reuse, up to 5,328 B. Repeating just those
controls with build order reversed gave zero across 2,304 steps per build. Their
cause remains unresolved. The small planar stationary increase narrowed to 0.5
µs. At 1,024 spatial bodies all six stationary repeats ran slower (1.110 → 1.138
ms), reversing the direction of the main comparison. No consistent benefit is
claimed for centered bodies.

**Gameplay controls.** Four alternating unpinned pairs matched frame work,
allocations and traces. Median summed physics time was 187.04 → 187.53 ms for
`melee-3d 256 shared sync`, 220.36 → 219.24 ms for
`volley-3d 512 sync continuous` and 44.48 → 44.39 ms for
`volley-2d 512 sync continuous`. The differences were small and mixed. Neither
build missed 31.25 ms in those scenarios.

**Correctness.** All 65 steps of the two discrete orbit layouts at 1,024 bodies
in both dimensions matched HEAD byte for byte for collider centers (266,240
samples). Final replay hashes matched per case. Trusting any end-of-frame sample
failed all 14 original edit cases in a disposable build. Allowing two samples on
the edited orbit to re-enable the original endpoint failed both pivot tests and
the spatial step-duration case. The tests compare movement after each edit to
preparation with the edit already applied. All 61 focused cases passed against
the HEAD DLL. Windows and Linux x64 each passed 10,239 Release and 10,100
ReleaseLean tests with full reported line, branch and method coverage. All 14
native replay fixtures matched across those four lanes. ARM64 was not run.
Formatting, DocFX and 562 rendered pages passed. Local evidence is under
`artifacts/pivot-21a07f0a/` and `artifacts/pivot-21a07f0a-retained/`.
Instrumentation stays outside the source tree.

**Decision.** Keep the reuse check and leave 055 open. The two equivalent orbits
still miss the spatial physics budget. Next compare collider pose publication
against voxel refresh at 1,024. Preserve shape versions, callback order and the
shifted-origin control. Check the prevalence of each layout in host traces
before making a capacity claim.

<a id="orbit-publication"></a>

#### 2026-12-27 · Collider pose publication and voxel refresh

**Question.** [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055)
still missed the 10 ms physics budget after [motion reuse](#prepared-orbits).
Why did shifting the origin cost more when the sphere followed the same path?

**Reproduction.** Repeat the [four discrete layouts](#discrete-orbits) with
`4a532d84` and its four CI pins on Windows x64 (i7-9700K, .NET 10 Release,
`UseLocalLsfStack=true`, `DOTNET_TieredCompilation=0`). The two initial HEAD
runs at 1,024 spatial bodies gave 10.95 and 11.51 ms for offset mass, 14.58 and
14.86 ms for the shifted origin. Gravitas DLL SHA-256 prefixes `0DA9A64F80B2` →
`B24DCEF00FDC`.

**Profile.** Both spatial layouts captured three snapshots per body per tick.
Only one published a new shape. The shifted origin transformed its nonzero
offset each time. Preparing CCD, publishing rotation and checking the final pose
all needed to observe the same shape inputs.

In two opposite-order instrumented runs at 1,024, the shifted-origin snapshot
captures took 5.97–5.99 → 2.25–2.27 ms per step. Only 1,024 of 3,072 captures
still transformed the offset. The 1,024 full mass refreshes per layout
(1.89–1.92 ms) fell to zero. Rotation still transported the local tensor to
world space.

Spatial partition refresh took 4.28–4.39 → 4.18–4.25 ms across both layouts. On
the new build the median step traced 49,152 voxels and kept 27,648. Tracing took
1.43–1.48 ms, filtering 0.53 ms, departures 0.26–0.27 ms and publishing
memberships 1.72–1.74 ms. These timings include probe overhead and overlap the
full step.

**Change.** The
[3D collider](../site/guides/COLLISION_BROAD_PHASE.md#update-coverage) reuses
the center only when the requested body pose and published center match the full
committed snapshot. Scale validation still runs. A bodyless host matrix can
round differently from a body rotation. Planar snapshots do not store the
original pose origin needed for this comparison.

Rotation alone now updates the world inertia before grounding callbacks without
rebuilding local mass properties. Pending geometry and scale edits still require
the full refresh. Planar yaw has scalar inertia.

The spatial service filters traced voxels in place through a span of its
existing scratch list. It still checks each cell edge, removes departures in
order and repairs surviving memberships. A trial caching the previous grid
identity in Gravitas duplicated GridForge validation and split two pairs each
way for the shifted origin. Keep validation in GridForge.

**Paired physics steps.** Alternate fresh processes on logical CPU 4 and reverse
case order. Measure `Simulate` plus `LateSimulate` at 32 Hz after 17 warmup
steps. Each discrete cell gives the median of six process results in ms (25th
sorted time in 48 steps).

| Discrete       |    256 planar |   256 spatial |  1,024 planar | 1,024 spatial |
| -------------- | ------------: | ------------: | ------------: | ------------: |
| Still          | 0.157 → 0.156 | 0.193 → 0.192 | 0.719 → 0.729 |   1.13 → 1.13 |
| Centered spin  | 0.170 → 0.170 | 0.613 → 0.522 | 0.789 → 0.779 |   2.85 → 2.48 |
| Offset mass    | 0.587 → 0.579 |   2.21 → 1.91 |   2.77 → 3.21 |  10.90 → 9.52 |
| Shifted origin |   1.10 → 1.10 |   3.27 → 1.94 |   5.00 → 4.98 |  14.87 → 9.40 |

At 1,024 spatial bodies both orbit layouts improved in all six pairs on elapsed
time and thread cycles. Median cycles fell from 39.15 to 34.05 million for
offset mass and 53.25 to 33.67 million for the shifted origin. Process results
for the new code ranged from 9.47 to 9.81 ms and 9.21 to 9.65 ms respectively.

Both medians now fit the 10 ms physics budget. The individual steps still missed
it 53 and 24 times respectively out of 288, down from 288 each. The 95th
percentiles (274th of 288) were 10.95 and 10.27 ms. Neither spatial orbit
exceeded 31.25 ms on the new build at 1,024. These counts describe the measured
steps only.

**Collision controls.** Run four pairs at 1,024 with a single static trigger of
radius one at +X near the first body, then vary continuous participation without
the trigger. Use the same timing method.

| 1,024 bodies                               |        Planar |       Spatial |
| ------------------------------------------ | ------------: | ------------: |
| Discrete offset mass with a static trigger |   4.18 → 4.10 |  10.87 → 9.44 |
| Offset mass, 1 in 16 continuous            |   3.85 → 3.95 | 12.70 → 11.42 |
| Offset mass, all continuous                | 12.71 → 12.76 | 25.40 → 24.00 |
| Shifted origin, all continuous             |   6.96 → 6.85 | 17.59 → 10.11 |

All four spatial pairs improved on time and cycles for each row. With continuous
collision on every source, one new offset-mass step exceeded 31.25 ms. The
shifted-origin case still exceeded 10 ms on 127 of 192 steps.

**Isolating voxel refresh.** Six more spatial pairs compared the same pose and
inertia changes with list indexing versus the span. The shifted origin fell from
9.45 to 9.32 ms with all six pairs improving. Offset mass fell from 9.58 to 9.47
ms in aggregate, with four pairs improving. Its 10 ms miss count rose from 30 to
48 out of 288, with 36 misses in two processes. The shifted origin fell from 39
to 16. Treat the span as a small median saving. Individual slow steps still need
investigation.

**Planar controls.** At 1,024 the discrete offset-mass comparison split three
pairs each way despite the higher median. With one source in 16 continuous, all
four pairs ran slower. Exclude two partial control retries that overlapped
Trailblazer work. The main comparisons finished before the overlap.

Eight quiet pairs starting with the new build gave 2.84 → 2.80 ms discrete (four
faster) and 3.86 → 3.89 ms with one source in 16 continuous (one faster).
Running the latter alone in 16 further quiet pairs gave 3.71 → 3.72 ms, eight
faster on elapsed time and six on cycles. Neither instrumented build entered
spatial shape, mass or partition work in that case. The mixed readings do not
establish a planar performance change.

**Gameplay controls.** Four unpinned pairs matched frame work, traces and
allocations. Median summed physics time was 185.68 → 185.90 ms for
`melee-3d 256 shared sync`, 219.57 → 215.20 ms for
`volley-3d 512 sync continuous` and 43.74 → 44.20 ms for
`volley-2d 512 sync continuous`. No scenario step exceeded 31.25 ms. These
changes are small compared with the isolated rotating workload.

**Allocations.** Both orbit layouts measured 0 B per warm step on the calling
thread without the trigger. With it, both builds reported 608 B once per planar
run and 2,736 B once per spatial run. The stationary and centered-spin controls
had three isolated nonzero readings on HEAD and four on the new build, up to
6,952 B. Their cause remains unresolved.

**Verification.** All 107 focused tests passed on HEAD and the candidate. In a
disposable build, reusing a bodyless center during body initialization missed by
three raw units. Postponing inertia publication exposed the previous tensor to a
grounding callback. Dropping deferred mass refresh left a scaled mass center at
one unit instead of two. Each failed its own test.

All 266,240 recorded collider centers matched HEAD byte for byte (65 steps,
1,024 bodies, two orbit layouts, two dimensions). Final replay hashes matched
per case. Windows and Linux x64 each passed 10,242 Release and 10,103
ReleaseLean tests with full reported line, branch and method coverage. All 14
native replay fixtures matched across those four lanes. ARM64 was not run.
Formatting, DocFX and 562 rendered pages passed. See local
`artifacts/pose-4a532d84/`. The drivers and instrumentation are disposable.

**Decision.** Keep the changes. Leave 055 open for the remaining 10 ms misses.
Test whether GridForge can trim rectangular voxel ranges before materializing
candidates. Require identical ordered coverage, edge inclusion and survivor
repair across grid boundaries. Retain the alternate layout and melee controls.
Check host prevalence before using these orbits to estimate game capacity.

<a id="rectangular-coverage"></a>

#### 2026-12-27 · Rectangular voxel tracing

**Question.** After [orbit publication](#orbit-publication), a spatial step
traced 49,152 voxels and retained 27,648. Can
[055](benchmark-signal-hardening-backlog.md#grv-benchmark-055) spend less time
finding and reading those rows while preserving every caller’s coverage?

**Baseline.** On Gravitas `aa9d8c4c` with all four CI pins, the two initial runs
at 1,024 spatial bodies measured 9.41 and 9.40 ms for offset mass, 9.92 and
10.01 ms for the shifted origin. Repeat the [discrete layouts](#discrete-orbits)
on Windows x64 (i7-9700K, .NET 10 Release, `UseLocalLsfStack=true`,
`DOTNET_TieredCompilation=0`). For the paired comparison keep Gravitas and the
driver binaries fixed. Swap only GridForge `83f0a24` → local edits (DLL SHA-256
prefixes `9A5245C1D146` → `859AD5D0CEDC`).

**Isolation.** GridForge snapped rectangular bounds outward in world
coordinates, clipped them and converted them back to indices. Count whole cell
intervals inward from each aligned grid end instead. Preserve the snap, order
and clip sequence, even outside the grid. For dense grids keep the same X, Y, Z
order in a flat array and append contiguous Z rows to ordinary result lists.
Overlapping ranges still check duplicates and derived lists still receive
per-item calls. Sparse storage keeps its own enumeration order. No public API,
Gravitas filtering or partition policy changed.

A disposable driver placed 1,024 spheres of radius ½ on the same grid, offset
half a unit in X and Z from their starting positions. Each
`GridTracer.Resident.GetCoveredVoxelsInto` call used half-unit padding and
returned 48 voxels. Four alternating trials per build measured 1.038 ms per
batch on HEAD, 0.692 ms with direct dense indexing, 0.611 ms with direct range
projection too and 0.284 ms with row copies. These trials compare
implementations. They exclude physics and filtering.

Six alternating pairs on the final code measured 986 → 269 µs per batch, 3.55 →
0.97 million thread cycles and zero warm bytes. Take the median of the 81st
sorted time in 160 samples per process after 16 warmups. The slowest baseline
process reached 1,918 µs. The other five took 940–1,055 µs and all six candidate
processes took 263–282 µs. See GridForge `GF-Benchmark-019` for the small, tiled
and large-domain controls.

**Full steps.** Alternate fresh processes on logical CPU 4, reversing case
order. Time `Simulate` plus `LateSimulate` at 32 Hz after 17 warmups. Each cell
is the median across six pairs in ms (25th sorted step of 48 per run).

| Discrete       |    256 planar |   256 spatial |  1,024 planar | 1,024 spatial |
| -------------- | ------------: | ------------: | ------------: | ------------: |
| Still          | 0.156 → 0.156 | 0.191 → 0.190 | 0.725 → 0.717 |   1.10 → 1.13 |
| Centered spin  | 0.170 → 0.169 | 0.519 → 0.520 | 0.769 → 0.767 |   2.49 → 2.48 |
| Offset mass    | 0.586 → 0.544 |   1.84 → 1.63 |   2.74 → 2.57 |   9.51 → 8.70 |
| Shifted origin |   1.09 → 1.05 |   1.82 → 1.72 |   4.98 → 4.77 |   9.30 → 8.52 |

At 1,024 spatial bodies both orbits improved in all six pairs on elapsed time
and thread cycles. Offset mass took 34.17 → 31.14 million cycles, shifted origin
33.37 → 30.63 million. New process medians ranged from 8.65 to 8.78 ms and 8.40
to 8.65 ms respectively. Neither orbit reported warm calling-thread allocations
at this size.

| 1,024 spatial  |     p95 (ms) | Over 10 ms out of 288 | Over 31.25 ms |
| -------------- | -----------: | --------------------: | ------------: |
| Offset mass    | 10.46 → 9.27 |                66 → 8 |         0 → 0 |
| Shifted origin | 10.10 → 9.49 |                17 → 8 |         0 → 0 |

The 95th percentile is the 274th sorted step. The 10 ms target is the physics
share of a 31.25 ms step. These are separated bodies on one host.

**Control repeat.** Stationary spatial bodies at 1,024 slowed in five of six
pairs (1.104 → 1.126 ms). Eight more pairs starting with the candidate gave
1.114 → 1.100 ms, six faster. Treat that difference as inconclusive. Stationary
and centered-spin cases had five isolated nonzero allocation readings per build
in the main comparison. One 256-body spatial shifted step also reported 6,136 B
on the candidate. The repeat covered stationary and shifted layouts at both
sizes with zero measured bytes. The shifted layout improved at both sizes in all
eight pairs. The isolated readings remain unexplained.

**Other workloads.** Four alternating pairs per case at 1,024 bodies, in ms. One
in 16 means one continuous source per 4 × 4 patch.

| 1,024 bodies                               |        Planar |       Spatial |
| ------------------------------------------ | ------------: | ------------: |
| Discrete offset mass with a static trigger |   4.16 → 3.77 |   9.60 → 8.72 |
| Offset mass, 1 in 16 continuous            |   3.87 → 3.74 | 11.49 → 10.63 |
| Offset mass, all continuous                | 12.75 → 12.60 | 23.93 → 23.42 |
| Shifted origin, all continuous             |   6.87 → 6.61 |  10.09 → 9.36 |

All four spatial pairs improved in each case. The shifted continuous layout
missed 10 ms on 131 → 21 of 192 steps. Even partial continuous participation
still missed on every spatial offset-mass step. Keep rotational candidate
admission in [053](benchmark-signal-hardening-backlog.md#grv-benchmark-053).
With a trigger, both builds allocated 608 B once per planar run and 2,736 B once
per spatial run. The continuous comparisons allocated 0 B on the calling thread.

**Earlier trimming trial.** Only for the single rectangular grid with unit
edges, replace half-unit padding in the spatial partition call with
`Fixed64.MinIncrement`. An exact grid-center boundary then still reaches the
adjacent center. On this lattice the outward snap gives the same 27,648 cells as
the original inclusive full-edge filter. Keep the filter in the trial. Both
layouts matched retained order for all 65 recorded steps and matched the final
replay hashes.

Against the optimized build, four additional pairs gave 8.72 → 8.43 ms for
offset mass (four improved) and 8.68 → 8.21 ms for the shifted origin (three
improved). The shortcut would drop valid cells on other grids. For example, with
half-unit spacing in X and unit spacing in Y and Z, a face at X = ¼ must still
reach X = 1 under the original padding and full-edge filter. One raw increment
reaches only X = ½. Keep the trial out of production.

**Gameplay controls.** In four unpinned pairs, traces, per-frame work and
allocation counts matched. Median summed physics time fell in all three
scenarios. No scenario step exceeded 31.25 ms.

| Command                         | Sum of physics steps (ms) | Faster pairs |
| ------------------------------- | ------------------------: | -----------: |
| `melee-3d 256 shared sync`      |           183.41 → 177.98 |          4/4 |
| `volley-3d 512 sync continuous` |           216.17 → 206.43 |          4/4 |
| `volley-2d 512 sync continuous` |             44.21 → 42.21 |          3/4 |

The first spatial impact (step 30) split two pairs each way, with a median of
7.27 → 7.41 ms. Across both launches and the four flight steps, summed physics
time fell from 30.24 to 27.98 ms, improving in all four pairs. Melee still had
one physics step per run above 10 ms on each build.

**Verification.** Recorded 65 steps across 1,024 bodies in both dimensions and
both orbit layouts. All 266,240 center samples matched HEAD byte for byte.
Replaying each spatial sphere’s bounds produced identical ordered
`WorldVoxelIndex` values and filter decisions across 6,389,760 visits. Full
replay hashes agreed per workload.

Review found two failures in trial builds. Removing a dense grid from a
diagnostic visitor or replacing it inside a custom list’s first `Add` allowed
three callbacks instead of one. Dense traversal now stops when the backing array
changes, including across a suspended iterator.

Both libraries passed Release and ReleaseLean with full reported line, branch
and method coverage on Windows and Linux x64. Each OS passed 10,242 and 10,103
Gravitas tests respectively and 1,705 GridForge tests in each profile. All 14
Gravitas replay fixtures agreed across the four lanes. GridForge NativeAOT
replay passed in both profiles. The standard publishes emitted MemoryPack
warnings only. ARM64 was not run. Local captures are under
`artifacts/rect-aa9d8c4c/`, with final validation under `accepted/`. Drivers are
disposable.

**Decision.** Keep the GridForge change. Before adding a filtered tracing API,
split the [previously measured](#orbit-publication) 1.72–1.74 ms spent
publishing memberships between survivors and new arrivals. Include the remaining
10 ms misses, both orbits and melee. Preserve repairs for missing payloads, IDs
and awake bits. Revisit earlier trimming only with per-grid coverage rules that
also preserve anisotropic cells, sparse holes, mixed metrics and grid
boundaries. Keep 055 open. Update the Gravitas CI pin after the upstream commit
lands.

<a id="membership-publication"></a>

#### Spatial membership publication (2026-12-27)

**Question.** [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055)
revisited every surviving voxel even after [faster tracing](#rectangular-coverage).
How much does it cost to confirm an already published membership?

**Baseline.** Start from `3b11cd75`, GridForge `0f9b614d`, FixedMathSharp
`520905f9`, SwiftCollections `1ea7caf5` and Chronicler `66e67060`.
Build from isolated archives with `UseLocalLsfStack=true` on Windows x64,
SDK 10.0.405, Release. Exclude concurrent GridForge edits. Run the
[discrete orbit](#discrete-orbits) driver with tiering off, pinned to logical
CPU 4. Use `dotnet Gravitas.Benchmarks.dll` and repeat with `reverse`.
After 17 warm steps, measure 48 complete 32 Hz steps per layout, including
`LateSimulate`. The two initial HEAD runs gave 11.55–12.05 ms for offset mass
and 10.78–11.16 ms for shifted origin on the rectangular grid. Compare
interleaved processes within this session. Absolute times varied with other
work on the host.

**Attribution.** Instrument HEAD separately. Compare the old list with the
filtered trace before removing departures. Time each collider's publication
loop, separating equal lists from changed ones. The extra classification
pass is outside those timers. All 1,024 spheres kept their 27 memberships
on 47 of 48 measured rectangular steps. Median publication on unchanged
lists took 2.07 ms for offset mass and 2.02 ms for shifted origin. On
measured step 17 all 1,024 crossed together. There were 18,432 survivors,
9,216 arrivals and 9,216 departures. Departure processing took 2.53–2.61 ms
and publishing the whole new list took 4.25–4.41 ms. These probes include
instrumentation overhead.

The same analysis found 46,080 unchanged lists out of 49,152 refreshes
per layout on pointy hex grids, 46,368 on flat. Use unit radius and layer
height, bounds (−120,−4,−8) to (295,4,170) on pointy grids and swap X/Z
on flat grids. Keep the sphere lattice unchanged.

**Change.** Reuse the ordered comparison that already finds nested coverage.
Only an equal list with the same mobility and a matching published awake
state can skip the coordinate rewrite and per-voxel lookups. A tracked
role removal, payload release or direct awake edit invalidates that collider's
record. Equal totals alone are insufficient. Swapping two dynamic IDs
between partitions preserves both totals while losing the correct members.
The [regression](../../tests/Gravitas.Tests/Partitions/PartitionDeltaRefreshTests.cs)
also checks that repairing one ID preserves the other's sleep state.

Keep tracing, filtering, fallback-set preparation, broad-phase versioning
and projected circle bounds publication. A changed list still repairs
every current voxel. Planar and mixed partitions have their own storage
and ordering. Neither consumes this spatial record. It adds no checkpoint
fields, public API or host work. The spatial partition state remained
72 bytes on x64.

**Initial paired runs.** Alternate process order and reverse the order of
layouts in half the rectangular pairs. Report the median of process p50s
(upper middle step). Flag a pair if a competing build, test or benchmark
was detected at either process exit. This check cannot rule out all noise.
The four unflagged pairs out of six gave the following results. Every
pair used fewer thread cycles on both layouts.

| 1,024 bodies | Physics ms | Million cycles | Over 10 ms / 192 | Over 31.25 ms |
| --- | ---: | ---: | ---: | ---: |
| Offset mass | 11.08 → 8.93 | 34.77 → 28.18 | 149 → 34 | 0 → 0 |
| Shifted origin | 11.09 → 8.86 | 34.47 → 28.24 | 134 → 53 | 0 → 1 |

Including both flagged pairs gives 11.08 → 9.06 ms and 11.09 → 10.04 ms.
The candidate exceeded 31.25 ms twice and three times respectively in
those 288-step sets. No measured orbit step allocated on the calling thread.

| Other discrete controls, three pairs | Offset mass ms | Shifted origin ms |
| --- | ---: | ---: |
| Rectangular, 256 | 2.12 → 1.67 | 2.18 → 1.68 |
| Pointy, 1,024 | 10.30 → 8.41 | 10.63 → 8.08 |
| Flat, 1,024 | 9.86 → 8.33 | 10.75 → 8.47 |

**Gameplay controls.** Run the same [three commands](#rectangular-coverage)
in four unpinned pairs. Each run reproduced its trace, per-frame work and
allocation counts. Median summed physics times were 211.00 → 203.88 ms
for shared melee and 247.96 → 218.87 ms for the spatial volley. Melee
still missed 10 ms once per run. Its frame 17 increased in all four pairs,
13.22 → 14.45 ms. The planar volley gave 52.33 → 50.59 ms with one flagged
pair. Two of three centered controls were also flagged. Centered spin took
3.06 → 3.21 ms across all three.

A separate count of actual writes, excluding the eight warmup frames,
gave 332,880 skipped and 11,856 remaining memberships in melee. Frame 17
skipped 5,520, wrote 2,640 and invalidated a collider's saved state 192
times. The spatial volley skipped 616,704 and wrote 142,080. The first
impact skipped 6,144 and wrote 7,296.

**Repeat on 2026-12-28.** Add stationary and centered spin controls to the
same 1,024-body process. Four pairs finished without a detected competing
job. The fifth overlapped Trailblazer. Median time and thread cycles fell
for both off-center layouts in each of the four unflagged pairs.

| Layout | Physics ms | P95 ms | Million cycles | Over 10 ms / 192 |
| --- | ---: | ---: | ---: | ---: |
| Offset mass | 10.31 → 8.75 | 14.40 → 12.00 | 34.29 → 28.94 | 120 → 29 |
| Shifted origin | 10.32 → 8.54 | 14.34 → 9.97 | 34.42 → 28.07 | 124 → 9 |
| Stationary | 1.43 → 1.42 | 3.08 → 2.85 | 5.14 → 5.05 | 0 → 0 |
| Centered spin | 3.11 → 3.14 | 4.86 → 4.82 | 10.95 → 11.13 | 0 → 0 |

Centered spin split two pairs each way. No step in these pairs exceeded
31.25 ms. On the synchronized crossing, median time was 15.16 → 14.72 ms
for offset mass and 15.06 → 15.53 ms for shifted origin. That step still
cost about 50 million cycles on either build. The benefit concentrates
on unchanged coverage. Including the flagged pair gives 10.44 → 8.85 ms
and 10.12 → 8.58 ms for the two orbits.

A second HEAD probe timed individual publication calls on the crossing.
Classify each voxel against the previous list outside the timer. In two
opposite-order runs, the 18,432 survivors took 1.34–1.48 ms in total
and the 9,216 arrivals took 3.01–3.53 ms. The extra timestamps make
these totals unsuitable for addition to the earlier loop timings.

Repeat shared melee in six alternating pairs on logical CPU 4. Wrap
`Simulate` and `LateSimulate` with `QueryThreadCycleTime` in a disposable
benchmark build. Frame 17 measured 13.64 → 13.90 ms and 46.03 → 45.89
million cycles. Elapsed time improved twice, cycles four times. Summed
physics improved in five pairs, 220.93 → 209.82 ms, with identical traces,
work and allocations. The repeat did not establish a consistent increase
in CPU work at impact. Keep that frame as a control for the next pass.

**Verification.** Over 65 steps per 1,024-body spatial layout and grid,
compare HEAD and candidate centers, collider IDs, broad-phase versions,
active partition counts and ordered full voxel coordinates. Inspect each
actual payload, including its activation ID, role counts, sole occupant
and awake membership. All 8,520,144 memberships matched, as did the final
replay hashes. This verification used separate processes outside timing.

On Windows and Linux x64, Release passed 10,243 tests and ReleaseLean passed
10,104 on each platform. Both profiles reported full line, branch and
executable-method coverage. All 14 replay fixtures agreed across the four
lanes. ARM64 was outside the local run. Formatting, DocFX and rendered link
checks passed. The isolated baseline, timings and validation results are in
`artifacts/pub-3b11cd75/`. Instrumentation and drivers were disposable.

**Decision.** Keep the spatial change. It eliminates repeated work on stable
footprints without skipping repairs. Keep 055 open for the crossing burst.
Start by separating partition activation, role insertion and projected
membership accounting for arrivals. Preserve existing activation order
and rerun melee frame 17 alongside the orbit.

<a id="ordered-crossings"></a>

#### Synchronized spatial crossings (2026-12-28)

**Question.** On [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055),
how much do activation, dynamic insertion and projected membership accounting
cost when all 1,024 bodies cross together?

**Setup.** Start from `140fffc9` with the [same isolated dependencies,
driver, affinity and warmup](#membership-publication). Use Windows x64,
SDK 10.0.405, Release and tiering off. On rectangular grids the initial
two process orders gave 12.82–14.37 ms on measured step 17. No timed step
allocated. Alternate process order within each comparison and reverse
layout order every two pairs. Compare loaded runtime hashes and use the
same dependency binaries. Keep instrumented probes separate.

**Attribution.** Instrument HEAD separately in four processes. Sum elapsed
ticks within each of the eight crossings and take the median per operation.
Every crossing called `PartitionVoxel` 27,648 times. All 9,216 new dynamic
memberships rented and attached a payload. The other 18,432 revisited
survivors. Median times were 1.55 ms in rental including retirement,
0.40 ms attaching, 0.40 ms tracking and 0.30 ms updating empty eligibility.
Active slot assignment took 0.21 ms. Sorted role insertion, projected
membership increment and awake update each measured 0.15–0.16 ms, close to
the cost of the timestamp reads. These probes include timer overhead.
Use them to locate work, not to predict the savings. Keep first/last role
accounting intact and avoid the hash build and survivor visits instead.

**Alternatives.** Consuming matched identities from the scratch set left
only arrivals but still required another hash probe per new coordinate.
Three pairs of repeated translations gave 9.88 → 9.75 and 11.26 → 11.12 ms.
Keeping a single awake ID inline saved 5.31 MB during separated setup.
It added 19,008 scenario bytes in melee and 20,736 in the spatial volley,
and could delay set allocation until a second body first wakes in a voxel.
Drop both experiments.

**Change.** After the existing nested check fails, merge two strictly
increasing streams of full voxel identities when mobility is unchanged
and the new footprint fits in a 64-bit mask. A set bit identifies a
survivor in the new list. Retire departures in prior order, then visit
new coordinates in tracer order. Skip survivor writes only if the original
publication and awake state were valid before departures. Retain the set
for unordered or larger crossings, mobility changes and capacity warming.
The mask is local to the call. Activation, pooling, projected membership
counts and bounds updates keep their owners. Pure 2D and mixed pair
partitions are unchanged.

**Original orbit.** Compare the median time and cycles for measured step
17 across processes. The eight initial pairs and six repeat pairs are separate. A win
counts a lower result for the candidate.

| Run | Crossing ms | Wins | Million thread cycles | Wins |
| --- | ---: | ---: | ---: | ---: |
| Offset mass | 13.61 → 12.87 | 5/8 | 48.57 → 44.53 | 7/8 |
| Shifted origin | 13.02 → 12.21 | 7/8 | 46.79 → 42.86 | 7/8 |
| Offset mass repeat | 13.20 → 11.61 | 6/6 | 47.28 → 41.62 | 6/6 |
| Shifted origin repeat | 14.23 → 11.79 | 6/6 | 48.36 → 42.11 | 6/6 |

The 47 other steps showed no consistent benefit. Their median times
went 7.49 → 7.61 and 7.44 → 7.46 ms, then 7.46 → 7.40 and 7.40 → 7.36 ms.
Across all steps the initial 10 ms misses rose from 21 to 60 and 22 to
33 out of 384 per layout. On repeat they fell from 30 to 17 and 20 to 13
out of 288. The first set had two steps over 31.25 ms per build, both in
shifted origin. The repeat had one on HEAD. Keep the original timings,
including those outliers.

**Repeat the crossing at 32 Hz.** Run the same orbit for 33 steps.
Advance one step and then reverse angular velocity before every subsequent
step, outside timing. After 16 warm steps, measure 48. The instrumented
control confirmed 9,216 arrivals on every measured step. In six fresh
pairs the median of the 25th sorted steps fell from 13.40 to 12.04 ms
for offset mass and 13.40 to 11.66 ms for shifted origin. Thread cycles
fell from 48.02 to 43.25 million and 47.83 to 41.83 million. All pairs
improved on both measures. Pooled 95th percentiles were 16.22 → 15.57
and 16.04 → 13.94 ms. All steps exceeded 10 ms, none exceeded 31.25 ms,
and none allocated on the calling thread. Final centers and replay hashes
agreed. This deliberately repeats a burst to measure it more precisely.

**Translation control.** In the same two layouts switch off rotation and
reverse the 4 units/s Z velocity before each 4 Hz step, outside timing.
This moves each body one cell per step. Across six pairs the median of
the 25th sorted steps fell from 9.76 to 8.20 and 11.39 to 9.63 ms. All
six improved in time and cycles in both layouts. Steps above 10 ms fell
from 93 to 28 and 288 to 85 out of 288. Each build had one above 31.25 ms.
Use this to isolate repeated transfers, not to estimate a 32 Hz game budget.

**Controls.** Three pairs per case. At 256 on rectangular grids the
two orbit medians were 1.52 → 1.57 and 1.60 → 1.58 ms. At 1,024 the
pointy hex medians were 7.41 → 7.12 and 7.18 → 6.96 ms and flat hex
6.75 → 7.01 and 6.85 → 6.75 ms. Centered still and spinning bodies took
1.27 → 1.27 and 2.76 → 2.66 ms. No broad speedup is established here.

**Gameplay.** Four unpinned pairs of the [three controls](#rectangular-coverage)
matched on traces, per-frame work and physics and scenario allocations.
Summed physics times in ms went 186.93 → 190.07 for shared melee,
198.29 → 201.45 for the spatial volley and 44.13 → 44.76 for the planar
volley. Each improved in two pairs. Melee frame 17 took 12.06 → 11.67 ms.
One candidate run peaked at 15.98 ms on frame 29. In six separate pairs
pinned to logical CPU 4, frame 17 took 43.44 → 41.97 million cycles with
three wins. The unpinned spatial volley maximum rose in every pair
(median 7.19 → 8.27 ms), with no step over 10 ms. In six pinned pairs
the summed physics cost went 709.20 → 709.07 million cycles. Median peak
cycles fell from 30.60 to 28.74 million with four wins. One baseline
frame took 31.90 ms. Peak time went 10.10 → 8.10 ms in the pinned
control, so the higher maximum did not reproduce there.

**Verification.** Compare activation IDs, roles, awake membership, collider
IDs, broad-phase versions, centers, ordered full coordinates and active
counts using the [65-step check](#membership-publication). All 8,520,144
visits and the final replay hashes matched. Added coverage for direct ID
and awake edits during a crossing, projected queries, sparse block order
in both directions and 64/65-entry footprints.

Windows and Linux x64 each passed 10,247 Release tests and 10,108
ReleaseLean tests with full line, branch and executable-method coverage.
All 14 replay fixtures matched across the four lanes. ARM64 was outside
this run. Formatting, DocFX and rendered link checks passed. Timings and
validation logs are in `artifacts/arrivals-140fffc9/`. Drivers and
instrumentation were disposable.

**Decision.** Keep the merge. The synchronized 32 Hz crossing still
exceeds 10 ms. Next separate lookup of departing voxels from the second
lookup when their empty payloads are rented again. Compare isolated moves
against shared voxels that stay occupied. Preserve dense reuse order,
activation IDs and the melee frame 17 control.

<a id="partition-reuse"></a>

#### Departure lookup and empty payload reuse (2026-12-28)

**Baseline.** On `adc2cfde` the
[previous drivers and pinned dependencies](#ordered-crossings) gave 12.49–12.83
ms for repeated 32 Hz crossings before edits. Another benchmark overlapped that
pass. For acceptance, alternate HEAD and candidate in fresh processes, reversing
layout order every two pairs. Use Windows x64, SDK 10.0.405, Release,
`UseLocalLsfStack=true`, tiering off and logical CPU 4 unless specified. For
each orbit, take the median across processes of the 25th sorted time or cycle
count out of 48 complete steps.

**Profile.** On instrumented HEAD, each crossing in both layouts removed 9,216
memberships. All 9,216 rentals selected the payloads just emptied, in reverse
order. Median totals per step include timestamp overhead. Departure lookups took
0.83–0.92 ms. Rentals took 2.02–2.04 ms including 0.36–0.37 ms resolving the
same voxels again, 0.26 ms confirming the attached instances and 0.87–0.88 ms
detaching and releasing them.

For a control, put an additional static ID in the partition at every cell of
both alternating poses before warming. All 9,216 departures remained, with no
empty transitions or rentals. The ID has no registered geometry. Compare this
control against its own baseline because shared voxels also change collision
distribution.

**Trials.** A temporary stack of recent voxel references could bypass the second
world lookup. The initial version duplicated eligibility checks and could retry
a rejected detachment. A second version kept selection in the retirement owner
and rechecked the attachment. In four pairs including the vacant arrival check
it gave 12.11 → 11.93 ms for offset mass and 11.98 → 12.53 ms for shifted
origin. We dropped both versions.

In five alternating offset-mass rounds, median million thread cycles were 45.72
on HEAD and 45.12 with only the vacant arrival check. Adding direct slot
resolution gave 46.00 (45.09 excluding two runs with concurrent work). Adding
the dense tail and dynamic insertion changes gave 45.50 (45.25 excluding one
run). A trial delaying retention until after insertion gave 43.73 but could miss
projected accounting if insertion failed midway. These exploratory runs cannot
resolve each small contribution. Compare the corrected bundle as a whole.

**Kept.** Resolve a stored address through one grid slot probe, checking the
live world, both generation tokens and physical voxel. Use the same check for
departures, awake edits, expiry, rental and teardown across dimensions. Keep
independent resolution at retirement and confirm the actual attached instance. A
destination with no payload skips the locked typed lookup. Otherwise check the
exact type as before.

Take the dense tail directly and avoid looking up an already removed empty slot
during release. Spatial registration reserves retention capacity before adding
the first role but skips immediately adding and removing an empty entry. A
rejected insertion restores eligibility. Check for empty or ascending dynamic
insertion before touching awake counts. No new cache, public API, host work or
dependency change.

**Why the bundle includes 2D.** The first version improved 32 Hz spatial
crossings from 12.88 to 12.36 and 12.80 to 12.26 ms in six pairs, with one 33.11
ms candidate step. Shared cells changed little (69.52 → 69.19 million cycles for
offset mass). But the planar orbit slowed. In a longer 12-pair check it took
2.57 → 2.62 and 4.69 → 4.89 ms, with higher candidate cycles in 9 and 11 pairs.
The first pointy hex slowdown and the higher volley peaks did not hold in six
pinned pairs. Melee frame 17 was slower in two sets of six pairs and split
evenly over twelve more. One run in that last set overlapped a build at the end.

On first insertion the planar service looked up the collider and checked
membership, then repeated the awake update with the known body state. Pass the
known state once for both new and surviving IDs, as in 3D. Direct duplicate adds
still preserve the existing bit. Eight trial pairs gave 2.59 → 2.57 and 4.75 →
4.76 ms. One candidate step took 41.18 ms. Spatial crossings improved in all six
pairs. The 4 Hz translation trial had two candidate steps above 31.25 ms.

Review caught a deferred allocation in that trial. With six awake bodies in one
voxel, the first duplicate awake update allocated 408 bytes. `SwiftHashSet.Add`
can grow before rejecting a duplicate. Check membership in the awake set first
so unchanged membership never triggers growth. The same probe allocated zero on
HEAD and the corrected version. Growth can now happen when a seventh ID enters
the awake set, including an existing sleeper waking. HEAD paid for that growth
when the sixth body registered.

**Final 1,024-body results.** Compare the corrected build against fresh
interleaved runs of HEAD. Use each row's own control as machine load varied
across trials. Each timed orbit step allocated zero bytes on the calling thread.

| Workload                        | Offset mass ms | Shifted origin ms |
| ------------------------------- | -------------: | ----------------: |
| Repeated crossing at 32 Hz      |  11.22 → 10.59 |     11.16 → 10.69 |
| Original orbit, step 17         |  10.96 → 10.60 |     11.10 → 11.23 |
| Original orbit, typical step    |    6.84 → 6.90 |       6.85 → 7.02 |
| 4 Hz translation                |    7.64 → 6.97 |       9.27 → 8.40 |
| Repeated crossing, shared cells |  16.49 → 16.57 |     16.44 → 16.52 |
| Pointy hex orbit                |    6.27 → 6.21 |       6.11 → 6.06 |
| Flat hex orbit                  |    6.03 → 6.04 |       5.96 → 5.92 |

Across six pairs per spatial orbit, repeated crossings improved in 11 of 12
comparisons for both time and cycles. Median thread cycles fell from 40.29 to
38.02 and 40.05 to 38.37 million. Pooled p95 fell from 12.68 to 12.03 and 12.70
to 11.91 ms. HEAD missed the 10 ms budget on all 576 steps and the candidate
missed on 574. Neither exceeded 31.25 ms.

One of six original orbit pairs overlapped another benchmark. Without it,
typical steps went 6.83 → 6.89 and 6.74 → 6.83 ms. In four pairs per control,
translation improved every time and steps above 10 ms fell from 2 to 0 and 30 to
3 of 192. Shared cells had no rentals. Their cost rose about 0.08 ms in both
layouts, with cycles higher in seven of eight pairs.

Repeat with the opposite starting order. Eight fresh pairs of the original orbit
gave 6.89 → 6.90 and 6.76 → 6.77 ms for typical steps and 11.09 → 10.49 and
11.09 → 10.40 ms for step 17. Steps over 10 ms fell from 11 to 8 and 10 to 9
of 384. Four fresh shared-cell pairs gave 16.76 → 16.69 and 16.63 → 16.61 ms,
with two HEAD steps above 31.25 ms. The small shared-cell increase did not
repeat. The clearest benefit is when many bodies leave empty cells behind at
once.

For 2D, five of twelve pairs overlapped other benchmarks. All twelve gave 2.45 →
2.50 and 4.58 → 4.70 ms with one 35.89 ms HEAD step. The seven unflagged pairs
gave 2.50 → 2.46 and 4.59 → 4.66 ms. Reversing starting order for twelve fresh
pairs without detected overlap gave 2.48 → 2.61 and 4.78 → 4.69 ms. The
candidate improved in five and seven pairs respectively. Keep the offset-mass
control. The results leave a small planar cost possible.

**Gameplay.** Six pinned pairs of the [three controls](#rectangular-coverage)
matched on replay, per-frame work and total and peak allocations. Summed
measured physics times went 165.37 → 165.83 ms for shared melee, 184.95 → 184.67
ms for the spatial volley and 42.05 → 41.98 ms for the planar volley. Melee
frame 17 split evenly at 11.29 → 11.33 ms. Median volley peaks were 7.23 → 6.81
and 3.13 → 3.07 ms, each splitting evenly on elapsed time. No general gameplay
improvement is established.

Melee and spatial volley allocations matched frame by frame. In the planar
volley, 816 bytes moved from frame 17 to 18, 26 to 28 and 35 to 37 in every
pair. This is consistent with two 408-byte growths moving from duplicate updates
to actual additions. Measured physics still allocated 1,120,872 bytes over 12
frames, peaking at 559,104 bytes. Frame 37 now allocates where frame 35 used to.

**Verification.** The [65-step check](#membership-publication) matched all
8,520,144 membership visits and final replay hashes across rectangular and both
hex grids. Added regression coverage for dense reuse order, activation IDs, a
shared survivor, projected queries down to the final membership, a rejected
first insertion and the six-member awake set.

Windows and Linux x64 each passed 10,249 Release and 10,110 ReleaseLean tests
with full reported line, branch and executable-method coverage. All 14 replay
fixtures matched across those four lanes. ARM64 was outside this run. Changed C#
formatting, DocFX and rendered link checks passed. Solution formatting flagged
48 untouched files. Prettier also flagged all three Markdown files on HEAD. Keep
unrelated formatting out of scope. Logs are under `artifacts/lookup-adc2cfde/`.
Use `kept*`, `game*`, `typical`, `pooled`, `settled` and `verified/` for the
final comparison. Instrumentation stayed outside the shipping code.

**Decision.** Keep the changes and leave 055 open. Next profile the remaining
spatial release and attachment work separately from the ordinary motion step.
Keep the 2D orbit, shared-cell, volley and melee controls. Revisit borrowed
references only if a repeatable benefit can justify their lifetime and storage
costs.

<a id="partition-detachment"></a>

#### Detachment, reset and reattachment (2026-12-28)

**Baseline.** Before editing, run the [departure and reuse](#partition-reuse)
drivers in both orders on `3a27ed0a` with its CI dependency revisions. Windows
x64, SDK 10.0.405, Release, `UseLocalLsfStack=true`, tiering off, logical CPU 4.
Repeated 1,024-body crossings took 11.16–11.75 ms and typical orbit steps
7.04–7.31 ms. For acceptance, alternate fresh HEAD and candidate processes,
reversing layout order every two pairs. Report the median across processes of
the 25th sorted time or cycle count in 48 steps.

**Profile.** Instrument HEAD separately. Each measured crossing released 9,216
payloads. Sum each operation within each step. In two runs per layout median
rental took 2.79–2.84 ms, including 1.53–1.56 ms withdrawing the payload and
running its release callback. The table shows separate parts of rental and
destination registration. Timings include timestamp overhead. Adjacent
timestamps alone cost 0.11–0.12 ms over the same count.

| Operation                 | ms per crossing |
| ------------------------- | --------------: |
| Remove from retained list |       0.43–0.44 |
| Reset payload             |       0.18–0.19 |
| Return to inactive pool   |            0.15 |
| Pop and bind owner        |            0.15 |
| Attach to destination     |       0.39–0.42 |
| Track at destination      |       0.19–0.20 |

**Trials.** Encourage the JIT to inline five generic operations so the caller
can use the concrete partition type. In four rounds this reduced repeated
crossings from 11.06 to 10.51 and 10.79 to 10.37 ms. Clearing the awake set at
last departure and skipping empty role cleanup on top gave 10.75 and 10.28 ms.
Keep the original reset. Deleting the last awake ID can leave hash slots that
still need clearing.

Separately, build against GridForge `291bedb`. Checking the exact instance and
detaching under one lock changed 10.44 to 10.46 and 10.41 to 10.28 ms in four
rounds against the same Gravitas trial. The inconsistent benefit did not justify
a new public overload. Keep the pinned version.

**Kept.** Fold the index check into removal. Check both bounds and instance
identity before moving the tail. Request inlining for removal, empty eligibility
and rental selection. These three hints gave 10.55 and 10.40 ms in five rotating
rounds against 10.92 and 10.77 ms on HEAD. Eligibility alone with the index
change gave 10.76 and 10.53 ms. The wider five-hint trial gave 10.53 and 10.90
ms in this run.

In the optimized x64 disassembly the separate generic calls disappeared from the
spatial path. Generated code for `RentPartition` grew from 188 to 1,048 bytes
and `ReleasePartition` from 297 to 516 bytes. Inlining is runtime dependent.
Registration, callbacks, pool reset, dense reuse order, activation IDs and the
expiry cursor follow the same rules.

**1,024 bodies.** Eight pairs for the repeated crossing, six for the original
orbit and 2D and four per remaining control. Timed steps allocated zero bytes on
the calling thread.

| Workload                     | Offset mass ms | Shifted origin ms |
| ---------------------------- | -------------: | ----------------: |
| 32 Hz repeated crossing      |  10.50 → 10.12 |     10.42 → 10.07 |
| Original orbit, step 17      |   10.30 → 9.98 |      10.31 → 9.95 |
| Original orbit, typical step |    6.79 → 6.79 |       6.73 → 6.75 |
| 4 Hz translation             |    6.94 → 6.62 |       8.32 → 7.97 |
| Shared cells, no rentals     |  16.55 → 16.57 |     16.46 → 16.38 |
| 2D orbit                     |    2.45 → 2.42 |       4.63 → 4.55 |
| Pointy hex                   |    6.20 → 6.16 |       6.05 → 6.04 |
| Flat hex                     |    5.98 → 6.04 |       5.90 → 5.97 |

Repeated crossings improved in 15 of 16 comparisons for elapsed time and thread
cycles. Median cycles fell from 37.64 to 36.37 and 37.37 to 36.18 million. Steps
above 10 ms fell from 383 to 297 and 380 to 259 of 384. Pooled p95 went 11.35 →
11.69 and 11.82 → 11.12 ms. Both original orbit layouts had three steps above 10
ms out of 288, down from six each. No step in these comparisons exceeded 31.25
ms.

A six-pair repeat with the opposite starting binary gave 10.57 → 10.44 and 10.45
→ 10.04 ms for the repeated crossings. Pooled p95 went 11.61 → 11.67 and 11.10 →
10.99 ms. Keep the offset-mass tail visible. The flat hex control improved in
one of eight comparisons initially. Eight new pairs gave 6.04 → 6.06 and 5.88 →
5.91 ms, with four and three wins. A small cost there remains possible.

**Gameplay.** Over six pinned pairs, melee frame 17 went 11.26 → 11.41 ms.
Spatial and planar volley peaks went 6.58 → 6.68 and 3.06 → 3.13 ms. In eight
pairs starting with HEAD instead, these measures went 11.45 → 11.41, 6.69 → 6.69
and 3.07 → 3.03 ms. Measured physics totals in that repeat went 165.28 → 164.80,
181.08 → 180.68 and 40.20 → 39.99 ms. No consistent gameplay shift. Traces,
per-frame work and allocations matched.

**Default tiering.** The crossing result above is specific to optimized code
with tiering off. Repeat with the runtime default. On a single logical CPU the
first layout was slow in both builds regardless of layout order. Its process
medians clustered near 20 and 26 ms. In six pairs the median went 19.94 → 26.05
ms. In eight more pairs running the two layouts twice per process it went 21.22
→ 26.10 ms, with four wins. By the last layout the median was 8.96 → 8.99 ms.

Isolate the first layout using offset mass alone. Twelve pinned pairs gave 26.10
→ 25.79 ms, with seven wins but 115 → 137 steps above 31.25 ms. Median cycles
summed over those 48 measured steps were 3.798 billion on both builds. The
earlier median slowdown did not hold. Ceiling misses still warrant a check under
the target host's scheduler.

With normal scheduling, the first layout took 9.38 → 9.49 ms in eight pairs,
9.26 → 9.38 ms in ten pairs running both layouts twice, and 9.78 → 9.98 ms in
twelve offset-only pairs. Over these 30 pairs the candidate was slower on the
25th sorted step in 14/15 pairs when it ran first (median paired change +0.20
ms) and 7/15 pairs when HEAD ran first (−0.04 ms). Steps over 10 ms rose from
578 to 635 of 1,440. Median summed time for these 48-step windows went 557.38 →
555.50 ms. In the longer run the next three layouts took 8.98 → 8.94, 8.88 →
8.89 and 8.95 → 9.00 ms. This leaves an order-sensitive early cost possible and
does not establish a speedup on the default runtime.

Keeping the separate index helper with all three hints gave 9.70 → 9.69 ms but
504.15 → 565.62 ms summed over the first 48 steps in ten pairs. In six rotating
rounds, moving the rental hint to registration gave 9.97 → 9.87 ms but 554.11 →
587.15 ms summed. The selected version gave 10.12 ms and 559.43 ms in those
rounds. No variant consistently improved the initial window.

**Verification.** The [65-step comparison](#membership-publication) matched all
8,520,144 visits and final replay hashes on rectangular and both hex grids.
Extended stale-index coverage to include the first slot beyond the live range.
Both cases passed on HEAD. The candidate passed 156 focused tests and all 10,250
Release and 10,111 ReleaseLean tests on each of Windows and Linux x64 with full
reported line, branch and executable-method coverage. The 14 replay fixtures
matched across these four lanes. ARM64 was outside this run. Changed C#
formatting passed. Timing and validation logs are under
`artifacts/detach-3a27ed0a/`. Profiling and experimental changes stayed outside
the maintained binaries.

**Decision.** Keep the smaller shared implementation for its repeated crossing
improvement with tiering off. Leave 055 open. Capture tier promotion and
scheduling alongside per-step work in the target host, separating first use from
repeated crossings. Retain both layouts and the shared-cell and gameplay
controls. Keep runtime policy with the host.

<a id="sustained-crossing-cost"></a>

#### Sustained rotation with and without departures (2026-12-28)

**Question.** How much of [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055)
is ordinary motion and how much follows a change of cells? Start on
`e7ef29df` with the [Phase 9](#phase-9) CI revisions, SDK 10.0.405,
.NET 10.0.16, x64 Release and `UseLocalLsfStack=true`. The original
paced Windows host matched both Phase 9 hashes. Offset mass took
10.19 ms median and shifted origin 10.76 ms. Of 96 measured steps,
66 exceeded 10 ms and five exceeded 31.25 ms.

**Matched inputs.** Use the same [public 32 Hz loop](#phase-9), either pivot layout,
1,024 isolated spheres at pitch 5 and exact reversals from tick 35.
Translate all starting positions by −⅛ or +⅛ along X for two controls.
The first sphere's center alternates around the half-cell boundary.
Each translation stays on one side. The translated centers of the first
sphere, corrected for that shift, matched their own layout on every
measured tick. In a separate pass compare actual voxel and collider IDs
before and after every step. All six arms held 27,648 active partitions
and memberships. Crossings replaced 9,216 memberships per step. Neither
control replaced any.

Run the six cases twice in fresh worlds per process. Change starting
order between launches. Use runtime defaults, normal scheduling and
absolute deadlines. For example, run `dotnet Phase9.Host.dll` from
the local `rot` probe with `PACE=1` and
`LAYOUTS=fc,oh,fl,oc,fh,ol,fc,oh,fl,oc,fh,ol`. Use `f` for offset mass,
`o` for shifted origin and `c/l/h` for crossing, −⅛ and +⅛.
For membership counts use `WORK=1` without pacing. A separate unpaced
counter run recorded no compilations in the second set of measured
windows. Pool ticks 50–97 of each second-pass case below. Windows had
four launches and Ubuntu under WSL had two.

| Physics, 1,024 bodies | Median / p95 / max ms | Over 10 ms | Longest run | Over 31.25 ms |
| --- | ---: | ---: | ---: | ---: |
| Windows, same cells | 7.06 / 8.46 / 19.63 | 10/768 | 2 | 0 |
| Windows, crossings | 9.85 / 11.61 / 22.49 | 157/384 | 18 | 0 |
| WSL, same cells | 7.74 / 9.25 / 19.28 | 9/384 | 2 | 0 |
| WSL, crossings | 10.63 / 16.39 / 33.64 | 178/192 | 48 | 1 |

For each launch and pivot layout subtract the median of both translated
controls pooled together from the crossing median. The median paired
difference was +2.79 ms on Windows and +2.89 ms on WSL. Every pair
showed an increase.
Windows median thread cycles rose from 25.33 to 35.25 million.
Including wake lateness and commands, two Windows crossings and one WSL
crossing missed the deadline. The WSL commands and physics backlog
peaked at 2.79 ms and cleared on the next tick. All measured physics
steps allocated zero bytes. The smaller 256-body control replaced 2,304
of 6,912 memberships. Two unpaced launches per OS with tiering off gave
1.65 → 2.49 ms on Windows and 1.87 → 2.88 ms on WSL. Only one WSL
crossing exceeded 10 ms.

**Attribution.** Separate Windows counters in the final measured window
of each layout put partition publication at 1.91–2.02 ms with unchanged
cells and 4.72–4.80 ms when crossing. Finding and removing departures
took 1.85–1.88 ms including order checks. Rewriting coordinates and
admitting arrivals took 1.43–1.47 ms. The active scan took 0.33–0.38 ms
and found zero potential pairs in both cases. The difference covers the
whole membership change. It cannot be assigned to pool reset alone.

**Continuous rotation.** How often do crossings coincide during an
uninterrupted turn? Keep spinning in one direction for 202 measured ticks
after 49 startup ticks. In a second scene place each column and row at a different
fractional position within its cell. Add `(2i + 1) / 64` on X and Z using
the zero-based column and row respectively. This slightly increases spacing.
Keep the same angular motion, body count and isolation. Run the four
cases twice per unpaced Windows process at defaults, reverse order in
a second launch and pool the repeat windows. No compilations were counted
in those windows.

| Placement | Departures per tick | Ticks per turn | Median physics ms | Over 10 ms across four turns |
| --- | ---: | ---: | ---: | ---: |
| Aligned | 0 | 194 | 6.85 | 1/776 |
| Aligned | 9,216 | 8 | 9.99 | 15/32 |
| Distributed | 0–573 | 202 | 7.08 | 5/808 |

The two scenes replaced almost the same number of memberships per turn
(73,728 and 73,821). Median total physics time was 1,433 and 1,449 ms.
Synchronized changes concentrated the misses. The reversing fixture
deliberately forces that burst every tick. It does not estimate a typical
horde's crossing frequency.

**Padding experiment.** Filtering covered voxels took about 1 ms even
without departures. In a disposable build, reuse padded bounds while
world token, grid slot and grid token match, checking every voxel center.
Four unpaced Windows pairs with tiering off improved the median of the
crossing windows from 11.45 to 10.88 ms. The +⅛ control also improved
(7.56 → 7.34 ms), but −⅛ worsened in all four pairs (7.53 → 7.97 ms,
26.99 → 28.23 million cycles). Reject the change on that control.
A concurrent benchmark interrupted the extra default-tiering trial.
The prototype has no accepted timing result at runtime defaults.

**Decision.** Use [055](benchmark-signal-hardening-backlog.md#grv-benchmark-055)
as a control in supported movement. Record departures and new roles
during synchronized wake and ordinary travel. Revisit removal and admission
only if those changes explain repeated budget misses there. Keep the
shared-cell, planar orbit, melee and volley controls for any runtime
candidate. No runtime, API or dependency changes.

Local evidence is under `artifacts/swing-e7ef29df/`. See `probes/`,
`windows.csv`, `observed*`, `pace*`, `linpace*`, `meter.log` and the
full turns listed in `quiet.txt`. Discard the overlapping full-turn timings
in `natural0.log` and `natural1.log`. Compare hashes within a layout and
translation. All terminal hashes matched for equivalent inputs.
Changing position changes replay state.

<a id="supported-movement"></a>

#### Supported movement and distributed wake (2026-12-28)

**Question.** Does a formation pay mainly for changing cells, checking
neighbors or solving floor contacts? Keep [056](benchmark-signal-hardening-backlog.md#grv-benchmark-056)
at 32 Hz separate from [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033) at 60 Hz. All
1,024 actors move together in the former. The latter has four regions
and peaks at 128 awake.

**Method.** Start from `55a88c26` and the [Phase 9](#phase-9) pins.
Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16 Release, local stack.
Run the [formation](../../tests/Gravitas.Benchmarks/SCENARIOS.md#single-formation-at-32-hz)
and [strategy](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-3d-strategy-workload) commands with
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Run HEAD and the candidate in separate processes in both
orders with tiering off, then check runtime defaults separately.
Use the same driver and dependency binaries, changing only Gravitas.
Keep profiles separate. Repeat timings that overlap other .NET
work. Results below show HEAD → candidate. Ordinary desktop load still varied. Keep per-launch stage
percentiles, longest runs and scenario recovery in `stages.csv`.

**Where the work went.** In the HEAD EventPipe trace of the
1,024-actor shared mass run with size 8, 589 of 2,093 late-step samples
included distribution, 542 included solving and 485 included partition
refresh. Distribution includes narrow phase. In the distributed size 8
run, partition sorting alone appeared in 80 of 575 late-step samples.
Even a quiet step sorted 3,900 eligible voxels (1,248 at size 16).

Count actual dynamic additions and removals in a separate candidate
build. Frame 17 woke 1,024 movers without changing a single membership.
Across ticks 21–26, size 8 added and removed 4,608 memberships each.
During passage (27–48) it added and removed 15,360 each. Size 16 halved
both totals but increased pair visits from 1.37 to 2.47 million during
passage. The existing bounds check rejected 1.30 and 2.40 million
respectively. Keep the [055](#sustained-crossing-cost) crossing as a
control. Its 9,216 departures per step exceed even the 1,536 peak here.

**Changes.** Keep the sorted spatial partition list until a membership
or attachment changes. Read awake state at each visit so an earlier
contact can still wake a later participant. The planar path can change
later memberships during callbacks and keeps its own traversal.
The spatial and mixed CCD indexes still gather every target but sort
on their first search, as the planar index already did.

Reuse the four inline contact slots by clearing counts and overwriting
the key and first sample, following the planar manifold. For unit impulse
scale and an exactly representable effective mass sum, use the two-factor
FixedMathSharp quotient with the same single rounding. Retain the wide
calculation for other inputs. At 1,024 movers the compact path ran
1,024 times per passage tick.
Forcing the pair helper inline did not consistently reduce CPU work.

**Passage at 32 Hz.** Run `verify-formation-3d` at 256 and
`scale-formation-3d N shared mass C` at 512 and 1,024. The latter covers
fresh, reset and respawn in one world. Pool two runs per build at 256
and 512 and four at 1,024. All movers cleared with live floor contacts
and no stopped ticks during passage.

| Movers / cell | Median ms | p95 ms | Above 10 ms |
| --- | ---: | ---: | ---: |
| 256 / 8 | 1.69 → 1.54 | 2.32 → 1.86 | 0 → 0 of 192 |
| 512 / 8 | 3.47 → 3.16 | 4.55 → 4.19 | 0 → 0 of 132 |
| 1,024 / 8 | 8.07 → 7.31 | 10.32 → 9.22 | 14 → 3 of 264 |
| 1,024 / 16 | 8.05 → 7.62 | 9.77 → 9.21 | 12 → 6 of 264 |

The 1,024 wake windows (four steps per traversal) went 7.71 → 6.94 ms
at size 8 and 8.40 → 7.30 ms at size 16. A few slow HEAD runs contributed
most of the misses. In the last two pairs alone, size 8 passage still
improved from 7.99 to 7.68 ms but misses went from zero to one. Size 16
had a slower worst passage tick in the full comparison (20.15 → 22.05 ms).

**Distributed at 60 Hz.** Use `verify-strategy-3d 1024` with the default,
8 and 16. The default reproduced the size 8 trace. For the
[warmed runs](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
use `soak-strategy-3d 1024 C` with 512 warmup ticks and 80 measured
cycles. Pool two pairs at size 8 and four at size 16, including
two extra pairs to check conflicting results. Crowded includes phase 65.

| Cell | Quiet median ms | Crowded median ms | Crowded p95 ms | Crowded above 5 ms |
| --- | ---: | ---: | ---: | ---: |
| 8 | 1.13 → 0.46 | 3.94 → 3.33 | 4.90 → 4.42 | 200 → 89 of 5,120 |
| 16 | 0.70 → 0.45 | 3.64 → 3.22 | 4.87 → 4.78 | 387 → 367 of 10,240 |

**Size 16 tails.** The candidate had the faster crowded median in
all four pairs. The second process had fewer misses regardless of build.
With HEAD first, misses went 46 → 27 and 179 → 30. With the candidate
first, HEAD → candidate was 76 → 165 and 86 → 145. Crowded p99
went 5.71 → 6.29 ms. Across all phases the scenario exceeded 16.67 ms
on 5 → 7 ticks at size 8 and 6 → 5 at size 16. The longest backlog
cleared within three ticks.

In a separate diagnostic on logical CPU 4, bracket the complete physics
step with `QueryThreadCycleTime`. Two 24-cycle runs per build at size
16 gave 1,536 crowded ticks each. Median thread cycles fell from
13.06 to 11.59 million and p99 from 16.80 to 15.31 million. Elapsed
p99 stayed near 6.54 ms. The slowest candidate tick took 16.72 ms but
used fewer cycles than the candidate maximum. The CPU reduction is
clearer than the effect on deadline misses. A paced run with thread
scheduling events could separate the remaining costs.

**Allocations.** On HEAD, distributed frame 65 allocated 297,400 / 406,872 B
at sizes 8 / 16. Distribution accounted for 262,320 / 349,456 B with
96 / 122 new pairs. The stacks include pair and manifold creation, link
storage and list growth. Solve and active-pair bookkeeping accounted for
28,744 / 57,416 B and partition preparation for 6,336 / 0 B.
In the warmed soak, eight fresh colliders first needed pair storage at
phase 44 in both layouts (1,536 B per cycle). Four more needed it at
phase 65 only at size 16 (768 B). Each first use creates storage and
an eight-slot link array.

Background GC complicated the byte counts. One size 8 soak reported
an extra 5,720 B on the candidate at frame 7,489. HEAD reported an
extra 8,144 B at 7,596. First formation wake also varied in both
directions. With `DOTNET_gcConcurrent=0` as an allocation control,
physics and scenario bytes matched frame by frame at 1,024 movers
(size 8) and across both 80-cycle soaks. Only phases 44 and 65
allocated in soak physics, exactly as above. Keep runtime policy
with the host.

In the planar 1,024-actor mass control, the reset and respawn runs allocated
5,448 and 456 B in physics. Direct counters attributed 5,040 and 456 B
to dynamic ID storage, with 408 B for awake IDs at tick 82. The 3D
reset traversal allocated zero physics bytes at both sizes. Each
3D respawn traversal allocated 1,531,904 B.

**Runtime defaults.** With normal tiering, two pairs at size 8 gave
9.66 → 8.16 ms for 1,024 in passage (45 → 4 misses of 132).
Two eight-cycle sessions per size gave 128 → 59 and 102 → 83
crowded misses out of 512. The candidate still exceeded the scenario
interval once per size. Treat these as secondary checks. Machine load
varied and the sessions were shorter than the tiering-off runs.

**Controls and verification.** Across 46 paired checks, the reported
hashes and work observations matched within each command. At 1,024 bodies the [055](#sustained-crossing-cost)
crossing medians went 11.72 → 11.26 ms with offset mass and 11.14 → 10.88 ms
with shifted origin. For shared cells (pitch 2) they went 11.30 → 11.28
and 11.22 → 11.05 ms. Planar orbit medians went 3.42 → 3.51 and
5.84 → 5.85 ms. Two pairs do not resolve those small differences.
All measured orbit steps allocated zero bytes. The 128-unit shared
melee hold went 2.69 → 2.43 ms and the four 512-shot synchronous
continuous impacts per build had medians of 8.02 → 7.20 ms.

Release and ReleaseLean passed 10,270 and 10,131 tests respectively
on both Windows and Linux x64 (WSL), with full reported line, branch
and executable-method coverage. All 14 replay fixtures matched across
those four runs and against their expectations. ARM64 remains a CI check.

**Decision.** Keep both signals active. The 256 and 512 passages
fit the physics cap here. At 1,024, separate candidate rejection from
floor contact work on the slow steps. Trace scheduling on late
distributed ticks before attributing misses to cell size. Leave
the host settings and the population target unchanged.

Local evidence under `artifacts/move-55a88c26/` includes the source diff and
binary hashes, `baseline-*`, `stacks-*`, `cost-meter-*`,
`observe-roles-*`, `stages.csv`, coverage and replay captures.

<a id="distributed-wake-closeout"></a>

#### Distributed wake and replacement (2026-12-29)

[033](benchmark-signal-hardening-backlog.md#grv-benchmark-033) covers four
regions at 60 Hz. Start 1,024 actors asleep, wake 32 together on frame 33,
replace actors and reach 128 awake on frame 65. All four encounter chains
must form on frame 67. Keep the 5 ms physics screen separate from the
16.67 ms scenario interval. Neither includes real game AI, networking or
a renderer. The [formation](#supported-movement) is a separate 32 Hz load.

**Reproduce.** Use the [Release source build](../../tests/Gravitas.Benchmarks/SCENARIOS.md#coordinated-source-stack-builds)
on Windows x64, SDK 10.0.405. Compare Gravitas `fcbcc410` with this change,
GridForge `f96a58ee`, FixedMathSharp `f038d792`, SwiftCollections `a2e6b27f`
and Chronicler `9cf9296f`. Run each command in a fresh process with
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Alternate both orders for short runs.
Keep default compilation separate from `DOTNET_TieredCompilation=0`.
For the [soaks](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak),
use four warmup cycles then 80 measured cycles, one context per process.
The original driver lacks `distributed-soak`. Use the updated benchmark
executable with each runtime. Only `Gravitas.dll` differs. This invokes
the existing strategy driver with `cellSize: 1, soak: true`
on both builds. Run the heap probe separately.

| Physical voxel | First wake | Repeated wake |
| --- | --- | --- |
| 1³ | `unit-world-3d distributed` | `unit-world-3d distributed-soak` |
| 8 × 4 × 8 | `verify-strategy-3d 1024 8` | `soak-strategy-3d 1024 8` |
| 16 × 4 × 16 | `verify-strategy-3d 1024 16` | `soak-strategy-3d 1024 16` |

**Cause.** Before editing, the unit reference missed 5 ms on all 64 active
ticks. At the same physical resolution, the previous voxel-backed pair
(Gravitas `e009af32`, GridForge `0da5b488`) allocated 103,120 B on frame 33
and missed on 6 sparse and 32 crowded ticks. All three versions produced
`7d5989865c6955f27327b885ee026509`. On instrumented HEAD, 1,048 of 1,120
eligible cells had no awake member. They contributed 72,192 of 73,448
nominations on frame 33. Growing the list accounted for 14,450,888 B.
Sorting took 11.42 ms, collection 3.38 ms and dispatch 5.91 ms for just
32 updates. At frame 67 the same stages still processed 67,752 nominations
for 220 updates. Reserving more memory alone would leave the sort and
dispatch on every step.

**Decision.** Keep physical geometry, the default 8³ scan dimensions and
the same commands. Gravitas can defer sleeping cells. Within an awake
cell a sleeping source needs an awake neighbor at an exact shared voxel.
Use the earliest such voxel when the target covers it. Keep the general
search for other targets and avoid a quadratic eligibility check when
the dynamic group ignores itself. A first attempt that simply omitted
sleeping cells lost a trigger on a retained support change. Expand the
cell before publishing the wake, merging additions into the unvisited
suffix in physical order. Keep the original gate at the current voxel.
The common path sorts once. The exceptional path uses the existing list
as a heap so repeated wakes do not repeatedly sort finished work.

On the 8 × 4 × 8 control, pruning sleeping sources alone still emitted
up to 27 addresses for one sleeping pair. Its first crowded step grew
scratch by 229,400 B. Selecting the first awake address and reserving
space for potential supports up to the body count removed that resize.
This estimate can still grow for larger contact graphs or mid-pass wakes.

| Physical voxel | Frame 33 physics B, HEAD → change | Frame 65 physics B, HEAD → change |
| --- | ---: | ---: |
| 1³ | 14,553,952 → 103,120 | 281,944 → 280,408 |
| 8 × 4 × 8 | 4,055,112 → 392,048 | 292,696 → 291,160 |
| 16 × 4 × 16 | 4,257,368 → 588,880 | 406,872 → 405,336 |

**Repeated contact.** New colliders previously needed eight 192 B compact
buffers on phase 44, plus four on phase 65 at size 16. Each dimensional
service can now reuse up to 256 cleared buffers when pooling is enabled.
The two reference stacks cost about 4.3 KB per context on x64. Promoted
tables and overflow remain with their owner. A larger replacement burst
can still allocate. Host construction and registration stay in the scenario
window. For unit voxels the heap probes allocated 579,089,984 → 579,094,760 B
through initialization, then retained 584,663,592 → 577,439,216 B after
collection at cycle 80. The candidate retained the same heap at each
20-cycle checkpoint. Peak working set fell from 643.35 to 638.24 MB.
Both retained 2,433 partitions with 1,120 active and matched all
checkpoint hashes (`1a8a3de3959bded67168fc403c6370f2`).

**Sustained cost.** On an i7-9700K, first measure HEAD, then repeat
with the change in ascending (A) and descending (B) physical size.
Tiering disabled. Each entry covers 2,560 physics steps per stage and
shows nearest-rank p50 / p95 / p99 / max in ms. Misses count steps
over 5 ms, followed by the longest consecutive run within the stage.

| Physical X/Z | Build | Sparse ms | Misses / run | Crowded ms | Misses / run |
| ---: | --- | --- | ---: | --- | ---: |
| 1 | HEAD | 20.921 / 22.610 / 25.255 / 83.997 | 2,560 / 32 | 22.060 / 23.695 / 28.059 / 61.709 | 2,560 / 32 |
| 1 | A | 0.929 / 1.444 / 1.818 / 32.236 | 1 / 1 | 3.510 / 4.218 / 4.626 / 12.792 | 11 / 5 |
| 1 | B | 0.940 / 1.404 / 1.813 / 2.294 | 0 / 0 | 3.536 / 4.466 / 5.047 / 10.458 | 27 / 6 |
| 8 | HEAD | 7.132 / 8.315 / 13.452 / 104.783 | 2,560 / 32 | 8.809 / 9.838 / 10.904 / 24.622 | 2,560 / 32 |
| 8 | A | 0.834 / 1.183 / 1.637 / 2.988 | 0 / 0 | 2.843 / 3.453 / 3.933 / 5.851 | 1 / 1 |
| 8 | B | 0.884 / 1.656 / 2.424 / 9.512 | 3 / 1 | 3.153 / 4.263 / 5.299 / 13.233 | 42 / 4 |
| 16 | HEAD | 5.807 / 7.427 / 14.508 / 121.528 | 2,560 / 32 | 7.832 / 9.694 / 14.903 / 55.916 | 2,560 / 32 |
| 16 | A | 1.070 / 1.596 / 2.052 / 3.340 | 0 / 0 | 3.549 / 4.323 / 4.889 / 9.355 | 19 / 2 |
| 16 | B | 1.095 / 1.595 / 2.068 / 2.838 | 0 / 0 | 3.599 / 4.341 / 4.944 / 20.869 | 23 / 2 |

HEAD allocated 122,880 / 127,200 / 189,200 physics bytes per session
at physical sizes 1 / 8 / 16. All six repeats measured zero, with
identical ordered queries and terminal hashes against the corresponding
baseline. Scenario totals still included 7,639,040 B at 1 and 7,505,920 B
at 8 and 16. Quiet and rearm physics stayed below 5 ms throughout the
six repeats. Recovery missed once at 1 (8.032 ms). All-stage physics
misses fell from 6,321 / 6,320 / 6,327 per 10,240 on HEAD to 12 / 1 / 19
in A and 28 / 45 / 23 in B.

Scenario misses against 60 Hz fell from 6,321 / 21 / 49 to one at 1
in A and one at 16 in B. Carry excess duration into each next tick,
subtracting one interval and dropping unused credit. At 1 the HEAD run
peaked at 572.281 ms of backlog and ended 76.921 ms behind. The two
overruns after the change accrued 15.570 and 4.203 ms and cleared in
two and one ticks. These are estimates from unpaced samples. The local
`windows.csv` includes both windows, all phases, longest runs and
worst frames. Earlier runs concurrent with other suites are excluded.

**Runtime variation.** With normal .NET settings the two short unit
pairs went from 17.440–18.627 to 0.875–0.995 ms median sparse and
18.747–18.923 to 2.979–3.379 ms crowded. Active misses fell from
128 to 3 across the two launches (max 6.015 ms). With tiering disabled,
10 remained. In a separate instrumented unit soak the median crowded
step used 12.80 million thread cycles. The median over-budget step
used 18.03 million. Yet a 28.146 ms step consumed only 17.06 million
(about 4.7 ms at the typical observed rate). Elapsed tails can reflect
both additional work and time away from execution. A paced host trace
is needed to attribute individual stalls.

**Default runtime, unit world.** Two additional 10,240-tick sessions
matched HEAD replay and allocated zero physics bytes. Crowded medians
were 3.114 / 3.513 ms and p99 was 4.230 / 6.494 ms. Whole-session
physics missed 5 ms on 4 / 134 ticks (longest runs 1 / 15). Scenario
time reached 7.035 / 27.700 ms, with 0 / 6 misses at 60 Hz and up to
12.001 ms backlog, cleared within two ticks. Two separate runs
with thread counters missed 5 ms on 506 and 41 steps. The worst
(67.111 ms) used 19.64 million cycles, equivalent to roughly 5.5 ms
at the usual rate. Counting thread cycles alone cannot explain the
wall time or identify which other work was running.

**Other scenes.** On the final spatial build, 512 and 1,024 unit formations,
256 split melee, synchronized 512 and 1,024 volleys, and a single
256-actor region retained their short traces and frame work counts.
No measured frame increased physics bytes. The earlier planar 1,024 control
also matched and saved 1,536 B. A reverse-order comparison had isolated
10 ms misses at 512 in formation (32.118 ms) and volley (10.737 ms)
and at 256 in melee (11.315 ms). The 1,024 formation missed on 62
of 192 measured ticks against 77 on HEAD.

Separate instrumented pairs in both orders found no 10 ms misses at
512 in formation or volley, or at 256 in melee. Total thread cycles
at 512 swung from +5.5% to −0.5% in formation and −2.4% to +0.7% in
volley. At 1,024 the formation changed by −12.8% then +4.1%.

**1,024-shot control.** With tiering off, the median paired change in
total thread cycles was +1.64% across eight pairs and +0.94% across 12
pairs restricted to CPU 6. The repeat impact moved by +4.92% and +0.53%.
A single-CPU trial with tiering enabled had first impacts as high as
270.73 ms on HEAD. We stopped after four complete pairs and excluded that
combination from the normal scheduling comparison.
With normal scheduling, tiering off and no counters, eight alternating
pairs gave −0.45% median paired change in total physics time. Both
builds missed 10 ms on 64 of 1,024 measured frames. Frame 30 was
slower in six pairs (+6.60% median paired change, worst 46.731 ms),
while the restricted CPU measurements gave −0.12% at that frame.
The impact cost remains inconclusive. Retain both impacts in
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)
and compare distribution cycles under sustained fire at standalone
verification before claiming a neutral cost for other scenes.

**Controls and verification.** The first support reserve counted awake
bodies too. That moved 57,368 / 114,712 B onto frame 27 of the 512 /
1,024-shot volleys. Counting sleeping members alone restored both launch
and impact allocations. With 256 buffers returned to a service, the next
retired collider retains its own storage. A disabled interval bypasses
reuse. Tests check both dimensions, table promotion, unbound removal,
third-party wakes, an address already passed, 32 simultaneous wakes and
a retained support change that advances a scheduled trigger. A simple
skip failed the wake case against the committed behavior.

Both library targets built with SDK 10.0.405. Windows x64 passed 10,322
Release and 10,183 ReleaseLean tests with full reported lines, branches
and executable methods. Linux x64 passed 429 / 417 focused tests. All 14
replay fixtures agreed across those four lanes. ARM64 remains a CI check.
DocFX passed with warnings as errors. Independent review covered both
service lifetimes, witness order and capacity. Local captures under
`artifacts/wake-fcbcc410/` include the source diff, binary hashes,
phase summaries, CSVs, replay outputs and validation logs.

**Disposition.** Close 033 for the first-wake and recurring distribution
costs. Keep unit voxels and the default scan dimensions. The [scan
comparison](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#distributed-wake)
preserves the trace across four layouts. See the [previous soaks](#distributed-strategy-reference)
and [earlier movement comparison](#supported-movement) for the physical
size history. Reopen if first wake grows with the sleeping population,
replacement allocates in the warmed step again, replay changes or repeated
misses trace back to distribution. Keep this scene in the paced host
checks in [Phase 10](#phase-10). An occasional crowded p99 above 5 ms
precludes claiming a guaranteed 60 Hz host capacity.

<a id="formation-layouts"></a>

#### Supported formation across scan layouts · 2026-12-29

[056](benchmark-signal-hardening-backlog.md#grv-benchmark-056) began with
205 and 208 misses in 281 ticks at 256 supported movers on `48e7b788`.
See the [original budget](#formation-budget-sheet), [scratch](#bounded-scratch),
[island](#island-wake) and [physical voxel](#supported-movement) comparisons.
Here one group passes a gate at 32 Hz on **unit physical voxels**.
Every mover keeps floor support and clears in 22 ticks. This isolates
movement from [distributed wake at 60 Hz](#distributed-wake-closeout).

**Reproduction.** Before edits, Windows x64 Release `2011ca82` on an
i7-9700K with tiering disabled ran `verify-formation-3d` under 10 ms for all 281 ticks. In
[`unit-world-3d 512` and `unit-world-3d 1024`](../../tests/Gravitas.Benchmarks/SCENARIOS.md#unit-world-3d-reference)
the 512 case passed all 192 steps. At 1,024, 140 steps exceeded 10 ms,
including 64 of 66 passage steps. Use SDK 10.0.405, local GridForge
`d21f15ae`, FixedMathSharp `f038d792`, SwiftCollections `a2e6b27f`
and Chronicler `9cf9296f`. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`.
Keep identical binaries except `Gravitas.dll`. Repeat in alternating
order, separating runtime defaults from `DOTNET_TieredCompilation=0`.
Use the [budget contract](#budget-contract) with a 10 ms physics
screen and a 31.25 ms scenario ceiling. No host reserve or permitted
miss rate has been assigned. Use ticks 9–200 after warmup.
Passage spans 27–48, 91–112 after reset,
and 155–176 after replacement. The hashes are
`05f69c0748c75c7e8422053f0e90825d` and `db76c416185ad867be11b880635a39be`.

**Where time went.** In separate instrumented copies time refresh,
candidate collection, sorting, dispatch and solve around the spatial
service calls. Count dynamic and static-style visits in `Nominate`,
member probes in `HasAwakeMemberAt`, list entries before sorting and
pair updates. At 1,024 on 8³, HEAD passage medians were 3.93 ms refreshing,
0.75 collecting, 0.20 sorting, 2.91 dispatching and 3.54 solving.
These probes include instrumentation and machine load. Use the paired
runs below for budgets.

| Scan | Dynamic / static-style visits | Awake IDs probed | Entries sorted | Pair updates |
| --- | ---: | ---: | ---: | ---: |
| 1³ | 26,370 / 27,816 | 12,336 → 0 | 27,648 → 1,024 | 1,024 |
| 8³ | 15,516 / 1,630 | 5,209 → 0 | 1,600 → 1,024 | 1,024 |
| 16 × 4 × 16 | 66,544 / 2,808 | 27,392 → 0 | 2,592 → 1,024 | 1,024 |

The first change kept neighbor visits intact. An intact awake source
and fully published partner with complete box footprints need only the
first shared physical voxel. Check the live source bit there before
searching for another awake member. Preserve the general path for
direct edits, sleeping sources and irregular coverage. The second change
skips repeated center checks and membership lookups inside a dense
rectangular range. GridForge still supplies the resident trace and cell
ranges. Keep exact clipping and [cell ordering](../site/guides/COLLISION_BROAD_PHASE.md#update-coverage).
Cached impulses during settling use the existing checked inverse-mass
scale. Moving contacts did not execute that warm start.

**Replacement wake.** With only the coverage, nomination and response
changes, 1,024 movers improved from 7.34 to 5.29 ms median at runtime
defaults. Misses fell from 26 to 8 of 768. Yet tick 145 still missed
in all four launches, and in all four with tiering off. In four separate
probes, sample `GC.CollectionCount` and `GC.GetTotalPauseDuration`
around the step. A 5.91–8.74 ms collection pause coincided with
allocating 768 compact link buffers of 192 B each. Host replacement
on tick 137 had already allocated 6,021,656 B.

Test 1,024 reference slots in both pools in disposable copies. The four
tick-145 probes fell from 10.95–15.15 to 4.60–7.39 ms with zero bytes
and no pause in the step. Retain the change only for spatial contacts,
where this burst was measured. Reserving references for 1,024 bodies adds
6,144 B at x64 setup even for a planar-only context. Up to 147,456 B
more cleared buffers can remain available after retirement. Keep the
planar limit at 256. Larger bursts and promoted tables retain the existing
overflow policy. The [replacement](benchmark-signal-hardening-backlog.md#grv-benchmark-057)
comparison still owns command costs and reuse across rates.

**Default 8³ scans.** Four pairs per size and compilation mode, pooled
nearest-rank milliseconds for `Simulate` plus `LateSimulate`. Launches
differed enough that the earlier single-run reproduction is unsuitable
for estimating the saving. Each row compares the final build against a
fresh run of the frozen baseline.

| Actors, compilation | HEAD p50 / p95 / p99 / max | Candidate p50 / p95 / p99 / max | Over 10 ms of 768 | Longest run |
| --- | --- | --- | ---: | ---: |
| 512, default | 3.143 / 4.870 / 6.745 / 9.165 | 2.376 / 3.740 / 5.722 / 7.479 | 0 → 0 | 0 → 0 |
| 1,024, default | 8.184 / 12.502 / 17.685 / 32.036 | 5.682 / 8.219 / 9.674 / 13.416 | 115 → 6 | 21 → 1 |
| 512, tiering off | 3.808 / 6.234 / 9.278 / 53.139 | 3.161 / 7.051 / 9.931 / 19.011 | 7 → 7 | 5 → 1 |
| 1,024, tiering off | 9.831 / 15.873 / 19.260 / 23.541 | 7.186 / 15.063 / 29.130 / 61.175 | 352 → 108 | 48 → 37 |

| Passage at 1,024 | HEAD p50 / p95 / p99 / max | Candidate p50 / p95 / p99 / max | Over 10 ms of 88 |
| --- | --- | --- | ---: |
| First, default | 8.994 / 12.220 / 23.741 / 23.741 | 6.189 / 8.363 / 9.909 / 9.909 | 16 → 0 |
| Reset, default | 8.873 / 15.912 / 32.036 / 32.036 | 6.369 / 9.299 / 10.979 / 10.979 | 25 → 2 |
| Replacement, default | 8.342 / 11.006 / 11.938 / 11.938 | 5.989 / 8.747 / 10.158 / 10.158 | 11 → 1 |
| First, tiering off | 10.326 / 16.728 / 17.817 / 17.817 | 7.885 / 21.285 / 55.239 / 55.239 | 51 → 25 |
| Reset, tiering off | 11.062 / 18.893 / 19.946 / 19.946 | 7.879 / 16.992 / 31.761 / 31.761 | 63 → 18 |
| Replacement, tiering off | 10.425 / 13.767 / 14.949 / 14.949 | 8.058 / 10.605 / 11.913 / 11.913 | 56 → 11 |

At 512, passage medians were 3.534 → 2.591 ms with defaults and
4.242 → 3.636 ms with tiering off. With defaults the 1,024 scenario
p50 / p95 / p99 / max changed from 8.307 / 12.805 / 17.720 / 32.273
to 5.804 / 8.464 / 10.165 / 13.416 ms.

With runtime defaults, every pair improved total physics time at
both populations. At 1,024, passage misses fell from 52 to 3 of 264.
All three candidate misses were isolated. The slowest HEAD scenario
tick incurred 1.02 ms debt, cleared the next tick. Neither candidate
population missed the 31.25 ms ceiling.

**Replacement through wake.** With defaults, replacement entry at 1,024
was slower in all four pairs. Tick 137 scenario median / max rose from
6.90 / 7.43 to 9.47 / 11.17 ms. Physics itself was at most 1.33 ms on
either build that tick. At 145 physics median / max fell from
15.35 / 19.33 to 4.96 / 6.44 ms. The sum of scenario time on ticks
137–145 fell by 14–44% across the four pairs. Measured gen 0 / 1 / 2
collections over the run changed from 2 / 1 / 0 to 1 / 0 / 0.
Separate probes bracketing commands and physics found 7.33 ms of
collection inside the HEAD wake and 1.58 ms in the final replacement
command. With tiering off the pauses were 8.55 and 2.85 ms respectively.
This accounts for part of the slower entry. The surrounding host work
and the collection schedule both matter.

**Variability.** With tiering off, one pair at each size cost more
total physics time on the candidate. Background load varied. At 512,
HEAD incurred 21.98 ms scenario debt, cleared in two ticks. At 1,024,
the candidate missed the scenario ceiling five times against none on
HEAD. Peak debt was 29.96 ms with recovery within three ticks. The
61.17 ms worst step was tick 192 entering sleep, with zero physics
bytes. Other launches also showed stalls on passage. Separate probes around
the full step used Windows `QueryThreadCycleTime`. With tiering off on
tick 192 they measured 42.10 → 43.73 million cycles while elapsed time
rose from 12.53 to 19.10 ms without a collection. Under defaults those
probes recorded 30.42 → 28.19 million cycles and 8.47 → 8.79 ms.
Summed physics cycles across ticks 9–200 improved with tiering off
(5.72 → 4.72 billion) and rose with defaults (4.55 → 4.77 billion).
One pair per mode under varying load cannot attribute the worst stall.

Repeat two more pairs in opposite orders with tiering off, sampling
total machine CPU utilization over each launch. At 512 neither build
missed and physics medians fell from 3.71 to 2.84 ms. At 1,024 the
first pair averaged 40% / 38% CPU on HEAD / candidate. Physics medians
were 10.15 / 6.56 ms with 99 / 0 misses. A concurrent build interrupted
the second comparison. Load averaged 56% / 33%. Its 140 / 0 misses
cannot establish the size of a speedup. Across these two repeats the
candidate maxima were 6.98 and 9.35 ms. Retain the adverse launches above.

[Fixed-geometry layout sweep](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#formation-layouts)
results before enlarging the spatial pool favor grouping the unit
voxels. At 1,024 the 8 × 3 × 8 and
16 × 4 × 16 scans each missed 1/132 passage ticks. Scanning at 1³
missed all 132. Keep 8³ as the general default. Rerun on stacked floors
before specializing the vertical dimension.

**Reuse.** Extend the disposable driver to eight 64-step cycles after
warmup, resetting at 73 and replacing every 64 ticks from 137. Keep the
global query schedule. Both 520-frame comparisons matched the [earlier
extended traces](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#formation-respawn).
At 512 and 1,024, first wake saved 57,368 and 114,712 physics bytes.
The reset cycle allocated zero. Physics allocation on every replacement
wake fell from 49,152 and 147,456 B to zero. The first replacement still
grew partition storage by 76,368 and 155,728 B during march and passage.
The following five cycles used zero physics bytes throughout. Host
construction still allocated about 3 and 6 MB per wave.

At 512 and 1,024, setup allocated 80,238,208 → 80,244,352 and
128,148,728 → 128,154,696 B. With a collection after each cycle, the last
five retained about 81.24 → 81.23 MB and 129.58 → 129.54 MB. Process
peak working sets were 194 → 193 MiB and 279 → 286 MiB. These single
memory runs overlapped correctness checks. Exclude them from timing.
The 1,024 peak increase did not correspond to retained heap growth.

**Controls before the pool change.** With tiering off, pair each command
with HEAD. All traces,
work counts and terminal results matched. `verify-formation-3d` stayed
below 10 ms for all 281 ticks on both builds. Its maximum rose from
2.79 to 3.30 ms. The planar counterpart stayed below 3 ms.
`unit-world-3d 32` stayed below 0.35 ms and `unit-world-3d distributed`
retained its 920,496 B total, with 1 → 0 physics misses.
`volley-3d <shots> sync auto` had 2 → 1 misses at 512 and 8 → 6 at
1,024. These single pairs screen for regressions.

For the older physical grid use `scale-formation-3d 1024 shared mass 8`.
The first comparison was slower. Three further pairs reversed that
result. Over four pairs, median physics fell from 6.624 to 6.231 ms,
p99 rose from 8.983 to 9.185 ms and both missed 2/768. Size 16 missed
3 → 2 ticks in one pair. Keep these separate from scan sizing.

In four pairs of `melee-3d 256 split sync`, less scratch grew during
approach, leaving 114,712 B to grow at frame 17 instead. Total physics
allocation stayed at 3,609,976 B. Cold impact was faster in every pair
(8.40–9.01 → 8.06–8.33 ms), with no allocation from hold through recovery.
For a pooled **shared** front, run `sustain replay melee-3d 256` and
`sustain measure melee-3d 256` with `GRAVITAS_STRATEGY_SOAK_CYCLES=4`.
HEAD and both variants matched work, terminal and replay hashes.
Both variants initially allocated 24,624 B more in physics on first
approach. Two more HEAD / final pairs had zero and 24,624 B extra.
In a separate probe on tick 9, nominations fell from 292 to 256.
The candidate postponed 28,696 B of scratch growth until tick 16
(1,020 → 888 nominations). Both reached capacity 2,048 at impact.
That shift explains the tick 16 increase. It leaves the intermittent
24,624 B on tick 9 unattributed. The three repeat encounters allocated
zero physics bytes on all builds. Keep this cold
cost with [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).

**Final controls.** With tiering off the distributed wake matched
920,496 B and peaked at 4.78 ms. A busy screening run recorded one
20.63 ms step at 256 movers, seven split melee misses and 4 / 8 misses
in the 512 / 1,024 volleys. Physical sizes 8 / 16 missed 15 / 59 times.
Repeat those five controls twice in opposite orders. All work counters
and traces matched. The 256 reference stayed below 10 ms on both builds
throughout both repeats. Split melee missed 0 → 1 times in 114 ticks
with the same allocation shift as before. Volley misses changed from
4 → 2 and 16 → 17 in 256 ticks per size. One candidate 1,024 volley
step took 59.23 ms. Physical size 8 reversed direction between pairs
(119 → 67 and 3 → 67 misses), as did size 16 (97 → 65 and 26 → 66).
Size 16 added up to 7,320 B on individual replacement ticks despite
lower total physics allocation. Treat these variable-load controls as
regression checks on behavior and allocation. Recheck combat timing
under controlled load before drawing a performance conclusion.

**Disposition.** Close 056 for repeated supported movement. The 256
reference and the 512 and 1,024 default-layout passage medians are
within the [screen](#budget-contract). The 1,024 default passage p99
of 10.16 ms still flags the stage. Keep the 512 control and 1,024 target
in [paced host verification](#phase-10). Reopen on reproducible overruns
attributable to support or partition work, new warm bytes or replay drift.
The varying load and incomplete host workload rule out a population
guarantee. Keep [057](benchmark-signal-hardening-backlog.md#grv-benchmark-057)
for replacement and [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)
for first-contact and sustained combat work.

**Verification.** The runtime changes add 104 net lines across seven
Gravitas files. No public contract, dependency or host setup change.
Independent review checked the dense range proof, sparse and overlay
fallback, direct edits, wake order, fixed-point scaling and pool bounds.
New tests cover per-axis clipping and empty footprints, an earlier cell
losing membership or its awake bit, overflow and allocation-free transfer
of a whole formation. Both target frameworks built. Windows x64 passed
10,334 Release and 10,195 ReleaseLean tests with full reported line,
branch and executable-method coverage. Linux x64 passed 441 and 429
focused tests. All 14 replay fixtures agreed across the four lanes.
ARM64 remains a CI check. Local captures, diagnostic scripts and reports
are under `artifacts/formation-2011ca82`.

<a id="regional-rotation"></a>

#### Rotation on shared scan cells

**2026-12-29 · GRV-Benchmark-055.** Repeat the [matched crossing
experiment](#sustained-crossing-cost) after the GridForge migration.
Start with Gravitas `68c5b417` and GridForge `38cd9ec`. Keep the Gravitas
DLL fixed for the teardown correction. Compare with Gravitas `e009af32`
and GridForge `0da5b488`. The [standalone comparison](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#standalone-handoff)
specifies the shared dependencies and other controls. This measures the
whole migration including intervening optimizations.

Use Windows x64 Release, default compilation and absolute deadlines at
32 Hz. Arrange 1,024 separated spheres at pitch 5 on unit voxels with
8³ scans. Rotate about Y at 1 rad/s and reverse on every step starting
with step 35. Compare offset mass (F) with displaced pivot (O). Shift
each scene along X by 0 (C), −⅛ (L) or +⅛ (H). Run FC, OH, FL, OC, FH,
OL twice per process with fresh worlds. Launch regional then voxel,
reverse both orders and repeat. Pool steps 50–97 of the second round.
Time both simulation phases together and count late frames including
wake delay and input. Sample sorted collider identities separately.

Each crossing replaced 160 of 1,600 regional memberships, down from
9,216 of 27,648 voxel memberships. The shifted scenes had no departures.
All six terminal hashes matched across the old pair, HEAD and the fix.

The first sphere's shift-corrected position matched every step within
each pivot layout. Compare pivots separately because their fixed-point
transforms can round differently.

| 1,024 spheres | Physics p50 / p95 / p99 / max ms | Over 10 ms | Longest run | Median thread cycles, millions |
| --- | ---: | ---: | ---: | ---: |
| Voxel, crossing | 10.05 / 11.56 / 12.73 / 16.99 | 103/192 | 9 | 35.64 |
| Regional, crossing | 5.83 / 6.81 / 7.52 / 9.71 | 0/192 | 0 | 20.83 |
| Voxel, no departure | 6.90 / 8.51 / 15.78 / 31.31 | 9/384 | 4 | 24.59 |
| Regional, no departure | 5.72 / 6.83 / 7.79 / 10.89 | 1/384 | 1 | 20.49 |

**Close the departure signal.** The median crossing premium fell
from 3.15 to 0.11 ms. No measured step allocated physics memory.
All regional frames finished within 31.25 ms including input and wake
delay. Four voxel frames finished late. Setup allocated about 70.3 MB
per regional world against 86.0 MB. Peak process working sets reached
196 MiB on regions and 198 MiB on voxels. With 256 spheres unpaced
and tiering disabled, crossing medians fell from 2.40 to 1.24 ms.
Without departures they fell from 1.47 to 1.22 ms. Retain both sizes.
Reopen on sustained motion overruns, a renewed departure penalty, warm
allocations or replay drift.

The preliminary run before the last edit guards had a 61.91 ms spike
and 13 late frames in one regional window. Keep it as evidence of timing
variation. [First use and scheduling](#phase-9) and [rotational CCD](benchmark-signal-hardening-backlog.md#grv-benchmark-053)
remain separate. Raw launches, per-window tails, setup bytes, thread
cycles and comparison scripts are under `artifacts/standalone-68c5b417`.

<a id="melee-refinement"></a>

#### Dense melee — building islands and refining motion

**2026-12-29 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
The [32 Hz melee fixture](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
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
zero increments. The [solver](../site/guides/COLLISION_RESPONSE.md#iteration-budget-and-joint-repair)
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
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061). In the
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

The [056 variation](#formation-layouts) of 24,624 B remains unassigned.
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

**2026-12-29 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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
Use the shared [normal response](../site/guides/COLLISION_RESPONSE.md)
only on eligible compact rows. Keep the general solver for a one-raw-unit
sideways offset, projection, wide intermediates and scaled impulses.

**Distribution.** The spatial single-partner shortcut stopped helping once
a body had multiple neighbors. Summarize up to eight compact slots in a
local mask, including owners and holders. Check possible matches exactly
to retain separation updates. Promoted tables bypass rejection. In 2D
reject disjoint published voxel ranges before computing the first shared
address. Keep [live shape checks](../site/guides/COLLISION_PIPELINE.md)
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

**First use and allocation.** Keep [061](#phase-9) separate. In the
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

**2026-12-29 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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
contact, [recheck both bodies](../site/guides/COLLISION_RESPONSE.md)
on every pass before retaining the load. Keep that decision inside the
current solve. A new closing velocity or spin requires the ordinary
calculation. The planar scene has no floor. Bypassing its two-point buffer
on single refinements gave inconsistent additional benefit and was dropped.

**Planar dispatch.** Each scan cell already nominates pairs in canonical
order within a voxel. [Sort contiguous runs](../site/guides/COLLISION_PIPELINE.md)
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

**2026-12-29 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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

**Response.** [Halve the signed speed](../site/guides/COLLISION_RESPONSE.md)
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
planar. Keep [first use](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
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
[formation movement](#formation-layouts) on an idle host with the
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

**2026-12-30 · [GRV-Benchmark-058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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
limits](../site/guides/COLLISION_RESPONSE.md).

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
with [runtime promotion](#phase-9). The measurements do not identify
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
[volley control](#volley-density) separate from steady projectile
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
[059](benchmark-signal-hardening-backlog.md#grv-benchmark-059).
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

<a id="early-combat"></a>

#### Early melee and volley execution

**Keep the math and velocity changes.** The short volley slowdown
reversed on retest. Rehearsing combat reduced early misses while
adding seconds to loading. Turning off Quick JIT helped early fire
but made later melee more expensive. Keep the runtime defaults for
the next comparison.

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)
and [059](benchmark-signal-hardening-backlog.md#grv-benchmark-059).**
Start with committed `199f1fdb` and its CI source revisions, including
FixedMathSharp `142a0ddc`. For the previous build swap only Gravitas
and FixedMathSharp for `8dbdf7e3` and `e6f8fd3d`. Use Windows x64
Release on an i7-9700K, SDK 10.0.405, .NET 10.0.16 and normal scheduling.
Keep all six solver passes and the same commands. The physics allowance
is 10 ms and the scenario ceiling is 31.25 ms.

**Where to look.** In the [previous comparison](#melee-motion), the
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

**Stock runner.** Use the [early combat commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#early-combat).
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
for each workload. Keep that variation under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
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
on each build in each run. Keep the [earlier adverse result](#melee-motion).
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
In [Phase 10](#phase-10), test the smallest useful practice set on the
shipping build with its loading budget, gameplay and real deadlines.
Keep direct entry as a control. Neither isolated workload establishes
combined capacity.

**Verification.** All measured work rows and terminal hashes matched
their references. Separate ten-cycle replays matched all 640 measured
rows and full digests across the prior build, direct entry, one and
eight practice cycles and one with Quick off, plus 16 for spatial fire.
The short run matched trace `26a2b94c2317c8a8e936f07a367b3f21`.
Local evidence is under `artifacts/early-199f1fdb/`.

<a id="sustained-melee-512"></a>

#### Sustained melee at 512 bodies

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Start with `433693fa` and its CI source revisions (FixedMathSharp
`142a0ddc`, SwiftCollections `a2e6b27f`, GridForge `f5d025eb` and
Chronicler `9cf9296f`). Use Windows x64 Release, SDK 10.0.405, .NET
10.0.16, i7-9700K, High performance, default JIT and normal scheduling.
Check the loaded modules. For the planar comparison replace only
`Gravitas.dll` in a copy of the original runner.

**Protocol.** Follow [sustained load](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery).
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
terminated in contact response. See [215](issue-tracker.md#grv-issue-215).

With direct entry, spatial HEAD missed 137 and 61 times. The planar
16,000-tick controls missed 421 times on HEAD and 73 with the hash.
Those launches were separated by other jobs and had different loads.
For a closer first-use check, set `GRAVITAS_STRATEGY_SOAK_CYCLES=3`
and rehearsal to zero. The first encounter improved in all six paired
comparisons (median physics 754 → 672 ms). Both builds still missed
a median of 20 ticks out of 64. Keep [first use](#early-combat) separate.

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
separate 64-cycle run after rehearsal. Use the [early combat](#early-combat)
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

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Start with `5527d590` and the same CI revisions, Windows x64 Release
runner and default JIT as the [512-body comparison](#sustained-melee-512).
Run HEAD first. Exclude the first 16,000-tick timing from comparisons
because it overlapped another .NET job. Use it to check work. Replace
only `Gravitas.dll` in a copy of the runner for the measured change.

**What the profile meant.** On HEAD, 331 of 2,095 hold samples landed
in `CalculateCullScore`. Across the trace, most of its samples returned
from monitor entry. Sampling there can overstate the cost. It does
not establish lock contention. The [pair dispatch contract](../site/guides/COLLISION_BROAD_PHASE.md#pair-culling)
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
same encounter on each launch when revisiting [early execution](#early-combat).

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

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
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
  both directions in the [mask](../site/guides/COLLISION_BROAD_PHASE.md#pair-culling)
  while each table fits its initial 32-slot scan budget. Count holes
  and keep the conservative fallback above that limit. A possible
  match still needs an exact check. At the clash and during pressure,
  64,688 separated candidates led to 2,850 exact partner checks
  instead of 14,582. All 2,166 nominations remained. Grouping targets
  in blocks of four, eight or sixteen added scratch and bounds work
  for little further gain.
- **Changing contacts.** The [spatial solver](../site/guides/COLLISION_RESPONSE.md)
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
under [early execution](#early-combat) before claiming a startup gain.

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

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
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
fell from 144.59 to 103.00 ms. Keep [first use](#early-combat) open.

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
under WSL passed 1,589 Release tests. The [spatial pool guard](benchmark-signal-hardening-backlog.md#grv-benchmark-063)
reported 24 B in ReleaseLean on both HEAD and the change. After a fresh
build of the change, all 1,583 tests passed twice. All 14 shared fixtures
matched across the four x64 lanes. ARM64 and NativeAOT were outside
this comparison. Local evidence is under `artifacts/melee-48c5309a/`.

<a id="melee-targeting"></a>

#### Synchronized melee targeting

**2026-12-30 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Reopen the [planar comparison](#planar-refinement) under the revised
[budget contract](#budget-contract). In its 28 pairs, scenario p99 rose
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
under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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

**NativeAOT control.** Use the [Windows x64 probe](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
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

**2026-12-31 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).**
Hold Gravitas at `896546c4`. Repeat the [targeting comparison](#melee-targeting)
with FixedMathSharp `13911fc0` and `fb518366`. On each revision compare
the committed runtime with the full proposal, including the projected
sphere change. Keep the runner and all other dependencies identical.
Use Windows x64 Release and default JIT. Rotate and reverse launch order
in fresh processes. Compare within each set before interpreting the
difference between scalar revisions.

One 512-body launch on `fb518366` without targeting exited during
candidate collection in the first verification world. Exclude the
incomplete set and repeat its order. [GRV-Issue-216](issue-tracker.md#grv-issue-216)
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

| [215 · 256 bodies](issue-tracker.md#grv-issue-215) | 16,000 ticks | 640 ticks |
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

| [216 · 512 bodies](issue-tracker.md#grv-issue-216) | 65-frame verifications |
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
comparison remains outstanding for [Phase 15](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).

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

Use the [synchronized shared front](../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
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
[distribution contract](../site/guides/COLLISION_BROAD_PHASE.md#active-partitions-and-pair-distribution).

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
and growth under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).
Under [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)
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
results provisional under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
and [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058).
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

**2026-12-31 · [058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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
[062](benchmark-signal-hardening-backlog.md#grv-benchmark-062) separate.

**Repeat checks.** In six fresh three-encounter pairs without pacing
at 1,024, physics rose from 2,149 to 2,213 ms and was slower in all
six. Eight further pairs reversed the mean (2,116 / 2,099 ms) with
11.07 / 10.98 billion main-thread cycles per process, but scenario
misses rose from 133 to 143. Across the 14 pairs, physics in encounters
two and three rose from 920 to 936 ms and was slower in 12. Scenario
misses in those encounters rose from 33 to 35. Keep this early
execution concern open under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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
`b8067cd0` under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).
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
six response passes and the host's runtime choices. Under [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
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

**[058](benchmark-signal-hardening-backlog.md#grv-benchmark-058) · Active.**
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
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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
[217](issue-tracker.md#grv-issue-217) for the payload, debugger
repeats and separate pooling checks. A separate committed NativeAOT
launch failed the [floor support gate](issue-tracker.md#grv-issue-218)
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

Close [217](issue-tracker.md#grv-issue-217) and
[218](issue-tracker.md#grv-issue-218) as **unreproduced on one machine**.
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
changing only the [PairVersion](../../src/Gravitas/CollisionHandling/Pairs/3D/CollisionPair.ReplayHash.cs)
input to 2 reproduced the fresh result exactly. The [pool count](../../src/Gravitas/Core/3D/Services/GravitasPhysicsService.ReplayHash.cs)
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
in [Phase 15](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15).
Local `artifacts/spatial-incidents-868d98b0/` contains `runs.csv`,
`logs.zip` with probe scripts and `windows-inputs.zip` with binaries,
symbols, hashes and launch instructions. All four extracted builds passed.

<a id="spatial-distribution-compilation"></a>

#### 2027-01-01 · Spatial distribution during startup

**Decision.** The owner provisionally accepted the combined dispatch
and solver revision for review. Keep [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061)
open through [Phase 10](#phase-10). Revisit before claiming startup
capacity or if late misses recur after rehearsal. Separate the paced
voxel sort on frame 47 from unpaced p99 on 16–18. The sustained
[058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)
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
source when dynamic layers ignore each other. The [trigger cases](../../tests/Gravitas.Tests/Partitions/SpatialTriggerWakeTests.cs)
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
with joints. The [joint test](../../tests/Gravitas.Tests/Constraints/Constraint3DStressTests.cs)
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

#### Remaining Phase 8 work

**2026-12-29 · Handoff.** GridForge [Phase 5](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#phase-5--measure-harden-and-hand-back)
completed standalone checks after the migration in `8948e50b`. The
[respawn investigation](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#formation-respawn)
separated recurring coverage allocations from first replacement growth.
Keep [distributed wake](#distributed-wake-closeout) at 1,024 and
[formation movement](#formation-layouts) at both 512 and 1,024 as controls.
The 500-actor
[combined host](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#combined-host-follow-up)
is deferred until the owner requests it. Phase 8 resumes with 058.
Its standalone control is recorded in the
[handoff](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#standalone-handoff).

Preserve `2654f197` and the [055 control](#regional-rotation).
The earlier sizes 8 and 16 varied **physical voxel dimensions**.
The [unit-world reference](../../tests/Gravitas.Benchmarks/SCENARIOS.md#unit-world-3d-reference)
at `e009af32` holds physical geometry fixed. Compare scan dimensions at
fixed storage and recheck sparse storage separately.

Use [Phase 9](#phase-9) to distinguish runtime effects from repeatable
physics work. Profile one factor at a time, checking instrumented runs
against uninstrumented controls. Separate commands, queries, motion,
partition refresh, narrow phase, response, CCD and host work.

1. **Dense melee ([058](benchmark-signal-hardening-backlog.md#grv-benchmark-058)).**
   Following the [dispatch comparison](#spatial-distribution-compilation),
   measure repeated lever,
   axis and mass checks separately from applying changed velocities
   in passes two through six. Compare the last approach, clash
   and following targeting tick at 1,024 with fixed recording capacity.
   Preserve exact per-pass work and challenge any reduction against
   contacts whose neighbors change spin. Retain ordinary holds,
   512 bodies and frames 75–76 and 82 as controls. Under
   [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061),
   compare thread cycles and background compilation on frames 24–28,
   34–52 and 83–105. Retain last holds 33, 97 and 161 and the next
   withdrawal. Recheck planar impact with
   and without listeners. Keep both fronts, the 256 and 512 controls
   and the early execution checks. Preserve command cadence,
   movement, strikes, support and all six passes. Sustained split
   or 1,024-body claims need matched longer workloads.

   Two related experiments follow spatial culling. Neither is a
   prerequisite for measuring supported capacity.

   - **Mixed pair hashing.** Measure processed-set probes on a dense
     cross-dimensional front with aligned and offset collider IDs.
     The ID spaces are independent. Equal IDs in the packed key all
     hash to zero with XOR. Compare the [planar hash](#sustained-melee-512)
     against the default before sharing a comparer. Keep the 3D and 2D
     halves in order, full-key equality, live pair order, callbacks,
     replay and warm allocations intact.
   - **Planar pair versioning.** The [planar comparison](#planar-refinement)
     screened a per-neighbor visit check. Checking live keys once also
     avoids building the queue and retains the existing processed set.
     Revisit replacing that set only if its probes still dominate. Account
     for rejected candidates with no retained pair, sleeping neighbors,
     expansion, recycled IDs and recursive callbacks. Verify the recorded
     processed count and ordered notifications. Require a benefit on both
     the short shared fight and sustained combat before adding state.
2. **Synchronized volleys ([059](benchmark-signal-hardening-backlog.md#grv-benchmark-059)).**
   Keep the [short and sustained controls](#early-combat) separate.
   Measure warmed launch, flight, impact and retirement at both sizes.
   Recount the 18,432 voxel visits in the [1,024-shot reference](#volley-density)
   alongside scan-cell visits and occupant checks. Reproduce the
   [coarse-voxel impact regression](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#physical-size-of-a-scan-cell)
   for both automatic and continuous policies. Keep candidate order, hit
   counts and recoil. Compare launch through retirement at 512 and 1,024,
   including [512-shot scheduling](#volley-impact-variation). Retain
   sustained 128-shot timing, [planar impacts](#planar-burst-impact),
   [circle](#planar-circle-sweeps), [static](#planar-static-collection)
   and [moving-target](#planar-relative-sweeps) controls.
3. **Replacement ([057](benchmark-signal-hardening-backlog.md#grv-benchmark-057)).**
   Compare host reuse and fresh construction under identical retirement,
   registration and query schedules. Check quiet frames after respawn,
   allocation at 20 Hz and recovery from whole and batched replacement.

Keep [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060) as an experimental control.
Repeat [both arena layouts](#first-gameplay-action) with synchronized
fire. Resume tuning only on a repeatable warm miss with matching work
and an identified phase. Retain the [hit ownership and CCD limit
questions](#arena-follow-ups). Reopen [053](benchmark-signal-hardening-backlog.md#grv-benchmark-053)
only on misses attributed to rotational candidate admission. Preserve
both origin layouts, strict separation thresholds, unresolved stops,
clipped motion, full turns, query stamps and
[solid containment](issue-tracker.md#grv-issue-204).

**Exit.** For each finding, record the owner and either a verified change
or a reason to defer with a reopening condition. Rerun the affected
boundary tiers, neighboring controls and soak after each candidate.
Require comparable work, quality, replay and warm allocations. For runtime
changes run the repository's focused and full validation, including
Release and ReleaseLean and applicable native replay checks. Keep
unverified platforms explicit. Record confirmed defects in the
[issue tracker](issue-tracker.md) and independent performance signals in the
[benchmark backlog](benchmark-signal-hardening-backlog.md).

<a id="phase-9"></a>

### Phase 9 — Runtime execution, warmup and scheduling

**2026-12-28 · Runtime comparison.** The earlier
[055](#partition-detachment) difference did not reproduce reliably.
A real budget problem remains. Even with normal tick pacing the public
loop regularly exceeded the physics allowance. For
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061), rehearsing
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

Use [sustained sessions](../../tests/Gravitas.Benchmarks/SCENARIOS.md#volley-compilation)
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

**Repeat allocations ([062](benchmark-signal-hardening-backlog.md#grv-benchmark-062)).** Check the
same standalone sources with eight cycles, no rehearsal, in a separate
allocation pass on each OS. Across cycles 2–8, NativeAOT added 15,120
physics bytes per spatial cycle at either size, 65,280 per arena cycle
and 2,448 per planar volley cycle relative to JIT. JIT spatial volleys and
arena allocated zero in these windows. Planar JIT still allocated 0–1,048 bytes per
repeat cycle. Ordered work and terminal hashes agreed. Exclude these
concurrent allocation probes from timing. Isolate callbacks before
assigning the difference to the physics runtime.

The [NativeAOT allocation plan](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#windows-allocation-baseline)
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

**Decision.** Return to [Phase 8](#remaining-phase-8-work). The [055 comparison](#sustained-crossing-cost)
separates rotation and membership changes after warmup. Keep
[061](benchmark-signal-hardening-backlog.md#grv-benchmark-061) open until
[Phase 10](#phase-10) checks startup, memory, pacing and gameplay headroom
in the actual host. No platform setting or supported population follows
from these short sessions.

<a id="phase-9--integrated-host-verification-and-guidance"></a>
<a id="phase-10"></a>

### Phase 10 — Integrated host verification and guidance

Repeat one RTS and one action boundary case in a downstream host when
available. Use the [horde combat workload](#horde-combat-and-scale-targets)
for the RTS trial. Compare the combined front with matched movement,
melee and no-fire controls. Verify progress, physical support, attacks,
hits, retirement and recovery under repeated waves. Retain both layouts
of the 128-player arena and the 64-player control for the action trial.

Keep the host responsible for the ordered loop. Include GridForge world
updates, Trailblazer movement where used, AI, combat, commands, hashing
and checkpoints at real cadences. Account for work inside physics once.
If scheduled hashing exhausts the reserve, bring forward the
[050](benchmark-signal-hardening-backlog.md#grv-benchmark-050) comparison from
[parity Phase 14](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14). Compare scripted and integrated inputs
and explain differences in actual work. Recheck [Phase 9](#phase-9)
loading options on the shipping runtime. Charge memory and loading time
for code rehearsal and reserved objects separately. Record late starts
alongside physics and end-to-end deadlines. Verify provider and consumer
revisions together and update downstream CI build and test pins after
upstream changes land.

**Exit.** Report tested limits by scene, rate, dimension, hardware and
quality settings. Give the last passing and first failing tiers, worst
stage, host reserve, remaining risks and next check. If a real host is
unavailable, leave its budget unverified and name the outstanding run.
Update [host guidance](../site/guides/WORKLOAD_TUNING.md) with verified
choices. Keep dated results here and reconcile tracker entries before
archiving. No release or packaging work is required.
