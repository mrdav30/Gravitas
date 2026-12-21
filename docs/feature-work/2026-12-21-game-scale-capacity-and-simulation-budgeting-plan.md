# Game-Scale Capacity and Simulation Budgeting

**2026-12-21 · Planned · Implementation has not started**

How many units can one strategy match move, bring into contact and wake
together? How many players can an action server support while projectiles,
movement and attacks compete for the same tick? Give hosts a measured
answer for a named scene, machine, tick rate and quality level. Report
the largest passing population tested, the first observed limit and the
work responsible for it. Leave room for the rest of the game.

Start with [Phase 1](#phase-1). Each phase is independently reviewable.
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
| [205](issue-tracker.md#grv-issue-205) | Planar strategy verification stops before frame 44 simulation. | Restore the workload before trusting planar timings. |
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

Reproduce [205](issue-tracker.md#grv-issue-205) before editing. Use the
[benchmark build and runner](../../tests/Gravitas.Benchmarks/SCENARIOS.md#running)
with `verify-strategy-2d` and `verify-strategy-3d` at 256 (omit the
count) and 1,024 actors. Keep the 8-unit spatial reference. Inspect
the effective speed cap, launch velocity and intended free travel before
the first collision. Compare a scene-only speed change against the original.

Recovery starts on frame 97, outside the verifier. Repeat both tiers
using [the strategy soak](../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
with `soak-strategy-2d` and `soak-strategy-3d`. Set
`GRAVITAS_STRATEGY_SOAK_CYCLES=1` for this smoke check only.

**Exit.** Both dimensions complete the 96-frame schedule at both sizes.
Verify projectile wall stops, query results, retirement and replacement,
encounter chains, repeatable replay and a recovery cycle. Preserve the
launch assertion and runtime defaults. Record any changed trace and why.
Close 205 only on its own evidence.

<a id="phase-2"></a>

### Phase 2 — One moving formation and its budget

Start with 256 planar units at 32 Hz. In one continuous play area, move
a formation from rest through a turn and a constrained passage, then
halt and regroup. Replay deterministic movement orders without requiring
a navigation library. Include selection and local targeting queries.
Compare with the same population asleep. Establish real progress, direction
changes, intended query hits and final occupancy before increasing scale.

**Exit.** Publish the first budget sheet, including first activation,
movement, congestion and recovery. Review the shared timing and observation
code against the unchanged 60 Hz controls. Repeat the route with spatial
support, gravity and floor contacts and explain any workload differences.

<a id="phase-3"></a>

### Phase 3 — Formation scale and mass wake-up

Run 256, 512, 1,024 and 2,048 units in pure 2D and 3D. Grow the map to
hold spacing constant first. Then vary frontage and spacing at fixed
population. Compare dispersed groups with a single shared bottleneck.
Command all units to march and verify that all are moving in the open
section. At the choke, measure actual throughput, stalls and local density.

Wake the same population together and in staggered cohorts. Repeat after
sleep and after retirement and respawn. Isolate first-use growth from
retained capacity. For [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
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
