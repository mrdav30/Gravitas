# Game-Scale Capacity and Simulation Budgeting

**Opened 2026-12-21 · Updated 2027-01-01 · Phase 8 active**

How large a zombie horde can converge on armed agents, fight under fire and
replace casualties while the game keeps up? Report the last passing
and first stressed populations, what limits them and how much time the
host has left. **Combined capacity is unverified.** Keep 1,024 active
combatants as the engineering target even if the first limit is lower.

## Closeout order

Follow [Active Coordination](feature-work-overview.md#active-coordination).
Phases 1–7 established isolated controls and Phase 9 established the
runtime comparisons. Bring the scripted battle forward from Phase 10
so it can guide Phase 8. The real host trial stays in Phase 10.

| Order | Objective | Evidence required for owner review |
| --- | --- | --- |
| 1 | [Stabilize the reference](#reference-and-validation) | A disposition for [063](benchmark-signal-hardening-backlog.md#grv-benchmark-063), verified dependency identities and reproducible controls. |
| 2 | [Measure the battle](#horde-combat-and-scale-targets) | Matched pursuit, melee, shooting and replacement in one world, including a scheduled hashing comparison. Identify the first limiting stage. |
| 3 | [Finish Phase 8](#remaining-phase-8-work) | Decide 058, 059 and 057 against the combined and isolated workloads. Bring the parity 050 investigation forward only when the measured impact warrants it. |
| 4 | [Finish Phase 10](#phase-10) | Strategy and action capacity matrix, first use and recovery decision for 061, host guidance and explicit limits on claims. |
| 5 | [Finish parity](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#closeout-order) | Diagnostics, scaling decisions and joint validation on the same candidate revisions. |

### Review and stopping rules

Before implementation, agree on the objective, workload, protected
controls, stop conditions and authorized repositories. Suggested local
branches are `work/capacity-baseline` for steps 1–2,
`work/dense-combat-capacity` for 058, `work/volley-and-replacement-capacity`
for the remaining battle costs, `work/host-capacity` for Phase 10 and
`work/dimensional-parity-closeout` for parity. Start each dependent objective at the accepted `develop`
revision. These names grant no permission to create branches or commit.
Follow [the contributor workflow](../../AGENTS.md#guidance-for-ai-agents)
for isolated work, checkpoint permissions and independent review.

Give progress updates through ordinary experiments. Review the whole
objective against its starting reference, including the cumulative effect
of small changes and any provider changes. Retain the pre-change comparison
for each regression. Escalate consequential contract or quality changes,
unresolved regressions and blockers immediately.

Stop when the agreed budgets hold across repeats. If successive changes
leave the boundary, quality and headroom unchanged, test the assumption
behind them before investing further. A profile rank alone cannot justify
more work. Record a verified fix, a measured boundary or a reasoned
no-change decision with the remaining gap, owner and evidence to reopen.
Where the evidence is inconclusive, leave the question open with a
specific next check. Only the user can accept a measured tradeoff.
Use the [tracker rules](benchmark-signal-hardening-backlog.md#intake-rules)
for dispositions. A closed investigation can still leave an unmet target.

## Reference and validation

**First task — [063](benchmark-signal-hardening-backlog.md#grv-benchmark-063)**

On Linux x64 compare the recorded ReleaseLean selection with the spatial
pool test alone in fresh uninstrumented processes. Reproduce on the cited
revision and check current HEAD. Locate the first allocating iteration,
pool misses and allocating caller in a separate pass. Keep the zero-byte
assertion and verify both profiles. Distinguish a library defect, a
measurement effect and an unreproduced incident. A passing rerun alone
cannot resolve the intermittent 24 B. Keep the 24,624 B startup variation
separate. Stop for a recurrence of the [planar](done/capacity-melee-evidence.md#planar-incident-checks)
or [spatial](done/capacity-melee-evidence.md#spatial-incident-checks)
failures or a replay mismatch.

**Proposed source comparison, 2027-01-01.** Record full commits and
loaded assembly identities before timing. These revisions are comparison
inputs. The combined graph still needs a build and adapter replay.

| Library | Gravitas reference | Trailblazer reference | Joint source candidate |
| --- | --- | --- | --- |
| Chronicler | `9cf9296f` | `9cf9296f` | `9cf9296f` |
| FixedMathSharp | `d35a8113` | `d35a8113` | `d35a8113` |
| SwiftCollections | `825ac4dd` | `825ac4dd` | `825ac4dd` |
| GridForge | `f5d025eb` | `cfb494fb` | `cfb494fb` |
| Gravitas | `192612c5` | `0a792ccd` | `192612c5` |
| Trailblazer and adapter | Outside the scripted reference | `4547fe2d` | `4547fe2d` |

Freeze the [Gravitas pins](../../.github/workflows/build-and-test.yml)
and [Trailblazer pins](https://github.com/mrdav30/Trailblazer/blob/4547fe2d38391102d316e3bf5aa1087c09b5eeb0/.github/workflows/build-and-test.yml)
separately. Change only GridForge in the Gravitas control, then change
only Gravitas in the adapter control. Compare each with its own reference.
Refresh the joint candidate for the final accepted revisions.
Use [isolated source builds](../../CONTRIBUTING.md#build-with-local-lsf-sources),
separate output trees and exclusive timing windows. Measure the original
and changed runtime against the same inputs. For a new workload, run the
same driver on the unmodified library before tuning. Record any unavailable
comparison. Leave dependency promotion, pins and publication to their owners.

**Ownership across the stack.** Keep navigation and the adapter with
Trailblazer. Route storage, tracing and resident scan findings to GridForge,
collection behavior to SwiftCollections, arithmetic to FixedMathSharp
and record encoding to Chronicler. Gravitas owns the simulation schedule
inside a step, physics, replay traversal and the scripted benchmark.
Reproduce provider costs independently and verify the effect in the
consumer before changing the comparison graph. The [planar tree decision](https://github.com/mrdav30/SwiftCollections/blob/develop/docs/feature-work/benchmark-signal-hardening-backlog.md#sc-benchmark-012)
covers query-heavy use. Measure replacement bursts separately if
registration dominates.

## Horde combat and scale targets

**Proposed scripted reference.** Use public APIs in one world per
launch. Start with spatial bodies on supported terrain and a matched
planar scene using its native movement and contact rules. Use scripted
intent so Gravitas can establish the scenario cost independently of
Trailblazer. Test agents fighting the horde and each other separately.
The GridForge 500-actor trial remains deferred.

Start at 32 Hz. Use 256 active combatants as the ordinary control,
512 as the primary target, 1,024 as the engineering target and 2,048
as a stress test where feasible. Add a smaller control if none pass.
Bracket a transition with neighboring sizes and investigate reversals.
Report each dimension and layout independently. A population counts
both sides. Record registered, awake, moving, in contact, attacking and
firing counts separately. Do not equate any of those counts with live
shots or simultaneous contacts.

1. **Freeze the scene.** Before timing, record the seed, team split,
   spawn slots, routes, front width, obstacle and support geometry, unit
   voxels and scan dimensions, speed limits, layers, materials and damage
   rules. Keep six solver passes. Reconcile the different world speed
   limits in [melee](../../tests/Gravitas.Benchmarks/Support/MeleeWorkload.cs)
   and [volleys](../../tests/Gravitas.Benchmarks/Support/VolleyWorkload.cs).
   Check actual travel and impacts so a clipped shot cannot look cheaper.
2. **Exercise one repeated wave.** Pursue across open ground, converge on
   a defended front, engage in sustained close combat under synchronized
   fire, retire casualties, admit replacements and return to idle.
   Repeat through a choke point. Require shots to interact with combatants.
   Vary density, sensing cadence, shot count and replacement rate one at
   a time. Retain synchronized bursts. A staggered schedule is a control.
3. **Advance once per tick.** Apply prior outcomes and ordered commands
   at a fixed boundary. Run `Simulate` then `LateSimulate` once. Resolve
   ordered observations, targeting and damage and queue next-tick changes.
   Give simultaneous hits a stable tie rule and prevent stale hits from
   transferring to a recycled registration. Freeze all cadences and
   rounding in simulation time before comparing builds.
4. **Validate useful work.** Check progress, support, nonpenetration
   tolerances, recoil, attack order, melee strikes, projectile hits and
   misses, casualties, retirement, refills and return to idle. Require
   actual engagement, damage and replacement in successive waves.
   Replay gameplay state including health, pending damage and replacements
   alongside the authoritative physics digest. Reject missing work,
   clipped or truncated queries and unexpected CCD stops.
5. **Attribute the cost.** Use matched movement-only, melee without
   fire, no-replacement and full battle cases. Keep the same commanded
   inputs wherever possible. Record changes in resulting work explicitly.
   Use a fixed replay of the retirement schedule when comparing fresh
   construction with reuse. Compare the same battle with scheduled
   hashing off and on. Record cadence, hash mode and tick alignment.
   Until a host supplies its cadence, label those runs as sensitivity
   tests. Measure hash alone on a fixed post-step state separately.

The existing [sustained runner](../../tests/Gravitas.Benchmarks/Support/SustainedRun.cs)
uses separate workloads. Its detailed and final replay observations
occur outside [step timing](../../tests/Gravitas.Benchmarks/Support/StrategyWorkload.cs).
Extend the scenario window through combat bookkeeping and any scheduled
gameplay digest. Keep diagnostic replay and profiling outside timing.
Assign the new schedule its own identity. No combined runner exists yet.

**Exit.** Deliver a reproducible scripted reference and a first capacity
matrix with the largest passing and nearest stressed tiers where measured.
Rank the stages by lost headroom, frequency and recovery. Record what
remains unassessed. Establish the next optimization from those results.

<a id="phase-8"></a>

## Remaining Phase 8 work

Use these investigations in order unless the combined measurement
identifies a different limiting stage. Recheck the boundary tiers,
neighboring controls and soak after each retained candidate.

| Signal | Decision and stopping condition |
| --- | --- |
| [058 · Dense melee](benchmark-signal-hardening-backlog.md#grv-benchmark-058) | Vary simultaneous contacts at fixed population. Separate approach, clash, hold and targeting. At 1,024 isolate repeated lever, axis and mass checks from velocity updates in passes 2–6. Retain changing spin, ordered responses, listeners on and off, both fronts and 256/512 controls in both dimensions. Report the sustainable contact density and first failing stage. |
| [050 · Scheduled hashing](benchmark-signal-hardening-backlog.md#grv-benchmark-050) | Measure with the first battle. If scheduled work consumes the reserve or causes a repeatable miss, bring [Phase 14A](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14a) forward before smaller optimizations. Otherwise retain the evidence for parity. Preserve the schema and ordered sections in every mode. |
| [059 · Synchronized volleys](benchmark-signal-hardening-backlog.md#grv-benchmark-059) | Rebaseline launch, flight, impact and retirement at 512 and 1,024 shots on the original range and under fire in the battle. Compare automatic and continuous policies at fixed geometry. Separate voxel visits, scan lookups and unique checks. Keep 128-shot and planar controls. Verify the range's 384/128 and 768/256 hits/misses and report battle outcomes independently. |
| [057 · Replacement](benchmark-signal-hardening-backlog.md#grv-benchmark-057) | Measure continuous churn, whole waves and batches. Separate retirement, construction, registration, next wake and recovery. Keep the original 2,048-body planar control, check 20 Hz allocations and repeat in both battle dimensions. Report sustainable replacement rate, burst limit, bytes and retained memory plateau. |

Keep distributed wake at 1,024, supported movement at 512 and 1,024
and off-center rotation as controls. Change scan dimensions at fixed
physical voxel size and storage layout. Check storage changes separately.
Use the [prior controls](done/capacity-reference-evidence.md#remaining-phase-8-work)
for counterexamples, registration orders, geometry and test recipes.
Mixed pair hashing and planar pair versioning stay optional until probes
dominate a representative workload. Keep [053](benchmark-signal-hardening-backlog.md#grv-benchmark-053)
and [060](benchmark-signal-hardening-backlog.md#grv-benchmark-060)
experimental. Preserve [arena follow-ups](done/capacity-arena-evidence.md#arena-follow-ups)
for glancing hit ownership, both firing orders and CCD limits.

**Exit.** Reconcile each decision with the tracker. Verify equivalent
work, physical quality, warm allocations and deterministic replay.
Run focused and full validation for runtime changes, including both
profiles and applicable native lanes. Keep unverified platforms explicit.
Use default JIT for routine comparisons. Check significant shared changes
on NativeAOT against its own baseline. Leave [062](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
with its queued owner unless a deployment decision or regression changes
its priority.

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
   retirement, physics, scheduled queries, combat and gameplay hashing.
   Compare to `1000 / Hz` minus the reserve for work outside this window.
   List what is excluded.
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
| Scripted battle, both dimensions | Full scenario | Pending | — | Pending reserve | — | — | Pending | Unassessed |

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

## Session requirements

Use [the soak protocol](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#soak-protocol).
For each selected boundary configuration, use at least two fresh
launches and 10,000 measured ticks per launch. Compare RTS at 20, 30
and 32 Hz over equal simulated time. At 500 seconds those runs need
10,000, 15,000 and 16,000 ticks respectively. Extend equally for
complete cycles. Use 60 Hz for action. Verify support,
sensing, shot lifetime and recoil through reuse. Compare first, middle
and last cycles, teardown and a fresh world. Check retained objects and
keep forced collections outside timing.

Require 1,000 observations of each stage used for sustained p99 decisions.
One 16,000-tick melee run has only 250 initial clashes. Extend comparable
runs or report counts and maxima for rare bursts. Keep per-launch results.
Separate direct entry, paced startup, unpaced diagnostics, the short
third-world checks and rehearsed steady play. Charge rehearsal time,
allocation and retained memory to loading. Stop for divergences, leaks
or lost work. Label uncertain boundaries when repeated launches disagree.

<a id="phase-9--integrated-host-verification-and-guidance"></a>
<a id="phase-10"></a>

## Phase 10 — Integrated host verification and guidance

Repeat one RTS and one action boundary case in a downstream host when
available. Use the [horde combat workload](#horde-combat-and-scale-targets)
for the RTS trial. Compare the combined front with matched movement,
melee and no-fire controls. Verify progress, physical support, attacks,
hits, retirement and recovery under repeated waves. Retain both layouts
of the 128-player arena and the 64-player control for the action trial.

Keep the host responsible for the ordered loop. Include GridForge world
updates, Trailblazer movement where used, AI, combat, commands, hashing
and checkpoints at real cadences. Account for work inside physics once.
Recheck [050](benchmark-signal-hardening-backlog.md#grv-benchmark-050)
at the host's actual cadence. Share any change to the decision with
[parity Phase 14](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14).
Compare scripted and integrated inputs and explain differences in work. Recheck [Phase 9](#phase-9)
loading options on the shipping runtime. Charge memory and loading time
for code rehearsal and reserved objects separately. Record late starts
alongside physics and end-to-end deadlines. Verify provider and consumer
revisions together. Hand off any proposed CI pin changes separately.

For [061](benchmark-signal-hardening-backlog.md#grv-benchmark-061),
compare paced direct entry with representative rehearsal on a disposable
world. Record loading cost, first encounter and later holds. The
[provisional tradeoff](done/capacity-signal-evidence.md#grv-benchmark-061)
at 1,024 spatial bodies raised paced physics misses from 907 to 973
across 20 launches. Two scenario misses moved to later encounters.
Unpaced p99 rose from 90.29 to 96.65 ms and reversed on repeat.
Recheck frames 16–30, 33, 47, 75–76, 81–82, 97 and 161 on the original
melee schedule. Match events in the new battle by gameplay stage.
Investigate any recurrence after rehearsal or spread to later encounters.
Keep unpaced opening tails separate. Leave compilation and warmup policy
with the host.

**Exit.** Report tested limits by scene, rate, dimension, hardware and
quality settings. Give the last passing and first failing tiers, worst
stage, host reserve, remaining risks and next check. If a real host is
unavailable, leave its budget unverified. Keep 061 open under Gravitas
even if the plan is archived. Record the missing workload and cadence
and repeat direct entry and rehearsal when the host is available.
Update [host guidance](../site/guides/WORKLOAD_TUNING.md) with verified
choices. Keep dated results here and reconcile tracker entries before
archiving. No release or packaging work is required.

## Evidence index

Historical timings describe the recorded sources and hardware. Use
[this plan](#closeout-order) and the [tracker](benchmark-signal-hardening-backlog.md)
for current priorities.

| Phase | Reference and controls |
| --- | --- |
| <a id="phase-1"></a>1 | [Strategy reference](done/capacity-reference-evidence.md#phase-1) |
| <a id="phase-2"></a>2 | [Formation movement](done/capacity-reference-evidence.md#phase-2) |
| <a id="phase-3"></a>3 | [Distributed wake and replacement](done/capacity-reference-evidence.md#phase-3) |
| <a id="phase-4"></a>4 | [Melee](done/capacity-reference-evidence.md#phase-4) |
| <a id="phase-5"></a>5 | [Projectile volleys](done/capacity-reference-evidence.md#phase-5) |
| <a id="phase-6"></a>6 | [Arena](done/capacity-reference-evidence.md#phase-6) |
| <a id="phase-7"></a>7 | [Sustained sessions](done/capacity-reference-evidence.md#phase-7) |
| 8 | [Phase 8 controls](done/capacity-reference-evidence.md#phase-8) |
| <a id="phase-9"></a>9 | [Compilation and rehearsal](done/capacity-startup-evidence.md#phase-9) |
| <a id="regional-rotation"></a>Control | [Off-center motion](done/capacity-movement-evidence.md#regional-rotation) |
| <a id="formation-layouts"></a>Control | [Supported movement](done/capacity-movement-evidence.md#formation-layouts) |
| <a id="distributed-wake-closeout"></a>Control | [Mass wake-up](done/capacity-movement-evidence.md#distributed-wake-closeout) |
| <a id="melee-targeting"></a>Control | [Targeting](done/capacity-melee-evidence.md#melee-targeting) |
| <a id="early-combat"></a>Control | [Early execution](done/capacity-startup-evidence.md#early-combat) |
| <a id="spatial-distribution-compilation"></a>Control | [Spatial dispatch and solver](done/capacity-melee-evidence.md#spatial-distribution-compilation) |

### Investigation records

- [Movement, rotation and partition membership](done/capacity-movement-evidence.md)
- [Multiplayer arena](done/capacity-arena-evidence.md)
- [Projectile volleys and continuous collision detection](done/capacity-volleys-evidence.md)
- [Dense melee and contact response](done/capacity-melee-evidence.md)
- [Runtime compilation, scheduling and rehearsal](done/capacity-startup-evidence.md)
- [Signal history and reproduction steps](done/capacity-signal-evidence.md)
