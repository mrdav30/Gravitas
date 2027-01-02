# Game-Scale Capacity and Simulation Budgeting

**Completed 2027-01-02 · Opened 2026-12-21 · Scripted physics workloads**

Keep **512 combatants as the primary control and 1,024 as the engineering
target**. A thousand fighters can move without all making contact at once.
When the front compresses, the number of simultaneous contacts affects
how much of the tick remains for firing, replacement and other work.
The densest front still exceeds the physics budget. Whole-game capacity
remains unverified.

<a id="closeout-order"></a>

## Capacity decisions

The Windows x64 Release comparisons below used an i7-9700K. The strategy
screen allowed 10 ms for physics inside 31.25 ms at 32 Hz. The arena and
distributed wake screens allowed 5 ms inside 16.67 ms at 60 Hz. The scenario
used the full interval, with no external reserve. A passing stage says
nothing about unmeasured work. See the [budget contract](#budget-contract)
and [phase records](#evidence-index) for the exact workloads.

| Workload | Measured result | What would justify another pass |
| --- | --- | --- |
| [Distributed wake](#distributed-wake-closeout) and [off-center rotation](#regional-rotation) | With up to 128 awake among 1,024 actors, two wake sessions had 0 and 6 scenario misses in 10,240 ticks each. In the separate 32 Hz rotation test all 192 synchronized crossings fit, with one physics miss in 384 steps without departures. | Repeat if wake allocations recur or crossing scan boundaries becomes a recurring cost. |
| [Supported 3D movement](#formation-layouts) | On unit voxels with default scans, 512 missed 0/768 physics ticks and 1,024 missed 6/768. Passage p99 reached 10.16 ms at 1,024. | Reopen for recurring support or membership cost. Keep physical voxel size fixed when testing scan dimensions. |
| [Dense melee](#phase-8) | At 512 fighters and 892 contacts, 3D occasionally exceeded 10 ms. At 1,024 fighters, both dimensions exceeded budget with 1,788 contacts. Lighter fronts at 1,024 cleared all 320 initial clashes at 1,280 pairs in 2D and 768 in 3D. | Reopen if the game requires the denser front or a solver change warrants a matched comparison. |
| [Replacement](#replacement-and-volley-decisions) | With reuse, 2,048 planar formation actors cleared both 10,240-tick runs at 32 Hz. In spatial combat 48 arrivals at 512 cleared all 320 refills. At 1,024, 96 arrivals missed 34/320. | Repeat for larger turnover, changed contact response or renewed warm allocations. |
| [Synchronized fire](#replacement-and-volley-decisions) | After eight waves the spatial range missed 0/304 impacts at 512 shots and 66/304 at 1,024. A later 512 comparison missed 3/192. Neither result admits [packed ranks](capacity-melee-evidence.md#packed-receiver-handoffs). | Reopen for larger bursts, loss of reserve or a requirement to fire into compressed ranks. Preserve recoil and impact limits. |
| [Action arena](#arena-boundary) | The 64-player layouts cleared both screens in the original short comparison. At 128, spatial objective impacts still exceeded 5 ms after rehearsal. | Retest both layouts and firing orders if a repeatable warm miss appears or sensing and hit ownership change. |
| [Startup and scheduled hashing](#phase-10) | The median rehearsed 3D refill at 1,024 fell from 30.47 to 15.40 ms with a digest every eighth tick. Direct entry still missed deadlines. | Recheck timing when changing deployment, digest cadence or contact density. |

### Scope and remaining checks

- **Gravitas.** The [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
  owns individual decisions. Retain [053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053),
  [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060) and
  [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061) as
  Experimental. [NativeAOT Phase 2](../2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#phase-2--locate-the-repeat-allocations)
  owns repeat allocations under 062, including Mixed steps.
- **Parity verification.** [Phase 13](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-13)
  is next. Reuse [050](capacity-signal-evidence.md#scheduled-replay-cost)
  in Phase 14. [Phase 15](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-15)
  owns the final source graph, adapter and native checks, and the independent
  Windows incident checks or explicit risk acceptance. Stop for replay
  divergence, lost work or a recurring incident.
- **Future host.** Use the [integration handoff](#future-integration-handoff)
  when a game loop exists. The combined Trailblazer trial stays deferred
  until requested. [Active Coordination](../feature-work-overview.md#active-coordination)
  sets the current work order.

### Reading the comparisons

The original reference at `7d4f90b0` failed the planar strategy check.
[Phase 1](capacity-reference-evidence.md#phase-1) restored the speed limit
and projectile checks. The [shared scan-cell migration](capacity-movement-evidence.md#regional-rotation)
changed partition ownership and [receiver fixes](capacity-melee-evidence.md#post-merge-impact-and-coverage-check)
changed physical outcomes. Compare matched workloads within each record.
A single speedup over the entire development period would mix different
work, providers and quality checks.

The final scheduled-hash comparison used `49e28af4` and the change
committed as `a36e9576`. At archive review, `cc868eaa` had also changed
diagnostics and the CI references to FixedMathSharp `b0fea6f0`,
SwiftCollections `79c152a3`, GridForge `13856c3a` and Chronicler
`e9b08863`. The measurements and adapter checks below apply to their
recorded revisions. No capacity or release certification follows for
that later graph.

## Reference and validation

**[063 resolved](../benchmark-signal-hardening-backlog.md#link-pool-first-use).**
The Linux guard charged deferred generic initialization to steady reuse.
Keep the zero-byte checks and isolate each fixture on any recurrence.
Keep the 24,624 B startup variation separate from the earlier
[2,752 B spatial clash](capacity-reference-evidence.md#phase-4) and
[1,864 B march](capacity-reference-evidence.md#phase-5) differences.
Gravitas retains these first-use observations under 061. Trace the
allocating operation if the variation recurs or persists after warmup. Stop for a recurrence of the [planar](capacity-melee-evidence.md#planar-incident-checks)
or [spatial](capacity-melee-evidence.md#spatial-incident-checks)
failures or a replay mismatch.

**Verified source comparison, 2027-01-01.** Isolated Windows x64 builds,
with loaded assembly identities checked against source outputs. The
battle uses the Gravitas reference. The joint graph checks compatibility.

| Library | Gravitas reference | Trailblazer reference | Joint source candidate |
| --- | --- | --- | --- |
| Chronicler | `9cf9296f` | `9cf9296f` | `9cf9296f` |
| FixedMathSharp | `d35a8113` | `d35a8113` | `d35a8113` |
| SwiftCollections | `825ac4dd` | `825ac4dd` | `825ac4dd` |
| GridForge | `f5d025eb` | `cfb494fb` | `cfb494fb` |
| Gravitas | `f8dbb9ba` | `0a792ccd` | `f8dbb9ba` |
| Trailblazer and adapter | Outside the scripted reference | `baad2ba3` | `baad2ba3` |

Freeze the [Gravitas pins](https://github.com/mrdav30/Gravitas/blob/f8dbb9ba374a540fdd22488f66535488456c464e/.github/workflows/build-and-test.yml)
and [Trailblazer pins](https://github.com/mrdav30/Trailblazer/blob/baad2ba3dffdb9c566dd87bfc7d5b10e44d18e47/.github/workflows/build-and-test.yml)
separately. Change only GridForge in the Gravitas control, then change
only Gravitas in the adapter control. Compare each with its own reference.
Refresh the joint candidate in parity Phase 15 for the final accepted revisions.
Use [isolated source builds](../../../CONTRIBUTING.md#build-with-local-lsf-sources),
separate output trees and exclusive timing windows. Measure the original
and changed runtime against the same inputs. For a new workload, run the
same driver on the unmodified library before tuning. Record any unavailable
comparison. Leave dependency promotion, pins and publication to their owners.

**Control results.** On `f8dbb9ba`, the 512 and 1,024 shared melee
checks matched for 65 frames in each dimension. The spatial 512-shot
continuous range matched for 136 frames (768 hits, 256 misses across
two volleys). Swapping GridForge alone preserved both 512 melee traces
and work. Each of the
three Gravitas / GridForge combinations passed 15 replay checks per
profile with identical captures across 14 fixtures and 79 frames.
Trailblazer `baad2ba3` passed 348 Release and 324 ReleaseLean adapter
tests before and after changing only Gravitas. The same controlled
comparisons passed on `4547fe2d`, whose own workflow pins older libraries.
These checks ran under shared load and establish correctness only.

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

The following protocol defines the comparison and future acceptance
criteria. Results below identify the cases actually measured.

**Scripted reference.** Each match runs in one world using public APIs.
Two equal teams close on fixed routes. Both strike and only defenders
shoot. Spatial bodies use supported terrain. The matched planar scene
uses native movement and contacts. Leave asymmetric horde sizes,
fire from both sides, Trailblazer navigation and the GridForge
500-actor trial for separate checks.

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
   rules. Keep six solver passes. Use the battle's 128 units/s cap when combining
   the different speed limits in [melee](../../../tests/Gravitas.Benchmarks/Support/MeleeWorkload.cs)
   and [volleys](../../../tests/Gravitas.Benchmarks/Support/VolleyWorkload.cs).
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
   Check identical retirement and replacement frames when comparing
   fresh construction with reuse. Compare the same battle with scheduled
   hashing off and on. Record cadence, hash mode and tick alignment.
   Until a host supplies its cadence, label those runs as sensitivity
   tests. Measure hash alone on a fixed post-step state separately.

### Scripted battle baseline

**2027-01-01 · Initial screen.** In the 1,024-combatant open 3D battle,
physics exceeded 10 ms on every replacement tick across 24 waves.
The initial clash crossed that line twice. The [follow-up](capacity-volley-and-replacement-evidence.md#replacing-actors) separates combat response from
construction and registration.

[Run the battle](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#scripted-horde-battle-at-32-hz)
with the Gravitas reference above and the `26b6e1fa` driver. Windows x64,
i7-9700K, High performance, SDK 10.0.405, .NET 10.0.16, Release, default
JIT. Use `reuse`, two 64-tick waves, two fresh replay processes per
schedule and four fresh timed processes per row in off/on/on/off order.
Rehearse 264 frames for measurement only. Repeat the complete 3D 256
open block after overlapping validation (original physics misses 4 / 2).
The choke halves the front, shots and turnover. Use `deep` to separate
funneling from load.

Each cell compares digest off / on except the last, which shows the two
on-run medians. Times are milliseconds. The scheduled physics and roster
digest runs every eighth tick, including replacement and excluding impact.
No external host reserve was deducted. All 6,144 scenario ticks fit
31.25 ms. The worst left only 2.25 ms for the rest of the game.
Work and terminal state matched replay in all 48 measurements. Repeat
replays matched, and scheduling the digest preserved frame states and
counts. Physics and scenario allocated zero measured bytes in wave two.
All 24 schedules matched across Release and ReleaseLean on Windows x64.
An initial choke mismatch came from a stale incremental Lean build.
Verify the driver source checksums in both PDBs before comparing profiles.

| Scene | Physics over 10 ms per 256 | Peak physics | Peak scenario | Digest medians |
| --- | ---: | ---: | ---: | ---: |
| 2D 256 open | 0 / 0 | 4.27 / 5.26 | 4.33 / 5.29 | 0.980/1.658 |
| 2D 256 choke | 0 / 0 | 3.32 / 2.11 | 3.90 / 2.70 | 0.977/0.945 |
| 2D 512 open | 2 / 0 | 13.14 / 6.58 | 15.70 / 6.65 | 2.104/2.218 |
| 2D 512 choke | 0 / 0 | 6.08 / 4.39 | 6.18 / 4.58 | 2.111/2.032 |
| 2D 1,024 open | 4 / 4 | 25.46 / 20.80 | 25.71 / 20.91 | 5.105/4.746 |
| 2D 1,024 choke | 2 / 2 | 16.64 / 16.67 | 16.73 / 16.73 | 5.358/4.378 |
| 3D 256 open | 2 / 4 | 12.31 / 13.98 | 12.58 / 16.72 | 2.109/2.093 |
| 3D 256 choke | 0 / 0 | 5.25 / 5.95 | 5.43 / 9.78 | 3.619/1.940 |
| 3D 512 open | 4 / 4 | 16.01 / 12.48 | 16.37 / 16.21 | 3.405/3.445 |
| 3D 512 choke | 1 / 2 | 10.24 / 10.84 | 10.49 / 14.34 | 3.226/3.287 |
| 3D 1,024 open | 9 / 4 | 18.15 / 13.12 | 19.48 / 27.70 | 9.754/9.791 |
| 3D 1,024 choke | 4 / 2 | 13.26 / 11.98 | 13.56 / 29.00 | 10.323/9.601 |

**Repeat check.** Two fresh open launches at each size, 520 rehearsal
frames, 12 waves each, hashing off. All 6,144 scenario ticks fit and
there were no measured allocations after wave one. Work and terminal
state repeated. The short runs expose early costs even at 256 in 3D.
They cannot establish a reliable physics boundary or sustained tails.

| Open | Physics misses per 1,536 | Physics p99 by launch (ms) | Peak scenario (ms) | First wave scenario bytes per launch |
| --- | ---: | ---: | ---: | ---: |
| 2D 512 | 0 | 3.93 / 4.87 | 6.65 | 1,251,448 |
| 2D 1,024 | 3 | 4.97 / 5.74 | 19.57 | 2,485,632 |
| 3D 512 | 3 | 7.01 / 6.92 | 11.24 | 2,679,296 |
| 3D 1,024 | 98 | 14.66 / 12.37 | 29.10 | 5,293,024 |

Planar misses were all impacts. Spatial 512 missed once each at strike,
withdrawal and settling. Spatial 1,024 missed 72 then 26 times, up to
four in a row.

At 1,024 in 3D, 128 shots produced 96 hits, 32 misses and 96 replacements
per wave. Physics medians by launch were 13.04 / 12.09 ms at refill,
10.59 / 9.91 at impact (14 misses) and 7.31 / 6.62 at clash. Settling
also missed 19 times. See the [fixed-fire comparison](capacity-volley-and-replacement-evidence.md#replacing-actors) for retirement,
arrival and recovery.

**Quality limit.** At 128, both `packed reuse digest` controls stopped
on frame 29 at the configured 64 CCD handoffs. The [packed stress probe](capacity-volley-and-replacement-evidence.md#packed-stress) follows handoffs
through additional receiver motion. The ordinary ranks leave a 1/16-unit gap.

**Hash sensitivity (050).** In one two-wave open stress run per setting
at 2,048 (136 rehearsal frames), 3D scenario misses rose from 6 to 20
and peaks from 63.71 to 91.97 ms. Peak backlog rose from 35.40 to
84.88 ms with 31.85 ms outstanding at the end. Planar misses held at
two, peaks 55.94 / 34.33 ms. Repeat before attributing the difference.

For a separate diagnostic, freeze `open reuse off` after frame 32
(refill) or 72 (idle). Warm `ComputeReplayHash` 40 times and time 64
calls without changing state. Repeat in reverse size order in fresh
processes. Hashes held with zero measured bytes. Refill medians at 1,024
were 5.25–5.57 ms planar and 12.29–13.46 spatial. At 2,048 they reached
19.99–20.37 and 51.88–52.11 ms respectively. Even idle 3D hashing cost
48.40–52.18 ms there. This measures physics alone on fixed state.
The [scheduled comparison](#phase-10) triggered the 050 investigation.
Keep these earlier results as the pre-change reference.

**Limits of the baseline.** The later [startup and digest checks](#phase-10)
cover cold entry and two waves with a periodic read. The longer battle
controls used hashing off. Before claiming a sustained battle tier, the
host must repeat adjacent populations, align the digest with impact as
well as refill and check retained memory through repeated waves. Use the
[session requirements](#session-requirements) and include actual navigation,
AI, networking and a declared reserve.

<a id="phase-8"></a>

<a id="remaining-phase-8-work"></a>

## Phase 8 decisions

**2027-01-01.** Close [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
at a [measured boundary](capacity-melee-evidence.md#dense-combat-boundary).
Keep 512 fighters as the reference and 1,024 as the target. At 512,
892 actor contacts left room at the 10 ms physics screen, with
occasional spatial overruns. At 1,024, 1,788 contacts stressed the
planar clash and the spatial approach, clash and pressure ticks.
At 1,024 with unchanged attack demand, all 320 clashes fit at 1,280
pairs in 2D and 768 in 3D. The next tested densities missed 26 of
410 clashes at 1,536 pairs in 2D and 23 of 410 at 1,280 in 3D.
Even the lighter fronts had isolated scenario misses outside the clash.
Reopen if the game needs this density, the control loses reserve
or a solver change can materially reduce the measured gap.

[Packed ranks](capacity-melee-evidence.md#packed-receiver-handoffs)
remain outside the verified range. [GRV-Issue-220](../issue-tracker.md#grv-issue-220)
corrects cumulative per-body impact accounting. The queue still
exhausts its allowance with genuine receiver motion pending. Keep
the existing limits and recoil checks. Revisit when a host requires
firing into compressed ranks.

The [post-merge check](capacity-melee-evidence.md#post-merge-impact-and-coverage-check)
found the same repeated voxel copies before and after the receiver
corrections. Keep the corrections. Use the GridForge range API for
single dense rectangular grids in slot zero and retain exact coverage
on all layouts. The isolated frame 413 stall did not repeat. Keep
the 058 and 059 boundaries unchanged. Retain the [startup comparisons](capacity-startup-evidence.md#first-actions-and-later-encounters)
under 061. Recheck the first eight 512-shot volleys at host cadence
and the NativeAOT frame 9 collection after disposable rehearsal.
Separate the first move's 1.65 MB of physics allocation from repeat
wave costs. Revisit if the host loses reserve or misses deadlines
repeatedly, even when total physics time improves.

The [dense hex check](capacity-melee-evidence.md#dense-hex-coverage-before-phase-10)
extends direct 3D partition refresh to both hex orientations on one
dense grid in slot zero. Keep the resident trace for sparse grids
and overlays. These moving formations exercise partition refresh
separately from the 058 and 059 capacity boundaries.
The [movement check](capacity-startup-evidence.md#first-movement-on-hex-grids)
covers the first 512-body move, automatic probes and smaller rectangular
and sparse controls. Keep the first two 512-shot waves separate from
later impacts under [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

**[Phase 10 handoff](#phase-10).** Keep the original 058 startup
schedule with 061. The scheduled hash comparison triggered an early
check for [050](../benchmark-signal-hardening-backlog.md#grv-benchmark-050).
Preserve schema and section ordering across modes.

Keep distributed wake at 1,024, supported movement at 512 and 1,024
and off-center rotation as controls. Change scan dimensions at fixed
physical voxel size and storage layout. Check storage changes separately.
Use the [prior controls](capacity-reference-evidence.md#remaining-phase-8-work)
for counterexamples, registration orders, geometry and test recipes.
Gravitas can revisit planar pair versioning or Mixed candidate-set hashing
if probes dominate a representative fight. Compare aligned and offset IDs
before changing the Mixed comparer. This is separate from replay hashing. Keep [053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053)
and [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060)
experimental. Preserve [arena follow-ups](capacity-arena-evidence.md#arena-follow-ups)
for glancing hit ownership, both firing orders and CCD limits.

**Checks on reopening.** Verify equivalent
work, physical quality, warm allocations and deterministic replay.
Run focused and full validation for runtime changes, including both
profiles and applicable native lanes. Keep unverified platforms explicit.
Use default JIT for routine comparisons. Check significant shared changes
on NativeAOT against its own baseline. Leave [062](../2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
with its queued owner unless a deployment decision or regression changes
its priority.

### Replacement and volley decisions

**2027-01-01.** Close 057 and 059 at measured limits. Retain 512 as
the control and 1,024 as the target. Use the [comparison protocol and results](capacity-volley-and-replacement-evidence.md)
to check future changes.

- **057.** Reusing 2,048 planar fighters removed repeat replacement
  allocations. In the spatial battle, 48 arrivals every two seconds
  at 512 fit all 320 refills. At 1,024, 96 arrivals exceeded 10 ms on
  34 of 320 refills. A separate instrumented comparison missed 71/320
  on each build. This sets a limit without establishing a refill speedup.
  Recheck after changes to contact arithmetic or churn.
- **059.** The spatial range missed 3 of 320 impacts at 512, all during
  startup. At 1,024, misses fell from 320 to 79. On `050e7cf3` the last
  152 waves of each launch accounted for 0/304 and 66/304 respectively.
  In the [later dense hex comparison](capacity-melee-evidence.md#dense-hex-coverage-before-phase-10)
  512 shots missed 1 → 3 impacts in waves 9–24 over 12 launches with
  no scenario misses. Keep the larger burst
  outside the passing tier. Reopen for greater demand or lost reserve.
- **061 is experimental.** The owner accepted the [startup tradeoff](capacity-volley-and-replacement-evidence.md#final-volley-check)
  for review. Retain the original comparison. At 512 the early impact median
  rose 0.80 ms despite fewer misses. At 1,024 early scenario p99 rose
  1.03 ms and misses rose from eight to ten across 14 launches.

<a id="arena-boundary"></a>

### Action arena at 60 Hz

The [short screen](capacity-reference-evidence.md#phase-6) protected 64
players in both dimensions and layouts. In the [original 128-player soak](capacity-reference-evidence.md#action-at-60-hz)
the spatial objective peaked at 76.92 ms on impact. The extra stall
remains unexplained. In the [later comparison](capacity-arena-evidence.md#arena-box-sphere)
each build missed the 5 ms physics allowance once in 440 warmed impacts.
All 39,600 later scenario ticks per build fit. The impact count falls
short of the 1,000 samples required for a sustained stage p99 decision.

The [paced check](capacity-startup-evidence.md#direct-entry-and-representative-rehearsal)
also caught a 33.42 ms tick and four late finishes in the rehearsed
128-player planar dispersed scene. Two further pairs cleared the interval.
Gravitas retains [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060)
for repeat warm losses. Keep direct entry and rehearsal with 061.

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

Follow [Workload and Tuning](../../site/guides/WORKLOAD_TUNING.md#set-the-host-budget).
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

For new comparisons retain the scene, build, host, stage and window
alongside the measurements below. The integrated host window has no
samples or agreed reserve in this investigation.

## Measurement rules

- Start from the [strategy scenarios](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-2d-strategy-workload)
  and [shared step](../../../tests/Gravitas.Benchmarks/Support/StrategyWorkload.cs).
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

**Evidence available.** [Phase 7](capacity-reference-evidence.md#verification-and-limits)
recorded 459,240 measured ticks in 37 launches. All sessions recovered
their backlog. The [original formation runs](capacity-reference-evidence.md#replacing-a-sleeping-army)
disagreed on the 32 Hz march and overlapped other work at 30 Hz.
The later [reuse comparison](capacity-volley-and-replacement-evidence.md#replacing-actors)
cleared the 32 Hz screen. Its 20 and 30 Hz checks were short. Repeat
isolated equal-duration sessions before choosing between those rates.
Keep the [formation](capacity-movement-evidence.md#formation-layouts)
and [melee](capacity-melee-evidence.md#dense-combat-boundary) retention
checks separate from host memory usage.

**Protocol for a sustained claim.**

Use [the soak protocol](2026-10-06-evolving-game-capacity-and-soak-plan.md#soak-protocol).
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

<a id="phase-10--integrated-host-verification-and-guidance"></a>

## Phase 10 — Scripted startup and recovery

**2027-01-02 · [Scripted comparison](capacity-startup-evidence.md#phase-10).**
On Windows x64 at `dd969b5b`, compare direct entry and optional
rehearsal in fresh processes. The [runner](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#measure-startup-at-the-simulation-rate)
can now pace a match from frame 1 or 9. Report start delay and finish
overrun separately from elapsed time. No library policy changed.

- **Strategy at 32 Hz.** Keep 512 as the primary control. In the 3D
  battle one disposable cycle cleared all scenario deadlines across
  two launches. With four practice cycles the first refill still took
  11.48–12.52 ms of physics. At 1,024, every rehearsed 3D melee
  approach immediately before contact and every initial clash exceeded
  10 ms. Rehearsal cleared the 31.25 ms interval but left that
  [density limit](#phase-8) intact. The 512-shot control cleared all
  16 rehearsed impacts. At 1,024 shots 13 exceeded the physics cap
  and one exceeded the full interval.
- **Action at 60 Hz.** At 128 players on the spatial objective, practice
  through the first respawn still left both first impacts over 16.67 ms.
  A full cycle cleared all 720 scenario deadlines across two launches.
  Both first impacts still exceeded the 5 ms physics allowance. Retain
  both layouts, sizes and firing orders when changing the host.
- **Deployment.** Test one representative cycle first on default JIT.
  Charge it to loading and compare later holds before extending it.
  Start with direct entry on NativeAOT. The spatial battle collected
  an extra generation by first movement after rehearsal. Keep repeat
  allocations with [062](../benchmark-signal-hardening-backlog.md#grv-benchmark-062).

**2027-01-02 · [Scheduled replay hashing](capacity-signal-evidence.md#scheduled-replay-cost).**
The [original screen](capacity-startup-evidence.md#scheduled-hashing)
missed three of four second refills at 1,024 spatial fighters. Pair
searches and synchronous compilation both contributed. On `49e28af4`
versus the revised writers the median full tick fell from 30.47 to
15.40 ms across four rehearsed pairs. The same tick at 512 fell from
8.57 to 7.74 ms across two pairs. Both builds met all 512 scenario
deadlines at 1,024. Two revised ticks exceeded the 10 ms physics allowance.
Keep the [melee and replacement limits](#remaining-phase-8-work).

**Physics scope.** The [scripted startup and recovery runs](capacity-startup-evidence.md#phase-10)
complete the engine check for [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).
Keep it Experimental. Reopen on repeated losses after rehearsal, reduced
sustained reserve or a new reproducible physics cost in integration.
No whole-game capacity claim follows. Keep the combined Trailblazer trial
deferred until requested.

### Future integration handoff

Repeat one RTS and one action boundary
case when a downstream host is available. Use the [horde combat workload](#horde-combat-and-scale-targets)
for the RTS trial. Compare the combined front with matched movement,
melee and no-fire controls. Verify progress, physical support, attacks,
hits, retirement and recovery under repeated waves. Retain both layouts
of the 128-player arena and the 64-player control for the action trial.

Keep the host responsible for the ordered loop. Include GridForge world
updates, Trailblazer movement where used, AI, combat, commands, hashing
and checkpoints at real cadences. Account for work inside physics once.
Recheck [050](../benchmark-signal-hardening-backlog.md#grv-benchmark-050)
at the host's actual cadence. Share any change to the decision with
[parity Phase 14](../2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14).
Compare scripted and integrated inputs and explain differences in work. Recheck [Phase 9](#phase-9)
loading options on the shipping runtime. Charge memory and loading time
for code rehearsal and reserved objects separately. Record late starts
alongside physics and end-to-end deadlines. Verify provider and consumer
revisions together. Hand off any proposed CI pin changes separately.

For [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061),
compare paced direct entry with representative rehearsal on a disposable
world. Record loading cost, first encounter and later holds. The
[provisional tradeoff](capacity-signal-evidence.md#grv-benchmark-061)
at 1,024 spatial bodies raised paced physics misses from 907 to 973
across 20 launches. Two scenario misses moved to later encounters.
Unpaced p99 rose from 90.29 to 96.65 ms and reversed on repeat.
Recheck frames 16–30, 33, 47, 75–76, 81–82, 97 and 161 on the original
melee schedule. Match events in the new battle by gameplay stage.
Investigate any recurrence after rehearsal or spread to later encounters.
Keep unpaced opening tails separate. Leave compilation and warmup policy
with the host.

## Evidence index

These records preserve the historical comparisons and their limitations.
Use [Workload and Tuning](../../site/guides/WORKLOAD_TUNING.md) for host
guidance and the [tracker](../benchmark-signal-hardening-backlog.md) for
current dispositions.

| Phase | Reference and controls |
| --- | --- |
| <a id="phase-1"></a>1 | [Strategy reference](capacity-reference-evidence.md#phase-1) |
| <a id="phase-2"></a>2 | [Formation movement](capacity-reference-evidence.md#phase-2) |
| <a id="phase-3"></a>3 | [Distributed wake and replacement](capacity-reference-evidence.md#phase-3) |
| <a id="phase-4"></a>4 | [Melee](capacity-reference-evidence.md#phase-4) |
| <a id="phase-5"></a>5 | [Projectile volleys](capacity-reference-evidence.md#phase-5) |
| <a id="phase-6"></a>6 | [Arena](capacity-reference-evidence.md#phase-6) |
| <a id="phase-7"></a>7 | [Sustained sessions](capacity-reference-evidence.md#phase-7) |
| 8 | [Phase 8 controls](capacity-reference-evidence.md#phase-8) |
| <a id="phase-9"></a>9 | [Compilation and rehearsal](capacity-startup-evidence.md#phase-9) |
| 10 | [Startup and recovery at fixed cadence](capacity-startup-evidence.md#phase-10) |
| <a id="regional-rotation"></a>Control | [Off-center motion](capacity-movement-evidence.md#regional-rotation) |
| <a id="formation-layouts"></a>Control | [Supported movement](capacity-movement-evidence.md#formation-layouts) |
| <a id="distributed-wake-closeout"></a>Control | [Mass wake-up](capacity-movement-evidence.md#distributed-wake-closeout) |
| <a id="melee-targeting"></a>Control | [Targeting](capacity-melee-evidence.md#melee-targeting) |
| <a id="early-combat"></a>Control | [Early execution](capacity-startup-evidence.md#early-combat) |
| <a id="spatial-distribution-compilation"></a>Control | [Spatial dispatch and solver](capacity-melee-evidence.md#spatial-distribution-compilation) |

### Investigation records

- [Movement, rotation and partition membership](capacity-movement-evidence.md)
- [Multiplayer arena](capacity-arena-evidence.md)
- [Projectile volleys and continuous collision detection](capacity-volleys-evidence.md)
- [Dense melee and contact response](capacity-melee-evidence.md)
- [Runtime compilation, scheduling and rehearsal](capacity-startup-evidence.md)
- [Signal history and reproduction steps](capacity-signal-evidence.md)
