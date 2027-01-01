# Strategy, combat and arena reference workloads

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[Strategy](#phase-1) · [Movement](#phase-2) · [Wake](#phase-3) · [Melee](#phase-4) · [Volleys](#phase-5) · [Arena](#phase-6) · [Sustained runs](#phase-7) · [Investigations](#phase-8)

## Starting evidence

The [completed capacity and soak study](2026-10-06-evolving-game-capacity-and-soak-plan.md)
provides the evolving strategy scene, first-wake controls, replay checks
and long-session method. Preserve its 60 Hz schedule as a reference.
Four translated regions of 256 actors answer a distributed-load question.
A single front where hundreds of units affect one another needs its own
workload and identity.

| Evidence from `1fb4fbd4` | What it establishes | Next decision |
| --- | --- | --- |
| [205](../issue-tracker.md#grv-issue-205) | Planar strategy verification stops before frame 44 simulation. | Restored in [Phase 1](#phase-1). |
| [033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033) | The short 1,024-actor spatial run peaked at 128 awake. Crowded physics alone took 14.55 ms median at 60 Hz. | Measure first wake, sustained movement and concentrated contact separately. |
| [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055) | 1,024 spinning off-center spheres took 25.58–25.83 ms even in discrete mode at 32 Hz. | Retain the [matched discrete controls](capacity-movement-evidence.md#regional-rotation). |
| [053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053) | Origin placement changes rotational candidate counts. A smaller query lost conservative stops. | Revisit only if representative gameplay misses its budget and profiling implicates this search. |

These observations predate the benchmark and test commit `951c794e`.
Capture the current committed baseline before each change. No result here
establishes a supported unit count.

<a id="phase-1"></a>

### Phase 1 — Restore the strategy reference

**Verified locally 2026-12-21.** The baseline was clean `7d4f90b0`
on Windows x64 Release with the [055 local stack](https://github.com/mrdav30/Gravitas/blob/68c5b417ccdba8b376e08d3edbbfb13105036643/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-055)
and tiering off. Both planar sizes failed at frame 44 in the verifier
and the soak. Both spatial sizes passed. A disposable [launch probe](../issue-tracker.md#grv-issue-205)
isolated the planar scene limit. Both strategy scenes now use the
existing spatial limit of 1,024 units/s. The v1 schedule, 8-unit spatial
reference and original launch checks are unchanged. The planar wall check
now also requires zero residual X velocity.

Run the [strategy verifiers](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-2d-strategy-workload)
with `verify-strategy-2d` and `verify-strategy-3d`, omitting the count
for 256 or passing `1024` (spatial `1024 8`). For each row repeat with
[the corresponding soak](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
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

These smoke runs restore the reference. The [crowded spatial misses](../benchmark-signal-hardening-backlog.md#grv-benchmark-033)
remain open for Phase 3. Capacity and sustained tails require the
later workloads.

<a id="phase-2"></a>

### Phase 2 — One moving formation and its budget

**Verified locally 2026-12-21.** One formation of 256 moving circles stayed
under the provisional 10 ms physics cap at 32 Hz. With spheres, gravity and
floor support, **every passage tick exceeded 10 ms** in both launches.
Marching already exceeded the cap in open space. Track the spatial result
as [056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056).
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
Chronicler.Core 2.0.1. Run the [single formation](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#single-formation-at-32-hz)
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
missed the scenario ceiling once. See [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057).

**No tested 3D tier consistently fit the physics cap.** Even 256 exceeded
it during open movement. At 512 every tick from simultaneous wake through
settling exceeded it. At 1,024 and 2,048, unfinished work carried into
the end of the run despite the quiet recovery periods.

**Controls.** Built clean `30e4dac1` before edits with the Phase 2 Windows
profile and standard packages. Repeated both 256-unit formation controls
and the [033 strategy controls](../benchmark-signal-hardening-backlog.md#grv-benchmark-033)
after the changes. The runtime DLL matched (SHA-256 prefix `175DFA225455`).
Replay, ordered queries, workload counts and measured allocations matched.
On `30e4dac1` the original route missed the 10 ms cap once in 2D and 210 times
in 3D. The worst spatial scenario took 47.440 ms with two misses and
16.190 ms peak backlog. This differs from Phase 2's zero scenario misses.
Use the post-edit control runs for correctness only because other suites
were active. The scale routes have separate identities and shorter stages.

**Method.** Run the [formation scale commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)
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
[command arguments](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#formation-scale-and-mass-wake-up)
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
no consistent speedup. Keep the default and follow [033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033)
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
slept. Keep this variation open under [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057).
The 2,048 shared mass runs recorded 4 / 2 / 1 collections in 2D and
14 / 8 / 1 in 3D (gen 0 / 1 / 2).

In separate 256-unit shared mass runs, a temporary probe forced two
compacting collections around finalizer drain and read managed heap with
the world live after frames 16, 72, 136 and 200. The instrumented
process, including harness, grew from 3,002,384 to 3,017,184, 3,023,600
and 3,023,792 bytes in 2D and from 9,535,680 to 10,844,832, 10,846,880
and 10,849,304 in 3D. See [056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056)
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

**Method.** Use the [melee commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opposing-armies-and-melee-at-32-hz)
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
The [Phase 8 breakdown](capacity-melee-evidence.md#melee-solve) separates preparation, first-pass
correction and repeated impulse work on the committed runner.
Retain the independent movement control for [056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056).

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

**Verified locally 2026-12-22.** [GRV-Benchmark-059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

**Method.** Use the [volley commands](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#projectile-volleys-at-32-hz).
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
dispersed top-down play did so. The [128-player signal](../benchmark-signal-hardening-backlog.md#grv-benchmark-060)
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
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059).
Repeated after the change with the new driver and the original
runtime and dependency DLLs. All four control traces, per-frame work counts
and allocations matched. The planar repeat took 7.79 / 7.78 ms.
The new arena has no earlier timing series.

**Protocol.** Use the [arena commands and input schedule](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz).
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
The [support investigation](capacity-arena-evidence.md#planar-support-cost) revisits these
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
Extend the [soak protocol](2026-10-06-evolving-game-capacity-and-soak-plan.md#soak-protocol)
with repeated movement, combat, wake, spawn, retirement and quiet periods.

For [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057),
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

**Protocol.** Follow the [session commands and schedules](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#sustained-load-and-recovery)
on the same runtime. Use two independent untimed replays, then time
each configuration in its own process and reverse the order. Match
per-frame state and work between replays, then work, ordered results
and terminal state on the timed launches. Use the [distributed soak](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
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
first-command cost together in [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061).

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

For [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057),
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

For [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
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

The first [128-shot impact](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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

[060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060) remains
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
versus 3.53 / 4.77 ms dispersed. That makes [sensor density](capacity-arena-evidence.md#arena-follow-ups)
a useful control even outside combat. Check both layouts at fixed
shot volume before adjusting host cadence.

Each 128-player run checked 7,168 hits and recoil responses.
3,946 receivers continued through the queue. Others continued
inline. No CCD limit fired. The arena still uses a 64-iteration
budget. The result does not establish a safe default. The only later
arena allocation was 88 bytes on frame 563 of the 128-player spatial
objective. A separate registration probe traced it to initial partition
placement while firing. See [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060).

#### Distributed strategy reference

Keep [033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033)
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

The [Phase 8 comparison](capacity-arena-evidence.md#spatial-arena-cost) uses 64 players as
the control and measures both 128-player layouts. Keep
the integrated host, replay cadence and network load in the final
capacity decision.

<a id="phase-8"></a>

### Phase 8 — Attribute misses and verify improvements

Jump to [remaining work](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#remaining-phase-8-work) for the current order.
Dated decisions below reflect the evidence at the time. Use the
[tracker](../benchmark-signal-hardening-backlog.md#active-signals) for current classifications.

| Workload | Investigation records |
| --- | --- |
| Movement and melee | [Scratch clearing](capacity-movement-evidence.md#bounded-scratch), [solver](capacity-melee-evidence.md#melee-solve), [contact construction](capacity-melee-evidence.md#spatial-contact-construction), [distribution](capacity-melee-evidence.md#spatial-distribution), [island wake](capacity-volleys-evidence.md#island-wake) |
| Arena | [Planar support](capacity-arena-evidence.md#planar-support-cost), [sensing](capacity-arena-evidence.md#spatial-arena-cost), [receiver continuation](capacity-arena-evidence.md#arena-receiver-continuation), [impact variability](capacity-arena-evidence.md#arena-impact-variability), [box contacts](capacity-arena-evidence.md#arena-box-sphere) |
| First use | [Loading](capacity-startup-evidence.md#first-gameplay-action), [compilation and scheduling](capacity-startup-evidence.md#volley-tiers) |
| Planar volleys | [Circle sweeps](capacity-volleys-evidence.md#planar-circle-sweeps), [moving targets](capacity-volleys-evidence.md#planar-relative-sweeps), [impact](capacity-volleys-evidence.md#impact-tick), [pairs](capacity-volleys-evidence.md#planar-pair-construction), [proxy admission](capacity-volleys-evidence.md#moving-box-admission) |
| Spatial volleys | [Launch](capacity-volleys-evidence.md#spatial-launch-preparation), [motion](capacity-volleys-evidence.md#spatial-motion-refresh), [CCD](capacity-volleys-evidence.md#spatial-ccd-lookup), [impact](capacity-volleys-evidence.md#spatial-impact-profile), [density](capacity-volleys-evidence.md#volley-density) |
| Off-center motion | [Orbits](capacity-movement-evidence.md#discrete-orbits), [pose](capacity-movement-evidence.md#orbit-publication), [tracing](capacity-movement-evidence.md#rectangular-coverage), [membership](capacity-movement-evidence.md#membership-publication), [crossings](capacity-movement-evidence.md#ordered-crossings), [reuse](capacity-movement-evidence.md#partition-reuse), [detachment](capacity-movement-evidence.md#partition-detachment) |

#### Remaining Phase 8 work

**2026-12-29 · Handoff.** GridForge [Phase 5](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#phase-5--measure-harden-and-hand-back)
completed standalone checks after the migration in `8948e50b`. The
[respawn investigation](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#formation-respawn)
separated recurring coverage allocations from first replacement growth.
Keep [distributed wake](capacity-movement-evidence.md#distributed-wake-closeout) at 1,024 and
[formation movement](capacity-movement-evidence.md#formation-layouts) at both 512 and 1,024 as controls.
The 500-actor
[combined host](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#combined-host-follow-up)
is deferred until the owner requests it. Phase 8 resumes with 058.
Its standalone control is recorded in the
[handoff](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#standalone-handoff).

Preserve `2654f197` and the [055 control](capacity-movement-evidence.md#regional-rotation).
The earlier sizes 8 and 16 varied **physical voxel dimensions**.
The [unit-world reference](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#unit-world-3d-reference)
at `e009af32` holds physical geometry fixed. Compare scan dimensions at
fixed storage and recheck sparse storage separately.

Use [Phase 9](capacity-startup-evidence.md#phase-9) to distinguish runtime effects from repeatable
physics work. Profile one factor at a time, checking instrumented runs
against uninstrumented controls. Separate commands, queries, motion,
partition refresh, narrow phase, response, CCD and host work.

1. **Dense melee ([058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)).**
   Following the [dispatch comparison](capacity-melee-evidence.md#spatial-distribution-compilation),
   measure repeated lever,
   axis and mass checks separately from applying changed velocities
   in passes two through six. Compare the last approach, clash
   and following targeting tick at 1,024 with fixed recording capacity.
   Preserve exact per-pass work and challenge any reduction against
   contacts whose neighbors change spin. Retain ordinary holds,
   512 bodies and frames 75–76 and 82 as controls. Under
   [061](../benchmark-signal-hardening-backlog.md#grv-benchmark-061),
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
     hash to zero with XOR. Compare the [planar hash](capacity-melee-evidence.md#sustained-melee-512)
     against the default before sharing a comparer. Keep the 3D and 2D
     halves in order, full-key equality, live pair order, callbacks,
     replay and warm allocations intact.
   - **Planar pair versioning.** The [planar comparison](capacity-melee-evidence.md#planar-refinement)
     screened a per-neighbor visit check. Checking live keys once also
     avoids building the queue and retains the existing processed set.
     Revisit replacing that set only if its probes still dominate. Account
     for rejected candidates with no retained pair, sleeping neighbors,
     expansion, recycled IDs and recursive callbacks. Verify the recorded
     processed count and ordered notifications. Require a benefit on both
     the short shared fight and sustained combat before adding state.
2. **Synchronized volleys ([059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)).**
   Keep the [short and sustained controls](capacity-startup-evidence.md#early-combat) separate.
   Measure warmed launch, flight, impact and retirement at both sizes.
   Recount the 18,432 voxel visits in the [1,024-shot reference](capacity-volleys-evidence.md#volley-density)
   alongside scan-cell visits and occupant checks. Reproduce the
   [coarse-voxel impact regression](https://github.com/mrdav30/GridForge/blob/develop/docs/feature-work/done/spatial-cell-partitioning-and-resolution-independence-plan.md#physical-size-of-a-scan-cell)
   for both automatic and continuous policies. Keep candidate order, hit
   counts and recoil. Compare launch through retirement at 512 and 1,024,
   including [512-shot scheduling](capacity-volleys-evidence.md#volley-impact-variation). Retain
   sustained 128-shot timing, [planar impacts](capacity-volleys-evidence.md#planar-burst-impact),
   [circle](capacity-volleys-evidence.md#planar-circle-sweeps), [static](capacity-volleys-evidence.md#planar-static-collection)
   and [moving-target](capacity-volleys-evidence.md#planar-relative-sweeps) controls.
3. **Replacement ([057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057)).**
   Compare host reuse and fresh construction under identical retirement,
   registration and query schedules. Check quiet frames after respawn,
   allocation at 20 Hz and recovery from whole and batched replacement.

Keep [060](../benchmark-signal-hardening-backlog.md#grv-benchmark-060) as an experimental control.
Repeat [both arena layouts](capacity-startup-evidence.md#first-gameplay-action) with synchronized
fire. Resume tuning only on a repeatable warm miss with matching work
and an identified phase. Retain the [hit ownership and CCD limit
questions](capacity-arena-evidence.md#arena-follow-ups). Reopen [053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053)
only on misses attributed to rotational candidate admission. Preserve
both origin layouts, strict separation thresholds, unresolved stops,
clipped motion, full turns, query stamps and
[solid containment](../issue-tracker.md#grv-issue-204).

**Exit.** For each finding, record the owner and either a verified change
or a reason to defer with a reopening condition. Rerun the affected
boundary tiers, neighboring controls and soak after each candidate.
Require comparable work, quality, replay and warm allocations. For runtime
changes run the repository's focused and full validation, including
Release and ReleaseLean and applicable native replay checks. Keep
unverified platforms explicit. Record confirmed defects in the
[issue tracker](../issue-tracker.md) and independent performance signals in the
[benchmark backlog](../benchmark-signal-hardening-backlog.md).
