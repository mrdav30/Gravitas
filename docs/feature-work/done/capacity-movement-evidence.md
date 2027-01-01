# Movement, rotation and partition membership

Historical evidence through 2027-01-01 at `192612c5`. Decisions and next steps
below describe that revision. See the [capacity plan](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
for current work and the [tracker](../benchmark-signal-hardening-backlog.md#active-signals)
for current dispositions.

[Scratch](#bounded-scratch) · [Coverage](#rectangular-coverage) · [Wake](#distributed-wake-closeout) · [Layouts](#formation-layouts) · [Rotation](#regional-rotation)

<a id="spatial-formation-cost"></a>

#### Why spatial movement jumped from 512 to 1,024 units

**2026-12-21 · Focused investigation before Phase 4.** Registering the wider
floor expanded two reusable sets. Each moving sphere then needed
both sets cleared twice per passage tick. With 8-unit cells the
two clears accounted for about **70% of the increase** in profiled mean
physics time. This is a scene-dependent cost of prior coverage. A map
with 512 actors can trigger the same growth.

**Baseline first.** Built clean `db13ac3f` with the Phase 2 Windows x64
Release profile and standard packages. Follow the [Phase 3 protocol](capacity-reference-evidence.md#phase-3)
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
For [056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056)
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
and `-m:1`. Use the [develop pins](../../../.github/workflows/build-and-test.yml)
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
Keep that separate under [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057).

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
the harness. Retain the longer [Phase 7](capacity-reference-evidence.md#phase-7) check.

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
smaller than distribution. The [Phase 4 comparison](capacity-reference-evidence.md#phase-4) measures
both on connected groups. Keep
[033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033) and
[056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056)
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
implementation. Standard builds use [MemoryPack 1.22.0](../../MIGRATION.md#update-direct-memorypack-pins)
to match the pinned siblings.

<a id="discrete-orbits"></a>

#### 2026-12-27 · Discrete orbits and isolated bodies

**Question.** How much of
[055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055) comes from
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
[pair distribution](../../site/guides/COLLISION_BROAD_PHASE.md#active-partitions-and-pair-distribution).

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
[053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053).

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

**Cost.** [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055) paid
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
endpoint. [Movement](../../site/guides/CONTINUOUS_COLLISION_DETECTION.md) checks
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

**Question.** [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055)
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
[3D collider](../../site/guides/COLLISION_BROAD_PHASE.md#update-coverage) reuses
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
[055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055) spend less time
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
admission in [053](../benchmark-signal-hardening-backlog.md#grv-benchmark-053).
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

**Question.** [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055)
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
The [regression](../../../tests/Gravitas.Tests/Partitions/PartitionDeltaRefreshTests.cs)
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

**Question.** On [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055),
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

**Question.** How much of [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055)
is ordinary motion and how much follows a change of cells? Start on
`e7ef29df` with the [Phase 9](capacity-startup-evidence.md#phase-9) CI revisions, SDK 10.0.405,
.NET 10.0.16, x64 Release and `UseLocalLsfStack=true`. The original
paced Windows host matched both Phase 9 hashes. Offset mass took
10.19 ms median and shifted origin 10.76 ms. Of 96 measured steps,
66 exceeded 10 ms and five exceeded 31.25 ms.

**Matched inputs.** Use the same [public 32 Hz loop](capacity-startup-evidence.md#phase-9), either pivot layout,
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

**Decision.** Use [055](../benchmark-signal-hardening-backlog.md#grv-benchmark-055)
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
neighbors or solving floor contacts? Keep [056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056)
at 32 Hz separate from [033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033) at 60 Hz. All
1,024 actors move together in the former. The latter has four regions
and peaks at 128 awake.

**Method.** Start from `55a88c26` and the [Phase 9](capacity-startup-evidence.md#phase-9) pins.
Windows x64, i7-9700K, SDK 10.0.405, .NET 10.0.16 Release, local stack.
Run the [formation](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#single-formation-at-32-hz)
and [strategy](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-3d-strategy-workload) commands with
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
[warmed runs](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak)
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

[033](../benchmark-signal-hardening-backlog.md#grv-benchmark-033) covers four
regions at 60 Hz. Start 1,024 actors asleep, wake 32 together on frame 33,
replace actors and reach 128 awake on frame 65. All four encounter chains
must form on frame 67. Keep the 5 ms physics screen separate from the
16.67 ms scenario interval. Neither includes real game AI, networking or
a renderer. The [formation](#supported-movement) is a separate 32 Hz load.

**Reproduce.** Use the [Release source build](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#coordinated-source-stack-builds)
on Windows x64, SDK 10.0.405. Compare Gravitas `fcbcc410` with this change,
GridForge `f96a58ee`, FixedMathSharp `f038d792`, SwiftCollections `a2e6b27f`
and Chronicler `9cf9296f`. Run each command in a fresh process with
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Alternate both orders for short runs.
Keep default compilation separate from `DOTNET_TieredCompilation=0`.
For the [soaks](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#opt-in-evolving-strategy-soak),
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
[059](../benchmark-signal-hardening-backlog.md#grv-benchmark-059)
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
preserves the trace across four layouts. See the [previous soaks](capacity-reference-evidence.md#distributed-strategy-reference)
and [earlier movement comparison](#supported-movement) for the physical
size history. Reopen if first wake grows with the sleeping population,
replacement allocates in the warmed step again, replay changes or repeated
misses trace back to distribution. Keep this scene in the paced host
checks in [Phase 10](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10). An occasional crowded p99 above 5 ms
precludes claiming a guaranteed 60 Hz host capacity.

<a id="formation-layouts"></a>

#### Supported formation across scan layouts · 2026-12-29

[056](../benchmark-signal-hardening-backlog.md#grv-benchmark-056) began with
205 and 208 misses in 281 ticks at 256 supported movers on `48e7b788`.
See the [original budget](capacity-reference-evidence.md#formation-budget-sheet), [scratch](#bounded-scratch),
[island](capacity-volleys-evidence.md#island-wake) and [physical voxel](#supported-movement) comparisons.
Here one group passes a gate at 32 Hz on **unit physical voxels**.
Every mover keeps floor support and clears in 22 ticks. This isolates
movement from [distributed wake at 60 Hz](#distributed-wake-closeout).

**Reproduction.** Before edits, Windows x64 Release `2011ca82` on an
i7-9700K with tiering disabled ran `verify-formation-3d` under 10 ms for all 281 ticks. In
[`unit-world-3d 512` and `unit-world-3d 1024`](../../../tests/Gravitas.Benchmarks/SCENARIOS.md#unit-world-3d-reference)
the 512 case passed all 192 steps. At 1,024, 140 steps exceeded 10 ms,
including 64 of 66 passage steps. Use SDK 10.0.405, local GridForge
`d21f15ae`, FixedMathSharp `f038d792`, SwiftCollections `a2e6b27f`
and Chronicler `9cf9296f`. Set `GRAVITAS_STRATEGY_FRAME_CSV=1`.
Keep identical binaries except `Gravitas.dll`. Repeat in alternating
order, separating runtime defaults from `DOTNET_TieredCompilation=0`.
Use the [budget contract](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#budget-contract) with a 10 ms physics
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
ranges. Keep exact clipping and [cell ordering](../../site/guides/COLLISION_BROAD_PHASE.md#update-coverage).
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
overflow policy. The [replacement](../benchmark-signal-hardening-backlog.md#grv-benchmark-057)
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
cost with [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058).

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
within the [screen](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#budget-contract). The 1,024 default passage p99
of 10.16 ms still flags the stage. Keep the 512 control and 1,024 target
in [paced host verification](../2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10). Reopen on reproducible overruns
attributable to support or partition work, new warm bytes or replay drift.
The varying load and incomplete host workload rule out a population
guarantee. Keep [057](../benchmark-signal-hardening-backlog.md#grv-benchmark-057)
for replacement and [058](../benchmark-signal-hardening-backlog.md#grv-benchmark-058)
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
variation. [First use and scheduling](capacity-startup-evidence.md#phase-9) and [rotational CCD](../benchmark-signal-hardening-backlog.md#grv-benchmark-053)
remain separate. Raw launches, per-window tails, setup bytes, thread
cycles and comparison scripts are under `artifacts/standalone-68c5b417`.
