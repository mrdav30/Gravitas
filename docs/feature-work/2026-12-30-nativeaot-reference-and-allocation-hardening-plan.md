# NativeAOT Reference and Allocation Hardening

**2026-12-30 · Queued · Windows allocation baseline captured**

Establish what a host gains or loses by publishing the same simulation
with NativeAOT. Resolve [GRV-Benchmark-062](benchmark-signal-hardening-backlog.md#grv-benchmark-062)
without moving allocations into another part of the tick or slowing the
default JIT path. Gravitas owns the investigation until the allocating
operation and its caller are known.

Follow [Active Coordination](feature-work-overview.md#active-coordination).
Keep dimensional parity closeout first. This
investigation can proceed independently of release planning. Revisit priority
if a shipping host selects NativeAOT or a current change regresses either
model. Leave deployment, runtime settings and rehearsal with the host.

## Starting evidence

The [Phase 9 allocation pass](done/capacity-startup-evidence.md#native-warm-allocations)
used the `c6e8fb17` runtime. Use `e7ef29df` for historical reproduction.
It includes the spatial volley command with the same runtime and pins.
On Windows and Linux x64 the extra bytes per repeat cycle were 15,120
for spatial volleys, 2,448 for planar volleys and 65,280 for the arena.
Partition ownership subsequently changed. Compare execution models within
each revision before interpreting differences across revisions.

### Windows allocation baseline

On 2026-12-30 use committed `30fa7769`, Windows x64, Release, SDK
10.0.405 and .NET 10.0.16. Build the benchmark with
`UseLocalLsfStack=true` and its workflow revisions, FixedMathSharp
`142a0ddc`, SwiftCollections `a2e6b27f`, GridForge `f5d025eb` and
Chronicler `9cf9296f`. Run the stock 512-shot command first.

Use the same disposable net10.0 console entry point for both builds.
Compile the [sustained workload sources](../../tests/Gravitas.Benchmarks/Support/SustainedRun.cs)
and their support files as `Gravitas.Benchmarks`, referencing the built
assemblies. Call `SustainedRun.Execute(args)` directly. Preserve
`GridForge.Grids.Pools.ClearPools` with `DynamicDependency` for the
benchmark's reflective reset. Build one ordinary Release executable and
publish the other with `-c Release -r win-x64 -p:PublishAot=true`. The
probe emitted reflection and MemoryPack trim or AOT warnings. No package
compatibility claim follows from a successful run.

Set `GRAVITAS_STRATEGY_SOAK_CYCLES=8`, `GRAVITAS_STRATEGY_FRAME_CSV=1`
and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES=0`. Run each row with
`sustain measure` in fresh processes, JIT then NativeAOT, then reverse
the order. Sum `physics_bytes` separately for each cycle from 2 through 8.
This counts stepping-thread bytes during `Simulate` and `LateSimulate`,
including callbacks. Commands and post-step queries fall outside it.

| Arguments after `sustain measure` | Ticks per cycle | JIT B/cycle | NativeAOT B/cycle |
| --- | ---: | ---: | ---: |
| `volley-3d 512` | 64 | 0 | 7,200 |
| `volley-3d 1024` | 64 | 0 | 7,200 |
| `volley-2d` | 64 | 0 | 2,208 |
| `arena-3d 128 objective` | 180 | 0 | 13,056 |
| `arena-3d 128 objective no-fire` | 180 | 0 | 13,056 |

Every repeat cycle in both orders gave the listed totals. Ordered work
and terminal state matched within each pair. Separate `sustain replay`
runs matched all 4,416 measured rows and the five replay digests.
The stock 512-shot JIT control agreed on work and terminal state.

Each spatial volley cycle allocated 6,960 B on ticks without a reported
hit. Both arena variants allocated 96 B on 136 ticks per cycle. On spatial
ticks with a difference, it equaled 48 B times the reported partition
count. In each planar cycle, four reported partitions coincided with
96 B on 17 ticks and zero on eight others. Five partitions coincided
with 144 B on four ticks. Counts alone cannot identify the allocation
site. These runs establish an allocation signal only. Local evidence
is under `artifacts/nativeaot-30fa7769/`.

## Phase 1 — Refresh the comparison

At kickoff freeze current HEAD and every dependency. Repeat the five
allocation controls on Windows and Linux x64 with the matching RID.
Record the SDK, runtime, architecture, flags, warnings, binary hashes and
actual inputs to the native compiler. Distinguish a published native
executable from ordinary tests on native hardware. Repeat with the
stock JIT runner to check whether the disposable entry point changes work.

Separately compare cold entry, first action and sustained time. Include
512-body melee in both dimensions. Use `sustain measure formation 32`
and `sustain replay formation 32` for the 2,048-actor planar formation.
For a short spatial control, dispatch
`scale-formation-3d 512 shared mass 8` through `FormationScale.Verify`
in both builds, as in the [runner](../../tests/Gravitas.Benchmarks/Program.cs).
Sustained spatial movement needs a matched longer workload.
Use the [capacity budget](done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#budget-contract)
and [session requirements](done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#session-requirements)
for sustained claims. Alternate launch order on an idle machine. Report
tails, missed deadlines, recovery, retained memory and loading costs.
Keep profiling and forced collections outside timing.

**Exit.** Match per-frame ordered work, hits, retirement, physical checks
and terminal state. Compare separate `sustain replay` rows and digests.
Investigate any divergence before tuning. Record absolute bytes and deltas
for each workload and OS, including cases where the signal disappears.

## Phase 2 — Locate the repeat allocations

Start with no-fire movement and the first allocating march tick. Separate
the two simulation phases and nested host callbacks. Count actual visits
to partitions during candidate collection, including skips and revisits.
Compare against the published count. Vary scan dimensions at fixed voxel
geometry and commands. Keep an idle control and both projectile counts.
Check planar and spatial paths independently.

Include the [Mixed step control](done/capacity-signal-evidence.md#scheduled-replay-cost)
from 062. Compare separated Mixed and Both worlds at 256 and 1,024
movers per dimension. Hold voxel and scan dimensions fixed. Measure
complete steps without hashing first, then warmed hashes on fixed state.
Repeat with sparse and occupied groups. Check whether the difference
follows cross-dimensional traversal even when there are no retained pairs.

Trace the allocating type and caller. Test the smallest reproducer through
public APIs outside the benchmark, then restore callbacks and the complete
workload. Account for changes in work when suppressing a callback.

**Exit.** Explain the bytes per stage and repeat count, with positive
and negative controls. Route each site to the owning library, host or
probe. Keep unexplained residuals open with a specific next experiment.

## Phase 3 — Remove verified costs at the owner

Prefer eliminating repeated work or allocation in the shared operation.
Keep one implementation wherever practical. Preserve ordering, pooling,
callback behavior and exact replay. For an upstream change, validate the
provider and Gravitas together and note the CI pin follow-up after landing.

**Exit.** Rerun the reproducer and original cases on both execution models
against their own pre-change baselines. Check first growth, steady ticks,
teardown and the next world. Account for bytes outside physics too.
Resolve any introduced regression or obtain explicit user acceptance.

## Phase 4 — Verify and hand back

Repeat the uninstrumented comparisons and affected repository validation
in Release and ReleaseLean. Require zero recurring library allocations in
the affected paths or a documented, explicitly accepted exception. If the
cause belongs outside the library, demonstrate the clean library control
and retain an owner and next action for the remaining cost.

**Exit.** Reconcile [062](benchmark-signal-hardening-backlog.md#grv-benchmark-062),
deployment limitations and verified host guidance. Record the outcome
and reopening condition. Review the cumulative changes independently
before archiving. Leave package publication to the stack release plan.
