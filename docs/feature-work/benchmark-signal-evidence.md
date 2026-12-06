# Benchmark Investigation Evidence

These records preserve the original scenarios, measurements, and reproduction
conditions for investigations in the
[benchmark backlog](benchmark-signal-hardening-backlog.md). Use the backlog for
current priority and promotion decisions.

<a id="grv-benchmark-040"></a>

## GRV-Benchmark-040 — Persistent Planar BVH Topology Under Relocation

**Recorded 2026-11-25. Status:** Experimental attribution question, not a
confirmed provider defect or a selected optimization. The user requested this
follow-up after the measured
[native planar BVH adoption](done/2026-11-24-swiftcollections-v9-adoption-plan.md#2026-11-25-bounded-single-index-follow-up).
**Owners:** Gravitas's persistent projected-circle candidate index and
SwiftCollections `SwiftBVH.UpdateEntryBounds` if provider work becomes justified.

**Existing evidence:** In the recorded Windows x64 Release/source-stack
comparison, the 128-body sustained-relocation/query scenario measured
`2,040.744-2,119.651 us` for the sweep and `2,084.667-2,268.658 us` for the
selected BVH, a `+4.3%` balanced mean difference. The stationary 128-body case
was `+8.8%`, roughly `2-3 us` per four-query batch. These timings include pose
commands, refresh, four queries and physical assertions. They do not isolate
tree traversal or establish topology degradation as the cause. Allocation
vectors matched; neither variant's relocation case is claimed allocation-free.
The linked record retains exact source graphs, payload hashes, SDK/runtime,
three-process ABBAAB protocol and outputs. Current reviewed commits are Gravitas
`bd8ba19668ec67e5c7ab1045ada05b7349cd40cc` and SwiftCollections
`107c886807b07b7149f2042fe58f7c11f659acb3`; do not relabel historical timings
as measurements of later builds.

**Reproduction recipe:** Register 32/128 half-unit spheres at X=0,
Y=`id % 3 - 1`, Z=`8 * lane` in covered coarse GridForge cells. Preserve the
occupied position set while alternating identity and multiplier-5 affine lane
assignments with a rotating offset modulo population, using `ResetPosition`.
After 256 evolving warm frames, query four fixed lanes with
`Query3D.OverlapCircleAll`, X=2, Y=`Fixed64.MaxValue`, radius 2 and one-hit
output capacity. Verify the inverse-permutation collider, distance `3/2` and
finite physical sphere witness. Keep a stationary control. This recipe is
self-contained; the original disposable driver is supplemental, not required.

**Smallest discriminating experiment:** Freeze one evolved scene's current
keys, bounds and insertion order. Compare the existing refitted tree with a
fresh tree built from exactly those entries, keeping ordered results and
physical outputs identical. First isolate query cost; then include rebuilding,
updates, ordering and publication in the complete consumer workload. Record
work visited/tree shape where useful, allocation and retained storage, not just
elapsed time. A rebuild's cost must be amortized by an observed workload rather
than a guessed cadence. Use existing operations/disposable probes before
proposing a provider maintenance API or topology policy.

**Revisit / disposition:** Revisit when a representative persistent-query
profile makes this cost material and the evolved-versus-rebuilt control shows
a repeatable useful difference. Otherwise retain the current refit policy.
Correctness and synchronization contracts remain unchanged; no extra permanent
index, automatic rebuild threshold or universal BVH speedup is implied.

<a id="grv-benchmark-041"></a>

## GRV-Benchmark-041 — High-Hit Planar Candidate Ordering Cost

**Recorded 2026-11-25. Status:** User-requested experimental hypothesis from the
measured adoption work, not a confirmed sorting bottleneck. **Owner:**
[`DynamicCcdCandidateIndex2D`](../../src/Gravitas/CollisionHandling/Continuous/Candidates/DynamicCcdCandidateIndex2D.cs)
and its CCD/projected-circle consumers. This is initially a consumer-side
question, not evidence that SwiftCollections needs an API or layout change.

**Measured context and limit:** The
[bounded adoption record](done/2026-11-24-swiftcollections-v9-adoption-plan.md#2026-11-25-bounded-single-index-follow-up)
reports roughly `10-12%` faster complete frames at 32 independent CCD pairs and
`40%` faster at 128, with zero warm allocation in those cases. It does not
attribute time to ordering. Each comparer call resolves both candidates' bounds
through `FindEntry`; repeated lookup could matter when many candidates match.
For zero/one hit, sorting is skipped, so this hypothesis cannot explain the
recorded one-hit projected-query overhead. The source revisions and measurement
protocol are the same as GRV-Benchmark-040; no high-hit attribution experiment
was run when this entry was created.

**Controls / reproduction starting point:** Build the existing benchmark
project in explicit source mode, carrying that mode into generated children:

```powershell
$env:UseLocalLsfStack='true'
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -p:DisableTransitiveProjectReferences=true -m:1
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll planar-ccd-frame --filter '*' --exporters json
```

These six maintained frame cases are regression controls, not a high-hit
ordering proof. Start a real consumer case with many eligible intersecting
bounds, record the actual hit count, and independently verify full ordered
candidate IDs and physical/query outputs before profiling. Preserve small-hit
controls, dirty trajectory overrides, captured lifetime validation and callback
reuse behavior. Kernel comparison alone cannot establish a host-frame gain.

**Smallest discriminating experiment:** Profile the executed gathering/sorting
path first. If bounds lookup/comparison is material, compare the current ID
sort with resolving bounds once per hit and sorting those temporary records.
Include gathering, record storage/capacity, sorting, copying/publication and
retained peak memory in the cost; preserve the warm allocation baseline. Keep
the exact `(MinX, MinZ, MaxX, MaxZ, DynamicId)` order and the service's surviving
base-then-dirty concatenation. Check applicable CCD and projected-query callers
together. A temporary record buffer is not a second spatial index, but still
needs a measured net benefit before being retained.

**Revisit / disposition:** Revisit only after an actual high-hit profile and
equivalent-output comparison establish a repeatable full-consumer saving.
Retain the current comparer if materialization costs erase the saving. Do not
add a provider query/order API, permanent duplicate metadata or speculative
helper merely to prepare for this experiment.

## GRV-Benchmark-036 — First Dynamic Membership In A Planar Floor Partition

**Discovered 2026-11-10.** Evidence-gated first-use allocation signal from
the corrected six-link planar ragdoll drop in
[GRV-Issue-155](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-issue-155-implementation).
Build the package-backed Release benchmark on `d749e815` and run
`verify-quality-ragdoll-duration --strict`. Each eight-second planar drop
allocates 384 B after the verifier's one-second warmup, on frame 40 at
32 Hz and frame 238 at 60 Hz, consistently across repeated and observation-free
controls. The supported planar cases and all spatial ragdolls measure zero.
The prior planar drops allocated 8,096/4,896 B.

The left arm, collider 4, first enters a floor-only `PhysicsPartition2D`.
`AddDynamicObject` creates its dynamic membership set and
`SetDynamicObjectAwake` creates the awake subset, 192 B each. Partition rent,
voxel attachment, tracing and joint solving allocate zero in that frame.
This is cold role storage reached during otherwise warmed simulation.

**Revisit when** a representative scene touches enough cold partitions in a
single step to exceed its allocation or time budget. Compare first dynamic-role
entry with repeated entry in the same partitions. Measure retained memory and
frame cost before choosing a reservation policy. Eagerly allocating dynamic
sets for every static floor voxel expands cold memory. Preserve local-membership
scaling, deterministic reuse, replay and the zero warm supported-contact baseline.

<a id="grv-benchmark-039"></a>

## GRV-Benchmark-039 — First-Use Allocation In Spatial Heavy-Tip Chains

**Recorded 2026-11-11.** Run `verify-quality-chain-duration` in package-backed
Release or ReleaseLean on `bb84d855`. The eight-second spatial 100:1 heavy-tip
chain at six solver passes allocates 3,024 B on frame 156 at 32 Hz and on
frame 289 at 60 Hz. These are the only allocating steps after warm-up. The
matching planar chains and the shorter spatial chain cases report zero warm
bytes. Replay, prepared rows and energy match across both profiles.

The [duration record](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)
identifies first-use storage. The earlier short-case probe traced a larger
burst to partition rental and voxel membership. Revisit when first visits
in a representative scene exceed its allocation or frame budget. Capture
allocation stacks on the two duration frames and compare with repeat visits
to the same partitions before changing reservation or pooling policy.

## GRV-Benchmark-024 — Curved-Contact Workload Frequency And Step Cost

**Discovered:** 2026-10-06, during the workload-budget follow-up to #020.
**Source:** closed
[GRV-Benchmark-018](benchmark-signal-hardening-backlog.md#grv-benchmark-018--complete-trianglecylinder-contact-cost),
[GRV-Benchmark-019](benchmark-signal-hardening-backlog.md#grv-benchmark-019--complete-trianglecone-contact-cost),
[GRV-Benchmark-020](benchmark-signal-hardening-backlog.md#grv-benchmark-020--complete-capsulecircle-slab-contact-cost)
and
[GRV-Benchmark-021](benchmark-signal-hardening-backlog.md#grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost)
timings and stage profiles, including shared triangle/cylinder controls.
**Status:** Experimental evidence gap. Synthetic complete-step envelopes
are measured. Representative scene frequency and its contribution to a host
budget remain open.
**Owner:** Gravitas benchmark workloads and stage attribution; FixedMathSharp
only if workload evidence justifies further shared geometry optimization.

**Phase 2 evidence (2026-11-08):** The 1,024-actor 3D strategy reference
performed zero work in the instrumented curved paths. The opt-in single-pair
sweeps measured dispatch, isolation, admission, and selection. The oblique
stadium gap isolated roots on all 128 sampled frames with zero contacts.
Revisit with a representative scene or trace that measures local density,
pose frequency and budget contribution.
[Evolving Game Capacity And Soak](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#synthetic-curved-contact-step-envelopes)

**Additional bounded evidence (2026-10-15):** The supported-geometry closeout's
single-sphere, flat-mesh traversal measured `162.980 / 157.305 / 170.034 us`
derived mean per frame for continuous floor / chunk interior / chunk seam, all
at `0 B/op`. Each native observation times reset plus 64 full steps and excludes
initialization, buffer priming and 32 settling frames. This is a small
scene-cost sample, not capacity or frame-tail evidence. Pre-existing seam
response differences are tracked as #133; physical outputs differ between
layouts, so these means are not an equivalent-work optimization comparison. The
[supported-geometry closeout](done/2026-10-12-supported-geometry-range-plan.md#phase-4-compatibility-performance-and-096-closeout)
retains the bounded workload and timing provenance. Use it as context for the
representative workload rather than creating a separate speculative signal.

**Additional bounded evidence (2026-10-28):** #146's corrected mixed capsule
reproducer costs **1.997 ms per warm reset plus one complete 16-Hz host step**,
at **0 B/op**, for one six-unit capsule and three unequal-height static members.
Every invocation resets to quarter-unit penetration, so this measures forced
contact reconstruction rather than a settled scene. Named maintained
`JoinedStaticRoundedMixedContactBenchmarks` capsule `ConcaveL` / `HeightStep`
fixtures additionally measured **1.440 / 0.942 ms per pose-refresh/contact
build** at `0 B/op`. The
[#146 record](done/2026-10-15-static-surface-continuity-and-heightfield-plan.md#grv-issue-146-closeout)
retains the complete reproducible geometry, original/corrected behavior,
regressions, frozen dependencies and measurement protocol. These costs extend
this existing frequency/capacity signal; they do not establish a representative
game workload or justify comparing incorrect responses as speed baselines.

The final #020 two-launch fixture costs **696.036 / 699.465 microseconds** per
complete mixed / 3D oblique query, at **0 B/op**, while ordinary
cap/side/zero-core contacts cost roughly 10–11.5 microseconds. #021 retains
roughly 0.53–1.05 ms for its distinct curved fixtures. The
[#020 refinement report](done/2026-10-05-capsule-circle-cost-refinement.md)
records the commands, confidence intervals, final-source checks and profiles.
The [#019 final refinement](done/2026-10-06-triangle-cone-final-refinement.md)
publishes about 0.93/0.67/0.63 ms for interior/oblique/touch triangle-cone rim
queries and 89 us for near-rim gap rejection, at 0 B/op. The
[#018 refinement](done/2026-10-06-triangle-cylinder-cost-refinement.md)
subsequently lowers triangle/cylinder and circle-slab oblique costs to about
0.54 ms and publishes stationary interior-rim costs of about 0.76 ms. These
exact geometry consumers belong in the same frequency and complete-step
investigation. The #020 full matrix can be reproduced after a fresh local-stack
Release build:

```powershell
$env:UseLocalLsfStack = 'true'
dotnet tests/Gravitas.Benchmarks/bin/Release/net8.0/Gravitas.Benchmarks.dll --filter '*CapsuleCircleContactBenchmarks*' --launchCount 2 --warmupCount 5 --iterationCount 15 --iterationTime 250 --affinity 3 --keepFiles --exporters json --artifacts artifacts/grv-benchmark-024/query-controls
```

These fixtures establish cost when the configuration occurs, not its prevalence
in games. Oblique and interior-rim contacts arise from relative configurations
of ordinary cones, capsules, cylinders, mesh facets or embedded slabs, rather
than separate collider types. Tilt, relative position, dimensions and contact
evolution determine the work. Counting only final rim contacts can miss
expensive feature candidates evaluated before an ordinary feature wins or the
query rejects contact. Neither rarity nor common occurrence is established by
the current evidence. Multiplying isolated query time by a hypothetical count is
illustrative, not measured world capacity.

**Next experiment:** Start with a representative deterministic scene or host
trace whose moving shapes enter these paths. Reuse the verified
`verify-curved-workload` sweeps as geometry controls. Measure distinct
upright and tilted or rim-contact populations at known local densities.
In an untimed replay count unique pairs and repeat dispatches, root-path
entries, admitted candidates, and winners or rejections. Compare the trace
with clean complete-step tails and the host's reserved budget. Preserve the
synthetic sweep results as a separate measure of cost when a pose occurs.

**Decision gate:** Publish a capacity characterization or written no-change
decision if the expensive path has a small measured contribution in the target
scenes. Promote a focused optimization or workload/API plan only when
reproducible complete-step evidence shows material budget pressure. Preserve
exact contacts, stable ordering, zero warmed allocations and 100% reachable
line/branch/method coverage for any implementation changes. Do not add
approximate collision, speculative caches, public instrumentation or merged root
solvers merely because the isolated worst fixture is expensive. #018 through
#021 remain closed.

<a id="grv-benchmark-033"></a>

## GRV-Benchmark-033 — 1,024-Actor 3D Partition Cost And First-Wake Spike

**Discovered 2026-11-08.** Capacity-sensitive experimental signal from the
1,024-actor 3D strategy scene on Windows x64, Core i7-9700K and .NET 10
Release with released LSF packages. Gravitas owns partition preparation and
corrected-pose publication. The GridForge typed voxel lookup is a measured
callee. The first-wake allocation owner remains open.

Build the package-backed Release benchmark and set
`GRAVITAS_STRATEGY_FRAME_CSV=1`. Run `verify-strategy-3d 1024 8` and
`verify-strategy-3d 1024 16` in alternating fresh processes, then run
`soak-strategy-3d 1024 8` and `soak-strategy-3d 1024 16` as warmed controls.
Keep Y at 4 and verify each setting's replay, floor support, projectile
stops and connected chains.

- **Crowded steps.** At X/Z 8, partition preparation and corrected-pose
  publication accounted for about half of sampled crowded CPU time in two
  profiles. Over frames 66–96, their combined sampled CPU weight fell from
  239–253 ms at X/Z 8 to 113–130 ms at X/Z 16, while collision distribution
  and touching-pair work increased. Separate counter runs recorded zero new
  monitor contentions. The warmed crowded scenario p99 was 15.96 ms at 8
  and 12.66 ms at 16.
- **First wake.** All six fresh-context frame-65 bursts at X/Z 16 exceeded
  16.67 ms, taking 21.23–34.68 ms and allocating about 5.48 MB in physics.
  X/Z 8 took 10.82–11.68 ms and allocated about 2.02 MB. The warmed control
  fit all 160 measured wakes per setting, with median physics allocations
  of 0 bytes at 8 and 2,400 bytes at 16. The sampled first-wake window had
  too few observations to attribute the allocation spike.

**Next isolation:** If a target scene needs more headroom, count covered
voxels, typed lookups, actual membership changes, and pair visits during
the sustained crowded window. Separately capture allocation stacks for
frame 65 across repeated fresh contexts, using the warmed cycle as a
control. Replay and physical outcomes must agree before comparing a change.
Use the affected host's budget to decide whether either result warrants
runtime work.
[Overrun attribution](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#1024-actor-3d-overrun-attribution),
[cell-size comparison](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#matched-1024-actor-3d-xz-cell-sizes),
[soak results](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#warmed-frame-tails)

## GRV-Benchmark-014 — Exact Triangle-Pair Contacts Regress Dense Concave-Mesh Throughput

**Discovered:** 2026-08-01 **Source:** full-domain triangle-pair Phase 2
comparison against its preserved scalar mesh/mesh baseline **Status:**
Experimental capacity guidance. Shared exact-projection and depth-ranking
duplication plus the retained signed one-limb specialization recovered
substantial throughput. A final bounded pass found no further local change worth
retaining; dense dynamic concave mesh/mesh contact is not a competitive release
path.

The unchanged 64-pair Short in-process rows reported:

| Row                             | Scalar baseline |  Initial exact | Final optimized exact | Closure confirmation |
| ------------------------------- | --------------: | -------------: | --------------------: | -------------------: |
| Ordinary convex mesh/mesh       |      `5.168 ms` |     `4.921 ms` |            `4.839 ms` |           `4.900 ms` |
| Concave mesh/mesh               |     `16.120 ms` |    `98.489 ms` |           `70.553 ms` |          `70.005 ms` |
| Dense concave mesh/mesh         |    `105.139 ms` |   `570.378 ms` |          `400.501 ms` |         `397.087 ms` |
| Contact-heavy concave mesh/mesh |    `163.956 ms` |   `804.559 ms` |          `564.147 ms` |         `556.138 ms` |
| Closed dense mesh/mesh          |    `747.173 ms` | `3,641.633 ms` |        `2,532.822 ms` |       `2,519.288 ms` |

FixedMathSharp now computes each triangle's basis-axis projections once per axis
and cancels identical positive common denominators during normalized-depth
ranking. Those policy-neutral deletions recovered roughly `28-30%` of the
initial exact dense-row cost without changing axis order, contact results, or
warmed `0 B` behavior. The ordinary convex row remains comparable because it
uses the existing convex-hull relation rather than the concave triangle-pair
generator.

The remaining gap is the measured cost of invoking the complete wide
triangle/triangle relation for every BVH-admitted candidate; candidate counts
and traversal complexity did not change. That evidence led to the per-candidate
profile recorded in the 2026-08-02 follow-up below. Do not restore the deleted
scalar SAT, add a narrowed prefilter, or create a second answer path that can
disagree with the full-domain authority. Preserved artifacts are under
`artifacts/benchmarks/2026-07-31-triangle-pair-baseline`,
`artifacts/benchmarks/2026-07-31-triangle-pair-gravitas-after`, and
`artifacts/benchmarks/2026-07-31-triangle-pair-after-denominator-cancellation`.

The 2026-08-01 closure rerun used the same 64-pair Short in-process job. Its
point estimates stayed within `-1.42%` to `+1.26%` of the final optimized run,
so it confirms the retained signal without supporting another performance claim.
MemoryDiagnoser reported fixed `78 B` / `624 B` readings on the longer
in-process rows; all 72 direct warmed Gravitas allocation guards, including the
concave and dense mesh paths, measured exactly `0 B`, so the direct guards
remain the runtime allocation authority; this document does not assign a cause
to the differing in-process MemoryDiagnoser readings. The closure artifacts are
under `artifacts/benchmarks/2026-08-01-triangle-pair-closure`.

The 2026-08-02 follow-up profiled the unchanged dense row and isolated generic
wide-multiply dispatch inside exact projection as the next shared cost. Raw
`Fixed64` coordinates were widened to `Signed192` even though each operand is a
proven signed one-word factor. FixedMathSharp now owns an exact
`Signed576`-by-`long` specialization, and triangle projection calls that owner
directly without changing the result width, axis order, tie behavior, contact
anchors, or public API.

| Row                             | Refreshed baseline | Retained change | Confirmation |
| ------------------------------- | -----------------: | --------------: | -----------: |
| Ordinary convex mesh/mesh       |         `4.836 ms` |      `4.933 ms` | control only |
| Concave mesh/mesh               |        `70.351 ms` |     `60.213 ms` |  `59.761 ms` |
| Dense concave mesh/mesh         |       `405.224 ms` |    `342.682 ms` | `343.474 ms` |
| Contact-heavy concave mesh/mesh |       `556.972 ms` |    `480.926 ms` | `480.773 ms` |
| Closed dense mesh/mesh          |          `2.566 s` |       `2.170 s` |    `2.155 s` |

The direct FixedMathSharp `TrianglePairPrimary` row improved from the prior
`64.221 us` closure to `54.33 us`, or `15.4%`, with `0 B` reported. All `18`
focused Gravitas triangle/concave/allocation regressions pass, and the direct
warmed guards remain the allocation authority at `0 B`; the small, variable
BenchmarkDotNet allocation readings are not treated as runtime allocations.

Common-denominator hoisting and eager/lazy second-edge preparation were also
measured and reverted because they did not produce a repeatable end-to-end gain
on the unchanged Gravitas rows. The optimized exact rows remain approximately
`2.9-3.7x` slower than the deleted scalar baseline, so the signal remained
material after the retained work. A final experimental pass tested an exact
signed two-limb multiplication specialization and invocation-local rigid frame
preparation. The direct specialization improved only `0.6%`; frame preparation
left the affected Gravitas rows between `0.28%` and `1.04%` slower. Both changes
were reverted exactly.

Evidence now favors reducing complete exact SAT evaluations; the tested two-limb
dispatch and frame preparation were not material. Revisit only through a
separate topology or exact-classifier design; do not grow the current relation
with more local special cases. The focused plans and evidence are preserved in
[`2026-08-02-exact-triangle-pair-throughput-plan.md`](done/2026-08-02-exact-triangle-pair-throughput-plan.md)
and
[`2026-08-02-experimental-triangle-pair-throughput-plan.md`](done/2026-08-02-experimental-triangle-pair-throughput-plan.md).
