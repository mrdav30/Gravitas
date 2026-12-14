# Benchmark Signal Hardening Backlog

Track measured performance, allocation, scaling, and benchmark-evidence concerns
outside active feature plans. Report correctness defects in the
[issue tracker](issue-tracker.md).

## Intake Rules

- Assign the next permanent `GRV-Benchmark-NNN` ID. The next ID is
  `GRV-Benchmark-047`. Keep IDs and anchors through promotion and closure.
- Require a benchmark, profiler trace, allocation guard, or repeated validation
  run. Record the revision, profile, command, affected workload, measurements,
  impact, and smallest experiment that could change the decision.
- Order active work by impact on representative workloads. Promote
  cross-subsystem work to a dated plan once the runtime phase and scope are
  reproducible.
- Close after verification or a documented decision. Keep the outcome, evidence
  link, and reopening condition. Preserve unique evidence in tracked records.

## Active Signals

### Experimental Signals

<a id="grv-benchmark-046"></a>

#### GRV-Benchmark-046 — Mixed capsule slab clearance against a closed mesh

With a closed unit cube penetrating the rounded end of a capsule slab by
one raw unit, `CollisionDetectionMixed.CheckPenetration` took **207.7–209.4 µs**
per call. Exact touch took 77.4–78.0 µs. The equivalent aligned cuboid took
7.7–7.8 µs and 1.5 µs respectively. All four cases allocated 0 B after
warmup. The following fixed step took 10.2 µs for mesh intrusion. The
[Mixed edit batches](2026-12-09-runtime-compound-editing-plan.md#mixed-compound-edit-batches)
confirmed that 16 blocked appends took **3.57–4.29 ms** against closed
cubes and **0.20–0.21 ms** against cuboids with identical allocations.

The [Step 3 probe](2026-12-09-runtime-compound-editing-plan.md#nonzero-axis-capsule-slab-verification)
used the changes committed as Gravitas `9dacc305` and FixedMathSharp
`78ec558`. The disposable Release probe ran with `DOTNET_TieredCompilation=0`
and `dotnet Probe.dll`, reversing the middle of three launches with
`--reverse`. To reproduce, use the 12 triangles in `MeshTestFixtures.CreateConvexCube()`
at (0, 0, 3) and one raw unit toward the origin. The centered slab has
radius 1/2, full length 5 and half-thickness 1. Both mesh cases charged
26 geometry units despite the timing difference.

In a separate untimed run, count entries to `TriangleCylinderContact.DoesPenetrate`
and calls to `TriangleCylinderAnalyticFeatures.TryGetBest` and
`TriangleCylinderEdgeContacts.TryGetContact` during the 16 appends.
Centered intrusion by one raw unit or 1/4 unit produced 16 visits, 16
support searches and 16 edge solves. Shifting the shallow case by 1/4 unit
along X avoided all edge solves but still needed 16 searches. Touch visited
192 triangles with no searches or edge solves. A 1/4-unit gap visited none.

Prioritize an exact early proof of penetration where a finite triangle edge
crosses the rounded end inside the slab height. Keep the full classifier
for inconclusive cases. Compare centered and offset batches, verify touch
and one-raw gaps, and preserve the allocation-free pair check.

<a id="grv-benchmark-045"></a>

#### GRV-Benchmark-045 — Repeated Mixed posture pair retirement

The warm allocation is resolved in the one-trigger workload. The posture call
went from 448 B to 0 B for planar and from 488 B to 0 B for spatial. The
following fixed step allocated 0 B in both revisions.

The first exact-axis changes reduced the paired planar trigger cycle
overhead from 62–64 µs to 28–30 µs. The split follow-up found that most of
the remaining publication cost was in native and Mixed partition refresh.
In that session's matched runs, the exact cardinal solve fell from about
8 µs to about 1 µs. The paired next-step delta fell from 18–19 µs to
8–10 µs, and the full paired overhead fell from 35–36 µs to 24–27 µs.
The complete posture request still takes roughly 16 µs. The cycle measured
0 B of warm allocation and produced identical raw contact and replay outputs.

The sixteen-request follow-up measured 393–443 µs in the Mixed trigger
case, 331–351 µs with disjoint triggers and 124–134 µs for bounded native
2D requests in `Both`. Warm allocation stayed at 0 B. Partition refresh
dominated the request profile. Passing the known awake state through
partition insertion matched replay and work counts, but the timing
direction varied across confirmation launches. Further tuning is deferred
until a host profile shows that a posture burst materially affects its frame
budget. Use disjoint and no-request controls when revisiting the signal.
[Batch profile, controls and timings](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#batched-posture-partition-refresh)

<a id="grv-benchmark-033"></a>

#### GRV-Benchmark-033 — 1,024-Actor 3D Partition Cost And First-Wake Spike

A first wake took 21.23–34.68 ms and allocated about 5.48 MB at X/Z cell
size 16. The warmed crowded p99 was 12.66 ms. If a representative scene misses
its budget, repeat the alternating fresh-process `verify-strategy-3d 1024 8` and
`1024 16` runs and collect frame-65 allocation stacks. Use the warmed soak and
matched replay as controls.
[Measurements and setup](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#matched-1024-actor-3d-xz-cell-sizes)

#### GRV-Benchmark-036 — First Dynamic Membership In A Planar Floor Partition

An eight-second ragdoll drop allocates 384 B on its first dynamic membership in
a floor-only partition. Reproduce on `d749e815` with
`verify-quality-ragdoll-duration --strict`. If representative first-touch bursts
exceed the host budget, compare first and repeated entry before choosing a
reservation policy.
[Reproduction and attribution](done/benchmark-signal-evidence.md#grv-benchmark-036--first-dynamic-membership-in-a-planar-floor-partition)

<a id="grv-benchmark-039"></a>

#### GRV-Benchmark-039 — First-Use Allocation In Spatial Heavy-Tip Chains

The six-pass 100:1 spatial chain allocates 3,024 B once after warmup. Run
`verify-quality-chain-duration` on `bb84d855` in either profile. If first visits
exceed the host budget, capture allocation stacks on frame 156 at 32 Hz and
frame 289 at 60 Hz and compare with repeat visits.
[Duration record](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)

#### GRV-Benchmark-024 — Curved-Contact Workload Frequency And Step Cost

Synthetic curved contacts cost up to 1.997 ms for one forced-contact warm reset
and step at 0 B/op. The 1,024-actor strategy scene performed zero work in the
instrumented curved paths. Use `verify-curved-workload` as a geometry control
and profile representative pair frequency and full-step tails before selecting
an optimization.
[Workloads and retained measurements](done/benchmark-signal-evidence.md#grv-benchmark-024--curved-contact-workload-frequency-and-step-cost)

#### GRV-Benchmark-014 — Exact Triangle-Pair Contacts Regress Dense Concave-Mesh Throughput

Exact 64-pair concave mesh rows remain about 2.9–3.7× slower than the original
scalar controls after the retained arithmetic optimizations. Re-run the matched
mesh rows if representative dense mesh contacts exceed budget. Investigate
reducing complete exact SAT evaluations through topology or exact
classification.
[Throughput experiments and original baseline](done/benchmark-signal-evidence.md#grv-benchmark-014--exact-triangle-pair-contacts-regress-dense-concave-mesh-throughput)

<a id="grv-benchmark-040"></a>

#### GRV-Benchmark-040 — Persistent Planar BVH Topology Under Relocation

At 128 bodies the selected BVH was 4.3% slower in the measured full
relocation/query frame. Freeze one evolved scene from the documented
lane-permutation workload and compare refitted and rebuilt trees if persistent
queries materialize as a host bottleneck. Check ordered hits, witnesses,
allocations, and total rebuild cost.
[Reproduction and measurements](done/benchmark-signal-evidence.md#grv-benchmark-040)

<a id="grv-benchmark-041"></a>

#### GRV-Benchmark-041 — High-Hit Planar Candidate Ordering Cost

Sorting cost is an open attribution question. Start with the six
`planar-ccd-frame` controls and profile a real many-hit consumer. If repeated
bounds lookup is material, compare sorting IDs with resolving bounds once per
candidate and verify ordering, warm allocation and retained memory.
[Reproduction and decision gate](done/benchmark-signal-evidence.md#grv-benchmark-041)

<a id="closed-signals"></a>

## Resolved Signals

Dates retain the recorded closure, which may precede the commit or package
release. Outcomes include verified fixes and documented no-further-change
decisions; historical validation is not a fresh run or release claim.

The evidence links lead to detailed reproducers, measurements, revisions,
commands and reopening criteria in the owning plans or
[archived records](done/2026-10-31-benchmark-signal-closeouts.md). Existing
signal anchors remain on the rows below.

| Signal                                                                                                                                                                                                    | Closed     | Outcome                                                                                                                                                                                    | Evidence                                                                                                                                 |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="grv-benchmark-044"></a>GRV-Benchmark-044 — Accepted spatial posture publication allocation | 2026-12-07 | Skipping empty native snapshots removes the measured 40 B per accepted spatial call. The warmed no-pair controls measured 0 B in ThreeD, Both, and Mixed. | [Allocation follow-up](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#mixed-pair-retirement-follow-up) |
| <a id="grv-benchmark-043"></a>GRV-Benchmark-043 — Opt-in quadratic drag step cost | 2026-12-07 | Warm 64-body steps cost +5.09% for 3D spheres, +1.58% for 3D cuboids, +5.84% for pure 2D cargo and +3.46% for Mixed cargo versus empirical drag. Measured warmed allocation was 0 B/op. | [Measurements and reopening criteria](done/2026-12-06-mass-dependent-linear-drag-plan.md#grv-benchmark-043-disposition) |
| <a id="grv-benchmark-042"></a>GRV-Benchmark-042 — Opt-in planar dissipation step cost | 2026-12-07 | Enabling dissipation at 64 bodies added about 98 µs per pure 2D step and 121 µs per Mixed step at Phase 2. Phase 3 found no repeatable regression in retained 3D or default-disabled planar cases. Warm allocation was 0 B/op. | [Baseline and reopening criteria](done/2026-10-16-body-dissipation-parity-and-configuration-plan.md#grv-benchmark-042-disposition) |
| <a id="grv-benchmark-037"></a><a id="grv-benchmark-037--finite-duration-of-legacy-constraint-contact-benchmarks"></a>GRV-Benchmark-037 — Finite duration of legacy constraint contact benchmarks          | 2026-11-11 | Documented the legacy rows as finite, strained-anchor controls and established the checked duration fixtures as the supported workload reference.                                          | [Disposition](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-037-disposition)                            |
| <a id="grv-benchmark-038"></a><a id="grv-benchmark-038--supported-ragdoll-full-step-tails-at-60-hz"></a>GRV-Benchmark-038 — Supported ragdoll full-step tails at 60 Hz                                    | 2026-11-11 | Factored, bounded exact rounding removes the recurring spatial ragdoll overruns at 32/60 Hz in the matched host runs. Rounding, replay and warm allocations match.                         | [Closeout](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-038-closeout)                                  |
| <a id="grv-benchmark-035"></a>GRV-Benchmark-035 — Warm pair growth in rotated cuboid stacks                                                                                                               | 2026-11-09 | Rejects all 20 disjoint acquisitions in the mixed-load stack capture and cuts warm allocation from 66,032 B to 7,752 B.                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-035)                                                              |
| <a id="grv-benchmark-034"></a><a id="grv-benchmark-034--rotated-cuboid-support-step-cost"></a>GRV-Benchmark-034 — Rotated cuboid support step cost                                                        | 2026-11-09 | Shared-frame exact levers reduce step cost with matching replay and allocations. The dense stress case remains above the 60 Hz interval.                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-034)                                                              |
| <a id="grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost"></a>GRV-Benchmark-031 — Ordinary open-mesh mixed full step                                                                             | 2026-11-01 | Certified patch/prism contacts reduce the ordinary step from 4.52 ms to 115 us at zero warm allocation; exit/group selection and small-control limits retained.                            | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost)                     |
| <a id="grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost"></a>GRV-Benchmark-030 — Pure 2D static population refresh                                                                      | 2026-11-01 | Exact unit-basis sampling cuts 64-static 2D full-step time by 46–52% at zero warm allocation; transform freshness and small-control limits retained.                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost)             |
| <a id="grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening"></a>GRV-Benchmark-029 — Dense mesh sweep cost                                                                              | 2026-10-31 | Certified patches/carriers and duplicate reuse cut query time by 96.6–99.9% at 2,048 triangles, with zero warm allocation; finite geometry and small-control limits retained.              | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening)         |
| <a id="grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension"></a>GRV-Benchmark-028 — Mixed broad phase with an empty opposite dimension                                             | 2026-10-31 | Skipped impossible distribution while preserving index refresh and cleanup; measured empty-population steps improve 30–42% at zero warm allocation.                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension)     |
| <a id="grv-benchmark-027--nonconvex-rotational-ccd-step-cost"></a>GRV-Benchmark-027 — Nonconvex rotational CCD step cost                                                                                  | 2026-10-31 | Deferred exact contact materialization cuts measured cone steps by 59–64% and the pressed-capsule episode by 65%, at zero warm allocation; conservative progress limits remain documented. | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-027--nonconvex-rotational-ccd-step-cost)                          |
| <a id="grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation"></a>GRV-Benchmark-032 — First isolated 2D pair-owner deactivation allocation                                              | 2026-10-30 | Removed first-lookup boxing in SwiftCollections; cold collection queries and unchanged 2D teardown allocate zero bytes.                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation)        |
| <a id="grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost"></a>GRV-Benchmark-026 — Initial generic convex mesh contact cost                                                           | 2026-10-30 | Deferred GJK witnesses and certified whole-patch sweeps reduce measured contact costs while retaining query tolerances and zero warm allocation.                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost)         |
| <a id="grv-benchmark-025--debug-ragdoll-steady-state-allocations"></a>GRV-Benchmark-025 — Debug ragdoll steady-state allocations                                                                          | 2026-10-30 | Restored the warmed ragdoll guard; current runs allocate zero, while the historical 4.3 MB signal remains unattributed.                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-025--debug-ragdoll-steady-state-allocations)                      |
| <a id="grv-benchmark-018--complete-trianglecylinder-contact-cost"></a>GRV-Benchmark-018 — Complete triangle/cylinder contact cost                                                                         | 2026-10-06 | Reduced exact triangle/cylinder costs through reciprocal-chart and opposite-direction reuse; warm allocation remains zero.                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-018--complete-trianglecylinder-contact-cost)                      |
| <a id="grv-benchmark-019--complete-trianglecone-contact-cost"></a>GRV-Benchmark-019 — Complete triangle/cone contact cost                                                                                 | 2026-10-06 | Reduced complete triangle/cone costs through measured exact-geometry refinements; scene-capacity evidence remains experimental.                                                            | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-019--complete-trianglecone-contact-cost)                          |
| <a id="grv-benchmark-020--complete-capsulecircle-slab-contact-cost"></a><a id="capsule-rim-cost-relationship-grv-benchmark-020-and-021"></a>GRV-Benchmark-020 — Complete capsule/circle-slab contact cost | 2026-10-05 | Reduced exact capsule/circle-slab costs through shared root and output refinements; warm allocation remains zero.                                                                          | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-020--complete-capsulecircle-slab-contact-cost)                    |
| <a id="grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost"></a>GRV-Benchmark-021 — Complete capsule/stadium-slab curved contact cost                                                     | 2026-10-05 | Reduced exact capsule/stadium-slab costs with root isolation and certified-sign refinements; warm allocation remains zero.                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost)            |
| <a id="grv-benchmark-023--circle-workload-partition-and-grounding-scaling"></a>GRV-Benchmark-023 — Circle workload partition and grounding scaling                                                        | 2026-10-04 | Retained partition, grounding and 2D gathering improvements; published scaling costs support the no-further-change decision.                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-023--circle-workload-partition-and-grounding-scaling)             |
| <a id="grv-benchmark-022--exact-pure-2d-circle-contact-cost"></a>GRV-Benchmark-022 — Exact pure-2D circle contact cost                                                                                    | 2026-10-02 | Retained the exact 2D circle contact owner after shared normalization improvements; partition and grounding scaling has a separate closeout.                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-022--exact-pure-2d-circle-contact-cost)                           |
| <a id="grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs"></a>GRV-Benchmark-012 — Mixed discrete broad-phase allocation at 32 pairs                                                    | 2026-08-04 | Corrected benchmark lifecycle and layout; independent rotational and broad-phase controls reproduce zero warm allocation.                                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs)           |
| <a id="grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans"></a>GRV-Benchmark-017 — Mixed public sweep traversal on extreme sparse-grid spans                                    | 2026-08-04 | Adopted GridForge's two-tier active-grid index, removing extreme sparse-span traversal cost while retaining deterministic query order.                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans)   |
| <a id="grv-benchmark-013--mesh-scale-rebuild-allocation"></a>GRV-Benchmark-013 — Mesh scale rebuild allocation                                                                                            | 2026-08-03 | Builds convex support topology once and refits mesh scaling transactionally; measured subdivision allocation falls to zero.                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-013--mesh-scale-rebuild-allocation)                               |
| <a id="grv-benchmark-015--exact-3d-contact-response-ordinary-throughput"></a>GRV-Benchmark-015 — Exact 3D contact-response ordinary throughput                                                            | 2026-08-03 | Improved exact 3D contact-response throughput with aligned-frame anchors, retaining zero warm allocation.                                                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-015--exact-3d-contact-response-ordinary-throughput)               |
| <a id="grv-benchmark-016--exact-canonical-obb-ordinary-throughput"></a>GRV-Benchmark-016 — Exact canonical OBB ordinary throughput                                                                        | 2026-08-03 | Improved canonical OBB throughput by reusing one exact relative-frame kernel per relation.                                                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-016--exact-canonical-obb-ordinary-throughput)                     |
| <a id="grv-benchmark-011--physics-material-combine-numeric-hardening"></a>GRV-Benchmark-011 — Physics-material combine numeric hardening                                                                  | 2026-07-13 | Hardened material averaging and geometric-mean edge cases without a credible measured response regression.                                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-011--physics-material-combine-numeric-hardening)                  |
| <a id="grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost"></a>GRV-Benchmark-010 — Checked mesh scale and thin-shell cache cost                                                              | 2026-07-12 | Retained checked linear-time mesh rebuilding and cached validated shell/volume properties; repeated reads allocate zero.                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost)                |
| <a id="grv-benchmark-009--replay-hash-collider-id-churn-scaling"></a>GRV-Benchmark-009 — Replay hash collider-ID churn scaling                                                                            | 2026-07-05 | Replaced ID-peak replay scans with reusable collider slots, dense live traversal and canonical replay ordinals.                                                                            | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-009--replay-hash-collider-id-churn-scaling)                       |
| <a id="grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation"></a>GRV-Benchmark-008 — Pure 2D response position-correction repartition allocation                                | 2026-06-28 | Reuses retained partitions and GridForge's inline partition storage for allocation-free response repartitioning.                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation) |
| <a id="grv-benchmark-005--swiftcollections-sort-hot-path-allocation"></a>GRV-Benchmark-005 — SwiftCollections sort hot-path allocation                                                                    | 2026-06-24 | Adopted SwiftCollections allocation-free sorting and sorted-key APIs; removed Gravitas's sorting workaround.                                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-005--swiftcollections-sort-hot-path-allocation)                   |
| <a id="grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal"></a>GRV-Benchmark-006 — Mixed mesh finite-slab triangle scaling signal                                                          | 2026-06-24 | Added mesh candidate diagnostics and scaling controls; ordered lower-bound candidates improve convex-source mesh sweeps.                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal)              |
| <a id="grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry"></a>GRV-Benchmark-001 — Pure 2D dynamic CCD candidate asymmetry                                                                        | 2026-06-23 | Introduced planar CCD candidate indexing and avoided mixed indexing in pure 2D mode.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry)                     |
| <a id="grv-benchmark-002--3d-shape-exact-false-positive-cost"></a>GRV-Benchmark-002 — 3D shape-exact false-positive cost                                                                                  | 2026-06-23 | Uses exact-source sweeps before conservative sphere fallback for non-sphere static CCD movers.                                                                                             | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-002--3d-shape-exact-false-positive-cost)                          |
| <a id="grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal"></a>GRV-Benchmark-007 — 3D dynamic shape-exact BDN allocation signal                                                              | 2026-06-23 | Added exact-sweep bounds rejection to remove the dynamic false-positive allocation/time scaling signal.                                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal)                |
| <a id="grv-benchmark-003--3d-full-runtime-ccd-allocation"></a>GRV-Benchmark-003 — 3D full-runtime CCD allocation                                                                                          | 2026-06-23 | Adopted GridForge's caller-owned, allocation-free line tracing for full-runtime CCD.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-003--3d-full-runtime-ccd-allocation)                              |
| <a id="grv-benchmark-004--grounding-raycast-probe-allocation"></a>GRV-Benchmark-004 — Grounding raycast probe allocation                                                                                  | 2026-06-23 | Applied the same tracing fix to eliminate automatic grounding-ray allocation.                                                                                                              | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-004--grounding-raycast-probe-allocation)                          |

## Watch Items

- **Fresh-context 256-actor planar tails.** Three of 320 active frames exceeded
  16.67 ms in one of five fresh processes, with a 42.45 ms maximum. The warmed
  soak recorded zero misses in 20,480 frames. If misses recur under matched host
  conditions, repeat `verify-strategy-2d` in fresh processes and collect
  frame-level timing, work counts and allocation evidence around the affected
  stages.
  [Baseline and soak record](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#baseline-frame-captures)
- **Sixteen awake rotated stacks.** All 768 six-pass homogeneous steps per side
  in the final #038 retake exceeded 16.67 ms despite matching support and zero
  warm allocation. No 2/6/12 setting met the interval in every earlier launch,
  and two passes lost support in the mixed-load control. If representative
  density exceeds the host's reserved budget, follow [#034](#grv-benchmark-034)
  and isolate the six-pass compact-normal rejections with equal-work replay and
  support checks. Mixed-load membership and scratch growth has its own
  recurrence condition in [#035](#grv-benchmark-035).
  [Density sweep](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#sustained-rotated-stack-density)
  ·
  [#038 retake](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-038-closeout)
- **Long-duration heavy-tip chain travel.** The six-pass 2D and 3D controls
  reach about 1.146–1.151 units against the provisional one-unit tip travel
  bound at 32 and 60 Hz. Anchor gaps and the input-work energy bounds hold. If a
  host needs a tighter travel bound, compare axial and lateral travel with
  actual anchor separation and a zero-input control. The unrestricted chain can
  move about its pinned root.
  [Duration quality results](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)
- Mixed full-runtime CCD rows were heavier than pure 2D or pure 3D rows at
  `1024` bodies. This is expected because mixed mode exercises both dimensions
  and the mixed broad phase. Revisit if the gap grows after the 3D allocation
  RCA or if mixed CCD becomes an immediate release-critical target.
- Pure 3D swept-sphere dense mesh target rows are visible through
  `MeshQuery3DTriangleScalingBenchmarks` and still scale linearly with triangle
  candidate volume: `550.1 us`, `2.145 ms`, and `8.638 ms` at `128`, `512`, and
  `2048` triangles. The lower-bound ordering optimization was adopted only for
  convex-source sweeps against concave mesh targets, where it proved a real
  bottleneck reduction. Revisit swept-sphere mesh pruning if host workloads need
  many analytic sphere casts against dense single-mesh colliders rather than
  partitioned/decomposed mesh geometry.
- Benchmark publishing, external baseline storage, CI gating, and host-visible
  CCD counters are tracked in
  [`2026-06-21-benchmark-publishing-and-ccd-diagnostics-plan.md`](2026-06-21-benchmark-publishing-and-ccd-diagnostics-plan.md).
