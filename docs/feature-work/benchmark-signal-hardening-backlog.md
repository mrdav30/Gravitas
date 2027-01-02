# Benchmark Signal Hardening Backlog

Track independently actionable performance, allocation, scaling and evidence
concerns. Send correctness defects to the [issue tracker](issue-tracker.md).
See [Active Coordination](feature-work-overview.md#active-coordination) for
the work order across plans.

## Intake Rules

- Keep experiments, rejected alternatives and phase results in the owning
  plan. Add a signal when a measured problem needs an independent decision,
  follow-up or reopening condition. This applies whether the problem predates
  the plan or emerges during it. Update an existing signal for another cause
  of the same miss. Resolve introduced regressions in the same change
  or record the user's explicit acceptance, scope and reopening trigger.
- Assign the next permanent `GRV-Benchmark-NNN` ID. The next ID is
  `GRV-Benchmark-065`. Keep IDs and anchors through promotion and closure.
- Require a benchmark, profiler trace, allocation guard, or repeated validation
  run. Record the revision, profile, command, affected workload, measurements,
  impact, and smallest experiment that could change the decision. Link the
  exact plan section for details. Summarize the current evidence, conflicting
  results, owner and decision here. Keep standalone recipes for findings
  without a detailed owning record.
- Use **Active Signals** for investigations committed to the work queue
  or assigned to a specific plan phase. Link the owning phase when applicable.
  Use **Experimental Signals** when further work depends on evidence of
  gameplay impact or another stated condition. Record what would justify
  promotion. A plan reference alone does not change the classification.
- Order active work by impact on representative workloads. Promote
  cross-subsystem work to a dated plan once the runtime phase and scope are
  reproducible.
- Identify the next decision and owning plan for each active signal.
  For blocked work, name the dependency, owner and proof needed to resume.
  A provisional tradeoff stays open until its follow-up is decided.
- Resolve with a verified fix, a measured capacity boundary or a supported
  no-change decision. Record affected loads, quality, evidence, remaining
  risk, owner and reopening condition. For a boundary, include the last
  passing and first stressed loads, budgets and recovery. State any
  unmet goal plainly. A faster component or one successful rerun alone
  cannot close a signal. Keep inconclusive results open.

## Active Signals

**2027-01-02 · Three assigned decisions.** Parity owns [049](#grv-benchmark-049)
and [051](#grv-benchmark-051). The NativeAOT plan owns [062](#grv-benchmark-062).
[050](#grv-benchmark-050) is resolved. Keep [061](#grv-benchmark-061)
Experimental after scripted verification. Follow [Active Coordination](feature-work-overview.md#active-coordination)
for sequencing.

<a id="grv-benchmark-049"></a>

#### GRV-Benchmark-049 — Planar fixed steps slow with retired joint IDs

[Parity Phase 14A](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14a) · [Reproduction and evidence](done/capacity-signal-evidence.md#grv-benchmark-049)

With one live joint, 8,192 retired IDs raised step times from
9.6–9.9 to 35.6–36.4 µs planar and 23.0–24.3 to 52.0–53.1 µs spatial
in the `2874ea60` comparison. Isolate island and sleep traversal with
empty, sparse and dense controls. Decide whether ordered live traversal
pays for its registration and removal cost while preserving identity,
solve order, events and replay.

<a id="grv-benchmark-051"></a>

#### GRV-Benchmark-051 — Residual Mixed step cost with one sleeping population

[Parity Phase 14B](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14b) · [Reproduction and evidence](done/capacity-signal-evidence.md#grv-benchmark-051)

With 64 sleepers on `8a90ecf7`, native and Mixed medians were
309 and 456 µs planar, 512 and 674 µs spatial. Launches varied.
Repeat both directions with first opposite registration and last
retirement. If representative budgets hold, record a no-change decision
and reopen on a repeatable miss. Otherwise isolate index refresh,
sleep and cleanup before tuning.

<a id="grv-benchmark-062"></a>

#### GRV-Benchmark-062 — Repeat physics allocations in NativeAOT sessions

[Windows baseline](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#windows-allocation-baseline) · [Phase 9 history](done/capacity-startup-evidence.md#native-warm-allocations)

**Active, queued for [Phase 2](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md#phase-2--locate-the-repeat-allocations).**
On `30fa7769`, NativeAOT added 7,200 B per repeat spatial volley cycle
at both sizes, 2,208 B planar and 13,056 B per arena cycle even without
fire. Default JIT allocated zero physics bytes in those same cycles.
The [2027-01-02 Windows check](done/capacity-melee-evidence.md#integrated-comparison)
confirmed 7,200 bytes per repeated 512-shot spatial volley on both
`7583eb0d` and the candidate. The open battle recorded zero.
The [Phase 10 comparison](done/capacity-startup-evidence.md#phase-10)
on `dd969b5b` reproduced 13,056 B in the second 128-player spatial
objective cycle in all four NativeAOT launches, with or without
rehearsal. The 512-body spatial battle still recorded zero after
the first wave.
The [replay controls](done/capacity-signal-evidence.md#scheduled-replay-cost)
also reproduced allocations in advancing Mixed worlds on Windows
NativeAOT, even with separated populations. Four steps with 1,024
movers per dimension allocated 59,520 B on both `49e28af4` and the
revision. Warm fixed-state hashes allocated zero. Include the separated
Mixed and Both controls when isolating the step.
Gravitas will refresh both OS controls, isolate callbacks and count actual
partition visits before assigning the allocating operation to an owner.

## Experimental Signals

<a id="grv-benchmark-061"></a>

#### GRV-Benchmark-061 — First gameplay actions stall after initial warmup

[Capacity Phase 10](done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10) · [Reproduction and evidence](done/capacity-signal-evidence.md#grv-benchmark-061)

**2027-01-02 · Experimental after the scripted checks.** The [paced screen](done/capacity-startup-evidence.md#phase-10)
on `dd969b5b` cleared all 768 scenario deadlines in rehearsed
1,024-body spatial melee, with 41 physics misses. The 512-shot
control cleared all 16 rehearsed impacts. In the 128-player spatial
objective, practice through respawn missed twice at impact but a
complete cycle cleared both runs. Start with direct entry on
NativeAOT. Disposable rehearsal increased first movement cost in the
512-body spatial battle. Gravitas has completed the scripted comparison.
A future integration project owns the game scheduler, deployment,
memory limits and reserve. Compare first movement, impact, refill
and subsequent holds against the earlier tradeoffs below.

In the [scheduled replay comparison](done/capacity-signal-evidence.md#scheduled-replay-cost)
the revised spatial battle still missed 8 of 256 scenario deadlines
at 512 bodies and 25 of 256 at 1,024 on direct entry with default JIT.
All were in the first wave. After rehearsal both sizes cleared every
scenario deadline. Retain these as cold controls. Promote on repeated
losses after rehearsal or a new reproducible physics cost.

**2027-01-02 · Dense hex follow-up.** The [moving formations](done/capacity-melee-evidence.md#dense-hex-coverage-before-phase-10)
still spend 37–38 ms on the first 512-body JIT step, down from 62–63 ms.
The smaller rectangular and sparse controls cost 0.06 and 0.15 ms
more per step after 128 unpaced ticks. Both improved after 1,024 ticks.
At 32 Hz both improved in all four pairs each after 128 ticks.
For the 512-shot volley, six waves cost 4.14% more physics time,
mostly during march and settle in the first two waves. Over 24
waves, the first two cost 18.68 ms more per launch on average.
Later waves recovered most of that cost. Across 12 pairs, physics
misses fell from 65 to 56 but impact misses rose from 53 to 56.
Neither build missed a scenario deadline. The [paced movement check](done/capacity-startup-evidence.md#first-movement-on-hex-grids)
and [volley comparison](done/capacity-startup-evidence.md#first-actions-and-later-encounters)
covered automatic probes, march, settle and the first two waves.
Retain the [catch-up control](done/capacity-startup-evidence.md#how-much-practice-helped).
Revisit if the cost persists after rehearsal or erodes the host's reserve.

**2027-01-02.** In the [post-merge comparison](done/capacity-melee-evidence.md#post-merge-impact-and-coverage-check),
foreground compilation occupied 5.73–6.91 ms of frame 94 before and
after the receiver corrections. On the subsequent GridForge and Gravitas
candidate, 512-shot spatial impact misses in the first eight waves after
rehearsal rose 53 → 74 of 112 running flat out. At 32 Hz impact misses
fell 1 → 0 of 32, with one candidate scenario miss during march.
In longer runs all 168 later impacts fit on both builds. NativeAOT
battle loading allocated about 1 MB less but a collection landed on
frame 9. First approaches over 10 ms rose 0 → 11 of 12. Later misses
varied, including a 51 ms idle tick. Separate direct launch, disposable
rehearsal and sustained play. Check first-movement allocations and
collection timing before changing warmup policy. Revisit on repeated
host deadline misses or loss of warmed reserve.

**Accepted for draft review, 2027-01-01.**
[Spatial volley startup](done/capacity-volley-and-replacement-evidence.md#final-volley-check)
against `fe52c010`. After eight rehearsal waves, the initial box-only
change raised early 512-shot impact misses from 13 to 33 of 48.
After optimizing the query loops and separating individual address
checks, 14 paired launches recorded 21/112 versus 36/112 on the
reference. Mean impact fell from 10.32 to 8.94 ms, but pooled median
rose from 8.38 to 9.18 ms. At 1,024, first-eight-wave scenario p99
rose from 16.00 to 17.03 ms and misses from 8 to 10 of 7,168.
Repeat at host cadence. Check frame 30 and automatic CCD launch and
flight separately. Reopen 059 if a host loses headroom at 512.

**Provisionally accepted for review, 2027-01-01.** Across 20 paced
1,024-body spatial pairs against `0a792ccd`, scenario p99 improved
73.74 → 69.23 ms. Physics misses rose 907 → 973, including 0 → 12 on
frame 47. Both builds missed 284 scenario deadlines, with two misses
moving to frames 97 and 161. Unpaced p99 rose 90.29 → 96.65 ms and
reversed on repeat. Keep both results.

Compare direct entry, paced rehearsal and later holds. Check unpaced
frames 16–18 separately. Retain short third-world, planar, volley and
arena controls. Charge loading, memory, late starts and recovery before
recommending a host policy. Revisit any repeat after rehearsal or spread
into later encounters before claiming startup capacity. Promote if
a scripted control repeatedly loses its rehearsed deadline or warmed
reserve, or a downstream trace isolates a new physics startup cost.
A missing game loop by itself requires no further Gravitas work.

<a id="grv-benchmark-060"></a>

#### GRV-Benchmark-060 — 128-player arena exceeds 60 Hz budgets

**Experimental since 2026-12-28.** [Arena commands](../../tests/Gravitas.Benchmarks/SCENARIOS.md#multiplayer-action-arena-at-60-hz)
· [Phase 8 controls](done/capacity-arena-evidence.md#arena-follow-ups)

Run `sustain measure arena-3d 128 objective` at 60 Hz with synchronized
fire. In the [box contact comparison](done/capacity-arena-evidence.md#arena-box-sphere) against
`dad8d791`, median warmed impact physics fell from 3.78 to 3.53 ms.
Impact p99 rose from 4.41 to 4.46 ms. Each build missed 5 ms once in
440 impacts. All 39,600 later scenario ticks per build fit 16.67 ms.
[Shorter controls](done/capacity-startup-evidence.md#first-gameplay-action) still recorded occasional
misses. Track the 88 scenario bytes during registration separately.

Promote when a repeatable warmed miss with equivalent work points to a
specific phase. Retain both layouts, both firing orders, 64 players and
planar controls in the [integration handoff](done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#future-integration-handoff).
Keep cold entry in [061](#grv-benchmark-061). Recheck [hit ownership and CCD limits](done/capacity-arena-evidence.md#arena-follow-ups)
when the firing lanes or demand change.
[Earlier measurements](https://github.com/mrdav30/Gravitas/blob/3d321e84c0c6a16f2885d4a823907812291c0a6c/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-060)

<a id="grv-benchmark-053"></a>

#### GRV-Benchmark-053 — Swept orbit cost depends on origin placement

[Phase 5 motion controls](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#motion-and-edit-costs) · [Reproduction and evidence](done/capacity-signal-evidence.md#grv-benchmark-053)

In the `1fb4fbd4` spacing sweep, narrowing admission
changed 28 of 180 authoritative results and another six cache-only
hashes. Retain conservative bounds. Promote only for a demonstrated
host budget miss at the measured density. Require a fixed-point proof
and the unresolved-stop, full-turn, clipped-path, shared-voxel and
[containment](issue-tracker.md#grv-issue-204) controls before reducing work.

<a id="grv-benchmark-052"></a>

#### GRV-Benchmark-052 — Joint registration allocation spikes during churn

On 2026-12-19 a disposable .NET 10 Release probe on Windows x64 ran
`dotnet Probe.dll 1536` with tiering disabled. Use the
[Phase 3 burst recipe](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#articulation-costs)
to rebuild the workload. Four six-link registrations per sample, each followed
by removal, reached 32,320 issued joint IDs with at most 20 live. On `a6a90d00`
and the candidate the median and maximum calling-thread allocations were 8,480
and 1,581,392 B planar and 10,240 and 1,583,152 B spatial. Removals allocated
zero. These bursts can matter for hosts that continually replace actors. Capture
allocation stacks and peak IDs at each growth boundary and compare pre-sized
storage before changing the registration index. Signal 049 measures subsequent
fixed steps separately.

<a id="grv-benchmark-045"></a>

#### GRV-Benchmark-045 — Repeated Mixed posture pair retirement

The warm allocation is resolved in the one-trigger workload. The posture call
went from 448 B to 0 B for planar and from 488 B to 0 B for spatial. The
following fixed step allocated 0 B in both revisions.

The first exact-axis changes reduced the paired planar trigger cycle overhead
from 62–64 µs to 28–30 µs. The split follow-up found that most of the remaining
publication cost was in native and Mixed partition refresh. In that session's
matched runs, the exact cardinal solve fell from about 8 µs to about 1 µs. The
paired next-step delta fell from 18–19 µs to 8–10 µs, and the full paired
overhead fell from 35–36 µs to 24–27 µs. The complete posture request still
takes roughly 16 µs. The cycle measured 0 B of warm allocation and produced
identical raw contact and replay outputs.

The sixteen-request follow-up measured 393–443 µs in the Mixed trigger case,
331–351 µs with disjoint triggers and 124–134 µs for bounded native 2D requests
in `Both`. Warm allocation stayed at 0 B. Partition refresh dominated the
request profile. Passing the known awake state through partition insertion
matched replay and work counts, but the timing direction varied across
confirmation launches. Further tuning is deferred until a host profile shows
that a posture burst materially affects its frame budget. Use disjoint and
no-request controls when revisiting the signal.
[Batch profile, controls and timings](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#batched-posture-partition-refresh)

#### GRV-Benchmark-036 — First Dynamic Membership In A Planar Floor Partition

An eight-second ragdoll drop allocates 384 B on its first dynamic membership in
a floor-only partition. Reproduce on `d749e815` with
`verify-quality-ragdoll-duration --strict`. If representative first-touch bursts
exceed the host budget, compare first and repeated entry before choosing a
reservation policy.
[Reproduction and attribution](done/benchmark-signal-evidence.md#grv-benchmark-036--first-dynamic-membership-in-a-planar-floor-partition)

On 2026-12-19 the Windows x64 Release control measured 304 B once per planar
drop, on frame 40 at 32 Hz and 238 at 60 Hz. The complete strict reports matched
on `a6a90d00` and the Phase 3 candidate.

<a id="grv-benchmark-039"></a>

#### GRV-Benchmark-039 — First-Use Allocation In Spatial Heavy-Tip Chains

The six-pass 100:1 spatial chain allocates 3,024 B once after warmup. Run
`verify-quality-chain-duration` on `bb84d855` in either profile. If first visits
exceed the host budget, capture allocation stacks on frame 156 at 32 Hz and
frame 289 at 60 Hz and compare with repeat visits.
[Duration record](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#duration-quality-at-2612-passes)

On 2026-12-19 the same spatial workload allocated 2,592 B once at each of those
frames on Windows x64 Release. Planar chains allocated zero. The duration
reports matched exactly across `a6a90d00` and the
[Phase 3 candidate](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-3).

#### GRV-Benchmark-024 — Curved-Contact Workload Frequency And Step Cost

The original synthetic curved contacts cost up to 1.997 ms for one
forced-contact warm reset and step at 0 B/op. The 1,024-actor strategy scene
performed zero work in the instrumented curved paths. Use
`verify-curved-workload` as a geometry control and profile representative pair
frequency and full-step tails before selecting an optimization.
[Workloads and retained measurements](done/benchmark-signal-evidence.md#grv-benchmark-024--curved-contact-workload-frequency-and-step-cost)

The
[Phase 10 comparison](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-measurements)
on 2026-12-20 retained all 16 traces with zero warm physics allocations. The
oblique cone had the highest mean step cost at 2.212 ms on `4bda373c` and 2.017
ms with the correction. These forced contacts still leave representative
frequency open.

#### GRV-Benchmark-014 — Exact Triangle-Pair Contacts Regress Dense Concave-Mesh Throughput

Exact 64-pair concave mesh rows remain about 2.9–3.7× slower than the original
scalar controls after the retained arithmetic optimizations. Re-run the matched
mesh rows if representative dense mesh contacts exceed budget. Investigate
reducing complete exact SAT evaluations through topology or exact
classification.
[Throughput experiments and original baseline](done/benchmark-signal-evidence.md#grv-benchmark-014--exact-triangle-pair-contacts-regress-dense-concave-mesh-throughput)

The
[Phase 10 comparison](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-10-measurements)
on 2026-12-20 repeated the dense and contact-heavy 64-pair methods against
`4bda373c`. Both returned 64 contacts with no warm allocation. The
exact-versus-scalar cost question remains open.

<a id="grv-benchmark-040"></a>

#### GRV-Benchmark-040 — Persistent Planar BVH Topology Under Relocation

At 128 bodies the selected BVH was 4.3% slower in the measured full
relocation/query frame. Freeze one evolved scene from the documented
lane-permutation workload and compare refitted and rebuilt trees if persistent
queries materialize as a host bottleneck. Check ordered hits, witnesses,
allocations, and total rebuild cost. The
[Phase 11 control](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11-measurements)
retained the 1,224 B relocation peak on both builds.
[Reproduction and measurements](done/benchmark-signal-evidence.md#grv-benchmark-040)

<a id="grv-benchmark-041"></a>

#### GRV-Benchmark-041 — High-Hit Planar Candidate Ordering Cost

Sorting cost is an open attribution question. Start with the six
`planar-ccd-frame` controls and profile a real many-hit consumer. If repeated
bounds lookup is material, compare sorting IDs with resolving bounds once per
candidate and verify ordering, warm allocation and retained memory. The
[Phase 11 controls](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-11-measurements)
preserved outputs and warm allocation across all six planar scenes. The paired
32-body medians increased, while a separate repeat overlapped baseline and 128
uniform moved in the other direction. Profile the 32-body case under controlled
load before attributing the difference to sorting.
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

| Signal                                                                                                                                                                                                    | Closed     | Outcome                                                                                                                                                                                                                        | Evidence                                                                                                                                 |
| --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ---------------------------------------------------------------------------------------------------------------------------------------- |
| <a id="grv-benchmark-064"></a>GRV-Benchmark-064 — Debug capsule clearance allocation | 2027-01-02 | Fixed. Fill triangle indices directly in stack spans. Reopen if a blocked reconfiguration allocates or changes its budget or publication behavior. | [Capsule clearance](#capsule-clearance) |
| <a id="grv-benchmark-050"></a>GRV-Benchmark-050 — Replay pair traversal | 2027-01-02 | Fixed. Sort retained pairs by registration order in native and Mixed hashes. Empty sections skip pair searches. Both hash modes keep their schemas. First-use buffer growth accepted with zero warm hash allocations. Reopen for repeated deadline losses attributable to scheduled hashing or a new contact-density limit. | [Scheduled battle and lattice](done/capacity-signal-evidence.md#scheduled-replay-cost) · [Parity 14A](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-14a) |
| <a id="grv-benchmark-058"></a>GRV-Benchmark-058 — Dense melee | 2027-01-01 | At 32 Hz retain 512 with occasional spatial misses. At 1,024 all 320 clashes fit 10 ms at 1,280 pairs in 2D and 768 in 3D. At 1,536 and 1,280 respectively, misses recurred. Isolated scenario misses recovered next tick on the lighter fronts. Packed fire remains rejected. Gravitas reopens for denser demand, lost reserve or changed contact response. Startup stays with 061. | [Density and recovery](done/capacity-melee-evidence.md#dense-combat-boundary) · [Packed handoffs](done/capacity-melee-evidence.md#packed-receiver-handoffs) · [Earlier evidence](done/capacity-signal-evidence.md#grv-benchmark-058) |
| <a id="grv-benchmark-059"></a>GRV-Benchmark-059 — Synchronized volleys | 2027-01-01 | Measured boundary. After wave eight on `050e7cf3`, 512 and 1,024 spatial shots missed 0/304 and 66/304 impacts respectively. The [later 512 control](done/capacity-melee-evidence.md#dense-hex-coverage-before-phase-10) missed 3/192 in waves 9–24. Reopen for a larger host burst or lost reserve. Keep packed ranks with 058 and startup with 061. | [Range and battle](done/capacity-volley-and-replacement-evidence.md#synchronized-shots) · [Earlier evidence](done/capacity-signal-evidence.md#grv-benchmark-059) |
| <a id="grv-benchmark-057"></a>GRV-Benchmark-057 — Formation replacement | 2027-01-01 | Measured boundary. Reused 2,048-body planar waves fit. At 32 Hz under fire, 48 spatial arrivals every two seconds fit at 512, while 96 at 1,024 still stressed contact response. Reopen for wider fronts, greater churn, lost reserve or changed exact arithmetic. | [Replacement decisions](done/capacity-volley-and-replacement-evidence.md#replacing-actors) · [Earlier evidence](done/capacity-signal-evidence.md#grv-benchmark-057) |
| <a id="grv-benchmark-063"></a>GRV-Benchmark-063 — Intermittent allocation in the spatial link pool guard | 2027-01-01 | Warm the first removal for each closed storage type. All 1,024 fresh rentals and the first contact of fresh replacements still require zero bytes. Reopen on a warm allocation or missed rental. | [Linux isolation](#link-pool-first-use) |
| <a id="grv-benchmark-033"></a>GRV-Benchmark-033 — Distributed spatial wake and first-contact cost | 2026-12-29 | Deferred sleeping cells and compact contact reuse removed the repeated allocation and reduced unit-world first wake from 14,553,952 to 103,120 B. Retain as a 60 Hz control. Reopen on recurring growth, replay drift or repeated physics overruns attributable to distribution. | [Results and remaining tails](done/capacity-movement-evidence.md#distributed-wake-closeout) · [Original sizes](done/2026-10-06-evolving-game-capacity-and-soak-plan.md#matched-1024-actor-3d-xz-cell-sizes) |
| <a id="grv-benchmark-055"></a>GRV-Benchmark-055 — Off-center discrete rotation | 2026-12-29 | Synchronized crossings at 1,024 bodies now replace 160 regional memberships per step, down from 9,216 voxel memberships. Keep both pivot layouts and the shifted controls. Reopen on renewed departure cost, repeated motion overruns, warm allocations or replay drift. | [Rotation and remaining tails](done/capacity-movement-evidence.md#regional-rotation) · [Earlier evidence](https://github.com/mrdav30/Gravitas/blob/68c5b417ccdba8b376e08d3edbbfb13105036643/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-055) |
| <a id="grv-benchmark-056"></a>GRV-Benchmark-056 — Supported 3D formation movement | 2026-12-29 | Close the repeated coverage and distribution cost. On unit voxels with default scans and compilation, 512 missed 0/768 steps. At 1,024, misses fell from 115 to 6 of 768. Keep host replacement under [057](#grv-benchmark-057). Reopen on a repeatable support or partition bottleneck, new warm allocations or replay drift. | [Formation across layouts](done/capacity-movement-evidence.md#formation-layouts) · [Earlier evidence](https://github.com/mrdav30/Gravitas/blob/2011ca82ecdfb6028d6ae530b872f639ae07bbce/docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-056) |
| <a id="grv-benchmark-054"></a>GRV-Benchmark-054 — Spatial free fall allocates on step 240                                                                                                                 | 2026-12-20 | First-use partition and trace storage grew once. Warming an interior pose moved both costs to setup.                                                                                                                           | [Attribution and reopening criteria](#spatial-free-fall-allocation-evidence)                                                             |
| <a id="grv-benchmark-048"></a>GRV-Benchmark-048 — Compound edit mass properties and clearance                                                                                                             | 2026-12-14 | Reusing mass scratch cut warm allocations by 32–36% at 32 retained parts. Transferring evaluated geometry narrowed the planar first-contact gap, and early bounds checks reduced blocked 64-edit batches.                      | [Controls, costs and reopening criteria](done/2026-12-09-runtime-compound-editing-plan.md#closeout-measurements)                         |
| <a id="grv-benchmark-047"></a>GRV-Benchmark-047 — Planar speed limiting                                                                                                                                   | 2026-12-14 | Established a baseline for corrected motion. Driving all 64 circles above the limit changed median step time from 391.0 to 412.5 µs with 0 B median warm allocation. Recheck for sustained saturation at larger counts.        | [Controls, inputs and measurements](issue-tracker.md#grv-issue-173)                                                                      |
| <a id="grv-benchmark-046"></a>GRV-Benchmark-046 — Mixed capsule slab clearance against a closed mesh                                                                                                      | 2026-12-14 | Exact edge crossings reduced 16 blocked appends from 3.51–3.56 ms to 208–219 µs. Unclipped bounds at touch reduced 16 accepted appends from 1.87–1.90 ms to 548–562 µs. Work charges and allocations were unchanged.           | [Pair checks, batches and reopening criteria](done/2026-12-09-runtime-compound-editing-plan.md#mesh-clearance-follow-up)                 |
| <a id="grv-benchmark-044"></a>GRV-Benchmark-044 — Accepted spatial posture publication allocation                                                                                                         | 2026-12-07 | Skipping empty native snapshots removes the measured 40 B per accepted spatial call. The warmed no-pair controls measured 0 B in ThreeD, Both, and Mixed.                                                                      | [Allocation follow-up](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md#mixed-pair-retirement-follow-up)                    |
| <a id="grv-benchmark-043"></a>GRV-Benchmark-043 — Opt-in quadratic drag step cost                                                                                                                         | 2026-12-07 | Warm 64-body steps cost +5.09% for 3D spheres, +1.58% for 3D cuboids, +5.84% for pure 2D cargo and +3.46% for Mixed cargo versus empirical drag. Measured warmed allocation was 0 B/op.                                        | [Measurements and reopening criteria](done/2026-12-06-mass-dependent-linear-drag-plan.md#grv-benchmark-043-disposition)                  |
| <a id="grv-benchmark-042"></a>GRV-Benchmark-042 — Opt-in planar dissipation step cost                                                                                                                     | 2026-12-07 | Enabling dissipation at 64 bodies added about 98 µs per pure 2D step and 121 µs per Mixed step at Phase 2. Phase 3 found no repeatable regression in retained 3D or default-disabled planar cases. Warm allocation was 0 B/op. | [Baseline and reopening criteria](done/2026-10-16-body-dissipation-parity-and-configuration-plan.md#grv-benchmark-042-disposition)       |
| <a id="grv-benchmark-037"></a><a id="grv-benchmark-037--finite-duration-of-legacy-constraint-contact-benchmarks"></a>GRV-Benchmark-037 — Finite duration of legacy constraint contact benchmarks          | 2026-11-11 | Documented the legacy rows as finite, strained-anchor controls and established the checked duration fixtures as the supported workload reference.                                                                              | [Disposition](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-037-disposition)                            |
| <a id="grv-benchmark-038"></a><a id="grv-benchmark-038--supported-ragdoll-full-step-tails-at-60-hz"></a>GRV-Benchmark-038 — Supported ragdoll full-step tails at 60 Hz                                    | 2026-11-11 | Factored, bounded exact rounding removes the recurring spatial ragdoll overruns at 32/60 Hz in the matched host runs. Rounding, replay and warm allocations match.                                                             | [Closeout](done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-038-closeout)                                  |
| <a id="grv-benchmark-035"></a>GRV-Benchmark-035 — Warm pair growth in rotated cuboid stacks                                                                                                               | 2026-11-09 | Rejects all 20 disjoint acquisitions in the mixed-load stack capture and cuts warm allocation from 66,032 B to 7,752 B.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-035)                                                              |
| <a id="grv-benchmark-034"></a><a id="grv-benchmark-034--rotated-cuboid-support-step-cost"></a>GRV-Benchmark-034 — Rotated cuboid support step cost                                                        | 2026-11-09 | Shared-frame exact levers reduce step cost with matching replay and allocations. The dense stress case remains above the 60 Hz interval.                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-034)                                                              |
| <a id="grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost"></a>GRV-Benchmark-031 — Ordinary open-mesh mixed full step                                                                             | 2026-11-01 | Certified patch/prism contacts reduce the ordinary step from 4.52 ms to 115 us at zero warm allocation; exit/group selection and small-control limits retained.                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-031--ordinary-open-mesh-mixed-full-step-cost)                     |
| <a id="grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost"></a>GRV-Benchmark-030 — Pure 2D static population refresh                                                                      | 2026-11-01 | Exact unit-basis sampling cuts 64-static 2D full-step time by 46–52% at zero warm allocation; transform freshness and small-control limits retained.                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-030--pure-2d-bodyless-static-population-refresh-cost)             |
| <a id="grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening"></a>GRV-Benchmark-029 — Dense mesh sweep cost                                                                              | 2026-10-31 | Certified patches/carriers and duplicate reuse cut query time by 96.6–99.9% at 2,048 triangles, with zero warm allocation; finite geometry and small-control limits retained.                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-029--dense-mesh-sweep-cost-after-exact-contact-hardening)         |
| <a id="grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension"></a>GRV-Benchmark-028 — Mixed broad phase with an empty opposite dimension                                             | 2026-10-31 | Skipped impossible distribution while preserving index refresh and cleanup; measured empty-population steps improve 30–42% at zero warm allocation.                                                                            | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-028--mixed-broad-phase-work-with-an-empty-opposite-dimension)     |
| <a id="grv-benchmark-027--nonconvex-rotational-ccd-step-cost"></a>GRV-Benchmark-027 — Nonconvex rotational CCD step cost                                                                                  | 2026-10-31 | Deferred exact contact materialization cuts measured cone steps by 59–64% and the pressed-capsule episode by 65%, at zero warm allocation; conservative progress limits remain documented.                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-027--nonconvex-rotational-ccd-step-cost)                          |
| <a id="grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation"></a>GRV-Benchmark-032 — First isolated 2D pair-owner deactivation allocation                                              | 2026-10-30 | Removed first-lookup boxing in SwiftCollections; cold collection queries and unchanged 2D teardown allocate zero bytes.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-032--first-isolated-2d-pair-owner-deactivation-allocation)        |
| <a id="grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost"></a>GRV-Benchmark-026 — Initial generic convex mesh contact cost                                                           | 2026-10-30 | Deferred GJK witnesses and certified whole-patch sweeps reduce measured contact costs while retaining query tolerances and zero warm allocation.                                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-026--initial-generic-convex-mesh-contact-resolution-cost)         |
| <a id="grv-benchmark-025--debug-ragdoll-steady-state-allocations"></a>GRV-Benchmark-025 — Debug ragdoll steady-state allocations                                                                          | 2026-10-30 | Restored the warmed ragdoll guard; current runs allocate zero, while the historical 4.3 MB signal remains unattributed.                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-025--debug-ragdoll-steady-state-allocations)                      |
| <a id="grv-benchmark-018--complete-trianglecylinder-contact-cost"></a>GRV-Benchmark-018 — Complete triangle/cylinder contact cost                                                                         | 2026-10-06 | Reduced exact triangle/cylinder costs through reciprocal-chart and opposite-direction reuse; warm allocation remains zero.                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-018--complete-trianglecylinder-contact-cost)                      |
| <a id="grv-benchmark-019--complete-trianglecone-contact-cost"></a>GRV-Benchmark-019 — Complete triangle/cone contact cost                                                                                 | 2026-10-06 | Reduced complete triangle/cone costs through measured exact-geometry refinements; scene-capacity evidence remains experimental.                                                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-019--complete-trianglecone-contact-cost)                          |
| <a id="grv-benchmark-020--complete-capsulecircle-slab-contact-cost"></a><a id="capsule-rim-cost-relationship-grv-benchmark-020-and-021"></a>GRV-Benchmark-020 — Complete capsule/circle-slab contact cost | 2026-10-05 | Reduced exact capsule/circle-slab costs through shared root and output refinements; warm allocation remains zero.                                                                                                              | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-020--complete-capsulecircle-slab-contact-cost)                    |
| <a id="grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost"></a>GRV-Benchmark-021 — Complete capsule/stadium-slab curved contact cost                                                     | 2026-10-05 | Reduced exact capsule/stadium-slab costs with root isolation and certified-sign refinements; warm allocation remains zero.                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-021--complete-capsulestadium-slab-curved-contact-cost)            |
| <a id="grv-benchmark-023--circle-workload-partition-and-grounding-scaling"></a>GRV-Benchmark-023 — Circle workload partition and grounding scaling                                                        | 2026-10-04 | Retained partition, grounding and 2D gathering improvements; published scaling costs support the no-further-change decision.                                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-023--circle-workload-partition-and-grounding-scaling)             |
| <a id="grv-benchmark-022--exact-pure-2d-circle-contact-cost"></a>GRV-Benchmark-022 — Exact pure-2D circle contact cost                                                                                    | 2026-10-02 | Retained the exact 2D circle contact owner after shared normalization improvements; partition and grounding scaling has a separate closeout.                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-022--exact-pure-2d-circle-contact-cost)                           |
| <a id="grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs"></a>GRV-Benchmark-012 — Mixed discrete broad-phase allocation at 32 pairs                                                    | 2026-08-04 | Corrected benchmark lifecycle and layout; independent rotational and broad-phase controls reproduce zero warm allocation.                                                                                                      | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-012--mixed-discrete-broad-phase-allocation-at-32-pairs)           |
| <a id="grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans"></a>GRV-Benchmark-017 — Mixed public sweep traversal on extreme sparse-grid spans                                    | 2026-08-04 | Adopted GridForge's two-tier active-grid index, removing extreme sparse-span traversal cost while retaining deterministic query order.                                                                                         | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-017--mixed-public-sweep-traversal-on-extreme-sparse-grid-spans)   |
| <a id="grv-benchmark-013--mesh-scale-rebuild-allocation"></a>GRV-Benchmark-013 — Mesh scale rebuild allocation                                                                                            | 2026-08-03 | Builds convex support topology once and refits mesh scaling transactionally; measured subdivision allocation falls to zero.                                                                                                    | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-013--mesh-scale-rebuild-allocation)                               |
| <a id="grv-benchmark-015--exact-3d-contact-response-ordinary-throughput"></a>GRV-Benchmark-015 — Exact 3D contact-response ordinary throughput                                                            | 2026-08-03 | Improved exact 3D contact-response throughput with aligned-frame anchors, retaining zero warm allocation.                                                                                                                      | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-015--exact-3d-contact-response-ordinary-throughput)               |
| <a id="grv-benchmark-016--exact-canonical-obb-ordinary-throughput"></a>GRV-Benchmark-016 — Exact canonical OBB ordinary throughput                                                                        | 2026-08-03 | Improved canonical OBB throughput by reusing one exact relative-frame kernel per relation.                                                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-016--exact-canonical-obb-ordinary-throughput)                     |
| <a id="grv-benchmark-011--physics-material-combine-numeric-hardening"></a>GRV-Benchmark-011 — Physics-material combine numeric hardening                                                                  | 2026-07-13 | Hardened material averaging and geometric-mean edge cases without a credible measured response regression.                                                                                                                     | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-011--physics-material-combine-numeric-hardening)                  |
| <a id="grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost"></a>GRV-Benchmark-010 — Checked mesh scale and thin-shell cache cost                                                              | 2026-07-12 | Retained checked linear-time mesh rebuilding and cached validated shell/volume properties; repeated reads allocate zero.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-010--checked-mesh-scale-and-thin-shell-cache-cost)                |
| <a id="grv-benchmark-009--replay-hash-collider-id-churn-scaling"></a>GRV-Benchmark-009 — Replay hash collider-ID churn scaling                                                                            | 2026-07-05 | Replaced ID-peak replay scans with reusable collider slots, dense live traversal and canonical replay ordinals.                                                                                                                | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-009--replay-hash-collider-id-churn-scaling)                       |
| <a id="grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation"></a>GRV-Benchmark-008 — Pure 2D response position-correction repartition allocation                                | 2026-06-28 | Reuses retained partitions and GridForge's inline partition storage for allocation-free response repartitioning.                                                                                                               | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-008--pure-2d-response-position-correction-repartition-allocation) |
| <a id="grv-benchmark-005--swiftcollections-sort-hot-path-allocation"></a>GRV-Benchmark-005 — SwiftCollections sort hot-path allocation                                                                    | 2026-06-24 | Adopted SwiftCollections allocation-free sorting and sorted-key APIs; removed Gravitas's sorting workaround.                                                                                                                   | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-005--swiftcollections-sort-hot-path-allocation)                   |
| <a id="grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal"></a>GRV-Benchmark-006 — Mixed mesh finite-slab triangle scaling signal                                                          | 2026-06-24 | Added mesh candidate diagnostics and scaling controls; ordered lower-bound candidates improve convex-source mesh sweeps.                                                                                                       | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-006--mixed-mesh-finite-slab-triangle-scaling-signal)              |
| <a id="grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry"></a>GRV-Benchmark-001 — Pure 2D dynamic CCD candidate asymmetry                                                                        | 2026-06-23 | Introduced planar CCD candidate indexing and avoided mixed indexing in pure 2D mode.                                                                                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-001--pure-2d-dynamic-ccd-candidate-asymmetry)                     |
| <a id="grv-benchmark-002--3d-shape-exact-false-positive-cost"></a>GRV-Benchmark-002 — 3D shape-exact false-positive cost                                                                                  | 2026-06-23 | Uses exact-source sweeps before conservative sphere fallback for non-sphere static CCD movers.                                                                                                                                 | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-002--3d-shape-exact-false-positive-cost)                          |
| <a id="grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal"></a>GRV-Benchmark-007 — 3D dynamic shape-exact BDN allocation signal                                                              | 2026-06-23 | Added exact-sweep bounds rejection to remove the dynamic false-positive allocation/time scaling signal.                                                                                                                        | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-007--3d-dynamic-shape-exact-bdn-allocation-signal)                |
| <a id="grv-benchmark-003--3d-full-runtime-ccd-allocation"></a>GRV-Benchmark-003 — 3D full-runtime CCD allocation                                                                                          | 2026-06-23 | Adopted GridForge's caller-owned, allocation-free line tracing for full-runtime CCD.                                                                                                                                           | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-003--3d-full-runtime-ccd-allocation)                              |
| <a id="grv-benchmark-004--grounding-raycast-probe-allocation"></a>GRV-Benchmark-004 — Grounding raycast probe allocation                                                                                  | 2026-06-23 | Applied the same tracing fix to eliminate automatic grounding-ray allocation.                                                                                                                                                  | [Closeout](done/2026-10-31-benchmark-signal-closeouts.md#grv-benchmark-004--grounding-raycast-probe-allocation)                          |

### Capsule clearance

On Windows x64, SDK 10.0.405 and .NET 10.0.16, build Debug with the local stack
and run the existing
[bounded posture regression](../../tests/Gravitas.Tests/Core/SolidBodyColliderReconfigurationClearanceTests.Bounded.cs).

```powershell
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj -c Debug --no-build --no-restore -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1 --filter FullyQualifiedName~BoundedPosture_ShouldHonorExactBudgetsAndPublishOnlyAfterClearance
```

The concave mesh case (target 7, no compound) allocated 144 bytes on each
exact-budget rejection in three runs at `a36e9576` and three after migrating
assertions. Allocation probes isolated the interval between reading the mesh
vertices and its frame. The two constant stack initializers compiled to field
token loads and `RuntimeHelpers.CreateSpan<int>` calls. The posture clearance
code now writes the same face and edge indices directly before the loop. All
five filtered cases passed in Debug with the original zero-byte limit, including
the exact budget, blocker identity and publication checks.

### Link pool first use

**063 · Measurement corrected.** In fresh Linux x64 processes under WSL,
use `48c5309a` and `f8dbb9ba` with each revision's workflow pins. At
both revisions the [spatial test](../../tests/Gravitas.Tests/Colliders/ColliderRuntimeStateTests.cs)
failed alone with 24 B under ReleaseLean but passed in Release.
The adjacent `FirstContact_ShouldReuseRetiredBuffersForFreshCollidersInBothDimensions`
failed alone with 48 B under Lean. The `48c5309a` Lean selection failed
that adjacent check with 24 B once and passed all 1,581 on repeat.
At `f8dbb9ba` the Lean selection passed all 1,604 twice. Test order
could hide first use for either type.

Use the pinned sources and repeat in fresh test processes
with the default JIT and no coverage collector.

```sh
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj -c ReleaseLean -p:UseLocalLsfStack=true --filter 'FullyQualifiedName~Physics2D|FullyQualifiedName~CollisionResponse2D|FullyQualifiedName~ContactNormalImpulse2D|FullyQualifiedName~ContactManifold2D|FullyQualifiedName~ColliderRuntimeStateTests|FullyQualifiedName~WarmStart|FullyQualifiedName~StaticSurfaceContinuityContract2D|FullyQualifiedName~SharedReplayFixtureTests'
```

Repeat in Release and isolate each guard with its full method name as
the only filter. The spatial method is `SpatialPool_ShouldReuseCompactLinksAcrossWholeFormationReplacement`.
For the separate diagnostic, sample thread allocation around each
acquisition from 1,024 returned buffers. The first successful pop
accounted for 24 B and the remaining 1,023 for zero. Requesting one
more needed 192 B. Pre-initializing the exact storage type's
`Array.Empty<T>()` removed 24 B. Warming an unrelated array did
nothing. Warming only one dimension reduced the adjacent result to
24 B, and warming both reduced it to zero.

[SwiftStack](https://github.com/mrdav30/SwiftCollections/blob/825ac4dd11b5dcdd757093a75830d4a27c1218c6/src/SwiftCollections/Collection/Stack/SwiftStack.cs)
initializes its empty array and slot clearing policy together. The Lean
type allows deferred initialization until the first pop reads that policy.
Release initializes the type earlier with MemoryPack registration.
Return one rented buffer before measuring the spatial guard. In the
two-dimensional fixture exercise both pools before disabling pooling.
The measured replacements are still fresh. Keep the zero-byte assertions
and report first use separately. No runtime or pooling policy changed.
The 24,624 B startup variation in [058](done/capacity-signal-evidence.md#grv-benchmark-058)
remains separate.

**Verification on 2027-01-01.** On Ubuntu 24.04 WSL2 x64 with SDK
10.0.405 and .NET 10.0.16, both isolated tests and the broad selection
passed twice per profile in fresh processes. Release ran 1,610 selected
tests and ReleaseLean ran 1,604. Loaded dependencies matched the pinned
builds. On Windows x64 each profile passed the two solo checks and all
19 collider runtime state cases.

### Spatial free fall allocation evidence

On Windows x64, the
[Phase 8 falling case](2026-12-19-dimensional-physics-parity-and-hardening-plan.md#phase-8-costs)
allocated 3,888 B on step 240 in both `6cf88498` and the grounding changes. The
planar control stayed at 0 B after warmup. Starting the sphere ⅖ unit higher hid
the spike in the original 296 steps.

**Reproduction on `30fedd31`.** Build Release with `UseLocalLsfStack=true`
(GridForge `9c7c803`, SwiftCollections `bf4613b`, FixedMathSharp `5bd231e`,
Chronicler `c3158ce`). The disposable Phase 8 host ran on .NET 10.0.16 with
`$env:DOTNET_TieredCompilation='0'` and `dotnet Gravitas.Benchmarks.dll` from
its own output directory. Use the Phase 8 grid and a single awake radius-½
sphere with local offset +Y. Drop it from body Y = 3 at 240 Hz with unit
gravity, no floor and sleep disabled. Count calling-thread bytes around each
Simulate and LateSimulate pair for 860 steps. Separate first-step startup from
later peaks. Automatic and manual grounding gave the same two peaks. Starting at
Y = 3.4 moved them to steps 322 and 402.

| Step | Bytes | What grew                                                                                                                                               |
| ---: | ----: | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
|  240 | 3,888 | Occupied voxels rose from 18 to 27. Nine new partitions used 1,152 B and their first dynamic and awake memberships used 2,736 B.                        |
|  339 | 2,608 | Padded search candidates rose from 27 to 36 while occupancy held at 27. The results list grew from 32 to 64 slots and the duplicate set from 32 to 128. |

A separate instrumented build traced both to LateSimulate through
`PrepareCollisionPartitions` and `PartitionCoveredVoxels`. The first cost split
between `RentPartition` and `AddObject` in `PartitionVoxel`. The second came
from GridForge's resident coverage trace. The table uses full-step totals from
the unmodified build. Five later crossings added 45 previously unseen voxels at
0 B. Retained partitions stayed at 27. Two more 860-step drops after
`ResetPosition` in that world allocated 0 B on every step.

**Setup control.** Before stepping, call `ResetPosition` at Y = 2.49 and return
to the spawn pose. This moved only the first allocation into setup. Using Y =
1.99 moved all 6,496 B into setup and left steps 2–860 at 0 B. First-step
startup still allocated. Both results held at X = 0 and at X = 4. Only the
latter warmed voxels outside the fall path. All four controls matched the
original replay hash on every frame in a separate comparison.

**Decision.** Close as first-use growth. Hosts can
[warm both capacities](../site/guides/WORKLOAD_TUNING.md#warm-moving-bodies-near-grid-edges)
during scene setup. Reopen if an equal workload allocates again with capacity
retained, or if a representative first-use burst exceeds the host budget.

**2026-12-21 · Orbit control.** On `1fb4fbd4` use [053](#grv-benchmark-053) with
two-unit spacing. Both spatial layouts allocated 41,472 B on step 84 (one
initial step, 40 warmups and measured step 43). Separate calling-thread counters
around partition rental and dynamic insertion attributed 12,288 B to 96 new
partitions and 29,184 B to first memberships. At 2.20 units, step 135 added nine
partitions and 3,888 B. Neither peak recurred through step 461. The reopening
criteria above still apply.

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
