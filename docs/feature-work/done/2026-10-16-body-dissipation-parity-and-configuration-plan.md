# Body Dissipation Parity And Configuration Plan

**Date:** 2026-10-16  
**Status:** Completed 2026-12-07. Phases 1–3 verified through `b578ce92`.  
**Owner:** Gravitas dimensional body motion and configuration.  
**Baseline:** Post-v3.0.0 `develop`, including the #137/#138 dissipation behavior.

## Goal And Scope

Give 3D and pure/mixed 2D bodies consistent, independently configurable passive
dissipation without replacing the existing drag law. Expose angular drag, define
coefficient validation/defaults, and add complete planar integration, recording,
replay and lifecycle support. Record concise phase results here.

The [opt-in mass-dependent linear drag slice](../2026-12-06-mass-dependent-linear-drag-plan.md)
uses this verified empirical behavior, configuration and velocity-preparation
contract as its baseline.

## Retained Physics Contract

Current 3D drag is empirical velocity decay, approximately `dv/dt = -k*v`, where
`k = coefficient * AirDensity * referenceArea`. Angular drag applies equivalent
decay to angular velocity. #138 bounds the discrete decay at rest and evaluates
drag after queued driving input. Preserve that law, rounding and 3D defaults; do
not reinterpret existing coefficients as dimensionless aerodynamic `Cd`.

For identical geometry, coefficients and initial velocity, masses 1 and 4 lose
the same velocity fraction through empirical drag. Applied forces and impulses
still use mass for their response.

Angular damping applies an opposing torque proportional to angular
velocity, integrated through inertia and bounded at the kinetic-energy minimum.
Retain #138's 3D tensor-aware response and exact constrained intermediates.
Use scalar moment of inertia for the planar counterpart.

This plan covers empirical drag and inertia-dependent angular damping. The
linked follow-up owns the opt-in translational drag law, its mode selection and
its separate tuning.

## Proposed Public Configuration

Both body types expose these `Fixed64` properties:

| Property                 | 3D default      | 2D default | Meaning                                                                |
| ------------------------ | --------------- | ---------- | ---------------------------------------------------------------------- |
| `LinearDragCoefficient`  | Existing `0.75` | `0`        | Empirical linear velocity decay, weighted by density and geometry.     |
| `AngularDragCoefficient` | Existing `0.75` | `0`        | Empirical angular velocity decay, weighted by density and geometry.    |
| `AngularDampingScale`    | `1`             | `0`        | Multiplies `Environment.DampingFactor` for this body's damping torque. |

- Zero disables the corresponding contribution. A damping scale of one uses the
  environment coefficient unchanged. Retain its existing default `0.95`. Air
  density zero disables the two drag terms independently of torque damping.
- All five inputs (three body properties, `PhysicsEnvironment.AirDensity` and
  `DampingFactor`) accept nonnegative `Fixed64` values; reject negatives before
  assignment with `ArgumentOutOfRangeException`. Do not clamp invalid settings.
  There is no arbitrary upper coefficient cap; strong finite settings must
  retain bounded dissipation and explicit numeric-exhaustion behavior.
- Preserve the existing fixed-point representations of the 3D defaults. Existing
  3D default motion and disabled 2D motion must remain unchanged.
- These are independent controls, not interchangeable units. The two empirical
  drag coefficients produce a decay rate after density/area weighting; damping
  scale is dimensionless and scales an inertia-dependent torque coefficient.
- Replace the existing public linear field with a validated property and expose
  the private angular field through the same contract. Treat the field
  replacement as a major-version API change. Existing compiled callers need
  a rebuild, and source callers taking a field reference must migrate. Document
  rejection of negative legacy settings.
- Strong coefficients and large geometry can overflow intermediate products
  even when the completed decay is representable. For an arithmetic check, a
  coefficient of `2^30`, density of `8`, area of `2^-26` and step of `1/64`
  give a decay fraction of `2` before bounding. Saturating the first product
  yields about `0.5` and leaves motion. Keep ordinary 3D multiplication order
  and rounding where the intermediates fit.

### Mutation And Sleep

Hosts apply configuration changes at deterministic command boundaries before
stepping. Equal assignments are no-ops; changing passive coefficients does not
wake a resting body, change its velocities or rebuild geometry/partitions. Both
sleep owners clear motion, so dissipation cannot start movement.

Read new values at the next unprepared motion frame. Never invalidate an already
prepared CCD token and integrate driving input or decay a second time. A setter
must not retroactively rewrite a committed trajectory. Reuse existing lifecycle
ownership; no wake-all registry, environment ownership redesign or cache
framework is needed for these coefficients. Test next-frame use and same-token
reuse.

## Planar Geometry And Stepping

Keep geometry estimates internal to the dimensional collider owner:

- Internal `LSCollider2D.GetLinearDragArea(Vector2d direction)`: projected width
  normal to normalized planar travel, multiplied by a fixed reference depth of
  one world unit. Reuse support/projection math in a relative or exact frame; do
  not subtract separately saturated absolute-world projections.
- Internal `LSCollider2D.GetAngularDragArea()`: occupied planar shape area
  normal to the yaw axis. Reuse `CalculateAreaForMassProperties()` and
  `ExactMassWeight` where appropriate, retaining existing geometry caches. Do
  not recompute inertia or integrate polygon area each step. Materialize a
  scalar measure only when representable; helper return types remain internal
  details.
- Compound estimates sum their parts, including overlaps, matching the existing
  empirical 3D compound convention. They are not projected geometric unions or
  the width of a convex hull spanning disconnected parts. No union solver is
  required. Retain an oversized area/aggregate through the bounded-fraction
  calculation using existing exact measures/arithmetic: it can yield a valid
  fraction with small coefficients, or complete decay. Do not throw solely
  because an intermediate area exceeds `Fixed64`, silently saturate it, or
  tighten geometry admission. Preserve explicit completed-result exhaustion.
- Circle, AABB, polygon, stadium/capsule and compound colliders all participate.
  Honor committed effective geometry, rotations, offsets and supported scaling.
  Reference depth never comes from `Mixed2DHalfThickness`, host Y or a grid
  cell.

The fixed depth is an empirical planar convention, not an assertion that a 2D
body is physically a unit-thick 3D object. Document its units and avoid
promising equivalent drag for arbitrary 2D/3D shape representations.

For enabled 2D linear drag, calculate the drag loss from the support-filtered
driven velocity in the permitted axes. Subtract that loss from the advance
computed with support-filtered combined drive and gravity. Fuse the sum so the
range check applies to the completed velocity. Apply the final support
projection once and refresh speed, which clears near-rest motion. This keeps
the existing support force balance when drive and gravity oppose each other.
Integrate queued yaw torque, bounded angular drag, then bounded scalar damping
using `DampingFactor * AngularDampingScale` and inverse moment of inertia.
Frozen axes remain frozen; fully frozen/static/kinematic bodies retain their
existing ownership and do not receive dynamic decay.

With a zero linear coefficient, zero air density, or drag retention that rounds
to one, retain the exact existing sequence. Combine queued acceleration and
scaled gravity, apply `RemoveIntoGroundComponent`, multiply by the step, apply
`ProjectLinearMotion`, add to velocity, then apply
`RemoveIntoGroundComponent` to velocity before refreshing speed. Splitting that
sum can change rounding even with all coefficients zero. Retain this route
without a second integrator or general mode framework, including when only yaw
dissipation is enabled.

Prepare velocity once before publishing the CCD trajectory. Pure and mixed 2D
use the same planar owner; 3D keeps its current gravity order. Contact friction,
manual/query grounding policy, gyroscopic integration and solver laws are not
part of this change.

## Implementation Map

Reuse these owners; new files are justified by responsibility or an existing
file approaching the repository's 1,000-line warning threshold, not by phase:

- `src/Gravitas/Core/{3D,2D}/Bodies/SolidBody*.cs`, `.Motion.cs` and
  `.ContinuousCollision.cs`: properties, dimensional stepping and CCD ownership.
- Corresponding `.Serialization.cs` and `.ReplayHash.cs`: validated backing
  state, explicit defaults and authoritative settings.
- `src/Gravitas/Settings/PhysicsEnvironment.cs`: validate the two coefficients;
  preserve all unrelated environment behavior.
- `src/Gravitas/Colliders/2D/LSCollider2D.Geometry.cs`, the dimensional
  primitive and compound owners, and existing mass-area support: geometry
  estimates.
- Existing body integration/dissipation, 2D/Mixed, serialization, settings,
  determinism and allocation tests. Extend them with tests of production
  behavior; do not create parser/capture/helper test suites.
- `tests/Gravitas.Benchmarks/Core/BodyDissipationBenchmarks.cs`, existing ground
  friction/full-step/response/query controls and focused planar counterparts.
- Evergreen `RUNTIME_ARCHITECTURE.md`, `DIMENSIONS.md`, `HOST_INTEGRATION.md`
  and `SERIALIZATION.md` under [`docs/site/guides`](../../site/guides/), plus
  [`docs/MIGRATION.md`](../../MIGRATION.md) for the API and saved-state compatibility
  changes. Update only pages whose contract changes.

## Phase 1: Coefficient Contract And 3D Configurability

- [x] Capture the exact pre-edit `develop` commit, dependency/runtime inputs and
      ordinary warm controls. Reuse #138 workloads. Retained measurements
      require verified matching inputs and runtime binding.
- [x] Add failing tests for public angular configuration, both drag zero values,
      damping scale zero/one, and negative-value rejection without mutation. Pin
      unchanged 3D defaults and same-geometry masses 1/4 with equal initial
      velocity: drag fractions match; force/impulse and torque damping still
      respond to mass/inertia. Cover equal assignments and sleeping bodies.
- [x] Implement validated 3D properties, `AngularDampingScale` and environment
      validation in their current owners. Apply scale to the existing bounded
      torque path; reuse the shared #138 arithmetic instead of another solver.
- [x] Preserve 3D record keys `LinearDragCoefficient`/`AngularDragCoefficient`
      and their existing missing-key default of zero. Missing new scale loads
      as one. Validate coefficient locals before their publication and load
      backing state without waking saved sleepers. Exercise JSON and MemoryPack
      with v3.0.0 records, including an explicitly zero coefficient omitted
      by the writer.
- [x] Hash the new scale and version `body.3d` from 7 to 8. Test that changing
      settings changes authoritative hashes, and verify round trips, missing
      keys, rejected negative records and restored continuation.
- [x] Run focused red/green tests, full correctness/coverage and matched 3D warm
      gates before accepting the phase. Independent ponytail review must include
      callers using public fields or `ref` recording and retirement
      opportunities.

Exit: complete usable 3D configuration, preserved default trajectories and warm
performance, validated persistence, and a reviewed compatibility note.

### Phase 1 evidence

- Baseline `9e1b3e3a` and candidate use `UseLocalLsfStack=true` with
  FixedMathSharp `c2d7b88`, SwiftCollections `6c5efc6`, GridForge `7aa6a3e`, and
  Chronicler `59569c4`. The host ran Windows 11 x64 on an i7-9700K with SDK
  10.0.400 and runtime 10.0.11. FixedMathSharp's local SDK selector already
  named 10.0.400.
- The original build accepted negative linear drag and environment assignments.
  It retained speed `0.5` for both large drag inputs whose expected retained
  speeds were `0.25` and zero. Those four tests failed before the edit. Review
  added checks at the exact scalar maximum for both drag and damping. Those
  cases preserve per-product rounding to the raw unit.
- Compared the published v3.0.0 build at `58771f9b` with the candidate for 24
  steps each. A sphere ran at 32 Hz and a 1 × 2 × 3 cuboid with Euler angles
  (15°, 30°, 45°) and frozen Z rotation ran at 64 Hz. Each started at Y=4 with
  mass 1 and default dissipation. Applied +X linear impulse of 1/2 and +X/+Y
  angular impulse of 1/16 per component every seventh frame, starting at frame
  zero, and +Z force of 1/4 each frame. Raw position, rotation, linear and
  angular velocity, and grounding matched across all 48 frames. A test pins the
  first sphere step.
- Loaded actual v3.0.0 JSON and MemoryPack saves for a sleeping body with linear
  drag 1/2 and default angular drag, and another with both drag coefficients
  zero and omitted. All four loads restored the drag coefficients, defaulted the
  absent damping scale to one, and retained sleep. Compared 63 frames of shared
  replay fixtures and confirmed identical physical state and ordered
  observations. Replaced only versioned hash expectations in seven fixtures.
- Native Windows x64 Release passed 8,669 tests. The final 115-test focused run
  also passed, including the added default-trajectory regression. ReleaseLean
  passed 8,581 tests. Release covered 54,854 lines, 22,851 branches, and 5,810
  executable methods. ReleaseLean covered 54,847 lines, 22,847 branches, and
  5,807 methods. Both profiles achieved 100% reported coverage and emitted
  identical replay captures across all 63 frames. Both profiles also built
  against published dependencies. DocFX built with zero warnings.
- BenchmarkDotNet 0.15.8 completed all 18 child launches before and after with
  zero bytes per operation. The five `BodyDissipationBenchmarks` and four
  `GroundFrictionBenchmarks` scenarios each used two launches, four warmups,
  and seven measured iterations. Separate runs showed +13.0% for angular drag,
  +21.2% for default damping, and +10.5% for frozen anisotropic motion.
- The follow-up alternated the same 64-body full-step workloads between
  baseline and candidate in separate assembly load contexts with
  byte-identical dependency binaries. Two processes ran the scenarios in
  opposite orders. Each process collected 12 pairs of 32 full steps per
  scenario, switching which build ran first. Checksums, sampled raw
  velocities, and grounding matched. All timed steps allocated zero bytes.
  Median paired changes were −0.09% for angular drag, +0.01% for default
  damping, +0.28% for frozen anisotropic motion, −0.45% for grounded combined
  motion, and −1.06% for linear drag. The four ground-friction controls
  ranged from −1.94% to −0.08%. The initial slowdowns did not reproduce under
  alternating measurement.

## Phase 2: Complete Pure And Mixed 2D Parity

- [x] Add geometry regressions for the two internal estimates: unit circle,
      unit box, rotated/scaled polygon and stadium, and overlapping/disconnected
      compounds with explicit additive expectations. Cover direction reversal,
      supported thin/large geometry and translations near coordinate limits.
      Include an admitted aggregate area exceeding `Fixed64` with small and
      large coefficients, proving representable fractional and complete decay.
- [x] Implement the internal estimates through existing geometry/math owners.
      Prefer existing cached area and support data; no new public query API or
      upstream wide-arithmetic owner without a demonstrated production need.
- [x] Add the same validated body properties with all three 2D defaults zero.
      Integrate all enabled terms in the existing preparation owner with the
      disabled rounding/order contract above and scalar inertia-aware damping.
- [x] Exercise `TwoD`, `Both` and `Mixed` appropriately: rates 4/64 Hz, unit and
      one-eighth scales, both signs, input from rest/cancellation/reversal,
      changed direction, strong coefficients, frozen axes and anisotropic planar
      shapes. Require no passive reversal or energy gain before unrelated solver
      work; verify representative complete host steps and real contact behavior.
- [x] Pin exact traces with nonzero gravity and queued drive for a zero
      coefficient and for zero density with a positive coefficient. Cover
      grounded motion as well as free flight. For enabled drag, check oblique
      support with a frozen axis and both inward and separating drive.
      Compare selected unit-box/3D yaw cases with equal reference areas and
      inertia using the existing dimensional sign mapping.
- [x] Verify same-token CCD preparation, moving-target sampling and handoff do
      not apply decay twice; changing coefficients takes effect next
      preparation. Prove mixed thickness changes cannot alter planar drag
      estimates or decay.
- [x] Record/hash all new 2D coefficients; missing keys load as zero and
      preserve saved sleep. Version `body.2d` from 4 to 5, test load
      validation and deterministic save/populate continuation using host-created
      shells.
- [x] Measure enabled and disabled pure/mixed planar full steps and warmed
      allocations, then obtain independent ponytail review before phase handoff.

Exit: complete configurable planar behavior with unchanged disabled physics,
correct range/geometry handling, and measured enabled cost.

### Phase 2 evidence

- Baseline `f11602cc` and candidate use the Phase 1 local dependency revisions
  on native Windows x64. All 63 shared replay frames retained raw body state
  and ordered observations with planar dissipation disabled. Only the hash
  values changed in the five fixtures with planar bodies.
- The area checks covered all planar shapes, large translations, rotated and
  scaled geometry, and overlapping and disconnected compound parts. A
  4096-unit stadium spine preserved the contribution of a near-parallel
  direction, and 64 overlapping circles of radius 4096 preserved a yaw decay
  fraction of π/16 despite an area larger than `Fixed64`. A stronger
  coefficient stopped rotation without reversing it.
- Independent review caught early rounding of the stadium projection and
  inward gravity attenuating separating velocity during grounded drag. The
  corrections use a shared exact rotated-span projection and filter gravity
  through retained planar support. Focused tests also covered opposing drive,
  zero-density and zero-coefficient rounding, mixed contacts at two slab
  thicknesses, and reuse of prepared motion through CCD handoff.
- Both record transports restored the three settings and saved sleep. Records
  with omitted coefficients restored zero, and loaded bodies continued with
  matching authoritative replay hashes.
- Release passed 8,697 tests and covered 54,935 lines, 22,891 branches, and
  5,829 executable methods. ReleaseLean passed 8,605 tests and covered 54,928
  lines, 22,887 branches, and 5,826 methods. Both achieved 100% reported
  coverage and produced identical hashes and observations in all 63 replay
  frames. Both profiles also built against published dependencies. DocFX
  built with zero warnings.
- `PlanarBodyDissipationBenchmarks` resets and drives 64 bodies split between
  circles and rotated capsules at 64 Hz. The mixed workload registers a
  distant static 3D sphere, exercising mixed service overhead. Mixed
  contacts are exercised by a separate regression. BenchmarkDotNet completed
  two launches, four warmups, and six measured iterations per scenario. Mean
  full-step timings were 437.9 to 535.7 µs when enabling dissipation in
  `TwoD`, and 762.5 to 883.6 µs in `Mixed`. Each measured 0 B/op.
- The initial short paired timing varied across launches. The longer rerun
  alternated 128-step samples across two processes after 1,280 warm steps
  per side. Disabled motion checksums matched the baseline. Across 24
  pairs per comparison, disabled median paired changes were −1.52% in
  `TwoD` and −1.03% in `Mixed` against `f11602cc`. Within the candidate,
  enabled median paired costs were +23.23% and +13.59%, respectively. All
  paired samples measured 0 B/op.

## Phase 3: Conformance, Performance And Product Closeout

- [x] Run both solution configurations and raw 100% reachable line/branch/method
      coverage. Use `UseLocalLsfStack=true` throughout local builds/tests and
      inherited benchmark builds; released-package validation remains a release
      gate. Preserve source pins and validate changed upstream owners if needed.
- [x] Compare repeated full-loop commands, observations and supported restored
      continuation across dimensional paths. New authoritative settings require
      hash-schema changes: review/version fixture expectations for that reason,
      while independently proving retained default physical trajectories and
      ordered observations. Never blindly regenerate fixtures to hide drift.
- [x] Retain captures for native Windows/Linux x64/ARM64 Release/Lean
      comparison. Report local omitted lanes explicitly; full matrix success
      requires CI or actual native execution, not emulation or source
      inspection.
- [x] Reuse #138's ordinary motion and unaffected response/query controls,
      adding disabled/enabled 2D workloads at representative counts. New enabled
      2D work has an explicit measured cost; comparing it with the old absent
      feature does not demonstrate a free performance improvement. Keep
      correctness failure fixtures separate from ordinary speed gates.
- [x] Require zero added warmed allocations and no resolved regression in
      retained 3D/default-disabled 2D workloads beyond measured uncertainty.
      Preserve raw observations and independent launch evidence. Refine
      introduced costs in this work; do not defer them as a new benchmark
      signal. Bring a material unavoidable tradeoff back before phase
      acceptance.
- [x] Publish coefficient units/defaults, empirical model limits, planar
      reference depth/area, independent zero switches, mutation timing and sleep
      semantics in evergreen guides. Document field/property, negative-input,
      missing-record defaults and hash-version compatibility in migration
      guidance.
- [x] Obtain final independent review of the complete change, including new
      files and any siblings. Leave changes unstaged/uncommitted with
      recommended commit messages. Capture confirmed out-of-scope defects in the
      owning tracker; newly introduced defects remain this plan's
      responsibility.
- [x] Append concise phase evidence here.
- [x] When all gates pass, mark complete, archive this plan in `done/` and
      update incoming and relative links.

### Phase 3 Evidence (2026-12-07)

- Both solution configurations built with `UseLocalLsfStack=true`. Release
  passed 8,708 tests and covered 54,946 lines, 22,895 branches, and 5,828
  executable methods. ReleaseLean passed 8,616 tests and covered 54,939 lines,
  22,891 branches, and 5,825 executable methods. Raw coverage was 100% in both
  configurations. DocFX built with zero warnings.
- Independent reviews covered `f11602cc`, `1309cc4c`, and the final hardening.
  Enabled planar drag now keeps the existing support treatment of the combined
  drive-and-gravity advance. The focused failures covered supported cancellation,
  separating velocity, quantized no-op drag, oblique frozen-axis support, and
  wide intermediate arithmetic. An unrepresentable completed velocity raises
  before publishing the result and leaves the motion token retryable.
- Enabled settings have repeatable 24-step runs in `ThreeD`, `TwoD`, `Both`,
  and `Mixed`. Tests also compare 16-step restored continuation with both
  Chronicler transports in `ThreeD`, `TwoD`, and `Mixed`. Spatial population
  preserves saved linear and angular acceleration observations while refreshing
  derived motion. Existing shared fixture expectations needed no Phase 3 edits.
- The native Windows/Linux x64/ARM64 Release and Lean comparator passed at the
  [pre-feature baseline `9e1b3e3a`](https://github.com/mrdav30/Gravitas/actions/runs/47747934938)
  and the [Phase 2 commit `1309cc4c`](https://github.com/mrdav30/Gravitas/actions/runs/47850132927).
  Across all eight lanes and 63 frames per lane, raw body observations,
  ordered events and ordered query results matched between the two revisions.
  All 504 authoritative digests and 152 solver-inclusive digests changed with
  the added settings (spatial body section v8, planar v5).
- The final worktree captures on native Windows x64 Release and ReleaseLean
  matched each other, the reviewed fixtures and the Phase 2 captures. Source-mode
  dependency pins were FixedMathSharp `c2d7b88`, SwiftCollections `6c5efc6`,
  GridForge `7aa6a3e`, and Chronicler `59569c4`.
- [Final CI on `b578ce92`](https://github.com/mrdav30/Gravitas/actions/runs/47865948672)
  passed tests and the full coverage gate in all eight native Windows/Linux
  x64/ARM64 Release/ReleaseLean lanes. The repository comparator passed on the
  downloaded artifacts. All 504 frames matched `1309cc4c` including both digest
  fields and matched `9e1b3e3a` in every non-hash field. All required native
  lanes ran on the final revision.
- The planar gain calculation groups three raw scalar factors before one wide
  area product. The exact numerator and final rounding are identical. Ordinary
  spatial drag retains its staged rounding. Independent review reproduced two
  inherited spatial range and rounding limits on `9e1b3e3a`, now tracked as
  [GRV-Issue-169](../issue-tracker.md#grv-issue-169--legacy-3d-drag-loses-representable-decay-before-bounding)
  and [GRV-Issue-170](../issue-tracker.md#grv-issue-170--final-tensor-damping-rounding-can-raise-rotational-energy).
  The review considered combining the two planar polygon support scans. The
  measured workloads do not isolate a polygon bottleneck, so the geometry API
  and upstream arithmetic boundary stay as they are.

The Release paired runs used Windows x64, Core i7-9700K, .NET SDK 10.0.400
and runtime 10.0.11. `UseLocalLsfStack=true` produced matching dependency
binaries across references and candidate. Two independent processes used
opposite scenario order, at least two seconds of warmup per scenario, and 12
alternating AB/BA pairs per launch. Each sample batched 32 spatial body steps,
128 planar body steps, or 16 post-response control invocations. Both launches
completed all 17 scenarios. All 408 pairs matched workload checksums and
measured zero allocated bytes on both sides. Raw samples are in local
`artifacts/phase3-paired/launch-1.csv` and `launch-2.csv`.

The table reports median paired time changes, `b578ce92` relative to `9e1b3e3a`
for retained workloads and to `1309cc4c` for enabled planar workloads. Ranges
span the individual scenarios in a group.

| Workload | Launch 1 | Launch 2 | Pooled |
| --- | ---: | ---: | ---: |
| 3D dissipation and ground friction, nine 64-body scenarios | −1.85% to +0.13% | −2.58% to +2.01% | −1.05% to +0.28% |
| Post-response controls, four 3D or Mixed cases with and without queries | −5.66% to −0.93% | −3.82% to +0.30% | −5.10% to −0.68% |
| `TwoDOff`, 64 bodies | −3.07% | −1.68% | −2.81% |
| `MixedOff`, 64 bodies | −2.58% | −1.78% | −2.18% |
| `TwoDOn`, 64 bodies | −2.82% | −1.60% | −2.17% |
| `MixedOn`, 64 bodies | −4.24% | +1.50% | −1.24% |

Retained workloads showed no regression resolved across launches. Median
enabled pure-2D step time was 0.5375 ms at `1309cc4c` and 0.5288 ms in the
candidate. For enabled Mixed, the corresponding values were 0.8149 ms and
0.7990 ms, with different directions between launches. These timings measure
the complete Phase 3 change. Phase 2 records the separate cost of enabling
planar dissipation.

### GRV-Benchmark-042 Disposition

The 64-body Phase 2 `ResetAndStep64` workload measured a mean opt-in cost of
97.8 µs per step in `TwoD` and 121.1 µs in `Mixed` at `1309cc4c`. Paired
medians were +23.23% and +13.59%. Both phases measured zero warmed allocations
in these workloads. The final Phase 3 comparison found no repeatable regression
in the retained 3D or default-disabled planar controls. The opt-in measurements
are a baseline for follow-up work. No runtime fix is queued.

Reproduce the four on/off cases at either revision from the repository root:

```powershell
$env:UseLocalLsfStack = 'true'
dotnet run -c Release --project tests/Gravitas.Benchmarks -- --filter '*PlanarBodyDissipationBenchmarks*' --launchCount 2 --warmupCount 4 --iterationCount 6
```

Reopen [GRV-Benchmark-042](../benchmark-signal-hardening-backlog.md#grv-benchmark-042)
if a representative dissipation-enabled scene misses its step budget and
profiling attributes a material share to dissipation, or if repeated matched
controls show a regression against this baseline. Compare enabled and disabled
steps at the same body count, shape mix, commands and tick rate.
