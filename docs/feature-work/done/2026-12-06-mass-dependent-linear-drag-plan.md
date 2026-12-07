# Opt-In Mass-Dependent Linear Drag

**Status** — Completed 2026-12-07. Both phases verified through `c69e24ad`.
Use [body dissipation parity and configuration](2026-10-16-body-dissipation-parity-and-configuration-plan.md)
at `b578ce92` as the empirical motion and warm-performance baseline.

Keep the existing velocity decay and its tuning as the default. Evaluate a
separately tuned per-body mode that models translational drag force in still
air. Equal shapes at equal velocity experience the same modeled force, and
inverse mass sets their deceleration. An initial candidate is quadratic drag
`F = 0.5 × density × Cd × reference area × speed²`, directed against velocity.
Use a separate dimensionless `Cd` in the quadratic candidate. Pair its tuning
with the chosen area convention in square world units and density in mass per
cubic world unit. Zero `Cd` or density gives zero translational drag in this
mode. Mode selection replaces the empirical linear term for that body. The
angular drag and damping controls follow the parity plan.
[NASA drag equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/)

## Phase 1 — Prove a 3D slice

- Start with two identical spheres with masses 1 and 4 and equal initial
  velocity in still air. The empirical mode slows both equally. The candidate
  gives both the same initial force and the lighter body four times the
  initial deceleration. For the drag substep with constant reference area and
  direction, check finite-step velocity independently against
  `vNext = v / (1 + q * |v| * dt)`, where `q = 0.5 * density * Cd * area / mass`.
  This is the continuous quadratic law integrated over the drag substep.
  Use a wider reference and explicit fixed-point error bounds. Cover zero
  speed/drag, high speed, large steps and intermediate range. Require
  nonincreasing kinetic energy and no passive reversal after rounding.
- Use the existing committed-sphere cross section for the first workload and
  check the area convention against a direction-dependent collider. Before
  exposing general 3D configuration, define behavior for every supported
  collider. Check the mesh and compound estimates in particular, where facing
  triangle or part sums can exceed the projected silhouette.
- Apply decay once during authoritative velocity preparation, respecting
  mobility and frozen axes. Use the existing order of queued drive, linear
  drag, ground friction, gravity and speed caps. Verify regular integration,
  CCD and moving-target sampling use the same prepared velocity. Check a
  command-boundary mass change on the next step. At multiple rates, compare a
  falling body against a reference with both `MaxSpeed` and `MaxFallSpeed` above
  the measured speeds. Include a separate cap-limited control.
- Validate supported modes and nonnegative tuning, and sample changes at the
  next unprepared motion frame. Save and hash the mode and its tuning.
  Missing fields select empirical drag and zero quadratic tuning. Prove
  unchanged default trajectories independently of the hash version change.
  Cover v3.0.0 and parity-era records, restored continuation including saved
  sleep, and document units and the saved-state contract.
- Measure warmed full physics steps with both models and a baseline using
  matched inputs. Start with spheres, then include a representative
  direction-dependent shape. Check allocations and isolate the cost of speed,
  reference area, and the reciprocal mass/division if material. Keep extra
  caching conditional on a measured benefit. Preserve empirical warm timing
  within measured uncertainty and require zero added warmed allocations.

### Phase 1 evidence

Both local solution configurations built with `UseLocalLsfStack=true`.
Release passed 8,730 tests and covered 55,004 lines, 22,915 branches, and 5,839
executable methods. ReleaseLean passed 8,637 tests and covered 54,997 lines,
22,911 branches, and 5,836 executable methods. Both reached 100% reported
coverage. DocFX built with zero warnings. Native Windows x64 captures matched
all 63 fixture frames across the two configurations. Windows ARM64 and Linux
x64/ARM64 in both configurations were later verified with the rest of the
eight-lane matrix on [Phase 1 commit `c6f511fc`](https://github.com/mrdav30/Gravitas/actions/runs/47884390926).

The public opt-in uses `SolidBody.LinearDragMode = LinearDragMode.Quadratic`
and a separate dimensionless `QuadraticDragCoefficient`. The empirical path
continues to use its existing coefficient and arithmetic. Quadratic velocity
preparation keeps the completed ratio wide and rounds each final component
once. At fixed committed area, flooring the full raw speed changes the exact
result by less than one quarter of a raw unit before final rounding. A
`BigInteger` oracle checks exact-speed cases and an independent nonsquare-speed
oracle allows one raw unit. Tests cover pre-cap speed outside the scalar
range, subquantum retention, weak products, aggregate area, the gravity split
at 32/64 Hz and an explicit fall cap, mass changes, frozen translation, and
prepared CCD motion in 3D and Mixed.

The reference-area contract reuses the committed primitive estimates. Sphere,
cuboid, cylinder and capsule use their projected profiles. Cone uses the
existing disk-plus-triangle estimate. Compound parts and mesh triangles keep
their Q32 estimates and are added without a scalar aggregate limit. The mesh
sum includes positively facing projections, so open meshes depend on winding.
Primitive and individual triangle contributions can round to zero at the
chosen area resolution. The empirical area path is unchanged.

Saved mode and tuning use named fields in body schema 1 and default to
`Empirical` and zero. Both fields contribute to the `body.3d` v9 hash even when
empirical drag is selected. Both transports passed active continuation,
retained sleep, omitted-key and invalid-setting cases. A disposable reader
loaded four actual v3.0.0 `58771f9` payloads and four emitted by parity revision
`b578ce92`, each pair including a disabled and tuned sleeper in JSON and
MemoryPack. All restored empirical mode and zero tuning into a preconfigured
quadratic body while preserving the prior coefficients and sleep. The 48
default-motion frames matched both references exactly. Shared fixtures matched
all 63 non-hash observations before the 55 authoritative and 19 solver-inclusive
3D digests were updated. The pure-2D fixture stayed byte-identical.

Two independent paired runs used Windows x64, Core i7-9700K, SDK 10.0.400,
runtime 10.0.11 and the local LSF stack. Dependency assembly hashes matched
between `b578ce92` and the candidate. Each run collected 12 alternating AB/BA
pairs per case after at least two seconds of warmup, with reversed scenario
order across runs. Samples batched 32 steps for the retained controls and
64 for the sphere and cuboid comparisons. All 216 timed pairs measured zero
bytes allocated on the executing thread on both sides.
Empirical checksums matched. The quadratic workload validated bounded motion
and greater decay for mass one than for mass four at the same input speed.

| Warm 64-body reset and full step | Launch 1 | Launch 2 | Pooled paired median |
| --- | ---: | ---: | ---: |
| Five retained dissipation controls vs. `b578ce92` | −2.06% to +0.19% | −1.26% to +1.21% | −0.91% to +0.13% |
| Sphere empirical vs. `b578ce92` | −1.65% | −0.69% | −0.86% |
| Cuboid empirical vs. `b578ce92` | −1.98% | −2.63% | −1.98% |
| Sphere quadratic vs. empirical in the candidate | +5.09% | +4.89% | +5.09% |
| Cuboid quadratic vs. empirical in the candidate | +1.30% | +1.58% | +1.58% |

The opt-in median times were 1.470 ms for spheres and 2.939 ms for cuboids,
compared with 1.403 ms and 2.894 ms for their paired empirical controls. These
scenes mix masses one and four, use the same diagonal input speed, and run at
64 Hz. Isolate arithmetic and geometry costs if a representative workload
exceeds budget. Repeat the on/off fixtures with
`dotnet run -c Release --project tests/Gravitas.Benchmarks -- --filter '*QuadraticDragBenchmarks*'`
and `UseLocalLsfStack=true`. Paired samples are retained locally as
`artifacts/phase3-paired/quadratic-launch-1.csv` and `quadratic-launch-2.csv`.

## Phase 2 — Decide the planar contract

Use the 3D results and a representative 2D host workload to settle planar
reference area or depth explicitly. The parity plan's unit depth is an
empirical convention. Extend the force model only if the planar workload
justifies a reference measure independent of mixed collision slab thickness.
If adopted, use the same planar body owner in pure and mixed modes and require
matched decay tests, restored continuation and full-step comparisons in both.
Record the decision here.

Update the motion and serialization guides and migration notes. Run Release
and ReleaseLean correctness and reachable line, branch and method coverage
gates for each adopted slice. Compare native replay captures and record any
omitted lanes. Record the phase evidence in this plan.

### Phase 2 decision and workload

Adopt the opt-in quadratic law in `SolidBody2D` for both pure 2D and `Mixed`.
Use committed normal-projected width times an explicitly authored
`QuadraticDragReferenceDepth`. A zero depth disables the quadratic term.
Explicit depth lets one material `Cd` describe the shallow and deep hulls in
the same workload. Mixed slab thickness and collider thickness overrides
remain collision inputs. Existing empirical drag stays the default, with its
existing unit-depth convention and rounding.

The decision workload models top-down cargo sleds coasting toward a gate
9 world units from launch. All five sleds use a radius-0.5 circle, density
one, and `Cd` one. There is no drive, gravity, friction or contact in the coast
measurement. Three sleds enter at speed 8 with `(mass, depth)` equal to
`(1, 0.5)`, `(4, 0.5)`, and `(1, 1)`. Two others enter at speed 2 with depth
0.5 and masses 1 and 4. Compare with one empirical coefficient calibrated
to match the light, shallow hull's first fast step for each tick rate. The
pilot delivered the oracle's velocity change through host impulses before
each full step. The production regression runs native quadratic preparation
and checks every raw coast position and speed against a decimal discrete
oracle. It runs at 32 and 64 Hz in pure 2D and in Mixed with slab half-depths
0.25 and 2. Both Mixed configurations match the same pre-contact oracle.

| Distance after two seconds at 64 Hz | Empirical | Quadratic |
| --- | ---: | ---: |
| Fast light, depth 0.5 | 3.922112 | 6.388064 |
| Fast heavy, depth 0.5 | 3.922112 | 11.059166 |
| Fast light, depth 1 | 3.922112 | 4.339536 |
| Slow light, depth 0.5 | 0.980528 | 2.764791 |
| Slow heavy, depth 0.5 | 0.980528 | 3.567174 |

Only the fast heavy quadratic hull clears the gate at either rate. The
depth comparison changes the physical frontal area with the same `Cd`. A
static spatial stop separately verifies that a quadratic prepared trajectory
can produce an actual Mixed contact. Token tests verify that the continuous
trajectory and velocity sampler reuse prepared motion. The adoption targets
still-air movement with authored out-of-plane size and a desired mass- and
speed-dependent coast.

Both transports restore active continuation in pure and Mixed and preserve
saved sleep. Mode, coefficient and depth are validated before body state is
published. Missing keys restore empirical mode and zero coefficient and depth.
Four actual Phase 1 records from `c6f511fc` cover the two modes and transports.
Loading them into preconfigured quadratic bodies preserved saved sleep, reset
the new fields to their defaults, and reproduced all 96 continuation frames.
The `body.2d` replay hash moved to v6. Before updating expectations, all 63
non-hash shared fixture frames matched Phase 1. Only 48 authoritative and 12
solver-inclusive digests changed in the five planar-containing fixtures. The
three pure-3D fixtures stayed byte-identical.

### Phase 2 performance evidence

`PlanarCargoDragBenchmarks` resets 64 cargo hulls and advances a full frame at
64 Hz. It alternates circles and directional capsules, masses one and four,
depths 0.5 and 1, and starting speeds 8 and 2. Eight circles advance into
stationary stops. These are planar stops in `TwoD` and spatial stops in
`Mixed`. The other 56 bodies coast in free flight.

Two paired runs used the Phase 1 Windows x64 host and byte-matched local-stack
dependency binaries across reference and candidate. Empirical and disabled
controls compared against `c6f511fc` with matching output checksums. The opt-in
runs compared the two laws in the candidate. Each process collected 12
alternating AB/BA pairs per case after at least two seconds of warmup and reversed scenario
order across launches. Each sample batched 48 cargo steps, 64 retained planar
steps, or 32 spatial steps. All 240 pairs completed with zero allocation on
the executing thread.

| Warm 64-body full step | Launch 1 | Launch 2 | Pooled paired median |
| --- | ---: | ---: | ---: |
| Existing planar off/on controls vs. `c6f511fc` | −1.14% to +1.08% | −1.57% to −0.43% | −1.14% to −0.36% |
| Spatial quadratic controls vs. `c6f511fc` | −1.48% to −1.18% | +0.42% to +1.97% | −0.70% to −0.60% |
| Cargo pure 2D empirical vs. `c6f511fc` | −0.61% | +0.55% | −0.31% |
| Cargo Mixed empirical vs. `c6f511fc` | +0.54% | +0.53% | +0.54% |
| Cargo pure 2D quadratic vs. empirical | +5.84% | +5.56% | +5.84% |
| Cargo Mixed quadratic vs. empirical | +3.20% | +3.54% | +3.46% |

Opt-in median step times were 0.599 ms in pure 2D and 1.007 ms in Mixed,
compared with 0.567 ms and 0.977 ms for the paired empirical sides. The
retained Mixed cargo control's middle half spanned −0.90% to +1.17% and
−0.87% to +2.26% in the two launches, so its small median shift did not
resolve a slowdown above sample variation. The opt-in cost was consistent
across launches. The fixture can be rerun with `UseLocalLsfStack=true` and
`dotnet run -c Release --project tests/Gravitas.Benchmarks -- --filter '*PlanarCargoDragBenchmarks*'`.
The paired samples are in local `artifacts/phase3-paired/planar-cargo-launch-1.csv`
and `planar-cargo-launch-2.csv`.

### Phase 2 validation

Both solution configurations built with `UseLocalLsfStack=true`. Release
passed 8,755 tests and covered 55,052 lines, 22,925 branches and 5,850
executable methods. ReleaseLean passed 8,661 tests and covered 55,045 lines,
22,921 branches and 5,847 executable methods. Both reached 100% reported
coverage. DocFX built with zero warnings. On native Windows x64, the two
configurations matched all 63 reviewed fixture frames and the Phase 1
physical observations.

[Final CI on `c69e24ad`](https://github.com/mrdav30/Gravitas/actions/runs/47891357616)
passed the tests and full coverage gate in all eight native Windows/Linux
x64/ARM64 Release/ReleaseLean lanes. The repository comparator passed on the
downloaded artifacts. The 504 default fixture frames matched `b578ce92` and
`c6f511fc` in every non-hash field. The 120 pure-3D fixture frames also matched
`c6f511fc` including the hashes. All required native lanes ran on the final
revision.

### GRV-Benchmark-043 disposition

The warm 64-body comparisons measured the following median paired costs for
quadratic drag relative to empirical drag within each slice.

| Workload | Revision | Warm step, empirical to quadratic | Paired change |
| --- | --- | ---: | ---: |
| 3D spheres | `c6f511fc` | 1.403 to 1.470 ms | +5.09% |
| 3D cuboids | `c6f511fc` | 2.894 to 2.939 ms | +1.58% |
| Pure 2D cargo | `c69e24ad` | 0.567 to 0.599 ms | +5.84% |
| Mixed cargo | `c69e24ad` | 0.977 to 1.007 ms | +3.46% |

The paired samples measured zero warmed allocation. Retained controls showed
no slowdown resolved above sample variation. The spatial quadratic controls
also stayed within run variation when the planar slice was added. These costs
describe the measured reset and full-step fixtures.

Repeat the recorded `QuadraticDragBenchmarks` and `PlanarCargoDragBenchmarks`
filters with matched inputs and dependencies. Reopen
[GRV-Benchmark-043](../benchmark-signal-hardening-backlog.md#grv-benchmark-043)
if a representative drag-enabled workload exceeds its step budget and
profiling attributes material cost to drag, or matched controls detect a
repeatable regression against this baseline.
