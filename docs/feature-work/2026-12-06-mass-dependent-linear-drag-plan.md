# Opt-In Mass-Dependent Linear Drag

**Status** — Active coordination. Ready for the Phase 1 spatial slice.
Use [body dissipation parity and configuration](done/2026-10-16-body-dissipation-parity-and-configuration-plan.md)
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
