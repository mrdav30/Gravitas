# Opt-In Mass-Dependent Linear Drag

**Status** — Proposed. Coordinate with the
[body dissipation parity plan](2026-10-16-body-dissipation-parity-and-configuration-plan.md),
which owns configuration of the existing empirical law and planar parity.

Keep the existing velocity decay and its tuning as the default. Evaluate a
separately tuned per-body mode that models translational drag force in still
air. Equal shapes at equal velocity experience the same modeled force, and
inverse mass sets their deceleration. An initial candidate is quadratic drag
`F = 0.5 × density × Cd × reference area × speed²`, directed against velocity.
Define the coefficient, reference area, and supported input ranges together.
[NASA drag equation](https://www1.grc.nasa.gov/beginners-guide-to-aeronautics/drag-equation/)

## Phase 1 — Prove a 3D slice

- Start with two identical spheres with masses 1 and 4 and equal initial
  velocity in still air. On v3.0.0 the existing mode slows both equally. Use a
  fixed-point reference to check the physical mode's inverse-mass relationship
  and finite-step decay. Cover zero speed/drag, high speed, large steps, and
  representability. Passive drag must neither reverse motion nor add kinetic
  energy.
- Apply decay once during authoritative velocity preparation, respecting
  mobility and frozen axes. Verify that regular integration and CCD use the same
  prepared velocity. Check a falling body at multiple rates under gravity to
  distinguish drag behavior from the existing fall-speed cap.
- Save and hash the mode and its tuning. Older records default to their existing
  mode. Prove unchanged default physical trajectories separately from any
  versioned hash change. Cover restored continuation and document units and the
  saved-state contract.
- Measure warmed full physics steps with both models and a baseline using
  matched inputs. Start with spheres, then include a representative
  direction-dependent shape. Check allocations and isolate the cost of speed,
  reference area, and the reciprocal mass/division if material. Keep extra
  caching conditional on a measured benefit.

## Phase 2 — Decide the planar contract

Use the 3D results and a representative 2D host workload to settle planar
reference area or depth explicitly. Use the same planar body owner in pure and
mixed modes. Require matched decay tests, restored continuation, and full-step
comparisons in both. Keep angular effects and moving fluids outside this plan.
Update the motion and serialization guides and run the applicable Release and
ReleaseLean coverage gates before closing each adopted slice.
