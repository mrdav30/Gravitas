# Collider Reconfiguration Across Runtime Modes

**Status** — Proposed. **Baseline** — Gravitas v3.0.0.

Hosts can change a registered 2D actor's posture in `TwoD`. A host that also
runs an independent 3D simulation needs the same operation in `Both`. In
`Mixed`, expanding a planar collider must also account for eligible 3D blockers.
The synchronous 3D API already refreshes mixed membership, while its blocker
check is native 3D only. The bounded overloads currently admit their respective
pure modes. See the
[reconfiguration contract](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body).

## Phase 1 — Native clearance in Both

- Start with a 2D capsule changing from crouching to standing. Support the
  existing synchronous and bounded 2D operations in `Both`, using the same
  native clearance as `TwoD`. Check bounded 3D admission in `Both` against the
  same independence rule.
- Compare the same scene in `Both` and the corresponding pure mode. Exercise
  touching, a native blocker, an overlapping shape in the other dimension,
  exhausted budget, and a throwing notification. Preserve registration, stable
  blocker order, and the existing publication contract from
  [GRV-Issue-070](issue-tracker.md#grv-issue-070--collider-reconfiguration-exit-failure-could-interrupt-publication).
- Cover successful changes and blocked attempts through the public entry points.
  Verify restored shape and pose, replay observations, and warmed bounded time
  and allocation against the pure-mode control.

## Phase 2 — Mixed clearance and publication

- Start with a 2D capsule posture change underneath a 3D overhang within the 2D
  collider's slab. Reuse the mixed query geometry and committed slab rules.
  Include the reverse case of a 3D posture change blocked by an embedded planar
  collider.
- Before expanding the existing API, settle how callers identify a blocker in
  either dimension. Preserve the dimensional return types and documented blocker
  scope of existing overloads. Evaluate a dimension-tagged result for callers
  requesting mixed clearance. Define native/mixed blocker order and a single
  bounded work budget that accounts for both searches.
- Prove the full candidate against eligible blockers before publishing. Keep
  touching admissible, honor physical filters, and preserve state on blocked or
  incomplete work. On success, refresh native and mixed memberships and retire
  affected pairs in stable order. Expose callback failures after physical
  acceptance.
- Validate both directions, disabled/self/trigger pairs, thickness overrides,
  blocker ordering, budget exhaustion, CCD/query visibility, restored
  continuation, and full-step time and allocation. Update the host and query
  guides and run the applicable Release and ReleaseLean coverage gates before
  accepting each slice.
