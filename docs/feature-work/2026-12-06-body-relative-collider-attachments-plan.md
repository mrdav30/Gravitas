# Body-Relative Collider Attachments

**Status** — Deferred. **First host workload** — A rover with a forward
proximity sensor that detects eligible targets independently of its solid
chassis.

The chassis owns rigid-body motion. The sensor follows a body-local pose through
turns, has its own filter, and identifies which attachment caused an overlap
event. Today a body has one registered collider. Compound parts share that
collider's filters and events, and the public trigger path uses bodyless
colliders.
[Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)
· [Bodyless geometry](../site/guides/HOST_INTEGRATION.md#bodyless-geometry)

## Phase 1 — Proximity attachment

- Compare a caller-owned overlap query at the rover's committed pose with a
  registered sensor attachment. Use the same moving and turning chassis,
  independent sensor/chassis filters, and overlapping, excluded, and departing
  targets. Measure warmed full-step cost. Adopt registration if persistent
  identity or automatic events serve the workload.
- Keep the chassis as the sole owner of motion, mass, and inertia. Give the
  sensor a local pose and stable identity tied to the body's lifetime. Define
  which committed pose is visible to queries and events. A sensor applies zero
  impulse, contributes zero mass, and excludes its own body. Define which
  targets the sensor can report and how callers can query the sensor itself.
- Define attach and detach at fixed-step boundaries, pooling and
  re-registration, deterministic event order, and cleanup when a callback
  throws. Prove the sensor follows an authoritative pose change and retires
  overlap state on detach or body removal. Specify the attachment state the host
  supplies on restore and the fields recorded and hashed for deterministic
  continuation.
- Start with one dimension and decide which pure 2D and mixed cases the host
  needs after measuring the slice. Verify repeated traces, restored
  continuation, warm allocations and full-step cost, and the applicable Release
  and ReleaseLean test and coverage gates.

## Phase 2 — Solid attachments if needed

A rigid limb grown during play or a module bolted to the rover may need
collision geometry that can be added and removed at runtime. Compare
compound-geometry changes with separately identified attachments. Separate
identity earns its cost when the part needs its own filters or events.
Articulating limbs use separate bodies and joints.

For an adopted solid attachment, define mass and center-of-mass changes, overlap
admission, and atomic publication of geometry, partitions, and CCD state. Verify
that contacts from all solid parts resolve through the one body and that detach
retires the part's contacts deterministically. Coordinate publication with the
[runtime-mode reconfiguration closeout](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md).
