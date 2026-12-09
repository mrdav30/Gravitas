# Body-Relative Collider Attachments

**Status** — Active coordination. Phase 1 evaluation follows the current
[issue-tracker pass](issue-tracker.md). **First host workload** — A pure 2D
rover with a forward circular proximity sensor that detects eligible targets
independently of its solid chassis.

The chassis owns rigid-body motion. The sensor follows a body-local pose through
turns, has its own filter, and identifies which attachment caused an overlap
event. Today a body has one registered collider. Compound parts share that
collider's filters and events, and the public trigger path uses bodyless
colliders.
[Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)
· [Bodyless geometry](../site/guides/HOST_INTEGRATION.md#bodyless-geometry)

## Phase 1 — Proximity attachment

- Baseline the moving and turning rover with `Query2D.OverlapCircleAll` and a
  caller-owned result buffer. Transform the sensor offset from the committed
  chassis pose, apply the sensor's target filter and exclude the chassis.
  Include overlapping, excluded, and departing targets. If the host needs
  persistent identity or automatic events, also evaluate a
  [host-positioned bodyless trigger](../site/guides/HOST_INTEGRATION.md#explicit-body-pose-changes)
  before committing to an attachment API. Compare target identities and enter,
  stay, and exit transitions at equivalent observation points. Measure warmed
  allocations and full-step cost, including the host's overlap processing.
- For an adopted attachment, keep the chassis as the sole owner of motion,
  mass, and inertia. Give the sensor a local pose and stable identity tied to
  the body's lifetime. Define which committed pose is visible to queries and
  events. A sensor applies zero impulse, contributes zero mass, and excludes
  its own body. Define which targets the sensor can report and how callers can
  query the sensor itself.
- Define attach, detach, and sensor geometry changes at fixed-step boundaries,
  pooling and re-registration, deterministic event order, and cleanup when a
  callback throws. Prove the sensor follows an authoritative pose change and
  retires overlap state on detach or body removal. Specify the attachment state
  the host supplies on restore and the fields recorded and hashed for
  deterministic continuation.
- Use the pure 2D results to decide whether a 3D or Mixed workload warrants a
  follow-up. Verify repeated traces, restored continuation, warm allocations,
  full-step cost, and the applicable Release and ReleaseLean test and coverage
  gates.

## Phase 2 — Solid attachments if needed

A rigid limb grown during play or a module bolted to the rover may need
collision geometry that can be added and removed at runtime. Current compound
membership is authored at construction. Compare adding runtime compound
editing with separately identified attachments. Separate identity earns its
cost when the part needs its own filters or events. Articulating limbs use
separate bodies and joints.

For an adopted solid attachment, define mass and center-of-mass changes, overlap
admission, and atomic publication of geometry, partitions, and CCD state. Verify
that contacts from all solid parts resolve through the one body and that detach
retires the part's contacts deterministically. Coordinate publication with the
[registered-body reconfiguration contract](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body)
and its
[runtime-mode closeout](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md).
