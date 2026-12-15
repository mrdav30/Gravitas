# Registered Collider Shape Conversion

**Status** — Deferred design. First use case is a registered 3D rover whose
capsule chassis gains a rigid bumper by converting to a compound.

The host supplies the complete destination geometry. In the rover example,
that means one capsule part reproducing the old chassis and one offset solid
part for the bumper. The body stays registered and retains its motion state.
Use the same transaction design to evaluate any destination shape family
admitted for the same body and dimension, including primitive-to-primitive,
compound-to-primitive, and eligible mesh conversions. A change of simulation
dimension would also change the body and solver contract and needs a separate
design.

This work builds on
[registered body reconfiguration](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body)
and [runtime compound editing](done/2026-12-09-runtime-compound-editing-plan.md).
Same-family posture changes and edits to a registered compound already have
their own public entry points. Conversion changes the root shape family.

## Identity and publication contract

Capsules and compounds have different concrete C# types. Existing references
identify the original object, including when hosts pass them to queries,
hierarchy bindings, and event handlers.
Start with a service-owned shell replacement behind the same body and
persistent host key. On success, the result should expose the previous and
current collider references so the host can replace its bindings. Decide
whether the first slice also needs a stable live collider handle after
tracing concrete consumers. Preserving a numeric registration ID alone would
still leave those consumers with stale object references.
[Collider identity](../site/guides/RUNTIME_ARCHITECTURE.md#collider-identity)

Exercise the first slice against these requirements.

- Preserve the body and agent, root pose, mobility, total mass, and linear
  and angular velocities. Recompute automatic center of mass and inertia
  from the destination geometry. Carry root layer, filters, trigger policy,
  material, and applicable mixed slab settings across the change. The host
  supplies destination part transforms and material overrides.
- Resolve dependency policy before exposing the contract. Inventory hierarchy
  references, joints and linked-pair exclusions, attachment overlap targets,
  and static-surface membership. For each, atomically rebind it to the
  replacement or report an unsupported binding before publication.
- Give the replacement a distinct registration lifetime. Confirm how its
  identity is ordered in registry scans and replay, what held collider
  references are allowed to do, and how hosts rebind collider event handlers.
  Revisit handle indirection only if callers need it and the measured cost
  fits normal stepping and queries.
- Preflight geometry, mass properties, and exact clearance at the fixed-step
  boundary. Start with whole-destination clearance. Exact touch is allowed.
  On penetration, expose the eligible registered blocker. If a shape pair
  lacks a reliable classifier, return an explicit incomplete outcome before
  mutation. Test a resting rover so any future policy for already-penetrating
  source geometry is evaluated against a real use case.
- Publish the replacement, native and applicable mixed partitions, and
  derived body state before host callbacks can observe the edit. Retire old
  pairs, invalidate solver and CCD state, and verify nested callbacks cannot
  touch a recycled pair or a retired registration. Report callback failures
  separately from the edit outcome. Choose which registration owns exit and
  enter notifications and define the order for rebinding subscriptions.

## Phase 1 — Native 3D rover

Start with one registered capsule, one offset bumper, and an eligible
obstacle that can block the bumper while leaving the capsule clear. Exercise
blocked, exact-touch, and accepted cases through the normal body API.
Compare the successful conversion with an equivalent authored compound
under off-center contact, raycast, and CCD. Verify body and host identity,
old and new collider references, filter and material state, and post-commit
notification behavior. Exercise a stale reference and a callback that
attempts another conversion during retirement.

Checkpoint both sides of conversion and restore the right concrete shape
before populating the body. The host record needs the active dimension,
shape family, and authored geometry, including compound part state where
applicable. Define how part ID history survives conversion out of a compound
and back in. A queued command for a retired part must never resolve to a new
part on the same logical owner. The existing part serial and owner key
contract can support this through a preserved allocator or a host-visible
compound generation. Confirm the strategy against checkpoint restore and
rollback before making it public.
[Serialization and replay](../site/guides/SERIALIZATION.md)

Measure accepted conversions, blocked conversions, the following step, and
warmed steps against equivalent authored geometry. Review the registry
handoff and supported binding set before expanding.

## Phase 2 — Other families and planar parity

Generalize on a second concrete workload, such as a deployed compound
folding back to one collider, or a body switching between two primitive
families. Repeat the rover cycle in pure 2D. Share the lifecycle and
registration rules while keeping geometry, clearance, and inertia with
their dimensional owners. Define supported destination families from their
existing admission, collision, query, and CCD contracts. A dynamic mesh or
other restricted shape must first satisfy the normal rules for that body
and mode.

## Phase 3 — Both and Mixed

Verify both dimensional routes in `Both`, with opposite-dimension overlap
as a control for the independent simulation boundary. For `Mixed`, require
exact native and cross-dimensional clearance for the complete replacement
and preserve the planar embedding rules. Exercise a native blocker, an
opposite-dimension blocker, exact touch, a trigger, and any pair that must
report incomplete. Verify immediate query visibility and contact retirement
in both domains, plus replay continuation after restore. Use the applicable
Release, ReleaseLean, coverage, and replay gates.
