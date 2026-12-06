# LSF Utilities and Shared Simulation Timing

**Status** — Proposed.

## Utility library boundary

Create an engine-agnostic LSF utility library downstream of SwiftCollections.
Gravitas and Trailblazer are the first consumers. Each owns its world and
decides when its phases run. The utility library can use SwiftCollections for
storage and Chronicler clock types where needed. Chronicler continues to own the
clock, recording, and replay hashing.

## First migrations

- Start with the two `LifecycleHookHandler` implementations. Share ordered
  registration, snapshot dispatch, and handle disposal. Keep the phase wrappers
  in the consuming libraries. Prove ascending order with ordinal owner ties,
  callback mutations taking effect on the next invocation, exception
  propagation, and removal followed by re-registration. Gravitas removes by
  registration identity. Trailblazer's current handle disposes by owner name.
  Test disposal of an old handle after re-registration before migrating either
  caller.
  [Gravitas handler](../../src/Gravitas/Runtime/LifecycleHooks/LifecycleHookHandler.cs)
  ·
  [Trailblazer handler](https://github.com/mrdav30/Trailblazer/blob/3d10585c86619f83ffe30f76d6b8f355f1a595a5/src/Trailblazer/Support/LifecycleHooks/LifecycleHookHandler.cs)
- Migrate Trailblazer's `ITransient`, attribute, and reset and synchronization
  support through a real locomotion caller. Preserve defaults, per-frame
  synchronization, and explicit recording. Evaluate the existing reflection and
  delegate compilation across the supported runtimes.
  [Trailblazer transient contract](https://github.com/mrdav30/Trailblazer/blob/3d10585c86619f83ffe30f76d6b8f355f1a595a5/src/Trailblazer/Support/TransientState/ITransient.cs)
- Audit the public Gravitas hook types and Trailblazer's `ILocomotion`
  inheritance before moving type identities. Preserve callers with compatibility
  adapters where practical or document a versioned migration. Compare existing
  behavior and warmed dispatch costs in both consumers. Validate their supported
  framework and package profiles through the coordinated source graph and update
  CI pins after the upstream changes land.

## Jump and grounding candidate

Gravitas and Trailblazer already use Chronicler's simulation clock.
Trailblazer's jump path supplies a concrete second timed behavior.
`JumpLocomotion.AvoidGroundingTimer` is passed through `OnStartJump`, and the
locomotion module separately records a jump start timestamp and updates its
cooldown timer. The existing event carries the duration to a potential host
consumer. Trace that handler in the target host or adapter before changing the
scheduling mechanism.
[Trailblazer jump configuration](https://github.com/mrdav30/Trailblazer/blob/3d10585c86619f83ffe30f76d6b8f355f1a595a5/src/Trailblazer/Navigation/Motor/Locomotion/JumpLocomotion.cs)
·
[Jump notification](https://github.com/mrdav30/Trailblazer/blob/3d10585c86619f83ffe30f76d6b8f355f1a595a5/src/Trailblazer/Navigation/Motor/NavMotor.Traversal.cs)

- Land the saved grounding deadline fix for
  [GRV-Issue-168](issue-tracker.md#grv-issue-168--timed-grounding-suppression-does-not-survive-restore)
  independently. Compare a recorded deadline with a scheduler using one real
  Trailblazer jump path. A coroutine can express the wait. Authoritative expiry
  still needs to be recorded, restored, and visible to replay hashing.
- Compare the first eligible probe after a jump, repeated jumps, rate changes,
  cancellation/reset, restore while active, and allocations in complete warmed
  steps. Retain the current owners if the shared clock and owner-held time state
  cover both uses. Extract only a primitive that removes duplication or serves
  requirements proven by both implementations.
- If a host-driven timed action is warranted, put the shared dispatcher in LSF
  Utilities. Keep phase, ordering, cancellation, registration lifetime, and
  dispatch ownership explicit. Keep the existing world-bound waits in Gravitas.

## Scheduled navigation candidate

An NPC with a pending route could begin moving along a verified first segment.
Today, scheduled steering waits for a successful request before adopting its new
guide. The first evaluation belongs in Trailblazer's guide and steering owners.
[Scheduled adoption](https://github.com/mrdav30/Trailblazer/blob/3d10585c86619f83ffe30f76d6b8f355f1a595a5/src/Trailblazer/Navigation/Steering/NavSteering.Acquisition.cs)

- Start with a walk-only agent on a graph with a deliberately constrained
  per-frame guide budget. Compare existing adoption to moving on a verified
  connected segment. Test an invalidated segment, cancellation or retarget, and
  transition to the final route from the agent's new position.
- Define when a segment can be published, which graph/version data it depends
  on, and where the NPC stops if its proven route runs out. Measure ticks to
  first safe movement, total completion, and per-step work.
- Evaluate timed dispatch only if this slice needs it. Path validity,
  deterministic search budgeting, and replayable adoption are navigation
  contracts.
