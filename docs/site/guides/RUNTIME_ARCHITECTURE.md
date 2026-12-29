# Runtime Architecture

The host chooses the inputs for each fixed step. A `GravitasWorldContext`
owns the state that advances from those inputs, including the GridForge world
binding, clock, bodies, colliders, and physics services.

For host wiring, read [Host Integration](HOST_INTEGRATION.md). For dimensional
mode choices, read [2D, 3D, And Runtime Modes](DIMENSIONS.md).

## Quick Read

Suppose a host applies a force to drive a sphere toward a wall. Apply the
command before `Simulate()`. The context advances its clock and runs the
first half of the step. Then `LateSimulate()` integrates the sphere's motion,
checks for collisions, and resolves contacts if it reaches the wall. On a
render update, `Visualize()` publishes presentation transforms from the
simulation result.

```mermaid
flowchart TB
    accTitle: A host command becomes a presented pose
    accDescr: The host queues a force before Simulate. LateSimulate integrates the motion and resolves contacts. Visualize publishes a presentation pose.
    Input["Host queues a force"] --> Begin["Simulate: advance clock"]
    Begin --> Solve["LateSimulate: move and resolve"]
    Solve --> Present["Visualize: publish the pose"]
```

The context owns the sphere's motion, collider ID, and contact state. A second
context can have its own sphere and reuse the same ID in its own registry.
Each live context needs its own `GridWorld` binding. See
[context ownership](#context-ownership), [frame phases](#frame-phases), and
[registration](#registration-model).

## Context Ownership

`GravitasWorldContext` can be created in two ways:

- `CreateOwned(...)` creates a new `GridWorld` and disposes it with the context.
- `Attach(world, takeOwnership: false)` binds to a host-created active
  `GridWorld`.

Internally, contexts use a strong, process-wide ownership registry to prevent
one active `GridWorld` from being attached to multiple live contexts. World
activity validation, registration, and disposal are serialized under the same
lock. An owned world's entry remains registered until `GridWorld.Dispose()`
finishes; a host-owned world's entry is released without disposing the world.
Hosts must explicitly dispose every context to release its registry entry. This
registry is process-wide metadata, not simulation state.

Reset and disposal share the session cleanup path. The native and Mixed
collision services detach their retained scan-cell payloads, including empty
ones, by owner, grid identity and attached instance. The physics services
invalidate collider IDs and partition coordinates. A stale handle cannot
remove a new registration that reuses its slot. Registration and simulation
buffers release retired references while retaining reusable capacity.
The context drops pending partition reconciliation for the retired
registrations and keeps the observed GridForge change sequence.

Reset closes a split fixed step without changing the depth of callbacks
still on the stack. It renews the clock lifetime, drains coroutines and
clears diagnostics before reset hooks run. Disposal skips reset hooks and
deactivates coroutines while the ownership entry still excludes a second
context. See [session recovery](HOST_INTEGRATION.md#reset-or-end-a-session)
for callback failure and reattachment behavior.

## Service Map

Most host code should interact with the context and domain objects. Mutable
implementation details stay inside services.

| Service                         | Primary responsibility                                                                          |
| ------------------------------- | ----------------------------------------------------------------------------------------------- |
| `GravitasPhysicsService`        | 3D body/collider registration, 3D CCD, 3D pairs, 3D response islands, sleep.                    |
| `GravitasConstraint3DService`   | Context-local 3D joints, ragdolls, linked-collider filtering, metrics, replay hashing.          |
| `GravitasPhysics2DService`      | 2D body/collider registration, 2D CCD, 2D pairs, response islands, grounding, visualization.    |
| `GravitasConstraint2DService`   | Context-local 2D joints, ragdolls, linked-collider filtering, metrics, replay hashing.          |
| `GravitasMixedCollisionService` | Dedicated mixed 2D/3D broad phase, pair lifecycle, constrained response, partition cleanup.     |
| `GravitasCollisionService`      | GridForge-backed 3D partitions, duplicate suppression, culling, retained partition cleanup.     |
| `GravitasCollision2DService`    | GridForge-backed 2D partitions, awake dynamic membership, retained partition cleanup.           |
| `GravitasQuery3DService`        | 3D raycasts, swept-sphere and convex-source sweeps, cone volumes, X/Z projected-circle overlap. |
| `GravitasQuery2DService`        | 2D overlaps, segment raycasts, swept-circle queries, hit ordering.                              |
| `GravitasQueryMixedService`     | Explicit mixed sphere-against-2D and circle-against-3D sweeps.                                  |
| `GravitasCoroutineService`      | Lockstep coroutines and context-bound waits.                                                    |
| `GravitasDiagnosticSink`        | Disabled-by-default event and debug draw buffers.                                               |
| `GravitasLifecycleHooks`        | Ordered simulate, late-simulate, visualize, late-visualize, reset, and frame-rate callbacks.    |
| `GravitasReplayHashService`     | Fixed-order replay hash contributor over authoritative context/runtime state.                   |

When two projectiles sweep in one step, the world can reuse temporary
storage because it finishes each search and response in order. The 3D
query service reuses its sweep workers after traversal. The 3D physics
service clears its ground probe results before grounding callbacks and
its 3D and mixed hit lists after each search or kinematic push sequence.
A rotating body can reuse the same candidates through several refinements.
Each body keeps its own hit and contact counts for solver-cache replay.

The world supplies a temporary manifold for 3D contact samples. Both
directions of mixed continuous collision detection also share separate
candidate and impact manifolds. Sampling a new candidate leaves
the selected impact intact until the solver uses it. Persistent contact
state and warm starts stay with their owners.

## Frame Phases

The sphere's fixed step uses `Simulate()` and `LateSimulate()`. The two
visualization phases run separately from that authoritative step. The complete
order within each phase follows.

```text
Simulate
  Clock.Simulate
  Refresh dirty query partitions
  3D Physics.Simulate when enabled
  2D Physics2D.Simulate when enabled
  MixedCollisions.Simulate in Mixed mode
  Coroutines.Simulate
  Hooks.InvokeSimulate

LateSimulate
  Validate the phase counter and refresh dirty query partitions
  Clock.LateSimulate
  Prepare enabled 3D and 2D CCD frame state
  Integrate enabled bodies (3D, then 2D)
  Process queued CCD handoffs across enabled services
  Complete enabled dimension-local physics steps (3D, then 2D)
    Refresh collider partitions
    Distribute candidates and solve contact/joint islands
    Complete domain-specific grounding, pair cleanup and partition retirement
    Update sleep state when mixed contacts are disabled
  Run mixed contacts and constrained response in Mixed mode
    Update sleep state after mixed response
  Hooks.InvokeLateSimulate
  Publish collision position corrections and refresh dirty query partitions
  Sample and dispatch overlap attachments in TwoD or ThreeD mode

Visualize
  Clock.Visualize
  Publish enabled 3D and 2D presentation transforms
  MixedCollisions.Visualize in Mixed mode
  Hooks.InvokeVisualize

LateVisualize
  Hooks.InvokeLateVisualize
```

The context drains native handoff queues independently in `Both`. In
`Mixed` it spends one shared budget, visiting 3D first and then 2D until
neither makes progress or the limit is reached. A standalone native
`LateSimulate()` drains only its own queue. Use the context for coordinated
steps. See [changing modes](DIMENSIONS.md#changing-modes) for suspension
and [settings notifications](HOST_INTEGRATION.md#settings-and-environment)
for the order of Mixed exits and clock publication.

Apply ordered host commands before `Simulate()`. Transform teleports made
before `Simulate()` are reflected in the same fixed step because dynamic-body
colliders refresh before collisions are distributed in `LateSimulate()`. Force
and acceleration commands made before `Simulate()` are integrated during
`LateSimulate()` and included in that same post-integration collision pass.

Lifecycle hooks run after the main built-in work for their phase. Late-simulate
hooks precede the final publication of collision position corrections and query
partition refresh. Body-relative overlap attachments sample after that
publication. Each attachment retains its own overlap history and publishes its
events independently of contact and response pairs.
[Attachment contract](HOST_INTEGRATION.md#body-relative-collider-attachments)

`Visualize()` is the built-in presentation phase used by bodies and services.
`LateVisualize()` is hook-only until a real presentation invariant needs that
phase.

## Clock State

`GravitasClock` composes Chronicler's `ChronicleClock` for the authoritative
timeline. Gravitas owns frame-rate policy and visualization separately:

| Context value                              | Meaning                                                  |
| ------------------------------------------ | -------------------------------------------------------- |
| `long FrameCount`                          | Number of completed simulation advances in this lifetime |
| `ChronicleTimestamp ElapsedTime`           | Accumulated simulation seconds and exact binary fraction |
| `Fixed64 DeltaTime` / `InvDeltaTime`       | Cached integration step and reciprocal                   |
| `int FrameRate`                            | Configured steps per second                              |
| `AccumulatedTime` / `ExpectedAccumulation` | Presentation accumulation and interpolation fraction     |

Absolute time is not a `Fixed64`: a long-running world can exceed its seconds
range while ordinary movement still uses small, exactly representable steps.
Subtract timestamps from the same context lifetime first, then explicitly
convert the resulting duration with `FixedChronicleTime.ToFixed64` or
`TryToFixed64` from `FixedMathSharp.Chronicler`.

`SetFrameRate` changes future steps without recalculating elapsed history.
`GetFrameCountForDuration(duration)` returns the number of complete steps at the
current step size, using exact raw-unit division rounded down. It does not map
an old timestamp to its historical frame.

`Reset()` starts a new frame/time-zero lifetime while preserving the configured
step. Frame and elapsed-time exhaustion reject before the containing simulation
phase mutates world state; the authoritative clock never wraps or saturates.
This is not a promise to roll back arbitrary exceptions raised later by physics
or host callbacks.

Simulation code should use context time values rather than wall-clock APIs.
`Visualize()` advances deterministic accumulation by the fixed delta, not by
elapsed real time. `ExpectedAccumulation` is clamped to one simulation frame so
visual interpolation cannot overshoot its target.

### Coroutine Timing

Context-owned coroutine waits observe this clock without mutating it. Frame
waits use checked `long` deadlines; duration waits compare wide elapsed-time
deadlines, so changing the step size does not change the requested number of
seconds. Zero-length waits are already satisfied. Reading `KeepWaiting` never
consumes a frame or time. An unrepresentable deadline throws at construction.

Every yielded `ILockedYieldInstruction` must belong to the same context as its
coroutine. Built-in waits also retain the context's transient clock lifetime:
reading a wait after context reset throws `InvalidOperationException`, even if
the new run has the same frame number; a disposed context rejects reads too.
Neither lifetime identity nor pending waits are serialized or hashed. A
mismatched instruction faults and ends the coroutine rather than mixing clocks.

Coroutine simulation snapshots the handles present at coroutine-phase entry.
Coroutines started during coroutine simulation therefore begin on the next step,
including when a newly started handle reuses a slot vacated later in the current
coroutine phase. Stopping, resetting, deactivating, or disposing the owning
context disposes both the active yield instruction and its enumerator. Faulted
coroutines are removed and disposed before the exception is propagated; reset
continues cleaning the remaining handles if one dispose callback fails.
Reentrant simulation and new starts are suppressed during reset, and disposed
contexts cannot reactivate their coroutine service.

## Registration Model

Simulated 3D bodies are stored in a `SwiftSlotMap<SolidBody>`. Dynamic and
kinematic roles receive a `DynamicId`, which is the ephemeral bucket index
returned by `GravitasPhysicsService.AssimilateBody(...)`; static bodies remain
registered through their collider but are excluded from this per-frame body
collection. The 2D service follows the same ownership contract.

### Collider Identity

3D and 2D colliders use a shared context-local registry shape: reusable
`SwiftSlotMap` slots provide stable live IDs, while compact live lists provide
cache-friendly service iteration. Collider ID `0` is valid; `-1` is the
unregistered sentinel. Removing a collider releases its slot for reuse and
compacts service iteration. Because IDs are context-local, two different
contexts can both have collider ID `0`. Lookups must go through the owning
context's physics service. Replay hashing does not treat reusable bucket IDs as
authoritative snapshot identity: each hash pass builds canonical live
registration order and writes dense replay ordinals for collider, hierarchy, and
pair identity.

Pure 2D and mixed pair recycling removes queued response references before
publishing the object to its pool. A later callback can otherwise reuse that
object for a different registered pair during the same collision pass. The final
response boundary also rechecks eligibility and changed contact dependencies
after callbacks, keeping observations separate from retained rows.

### Partition Refresh Ownership

Both 3D and 2D physics services keep compact service-refresh lists for bodyless
and explicit static colliders. Simulated-body buckets refresh dynamic and
kinematic colliders, so fixed-step partition preparation only visits colliders
whose bounds can change through that ownership path. Freeze axes constrain
solver degrees of freedom and never determine service or partition ownership.

Planar transform sampling still validates authored X/Z ancestry and strictly
composes the current world matrix on every refresh. An exact unit X/Z basis
directly yields unit scale and zero yaw; other bases retain decomposition and
its fixed-point rounding and admission checks. This introduces no transform
cache: host, hierarchy, shape and mixed-slab changes retain their existing
sampling and publication boundaries.

### Joint Registration

3D joints use context-local IDs allocated by `GravitasConstraint3DService`.
Removing a joint releases solver cache and linked-collider suppression state,
but does not reuse that joint ID in the same context. 2D joints follow the same
context-local ownership principle through `GravitasConstraint2DService`. A joint
belongs to the current registered lifetimes of both endpoint bodies.
Deactivating either endpoint removes every attached joint before the collider's
reusable ID is released. Intrusive per-endpoint registration links make each
joint unlink O(1), so teardown is O(attached joints) instead of scanning either
the endpoint list, the context's peak joint range, or the suppression table. The
links retain reverse-registration teardown order after unrelated endpoint
removals.

Ragdoll registration checks the entire definition and available ID range,
then constructs the owned joints privately. Each dimension uses the same
frame and payload checks as its standalone joints. Before publication, the
body owners validate every required role transition. For kinematic control,
context-local scratch mirrors the affected host hierarchy. It resolves the
proposed poses parent first and validates the resulting collider geometry,
including scale and Mixed slab admission. Only admitted local poses reach
the live transforms. Authored link order determines link indices. Authored
joint order determines joint IDs, publication and registration diagnostics.

A body can belong to at most one registered ragdoll.
`RemoveRagdoll(...)` removes the runtime and all owned
joints and suppression references, and deactivating any link performs the same
removal automatically. A ragdoll-owned joint cannot be removed independently.
Removed joint and ragdoll handles remain inspectable, but mutation and
serialization through those stale handles fail explicitly. Registered ragdolls
also retain an intrusive registration-order chain: removal is O(1), while replay
hashing remains ordered by stable ragdoll ID regardless of removal history.
A standalone native physics reset retires its dimensional constraint graph
before collider IDs become available again. The joint and ragdoll ID sequences
continue until a context reset. An identical numeric collider ID in another
context cannot match a local suppression. Context reset and disposal invalidate
every registered joint and ragdoll. Retained services reject mutation after
disposal. See [registering a ragdoll](HOST_INTEGRATION.md#registering-a-ragdoll).

`SolidBody(agent, collider)` requires the agent and collider to belong to the
same context. `CollisionPair.Initialize(...)` rejects colliders from different
contexts. These checks are core invariants.

### Static Surface Ownership

The dimensional physics services own `StaticSurface` and `StaticSurface2D`
handles and bind membership to current collider lifetimes. They reuse existing
spatial candidate gathering and per-mesh triangle BVHs; members retain their
native frames and partitions. Derived joins and shared contact reductions do not
create a combined body or an additional world-level spatial index.

Membership publication and teardown occur between complete fixed steps.
Geometry, filter, trigger, role, and membership changes invalidate affected
neighbor contacts, support, and CCD dependencies, including rows carried by a
different member. Context reset/disposal releases every handle. See
[host configuration and lifetime](HOST_INTEGRATION.md#continuous-static-surfaces),
[contact geometry](COLLISION_PIPELINE.md#continuous-static-surfaces), and
[membership restore](SERIALIZATION.md#static-surface-membership).

## Body State

### `SolidBody`

`SolidBody` is the 3D body model. It owns:

- position, exposed as `Position3d`.
- normalized rotation and derived basis vectors. Public body admission and
  replay population scale-safely normalize quaternions before publishing runtime
  state; a zero quaternion resolves to identity.
- visual interpolation buffers.
- linear/angular velocity, acceleration, impulses, drag, friction, and
  restitution inputs.
- per-body gravity scale.
- body-local and world-space center of mass.
- mass, inverse mass, inertia tensor, and solver-effective values.
- current and previous-step grounding state.
- deterministic sleep state.
- Chronicler record data.

`MotionType` uses `PhysicsMobilityType` for solver-controlled dynamic,
host-controlled kinematic, and immobile static ownership. `FreezeAxes` independently constrains the linear
and angular degrees of freedom of a dynamic body. Consequently, a
position-frozen dynamic body can still integrate rotation, remain awake, solve
off-center contacts and joints, run rotational CCD, and publish visualization. A
fully locked dynamic body remains in dynamic partition membership but does not
seed awake solver work.

Both dimensional body owners refresh inertia, cached solver state, and pure and
mixed awake membership when mass changes between fixed steps. Mass alone does
not change registration or partition role. See
[runtime mass changes](HOST_INTEGRATION.md#runtime-mass-changes) for the
mutation, sleep, queued-input, and non-positive-mass contract.

Body movement happens in `SolidBody.LateSimulate()`, called by
`GravitasPhysicsService.LateSimulate()`. Dynamic bodies with solver mobility
process forces, update velocities, commit available position/rotation changes,
run their selected ground probe, and then the service refreshes collider
partitions before 3D pair distribution.

Kinematic bodies read their host transforms during `LateSimulate()`. When CCD is
enabled, the body records its frame-start pose, treats the host transform as the
requested target pose, and sweeps between those poses as an active source.
Static bodies do not poll host transforms or enter per-frame motion; explicit
pose setters refresh their pure and mixed partition membership immediately.

### `SolidBody2D`

`SolidBody2D` is the 2D body model. It owns:

- X/Z-projected `Vector2d` position.
- scalar rotation/yaw.
- planar velocity and force integration.
- scalar angular velocity/acceleration.
- 2D gravity and gravity scale.
- body-local/world center of mass.
- scalar moment of inertia and solver-effective values.
- planar grounding/support state.
- deterministic sleep state.
- Chronicler record data.

It intentionally has no `HeightPos`, y-up step offset, visual interpolation
state, or 3D inertia tensor. `GravitasPhysics2DService.Visualize()` publishes
dynamic 2D position and yaw rotation back to the host transform while preserving
the host's vertical height.

The 2D role/freeze contract matches 3D: motion type owns runtime lifecycle,
while planar translation and yaw freezes independently constrain solver
mobility. A position-frozen dynamic body can therefore retain yaw response.

## Collider State

`LSCollider` owns the host-facing 3D collider surface:

- context binding and context-local ID.
- optional `SolidBody` binding or host-only `IMatterAgent`.
- active/trigger state.
- layer and local physical filtering.
- shape type, shape priority, shape dimensions, material, bounds, and runtime
  shape versioning.
- partition coordinates and broad-phase versioning.
- query stamps.
- explicit hierarchy metadata.
- collision-pair references.
- contact and trigger events.

Dense mutable groups inside `LSCollider` are split into internal state helpers:
runtime shape, partition, query, hierarchy, and pair state. 2D colliders use the
same helper pattern through `LSCollider2D`, with dimensional payloads kept
2D-specific.

Dynamic colliders update through their bodies during simulation phases. Bodyless
3D and 2D colliders are refreshed from their agent transforms during fixed-step
partition preparation, so host-authored transform changes are visible on the
next step. Hosts can still call `collider.Simulate()` when they need an
immediate bounds and partition refresh before issuing same-frame queries.

## Serialization And Replay State

Chronicler follows the stack-wide populate-existing-shell contract. The host
creates the context, world, agents, transforms, body instances, and concrete
collider shape types before loading. Chronicler transfers authoritative
simulation values into those objects.

Host bindings, context-local service IDs, partition lists, pair tables, query
buffers, diagnostic buffers, delegates, and visual interpolation state are not
snapshot identity.

Replay hashing follows the same boundary: body/collider values are authoritative
when they affect deterministic continuation. Runtime collider IDs remain
context-local lookup and pair keys, while replay hashing uses canonical live
registration order with dense replay ordinals. Deleted ID history, free-list
ordering, and allocator holes are not authoritative replay identity. Retained
pair/contact state and active CCD handoffs are hashed by the context services
that own their ordering.

Read [Serialization And Replay](SERIALIZATION.md) before changing serialized
fields, load defaults, or replay tests.

## Settings And Environment

`PhysicsSettings` holds frame rate, runtime mode, collision matrix, pooling
switch, ground-check layer mask, default continuous-collision mode, retained
partition cleanup settings, solver settings, restitution cutoff, and mixed 2D
half-thickness. The collision matrix uses `true` for collide and `false` for
ignore.

`PhysicsEnvironment` holds physical and culling values such as gravity, air
density, speed caps, friction transition speed, damping, and culling scores.
Environment values are mutable per context.

`SolidBody` drag is an empirical, linear-in-speed model. The independent
`LinearDragCoefficient` and `AngularDragCoefficient` default to `0.75`. Each
combines with `PhysicsEnvironment.AirDensity` and collider frontal area to give
a decay rate in inverse seconds, independent of mass or inertia. Zero air
density disables both drag terms, and a zero coefficient disables its own term.
After queued driving inputs, each drag term removes at most the remaining
velocity, preserving its direction and frozen axes. Gravity follows linear drag
and ground friction.

If a host expresses density in mass per cubic world unit, these empirical
coefficients use world units per mass-second. The product with density and area
sets a decay rate per second. The coefficients tune the linear decay model.

Angular damping applies an opposing torque proportional to the current angular
velocity, after angular drag and ground friction. The dimensionless
`AngularDampingScale` multiplies the environment's torque coefficient,
`DampingFactor`, which defaults to `0.95`. A scale of one uses the environment
coefficient, and zero disables the body's torque damping. `DampingFactor` uses
moment of inertia per second. The spatial solver bounds the impulse at the
tensor energy minimum, including partially frozen axes, then rounds velocity
components to fixed-point values. For both damping and ground angular
friction, it keeps the incoming angular velocity if the rounded result would
increase rotational kinetic energy in the current world inertia tensor.

All five settings require nonnegative values. Apply changes at a deterministic
command boundary before stepping. A body reads them when it next prepares
motion, and changing them leaves its sleep state intact.

`SolidBody2D` exposes the same three controls in pure and mixed runtime modes.
All three default to zero. Linear drag uses projected width perpendicular to
travel multiplied by one world unit of reference depth. Angular drag uses the
occupied planar area. Compounds sum their part measurements, including
overlaps. Mixed slab thickness controls collision geometry independently of
the planar drag area.

The planar body calculates drag loss from its velocity after support-filtered
drive. It subtracts that loss from the velocity advanced by the combined,
support-filtered drive and gravity, then applies the final support projection.
The range check applies to the completed velocity. With a zero linear
coefficient, zero air density, or retention that rounds to one, the body uses
the combined increment and its original rounding. Yaw damping follows angular
drag and uses the body's scalar moment of inertia.

Spatial empirical drag retains staged fixed-point rounding for ordinary
decay. It completes the product at wider precision if an aggregate frontal
area or the coefficient-density product saturates, or if positive factors
round the staged decay to zero. The public frontal-area estimate remains a
`Fixed64` value. Planar drag retains exact part measures through the bounded
fraction. Each law uses the corresponding dimension's inertia and support
geometry.

### Opt-in quadratic linear drag

Set `LinearDragMode` to `Quadratic` and configure
`QuadraticDragCoefficient` on a 3D or planar body to model still-air drag. The
default `Empirical` uses `LinearDragCoefficient` and retains the existing
mass-independent decay. Quadratic mode uses its own dimensionless coefficient
`Cd`. A zero `Cd` or `AirDensity` disables quadratic decay. Angular drag and
angular damping retain their own settings. The same planar body owner applies
the selected law in pure 2D and `Mixed` worlds.

Use density in mass per cubic world unit and area in square world units. For
prepared speed `s`, mass `m`, and reference area `A`, the body integrates
`dv/dt = −(density × Cd × A / (2m)) × s × v` over the drag substep. The
retained velocity is `v / (1 + density × Cd × A × s × dt / (2m))`. In 3D,
the body samples direction and area after queued drive and applies drag before
ground friction, gravity and speed caps. The prepared motion also supplies CCD
and moving-target sampling. Passive edits take effect on the next unprepared
frame and preserve sleep.

The spatial reference area uses the committed sphere disk, cuboid face projections,
and cylinder and capsule profiles. The cone uses a weighted disk and triangle
estimate. Compounds add part estimates, including overlaps. Meshes add the
positively facing triangle projections, so winding affects open meshes and
occluded triangles in a concave mesh can contribute. Primitive estimates and
individual mesh projections use fixed-point area precision. Tiny areas can
round to zero. The aggregate is kept wide for the drag ratio.

On `SolidBody2D`, set `QuadraticDragReferenceDepth` to the effective authored
out-of-plane depth in world units. The area is the committed width normal to
travel times that depth. Depth defaults to zero and a zero depth disables the
quadratic term. This allows a shared `Cd` across hulls of different depths.
Mixed slab thickness and collider thickness overrides affect collision
geometry. Planar drag uses its authored depth independently of them. The
planar owner subtracts the quadratic drag loss from its support-filtered
combined drive and gravity advance, then performs the final support
projection. Both laws reuse the prepared trajectory in CCD.

## Coroutines And Hooks

`GravitasCoroutineService` runs lockstep coroutines during `context.Simulate()`.
Supported wait instructions are context-bound:

- `WaitForFrames`
- `WaitForNextSimulate`
- `WaitForRealSeconds`

They use the context clock, so coroutine behavior stays frame-deterministic and
multi-context safe.

Each context lifecycle phase has its own internal hook list. Within a list, owner names are
unique and hooks run by ascending order, then by ordinal owner name.
Invocation snapshots the list before callbacks run. Changes made by a callback
apply on the next invocation.

When using `LifecycleHookHandler` with your own list, call `UnregisterHook` to
remove the current registration for an owner. Disposing the handle returned by
`RegisterHook` removes only that registration. A replacement can reuse the owner
immediately, even if your code disposes the old handle later.

## Runtime Invariants

- A live `GridWorld` has at most one live `GravitasWorldContext`.
- Every collider belongs to one context for its active lifetime.
- Collision pairs cannot cross context boundaries.
- 2D bodies and colliders are simulated by `GravitasPhysics2DService`.
- 2D/3D contacts are produced only by `GravitasMixedCollisionService` when
  `PhysicsRuntimeMode.Mixed` is active.
- 2D joints and ragdolls link `SolidBody2D` instances through planar anchors and
  scalar angles, not projected 3D frames.
- Joint endpoint lifetime cannot outlive either registered body/collider
  lifetime; ragdoll link lifetime is atomic across the articulation.
- Partition ownership is through the corresponding collision service.
- Query services resolve collider IDs through their owning context only.
- Diagnostic events and draw commands describe one context only.
- Simulation state changes belong in fixed-step phases, not visualization
  phases.

## Source Map

- [Context](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Runtime/GravitasWorldContext.cs)
- [Clock](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Runtime/GravitasClock.cs)
- [Lifecycle hooks](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Runtime/LifecycleHooks/GravitasLifecycleHooks.cs)
- [3D body/service](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Core/3D)
- [2D body/service](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Core/2D)
- [Mixed service](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Core/Mixed)
- [Colliders](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Colliders)
- [Partitions](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Partitions)
- [Queries](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Queries)
- [Diagnostics](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Diagnostics)
- [Replay hashing](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Determinism)
