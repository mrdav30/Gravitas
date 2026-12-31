# Collision Response

Collision response turns contact data into changes to motion. For a solid
contact, the solver can push bodies apart, reduce sliding, or produce a
bounce. The [collision pipeline](COLLISION_PIPELINE.md) explains how the
contact reaches the solver.

## Quick Read

A radius-0.5 sphere at center position `y = 0.5` touches a floor with its
top at `y = 0`. The contact normal lets the solver oppose downward motion.
Friction can oppose motion along the floor. A bodyless floor supplies
geometry and material and stays immobile.

If a trigger volume and the same sphere pass pair filtering and overlap,
Gravitas dispatches trigger callbacks. The overlap applies no physical
impulse to the sphere.

```mermaid
flowchart TB
    accTitle: Physical contact and trigger overlap
    accDescr: The floor supplies a contact for the solver to oppose downward motion. An eligible trigger overlapping the sphere dispatches trigger callbacks without applying an impulse.
    Sphere["Sphere meets another collider"]
    Sphere -->|"Solid floor"| Solve["Solver opposes<br/>downward motion"]
    Sphere -->|"Trigger volume"| Notify["Dispatch trigger callbacks"]
```

To inspect the data used for response, start with
[contact manifolds](#contact-manifolds). Check [materials](#materials) for
friction and bounce, [response islands](#response-islands) for connected
bodies, and [notifications](#notifications) for which callbacks fire.

## Contact Manifolds

A manifold describes where two shapes meet. The sphere and floor example
uses a single contact point. Wider contact regions can retain several points
to give the solver useful leverage against rotation.

### 3D Contact Groups

The 3D narrow phase writes a `ContactManifold` owned by the `CollisionPair`.
`ManifoldContact` stores:

- stable contact identity derived from unordered canonical local anchor features
  and compound namespaces; world pose is excluded.
- point on collider A.
- point on collider B.
- penetration depth.
- normal oriented from collider A toward collider B.

3D manifolds retain independent geometric groups, with up to
`ContactManifold.MaxContactsPerGroup` (four) point samples per group. Within a
group, the reducer keeps the deepest samples, prefers conceptually clamped
depths on equal rounded depth, then breaks ties by lower contact identity.
Groups use full structural provenance: A/B compound namespaces, A/B surface
ordinals and region identity. Groups and their point identities have canonical
order; a group or triangle count is never a pressure weight. Primitive contacts
use the default group, and compound part contacts retain independent namespaces.
Mesh contact producers determine which regions they admit. Mesh/cone face
regions and real boundary features retain independent constraints.

Their finite samples cover the admitted geometry; coincident anchors can still
carry distinct normals at exact touch. Rotational CCD selects a closing impact
row using the sampled bodies' contact-point velocities, rather than assuming the
deepest row is the impact witness.

### Inspecting a 3D Manifold

`Count`, the indexer and enumeration expose flattened group/point order;
`GroupCount`, `GetGroupStartIndex` and `GetGroupContactCount` support
inspection. There is no fixed pair-wide group or sample cap. Flattened order
follows full structural group provenance, then ascending contact identity; index
zero is not necessarily the deepest sample. Use `PrimaryContact` for
deepest-contact inspection, and inspect all groups when independent constraints
matter. The former pair-wide `MaxContactCount` constant is replaced by
`MaxContactsPerGroup`. The common single group is inline; overflow storage grows
on demand and remains with the pair after reset or pooling. First-ever capacity
growth can allocate; regeneration at a retained high-water mark does not. Warm
starts follow the same grouped ownership and are pruned after narrow-phase
regeneration, including when response is skipped.

### 2D Contact Groups

2D narrow phase writes `ContactManifold2D` into `CollisionPair2D`. It retains up
to `ContactManifold2D.MaxContactsPerGroup` (two) samples per geometric surface
group, with no fixed pair-wide group or contact cap. Circle/circle and
circle/convex contacts normally produce one sample; one convex/convex face can
produce two. Independent finite regions and boundary normals retain separate
groups and supplier materials.

As in 3D, flattened order follows structural group provenance and contact
identity rather than depth. Use `PrimaryContact` for deepest-contact inspection
and the group APIs when independent constraints matter. Overflow capacity stays
with the pair across resets; reaching a new high-water mark can allocate.

Contact depth is narrow-phase world distance. Solver slop belongs to response,
not contact data.

## Response Islands

An island is a group of bodies connected by contact or joints. The solver
handles the connected constraints together. An immobile floor shared by
otherwise unrelated bodies does not merge their islands.

### Which Bodies Solve Together?

After active partitions distribute candidates, the owning physics service
groups contacts and enabled joints into islands. In pure 2D and 3D the smallest movable
body ID identifies each island regardless of the order contacts arrive.
The solver orders the completed constraints by island, contact before joint,
then stable endpoint IDs and joint ID. Planar physics also orders the contact
pairs for grounding.

The pure services add each movable body once while connecting endpoints.
A body can suggest its previous node index. The service checks the current
list bounds and body reference before reuse. After assigning constraint
keys, it groups nodes by island and body ID for wake-up. This reordering
ends the lifetime of the indices. They carry no replay state.

When a 3D step has no enabled joints and every contact has at most one
movable body, each movable body already identifies its own island. The
service groups contacts directly by that ID. Multiple contacts on the same
body still solve together. An enabled joint or a contact linking two
movable bodies in a multi-pair step requires the full graph.

| Domain | Contact rows                            | Joint rows | Island key                 |
| ------ | --------------------------------------- | ---------- | -------------------------- |
| 3D     | `CollisionPair` / `ContactManifold`     | `Joint3D`  | `SolidBody.DynamicId`      |
| 2D     | `CollisionPair2D` / `ContactManifold2D` | `Joint2D`  | `SolidBody2D.DynamicId`    |
| Mixed  | `CollisionPairMixed` / `MixedContact`   | none       | dimension-tagged body keys |

Fully sleeping islands are skipped. If an island contains an awake participant,
connected sleeping dynamic bodies are woken in deterministic order. Contact-only
single-row 3D scenes stay on a direct response path when no active joints exist.
A lone 3D pair with multiple points uses the configured iteration budget, as
does the public `CollisionResponse.CalculateImpulse` entry point. A lone
planar pair with multiple samples can also use the full budget.

### Iteration Budget and Joint Repair

Multi-constraint islands run a bounded number of iterations from
`PhysicsSettings.DiscreteSolverIterations`. Cached warm-start impulses and
positional correction are applied on the first island iteration; later
iterations refine velocity response.

In pure 2D and 3D a whole island can finish early after a complete
refinement pass leaves every impulse unchanged. Each pair must have one
contact point, use the compact normal calculation and produce an exactly
zero normal increment. Both friction coefficients and all cached tangent
impulses must be zero. A joint or a row requiring exact arithmetic rules
out this shortcut. A rounded scalar alone cannot certify an exact velocity
change. The solver always finishes the pass because a later contact can
change a body that an earlier contact will need to revisit.

For a fixed pure 2D or 3D manifold, the solver reuses the first point's
moment arms across passes. It measures all other points from the body
motion frame captured before correction. Each pass checks current motion.
A new solve captures a fresh frame.

For example, a body sliding along a frictionless floor may need no
further support impulse. After storing a single compact 3D row with no
friction or bounce, the solver can keep its nonnegative load when neither
body spins and the velocities agree on every component used by the unit
normal. It checks again on every pass. If a neighboring contact changes
the motion, the solver recalculates the impulse from the live velocities,
the original moment arms and the latest stored load. It can release part
or all of that load as the bodies separate. A fallback normal or a result
outside compact arithmetic still goes through full contact preparation.

For one 3D contact, the solver can reuse the prepared contact from the
warm start for the velocity calculation. If the cached impulse cannot be
applied, the solver clears it and rebuilds the contact. With several contacts
the solver warms all rows before solving any of them.

A 3D contact with representable levers can skip the tangent frame when
both combined friction coefficients and both cached tangent impulses are
zero. A material change can leave a previous impulse to unwind. In that
case the solver still constructs both axes, as it does for exact levers.

An impulse directed through both centers produces no torque. For example,
two circles meeting head-on along X can exchange momentum without turning.
Both pure solvers can skip angular calculations when the contact normal is
exactly a signed coordinate axis, both levers lie on that axis, neither
body spins and translation is unrestricted. The compact calculation requires
a zero bounce target and unit impulse scales. It still uses each body's
inverse mass and updates the load whenever the impulse changes.
Reuse the checked inverse mass sum for the division. If a separating
speed calls for a reduction outside the scalar range, the contact can
only release its cached load. A closing overflow needs the full solver.

When both inverse masses are one, the change requested by such a contact
is half the closing speed. Halve the signed relative speed before negating
it so the most negative fixed-point value is safe. Round once to nearest,
ties to even, then check the accumulated load and limit it to zero or more.
A separating pair can release a previous impulse.

The planar solver checks inverse yaw inertia directly. It samples
both velocities again for friction after applying the normal impulse.
A frictionless row still publishes its normal load and stores a zero
tangent impulse.

A tiny offset can produce a moment whose square rounds to zero. The solver
checks the lever components directly. Any failed check leaves the ordinary
dimensional solver and its exact fallback available.

Each spatial velocity change applies the speed limits immediately.
An impulse that leaves no angular change after axis locks preserves the
body's existing spin. The linear change still takes effect before the
next contact samples the body.
Drag, replay and checkpoints derive the moving direction from the rounded
velocity. When motion stops, the body retains the direction of the last
moving velocity until the next movement or a sleep reset.

Each pure 2D or 3D island processes contacts before joints in each
sweep. Collider
keys order rows within each group and joint IDs break ties. A late
contact can no longer be the last operation on an otherwise isolated
locked joint. Coupled islands still converge over a finite iteration
budget. A later joint can affect an earlier constraint. Mixed contacts
run separately afterward and can also change constrained velocities.

Planar linear rows use directional mobility in the effective mass.
They apply inverse mass to the impulse and project the velocity change
onto free axes once. Torque uses the full impulse. Slider directions
rotate with frame A, so both lever arms extend to the world anchor of B.
This keeps a co-rotating extended slider at rest in its own frame.

Joint structural rows target 40% of their positional or angular error per
fixed step. Their bias has velocity units: correction fraction times error
divided by the step duration. Motor drive gains already target velocity and
are independent of this conversion.

For 3D joints, the island shares a linear repair rate of
`min(1 / DeltaTime, MaxSpeed / totalCorrectableAnchorDistance)`. The distance
sum excludes components with zero effective response, including frozen axes
that cannot move through either translation or anchor rotation. This limits
the total requested repair to 40% of `MaxSpeed`, retaining correction headroom
for a connected chain. Large, stretched islands therefore repair more slowly
than small errors; the rate depends on the connected topology. Angular rows
keep the fixed-step rate. If contact position correction makes a subsequent
joint bias unrepresentable, that joint rejects its rows before applying warm
impulses. An overflowing error on a zero-response frozen row contributes no
bias, preserving the joint's feasible rows. Unrepresentable anchors reject
only that joint, without suppressing a valid neighbor's repair.

For both 2D and 3D joints, the solver checks each endpoint's projected linear
and angular velocities against the [body speed limit](HOST_INTEGRATION.md#dynamic-body-speed-limits).
It reduces the common impulse scalar as needed and checks both endpoints before
publishing either. The joint caches the impulse actually applied, including
when the limit reduces a warm start. The body's low-speed cutoff and the
motor's per-row, per-iteration impulse bounds still apply.

### Joint motors and stops

For each driven component the requested relative velocity is
`strength × (target − current) / (1 + damping)`. Strength is in inverse
seconds and damping is dimensionless. The solver accounts for current
velocity once. Even at the target, an enabled drive resists relative
motion. A free, isolated scalar row with sufficient impulse stops in
one sweep. The cap bounds the signed impulse per driven row in each
iteration, including its warm start. Multiple axes and additional
iterations can apply more total impulse.

Drives run before their angular locks and stops. A stop resists outward
motion but allows faster inward recovery. Equal endpoints constrain
velocity in both directions. Active row count measures constraints
present, even if a row needs zero impulse. A converged last iteration
can report zero incremental work after a significant initial impulse.

## Position Correction Limits

Pure 3D, pure 2D and mixed correction preserve the existing correction fraction,
mass weighting and ordinary rounding. If the common inverse-mass scale, sum or
rounded multiplication cannot fit, response computes the representable per-body
weighted distance with an exact ratio before applying the normal. Large or small
masses do not justify truncating otherwise valid movement.

With a partial translation lock or an oblique slab contact, the solver
uses the part of the unit normal that each body can follow. Let `aᵢ`
be that vector, `wᵢ` the body's inverse mass and `d` the requested
fraction of depth above slop. For a planar body, world Y is always
blocked. The shared denominator is

```text
D = max(w₁ |a₁|² + w₂ |a₂|², w₁ |a₁|, w₂ |a₂|)
```

The first body moves by `−d w₁ a₁ / D` and the second by `+d w₂ a₂ / D`.
If neither can move along the normal, both stay put. The sum gives the
requested normal separation when possible. The two individual terms
limit each body's travel to `d` before final rounding. This keeps a
nearly locked contact from producing a large sideways jump. Any residual
overlap can be addressed on subsequent steps. Position repair alone
does not add velocity.

Each correction projects frozen axes and checks both final positions before
publishing either participant. An unrepresentable position raises
`OverflowException`; it is not a physical wall or a partial correction. Earlier
constraints may already have been solved. Hosts must stop and restore a failed
step rather than continue from its partially advanced state. See
[representable body positions](HOST_INTEGRATION.md#representable-body-positions).

## 3D Response

Non-trigger 3D response:

1. captures incoming motion and COM-relative lever frames before any island warm
   start or joint solve.
2. derives linear and angular mobility independently from mass, inertia, role
   and frozen axes.
3. corrects position once per identical admitted normal direction, using its
   deepest depth above `PenetrationSlop` and the existing correction fraction.
   Other directions do not dilute correction; separate lever samples remain
   independent velocity constraints. This translation policy is not an exact
   multi-contact depenetration solve.
4. applies compatible grouped warm starts in canonical order.
5. solves and immediately applies each accumulated normal delta against current
   linear/angular point velocity, clamping accumulated normal impulse at zero.
6. fixes restitution to incoming motion before warm starts, so later iterations
   refine the same target instead of retracting bounce.
7. resolves per-contact materials and solves the two-axis Coulomb disk against
   that row's actual accumulated normal load.
8. stores each row's normal/tangent impulses independently. A failed velocity
   representability preflight clears only that row's cache; other rows continue.

### Contact Normals and Multi-Point Loads

Admitted nonzero normals are authoritative. Collider-center direction is a
fallback only for a genuinely zero legacy normal. Contained sphere contacts with
finite cones/cylinders retain the solid's outward escape normal and sphere's
inward support. Exact kernels preserve frozen lever frames and incoming motion
through completed impulse/body-delta rounding.

Sequential multipoint response has a finite-iteration residual. More
`DiscreteSolverIterations` improve convergence at additional cost, including for
symmetric face contacts. Choose the budget using representative quality and
frame-time measurements.

A joint-free cuboid island with a fixed support and two freely moving cuboids
can seed both interfaces together when the supported body carries a heavier
cuboid. The bounded solve uses up to eight normal
rows and keeps compatible cached friction in an unchanged tangent basis.
It prepares both bodies before applying impulses, then uses the configured
row sweeps to refine the normal and friction response. If each interface
shares one normal direction, the deepest depth on each interface can also
drive one coupled translation correction. The ordinary sequential path
handles restitution, constrained motion, larger islands, and cases where the
coupled state cannot be prepared within the numeric limits.

### Torque Arms and Friction Precision

Dynamic response measures torque arms from the mass center in each
dimension. Kinematic contact velocity uses the arm from the host origin,
which follows the commanded pose even with a mass override.
Collider centers remain collision-geometry references for narrow phase, culling,
and normal fallback; they are not implicit body COM.

Ordinary-domain 3D friction stays on a checked compact path. If point velocity,
effective mass, cache accumulation, disk clamping, or final velocity
materialization cannot be proven representable there, response falls through
once to the exact two-axis Coulomb-disk kernel. The exact path keeps both
tangent accumulators in exact rational/radical form through static retention,
dynamic radial projection, and cache removal, then rounds only the final body
deltas and representable cache projections. Friction application is atomic
across both bodies; a true final friction overflow does not undo the normal
response that was already applied earlier in the solver phase.

## 2D Response

2D response uses 2D-specific solver data:

- `ResponseBody2D`
- `SolverContact2D`
- `SolverContactBuffer2D`
- `SolidBody2D.EffectiveInverseMass`
- `SolidBody2D.EffectiveInverseMomentOfInertia`
- `SolidBody2D.WorldCenterOfMass`

Translation-frozen dynamic bodies contribute zero constrained inverse mass but
retain scalar angular inertia when yaw remains free. Yaw-frozen bodies retain
their available linear response. Static, kinematic, inactive, and
non-positive-mass states contribute neither applicable solver value while raw
mass and scalar moment stay inspectable. 2D contact response applies planar
linear velocity deltas and scalar angular velocity deltas from COM-relative
normal and tangent friction impulses.

### Incoming motion and face loads

Before a discrete island applies a warm start, support impulse, correction
or joint impulse, each planar pair saves both motion anchors and both
linear and yaw velocities. An isolated pair takes the same snapshot.
For an incoming relative normal speed `v` below the negative bounce
threshold the target separating speed is `-restitution * v`. At equality
and above, the target is zero. Later sweeps use live velocity to measure
the remaining error against that same target. A cached impulse that
would exceed the speed limit is discarded before solving its row.

For a single planar sample, refinement builds the row directly from
the incoming moment arms and the latest cached impulses. It still
checks the normal against the current centers when the pair supplies
its own geometry. A position correction can reverse that direction.

At exactly zero normal speed, the exact solver can retain the load for friction
without computing effective mass if there is no saved impact or restitution is
zero. A speed that rounds to zero can still require an impulse. A saved impact
with positive restitution can also require a bounce after the live speed reaches
zero.

Two samples with the same normal in one group share a normal solve.
The two rows include translation along free axes and torque about each
mass center. The solver removes the previous normal contributions from
the current speeds and tests whether neither, one or both ends should
carry load. Each load must be nonnegative. A loaded end must reach its
target and an unloaded end may separate faster. Both velocity changes
are checked together before either is applied. Different normals use
sequential rows, as do faces whose arms, system, loads or resulting
motion cannot be resolved reliably in fixed point. Translation locks
that partially project a contact axis use exact arithmetic. A speed
limit applies to the combined face response. A clipped load cannot
warm the next solve.

The deepest sample along each equal normal owns the pair's translation
beyond penetration slop. Each sample keeps its own torque arm, material
and scalar friction limit. Friction and other constraints can redistribute
load on later sweeps, up to `DiscreteSolverIterations`. An isolated face
can finish as soon as its tangential impulses stop changing. This finite
iteration budget does not guarantee simultaneous separation of every
constraint in a stack or a sliding compound.

### Scalar friction

Ordinary 2D friction uses the compact scalar tangent solve only while point
velocity, effective mass, friction limits, cache accumulation/removal, and final
body deltas remain representable without losing nonzero terms. Failed proofs
route once to the exact Coulomb-line owner, which keeps the cached tangent
impulse and solved delta exact until final round-to-even materialization.
Static-limit classification uses the signed interval directly, so
`Fixed64.MinValue` is not mistaken for a smaller saturated magnitude.

## Mixed Response

Mixed contacts are solved inside `GravitasMixedCollisionService` after both
dimension-local services have integrated bodies and refreshed their colliders.

Mixed response applies:

- X/Z penetration correction to movable 2D participants.
- planar normal impulse and friction impulse to 2D linear velocity.
- scalar yaw angular velocity deltas from planar COM-relative impulse arms.
- vertical Y correction/impulse only to the 3D participant.

The 2D body is treated as having infinite constrained mass along world Y.
`PhysicsRuntimeMode.Both` never creates mixed contacts.

A vertical normal supplies load for friction. A dynamic slab can
receive an X/Z impulse and an off-center yaw impulse even though
the normal itself has no planar component. Translation and rotation
locks project the response onto the remaining free axes. Static
surfaces stay fixed. Kinematic surfaces supply their authored point
velocity, including spin, and the host maintains their motion.

For example, lock both rotations and give a unit-mass rider horizontal
speed 2 over a stationary unit-mass slab. With enough normal load and
static friction to prevent slip, both leave at speed 1. With a sliding
limit of ¾ impulse units, the rider leaves at 1¼ and the slab at ¾.
A fixed support can absorb momentum through its constraint.

The solver uses the original impact arms for both normal and friction
response, including when penetration correction moves the bodies.
A single contact can use compact arithmetic for a representable
one-axis cap impulse. Diagonal cap slip uses the two-axis Coulomb disk
because a lock or yaw lever can give X and Z different effective masses.
The disk also handles compact arithmetic failures and accumulated rows.
Contact friction is bounded by the combined coefficients and normal
load. A purely vertical normal never creates vertical planar motion.

Multiple riders sharing a mobile, frictional slab can solve together.
A quiet vertical contact alone leaves sleep independent. Transferring
planar velocity or yaw wakes the slab, connects sleep for this step
and can activate retained side contacts during subsequent sweeps.
Mixed impulse accumulation ends with the step.

## Materials

`PhysicsMaterial` is collider surface data. `LSCollider`, `LSCollider2D`,
authored shape definitions, and compound parts can carry a material. Compound
parts without an explicit material inherit the owning compound collider material
when private part colliders are materialized.

Response rules:

- restitution is clamped to `[0, 1]`.
- default restitution combine policy is `Minimum`.
- materials can choose `Minimum`, `Maximum`, `Average`, `Multiply`, or
  `GeometricMean`.
- differing policies resolve deterministically in ascending precedence:
  `Average < Minimum < GeometricMean < Multiply < Maximum`.
- closing speeds at or below `PhysicsSettings.RestitutionVelocityThreshold` use
  zero restitution.
- static and dynamic friction are non-negative Coulomb coefficients.
- dynamic friction must not exceed static friction.
- values above one are allowed for intentional high-friction surfaces.

Friction impulses oppose tangential contact motion and are clamped by normal
impulse and resolved material coefficients. Static friction can stick within the
static bound; sliding clamps to the dynamic bound.

## Joint Metrics

3D joint rows write `JointSolveMetrics3D` to the owning `Joint3D`. 2D joint rows
write `JointSolveMetrics2D` to the owning `Joint2D`.

Metrics include prepared row count, pre-solve anchor error, limit error, motor
error, cached impulse magnitude, incremental impulse magnitude, motor impulse,
and clamped row count. These are deterministic diagnostic/stress signals, not
separate tuning knobs.

## Sleep And Wake

`SolidBody` and `SolidBody2D` own deterministic sleep state. A dynamic
non-kinematic body can sleep after linear and angular speed remain at or below
explicit thresholds for `SleepFrameThreshold` fixed frames.

### How an Island Goes to Sleep

At the end of a managed late physics step, automatic sleep waits for every
movable body in a connected component to meet its own quiet threshold or
already be asleep. A member with sleep disabled keeps the component awake.
Forces and torques queued for the next integration also keep it awake.
Solid contacts and enabled joints connect movable bodies. Bodies can settle
independently on a shared static floor. In Mixed mode the decision follows
all response phases and includes mixed contacts that couple planar motion.
Explicit `Sleep()` and `Wake()` operate on the requested body immediately.

Sleeping clears accumulated force, velocity, torque, acceleration, and pending
position-correction state, but does not remove the collider from GridForge
partitions.

### What Wakes a Body?

Deterministic wake stimuli include:

- explicit host wake through `Wake()`.
- non-zero force.
- non-zero linear impulse.
- non-zero angular impulse or torque.
- collision with an awake body.
- kinematic host motion.
- host transform teleport.
- collider shape mutation.
- loss of an established solid contact, or a change to its counterpart's
  committed shape, explicit pose, material, or solid/trigger classification.

Waking refreshes the collider's awake membership across current partitions.
Discrete response expands wake across connected dynamic contacts in
deterministic body-ID order.

Contact dependency changes invalidate cached automatic grounding before motion
resumes. Manual grounding stays host-owned. Equal assignments, trigger-only
separations and accepted solver corrections preserve unchanged sleeping
contacts. A mixed contact affects 2D wake only when its old or replacement rows
couple to planar motion.

Query-derived automatic support uses the same wake outcome without requiring a
contact pair. A changed collider lifetime, committed geometry, filter, or probe
mode, radius, origin or reach revalidates the accepted point and normal. Losing
or changing that result wakes the sleeper; an identical result retains sleep.
Support caches are derived runtime state and are reconstructed after loading.
Grounding callbacks may take manual ownership or replace a body; the old refresh
must not overwrite that state or continue preparing the old lifetime's motion.

## Notifications

### Retaining Contact Pairs

In pure 2D and 3D, a collider allocates its local pair storage on first contact.
It can own six pairs and hold the IDs of six other owners in the same buffer.
A role reversal can reuse that space. Each direction grows independently when
it needs a larger table. Clearing the contacts retains that capacity for reuse.

Services visit owned pairs first, then resolve the other owners by collider ID.
The compact buffer preserves each table’s traversal order so growth and reuse
keep the same sequence of separation callbacks as the full tables.

Spatial registration reserves a return-stack baseline proportional to collider
count, matching planar registration. Dense pair graphs and first visits to new
partition roles can still require additional storage.

Collision pairs are queued into the physics service active-pair queue the first
time they update. During late simulation, active pair maintenance:

- deactivates pairs that have not collided for the inactive-frame threshold.
- validates retained live contacts when either collider's published geometry
  changes, including pairs skipped by partition distribution.
- emits ongoing contact notifications when a pair is active and not culled.
- delivers pending separation without waiting for a collision-check cull
  countdown.
- keeps active pairs queued for later maintenance.

Unchanged sleeping contacts retain their manifold and warm-start cache. Changed
geometry must still overlap in bounds and pass narrow phase before an old
contact is retained; invalid contacts retire and emit their admitted exits in
the same maintenance pass. This prevents both false exits during rest and stale
contact notifications after a support moves or changes shape. This validation
does not run response a second time. Ordinary noncontact candidates retain their
inactive reuse lifetime.

Pure 2D and mixed pair cleanup uses the context's late-step token for contact
freshness. `LastFrame` continues to describe the public frame clock; repeated
`LateSimulate()` calls without `Simulate()` still perform separation cleanup.

### Which Callbacks Fire?

`LSCollider.NotifyContact(...)` and `LSCollider2D.NotifyContact(...)` emit:

- `OnTriggerEnter`, `OnTriggerStay`, and `OnTriggerExit` when exactly one
  collider is a trigger volume and the non-trigger collider is body-owned.
  Both colliders are eligible to receive the callback. During enter or stay,
  the first callback can deactivate a participant or cause separation, which
  skips the second active-contact notification.
- `OnContactEnter`, `OnContact`, and `OnContactExit` for body contacts.

Contact callbacks receive the other `SolidBody` or `SolidBody2D`. A bodyless
floor can receive these callbacks for a dynamic visitor; the visitor receives no
body-contact callback for the floor because the floor has no body.

Mixed pairs follow the same rule with `OnMixedTriggerEnter`,
`OnMixedTriggerStay`, and `OnMixedTriggerExit`. Trigger pairs never emit contact
callbacks and do not participate in physical response.

## Diagnostics

When diagnostics are enabled, response emits events in deterministic processing
order:

1. `Contact`
2. `ResponseImpulse` for fresh normal-solve deltas
3. body velocity-delta events produced by warm-start, normal, and friction
   response

Diagnostics are observational only. They do not change pair ordering, contact
data, response behavior, or replay state.

## Source Map

- [3D contact data](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Contacts/3D)
- [2D contact data](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Contacts/2D)
- [Mixed contacts](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Contacts/Mixed)
- [3D response](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Response/3D)
- [2D response](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Response/2D)
- [Mixed response](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Response/Mixed)
- [Materials](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Materials)
- [3D constraints](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Constraints/3D)
- [2D constraints](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Constraints/2D)
- [Sphere and floor tests](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/CollisionHandling/BodylessStaticResponseTests.cs)
- [Trigger tests](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/Colliders/ColliderTriggerTests.cs)
