# Continuous Collision Detection

Continuous collision detection (CCD) checks a body's path through a fixed step
to catch contacts that discrete collision can miss between poses. Enable it on
a fast body with `ContinuousCollisionMode.Continuous`.

## Quick Read

A sphere of radius 0.5 starts at `x = -2` and would move to `x = +2` in one
step. A stationary wall 0.1 units thick is centered at `x = 0`. At either
end of the step, the sphere is clear of the wall. With discrete collision, it
passes through.

With CCD, Gravitas **sweeps** the sphere along the intended path. The first
contact occurs when the sphere's leading edge reaches the wall's near face,
at a center position of about `x = -0.55`. The **time of impact (TOI)** is when
that contact happens within the step. In this example, the collision stops
the sphere's motion along X.

```mermaid
flowchart TB
    accTitle: One step with a fast sphere and a thin wall
    accDescr: Both modes start at x equals minus 2. Discrete reaches x equals plus 2 past the wall. Continuous sweeps the path and stops at contact near x equals minus 0.55.
    Start["Sphere starts at x = -2"]
    Start -->|"Discrete"| End["Ends at x = +2<br/>Past the wall"]
    Start -->|"Continuous"| Contact["Stops near x = -0.55<br/>At the wall"]
```

To enable this behavior for an existing 3D body, set its mode before stepping
the world. The 2D body exposes the same property.

```csharp
body.ContinuousCollisionMode =
    ContinuousCollisionMode.Continuous;
```

See [how mode inheritance works](#public-control-surface), [which path handles
each target](#ccd-paths), and [which counters to inspect](#diagnostics-and-replay).
The [source map](#source-map) links to the sphere-and-wall regression tests.

## Public Control Surface

Set `ContinuousCollisionMode` on a `SolidBody` or `SolidBody2D` to choose
the mode for that body. Set `PhysicsSettings.DefaultContinuousCollisionMode`
to choose the fallback for a context.

| Mode | Behavior |
| --- | --- |
| `Discrete` | Advances using discrete collision without a CCD sweep. |
| `Continuous` | Enables CCD for eligible motion. |
| `Auto` | Applies a motion threshold. For translation, the intended displacement must exceed the body's proxy radius, measured from the authored origin to enclose the collider. |
| `Inherit` | Uses the top parent body's explicit mode if present, then the context default. A context default of `Inherit` resolves to `Discrete`. |

Body and settings assignments and settings or replay population reject
undefined enum values with `ArgumentOutOfRangeException` before publishing them.

## CCD Paths

The sphere in the example takes the stationary 3D path. For a moving target,
Gravitas uses the prepared motion of both bodies to find when they meet.
The tables show how the target's mobility and dimension select the sweep.
A *reducer* is the geometry routine that tests a sweep for a hit.

### `SolidBody`

| Path                    | Target set                                                           | Reducer policy                                                                                                                                |
| ----------------------- | -------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------- |
| Stationary 3D           | bodyless, static-role, and stationary kinematic 3D colliders         | Source collider proxy sphere, then shape-exact validation where supported.                                                                    |
| Moving 3D               | dynamic and moving kinematic 3D bodies                               | Prepared pair trajectories, exact validation for supported source families, conservative proxy behavior where no exact source reducer exists. |
| Mixed stationary 2D     | bodyless, static-role, and stationary kinematic 2D slabs             | Same reducer policy as public `QueryMixed.SweepSphereAgainst2D`.                                                                              |
| Mixed moving 2D         | dynamic and moving kinematic 2D bodies                               | Prepared pair trajectories, conservative mixed proxy candidate, then bounded handoff.                                                         |
| Kinematic active source | static-style blockers and dynamic 3D/2D targets before first blocker | Frame-start pose to host target pose, using the underlying dimension-local or mixed reducer.                                                  |

### `SolidBody2D`

| Path                    | Target set                                                           | Reducer policy                                                                                                                  |
| ----------------------- | -------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------- |
| Stationary 2D           | bodyless, static-role, and stationary kinematic 2D colliders         | Source circle sweep, refined by mover shape where needed.                                                                       |
| Moving 2D               | dynamic and moving kinematic 2D bodies                               | Prepared pair trajectories, then exact mover-shape validation for circle, capsule, AABB, convex polygon, and compound families. |
| Mixed stationary 3D     | bodyless, static-role, and stationary kinematic 3D colliders         | Same reducer policy as public `QueryMixed.SweepCircleAgainst3D`.                                                                |
| Mixed moving 3D         | dynamic and moving kinematic 3D bodies                               | Prepared pair trajectories, conservative mixed proxy candidate, then bounded handoff.                                           |
| Kinematic active source | static-style blockers and dynamic 2D/3D targets before first blocker | Frame-start pose to host target pose, using the underlying dimension-local or mixed reducer.                                    |

## Stationary And Kinematic Targets

### Which Targets Can Block a Sweep?

Static-style CCD targets include bodyless colliders, explicit static bodies, and
stationary kinematic bodies. Freeze axes do not change a body's CCD role.
Translational source admission follows `CanTranslate`; rotational source and
target admission follows independent `CanRotate`, so a position-frozen dynamic
body can still sweep changing rotational bounds. Fully locked dynamic bodies
remain indexed for deterministic counterpart access but do not start CCD work.

Moving kinematic targets are captured in the same frame-prepared candidate index
and piecewise trajectory model as moving dynamic targets, so their sampled pose
does not depend on body registration or service order. Public sweep queries can
report dynamic, kinematic, static, and bodyless targets according to normal
query filters. Final CCD target admission uses the owning collision service's
physical-pair gate, including collider lifecycle, authored filters, hierarchy
rules, and linked-joint collision suppression.

For a centered planar circle, the initial sweep already supplies the physical
hit against a static or bodyless target when the sweep radius matches the
current scaled radius. CCD reuses that hit for admission. Offset circles,
mismatched radii and stationary kinematic targets still require shape
refinement. Both paths check closing motion. A declared surface can
replace the contact normal and anchor while preserving the sweep distance.

### Starting Inside a Solid

3D sphere sweeps against solid cylinders and cones retain the target's outward
surface normal even when the source center is contained. Starting overlaps have
zero sweep distance, and the selected surface anchor is retained independently
of world-point representability. Direct primitives and compound parts follow the
same rule. Queries report the geometric hit for either travel direction; CCD
uses its normal to permit escape and block motion deeper into the solid.

### When the Host Moves a Kinematic Body

For kinematic active-source CCD, hosts write deterministic target transforms
before `context.LateSimulate()`. Gravitas captures the frame-start pose, reads
the host transform as the requested target pose, sweeps between those poses, and
clips the first static-style blocker. Dynamic targets crossed before the first
blocker are woken and position-corrected through service-owned handoff queues.
At a shape-exact contact already present at frame start, the target's outward
surface normal decides whether motion is closing. Tangential or separating
motion continues without publishing a false blocker or dynamic handoff. Discrete
contact response samples the same prepared kinematic end velocity, so authored
same-frame linear and angular motion contributes consistently even when the
kinematic body was processed earlier in service order.

## Dynamic Candidate Ordering

### Prepare Geometry and Trajectories

Before frame preparation, body-owned colliders publish pending geometry through
the normal shape transaction. Candidate bounds, inertia and mixed slab thickness
therefore use the same committed geometry as subsequent motion samples. The
shape proxy encloses the collider about its authored origin, including
rounded attachments and compound leaves. A rotating mass offset can move
that origin off the straight path between its endpoints. The candidate
volume accounts for this motion separately from the geometry admission
budget.

Moving-pair CCD starts with immutable candidate indices for the frame. When
a handoff or deflection changes a body's path, a bounded dirty index replaces
the original entry for subsequent searches. For example, a sphere sliding off
a wall can meet another mover outside its original lane. The updated bounds
cover both the approach and the redirected path. This applies to native and
Mixed searches. Updating an entry consumes no continuation budget.

For predictable command ordering, apply host inputs before `Simulate`. If a
sphere's `OnMoved` callback gives another registered body an immediate impulse,
later CCD searches need that body's new path even when nothing has hit it yet.
For example, a stationary circle can start crossing the lane of a fast sphere
that has yet to step. In Mixed mode the sphere can now hit the circle. In
`Both` the two simulations stay separate.

When the outer movement callback returns successfully, Gravitas updates the
edited bodies before the next search. This covers immediate linear and angular
impulses, explicit body pose changes, resets, sleep and axis constraints.
Use body APIs for these edits. A kinematic body's host transform still supplies
its destination. A receiver hit halfway through a step can use only the
remaining half, even if it stopped at impact. An edit cannot replay a completed
path or grant another step. Queue force and torque inputs before preparation
to include them in that step's integration.

Automatic ground checks can also fire `OnGrounded` while Gravitas prepares
motion. If a probe loses support and its callback pushes a circle into the
sphere's lane, the next CCD search sees the crossing in either registration
order. A body still waiting for preparation picks up the edit on its turn.
Gravitas refreshes already prepared paths when preparation finishes.

The same rule applies when support is rechecked before a body moves or a
3D body lands after moving. A reset preserves the path a body has already
traveled. Grounding events after collision processing cannot change earlier
search results.

An exact first stop on a straight cast can keep the original bounds when
the indexed path is still current, the stop is inside those bounds and the
body has no spin or pivot offset. Rebuilding the path after a pose reset
disqualifies it from reuse, even within the same frame. Later movers sample
the clipped trajectory. The extra space in the index cannot extend motion.

Each body exposes a piecewise position, rotation and velocity history.
Translational moving-pair reducers traverse only the
target segments that overlap the source's remaining interval, clip the source
sweep to each segment, and map segment-local hits back to the source's global
time of impact.

The planar service captures each swept bound in body preparation order. A second
admission of the same dynamic slot replaces its path. The first planar lookup
sorts these paths by minimum X, minimum Z, maximum X, maximum Z and dynamic ID.
When all paths fit in one group, the service checks them directly. Otherwise
it builds a hierarchy over consecutive groups in that order. A query can skip
a whole range when its combined bounds miss. Matching groups still require
individual path checks because they can span empty space. Within a group,
the scan can stop when the next minimum X exceeds the query maximum X.
Touching endpoints still count. The traversal yields candidates in sorted
order. Same-frame changes stay in a separate mutable tree with one path per
leaf.

For a planar source, checking for rotating targets and sweeping against moving
targets can cover exactly the same region. When all four bounds match, the
service can reuse its last spatial lookup. It checks registration, activity,
motion and pair eligibility again. Unchanged entries retain their order,
followed by the current entries for bodies with updated paths. Frame
preparation, index edits and mixed queries that share the buffers discard the
lookup. Removing an inactive entry also discards it so that a reactivated
collider can return on the next sweep.

The 3D service also shares a frame-start lookup between successive spatial
or mixed searches when all six bounds match exactly. Each request checks
lifetimes again and searches the changed paths. Removing a frame-start ID
or appending a changed path makes the combined list ineligible for reuse.
Rebuilding the frame index also discards the lookup. Rotation and translation
still evaluate their own collision rules.

Handoff boundaries are right-continuous: when a target reverses exactly at a
shared boundary, the successor segment owns that instant. Because canonical
segments are chronological and non-overlapping, the first admitted non-boundary
hit is the global earliest hit. This contract is shared by dynamic and kinematic
2D, 3D, and mixed CCD.

### Compare Hits Across Trajectories

Relative circle and sphere reducers keep motion as an endpoint-free direction
plus physical distance. They compare the exact hit distance with the active
overlap boundary, reconstruct both bodies from their authored trajectory
segments, and only then materialize normalized time for arbitration. This avoids
constructing an unrepresentable relative endpoint or collapsing distinct spatial
contacts during early Q32.32 time conversion.

For a moving pair that requires an exact shape sweep, the enclosing circle
or sphere only answers whether the relative path can reach the other proxy.
Gravitas checks the closest point on the closed displacement segment against
the sum of the proxy radii. Wide fixed-point comparisons include tangency
without constructing the relative endpoint. The shape sweep supplies the
actual hit distance and normal. Circle pairs, sphere pairs and conservative
3D fallback contacts still use the full distance interval.

A planar circle can move one unit to the right while a box moves three
units to the left. The sweep must cover four units even when adding four
to the circle's starting X would exceed `Fixed64.MaxValue`. Planar circle
sweeps keep the full relative displacement and its length in either order.
Only the bounds check may clip the path to the coordinate range. For
circle and capsule parts, the interval solver shifts the affected axes
into range and maps the contact back to the target. Each body's real
path and the relative displacement and distance must still fit. Public
endpoint queries keep their usual range checks.

For a moving 3D sphere and cuboid, suppose the sphere travels one unit
right while the cuboid moves three left and three up. A gap of one unit
closes in a quarter step if the sphere reaches the face within its edges.
Clipping the relative path from `(4, -3, 0)` to `(3.5, -3, 0)` would
change both the approach direction and the impact time.

In either sweep order, Gravitas translates the sphere path and the other
shape together on axes where the relative endpoint would overflow.
The temporary geometry sample leaves body poses and collider versions
unchanged. Contact offsets use the sampled body origin so an off-center
collider keeps its placement as the body moves. If the relative sphere
path exceeds a mesh's local coordinate range, the triangle test uses
the world segment and mesh geometry frame directly. Public endpoint
sweeps still require both endpoints to fit the mesh frame.

Mixed moving-pair admission encloses an embedded 2D shape with the ceiling-safe
Euclidean combination of its planar pivot radius and slab half-thickness. That
radial interval is geometry-only: exact reducers or sampled contact normals own
closing-direction admission and candidate-speed ranking. A conservative proxy
therefore cannot reject a real slab-closing contact merely because the proxy
normal is separating, and it cannot promote an enclosing-proxy-only hit after an
exact reducer certifies a miss.

Candidate results use time of impact and stable collider identity or
dimension-tagged mixed keys. Cross-dimensional arbitration puts 2D first on an
exact-time tie. The ordering is deterministic across repeated runs.

### Continue After an Impact

When a shot changes a receiver's motion partway through a fixed step, the
receiver can spend the remaining time following its new trajectory. A receiver
still waiting for its turn continues inline. If it already stepped, the
physics service queues the continuation. Registration and reuse can change
which path a receiver takes.

`ContinuousCollisionMaxToiIterations` defaults to four. It bounds each
body's time-of-impact iterations and separately limits how many queued
continuations the service can consume in a step. An inline continuation
uses no queue slot. [Mixed mode](#mixed-ccd) shares the queue allowance.
The context reads the limit at the start of `Simulate`, or at the start
of `LateSimulate` if called alone. Changes between those phases or inside
callbacks take effect on the next step.

Each body carries its impact count through every continuation in the
same fixed step. A return with time and motion left after the body
has spent its allowance sets `LastContinuousCollisionToiIterationLimitReached`.
The receiver keeps the impact pose and new velocity. It spends no further
time moving in this step, even if the queue still has room. Its next
motion step starts with a fresh allowance. When a mixed receiver resumes
after a pause, it can collide with the source again. The temporary exclusion
of the source expires with the step that created the handoff.

Kinematic sweeps round elapsed time once. The receiver pose and response
use that instant, and subtracting it from the step duration gives the time
left for travel. A small impulse can move a receiver even when the motion
is too short to warrant another sweep. A hit halfway through the step
allows half a step of travel in either processing order. With at most
`Fixed64.Epsilon` seconds left, the receiver stays at the impact pose.
It carries its new velocity into the next step, even if its own turn is
still ahead.

This stop rule also covers rotating bodies. Later sweeps sample a fixed
pose through the end of the step. An impact exactly at the endpoint can
change momentum even if every trajectory slot is occupied, since it
requires no additional segment. An earlier impact still needs room for
the revised path.

A body stopped by the limit holds its impact position and orientation,
including a spinning sphere or circle and a body with a tiny sideways
slide. A later hit can still apply recoil.
Collision searches see a stationary body. The response uses the linear
and angular velocities retained at the hit time. An unchanged pose reuses
the stationary segment even when trajectory storage is full.

Sources can arrive out of time order. A stopped receiver keeps a separate
history of velocity changes for the step. Hits at the same elapsed time
see earlier responses in processing order. A hit at an earlier time
replaces subsequent receiver states, just as a revision to a moving path
does. This does not rerun sources that have already stepped.

A source processed later can also hit a 3D receiver earlier on its path,
changing a stop the host already observed. A consumed continuation reports
its final pose during queue processing. After native and mixed continuations
finish, receivers with outstanding corrections report them through
`OnMoved` in body slot order before discrete collision processing. This
includes a rewind that cancels all motion or runs out of queue allowance.
The correction preserves position and rotation changes already buffered
for presentation and uses no additional continuation slot.

Automatic grounding refreshes support at the corrected pose before the
movement report, even on a return to the frame start. The probe uses the
pre-motion reach unless the host has since changed grounding. A terminal
correction keeps the impact height. The refresh preserves `WasGrounded`
and respects manual grounding. Retiring the receiver in `OnGrounded`
cancels the movement report for that registration.

For example, suppose five independent shots each leave a moving receiver
with time remaining. If four receivers already stepped and one continues
inline, all five can finish at the default limit. If all five already
stepped, the first four queued continuations can finish. The fifth retains
its impact pose and recoil velocity. The service discards its remaining
time. The next step starts from that pose without making up the lost travel.

Only one unread entry can belong to a body at a time. Dequeue releases
that entry before consumption, so a later impact can queue the body again
in the same step. A newer handoff with no time or motion left cancels the
older pending continuation.

A stopped receiver keeps its impact pose. A receiver that consumes
the remaining time keeps its final pose. The planar collider records
when geometry changes ahead of grid membership. The next full refresh
indexes the accepted shape before discrete pair discovery, even if
the continuation budget ran out. Temporary sweep samples never require
their own grid publication.

## Mixed CCD

Mixed CCD uses explicit mixed query reducers only in `PhysicsRuntimeMode.Mixed`.
`PhysicsRuntimeMode.Both` advances 2D and 3D services side by side without
cross-dimensional CCD. Each service in `Both` can spend the full
`ContinuousCollisionMaxToiIterations` limit on its queued handoffs.
In `Mixed`, the context shares that budget across both queues, starting
with 3D. The per-body TOI limit still applies in either mode.

3D swept-sphere mixed CCD routes through `QueryMixed.SweepSphereAgainst2D`.
Circle slabs use the exact spherical dilation of their finite vertical cylinder,
including rounded cap rims. Capsule slabs use an exact union of their expanded
planar side and cap cores, four sphere-dilated straight rims, and two
sphere-dilated vertical endpoint cylinders. Both reducers retain full-domain
finite-axis arithmetic through the final distance and report `Exact`. AABB,
convex polygon, and supported compound slab hits use their exact finite-slab
reducers.

2D swept-circle mixed CCD routes through `QueryMixed.SweepCircleAgainst3D`.
Supported primitive, mesh, and compound target families use exact reducers for
the public mixed query contract. Rotated finite cones use the same
support-mapped convex advancement kernel as 3D swept source queries with a
query-owned circle-slab source.

For moving participants, a confirmed cap or rim contact has a nonzero
world Y normal component. The mixed handoff retains both contact anchors
and the world normal. It solves the vertical load and permitted tangential
response together before publishing motion. Either participant can
initiate the sweep. A driven slab can intercept a falling body even
when the normal projects to zero in X/Z. A driven spatial body can
push a mobile slab at a rim. On a flat cap those two participants have
no free normal direction, so there is no impulse to support friction.
Kinematic participants keep their authored motion.

Purely horizontal primitive translation retains its normal-only handoff.
Static blocker clamps and unresolved frontiers do not authorize friction
at an unconfirmed point.

`PhysicsMixedHit.ReducerKind` labels exact hits separately from conservative
proxy candidates used by dynamic CCD paths.

## Rotational CCD

### When a Turn Needs a Sweep

A sphere or planar circle can skip the geometric turn when its effective
center coincides with the motion pivot. This is the mass center for a
dynamic body and the authored origin for a kinematic body. Spin still
advances orientation. A centered primitive with an off-center mass override
can sweep an arc clear of the chord between its endpoints. An offset round
shape centered on its mass pivot can translate without an orbital sweep.
Mixed sphere and circle searches combine radial and cap clearance to the
finite slab when bounding separation during a turn.

Nearby rotating obstacles can require rotational sampling even when the source is centered or
stationary, including opposite-dimensional obstacles in Mixed mode.

Tiny rotations remain subject to fixed-point motion thresholds. An offset
dynamic mass pivot can make even an epsilon-sized rotation significant.
For a zero pivot or a host-driven turn, the ordinary angular threshold
still applies. Avoid relying on sub-threshold angles to sweep distant
parts of a collider.

For a centered round source already touching a supported convex primitive,
tangential or separating motion does not become a rotational blocker merely
because another nearby object is rotating. Closing motion is still tested.
Compounds and concave targets retain conservative handling: a non-closing
contact on one child is not proof that another child is clear.

For a non-compound source rotating solely around a cardinal supporting-plane
axis, CCD can also certify tangential or separating motion against a stationary
mesh or cuboid. Exact source support must start on or beyond the full target's
supporting plane, and the source's quaternion and angular components must
preserve that projection throughout the interval. Mesh targets include every
vertex; compound targets include every mesh/cuboid leaf. A floor contact cannot
hide another blocking part. General rotations, moving targets and curved target
leaves retain the conservative interval search when this proof is unavailable.

### Prove That an Interval Is Clear

Rotational CCD is bounded and deterministic across same-dimensional and mixed
pairs. When either participant has rotational motion, source translation, source
rotation, target translation, and target rotation compete in one normalized-time
arbiter. It traverses intervals earliest-first for each candidate and samples
both prepared poses at each midpoint. Shape-specific closest-feature separation,
with a conservative AABB fallback where no tighter proof exists, certifies an
interval only when its gap exceeds an outward-rounded bound on both
participants' linear and pivot-centered angular travel. The bound also scales
fixed-point pose uncertainty by pivot radius.

For two dynamic circles or two dynamic spheres, the first midpoint can
clear the entire segment without publishing temporary body poses. The
search samples both physical centers, including scaled shape offsets and
motion around the mass centers. The source center and its full-interval
motion bound apply to one candidate pass. Clipped remainders start a new
pass, and child intervals compute their own bounds. The uncertainty-adjusted
gap must strictly exceed the combined motion bound.
Pending geometry, unrepresentable samples and inconclusive gaps fall back
to ordinary pose sampling and contact detection.

Frame preparation computes the end pose of an off-center body even in
discrete mode. Movement can reuse that result while the starting pose,
mass pivot and projected travel still match. Spatial motion also checks
angular velocity and step duration. Planar motion compares the signed
turn before wrapping the angle. If a callback changes an input, movement
uses the current motion.

The original endpoint stays in the trajectory while queries sample
other fractions. A collision handoff or an orbit sample using a different
pivot or spatial step duration clears eligibility for movement reuse.
Only fresh preparation can restore it.

A prepared trajectory can reuse its last off-center position for another
query at the same frame fraction and pivot. Spatial sampling also requires
the same step duration. Replacing, shortening or clearing a trajectory
discards that position, even when a collision transfers motion within the
same frame. Every pair still checks current collider geometry. The sampled
position is derived scratch and does not enter checkpoints or replay hashes.

Skipping temporary rebuilds can change the shape versions included in
`AuthoritativeWithSolverCaches`. Compare those diagnostic hashes within
the same build. Authoritative replay excludes these counters.

When aggregate bounds overlap, compound pairs must prove separation for every
leaf pair. Concave meshes query their local triangle BVH with the other shape's
midpoint enclosure expanded by the combined motion bound. An empty query proves
separation; candidate triangles use exact finite box/triangle SAT. Cuboids and
embedded 2D shapes retain an oriented enclosure, so a long rotating shape does
not stop merely because its axis-aligned bounds cover an empty triangle corner.
Pure 2D compounds and both mixed source directions use the same leaf-pair rule.

These certificates preserve conceptual mesh-local geometry when absolute world
vertices are unavailable. Closed convex hull interiors, degenerate triangles,
unrepresentable enclosure widths and capsule local extents that would clip
before translation retain the unresolved result. An overlapping enclosure is not
a contact witness and may still require conservative bounded refinement.

Mixed mesh/slab interval probes reuse exact finite-triangle admission without
constructing contact rows. Standalone open or concave mesh/cone probes use the
same split: exact finite admission during refinement, then the ordinary complete
manifold at the accepted response pose. Declared mesh continuity and closed
convex containment keep their existing complete-contact path.

### Build Response at the Accepted Contact

A retained witness can lie after an earlier unresolved safe frontier. Complete
response rows are built when the witness time equals that frontier; both source
and moving target are resampled at the exact witness time before closing
selection. Later geometric witnesses remain upper bounds and cannot authorize
response at an earlier frontier. Mixed rotating kinematic sources against
targets without solver mobility clamp from exact geometry and time alone.
Dynamic response and translational fallback hit reporting retain complete rows.
Conservative pure-rotation restarts reuse body-owned candidate buffers while the
pivot and proxy bounds stay unchanged.

Any translation or response gathers fresh candidates; target validity, prepared
trajectories and earliest-hit ordering are checked again on every restart. In
both 2D and 3D, a live registry containing only the source collider needs no
same-dimensional candidate query. The gatherer clears retained results; the
separate mixed search still runs. Registering another collider resumes normal
collection immediately.

### Stop Safely When the Budget Runs Out

An unresolved interval is subdivided until a fixed depth or per-candidate work
budget. A witnessed earliest contact can apply the contact-point response and
bounded handoffs atomically. A later contact is not a response at an earlier
unresolved boundary. If bounded refinement cannot advance that boundary, an
admitted terminal clamp preserves dynamic momentum, retains a stationary
trajectory for the rest of the frame, and reports the CCD limit when frame time
remains. This also applies when no contact has been witnessed: uncertainty can
require a safe stop, but does not justify an impulse or discarded angular
motion.

Only the immediate prior pair is excluded from continuation, so a deterministic
`A -> B -> A` same-frame chain remains admissible. Candidate results are ordered
by normalized time, target dimension, and stable collider identity.

The iteration setting also bounds changes retained in each body's
trajectory. Updating the candidate index for another moving body does
not spend a queued continuation. If either participant lacks trajectory
capacity for an atomic pair update, Gravitas clamps before applying the
pair response and reports the CCD iteration limit. Linear-only handoffs
preserve unrelated angular acceleration, and angular-only handoffs
preserve unrelated linear acceleration.

When an impact consumes the last iteration, a dynamic source can retain
post-impact velocity for the next step while publishing a stationary
remainder for the current step. If no segment slot remains for another
cut, motion stops at the start of the last representable segment.
Subsequent sweeps use that same stopped pose.

### Choose Rotational Candidates

For a dynamic turn that can change occupied geometry, the broad phase
adds up to two mass-arm lengths to the origin-based shape radius. This
bounds the departure from the endpoint chord even for a full turn.
For a sphere or circle the interval search can use the distance between
the effective shape center and the motion pivot to bound angular travel.
Unsupported collision pairs are skipped explicitly. If the required pivot radius exceeds the scalar domain,
candidate admission scans the bounded context registry instead of issuing an
effectively unbounded GridForge query. Dynamic and kinematic moving targets use
their prepared piecewise trajectories; mixed candidates are admitted only in
`PhysicsRuntimeMode.Mixed`, never in `Both`.

For a 3D turn with negligible translation, Gravitas tests a search sphere
against static and stationary kinematic targets. Touching a solid or
starting entirely inside it qualifies the target for interval testing.
This includes individual compound parts and closed convex meshes. Open
and concave meshes contribute only their triangle surfaces.

The nearest surface supplies the hit direction and sorting distance.
That distance can exceed the search radius when a solid encloses the
sphere. The interval search still decides whether the rotating shape
makes contact or needs a conservative stop.

## Diagnostics And Replay

Check these counters after `LateSimulate()` to see how much CCD work the step
did and whether it reached a limit.

- On `SolidBody` and `SolidBody2D`
  - `LastContinuousCollisionToiIterationCount`
  - `LastContinuousCollisionToiIterationLimitReached`
- On `GravitasPhysicsService` and `GravitasPhysics2DService`
  - `LastContinuousCollisionIslandCount`
  - `LastContinuousCollisionIslandIterationCount`
  - `LastContinuousCollisionIslandLimitReached`

Read both sets of flags. A receiver can miss its queued continuation
while its body flag stays clear. The service flag can also signal a
trajectory limit, so it alone cannot tell you how many receivers stopped.

`LastContinuousCollisionIslandCount` counts batches with consumed work.
`LastContinuousCollisionIslandIterationCount` counts queued continuations
consumed across those batches. With a limit of four, a count of four
can mean the queue finished exactly or more work remained. Check the
service flag and the receivers' final poses before tuning the setting.

Active cross-frame CCD handoff state is included in the authoritative replay
hash because it can affect the next fixed step. Rebuildable per-frame CCD
snapshots are excluded from ordinary authoritative hashes and are available only
through solver-cache hash mode when useful for drift RCA.

## Rules That Matter

- Keep CCD target filters separate from public query filters.
- Keep exact reducers and conservative proxy behavior explicit.
- Bound TOI iterations and handoff processing.
- Preserve stable candidate ordering.
- Use mixed CCD only through the mixed runtime path.
- Add replay tests for any CCD state that affects continuation.
- Add benchmarks for dense dynamic, mixed, rotational, or kinematic-source CCD
  changes.

## Source Map

- 3D body CCD
  - [Frame preparation](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.cs)
  - [Dynamic motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.Dynamic.cs)
  - [Kinematic motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.Kinematic.cs)
  - [Earliest hit selection](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.Hits.cs)
  - [Relative motion against moving targets](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.DynamicHits.cs)
  - [Target eligibility and sweep modes](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.Helpers.cs)
  - [Rotational motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Bodies/ContinuousCollision/SolidBody.ContinuousCollision.Rotational.cs)
- 2D body CCD
  - [Frame preparation](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.cs)
  - [Dynamic motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Dynamic.cs)
  - [Kinematic motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Kinematic.cs)
  - [Earliest hit selection](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Hits.cs)
  - [Relative motion against moving targets](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.DynamicHits.cs)
  - [Target eligibility and sweep modes](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Helpers.cs)
  - [Rotational motion](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Bodies/ContinuousCollision/SolidBody2D.ContinuousCollision.Rotational.cs)
- Service-owned CCD
  - [3D service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/3D/Services/GravitasPhysicsService.ContinuousCollision.cs)
  - [2D service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Core/2D/Services/GravitasPhysics2DService.ContinuousCollision.cs)
  - [Shared CCD helpers](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/CollisionHandling/Continuous)
  - [Mixed query reducers](https://github.com/mrdav30/Gravitas/tree/main/src/Gravitas/Queries/Mixed)
- Tests
  - [3D CCD, including the thin-wall case](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/CollisionHandling/ContinuousCollisionDetectionTests.cs)
  - [2D CCD](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/Physics2D/ContinuousCollision2DTests.cs)
  - [Mixed query and CCD](https://github.com/mrdav30/Gravitas/blob/main/tests/Gravitas.Tests/MixedDimensions/MixedQueryCcdTests.cs)
