# Query Services

Use a query to inspect the world owned by a `GravitasWorldContext`. A raycast
checks a line segment, a sweep moves a shape along a segment, and an overlap
checks a shape at a pose. Choose the service by the dimensions you need to
query.

## Quick Read

Two 3D spheres on layer 0 are centered at `x = 0` and `x = 2`. Cast a ray
along the X axis from `x = -2` to `x = 4` to see both obstacles in travel
order. The configured context must already contain both colliders in active
grid coverage. Reuse the caller-owned list when running the query again.

```csharp
using FixedMathSharp;
using Gravitas.Queries;
using Gravitas.Support;
using SwiftCollections;

Vector3d start = new(-2, 0, 0);
Vector3d end = new(4, 0, 0);
var mask = PhysicsLayerMask.FromLayer(0);
var hits = new SwiftList<Physics3DHit>();
int count = context.Query3D.RaycastAll(
    start, end, mask, hits);
```

`count` is 2. The list contains the sphere at `x = 0` first and the sphere
at `x = 2` second. Use `Query3D.Raycast` if you only need the nearest hit.

```mermaid
flowchart TB
    accTitle: One ray, two obstacle hits
    accDescr: A ray travels along X from minus 2 to 4. The closest hit is the sphere centered at 0. The all-hit query lists that sphere first and the sphere centered at 2 second.
    Ray["Ray from x = -2 to x = 4"]
    Ray -->|"Raycast"| Closest["Sphere at x = 0"]
    Ray -->|"RaycastAll"| Both["Sphere at x = 0<br/>Then sphere at x = 2"]
```

| To inspect | Use |
| --- | --- |
| 3D colliders | `context.Query3D` |
| 2D colliders in the X/Z plane | `context.Query2D` |
| Cross-dimensional sweep hits | `context.QueryMixed` |
| Surfaces that can physically support a 3D collider | `context.Query3D.QuerySupport` |
| Surfaces that can physically support a 2D collider | `context.Query2D.QuerySupport` |

The services share collision broad-phase data. General geometry queries
select targets through query filters. Physical support in either dimension also applies
the source collider's collision policy. See [layer masks](#layer-mask-semantics),
[3D support](#physical-3d-support), [2D support](#physical-2d-support), and [batching](#batch-pattern) for
the corresponding contracts. The [Query Reference](QUERY_REFERENCE.md) lists
the full API and reducer behavior.

## Public Surface

### 3D Queries

| Family                          | Closest hit                                                                                     | All hits                      |
| ------------------------------- | ----------------------------------------------------------------------------------------------- | ----------------------------- |
| Raycast                         | `Query3D.Raycast(...)`                                                                          | `Query3D.RaycastAll(...)`     |
| Swept sphere                    | `Query3D.SweepSphere(...)`                                                                      | `Query3D.SweepSphereAll(...)` |
| Registered convex source sweeps | `SweepCapsule`, `SweepCuboid`, `SweepCylinder`, `SweepCone`, `SweepConvexMesh`, `SweepCompound` | matching `*All` overloads     |
| Cone volume                     | `Query3D.OverlapCone(...)`                                                                      | `Query3D.OverlapConeAll(...)` |
| X/Z projected-circle overlap    | `OverlapCircle`, `OverlapCircleInDirection`                                                     | `OverlapCircleAll`            |

Both 3D raycast forms search attached partitions along the closed segment.
A ray on a shared cell face can find a collider on either side, including
across separate grids. A sparse hole contributes no partition. Hex cells use
enclosing boxes for candidate discovery. Once discovered, a collider is tested
against its whole shape and can contribute at most one hit.

Concave-mesh cone overlap reduces every candidate through FixedMathSharp's
full-domain `FixedTriangle` contract. Stable AB, BC, CA boundary candidates and
the exact face-interior candidate are compared before final hit narrowing, so a
cone section wholly contained by a large triangle is not dependent on an edge
crossing or an axis/face intersection. Equal-distance mesh hits retain triangle
index order, and the warmed query path remains allocation-free. The query keeps
the world-space cone and the triangle's authored rigid frame separate; an apex
that cannot fit in mesh-local scalar coordinates is not a reason to miss a hit.

The 3D projected-circle family classifies the complete X/Z projection of each
supported collider. Query Y is ignored. Exact containment is a zero-distance
overlap; positive separations retain an exact direction witness even when the
public Q32.32 distance and offset round to zero. Hits keep a real 3D
`ContactAnchor`, and point materialization remains explicit through
`Physics3DHit.TryGetPoint(...)`. Candidate discovery uses the collision
service's partition-synchronized planar index, so configured world height does
not multiply query cost. Projected circles filter candidates directly
in tree order. The closest result and all-hit order use distance and then
collider ID, independent of tree shape. CCD and static-surface gathering
retain their separate candidate ordering.

All three projected-circle queries see a registered, active collider while its
ID belongs to any dynamic, kinematic or static role in an attached 3D partition.
Removing one role or detaching one scan cell leaves the collider visible if another
membership survives. Removing its last membership hides it on the next query.
Adding the ID back makes the collider discoverable at its current X/Z bounds.
Hosts that add IDs directly should remove those entries before retiring the
collider. A surviving entry refers to whichever collider later owns that numeric ID.

Sphere sweeps against cuboids transform the authored center chord into cuboid
local space and delegate to FixedMathSharp's exact spherical-box dilation.
Planar faces, rounded edges, and spherical corners therefore share one
full-domain first-distance contract; the older sharp expanded-box proxy is not
used for queries, compound cuboid parts, grounding, or CCD.

Mesh raycasts and swept-sphere queries solve against one committed local
geometry snapshot. Non-uniform scale publishes scaled vertices and their
matching face normals together; query workers consume those cached values
without recomputing normals or allocating per triangle. Authored vertices remain
the source for later scale transactions, not query-plane authority.

### 2D Queries

| Family                 | Closest hit                   | All hits                         |
| ---------------------- | ----------------------------- | -------------------------------- |
| Circle overlap         | `Query2D.OverlapCircle(...)`  | `Query2D.OverlapCircleAll(...)`  |
| AABB overlap           | `Query2D.OverlapAabb(...)`    | `Query2D.OverlapAabbAll(...)`    |
| Convex polygon overlap | `Query2D.OverlapPolygon(...)` | `Query2D.OverlapPolygonAll(...)` |
| Segment raycast        | `Query2D.Raycast(...)`        | `Query2D.RaycastAll(...)`        |
| Swept circle           | `Query2D.SweepCircle(...)`    | `Query2D.SweepCircleAll(...)`    |

### Mixed Queries

| Family                              | Closest hit                            | All hits                                  |
| ----------------------------------- | -------------------------------------- | ----------------------------------------- |
| 3D sphere against embedded 2D slabs | `QueryMixed.SweepSphereAgainst2D(...)` | `QueryMixed.SweepSphereAgainst2DAll(...)` |
| 2D circle slab against 3D colliders | `QueryMixed.SweepCircleAgainst3D(...)` | `QueryMixed.SweepCircleAgainst3DAll(...)` |

`Query2D` and `Query3D` stay dimension-local and never report cross-dimensional
hits. Mixed queries are always explicit.

Mixed sphere/slab reducers retain the selected embedded-2D boundary as a
semantic point anchor. A valid far-domain witness is not re-queried through a
public closest-point API merely because its Euclidean distance cannot fit in
`Fixed64`; compound parts are ranked by exact squared anchor distance with
stable authored-order ties. Query families that actually return a scalar
distance still fail that final conversion honestly rather than saturating it.

Segment-based circle and sphere raycasts and sweeps solve and rank physical
distance along the authored segment directly. They retain the original chord
through root ordering and hit reconstruction, so a long segment cannot collapse
spatially distinct hits through an intermediate normalized parameter. This does
not change FixedMathSharp's separate `FixedRay` and `FixedRay2d` contracts:
those primitives continue to return ordinary ray parameters, which are physical
distances only when their direction is normalized.

A planar circle can hit the interior of an axis-aligned box face even when the
box moves sideways. For a positive gap, Gravitas can solve the crossing directly
if the circle's full width stays strictly inside the face span at both ends of
the relative segment. A perpendicular sweep uses the gap when its axial travel
equals the segment length. For an oblique sweep, Gravitas scales the gap by
segment length over axial travel, then uses the rounded distance to locate the
contact in the box's local frame. Starting overlaps, possible corner contacts
and lengths rounded below axial travel use the general geometry checks.

The normalized `Direction` on a hit describes travel; segment detection and CCD
advancement retain the original endpoints. Finite box and triangle features are
admitted before rounding the reported distance, and triangle surface witnesses
round directly from the geometric intersection. Exact grazing remains a query
hit without becoming a closing constraint that blocks CCD.

## Query Geometry Admission

Query sources share the inclusive `4,096`-world-unit conservative reach ceiling
exposed by `ColliderSettings.MaximumGeometryReach` and its 2D counterpart.
Circle and sphere queries use their radius. AABB queries measure their prepared
half-extents, retaining nearest-even half-size rounding. World-polygon queries
measure every vertex about the exact arithmetic vertex mean; rounding that mean
first cannot hide an excess at the boundary. A finite cone uses its centered
collider enclosure, including its length and end radius. Mixed circle slabs
include both planar radius and physical Y half-thickness.

Oversized sources throw `ArgumentException` before tracing, diagnostics,
counters or direct result-buffer mutation. Existing zero-radius and
degenerate-query rules remain specific to each API. Ray length and swept travel
are separate from source size; long travel and ordinary geometry near scalar
world limits remain supported under their existing representability rules.

Explicit mixed queries also validate active 2D target slabs before indexing
them, including in `TwoD`, `ThreeD` and `Both` modes. Pure 2D geometry remains
independent of unused thickness. Inactive targets and degenerate sweeps do not
require a mixed envelope that the query will not use.

Numeric source-size limits are checked across a batch before outputs are cleared
or written. Other failures encountered while executing a request, including
invalid registered-source state or a live target slab, retain the completed
prefix and leave later output slots/ranges untouched. Batches do not roll back
completed requests.

## Hit Witnesses

`Physics3DHit`, `Physics2DHit`, and `PhysicsMixedHit` retain surface witnesses
as rigid-frame anchors with separate local feature terms. Classification,
distance, ordering, diagnostics, and deterministic replay do not require an
absolute point to be representable. The familiar `Point`, `Point3D`, and
`Point2D` properties remain convenient for ordinary coordinates, but throw
`InvalidOperationException` when the conceptual witness lies outside the
`Fixed64` scalar range. Use `TryGetPoint`, `TryGetPoint3D`, or `TryGetPoint2D`
when a query may approach a scalar face. Returning `false` from a witness
materialization method does not invalidate the query hit.

### Compare a ray and a sweep

From X = 2, cast toward a flat face at X = 1 along −X. A ray travels
one unit. A sphere of radius ⅛ travels ⅞ and stops with its center at
X = 1⅛. Both target witnesses lie on X = 1. A sphere sweep against the
side of a Mixed slab gives the same result when the path is centered
between its caps. Compare the target point and source-facing normal
before comparing travel distances.

After a fixed step, planar queries use the receiver's accepted pose
even if a [CCD handoff](CONTINUOUS_COLLISION_DETECTION.md#continue-after-an-impact)
ended in a different grid cell.

### Initial Contact With a Solid Primitive

A sphere sweep against a solid 3D primitive, or a mixed circle-slab sweep
against that primitive, retains the actual target boundary for a contained
start. The normal uses the target's outward surface direction, independently of
travel, so CCD permits escape and rejects motion deeper into the target. Equal
nearest features keep the primitive's geometric order; coincident sphere centers
use world +X; capsule centerline ties use rotated local +X. Exterior edge and
apex contacts retain the separating direction from the closest feature toward
the source center. Mixed slab witnesses clamp their vertical offset to the
slab's caps without requiring the target witness's other coordinates to be
representable.

### Initial Contact With a Mesh

A sphere sweep against a 3D mesh treats its triangles as two-sided surfaces,
including convex meshes and convex-mesh compound parts. An initially touching or
overlapping triangle reports zero travel distance and retains the target's
closest surface anchor. Its normal points from that anchor toward the sphere
center, so face, edge, and vertex contacts keep their geometric side regardless
of travel or triangle winding. Only an exactly coincident center and anchor uses
the selected triangle's authored face normal. Equal nearest features keep
triangle index order, and compound parts keep authored order. CCD preserves this
normal when rejecting separating or tangent initial contacts; grounding can
therefore distinguish overhead surfaces from upward support.

These mesh sweeps test triangle proximity, not solid-volume containment: a
sphere wholly inside a closed mesh without touching its triangles is not an
initial hit.

Translational convex-source mesh sweeps also retain geometric normals for
initial contacts, independently of travel and winding. They resolve the actual
source leaf and target triangle or hull before reporting a compound owner.
Separated contacts inside the query tolerance retain their closest-feature
normal unless exact geometry certifies an actual filled face contact. A face
witness requires both a source support projected onto the finite trusted surface
domain and contact with the triangle that admits that projection. Trusted
domains include mixed winding, subdivision and nonconvex patches; holes and
notches retain their empty geometry. A touching exposed edge or vertex keeps its
separating axis.

This prevents covered triangle seams from blocking tangent motion without
substituting an infinite plane at the real perimeter. Convex mesh targets retain
solid-volume containment. For cylinder, cone and circle-slab sources, the
initial normal selects the smallest exit projection among hull face axes; it
does not promise a global minimum translation including edge axes. CCD rejects
separating and tangent initial contacts before reducing triangle and compound
hits, so a nonblocking first feature cannot hide a blocking sibling. Public
equal-distance hits retain their existing authored feature order.

When GJK reports an initial intersection, the mesh hit requires a normal
resolved by complete contact geometry or certified by exact support intervals; a
bounded GJK intersection alone cannot establish that contact.

### Certified Planar Mesh Patches

An ordinary, initially separated convex-source sweep may treat a whole concave
mesh as one support-mapped surface when its existing topology certificate proves
a filled convex coplanar patch. This requires a finite reference-center chord
crossing and all mesh triangles in the BVH candidate set. Mesh sources are
eligible, but the crossing only selects an attempt: GJK still tests their actual
hull, without assuming its inspection center lies inside. Initial contacts,
declared surface admission, local triangle subsets and uncertified domains
retain triangle selection. The patch uses the authored geometry frame and finite
boundary, with the existing query tolerances and raw-distance hit ordering.

Ordinary sphere sweeps can likewise replace a whole certified convex coplanar
patch with its finite corner fan, retaining their analytic kernels. Replacement
fan faces accept admitted nonzero geometry without the generic triangle helper's
squared-area epsilon; authored fallback keeps its existing predicate.

An ordinary mixed circle-slab cast can use one carrier triangle when its motion
is exactly aligned with the plane's X/Z normal and its supporting-cap center
chord crosses the finite patch. This certifies that the first whole-plane
contact belongs to the target. The existing analytic carrier sweep supplies the
distance; the finite chord crossing supplies paired final rounded witnesses and
the geometric plane normal. Cap selection uses the exact vertical sign before
normal rounding. TOI rounding can leave a small separation at the stored time.
Oblique, rim-only and tangential casts retain authored selection; a declined
carrier kernel also falls through to it.

Both paths retain the authored geometry frame and scale, require disjoint
initial bounds and all triangles admitted by the BVH, and preserve candidate
counts as admitted authored triangles. Identity-sensitive CCD/supplier admission
retains authored triangles. Repeated identical ordered triangles may reuse the
immediately preceding analytic result within one ordinary query; every authored
index still participates in distance/index reduction. Equivalent triangulations
and these patch paths need not select identical valid physical witnesses; mixed
face normals can also differ from the legacy center-to-witness direction. Replay
comparisons across versions must account for these result-field changes.

### Initial Contact in 2D

A 2D circle sweep that starts touching or overlapping a target reports zero
travel distance but still retains the **target's surface witness**, not the
probe's starting center. It preserves the anchor even when that point cannot be
materialized. At coincident circle centers, the deterministic fallback is world
+X. When a circle probe lies on a capsule's centerline, the fallback is the
capsule's local +X radial side, rotated with the capsule. The witness and
outward normal describe the same side of the target.

A 2D ray starting inside or on a supported shape reports zero travel distance
and the ray start as its point. That point identifies the initial overlap and
may lie inside the target. Its outward normal comes from point/shape separation
geometry: box and polygon face normals, circle radial normals, and capsule
normals from the nearest axis point. Travel direction does not change this
normal. Equal convex separation depths retain geometric feature order;
coincident circle centers use world +X, and capsule centerline starts use local
+X rotated with the capsule. Unsupported custom shapes produce no ray hit.

Compounds retain their existing reduction: equal-distance part hits keep the
first authored part and report the compound owner. Closest and all-hit query
ordering across colliders still uses distance, then collider ID.

## Continuous Static Surface Queries

[Static-surface membership](HOST_INTEGRATION.md#continuous-static-surfaces)
preserves each member as a separate query target. All-hit queries can report
several members of one surface; closest-hit ordering still uses the ordinary
distance and collider identity rules. Membership does not merge hits or fill
holes, and an initially overlapping sweep still reports zero travel distance.
Physical CCD admission uses the
[validated finite surface domain](COLLISION_PIPELINE.md#continuous-static-surfaces)
to distinguish covered joins from real rims. Query-grounded bodies invalidate
dependent support when membership, geometry, or eligibility changes.

## Common Usage

The following integration excerpt assumes a configured `context`, query input
values, and a host `PublishWorldPoint` callback:

```csharp
using Gravitas.Queries;
using Gravitas.Support;
using SwiftCollections;

PhysicsLayerMask mask = PhysicsLayerMask.FromLayer(0);

bool hit = context.Query3D.Raycast(
    origin,
    direction,
    maxDistance,
    out Physics3DHit rayHit,
    mask);

SwiftList<Physics2DHit> hits2D = new();
int hitCount2D = context.Query2D.RaycastAll(
    start2D,
    end2D,
    mask,
    hits2D);

SwiftList<PhysicsMixedHit> mixedHits = new();
int mixedHitCount = context.QueryMixed.SweepSphereAgainst2DAll(
    origin,
    origin + direction * maxDistance,
    radius,
    mask,
    mixedHits,
    excludedCollider: null);

if (hit && rayHit.TryGetPoint(out Vector3d worldPoint))
{
    PublishWorldPoint(worldPoint);
}
```

All-hit methods clear the caller-provided list, write sorted hits, and return
the hit count.

Services release candidate references when a query completes and internal batch
hit references after copying each request's results, including exceptional
exits. Reusable storage retains its capacity. Replacing caller-owned results
releases the previous populated slots; the returned hits remain owned by the
caller until that buffer is cleared, replaced, or released.

## Batch Pattern

Use a batch when several sensors issue the same kind of query in one frame.
Keep the request array and output buffers for reuse across frames. A request
range points into the shared hit list and keeps each sensor's results together.
See [a two-ray example](QUERY_REFERENCE.md#batch-apis) for how the ranges index
the output.

```csharp
PhysicsRaycast3DRequest[] requests = new PhysicsRaycast3DRequest[agentCount];
Physics3DHit[] closestHits = new Physics3DHit[agentCount];
SwiftList<Physics3DHit> allHits = new(agentCount * 4);
PhysicsQueryHitRange[] ranges = new PhysicsQueryHitRange[agentCount];

for (int i = 0; i < agentCount; i++)
{
    requests[i] = new PhysicsRaycast3DRequest(
        sensorOrigins[i],
        sensorTargets[i],
        mask);
}

int closestHitCount = context.Query3D.RaycastBatch(requests, closestHits);
int allHitCount = context.Query3D.RaycastAllBatch(requests, allHits, ranges);

for (int requestIndex = 0; requestIndex < agentCount; requestIndex++)
{
    PhysicsQueryHitRange range = ranges[requestIndex];
    for (int hitIndex = 0; hitIndex < range.Count; hitIndex++)
    {
        Physics3DHit queryHit = allHits[range.Start + hitIndex];
        // Consume this request's sorted hits.
    }
}
```

Request order is preserved in closest-hit output and all-hit ranges. Hits inside
each request keep the same deterministic ordering as the matching single-query
API.

## Physical 3D support

Use `Query3D.QuerySupport` to find a floor for a registered collider between
complete fixed steps. The host places a sphere and supplies the up direction,
travel and acceptable slopes. For a half-unit sphere centered on the collider,
this example prefers a normal with an up component of at least 0.75 and
accepts a slope down to 0.5 when no preferred surface is available.

```csharp
using FixedMathSharp;
using Gravitas;
using Gravitas.Queries;
using Gravitas.Support;

public static class FloorProbe
{
    public static Physics3DSupportQueryStatus Sample(GravitasWorldContext context,
        SolidBody body, out Physics3DSupportHit support)
    {
        var probe = new Physics3DSupportQuery(body.Collider, body.Collider.Center,
            Fixed64.Half, Vector3d.Up, Fixed64.One,
            minimumNormalDot: Fixed64.Half,
            preferredNormalDot: Fixed64.FromFraction(3, 4),
            layers: PhysicsLayerMask.All);
        return context.Query3D.QuerySupport(probe, out support);
    }
}
```

The probe travels opposite normalized `Up`. The radius must be in (0, 4096]
world units. Every positive distance is valid, down to one raw Q32.32 unit.
Initial contact has distance zero. Both thresholds are inclusive and must
satisfy `0 < minimum <= preferred <= 1`. Omit the preference to choose
the nearest qualifying surface.

If the controller tests slope in degrees, use
`Physics3DSupportQuery.PreferAngle` with its inclusive
`maximumPreferredAngle` instead of `preferredNormalDot`. The minimum
dot still filters hits. For example, with `minimumNormalDot` set to
`Fixed64.MinIncrement` and a 45-degree preference, a floor beats a
nearer 50-degree slope. If only the slope is present you still get
its contact. This comparison uses `Vector3d.Angle` against the probe's
up direction. Two fixed-point normals can share an up dot but have
different lengths and angles.

The synchronous call searches the native 3D index in any runtime mode,
including `Both` and `Mixed`. It can reconcile pending grid changes and grow
buffers. A planar slab belongs to the mixed service. The source must be
active and registered in this context. Before submitting motion,
`context.Query3D.IsSupportSource(collider)` checks the live registration,
including whether deactivation has started. The query checks again
at sampling time. Invalid arguments throw.
Only bodyless, static and kinematic solid targets can supply support. At
least one participant needs a body. The include mask, layer matrix, both
physical ignore masks, hierarchy and linked-joint rules all apply.

Each compound part and eligible mesh feature competes before owner selection.
A nearer steep part cannot hide the floor. Trusted coplanar mesh seams cannot
supply artificial slopes. For a center on a mesh face, the face normal
opposes travel. Within a preference tier the shortest distance wins,
then the earliest live registration, authored part and triangle order.
Ordinary sphere sweeps use collider ID for equal distances and can collapse
a compound to one hit before the host sees the normal.

On `Found`, `support.Hit` identifies the registered owner and preserves the
target anchor, normal and travel. `Material` comes from the supplying shape.
`PartId` identifies its part within a compound and is default for a single
shape. `SampledFrame` dates the sample. `IsCurrentLifetime` checks whether the
same registration survives. To follow a carrier, keep `support.Registration`.
Its `CurrentCollider` becomes null on removal or reuse. Query again after movement, material changes or
part edits. `NoSupport` certifies a completed miss. `WorldNotReady` and
`Unrepresentable` leave the result empty and cannot establish a miss.
If host code runs before you use the result, [check the sampled pair](#check-support-after-a-callback).

Automatic grounding updates the body during simulation using its configured
probe and ground mask. It tests one geometric witness per owner. Explicit
support leaves the body's grounding state alone and lets a controller choose
its probe, rank parts and keep a steeper fallback. See the
[bounded example](QUERY_REFERENCE.md#bounded-3d-support) for work limits.

## Physical 2D Support

Use `Query2D.QuerySupport` between complete fixed steps when a controller needs
the nearest surface that can physically support its registered collider. The
circle travels opposite `Up`; the request normalizes that nonzero direction.
Radius and distance must be positive, including distances as small as one raw
fixed-point unit. `MinimumNormalDot` is an inclusive threshold in `(0, 1]`.

For a perpendicular approach to the interior of a box face, support
can use the same face distance as a planar circle sweep. It checks
that distance against the requested travel for each part, including
the endpoint. An overlap with the compound's bounds alone cannot
establish reach. Starting contact and oblique approaches retain
their general geometry checks. Bounded probes reserve the same
work for a box whichever calculation runs.

This partial integration snippet assumes an initialized `SolidBody2D body` and
its owning `context`. Probe placement is controller policy, not inferred from
the body's shape:

```csharp
using FixedMathSharp;
using Gravitas.Queries;
using Gravitas.Support;

var probe = new Physics2DSupportQuery(
    source: body.Collider,
    center: body.Position,
    radius: Fixed64.Half,
    up: Vector2d.Forward,
    distance: Fixed64.One,
    minimumNormalDot: Fixed64.Half,
    layers: PhysicsLayerMask.All);

Physics2DSupportQueryStatus status = context.Query2D.QuerySupport(probe, out var support);
```

On `Found`, use `support.Hit` for the surface point and the registered
collider that carries the walker. Use `support.Material` for the surface
underfoot. For example, a slippery ramp inside a rough compound keeps its
own friction. `support.PartId` identifies the part within that compound
and is the default ID for a single shape. Both query overloads return the
same information.

`SampledFrame` records when the probe ran. `IsCurrentLifetime` rejects
removed, reset and recycled registrations. Keep `support.Registration`
for a moving platform and check `CurrentCollider` before reading its pose.
Resample after motion, material changes or part edits, even if the owner
is still registered. If host code runs between sampling and use,
[check the sampled pair](#check-support-after-a-callback).

`NoSupport` means a completed probe found no eligible surface.
`WorldNotReady` and `Unrepresentable` leave the question open. Every
non-`Found` result clears the hit. Invalid requests throw. Before submitting
motion, `context.Query2D.IsSupportSource(body.Collider)` checks that the
source is active in this world and has not started deactivating.

Support includes bodyless, static, and kinematic targets, but excludes triggers
and dynamic carriers. It respects both colliders' physical ignore masks, the
layer matrix, hierarchy, linked-joint exclusions, and the query include mask.
Normal filtering happens before compound-part selection, so a wall cannot hide
an eligible floor part. Within each normal preference tier, ordinary and bounded
support queries rank by distance, then live registration order, then authored
part order. Reusing
a lower collider ID cannot promote a later support. Ordinary geometry
raycasts and sweeps retain their collider ID tie break.

Automatic probes use the same physical exclusions and the context's
`GroundCheckLayerMask`. They test one geometric witness per owner. A
rejected compound witness can hide another part on that owner. Use
`QuerySupport` for per-part slope selection in 2D. Ordinary geometry
queries keep their own candidate filters and can report a hit that
cannot support a body.

To prefer walkable ground but keep a steeper slope as a fallback, pass
`minimumNormalDot: Fixed64.MinIncrement` and
`preferredNormalDot: Fixed64.FromFraction(3, 4)` before `layers` in the
constructor above. A floor meeting the preferred threshold beats a nearer slope,
even within one compound. If no floor qualifies, the nearest eligible slope
wins. Both thresholds are inclusive. Omitting the preference keeps ordinary
nearest-hit selection.

Both query overloads apply this rule in one traversal. A bounded query must
complete before either kind of hit is usable.

Discovery uses the existing 2D physics index at world Y = 0, independently of
the actor's host Y. As with other indexed queries, targets must be represented
by physical grid cells. Candidate buffers are reused but may grow; this is a
synchronous query without a hard work or allocation ceiling.

## Check support after a callback

Suppose a callback replaces a platform's slippery top with a rough part.
Its registration can survive the edit. Immediately after a successful
probe, capture `new Physics3DSupportState(body.Collider, support.Hit.Collider)`
or its planar counterpart `Physics2DSupportState`. After the callback,
discard the sample if `IsCurrent` is false. Pass only the source collider
when there is no selected surface to check.

Use this check within one resolved frame. It verifies both registrations,
their contact revisions and the pair's physical eligibility without
another sweep. The host still owns the frame and body binding. If another
floor could have entered the probe, repeat the query in a stable world.

## Bounded support queries

The bounded overloads of `Query2D.QuerySupport`, `Query3D.QuerySupport` and
`Query3D.SweepSphere`
take a `PhysicsQueryBudget` and caller-owned `PhysicsQueryScratch`. Allocate
the scratch during host setup and reuse it serially between complete fixed
steps. The budget separately limits discovery, candidate, and geometry work.
Scratch capacity and work exhaustion have distinct outcomes.

The 2D support query accepts boxes, circles, capsules, convex polygons, and
their authored compounds in a pure 2D world. The 3D sphere sweep and support probe accept
cuboids, spheres, capsules, finite cylinders and cones, triangle meshes, and
authored compounds in a pure 3D world. All cover physically present voxels
in dense and sparse rectangular and hexagonal grids. A complete result follows
the synchronous query's hit selection, filters, and ties. A `Completed`
status with a null hit certifies a miss. An incomplete status clears the hit
and reports the work already charged.

Size scratch for covered voxel references and distinct collider IDs. To admit
meshes in 3D, pass the third constructor argument `meshTriangleCapacity`.
Size it to the largest mesh the query may need to examine, including mesh
parts of compounds. The sweep and closest-witness pass reuse that space.
Geometry charges reserve conservative work for an admitted shape before
running its narrowphase. Mesh charges include the whole authored mesh and
both BVH traversals, even when bounds prune most triangles.

The bounded query samples partitions at the host barrier and returns
`WorldNotReady` when the world needs reconciliation. Advance the normal host
step before retrying. A change to an acquired view returns `Stale`. Keep the
query on the simulation thread and serialize it with world and collider
mutation.

For each resident voxel, bounded queries resolve the owning scan cell and
visit live collider IDs in ascending order within each mobility class.
Checking a regional ID costs candidate work even if its physical coverage
excludes that voxel. Deduplication follows proof of shared coverage. The candidate counter includes memberships, comparisons
against retained IDs, and any shifts needed to insert a new ID. Removed
memberships add no charge. Partition lookup reserves the same work whether
the requested type is absent or retained empty. Native caches for the other
dimension and for mixed physics are excluded from pure-mode discovery work.
Host-defined scan-cell partitions contribute to the lookup allowance. Linked-collider
filtering reserves the binary-search comparison bound from the live suppressed
pair count. Multiple joints or ragdoll rules suppressing one pair share that
entry. Identical work and results assume matching collider order, equivalent
query state, and the same inputs and limits.

Use matching scan dimensions and host partitions on lockstep peers.
A wider scan cell can bring an off-path collider into the candidate list.
Checking it costs work even though the hit set stays the same. After a
layout change, an old limit can yield `WorkBudgetExceeded`. Measure the
new work with ample budget before choosing a limit. Evaluate query and complete-step
latency separately on representative workloads.

## Bounded collider posture clearance

`SolidBody2D.TryReconfigureCollider` and `SolidBody.TryReconfigureCollider`
also accept a budget and scratch. The bounded overloads admit same-family
circle or capsule replacements in `TwoD` or `Both`, and sphere or capsule
replacements in `ThreeD` or `Both`. Use the synchronous overload for 3D
finite-cylinder replacement.

Clearance checks registered blockers in the owning dimension's registration
order, including colliders outside the grid. The first proven penetration
completes the query with that blocker. Exact touching permits clearance.
In `Both`, publication readiness still applies to the whole context. An
incomplete query leaves the collider, body pose, memberships, and publication
untouched. On completion, the nullable reconfiguration result distinguishes
applied, unchanged, and blocked. The
work allowance covers candidate preparation and clearance. Successful
publication and its host callbacks are part of the same posture transaction
and occur after that decision.

### Mixed posture clearance

`TryReconfigureColliderMixed` shares one budget across preparation, native
clearance and opposite-dimension clearance. It checks the native registry first
and identifies the first proven blocker by its dimension and registered root.
The search includes eligible registered colliders outside voxel coverage. It
uses the same committed slab geometry as Mixed queries and permits exact
touching. See the [host contract](HOST_INTEGRATION.md#clearance-in-mixed-worlds).

Posture changes and the [read-only pair check](COLLISION_PIPELINE.md#checking-mixed-penetration)
share these strict geometry tests. The pair check accepts committed shapes
directly. Posture candidates still use the circle or capsule family in 2D
and the sphere or capsule family in 3D. Compounds are inspected by part and
retain their registered blocker identity during posture changes.

Circle, capsule, AABB and convex polygon slabs each support strict checks
against spheres, capsules, cuboids, cylinders, cones and meshes. A planar
capsule with a positive core length has straight sides, round ends and
flat top and bottom faces at the committed slab heights. The core uses
the planar yaw and retains fractional endpoints. A zero-length core uses
the circle test.

For capsule slabs with a positive core length, mesh checks charge one
geometry unit per triangle before scanning. Closed convex meshes charge
another unit per triangle for containment. A short budget leaves the
outcome unresolved even if the first triangle would have blocked.

A circular slab still holding an unrepresentable full height from a pure-mode
configuration returns `Unrepresentable` until its committed geometry is
refreshed. Incomplete attempts clear the outcome and blocker and leave the live state
unchanged. A bounds-disjoint collider can be skipped independently of its shape.

## Grid Changes And Query Readiness

At stable between-frame boundaries, both dimensional indexes reconcile grid
replacement and sparse-cell changes before sampling. Reconciliation rebinds
committed geometry; it does not publish pending authored shape edits. Relevant
world changes are combined into one refresh, while ordinary queries and
obstacle-only events do not trigger a registry-wide rebuild. Callback-deferred
2D partition updates finish at the completed fixed-step boundary.

After `LateSimulate()` returns, both dimensional indexes include final
positional corrections from pure and mixed response. Both physics services
coalesce correction membership updates through service/body publication flags.
3D publishes geometry after response and retained-contact bookkeeping to
preserve the solver's contact snapshots. 2D updates geometry immediately for
recovery, then publishes membership before collision distribution, an indexed 2D
query, or successful step completion. A pending correction can therefore trigger
a body scan during an internal 2D query; ordinary post-step queries already have
current membership. Raycasts, sweeps, overlaps, and batch or explicit mixed
queries after completion sample the completed body pose.

### Candidate Ordering

Pure 2D gathering visits partition memberships directly, deduplicates collider
IDs and sorts the final candidate buffer by collider ID. Intermediate partition
and member-copy sorts are unnecessary for that final order. Three-dimensional
ray/sweep partition gathering already traverses memberships directly. The
separate planar candidate-index rebuild still uses sorted member copies.
Closest-hit reducers and all-hit output sorting retain their existing contracts
in every dimension.

### When Physical Support Can Be Queried

Do not sample physical support during `Simulate`/`LateSimulate`, their open
transaction, or a grid-change callback whose committed change has not reached
the context. `QuerySupport` returns `WorldNotReady` at those boundaries.

## Layer Mask Semantics

Queries accept `PhysicsLayerMask layerMask` as an include mask:

- `PhysicsLayerMask.FromLayer(layer)` includes one layer.
- `PhysicsLayerMask.FromLayers(...)` includes several layers.
- `PhysicsLayerMask.All` includes every layer.
- `PhysicsLayerMask.None` includes no layers.

Use `PhysicsLayer` for a collider's single collision/filter layer and
`PhysicsLayerMask` for query or ground-check filters.

General geometry query services do not apply `LSCollider.IgnoredCollisionLayers`
or `LSCollider2D.IgnoredCollisionLayers`. Those masks are physical
collider-to-collider filters for collision pairs, CCD, and grounding/support.
Those queries report whatever the caller's include mask, trigger flag, and
explicit excluded-collider arguments select.

## Hit Data

| Hit type          | Used by      | Key fields                                                                                                                                              |
| ----------------- | ------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `Physics3DHit`    | `Query3D`    | `Collider`, `Body`, `Point`, `Normal`, `Distance`, `Direction`                                                                                          |
| `Physics2DHit`    | `Query2D`    | `Collider`, `Body`, `Point`, `Normal`, `Distance`                                                                                                       |
| `PhysicsMixedHit` | `QueryMixed` | `Collider3D`, `Collider2D`, `Body3D`, `Body2D`, `Point3D`, `Point2D`, `Normal3DTo2D`, source-oriented normals, `ReducerKind`, `Distance`, `Direction3D` |

`Distance` is a query-family metric. Raycasts and sweeps report source travel,
which is not generally the distance from the source origin to the retained
surface witness. Contained overlap probes can report zero while their anchor
remains on the target boundary. Cone-volume queries use axial distance for
ordering. Interpret the value through the API that produced it; measuring the
witness offset is not a general check of hit distance.

Static/bodyless hits can have a collider with a null body.

`PhysicsMixedHit.Normal3DTo2D` follows the mixed contact invariant: it points
from the 3D side toward the embedded 2D volume. Source-oriented normals are
provided so CCD helpers do not need to reinterpret that invariant.

An initially overlapping mixed circle/mesh sweep reports distance zero and a
finite representative contact from the same surface geometry as discrete mixed
collision. Its normal is independent of the requested sweep direction. A single
hit describes one retained constraint; its normal does not establish a
whole-mesh escape for a nonconvex surface.

## Reentrancy

Query services keep mutable buffers on the service instance. Do not run multiple
queries concurrently against the same context service. The design matches a
single-threaded deterministic lockstep loop.

Hosts that need parallel query workloads should use separate contexts or add an
explicit caller-owned query job/state design with tests and benchmarks.

## Rules That Matter

- Keep 2D, 3D, and mixed query services explicit.
- Keep all-hit buffers caller-owned.
- Preserve deterministic hit ordering.
- Use query include masks for general geometry filtering; physical support also
  applies the source collider's collision policy.
- Keep mesh-source boundaries explicit.
- Treat `ReducerKind` as part of mixed query truth.
- Add benchmarks when query candidate gathering, reducer math, batching, or hit
  ordering changes.

## Source Map

- [3D query service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.cs)
  - [Raycasts](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Raycast.cs) · [Sweeps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Sweep.cs) · [Batched sweeps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Batch.Sweeps.cs) · [Raycast and overlap batches](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Batch.cs)
  - [Physical support](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Support.cs) · [Bounded sphere sweeps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.BoundedSweep.cs) · [Circle overlaps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Circle.cs) · [Cone overlaps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/3D/GravitasQuery3DService.Cone.cs)
- [2D query service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.cs)
  - [Raycasts](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.Raycast.cs) · [Sweeps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.Sweep.cs) · [Batches](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.Batch.cs)
  - [Overlaps](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.Overlap.cs) · [Support](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.SupportQuery.cs) · [Bounded support](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/2D/GravitasQuery2DService.BoundedSupport.cs)
- [Mixed query service](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/Mixed/GravitasQueryMixedService.cs)
  - [Circles against 3D targets](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/Mixed/GravitasQueryMixedService.SweepCircle3D.cs) · [Spheres against 2D targets](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/Mixed/GravitasQueryMixedService.SweepSphere2D.cs) · [Batches](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/Mixed/GravitasQueryMixedService.Batch.cs)
- [Query hit ranges](https://github.com/mrdav30/Gravitas/blob/main/src/Gravitas/Queries/PhysicsQueryHitRange.cs)
- [Query tests](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Tests/Queries)
- [2D tests](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Tests/Physics2D)
- [Mixed-dimension tests](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Tests/MixedDimensions)
- [Query benchmarks](https://github.com/mrdav30/Gravitas/tree/main/tests/Gravitas.Benchmarks/Queries)
