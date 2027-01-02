# Gravitas Contributor Guide

## Purpose

Gravitas is a framework-agnostic deterministic physics library for lockstep
simulations and games. It sits in the LSF stack after:

1. `FixedMathSharp` - deterministic Q32.32 fixed-point math.
2. `SwiftCollections` - low-allocation collections, pools, and spatial data
   structures.
3. `GridForge` - deterministic voxel worlds, spatial queries, occupants, and
   partition backing.
4. `Gravitas` - deterministic physics, collision, raycasting, and simulation
   orchestration.

Public API compatibility matters. Breaking changes should be intentional,
documented, and reserved for cases where correctness, deterministic behavior,
physical plausibility, or long-term maintainability justifies a major-version
change. Do not preserve a flawed contract with adapters or band-aid layers when
the task explicitly permits a clean redesign.

Priorities:

1. Preserve deterministic behavior first.
2. Correct physics and collision behavior before broad refactors.
3. Keep runtime hot paths low-complexity and allocation-conscious from the
   start.
4. Support engine-agnostic hosts without renderer or ECS coupling.
5. Maintain first-class 3D, pure 2D, and explicit mixed 2D/3D runtime paths.
6. Maintain focused tests and benchmark baselines with behavior changes.

## Start Here

Read these in order before making non-trivial changes:

1. [`README.md`](README.md) for package orientation.
2. The affected lower-stack repository documentation:
   - [FixedMathSharp](https://github.com/mrdav30/FixedMathSharp)
   - [SwiftCollections](https://github.com/mrdav30/SwiftCollections)
   - [GridForge](https://github.com/mrdav30/GridForge)
   - [Chronicler](https://github.com/mrdav30/Chronicler) when serialization
     behavior is involved
3. [`docs/site/guides/GETTING_STARTED.md`](docs/site/guides/GETTING_STARTED.md)
   for the public integration path and
   [`docs/site/guides/OVERVIEW.md`](docs/site/guides/OVERVIEW.md) for the
   technical map, then the matching guide for the area being changed:
   [`HOST_INTEGRATION.md`](docs/site/guides/HOST_INTEGRATION.md),
   [`RUNTIME_ARCHITECTURE.md`](docs/site/guides/RUNTIME_ARCHITECTURE.md),
   [`COLLISION_PIPELINE.md`](docs/site/guides/COLLISION_PIPELINE.md),
   [`DIMENSIONS.md`](docs/site/guides/DIMENSIONS.md),
   [`QUERY_SERVICES.md`](docs/site/guides/QUERY_SERVICES.md),
   [`SERIALIZATION.md`](docs/site/guides/SERIALIZATION.md), or
   [`DIAGNOSTICS.md`](docs/site/guides/DIAGNOSTICS.md) and
   [`DIAGNOSTIC_ADAPTERS.md`](docs/site/guides/DIAGNOSTIC_ADAPTERS.md).
4. Feature-work coordination docs when a task belongs to an active design:
   - [`feature-work-overview.md`](docs/feature-work/feature-work-overview.md)
     for task scope, recommended ordering, and links to active plans.
   - [`benchmark-signal-hardening-backlog.md`](docs/feature-work/benchmark-signal-hardening-backlog.md)
     for measured benchmark, allocation, scaling, and profiler signals.
   - [`issue-tracker.md`](docs/feature-work/issue-tracker.md) for out-of-scope
     bugs, correctness risks, doc defects, and RCA items that should not be
     buried inside feature plans.
5. [GravitasWorldContext](src/Gravitas/Runtime/GravitasWorldContext.cs)
   and the owners for the affected dimensions.
   - [2D service](src/Gravitas/Core/2D/Services/GravitasPhysics2DService.cs)
     and [2D body](src/Gravitas/Core/2D/Bodies/SolidBody2D.cs).
   - [3D service](src/Gravitas/Core/3D/Services/GravitasPhysicsService.cs)
     and [3D body](src/Gravitas/Core/3D/Bodies/SolidBody.cs).
   - [Mixed service](src/Gravitas/Core/Mixed/GravitasMixedCollisionService.cs)
     for cross-dimensional contacts.
6. The relevant source folder in the [repository map](#repository-map).
   See [Find the code and tests](CONTRIBUTING.md#find-the-code-and-tests)
   for task-specific entry points.
7. The matching test or benchmark area under [`tests`](tests). Runtime,
   collision, partition, query, serialization, CCD, shape definition, and
   benchmark coverage should move with the behavior being changed.
8. [`src/Gravitas/Gravitas.csproj`](src/Gravitas/Gravitas.csproj),
   [`tests/Gravitas.Tests/Gravitas.Tests.csproj`](tests/Gravitas.Tests/Gravitas.Tests.csproj),
   and
   [`tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj`](tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj).

## Source Of Truth

When code, README text, generated docs, and benchmark scaffolding disagree,
prefer source, project files, tests, and workflows.

Keep these aligned whenever behavior, public API, package shape, or developer
workflow changes:

- [`README.md`](README.md)
- [`AGENTS.md`](AGENTS.md)
- [`docs/site`](docs/site) for the generated API-site configuration, landing
  content, namespace overrides, logo, repository link, and custom theme
- [`docs/site/guides`](docs/site/guides), the conceptual documentation source,
  especially when runtime ownership, host integration, collision behavior, query
  behavior, serialization/replay behavior, lifecycle order, or known runtime
  boundaries change.
- [`docs/feature-work`](docs/feature-work) when active-plan progress, deferred
  decisions, experiment results, or follow-up plans change.
- [`tests/Gravitas.Tests`](tests/Gravitas.Tests)
- [`tests/Gravitas.Benchmarks`](tests/Gravitas.Benchmarks) when performance
  claims or hot paths change.
- Relevant workflow files under [`.github/workflows`](.github/workflows).

Keep links within `docs/site/guides` repository-friendly with `.md` extensions.
The guides publish alongside the API reference. Repository Markdown is the
source of truth; there is no wiki synchronization workflow.

Keep conceptual guides and any complexity exception registers evergreen. Put
dated validation summaries, capture paths and implementation history in
feature-work records. Complexity registers must explain their rationale and
invariants on their own, without artifact references or links to feature-work or
other libraries' documentation.

## Repository Map

| Path                                                               | Purpose                                                                                                            | Notes                                                                                                                                                          |
| ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| [`src/Gravitas`](src/Gravitas)                                     | Main library project                                                                                               | Multi-targets `netstandard2.1` and `net10.0`.                                                                                                                  |
| [`src/Gravitas/Core`](src/Gravitas/Core)                           | Shared host agent interface, collider registry, and island graph helpers                                           | Start here for body and registration architecture changes.                                                                                                     |
| [Body attachments](src/Gravitas/Core/Attachments)                  | 2D and 3D attachment types, overlap history, registration and recording                                            | Start with the body's `Attachments` partial for host calls.                                                                                                     |
| [Motion](src/Gravitas/Core/Motion)                                 | Shared mobility, grounding and drag modes and quadratic drag math                                                  | The dimensional bodies integrate motion.                                                                                                                        |
| [Reconfiguration](src/Gravitas/Core/Reconfiguration)               | Shared status, blockers and compound edit results                                                                  | The body's `ColliderReconfiguration` and `CompoundEditing` partials perform the edits.                                                                          |
| [`src/Gravitas/Core/3D`](src/Gravitas/Core/3D)                     | 3D `Bodies`, simulation `Services`, and `StaticSurfaces`                                                           | Keep 3D-only behavior out of pure 2D services.                                                                                                                 |
| [`src/Gravitas/Core/2D`](src/Gravitas/Core/2D)                     | 2D `Bodies`, simulation `Services`, and `StaticSurfaces`                                                           | Keep 2D semantics first-class rather than accidental 3D projection.                                                                                            |
| [Mixed static surfaces](src/Gravitas/Core/2D/StaticSurfaces/Mixed) | Finite slab geometry for joined planar surfaces in Mixed mode                                                      | The planar surface owns the geometry. The Mixed service owns the pairs.                                                                                         |
| [`src/Gravitas/Core/Mixed`](src/Gravitas/Core/Mixed)               | Dedicated mixed 2D/3D broad-phase, pair, and response lifecycle                                                    | Mixed mode is separate from `Both` and should stay explicit.                                                                                                   |
| [`src/Gravitas/Runtime`](src/Gravitas/Runtime)                     | Explicit world context, deterministic clock, lifecycle hooks, and coroutines                                       | Start here for host integration changes.                                                                                                                       |
| [`src/Gravitas/Colliders`](src/Gravitas/Colliders)                 | 3D and 2D collider bases, primitive colliders, shape definitions, compound collider data, and physics mesh helpers | Keep authored shape data separate from runtime collider state.                                                                                                 |
| [`src/Gravitas/CollisionHandling`](src/Gravitas/CollisionHandling) | Collision detection, response, pairs, contact data                                                                 | Determinism and ordering are high risk here.                                                                                                                   |
| [`src/Gravitas/Constraints`](src/Gravitas/Constraints)             | 2D and 3D joint solvers, joint definitions, and ragdoll assembly                                                   | Each dimension groups `Joints` and `Ragdolls` separately.                                                                                                      |
| [`src/Gravitas/Queries`](src/Gravitas/Queries)                     | 2D, 3D and explicit Mixed queries, reusable buffers and result ordering                                            | Start with the query service for the dimension and follow the partial for the operation.                                                                        |
| [`src/Gravitas/Determinism`](src/Gravitas/Determinism)             | Canonical replay ordering and hashing                                                                              | Look in the owning type's `Serialization` partial for checkpoint recording and restore.                                                                         |
| [`src/Gravitas/Materials`](src/Gravitas/Materials)                 | Physics materials and combine rules                                                                                | Collision response consumes the combined material.                                                                                                              |
| [`src/Gravitas/Diagnostics`](src/Gravitas/Diagnostics)             | Context-owned diagnostic events and engine-agnostic debug draw commands                                            | Keep disabled paths allocation-free and renderer-neutral.                                                                                                      |
| [`src/Gravitas/Partitions`](src/Gravitas/Partitions)               | GridForge-backed physics partitions                                                                                | Scan-cell ownership and pooling.                                                                                                                              |
| [`src/Gravitas/Settings`](src/Gravitas/Settings)                   | Physics settings and save helpers                                                                                  | Includes frame rate and layer collision matrix behavior.                                                                                                       |
| [Collision filtering](src/Gravitas/CollisionHandling/Filtering)    | Layer identifiers, masks, and collision and trigger filtering policies                                             | Layer matrix settings live in `Settings`.                                                                                                                      |
| [`tests/Gravitas.Tests`](tests/Gravitas.Tests)                     | xUnit v3 test project                                                                                              | Covers runtime, settings, collision, partitions, queries, serialization, CCD, and authored shape behavior.                                                     |
| [`tests/Gravitas.Benchmarks`](tests/Gravitas.Benchmarks)           | BenchmarkDotNet project                                                                                            | Covers context lifecycle, registration/partitioning, simulation, queries, diagnostics, mixed broad phase, 2D, meshes, and CCD scaling.                         |
| [`docs/site`](docs/site)                                             | DocFX configuration, branded landing content, namespace overrides, and theme                                       | Generated output under `docs/site/obj` is ignored. Build with warnings as errors and preserve the logo, repository action, and local-link checks.               |
| [`docs/site/guides`](docs/site/guides)                               | User guides plus developer-facing architecture and usage notes                                                     | Keep `GETTING_STARTED.md` approachable and align deeper pages with runtime, host integration, collision, query, serialization/replay, and diagnostics changes. |

Ignore generated output when reviewing structure:

- `bin/`
- `obj/`
- `TestResults/`
- `artifacts/`
- `.vs/`
- `BenchmarkDotNet.Artifacts/`

## Runtime Architecture

The runtime uses explicit world-context ownership:

- `GravitasWorldContext` is the host-facing runtime shell. It owns the
  `GridWorld`, context settings, physical environment, deterministic clock,
  lifecycle hooks, and context-local runtime services.
- `GravitasPhysicsService` owns context-local simulated body registration,
  collider IDs, collider lookup, collision-pair pooling, active pair processing,
  and physics lifecycle phases.
- `GravitasPhysics2DService` owns pure 2D body and collider registration,
  collider IDs, 2D pair pooling, response/event processing, visualization
  transform publishing, 2D continuous-collision candidate indexing, and
  mobility-aware partition refresh plus planar grounding/support refresh for one
  context.
- `GravitasMixedCollisionService` owns the dedicated mixed 2D/3D lifecycle path,
  GridForge-backed mixed broad phase, stable 3D/2D candidate keys, awake gating,
  dynamic/kinematic/static mixed partition membership, mixed CCD target
  collection, mixed pair ownership/response dispatch, and retained
  `PhysicsMixedPartition` cleanup. `PhysicsRuntimeMode.Mixed` reaches it;
  `PhysicsRuntimeMode.Both` deliberately runs pure 2D and pure 3D side by side
  without cross-dimensional contacts.
- `GravitasCollisionService` maps exact resident voxel coverage into
  GridForge scan cells using `WorldScanCellIndex` and
  `PhysicsPartition`, using `SwiftCollections` pools and duplicate-check sets.
  Partition membership is role aware: bodyless and explicit static colliders are
  static, kinematic colliders are kinematic, and dynamic colliders remain
  dynamic regardless of their frozen solver axes.
- `GravitasCollision2DService` maps pure 2D X/Z bounds into scan cells
  through `PhysicsPartition2D`, using the internal Y=0 storage plane as
  deterministic broad-phase identity rather than physical thickness. It follows
  the same static/kinematic/dynamic partition policy as the 3D service.
- `GravitasQuery3DService` owns shared query buffers, counters and cleanup.
  Follow `Raycast` for line hits, `Sweep` for sphere and registered-source
  sweeps, and `Circle` and `Cone` for overlaps. `Batch.Sweeps` contains sweep
  batches. `Support` ranks eligible physical surfaces before compound reduction
  and shares metered traversal with `BoundedSweep`. `Batch` owns the remaining batches and common output handling.
- `GravitasQuery2DService` owns planar overlaps, circle sweeps, segment
  raycasts, batched queries and support queries.
- `GravitasQueryMixedService` owns explicit circle sweeps against 3D targets
  and sphere sweeps against 2D slabs. Trace automatic contact processing
  through `GravitasMixedCollisionService`.
- All-hit query paths should write into caller-owned hit buffers.
- `GravitasCoroutineService` owns lockstep coroutine state and context-bound
  wait instructions for one context.
- `GravitasDiagnosticSink` owns disabled-by-default diagnostic event and debug
  draw buffers for one context. It should expose deterministic data that host
  adapters can render or log without engine dependencies.
- `SolidBody` owns simulated body state: position, rotation, visual
  interpolation state, velocity, acceleration, drag, friction, grounding,
  transforms, opt-in continuous-collision mode, frame-start CCD displacement,
  and Chronicler state recording.
- `SolidBody2D` owns pure 2D body state: X/Z-projected position, scalar yaw,
  linear velocity, force integration, sleep/wake state, visualization transform
  publishing, planar grounding/support state, opt-in continuous-collision mode,
  frame-start CCD displacement, and Chronicler state recording.
- `IMatterAgent` is the host boundary. Hosts provide a `GravitasWorldContext`, a
  `FixedMathSharp.FixedTransform`, hierarchy information, and interaction state
  without tying Gravitas to a game engine.
- `LSCollider` and `LSCollider2D` primitive subclasses own shape state, bounds,
  layers, trigger/contact events, GridForge partition coordinates, and
  collision-pair references.
- `ColliderShapeDefinition`, `ColliderShapeDefinition2D`,
  `CompoundColliderPart`, and `CompoundColliderPart2D` are authored/data-only
  shape APIs. They should not own body state, context, collider IDs, partition
  coordinates, event hooks, runtime pair state, or query buffers.
- `CollisionDetection`, `CollisionResponse`, `CollisionPair`, `ContactPoint`,
  and context structs form the narrow-phase and response layer.

`StaticSurface` and `StaticSurface2D` are context-owned continuity declarations,
created by their dimensional physics services. Keep member identity,
eligibility, supplier materials and finite boundaries distinct from response
ownership. Membership is authoritative and recorded through typed links; joins
and caches are derived. Preserve atomic replacement and neighbor/supplier
invalidation. See the
[host contract](docs/site/guides/HOST_INTEGRATION.md#continuous-static-surfaces)
and
[exact geometry contract](docs/site/guides/COLLISION_PIPELINE.md#continuous-static-surfaces).

Treat this architecture as intentionally evolvable. Context ownership, collider
IDs, partition reuse, collision-pair ownership, and simulation phase ordering
are high-risk areas.

Partition membership collections are internal and scale with local membership,
not the highest context-wide collider ID. Use public role counts and sorted
caller-owned copy APIs for inspection. Preserve service-owned delta refresh,
full `WorldScanCellIndex` identity, awake synchronization and dense empty-payload
eligibility. Reserve eligibility capacity during registration; simulation-time
emptying must remain allocation-free. Payload reuse order is deterministic
dense-list order, not chronological emptying order.
Keep exact physical voxel eligibility, live wake and contact order independent
of region size. Hold sparse edit guards through the last covered role.
Exercise motion inside a region as well as across a boundary. A callback
can move a body and publish new coverage through a query before the next
contact. Check for both missed and duplicate notifications. See the
[collision broad phase](docs/site/guides/COLLISION_BROAD_PHASE.md).

Keep runtime mass mutation in the dimensional body owner: derive inertia before
publishing changed mass, invalidate contact/joint/CCD caches, and synchronize
pure and mixed awake membership without changing role or registration. Equal
mass is a no-op. Populate-existing loads bypass the waking setter and refresh
derived state and caches while retaining saved sleep. See the
[mass mutation contract](docs/site/guides/HOST_INTEGRATION.md#runtime-mass-changes).

Pure 2D and pure 3D body-relative overlap attachments use the committed body
pose and native query partitions after each step. Sample all attachments before
dispatching events. Retire overlaps when target registration ends and preserve
retained history with typed checkpoint links and canonical replay ordinals. See the
[attachment contract](docs/site/guides/HOST_INTEGRATION.md#body-relative-collider-attachments).

Keep mutable `PhysicsSettings` bound to one context, releasing ownership on
replacement/disposal. Preflight mode and mixed-thickness changes between fixed
steps before assigning configuration. Public query size admission must not cap
trusted internal CCD search padding. Explicit mixed queries in pure modes
validate active target slabs from committed admission geometry before mixed
indexing; preparation scratch is not a committed metric after a failed
transaction.

Mesh consumers must use `PhysicsMesh.GeometryFrame` and its matching
`GeometryVertices`/BVH chart. Public `Center` and rounded centered inspection
vertices do not define collision geometry. Preserve exact authored placement and
scale through admission and selection; round only final physical witnesses.
Positive diagonal scale preserves source topology. Pose changes must not rebuild
the BVH; switching between equivalent compact and source charts must rebuild it.
See the [mesh coordinate contract](docs/site/guides/COLLIDER_SHAPE_REFERENCE.md).

## Lockstep Host Lifecycle

The important contract is an engine-agnostic lockstep loop. Hosts own the outer
loop; Gravitas should expose deterministic phases that can be called from a
server, a test harness, or another simulation runner.

| Phase           | Typical host timing                                        | Gravitas expectation                                                                                                        |
| --------------- | ---------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| `Setup`         | Once per run before instance initialization                | Configure package/static defaults only. Prefer moving new state to explicit contexts instead of adding more ambient setup.  |
| `Initialize`    | Once per context/session or when an agent is unpooled      | Bind worlds, agents, bodies, colliders, settings, and pools. Do not advance simulation state here.                          |
| `GameStart`     | First simulation frame after commands can advance          | Usually a host/game-layer hook. Add a Gravitas equivalent only for a real physics invariant.                                |
| `Execute`       | When deterministic commands or network frames are received | Apply ordered input into host-owned state before `Simulate`. Gravitas runtime code should not read wall-clock input timing. |
| `Simulate`      | Fixed-rate simulation step                                 | Perform authoritative deterministic mutation only here or in `LateSimulate`.                                                |
| `LateSimulate`  | End of the same fixed-rate step                            | Process deterministic deferred queues, pair cleanup, body late simulation, and post-step bookkeeping.                       |
| `Visualize`     | Render/update frame                                        | Interpolate or publish presentation state. Do not mutate authoritative simulation state.                                    |
| `LateVisualize` | Late render/update frame                                   | Hook-only; add built-in presentation work only for a real runtime invariant.                                                |
| `UpdateGUI`     | Host UI/debug draw pass                                    | Keep this outside core physics unless it is diagnostics-only and non-authoritative.                                         |
| `Deactivate`    | Session end, object disable, or object pooling             | Release registrations and pooled runtime state so the object/context can be reused or disposed.                             |
| `Quit`          | Application shutdown                                       | Host concern. Core physics should not require application-lifetime callbacks for correctness.                               |

When changing lifecycle code, preserve the fixed-step boundary: deterministic
state changes belong in `Simulate`/`LateSimulate`, while render-frame phases are
for visualization and host-facing presentation only.

## 2D, 3D, And Mixed-Dimension Direction

Gravitas provides first-class 3D, pure 2D, and mixed 2D/3D runtime paths. The
pure 2D path uses `SolidBody2D`, `LSCollider2D`, `GravitasPhysics2DService`,
`GravitasCollision2DService`, `PhysicsPartition2D`, `ColliderShapeDefinition2D`,
`CompoundColliderPart2D`, and `LSCompoundCollider2D`. `PhysicsRuntimeMode` is a
validated bitmask: `TwoD`, `ThreeD`, `Both`, and `Mixed` are valid settings
values. `Both` runs pure 2D and pure 3D without mixed contacts; `Mixed` enables
the dedicated mixed lifecycle path. `LSCollider2D` also caches a mixed
`FixedBoundBox` using `PhysicsSettings.Mixed2DHalfThickness`, optional
per-collider `MixedHalfThicknessOverride`, and the host transform's Y position.
The mixed broad phase emits deterministic candidate keys through
`PhysicsMixedPartition`; `CollisionDetectionMixed` covers supported 3D
primitive, compound, and mesh colliders against embedded 2D circle, AABB, and
convex polygon slabs. `CollisionPairMixed` and `CollisionResponseMixed` provide
the constrained impulse model: planar X/Z impulse can move 2D bodies, while
vertical Y impulse affects only the 3D participant. Mixed diagnostics, explicit
mixed queries, slab debug draw, and mixed CCD target collection use the same
explicit dimension boundary.

When adding or redesigning dimension-sensitive behavior:

- Do not bake in permanent assumptions that all simulations are 3D, y-up, or
  XZ-ground-plane unless the API explicitly says so.
- Model 2D as first-class physics behavior, not as accidental 3D with one axis
  ignored.
- Watch for counterpart gaps between 2D, 3D, and mixed behavior. If a reasonable
  parity feature is missing, call it out and decide whether it is worth release
  scope instead of silently accepting the asymmetry.
- When extending mixed 2D/3D collision, preserve the embedding rule: finite 2D
  slabs/prisms centered on host-transform Y, dimension-tagged pair identity,
  explicit trigger/contact events, and a plane-constrained 2D impulse model.
- Keep dimensional choices explicit in public APIs and tests.
- Avoid naming that implies engine-specific behavior.

## Physics Quality Bar

Physics changes require simulation-domain judgment, not just general C#
instincts.

Prefer:

- physically explainable models for mass, inertia, impulse, torque, drag,
  friction, restitution, damping, and sleep/rest behavior.
- known collision and response algorithms adapted to deterministic fixed-point
  math when they fit the problem, rather than bespoke approximations.
- explicit units and invariants for constants and thresholds.
- stable contact ordering, pair identity, and island/partition traversal.
- correctness tests for edge cases before optimizing the same behavior.

Avoid:

- arbitrary magic constants without documentation or tests.
- silent clamping that hides unstable physics instead of fixing the model.
- visual-only corrections in runtime simulation state.
- fixes that only handle the reported example while leaving the general
  collision or integration issue unresolved.
- changes that improve one scenario by making another shape pair or dimension
  mode less physically coherent.

## Experimental Design And Evidence Bar

Gravitas may use established or novel physics designs when the evidence supports
them. It should not copy another engine merely because that engine's approach is
familiar.

Thinking outside the box is welcome when the evidence is strong. Novel
algorithms, data layouts, collision strategies, integration models, or
partition/query approaches are acceptable if they:

- preserve deterministic replay across repeated runs.
- have explicit units, invariants, ordering rules, and failure modes.
- are covered by focused unit tests for correctness and edge cases.
- are measured against a baseline with benchmarks when they touch hot paths.
- improve or preserve time complexity, allocation behavior, and physical
  coherence.
- are documented in `docs/site/guides` or a feature-work plan when the design
  changes how the system should be understood.

Do not reject a better design just because it is unusual. Do reject clever
changes that cannot be explained, tested, benchmarked, or made deterministic.
Treat feature-work plans as living context, not orders to follow blindly: if an
assumption looks weak, benchmark evidence contradicts it, or a cleaner design
needs a different phase boundary, raise that before implementing around the
problem.

## External Dependencies

The main external packages shape how this project should be changed:

- `FixedMathSharp`: use `Fixed64`, `Vector2d`, `Vector3d`, `Vector4d`,
  `FixedQuaternion`, `FixedTransform`, `Fixed3x3`, `Fixed4x4`, deterministic
  bounds, geometry primitives, and reusable barycentric product helpers such as
  `Fixed3x3.CreateBarycentricProductSums(...)`. Before hand-rolling spatial
  math, review the
  [FixedMathSharp geometry source](https://github.com/mrdav30/FixedMathSharp/tree/main/src/FixedMathSharp/Geometry),
  especially `FixedBoundBox`, `FixedBoundArea`, `BoundingSphere`,
  `BoundingFrustum`, `FixedRay`, `FixedPlane`, `ContainmentType`, and
  `FixedPlaneIntersectionType`.
- `SwiftCollections`: prefer `SwiftSlotMap`, `SwiftList`, `SwiftQueue`,
  `SwiftStack`, `SwiftHashSet`, object pools, and related low-allocation types
  in runtime or hot-path code. For broad-phase or spatial-query experiments,
  review `SwiftCollections.FixedMathSharp` first: `SwiftFixedBVH<T>`,
  `SwiftFixedOctree<T>`, `SwiftFixedSpatialHash<T>`, and `FixedBoundVolume`. The
  generic `SwiftCollections.Query` types can be useful, but avoid
  `System.Numerics`/floating-point query helpers in deterministic runtime paths.
  Use `SwiftCollections.Observable` for host-facing diagnostics or tooling only,
  not authoritative per-frame simulation paths unless tests and benchmarks prove
  the notification cost and ordering are acceptable.
- `GridForge`: use explicit `GridWorld` ownership, voxel tracing, world voxel
  identities, partitions, spatial queries, `GridTraversal`,
  `GridTraversalState`, `GridTraversalPaddingMode`, and
  `GridTopologyMetricUtility`. Do not reintroduce hidden process-global grid
  state or duplicate topology/traversal helpers in Gravitas.
- `Chronicler.Core`: use explicit `IRecordable.RecordData(...)` for runtime
  state transfer into existing host-created objects, and use Chronicler's
  `DefaultSaver` for reusable save/apply phase helpers. Recording stays in
  `Chronicler`; transports and payload editing use `Chronicler.Serialization`,
  and replay hash values/writers use `Chronicler.Hashing`.
- `MemoryPack`: standard package support only. Lean builds should avoid direct
  MemoryPack dependencies or isolate them behind `GRAVITAS_DISABLE_MEMORYPACK`
  compatible files.

### FixedMathSharp Internal Friendship Boundary

FixedMathSharp intentionally grants `InternalsVisibleTo("Gravitas")`. This is a
one-way, release-coupled internal ABI between the mathematics and physics
layers, not a general extension mechanism or a precedent for other LSF
libraries.

Use this ownership test before adding or moving code:

- FixedMathSharp owns reusable deterministic arithmetic, vectors, matrices,
  quaternions, computational geometry, exact ratios, fixed-width wide
  operations, rounding, and final materialization whose contract is meaningful
  without a physics engine.
- Gravitas owns rigid-body meaning and policy: bodies, colliders, contacts, mass
  and inertia interpretation, mobility constraints, impulses, restitution,
  friction, solver accumulation, warm starts, CCD response, and physics-specific
  failure or threshold decisions.
- If a type or method would be awkward or misleading in a general fixed-point
  math library, keep it in Gravitas and compose the existing FixedMathSharp
  internals directly. Do not move physics policy upstream to make it reusable.

Promoting a FixedMathSharp member from `private` to `internal` is appropriate
only when all of the following are true:

- Gravitas has an implemented production use, not a speculative use.
- The operation is policy-neutral math or geometry owned by FixedMathSharp.
- Its width, sign, rounding, overflow, and failure contract can be stated
  independently of bodies, colliders, contacts, or solver policy.
- The narrowest required member or focused owner is promoted; unrelated helpers
  and private state remain private.
- FixedMathSharp tests continue to verify the internal arithmetic contract, and
  Gravitas tests verify the physics semantics built on top of it.

Prefer reusing an existing internal owner, then extracting duplicated
policy-neutral math into a focused FixedMathSharp internal owner, and only then
promoting a private member. Do not add a Gravitas wide façade, copy
`Signed*`/`WideArithmetic` limb mechanics downstream, or create one-line
forwarders that only hide the real owner.

Keep `Signed192`, `Signed320`, `Signed576`, `Signed704`, `Signed832`,
`WideArithmetic`, and other FixedMathSharp internals out of Gravitas public and
protected signatures, serializable layouts, public XML documentation, and
host-facing APIs. `Gravitas.Tests` and `Gravitas.Benchmarks` must exercise them
through Gravitas-owned internal behavior; do not request additional
FixedMathSharp friendship for those assemblies.

Any consumed FixedMathSharp internal change is a coordinated compatibility event
even when neither public API changes. Update both repositories together,
validate with `UseLocalLsfStack=true`, preserve 100% reachable line, branch, and
method coverage, and rerun affected allocation and performance gates. Release
FixedMathSharp first, then validate Gravitas against the released package before
releasing Gravitas.

Do not casually replace these with standard floating-point, general-purpose
collections, or non-deterministic alternatives.

When coordinated lower-stack validation is required, use the repository's
`UseLocalLsfStack` MSBuild property and the
[serialized source build](CONTRIBUTING.md#build-with-local-lsf-sources).

```bash
dotnet test Gravitas.slnx -c Release -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -m:1 -p:BuildInParallel=false
```

This mode expects the sibling LSF repositories, including Chronicler, at the
relative locations declared in `src/Gravitas/Gravitas.csproj`. Core, tests, and
benchmarks explicitly select source Chronicler and its Lean shim.
`Directory.Build.props` centralizes evergreen per-library identities; Gravitas
uses `0.0.0-grv-local-lsf`, and all local assembly/file versions are `0.0.0.0`.
These coordinate source builds and do not change for releases. Tests also select
the source `FixedMathSharp.FluentAssertions` helper in this mode. Set
`$env:UseLocalLsfStack = 'true'` to carry local selection into child builds,
including benchmark-generated projects. Package-based restore remains the
release-validation path.

## Determinism Rules

The context composes Chronicler's `ChronicleClock`: absolute frame/phase stamps
are `long`, absolute elapsed time is `ChronicleTimestamp`, and integration steps
remain `Fixed64`. Subtract timestamps before explicitly narrowing a bounded
duration. Do not reintroduce a narrow absolute clock or reciprocal-based
duration counting. Preserve preflight exhaustion checks and reset-lifetime
invalidation for retained waits. See the clock contract in
`docs/site/guides/RUNTIME_ARCHITECTURE.md`.

Any change that affects simulation order, iteration order, rounding, collision
pair identity, partition traversal, contact generation, integration, or update
timing is high risk.

Always prefer:

- `Fixed64`, `Vector2d`, `Vector3d`, and `FixedQuaternion` over `float`,
  `double`, and `System.Numerics` in deterministic runtime logic.
- frame-based reasoning through `GravitasWorldContext.FrameRate`,
  `GravitasWorldContext.DeltaTime`, and `GravitasWorldContext.FrameCount`.
- stable and explicit ordering when traversing colliders, partitions, voxels,
  contacts, collision pairs, raycast hits, or pooled collections.
- deterministic seeds with explicit ownership for any randomness.
- host-owned `GridWorld` state over hidden ambient world lookups.

Avoid introducing:

- floating-point math in simulation logic.
- time-dependent APIs such as `DateTime.Now`, timers, or wall-clock scheduling
  in runtime code.
- iteration behavior that depends on platform-specific hash ordering.
- LINQ or iterator allocations in per-frame, per-collider, per-voxel, or
  per-contact paths.
- background threading that changes observable simulation order.

## Performance Guidance

Always prefer optimized, low time-complexity code. No band-aid solutions.

Optimization work should focus on proven hot paths and data-structure behavior,
but new runtime systems should start lean rather than assuming a later cleanup.

Likely hotspots:

- `GravitasWorldContext.Simulate`, `LateSimulate`, `Visualize`, and service
  phase ordering.
- body/collider assimilation and dessimilation in `GravitasPhysicsService`.
- GridForge partitioning in `GravitasCollisionService.PartitionObject` and
  `ClearPartitionedObject`.
- collision-pair creation, culling, notification, deactivation, and pooling.
- narrow-phase shape checks in `CollisionDetection`.
- contact resolution in `CollisionResponse`.
- raycast/circlecast candidate gathering, ordering, and filtering.
- continuous collision candidate indexing, target collection, time-of-impact
  ordering, and conservative proxy evaluation.
- mesh collider preprocessing and convex mesh limits.

Optimization rules:

- Preserve physics correctness before reducing allocations.
- Choose data structures by complexity and access pattern, not habit.
- Check FixedMathSharp geometry and `SwiftCollections.FixedMathSharp` query
  structures before creating custom bounds, ray, plane, BVH, octree, or spatial
  hash code. If existing primitives are skipped, document why they do not fit.
- For hot-path work, capture a benchmark baseline before source changes when no
  suitable artifact exists, then compare the same benchmark after the change.
  Explain why the new path is measurably better or complexity-safer.
- Pool only when lifetime and ownership are obvious and testable.
- Clear or return pooled collections on every path, including early exits.
- Avoid resize spikes in hot paths; if growth is unavoidable, make capacity
  strategy explicit and benchmark-sensitive.
- Do not broaden a hot-path refactor across unrelated systems in one change set.
- Add or update benchmarks for meaningful changes to collision dispatch,
  partitioning, raycasting, pooling, or broad-phase behavior.

For capacity work, name the gameplay workload, its tick budget, the smaller
case to protect and the larger target before tuning. Vary active population,
local density and simultaneous events separately. Measure complete steps at
both sizes, including first use, sustained tails, recovery, allocations and
replay. Report results at each size and compare cumulative gains against
the starting revision. Stop tuning a cost when the agreed budgets hold
across repeats. If attribution stalls or successive changes leave gameplay
headroom and capacity unchanged, reassess the limiting stage. Record the
evidence needed for another pass. A verified limit can close an
investigation. Keep the last passing and first stressed loads, quality,
remaining gap, owner and reopening condition in the plan. Distinguish
scripted scenario results from full host capacity. Follow the
[benchmark intake rules](docs/feature-work/benchmark-signal-hardening-backlog.md#intake-rules)
for independently actionable findings.

Check each affected stage against the reference and current HEAD. Report
physics and complete scenario tails, time left at p99 and every overrun.
Investigate lost headroom even when both builds fit. Faster totals or
next-tick recovery cannot clear a repeatable stage regression. Resolve it
or obtain explicit owner acceptance before retaining the tradeoff.

## Serialization

Serialization is explicit deterministic state-transfer infrastructure. Read
[`docs/site/guides/SERIALIZATION.md`](docs/site/guides/SERIALIZATION.md) before
changing `RecordData`, settings snapshots, load defaults, or replay tests.

Behavior defined by source:

- Runtime body and collider state use explicit Chronicler
  `IRecordable.RecordData(...)` methods.
- Chronicler populates existing host-created shells. It is not a construct from
  data object factory.
- Host bindings, `FixedMathSharp.FixedTransform` object identity, context-local
  collider IDs, service indices, partition coordinates, pair tables, query
  buffers, diagnostic buffers, delegates, lifecycle hooks, and visual
  interpolation buffers are not snapshot identity.
- Settings and layer helpers use MemoryPack attributes directly; verify the Lean
  build when touching them.
- The project has `Release` and `ReleaseLean` configurations. `ReleaseLean`
  defines `GRAVITAS_DISABLE_MEMORYPACK` and is expected to keep the same core
  physics API without built-in MemoryPack dependency.

Important rules:

- Gravitas should load into host-created runtime shells. Do not turn Chronicler
  into a construct-from-data object factory.
- Host bindings such as engine objects, renderers, and external transforms
  should remain host-owned. Serialize stable state or explicit links, not
  framework objects.
- Serialized body/collider values should be authoritative simulation state or
  shape/filter state required for deterministic continuation. Treat
  presentation-only data and runtime caches as rebuildable.
- Keep JSON and MemoryPack behavior aligned when both are supported.
- If serialized fields, defaults, or load semantics change, add tests that cover
  save, populate, and replay-continuation flows.
- When adding MemoryPack-specific code, ensure the Lean package still compiles.

## Coding Style And Documentation

Observed project conventions:

- `LangVersion` defaults to `14.0` and is overridden to `11.0` for
  `netstandard2.1`.
- `ImplicitUsings` are disabled.
- Library nullable context is enabled.
- Tests enable nullable context; benchmarks disable nullable context.
- The library emits `Gravitas.xml` beside each target assembly. The global
  analyzer configuration suppresses `CS1591` by default and `.editorconfig`
  enables it for authored C# under `src`. The compiler does not check that a
  documented member explains its results, ownership or failure modes.
- Namespace-folder matching is not enforced.
- Source files may still mix older region-heavy style with context-owned service
  code. Match nearby style for focused edits.

Contributor expectations:

- Give each file-level type or delegate in `src` an XML `<summary>` on its
  primary declaration, including internal types. Also document public nested
  types and nested types declared in their own companion files.
- Give each secondary partial declaration a `<content>` tag that describes
  the responsibility of that file. Keep the type summary on the primary
  declaration.
- Document every authored public or protected member, including operators,
  indexers and nested delegates. Give parameters, type parameters and non-void
  results their applicable XML tags. Use `value` for property contracts,
  `remarks` for ordering and lifetime, and `exception` for caller-visible
  failures. Keep internal member documentation focused on relevant invariants.
- Check inherited comments in the generated HTML, especially overrides that
  rename parameters and implementations of external interfaces. For the site
  and the other package targets, follow the [reference build](CONTRIBUTING.md#formatting-and-documentation).
- Add brief comments only where logic, invariants, or edge conditions are hard
  to infer from the code alone.
- Preserve ASCII unless the file already requires otherwise.
- Keep comments factual. Explain why the physics, ordering, or lifetime rule
  exists, not what a simple assignment does.
- Split reusable or generic infrastructure into focused files instead of burying
  it inside unrelated runtime classes.
- Prefer `SwiftCollections` over `System.Collections*` in library runtime code
  when a suitable SwiftCollections type exists. If a BCL collection is kept, the
  reason should be obvious from locality, API needs, or non-hot-path usage.
- Keep engine-specific and editor-only ideas in docs, samples, or host adapters,
  not in the core library.

### File Organization And Navigation

Give each namespace-level type/delegate its own file. Public/internal nested
types use companion files while retaining containing types, constraints,
attributes and CLR identities; private nested helpers may stay with their owner.
Authored C# files under `src` have the MIT header with the current filename.
Test and benchmark files under `tests` have no license header. Use the explicit
cleanup/check commands in [CONTRIBUTING.md](CONTRIBUTING.md); exclude generated
output and leave cleanup changes unstaged for review.

Treat `1000` lines as a soft limit. When a file approaches that size, check
whether it contains distinct responsibilities that would be easier to find
and review separately. Keep cohesive code together, even above the limit.
Avoid creating a partial for a single method just to reduce the line count.

Preferred split order:

1. Move reusable, state-independent policy or math into focused internal helper
   types in the subsystem that owns the concept.
2. Move cohesive runtime ownership into a context-owned service when it can be
   expressed through a clear API without exposing large private state bags.
3. Use partial classes for behavior that truly belongs to the same runtime type
   and depends tightly on its private authoritative state.

When using partials, keep them organized by responsibility rather than by
chronology. For dimensional counterparts such as `SolidBody` and `SolidBody2D`,
prefer partial parity (`Motion`, `Serialization`, `ContinuousCollision.*`, and
similar slices) unless the physics model is intentionally asymmetric, such as
3D-only height/visual interpolation state. Do not create a service just to avoid
a partial if the service would mostly shuttle private body state around.

For 2D/3D/mixed parity, first reuse existing types and logic whose contracts
match. Share enums, policies, filtering, validation, and algorithms at their
common owner when semantics are dimension-independent. Shared behavior must
preserve determinism, allocation guarantees, ordering, units, and mutation rules.
Keep dimension-specific code where geometry, physical state, or lifecycle
requires it. Dimensional naming or matching file structure alone does not
justify duplication. Verify shared changes through the affected 2D, 3D, and
mixed production callers.

## Testing Workflow

[`global.json`](global.json) selects the .NET 10 SDK for solution tooling. Keep
the .NET 10 runtime installed to execute the `net10.0` tests and benchmarks.

Use these baseline commands:

```bash
dotnet restore Gravitas.slnx -p:Configuration=Release
dotnet build Gravitas.slnx --configuration Release
dotnet test Gravitas.slnx --configuration Release
```

Also validate the lean package path when touching package references,
serialization, MemoryPack usage, or conditional compilation:

```bash
dotnet build Gravitas.slnx --configuration ReleaseLean
dotnet test Gravitas.slnx --configuration ReleaseLean
```

For focused test work, prefer the unit test project:

```bash
dotnet test tests/Gravitas.Tests/Gravitas.Tests.csproj --configuration Release
```

Generate the local API site from the Standard .NET 10 DLL and adjacent XML.

```bash
dotnet build src/Gravitas/Gravitas.csproj -c Release -p:CopyLocalLockFileAssemblies=true
dotnet tool restore
dotnet tool run docfx docs/site/docfx.json --warningsAsErrors
```

Important notes:

- `tests/Gravitas.Tests` contains focused runtime, settings, collision,
  partition, query, serialization, CCD, shape-definition, and mixed-dimension
  coverage. Mirror the source area being changed and add regression tests
  alongside behavior changes.
- Building the library produces NuGet packages because `GeneratePackageOnBuild`
  is enabled.
- [Build CI](.github/workflows/build-and-test.yml) builds both library targets
  and runs `Release`/`ReleaseLean` on native Windows/Linux x64/ARM64. It selects
  `UseLocalLsfStack=true` with immutable sibling source revisions on `develop`
  pushes and PRs targeting `develop`. Pushes to working branches and `main`
  use released packages with `UseLocalLsfStack=false` and no sibling checkouts.
  PR mode follows the target branch, so `develop` -> `main` validates packages. Update
  source pins deliberately as compatibility changes and release upstream
  packages before promoting to `main`; never fall back to source when package
  validation fails. Source/package NuGet caches are separated. Source restore,
  build and test commands pass `DisableTransitiveProjectReferences=true` as a
  global MSBuild property so inferred sibling references cannot lose explicit
  version metadata and compile the same output concurrently.
- Lanes retain captures once tests have run, including test failures. A failed
  build skips capture upload. The final gate still runs and fails explicitly if
  native validation did not succeed. Executed lanes retain shared replay
  observations plus actual process, SDK/runtime, source, dependency and fixture
  provenance. After successful native validation, comparison requires all eight
  lanes, checks shared expectations and directly compares raw frames and ordered
  observations. Missing, emulated or mixed source/package lanes fail the gate.
  Source captures require sibling commit IDs; package captures use an empty
  source map and compare loaded release identities. An explicit local comparator
  submatrix reports omitted lanes; do not describe it as completion of the full
  native matrix.
- Require 100% reported line, branch and executable-method coverage for the
  `Gravitas` assembly in Release and ReleaseLean. Collect the unit test project
  with its existing runsettings and run
  `.assets/scripts/assert-full-coverage.ps1` against fresh results for each
  configuration. Every native build/test lane and the Pages workflow enforce
  the same raw-count and individual-point gate. Sibling assemblies are outside
  this repository's measured scope; no-test failures and native replay gates
  remain required. See [coverage commands](CONTRIBUTING.md#coverage-gate).
- Review cyclomatic complexity above 10. Accepted exceptions justify cohesive
  methods and their invariants, never uncovered code or a coverage waiver.
  Test reachable gaps or prove and remove unreachable runtime branches; do not
  accept uncovered guards or add exclusions. See the
  [complexity register](docs/complexity-exceptions.md).
- After a successful `main` push, the
  [coverage workflow](.github/workflows/coverage.yml) enforces the same gate,
  builds DocFX with warnings as errors,
  assembles the site with the coverage report beneath `/coverage`, then
  validates required pages, local links and anchors before publishing.
  See [release validation](docs/RELEASING.md#assemble-pages).

### Replay Conformance Captures

[`SharedReplayFixtureTests`](tests/Gravitas.Tests/Determinism/SharedReplayFixtureTests.cs)
executes the full host loop against reviewed, versioned fixtures, asserting
library physics, ordered observations and supported restore continuation. Set
`GRAVITAS_REPLAY_CAPTURE_DIRECTORY` to retain each fixture's observed frames and
a separate `provenance.json` with actual process, runtime, loaded assembly and
fixture identities. Capture never rewrites shared expectations.

Set the test process environment variable `UseLocalLsfStack` to match the
build mode. [ReplayCapture](tests/Gravitas.Tests/Determinism/ReplayCapture.cs)
reads it at runtime. Passing only the MSBuild property can label a source
build as a package run. Check the first provenance record before collecting
all lanes. Compare [layout-dependent Mixed cache hashes](docs/MIGRATION.md#resolve-physics-partitions-on-the-scan-cell)
within one layout. Keep shared authoritative frames and ordered observations
as the comparison across equivalent layouts.

Supply `GRAVITAS_REPLAY_SOURCE_REVISION` and `GRAVITAS_REPLAY_SDK_VERSION` from
the executing checkout and SDK. In source mode, set
`GRAVITAS_REPLAY_DEPENDENCY_REVISIONS` to a JSON map of the full
`FixedMathSharp`, `SwiftCollections`, `GridForge` and `Chronicler` commit IDs;
package mode uses `{}`. Preserve uncommitted source snapshots separately from
commit IDs. Place captures in lane directories such as `windows-x64-Release`,
then run:

```bash
python .github/scripts/compare_replay_captures.py --captures captures --fixtures tests/Gravitas.Tests/Determinism/Fixtures
```

Default comparison requires all eight native lanes. An explicit `--lanes` list
reports omitted lanes. Compare every frame against shared expectations and
between lanes, retaining exact integers and ordered observations; JSON property
order is irrelevant. Diagnose failures before changing reviewed expectations.
When changing the comparator, validate actual captures and a copied capture with
one altered frame that must return a nonzero exit code.

## Versioning And Release Workflow

GitVersion derives release versions. Validate both the Standard and Lean
profiles using [the release procedure](docs/RELEASING.md). The repository owner
handles commits, tags, package publication, and GitHub releases unless the user
explicitly authorizes those actions.

## Benchmark Workflow

The benchmark project contains physics-specific coverage for context lifecycle,
registration/partitioning, simulation, queries, diagnostics, mesh paths,
compound colliders, 2D, mixed broad phase, and CCD scaling.

List available benchmark selections:

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll list
```

Run all benchmark groups when a broad performance pass is needed:

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all
```

On Linux/WSL, prefer running the compiled benchmark DLL through the configured
`dotnet` host instead of `dotnet run`. `dotnet run` can execute a generated
apphost that does not inherit capabilities such as `cap_sys_nice`, causing
BenchmarkDotNet to warn that it cannot raise process priority even when the
`dotnet` binary itself is configured correctly.

For optimization work, capture a baseline before changing the algorithm and
compare the same benchmark after the change. Do not treat short-run benchmark
results as canonical performance evidence.

## Test Design Expectations

The test suite covers the main runtime shell, settings, collision, partition,
query, serialization, shape-definition, CCD, 2D, and mixed-dimension paths. New
tests should keep building the foundation for deterministic physics behavior.
Exercise `src` code for coverage and meaningful library behavior. Avoid separate
suites that only test fixture parsers, capture writers or assertion helpers.
Conformance and lifecycle tests should assert observable runtime behavior;
validate CI tooling with actual results and focused failure probes.

Prioritize tests for:

- `GravitasWorldContext` setup, frame count, fixed delta time, settings, service
  ownership, and reset behavior.
- `GravitasPhysicsService` assimilation, dessimilation, collider lookup, pair
  ownership, and reset behavior.
- `SolidBody` and `SolidBody2D` force integration, velocity changes,
  drag/friction or material response, grounding/support, rotation, transform
  helpers, rest state, and serialization.
- collider bounds, local/world transforms, layer filtering, trigger/contact
  events, parent/child collision exclusion, and partition lifecycle.
- authored `ColliderShapeDefinition` and `ColliderShapeDefinition2D` data,
  compound part transforms, and runtime materialization boundaries.
- collision detection for every supported shape pair, including edge-touching,
  full overlap, separated, degenerate, and rotated cases.
- collision response invariants such as conservation expectations, restitution,
  explicit static bodies, kinematic bodies, translation-frozen angular-only
  dynamic bodies, fully locked dynamic bodies, and angular effects.
- GridForge partition interactions, voxel snapping, static/kinematic/dynamic
  membership, partition reuse, and stale partition cleanup.
- raycast/circlecast ordering and filtering.
- continuous collision behavior for static targets, kinematic targets, dynamic
  targets, 2D, 3D, mixed pairs, conservative proxies, and candidate scaling.
- serialization round trips and populate-existing-instance semantics.
- deterministic replay: same initial state and inputs must produce the same
  state across repeated runs.

Use fixed-point expected values. Avoid fuzzy assertions unless the tolerance is
itself deterministic, documented, and justified by the algorithm.

For collision changes, make equivalent-shape and whole-shape checks standard:

- Compare equivalent representations where supported, such as a sphere and a
  zero-core capsule, including classification, every retained contact, matched
  anchors, depth, normal and reversed input order.
- Verify that the reported exit moves the complete shape to touching, with
  separation just beyond it; anchor distance alone does not prove clearance.
- Exercise containment, exterior overlap, real boundaries, coherent winding
  reversal, transformed/scaled geometry and disconnected overlap regions when
  relevant. Preserve explicit volume-versus-surface and dimensional contracts.
- Check observable response through `Simulate` plus `LateSimulate`, not only
  direct narrow-phase results. Execution coverage complements these physical
  invariants; it does not replace them.

## Recommended Change Workflow

For both humans and AI agents, use this order:

1. Read the relevant docs, source files, and project files.
2. Read the active feature-work plan when the change belongs to an active
   design, and treat it as a living context guide.
3. Identify deterministic invariants, simulation phase effects, global/static
   state, and pooling ownership.
4. For hot-path optimization work, capture a benchmark baseline before source
   changes if a relevant artifact does not already exist.
5. Decide whether the design should be preserved or intentionally changed.
   Preserve public compatibility unless the task permits a breaking redesign.
6. Review large files for cohesive splits using the
   [file organization guidance](#file-organization-and-navigation).
7. Add or update focused tests that pin the intended behavior.
8. Make the smallest coherent code change that solves the real issue.
9. Add XML docs or clarifying comments while the code is open.
10. Run focused tests or at least compile the affected project.
11. Run the full `Release` suite before closing behavior work.
12. Run `ReleaseLean` validation when package shape, serialization, or
    MemoryPack-related code changed.
13. Update `docs/site/guides`, `docs/feature-work`, `README.md`, benchmark docs,
    or workflow docs if public behavior, developer workflow, system
    architecture, collision behavior, query behavior, progress, or follow-up
    context changed.

## Guidance For AI Agents

If you are an automated coding agent working in this repository:

- When explicitly authorized to create a working branch, isolate the work
  around one objective. Record the starting commit, sibling revisions
  and exit criteria. Validate unreleased dependencies with the
  [serialized source build](CONTRIBUTING.md#build-with-local-lsf-sources).
  Keep local checkpoint commits limited to verified changes when explicitly
  authorized. Leave unrelated work and the owner's index intact.
- Continue through routine checkpoints and present the cumulative comparison
  for owner review at objective completion. Escalate consequential contract
  changes, unresolved regressions and blockers as they arise.
- Do not trust high-level docs blindly; validate against code, project files,
  and tests.
- Do not broaden scope from one subsystem into another unless the change truly
  requires it.
- Do not blindly agree with a feature-work plan or prior note. If evidence,
  benchmarks, or API shape point to a better design, explain the tradeoff and
  adjust the plan with the user.
- Use an independent subagent before every code-change handoff to the owner.
  Review the full commit range and all pending changes, including new files
  and coordinated sibling changes, for duplication, speculative code and
  retirement opportunities. Verify findings against actual callers before
  simplifying.
- Call out scope-adjacent issues, missing 2D/3D/mixed counterparts, and future
  hardening risks when you notice them. If they are not fixed immediately,
  capture them in the appropriate feature-work plan, benchmark backlog, or issue
  tracker so they do not get lost.
- Call out any build or test failures explicitly, with exact file references.
- Treat context ownership, collider IDs, collision-pair ownership, partition
  reuse, pooled collections, settings, frame ordering, and GridForge world
  ownership as high-risk areas.
- Treat static/kinematic/dynamic partition membership and CCD candidate
  collection as high-risk areas; changes here can silently alter collision
  correctness and scaling.
- Treat serialization boundaries and load semantics as high-risk areas. Avoid
  silently broadening populate-existing-instance loads into construct-from-data
  behavior.
- Prefer focused redesigns with tests over patches that preserve flawed
  behavior.
- Keep files navigable. If a touched file is near or above `1000` lines,
  consider a focused helper, context-owned service, or responsibility-based
  partial split as part of the same change.
- For performance work, benchmark before changing hot-path code when no suitable
  artifact exists, then rerun the same benchmark after the change.
- Use `UseLocalLsfStack=true` for coordinated sibling-repository validation
  instead of editing project references by hand.
- Do not stage, commit, tag, push, open a pull request, merge, update CI
  pins, publish packages or create GitHub releases unless explicitly requested.
  Permission for local commits does not extend to publishing or merging.
- If you change a public API or behavior, update tests and docs in the same
  pass.
- Keep the root README concise and product-focused. Put installation, benefits,
  a small accurate example, and documentation routes there; move architecture,
  lifecycle, and subsystem detail into `docs/site/guides` or the API reference.
- If you change runtime architecture, host integration, collision flow, query
  behavior, lifecycle order, or known runtime boundaries, update the matching
  page under `docs/site/guides`.
- If you add comments, comment the invariant or reason, not the syntax.
- Do not leave generic helpers buried inside unrelated classes when they can
  stand alone as reusable support types.
- Reach for `SwiftCollections` first before introducing `System.Collections`,
  `System.Collections.Generic`, or `System.Collections.Concurrent` into library
  runtime code.

## Guidance For Human Contributors

Local consistency matters, and clean redesigns are welcome when the task permits
an intentional breaking change that improves the physics foundation.

Prefer:

- mirror source/test naming when adding files.
- focused patches over broad folder-wide rewrites.
- release-mode verification for simulation behavior.
- explicit notes about units, coordinate systems, body dimensionality, and
  collision assumptions.
- documenting any deliberate divergence from real-world physics.

Be especially careful when changing:

- frame rate, delta time, and accumulation behavior.
- collider ID allocation and reuse.
- collision pair activation, culling, and deactivation.
- partition ownership and GridForge voxel lookups.
- transform, scale, rotation, and bounds calculations.
- force, impulse, torque, drag, friction, and restitution logic.
- line/ray/circle query ordering.
- 2D/3D dimension assumptions.
- code guarded by `GRAVITAS_DISABLE_MEMORYPACK` or `#if DEBUG`.

## Shared Diagnostics Ownership

Use the independent `Chronicler.Diagnostics` package for diagnostic channels,
lazy logging handlers, and `ChronicleGuard` guards. It does not depend on
`Chronicler.Core`. Keep library-specific channels, formatters, and logger
facades in their owning library. `UseLocalLsfStack=true` selects the sibling
diagnostics project; standard and Lean builds use the same diagnostics package.

Use `ChronicleAssert.That` for internal Debug invariants. Keep required solver
work, geometry generation and cursor updates outside conditional calls. Guard
assertion-only scans and setup with `#if DEBUG`. Keep public input checks and
runtime failures active in both release profiles. Hosts own assertion routing.
