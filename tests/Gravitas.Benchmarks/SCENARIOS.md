# Gravitas Benchmark Scenarios

This project provides BenchmarkDotNet coverage for Gravitas physics hot paths.
Its alias runner and deterministic fixtures cover context lifecycle,
registration/partitioning, simulation, query services, replay hashing, and
diagnostics.

`planar-ccd-frame` measures 1/32/128 independent pairs of opposing dynamic
circles in uniform and clustered-X layouts. Each invocation includes reset
commands, `Simulate`, `LateSimulate`, and an overlap/raycast of the designated
first pair. Setup checks repeated collisions against analytic stopping
positions, zero final velocities and ordered physical hits. The one-second step
is an analytic fixture, not a recommended host rate. The one-pair layouts share
actor geometry but have different grid extents. These are reset-and-collide
scenario frames, not evolving-world, connected-island or persistent-index
measurements.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll planar-ccd-frame --filter '*' --exporters json
```

`MixedEmptyDimensionBenchmarks` measures a complete `Simulate`/`LateSimulate`
step with 64 sleeping movers and 64 static floors in one dimension. Automatic
grounding crosses a physical gap, so support comes from queries rather than
contact manifolds. Both 3D-only and 2D-only populations run in their pure mode
and in Mixed mode. Setup and cleanup check stable supported sleep and an empty
opposite-dimensional registry. Run with
`--filter '*MixedEmptyDimensionBenchmarks*'`.

`curved-prism-contact` includes separated and penetrating cone/cylinder pairs,
plus exactly touching cone apex, cone generator and horizontal cylinder side.
The touching fixtures validate zero depth, normal orientation and coincident
finite witnesses in setup. An exactly representable rotation preserves the
cylinder's horizontal axis through transform preparation, keeping its supporting
plane exact. Contained sphere and positive-core capsule controls require depth
`3/4`, a Down normal and finite paired witnesses for their nearest upward exit.
Run all fourteen cases together when comparing contact optimizations so touching
gains, containment and penetrating/separated controls remain visible.

The off-center crossing capsule and contained sphere opposing-face cases require
finite paired supports in setup: shared capsule/prism tangential coordinates,
the sphere's opposing prism face, and exact normal-times-depth displacement. The
sphere horizontal-rim case additionally checks the finite edge point, diagonal
normal and nearest-even rounded depth `2-sqrt(2)`.

`body-motion-type-transition` also measures registered 2D/3D mass changes. Each
`ChangeMass` invocation assigns `0`, `2`, then `1` kilogram, including inertia
refresh, cache/CCD invalidation, and awake membership synchronization. These
timings represent the complete three-assignment mutation cycle.

`static-population-refresh` isolates unchanged static population from local
contact density. One frictionless circle or sphere crosses a 16-unit floor; the
64-static rows add 63 remote loaded two-unit pieces in the same world bounds as
the one-static rows. Bodyless and explicit-static owners are compared in pure
2D, pure 3D and mixed mode (a spatial sphere against planar slabs). `FullStep`
reports one complete frame from a 64-frame invocation at 16 Hz, including the
drive, `Simulate`, `LateSimulate` and physical assertions. `RefreshStaticShapes`
reports one pass over all static colliders, without the moving-body step. No
static surface membership is declared.

`joined-static-surface-mixed-simulation` measures one moving circle, stadium or
polygon against a vertical 3D wall represented by one continuous mesh or 2/16/64
joined pieces. All layouts cover the same 16-unit wall. Each invocation runs 64
complete host frames at 16 Hz, with inward planar impulses and driven seam
crossings; setup and every frame verify preserved tangential velocity.
`OperationsPerInvoke` reports time/allocation per complete frame. A horizontal
floor alone would not exercise a 2D participant's planar mixed response.

`joined-static-solid-mixed-simulation` covers the reverse direction: one moving
3D primitive, closed convex hull, open convex patch or nonconvex mesh against a
continuous embedded 2D wall or 2/16/64 declared pieces of the same wall.
`Shape=OpenMesh, Layout=Continuous` isolates ordinary certified patch/prism
contact; `ConcaveMesh` retains the general nonconvex surface path. It uses the
same 64-frame, 16 Hz host loop, inward impulses and tangential-velocity guard.
Values are per complete frame; these fixtures measure contact lifecycle cost
rather than game capacity.

`convex-mesh-cylinder-containment` measures one complete 16 Hz host step with
one moving cylinder or sphere and one closed convex cube. Each invocation resets
the body to its fixture position, then calls `Simulate` and `LateSimulate`.
Contained, exterior-overlap and separated-cylinder cases plus a contained sphere
distinguish whole-hull containment, exterior surface response and separated
controls. Values are per reset-and-step invocation.

`convex-mesh-curved-slab-containment` measures the corresponding mixed path: one
planar mover and one bodyless closed convex cube, with circle, zero-core
capsule, aligned positive-core capsule and yawed positive-core capsule cases.
Odd authored vertices with odd source scale also exercise the affine path.
Exterior and separated controls retain the surface path. Every invocation resets
position and runs both host phases. Compare identical geometry and
classifications across revisions; a baseline that misses the contained contact
performs different work. The
[mixed containment closeout](../../docs/feature-work/done/2026-10-30-mixed-curved-slab-containment-closeout.md)
and
[cylinder containment closeout](../../docs/feature-work/done/2026-10-30-convex-mesh-cylinder-containment-closeout.md)
retain the implementation history.

## Rotational CCD spacing

`rotational-ccd-spacing` measures 64 continuous circles or spheres on
four rows of 16 points. Each has radius ½ and spins at 1 rad/s about
a pivot one unit to the right of its initial center. With `ShiftOrigin`
off, the mass center moves right in local coordinates. With it on, the
body origin moves right and the shape offset moves left. Both describe
the same physical orbit.

`SpacingHundredths` sets the pitch on both axes. The cases include dense
and separated controls and samples around the two dynamic candidate
cutoffs. Each iteration creates a world, runs one initial step and 40
warmups, then measures 96 complete Simulate and LateSimulate steps at
32 Hz. BenchmarkDotNet reports time per step. Resetting between blocks
keeps the orbital phase fixed. First-use partition growth can still
occur inside a block. The [spacing sweep](../../docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-053)
records candidate counts from separate instrumentation.

```powershell
$env:DOTNET_TieredCompilation = '0'
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll rotational-ccd-spacing --filter '*'
```

## Requirements

- The SDK selected by the repository's `global.json`
- .NET 10 runtime for the `net10.0` benchmark executable
- `Release` configuration for meaningful measurements

Avoid measuring `Debug` builds except when diagnosing benchmark setup failures.

## Running

Build the benchmark runner first, then execute the compiled DLL through the
configured `dotnet` host:

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0
```

On Linux/WSL this avoids `dotnet run` launching a generated apphost that does
not inherit capabilities such as `cap_sys_nice`. When the `dotnet` host is
configured for elevated process priority, run the built DLL so BenchmarkDotNet
can use that capability.

### List available benchmark selections

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll list
```

### Run all benchmarks

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all
```

### Run a selection by alias

Aliases are derived from benchmark class names. `Benchmarks` or `Benchmark` is
stripped, and the remaining words are joined with `-`.

For a class named `CollisionDetectionBenchmarks`, the selection alias is
`collision-detection`:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll collision-detection
```

Multiple aliases can run together:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll collision-detection collision-partition
```

### Forward BenchmarkDotNet arguments

Arguments after the selection are forwarded to BenchmarkDotNet:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all --list flat
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll collision-detection --filter "*Sphere*"
```

The launcher returns nonzero for malformed arguments, unmatched filters,
critical validation errors, build failures, and reported child executions with
missing workload results or nonzero exits. Successful earlier launches do not
hide later failures. Valid help, list, version and information commands return
zero. Retain the complete logs when interpreting measurements; the exit code
checks the results exposed by BenchmarkDotNet, not unreported diagnoser work.

### Coordinated source-stack builds

When validating unreleased sibling libraries, build the runner explicitly in
source mode:

```powershell
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0 -p:UseLocalLsfStack=true -p:DisableTransitiveProjectReferences=true -p:BuildInParallel=false -m:1
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll world-context --filter '*RunEmptySimulationFrame*' --job Dry
```

The compiled runner carries source mode into generated benchmark builds,
disables implicit transitive project references that bypass the explicitly
versioned source edges, and serializes those project builds. No launch-time
environment variable is required. Generated jobs retain the runner's build
configuration: to check Lean, replace `Release` with `ReleaseLean` in both
commands. CLI job choices such as `Dry` still apply. Dry runs validate
execution, not throughput. Package mode remains the default and is a separate
release gate.

For ordinary .NET 10 jobs and explicit `--runtimes net10.0`, the generated host
uses the project path recorded when the runner was built. Archived projects with
the same name therefore do not affect discovery. Source mode also supplies
explicit compile/runtime references to the dependencies resolved by the runner,
while retaining the versioned source graph and stock SDK/JIT validation. `--cli`
and `--packages` retain their normal meanings. In-process, CoreRun and other
explicitly selected runtime toolchains remain under BenchmarkDotNet's control,
including their own project-discovery behavior. Rebuild the runner after
relocating its source project.

### Fast development check

Use BenchmarkDotNet's short in-process job for quick local smoke runs. This
verifies benchmark code compiles and produces plausible output without a full
run:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all -j Short -i
```

Do not treat short-run numbers as canonical measurements.

### Single formation at 32 Hz

Build Release and run each command in a fresh process. Each accepts no
arguments. Set `DOTNET_TieredCompilation=0` for comparisons and optionally
`GRAVITAS_STRATEGY_FRAME_CSV=1` to append chronological frame data.

```shell
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-formation-2d
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-formation-3d
```

`formation-2d-256-v1` and `formation-3d-256-v1` move one 16 × 16 formation
through a 20-unit opening. Start asleep at pitch 2, centered on X = −16,
front rank at Z = 0 and rear at −30. In slot order, left to right then front
to back, apply a horizontal impulse to reach the next slot in one step.
The route is scripted, with no random input or pathfinding. Bodies advance
through physics. The gate tests controlled compression without unit blocking.

| Frames | Orders and checks |
| --- | --- |
| 1–32 | Same population asleep. Exclude frames 1–8 from timing summaries. |
| 33–64 | Wake all 256 on 33 and march east at 16 units/s to center X = 0. |
| 65–96 | Turn north and narrow from width 31 to 19.75 including radii. |
| 97–192 | Slow each rank from 16 to 10 units/s over Z = 16…26, then resume. Check wall clearance and count units overlapping the gate depth. All must clear. |
| 193–225 | Halt on 193, then restore pitch 2 at fixed Z. Check opposite corners (−15, 58) and (15, 28). |
| 226–289 | Brake on 226, release control and allow sleep. Verify rest throughout 258–289. |

Use unit mass, radius ½, sleep enabled, six discrete solver passes, speed
limit 32, zero damping and air density. The rectangular grid spans X = −48…48,
Z = −40…72. Static walls occupy X = ±10…42 on either side of the opening,
Z = 17…25. Units are on layer 0 and scenery on layer 1.

- **2D** uses circles and axis-aligned boxes with default materials, zero
  gravity and 8 × 1 × 8 cells on the storage plane.
- **3D** uses frictionless spheres and boxes, gravity 9.8, manual grounding
  and 8 × 4 × 8 cells over Y = −4…8. The floor spans X = ±44 and Z = −36…68
  with top at Y = 0. Walls rise to Y = 4. Leave vertical motion to physics.
  Require centers within 1/16 of Y = ½ and a current floor contact for
  every awake actor.

Every eighth step run two layer-0 circle overlaps after physics, projected
on X/Z in 3D. Radius 1 at the first four neighbors' midpoint must return
slots 0, 1, 16, 17 in order. Radius ¼ at 1½ units right of slot 0 must
return only slot 1. Two fresh untimed runs check all positions, horizontal
motion, route milestones, work counts, state and ordered query hashes.
A third run times commands through queries, including a nested physics
window for `Simulate` and `LateSimulate`. Check ordered queries and the
terminal observation outside timing. Frame work counts come from replay.
The CSV `pairs` field counts planar broad-phase candidates or current
spatial floor contacts. These measure different work.

Read the 10 ms physics cap and 31.25 ms scenario ceiling separately.
The report flags nearest-rank p99 overruns, counts individual misses and
streaks, and carries scenario backlog across stage boundaries. A budget
miss is a measurement. Failed replay or physical checks fail the command.
Setup, validation, reporting and downstream host work are excluded.
See the [budget contract](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#budget-contract)
before interpreting a short run as capacity evidence.

### Formation scale and mass wake-up

Use the [single formation](#single-formation-at-32-hz) build, process
settings and timing conventions. These commands take four required
arguments. Use one fresh process per combination.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
dotnet $dll scale-formation-2d 256 shared mass 8
dotnet $dll scale-formation-3d 1024 shared cohorts 16
```

| Argument | Choices | What changes |
| --- | --- | --- |
| Units | `256`, `512`, `1024`, `2048` | Eight ranks grow sideways. Grid half-width is population / 8 + 48. |
| Layout | `shared`, `narrow`, `dense`, `split` | One opening at pitch 2, 16 ranks at half frontage, lateral pitch 1.25, or four equal groups with separate openings. |
| Wake | `mass`, `cohorts` | Start all files together or add one quarter of each rank per tick over four ticks, left to right. |
| X/Z cell size | `8` in 2D, `8` or `16` in 3D | Keep the Y grid, floor and authored movement fixed for the same population. |

Each opening spans the file count per group times lateral pitch. The
16-unit-wide dividers and outer walls run from Z = 1 to 5. The spatial
floor extends to four units inside each X bound, with Z = −38…66. The
opening scales with frontage so units can travel abreast. The narrower
layout doubles rank depth. All layouts have two units between ranks
before entry. No random inputs, runtime pathfinding or combat.

After eight warmups, perform three traversals in one world. The first
uses actors registered before timing. For the second, reset the sleeping
actors to their start positions and put them back to sleep. For the third,
retire all actors, verify zero registered dynamic bodies and create fresh
sleeping actors. The entry tick includes reset or retirement and respawn
in scenario time. Measure these costs separately from the following wake.

- Each traversal starts with eight quiet ticks including entry. Wake
  on tick 1 of the orders. Early files advance ¼ unit per tick and
  all reach Z = −6 in the front rank on tick 4. Individual wake costs
  are visible in the CSV. The wake summary covers all four ticks.
- March at 32 units/s for six ticks. The speed limit of 40 leaves room
  for vertical motion under gravity. Each rank then slows to 24 units/s
  for eight ticks across Z = 0…6 and resumes full speed. The first rank
  clears on order tick 18. One rank must clear every two ticks thereafter.
  Brake one tick after the rear clears, then verify natural sleep and
  eight recovered ticks. A traversal takes 64 ticks, or 80 for narrow.
- Verify actual horizontal motion and each actor's position, opening
  clearance, selection and targeting in every traversal. Respawn can
  change the collider IDs that break query ties. The report counts
  units overlapping the gate depth, fully cleared units, and passage
  ticks with stopped actors. Occupancy is reported per opening as well
  as across the whole formation. A stalled rank fails the movement check.

Use `GRAVITAS_STRATEGY_FRAME_CSV=1` for frame data. Backlog continues
across traversals. Positive final debt means recovery was incomplete.
The [scale measurements](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-3)
distinguish this controlled flow from contested movement.

### Unit-world 3D reference

Use the [coordinated Release build](#coordinated-source-stack-builds) and
a fresh process for each run. These v1 workloads use shared scan-cell partitions with **1 × 1 × 1 world units** per rectangular voxel.
The scan-cell edge stays at eight voxel addresses. Compare physical traces
against the voxel reference at `e009af32`. Partition counts describe regions. Allow memory for the
dense grid and large static floors. Start with 32 movers.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
dotnet $dll unit-world-3d 32
dotnet $dll unit-world-3d 512
dotnet $dll unit-world-3d 1024
dotnet $dll unit-world-3d distributed
```

The numeric cases run the [shared opening and mass wake](#formation-scale-and-mass-wake-up)
at 32 Hz for 200 ticks. Compare 512 and 1,024 with
`scale-formation-3d <count> shared mass 8`. The distributed case runs the
[four-region strategy](#opt-in-evolving-3d-strategy-workload) at 60 Hz for
96 ticks. Compare with `verify-strategy-3d 1024 8`. Those controls use
8 × 4 × 8 voxels at the same snapped bounds. Repeat the distributed case
with [the strategy soak](#opt-in-evolving-strategy-soak) to include actor
replacement, rearming and recovery.

Two untimed runs compare every observed tick. The measured run checks
scheduled queries and the final observation. Replay traces include the
workload ID. Compare traces within a workload. Changing physical resolution
can also change which sleeping bodies receive contact updates. Grid and
initial floor registration precede the timed frames.

### Opposing armies and melee at 32 Hz

Use the [coordinated Release build](#coordinated-source-stack-builds)
to include the bounded scratch clearing in the develop pins. Keep package
results separate. Run one configuration per process.

```powershell
$env:DOTNET_TieredCompilation = '0'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
dotnet $dll melee-2d 256 shared sync
dotnet $dll melee-3d 256 split sync
dotnet $dll melee-3d 256 narrow sync
dotnet $dll melee-3d 256 shared spread
dotnet $dll melee-3d 256 shared track
```

Choose `128`, `256`, `512` or `1024` total units. Each side registers
front rank first, left to right. Both teams receive the same orders,
mirrored across Z = 0. Use unit mass, radius ½, frictionless circles or
spheres, six discrete passes, speed limit 32, zero damping and air density.
The grid spans X = ±(population / 8 + 40), Z = ±16 with 8-unit cells.
The 3D grid spans Y = −4…8 with 4-unit cells. Gravity is 9.8 and a
frictionless floor covers Z = ±14 to two units inside each X edge.
Awake spheres must retain support. No gravity in 2D.

| Layout | Frontage and contact checks |
| --- | --- |
| `shared` | Two ranks per army. All actors must form one connected component. |
| `split` | Translate four equal strips by −24, −8, +8 and +24 on X. Require four separate connected fights. The seams remove 12 lateral contacts and 12 hits per full scan. |
| `narrow` | Four ranks per army on half the frontage. Rear ranks press but cannot reach enemies. |

After eight sleeping ticks, approach on 9–16. On 17–33 command slightly
overlapping slots via horizontal impulses. Opposing files press by 1/32
unit, adjacent ranks by 1/128 and adjacent files by 1/4,096. Every front
unit must touch its opposite and be pushed back from its requested slot.
Withdraw on 34–41, brake on 42 and release control. Require exact home
positions from 41 onward and eight quiet ticks on 58–65. No teleports,
random inputs, damage, deaths or AI.

Use batched X/Z circle overlaps against the enemy layer on 18–33.
A radius of 1⅝ plus the target radius reaches the two nearest ranks.
Choose the first hit in native order. Verify the expected file, full
membership, unique hits and total successful strikes. A strike records
target selection only. All modes give each eligible unit four strikes.

- `sync` scans and strikes together on 18, 22, 26 and 30.
- `spread` scans and strikes every fourth file per tick in rotation.
- `track` scans everyone every tick and strikes on the `sync` schedule.

Two fresh runs check every frame's replay hash, contact counts and ordered
hit trace. A third measures the [formation windows](#single-formation-at-32-hz)
and checks the same query trace and terminal state. Scenario time includes
commands, scans and target selection. CSV motion counts changed X/Z positions.
Contacts count current actor pairs, including allies, and exclude the floor.
Engaged counts distinct opposing endpoints. Largest counts actors linked
by any current actor contacts. Depth is peak manifold penetration, residual
is peak committed overlap of those pairs and displacement is the largest
horizontal correction from a requested pressure slot. Reject residual over
1/16 unit or displacement over 1/8. See the
[encounter results](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-4).

### Projectile volleys at 32 Hz

Use the [coordinated Release build](#coordinated-source-stack-builds).
Each command runs in a fresh process. For example, compare a synchronized
128-shot launch with four groups of 32 and the same march without fire.

```powershell
$env:DOTNET_TieredCompilation = '0'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
dotnet $dll volley-2d control
dotnet $dll volley-2d 128 sync continuous
dotnet $dll volley-2d 128 spread continuous
dotnet $dll volley-3d control
dotnet $dll volley-3d 512 sync auto
dotnet $dll volley-3d 1024 spread continuous
```

Choose `volley-2d` or `volley-3d`. Supply either `control` alone or a
count (`128`, `512`, `1024`), schedule (`sync`, `spread`) and policy
(`continuous`, `auto`, `discrete`). Exit 1 indicates invalid arguments.
A failed quality check exits 2 before publishing timings. Use `discrete`
as a negative control. Four units per tick can clear the entire target.

**Background load.** Use the first two traversals of the
[256-unit shared formation](#formation-scale-and-mass-wake-up), mass
wake, 8-unit cells and six solver passes. Keep the same movement, support
checks and two ordered overlap queries every eighth tick. Raise the speed
limit to 1,024 in all runs. Add a separate firing range in the same world
ahead of the march. The no-fire run keeps the range, movers and commands.
The shots do not hit the marching actors. There is no AI, damage or host
combat processing beyond recording contact entries.

**Range.** Fire unit-mass frictionless circles or spheres of radius 1/32
from Z = 36 toward +Z at 128 units/s. Gravity scale is zero. Spatial shots
fly at Y = 4. Shots on layer 2 ignore each other. Layer 1 targets occupy
three of every four columns. There are 128 columns at unit pitch centered
on X = −63.5 through 63.5. Slot `i` uses column `17i mod 128`. At the largest
count, eight shots share each column at pitch 1/16. Each target spans
3/4 unit across X and one unit in Y in 3D.

| Column modulo 4 | Expected outcome |
| --- | --- |
| 0 | Stop at Z = 49.96875 against a stationary box. |
| 1 | Stop at the same depth against a kinematic box moving sideways between X offsets ±1/16 each tick. |
| 2 | Stop at Z = 48.96875 against a 1/4-unit plate. The box behind it must receive no hit. |
| 3 | Reach Z = 52 at launch velocity without touching anything. |

The boxes span Z = 50…51. Lateral movement keeps each shot inside the
face throughout the step. This exercises moving targets but cannot prove
interpolation for a target that crosses the firing line between samples.

**Schedule.** After eight warmup ticks, measure frames 9–136. Compare the
same 20 ticks on both passages (27–46 and 91–110). In the first window
`sync` fires all shots on 27. `spread` fires equal groups on 27, 32, 37 and
42. Each group advances on its spawn tick, flies two more ticks, reaches
the target or miss plane on the fourth and deactivates on the fifth. Add
64 to repeat with the same body and collider objects after retirement.
The new registration can receive a different numeric ID.

**Verification.** Two fresh runs check each frame's authoritative hash,
formation, projectile motion, callbacks and work counts. The timed run
checks ordered queries, shot results, work and terminal state. Require
one contact entry from the expected target and zero final velocity per
hit. Auto and continuous hits take one time-of-impact iteration, clean
flight and misses take zero. Reject body or island limit stops. The
order hash records contact notification order after CCD, independent
of the physical time of impact. Compare traces within each configuration.

Read [both timing windows](#single-formation-at-32-hz) for each stage,
including first registration and repeated reuse. Scenario time includes
commands, spawning and retirement. CSV `live` includes the impact tick,
`peak_dynamic` is the maximum dynamic membership of any scan cell touched
by a live projectile, and `pairs` counts all planar broad-phase candidates
or spatial formation-floor touches. Hits count projectile entries only.
The untimed heap samples at 8, 72 and 136 cover the whole managed process
after forced collection with the scene alive. See the
[volley results](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-5).

### Multiplayer action arena at 60 Hz

Run scripted combat inside one world with the Release driver. The two
layouts keep player inputs, shot distances, cooldowns and grid settings
fixed. The objective layout packs more players into the capture zone
and into each other's sensing range.

```powershell
$env:DOTNET_TieredCompilation = '0'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
dotnet $dll arena-3d 64 dispersed
dotnet $dll arena-3d 128 objective
dotnet $dll arena-2d 64 dispersed
dotnet $dll arena-2d 128 objective
```

Use `arena-3d` or `arena-2d`, then `16`, `32`, `64` or `128` players and
`dispersed` or `objective`. Each command runs in a fresh process.
Bad arguments return 1. A failed quality check returns 2 before the
timing report. A budget miss appears in the report and leaves the
workload available for profiling.

**Map and roles.** The X/Z grid covers −72 to 72 in 8-unit cells.
Spatial Y spans −4 to 8 in 4-unit cells. Eight opposing pairs per row
start four units apart along Z. Pair centers are 16 units apart on
both axes when dispersed, 2 along X and 8 along Z at the objective.
The centered 15.75 by 16 capture trigger counts overlapping players
every tick. Compare its ordered stay events against live poses.
There are no random inputs, attachments, joints or Mixed contacts.

Players are unit-mass, frictionless spheres or circles of radius 0.5.
The two teams use layers 0 and 3. Each live player makes a physical
support probe and an enemy-only radius-4.25 overlap after every step.
The spatial sphere checks for a floor up to 0.25 below it under 9.8
units/s² gravity. Top-down circles check for rear cover within 0.5
along Z, with zero gravity. The supporting geometry on layer 1 adds
one 136 by 2 by 136 floor or two 136 by 0.5 rails per row.
Layer 4 holds the bodyless capture trigger. Support and sight use
separate filters. Sensors retain all hits in reusable buffers.

**Schedule.** Run eight warmup ticks, then two one-second rounds.
The first round starts at frame 9 and the second at 69. Both teams
strafe at 3 units/s, reverse after 30 ticks and dash at 9 units/s
for the first four ticks in each direction. They turn to face each
other for the two flight ticks. Use six solver passes, discrete
players, no damping or air drag and a speed ceiling of 1,024 units/s.

| Round offset | Ordered work |
| --- | --- |
| 0–13 | Approach and sense. |
| 14 | One side fires one shot per pair from one unit ahead. |
| 15 | Confirm ownership, time of impact and recoil. |
| 16 | Remove each shot and defeated player before stepping. |
| 17–25 | Surviving players keep moving and sensing. |
| 26 | Reinitialize the defeated players in their current formation slots. |
| 27–29 | Regroup at full strength. |
| 30–59 | Turn, dash and return. Swap firing sides for the next round. |

Each player fires once in two seconds. Each round has one simultaneous
attack per pair, up to 64 live projectiles. The second round reuses
the first round's bodies. Shots on layer 2 ignore one another, use
continuous collision detection, a radius of 1/8, mass of 1/64 and
speed of 120 units/s. The shared handoff queue may need to finish
motion for every target. This scene sets `ContinuousCollisionMaxToiIterations`
to 64 across tiers. The same setting also raises each body's time-of-impact
limit. Check every live player and shot for a body limit and both services
for a limit after the step. A receiver can keep its recoil velocity and
lose remaining motion if the queue runs out. See
[continuation after impact](../../docs/site/guides/CONTINUOUS_COLLISION_DETECTION.md#continue-after-an-impact).

**Hit ownership.** Before each flight step, sweep the shot against the
opposing team's committed poses. A hit on the second sweep identifies
the victim. These lanes leave enough transverse clearance for the
scripted strafe. Require exactly one physical time-of-impact iteration
on that shot and forward recoil on that victim. A glancing shot may
separate before discrete contact events. Validate any contact entry
against the sweep and report it separately. A pre-step sweep alone
cannot predict arbitrary target motion.

**Evidence.** Two independent runs compare every replay hash, ordered
query, event and work record. The first also checks sensor membership
against the slot geometry. A third run checks ordered results, work
and final state with timing enabled. The [two timing windows](#single-formation-at-32-hz)
use a 5 ms physics cap and a 16.67 ms scenario ceiling. The scenario
includes commands, lifecycle, sweeps, both physics phases and player
queries. The windows include inline lifecycle and hit checks and
event-order recording. Post-step validation, query and replay hashing,
reporting and forced collections are outside the windows. The driver
excludes network, AI, rendering and persistence.
Heap samples cover the whole managed process
with the scene alive at frames 8, 68 and 128.

CSV `players`, `awake`, `commanded` and `moving` exclude shots and scenery.
`occupants` counts zone stays, `live` includes shots through impact,
`queries` includes shot sweeps, `seen` counts sensor results, `hits` counts
sweep victims and `enters` counts projectile contact entries.
`handoffs` counts consumed queued continuations. Receivers that have yet to step
can finish inline. `pairs` records planar broad-phase candidates or
spatial player-floor contacts. `peak_dynamic` measures the busiest
scan cell touched by a player. State and occupancy snapshots come from
the untimed reference. See the [arena results](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-6).

### Opt-in evolving 2D strategy workload

Build the benchmark project, then run the specialized verifier directly:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-2d
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-2d 1024
```

This command is separate from the base test suite and BenchmarkDotNet
selections, including `all`. The default tier uses one 256-actor region. The
1,024-actor tier runs the same schedule in four translated regions of one
world. Two untimed replays in fresh contexts compare each frame's
authoritative hash, ordered query observations and work counts. A third
replay measures each frame while checking all query results and the terminal
observation. It skips the inter-frame state and pair scans.

After eight quiet warmup frames, the verifier reports median, p95, p99, maximum
and 60 Hz overruns for two windows. The physics step covers `Simulate` and
`LateSimulate`. The scenario frame also covers commands, churn and scheduled
queries. Frame-level replay validation and output run outside both windows.
Sparse and crowded samples include first-use work in the fresh context.

Set `GRAVITAS_STRATEGY_FRAME_CSV=1` to append one CSV row per sampled frame.
Timing and current-thread physics-step bytes come from the measured replay.
The awake, pair, chain-contact, TOI and query-frame columns come from the
matching frame of the untimed replay.

Both strategy scenes set `PhysicsEnvironment.MaxSpeed` to 1,024 units/s
so the unit-mass actors receive the full projectile and encounter speeds
(900 and up to 69 units/s respectively). At 60 Hz the projectile would
travel 15 units in a clear step. The verifier checks that it can cross
the wall before stepping and that CCD stops it at the near face.

### Opt-in evolving 3D strategy workload

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-3d
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-strategy-3d 1024
```

The 256-actor 3D verifier uses the same X/Z footprint, command schedule and
replay checks as the 2D baseline. It adds gravity, sphere-floor contacts and
elevated projectile lanes. It reports touching pairs dispatched each step,
including cached contacts, as a separate metric from the 2D candidate count.
The 1,024-actor tier runs four copies in one world, with one floor and two
obstacles per region. It preserves the local spacing and command schedule.
This command runs separately from the base tests and BenchmarkDotNet selections.

Pass `4`, `8` or `16` after `1024` to select the X/Z cell edge for a
configuration comparison. The default X/Z edge is 8 and Y stays at 4.
The verifier checks replay, floor support, projectile stops and connected
encounter chains for each configuration. The alternate cell sizes have
their own trace IDs.

### Sustained load and recovery

Use `sustain` to ask whether repeated bursts leave enough time for
the next tick. Start with two **replay** processes for the same
configuration. Compare their `Replay` lines for state and occupancy.
Then run two **measure** processes on an otherwise idle machine.
Reverse configuration order on the second pass. Keep the output of
each process separately and check its exit code.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:DOTNET_TieredCompilation = '0'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
Remove-Item Env:GRAVITAS_STRATEGY_SOAK_CYCLES -ErrorAction SilentlyContinue
Remove-Item Env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES -ErrorAction SilentlyContinue
Remove-Item Env:GRAVITAS_STRATEGY_PACE_FROM -ErrorAction SilentlyContinue
dotnet $dll sustain replay arena-3d 128 objective > replay-a.log
dotnet $dll sustain replay arena-3d 128 objective > replay-b.log
dotnet $dll sustain measure arena-3d 128 objective > measure-a.log
dotnet $dll sustain measure arena-3d 128 objective > measure-b.log
Select-String -Path replay-a.log,replay-b.log,measure-a.log,measure-b.log -Pattern '^(Replay|Work) '
```

For the same scenario ID, all four `Work` lines must agree on ordered
queries, events, counters and terminal state. Discard timing conclusions
on any mismatch. The processes do not read each other's logs. Use the
frame CSV to locate the first difference. For a quick trial set
`GRAVITAS_STRATEGY_SOAK_CYCLES` to `2` (range 1–4,096). Clear the override
for the defaults below. Every run starts with eight warmup steps.

| Arguments after the pass | Rate | Default cycles | Measured ticks |
| --- | ---: | ---: | ---: |
| `formation 20`, `formation 30`, `formation 32` (optional `reuse` suffix) | 20, 30, 32 Hz | 25 × 20 seconds | 10,000 / 15,000 / 16,000 |
| `melee-2d 256`, `melee-3d 128` (either dimension accepts 128, 256, 512 or 1024) | 32 Hz | 250 × 2 seconds | 16,000 |
| [Scripted battle](#scripted-horde-battle-at-32-hz) in 2D or 3D | 32 Hz | 250 × 2 seconds | 16,000 |
| `volley-2d`, `volley-3d 512`, `volley-3d 1024` (optional `auto` suffix) | 32 Hz | 250 × 2 seconds | 16,000 |
| `arena-2d 64 dispersed`, `arena-3d 128 objective` (either dimension, size and layout) | 60 Hz | 56 × 3 seconds | 10,080 |

**Formation.** Run 2,048 planar circles on the [shared route](#formation-scale-and-mass-wake-up)
with 8-unit cells. Each cycle contains four five-second passages.
Use the initial sleepers on the first passage and reset the same actors
on subsequent cycles. On passage two replace everyone at once. On three
reset in place. On four replace two ranks per tick for four ticks.
Each replacement retires the selected slots before registering successors
in slot order. By default, construct fresh actors. Append `reuse` to both
passes (for example, `sustain measure formation 32 reuse`) to reinitialize
the retired bodies and colliders. Both modes start new registrations.
Only the in-place resets retain registrations. Compare frame states,
query results and work counts at the same rate across modes. The different
scenario IDs affect aggregate hashes.

All actors sleep until the same half-second boundary.
Drive all eight ranks for one second, brake once and allow natural sleep.
Sample the 32 Hz waypoints at elapsed simulation time with linear
interpolation. Use even raw Z coordinates so the selection midpoint
retains its four-way tie. Check selection and targeting on the first
four ticks of each passage and every quarter second rounded up to a tick.

**Melee.** Repeat the [shared synchronized encounter](#opposing-armies-and-melee-at-32-hz).
Approach for eight ticks, impact on tick nine and press for 16 ticks.
Scan on ticks 10, 14, 18 and 22. Withdraw for eight ticks and rest
through tick 64. Check floor support in 3D, opposing files, connected
fronts, penetration, ordered attacks, withdrawal and sleep every cycle.
For targeting comparisons, keep the four scans separate. With eight warmup
ticks they fall on frames 18, 22, 26 and 30 of the first encounter.
Compare the same scan across cycles and sizes. Subtract physics time from
scenario time on each row to locate costs outside physics, including
commands. The short verifier times a third world after two checks.
Use `sustain measure` with zero rehearsal to see the first world instead.

To vary simultaneous contacts at fixed population, append `files-1`,
`files-2`, `files-4` or `files-8` to both sustained commands. For example,
run `sustain replay melee-3d 1024 files-2` and then
`sustain measure melee-3d 1024 files-2`. Each group has that many
adjacent files and two ranks per side. An extra 1/16 unit between
groups prevents lateral contacts across each seam while preserving
enemy reach, scans and strikes. Compare the observed actor pair count
on the clash and the following pressure ticks. The floor is excluded.
Partition occupancy can also change as groups move apart.

Omit the layout for the uninterrupted front. The optional `split`
and `narrow` controls use the short encounter layouts above. They
also change query membership or the number of engaged fighters.

**Volley.** Repeat a [synchronized burst](#projectile-volleys-at-32-hz)
with continuous detection by default. Append `auto` in both passes to
test automatic CCD on identical geometry, for example
`sustain replay volley-3d 512 auto` and `sustain measure volley-3d 512 auto`.
Compare event order, queries and work counts across modes. Check state
and aggregate hashes within each mode because the policy and scenario
identity differ. Reuse the 256-unit formation, range and
projectiles. Fire one planar shot or four or eight spatial shots per lane
across the same 128 lanes. On tick 22 of each cycle require 96 hits and
32 misses in 2D, 384 and 128 at 512 shots or 768 and 256 at 1,024 shots.
Retire all shots one tick later. During quiet ticks the formation sleeps
while 32 kinematic targets continue their routes.

**Arena.** Repeat both [action rounds](#multiplayer-action-arena-at-60-hz)
in firing order, then brake once and leave the players uncommanded for
59 ticks. Continue rear-cover or floor support, opposing-team sensing and
zone checks even at rest. Require sleep for the last 30 ticks. Wake the
same roster on the next cycle. Keep the arena's 64-iteration CCD setting.

To isolate firing costs, append one of the following schedules after
the layout in both `sustain replay` and `sustain measure`. The default
fires every lane together. Use the same player count and layout for
all three. Compare replay digests within each schedule.

| Schedule | What changes |
| --- | --- |
| Default | Fire on tick 15 of each round and hit on tick 16. Retire the projectile and victim on tick 17. Respawn on tick 27. |
| `no-fire` | Turn to aim as usual and strafe through the impact tick. Keep everyone alive and continue all support, sensing and zone checks. |
| `stagger` | Delay each duel by its zero-based lane index modulo four. Four equal waves hit on ticks 16–19. The last wave adds three ticks (50 ms) to firing and respawns on tick 30. |

Compare the first impact opportunity (frame 24) with the full roster.
On the second pass through the arena the schedules already have
different registration histories. Inspect the whole burst too. With
`stagger`, a tick labeled `impact` can also launch the next wave and
retire the previous one. As victims leave, fewer players sense opponents.
Sum work over complete rounds and report the delay alongside the peak.
The `no-fire` run labels the two corresponding ticks `aim` and `strafe`
and keeps the full roster during the period when firing would reduce it.

**Rehearse the first action.** To test a loading policy, run the same opening
commands in a disposable world before creating the match. Set
`GRAVITAS_STRATEGY_REHEARSAL_FRAMES` to a frame number from 8 through the end of
cycle 4,096, including the eight warmup ticks. The rehearsal can exceed the
measured session length. Unset it or use zero for the original cold start.

```powershell
$env:GRAVITAS_STRATEGY_SOAK_CYCLES = '2'
foreach ($frames in 0, 8, 35) {
    $env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES = "$frames"
    dotnet $dll sustain replay arena-3d 128 objective > "replay-$frames.log"
    dotnet $dll sustain measure arena-3d 128 objective > "measure-$frames.log"
}
Remove-Item Env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES, Env:GRAVITAS_STRATEGY_SOAK_CYCLES
```

With 8 frames the arena repeats only movement and sensing. Frame 35 includes
synchronized fire, impact, retirement and respawn. Try 31 for any volley
through retirement or 25 for `formation 32` through the first wake. Repeat with
the host's actual runtime settings. A different compilation policy can change
both loading and later ticks.

Rehearsal uses the selected roster and schedule. It never contributes rows to
the match. Check the same scenario ID, `Work` and terminal state across
preparations, plus the full `Replay` digest in replay runs. Replay checks that
the rehearsal context can be collected before the match. Its `before` heap
sample follows rehearsal.

In `measure`, **Load through match warmup** includes any rehearsal and its
disposal, fresh match setup and the first eight ticks including checks. The
rehearsal line breaks out part of that total. Both report wall time and
stepping-thread bytes. Process startup, argument handling and sample storage
allocation precede the window. Compare the loading cost, first command, return
burst and later misses together.

### Measure startup at the simulation rate

Run the default JIT in a fresh shell. The tiering override in the sustained
example above is a separate diagnostic. Start with a direct match and one
disposable rehearsal. Repeat in reverse order, using fresh output names.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
$env:GRAVITAS_STRATEGY_SOAK_CYCLES = '3'
$env:GRAVITAS_STRATEGY_PACE_FROM = '1'
foreach ($frames in 0, 264) {
    $env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES = "$frames"
    dotnet $dll sustain replay battle-3d 512 open reuse off > "battle-replay-$frames.log"
    dotnet $dll sustain measure battle-3d 512 open reuse off > "battle-timed-$frames.log"
}
Remove-Item Env:GRAVITAS_STRATEGY_PACE_FROM, Env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES, Env:GRAVITAS_STRATEGY_SOAK_CYCLES
```

Set `GRAVITAS_STRATEGY_PACE_FROM` to `1` to pace the fresh match from its
first command. The loading total then includes waiting during the eight
warmup ticks. Use `9` to start the clock at the first gameplay command
after unpaced warmup. Unset the variable for maximum throughput. Replay
and disposable rehearsal always run unpaced.

The benchmark dedicates the stepping thread to the run, spinning between
ticks to avoid coarse sleep delays. This costs CPU. Each deadline follows
the original start time at the scenario rate. An overrun consumes the next
gap and never skips a step. The pacing summary covers gameplay from frame
9 in both modes. CSV adds `pace,frame,start_delay_ms,finish_overrun_ms`
records before the normal header. A positive delay can be timer noise.
Check starts at least one interval behind, consecutive late finishes and
time to recover. Finish overrun measures how far the scenario ended past
its scheduled deadline, floored at zero. Verification outside the timed
scenario can delay the next start. The first collection observation also
includes that intervening work. Use a trace for attribution.

For a battle with `digest`, `sustain measure` also emits `digest,frame,elapsed_ms` in CSV
before the header. Match these records to the same gameplay frames.
The digest is already part of scenario time. It falls on refill and
skips projectile impact. Across `off` and `digest`, use replay CSV to
compare per-frame states and counts. The ordered event stream includes the scheduled
digest and the two scenario IDs differ, so compare full `Work` and
`Replay` lines only within one schedule.

<a id="volley-compilation"></a>

**Compare compilation during volleys.** Run each case in a fresh process.
Use a fresh PowerShell session to avoid inheriting the tiering override above.
Keep two measured cycles in every case. In this workload rehearsing through
frame 31 fires once. Frame 72 adds recovery but no more shots. Frame 991 reaches
retirement after 16 volleys (`31 + 15 × 64`). The match still fires on its
original schedule.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:GRAVITAS_STRATEGY_SOAK_CYCLES = '2'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
foreach ($frames in 0, 31, 72, 991) {
    $env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES = "$frames"
    dotnet $dll sustain replay volley-2d > "volley-replay-$frames.log"
    dotnet $dll sustain measure volley-2d > "volley-measure-$frames.log"
}
Remove-Item Env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES, Env:GRAVITAS_STRATEGY_SOAK_CYCLES
```

For spatial trials replace `volley-2d` in both commands with `volley-3d 512`
or `volley-3d 1024` and use separate logs for each size. The short
`volley-3d` command outside `sustain` runs two checks before timing, so
it cannot measure a cold first impact.

To repeat the [Phase 9 comparison](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-9),
use three measured cycles and prefixes 0, 31 and 223. The last rehearses
four volleys through retirement. Add 8 for the planar setup control.
Compare all three impacts at frames 30, 94 and 158.

Compare the load total, impact frames 30 and 94, physics and scenario misses and
the per-frame work. Repeat in reverse order. A longer prefix costs loading time
and allocations. The runner executes as fast as possible. A 32 Hz simulation
step does not pace the process at 32 Hz.

For a separate host configuration check, repeat the 31-frame case with
`DOTNET_TC_QuickJit=0` in the benchmark process environment. Keep other runtime
settings at their defaults. This changes compilation across the process. Test
cold entry and later bursts on the deployment build before applying any setting
to a game.

<a id="early-combat"></a>

**Compare early fights and volleys.** For the
[512-body and 512-shot comparison](../../docs/feature-work/done/2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#early-combat),
set `GRAVITAS_STRATEGY_SOAK_CYCLES=10` and `GRAVITAS_STRATEGY_FRAME_CSV=1`.
Use `sustain measure` and a separate `sustain replay` for each of
`melee-3d 512`, `melee-2d 512` and `volley-3d 512`. Start each process
with the runtime defaults and `GRAVITAS_STRATEGY_REHEARSAL_FRAMES` set to
0, 72 or 520. The latter two include eight setup ticks and one or eight
complete 64-tick cycles in a disposable world. To isolate Quick JIT,
repeat the 72-frame case with only `DOTNET_TC_QuickJit=0` changed.
For the longer spatial volley check, compare 520 and 1,032 rehearsal
frames at defaults (eight and 16 volleys).

Compare the first two cycles separately and keep cycles 6–10 as a
later reference. For melee, check clash frame 17 and strike and hold
frames 18–33. For volleys, check launch through impact at 27–30.
Add 64 per repeat. Count misses across **all** frames as well as these
windows. Report load time and bytes alongside match totals. A faster
second clash can coexist with slower ticks immediately after it.

**Read the results.** Each match runs eight warmup ticks. A timed
process has no preceding replay. The first use of a query or weapon
can include runtime startup and pool growth. Compare the first cycle
with reuse before interpreting peaks.

Physics includes both simulation phases. The
scenario adds commands, lifecycle changes and scheduled queries.
Exclude post-step checks, replay hashing and reporting. Use 15 ms for
physics at 20 Hz, 10 ms at 30 or 32 Hz and 5 ms at 60 Hz. The scenario
has the entire tick with no host reserve. Report elapsed milliseconds
and stepping-thread allocation bytes separately. The collection counts
cover the measured session. A stage's longest miss streak breaks on a
gap between its samples. Scenario backlog carries across all stages.
Treat a stage with fewer than 1,000 observations as a burst sample and
report its count and maximum separately.

In the CSV, `registered` counts the roster separately from live shots
and range targets. Formation reports gate occupants, actors past the
gate and replacements. For melee, `pairs` counts unit contacts,
`occupants` counts directly engaged actors, `seen` counts overlap hits
and `hits` counts strikes. Arena reports zone occupants, sensed opponents,
pre-step hits, projectile contact entries and queued handoffs separately.
Formation, planar volley and planar arena report broad-phase candidates in
`pairs`. Spatial volley counts formation members touching the floor and
spatial arena counts player contacts with the floor.
Arena `handoffs` counts consumed queued continuations, excluding inline recoil.
The volley uses `island_iterations`. Unused counters and event digests
default to zero.

Replay-only `peak` samples dynamic cell membership for players, formation
members or live projectiles in the volley. Replay leaves times and byte
counts blank. Measurement leaves `peak` and nonterminal `state` blank.
An unscheduled query has an empty `query_hash`.

Only replay forces collection. Compare live managed bytes at warmup and
the first, middle and last recovery boundaries within each process.
These samples include preallocated observation storage. The runner
checks that the disposed world context can be collected, then repeats
the first cycle in a new world with the same pools and compares every
frame. A final collection checks the new context too.

### Scripted horde battle at 32 Hz

Use the default JIT in a fresh shell. This short screen runs two waves
per match. Rehearse four complete waves plus warmup before each timed
match. Remove the cycle override for a 16,000-tick session.

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
$env:GRAVITAS_STRATEGY_SOAK_CYCLES = '2'
foreach ($pass in 'replay', 'measure') {
    $env:GRAVITAS_STRATEGY_REHEARSAL_FRAMES = if ($pass -eq 'measure') { '264' } else { '0' }
    foreach ($schedule in 'off', 'digest', 'digest', 'off') {
        dotnet $dll sustain $pass battle-3d 512 open reuse $schedule
        if ($LASTEXITCODE) { throw "Battle failed for $pass $schedule" }
    }
}
```

Use `battle-2d` or `battle-3d` and 128, 256, 512, 1024 or 2048 combatants,
including both teams. Each launch has one active world. The opposing
teams follow fixed routes without random choices or a navigation service.
The spatial scene has gravity and a floor. Both use unit voxels, default
8³ scan dimensions, six solver passes and a speed cap of 128 units/s.
The shared CCD iteration budget is half the population. A limit stop
rejects the run. These are scenario choices, not changes to library defaults.

| Layout | Ranks per team | What changes |
| --- | ---: | --- |
| `open` | 4 | Opposing files meet on open ground with a 1/16-unit gap behind each fighter during pressure. |
| `deep` | 8 | Halves the front width, shot count and casualty count at fixed population. |
| `choke` | 8 | Starts wider and funnels through a gate. Compare with `deep` for the same combat load. |
| `packed` | 4 | Requests overlap between successive ranks. This stress control can exhaust CCD handoffs. Retain failures separately from successful timings. |

**One 64-tick wave.** After eight initial quiet ticks, close over ticks
1–8. Both fronts press from tick 9. Everyone queries for an enemy within
¾ unit of their center every four ticks from 10 through 22. Each first
rank strikes once per query. Each successful strike costs one of five
health points. The fourth defending rank fires simultaneously on tick
20. Each ⅛-radius shot weighs 1/64, travels three units per tick and
ignores allies and other shots. Three in four lanes hit the opposing
front on tick 21. The fourth fires through a gap. Check flight, one
time of impact per hit, separation and receiver recoil. Retire shots
before tick 22.

Apply damage at the next command boundary. Resolve ties by attacker
slot and shots by file. Retire defeated units on tick 23 and fill their
vacancies on 24. Check pending damage before advancing the generation
of a reused slot. Withdraw by 32, brake on 33 and require idle by 64.
Restore health on the next wave. Replay checks support using public
queries outside timing. Both passes check motion, contact, penetration,
retirement, registration and sleep.

| Mode | Control |
| --- | --- |
| `march` | Stop short of contact and withdraw without attacks. |
| `melee` | Engage without projectiles. |
| `fire` | Include shots and damage. Leave zero-health actors registered for this wave. |
| `reuse` | Full battle with pooled actors and projectiles. |
| `fresh` | Same retirement schedule, construct replacement actors anew. |
| `half` | Reuse with half the firing files and resulting casualties. |
| `track` | Reuse with sensing every tick from 10 through 22. Strike cadence stays fixed. |

The last argument, `off` or `digest`, controls a scheduled authoritative
physics and roster hash every eighth wave tick inside scenario timing.
This sensitivity check samples refill and the last approach, leaving
launch and impact unsampled. Its separate timer includes the host roster.
The replay observer records health, outstanding damage, slot generations,
live shots and physics separately outside timing. Compare `Work` and
terminal state within one schedule and `Replay` between replay processes.
Across digest settings compare raw work fields and frame states. The
schedule ID affects aggregate hashes and scheduled ticks also mix the
digest into `order`.

In the frame CSV, `registered`, `awake`, `commanded` and `moving` count
combatants. `pairs` counts opposing front contacts, `occupants` their
participants, `queries` enemy searches and `seen` successful strikes.
`live` on launch is the firing count and remains the projectile count
through impact. `hits`, `misses` and `toi` describe that impact.
`cleared` and `replaced` count casualties and new arrivals. Keep these
window and work definitions separate from the isolated melee and range
commands. Report scripted results separately from integrated host budgets.

### Opt-in evolving strategy soak

```powershell
$dll = 'tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll'
$env:GRAVITAS_STRATEGY_SOAK_HEAP = '0'
$env:GRAVITAS_STRATEGY_FRAME_CSV = '1'
dotnet $dll soak-strategy-2d 1024
dotnet $dll soak-strategy-3d 1024 8
dotnet $dll soak-strategy-3d 1024 16
dotnet $dll unit-world-3d distributed-soak
```

The unit-world command keeps 1,024 actors and unit voxels. The final number
in the other 3D commands sets the physical X/Z voxel edge. All three use
the default scan dimensions. Omit both arguments after the strategy command
for 256 actors at the default physical size. Each launch keeps one context
alive for four warmup cycles and 80 measured cycles (10,240 frames).
Each 128-frame cycle runs the verified quiet, sparse and crowded sequence,
then rearms the moving actors and observes a quieter recovery. The output
includes step and scenario-frame tails, allocation counts, GC activity
and process working set. CSV output includes absolute frame, measured
cycle, cycle phase and both timing and allocation windows.

Run the same command in a separate fresh process with
`GRAVITAS_STRATEGY_SOAK_HEAP=1` for the untimed retained-heap probe. It
checks physical milestones in each cycle and forces collection at matching
recovery checkpoints, after actor retirement and cooldown, and after context
disposal. Compare the ordered query and terminal replay hashes across runs
of the same configuration and the checkpoint hash across heap probes.
`GRAVITAS_STRATEGY_SOAK_CYCLES` can shorten a smoke run or extend the
capture (1–4,096 cycles). These commands are separate from base tests and
BenchmarkDotNet discovery.

### Opt-in physics quality stacks

```powershell
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0 -p:UseLocalLsfStack=false
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stacks
```

Runs freely simulated 2D and 3D two-body stacks at upper-to-lower mass ratios
of 1:1, 10:1, and 100:1, plus a tilted capsule in each dimension. Each case
compares two 256-frame observations and the terminal state of an
observation-free run. It reports retained solver depth, post-step overlap,
support topology, COM drift, angular motion, manifold ID changes, sleep/wake
transitions, and mechanical energy. The quality bounds are reported
separately from replay and fixture validity.

Set `GRAVITAS_QUALITY_FRAME_CSV=1` for per-frame observations. This
verifier is separate from base tests and BenchmarkDotNet selections.
The [Phase 1 checkpoint](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#free-stack-and-tilted-capsule-checkpoint)
records the setup, bounds, and measured results.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stack-support
```

This opt-in command crosses centered and offset 3D stacks with four
lower/upper mass combinations. It reports when the lower body's floor
overlap exceeds 1/16 unit, when the upper body first overlaps the floor,
and when the lower COM first reaches the floor plane. All eight cases must
retain both original support interfaces once established, stay within the
1/16-unit residual bound, and avoid direct upper-floor contact or a lower
COM crossing. With
`GRAVITAS_QUALITY_FRAME_CSV=1`, it also prints both COM heights, lower vertical
velocity, and each pair's published-pose overlap, residual depth, and fresh
manifold row counts, including the upward-facing subset. The row counts
describe contact geometry. The [matched controls](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#3d-high-mass-support-controls)
record the results and their limits.

Append `2d` to `verify-quality-stack-support` for the planar support matrix.
It covers centered and offset 10:1 and 100:1 top loads, the 100:1 mass swap,
and two equal-mass controls. The heavy-top cases must keep both interfaces
within the depth bound once established. The matched controls check floor
clearance throughout and both original supports at the final sample.
`measure-quality-stack-support 2d` disables sleep and measures the 192
steps after frame 64. It reports fresh support rows and managed allocations
on the stepping thread.

### Opt-in physics quality chains

```powershell
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0 -p:UseLocalLsfStack=false
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-chains
```

Runs matched 32-link planar pin and spatial ball-socket chains for 256 steps
at 60 Hz. Each dimension includes an unloaded control, three tip masses at
matched starting velocity, and a heavy tip given the unit-mass case's impulse.
The verifier checks replay, contact-free motion, and prepared rows for every
joint. It reports anchor gaps at the published poses, tip drift, rotation,
kinetic energy, and allocations in a separate observation-free run. Quality
bounds are reported separately from replay and fixture validity.

Set `GRAVITAS_QUALITY_FRAME_CSV=1` to include frame 0 and each post-step sample.
The command runs separately from base tests and BenchmarkDotNet selections.
The [Phase 1 chain checkpoint](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#aligned-long-chain-checkpoint)
records the setup and measured bounds.

### Opt-in ragdoll, mixed-response, and energy quality

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-ragdolls
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-mixed
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-work-energy
```

Run these after the same package-backed benchmark build. Ragdoll cases use
the existing torso-and-limb scenes to track contacts, joint errors, and
sleep/wake. The mixed cases compare centered side and vertical impacts
with pure-dimensional controls. The work and energy cases isolate a
central impulse, gravity, single-axis motor work, and passive angular
limits in both dimensions. These commands are separate from the base test
suite and BenchmarkDotNet selections. Set `GRAVITAS_QUALITY_FRAME_CSV=1`
for per-frame ragdoll and work/energy output. The
[Phase 1 record](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#phase-1-physical-fixtures-and-metrics)
describes each case's settings, bounds, and observed limits.

### Opt-in duration and continuation quality

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-stack-duration
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-chain-duration
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-ragdoll-duration
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-quality-continuation
```

Run these after the package-backed build above. Each scenario advances eight
nominal seconds at both 32 and 60 Hz. Duration commands measure response to
repeated disturbances and preserve the matched no-pulse stack controls.
The continuation command checks a JSON checkpoint at four seconds, exact
replay against a cache-equivalent control and recovery against uninterrupted
warm physics. Set `GRAVITAS_QUALITY_FRAME_CSV=1` for per-frame samples.

The default duration commands report physical bounds separately from replay
and fixture validity. Append `--strict` to the stack or ragdoll duration
command to fail on a support or geometry bound miss, respectively. The
[duration and tuning record](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#phase-3-measurements)
records the accepted bounds, the six-pass baseline, and the 2/6/12 pass sweep.
Use `measure-quality-stack-density verify` for replay and support checks in
the awake rotated-stack controls, then use `measure-quality-stack-density`
for the complete-step timings.

### Legacy constraint contact rows

The resting and two-ragdoll rows in `Constraint2DBenchmarks` and
`Constraint3DBenchmarks` are finite, strained-anchor controls. Setup warms
their twelve-pass contexts for 80 steps. Invocations continue advancing
the same world, and the returned joint row total can stay constant while
the contact population changes. The planar two-ragdoll fixture can move
beyond its authored floor during a sustained run.

Use `verify-quality-ragdoll-duration --strict` as the supported duration
reference. Before using a legacy row for a sustained capacity claim, establish
its valid contact window, floor and grid coverage, body motion, and contact
population. A sustained replacement needs a bounded scene or an explicit
reset policy. [Benchmark validity record](../../docs/feature-work/done/2026-10-06-long-duration-physics-quality-and-tuning-plan.md#grv-benchmark-037-disposition)

### Opt-in curved-contact step envelopes

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj -c Release -f net10.0 -p:UseLocalLsfStack=false
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-curved-workload
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll verify-curved-workload capsule-stadium-oblique-gap
```

This command runs separately from base tests and BenchmarkDotNet selections.
It reuses the checked curved-contact fixtures with one dynamic mover and
one static target, then resets the mover through a fixed translation and
optional tilt cycle. Two untimed runs verify state and work observations.
After a 16-frame warmup, a third run measures 128 frames with diagnostics
disabled. It reports `Simulate + LateSimulate`, the scenario window including
pose reset, and managed bytes allocated on the stepping thread. These
synthetic envelopes measure the cost of exercising particular geometry.
See the [Phase 2 evidence](../../docs/feature-work/done/2026-10-06-evolving-game-capacity-and-soak-plan.md#synthetic-curved-contact-step-envelopes)
for measured root work, tails and workload boundaries.

### Pure-2D circle contact simulation

The `circle-contact-simulation` selection measures 64, 256 and 1024 independent
dynamic/static circle pairs with axis-aligned, diagonal and rotated geometry.
`CellSize` selects one- or 16-unit X/Z cells with one-unit Y cells; pair spacing
stays at 16 units. The full matrix has 36 rows across both measured methods. Use
16-unit cells for sustained contact controls and unit cells to expose coverage
fanout. PairCount is half the total number of colliders.
`ResetAndFullSimulationStep` runs both context `Simulate` and `LateSimulate`,
including broad phase, contact generation, response and bookkeeping. Each
invocation resets dynamic pose and all accumulated motion; sleep is disabled so
repeated invocations retain the same contact workload. Setup verifies known
contact depths/normals, one active contact per pair, candidate counts and
repeatable post-response body state across warmed frames.

`ResetAndDetectContacts` measures the same pose reset plus direct dispatcher
queries over those pairs. Both rows include reset cost; their difference is
useful attribution evidence, not an exact measurement of any single stage. The
`circle-contact` selection remains the individual-query geometry baseline.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll circle-contact-simulation --filter '*CellSize: 16)*' --launchCount 2 --warmupCount 5 --iterationCount 15 --iterationTime 500 --affinity 3 --exporters json --artifacts artifacts/circle-contact-coarse
```

### Pure-2D partition scaling

`cold-circle-registration` and `circle-partition-maintenance` use the same
radius-five diagonal circle pairs at 16-unit spacing. `ColliderCount` is the
total dynamic plus static collider count (64, 256 or 1024); `CellSize` selects
one-unit or 16-unit X/Z cells, with one-unit Y cells and padded grid bounds.
Setup checks known contact geometry and warmed setup verifies one active
contact/candidate per pair.

`RegisterCirclePairs` constructs and registers bodies/colliders into a fresh
context once per iteration. Context/grid and array creation happen outside the
measurement; registration allocations are intentional and exclude grid setup.
Cleanup validates the registered scene and disposes it outside measurement. The
warmed rows separate translated pose reset plus partition refresh, forced
automatic grounding probes, and retained-candidate distribution. These ground
probes run at reset poses and find no support from the above-body targets.
`DistributeRetainedCandidates` retains processed pair keys to isolate partition
traversal, filtering and duplicate suppression; it deliberately skips repeated
narrow phase and response. Use `circle-contact-simulation` for full-step costs.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll cold-circle-registration circle-partition-maintenance --filter '*' --exporters json
```

These are manual scaling selections. Small physical voxels increase coverage
work at registration. Small scan cells increase the number of memberships.
Start with a few colliders. Record both dimensions, collider count,
allocations and timings for each stage.

`circle-automatic-grounding` isolates automatic probes at corrected poses after
one full simulation step. `PairCount` is 64 or 1024 dynamic/static pairs, twice
as many colliders, with 16-unit X/Z cells. Correction retains slop, so the
paired target remains an initial full-radius overlap whose normal rejects
support. Subsequent grid rows can find the preceding row's circle below them.
Setup checks `PairCount - 32` supported bodies and stable results across
repeated probes. The measured operation includes no pose reset or simulation
step.

`circle-ground-query-selection` compares collect/sort/filter with nearest
accepted grounding selection on those same corrected poses. Both paths reuse
prepared segments and apply the body's support policy. Setup compares every
complete hit witness and the 32/992 supported bodies at 64/1024 pairs. Timed
methods return the selected-owner/count checksum and include query selection
only; ground-state writes and diagnostics belong to
`circle-automatic-grounding`.

`planar-scale-capture` compares the existing scale/admission capture with and
without materializing host yaw at zero and one radian. Both paths use the same
matrix decomposition and validation. The scale-only path represents body-owned
poses that supply their own yaw; bodyless colliders still need host yaw.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll circle-automatic-grounding circle-ground-query-selection planar-scale-capture --filter '*' --exporters json
```

`partition-membership` compares existing sparse, hash and packed collection
owners at 1, 8 and 64 local IDs starting at global ID 65536. It measures one
add/remove plus sorted copy after warmup. Compare time, retained storage and
managed allocation at each density; the winner of one microbenchmark row does
not establish integrated partition performance.

Publish geometry, cell size, pair/collider counts, coverage memberships and
emitted/accepted candidates beside matched timing and allocation results.
GRV-Benchmark-023 uses predictable scaling and published costs as its closure
criterion, with no fixed-Hz target. Experiment history and uncertainty belong in
the
[benchmark backlog](../../docs/feature-work/benchmark-signal-hardening-backlog.md#grv-benchmark-023--circle-workload-partition-and-grounding-scaling)
rather than these runner instructions. Use `UseLocalLsfStack=true` for the
unreleased coordinated stack, and identical job settings with separate artifact
roots for before, after and confirmation captures.

### 3D grounding and closest-query controls

`ground-probe-selection3-d` measures 64 bodies with ray (`UseSphere=false`) or
swept-sphere (`UseSphere=true`) probes and 1 or 8 reachable targets per probe.
`Supported` selects eligible far support or only physically ignored targets.
Near ignored targets remain raw query hits in the eight-target rows.
`ForceAutomaticGroundProbes` includes ground-state writes with diagnostics
disabled; `ClosestRawHits` runs public closest queries over the same geometry
without applying body support eligibility.

Setup validates complete closest witnesses against all-hit results, exact raw
counts, accepted points/normals/distances, candidate counters and diagnostic
events outside timing. Both methods are warmed before measurement. Use
`MemoryDiagnoser` results to assess allocations alongside throughput; this
fixture does not reset pose or advance a simulation step.

```powershell
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll ground-probe-selection3-d --filter '*' --exporters json
```

### Capsule/circle-slab contacts

The `capsule-circle-contact` selection measures mixed capsule/circle-slab side,
cap, endpoint-rim, separated-rim, oblique interior-rim and zero-core contacts.
The paired `CylinderContact` rows use equivalent 3D cylinders to check whether
expensive geometry affects both paths. They compare complete wrappers: the 3D
path also validates inputs and updates its manifold, so their difference is not
an isolated measurement of mixed integration overhead. Setup verifies both
classifications, depth agreement and the independently known quarter-unit
depths. Historical selected-axis results include false contacts and nonminimum
depths; their timings are implementation costs, not equivalent-correctness
targets. These are individual narrow-phase queries, not complete simulation
frames.

### Sphere/capsule mesh contacts

The `convex-mesh-sphere-contact` selection compares spheres with equivalent
zero-core capsules against a closed convex cube: containment, exterior face and
edge overlap, and separation. Setup verifies the single volume contact and known
cardinal depths. These fixtures measure complete whole-shape contacts; concave
surface contacts remain a separate workload.

The `curved-mesh-surface-contact` selection measures sphere and capsule contacts
against a two-triangle concave quad, with interior and exposed-edge poses. Each
row includes direct narrow-phase dispatch, exact contact admission, covered-seam
filtering and manifold construction. It measures one contact query rather than a
complete simulation frame; compare the same shape and pose across revisions.

### Mesh/cone contacts

The `mesh-cone-contact` selection measures base, side, apex, oblique-rim,
interior stationary-rim, touching/separated and full-domain contacts through
mesh dispatch. Setup verifies classification and the known exact depths before
timing; the unrepresentable-relative-center case checks intersection without
forcing a narrowed center. Compare individual rows rather than averaging
ordinary face contacts with curved-feature work.

### Continuous collision evidence

`dynamic-ccd-scaling` keeps short dynamic CCD regression rows, while
`kinematic-active-ccd-scaling` covers host-driven kinematic active-source
no-hit, first-hit, dense-hit, rotational, and mixed source rows. Use the heavier
`continuous-collision-evidence` selection when collecting CCD performance
evidence for pure 2D, pure 3D, mixed full-runtime CCD, static query, dynamic
candidate-index, relative sweep, and shape-exact attribution:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll continuous-collision-evidence --filter "*Evidence*" --exporters json
```

Keep these evidence rows manual unless the repository adopts an explicit
benchmark publication and gating strategy.

`piecewise-translational-ccd` isolates the allocation and bounded-scaling cost
of reducing one-, two-, and four-segment moving-target trajectories in the 2D
and 3D translational narrow phase:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll piecewise-translational-ccd --filter "*Piecewise*" --exporters json
```

Rows with `FullRuntime` in the method name include benchmark reset,
host-transform publish, and simulation cost. Prefer the attribution rows when
you need allocation-focused signal for CCD query, candidate-index, or relative
sweep internals.

Shape-exact rows include static 3D non-sphere target false positives, static 2D
false positives, and dynamic 3D/2D relative false positives where proxy spheres
or circles find a candidate but the real mover shape rejects the contact.

### Continuous collision TOI iterations

Use `continuous-collision-toi-iteration` when comparing the bounded same-frame
TOI solver. The selection runs pure 2D and pure 3D two-contact static scenes
with `ContinuousCollisionMaxToiIterations` values of `1`, `2`, and `4`. The
one-iteration setting is the single-TOI control for the two- and four-iteration
configurations:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll continuous-collision-toi-iteration --filter "*ToiIteration*" --exporters json
```

## Suggested Benchmark Areas

Start with hot paths that can be isolated and repeated deterministically:

- `GravitasWorldContext` simulation phases and service phase ordering.
- `GravitasWorldContext.ComputeReplayHash(...)` conformance signal cost across
  sparse 3D, dense 3D, pure 2D, mixed, and solver-cache modes.
- `GravitasPhysicsService` body/collider registration and collision-pair
  ownership.
- `GravitasCollisionService` partitioning and partition cleanup.
- `CollisionDetection` shape-pair checks.
- `CollisionResponse` contact resolution across primitive, resting, cylinder,
  mesh, and mixed-dimension prepared contacts.
- continuous collision detection policy and swept movement cost.
- production CCD evidence through pure 2D, pure 3D, mixed full-runtime, static
  query, dynamic candidate-index, dynamic relative sweep, and shape-exact
  false-positive scenarios, including dynamic 3D/2D relative shape rejection.
- kinematic active CCD source scaling through no-hit, first-hit, dense-hit,
  rotational, and mixed source rows.
- bounded CCD TOI iteration solving through one-iteration, two-iteration, and
  default multi-iteration two-contact scenes.
- pure 2D host-agent setup, runtime-mode gated integration, GridForge-backed
  broad phase, sweep baselines, narrow-phase pairs, response, and overlap and
  raycast queries.
- collider shape-state rebuilds, capsule derived state, compound aggregate
  bounds, and mesh validation/BVH construction.
- `GravitasQuery2DService` and `GravitasQuery3DService` query gathering,
  filtering, and result ordering.
- Mesh collider preprocessing and convex mesh limits.
- Pooling and allocation behavior for collision pairs, partitions, and temporary
  collections.
- Diagnostics disabled overhead and enabled capture cost for event hooks,
  primitive debug draw commands, and mesh-heavy debug draw capture.

## Authoring Guidelines

- Put benchmark classes in the `Gravitas.Benchmarks` namespace.
- Prefer one benchmark class per subsystem or scenario group.
- Apply `[MemoryDiagnoser]` to benchmark classes unless there is a specific
  reason not to.
- Use deterministic fixtures and fixed seeds. Do not use ambient randomness in
  measured paths.
- Create isolated `GravitasWorldContext` instances for measured scenarios, or
  use `BenchmarkEnvironment.PrepareWorld(...)` when a benchmark only needs raw
  GridForge setup.
- Reset or dispose context/world state between benchmark cases so measurements
  do not depend on previous cases.
- Capture both throughput and allocation impact when changing hot-path
  collections, pooling, collision dispatch, or broad-phase behavior.

Keep support helpers physics-specific. Remove copied template helpers when they
stop serving a Gravitas benchmark scenario.

## Baseline Artifacts

Before starting optimization work, capture a baseline:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll all --exporters json
```

BenchmarkDotNet writes results to `BenchmarkDotNet.Artifacts/results/` by
default. Archive the JSON or markdown reports before changing algorithms so
regressions can be compared against known results.

## Allocation Smoke Targets

For quick allocation checks around steady-state hot paths, run:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll query-service simulation-allocation continuous-collision collision-detection collision-response mixed-collision-response collision-partition partition-culling diagnostics physics-2d mixed-broad-phase replay-hash --filter "*" -j Short -i --exporters json
```

The short in-process job is not canonical timing evidence, but it is useful for
catching obvious managed allocations. These scenarios should report no managed
allocation in steady-state paths unless noted below:

BenchmarkDotNet short in-process runs can occasionally report `1 B/op` noise on
otherwise allocation-guarded paths. Treat repeatable non-zero values as a reason
to add or tighten explicit allocation tests before changing the algorithm.

| Alias                                    | Covered paths                                                                                                                                                                                                                                                                           |
| ---------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `query-service`                          | `RaycastAll`, `OverlapCircleAll`, directional `OverlapCircleInDirection`, swept-sphere queries, convex-source sweeps, high-vertex convex mesh source scaling, and overlapping-context queries.                                                                                          |
| `query-projection-scaling`               | X/Z `OverlapCircleAll` scaling across dense and sparse grids as the semantically irrelevant world Y range grows.                                                                                                                                                                        |
| `dynamic-candidate-index-update-scaling` | Translation-only update and update-plus-query cost for the unique widest 3D and planar candidate as index population grows.                                                                                                                                                             |
| `radial-raycast`                         | Direct sphere, capsule, and finite-cylinder segment intervals; swept-sphere capsule/cylinder reduction; and mixed circle-slab reduction at ordinary and saturation-prone Q32.32 scales.                                                                                                 |
| `mixed-curved-scalar-limit`              | Mixed circle-slab admission against capsules, cylinders and cones at ordinary coordinates and both X scalar limits, with contained and entering starts. Setup verifies contact admission; measurement isolates the reducer from grid traversal.                                         |
| `simulation-allocation`                  | `SolidBody.LateSimulate`, grounding raycast probes, collision partition distribution, and active-pair late simulation.                                                                                                                                                                  |
| `continuous-collision`                   | Discrete fast body movement baseline and opt-in CCD sweep/clamp against thin static geometry.                                                                                                                                                                                           |
| `kinematic-active-ccd-scaling`           | host-driven kinematic active-source CCD rows for no-hit, first-hit, dense-hit, rotational, and mixed source scenarios.                                                                                                                                                                  |
| `collision-partition`                    | dynamic/static registration and partitioning, partitioned simulation, and reset plus dynamic re-registration churn.                                                                                                                                                                     |
| `collision-detection`                    | prepared primitive pairs, non-SAT primitive pairs, primitive manifold generation, cuboid face-manifold generation, cuboid SAT, cuboid/capsule, mesh/capsule, mesh/cylinder, mesh/cuboid, mesh/mesh, and compound/primitive checks.                                                      |
| `mesh-cylinder-contact`                  | One-triangle finite-cylinder and mixed circle-slab contacts: cap, side, off-center cap intrusion, oblique rim, exact rim touch, and separated rim. Setup checks contact classification and independently known depths before measurement.                                               |
| `capsule-slab-contact`                   | Mixed capsule/nonzero-core stadium-slab contacts: cap, side, straight rim, separated rim, rounded end, containment, and oblique negative/positive/irrational rim winners plus an analytic winner with nonwinning curved roots. Setup checks independently derived whole-shape depths.   |
| `collision-response`                     | manifold response solver cost across single-contact, face-manifold, resting face-manifold, cylinder-contact, and mesh-contact prepared pairs, with pair-count scaling.                                                                                                                  |
| `mixed-collision-response`               | constrained mixed 3D/2D response cost for prepared sphere/circle contacts, including single-pass pairs and bounded mixed-iteration loops.                                                                                                                                               |
| `diagnostics`                            | Disabled/enabled force and torque event hooks plus disabled/enabled primitive and mesh collider debug draw capture.                                                                                                                                                                     |
| `partition-culling`                      | dynamic collider repartitioning after teleports, direct partition add/remove churn, and culled-pair invalidation after movement.                                                                                                                                                        |
| `physics-2d`                             | pure 2D body integration, GridForge-backed 2D partition response, direct angular contact response, direct two-contact manifold response, convex/convex two-contact manifold detection, sweep baseline comparisons, required 2D shape-pair checks, `OverlapCircleAll`, and `RaycastAll`. |
| `circle-contact`                         | Direct pure-2D circle contacts: axis-aligned, diagonal, rotated, coincident, large-coordinate overlap and bounds-admitted separation. Setup checks known classification, normal, depth and clamping before measurement.                                                                 |
| `replay-hash`                            | deterministic authoritative replay hash cost for sparse 3D, dense 3D, pure 2D, mixed, and cache-inclusive solver/hash modes.                                                                                                                                                            |

`continuous-collision-evidence` and `continuous-collision-toi-iteration` are
intentionally omitted from the allocation smoke command because they are heavier
manual evidence selections rather than fast local guardrails.

Collider shape work has a focused selection:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll collider-shape --filter "*" -j Short -i --exporters json
```

## CI Guidance

Grouped 3D contacts have focused response and storage controls:

```bash
dotnet tests/Gravitas.Benchmarks/bin/Release/net10.0/Gravitas.Benchmarks.dll --filter "*CollisionResponseBenchmarks*Group*" "*ContactGroupStorageBenchmarks*" --job short --warmupCount 3 --iterationCount 5
```

`GroupSingle`, `GroupRedundant` and `GroupIndependent` prepare one normal row,
four same-normal samples, and two independent normal groups. Frozen rotation
isolates linear constraints under the same material and solver settings. Each
iteration starts with fresh motion and zero cached impulses; detection and setup
are outside the response measurement. Results are batches of `PairCount` solves,
not per-pair times. The single row uses one solver sweep; multipoint controls
use the configured iteration budget.

Storage controls cover one, nine and 64 groups of four samples. Cold pair
allocation is measured separately from retained regeneration and alternating
empty/small/full churn. Setup also reports the live managed-heap change after
512 complete churn cycles following warmup and full collections. That whole-heap
diagnostic is subject to runtime noise; `MemoryDiagnoser` measures warmed bytes
per operation. These prepared inputs isolate grouped storage and response;
mesh/cone detection remains in the surface-contact benchmarks.

CI should at minimum compile the benchmark project in `Release`. The normal
`Gravitas.slnx` build already includes `tests/Gravitas.Benchmarks`; use this
direct command when isolating benchmark compilation locally:

```bash
dotnet build tests/Gravitas.Benchmarks/Gravitas.Benchmarks.csproj --configuration Release
```

Full benchmark execution is optional in CI. Performance gates should use
BenchmarkDotNet comparison support or stored baseline artifacts rather than raw
timing thresholds, which are sensitive to runner hardware.
