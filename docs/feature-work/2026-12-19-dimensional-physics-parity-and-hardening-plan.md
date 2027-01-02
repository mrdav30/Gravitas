# Dimensional Physics Parity and Hardening

**2026-12-19 · Phases 1–12 verified locally · Coordination updated 2027-01-02**

[Physical support](#phase-12b) now selects the walkable floor and keeps
the friction of the part underfoot. The [ramp anchor](#ramp-anchor) is
fixed upstream. Both adapters now check the [resolved frame](#phase-12c)
before publishing contact. The [scheduled hash check](#phase-14a)
now precedes [diagnostics](#phase-13) in the shared work order.

[Native CI](#native-verification) covers Phases 1–11 through `19a59d6f`.
The separate [GRV-Issue-202](issue-tracker.md#grv-issue-202) fix is recorded.
Retain the original regressions as controls through closeout. Reattaching
a world lost collisions, independent worlds changed each other's motion
and matching replay hashes preceded divergent frames.
Treat trajectory, event, record and replay changes as major-version work.

<a id="closeout-order"></a>

## Closeout order

1. **Gravitas owns the remaining physics decisions.** Include the
   early 050 comparison below when finishing
   [capacity](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#closeout-order)
   before the rest of parity. [Diagnostics](#phase-13) can proceed independently with an
   agreed owner, isolated builds and separate timing windows. Coordinate
   shared files before parallel work.
2. **Use the battle measurements once.** The [scripted comparison](done/capacity-startup-evidence.md#scheduled-hashing)
   triggered the early check for [050](#phase-14a). Bring the hash
   investigation forward and reuse its results in [Phase 14](#phase-14).
   Keep joint traversal and the empty-dimension control in their original order.
3. **One final baseline.** Trailblazer owns its adapter. Coordinate the
   [surface](#phase-12b) and [continuation](#phase-12c) reruns on the same
   [source graph](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#reference-and-validation)
   for [Phase 15](#phase-15). Repeat affected checks before handing off
   for release planning. Reopen any recurring [planar](done/capacity-melee-evidence.md#planar-incident-checks)
   or [spatial](done/capacity-melee-evidence.md#spatial-incident-checks)
   incident before further tuning.

The deferred 500-actor combined host experiment remains separate from
the adapter tests. [NativeAOT hardening](2026-12-30-nativeaot-reference-and-allocation-hardening-plan.md)
also has its own plan. Neither is a prerequisite for this closeout.

## Implementation sequence

The [issue tracker](issue-tracker.md) holds the reproducers.
The [benchmark backlog](benchmark-signal-hardening-backlog.md#active-signals)
holds the measurements. Keep each record open until its own acceptance
evidence is available. Capture controls before changing the relevant owners.

| Phase | Outcome | Tracked evidence |
| --- | --- | --- |
| [1](#phase-1) | World teardown and recovery | [175](issue-tracker.md#grv-issue-175), [189](issue-tracker.md#grv-issue-189) |
| [2](#phase-2) | Runtime isolation and settings | [176](issue-tracker.md#grv-issue-176), [177](issue-tracker.md#grv-issue-177), [190](issue-tracker.md#grv-issue-190), [198](issue-tracker.md#grv-issue-198) |
| [3](#phase-3) | Atomic articulation registration | [178](issue-tracker.md#grv-issue-178) |
| [4](#phase-4) | Checkpoint and replay continuity | [179](issue-tracker.md#grv-issue-179), [180](issue-tracker.md#grv-issue-180), [181](issue-tracker.md#grv-issue-181), [187](issue-tracker.md#grv-issue-187), [194](issue-tracker.md#grv-issue-194), [195](issue-tracker.md#grv-issue-195), [197](issue-tracker.md#grv-issue-197), [198](issue-tracker.md#grv-issue-198), [199](issue-tracker.md#grv-issue-199) |
| [5](#phase-5) | Center-of-mass motion and edits | [182](issue-tracker.md#grv-issue-182), [192](issue-tracker.md#grv-issue-192) |
| [6](#phase-6) | Planar contact response | [183](issue-tracker.md#grv-issue-183), [184](issue-tracker.md#grv-issue-184) |
| [7](#phase-7) | Joint enforcement and payloads | [185](issue-tracker.md#grv-issue-185), [186](issue-tracker.md#grv-issue-186), [193](issue-tracker.md#grv-issue-193), [200](issue-tracker.md#grv-issue-200) |
| [8](#phase-8) | Grounding and constrained motion | [188](issue-tracker.md#grv-issue-188), [191](issue-tracker.md#grv-issue-191), [196](issue-tracker.md#grv-issue-196), [199](issue-tracker.md#grv-issue-199) |
| [9](#phase-9) | Mixed friction and constrained response | [Intentional behavior change](#phase-9-evidence) |
| [10](#phase-10) | Geometry and continuous collision verification | [201](issue-tracker.md#grv-issue-201) and [203](issue-tracker.md#grv-issue-203) |
| [11](#phase-11) | Spatial physical support queries | [New capability](#phase-11-evidence), [199](issue-tracker.md#grv-issue-199) |
| [12A](#phase-12a) | Measured support selection and slope boundaries | Comparison retained below |
| [12B](#phase-12b) | Preserved surface evidence and migrated both spatial probes | Rechecked in 12C |
| [12C](#phase-12c) | Verified one resolved frame and its continuation | Repeat on the combined Phase 15 stack |
| [13](#phase-13) | Diagnose equivalent impacts in both dimensions | Observations and attachment decision |
| [14A](#phase-14a) | Isolate joint traversal and replay hashing | [049](benchmark-signal-hardening-backlog.md#grv-benchmark-049) and [050](benchmark-signal-hardening-backlog.md#grv-benchmark-050) |
| [14B](#phase-14b) | Reconcile remaining costs and controls | [051](benchmark-signal-hardening-backlog.md#grv-benchmark-051) and earlier signals |
| [15](#phase-15) | Verify the combined revisions and hand off | Native conformance, migration and release risks |

Review provider and consumer changes separately. Describe breaking
behavior in the commit body and migration guide.

## Native verification

**2026-12-20.** Each successful develop push below passed the full
Release and ReleaseLean suites and coverage on Windows and Linux, x64
and ARM64, followed by the eight-lane replay comparison. CI uses the
workflow's pinned sibling sources. The local runs in the phase notes
retain their original checkout and dependency provenance.

| Phase | Commit | Issues | Build and replay |
| --- | --- | --- | --- |
| 1 | `53561e89` | 175, 189 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50539973643) |
| 2 | `a6a90d00` | 176, 177, 190, 198 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50545085937) |
| 3 | `13c135c2` | 178 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50553452307) |
| 4 | `7dcab6ad` | 179–181, 187, 194, 195, 197–199 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50577412909) |
| 5 | `8f59937b` | 182, 192 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50585153624) |
| 6 | `2874ea60` | 183, 184 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50589845649) |
| 7 | `6cf88498` | 185, 186, 193, 200 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50665174607) |
| 8 | `6f8e5180` | 188, 191, 196, 199 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50671946795) |
| 9 | `4bda373c` | Intentional behavior change | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50675532290) |
| 10 | `27544091` | 201, 203 | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50678122557) |
| 11 | `19a59d6f` | Spatial support | [Passed](https://github.com/mrdav30/Gravitas/actions/runs/50684051212) |

## Audit evidence

Phase 0 reviewed Gravitas `60712f33` on develop and Trailblazer `0121a39e`.
The completed Trailblazer planar profiles and dimensional locomotion parity
work informed the focus on independently usable components, accepted motion,
continuation and complete host frames. Independent planar, spatial, Mixed,
serialization, performance and downstream reviews were challenged against
production callers and tests. The challenge exposed the external-world
reuse failure. See the [issue reproductions](issue-tracker.md#dimensional-physics-audit--2026-12-19)
and [performance observations](benchmark-signal-hardening-backlog.md#active-signals).

Current-source probes compiled 561 Lean C# inputs in memory with Roslyn
optimization and existing local-stack Lean dependencies on Windows x64
under .NET 11. Existing Release binaries identified with `8a90ecf7` supplied
independent controls and MemoryPack observations. The intervening change
covers planar preferred-normal support. These disposable experiments
establish cases to reproduce. No full build, coverage, native matrix or
canonical benchmark comparison ran in Phase 0.

**2026-12-19 review.** Three independent reviewers challenged lifecycle,
physics and validation assumptions. Follow-up in-memory Lean probes at
`1d545e34` reproduced the live-registration variant of 175, hash history
dependence (198), support divergence (199) and direct motor amplification
(200). The remaining review cases are proposed checks. Where an issue spans
phases, the first phase owns the correction and later phases must preserve
it as their callers change.

## Rules for every phase

1. Record the committed baseline, sibling revisions, dependency selection
   and workload before changing behavior. Reproduce the failing input on
   that revision first. Compare both dimensions in both directions and
   protect explicit Mixed and independent Both behavior.
2. Exercise direct operations and full `Simulate` then `LateSimulate` frames.
   Assert physical outputs, forbidden motion, registration identity,
   ordered events and continuation. Derive fixed-point tolerances from
   rounding, slop and convergence. Coverage alone cannot establish these.
3. Compare equivalent accepted work before timing. Measure warm time and
   calling-thread allocation for ordinary, rejected and changed cases,
   including the following frame. Retain cold spikes, dispersion, conflicting
   evidence and tail or capacity checks appropriate to the claim. Resolve
   introduced regressions in the current phase. Record new independent
   defects and measured signals in their owning trackers.
4. Use existing owners and implemented consumers. Keep deterministic math
   in FixedMathSharp, collections in SwiftCollections, grid identity in
   GridForge and transport mechanics in Chronicler. Preserve engine-neutral
   hosts and native dimensional solvers. Review complexity above 10 and
   justify retained exceptions. Obtain independent `ponytail-review` subagent
   review at shared implementation boundaries and before each handoff.
5. Keep the relevant [guides](../site/guides/OVERVIEW.md), public XML and
   [migration guidance](../MIGRATION.md) synchronized with verified examples.
   Identify API, saved-data, hash, event and trajectory differences. Preserve
   supported historical defaults and explicitly document incompatible
   records. Record concise dated evidence and open decisions here. Leave
   changes unstaged and uncommitted on develop for owner review.

## Validation gates

Follow the [repository validation instructions](../../AGENTS.md) and
[contributor workflow](../../CONTRIBUTING.md). Build netstandard2.1 and
net10.0 in Release and ReleaseLean. Run focused regressions and the full
net10.0 suite in both profiles. Use `UseLocalLsfStack=true`,
`DisableTransitiveProjectReferences=true`, `-m:1` and
`BuildInParallel=false` for coordinated sibling builds. Keep source and
package results distinct and report unavailable lanes.

Require fresh 100% line, branch and executable-method coverage for Gravitas
in both profiles through the repository runsettings and
`.assets/scripts/assert-full-coverage.ps1`. Compare all eight native
Windows/Linux × x64/ARM64 × Release/ReleaseLean captures using
`.github/scripts/compare_replay_captures.py`. Review raw frames, ordered
observations, fixture expectations, dependency identities and provenance.
A local subset is partial evidence. Explain every intentional change
before revising reviewed fixtures. Compare warm-cache continuation with
equivalent live state and measure cold recovery separately. Build DocFX
with warnings as errors and verify local links and examples.

### Native replay scenarios

The [runner](../../tests/Gravitas.Tests/Determinism/ReplayFixtureRunner.cs)
restores a free body through JSON. The
[comparator](../../.github/scripts/compare_replay_captures.py) requires an
exact fixture inventory. Extend the reviewed fixtures, runner, expectations
and comparator together in the owning phase. Require these scenarios in
all eight lanes alongside the original eight fixtures. Phase 2 adds three
fixtures, one for the relay and one for each suspension direction.
Phase 4 adds three Both fixtures for grounding, support reuse and warm
chains. All fourteen are required in each lane.

| Phase | Scenario | Check independently of cross-lane hash agreement |
| --- | --- | --- |
| 2 | Competing CCD relays in Both | Each native relay retains its isolated iterations, limit flag and final motion. |
| 2 | Mixed hierarchy suspended into each pure mode and resumed | An extra hash before switching changes neither later hashes nor resumed observations. |
| 4 | Pending manual grounding transition across JSON restore | WasGrounded matches the uninterrupted control on the first and subsequent frames. |
| 4 | Equal-distance support after collider slot reuse in both dimensions | The same logical support wins with the same normal and subsequent motion. |
| 4 | Coupled joint chain continued from equivalent warm state | Compare ordered impulses, velocities and subsequent hashes. |

Keep malformed records, opposite enablement on reused shells, forced cold
cache controls and Standard-only MemoryPack cases in focused tests. At
Phase 15 verify the expanded inventory and its actual frame observations.

<a id="phase-1"></a>

## Phase 1 — World teardown and recovery

At the audit baseline GravitasWorldContext released a borrowed world while
voxel payloads still referred to the old services. Reset also left an
interrupted step open. Have the context coordinate session teardown and
each collision service detach its own payloads while the grid remains
usable. Preserve external grids, owned-world disposal, idempotence, clock
lifetime invalidation and supported callback recovery. Build on the
[reset closeout](done/2026-10-29-context-reset-reference-closeout.md).

**Accept** when new and reattached worlds agree on contact, query, wake,
removal and second-session traces in TwoD, ThreeD, Both and Mixed. Cover
active and emptied partitions, pooled and unpooled sessions, interrupted
steps, stale handles, failing cleanup callbacks and independent worlds.
Reset must permit immediate settings replacement and registration.

Dispose with live registrations, reuse the same voxel, role and ID, then
deactivate the old handle. Check the new membership before the next step
and repeat the fresh-world comparison. An exception alone cannot establish
safety. Distinguish reset after Simulate returns from nested callback
reentry. If coroutine disposal throws, verify which resources were released,
whether diagnostics were cleared and which reset hooks ran. Define how the
error reaches the host and whether retry is safe.

**Measure and document** disposal, reset and the first reused frame
separately from warmed frames. Check retired references and retained
capacity. Update Host Integration and Runtime Architecture with the
external ownership and interrupted-step rules.

Suggested commit — `fix(runtime): detach borrowed worlds and close interrupted steps`

### Phase 1 evidence — 2026-12-19

**Baseline.** On develop at `d2b608b3`, the first Release run with only
regression tests added failed 12 cases and passed 57. The second session
lost physical response in all four modes with pooling on and off. Retired
planar and spatial handles threw during removal. Both interrupted-step
tests rejected a mode change after control returned to the host.
[Borrowed world tests](../../tests/Gravitas.Tests/Runtime/BorrowedWorldRecoveryTests.cs)
compare contact displacement and frame hashes, then exercise ID reuse,
queries, wake, removal and Mixed response in both directions. Rerunning
the final focused suite against the saved baseline DLL with matching
dependencies gave 22 failures and 59 passes. All 81 passed on the revised
runtime.

**Correction.** Reset and disposal share session cleanup. The existing
collision services detach the exact payloads they own. The physics services
invalidate registrations before the world becomes available. Reset drops
the abandoned step and pending topology reconciliation while preserving
callback depth and the observed grid revision. Coroutine cleanup drains
remaining handles on failure. Reset clears diagnostics and skips hooks on
that failure. Disposal releases ownership in its existing finally path.

**Review findings.** A bounded sweep returned WorldNotReady after reset
and fresh registration. Retired spatial simulation, JSON population and
mobility changes could publish invalid IDs. Rebinding a spatial collider
as bodyless kept its prior body. Even after clearing that link, a stale
role edit in either dimension removed the next dynamic occupant of slot
zero. The regressions cover these paths, pose edits and attachments.
See [host recovery](../site/guides/HOST_INTEGRATION.md#reset-or-end-a-session)
and [migration](../MIGRATION.md#retire-handles-at-a-session-boundary).

**Validation environment.** Windows x64, SDK 10.0.405, .NET 10.0.16.
The local source graph used FixedMathSharp `5bd231eb`, SwiftCollections
`bf4613b9`, GridForge `9c7c8035` and Chronicler `c3158ce9`. Builds and tests
used the serialized local-stack properties in [validation gates](#validation-gates).
Capture provenance names the committed baseline. The runtime includes
the pending Phase 1 changes. These are source builds. The session recovery
example compiled and ran against the Release output.

Both profiles built netstandard2.1 and net10.0 without warnings. The full
net10.0 suites and `.assets/scripts/assert-full-coverage.ps1` passed with
fresh results from `tests/Gravitas.Tests/coverlet.runsettings`.

| Profile | Passed / total | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,331 / 9,331 | 56,594 / 56,594 | 23,735 / 23,735 | 6,079 / 6,079 |
| ReleaseLean | 9,219 / 9,219 | 56,587 / 56,587 | 23,731 / 23,731 | 6,076 / 6,076 |

All eight existing replay fixtures matched reviewed expectations and each
other under `--lanes windows-x64-Release windows-x64-ReleaseLean`. No reviewed
expectations changed. DocFX passed with warnings as errors. The assembled
site check covered 550 rendered pages and 27 required files.

#### Session costs

A disposable .NET 10 Release probe compared the saved baseline DLL with
the pending build, checking loaded hashes and identical local dependencies.
With tiered compilation off, use a borrowed rectangular grid from (−8,−4,−8)
to (16,4,16), 4 Hz, pooling on, zero gravity and air density. Register
unit-mass, unit-radius pairs at X = 0 and 1, Y = 0, Z = 0, 4, 8 and 12.
Both has four pairs per dimension. Mixed uses a left sphere and right circle.
Exclude construction and registration. Measure the first full frame, run
four more, average the next eight, reset, repopulate, step, dispose live,
reattach, repopulate and step. Check left-body displacement and retained
counts outside timing. Skip the baseline's invalid reattached frame.

Values are microseconds, median of four process medians per build.
Run baseline/current/current/baseline with 48 sessions per mode, then
reverse the build order with 96. Reverse mode order for the last two
launches of each group. Discard ten initial sessions per case.
Arrows show baseline to pending. First-frame columns show pending only.

| Mode | Warm step | Reset | Dispose | Fresh | After reset | Reattached |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| TwoD | 39.67 → 39.82 | 15.47 → 14.45 | 1.90 → 12.22 | 75.95 | 65.85 | 68.75 |
| ThreeD | 256.98 → 258.12 | 98.38 → 101.55 | 3.33 → 89.05 | 296.92 | 285.73 | 286.27 |
| Both | 315.34 → 317.12 | 107.35 → 109.08 | 3.33 → 97.50 | 379.12 | 372.55 | 372.57 |
| Mixed | 331.76 → 325.89 | 162.62 → 157.18 | 3.38 → 137.15 | 556.67 | 539.35 | 548.08 |

Disposal now performs the missing detach and registry work. With the
world kept alive across forced collection, all four baseline contexts
survived and all four revised contexts became collectible. Retained
partition counts fell from 48, 510, 558 and 886 to zero on disposal.
Aggregate list capacities remained 64, 512, 576 and 1,088 through reset
and reuse. Timings varied across launches. For example the Both warm
block medians ranged from 312.95–324.40 µs on baseline and 307.86–338.02 µs
on the pending build. The largest observed process p90 for those blocks
rose from 435.84 to 458.75 µs. A separate ThreeD check with 240 sessions
per launch in current/baseline/baseline/current order yielded reset medians
of 98.70, 97.70, 98.40 and 97.05 µs. The small ThreeD reset increase in
the table did not repeat consistently.

Calling-thread allocation was 0 B per warmed step and 64 B per disposal
in the table workloads. Mixed reset fell from 16,432 to 24 B, matching
the other resets. First frames still allocate. A fresh Mixed frame used
427,072 B and reattachment used 420,160 B. In a separate large Mixed
control, a radius-7 sphere and radius-17 circle at zero in a grid spanning
±20 X/Z and ±4 Y retained 9,235 payloads after one step. The first
implementation allocated 295,192 B on disposal and 295,152 B on reset.
Skipping pushes into pools about to be cleared reduced those to 64 and
24 B across five sessions. A separate large 3D disposal reached 4,496 B
once, with 64 B in the other four sessions.

<a id="phase-2"></a>

## Phase 2 — Runtime isolation and settings

At the audit baseline a shared 3D-first CCD budget starved planar relays
in Both. Mode changes left Mixed pairs alive and bound settings bypassed
the clock.
Give independent services separate budgets in Both. Preserve the shared
causal budget in Mixed. Coordinate settings setters and replacement through
one context preflight and commit. Retire departing Mixed pairs exactly once,
with ordered exit notifications, lifetime checks and explicit wake effects.
Define native suspension and resume, per-service pause and callback failure
semantics. Preserve standalone settings construction and standalone service
execution. Review ambient layer names as inputs to default matrix size.

Define which suspended state contributes to replay before changing joint
identities. Prepare all referenced ordinals on every read, including parents
outside the running dimension. If a graph is excluded, specify how references
to it and future resume are represented. Compare Mixed and Both through
each pure mode and back, with only one control hashed before suspension.
Repeat with suspended joints and recycled endpoints.

**Accept** when adding any opposite population to Both leaves each native
trace equal to its isolated control. Compare per-service motion, budgets,
events and queries, since whole-context hashes encode mode. Cover all mode
transitions by setter and replacement, live triggers, sleeping pairs, slab
override rejection, fresh reentry, recycled IDs and two contexts at different
rates. Rejected changes leave settings, clock and membership unchanged.
Reject frame-rate edits through context and bound settings during an open
step. Document the move to between-step changes and preserve elapsed waits
across complete 4 Hz, 2 Hz and 4 Hz steps at a large clock origin.

**Measure and document** competing CCD chains, transitions with zero and
many retained pairs, rejected changes and the next frame. Update Dimensions,
Runtime Architecture, Host Integration and migration notes.

Suggested commit — `fix(runtime)!: isolate Both and retire departing Mixed contacts`

### Phase 2 evidence — 2026-12-19

**Reproduction.** With only tests added at `53561e89`, the first Release
run failed 11 cases and passed 768. Ten failures demonstrated the four
tracked defects. The eleventh incorrectly expected an ongoing contact after
the relay separated. Removing that assumption and rerunning both budgets against
the same DLL showed zero planar handoffs instead of one or two. At limit
two the receiver stayed at X = 2 instead of raw X 19864223747. Both
settings paths retained one Mixed pair. The bound clock stayed at 4 Hz
after a 32 Hz edit and both rate paths accepted edits inside a step.
All four suspension directions depended on earlier reads. Running the
final Release selection against the saved baseline DLL failed 30 of 848.

**Contracts.** The context gives each independent queue its full limit
and retains the shared 3D-first Mixed drain. The controls compare native
motion, limits, independent trigger events and queries. An offset trigger
at the receiver exposed a separate miss on both builds, including pure
2D. See issue 201 for the exact-pose control and [Phase 10](#phase-10) check.

Bound rates and replacements synchronize the clock before observers.
Exits see the committed configuration and completed wake effects. A
failed notification leaves the new state in force. Tests cover all
ordered mode combinations by setter and replacement, suspended forces,
paused services and repeated trigger lifetimes. Review found that a
standalone planar reset followed by rebind delivered the old exit to the
new slot-zero trigger. Native registry resets now reject with live Mixed
pairs. Lifecycle guards protect exit dispatch without preventing attachment
cleanup during rate notifications. See [host changes](../MIGRATION.md#change-settings-between-complete-steps).

Replay prepares both sets of ordinals once and passes the lists to each
writer. [Hash inclusion](../site/guides/SERIALIZATION.md#what-the-hash-covers)
and checkpoint layouts stay unchanged. Suspended joints still contribute.
Repeat slot-reuse controls when Phase 4 changes endpoint identity.
Default matrices remain snapshots of the process-wide count of nonempty
names. The replay runner supplies an explicit matrix.

**Validation.** Windows x64 source builds used SDK 10.0.405, .NET 10.0.16,
FixedMathSharp `5bd231eb`, SwiftCollections `bf4613b9`, GridForge
`9c7c8035` and Chronicler `c3158ce9`. Both profiles built netstandard2.1
and net10.0 without warnings with the serialized local-stack properties.
Capture metadata names the committed baseline and the same dependencies.
The binaries include the unstaged changes. The host settings example
compiled and ran on Release.

The full suites and raw coverage gates passed with fresh results.
All listed tests, lines, branches and executable methods passed or were
covered in each profile.

| Profile | Focused | Full | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Release | 848 | 9,367 | 56,652 | 23,767 | 6,089 |
| ReleaseLean | 847 | 9,255 | 56,645 | 23,763 | 6,086 |

DocFX passed with warnings as errors. The local site check covered 550
rendered pages and 27 required files. All 70 frames across 11 fixtures
agreed across the two local profiles and with the reviewed
expectations. Changing the raw receiver X by one unit in a copied Lean
capture rejected the first relay frame. The eight previous fixtures
remain unchanged. The [hosted comparison](#native-verification) passed all eight lanes.

#### Runtime isolation costs

A disposable Release probe checked the loaded DLLs and identical dependency
hashes. Run baseline, revised, revised, baseline in separate .NET 10
processes with tiered compilation off, reversing case order for the last
two. Use a grid from (−8,−4,−8) to (28,8,28), zero gravity, air density,
damping, minimum speed and restitution threshold, maximum speed 30.
After 80 warmups collect 1,536 observations per case per launch, timing
the operation and measuring calling-thread allocation. Each frame includes
Simulate and LateSimulate. Check results outside timing.

The 1 Hz relays use issue 176's registration order, with shells rebound
outside the timer. At 4 Hz place 64 awake unit-mass radius-½ spheres on
an 8 by 8 grid at spacing 3, Y = 4 or 0, above 64 matching planar
triggers. Run a Mixed step, change to Both, then step again. Check exits,
retained pairs and fresh enters on return. Separately try replacing 4 Hz
Both with 2 Hz Mixed using one radius-½ circle and half-thickness 4097.
Check the original settings and clock before the next step.

Ranges are the two process medians in microseconds. The final column
shows the largest observed process p90 for each build in the same units.

| Operation | Baseline | Revised | Peak p90, baseline / revised |
| --- | ---: | ---: | ---: |
| Both, planar only | 56.60–60.70 | 56.80–58.00 | 101.10 / 71.90 |
| Both, spatial only | 162.50–166.25 | 159.35–166.45 | 252.70 / 325.30 |
| Both, two relays, limit 4 | 243.80–247.55 | 242.90–249.90 | 417.70 / 482.60 |
| Both, two relays, limit 2 | 233.85–260.90 | 248.45–256.40 | 512.00 / 542.60 |
| Leave Mixed, zero pairs | 0.10–0.40 | 0.20–0.50 | 0.70 / 1.00 |
| Next frame, zero pairs | 510.55–598.65 | 486.15–551.60 | 1173.50 / 977.30 |
| Leave Mixed, 64 pairs | 0.20–0.40 | 17.20–17.40 | 0.70 / 24.70 |
| Next frame, 64 pairs | 508.85–565.50 | 488.25–497.45 | 962.30 / 761.00 |
| Reject replacement | 4.00–4.20 | 3.90–4.00 | 6.90 / 7.00 |
| Next frame after rejection | 1.20–1.30 | 1.20–1.30 | 1.40 / 1.40 |

At limit four both builds completed both relays. The equal-work ranges
overlap and tails varied by launch. Repeat on a quiet host before drawing
a throughput conclusion. At limit two only the revised runtime completed
both relays. The baseline retained all 64 pairs and emitted zero exits.
The corrected transition ended all 64 and delivered every exit. All
warmed operations allocated 0 B except rejected replacements, which used
768 B on both builds. The first 64-pair departure on each revised process
took 5.23–5.47 ms including first-use costs and allocated 4,280 B. Its
following frame allocated 0 B. Cold relay frames reached 221 ms with JIT
and up to 59,944 B on the revised build.

<a id="phase-3"></a>

## Phase 3 — Atomic articulation registration

At the audit baseline both constraint services could publish joints and
linked suppression before activation failed. Preflight the complete
ragdoll including link ownership, distinct endpoints, aggregate ID
capacity, host pose conversion, role transitions and suppression. Keep
dimensional frame validation native.
Share admission and publication rules where both services use them.
Review public exclusion checks with equal collider IDs in different worlds.

**Accept** when rejected registration preserves every role, pose, joint,
filter, ID allocation, event and replay observation. Exercise failure on a
later link, an open step, invalid definitions, exhausted capacity and failed
parent transforms. Remove and re-register successfully. Compare standalone
joints and ragdoll-owned joints with each self-collision policy.

**Measure and document** accepted and rejected bursts, removal, first wake
and steady chains. Retain benchmark controls 036 and 039. Document activation,
ownership, error and retry semantics in Host Integration and Runtime
Architecture.

Suggested commit — `fix(constraints): preflight complete ragdoll registration`

### Phase 3 evidence — 2026-12-19

**Reproduction.** On `a6a90d00` four new Release cases failed before
runtime edits and 225 focused cases passed. Between Simulate and
LateSimulate, register a dynamic and a static link with SuppressAllLinks.
Both dimensions reported zero ragdolls after the exception but still
excluded the pair. Adding one valid joint left that joint registered.
The final regression assembly against the saved baseline DLL failed 35
of 40 compatible cases, including the Mixed projected-shear case. A later
invalid parent could also leave an earlier host pose changed. Processing
a child before its parent could move it to X = −4 instead of 2.

**Correction.** Validate live endpoints, authored joint payloads, suppression
policy and aggregate capacity. Build the owned joints privately. For a
kinematic transition, preview the hierarchy parent first and validate the
projected shapes before publishing any local poses. Each native service
keeps its own frame conversion and uses the same publication path for
standalone and owned joints. Rejection leaves no diagnostic, registration or filter
to unwind. Tests cover full frames, replay, corrected retries, independent
suppression owners, failed conversions, parent ordering, Mixed admission,
foreign collider IDs and recycled slots in Both.

Register between complete steps, even for an unchanged role. A retiring
endpoint can no longer acquire a constraint during exit. A native service
reset invalidates its graph before slot reuse and keeps the session ID
sequence. Accepted registrations preserve authored order. No API signature,
record layout or replay fixture changed. The separate checkpoint activation
and topology defects remain in Phase 4. See the
[host contract](../site/guides/HOST_INTEGRATION.md#registering-a-ragdoll)
and [migration guide](../MIGRATION.md#register-complete-articulations-between-steps).

**Validation.** Windows x64 source builds used the validation flags above,
SDK 10.0.405, .NET 10.0.16, FixedMathSharp `5bd231eb`, SwiftCollections
`bf4613b9`, GridForge `9c7c8035` and Chronicler `c3158ce9`. The local replay
metadata names the baseline revision and those dependencies. The binaries
include the unstaged changes. The guide example ran in both dimensions
on Release.

Both profiles built netstandard2.1 and net10.0 without warnings.
The focused constraint and ragdoll tests and the full net10.0 suites
passed. Fresh raw coverage reached 100% in all three columns.

| Profile | Focused | Full | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Release | 271 | 9,413 | 56,720 | 23,835 | 6,112 |
| ReleaseLean | 264 | 9,301 | 56,713 | 23,831 | 6,109 |

The native comparator matched all 70 frames across 11 fixtures in both
local profiles and against reviewed expectations. DocFX passed
with warnings as errors. The assembled site check covered 551 pages
and 27 required files.

Independent reviewers checked the registration boundary, pose preview,
retirement and slot reuse, complexity and final changes. The implementation
adds 190 net runtime lines, primarily reusable pose staging, and 755 net
test lines. The [complexity register](../complexity-exceptions.md) explains
the registration, activation and parent-ordering decisions.

#### Articulation costs

A disposable Release probe compared baseline and candidate DLLs with
matching dependencies. Timings preceded the file-only split of the pose
node and test enum. The duration controls also ran after the split.

Run four processes in baseline, candidate, candidate, baseline order
with tiering off. Reverse workload order for the last two. Use 80 warmups and 1,536 samples per process. Set gravity,
air density and damping to zero at 32 Hz. Place six unit masses at
X = 0 through 5 with radius ¼ circles or spheres. Join adjacent local
anchors at ±½ X with pins or ball sockets and suppress all links.
Use four such chains three units apart for each burst. Make each last
link static outside timing, reject missing endpoint 7 including the catch,
accept the corrected definitions, then remove all four. Check counts,
peak IDs, roles and adjacent and distant filters after each operation.

Use one separate chain for wake and steady frames. Reset and sleep all
links outside timing. Apply a unit X impulse at the tip and step through
LateSimulate. Continue steady frames after the final wake. Every link
woke. Wake and terminal tip X (5.03125 and about 13.422) and both hashes
matched within each dimension across all four runs.

Values are the range of process medians and the higher process p90 in
microseconds. The last column gives median calling-thread bytes on both
builds.

| Operation | Baseline | Candidate | p90 baseline / candidate | B |
| --- | ---: | ---: | ---: | ---: |
| 2D reject four | 13.5 | 13.4–13.7 | 17.9 / 24.1 | 1,888 |
| 3D reject four | 14.6–14.7 | 14.3–14.9 | 25.8 / 25.3 | 1,888 |
| 2D accept four | 20.6–20.9 | 20.3–23.0 | 27.9 / 39.4 | 8,480 |
| 3D accept four | 62.15–63.3 | 63.9 | 103.5 / 93.3 | 10,240 |
| 2D remove four | 4.5–4.6 | 4.6–4.7 | 6.2 / 6.7 | 0 |
| 3D remove four | 5.0–5.6 | 5.0–5.7 | 7.8 / 7.6 | 0 |
| 2D wake | 72.9–73.7 | 74.05–74.1 | 92.9 / 103.8 | 0 |
| 3D wake | 165.3–165.45 | 160.5–165.5 | 327.6 / 244.6 | 0 |
| 2D steady | 68.6 | 67.9–69.1 | 90.4 / 93.9 | 0 |
| 3D steady | 161.55–163.7 | 159.9–164.1 | 273.4 / 260.7 | 0 |

An intermediate validation helper raised rejection to 3,072 B per burst.
Keeping the validation loop in registration restored 1,888 B. First accepts
used 12,336 B planar and 14,096 B spatial on both builds. Cold wakes with
JIT reached 198.35 ms and 28,112 B across runs. Both builds reached peak
joint ID 32,320. Accepted bursts peaked at 1,581,392 B planar and 1,583,152 B
spatial. See [the capacity signal](benchmark-signal-hardening-backlog.md#grv-benchmark-052).

**Following frames.** Repeat with one chain and 512 samples. Step after
each rejection, acceptance, switch to kinematic, reactivation and removal.
Terminal hashes matched. All warm switches and following frames allocated
zero bytes. The five candidate frame medians ranged from 5.6 to 62.9 µs
planar and 17.8 to 125.8 µs spatial, against 5.5 to 64.1 and 18.0 to
124.95 µs respectively. A first switch to kinematic now reserves reusable
pose scratch. Cold costs increased from 672 to 2,032–2,200 B planar and
8,064 to 9,424–9,592 B spatial.

Checking the same root geometry twice raised spatial switch medians from
62.1–63.4 to 72.2–77.15 µs in a busy 256-sample run. Reuse the checked
body pose only for a changing root with identical rotation, scale and
planar Y. The 512-sample medians were 15.6–15.7 versus 15.9–16.2 µs
planar and 52.8–53.3 versus 53.2–53.9 µs spatial. Peak process p90 was
20.7 versus 22.3 and 73.1 versus 82.9 µs respectively. The host also ran
validation jobs. Tails varied by launch and an earlier acceptance run
favored the candidate in 3D. Repeat on a quiet host before interpreting
small timing differences.

The strict ragdoll and non-gating heavy-chain duration reports matched
byte for byte, including the first-use allocations in controls 036 and
039. The 100:1 chains remained outside geometry bounds in both dimensions
at 32 and 60 Hz. This comparison establishes unchanged behavior. It does
not resolve the chain quality limits.

<a id="phase-4"></a>

## Phase 4 — Checkpoint and replay continuity

Constraint hashes omit link topology and use local collider IDs. Body
records lose pending grounding transitions and can admit contradictory
motion. Ragdoll population invokes activation. Assign one authority to
each recorded field across the context, settings, body, joint and ragdoll
owners. Hash canonical live endpoints, membership and suppression. Preserve
meaningful history at rest, valid speed-cap rounding and pending transitions.
Keep individual joint enablement and sleep through hydration. Define the
pooling policy and validate stale or contradictory links before use.

Separate temporary bodyless collider churn from dynamic, joint and ragdoll
ID histories. Hold live registration order and public command targets fixed
in the first control. For other histories check the next registration and
the same logical command after restore before declaring them equivalent.
Resolve equal-ranked authoritative support by canonical live order in both
dimensions. Review documented public collider-ID ties and migration before
changing exposed results. Recheck Phase 2 with canonical joint endpoints.

**Accept** when different physical graphs are distinguished before stepping
and equivalent histories agree on hashes, support and next frames.
Compare immediate state and subsequent frames after manual grounding,
motion, lowered limits, sleep, disabled joints and settings replacement.
Exercise fresh and reused shells,
missing keys, inconsistent directions and speeds, malformed roles and stale
typed links. Test JSON in both profiles and MemoryPack in Standard. Keep
host bindings intact and document the recovery boundary for rejected loads.

At one solver iteration compare identical coupled chains in 2D and 3D.
Repopulate unchanged joint records on one side to clear its warm impulses.
Compare both hash modes, velocities and next-step impulses against matched
warm and matched cold controls. Distinguish state that drives continuation
from diagnostic counters and define what each hash mode guarantees.
Load disabled joints into enabled sleeping shells and the reverse, both
standalone and in ragdolls. Check enabled counts, suppression and sleep.

**Measure and document** recording, population, first resumed step and
steady hashes separately. Capture sparse Mixed hashing before schema edits.
Version affected sections, reconcile the body version table and document
legacy defaults, load order, cache recovery and incomparable hashes in
Serialization and Migration.

Suggested commit — `fix(replay)!: preserve articulation topology and checkpoint transitions`

### Phase 4 evidence — 2026-12-19

**Reproduction.** New tests against the unchanged Release runtime from
clean develop `13c135c2` produced 33 failures in 43 cases. Two were bad
predictions about equal-mass warm starts. The other failures included
missing manual grounding history on the first resumed step, accepted
contradictory drag direction, sleeping links waking, disabled joints
changing state, a lost false pooling value and different supports after
temporary slot reuse. Jointless suppression graphs hashed equally before
diverging on contact. Identical joint endpoints hashed differently after
bodyless churn. Retiring a ragdoll changed the next public ID without
changing the hash. The guide's 8/5 body versions already lagged the 9/6
writers. The Phase 2 suspension fix remained green.

A second test run against the saved baseline DLL isolated six failures.
The default 3D motor target changed from zero to identity on population
in both transports. Using an explicit identity target removed that
confounder. At 32 Hz, zero external forces, one iteration and anchors
at ±1 X, give the final link of a three-body chain a +1 X impulse.
Repopulate both joints on one side. Equal unit masses gave equal next
velocities but different incremental impulses. With middle mass 3,
fixed-point rounding changed the velocities too, in both dimensions.
The old authoritative hash missed this distinction. Matched warm and
matched cold controls now agree separately.

**Contract.** [Body tests](../../tests/Gravitas.Tests/Serialization/BodyCheckpointContinuationTests.cs)
exercise legacy defaults, reused shells, pending transitions, speed-cap
rounding and contradictory motion, including an unrepresentable diagonal
length. Compare the halved vector and speed when the outward length
overflows. The component and limit rounding each cost at most one extra
raw unit in that comparison. Valid motion survives a subsequently lowered
limit until the next update.

[Constraint tests](../../tests/Gravitas.Tests/Constraints/ConstraintContinuityTests.cs)
separate live endpoint order from command identity. Hash ordered links,
owned joints, policies, issuance and signed warm impulses in both modes.
Diagnostic solve metrics stay extended. Restore roles and sleep with the
body, enabled counts and filters with the joint, then validate ragdoll
activation against those roles. Neither joint nor ragdoll load wakes
endpoints. Verify stale handles and typed links against current lifetimes.
The settings saver accepts the prior eleven-member MemoryPack record and
defaults missing pooling policy to enabled.

[Dynamic history](../../tests/Gravitas.Tests/Determinism/DynamicHistoryReplayTests.cs)
is a host precondition. Reversing retirements preserves the current hash
but changes the next issued slot. A command addressed by the new handle
still reaches the intended body. Reproduce retirement order for numeric
identity. Repeated all four suspension transitions with canonical joint
endpoints. A separate counter exhaustion probe exposed GRV-Issue-202 on
the baseline. It affects registration before support selection can run.

[Support tests](../../tests/Gravitas.Tests/Determinism/SupportOrderReplayTests.cs)
cover probes, planar contacts, bounded and ordinary planar support queries,
with and without earlier hash reads. Live registration order breaks physical
ties within a preference tier. Geometry queries retain ID order.
The [restore guide](../site/guides/SERIALIZATION.md#replay-workflow) and
[migration notes](../MIGRATION.md#rebuild-checkpoint-and-replay-baselines)
cover defaults, rejected loads and incompatible hashes.

**Validation.** Windows x64 source builds used the flags above, SDK
10.0.405, .NET 10.0.16, FixedMathSharp `5bd231eb`, SwiftCollections
`bf4613b9`, GridForge `9c7c8035` and Chronicler `c3158ce9`. Both targets
built without warnings in each profile. Fresh raw line, branch and
executable-method coverage reached 100% in each column.

| Profile | Focused | Full | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Release | 1,178 | 9,479 | 56,793 | 23,885 | 6,118 |
| ReleaseLean | 1,052 | 9,343 | 56,786 | 23,881 | 6,115 |

Before changing the 70 earlier frame expectations, compared the raw
observations. Only hashes changed. Three Both fixtures add nine frames
covering the true/false/false grounding transition, positive support
normal X after slot reuse and coupled warm impulses. The native comparator
matched all 79 frames in 14 fixtures across both local profiles and against
expectations. Captures name the baseline plus local dependencies. The
separate unstaged source snapshot includes the new fixtures and comparator.

DocFX passed with warnings as errors. The assembled site check covered
551 pages and 27 required files. Independent reviews covered graph
identity, load order, extreme speeds, transports, public support ordering
and the final motion change. The change adds 136 net runtime lines and
2,455 net test lines including fixture JSON. See the
[complexity register](../complexity-exceptions.md) for retained decisions.

#### Checkpoint costs

A disposable Windows x64 Release probe used separately built baseline and
candidate DLLs with matching loaded dependencies. Run baseline, candidate,
candidate, baseline in fresh processes with tiering off. Reverse workload
order for the last two. Time individual operations after 40 warmups with
`Stopwatch` and calling-thread allocation deltas. Check restored hashes
against the source before resuming and terminal hashes across launches
within each revision.

Use a pure world at 4 Hz with zero gravity, air density and damping. Give
one unit-mass radius-½ circle or sphere a +1 X impulse and step once.
Use manual spatial grounding. Record the same source 512 times, populate
a matching existing shell 512 times, then hash its fixed state 1,024 times.
For each of 512 resumed frames reload outside timing, then time both step
phases. The clock advances between samples. This isolates the first step
after population, not a timeline rewind.

Each cell gives the range of process medians in µs from baseline to
candidate. Final column gives median bytes for save/load.

| Case | Record | Populate | First step | Steady hash | B |
| --- | --- | --- | --- | --- | --- |
| 2D-JSON | 7.9–8.3 → 8.0–8.7 | 16.8–17.0 → 16.2–17.2 | 5.4–5.6 → 5.3–5.5 | 2.8–2.9 → 2.8–2.9 | 4088/3040 |
| 2D-MP | 1.0–1.1 → 1.1–1.2 | 5.2 → 5.2–5.4 | 4.9–5.0 → 4.9–5.0 | 2.9 → 2.9 | 2136/3160 |
| 3D-JSON | 22.7–23.5 → 21.9–27.6 | 48.6–52.5 → 47.5–53.4 | 15.2 → 15.5–15.8 | 3.7–3.8 → 3.8–3.9 | 14712/7288 |
| 3D-MP | 2.4–2.5 → 2.5–2.6 | 14.8–17.4 → 15.3–18.2 | 14.1–14.4 → 14.3–14.6 | 3.7–3.8 → 3.8–3.9 | 4136/5304 |

The initial motion grouping added 24 B to the compact 3D JSON save.
Replaying the same properties through the JSON writer reproduced that
difference by order alone. Recording position before velocity and
publishing only after both channels validate restored the baseline median.
MP means MemoryPack. All four ordinary record and load byte medians
match the baseline. The largest body load p90 was 54.5 µs on the
baseline and 55.9 µs on the candidate. First-use costs include runtime
and serializer startup. In reverse order the first 3D JSON save cost
93.1 ms and 284,760 B before, 92.2 ms and 309,112 B after. No claim
of faster startup follows from these samples.

Two further candidate launches used manual set then clear before recording.
A negative linear speed edit timed rejection including the catch. Restore
valid data before resuming. A separate JSON joint control used stationary
unit masses at X = 0 and 2 with anchors ±1 X, a pin or ball socket and
linked suppression. These cases describe different payloads and work.

| Case | Record | Populate | Reject | First step | Steady hash | Median B record/load/reject |
| --- | --- | --- | --- | --- | --- | --- |
| 2D-JSON | 12.1–15.6 | 23.1–23.6 | 13.1–13.6 | 4.4–4.7 | 2.9 | 10440/4200/2488 |
| 2D-MP | 1.4–1.7 | 5.8–6.2 | 6.0–8.5 | 4.0–4.1 | 2.8–3.0 | 2760/3960/4728 |
| 3D-JSON | 24.1–29.4 | 51.4–52.5 | 29.3–29.6 | 15.0–15.1 | 3.8–3.9 | 15688/7352/6888 |
| 3D-MP | 2.7–3.0 | 15.2 | 8.8–9.0 | 14.2–14.5 | 3.8–3.9 | 4840/5936/6704 |
| joint2 | 4.8–4.9 | 5.3 | — | 5.4–5.5 | 5.2–5.3 | 3424/2528/— |
| joint3 | 15.0 | 11.8–11.9 | — | 7.6–7.9 | 7.4 | 10672/5640/— |

#### Sparse replay costs

Use the GRV-Benchmark-050 lattice and verify zero live native and Mixed
pairs. After one complete step measure 96 samples per operation after the
same warmup. Time both hash modes separately on fixed state, then step
alone and step plus authoritative hash on the advancing world. Before any
schema edit, Mixed authoritative medians were 130, 832 and 2,411 µs at
64, 256 and 512 per dimension. The paired reruns below use the same
process order as the body probe. Each range spans the two medians in µs.

| Mode and count | Authoritative | Extended | Step | Step + hash |
| --- | --- | --- | --- | --- |
| Both-64 | 106.6–109.0 → 107.0–111.3 | 154.5–154.7 → 151.3–158.3 | 68.9–70.5 → 68.7–74.6 | 176.7–180.5 → 176.7–185.0 |
| Both-256 | 524.5–532.1 → 526.1–542.0 | 702.0–711.5 → 700.8–705.5 | 274.8–278.9 → 275.0–279.6 | 790.0–833.2 → 797.8–807.6 |
| Both-512 | 1278.4–1300.0 → 1335.1–1340.3 | 1670.4–1683.5 → 1637.8–1732.6 | 554.4–561.4 → 553.4–557.8 | 1853.7–1858.4 → 1856.7–1900.7 |
| Mixed-64 | 123.5–123.8 → 123.8–124.1 | 169.2–169.7 → 169.8–172.9 | 73.8–74.0 → 74.1–76.3 | 198.9–199.4 → 198.8–203.0 |
| Mixed-256 | 740.7–744.2 → 743.4–761.8 | 923.8–935.3 → 920.5–940.4 | 285.5–288.1 → 284.2–287.0 | 1046.8–1055.2 → 1034.7–1039.2 |
| Mixed-512 | 2203.0–2218.0 → 2188.2–2206.6 | 2584.1–2606.6 → 2603.7–2645.0 | 565.4–581.8 → 569.5–575.3 | 2814.9–2834.7 → 2775.5–2821.8 |

Warm hash samples allocated zero bytes. At 512 per dimension, Mixed
authoritative p90 reached 2,321 µs before and 2,332 µs after. Both
authoritative medians rose at 512 in the first comparison. A separate
candidate/baseline/baseline/candidate repeat with only the 512 Both
lattice and the four ordinary body cases gave 1,348–1,361 µs baseline
and 1,330–1,341 µs candidate. Some site checking overlapped the start
of the repeat. The direction did not hold. The quadratic pair scans
remain open under GRV-Benchmark-050.

Median resumed allocations were zero. Reverse-order 3D MemoryPack resumes
peaked at 7,888 B baseline and 6,136 B candidate. The pending 2D MemoryPack
case peaked at 24,624 B. The repeat sampled 2,048 first steps per ordinary
case per process with no measured allocations. The spike source is
unresolved. These local samples establish neither a universal zero-allocation
guarantee nor a throughput improvement.

<a id="phase-5"></a>

## Phase 5 — Center-of-mass motion and edits

Both integrations move the authored origin by linear velocity before
rotation. For a free dynamic body, advance world COM by COM velocity times
the accepted duration. Recover origin from the new COM minus the rotated
local offset. Use that trajectory during CCD, including clipped intervals.
Preserve the host pose convention for kinematic targets. Specify the pivot
and reaction when axes are locked before changing those cases. Keep planar
yaw and scalar inertia separate from quaternion and tensor integration.

Apply the mass mutation preflight, cache invalidation and wake guarantees to
COM override and reset in both body owners. Define what a live COM edit
holds fixed. Preserve same-value behavior, authored geometry and host
transform identity.

**Accept** stationary COM in free spin, linear COM travel with simultaneous
rotation, and consistent point velocities for offset primitives, compounds
and explicit overrides. Test repeated turns, partial-axis locks, kinematic
sweeps, CCD contacts, failure at representability boundaries, sleeping edits
and restored mid-spin trajectories. Bound rounding from the actual rotation
and final materialization operations.

Before closing this phase, spin a centered circle or sphere about an
overridden COM. Place a small obstacle on the intermediate arc clear of
both endpoints and their chord. Require the hit as mover and moving target,
including Mixed and a clipped CCD handoff. Conversely, an offset round
collider centered on its COM must produce no orbital hit under pure spin.
Check angular sweep admission and intermediate poses against the same pivot.

**Measure and document** centered and offset free motion, rotational CCD,
edit plus first-step cost and cache rebuilds. Update Host Integration,
Dimensions, Collision Pipeline, Serialization and Migration.

Suggested commit — `fix(motion)!: integrate free bodies about their center of mass`

### Phase 5 evidence — 2026-12-19

**Reproduction.** All 20 initial cases failed on `7dcab6ad` before
runtime edits. Four free-spin cases used mass-one round shapes offset
+1 X at 4 Hz with gravity and dissipation disabled. With zero linear
velocity the first turn moved COM to (0.968912, 0.247404) in X/Z and
(0.822064, 0, −0.569395) in 3D. Translation added the same error to
the expected quarter-unit step. Eight pure and Mixed mover or target
cases missed the intermediate arc. Eight edit cases exposed early
publication on failed inertia preparation, retained caches or missed
wake transitions. See [182](issue-tracker.md#grv-issue-182) and
[192](issue-tracker.md#grv-issue-192).

**Motion.** Each dynamic segment advances COM and recovers the authored
origin from the difference of the rotated arms. A locked linear axis
absorbs that component of reaction at COM. Other axes and angular
response remain available. A kinematic command and its point velocities
use the host origin. Dynamic tests check the represented arm difference
before rounding, including minimum travel and unrepresentable endpoints.
Allow half a raw unit per origin rounding and half for the exposed COM.
Repeated turns, partial locks on compounds and restored spins check
physical pose and continuation. An earlier movement callback changed a
later spinning body's expected COM from X = 1 to X = 4. Using live pose
and velocity also preserves a new angular impulse after frame preparation.

**Sweeps.** In Mixed, two radius-1/8 shapes meet along a quarter turn
from (−3, 0) to (0, 3) about zero. The witness at (−3, 3)/√2 is more
than 0.8 units from the chord. Test both source directions and both
spinner roles, then switch to a shape centered on the mass pivot and
require a miss. Box overlap alone exhausted refinement on diagonal
approach. The sphere-to-cylinder bound uses radial and cap clearance
and a round shape's angular bound uses its center's orbit. A linear
cast keeps the initial orientation, then reconstructs the true pose at
impact. A Mixed search previously leaked its last sample into that
calculation. Tests require impulse transfer to a compound in each
direction and spin only over the remaining time.

At the TOI limit, a stationary tail represents the stopped pose.
When the trajectory is full, replace the last segment at its start.
A planar handoff against a wall previously committed X = 0.327 while
later queries sampled X = 2.444. Tests compare both endpoint and
orientation. Reviews also caught a separating spatial proxy masking a
closing sphere, loss of small turns with long mass arms and overflow
at a hypothetical zero-travel pose. The existing zero-pivot angular
threshold still applies to distant geometry. See the
[turn contract](../site/guides/CONTINUOUS_COLLISION_DETECTION.md#when-a-turn-needs-a-sweep).

**Edits.** Both owners now use mass preflight and publication rules.
Keep host identity, pose, accepted motion and geometry. Prepare inertia
before publishing the offset or its ownership. Actual changes clear
warm contacts, joints and CCD state and synchronize awake membership.
Taking explicit ownership is a change even at identical coordinates.
Repeating an explicit value and resetting a derived value preserve sleep.
There are no new checkpoint fields, replay sections or fixture changes.

#### Motion and edit costs

Windows x64 .NET 10 Release, local siblings as in Phase 4, tiering off.
Run the same disposable `dotnet Gravitas.Benchmarks.dll` against baseline
and candidate payloads in ABBA order, reversing case order for the last
two processes. Use 16 mass-one dynamic circles or spheres at five-unit
X spacing, radius 1/2, angular speed one about yaw or Y, 32 Hz, no
gravity, air, damping or sleep. Warm 40 calls, then sample 256 complete
steps or 512 batches of 16 edits with Stopwatch and calling-thread GC
counters. Entries are the two process medians in µs per batch, rounded.
Run order and concurrent validation produced noisy tails.

| Work | 2D baseline | 2D candidate | 3D baseline | 3D candidate |
| --- | ---: | ---: | ---: | ---: |
| Centered discrete spin | 50 / 50 | 50 / 50 | 168 / 162 | 161 / 168 |
| Shape offset +X, discrete | 109 / 124 | 100 / 105 | 408 / 355 | 357 / 403 |
| Shape offset +X, explicit zero COM, continuous | 178 / 177 | 177 / 177 | 646 / 687 | 601 / 636 |
| Shape offset +X, derived COM, continuous | 179 / 177 | 105 / 104 | 710 / 722 | 378 / 399 |
| Centered shape, COM +X, continuous | 55 / 54 | 318 / 331 | 175 / 172 | 1,586 / 1,851 |
| Alternate explicit +X and +Z | 11 / 11 | 28 / 27 | 43 / 43 | 99 / 98 |
| First step after edit | 53 / 51 | 90 / 90 | 174 / 172 | 377 / 373 |
| Edit and first step together | 64 / 63 | 114 / 116 | 213 / 211 | 492 / 483 |
| First step after editing eight linked pairs | 165 / 167 | 201 / 209 | 553 / 532 | 700 / 732 |

Centered and explicit-zero controls matched terminal replay hashes.
Spatial explicit-zero p90 ranged from 1,949 to 13,110 µs baseline and
1,189 to 1,497 µs candidate. These samples cannot establish a speedup.
The derived-offset case no longer sweeps an orbit, while the explicit
offset case now performs the missing sweep. See
[053](benchmark-signal-hardening-backlog.md#grv-benchmark-053) for a
pair of equivalent physical orbits with different origin placement.

Repeated identical explicit edits took at most 0.1 µs at p90. With a
fixed +X override and no edit, candidate steps took 90 µs planar and
383–394 µs spatial in a second series. The edit path also pays for
transform validation, wake and cache invalidation. For the joint case
co-locate eight pairs with collision suppressed, connect pin or ball
socket joints and seed row zero with one before each edit. The baseline
retained one and the candidate cleared it. Repeated candidate frames
without the request took 155–162 and 451–478 µs with seeded rows.
First observed joint frames including startup took 41–171 ms and
8,056–14,608 B on the candidate. Warm joint frames measured zero bytes.

An open-step edit was incorrectly accepted on the baseline. The candidate
rejected all 13,568 attempts per dimension per launch, taking 35–36 µs
and 7,424 B median per 16 caught exceptions. The following step measured
50–51 µs planar and 157–166 µs spatial with zero bytes. Accepted warm
cases had zero median allocation. Two centered planar controls showed
isolated 2,312 and 3,528 B peaks. Four repeat launches of 2,048 centered
steps per dimension observed no allocations. The spikes remain unexplained.

#### Phase 5 validation

Both netstandard2.1 and net10.0 built without warnings against the local
stack on Windows x64 with SDK 10.0.405 and .NET 10.0.16. Each full suite
passed the raw 100% line, branch and executable-method gate.

| Profile | Focused | Full | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Release | 196 | 9,564 | 56,968 | 24,029 | 6,140 |
| ReleaseLean | 191 | 9,426 | 56,961 | 24,025 | 6,137 |

The native comparator matched all 79 frames in 14 fixtures across both
local profiles and against the reviewed expectations. Captures
identify the committed baseline and local dependencies. The separate
source snapshot records the unstaged runtime and tests.

DocFX passed with warnings as errors. The assembled site check covered
551 rendered pages and 27 required files. Independent review covered
mutation atomicity, clipped motion, contact arms, numeric thresholds
and live callbacks. The final change adds 397
net runtime lines and 1,476 net test lines. See the
[complexity register](../complexity-exceptions.md) for retained decisions.

<a id="phase-6"></a>

## Phase 6 — Planar contact response

Single-group planar contacts can lose rebound or leave closing face
velocity. Capture incoming velocity and contact arms before any warm start,
including single-pair fast paths. Evaluate coupled normal loads against
the spatial flat-support and existing planar grouped solves. Keep planar
scalar friction and the spatial friction disk. Retire superseded response
branches when the stronger owner covers their cases.

**Accept** the frictionless square outcomes of 0 and −4 at restitution 0
and 1, and the elastic corner result (−4,−4) at one, two and six iterations.
Check direct and island response, reversed order, free and frozen yaw,
off-center hits, unequal masses, compound groups, threshold boundaries,
warm starts, sliding, stacks and repeated impacts. Verify normal velocity,
torque, energy and complete-shape separation within the stated solver model.

**Measure and document** isolated contacts, large islands, supported stacks,
cache reuse and cold versus warm grouped contacts. Keep 3D and Mixed controls.
Explain restitution timing, correction and fallback in Collision Response,
Dimensions and Migration.

Suggested commit — `fix(response)!: preserve incoming restitution and couple planar face loads`

### Phase 6 evidence — 2026-12-20

Reproduced [183](issue-tracker.md#grv-issue-183) and
[184](issue-tracker.md#grv-issue-184) before editing runtime source.
The test host and disposable probes loaded the same Release assembly
built from Gravitas `8f59937b` with local FixedMathSharp `5bd231eb`,
SwiftCollections `bf4613b9`, GridForge `9c7c8035` and Chronicler `c3158ce9`.
Eight of the fourteen original square and corner cases failed.

| Frictionless impact at 4 Hz | Committed | Revised |
| --- | --- | --- |
| Free-yaw square at +4, restitution 0 / 1, direct and full frame | +2.4 / +0.8 | 0 / −4 |
| Locked-yaw control, same inputs | 0 / −4 | 0 / −4 |
| Elastic circle at (+4,+4), either wall order, one iteration | (−4,−4) | (−4,−4) |
| Same corner, two or six iterations | (0,0) | (−4,−4) |

Averaging independent point impulses included rotational compliance
even when the two torques canceled. The two-row solve now selects the
loaded ends together. A generic support solve tolerated tiny closing
speeds and rounded an asymmetric pivot too early. The face solve uses
exact determinant products after constructing the fixed-point matrix.
The stack keeps its existing multi-row solve. Both share the checked
row, matrix and motion preparation. Spatial flat support stays specific
to its narrower rest conditions. Mixed response is unchanged.

All planar rows share the incoming motion rule, including point contacts
in larger islands. The live residual changes each iteration. This also
prevents a later constraint from treating transmitted motion as a new
impact. Independent review exposed three boundaries verified by tests.
A stationary floor contributes zero to the upper body's slot in the
stack system. The two incoming yaw contributions combine before
threshold rounding. A nearly locked oblique normal can amplify a
rounded effective mass into an energy gain, so partial projections use
exact rows even for a single point.

The symmetric outcomes are exact. Tests also check the next corner
frame, repeated asymmetric loads, one-end lift, unequal mass momentum
and energy, locked motion, speed-limited warm starts, scalar sliding,
joined compound contacts and top-heavy stacks. The face checks the
proposed speeds to eight raw units before publication. Long levers
can require exact fallback, where one raw unit of published yaw spans
the arm length in raw point-speed units. Independent normals, conflicting
rotation-only targets and friction still have a finite iteration budget.
A capped symmetric impact applies the cap after the combined load and
drops the clipped cache. See [Collision Response](../site/guides/COLLISION_RESPONSE.md#incoming-motion-and-face-loads)
and [Migration](../MIGRATION.md#recheck-planar-impacts-and-stacks).

#### Response storage and measurements

An intermediate implementation kept motion anchors and incoming speeds
on every pair. Four batches of 4,096 new circle pairs on Windows x64
measured 952 B per pair on the baseline, 1,144 B with embedded snapshots
and **944 B** in the final design. The probe preallocated the reference
array and counted calling-thread bytes for construction only. An isolated
pair now uses local state. Up to 32 snapshots fit in 6.25 KiB of stack
space. Larger islands grow a reusable context buffer. Every sweep reads
only the contacts captured in the current island. A 40-body test changes
the incoming speeds between frames and checks momentum, first-row
exchange, the tail response and every body's final pose.

Disposable Release probes ran the same host against the two assemblies
in baseline, candidate, candidate, baseline order. Reverse the case order
for the second launch of each build. Disable tiering, gravity, air drag,
damping and sleep. Use 4 Hz, six iterations, zero bounce threshold,
speed limit 12 and a fixed wall. Reset poses and velocities outside the
timer. An isolated body starts at X = 0 and reaches a wall at X = 3
at speed 4. Use unit circles and side-two boxes. The compound has unit
circles at offsets ±2. A declared wall surface gives two groups. For
the stack drive masses 2 and 1 at 8 and 4 into fixed support. For a
chain, successive speeds differ by 1/8 with a 1/32 gap. All interfaces
touch at the end of integration. Cold rows explicitly clear the cache.

Time both simulation phases together, or resolve a retained manifold
for direct rows. Discard 40 warmups, then measure 256 frames, 128 for
the stack, 64 for chains and 1,024 direct calls per launch. Record
median and p90 time, calling-thread allocation and terminal replay hash.
These are matched input probes. Different loads, rebound and later
motion change the work and prevent a general speedup claim.

| Workload | Baseline median µs | Revised median µs | Revised p90 µs |
| --- | ---: | ---: | ---: |
| Frictionless point | 10.9–11.1 | 10.8–10.9 | 10.9–11.0 |
| Frictionless face | 41.3–41.4 | 41.8–42.0 | 43.2–50.4 |
| Same face, cold | 40.8–41.1 | 40.6–41.1 | 44.7–48.4 |
| Direct warm face | 4.6 | 5.0–5.1 | 5.1–5.5 |
| Direct cold face | 4.4–4.5 | 4.1 | 4.1–4.4 |
| Compound, one group | 48.8–48.9 | 48.7–49.0 | 49.8–55.9 |
| Joined, two groups | 91.7–92.1 | 91.7–92.1 | 98.9–101.5 |
| Joined, cold | 94.4–94.5 | 93.8–93.9 | 99.6–105.6 |
| Two-interface stack | 126.1–126.5 | 126.9–127.0 | 131.6–137.2 |
| 24-box chain | 1,643–1,692 | 1,482–1,505 | 1,624–2,040 |
| 40-box chain | 2,739–2,879 | 2,451–2,511 | 2,715–2,997 |
| Spatial sphere control | 45.8–48.1 | 44.9–45.7 | 46.7–46.8 |
| Mixed circle/sphere control | 21.0–21.1 | 20.5–21.2 | 22.6–22.8 |
| Default material point | 10.9–11.5 | 11.4–12.5 | 11.5–12.7 |
| Default material face | 42.1 | 43.2–44.0 | 43.8–51.0 |
| Default direct warm face | 5.1 | 5.8–5.9 | 6.0–6.4 |
| Default sliding face, tangential speed 2 | 42.5–43.3 | 43.6–44.0 | 44.3–45.5 |
| Default 24-circle chain | 619–639 | 620–623 | 672–840 |

Direct warm faces pay for verifying and applying a combined solution.
Reusing the cache on all 256 frames masked the baseline square's
inelastic closing speed. Clearing it reproduced +2.4. The revised case
gave zero in both runs. With default materials the warm point and face
now leave at −2 instead of zero. Routing all nonzero restitution through
the exact solver cost about 1,800 µs for the default circle chain. The
compact path now accepts the saved target directly. The refined chain's
p90 still ranged above the baseline's 646–736 µs. Both launches of each
build agreed on terminal hashes. The frictionless point, joined groups,
stack, 3D and Mixed controls also matched across builds.

All final measured warm samples and cache-cleared samples allocated
zero calling-thread bytes. First use includes startup and capacity
growth. First face allocation went from 4,952 to 4,944 B. The 40-box
chain first step went from 125,288 to 132,848 B with context scratch
growth, taking 254–256 ms on the revised build including startup.
The 24-box first step used 68,592 B versus 68,784 B in forward order.
Revisit snapshot capacity if repeated growth or direct warm face cost
dominates a host workload.

#### Phase 6 validation

Windows x64, SDK 10.0.405 and .NET 10.0.16 with local dependencies.
Both netstandard2.1 and net10.0 built without warnings. The raw gate
reported 100% coverage in all three categories for both profiles.

| Profile | Focused | Full | Lines | Branches | Executable methods |
| --- | ---: | ---: | ---: | ---: | ---: |
| Release | 234 | 9,615 | 56,933 | 24,023 | 6,152 |
| ReleaseLean | 234 | 9,477 | 56,926 | 24,019 | 6,149 |

All 79 frames in 14 fixtures agreed across both local lanes and with
reviewed expectations. The captures identify the committed baseline
and dependency revisions. The local source archive covers the unstaged
runtime and tests. The same source snapshot and sibling revisions
also passed 234 focused tests per profile on Ubuntu x64 under WSL2 (SDK 10.0.203,
runtime 10.0.7). The four-lane comparator matched all 79 frames,
ordered observations and reviewed expectations across Windows and
Linux x64. DocFX passed with warnings as errors. The site
check verified 552 pages and 27 required files. The diff removes seven
net runtime lines and adds 646 net test lines. See the
[complexity register](../complexity-exceptions.md) for retained decisions.

<a id="phase-7"></a>

## Phase 7 — Joint enforcement and payloads

Planar distance impulses apply directional mobility twice. Spatial fixed
and hinge rows disappear at alignment. Keep structural velocity constraints
present independently of positional bias. Project the applied velocity
once. Verify the derivative of a rotating planar slider frame. Evaluate
stable spatial cache slots using planar semantic slots as the reference.
Reject incompatible limits on registration and load. Keep native motors
and document their per-row, per-iteration cap.
Decide whether to reject or project drives that conflict with structural
locks. Apply the policy consistently at registration, mutation, ragdoll
assembly and load.

**Accept** the diagonal distance impulse relation, all three locked fixed
axes and both hinge transverse axes under impact, with free hinge motion
preserved. Include co-rotating extended sliders, angle limits, disappearing
rows, changed motors, high mass ratios, wake, disabled joints and restored
chains. Test joint components independently and in ragdolls. Compare
constraint velocities and work alongside emitted row counts.

At target with nonzero relative velocity, compare damping gains ½, 1 and
2 at one, two and six iterations, both directly and through complete steps.
Verify the admitted range dissipates energy without injecting spin, including
at zero bias in 3D. A weld drive or transverse hinge drive must never undo
a locked row. For a spatial hinge with a 0.5 rad limit, register equivalent
quaternions q and −q at 0.25 rad twist. Require identical free motion and
zero limit impulse. Also exercise exactly antiparallel hinge axes.

**Measure and document** chain and ragdoll steps, first activation, variable
row sets and equal-live joint churn before changing traversal. Update
Dimensions, Collision Response, Host Integration and Migration with limit
compatibility and row semantics.

Suggested commit — `fix(constraints)!: enforce locked velocities and projected joint impulses`

<a id="phase-7-evidence"></a>

### Phase 7 evidence — 2026-12-20

**Reproduction.** The first 37 Release checks against `2874ea60` failed
28 times before runtime edits. Repeating the expanded regression set
against the saved baseline assembly gave 95 failures and eight passes
in 103 cases, including assertions on row identity and work. The direct
and full-step matrices cover gains ½, 1 and 2 with one, two and six
sweeps. They compare the post-integration pose with its target so the
drive has zero positional error at solve time.

- The diagonal planar distance case applied half the required free-axis
  velocity. A co-rotating extended rail generated a spurious unit velocity.
  Applying the free-axis projection once preserves the off-center torque.
  Evaluating the rotating rail at B's anchor also preserves co-rotation.
- Aligned fixed and hinge joints emitted only the three anchor rows.
  An impact left 2.436 rad/s of locked spin. Restoring angular rows alone
  still left 0.181 rad/s when the striker registered last. Pure islands
  now solve contacts first, retaining collider and joint tie breaks
  within each group. All three fixed and both transverse hinge impact
  directions stop within fixed-point tolerance. The hinge keeps free
  twist with the drive disabled. Mixed contacts still run separately.
- The sign of a quaternion could turn ¼ rad of valid hinge twist into a
  stop violation. The corrected twist uses the short arc. Exact opposing
  hinge axes use frame A's transverse basis. Cone stops retain their
  deterministic world-axis fallback at opposition and use the measured
  direction for narrow swings.
- A planar motor at gain 2 took +1 rad/s to −2 and then +4. Spatial
  motors could omit the row at the target. Both now solve for relative
  speed `strength × (target − current) / (1 + damping)` with a wide
  intermediate. An uncapped isolated drive stops in one sweep and
  stays stopped on warm restart. The impulse cap applies per driven
  row per iteration. Structural stops follow drives, allow inward
  recovery and hold both directions at zero width.
- Registration, ragdoll assembly, mutation and restore enforce the
  [payload table](../site/guides/DIMENSIONS.md#joint-limits-and-drives).
  Reject enabled drives on welded, fixed or locked slider rotations.
  Project a hinge target onto local X twist. Invalid recorded limits
  require migration. Ragdoll pose updates retain their documented
  per-joint application order.
- Warm slots are independent of row count. The solver clears vanished
  rows and clamps a warm impulse to the current stop side. Changed
  targets clear the cache and wake linked bodies. The checkpoint layout
  and hash section versions stay unchanged. Live warm impulses, metrics,
  trajectories and later hashes can change.

Independent review prompted tests for drive ordering, stop reversal,
cached braking, full-turn wrap and a 0.0002 rad swing against a
0.0001 rad cone. The [migration guide](../MIGRATION.md) covers the
breaking changes.

#### Joint workload measurements

Windows x64, .NET 10.0.16 Release, tiering off. The temporary driver
checked the loaded assembly against each build. Run baseline, candidate,
candidate, baseline, reversing case order for the second pair. Time
`Simulate` and `LateSimulate` together, recording thread allocations
around the step. Read metrics and hash final state outside timing.
Use six sweeps, no gravity, drag, environmental damping or sleep, speed
range 0–32 and unit-mass circles or spheres of radius ½. Suppress linked
collisions.

- At 60 Hz space 16 bodies two units apart on X with facing midpoint
  anchors. Compare Pin/BallSocket and Weld/Fixed chains. Use eight links
  for Pin/Hinge ragdolls, timing activation from kinematic separately.
  Apply a transverse ¼ impulse to the last body and repeat without the
  kick. Measure 96 moving or 384 resting steps after 40 warmups.
- At 4 Hz use two coincident bodies with origin anchors. Alternate 0 and
  1 rad against a ½ rad Pin/Hinge stop, or reset one spin to +1 before
  integration with a zero-target Pin/BallSocket motor, strength 1,
  damping ½ and cap 1. Measure 256 steps after 40 warmups.
- For churn use two bodies two units apart. Retire up to 8,192 joints
  before measuring with one live Distance/BallSocket joint or none.
  Keep historical ID traversal unchanged for
  [GRV-Benchmark-049](benchmark-signal-hardening-backlog.md#grv-benchmark-049).

Ranges below span the two process medians in µs per step. Other
workloads ran on the host, including separate test processes. Treat
these as directional measurements. The first busy run reached a
12.7 ms p90 on a moving fixed chain. In the repeat below the candidate
p90 ranged from 3.60 to 7.66 ms for that case. Repeat on a quiet host
before setting a timing budget or claiming a moving-chain speedup.

| Workload | Baseline 2D | Candidate 2D | Baseline 3D | Candidate 3D |
| --- | ---: | ---: | ---: | ---: |
| Moving Pin / BallSocket | 473–499 | 452–505 | 1,902–1,998 | 1,844–1,941 |
| Moving Weld / Fixed | 498–531 | 474–489 | 2,148–2,155 | 2,165–2,551 |
| Moving ragdoll | 218–224 | 217–230 | 970–1,023 | 975–1,002 |
| Resting Pin / BallSocket | 159–166 | 138–139 | 350–364 | 272–277 |
| Resting Weld / Fixed | 172–182 | 142–146 | 375–379 | 292–310 |
| Resting ragdoll | 72–73 | 65–67 | 191–194 | 165–168 |
| Alternating limit | 13.9–14.2 | 12.5 | 42.5–43.2 | 40.2–40.3 |
| Motor | 15.2–16.9 | 13.8–14.3 | 53.3–54.5 | 43.1–46.2 |
| One live, no retired IDs | 10.3–10.7 | 9.6–9.9 | 28.2–30.2 | 23.0–24.3 |
| One live, 1,024 retired | 13.6–13.9 | 12.7–13.6 | 32.4–32.5 | 27.5–28.1 |
| One live, 8,192 retired | 35.6–35.8 | 35.6–36.4 | 55.4–56.8 | 52.0–53.1 |
| None live, zero or 8,192 retired | 2.7–2.9 | 2.6–2.8 | 9.9–10.6 | 9.6–10.7 |

The moving Fixed result varied with load. An earlier paired run
before the exact-zero optimization gave 2.01–2.34 ms against
2.14–2.29 ms. A final run of only the moving Fixed case over 384
measured steps per process narrowed the medians to 2.078–2.084 ms
against 2.076–2.102 ms. The candidate p90 was 2.69–2.72 ms against
2.75–2.81 ms. The longer control did not reproduce a slowdown.
The corrected solver enforces the extra axes on every sweep.
Recheck moving Fixed chains alongside resting controls at
Phase 14, retaining locked-axis impact assertions and measuring
per-row work separately from island traversal.

First ragdoll activation allocated zero bytes on both builds. The
candidate took 1.63–2.00 ms in 2D and 1.66–2.55 ms in 3D, against
2.00–4.07 and 2.15–2.55 ms respectively. The first moving ragdoll
step allocated 8,752 B in 2D and 7,808 B in 3D on both builds. Process
order and startup affected latency. The candidate ranged from 112–122 µs
in 2D and 0.53–15.08 ms in 3D.

The resting control initially exposed extra cost in the corrected
spatial locks. Across two 480-step blocks the resting Fixed chain took
384–394 µs against 350–377 µs on the baseline. Both solvers now measure
the velocity residual **after** clamping and applying warm impulses.
Only an exact zero skips the effective-mass calculation. The row still
counts and its applied impulse remains in the correct slot. Across the
20 moving, limit, motor and churn cases the optimization preserved the
candidate's final hashes, reported velocities and row counts.

The unchanged 3D BallSocket chain produced the only nonzero warm
allocation peak, 1,296 B on both builds. Warm medians were zero in all
cases. The 16-body Fixed chain now emits 90 rows throughout, up from
45–60 in motion. The seven hinges emit 35, up from 21–28. Switching a
hinge stop changes five rows to six. The planar Pin still alternates
between two and three. Repeated final hashes agreed within each build.
Between builds, only the driven joints and the moving spatial hinge
and fixed assemblies changed hashes.

#### Phase 7 validation

Both targets built in Release and ReleaseLean with the local stack.
Source identities are Gravitas `2874ea60` plus the unstaged changes,
FixedMathSharp `5bd231eb`, SwiftCollections `bf4613b9`, Chronicler
`c3158ce9` and GridForge `9c7c8035`. The runtime and test inputs in
the Linux copy matched the Windows working tree byte for byte. Local
capture provenance names the base commit. A separate source archive
records the uncommitted changes.

On Windows x64 (SDK 10.0.405, runtime 10.0.16) and Ubuntu x64 under
WSL2 (SDK 10.0.203, runtime 10.0.7), the constraint, joint, ragdoll and
shared replay filter passed 499 Release and 478 ReleaseLean cases
per OS. All four captures agreed on 79 frames across 14 fixtures,
including warm-chain impulses, ordered observations and reviewed
expectations. No fixture changes. The [hosted comparison](#native-verification)
confirmed all eight native lanes, including both ARM64 profiles on each OS.

Windows full suites passed the repository's raw 100% line, branch and
executable-method coverage gate with fresh reports in both profiles.

| Profile | Full suite | Lines | Branches | Methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,722 | 56,894 | 24,052 | 6,154 |
| ReleaseLean | 9,584 | 56,887 | 24,048 | 6,151 |

DocFX built with warnings as errors. The assembled site check covered
553 rendered pages and 27 required files. The diff removes 11 net
runtime lines and adds 999 net test lines. The shared drive calculation
replaces separate feedback paths. See the
[complexity register](../complexity-exceptions.md) for retained decisions.

<a id="phase-8"></a>

## Phase 8 — Grounding and constrained motion

At baseline automatic probes applied fewer physical exclusions than explicit support.
Use complete physical pair eligibility in both body owners, preserving
manual host grounding, planar gravity-derived up and spatial feet-origin
placement. Respect frozen axes at every displacement publication. Retire
the ineffective StepOffset calculation and specify legacy field handling.
Evaluate per-part eligibility separately from the documented automatic
per-owner reduction. Keep raw diagnostic observations available.

**Accept** agreement on matrix, ignore-mask, hierarchy, linked-body,
trigger and carrier exclusions, including changes while sleeping. Verify
ray and swept probes, frozen Y, slope boundaries, manual transitions,
translated descents and independent probe and snap results. Test stale
support after removal, layer changes and restore.
Repeat Phase 4's support ties after eligibility changes and ID recycling.
Compare logical winner, normal and subsequent motion in both dimensions.

**Measure and document** sleeping support, first invalidation, dense raw
hits and ordinary falling frames. Explain policy changes and any replacement
for StepOffset in Dimensions, Query Services, Diagnostics and Migration.

Suggested commit — `fix(grounding)!: honor physical filters and frozen displacement`

<a id="phase-8-evidence"></a>

### Phase 8 evidence — 2026-12-20

#### Baseline and decision

Before runtime edits, the Release tests ran against the committed
`6cf88498` library. After correcting trigger setup, 24 of 76 cases
failed. The baseline also passed the 14 existing replay fixtures.

- [188](issue-tracker.md#grv-issue-188) — A radius-⅛ sphere with its
  foot at Y = ¼ found the floor at zero. Ray and swept-sphere probes
  snapped the body even with PositionY locked. The height write now
  honors the lock, including manual support. Witnesses, normals, free
  translation and rotation about an offset COM keep their own semantics.
- [191](issue-tracker.md#grv-issue-191) — The discarded endpoint
  arithmetic observed in the audit had already disappeared by this
  baseline. With translations (0,0,0) and (6,6,0), values zero and one
  produced the same descent from relative X = −½ to +½ and the same
  final Y = −¼, but changed replay hashes. Remove the inert field.
  Legacy JSON and MemoryPack keys are ignored and omitted on save.
  The keyed body schema remains v1. `body.3d` advances to v11.
- [196](issue-tracker.md#grv-issue-196) — Both automatic paths admitted
  physically excluded surfaces. Body owners now use the same native
  physical pair predicate as collision processing, source first, plus
  the ground layer mask, carrier, trigger and normal rules. Planar
  contact candidates and callback completion share this check.
  An existing coordinate-limit test had disabled its own support in
  the matrix. Its collider is now offset above the surface so the
  witness remains unrepresentable without a discrete overlap.

Keep automatic compound reduction at one geometric witness per owner.
Changing this would alter nearest-hit semantics and diagnostic counts.
Explicit planar support still filters each part before ranking.
The raw query may report a rejected witness. The subsequent ground
event reports the accepted result. Probe reach does not implement
stair climbing. See [Dimensions](../site/guides/DIMENSIONS.md#3d-bodies-and-colliders)
and [Migration](../MIGRATION.md#remove-stepoffset-and-check-grounding-filters).

#### Sleeping, order and continuation

The first fix rejected an invalid incumbent but missed six cases where
a formerly excluded, earlier support became eligible. A loaded body
repeated the search and a sleeper kept the old winner. Retained probe
witnesses now compare the effective source matrix row and ground mask,
plus a per-dimension version for filter edits, carrier admission and
last linked suppression release. A live matrix can be edited in place.
Comparing at most 32 bits avoids allocating a matrix copy. The version
is conservative. An unrelated edit can cost one new search on each
grounded probe in that dimension. A planar contact witness still uses
its own eligibility when the fallback probe is disabled.

Independent review reproduced further differences at unequal airborne
and grounded reaches. A sleeper rechecks at grounded reach. An awake
spatial body with a pending landing can rebuild the original airborne
probe before its first snap. A planar miss can let gravity act and
then reacquire the surface on its late airborne probe. Tests compare
wake, events, velocity and position across populate. The
[199](issue-tracker.md#grv-issue-199) follow-up checks winner, normal,
motion and replay after filter changes and reversed slot reuse in both
dimensions. Control cases include joint removal, carrier promotion and
unrelated edits during contact-only sleep.

A further awake check compared initialization over an existing floor
with an explicit probe after floor registration. Before the fix the
loaded body could land at the correct height with a different probe
clock, or miss the initial landing entirely. Preserve the probe frame
when reconstructing retained support. The optional `PendingAirborneSnap`
key and hash bit retain the pending airborne reach independently of
`WasGrounded`. Missing keys default to false. The full suite also
caught trigger changes affecting queued contact dependencies. Trigger
edits now invalidate probe selection separately from contact geometry.

<a id="phase-8-costs"></a>

#### Grounding costs

Windows x64 Release, .NET 10.0.16, tiering disabled. Run the disposable
host as `dotnet Gravitas.Benchmarks.dll normal 2`, then reverse the
case order with `reverse 2`. Compare baseline, candidate, candidate,
baseline in fresh processes. Verify the loaded library before sampling.
Time Simulate plus LateSimulate with Stopwatch and current-thread
allocated bytes. Exclude setup, state reads and the final replay hash.
Use 40 warm steps, then 2,048 samples per case, 384 for 64 hits and
256 for falling. The ranges below span two process medians in µs/step.
They cannot establish small speed differences.

Use a grid from (−8,−4,−8) to (100,4,100), 60 Hz, layer zero enabled,
zero gravity, air density, minimum speed and damping. Use a unit-mass
radius-½ circle at planar (0,1) or radius-½ sphere with origin zero
and local offset +Y. Place one or 64 bodyless matching shapes half a
unit below zero. Use reach 2 and a radius-¼ sweep unless marked ray.
Check raw hits and put the supported body to sleep. For invalidation
restore eligibility and sleep before every measured first step, then
disable the matrix cell or clear the ground mask. Force hit reduction
by alternating grounded reach 3 and 2. For falling use 240 Hz, initial
height 3, unit downward gravity, no floor and no sleep.

| Workload | Planar baseline → candidate | Spatial baseline → candidate |
| --- | ---: | ---: |
| Unchanged sleep | 1.7–1.8 → 1.8 | 4.8–5.1 → 4.8–5.1 |
| Matrix disabled | 2.0 → 12.3 | 5.7–6.2 → 25.0–25.1 |
| Ground mask cleared | 5.1 → 5.0–5.1 | 15.4–15.9 → 15.7–16.1 |
| One sweep hit | 7.6–7.7 → 7.7–7.8 | 22.0–22.4 → 22.0–22.1 |
| 64 sweep hits | 264.7–265.6 → 266.0–266.9 | 613.4–618.8 → 605.4–616.9 |
| One ray hit | 7.2 → 7.3 | 24.8–25.1 → 24.9–25.6 |
| 64 ray hits | 254.4–255.4 → 255.5–256.9 | 598.3–615.6 → 595.7–609.6 |
| Falling | 4.9–5.1 → 4.9–5.4 | 14.3–15.3 → 14.4–14.5 |

The baseline matrix case incorrectly stayed grounded and asleep on
2,088/2,088 checks per dimension. The candidate woke and lost support
on every check. Clearing the ground mask already did this in both
builds. The matrix case still traverses raw geometry. The mask can
exclude it earlier. Within each build final hashes repeated across
case orders. Warm peak allocation was zero except for the same
[spatial falling spike](benchmark-signal-hardening-backlog.md#grv-benchmark-054)
in both builds.

Move the first invalidated step into setup and time the following
step over 4,096 samples. With the matrix disabled the candidate took
7.1–7.4 µs planar and 7.1–7.4 µs spatial. Clearing the mask took
3.3–3.4 and 7.5–7.9 µs respectively. All four measured zero warm
bytes. For 64-hit sweeps candidate p90 was 270.6–272.2 µs planar and
624.8–639.3 µs spatial. Ray p90 was 260.3–263.1 and 623.3–638.6 µs.
First-use samples include JIT and capacity costs. The first loss of
support allocated 112 bytes per dimension on the mask path in both
builds and on the newly waking matrix path. Initial planar sweeps
allocated 280 bytes in each build. Falling first steps allocated
1,872–1,960 bytes planar and 9,352–9,464 bytes spatial in each build.

#### Phase 8 validation

Windows built both targets in both profiles with FixedMathSharp
`5bd231eb`, SwiftCollections `bf4613b9`, Chronicler `c3158ce9` and
GridForge `9c7c8035`. Local captures identify `6cf88498` plus the
working-tree changes, archived separately. The runtime grew by 46 net
lines and tests by 848. See the [complexity register](../complexity-exceptions.md).

The grounding, support, body serialization, queued response and shared
replay tests passed on Windows x64 (SDK 10.0.405, runtime 10.0.16) and
Ubuntu x64 under WSL2 (SDK 10.0.203, runtime 10.0.7). Each OS passed
1,268 Release and 1,224 ReleaseLean cases. The final independent
review found no blocking issues.

The archive, Linux inputs and Windows runtime and tests matched byte
for byte. The repository comparator passed all four local x64 lanes,
14 fixtures and 79 frames. Against the committed baseline only 70
authoritative and 31 solver-cache hashes changed, all for frames with
spatial bodies. The `body.3d` field sequence changed. All non-hash
observations matched and the pure planar fixture remained unchanged.
The [hosted comparison](#native-verification) also passed on all eight
native lanes, closing 188, 191 and 196.

Both full Windows suites passed with no skips. Fresh raw coverage
passed the 100% line, branch and executable-method gates.

| Profile | Tests | Lines | Branches | Methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,801 | 56,921 | 24,064 | 6,164 |
| ReleaseLean | 9,662 | 56,914 | 24,060 | 6,161 |

DocFX passed with warnings as errors. The assembled site check covered
553 rendered pages and 27 required files.

<a id="phase-9"></a>

## Phase 9 — Mixed friction and constrained response

At `6f8e5180`, exactly vertical normals suppressed planar friction reaction.
Change the dynamic slab contract deliberately. Retain infinite constrained
mass along world Y while exchanging allowed X/Z tangent impulse and yaw.
Preserve externally driven kinematic surfaces and immovable static bodies.
Coordinate Mixed response, wake connectivity and CCD without synthetic
planar degrees of freedom. Retain finite host-Y embedding and overrides.

**Accept** horizontal momentum balance for a closed free pair and bounded
friction work for vertical, nearly vertical and rim contacts. Compare
equal and unequal masses, frozen axes, off-center spin, sleeping partners,
multipoint groups, compact and exact arithmetic, and fast motion. Replace
the existing unilateral dynamic expectations only after recording their
baseline and explaining the intended delta. Recheck Both isolation.

**Measure and document** sliding platforms, repeated stacks, exact fallbacks
and wake bursts. Update Collision Response, Dimensions, Diagnostics and
Migration with the new dynamic and driven-platform distinction.

Suggested commit — `fix(mixed)!: exchange permitted tangent impulses on dynamic slabs`

<a id="phase-9-evidence"></a>

### Phase 9 evidence — 2026-12-20

On clean `develop` at `6f8e5180`, 2,191 focused tests passed,
including all 14 shared replay fixtures. Before runtime edits, 14 of
174 selected cases failed against the same Release assembly. Six single
and repeated rows lost the slab reaction across three mass ratios. One
sliding case lost horizontal momentum and one exact fallback dropped
the driven velocity. Three wake cases left a loaded slab asleep. Three
fast impacts missed the reaction or, for the smooth planar sweep,
the vertical stop. We replaced the unilateral expectations after this run.

#### Response and review

The slab accepts X/Z and yaw according to its locks. World Y remains
constrained. Static bodies stay fixed and kinematic bodies supply point
velocity. Normal and tangent rows retain the original impact arms through
position correction. Diagonal cap slip uses the existing two-axis disk.
A mobile cap uses the same linear deadzone in compact and exact response.
Mixed diagnostics still report normal impulse only.

Riders iterate together when friction can couple them. Only actual
planar motion from friction joins sleep across a vertical contact.
A wake can reach a sleeping side contact outside the current awake
voxels. The service reuses the context sleep graph to find those
retained links. Unrelated sleepers and trigger pairs remain undisturbed.

Certified cap and rim sweeps keep both anchors and the world normal
from either source. The solver checks both velocity changes before
publishing them. Horizontal primitive sweeps retain their normal-only
response. Tests cover half-step travel, smooth and rough impacts,
driven rims, overflow, near-vertical normals, work and momentum bounds.
Independent review prompted checks for locked diagonal slip, yaw,
rolling contacts, tiny velocities and remote sleepers. The final
review found no blockers. See the [migration notes](../MIGRATION.md)
and [complexity register](../complexity-exceptions.md).

#### Mixed frame measurements

Disposable Windows x64 Release probes used 60 Hz, the default solver
iterations, manual grounding, zero gravity, damping, air density and
minimum speed. Each reset put a unit-mass sphere of radius ½ at
`(0, 1, 0)` with locked rotation and velocity `(2, −3, 0)` over a
stationary unit-mass 2×2 slab of half-thickness ½. Restitution was zero
and both friction coefficients were 1 unless specified. The stack added
three spheres at pitch 1 or 15/16 and checked all three native contacts.
Bursts used 16 pairs spaced four units apart.

With tiering off, the four processes ran baseline, candidate, candidate,
baseline, reversing case order halfway. Timing covered only `Simulate`
and `LateSimulate` after 32 warmups. Each run sampled 512 frames per
case or 80 per burst. The table shows ranges across the two runs of
each build in µs per frame.

| Workload | Baseline median | Candidate median | Baseline p90 | Candidate p90 |
| --- | ---: | ---: | ---: | ---: |
| Dynamic slide | 176.9–177.3 | 177.0–177.4 | 188.4–198.6 | 190.4–198.3 |
| Slip, μ = ¼ | 176.8–177.2 | 176.2–177.0 | 187.2–197.1 | 190.4–196.0 |
| Exact fallback, μ = Fixed64.MaxValue | 209.5–211.2 | 215.8–219.4 | 228.1–230.1 | 238.7–254.7 |
| Stack | 263.7–265.0 | 263.6–276.0 | 279.6–280.2 | 285.8–345.6 |
| Compressed stack | 281.6–282.0 | 280.0–281.3 | 302.0–308.6 | 293.4–309.7 |
| Sleeping slabs | 2,611–2,968 | 2,660–2,691 | 2,771–4,860 | 2,944–3,020 |
| Awake slabs | 2,658–3,042 | 2,617–2,626 | 2,891–3,756 | 2,853–2,932 |
| Following wake frame | 2,449–2,557 | 2,783–2,872 | 2,616–2,988 | 3,053–3,137 |
| Following awake frame | 2,479–2,520 | 2,727–2,770 | 2,655–2,697 | 2,951–3,081 |
| Following wake, matched motion | 2,742–2,775 | 2,737–2,819 | 2,992–3,064 | 3,042–3,401 |

Slide and exact X speeds changed from 0/0 to 1/1 and slip from
1¼/0 to 1¼/¾. The exact fallback now solves a second participant
and took 6–8 µs longer by median. Static, driven (+1 X),
frictionless and Both controls retained hashes.

One stack run had a long tail. An earlier candidate measured 258 µs
against 264–269 µs. Repeating with 2,048 frames per case after the
test suites finished gave stack medians of 263.3–263.7 µs before and
262.8–265.3 µs after. Stack p90 was 284.2–284.7 and 287.5–288.3 µs.
The extreme friction case still cost more at 214.7–216.2 µs versus
210.0–210.6 µs. Ordinary sliding stayed within 176.0–177.2 µs.

All 1,280 sleeping slabs per burst series now woke and moved. The
following frame therefore does more work. Giving both builds the same
post-impact pose and speeds produced matching hashes and overlapping
median ranges. A separate 128-sample check with one wake and 128 or
512 disconnected sleeping pairs retained every pair and kept the
disconnected bodies asleep. At 512, median time was 14.26–14.44 ms
before and 14.11–14.54 ms after.

Peak warm calling-thread allocation was zero throughout. First wake
used 266,672 bytes before and 349,616 after, comparable to the
349,672–350,024 bytes for initially awake slabs. First following
frames used 0 and 56 bytes respectively, or 56 in both builds with
matched motion.

#### Phase 9 validation

Windows x64 built netstandard2.1 and net10.0 in both profiles using
the local source stack with FixedMathSharp `5bd231eb`, SwiftCollections
`bf4613b9`, Chronicler `c3158ce9` and GridForge `9c7c8035`. The
runtime grew by 98 net lines and tests by 629. Captures identify
`6f8e5180` plus the separately archived working changes.

Windows x64 (SDK 10.0.405, runtime 10.0.16) and Ubuntu x64 under WSL2
(SDK 10.0.203, runtime 10.0.7) each passed 2,242 focused Release and
2,235 ReleaseLean cases. The archived source, Linux inputs and Windows
sources matched byte for byte. All four x64 captures agreed across
14 fixtures and 79 frames. Every recorded field also matched the
baseline. The focused cases exercise changed trajectories outside
that inventory. The [hosted comparison](#native-verification) passed on all eight native lanes.

Both full Windows suites passed without skips. Raw line, branch and
executable-method coverage passed the 100% gates.

| Profile | Tests | Lines | Branches | Methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,852 | 56,952 | 24,148 | 6,165 |
| ReleaseLean | 9,713 | 56,945 | 24,144 | 6,162 |

DocFX passed with warnings as errors. The assembled site check covered
553 rendered pages and 27 required files.

<a id="phase-10"></a>

## Phase 10 — Geometry and continuous collision verification

Existing geometry hardening provides the starting controls. Compare
direct classification, manifold generation, response and clipped travel
through the native and Mixed owners. Keep exact authored mesh charts,
surface versus volume behavior, part IDs, genuine boundaries, finite slabs
and deterministic feature ties. Investigate repeated mobility projection
in position correction against the documented fractional correction model.

**Accept** circle and sphere versus zero-core capsules, box versus equivalent
polygon, primitive versus single-part compound, reversed ordering,
containment, disconnected surfaces, winding reversal, joins, scale, far
coordinates and tiny features. For reported exits move the complete shape
to touching and just beyond. For bounded solver correction measure residual
overlap, energy and convergence. Compare ray, sweep, collision and CCD
witnesses where their contracts coincide. Exercise fast moving targets,
rotation, proxy limits, interrupted handoffs and all runtime modes.
Verify that a planar CCD receiver ending inside a trigger gets the same
enter as the exact stationary control and the corresponding spatial relay.

**Measure and document** sparse and dense candidates, mesh traversal,
curved pairs and CCD caps against benchmark signals 014 and 024. Record
new defects separately. Update Collision Pipeline, Collider Shape Reference
and Query Services with verified boundaries.

Suggested commit — `fix(collision)!: refresh planar CCD endpoints and bound constrained position correction`

<a id="phase-10-evidence"></a>

### Phase 10 evidence — 2026-12-20

On clean `develop` at `4bda373c`, 1,700 existing CCD, correction and
replay tests passed. Before runtime edits the same Release assembly
failed 10 of 32 selected cases. The [relay](issue-tracker.md#grv-issue-201)
missed three trigger enters, a solid contact and a local ray hit.
Six [oblique contacts](issue-tracker.md#grv-issue-203) lost part of
their normal repair. The 12 new equivalent-shape cases already passed.

Running the final relay and correction tests against the saved
baseline assembly reproduced 17 failures in 30 cases. The additional
failures cover stopped and budget-clipped handoffs, three grazing
directions and both registration orders at extreme inverse mass.
The candidate passed those 30 tests and the replay selection. The
reversed control changes registration order because the pair sorts
by ID. The [terminal handoff tests](../../tests/Gravitas.Tests/Runtime/ContinuousCollisionTriggerTests.cs)
initially used a body without translational mobility. Giving it unit
mass let the test reach the intended grid check. An intermediate build
also exposed a live inverse-mass caller in
[3D friction](../../src/Gravitas/CollisionHandling/Response/3D/CollisionResponse.Friction.cs).
The spatial helper remains. The final independent review found no blockers.

#### Boundaries verified

- The 2D collider remembers when shape publication leaves grid
  membership pending. This includes direct impact poses and later
  shape-only updates. The normal full refresh consumes the change
  before pair discovery. This avoids indexing intermediate poses or
  tracing unchanged colliders outside the grid on every step.
  The exact stationary controls and the spatial relays stayed green.
  The planar relay now reports enter, continued stay and exit in
  TwoD, Both and Mixed. There is no swept trigger guarantee.
- The existing [position correction owner](../../src/Gravitas/CollisionHandling/Response/CollisionPositionCorrection.cs)
  shares the bounded mass calculation. On a 3:4:5 contact the equal
  masses recovered 0.99 planar and 0.792 spatial or Mixed along the
  original normal. Eight steps checked residual depth, free-axis
  center of mass, locked axes and zero linear and angular velocities.
  With only a grazing direction available, satisfying the requested
  fraction could require unbounded travel. The [shared limit](../site/guides/COLLISION_RESPONSE.md#position-correction-limits)
  preserves mass ratios while bounding displacement. Unconstrained
  contacts retain their previous rounding order.
- A radius-⅛ disk or ball at X = ¾ exits a solid face at X = 1 by
  moving ⅜. The complete shape touches there and separates one raw
  unit farther out. Direct contacts, manifolds, reversed planar
  ordering, incoming sweeps and the target ray agree where applicable.
  A zero-core capsule and a single compound part preserve geometry.
  The compound keeps its part identity. The same side witness holds
  for the box, equivalent polygon, cuboid and finite slab controls.
- Existing tests cover scaled and reversed hulls, far-coordinate
  joins, one-raw boundary withdrawal and disconnected supports in
  `ConvexMeshSphereContactTests`, `JoinedStaticSurfaceMeshTests` and
  `JoinedStaticSolidMixedTests`. Native and Mixed CCD tests retain
  moving-target segments, rotational limits, proxy rejection and
  interrupted continuations. Mesh charts, surface versus volume
  policy and trajectory arbitration are unchanged.

<a id="phase-10-measurements"></a>

#### Phase 10 measurements

Disposable Windows x64 Release probes invoked the existing benchmark
methods with tiering off. Processes ran baseline, candidate, candidate,
baseline, reversing workload groups halfway. Each row had 12 warmups.
Times include the operation's own reset. The planar frame used 32
pairs and 64 samples with both phases, a ray and overlap, checking
the analytic result after each frame. Sparse and dense rows reset
64 movers and called `LateSimulate` 48 times. For the iteration
limits, each of 12 samples ran 16 frames with four independent
three-body chains. The mesh rows used 12 samples of 64 pairs. The
sphere sweep used 48 samples at subdivision 16.

The oblique rows reset the equal-mass cases from issue 203 and
ran both phases 256 times. Values below are ranges across the two
processes per build, in ms per frame, sweep or 64-pair batch. Peak
warm calling-thread allocation was zero. First dense 2D calls used
87,008 bytes in forward order. The first Mixed oblique reset and
step used about 3.19 MB in both builds.

| Workload | Baseline median | Candidate median | Baseline p90 | Candidate p90 |
| --- | ---: | ---: | ---: | ---: |
| Planar uniform | 0.744–0.795 | 0.785–0.843 | 0.796–1.015 | 0.806–1.123 |
| Planar clustered | 0.737–0.792 | 0.794–0.840 | 0.837–1.192 | 0.926–1.253 |
| Sparse 2D | 1.008–1.174 | 1.093–1.172 | 1.060–1.843 | 1.802–2.016 |
| Dense 2D | 1.087–1.294 | 1.329–1.364 | 1.229–2.899 | 2.134–2.627 |
| Sparse 3D | 3.061–4.369 | 3.427–3.664 | 3.723–7.088 | 4.810–5.095 |
| Dense 3D | 3.243–3.843 | 3.641–3.734 | 3.781–5.524 | 5.443–5.742 |
| 2D chain, cap 1 | 0.201–0.211 | 0.209–0.213 | 0.208–0.259 | 0.236–0.240 |
| 2D chain, cap 4 | 0.321–0.333 | 0.363–0.435 | 0.338–0.421 | 0.429–0.486 |
| 3D chain, cap 1 | 0.482–0.565 | 0.526–0.575 | 0.508–0.614 | 0.549–0.667 |
| 3D chain, cap 4 | 0.773–0.954 | 0.862–0.869 | 0.806–1.011 | 0.921–1.012 |
| Mixed chain, cap 1 | 3.132–4.055 | 3.586–3.656 | 3.179–4.381 | 3.675–3.765 |
| Mixed chain, cap 4 | 3.485–4.108 | 3.778–3.948 | 3.776–4.833 | 3.960–4.180 |
| Dense mesh pairs | 266.481–280.215 | 273.444–292.567 | 285.469–306.654 | 284.657–299.681 |
| Contact-heavy mesh pairs | 382.348–399.568 | 356.310–416.413 | 387.072–426.587 | 357.833–423.787 |
| Sphere sweep | 0.308–0.326 | 0.312–0.330 | 0.315–0.505 | 0.324–0.390 |
| Oblique 2D | 0.070–0.071 | 0.070–0.072 | 0.072–0.096 | 0.071–0.095 |
| Oblique 3D | 0.519–0.538 | 0.496–0.498 | 0.698–0.848 | 0.526–0.550 |
| Oblique Mixed | 2.838–3.021 | 2.245–2.304 | 4.422–4.536 | 2.682–2.854 |

**Account for stale cells.** A longer reverse-order repeat confirmed
that the old build could finish earlier. For example, with 256 dense
planar samples the baseline medians were 1.075–1.159 ms and the
candidate medians were 1.228–1.308 ms. End positions alone missed
the difference in completed work.

A disposable control called the native partition refresh on each
body at the end of each timed operation. It changed 32 of 64 baseline
memberships on each uniform and dense frame and an average of five
of twelve at cap four. It changed none on the candidate or the sparse
control. With that work included, median times in µs were as follows.

| Operation | Samples | Baseline with refresh | Candidate with refresh |
| --- | ---: | ---: | ---: |
| Uniform | 384 | 779–812 | 793–848 |
| Dense 2D | 256 | 1,292–1,317 | 1,252–1,291 |
| Sparse 2D | 256 | 1,011–1,014 | 1,001–1,024 |
| 2D chain, cap 4 | 512 | 367–368 | 368–369 |

This check isolates end-of-step grid work. Repair after the step cannot
restore a missed callback. The runtime refreshes before discovery.
Hosts relying on the old cost should remeasure dense handoffs. The
timings do not establish zero overhead.

**Benchmark signals.** The dense and contact-heavy rows each returned
64 hits. The sweep visited 512 triangle candidates and returned one
hit. These runs compare two exact implementations and leave the older
scalar comparison in [014](benchmark-signal-hardening-backlog.md#grv-benchmark-014--exact-triangle-pair-contacts-regress-dense-concave-mesh-throughput)
open. One `verify-curved-workload` run per build preserved all 16
traces, contact counts and candidate counts. Across 128 measured
frames per case the oblique cone had the highest mean physics step
at 2.212 ms before and 2.017 ms after, with p95 of 4.388 and 3.851 ms.
There were no warm physics allocations. These synthetic contacts
leave real scene frequency in [024](benchmark-signal-hardening-backlog.md#grv-benchmark-024--curved-contact-workload-frequency-and-step-cost)
open.

#### Phase 10 validation

Both profiles built netstandard2.1 and net10.0 on Windows using
FixedMathSharp `5bd231eb`, SwiftCollections `bf4613b9`, Chronicler
`c3158ce9` and GridForge `9c7c8035` from local sources. The runtime
grew by 31 net lines across eight existing files. Tests grew by 553
lines in four new files. No public API, dependency or save format
changed. See the [complexity register](../complexity-exceptions.md)
and [migration notes](../MIGRATION.md).

Each of Windows x64 (SDK 10.0.405, runtime 10.0.16) and Ubuntu x64
under WSL2 (SDK 10.0.203, runtime 10.0.7) passed 3,346 focused Release
and 3,340 ReleaseLean cases. The archived changes against `4bda373c`,
Linux inputs and Windows sources matched byte for byte. All four
x64 captures agreed across 14 fixtures and 79 frames. Compared with
the committed captures, only the solver-cache hash of frame 1 in
`both-ccd-relays-v1` changed. Correct grid publication advances planar
broad-phase state. The authoritative hash and all recorded observations
matched. The [hosted comparison](#native-verification) passed on all
eight native lanes for `27544091`, closing issues 201 and 203.

The full Windows suites passed without skips. Raw line, branch and
executable-method coverage passed the 100% gates.

| Profile | Tests | Lines | Branches | Methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,894 | 56,963 | 24,174 | 6,167 |
| ReleaseLean | 9,755 | 56,956 | 24,170 | 6,164 |

DocFX passed with warnings as errors. The assembled site check covered
553 rendered pages and 27 required files.

<a id="phase-11"></a>

## Phase 11 — Spatial physical support queries

Planar QuerySupport ranks eligible leaves before reduction. Spatial hosts
previously had to post-filter a generic sweep. Add opt-in synchronous and bounded
Query3D.QuerySupport. Share eligibility, preferred versus fallback ranking
and completion semantics with the existing planar consumer. Retain native
sphere, mesh and compound geometry, exact anchors and deterministic ties.
Expose sample frame, lifetime, supplier material and charged work. Preserve
the general geometry query contracts.

**Accept** farther walkable support over a nearer steep leaf, including
one compound, equal-distance ties, initial contact, inclusive thresholds,
tiny travel, invalid sources and recycled targets. Compare bounded and
unbounded results. Exhaust each budget and scratch resource and verify
incomplete work cannot produce usable support. Distinguish stale views,
unrepresentable results and completed misses. Specify mode admission.
Repeat the Phase 4 churn case with both support services. Check canonical
physical choices against automatic grounding where policies coincide and
verify any documented differences from general hit ordering.

**Measure and document** single floor, steep fallback, dense hits and mesh
controls, including failed queries and output equivalence. Use signals 040
and 041 as controls. Provide compilable examples in Query Services and
Query Reference and explain automatic versus explicit support.

Suggested commit — `feat(queries): add bounded and synchronous spatial physical support`

<a id="phase-11-evidence"></a>

### Phase 11 evidence — 2026-12-20

**Baseline.** On clean `27544091`, 1,335 focused Release cases passed.
Before runtime edits, two controller assertions failed against the same
compiled library. A sphere returned a normal with up component 0.6. A
host requiring 0.75 discarded it and missed the floor beyond. All-hit
output exposed the floor for separate colliders but retained just the
nearer part for a single compound. A one-raw probe also fell below the
generic sweep cutoff. These are limits of post-filtering a geometry
query. Keep its contract and the resolution of issue 199 intact.

**Host choice.** [Query Services](../site/guides/QUERY_SERVICES.md#physical-3d-support)
and [Query Reference](../site/guides/QUERY_REFERENCE.md#bounded-3d-support)
show the two opt-in calls. The synchronous probe can refresh the native
3D index in every mode. Bounded support shares pure 3D sphere traversal,
prepayment and final view certification. Both reuse the same spatial
leaf selector. Only a complete result can publish a hit. Tests cover
each limit, scratch reuse, stale certification, invalid views and
sources, overflow, misses and recycled targets.

Physical support shares target mobility, normal preference and live
order with planar probes. The Phase 4 registration churn tests exercise
both services against automatic grounding. General queries retain their
ID ties. Per-part admission and fallback remain explicit host choices.
The selected owner carries the supplying part ID, material, target
anchor, frame and lifetime. No change to automatic grounding, saved
state, replay schema, dependencies or Trailblazer. Phase 12 owns adoption.

**Review findings.** The first review identified false slopes on a
triangulated wall, tolerance snapping near a 257-raw curved probe, rounded
diagonal travel, accumulated mesh counters and unnecessary candidate
storage. Tests separate covered seams and fan centers from actual rims
and corners. Dynamic memberships and trigger IDs no longer consume
support scratch slots. Follow-up reproducers exposed lost initial cap
contact, alternating rounded diagonal samples and a 4 versus 5 raw
entry after a half-turn. Contact admission now precedes constructing the
witness. Exact cardinal cylinder axes use the full-height interval kernel.
Cones and tilted cylinders search discrete distances in an enlarged
rigid frame, preserving short-chord interpolation before rounding.

<a id="phase-11-measurements"></a>

#### Phase 11 measurements

Windows x64 Release, local source stack, tiering off. Two processes per
build in candidate, baseline, baseline, candidate order, reversing scene
order for the second pair. Each row gives the range of process medians
in microseconds after 32 warm calls, then 512 samples (128 dense and
mesh). Manual kinematic source, radius ½, travel 2 from height 2,
minimum 0.5, preference 0.8, all layers, grid ±6, scratch 512/256/512,
100,000 units per limit. Work is discovery / candidates / geometry.
Frame includes both simulation phases and synchronous support.

| Scene | Generic closest before → after | Support | Bounded support | Frame | Charged work |
| --- | --- | --- | --- | --- | --- |
| Floor | 15.6–17.5 → 15.2–16.6 | 13.0–13.2 | 13.5–13.9 | 20.1–20.9 | 137/80/58 |
| Steep sphere and floor | 29.2–31.3 → 29.7–29.8 | 26.8–28.1 | 27.2–28.4 | 35.1–37.2 | 137/132/64 |
| Steep fallback alone | 18.8–20.2 → 18.7–19.5 | 17.0–19.3 | 17.5–18.4 | 24.0–24.2 | 137/62/6 |
| Same compound | 34.1–34.7 → 33.8–35.7 | 26.3–28.1 | 27.4–28.1 | 34.7–34.8 | 137/98/70 |
| 64 overlapping floors | 521–534 → 515–535 | 520–596 | 533–600 | 582–660 | 137/7148/3712 |
| 128 triangles | 188–193 → 186–203 | 345–356 | 332–336 | 334–345 | 137/80/42246 |
| One raw unit | 0.2 → 0.2 (miss) | 9.9–10.8 | 10.4–10.6 | 16.5–16.6 | 83/62/58 |
| Empty | 4.4–4.8 → 4.3–4.4 | 2.8–2.9 | 2.9 | 6.6–6.8 | 137/27/0 |

These measurements compare the committed control with the initial
integrated build (`73966352` and `5E916A3E` DLL hash prefixes), before
the final curved and mesh refinements. Synchronous and bounded physical
results agreed on owner, part, point, distance, normal and material.
A zero geometry budget returned no partial support in 0.8–1.7 µs.
All measured support paths peaked at 0 B warm. First calls to the
generic service grew buffers before support ran. The mesh probe pays
for per-triangle slope and seam checks. Generic bounded mesh stayed at
182–185 µs. Equal conservative charges do not imply equal latency.
Dense synchronous support p90 ranged from 606 to 995 µs. Treat the
timing ranges as observations, with no speedup claim.

[040](benchmark-signal-hardening-backlog.md#grv-benchmark-040) retained
ordered 128-sphere hits over four lanes. Stationary frame medians
30.9–33.4 → 30.3–32.7 µs at 0 B, relocation 2.06–2.07 → 1.88–1.97 ms
with the same 1,224 B peak after 256 warm frames and 128 samples.
[041](benchmark-signal-hardening-backlog.md#grv-benchmark-041) retained
all six planar CCD outcomes at 0 B warm. With 32 warm and 64 measured
frames, 128 uniform took 3.92–4.35 → 3.77–4.71 ms, clustered 4.10–4.71
→ 4.04–4.22 ms. Neither control isolates topology or sorting cost.

**Final repeat.** The final Release DLL (`FCE25ABD`) ran twice in
opposite scene orders, then twice between two fresh baseline runs.
All common output checks, work and warm allocation matched the control.
All sampled physical results and charges matched the earlier candidate.
Across the four final processes, median support times were 12.8–13.2 µs
for a floor, 17.0–17.8 for fallback, 26.6–28.2 for one compound,
542–552 for dense floors and 335–373 for the mesh. Bounded mesh took
331–360 µs versus 184–193 for generic closest. The 32-body planar CCD
medians varied. Uniform measured 833–836 µs on the first final repeat,
925–941 between baseline runs of 840–859. Clustered measured 839–862,
then 911–986 between 845–882. At 128 bodies the paired uniform result
moved in the other direction. Keep 041 open and profile candidate
ordering under controlled load before attributing the spread.

A separate support-first run used two fresh processes with 32 warm calls
and 128 samples per scene. First synchronous calls allocated 8,776–8,920 B
including service buffer growth. The first bounded call after that took
48 B on the floor and 0 B on the remaining scenes. Scratch construction
was outside timing. All warm calls measured 0 B. Both calls returned the
expected distance and normal. With radius ½, height 1 and travel 2,
median times across both calls were 53–54 µs for an upright cylinder,
238–241 for a 45-degree tilted cylinder side and 293–309 for the cone
base. Each reserved 97,049 geometry units.

#### Phase 11 validation

Both solution profiles built netstandard2.1 and net10.0 without warnings
against the same sibling revisions as Phase 10. The archived change set
against `27544091` adds 618 net runtime lines across nine files and 881
test and benchmark lines across five files. The [complexity register](../complexity-exceptions.md)
covers the shared scans, physical selection and geometry dispatch. Independent
reviews checked the first slice, mesh and curved coverage, final integration
and the equivalent-axis correction.

Windows x64 and Ubuntu x64 under WSL2 each passed 1,385 focused Release
and 1,364 focused ReleaseLean tests. The archive, dependency revisions
and Linux runtime and test inputs matched the Windows sources. Four direct
replay captures agreed with each other and the shared expectations. All 79
frames across 14 fixtures matched the committed Release capture unchanged.
The [hosted comparison](#native-verification) passed on all eight native
lanes for `19a59d6f`, including Windows and Linux ARM64.

Both Windows suites passed with no skips and 100% reported line, branch
and executable-method coverage.

| Profile | Tests | Lines | Branches | Methods |
| --- | ---: | ---: | ---: | ---: |
| Release | 9,944 | 57,232 | 24,374 | 6,194 |
| ReleaseLean | 9,805 | 57,225 | 24,370 | 6,191 |

Both guide examples compiled against both profiles. DocFX succeeded with
warnings as errors. The site check covered 558 rendered pages and 27
required files. All 15 `SupportQuery3DBenchmarks` smoke cases ran in
Lean, including the one-unit-short geometry budgets after earlier hits.

<a id="phase-12"></a>

## Phase 12 — Trailblazer integration

Gravitas selects a physical surface. Trailblazer decides whether to
walk, slide, launch, swim or leave a platform. The adapter translates
the evidence once the host resolves motion. Keep both cores independent.

**Baseline, 2026-12-30.** Run the same Trailblazer `61d35bef` adapter
with `UseLocalLsfStack=true` and the new characterization tests. Keep
each stack in its own directory. Both use SwiftCollections `a2e6b27`
and Chronicler `9cf9296`. Uncommitted capacity work is outside the comparison.

| Source graph | Gravitas | FixedMathSharp | GridForge |
| --- | --- | --- | --- |
| [Trailblazer CI](https://github.com/mrdav30/Trailblazer/blob/61d35beff2515fc468afc6f8b15405f3b0b841a6/.github/workflows/build-and-test.yml) | `8948e50b` | `f038d79` | `7efa433` |
| [Gravitas CI](../../.github/workflows/build-and-test.yml) at review | `7ff51475` | `142a0dd` | `f5d025e` |

<a id="phase-12a"></a>

### 12A — Prove which surface the walker uses

**The same ramp can move the same walker half as far.** Both adapters
look up friction on the registered owner. A frictionless part inside
a compound with friction 1 produces half the downhill travel of the
same surface on its own. Spatial selection also misses a reachable floor.
Synchronous and bounded probes agree on each result.

| Scene | Public physical probe | Committed adapter result |
| --- | --- | --- |
| Spatial sphere beside a floor | At up component 3/5 the sphere is nearer. A 3/4 preference picks the floor at (0, 0, 0) with friction 1/4. | The [sweep](https://github.com/mrdav30/Trailblazer/blob/61d35beff2515fc468afc6f8b15405f3b0b841a6/src/Trailblazer.Gravitas/GravitasContactTranslator.cs) picks the sphere at (1/5, 19/160, 0). At 32 Hz the next step is approximately (−3, −4, 0)/160 separately and half that inside the compound. The floor alone holds still. |
| Side-view ramp above a floor | With the same 3/4 preference, pass the ramp at 1/24 travel and find the floor at 3/8. | The walker stands at rest over (0, 0) in both arrangements. Floor friction changes from 1/2 to 1 inside the compound. |
| Side-view ramp alone | Both arrangements return the same slope normal (4/5, 3/5). | With Slide at 16 Hz and no input the first step is approximately (3, −4)/40 separately and half that in the compound. |
| Spatial wall, trigger, dynamic body or physically ignored target above valid ground | The eligible floor wins. | A wall yields `NoSupport`. Each other nearer target becomes the carrier. Both paths skip a joint-suppressed target and an excluded query layer. |
| Equal-distance floors | The first live registration wins even after the lower ID is recycled. Equal parts retain authored order. | The spatial sweep switches to the replacement with the lower ID. Side-view keeps the surviving floor. |

**Ownership matters.** The spatial carrier resolver sees the sphere
when separate and the registered compound when combined. Only the
[3D support result](../../src/Gravitas/Queries/3D/Support/Physics3DSupportHit.cs)
also identifies the supplying part and material. The
[planar selector](../../src/Gravitas/Queries/2D/Detection/QueryDetection2D.SupportQuery.cs)
discards that information after comparing leaves. Changing only the
[side-view adapter](https://github.com/mrdav30/Trailblazer/blob/61d35beff2515fc468afc6f8b15405f3b0b841a6/src/Trailblazer.Gravitas/GravitasNavigator2D.cs)
cannot recover the supplier reliably.

To repeat the planar tie check, use the motorless ramp case on the
pinned stack. Add two identical 4 × 1 boxes centered at (0, −1/2).
Call `RefreshSupport()`, retire the first box, register a third in
its lower ID and refresh again. Both sampling modes pass the first
then the second box to the carrier resolver.

**The slope cutoff is observable.** 3/4 is the Phase 11 comparison
preference. Spatial Move defaults to 45°. A flat floor remains walkable
at a zero limit. A positive incline must be at most the live limit
minus `Fixed64.Epsilon` (256 raw degree units). Replacing Move
reclassifies the same contact immediately. `IsOnSlope` also returns
true at 45° and serves speed tuning. Track its conflicting description
under [TRB-Issue-197](https://github.com/mrdav30/Trailblazer/blob/develop/docs/feature-work/issue-tracker.md#trb-issue-197---spatial-slope-predicates-disagree-at-the-move-limit).
Side-view accepts equality at its profile's up dot.

A single raw dot threshold cannot preserve the spatial rule. On the
pinned stack, probe downward from (0, 1, 0) with radius and travel 1/2
against a sphere of radius 1/2. Place the sphere at the probe center
minus (3037000250, y, 0) in raw Q32.32 units. Both overloads report
initial contact. Pass each normal into a Solid `NavMotor`.

| Raw y | Raw normal (X, Y) | Angle relative to 45° (raw) | Grounded |
| --- | --- | ---: | --- |
| 3037000256 | (3037000497, 3037000503) | −229 | No |
| 3037000257 | (3037000496, 3037000503) | −401 | Yes |

<a id="ramp-anchor"></a>

**Ramp anchor resolved.** [FMS-Issue-049](https://github.com/mrdav30/FixedMathSharp/blob/develop/docs/feature-work/issue-tracker.md#fms-issue-049)
isolated the same error in both public circle and
zero-length capsule sweeps. Use its triangle at sizes 1, 2 and 3,
a side-view capsule centered at (0, 11/8), radius 1/2, axis length 1,
threshold 1/2, probe travel 1/4 and carrier (19, 1). After
`RefreshSupport()`, the old local anchor was the upper vertex (−3k, 4k)
instead of the tangent (−2/5, 8/15). Rotate the owner around Up by
1/128 radian, update the collider and commit one idle frame. Raw
travel grew from (134609573, 100137986) to (403828719, 300413958)
as the same face tripled in size. With FixedMathSharp `13911fc` the
anchor is (−1717986918, 2290649224) and carry is (17947943, 13351731)
in raw units at all three sizes, with both adapter sampling modes.

**Decisions adopted for 12B**

1. Keep registered identity and carrier motion on the owner. Preserve
   the winning part and use its sampled friction in both dimensions.
2. Use physical eligibility and live ordering for walker support. This
   changes the spatial mask contract. The standard adapter fixture
   previously ignored its floor for collisions and still stood on it.
   A physical probe misses until that ignore is removed. Audit host
   layers, make physical floors eligible and keep independent sensing
   available through generic sweeps. Never fall back to a sensor hit.
3. Retain both native slope rules. Let Trailblazer derive the spatial
   angle preference from Move. Evaluate it with the same
   `Vector3d.Angle` semantics before reducing parts or mesh triangles.
   Keep existing dot queries intact. Check cost on flat and sloped
   scenes before choosing the implementation.
4. Preserve the distinction between contact and permission to move.
   With only the steep surface, spatial reports `Found` without Slide
   or without a motor. Neither actor moves on the idle, zero-gravity
   control. Side-view reports `NoSupport` in both cases because the
   profile still defines walkability. Keep that contract. For motorless
   spatial hosts, prefer the default Move limit without installing a
   motor and report a steep-only contact without granting propulsion.

**Recheck.** In Trailblazer run `GravitasNavigator3DSurfaceSelectionTests`,
`GravitasNavigator3DSupportEligibilityTests`, `GravitasNavigator2DSupportTests`,
`NavMotorSlopeLimitTests` and `NavMotor2DSlideTests`. In Gravitas run
`Physics3DSupportQueryTests`, `SpatialSupportGeometryTests` and
`Physics2DSupportQueryTests`. Requiring the preferred spatial owner or
matching planar friction failed on the original adapter. The tests
now require the agreed results and retain independent geometry checks.

**Verification, Windows x64, .NET 10.0.16.** Both source graphs passed
300 adapter tests in Release and 277 in ReleaseLean, plus 112 focused
Gravitas support and geometry tests in Release. Trailblazer's pinned
graph passed 5,692 core tests in Release and 5,445 in Lean. Both raw
coverage gates reached 100% for core and adapter after adding an R6
control for publication on return to the original support. The newer
graph passed 16 Release and 15 Lean motor and recovery controls.
Adapter dependencies matched the sibling DLLs in each build. No
runtime or package changes were needed for this comparison.

<a id="phase-12b"></a>

### 12B — Preserve the supplier and migrate both spatial probes

[Planar support](../../src/Gravitas/Queries/2D/Support/Physics2DSupportHit.cs)
now preserves the selected part ID and material just like
[3D](../../src/Gravitas/Queries/3D/Support/Physics3DSupportHit.cs).
Both adapters use that friction. Both hits expose a compact registration
token so the host can follow a carrier without keeping the full sample.
Removing and registering the same object again invalidates the old token.
The original material stays a snapshot even when a part changes.

Both spatial adapter paths use [physical support](../site/guides/QUERY_SERVICES.md#physical-3d-support).
They validate the source before submission and require a radius in
(0, 4,096]. `PreferAngle` compares competing surfaces before reducing
a mesh or compound. It uses Move's inclusive angle cutoff and keeps
the nearest upward-facing fallback in the same traversal. A live Move
replacement changes the winner at the exact cutoff. Generic sweeps,
dot-based selection and automatic grounding retain their own rules.

Synchronous spatial probes use the native index in ThreeD, Both and Mixed.
[Bounded probes](../site/guides/QUERY_SERVICES.md#bounded-support-queries)
require the matching pure mode. Unsupported modes spend zero work and
never retry. The planar adapter requires TwoD. Top-down skips support.
Water and launch policy remain with Trailblazer. A departing rider
can read the launch surface from the previous motor state.

| Probe outcome | Adapter contract |
| --- | --- |
| Complete, usable witness | `Found` with current frame, owner lifetime and representable point. Apply departure policy separately. |
| Complete miss | `NoSupport`. Clear old contact and carrier evidence. |
| Incomplete or unusable evidence | `Unavailable`. Discard partial hits. This includes an unrepresentable point, formerly a synchronous spatial `NoSupport`. |

**Regression checks.** The original adapter failed 16 of the first 24
focused cases. Keep the [12A controls](#phase-12a) plus
`GravitasNavigator3DSupportBudgetTests` for exact and one-short work
and scratch, exhaustion after a valid hit, stale views, overflow and
reuse. A floor can physically block a descent even when the controller
has no usable support. Compare both the request and the accepted pose.
See [12C](#phase-12c) for callback replacement and frame freshness.

**Verified on Windows x64, .NET 10.0.16.** The coordinated source build
passed both raw gates at 100% per assembly and both DocFX builds with
warnings treated as errors. Adapter DLLs matched the sibling builds.

| Profile | Gravitas | Trailblazer core | Adapter |
| --- | ---: | ---: | ---: |
| Release | 10,378 | 5,693 | 318 |
| ReleaseLean | 10,238 | 5,446 | 295 |

The planar adapter now holds a 16-byte registration token between frames.
Its object size fell from 576 to 464 bytes. The temporary planar hit grew
from 128 to 168 bytes and the spatial probe from 96 to 112 bytes.

**Frame comparison.** Compare Gravitas `05ce8445` and Trailblazer
`a915855d` against the coordinated change. Use the surface-selection
scenes above with the floor collision enabled on both builds, one idle
walker and no sliding motion. Repeat complete frames with and without
ample budgets. Six alternating pairs of 2,000-frame runs and four longer
pairs of 5,000-frame runs allocated 0 B on the warm thread. The longer
runs measured the third pass after 1,500 warmup steps per case. These
are local comparisons under variable machine load.

| Spatial scene | Synchronous µs/frame | Bounded µs/frame |
| --- | ---: | ---: |
| Flat floor | 5.21 → 5.08 | 7.51 → 7.51 |
| Steep sphere alone | 8.18 → 8.55 | 10.61 → 11.09 |
| Both in one compound | 13.97 → 8.18 | 16.61 → 10.85 |

Only the compound consistently improved across both run lengths.
Its winner changed from the steep sphere to the floor. Median cycles
fell 42% and 36% in the longer runs. Slope-only cycles moved by −4%
and +0.2% in the shorter runs and +2.1% and +1.7% in the longer ones.
[12C](#phase-12c) repeats the isolated slope with Slide enabled.

Bounded side-view compound cycles rose 1.1% in short runs and 5.6%
in longer runs. Frame p99 in the latter moved from 149 to 236 µs.
Isolating this scene gave mixed results. Alternate 1,200 calls to
`RefreshSupport` with 1,200 complete frames for 18 blocks per process.
Using the last ten blocks of six fresh pairs, median probe cycles fell
0.4% and pooled frame cycles rose 2%. Four pairs had cheaper frames
and two cost more. The [12C comparison](#phase-12c) includes these
tails alongside ordinary travel.

On six fresh .NET 10 process pairs, the first synchronous floor frame
compiled 580 methods versus 545. Median current-thread compilation
rose from 46.75 to 48.90 ms and the containing frame from 48.99 to
51.19 ms. Three more pairs confirmed the method counts. The next two
frames compiled zero methods on the simulation thread in either mode.
The compilation trace included physical filtering and support selection.
The lone floor never reached the competing-angle comparison.

In three more process pairs the host called synchronous `QuerySupport`
on the same floor before the first frame. The probe compiled 138 → 140
methods. The following frame compiled 452 → 440 and took 38.40 → 37.40 ms
at the median. This moves setup work earlier. Keep the physical filters
and leave warmup to the host.

**Integration order.** Land Gravitas first, then update Trailblazer's
develop CI pins for Gravitas and its matching GridForge revision
(`f5d025e` for this run). Rebuild all peers. See the
[migration notes](../MIGRATION.md#read-the-surface-that-supports-a-walker).

<a id="phase-12c"></a>

### 12C — Verify one resolved frame and its continuation

**Verified 2026-12-30.** With Trailblazer `ebcaba99` and Gravitas
`ce8a78e6`, 26 of 27 focused callback cases failed. A lookup could
recycle a platform, change the contact underfoot or move a resolved
body before commit. Both clocks could even switch from 32 Hz to 16 Hz
together, halving reported velocity. All cases pass with these changes.

- Capture [the support pair](../site/guides/QUERY_SERVICES.md#check-support-after-a-callback)
  across a lookup. Recheck registration, contact revisions and physical
  eligibility without another sweep. Spatial carry also reads the host
  matrix, so check it even before a transform edit reaches the collider.
  A side-view platform filtered out between steps stops carrying the actor.
- Hold the prepared rate and collision pass through publication. A failed
  spatial lookup leaves the proposal pending. Restore the resolved state
  and retry once without resolving again. A planar commit consumes its
  request on read. Restore the checkpoint on failure. A failed planar
  refresh preserves the last binding. See the [adapter guide](https://github.com/mrdav30/Trailblazer/blob/develop/docs/site/guides/Gravitas.md#keep-contact-lookups-read-only).
- Interleave two worlds at 32 and 16 Hz. Resolve two actors once per
  world. The motor applies carry once and a motorless peer travels only
  when asked. Check facing, occupancy and notifications across rejection,
  abort and retry. Keep clipping, partial turns, rotating decks, launch
  and swimming as controls.
- Restore bodies before controllers. Rebind host policy and scratch.
  The [planar replay](https://github.com/mrdav30/Trailblazer/blob/develop/tests/Trailblazer.Gravitas.Tests/Planar/GravitasNavigator2D.Support.Continuation.Tests.cs)
  refreshes on a new registration lifetime and compares two more steps.
  The [spatial replay](https://github.com/mrdav30/Trailblazer/blob/develop/tests/Trailblazer.Gravitas.Tests/GravitasNavigator3D.PlatformReplay.Tests.cs)
  covers changed posture and takeoff. Run JSON in both builds and
  MemoryPack in Release.

**Build order.** Land Gravitas first, then update Trailblazer's develop
pin. The isolated source runs use GridForge `f5d025e`, FixedMathSharp
`13911fc`, Chronicler `9cf9296` and SwiftCollections `a2e6b27`. Keep
concurrent capacity edits out of this comparison. Recheck the combined
stack in [Phase 15](#phase-15).

**Cost of one complete frame.** Compare Release on Windows x64 across
six fresh process pairs, alternating order, with tiering disabled for
steady code. Warm 1,000 frames and measure 3,000 per scene. Use one walker
at a time, a scratch buffer of 128/16, 8,192 credits per category or
zero for exhaustion. Reverse walking input over the floor. Keep Slide
enabled at the smallest positive speed to hold the steep witness. Move
the carrier back and forth by 1/32. Count from both world advances
through the accepted step and navigation late phase.

All ten runs matched final poses, support statuses and last probe work
with **0 B per warm frame**. Work is discovery/candidates/geometry.
Times are medians of process p99s in µs. Shared-machine tails varied.

| Scene | 2D work | 3D work | 2D p99 | 3D p99 |
| --- | --- | --- | --- | --- |
| Walking | 29/23/175 | 56/53/58 | 234 → 227 | 42 → 47 |
| Steep only | 26/17/139 | 83/71/6 | 57 → 52 | 38 → 28 |
| Exhausted | 0/0/0 | 0/0/0 | 106 → 97 | 6 → 5 |
| Moving platform | 23/15/175 | 56/53/58 | 252 → 203 | 46 → 53 |
| Compound | 26/17/318 | 83/80/70 | 63 → 66 | 34 → 34 |

The planar compound signal from 12B did not repeat consistently. Median
cycles moved −0.1% and the tail moved in the opposite direction in four
additional pairs with default .NET 10 tiering. First walking frames there
took 64 → 67 ms planar and 74 → 73 ms spatial. First carrier use after
the walk, slope and exhaustion took 2.09 → 2.50 ms and 2.41 → 2.92 ms
respectively. These startup samples include compilation.

**Accepted cost.** Isolate the spatial rider with tiering disabled.
Rotate the three builds through all six orders. Run three blocks per
launch, each with 2,000 warmup and 9,000 measured frames. Across the
last two blocks the median moved from 71,150 to 72,256 cycles per frame
(20.5 → 20.8 µs) and p99 from 62.0 to 62.2 µs. Comparing local pose
and scale first on unparented platforms took 71,713 cycles (20.6 µs).
Keep one matrix check across transform hierarchies. Revisit the extra
branch if carrier-heavy crowds make this difference material.

**Local gates.** Both source builds cover `netstandard2.1` and `net10.0`.
Release / ReleaseLean passed 10,386 / 10,246 Gravitas tests,
5,694 / 5,447 Trailblazer core tests and 348 / 324 adapter tests.
Each assembly passed the raw line, branch and executable-method gate in
both profiles. Both DocFX sites built with warnings treated as errors.

<a id="phase-13"></a>

## Phase 13 — Diagnostics and host integration

**Start with a host question.** Why did an off-center impact spin a body
in one world and leave it still in another? Replay the [planar impact
cases](#phase-6) with a spatial equivalent. Include a locked axis, a
trigger and a moving contact. Record what a public listener can explain
from one complete frame.

1. Inventory the [sink](../../src/Gravitas/Diagnostics/GravitasDiagnosticSink.cs),
   typed visitors and adapters. Keep existing joint, Mixed and query
   events. Fill gaps for planar force, torque, linear and angular velocity,
   contact and response impulse at the responsible production sites.
   Share ordering and lifetime rules. Preserve native X/Z vectors and
   scalar yaw alongside spatial vectors and angular motion.
2. Trace the incoming normal speed, applied impulse and accepted angular
   response. Check IDs, units, signs, frame and order through the public
   visitor. Verify that triggers report contact without a response
   impulse. Include a joint, a Mixed contact and a query as controls.
3. Exercise disabled capture, listener changes, a throwing listener after
   commit, recycled registrations, reset and failed samples. Preserve the
   borrowed buffer lifetime. Compare debug drawing, capture and listeners
   against an unobserved run for identical authoritative state and replay.
   Measure disabled, enabled and growing buffers separately.

**Separate decision for attachments.** Native attachments currently
require pure modes. Evaluate a real host using both independent native
target sets in `Both`. Use [attachment sampling](done/2026-12-06-body-relative-collider-attachments-plan.md)
and [compound publication](done/2026-12-09-runtime-compound-editing-plan.md)
as controls. Require sampling after both steps and before dispatch,
typed history, stable callback order, safe mode changes and measured
frame cost. If those conditions fail, retain the current restriction
and record what would justify reopening it. Require a concrete consumer
before adding motion notifications. Cross-dimensional sensing stays separate.

**Exit.** Demonstrate the impact diagnosis without internal access.
Publish checked examples in [Diagnostics](../site/guides/DIAGNOSTICS.md),
[Diagnostic Adapters](../site/guides/DIAGNOSTIC_ADAPTERS.md) and
[Host Integration](../site/guides/HOST_INTEGRATION.md). Explain what
survives restore in [Serialization](../site/guides/SERIALIZATION.md).

Suggested commit — `feat(diagnostics): expose planar motion and response observations`

<a id="phase-14"></a>

## Phase 14 — Measured scaling and simplification

<a id="phase-14a"></a>

### 14A — Isolate joint traversal and replay hashing

Run two independent comparisons. Alternate baseline and candidate across
fresh launches on the supported .NET 10 runtime. Start with default JIT.
Separate cold entry, warm medians, frame tails, allocations and retained
capacity. Confirm equivalent work and ordered results before timing.

**[049 · Retired joint IDs](benchmark-signal-hardening-backlog.md#grv-benchmark-049).**
Both native services still walk the historical joint range. Repeat
[Phase 7](#joint-workload-measurements) with 0, 1,024 and 8,192 retired
IDs and one live joint. Compare empty and dense live sets, sleeping
bodies and moving Fixed chains. Separate traversal from solving each
row. Preserve public IDs, linked collision exclusions, locked-axis
response, solve order, events and restore. Try ordered live traversal
only if the measured cost follows retired IDs. Charge index maintenance
to registration, removal and the next step. Keep [052 registration
bursts](benchmark-signal-hardening-backlog.md#grv-benchmark-052) distinct.

**[050 · Replay hashing](benchmark-signal-hardening-backlog.md#grv-benchmark-050).**
Start with the [Phase 10 refill](done/capacity-startup-evidence.md#scheduled-hashing).
Separate roster writing from the authoritative physics hash on frames
32 and 96 at 512 and 1,024. Compare the same post-step state with a
fresh process and a longer rehearsal to isolate compilation and traversal.
The observed miss occurs in a pure spatial scene.
The earlier planar control spent 14.43–14.86 ms hashing alone at 2,048
actors. Native writers scan possible pairs too. Isolate their cost
before attributing the difference to Mixed.

1. Complete `LateSimulate` in the [Mixed benchmark setup](../../tests/Gravitas.Benchmarks/Core/ReplayHashBenchmarks.cs).
   Verify actual native and cross-pair counts, including positive contacts.
   The benchmark's collider count is a total. The [earlier lattice](#sparse-replay-costs)
   specifies a count per dimension.
2. Compare native, `Both` and `Mixed` worlds with matching registrations.
   Hold counts fixed while varying contacts from zero to sparse to dense.
   Measure a fixed post-step hash, a complete step, and step plus hash
   independently. Repeat with churn and the host's real digest cadence.
3. Profile each writer. Compare skipping provably empty sections of pair
   traversal and visiting only live pairs in canonical order. Retain
   section headers and counts. Require identical ordered contributions
   and same-schema hashes against each mode's own baseline, including
   solver-cache hashes within the same layout. Recheck ID reuse and
   checkpoint continuation.

**Exit.** Decide each optimization independently. Include complete host
cost and any extra storage or mutation work. Keep collection primitives
in SwiftCollections and physical ordering in Gravitas. Retire replaced
paths and review [complexity exceptions](../complexity-exceptions.md).

<a id="phase-14b"></a>

### 14B — Reconcile remaining costs

- **[051 · Empty opposite population](benchmark-signal-hardening-backlog.md#grv-benchmark-051).**
  Repeat the 64-sleeper native and Mixed controls in both directions.
  Exercise first opposite registration and final retirement. Require a
  representative budget miss before optimizing. If it recurs, separate
  index refresh, sleep and cleanup with equal active counts.
- Reconcile 036 and 039 first-use costs, 040 relocation, 041 hit ordering
  and 045 pair retirement against the [experimental signals](benchmark-signal-hardening-backlog.md#experimental-signals).
  Keep [033](benchmark-signal-hardening-backlog.md#grv-benchmark-033)
  as a closed wake control unless its reopening criteria recur.
- Repeat affected workloads with the capacity changes included. Record
  the tested load, limiting stage and budget left for gameplay. Keep
  conflicting timings with the next experiment that could settle them.

**Exit.** Update each affected tracker entry with its decision, evidence
and owner or reopening trigger. Resolve introduced regressions here or
obtain explicit agreement on a measured tradeoff. Update host guidance
where a caller's tuning choice changes.

Suggested commit for a measured win — `perf(physics): bound traversal by live work`

<a id="phase-15"></a>

## Phase 15 — Cumulative conformance and handoff

**Review the combined implementation.** Start at `60712f33`. Record
final revisions and pending changes for Gravitas, the adapter and each
provider. Reconcile with [capacity Phase 10](2026-12-21-game-scale-capacity-and-simulation-budgeting-plan.md#phase-10).
Compare discovery, standalone use, composition, replacement, restore and
diagnosis through public calls in each supported mode. Obtain independent
review of the full range. Remove superseded paths and account for every
phase decision, issue and benchmark signal.

| Evidence required before archiving | Acceptance |
| --- | --- |
| [Build and coverage](#validation-gates) | Both target frameworks, both profiles, full tests and fresh raw 100% line, branch and executable-method coverage. Repeat the coordinated Trailblazer adapter checks. |
| [Native conformance](#native-replay-scenarios) | All 14 reviewed fixtures on Windows and Linux, x64 and ARM64, Release and ReleaseLean. Verify executing dependency identities, compare frames and ordered observations with the shared expectations and across all eight lanes. Missing lanes remain open. |
| Continuation and cost | Compare uninterrupted and restored worlds, supported old records, rejected incompatible loads and warm-cache continuation. Separate cold recovery, warm controls, tails and retained capacity. Report intentional physics changes apart from equivalent-work timings. |
| Host guidance | Check README, AGENTS, XML and runnable examples against public APIs. Build DocFX with warnings as errors and validate rendered links and anchors. Reconcile the [migration guide](../MIGRATION.md) with actual API, trajectory, event, save and replay changes. |

**Release risk.** Four investigations closed as unreproduced on one
machine. No cause or fix is established. On a second Windows x64 host,
which could be a hosted runner with debugger access, repeat both sets.

- For the spatial
  [active pair exit](issue-tracker.md#grv-issue-217) and
  [NativeAOT support failure](issue-tracker.md#grv-issue-218), use the
  [archived Windows builds](done/capacity-melee-evidence.md#spatial-incident-checks)
  and matching workload settings. Capture first-chance access violations
  and break on the NativeAOT throw before the host catches it.
- For planar [215](issue-tracker.md#grv-issue-215) and
  [216](issue-tracker.md#grv-issue-216), compare the [archived experiment](done/capacity-melee-evidence.md#planar-incident-checks)
  with hash only and the unchanged candidate collector across both
  scalar revisions with first-chance capture.

Record that evidence or obtain explicit owner acceptance of the
remaining risk before shipping. Reopen on recurrence before tuning.

### Hand off to stack release planning

At review, Gravitas uses FixedMathSharp displacement helpers added in
`2290269` after `v10.0.0`, and GridForge scan cells absent from
`v12.0.2`. The [Gravitas project](../../src/Gravitas/Gravitas.csproj)
still references FixedMathSharp 9.2.0 and GridForge 12.0.2 in package
mode. Trailblazer's adapter defaults to Gravitas 3.0.0. Pinned source
checks cannot establish package compatibility.

1. Plan compatible FixedMathSharp and companion packages first, then
   GridForge, Gravitas and Trailblazer. Check SwiftCollections and
   Chronicler against the required graph before scheduling new releases.
   Reconcile runtime, test, benchmark and adapter references in both
   profiles. Refresh each consumer's CI pins after its providers land.
2. Expect a major release after Gravitas `v4.0.0`. Treat `v5.0.0` as
   provisional until GitVersion's `MajorMinorPatch` on the intended
   release branch agrees with the migration heading, proposed tag and
   candidate package metadata.
3. Carry the exact revisions, risks and remaining host checks into
   [release validation](../RELEASING.md#validate-the-candidate). Verify
   feed availability, clean package-mode and pinned-source builds,
   native CI, NuGet and symbol packages, ZIP contents and matching
   downstream DLL bundles on the release candidate.

**Exit.** Archive this plan and repair incoming links after implementation
and cumulative verification. Keep package promotion, tagging and
publication in the separate release workflow.

Suggested commit — `docs(physics): reconcile parity validation and migration evidence`

## Boundaries and follow-ups

- Preserve native X/Z and scalar yaw, spatial tensors and quaternion motion,
  host-Y finite slabs, caller-owned hit buffers and explicit Mixed queries.
  Keep the geometry, material supplier and response owner distinct.
- After solver hardening, assess spatial distance and slider joints and
  registered planar sweeps against concrete host needs. Spatial volume
  overlaps and broader bounded queries also require demonstrated consumers.
- Keep cross-dimensional attachments and joints, automatic breakage,
  general spatial gravity, planar mesh tooling and world-wide rollback as
  separate designs. Preserve existing deferred ownership for
  [shape conversion](2026-12-13-registered-collider-shape-conversion-plan.md),
  [mass tooling](2026-06-19-mass-inertia-tooling-and-diagnostics-follow-up-plan.md)
  and [benchmark publishing](2026-06-21-benchmark-publishing-and-ccd-diagnostics-plan.md).
  Reuse the completed [reconfiguration](done/2026-12-06-collider-reconfiguration-runtime-mode-plan.md)
  and [dissipation](done/2026-10-16-body-dissipation-parity-and-configuration-plan.md)
  contracts. Surface any consequential departure from this scope before
  implementation.
