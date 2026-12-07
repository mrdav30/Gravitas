# Collider Reconfiguration Across Runtime Modes

**Status** — Phase 1 verified locally on 2026-12-07. Phase 2 covers Mixed clearance.
**Baseline** — Gravitas v3.0.0.

Hosts can change a registered 2D actor's posture in `TwoD` and in the
independent `Both` mode. The bounded spatial overload accepts `ThreeD` and
`Both`. A future `Mixed` clearance request needs to consider eligible blockers
in both dimensions. The synchronous 3D API already refreshes mixed membership
after its native 3D clearance check. See the
[reconfiguration contract](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body).

## Phase 1 — Native clearance in Both

- Start with a 2D capsule changing from crouching to standing. Support the
  existing synchronous and bounded 2D operations in `Both`, using the same
  native clearance as `TwoD`. Check bounded 3D admission in `Both` against the
  same independence rule.
- Compare the same scene in `Both` and the corresponding pure mode. Exercise
  touching, a native blocker, an overlapping shape in the other dimension,
  exhausted budget, and a throwing notification. Preserve registration, stable
  blocker order, and the existing publication contract from
  [GRV-Issue-070](issue-tracker.md#grv-issue-070--collider-reconfiguration-exit-failure-could-interrupt-publication).
- Cover successful changes and blocked attempts through the public entry points.
  Verify restored shape and pose, replay observations, and warmed bounded time
  and allocation against the pure-mode control.

### Phase 1 evidence

The new regressions failed at the old mode gates on `c4e16aa9`. In the
candidate, synchronous and bounded planar calls use the same native registry
in `TwoD` and `Both`, and bounded spatial calls do the same in `ThreeD` and
`Both`. Explicit mode checks keep both bounded overloads and the planar
synchronous overload out of `Mixed`.

The planar capsule and spatial sphere tests put a partitioned collider from
the opposite dimension inside the proposed shape. Native exact touching is
accepted, one raw unit of native penetration is blocked, and the first native
blocker and bounded work match the corresponding pure mode. Exhausted budgets
leave authoritative and solver-cache hashes intact. The registration-reuse
test retains the original native first blocker. The 2D notification test
verifies that an accepted transaction remains visible and all captured pairs
retire despite throwing callbacks. Accepted planar and spatial postures restore
shape and pose through JSON and MemoryPack and then match four authoritative
frames in a fresh `Both` context.

Both solutions built with `UseLocalLsfStack=true`. Release passed 8,766 tests
and covered 55,053 lines, 22,931 branches and 5,851 executable methods.
ReleaseLean passed 8,670 tests and covered 55,046 lines, 22,927 branches and
5,848 executable methods. Both reached 100% reported coverage. DocFX built
with zero warnings. On native
Windows x64, both configurations reproduced all 63 shared fixture frames and
their hashes from `c69e24ad`. The six Windows ARM64 and Linux x64/ARM64 lanes
in Release and ReleaseLean remain for CI on the committed Phase 1 revision.

#### Warm bounded transaction comparison

The disposable probe builds from `artifacts/phase1-native-posture/Probe.csproj`
in Release with `UseLocalLsfStack=true`, then launches `Probe.dll` twice, the
second time with `reverse`. Run from the repository root. It uses a published
64 Hz world, one registered kinematic capsule and 32 native obstacles, then
adds 40 opposite-dimensional colliders only in `Both`, including one at the
capsule. Applied trials alternate same-family heights 1 and 3 at radius 0.5,
moving the tall center one world unit along the capsule axis. Blocked trials
repeat the tall request with a native radius-0.5 blocker centered 2.75 world
units along the axis. Work, result, blocker, shape and registration are checked
for every transaction. The probe reuses scratch and times the posture call
including accepted publication, with the simulation step outside the sample.

The Windows x64 Core i7-9700K host used SDK 10.0.400 and runtime 10.0.11.
Two process launches used opposite scenario order, at least two seconds of
warmup per case, and 16 alternating
AB/BA pairs per case per launch. Each timed sample contained 160 calls. The
128 pairs are under `artifacts/phase1-native-posture/launch-1.csv` and
`launch-2.csv`. This table shows the native control and `Both` medians in
microseconds, with percentage changes calculated from each paired sample.

| Bounded posture | Pure median | Both median | Paired change | Warm B/call, pure and Both |
| --- | ---: | ---: | ---: | ---: |
| Planar applied | 4.957 | 4.987 | −0.30% | 0 |
| Planar blocked | 3.631 | 3.644 | +0.65% | 0 |
| Spatial applied | 14.476 | 14.493 | +0.19% | 40 |
| Spatial blocked | 6.140 | 6.115 | −0.68% | 0 |

Work was identical across modes. Each call charged 2 discovery and 33 candidate
units, with 33 geometry units for applied postures and 34 for blocked ones.
All four paired interquartile ranges crossed zero. The existing 40 B spatial
accepted-publication cost is recorded under
[GRV-Benchmark-044](benchmark-signal-hardening-backlog.md#grv-benchmark-044).

## Phase 2 — Mixed clearance and publication

- Start with a 2D capsule posture change underneath a 3D overhang within the 2D
  collider's slab. Reuse the mixed query geometry and committed slab rules.
  Include the reverse case of a 3D posture change blocked by an embedded planar
  collider.
- Before expanding the existing API, settle how callers identify a blocker in
  either dimension. Preserve the dimensional return types and documented blocker
  scope of existing overloads. Evaluate a dimension-tagged result for callers
  requesting mixed clearance. Define native/mixed blocker order and a single
  bounded work budget that accounts for both searches.
- Prove the full candidate against eligible blockers before publishing. Keep
  touching admissible, honor physical filters, and preserve state on blocked or
  incomplete work. On success, refresh native and mixed memberships and retire
  affected pairs in stable order. Expose callback failures after physical
  acceptance.
- Validate both directions, disabled/self/trigger pairs, thickness overrides,
  blocker ordering, budget exhaustion, CCD/query visibility, restored
  continuation, and full-step time and allocation. Update the host and query
  guides and run the applicable Release and ReleaseLean coverage gates before
  accepting each slice.
