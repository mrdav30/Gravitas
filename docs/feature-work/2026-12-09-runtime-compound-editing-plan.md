# Runtime Compound Editing

**Status** — Active. Phase 1 proved native 3D feasibility. Phase 2 is the
host-facing native 3D implementation. Phase 3 brings the resulting contract
to pure 2D.

A body can grow or lose a rigid solid part during play while keeping the same
registered compound collider. Compound parts share body response, layer
filtering, and collider-level events. The public authoring API sets membership
at construction. [Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)

## Phase 1 — Native 3D feasibility

Start with a registered `LSCompoundCollider` containing one capsule part. Add
an offset spherical part at a fixed-step boundary, let it make contact, then
remove it. Preserve the body and compound collider identities.

1. **Prepare and publish the edit.** Stage the candidate parts, bounds, center
   of mass, inertia, and external clearance before committing. Use the existing
   compound mass distribution with the same authored total mass for the
   prototype. Reuse the publication and blocker semantics from
   [registered-body reconfiguration](../site/guides/HOST_INTEGRATION.md#reconfiguring-a-registered-body).
   A blocked edit leaves the body unchanged. An accepted edit publishes
   geometry and mass properties together, refreshes partitions and CCD data,
   and retires affected contact state before reporting callback failures.
2. **Prove one add/remove cycle.** Compare against an equivalent compound
   authored with both parts. Check a part-first hit, a fast approach that
   requires the new part in CCD, removal during contact, and checkpoint
   continuation. Append and remove the added part so the original part's
   source-order ID stays stable. Decide surviving-part identity before
   allowing arbitrary removal or reordering.
3. **Measure and decide.** Measure publication, the first following step, and
   the warmed two-part step. Use the authored two-part compound and an unedited
   one-part compound as controls. Record the prototype's live-motion and
   total-mass policy for the production design.
4. **Review and harden Phase 1.** Review the complete Phase 1 diff and commits
   against the pre-feature baseline. Check clearance and rollback, retained
   part identity, mass and motion policy, callback reentrancy, and checkpoint
   continuation. Trace runtime entry points to their callers. Capture the cost
   of rebuilding retained parts, identify which work can be removed from the
   production transaction, and verify the production tree after removing
   the experiment.

### Prototype contract at `ee4191f3`

The prototype appended a sphere or removed the trailing sphere between fixed
steps on a registered body with committed pose and scale. Append checked the
new sphere against eligible registered colliders with exact native clearance.
Removal could proceed while that sphere was touching another collider.

An accepted edit kept the body, root collider, total mass, root pose, and
linear and angular velocities. It recomputed the automatic center of mass
and inertia, retained an explicit center of mass, and woke the body. An
inertia change could change angular momentum under this policy. Pair
retirement ran for the entire collider because mass properties affect every
contact. Exits observed the committed geometry and partitions. The
notification error was reported separately from acceptance.

For checkpoint continuation, the host saves the current ordered part
descriptors alongside the body record and constructs the matching compound
before populating it. [Restore order](../site/guides/SERIALIZATION.md#replay-workflow)

### Initial prototype measurements

The Windows x64 probe ran at 60 Hz on one i7-9700K core with .NET 10.0.16.
A capsule touched one cuboid support. The offset sphere touched a second
support in the edited and authored two-part worlds. Fresh worlds isolated
publication and the first complete step. Three default-runtime launches used
24 warmups, 65 samples, and 32 complete steps per warmed sample.

| Operation | Launch median range | Allocated bytes per operation |
| --- | ---: | ---: |
| Append sphere | 89–93 µs | 25,040 |
| Remove sphere during contact | 66–70 µs | 4,632 |
| First step, edited two parts | 206–224 µs | 9,648 |
| First step, authored two parts | 198–213 µs | 9,648 |
| First step, authored one part | 131–137 µs | 5,832 |
| Warm step, edited two parts | 342–367 µs | 0 |
| Warm step, authored two parts | 279–319 µs | 0 |
| Warm step, authored one part | 177–190 µs | 0 |

Edited and authored two-part worlds matched pose, velocities, mass properties,
and contact counts in the probe. The fresh-world comparison showed an edited
warm-step gap. A follow-up warmed both worlds for 2,048 steps and alternated
65 paired batches of 64 steps. With tiered compilation disabled and creation
order varied, paired edited-minus-authored medians ranged from −2.5 to +2.5 µs.
Two separately authored two-part worlds differed by +3.0 and +10.7 µs in the
same protocol. The follow-up did not isolate a sustained edit-specific
slowdown. All warmed samples allocated 0 bytes. The edit allocations remain
a cost of the prototype and matter if a host starts editing frequently.

### Initial prototype verification

The prototype passed the authored compound comparison, blocked rollback,
exact touching, CCD, contact removal and callback failure, and surviving
convex-mesh checks. Checkpoint continuation matched with host-authored part
descriptors over JSON and Standard MemoryPack, including after part removal.
Release and ReleaseLean passed 8,906 and 8,806 tests with full reported line,
branch, and executable-method coverage. Both matched the 63 shared replay
frames from the pre-edit captures and checked-in fixtures. DocFX built with
warnings treated as errors. The recorded tests are
`SolidBodyCompoundEditingTests` and `RuntimeCompoundEditingCheckpointTests`
in `ee4191f3`.

### Phase 1 closeout review

Both internal mutation entry points served the experiment. Their implementation
and behavior tests are preserved in `ee4191f3`. The current runtime tree
continues to author compound membership at construction until Phase 2.

The detached candidate rematerialized every retained child, including convex
mesh storage, before checking the new sphere for a blocker. A blocked
append only needs the proposed geometry and the existing root's clearance
policy. Preserving retained child geometry also avoids unnecessary mesh
buffer publication on accepted edits. Use the authored controls and a
mesh-backed case to check both changes in Phase 2.

The review probe retried the same blocked sphere append against a bodyless
sphere concentric with the proposed part. On Windows x64 with .NET 10.0.16
and tiered compilation disabled, each of three launches used one i7-9700K
core, 24 warmups, and 65 recorded attempts. The retained one-part capsule
cost 20.7–21.0 µs and 6,120 B per attempt. Substituting a retained unit
convex cube with 12 triangles raised that to 155.2–164.6 µs and 29,144 B.
Every attempt returned the expected blocker and left membership unchanged.
Use this blocked workload as a Phase 2 staging baseline.

After removing the prototype, runtime source and tests matched `082d379a`,
the pre-prototype revision. Release and ReleaseLean passed 8,894 and 8,795
tests with full reported line, branch, and executable-method coverage.
Both matched the 63 shared replay frames against the pre-edit captures and
checked-in fixtures.

## Phase 2 — Host-facing native 3D implementation

Use a registered rover chassis with an optional solid bumper as the first
host workflow. Publish one supported membership transaction that can install
the bumper, report clearance blockers, and remove it after a hit. Start with
an append and trailing removal while preserving at least one retained part.
Document which shape kinds are admitted and how the host distinguishes an
unchanged request, a blocked request, a committed edit, and a callback error.

1. **Set the contract.** Decide the total-mass and live-motion policy before
   exposing the operation. Specify the preserved part IDs, tail slot reuse,
   how to reread the part list after an edit, and the host's responsibility
   for saving the active ordered descriptors at a checkpoint.
2. **Implement and verify the host workflow.** Keep clearance exact and
   validate the candidate before changing live state. Reuse existing
   publication and notification behavior. Cover blocked rollback, queries,
   CCD, removal during contact, reentrant callbacks, and restored continuation
   through the same operation a host calls.
3. **Review and measure before parity.** Check that a blocked append avoids
   rebuilding retained parts and that an accepted edit preserves unchanged
   mesh geometry. Compare append, removal, first-step, and warmed costs to
   the Phase 1 and authored controls. Review the complete 3D diff for dead
   paths, allocations, and lifetime hazards. Rerun Release and ReleaseLean
   tests, coverage, and replay.

## Phase 3 — Pure 2D parity

Repeat the add/remove cycle with `LSCompoundCollider2D`, using one capsule part
and an offset circle. Keep the 3D contract for fixed-step edits, identity,
blocked transactions, callback failures, and checkpoint continuation. Share
transaction logic where those rules agree. Keep planar clearance, area-based
mass distribution, moment of inertia, partitions, and CCD in their 2D owners.

Check that the new part participates in contacts and CCD through the same
planar body, and that removal retires its contact state. Compare against an
equivalent authored 2D compound and measure the same three costs as in 3D.
Run Release and ReleaseLean test, coverage, and replay gates.

## Follow-up decisions

Revisit primitive-to-compound conversion if a host needs to upgrade an already
registered primitive. Evaluate independent part registration if a part needs
its own filters or events. Evaluate `Both` and `Mixed` against their mode
contracts once the native paths are verified.

[Body-Relative Collider Attachments](done/2026-12-06-body-relative-collider-attachments-plan.md)
covers overlap attachments and their event lifecycle.
