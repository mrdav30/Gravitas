# Runtime Compound Editing

**Status** — Active. Start with native 3D, then extend the same
transaction semantics to pure 2D.

A body can grow or lose a rigid solid part during play while keeping the same
registered compound collider. Compound parts share body response, layer
filtering, and collider-level events. The public authoring API sets membership
at construction. [Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)

## Phase 1 — Native 3D add/remove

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
   one-part compound as controls. Set the live-motion and total-mass policy
   before publishing the API.

### Prototype contract

The internal native 3D transaction appends a sphere or removes the trailing
sphere while retaining at least one part. Call between fixed steps on a
registered body with committed pose and scale. Append checks the new sphere
against eligible registered colliders with exact native clearance. Removal
can proceed while that sphere is touching another collider.

An accepted edit keeps the body, root collider, total mass, root pose, and
linear and angular velocities. It recomputes the automatic center of mass
and inertia, retains an explicit center of mass, and wakes the body. An
inertia change can change angular momentum under this prototype policy.
Pair retirement runs for the entire collider because mass properties affect
every contact. Exits observe the committed geometry and partitions, and
surviving contacts can be found on the next step. The notification error is
returned separately from acceptance.

For checkpoint continuation, the host saves the current ordered part
descriptors alongside the body record and constructs the matching compound
before populating it. [Restore order](../site/guides/SERIALIZATION.md#replay-workflow)

### Phase 1 measurements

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

### Phase 1 verification

The prototype passed the authored compound comparison, blocked rollback,
exact touching, CCD, contact removal and callback failure, and surviving
convex-mesh checks. Checkpoint continuation matched with host-authored part
descriptors over JSON and Standard MemoryPack, including after part removal.
Release and ReleaseLean passed 8,906 and 8,806 tests with full reported line,
branch, and executable-method coverage. Both matched the 63 shared replay
frames from the pre-edit captures and checked-in fixtures. DocFX built with
warnings treated as errors. [Runtime tests](../../tests/Gravitas.Tests/Core/SolidBodyCompoundEditingTests.cs) ·
[Checkpoint tests](../../tests/Gravitas.Tests/Determinism/RuntimeCompoundEditingCheckpointTests.cs)

## Phase 2 — Pure 2D parity

Repeat the add/remove cycle with `LSCompoundCollider2D`, using one capsule part
and an offset circle. Keep the 3D contract for fixed-step edits, identity,
blocked transactions, callback failures, and checkpoint continuation. Share
transaction logic where those rules agree. Keep planar clearance, area-based
mass distribution, moment of inertia, partitions, and CCD in their 2D owners.

Check that the new part participates in contacts and CCD through the same
planar body, and that removal retires its contact state. Compare against an
equivalent authored 2D compound and measure the same three costs as in 3D.
Run Release and ReleaseLean test, coverage, and replay gates for both phases.

## Follow-up decisions

Revisit primitive-to-compound conversion if a host needs to upgrade an already
registered primitive. Evaluate independent part registration if a part needs
its own filters or events. Evaluate `Both` and `Mixed` against their mode
contracts once the native paths are verified.

[Body-Relative Collider Attachments](done/2026-12-06-body-relative-collider-attachments-plan.md)
covers overlap attachments and their event lifecycle.
