# Runtime Compound Editing

**Status** — Deferred design. Start with native 3D, then extend the same
transaction semantics to pure 2D.

A body can grow or lose a rigid solid part during play while keeping the same
registered compound collider. Compound parts share body response, layer
filtering, and collider-level events. Membership is currently set at
construction. [Compound ownership](../site/guides/COLLIDER_SHAPE_REFERENCE.md#hierarchy-versus-compound)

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
