# Cyclomatic Complexity Exceptions

Review a method when its cyclomatic complexity exceeds **10**. Keep a documented
exception when the branches belong to a single dispatch table, transaction,
deterministic ordering rule, or measured hot path whose invariants are clearer
in one method. Record the method, the invariant that justifies its structure,
and the change that would make a simpler implementation viable. Review
compiler-generated iterator logic through its source body.

All executable Gravitas code must meet **100% reported line, branch, and method
coverage** in Standard and Lean. Use the raw coverage gate. Test reachable gaps
and prove and remove unreachable branches. An exception documents complexity and
grants no coverage waiver.

Revisit an entry when its inputs, ordering rules, ownership, coverage, or
measured cost change. Recheck complexity and coverage after a refactor and
remove entries that no longer qualify. The register covers the methods reviewed
below. Other methods above the threshold still require review when changed.

| Method                                                                                                                                      | Rationale                                                                                                                                                               | Review trigger                                                                                                              |
| ------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------- |
| [`ColliderSettings.GetCollisionType`](../src/Gravitas/Colliders/Definitions/ColliderSettings.cs)                                            | The switch keeps both orders of each supported shape pair and the unsupported fallback visible in one dispatch table.                                                   | A shape family or dispatch rule changes, or a canonical key can express the matrix with the same hot-path cost.             |
| [`StaticSurface.ReplaceMembers`](../src/Gravitas/Core/3D/StaticSurfaces/StaticSurface.cs)                                                   | One transaction validates membership, prepares joins, and publishes in stable registration order. A rejected replacement leaves the prior surface usable.               | Boundary preparation, identity, or publication moves to another owner.                                                      |
| [`StaticSurface2D.ReplaceMembers`](../src/Gravitas/Core/2D/StaticSurfaces/StaticSurface2D.cs)                                               | Admission and finite-edge preparation must complete before publishing planar membership and invalidating dependent contacts.                                            | Planar membership or edge preparation gets a reusable transaction boundary.                                                 |
| [`LSCollider.ContributeShapeReplayHash`](../src/Gravitas/Colliders/3D/LSCollider.ReplayHash.cs) | A single shape dispatch writes canonical geometry. A versioned compound section writes live part serials in source order and the allocator state. | A shape family or replay schema changes. |
| [`LSCollider2D.ContributeShapeReplayHash`](../src/Gravitas/Colliders/2D/LSCollider2D.ReplayHash.cs) | The shape dispatch writes canonical planar geometry and a versioned compound identity section in source order. | A planar shape family or replay schema changes. |
| [`LSCollider2D.CommitPreparedShape`](../src/Gravitas/Colliders/2D/LSCollider2D.ShapeTransaction.cs) | One shape commit publishes the pivot, center, and ground-probe reach together with dependency revisions. | Proxy rules or shape publication ownership changes. |
| [`CompoundColliderPart2D.MatchesAuthoredPart`](../src/Gravitas/Colliders/Compound/CompoundColliderPart2D.cs) | The ordered edit compares the complete authored descriptor, including the presence of an explicit material override. | The authored transform or material representation changes. |
| [`CollisionDetection2D.CheckPostureCandidatePenetration`](../src/Gravitas/CollisionHandling/Detection/2D/CollisionDetection2D.PostureClearance.cs) | A single traversal checks a root and its leaves, charging each bounded visit before its bounds test and stopping at the first blocker or incomplete result. | Compound nesting or bounded traversal ownership changes. |
| [`CollisionDetection2D.CheckPostureLeafPenetration`](../src/Gravitas/CollisionHandling/Detection/2D/CollisionDetection2D.PostureClearance.cs) | Shape-specific budget charges stay beside the exact planar leaf test they govern. | The query meter or exact leaf dispatch changes. |
| [`CollisionDetectionMixed.CheckPenetration`](../src/Gravitas/CollisionHandling/Detection/Mixed/CollisionDetectionMixed.PostureClearance.cs) | One metered traversal prunes disjoint bounds and visits both compounds in stable part order, stopping on the first penetration or incomplete leaf. | Compound nesting or pair traversal changes. |
| [`CollisionDetectionMixed.CheckLeafPenetration`](../src/Gravitas/CollisionHandling/Detection/Mixed/CollisionDetectionMixed.PostureClearance.cs) | One dispatch selects strict tests for committed slab shapes and charges each shape-specific cost before classification. | The supported leaf matrix or its work accounting changes. |
| [`CollisionDetectionMixed.CheckFlatPolyPenetration`](../src/Gravitas/CollisionHandling/Detection/Mixed/CollisionDetectionMixed.FlatPolyClearance.cs) | Each branch pairs the projection budget with the exact axes of the selected box, solid hull or finite triangle and retains the authored frames. | The axis set or the work meter changes. |
| [`StaticSurface2D.AppendMixed`](../src/Gravitas/Core/2D/StaticSurfaces/StaticSurface2D.Mixed.cs)                                            | The shared cache rebuild applies shape-specific admission and publishes only after the requested exit reach fits. Contact reduction then keeps carrier and group order. | Reach calculation, cache validity, or the ownership of contact reduction changes.                                           |
| [`GravitasQueryMixedService.TrySweepCircleAgainstMesh`](../src/Gravitas/Queries/Mixed/GravitasQueryMixedService.CircleAgainst3DReducers.cs) | Initial overlap, certified patch admission, exact triangle fallback, and the winning finite witness share candidate scratch and ordered tie rules.                      | Patch admission, witness production, or candidate order changes, or profiling identifies an independently measurable stage. |
