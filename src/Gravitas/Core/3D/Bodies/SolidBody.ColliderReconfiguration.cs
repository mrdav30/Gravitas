//=======================================================================
// SolidBody.ColliderReconfiguration.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Diagnostics;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <content>Owns exact, transactional 3D collider reconfiguration.</content>
public partial class SolidBody
{
    /// <summary>
    /// Attempts to replace this registered body's primitive geometry and root
    /// pose without replacing its collider, body, or host identity.
    /// </summary>
    /// <remarks>
    /// Sphere, capsule, and finite-cylinder definitions are supported. The
    /// definition must match the collider's existing family. Material, filters,
    /// hierarchy, events, rotation, motion, and runtime identity are retained.
    /// Exact touching is accepted; any physically eligible 3D collider with
    /// positive penetration, even below one raw unit, rejects the transaction.
    /// <paramref name="publishSynchronizedState"/> runs exactly once after an
    /// applied physical state is committed, or after an unchanged state is
    /// confirmed, and before separation callbacks. It does not run for a blocked
    /// transaction. Publisher or separation-callback failures do not roll back
    /// an accepted transaction; pair retirement continues, then one failure is
    /// returned directly or several are aggregated through
    /// <paramref name="notificationException"/>. This keeps the transaction
    /// result distinct from post-commit host notification failure while allowing
    /// a coordinating caller to prevent observers from seeing split state.
    /// </remarks>
    /// <param name="definition">The replacement geometry definition.</param>
    /// <param name="localOffset">The replacement unscaled collider offset.</param>
    /// <param name="position">The replacement authoritative body-root position.</param>
    /// <param name="blocker">The first stable-order collider with positive candidate penetration.</param>
    /// <param name="notificationException">
    /// A synchronized-state publisher or separation-callback failure observed
    /// after an accepted transaction, or <see langword="null"/>. One failure is
    /// returned directly; multiple failures are combined in stable order as an
    /// <see cref="AggregateException"/>.
    /// </param>
    /// <param name="publishSynchronizedState">
    /// Optional dependent-state publisher invoked after the physical result is
    /// committed or confirmed unchanged and before separation callbacks.
    /// </param>
    /// <returns>The exact transaction result.</returns>
    /// <exception cref="ArgumentException">
    /// The definition is default, unsupported, or does not match the existing
    /// collider family.
    /// </exception>
    /// <exception cref="InvalidOperationException">
    /// The body is not registered, the fixed-step transaction is active, or the
    /// candidate geometry or host pose is not representable.
    /// </exception>
    public ColliderReconfigurationStatus TryReconfigureCollider(
        ColliderShapeDefinition definition,
        Vector3d localOffset,
        Vector3d position,
        out LSCollider? blocker,
        out Exception? notificationException,
        Action? publishSynchronizedState = null)
    {
        blocker = null;
        notificationException = null;
        definition.EnsureDefined();
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ValidateReconfigurationFamily(definition);
        ChronicleGuard.ThrowIfTrue(
            !CanPublishRootPosition(position),
            nameof(position),
            "The host transform cannot represent the requested body-root position.");

        LSCollider candidate = definition.CreateRuntimeCollider();
        candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position, Rotation);
        if (MatchesReconfiguration(definition, candidate, localOffset, position))
        {
            notificationException = NotifyColliderReconfiguration(ColliderReconfigurationStatus.Unchanged, publishSynchronizedState);
            return ColliderReconfigurationStatus.Unchanged;
        }

        PhysicsQueryMeter meter = default;
        FindColliderReconfigurationBlocker(candidate, ref meter, bounded: false, mixed: false, out var found);
        blocker = found.Collider3D;
        if (blocker != null)
            return ColliderReconfigurationStatus.Blocked;

        ChronicleGuard.ThrowIfTrue(!TryCommitReconfigurationGeometry(definition, localOffset, position),
            nameof(FixedTransform), "Position transform cannot represent the requested world position.");
        notificationException = NotifyColliderReconfiguration(ColliderReconfigurationStatus.Applied, publishSynchronizedState);
        return ColliderReconfigurationStatus.Applied;
    }

    /// <summary>Attempts to replace registered sphere or capsule geometry and its root pose within a bounded clearance query.</summary>
    /// <remarks>
    /// Supports native 3D clearance in <see cref="PhysicsRuntimeMode.ThreeD"/> and <see cref="PhysicsRuntimeMode.Both"/>.
    /// The caller serializes this operation with world and collider mutation. An incomplete
    /// query leaves the live state unchanged and clears outcome outputs. Work limits cover detached preparation
    /// and clearance. Successful publication, mass properties, pair cleanup, and host notifications follow clearance.
    /// </remarks>
    /// <param name="definition">Replacement geometry from the supported native shape family.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="position">Authoritative position in world coordinates.</param>
    /// <param name="budget">Independent work limits for discovery, candidate inspection and geometry.</param>
    /// <param name="scratch">Reusable caller-owned query storage. Capacity limits can prevent completion.</param>
    /// <param name="result">Posture outcome on completion, or null if the bounded check could not complete.</param>
    /// <param name="blocker">Collider preventing clearance when the posture is blocked.</param>
    /// <param name="notificationException">Exception raised by post-publication notification, if any. Inspect it even when geometry was committed.</param>
    /// <param name="work">Work charged during this attempt, including incomplete attempts.</param>
    /// <param name="publishSynchronizedState">Optional host callback for publishing synchronized state after clearance succeeds or the posture is unchanged.</param>
    /// <returns>Completed when the result is authoritative. Other statuses describe why the bounded attempt could not finish.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="scratch"/> is null.</exception>
    /// <exception cref="System.InvalidOperationException">The supplied scratch is already in use.</exception>
    public PhysicsQueryExecutionStatus TryReconfigureCollider(
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out LSCollider? blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null)
    {
        var status = TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: false,
            out result, out var found, out notificationException, out work, publishSynchronizedState);
        blocker = found.Collider3D;
        return status;
    }

    /// <summary>Attempts bounded 3D collider reconfiguration with clearance in both dimensions.</summary>
    /// <remarks>
    /// Requires <see cref="PhysicsRuntimeMode.Mixed"/> and the existing sphere or capsule family.
    /// Checks native blockers first, followed by opposite-dimension blockers, in registration order
    /// within each dimension. Both searches share the budget, and exact touching is allowed.
    /// A verified blocker identifies its dimension and registered root collider. If a relevant shape
    /// pair cannot be classified exactly or the budget runs out, the attempt is incomplete.
    /// Trigger pairs do not block clearance. An unchanged request skips clearance and still publishes.
    /// </remarks>
    /// <param name="definition">Replacement geometry in the collider's existing family.</param>
    /// <param name="localOffset">Unscaled collider offset from the body root.</param>
    /// <param name="position">Authoritative world-space body-root position.</param>
    /// <param name="budget">Work limits shared by detached preparation and both clearance searches.</param>
    /// <param name="scratch">Caller-owned query storage. Serialize this call with world mutation.</param>
    /// <param name="result">Posture outcome on completion, or null when the attempt is incomplete.</param>
    /// <param name="blocker">The first proven blocker, or the default value when there is none or the attempt is incomplete.</param>
    /// <param name="notificationException">A post-acceptance notification failure, or null.</param>
    /// <param name="work">Work charged, including on incomplete attempts.</param>
    /// <param name="publishSynchronizedState">Optional host publisher, called after physical acceptance and before pair exits.</param>
    /// <returns>Completed when the outcome is authoritative, or the reason the attempt could not complete.</returns>
    public PhysicsQueryExecutionStatus TryReconfigureColliderMixed(
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out ColliderReconfigurationBlocker blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null) =>
        TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: true,
            out result, out blocker, out notificationException, out work, publishSynchronizedState);

    private PhysicsQueryExecutionStatus TryReconfigureColliderBounded(
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch, bool mixed,
        out ColliderReconfigurationStatus? result, out ColliderReconfigurationBlocker blocker,
        out Exception? notificationException, out PhysicsQueryWork work, Action? publishSynchronizedState)
    {
        result = null;
        blocker = default;
        notificationException = null;
        work = default;
        ChronicleGuard.ThrowIfNull(scratch, nameof(scratch));
        definition.EnsureDefined();
        ThrowIfRuntimeRegistrationMissing();
        if (mixed ? Context.Settings.RuntimeMode != PhysicsRuntimeMode.Mixed : Context.Settings.RuntimeMode is not (PhysicsRuntimeMode.ThreeD or PhysicsRuntimeMode.Both))
            return PhysicsQueryExecutionStatus.UnsupportedRuntimeMode;
        ValidateReconfigurationFamily(definition);
        if (definition.Kind == ColliderShapeDefinitionKind.Cylinder)
            return PhysicsQueryExecutionStatus.UnsupportedGeometry;

        var meter = new PhysicsQueryMeter(budget);
        LSCollider? candidate = null;
        scratch.Borrow();
        try
        {
            ulong sequence = Context.ObservedGridChangeSequence;
            var status = PhysicsQueryScratch.CheckView(Context, sequence, ref meter, PhysicsQueryExecutionStatus.WorldNotReady);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            FixedTransform agentTransform = Agent.Transform;
            if (!PhysicsQueryScratch.ChargePosturePreparation(agentTransform, ref meter)
                || !ReferenceEquals(agentTransform, PositionTransform)
                    && !PhysicsQueryScratch.ChargePosturePreparation(PositionTransform, ref meter))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!CanPublishRootPosition(position))
                return PhysicsQueryExecutionStatus.Unrepresentable;

            candidate = scratch.GetPostureCandidate(definition);
            try
            {
                candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position, Rotation);
            }
            catch (Exception exception) when (exception is ArgumentException or InvalidOperationException or OverflowException)
            {
                return PhysicsQueryExecutionStatus.Unrepresentable;
            }

            bool unchanged = MatchesReconfiguration(definition, candidate, localOffset, position);
            ColliderReconfigurationBlocker found = default;
            if (!unchanged)
            {
                status = FindColliderReconfigurationBlocker(candidate, ref meter, bounded: true, mixed, out found);
                if (status != PhysicsQueryExecutionStatus.Completed)
                    return status;
            }
            status = PhysicsQueryScratch.CheckView(Context, sequence, ref meter);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (found.Dimension != GravitasColliderDimension.None)
            {
                blocker = found;
                result = ColliderReconfigurationStatus.Blocked;
                return PhysicsQueryExecutionStatus.Completed;
            }

            result = unchanged ? ColliderReconfigurationStatus.Unchanged : ColliderReconfigurationStatus.Applied;
        }
        finally
        {
            candidate?.ReleaseDetachedBodyReconfigurationCandidate();
            scratch.Release(0);
            work = meter.Work;
        }

        if (result == ColliderReconfigurationStatus.Applied && !TryCommitReconfigurationGeometry(definition, localOffset, position))
        {
            result = null;
            return PhysicsQueryExecutionStatus.Unrepresentable;
        }
        notificationException = NotifyColliderReconfiguration(result.Value, publishSynchronizedState);
        return PhysicsQueryExecutionStatus.Completed;
    }

    /// <summary>Attempts to change the ordered parts of a registered 3D compound.</summary>
    /// <param name="parts">
    /// The desired nonempty list. Keep the surviving prefix as authored, append one part,
    /// or remove one trailing part. The transaction copies the authored descriptors it keeps.
    /// </param>
    /// <param name="blocker">The dimension and registered root blocking the new part, if any.</param>
    /// <param name="notificationException">Any contact or trigger exit callback failures after publication.</param>
    /// <returns>The outcome of the membership request. Callback failures do not change the outcome.</returns>
    /// <remarks>
    /// Call between fixed steps in ThreeD, Both or Mixed mode. An append admits exact
    /// touching and rejects positive penetration with a physically eligible collider. An applied edit
    /// retains the root pose, velocities, and total mass, recomputes automatic center of mass and
    /// inertia, and retires the previous contact pairs after geometry and partitions are published.
    /// Reacquire the compound's parts after an edit. This operation preserves retained indices,
    /// and a later append may reuse a removed tail slot.
    /// </remarks>
    /// <exception cref="ArgumentException">The requested membership or its geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">
    /// The body is outside the compound lifecycle or has an uncommitted pose or scale change.
    /// </exception>
    /// <exception cref="OverflowException">An append would exhaust the compound's part ID sequence.</exception>
    public ColliderReconfigurationStatus TryReconfigureCompoundParts(
        ReadOnlySpan<CompoundColliderPart> parts, out ColliderReconfigurationBlocker blocker, out Exception? notificationException)
    {
        LSCompoundCollider compound = RequireEditableCompound();
        int change = parts.Length - compound.PartCount;
        ValidateCompoundMembership(compound.Parts, parts, change);

        blocker = default;
        notificationException = null;
        if (change == 0)
            return ColliderReconfigurationStatus.Unchanged;

        CompoundPartEditResult edit = change > 0
            ? AppendCompoundPart(compound, parts[^1])
            : TryRemoveCompoundPartAt(compound, compound.PartCount - 1);
        blocker = edit.Blocker;
        notificationException = edit.NotificationFailure;
        return edit.Status;
    }

    /// <summary>Attempts to append one part to this registered 3D compound and returns its stable ID.</summary>
    /// <param name="part">The authored part to append after the current parts.</param>
    /// <returns>The membership outcome, added part ID, blocker, and any post-commit callback failure.</returns>
    /// <remarks>
    /// Call between fixed steps in ThreeD, Both or Mixed mode.
    /// The ID belongs to this compound. It identifies the committed addition
    /// even if a callback removes that part before the call returns.
    /// </remarks>
    /// <exception cref="ArgumentException">The part is undefined or its geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">The body is outside the compound lifecycle or has an uncommitted pose or scale change.</exception>
    /// <exception cref="OverflowException">The compound's part ID sequence is exhausted.</exception>
    public CompoundPartEditResult TryAddCompoundPart(CompoundColliderPart part) =>
        AppendCompoundPart(RequireEditableCompound(), part);

    /// <summary>Attempts to remove the part with the given stable ID from this registered 3D compound.</summary>
    /// <param name="partId">A part ID scoped to this compound.</param>
    /// <returns>
    /// The membership outcome, removed part ID, and any post-commit callback failure.
    /// An absent or default ID or a request to remove the final part leaves membership unchanged.
    /// </returns>
    /// <remarks>Call between fixed steps in ThreeD, Both or Mixed mode. Surviving parts keep their IDs and relative order.</remarks>
    /// <exception cref="InvalidOperationException">The body is outside the required lifecycle.</exception>
    public CompoundPartEditResult TryRemoveCompoundPart(CompoundPartId partId)
    {
        LSCompoundCollider compound = RequireEditableCompound();
        return compound.TryGetPartIndex(partId, out int index)
            ? TryRemoveCompoundPartAt(compound, index)
            : default;
    }

    /// <summary>Attempts to remove the part at the current zero-based index from this registered 3D compound.</summary>
    /// <param name="index">The part's current source-order index.</param>
    /// <returns>
    /// The membership outcome, removed part ID, and any post-commit callback failure.
    /// An out-of-range index or a request to remove the final part leaves membership unchanged.
    /// </returns>
    /// <remarks>
    /// Call between fixed steps in ThreeD, Both or Mixed mode. At least one part must remain. Survivors keep their relative
    /// order and IDs, and later slots shift down. Reacquire current parts and indices after the edit.
    /// </remarks>
    /// <exception cref="InvalidOperationException">The body is outside the required lifecycle.</exception>
    public CompoundPartEditResult TryRemoveCompoundPartAt(int index) =>
        TryRemoveCompoundPartAt(RequireEditableCompound(), index);

    private LSCompoundCollider RequireEditableCompound()
    {
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfDispatchingColliderAttachments();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(Collider.IsDeactivationInProgress,
            nameof(Collider), "A compound cannot be edited during deactivation.");
        ChronicleGuard.ThrowIfTrue(!Context.Settings.RuntimeMode.Runs3D(),
            nameof(Collider), "Spatial compound membership edits require ThreeD, Both or Mixed mode.");
        return Collider as LSCompoundCollider
            ?? throw new InvalidOperationException("The body must own a registered compound collider.");
    }

    private CompoundPartEditResult AppendCompoundPart(LSCompoundCollider compound, in CompoundColliderPart part)
    {
        ColliderShapeSnapshot snapshot = compound.CaptureCompoundEditSnapshot();
        LSCollider added = compound.PrepareAppendedPart(part, snapshot);
        bool mixed = Context.Settings.RuntimeMode.RunsMixedContacts();
        var meter = new PhysicsQueryMeter(new PhysicsQueryBudget(0, ulong.MaxValue, ulong.MaxValue));
        var status = FindColliderReconfigurationBlocker(added, ref meter, bounded: true, mixed, out var blocker);
        ChronicleGuard.ThrowIfTrue(status != PhysicsQueryExecutionStatus.Completed,
            nameof(part), "Compound clearance could not be completed.");
        if (blocker.Dimension != GravitasColliderDimension.None)
            return new CompoundPartEditResult(ColliderReconfigurationStatus.Blocked, blocker: blocker);

        var candidate = new LSCompoundCollider(compound, compound.PartCount, part, added, snapshot);
        CompoundPartId addedId = candidate.GetPartIdAt(candidate.PartCount - 1);
        return new CompoundPartEditResult(ColliderReconfigurationStatus.Applied, addedId,
            notificationFailure: PublishCompoundMembership(compound, candidate));
    }

    private CompoundPartEditResult TryRemoveCompoundPartAt(LSCompoundCollider compound, int index)
    {
        if ((uint)index >= (uint)compound.PartCount || compound.PartCount == 1)
            return default;

        CompoundPartId removedId = compound.GetPartIdAt(index);
        ColliderShapeSnapshot snapshot = compound.CaptureCompoundEditSnapshot();
        var candidate = new LSCompoundCollider(compound, index, default, added: null, snapshot);
        return new CompoundPartEditResult(ColliderReconfigurationStatus.Applied, removedId,
            notificationFailure: PublishCompoundMembership(compound, candidate));
    }

    private static void ValidateCompoundMembership(
        ReadOnlySpan<CompoundColliderPart> current, ReadOnlySpan<CompoundColliderPart> parts, int change)
    {
        ChronicleGuard.ThrowIfArgument(parts.IsEmpty || Math.Abs(change) > 1,
            nameof(parts), "A compound edit can append or remove one part and must leave at least one part.");
        for (int i = 0, retained = Math.Min(current.Length, parts.Length); i < retained; i++)
            ChronicleGuard.ThrowIfArgument(!current[i].MatchesAuthoredPart(parts[i]),
                nameof(parts), "A compound edit must preserve the authored prefix.");
    }

    private Exception? PublishCompoundMembership(LSCompoundCollider compound, LSCompoundCollider candidate)
    {
        Vector3d centerOfMass = _centerOfMassOffsetExplicit
            ? _localCenterOfMassOffset : candidate.CalculateLocalCenterOfMassOffset();
        var inertia = CalculateInertiaState(candidate, Mass, centerOfMass);

        compound.PublishCompoundEdit(candidate);
        _localCenterOfMassOffset = centerOfMass;
        PublishInertiaState(inertia);
        // An exit handler can step the world before later pairs retire. Their
        // impulses must not carry over to the new inertia or part slots.
        InvalidateMassDependentSolverState();
        InvalidateContinuousCollisionTrajectory();
        compound.Simulate();
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
            Context.MixedCollisions.Refresh3DColliderPartition(compound);
        Wake();
        return NotifyColliderReconfiguration(ColliderReconfigurationStatus.Applied, publishSynchronizedState: null);
    }

    private void ValidateReconfigurationFamily(ColliderShapeDefinition definition)
    {
        ColliderType expectedShape = GetSupportedRuntimeShape(definition.Kind);
        ChronicleGuard.ThrowIfArgument(
            expectedShape == ColliderType.None,
            nameof(definition),
            "Collider reconfiguration supports only sphere, capsule, and finite-cylinder definitions.");
        ChronicleGuard.ThrowIfArgument(
            Collider.Shape != expectedShape,
            nameof(definition),
            "Collider reconfiguration cannot replace the existing collider family.");
    }

    private bool MatchesReconfiguration(ColliderShapeDefinition definition, LSCollider candidate,
        Vector3d localOffset, Vector3d position) => Position3d == position
        && Collider.LocalOffset == localOffset
        && Collider.Radius == definition.Radius
        && Collider.Size == definition.Size
        && Collider.MatchesCommittedReconfigurationCandidate(candidate);

    private PhysicsQueryExecutionStatus FindColliderReconfigurationBlocker(
        LSCollider candidate, ref PhysicsQueryMeter meter, bool bounded, bool mixed, out ColliderReconfigurationBlocker blocker)
    {
        blocker = default;
        var physics = Context.Physics;
        bool editingCompound = Collider is LSCompoundCollider;
        int count = physics.ColliderCount;
        int cursor = bounded ? physics.FirstColliderRegistrationId : 0;
        while (bounded ? cursor >= 0 : cursor < count)
        {
            if (bounded && !meter.ChargeCandidate())
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            LSCollider other = bounded ? physics.GetColliderByRegistrationId(cursor, out cursor)
                : physics.GetColliderByServiceIndex(cursor++);
            if (ReferenceEquals(other, Collider) || other.IsTrigger)
                continue;
            // Appends scan the registry without a caller budget. Reject
            // distant roots before testing linked bodies and hierarchy.
            if (editingCompound && !candidate.Bounds.Intersects(other.Bounds))
                continue;
            if (bounded && !meter.ChargeCandidates(Context.Constraints3D.LinkedCollisionProbeLimit))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!physics.RequireCollisionPair(Collider, other))
                continue;
            if (bounded && !meter.ChargeGeometry(1))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!editingCompound && !candidate.Bounds.Intersects(other.Bounds))
                continue;

            LSCollider first = candidate;
            LSCollider second = other;
            if (second.Priority > first.Priority)
                (first, second) = (second, first);

            CollisionType collisionType = ColliderSettings.GetCollisionType(
                first.Shape,
                second.Shape);
            if (collisionType == CollisionType.None)
                continue;

            var status = CollisionDetection.CheckPostureCandidatePenetration(candidate, other, ref meter, bounded, out bool penetrates);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (!penetrates)
                continue;

            blocker = new(other);
            return PhysicsQueryExecutionStatus.Completed;
        }

        return mixed
            ? Context.MixedCollisions.FindReconfigurationBlocker(Collider, candidate, ref meter, out blocker)
            : PhysicsQueryExecutionStatus.Completed;
    }

    private bool TryCommitReconfigurationGeometry(ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position)
    {
        Collider.PrepareBodyReconfiguration(definition, localOffset, position, Rotation);
        if (!PositionTransform.TrySetWorldPositionWithStrictHierarchy(position, Agent.Transform))
            return false;

        Context.Constraints3D.ClearSolverCachesForBody(this);
        InvalidateContinuousCollisionTrajectory();

        Position3d = position;
        Collider.PublishPreparedBodyReconfiguration(definition, localOffset);
        Collider.Simulate();
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
        {
            Context.Physics.InvalidateContinuousCollisionStateForBodyMutation(this, DynamicId);
            Context.MixedCollisions.Refresh3DColliderPartition(Collider);
        }
        Wake();
        return true;
    }

    private Exception? NotifyColliderReconfiguration(ColliderReconfigurationStatus result, Action? publishSynchronizedState)
    {
        var registration = result == ColliderReconfigurationStatus.Applied ? new ColliderLifetimeToken(Collider) : default;
        SwiftList<Exception>? notificationExceptions = null;
        CaptureSynchronizedStatePublication(
            publishSynchronizedState,
            ref notificationExceptions);
        if (result == ColliderReconfigurationStatus.Applied && registration.IsCurrentLifetime)
        {
            var mixed = Context.MixedCollisions;
            var pending = mixed.CaptureReconfigurationPairs(Collider, null);
            Context.Physics.InvalidatePairsForColliderReconfiguration(Collider, ref notificationExceptions);
            mixed.RetireReconfigurationPairs(pending, ref notificationExceptions);
        }
        return CollisionNotificationExceptions.ToException(notificationExceptions);
    }

    private static void CaptureSynchronizedStatePublication(
        Action? publishSynchronizedState,
        ref SwiftList<Exception>? notificationExceptions)
    {
        if (publishSynchronizedState == null)
            return;

        try
        {
            publishSynchronizedState();
        }
        catch (Exception exception)
        {
            CollisionNotificationExceptions.Capture(
                ref notificationExceptions,
                exception);
        }
    }

    private bool CanPublishRootPosition(Vector3d position)
    {
        FixedTransform? parent = PositionTransform.Parent;
        if (parent == null)
            return true;

        return parent.TryInverseTransformPoint(position, out Vector3d localPosition)
            && parent.TryTransformPoint(localPosition, out Vector3d roundTrip)
            && roundTrip.FuzzyEqualAbsolute(position, Fixed64.Epsilon);
    }

    private static ColliderType GetSupportedRuntimeShape(
        ColliderShapeDefinitionKind kind) =>
        kind switch
        {
            ColliderShapeDefinitionKind.Sphere => ColliderType.Sphere,
            ColliderShapeDefinitionKind.Capsule => ColliderType.Capsule,
            ColliderShapeDefinitionKind.Cylinder => ColliderType.Cylinder,
            _ => ColliderType.None
        };
}
