//=======================================================================
// SolidBody.CompoundEditing.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Validates and publishes 3D compound membership edits and updates mass properties.</content>
public partial class SolidBody
{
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
}
