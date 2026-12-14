//=======================================================================
// SolidBody2D.CompoundEditing.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Owns transactional planar compound membership edits.</content>
public sealed partial class SolidBody2D
{
    /// <summary>Attempts to change the ordered parts of a registered planar compound.</summary>
    /// <param name="parts">The desired nonempty list. Append one part or remove the trailing part, preserving the authored prefix.</param>
    /// <param name="blocker">The dimension and registered root blocking the appended part, if any.</param>
    /// <param name="notificationException">Any contact or trigger exit callback failures after publication.</param>
    /// <returns>The membership outcome, independently of post-commit callback failures.</returns>
    /// <remarks>Call between fixed steps in TwoD, Both or Mixed mode. Reacquire part spans and indices after an edit.</remarks>
    /// <exception cref="ArgumentException">The requested membership or geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">The body is outside the compound lifecycle or has an uncommitted transform change.</exception>
    /// <exception cref="OverflowException">An append would exhaust the compound's part ID sequence.</exception>
    public ColliderReconfigurationStatus TryReconfigureCompoundParts(
        ReadOnlySpan<CompoundColliderPart2D> parts, out ColliderReconfigurationBlocker blocker, out Exception? notificationException)
    {
        LSCompoundCollider2D compound = RequireEditableCompound();
        ReadOnlySpan<CompoundColliderPart2D> current = compound.Parts;
        int change = parts.Length - current.Length;
        ChronicleGuard.ThrowIfArgument(parts.IsEmpty || Math.Abs(change) > 1,
            nameof(parts), "A compound edit can append or remove one part and must leave at least one part.");
        for (int i = 0, retained = Math.Min(current.Length, parts.Length); i < retained; i++)
            ChronicleGuard.ThrowIfArgument(!current[i].MatchesAuthoredPart(parts[i]),
                nameof(parts), "A compound edit must preserve the authored prefix.");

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

    /// <summary>Attempts to append an authored part to this registered planar compound.</summary>
    /// <param name="part">The part to append after the current parts.</param>
    /// <returns>The membership outcome, added part ID, blocker, and any post-commit callback failure.</returns>
    /// <remarks>
    /// Call between fixed steps in TwoD, Both or Mixed mode. Exact touching is allowed.
    /// The ID identifies the committed addition even if an exit callback subsequently removes it.
    /// </remarks>
    /// <exception cref="ArgumentException">The part is undefined or its geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">The body is outside the compound lifecycle or has an uncommitted transform change.</exception>
    /// <exception cref="OverflowException">The compound's part ID sequence is exhausted.</exception>
    public CompoundPartEditResult TryAddCompoundPart(CompoundColliderPart2D part) =>
        AppendCompoundPart(RequireEditableCompound(), part);

    /// <summary>Attempts to remove the part with the given stable ID from this registered planar compound.</summary>
    /// <param name="partId">A part ID scoped to this compound.</param>
    /// <returns>
    /// The membership outcome, removed part ID, and any post-commit callback failure.
    /// An absent or default ID or a request to remove the final part leaves membership unchanged.
    /// </returns>
    /// <remarks>Call between fixed steps in TwoD, Both or Mixed mode. Survivors keep their IDs and relative order.</remarks>
    /// <exception cref="InvalidOperationException">The body is outside the required lifecycle.</exception>
    public CompoundPartEditResult TryRemoveCompoundPart(CompoundPartId partId)
    {
        LSCompoundCollider2D compound = RequireEditableCompound();
        return compound.TryGetPartIndex(partId, out int index)
            ? TryRemoveCompoundPartAt(compound, index)
            : default;
    }

    /// <summary>Attempts to remove a part by its current zero-based index.</summary>
    /// <param name="index">The part's current source-order index.</param>
    /// <returns>
    /// The membership outcome, removed part ID, and any post-commit callback failure.
    /// An out-of-range index or a request to remove the final part leaves membership unchanged.
    /// </returns>
    /// <remarks>Call between fixed steps in TwoD, Both or Mixed mode. Reacquire indices after an edit.</remarks>
    /// <exception cref="InvalidOperationException">The body is outside the required lifecycle.</exception>
    public CompoundPartEditResult TryRemoveCompoundPartAt(int index) =>
        TryRemoveCompoundPartAt(RequireEditableCompound(), index);

    private LSCompoundCollider2D RequireEditableCompound()
    {
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfDispatchingColliderAttachments();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(Collider.IsDeactivationInProgress,
            nameof(Collider), "A compound cannot be edited during deactivation.");
        ChronicleGuard.ThrowIfTrue(!Context.Settings.RuntimeMode.Runs2D(),
            nameof(Collider), "Planar compound membership edits require TwoD, Both or Mixed mode.");
        return Collider as LSCompoundCollider2D
            ?? throw new InvalidOperationException("The body must own a registered planar compound collider.");
    }

    private CompoundPartEditResult AppendCompoundPart(LSCompoundCollider2D compound, in CompoundColliderPart2D part)
    {
        ColliderShapeSnapshot2D snapshot = compound.CaptureCompoundEditSnapshot();
        LSCollider2D added = compound.PrepareAppendedPart(part, snapshot);
        bool mixed = Context.Settings.RuntimeMode.RunsMixedContacts();
        var meter = new PhysicsQueryMeter(new PhysicsQueryBudget(0, ulong.MaxValue, ulong.MaxValue));
        var status = FindColliderReconfigurationBlocker(added, ref meter, bounded: mixed, mixed, out var blocker);
        ChronicleGuard.ThrowIfTrue(status != PhysicsQueryExecutionStatus.Completed,
            nameof(part), "Compound clearance could not be completed.");
        if (blocker.Dimension != GravitasColliderDimension.None)
            return new CompoundPartEditResult(ColliderReconfigurationStatus.Blocked, blocker: blocker);

        var candidate = new LSCompoundCollider2D(compound, compound.PartCount, part, added, snapshot);
        CompoundPartId addedId = candidate.GetPartIdAt(candidate.PartCount - 1);
        return new CompoundPartEditResult(ColliderReconfigurationStatus.Applied, addedId,
            notificationFailure: PublishCompoundMembership(compound, candidate));
    }

    private CompoundPartEditResult TryRemoveCompoundPartAt(LSCompoundCollider2D compound, int index)
    {
        if ((uint)index >= (uint)compound.PartCount || compound.PartCount == 1)
            return default;

        CompoundPartId removedId = compound.GetPartIdAt(index);
        ColliderShapeSnapshot2D snapshot = compound.CaptureCompoundEditSnapshot();
        var candidate = new LSCompoundCollider2D(compound, index, default, added: null, snapshot);
        return new CompoundPartEditResult(ColliderReconfigurationStatus.Applied, removedId,
            notificationFailure: PublishCompoundMembership(compound, candidate));
    }

    private Exception? PublishCompoundMembership(LSCompoundCollider2D compound, LSCompoundCollider2D candidate)
    {
        var massProperties = CalculateReconfigurationMassProperties(candidate);
        compound.PublishCompoundEdit(candidate);
        (_localCenterOfMassOffset, _momentOfInertia, _inverseMomentOfInertia) = massProperties;
        // An exit callback can step the world before later pairs retire. Their
        // warm starts must not carry over to the new moment or compacted slots.
        Context.Physics2D.ClearWarmStartCachesForCollider(compound);
        return CompleteColliderReconfiguration(ColliderReconfigurationStatus.Applied, publisher: null);
    }
}
