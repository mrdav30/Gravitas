//=======================================================================
// ColliderAttachmentRegistry.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.ExceptionServices;
using Gravitas.Colliders;
using SwiftCollections;

namespace Gravitas;

/// <summary>Samples and retires body-relative attachments for one native dimension.</summary>
internal sealed class ColliderAttachmentRegistry<TCollider> where TCollider : class, IPhysicsColliderRegistryItem
{
    private readonly GravitasWorldContext _context;
    private SwiftList<IColliderAttachment<TCollider>>? _attachments;

    internal ColliderAttachmentRegistry(GravitasWorldContext context) => _context = context;

    internal bool HasAttachments => _attachments is { Count: > 0 };

    internal void Register(IColliderAttachment<TCollider> attachment)
    {
        SwiftList<IColliderAttachment<TCollider>> attachments = _attachments ??= new();
        int index = 0;
        while (index < attachments.Count)
        {
            IColliderAttachment<TCollider> existing = attachments[index];
            int ownerOrder = default(ReplayOrderComparer<TCollider>).Compare(existing.OwnerCollider, attachment.OwnerCollider);
            if (ownerOrder > 0 || (ownerOrder == 0 && existing.Id > attachment.Id)) break;
            index++;
        }
        attachments.Insert(index, attachment);
    }

    internal void Update()
    {
        if (!HasAttachments) return;

        SwiftList<IColliderAttachment<TCollider>> attachments = _attachments!;
        try
        {
            foreach (IColliderAttachment<TCollider> attachment in attachments.AsReadOnlySpan())
                attachment.PrepareOverlaps();
        }
        catch
        {
            // Keep the published histories and release targets from the abandoned samples.
            foreach (IColliderAttachment<TCollider> attachment in attachments.AsReadOnlySpan())
                attachment.History.Pending.Clear();
            throw;
        }

        foreach (IColliderAttachment<TCollider> attachment in attachments.AsReadOnlySpan())
            attachment.PublishOverlaps();

        ExceptionDispatchInfo? failure = null;
        _context.BeginColliderAttachmentEvents();
        try
        {
            foreach (IColliderAttachment<TCollider> attachment in attachments.AsReadOnlySpan())
                attachment.History.NotifyChanges(ref failure);
        }
        finally { _context.EndColliderAttachmentEvents(); }
        failure?.Throw();
    }

    internal void Detach(IColliderAttachment<TCollider> attachment)
    {
        ExceptionDispatchInfo? failure = null;
        _context.BeginColliderAttachmentEvents();
        try { Retire(attachment, notify: true, ref failure); }
        finally { _context.EndColliderAttachmentEvents(); }
        failure?.Throw();
    }

    // Registration teardown has completed before any user code observes the exits.
    internal void RetireForCollider(TCollider collider, SwiftList<Exception>? notificationExceptions)
    {
        ExceptionDispatchInfo? failure = notificationExceptions == null
            ? null : ExceptionDispatchInfo.Capture(notificationExceptions[0]);
        if (HasAttachments)
            RetireColliderOverlaps(collider, ref failure);
        failure?.Throw();
    }

    private void RetireColliderOverlaps(TCollider collider, ref ExceptionDispatchInfo? failure)
    {
        SwiftList<IColliderAttachment<TCollider>> attachments = _attachments!;
        _context.BeginColliderAttachmentEvents();
        try
        {
            int index = 0;
            while (index < attachments.Count)
            {
                IColliderAttachment<TCollider> attachment = attachments[index];
                if (ReferenceEquals(attachment.OwnerCollider, collider))
                    Retire(attachment, notify: true, ref failure);
                else
                {
                    attachment.History.RemoveTarget(collider, ref failure);
                    index++;
                }
            }
        }
        finally { _context.EndColliderAttachmentEvents(); }
    }

    internal void Clear()
    {
        if (!HasAttachments) return;

        ExceptionDispatchInfo? ignored = null;
        while (_attachments!.Count > 0)
            Retire(_attachments[_attachments.Count - 1], notify: false, ref ignored);
    }

    private void Retire(IColliderAttachment<TCollider> attachment, bool notify, ref ExceptionDispatchInfo? failure)
    {
        _attachments!.Remove(attachment);
        attachment.Forget();
        attachment.History.Retire(notify, ref failure);
    }

    internal static int GetBodyInsertionIndex<TAttachment>(SwiftList<TAttachment> attachments, int attachmentId)
        where TAttachment : class, IColliderAttachment<TCollider>
    {
        int index = 0;
        while (index < attachments.Count && attachments[index].Id < attachmentId) index++;
        ChronicleGuard.ThrowIfArgument(index < attachments.Count && attachments[index].Id == attachmentId,
            nameof(attachmentId), "The collider attachment ID is already in use on this body.");
        return index;
    }

    internal bool TryDetachFromBody<TAttachment>(SwiftList<TAttachment>? attachments, int attachmentId)
        where TAttachment : class, IColliderAttachment<TCollider>
    {
        if (attachments != null)
            foreach (TAttachment attachment in attachments.AsReadOnlySpan())
                if (attachment.Id == attachmentId)
                {
                    Detach(attachment);
                    return true;
                }
        return false;
    }
}
