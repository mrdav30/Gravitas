//=======================================================================
// GravitasPhysics2DService.Attachments.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.ExceptionServices;
using Gravitas.Colliders;
using SwiftCollections;

namespace Gravitas;

/// <content>Samples and retires body-owned overlap collider attachments.</content>
public sealed partial class GravitasPhysics2DService
{
    private SwiftList<BodyColliderAttachment2D>? _attachments;
    private bool _dispatchingAttachments;

    internal bool HasColliderAttachments => _attachments is { Count: > 0 };

    internal void ThrowIfDispatchingAttachments()
    {
        if (_dispatchingAttachments)
            throw new InvalidOperationException("Collider registration and simulation cannot change during collider attachment events.");
    }

    internal void RegisterAttachment(BodyColliderAttachment2D attachment)
    {
        SwiftList<BodyColliderAttachment2D> attachments = _attachments ??= new();
        int index = 0;
        while (index < attachments.Count)
        {
            BodyColliderAttachment2D existing = attachments[index];
            int ownerOrder = BodyColliderAttachment2D.CompareTargets(existing.Body.Collider, attachment.Body.Collider);
            if (ownerOrder > 0 || (ownerOrder == 0 && existing.Id > attachment.Id)) break;
            index++;
        }
        attachments.Insert(index, attachment);
    }

    internal void UpdateColliderAttachments()
    {
        if (!HasColliderAttachments) return;

        SwiftList<BodyColliderAttachment2D> attachments = _attachments!;
        foreach (BodyColliderAttachment2D attachment in attachments.AsReadOnlySpan())
            attachment.PrepareOverlaps();
        foreach (BodyColliderAttachment2D attachment in attachments.AsReadOnlySpan())
            attachment.PublishOverlaps();

        ExceptionDispatchInfo? failure = null;
        BeginAttachmentEvents();
        try
        {
            foreach (BodyColliderAttachment2D attachment in attachments.AsReadOnlySpan())
                attachment.NotifyOverlaps(ref failure);
        }
        finally { EndAttachmentEvents(); }
        failure?.Throw();
    }

    internal void DetachAttachment(BodyColliderAttachment2D attachment)
    {
        ExceptionDispatchInfo? failure = null;
        BeginAttachmentEvents();
        try { RetireAttachment(attachment, notify: true, ref failure); }
        finally { EndAttachmentEvents(); }
        failure?.Throw();
    }

    // Registration teardown has completed before any user code observes the exits.
    internal void RetireAttachmentsForCollider(LSCollider2D collider)
    {
        if (!HasColliderAttachments) return;

        SwiftList<BodyColliderAttachment2D> attachments = _attachments!;
        ExceptionDispatchInfo? failure = null;
        BeginAttachmentEvents();
        try
        {
            int index = 0;
            while (index < attachments.Count)
            {
                BodyColliderAttachment2D attachment = attachments[index];
                if (ReferenceEquals(attachment.Body.Collider, collider))
                    RetireAttachment(attachment, notify: true, ref failure);
                else
                {
                    attachment.RemoveTarget(collider, ref failure);
                    index++;
                }
            }
        }
        finally { EndAttachmentEvents(); }
        failure?.Throw();
    }

    internal void ClearColliderAttachments()
    {
        if (!HasColliderAttachments) return;

        ExceptionDispatchInfo? ignored = null;
        while (_attachments!.Count > 0)
            RetireAttachment(_attachments[_attachments.Count - 1], notify: false, ref ignored);
    }

    private void RetireAttachment(BodyColliderAttachment2D attachment, bool notify, ref ExceptionDispatchInfo? failure)
    {
        _attachments!.Remove(attachment);
        attachment.Body.ForgetAttachment(attachment);
        attachment.Retire(notify, ref failure);
    }

    private void BeginAttachmentEvents()
    {
        _dispatchingAttachments = true;
        _context.EnterSimulationPhase();
    }

    private void EndAttachmentEvents()
    {
        _context.ExitSimulationPhase();
        _dispatchingAttachments = false;
    }
}
