//=======================================================================
// SolidBody2D.Attachments.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas;

/// <content>Owns body-relative overlap collider attachments.</content>
public sealed partial class SolidBody2D
{
    private SwiftList<BodyColliderAttachment2D>? _attachments;

    /// <summary>Attaches a circular overlap collider to this body in a pure 2D context.</summary>
    /// <param name="attachmentId">A positive host-assigned identity unique within this body's current lifetime.</param>
    /// <param name="localOffset">Offset in the body's planar rigid frame.</param>
    /// <param name="radius">Circle radius in world units.</param>
    /// <param name="targetLayers">Target layers included in overlap events.</param>
    /// <returns>The attached collider handle for this body lifetime.</returns>
    /// <remarks>Call between fixed steps. The attachment contributes no mass, inertia, or collision response.</remarks>
    public BodyColliderAttachment2D AttachCollider(int attachmentId, Vector2d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Context.ThrowIfDisposed();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(!Active || Collider.Id < 0,
            nameof(SolidBody2D), "A live registered body is required for a collider attachment.");
        ChronicleGuard.ThrowIfTrue(Context.Settings.RuntimeMode != PhysicsRuntimeMode.TwoD,
            nameof(PhysicsRuntimeMode), "Collider attachments currently require a pure 2D context.");
        ChronicleGuard.ThrowIfArgument(attachmentId <= 0, nameof(attachmentId), "The collider attachment ID must be positive.");
        BodyColliderAttachment2D.ValidateGeometry(localOffset, radius);

        SwiftList<BodyColliderAttachment2D> attachments = _attachments ?? new();
        int index = 0;
        while (index < attachments.Count && attachments[index].Id < attachmentId) index++;
        ChronicleGuard.ThrowIfArgument(index < attachments.Count && attachments[index].Id == attachmentId,
            nameof(attachmentId), "The collider attachment ID is already in use on this body.");

        var attachment = new BodyColliderAttachment2D(this, attachmentId, localOffset, radius, targetLayers);
        Context.Physics2D.RegisterAttachment(attachment);
        attachments.Insert(index, attachment);
        _attachments = attachments;
        return attachment;
    }

    /// <summary>Detaches the identified collider and retires its overlaps between fixed steps.</summary>
    /// <returns>Whether an attachment with that ID was present.</returns>
    public bool DetachCollider(int attachmentId)
    {
        Context.ThrowIfDisposed();
        Context.ThrowIfFixedStepMutationNotAllowed();
        if (_attachments != null)
            for (int i = 0; i < _attachments.Count; i++)
                if (_attachments[i].Id == attachmentId)
                {
                    Context.Physics2D.DetachAttachment(_attachments[i]);
                    return true;
                }
        return false;
    }

    internal void ForgetAttachment(BodyColliderAttachment2D attachment)
    {
        _attachments!.Remove(attachment);
        if (_attachments.Count == 0) _attachments = null;
    }
}
