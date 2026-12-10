//=======================================================================
// SolidBody.Attachments.cs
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
public partial class SolidBody
{
    private SwiftList<BodyColliderAttachment3D>? _attachments;

    /// <summary>Attaches a spherical overlap collider to this body in a pure 3D context.</summary>
    /// <param name="attachmentId">A positive host-assigned identity unique within this body's current lifetime.</param>
    /// <param name="localOffset">Offset in the body's rigid frame.</param>
    /// <param name="radius">Sphere radius in world units.</param>
    /// <param name="targetLayers">Target layers included in overlap events.</param>
    /// <returns>The attached collider handle for this body lifetime.</returns>
    /// <remarks>Call between fixed steps. The attachment contributes no mass, inertia, or collision response.</remarks>
    public BodyColliderAttachment3D AttachCollider(int attachmentId, Vector3d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Context.ThrowIfDisposed();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(!Active || Collider.Id < 0,
            nameof(SolidBody), "A live registered body is required for a collider attachment.");
        ChronicleGuard.ThrowIfTrue(Context.Settings.RuntimeMode != PhysicsRuntimeMode.ThreeD,
            nameof(PhysicsRuntimeMode), "Collider attachments currently require a pure 3D context.");
        ChronicleGuard.ThrowIfArgument(attachmentId <= 0, nameof(attachmentId), "The collider attachment ID must be positive.");
        BodyColliderAttachment3D.ValidateGeometry(localOffset, radius);

        SwiftList<BodyColliderAttachment3D> attachments = _attachments ?? new();
        int index = ColliderAttachmentRegistry<LSCollider>.GetBodyInsertionIndex(attachments, attachmentId);

        var attachment = new BodyColliderAttachment3D(this, attachmentId, localOffset, radius, targetLayers);
        Context.Physics.Attachments.Register(attachment);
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
        return Context.Physics.Attachments.TryDetachFromBody(_attachments, attachmentId);
    }

    internal void ForgetAttachment(BodyColliderAttachment3D attachment)
    {
        _attachments!.Remove(attachment);
        if (_attachments.Count == 0) _attachments = null;
    }
}
