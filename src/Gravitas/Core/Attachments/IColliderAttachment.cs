//=======================================================================
// IColliderAttachment.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas;
using Gravitas.Colliders;

internal interface IColliderAttachment<TCollider> where TCollider : class, IPhysicsColliderRegistryItem
{
    int Id { get; }
    TCollider OwnerCollider { get; }
    ColliderAttachmentOverlaps<TCollider> History { get; }
    void PrepareOverlaps();
    void PublishOverlaps();
    void Forget();
}
