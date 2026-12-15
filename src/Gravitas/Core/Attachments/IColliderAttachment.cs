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
