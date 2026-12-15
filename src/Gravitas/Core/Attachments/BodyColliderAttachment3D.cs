//=======================================================================
// BodyColliderAttachment3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>A spherical, overlap-only collider attachment owned by a spatial body.</summary>
/// <remarks>The body supplies position and rotation. The offset and radius use world units without host scale.</remarks>
public sealed class BodyColliderAttachment3D
    : IColliderAttachment<LSCollider>, IColliderAttachmentRecord<Vector3d, LSCollider>
{
    private readonly ColliderAttachmentOverlaps<LSCollider> _history = new();
    private Vector3d _nextCenter;

    internal BodyColliderAttachment3D(SolidBody body, int id, Vector3d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Body = body;
        Id = id;
        RestoreConfiguration(localOffset, radius, targetLayers, ResolveCenter(body, localOffset, radius));
    }

    /// <summary>Gets the body that owns this attachment.</summary>
    public SolidBody Body { get; }

    /// <summary>Gets the host-assigned identity, unique within one body lifetime.</summary>
    public int Id { get; }

    /// <summary>Gets whether this handle remains attached to its body.</summary>
    public bool IsAttached => _history.IsAttached;

    /// <summary>Gets the offset from the body origin in its rigid frame.</summary>
    public Vector3d LocalOffset { get; private set; }

    /// <summary>Gets the overlap sphere's radius in world units.</summary>
    public Fixed64 Radius { get; private set; }

    /// <summary>Gets the include mask for target collider layers.</summary>
    public PhysicsLayerMask TargetLayers { get; private set; }

    /// <summary>Gets the world center sampled when attached or during the most recent physics step.</summary>
    public Vector3d Center => CommittedCenter;

    /// <summary>Occurs when a target collider begins overlapping this attachment.</summary>
    public event Action<LSCollider>? OnOverlapEnter
    {
        add => _history.Enter += value;
        remove => _history.Enter -= value;
    }

    /// <summary>Occurs each step a target collider overlaps this attachment, including the entry step.</summary>
    public event Action<LSCollider>? OnOverlapStay
    {
        add => _history.Stay += value;
        remove => _history.Stay -= value;
    }

    /// <summary>Occurs when a target collider leaves or the overlap is retired.</summary>
    /// <remarks>A target removed from the world is passed after its registration and host binding are cleared.</remarks>
    public event Action<LSCollider>? OnOverlapExit
    {
        add => _history.Exit += value;
        remove => _history.Exit -= value;
    }

    internal Vector3d CommittedCenter { get; private set; }
    internal SwiftList<LSCollider> Overlaps => _history.Current;

    /// <summary>Changes the attachment geometry and filter between fixed steps.</summary>
    /// <remarks>The next step samples the new configuration and compares it with the preceding overlaps.</remarks>
    public void Reconfigure(Vector3d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Body.Context.ThrowIfDisposed();
        Body.Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(!IsAttached, nameof(BodyColliderAttachment3D), "The collider attachment has been detached.");
        ValidateGeometry(localOffset, radius);
        _ = ResolveCenter(Body, localOffset, radius);
        RestoreConfiguration(localOffset, radius, targetLayers, CommittedCenter);
    }

    internal void RestoreConfiguration(Vector3d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers, Vector3d center)
    {
        LocalOffset = localOffset;
        Radius = radius;
        TargetLayers = targetLayers;
        CommittedCenter = center;
    }

    internal static void ValidateGeometry(Vector3d localOffset, Fixed64 radius)
    {
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));
        Fixed64 offsetReach = ColliderGeometryPolicy.RotatedReach(ColliderGeometryPolicy.Magnitude(localOffset), planar: false);
        ColliderGeometryPolicy.ValidateReach(ColliderGeometryPolicy.Add(offsetReach, radius), nameof(localOffset));
    }

    internal static bool IsCenterRepresentable(Vector3d center, Fixed64 radius)
    {
        Vector3d extent = new(radius, radius, radius);
        return Vector3d.TryAdd(center, extent, out _) && Vector3d.TrySubtract(center, extent, out _);
    }

    private static Vector3d ResolveCenter(SolidBody body, Vector3d localOffset, Fixed64 radius)
    {
        if (!body.Rotation.TryTransformPoint(body.Position3d, localOffset, out Vector3d center)
            || !IsCenterRepresentable(center, radius))
            throw new OverflowException("The collider attachment sphere lies outside the representable spatial domain.");
        return center;
    }

    LSCollider IColliderAttachment<LSCollider>.OwnerCollider => Body.Collider;
    ColliderAttachmentOverlaps<LSCollider> IColliderAttachment<LSCollider>.History => _history;
    Vector3d IColliderAttachmentRecord<Vector3d, LSCollider>.CommittedCenter => CommittedCenter;
    SwiftList<LSCollider> IColliderAttachmentRecord<Vector3d, LSCollider>.Overlaps => Overlaps;
    void IColliderAttachmentRecord<Vector3d, LSCollider>.RestoreConfiguration(
        Vector3d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers, Vector3d center) =>
        RestoreConfiguration(localOffset, radius, targetLayers, center);

    void IColliderAttachment<LSCollider>.PrepareOverlaps()
    {
        _nextCenter = ResolveCenter(Body, LocalOffset, Radius);
        Body.Context.Query3D.CollectAttachmentOverlaps(_nextCenter, Radius, TargetLayers, Body.Collider, _history.Pending);
    }

    void IColliderAttachment<LSCollider>.PublishOverlaps()
    {
        _history.Publish();
        CommittedCenter = _nextCenter;
    }

    void IColliderAttachment<LSCollider>.Forget() => Body.ForgetAttachment(this);
}
