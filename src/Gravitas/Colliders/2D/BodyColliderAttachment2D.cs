//=======================================================================
// BodyColliderAttachment2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.ExceptionServices;
using FixedMathSharp;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Colliders;

/// <summary>A circular, overlap-only collider attachment owned by a planar body.</summary>
/// <remarks>The body supplies position and rotation. The offset and radius use world units without host scale.</remarks>
public sealed class BodyColliderAttachment2D
{
    private SwiftList<ColliderLifetimeToken2D> _next = new();
    private Vector2d _nextCenter;

    internal BodyColliderAttachment2D(SolidBody2D body, int id, Vector2d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Body = body;
        Id = id;
        RestoreConfiguration(localOffset, radius, targetLayers, ResolveCenter(body, localOffset, radius));
        IsAttached = true;
    }

    /// <summary>Gets the body that owns this attachment.</summary>
    public SolidBody2D Body { get; }

    /// <summary>Gets the host-assigned identity, unique within one body lifetime.</summary>
    public int Id { get; }

    /// <summary>Gets whether this handle remains attached to its body.</summary>
    public bool IsAttached { get; private set; }

    /// <summary>Gets the offset from the body origin in its planar rigid frame.</summary>
    public Vector2d LocalOffset { get; private set; }

    /// <summary>Gets the overlap circle's radius in world units.</summary>
    public Fixed64 Radius { get; private set; }

    /// <summary>Gets the include mask for target collider layers.</summary>
    public PhysicsLayerMask TargetLayers { get; private set; }

    /// <summary>Gets the world center sampled when attached or during the most recent physics step.</summary>
    public Vector2d Center => CommittedCenter;

    /// <summary>Occurs when a target collider begins overlapping this attachment.</summary>
    public event Action<LSCollider2D>? OnOverlapEnter;

    /// <summary>Occurs each step a target collider overlaps this attachment, including the entry step.</summary>
    public event Action<LSCollider2D>? OnOverlapStay;

    /// <summary>Occurs when a target collider leaves or the overlap is retired.</summary>
    /// <remarks>A target removed from the world is passed after its registration and host binding are cleared.</remarks>
    public event Action<LSCollider2D>? OnOverlapExit;

    internal Vector2d CommittedCenter { get; private set; }
    internal SwiftList<ColliderLifetimeToken2D> Overlaps { get; private set; } = new();

    /// <summary>Changes the attachment geometry and filter between fixed steps.</summary>
    /// <remarks>The next step samples the new configuration and compares it with the preceding overlaps.</remarks>
    public void Reconfigure(Vector2d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers)
    {
        Body.Context.ThrowIfDisposed();
        Body.Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(!IsAttached, nameof(BodyColliderAttachment2D), "The collider attachment has been detached.");
        ValidateGeometry(localOffset, radius);
        _ = ResolveCenter(Body, localOffset, radius);
        RestoreConfiguration(localOffset, radius, targetLayers, CommittedCenter);
    }

    internal void RestoreConfiguration(Vector2d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers, Vector2d center)
    {
        LocalOffset = localOffset;
        Radius = radius;
        TargetLayers = targetLayers;
        CommittedCenter = center;
    }

    internal static void ValidateGeometry(Vector2d localOffset, Fixed64 radius)
    {
        ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));
        Fixed64 offsetReach = ColliderGeometryPolicy.RotatedReach(ColliderGeometryPolicy.Magnitude(localOffset), planar: true);
        ColliderGeometryPolicy.ValidateReach(ColliderGeometryPolicy.Add(offsetReach, radius), nameof(localOffset));
    }

    internal static bool IsCenterRepresentable(Vector2d center, Fixed64 radius)
    {
        Vector2d extent = new(radius, radius);
        return Vector2d.TryAdd(center, extent, out _) && Vector2d.TrySubtract(center, extent, out _);
    }

    private static Vector2d ResolveCenter(SolidBody2D body, Vector2d localOffset, Fixed64 radius)
    {
        if (!Vector2d.TryTransformPoint(body.Position, localOffset, body.Rotation, out Vector2d center)
            || !IsCenterRepresentable(center, radius))
            throw new OverflowException("The collider attachment circle lies outside the representable planar domain.");
        return center;
    }

    internal static int CompareTargets(LSCollider2D first, LSCollider2D second) =>
        default(ReplayOrderComparer<LSCollider2D>).Compare(first, second);

    internal void PrepareOverlaps()
    {
        _nextCenter = ResolveCenter(Body, LocalOffset, Radius);
        Body.Context.Query2D.CollectAttachmentOverlaps(_nextCenter, Radius, TargetLayers, Body.Collider, _next);
    }

    internal void PublishOverlaps()
    {
        (Overlaps, _next) = (_next, Overlaps);
        CommittedCenter = _nextCenter;
    }

    internal void NotifyOverlaps(ref ExceptionDispatchInfo? failure)
    {
        int current = 0, previous = 0;
        while (current < Overlaps.Count && previous < _next.Count)
        {
            LSCollider2D target = Overlaps[current].Collider;
            LSCollider2D oldTarget = _next[previous].Collider;
            int order = CompareTargets(target, oldTarget);
            if (order < 0)
            {
                NotifyEnterAndStay(target, ref failure);
                current++;
            }
            else if (order > 0)
            {
                Notify(OnOverlapExit, oldTarget, ref failure);
                previous++;
            }
            else
            {
                Notify(OnOverlapStay, target, ref failure);
                previous++;
                current++;
            }
        }
        while (current < Overlaps.Count)
            NotifyEnterAndStay(Overlaps[current++].Collider, ref failure);
        while (previous < _next.Count)
            Notify(OnOverlapExit, _next[previous++].Collider, ref failure);
        _next.Clear();
    }

    internal void RemoveTarget(LSCollider2D target, ref ExceptionDispatchInfo? failure)
    {
        for (int i = 0; i < Overlaps.Count; i++)
        {
            if (!ReferenceEquals(Overlaps[i].Collider, target)) continue;
            Overlaps.RemoveAt(i);
            Notify(OnOverlapExit, target, ref failure);
            break;
        }
    }

    internal void Retire(bool notify, ref ExceptionDispatchInfo? failure)
    {
        IsAttached = false;
        if (notify)
            for (int i = 0; i < Overlaps.Count; i++)
                Notify(OnOverlapExit, Overlaps[i].Collider, ref failure);
        Overlaps.Clear();
        _next.Clear();
        OnOverlapEnter = OnOverlapStay = OnOverlapExit = null;
    }

    private void NotifyEnterAndStay(LSCollider2D target, ref ExceptionDispatchInfo? failure)
    {
        Notify(OnOverlapEnter, target, ref failure);
        Notify(OnOverlapStay, target, ref failure);
    }

    private static void Notify(Action<LSCollider2D>? callback, LSCollider2D target, ref ExceptionDispatchInfo? failure)
    {
        try { callback?.Invoke(target); }
        catch (Exception exception) { failure ??= ExceptionDispatchInfo.Capture(exception); }
    }
}
