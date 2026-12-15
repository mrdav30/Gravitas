//=======================================================================
// ColliderAttachmentOverlaps.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.ExceptionServices;
using Gravitas.Colliders;
using SwiftCollections;

namespace Gravitas;

/// <summary>Retains and dispatches the registered targets of one overlap attachment.</summary>
internal sealed class ColliderAttachmentOverlaps<TCollider> where TCollider : class, IPhysicsColliderRegistryItem
{
    // Unregistration removes the target synchronously before its shell can be reused.
    internal SwiftList<TCollider> Current { get; private set; } = new();
    internal SwiftList<TCollider> Pending { get; private set; } = new();
    internal bool IsAttached { get; private set; } = true;
    internal event Action<TCollider>? Enter;
    internal event Action<TCollider>? Stay;
    internal event Action<TCollider>? Exit;

    internal void Publish() => (Current, Pending) = (Pending, Current);

    internal void NotifyChanges(ref ExceptionDispatchInfo? failure)
    {
        int current = 0, previous = 0;
        while (current < Current.Count && previous < Pending.Count)
        {
            TCollider target = Current[current];
            TCollider oldTarget = Pending[previous];
            int order = default(ReplayOrderComparer<TCollider>).Compare(target, oldTarget);
            if (order < 0)
            {
                NotifyEnterAndStay(target, ref failure);
                current++;
            }
            else if (order > 0)
            {
                Notify(Exit, oldTarget, ref failure);
                previous++;
            }
            else
            {
                Notify(Stay, target, ref failure);
                previous++;
                current++;
            }
        }
        while (current < Current.Count)
            NotifyEnterAndStay(Current[current++], ref failure);
        while (previous < Pending.Count)
            Notify(Exit, Pending[previous++], ref failure);
        Pending.Clear();
    }

    internal void RemoveTarget(TCollider target, ref ExceptionDispatchInfo? failure)
    {
        for (int i = 0; i < Current.Count; i++)
        {
            if (!ReferenceEquals(Current[i], target)) continue;
            Current.RemoveAt(i);
            Notify(Exit, target, ref failure);
            break;
        }
    }

    internal void Retire(bool notify, ref ExceptionDispatchInfo? failure)
    {
        IsAttached = false;
        if (notify)
            for (int i = 0; i < Current.Count; i++)
                Notify(Exit, Current[i], ref failure);
        Current.Clear();
        Pending.Clear();
        Enter = Stay = Exit = null;
    }

    private void NotifyEnterAndStay(TCollider target, ref ExceptionDispatchInfo? failure)
    {
        Notify(Enter, target, ref failure);
        Notify(Stay, target, ref failure);
    }

    private static void Notify(Action<TCollider>? callback, TCollider target, ref ExceptionDispatchInfo? failure)
    {
        try { callback?.Invoke(target); }
        catch (Exception exception) { failure ??= ExceptionDispatchInfo.Capture(exception); }
    }
}
