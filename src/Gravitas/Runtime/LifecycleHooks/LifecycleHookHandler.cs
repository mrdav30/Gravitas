//=======================================================================
// LifecycleHookHandler.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using SwiftCollections;

namespace Gravitas.Support;

/// <summary>
/// Provides functionality to register, unregister, and invoke lifecycle hooks in a thread-safe manner.
/// </summary>
public class LifecycleHookHandler
{
    private readonly object _lifecycleHookLock = new();

    /// <summary>Registers a callback in the supplied lifecycle hook list.</summary>
    /// <param name="hooks">The list of hooks to register the new hook with.</param>
    /// <param name="owner">The owner of the hook, used to identify and manage the hook.</param>
    /// <param name="order">The order in which the hook should be executed relative to other hooks.</param>
    /// <param name="callback">The callback to invoke when the hook is executed.</param>
    /// <returns>A handle that removes this registration from <paramref name="hooks"/> when disposed. Disposal has no effect if that entry is absent.</returns>
    /// <exception cref="ArgumentException">Thrown if the owner is null or whitespace.</exception>
    /// <exception cref="InvalidOperationException">Thrown if a hook with the same owner is already registered.</exception>
    /// <remarks>Registered hooks sort by ascending order, then by ordinal owner name. An owner can be registered again after removal, even while its previous handle is held.</remarks>
    /// <exception cref="System.ArgumentNullException">The callback is null.</exception>
    public IDisposable RegisterHook(
        SwiftList<OrderedLifecycleHook> hooks,
        string owner,
        int order,
        Action callback)
    {
        if (string.IsNullOrWhiteSpace(owner))
            throw new ArgumentException("Lifecycle hook owner cannot be null or whitespace.", nameof(owner));

        ChronicleGuard.ThrowIfNull(callback, nameof(callback));

        WeakReference<OrderedLifecycleHook> registeredHook;
        lock (_lifecycleHookLock)
        {
            for (int i = 0; i < hooks.Count; i++)
            {
                if (hooks[i].Owner == owner)
                    throw new InvalidOperationException($"Lifecycle hook '{owner}' is already registered.");
            }

            var hook = new OrderedLifecycleHook(owner, order, callback);
            hooks.Add(hook);
            hooks.SortInPlace(CompareHook());

            // The list owns the callback. A stale handle must not keep it alive after removal.
            registeredHook = new WeakReference<OrderedLifecycleHook>(hook);
        }

        return new LifecycleHookRegistration(() =>
        {
            lock (_lifecycleHookLock)
            {
                if (registeredHook.TryGetTarget(out var entry))
                    hooks.Remove(entry);
            }
        });
    }

    /// <summary>
    /// Unregisters a lifecycle hook based on the specified owner.
    /// </summary>
    /// <param name="hooks">The list of hooks to unregister the hook from.</param>
    /// <param name="owner">The owner of the hook to unregister.</param>
    /// <remarks>Removing the current registration frees its owner name for reuse. Its disposal handle can safely be disposed later.</remarks>
    public void UnregisterHook(SwiftList<OrderedLifecycleHook> hooks, string owner)
    {
        lock (_lifecycleHookLock)
        {
            hooks.RemoveAll(hook => hook.Owner == owner);
        }
    }

    /// <summary>
    /// Invokes all registered lifecycle hooks in the current list order.
    /// </summary>
    /// <param name="hooks">The list of hooks to invoke.</param>
    /// <remarks>Invocation snapshots the list before calling user code. Edits made by a callback affect subsequent invocations. A callback exception propagates and stops the current pass.</remarks>
    public void InvokeHooks(SwiftList<OrderedLifecycleHook> hooks)
    {
        OrderedLifecycleHook[] snapshot;
        lock (_lifecycleHookLock)
        {
            snapshot = hooks.ToArray();
        }

        for (int i = 0; i < snapshot.Length; i++)
            snapshot[i].Callback();
    }

    private static Comparer<OrderedLifecycleHook> CompareHook()
    {
        return Comparer<OrderedLifecycleHook>.Create((left, right) =>
        {
            int orderCompare = left.Order.CompareTo(right.Order);
            if (orderCompare != 0)
                return orderCompare;

            return StringComparer.Ordinal.Compare(left.Owner, right.Owner);
        });
    }
}
