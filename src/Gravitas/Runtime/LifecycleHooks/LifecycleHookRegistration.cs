//=======================================================================
// LifecycleHookRegistration.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;

namespace Gravitas.Support;

/// <summary>
/// Represents a registration for a lifecycle hook, allowing it to be unregistered when disposed.
/// </summary>
public sealed class LifecycleHookRegistration : IDisposable
{
    private Action? _dispose;

    /// <summary>
    /// Initializes a new instance of the LifecycleHookRegistration class with the specified dispose action.
    /// </summary>
    /// <param name="dispose">The action to execute when the registration is disposed.</param>
    public LifecycleHookRegistration(Action dispose) => _dispose = dispose;

    /// <summary>Runs the stored removal action once on successive calls.</summary>
    public void Dispose()
    {
        Action? dispose = _dispose;
        if (dispose == null)
            return;

        _dispose = null;
        dispose();
    }
}
