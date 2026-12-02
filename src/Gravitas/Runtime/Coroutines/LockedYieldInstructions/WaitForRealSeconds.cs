//=======================================================================
// WaitForRealSeconds.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Timing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;

namespace Gravitas.Support;

/// <summary>
/// A coroutine yield instruction that waits for a specified duration on the owning context's deterministic clock.
/// </summary>
/// <remarks>
/// Uses a wide timestamp deadline, preserving the requested duration across frame-rate
/// changes. Reading an instruction after context reset or disposal throws; reads never
/// consume time. An unrepresentable deadline throws during construction.
/// </remarks>
public readonly struct WaitForRealSeconds : ILockedYieldInstruction
{
    private readonly GravitasWorldContext _context;
    private readonly object _lifetime;
    private readonly ChronicleTimestamp _targetTime;

    /// <summary>
    /// Creates an instruction that waits for a nonnegative duration on the context's deterministic clock.
    /// </summary>
    /// <param name="context">World context that owns the runtime state used by this instance.</param>
    /// <param name="seconds">Duration in seconds of simulation time.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    /// <exception cref="System.ArgumentException">The duration is negative.</exception>
    /// <exception cref="System.OverflowException">The deadline exceeds the representable simulation timestamp.</exception>
    public WaitForRealSeconds(GravitasWorldContext context, Fixed64 seconds)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        ChronicleGuard.ThrowIfArgument(seconds < Fixed64.Zero, nameof(seconds), "Wait duration cannot be negative.");

        _context = context;
        _lifetime = context.CaptureClockLifetime();
        _targetTime = context.ElapsedTime + FixedChronicleTime.FromFixed64(seconds);
    }

    /// <inheritdoc />
    /// <value>The original clock owner. A default-initialized instruction has no bound context.</value>
    public GravitasWorldContext Context => _context;

    /// <inheritdoc />
    /// <value>True before the deadline in the captured clock lifetime. Reading does not advance the clock.</value>
    /// <exception cref="System.InvalidOperationException">The context has reset since this instruction was created.</exception>
    /// <exception cref="System.ObjectDisposedException">The context has been disposed.</exception>
    /// <exception cref="System.NullReferenceException">The instruction is the default struct value and has no bound context.</exception>
    public bool KeepWaiting
    {
        get
        {
            _context.ValidateClockLifetime(_lifetime);
            return _context.ElapsedTime < _targetTime;
        }
    }

    /// <summary>Gets the current yield value.</summary>
    /// <value>Always null.</value>
    public object? Current => null;

    /// <summary>Checks the deadline against the context clock.</summary>
    /// <returns>True while the deadline has yet to be reached.</returns>
    /// <exception cref="System.InvalidOperationException">The context has reset since this instruction was created.</exception>
    /// <exception cref="System.ObjectDisposedException">The context has been disposed.</exception>
    /// <exception cref="System.NullReferenceException">The instruction is the default struct value and has no bound context.</exception>
    public bool MoveNext() => KeepWaiting;

    /// <summary>Leaves the captured deadline unchanged.</summary>
    public void Reset() { }

    /// <summary>Leaves the captured deadline and clock unchanged.</summary>
    public void Dispose() { }
}
