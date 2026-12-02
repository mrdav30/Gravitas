//=======================================================================
// WaitForNextSimulate.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Support;

/// <summary>
/// A coroutine yield instruction that waits until the next Gravitas simulation frame.
/// </summary>
/// <remarks>
/// Uses a checked deadline in the context's current clock lifetime. Reading an
/// instruction after context reset or disposal throws; reads never consume frames.
/// </remarks>
public readonly struct WaitForNextSimulate : ILockedYieldInstruction
{
    private readonly GravitasWorldContext _context;
    private readonly object _lifetime;
    private readonly long _deadlineFrame;

    /// <summary>
    /// Creates an instruction that waits until the context advances to another simulation frame.
    /// </summary>
    /// <param name="context">World context that owns the runtime state used by this instance.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    /// <exception cref="System.OverflowException">The context frame counter is already at its maximum.</exception>
    public WaitForNextSimulate(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));

        _context = context;
        _lifetime = context.CaptureClockLifetime();
        _deadlineFrame = context.GetDeadlineFrame(1);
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
            return _context.FrameCount < _deadlineFrame;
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
