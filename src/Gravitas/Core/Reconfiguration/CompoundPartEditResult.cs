//=======================================================================
// CompoundPartEditResult.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;
using Gravitas.Colliders;

namespace Gravitas;

/// <summary>Describes the outcome of a compound part edit and its post-commit notifications.</summary>
public readonly struct CompoundPartEditResult
{
    private readonly ColliderReconfigurationStatus? _status;

    internal CompoundPartEditResult(ColliderReconfigurationStatus status, CompoundPartId partId = default,
        ColliderReconfigurationBlocker blocker = default, Exception? notificationFailure = null)
    {
        _status = status;
        PartId = partId;
        Blocker = blocker;
        NotificationFailure = notificationFailure;
    }

    /// <summary>Gets the membership outcome. The default result is unchanged.</summary>
    public ColliderReconfigurationStatus Status => _status ?? ColliderReconfigurationStatus.Unchanged;

    /// <summary>Gets the ID added or removed by an applied edit, or the default ID otherwise.</summary>
    public CompoundPartId PartId { get; }

    /// <summary>Gets the dimension and registered root that blocked an append, if any.</summary>
    public ColliderReconfigurationBlocker Blocker { get; }

    /// <summary>Gets the contact or trigger exit callback failure after an applied edit, if any.</summary>
    /// <remarks>Multiple failures are combined into an <see cref="AggregateException"/>.</remarks>
    public Exception? NotificationFailure { get; }
}
