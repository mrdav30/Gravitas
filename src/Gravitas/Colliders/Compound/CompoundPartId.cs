//=======================================================================
// CompoundPartId.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace Gravitas.Colliders;

/// <summary>Identifies a part within one logical compound collider.</summary>
/// <remarks>Store the compound's persistent owner key alongside the ID. The default value denotes no part.</remarks>
public readonly struct CompoundPartId : IEquatable<CompoundPartId>
{
    /// <summary>Reconstructs an ID from its saved serial.</summary>
    /// <param name="serial">The serial issued by the same logical compound. Zero denotes no part.</param>
    public CompoundPartId(ulong serial) => Serial = serial;

    /// <summary>Gets the owner-scoped serial for persistence.</summary>
    public ulong Serial { get; }

    /// <inheritdoc />
    public bool Equals(CompoundPartId other) => Serial == other.Serial;

    /// <inheritdoc />
    public override bool Equals(object? obj) => obj is CompoundPartId other && Equals(other);

    /// <inheritdoc />
    public override int GetHashCode() => Serial.GetHashCode();

    /// <summary>Tests whether two IDs have the same serial.</summary>
    public static bool operator ==(CompoundPartId left, CompoundPartId right) => left.Equals(right);

    /// <summary>Tests whether two IDs have different serials.</summary>
    public static bool operator !=(CompoundPartId left, CompoundPartId right) => !left.Equals(right);

    internal static void ValidateCheckpointSerial(ulong serial, ulong previous, ulong lastIssued) =>
        ChronicleGuard.ThrowIfArgument(serial <= previous || serial > lastIssued,
            nameof(CompoundPartState.LastIssuedPartSerial), "Checkpoint part IDs must increase from a positive serial and fit the allocator state.");
}
