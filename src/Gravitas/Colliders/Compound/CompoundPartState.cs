//=======================================================================
// CompoundPartState.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using Chronicler;

namespace Gravitas.Colliders;

/// <summary>Records the authored membership and ID allocator for one 3D compound.</summary>
/// <remarks>Use Chronicler to save this state alongside the compound's persistent owner key and body record.</remarks>
public sealed class CompoundPartState : IRecordable
{
    private const int CurrentVersion = 1;
    private CompoundPartStateEntry[]? _entries;

    /// <summary>Creates an empty shell for loading a captured membership record.</summary>
    public CompoundPartState()
    {
    }

    internal CompoundPartState(CompoundColliderPart[] parts, ulong[] partSerials, ulong lastIssuedPartSerial)
    {
        Version = CurrentVersion;
        LastIssuedPartSerial = lastIssuedPartSerial;
        var entries = new CompoundPartStateEntry[parts.Length];
        for (int i = 0; i < entries.Length; i++)
            entries[i] = CompoundPartStateEntry.Capture(parts[i], partSerials[i]);
        _entries = entries;
    }

    /// <summary>Gets the recorded compound membership schema version, or zero for an empty shell.</summary>
    public int Version { get; private set; }

    /// <summary>Gets the number of parts in this checkpoint.</summary>
    public int PartCount => _entries?.Length ?? 0;

    /// <summary>Gets the allocator high water mark, including serials of parts already removed.</summary>
    public ulong LastIssuedPartSerial { get; private set; }

    /// <inheritdoc />
    public void RecordData(IChronicler chronicler)
    {
        int version = Version;
        ulong lastIssued = LastIssuedPartSerial;
        CompoundPartStateEntry[]? entries = _entries;
        RecordValues.Look(chronicler, ref version, "CompoundPartStateVersion");
        RecordValues.Look(chronicler, ref lastIssued, "LastIssuedPartSerial");
        RecordValues.Look(chronicler, ref entries, "Parts");
        if (chronicler.Mode == SerializationMode.Loading)
        {
            Version = version;
            LastIssuedPartSerial = lastIssued;
            _entries = entries;
        }
    }

    internal void RestoreMembership(out CompoundColliderPart[] parts, out ulong[] partSerials)
    {
        ChronicleGuard.ThrowIfArgument(Version != CurrentVersion,
            nameof(Version), "The checkpoint's compound membership version is unsupported.");
        CompoundPartStateEntry[]? entries = _entries;
        ChronicleGuard.ThrowIfArgument(entries is not { Length: > 0 },
            nameof(PartCount), "A compound membership checkpoint must contain at least one part.");

        parts = new CompoundColliderPart[entries.Length];
        partSerials = new ulong[entries.Length];
        ulong previous = 0;
        for (int i = 0; i < entries.Length; i++)
        {
            ref readonly CompoundPartStateEntry entry = ref entries[i];
            ulong serial = entry.Serial;
            ChronicleGuard.ThrowIfArgument(serial <= previous || serial > LastIssuedPartSerial,
                nameof(LastIssuedPartSerial), "Checkpoint part IDs must increase from a positive serial and fit the allocator state.");
            partSerials[i] = serial;
            previous = serial;
            parts[i] = entry.RestorePart();
        }
    }
}
