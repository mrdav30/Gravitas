//=======================================================================
// CompoundPartMembership.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license and copyright details.
//=======================================================================

using System;

namespace Gravitas.Colliders;

// Parts, child colliders, and live serials share source order. Serial order
// stays strictly increasing when a slot is compacted or a new part is appended.
internal readonly struct CompoundPartMembership<TPart, TCollider> where TCollider : class
{
    internal CompoundPartMembership(TPart[] parts, ulong[]? restoredSerials, ulong restoredLastSerial)
    {
        // The checkpoint rebuilt both arrays for this compound; authored input
        // belongs to the caller and must be copied.
        Parts = restoredSerials == null ? (TPart[])parts.Clone() : parts;
        Colliders = new TCollider[parts.Length];
        if (restoredSerials != null)
        {
            Serials = restoredSerials;
            LastIssuedSerial = restoredLastSerial;
            return;
        }

        Serials = new ulong[parts.Length];
        LastIssuedSerial = (ulong)parts.Length;
        for (int i = 0; i < Serials.Length; i++)
            Serials[i] = (ulong)i + 1;
    }

    internal CompoundPartMembership(
        in CompoundPartMembership<TPart, TCollider> owner, int index, in TPart part, TCollider? appendedCollider)
    {
        int count = owner.Parts.Length + (appendedCollider == null ? -1 : 1);
        Parts = new TPart[count];
        Colliders = new TCollider[count];
        Serials = new ulong[count];
        LastIssuedSerial = owner.LastIssuedSerial;
        owner.Parts.AsSpan(0, index).CopyTo(Parts);
        owner.Colliders.AsSpan(0, index).CopyTo(Colliders);
        owner.Serials.AsSpan(0, index).CopyTo(Serials);
        if (appendedCollider != null)
        {
            LastIssuedSerial = checked(LastIssuedSerial + 1);
            Parts[^1] = part;
            Colliders[^1] = appendedCollider;
            Serials[^1] = LastIssuedSerial;
        }
        else
        {
            owner.Parts.AsSpan(index + 1).CopyTo(Parts.AsSpan(index));
            owner.Colliders.AsSpan(index + 1).CopyTo(Colliders.AsSpan(index));
            owner.Serials.AsSpan(index + 1).CopyTo(Serials.AsSpan(index));
        }
    }

    internal TPart[] Parts { get; }

    internal TCollider[] Colliders { get; }

    internal ulong[] Serials { get; }

    internal ulong LastIssuedSerial { get; }

    internal CompoundPartId GetPartIdAt(int index)
    {
        ChronicleGuard.ThrowIfElementIndexInvalid(index, Serials.Length);
        return new CompoundPartId(Serials[index]);
    }

    internal bool TryGetPartIndex(CompoundPartId partId, out int index)
    {
        index = Array.BinarySearch(Serials, partId.Serial);
        if (index >= 0)
            return true;
        index = -1;
        return false;
    }
}
