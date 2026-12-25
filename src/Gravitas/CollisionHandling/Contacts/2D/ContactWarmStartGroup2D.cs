//=======================================================================
// ContactWarmStartGroup2D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Two inline warm-start rows belonging to one planar surface region.
/// </summary>
internal struct ContactWarmStartGroup2D
{
    internal ContactGroupKey Key;

    // Planar rows need one tangent. Expand to the shared impulse only on read
    // so the solver and replay writer still see zero for the spatial fields.
    private (ulong Id, Fixed64 Normal, Fixed64 Tangent) _first, _second;

    public int Count { get; private set; }

    public void Set(ulong contactId, Fixed64 normalImpulse, Fixed64 tangentImpulse)
    {
        if (Count == 0 || _first.Id == contactId)
        {
            _first = (contactId, normalImpulse, tangentImpulse);
            if (Count == 0)
                Count = 1;
            return;
        }

        // A third distinct contact replaces the second row, preserving the first.
        _second = (contactId, normalImpulse, tangentImpulse);
        Count = 2;
    }

    public bool TryGet(ulong contactId, out ContactWarmStartImpulse impulse)
    {
        for (int i = 0; i < Count; i++)
        {
            if (GetContactId(i) != contactId)
                continue;

            impulse = GetImpulseUnchecked(i);
            return true;
        }

        impulse = default;
        return false;
    }

    public bool Remove(ulong contactId)
    {
        if (Count == 0)
            return false;

        if (_first.Id == contactId)
            _first = _second;
        else if (Count < 2 || _second.Id != contactId)
            return false;

        _second = default;
        Count--;
        return true;
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ulong GetContactId(int index) => index == 0 ? _first.Id : _second.Id;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal ContactWarmStartImpulse GetImpulseUnchecked(int index)
    {
        var row = index == 0 ? _first : _second;
        return new ContactWarmStartImpulse(row.Normal, row.Tangent);
    }
}
