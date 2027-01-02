//=======================================================================
// ContinuousCollisionRecoil.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using SwiftCollections;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Retains the velocity immediately before each distinct hit on a stationary
/// tail. The body owns the latest velocity. An earlier replacement supersedes
/// later receiver states just as it would on a moving trajectory.
/// </summary>
internal struct ContinuousCollisionRecoil<TLinear, TAngular>
    where TLinear : struct
    where TAngular : struct
{
    private SwiftList<(Fixed64 Time, TLinear Linear, TAngular Angular)>? _before;

    internal void Clear() => _before?.FastClear();

    internal (TLinear Linear, TAngular Angular) Sample(Fixed64 time, TLinear linear, TAngular angular)
    {
        // Search backward because most hits follow the previous hit. Equal
        // times see all impulses already committed in deterministic body order.
        for (int i = (_before?.Count ?? 0) - 1; i >= 0; i--)
        {
            var entry = _before![i];
            if (entry.Time <= time)
                break;

            (linear, angular) = (entry.Linear, entry.Angular);
        }
        return (linear, angular);
    }

    internal void Record(Fixed64 time, TLinear linear, TAngular angular)
    {
        _before ??= new(2);
        while (_before.Count > 0)
        {
            var entry = _before[_before.Count - 1];
            if (entry.Time == time)
                return;
            if (entry.Time < time)
                break;

            (linear, angular) = (entry.Linear, entry.Angular);
            _before.RemoveAt(_before.Count - 1);
        }
        _before.Add((time, linear, angular));
    }
}
