//=======================================================================
// PhysicsHitSelectionPolicy.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;

namespace Gravitas.Queries;

/// <summary>
/// Selects the best accepted hit using the ordering rules for each query dimension.
/// </summary>
internal static class PhysicsHitSelectionPolicy
{
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool ShouldReplace(Physics2DHit candidate, bool found, Physics2DHit current, bool grounding = false) =>
        !found || (grounding ? SupportComesBefore(candidate, current) : Physics2DHitSorter.ComesBefore(candidate, current));

    // Physical support must agree after temporary colliders have recycled their IDs.
    // Ordinary geometry queries still use the public collider ID tie break.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool SupportComesBefore(Physics2DHit candidate, Physics2DHit current) =>
        candidate.Distance != current.Distance
            ? candidate.Distance < current.Distance
            : default(ReplayOrderComparer<LSCollider2D>).Compare(candidate.Collider, current.Collider) < 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool ShouldReplace(Physics3DHit candidate, bool found, Physics3DHit current) =>
        !found || Physics3DHitSorter.ComesBefore(candidate, current);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool ShouldReplace(PhysicsMixedHit candidate, bool found, PhysicsMixedHit current) =>
        !found || PhysicsMixedHitSorter.ComesBefore(candidate, current);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool ShouldReplaceDistance(Fixed64 candidateDistance, bool found, Fixed64 currentDistance) =>
        !found || candidateDistance < currentDistance;
}
