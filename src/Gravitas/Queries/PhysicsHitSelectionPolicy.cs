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

    // Negative favors the candidate. A tie leaves distance and live order to decide.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static int PreferSupport(Fixed64 candidateDot, Fixed64 currentDot, Fixed64 preferredNormalDot) =>
        (currentDot >= preferredNormalDot).CompareTo(candidateDot >= preferredNormalDot);

    // Physical support must agree after temporary colliders have recycled their IDs.
    // Ordinary geometry queries still use the public collider ID tie break.
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool SupportComesBefore(Physics2DHit candidate, Physics2DHit current) =>
        SupportComesBefore(candidate.Distance, candidate.Collider, current.Distance, current.Collider);

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool SupportComesBefore<T>(Fixed64 distance, T? collider, Fixed64 currentDistance, T? current)
        where T : class, IPhysicsColliderRegistryItem =>
        distance != currentDistance
            ? distance < currentDistance
            : default(ReplayOrderComparer<T>).Compare(collider, current) < 0;

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool IsSupportTarget(bool isTrigger, PhysicsMobilityType? motionType) =>
        !isTrigger && motionType != PhysicsMobilityType.Dynamic;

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
