//=======================================================================
// GravitasQuery2DService.Sweep.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>
/// Owns pure 2D swept-circle query behavior for one <see cref="GravitasWorldContext"/>.
/// </content>
public sealed partial class GravitasQuery2DService
{
    /// <summary>
    /// Finds the closest pure 2D collider hit by sweeping a circle from <paramref name="start"/> to <paramref name="end"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    public bool SweepCircle(Vector2d start, Vector2d end, Fixed64 radius, out Physics2DHit hit)
    {
        return SweepCircle(start, end, radius, PhysicsLayerMask.All, out hit);
    }

    /// <summary>
    /// Finds the closest pure 2D collider on an included layer hit by sweeping a circle.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="hit">Closest matching hit when the query succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    public bool SweepCircle(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        out Physics2DHit hit,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepCircleCore(start, end, radius, layerMask, out hit, excludedCollider, includeTriggers, groundingBody: null);
    }

    internal bool SweepCircleForGrounding(
        Vector2d start, Vector2d end, Fixed64 radius, SolidBody2D body, out Physics2DHit hit)
    {
        return SweepCircleCore(start, end, radius, _context.Settings.GroundCheckLayerMask,
            out hit, body.Collider, includeTriggers: false, body);
    }

    private bool SweepCircleCore(
        Vector2d start, Vector2d end, Fixed64 radius, PhysicsLayerMask layerMask,
        out Physics2DHit hit, LSCollider2D? excludedCollider, bool includeTriggers, SolidBody2D? groundingBody)
    {
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "2D sweep radius must be greater than zero.");
        if (groundingBody is null)
            ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon)
        {
            LastQueryCandidateCount = 0;
            hit = default;
            return false;
        }

        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextRaycastVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                CreateSweepMin(start, end, radius),
                CreateSweepMax(start, end, radius),
                layerMask,
                queryVersion,
                raycastQuery: true,
                _queryCandidates,
                staticStyleOnly: groundingBody is not null);

            LastQueryCandidateCount = _queryCandidates.Count;
            bool found = false;
            Physics2DHit closest = default;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                LSCollider2D collider = _queryCandidates[i];
                // Reduce compound parts before body policy; a rejected owner cannot
                // contribute a later part just because that part has a support normal.
                if (!IsEligibleSweepCandidate(collider, excludedCollider, includeTriggers)
                    || !QueryDetection2D.TrySweepCircle(start, end, segment, segmentLength, radius, collider, out Physics2DHit candidate)
                    || !PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, closest, groundingBody is not null)
                    || (groundingBody is not null && !groundingBody.IsValidGroundHit(candidate)))
                {
                    continue;
                }

                closest = candidate;
                found = true;
            }

            hit = closest;
            return found;
        }
        finally
        {
            EndQuery();
        }
    }

    /// <summary>
    /// Writes all pure 2D colliders hit by sweeping a circle into <paramref name="results"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentException">The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int SweepCircleAll(Vector2d start, Vector2d end, Fixed64 radius, SwiftList<Physics2DHit> results)
    {
        return SweepCircleAll(start, end, radius, PhysicsLayerMask.All, results);
    }

    /// <summary>
    /// Writes all pure 2D colliders on included layers hit by sweeping a circle into <paramref name="results"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Positive circle radius in world units. The effective source reach may be at most 4,096.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentException">The radius must be positive and the effective source reach must be at most 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int SweepCircleAll(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepCircleAllCore(
            start,
            end,
            radius,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: false);
    }

    internal int SweepCircleAgainstStaticAll(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results,
        LSCollider2D? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepCircleAllCore(
            start,
            end,
            radius,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: true);
    }

    private int SweepCircleAllCore(
        Vector2d start,
        Vector2d end,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics2DHit> results,
        LSCollider2D? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        ChronicleGuard.ThrowIfArgument(radius <= Fixed64.Zero, nameof(radius), "2D sweep radius must be greater than zero.");
        if (!staticTargetsOnly)
            ColliderGeometryPolicy.ValidateReach(radius, nameof(radius));

        results.Clear();
        if (!Vector2d.TrySubtract(end, start, out Vector2d segment)
            || !Vector2d.TryGetMagnitude(segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon)
        {
            LastQueryCandidateCount = 0;
            return 0;
        }

        try
        {
            EnsureCandidateCapacity();
            uint queryVersion = NextRaycastVersion();
            _context.Collisions2D.CollectBoundsCandidates(
                CreateSweepMin(start, end, radius),
                CreateSweepMax(start, end, radius),
                layerMask,
                queryVersion,
                raycastQuery: true,
                _queryCandidates,
                staticStyleOnly: staticTargetsOnly);

            LastQueryCandidateCount = _queryCandidates.Count;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                LSCollider2D collider = _queryCandidates[i];
                if (IsEligibleSweepCandidate(collider, excludedCollider, includeTriggers)
                    && QueryDetection2D.TrySweepCircle(start, end, segment, segmentLength, radius, collider, out Physics2DHit hit))
                {
                    results.Add(hit);
                }
            }

            Physics2DHitSorter.SortByDistance(results);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

}
