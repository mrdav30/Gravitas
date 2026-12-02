//=======================================================================
// GravitasQuery2DService.SupportQuery.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;

namespace Gravitas.Queries;

/// <content>Finds planar support for a registered collider under the physical collision filtering rules.</content>
public sealed partial class GravitasQuery2DService
{
    /// <summary>Finds the nearest eligible physical support at a stable between-frame boundary.</summary>
    /// <remarks>
    /// Excludes triggers, dynamic carriers, and pairs disabled by physical filters.
    /// Filters compound parts before selecting the nearest surface. Candidate storage may grow;
    /// this synchronous operation has no caller work ceiling. All non-Found results clear support.
    /// </remarks>
    /// <param name="request">Support probe describing the source, sweep and eligibility filters.</param>
    /// <param name="support">Support result, usable only when the completed probe finds a qualifying surface.</param>
    /// <returns>Found for qualifying support, NoSupport for a completed miss, or the reason the probe could not finish.</returns>
    /// <exception cref="System.ArgumentNullException">The request has no source collider.</exception>
    /// <exception cref="System.ArgumentException">The source is inactive or is not registered with this context.</exception>
    public Physics2DSupportQueryStatus QuerySupport(in Physics2DSupportQuery request, out Physics2DSupportHit support)
    {
        support = default;
        LastQueryCandidateCount = 0;
        ValidateSupportSource(request);
        if (!_context.RefreshQueryPartitions())
            return Physics2DSupportQueryStatus.WorldNotReady;

        if (!TryGetSupportBounds(request, out var end, out var min, out var max))
            return Physics2DSupportQueryStatus.Unrepresentable;

        try
        {
            EnsureCandidateCapacity();
            _context.Collisions2D.CollectBoundsCandidates(min, max, request.Layers,
                NextRaycastVersion(), raycastQuery: true, _queryCandidates);
            LastQueryCandidateCount = _queryCandidates.Count;
            bool found = false;
            Physics2DHit closest = default;
            for (int i = 0; i < _queryCandidates.Count; i++)
            {
                LSCollider2D collider = _queryCandidates[i];
                if (!IsSupportCandidate(request, collider)
                    || !_context.Physics2D.RequireCollisionPair(request.Source, collider)
                    || !QueryDetection2D.TryFindSupport(request, end, collider, out Physics2DHit candidate)
                    || !PhysicsHitSelectionPolicy.ShouldReplace(candidate, found, closest))
                    continue;
                closest = candidate;
                found = true;
            }
            if (!found)
                return Physics2DSupportQueryStatus.NoSupport;
            support = new Physics2DSupportHit(closest, _context.FrameCount);
            return Physics2DSupportQueryStatus.Found;
        }
        finally
        {
            EndQuery();
        }
    }

    private void ValidateSupportSource(in Physics2DSupportQuery request)
    {
        ChronicleGuard.ThrowIfNull(request.Source, nameof(request));
        ChronicleGuard.ThrowIfArgument(!request.Source.IsActive
            || !_context.Physics2D.TryGetColliderById(request.Source.Id, out var registered)
            || !ReferenceEquals(registered, request.Source), nameof(request),
            "Support source must be an active collider registered in this context.");
    }

    private static bool IsSupportCandidate(in Physics2DSupportQuery request, LSCollider2D collider) =>
        !ReferenceEquals(collider, request.Source) && !collider.IsTrigger
        && collider.Body?.MotionType != PhysicsMobilityType.Dynamic;

    private static bool TryGetSupportBounds(in Physics2DSupportQuery request,
        out Vector2d end, out Vector2d min, out Vector2d max)
    {
        end = min = max = default;
        Vector2d direction = -request.Up;
        if (!Fixed64.TryMultiplyAdd(direction.X, request.Distance, request.Center.X, out Fixed64 endX)
            || !Fixed64.TryMultiplyAdd(direction.Y, request.Distance, request.Center.Y, out Fixed64 endY))
            return false;
        end = new(endX, endY);
        Vector2d padding = new(request.Radius, request.Radius);
        Vector2d centerMin = new(FixedMath.Min(request.Center.X, end.X), FixedMath.Min(request.Center.Y, end.Y));
        Vector2d centerMax = new(FixedMath.Max(request.Center.X, end.X), FixedMath.Max(request.Center.Y, end.Y));
        return Vector2d.TrySubtract(centerMin, padding, out min) && Vector2d.TryAdd(centerMax, padding, out max);
    }
}
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
