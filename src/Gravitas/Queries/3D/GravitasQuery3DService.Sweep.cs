//=======================================================================
// GravitasQuery3DService.Sweep.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas.Queries;

/// <content>Prepares and executes sphere and registered collider sweeps.</content>
public sealed partial class GravitasQuery3DService
{
    /// <summary>
    /// Sweeps a sphere from an origin in a direction up to a maximum distance and returns the closest hit.
    /// </summary>
    /// <param name="origin">Origin in world coordinates.</param>
    /// <param name="radius">World-space radius, at most 4,096. A nonpositive radius yields no hit.</param>
    /// <param name="direction">Direction in world coordinates.</param>
    /// <param name="maxDistance">Maximum distance in world units.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentException">The sweep radius exceeds 4,096 world units.</exception>
    public bool SweepSphere(
        Vector3d origin,
        Fixed64 radius,
        Vector3d direction,
        Fixed64 maxDistance,
        out Physics3DHit sweepHit,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider = null)
    {
        ChronicleGuard.ThrowIfArgument(radius > ColliderGeometryPolicy.MaximumGeometryReach,
            nameof(radius), "Effective geometry reach must not exceed 4,096 world units.");
        if (direction == Vector3d.Zero || maxDistance <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            sweepHit = default;
            return false;
        }

        if (!TryGetSweepEndpoint(origin, direction, maxDistance, out Vector3d end))
        {
            ResetLastQueryCounters();
            sweepHit = default;
            return false;
        }
        bool hit = SweepSphere(origin, end, radius, layerMask, excludedCollider, out sweepHit);
        _context.Diagnostics.EmitRayQuery(
            origin,
            end,
            radius,
            layerMask.Bits,
            hit,
            hit ? 1 : 0,
            sweepHit);
        return hit;
    }

    private static bool TryGetSweepEndpoint(
        Vector3d origin, Vector3d direction, Fixed64 maxDistance, out Vector3d end) =>
        Vector3d.TryAdd(origin, direction.Normalized * maxDistance, out end);

    /// <summary>
    /// Sweeps a sphere between two points and writes hits from closest to farthest into caller-owned storage.
    /// </summary>
    /// <param name="start3d">Start of the segment in world coordinates.</param>
    /// <param name="end3d">End of the segment in world coordinates.</param>
    /// <param name="radius">World-space radius, at most 4,096. A nonpositive radius yields no hit.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list cleared and filled with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentException">The sweep radius exceeds 4,096 world units.</exception>
    /// <exception cref="System.ArgumentNullException">The result list is null.</exception>
    public int SweepSphereAll(
        Vector3d start3d,
        Vector3d end3d,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null)
    {
        return SweepSphereAllCore(
            start3d,
            end3d,
            radius,
            layerMask,
            results,
            excludedCollider,
            includeTriggers: true,
            staticTargetsOnly: false);
    }

    internal int SweepSphereAgainstStaticAll(
        Vector3d start3d,
        Vector3d end3d,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        return SweepSphereAllCore(
            start3d,
            end3d,
            radius,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: true);
    }

    internal int SweepExactSourceAgainstStaticAll(
        LSCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true,
        ContinuousSurfaceTriangleAdmission? surfaceAdmission = null)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(
            source,
            displacement,
            layerMask,
            results,
            excludedCollider,
            includeTriggers,
            staticTargetsOnly: true,
            surfaceAdmission: surfaceAdmission);
    }

    /// <summary>
    /// Sweeps a capsule source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepCapsule(
        LSCapsuleCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping a capsule source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepCapsuleAll(
        LSCapsuleCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Sweeps a cuboid source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepCuboid(
        LSCuboidCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping a cuboid source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepCuboidAll(
        LSCuboidCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Sweeps a finite-cylinder source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepCylinder(
        LSCylinderCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping a finite-cylinder source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepCylinderAll(
        LSCylinderCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Sweeps a finite-cone source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepCone(
        LSConeCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping a finite-cone source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepConeAll(
        LSConeCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Sweeps a convex mesh source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">The source belongs to another context or uses concave mesh collision.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepConvexMesh(
        LSMeshCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping a convex mesh source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">The source belongs to another context or uses concave mesh collision.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepConvexMeshAll(
        LSMeshCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Sweeps an authored compound source by <paramref name="displacement"/> and returns the closest 3D target hit.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="sweepHit">Closest hit when the sweep succeeds.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>True if an eligible collider was hit. Use the output hit only on success.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="source"/> is null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public bool SweepCompound(
        LSCompoundCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        return SweepRegisteredSource(source, displacement, layerMask, out sweepHit, excludedCollider, includeTriggers);
    }

    /// <summary>
    /// Writes all 3D targets hit by sweeping an authored compound source into caller-owned storage.
    /// </summary>
    /// <param name="source">Registered source collider whose pose and shape define the query.</param>
    /// <param name="displacement">World-space translation over the sweep. The query leaves the source pose in place.</param>
    /// <param name="layerMask">Include mask. A collider is eligible only when its layer bit is set.</param>
    /// <param name="results">Caller-owned list. Source validation precedes clearing. Once the source is prepared, this call replaces the list contents with hits in deterministic query order.</param>
    /// <param name="excludedCollider">Additional target to skip by identity, or null for no extra exclusion.</param>
    /// <param name="includeTriggers">Whether trigger colliders are eligible targets.</param>
    /// <returns>Number of hits written, including zero for a miss.</returns>
    /// <exception cref="System.ArgumentNullException">The result list is null. The source collider must also be non-null.</exception>
    /// <remarks>The query uses the registered source pose. An unrepresentable displacement length or travel of at most Fixed64.Epsilon produces no hits.</remarks>
    /// <exception cref="System.ArgumentException">A source belongs to another context.</exception>
    /// <exception cref="System.InvalidOperationException">The source is not bound to a world context.</exception>
    public int SweepCompoundAll(
        LSCompoundCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider = null,
        bool includeTriggers = true)
    {
        ChronicleGuard.ThrowIfNull(source, nameof(source));
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        return SweepRegisteredSourceAll(source, displacement, layerMask, results, excludedCollider, includeTriggers);
    }

    private int SweepSphereAllCore(
        Vector3d start3d,
        Vector3d end3d,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly)
    {
        ChronicleGuard.ThrowIfNull(results, nameof(results));
        ChronicleGuard.ThrowIfArgument(!staticTargetsOnly && radius > ColliderGeometryPolicy.MaximumGeometryReach,
            nameof(radius), "Effective geometry reach must not exceed 4,096 world units.");

        results.Clear();
        if (!TryGetSweepSegment(start3d, end3d, out Vector3d segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon
            || radius <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return 0;
        }

        try
        {
            BeginSweepTrace(start3d, end3d, radius, segmentLength, layerMask, excludedCollider, includeTriggers, staticTargetsOnly);
            TraceSweepForAllHits(start3d, end3d, radius, segment.Normalized, results);
            Physics3DHitSorter.SortByDistance(results);
            _context.Diagnostics.EmitRayQuery(
                start3d,
                end3d,
                radius,
                layerMask.Bits,
                results.Count > 0,
                results.Count,
                results.Count > 0 ? results[0] : default);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    private bool SweepRegisteredSource(
        LSCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        out Physics3DHit sweepHit,
        LSCollider? excludedCollider,
        bool includeTriggers)
    {
        EnsureSourceBelongsToContext(source);
        try
        {
            PrepareConvexSweepSource(source, displacement);
            sweepHit = default;
            if (!Vector3d.TryGetMagnitude(displacement, out Fixed64 displacementLength)
                || displacementLength <= Fixed64.Epsilon)
            {
                ResetLastQueryCounters();
                return false;
            }

            BeginConvexSweepTrace(source, layerMask, excludedCollider, includeTriggers);
            bool hit = TryFindClosestConvexSweepHit(source, displacement, out sweepHit);
            _context.Diagnostics.EmitRayQuery(
                source.Center,
                source.Center + displacement,
                source.ScaledRadius,
                layerMask.Bits,
                hit,
                hit ? 1 : 0,
                sweepHit);
            return hit;
        }
        finally
        {
            EndQuery();
        }
    }

    private int SweepRegisteredSourceAll(
        LSCollider source,
        Vector3d displacement,
        PhysicsLayerMask layerMask,
        SwiftList<Physics3DHit> results,
        LSCollider? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly = false,
        ContinuousSurfaceTriangleAdmission? surfaceAdmission = null)
    {
        EnsureSourceBelongsToContext(source);
        try
        {
            _currentSurfaceAdmission = surfaceAdmission;
            PrepareConvexSweepSource(source, displacement);
            results.Clear();
            if (!Vector3d.TryGetMagnitude(displacement, out Fixed64 displacementLength)
                || displacementLength <= Fixed64.Epsilon)
            {
                ResetLastQueryCounters();
                return 0;
            }

            BeginConvexSweepTrace(source, layerMask, excludedCollider, includeTriggers, staticTargetsOnly);
            AddAllConvexSweepHits(source, displacement, results);
            Physics3DHitSorter.SortByDistance(results);
            _context.Diagnostics.EmitRayQuery(
                source.Center,
                source.Center + displacement,
                source.ScaledRadius,
                layerMask.Bits,
                results.Count > 0,
                results.Count,
                results.Count > 0 ? results[0] : default);
            return results.Count;
        }
        finally
        {
            EndQuery();
        }
    }

    private void BeginConvexSweepTrace(
        LSCollider source,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider,
        bool includeTriggers,
        bool staticTargetsOnly = false)
    {
        _currentLayerMask = layerMask;
        _currentExcludedCollider = excludedCollider;
        _currentSweepSourceCollider = source;
        _currentIncludeTriggers = includeTriggers;
        _currentStaticSweepTargetsOnly = staticTargetsOnly;
        ResetLastQueryCounters();
        NextRaycastVersion();
    }

    private void BeginSweepTrace(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        Fixed64 segmentLength,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider,
        bool includeTriggers = true,
        bool staticTargetsOnly = false)
    {
        _currentLayerMask = layerMask;
        _currentExcludedCollider = excludedCollider;
        _currentSweepSourceCollider = null;
        _currentIncludeTriggers = includeTriggers;
        _currentStaticSweepTargetsOnly = staticTargetsOnly;
        ResetLastQueryCounters();
        NextRaycastVersion();
        _sweepWorker.Prepare(start, end, radius, segmentLength);
    }

    private bool SweepSphere(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        PhysicsLayerMask layerMask,
        LSCollider? excludedCollider,
        out Physics3DHit sweepHit)
    {
        ChronicleGuard.ThrowIfArgument(radius > ColliderGeometryPolicy.MaximumGeometryReach,
            nameof(radius), "Effective geometry reach must not exceed 4,096 world units.");
        sweepHit = default;
        if (radius <= Fixed64.Zero)
        {
            ResetLastQueryCounters();
            return false;
        }

        if (!TryGetSweepSegment(start, end, out Vector3d segment, out Fixed64 segmentLength)
            || segmentLength <= Fixed64.Epsilon)
        {
            ResetLastQueryCounters();
            return false;
        }

        Vector3d direction = segment.Normalized;
        try
        {
            BeginSweepTrace(start, end, radius, segmentLength, layerMask, excludedCollider);
            return TryFindClosestSweepHit(start, end, radius, direction, out sweepHit);
        }
        finally
        {
            EndQuery();
        }
    }

    private static bool TryGetSweepSegment(
        Vector3d start, Vector3d end, out Vector3d segment, out Fixed64 segmentLength)
    {
        segmentLength = default;
        return Vector3d.TrySubtract(end, start, out segment)
            && Vector3d.TryGetMagnitude(segment, out segmentLength);
    }

    private bool TryFindClosestSweepHit(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        Vector3d direction,
        out Physics3DHit sweepHit)
    {
        bool found = false;
        Physics3DHit closestHit = default;

        TraceSweepForClosestHit(start, end, radius, direction, ref found, ref closestHit);

        sweepHit = closestHit;
        return found;
    }

    private bool TryFindClosestConvexSweepHit(
        LSCollider source,
        Vector3d displacement,
        out Physics3DHit sweepHit)
    {
        bool found = false;
        Physics3DHit closestHit = default;

        TraceConvexSweepForClosestHit(source, displacement, ref found, ref closestHit);

        sweepHit = closestHit;
        return found;
    }

    private void AddAllConvexSweepHits(
        LSCollider source,
        Vector3d displacement,
        SwiftList<Physics3DHit> results)
    {
        TraceConvexSweepForAllHits(source, displacement, results);
    }

    private bool TryGetSweepCandidate(int colliderId, out LSCollider? current)
    {
        if (!_context.Physics.TryGetColliderById(colliderId, out current))
            return false;

        return IsSweepCandidate(current!);
    }

    private bool TryBuildConvexSweepHitForCollider(int colliderId, out Physics3DHit hit)
    {
        hit = default;
        if (!TryGetSweepCandidate(colliderId, out LSCollider? current))
        {
            return false;
        }

        bool found = _convexSweepWorker.TrySweepPreparedSource(current!, out hit,
            requireClosingInitialContact: _currentStaticSweepTargetsOnly,
            admitTriangle: current is LSMeshCollider { StaticSurface: not null } ? _currentSurfaceAdmission : null);
        LastMeshTriangleCandidateCount += _convexSweepWorker.LastMeshTriangleCandidateCount;
        return found;
    }

    private bool TryBuildSweepHit(
        LSCollider collider,
        Vector3d direction,
        out Physics3DHit sweepHit)
    {
        bool found = TryBuildPreparedSweepHit(collider, direction, out sweepHit);
        LastMeshTriangleCandidateCount += _sweepWorker.LastMeshTriangleCandidateCount;
        return found;
    }

    private bool TryBuildPreparedSweepHit(LSCollider collider, Vector3d direction, out Physics3DHit sweepHit,
        MeshQueryScratch? scratch = null)
    {
        sweepHit = default;
        if (!_sweepWorker.TrySweep(collider, out Vector3d sweepCenter, out Fixed64 distance, scratch))
            return false;

        // Admitted source/target reach bounds a hit's surface separation even at world limits.
        bool resolved = ContinuousCollisionContactPolicy.TryResolveSweptSphereContact(
                collider,
                sweepCenter,
                direction,
                out ContactAnchor anchor,
                out Vector3d normal,
                scratch);
        System.Diagnostics.Debug.Assert(resolved);

        sweepHit = new Physics3DHit(collider, anchor, normal, distance, direction);
        return true;
    }

    private bool IsSweepCandidate(LSCollider current)
    {
        if (current.RaycastVersion == RaycastVersion
            || (!_currentIncludeTriggers && current.IsTrigger)
            || ReferenceEquals(current, _currentExcludedCollider)
            || ReferenceEquals(current, _currentSweepSourceCollider)
            || !_currentLayerMask.Includes(current.Layer)
            || (_currentStaticSweepTargetsOnly && !IsStaticStyleSweepTarget(current))
            || IsExcludedByCurrentSweepSource(current))
        {
            return false;
        }

        current.RaycastVersion = RaycastVersion;
        LastQueryCandidateCount++;
        return true;
    }

    private bool IsExcludedByCurrentSweepSource(LSCollider current)
    {
        if (_currentSweepSourceCollider != null
            && _context.Constraints3D.ShouldExcludeLinkedCollision(_currentSweepSourceCollider, current))
        {
            return true;
        }

        return _currentExcludedCollider != null
            && _context.Constraints3D.ShouldExcludeLinkedCollision(_currentExcludedCollider, current);
    }

    private void EnsureSourceBelongsToContext(LSCollider source)
    {
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(source.Context, _context),
            nameof(source),
            "Sweep source collider must belong to this query service context.");
    }

    // CCD refines one target after query traversal has finished. Reuse the workers
    // without opening a new traversal or changing the last query's counters.
    internal bool TrySweepRelativeSphere(Vector3d start, Vector3d end, Fixed64 radius,
        LSCollider target, out Vector3d center, out Fixed64 distance)
    {
        _sweepWorker.Prepare(start, end, radius);
        return _sweepWorker.TrySweep(target, out center, out distance, scratch: null, relativeMotion: true);
    }

    internal bool TrySweepContinuousSurface(Vector3d start, Vector3d end, Fixed64 radius,
        LSMeshCollider target, ContinuousSurfaceTriangleAdmission admit, out Physics3DHit hit)
    {
        _sweepWorker.Prepare(start, end, radius);
        return _sweepWorker.TrySweepMeshForContinuousCollision(target, admit, out hit);
    }

    internal bool TrySweepRelativeConvex(LSCollider source, Vector3d displacement,
        LSCollider target, out Physics3DHit hit)
    {
        try
        {
            PrepareConvexSweepSource(source, displacement);
            return _convexSweepWorker.TrySweepPreparedSource(target, out hit, requireClosingInitialContact: true);
        }
        finally
        {
            _convexSweepWorker.ClearSource();
        }
    }

    private void PrepareConvexSweepSource(LSCollider source, Vector3d displacement)
    {
        switch (source)
        {
            case LSMeshCollider mesh:
                _convexSweepWorker.PrepareConvexMeshSource(mesh, displacement);
                return;
            case LSCompoundCollider compound:
                _convexSweepWorker.PrepareCompoundSource(compound, displacement);
                return;
            default:
                _convexSweepWorker.PreparePrimitiveSource(source, displacement);
                return;
        }
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static bool IsStaticStyleSweepTarget(LSCollider collider)
    {
        SolidBody? body = collider.Body;
        return collider.IsStatic || body!.IsKinematic;
    }
}
