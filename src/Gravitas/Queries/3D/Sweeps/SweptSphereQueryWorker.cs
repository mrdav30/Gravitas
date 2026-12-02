//=======================================================================
// SweptSphereQueryWorker.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.Queries;

/// <summary>
/// Performs deterministic swept-sphere checks for one prepared segment.
/// </summary>
public sealed class SweptSphereQueryWorker
{
    private static readonly Fixed64 BoundsTolerance = Fixed64.FromFraction(1, 4096);

    private readonly SwiftList<int> _meshTriangleBuffer = new();
    private readonly ConvexSweepQueryWorker _finiteAxisConvexSweep = new();

    private Vector3d _start;
    private Vector3d _end;
    private Vector3d _sweptBoundsMin;
    private Vector3d _sweptBoundsMax;
    private Fixed64 _length;
    private Fixed64 _radius;
    private int _sweepDepth;
    private bool _finiteAxisPrepared;

    internal int LastMeshTriangleCandidateCount { get; private set; }

    /// <summary>
    /// Prepares this worker for a swept sphere from <paramref name="start"/> to <paramref name="end"/>.
    /// </summary>
    /// <param name="start">Start of the segment in world coordinates.</param>
    /// <param name="end">End of the segment in world coordinates.</param>
    /// <param name="radius">Nonnegative sphere radius in world units.</param>
    /// <exception cref="System.ArgumentException">The segment displacement and length are representable and the radius is negative.</exception>
    /// <remarks>
    /// An unrepresentable displacement or length disables the sweep before the radius is checked. Subsequent sweeps report a miss.
    /// Preparation replaces the previous inputs before validation. After an exception, prepare the worker again before using it.
    /// </remarks>
    public void Prepare(Vector3d start, Vector3d end, Fixed64 radius)
    {
        _start = start;
        _end = end;
        _radius = radius;
        _finiteAxisPrepared = false;

        if (!Vector3d.TrySubtract(end, start, out Vector3d segment)
            || !Vector3d.TryGetMagnitude(segment, out _length))
        {
            _length = Fixed64.Zero;
            return;
        }

        SweepBoundsUtility.CreateSweptSphereBounds(
            start,
            end,
            radius,
            BoundsTolerance,
            out _sweptBoundsMin,
            out _sweptBoundsMax);
        ChronicleGuard.ThrowIfArgument(radius < Fixed64.Zero, nameof(radius), "Sphere sweep radius cannot be negative.");
    }

    /// <summary>
    /// Checks a collider against the prepared swept sphere.
    /// </summary>
    /// <param name="collider">Collider whose geometry is used by the operation.</param>
    /// <param name="sphereCenterAtImpact">World-space sphere center at impact when the sweep hits.</param>
    /// <param name="impactDistance">Distance traveled to impact when the sweep hits.</param>
    /// <returns>True when the prepared swept sphere reaches the collider. Impact outputs are usable on a hit.</returns>
    /// <remarks>A prepared segment with unrepresentable displacement or length, or length at most <see cref="Fixed64.Epsilon"/>, yields a miss and zero impact outputs.</remarks>
    public bool TrySweep(
        LSCollider collider,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance) =>
        TrySweep(collider, out sphereCenterAtImpact, out impactDistance, null);

    internal bool TrySweep(
        LSCollider collider,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance,
        MeshQueryScratch? scratch)
    {
        if (_sweepDepth == 0)
            LastMeshTriangleCandidateCount = 0;

        _sweepDepth++;
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;

        try
        {
            if (_length <= Fixed64.Epsilon || !BoundsOverlap(collider))
            {
                return false;
            }

            bool found = collider switch
            {
                LSSphereCollider sphere => TrySweepSphere(sphere.Center, sphere.ScaledRadius, _radius, out sphereCenterAtImpact, out impactDistance),
                LSCapsuleCollider capsule => TrySweepCapsule(capsule, out sphereCenterAtImpact, out impactDistance),
                LSCuboidCollider cuboid => TrySweepCuboid(cuboid, out sphereCenterAtImpact, out impactDistance),
                LSCylinderCollider cylinder => TrySweepCylinder(cylinder, out sphereCenterAtImpact, out impactDistance),
                LSConeCollider cone => TrySweepCone(cone, out sphereCenterAtImpact, out impactDistance),
                LSMeshCollider mesh => TrySweepMesh(mesh, out sphereCenterAtImpact, out impactDistance, out _, null, scratch),
                LSCompoundCollider compound => TrySweepCompound(compound, out sphereCenterAtImpact, out impactDistance, scratch),
                _ => false
            };

            if (!found)
            {
                sphereCenterAtImpact = Vector3d.Zero;
                impactDistance = Fixed64.Zero;
            }

            return found;
        }
        finally
        {
            _sweepDepth--;
        }
    }

    internal bool BoundsOverlap(LSCollider collider) =>
        SweepBoundsUtility.OverlapsInclusive(_sweptBoundsMin, _sweptBoundsMax, collider.BoundsMin, collider.BoundsMax);

    private bool TrySweepSphere(
        Vector3d center,
        Fixed64 radius,
        Fixed64 radiusExpansion,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance) =>
        TrySweepSphere(
            _start,
            _end,
            _length,
            center,
            radius,
            radiusExpansion,
            out sphereCenterAtImpact,
            out impactDistance);

    private static bool TrySweepSphere(
        Vector3d start,
        Vector3d end,
        Fixed64 length,
        Vector3d center,
        Fixed64 radius,
        Fixed64 radiusExpansion,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;

        var query = new FixedSegment(start, end);
        if (!query.TryGetSphereIntersectionDistanceInterval(
                new FixedBoundSphere(center, radius),
                radiusExpansion,
                length,
                out Fixed64 distance,
                out _,
                out _,
                out _))
            return false;

        impactDistance = distance;
        sphereCenterAtImpact = query.GetPointAtDistance(distance, length);
        return true;
    }

    private bool TrySweepCapsule(
        LSCapsuleCollider capsule,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;

        var query = new FixedSegment(_start, _end);
        if (!query.TryGetCapsuleIntersectionDistanceInterval(
                capsule.Center,
                capsule.Rotation,
                capsule.AxisLength,
                capsule.ScaledRadius,
                _radius,
                _length,
                out Fixed64 entry,
                out _,
                out _,
                out _))
        {
            return false;
        }

        BuildFiniteAxisSweepHit(entry, out sphereCenterAtImpact, out impactDistance);
        return true;
    }

    private bool TrySweepCylinder(
        LSCylinderCollider cylinder,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance) =>
        TrySweepSupportMapped(
            cylinder,
            out sphereCenterAtImpact,
            out impactDistance);

    private bool TrySweepCone(
        LSConeCollider cone,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance) =>
        TrySweepSupportMapped(
            cone,
            out sphereCenterAtImpact,
            out impactDistance);

    private bool TrySweepSupportMapped(
        LSCollider target,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;
        if (!_finiteAxisPrepared)
        {
            // Prepare already admitted the full segment difference.
            _finiteAxisConvexSweep.PrepareSphereSource(_start, _radius, _end - _start);
            _finiteAxisPrepared = true;
        }
        bool found = _finiteAxisConvexSweep.TrySweepPreparedSource(
                target,
                out Physics3DHit hit);
        LastMeshTriangleCandidateCount += _finiteAxisConvexSweep.LastMeshTriangleCandidateCount;
        if (!found)
        {
            return false;
        }

        Fixed64 distance = _length - hit.Distance <= BoundsTolerance
            ? _length
            : hit.Distance;
        BuildFiniteAxisSweepHit(
            distance,
            out sphereCenterAtImpact,
            out impactDistance);
        return true;
    }

    private bool TrySweepCuboid(
        LSCuboidCollider cuboid,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;

        var query = new FixedSegment(_start, _end);
        if (!query.TryGetSweptSphereOrientedBoxIntersectionDistance(
                cuboid.OrientedBox,
                _radius,
                _length,
                out Fixed64 entry))
        {
            return false;
        }

        BuildFiniteAxisSweepHit(entry, out sphereCenterAtImpact, out impactDistance);
        return true;
    }

    internal bool TrySweepMeshForContinuousCollision(LSMeshCollider mesh,
        ContinuousSurfaceTriangleAdmission admit, out Physics3DHit hit)
    {
        LastMeshTriangleCandidateCount = 0;
        return TrySweepMesh(mesh, out _, out _, out hit, admit);
    }

    private bool TrySweepMesh(LSMeshCollider mesh, out Vector3d sphereCenterAtImpact, out Fixed64 impactDistance,
        out Physics3DHit admittedHit, ContinuousSurfaceTriangleAdmission? admit, MeshQueryScratch? scratch = null)
    {
        admittedHit = default;
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.MaxValue;

        CreateSweepBounds(_start, _end, _radius, out Vector3d min, out Vector3d max);
        SwiftList<int> triangles = scratch?.Triangles ?? _meshTriangleBuffer;
        mesh.Mesh.GetTrianglesInWorldBounds(new FixedBoundVolume(min, max), triangles, scratch?.Traversal);
        LastMeshTriangleCandidateCount += triangles.Count;

        var startAnchor = new FixedPointAnchor(
            _start,
            FixedQuaternion.Identity,
            Vector3d.Zero);
        var endAnchor = new FixedPointAnchor(
            _end,
            FixedQuaternion.Identity,
            Vector3d.Zero);
        bool rigid = mesh.Mesh.GeometryFrame.IsRigid;
        Vector3d chartOrigin = rigid ? mesh.Mesh.GeometryFrame.RigidOrigin : mesh.Mesh.Origin;
        FixedQuaternion chartRotation = rigid ? mesh.Mesh.GeometryFrame.Rotation : FixedQuaternion.Identity;
        if (!startAnchor.TryGetLocalPointIn(
                chartOrigin,
                chartRotation,
                out Vector3d localStart)
            || !endAnchor.TryGetLocalPointIn(
                chartOrigin,
                chartRotation,
                out Vector3d localEnd))
        {
            return false;
        }

        ReadOnlySpan<int> corners = default;
        if (admit == null && triangles.Count > 2
            && triangles.Count == mesh.Mesh.TriangleCount && mesh.Mesh.HasSingleConvexCoplanarPatch)
        {
            CreateSweepBounds(_start, _start, _radius, out Vector3d initialMin, out Vector3d initialMax);
            if (!SweepBoundsUtility.OverlapsInclusive(initialMin, initialMax, mesh.Bounds.Min, mesh.Bounds.Max))
                corners = mesh.Mesh.GetConvexCoplanarPatchCornerVertexIndices(0);
        }

        bool found = false;
        int triangleCount = corners.IsEmpty ? triangles.Count : corners.Length - 2;
        for (int i = 0; i < triangleCount; i++)
        {
            int triangleIndex = corners.IsEmpty ? triangles[i] : -1;
            Vector3d first, second, third, normal;
            if (corners.IsEmpty)
            {
                mesh.Mesh.GetGeometryTriangleVertices(triangleIndex, out first, out second, out third);
                normal = mesh.Mesh.GetScaledLocalFaceNormal(triangleIndex);
            }
            else
            {
                // The certified corner fan covers the same finite surface; CCD keeps authored identities.
                var vertices = mesh.Mesh.GeometryVertices;
                first = vertices[corners[0]];
                second = vertices[corners[i + 1]];
                third = vertices[corners[i + 2]];
                normal = mesh.Mesh.GetScaledLocalFaceNormal(0);
            }
            bool triangleFound;
            Fixed64 triangleDistance;
            if (!rigid)
            {
                var authoredTriangle = new FixedTriangle(first, second, third);
                // Retain the analytic finite roots whenever the physical
                // triangle is exactly representable in this translated chart.
                // A failed exact division must never round its input geometry.
                if (!mesh.Mesh.GeometryFrame.GetPoint(first).TryGetExactLocalPointIn(chartOrigin, chartRotation, out first)
                    || !mesh.Mesh.GeometryFrame.GetPoint(second).TryGetExactLocalPointIn(chartOrigin, chartRotation, out second)
                    || !mesh.Mesh.GeometryFrame.GetPoint(third).TryGetExactLocalPointIn(chartOrigin, chartRotation, out third))
                {
                    triangleFound = WideTriangleRelations.TryGetSweptSphereDistance(authoredTriangle,
                        mesh.Mesh.GeometryFrame, new FixedSegment(_start, _end), _length, _radius,
                        out triangleDistance);
                    goto SelectTriangle;
                }
                normal = WideTriangleRelations.GetScaledTriangleLocalNormal(authoredTriangle, mesh.Mesh.GeometryFrame)
                    .Transform(mesh.Mesh.GeometryFrame.GeometryBasis).GetNormal(false);
            }
            triangleFound = TrySweepTriangle(
                    first,
                    second,
                    third,
                    normal,
                    localStart,
                    localEnd,
                    exactFaceProjection: !corners.IsEmpty,
                    out _, out triangleDistance);
        SelectTriangle:
            if (!triangleFound || triangleDistance >= impactDistance) continue;
            Physics3DHit candidate = default;
            if (admit != null)
            {
                Vector3d center = new FixedSegment(_start, _end).GetPointAtDistance(triangleDistance, _length);
                mesh.Mesh.GetGeometryTriangleVertices(triangleIndex, out var a, out var b, out var c);
                // A finite closest point stays in the admitted small physical
                // mesh envelope. Its bounds center supplies a nearby chart even
                // at clipped scalar faces; the authored origin may be far away.
                bool represented = WideTriangleRelations.TryGetClosestPointAnchor(new(a, b, c), mesh.Mesh.GeometryFrame,
                    center, mesh.Bounds.Center, out FixedPointAnchor anchor);
                System.Diagnostics.Debug.Assert(represented);
                RationalPoint3d point = RationalPoint3d.FromAnchor(anchor);
                WideDirection3d axis = WideTriangleRelations.GetScaledPointDifference(RationalPoint3d.FromScalarPoint(center),
                    point, WideArithmetic.TruncateSigned320By64(point.Denominator));
                RationalPoint3d centerPoint = RationalPoint3d.FromScalarPoint(center);
                if (axis.IsZero || WideTriangleRelations.ContainsProjection(new(a, b, c), mesh.Mesh.GeometryFrame, centerPoint))
                {
                    // A face projection has its exact plane normal even when
                    // rounding the final point moves it onto an authored seam.
                    axis = WideTriangleRelations.GetScaledTriangleLocalNormal(new(a, b, c), mesh.Mesh.GeometryFrame)
                        .Transform(mesh.Mesh.GeometryFrame.GeometryBasis);
                    var sweep = new WideAxis3(Signed320.ExtendValue(WideArithmetic.Difference(_end.X, _start.X)),
                        Signed320.ExtendValue(WideArithmetic.Difference(_end.Y, _start.Y)),
                        Signed320.ExtendValue(WideArithmetic.Difference(_end.Z, _start.Z)));
                    int side = WideDirection3d.Dot(axis, WideTriangleRelations.GetScaledPointDifference(centerPoint,
                        mesh.Mesh.GeometryFrame.GetPoint(a), mesh.Mesh.GeometryFrame.RotationDenominator)).Sign;
                    if (side < 0 || side == 0 && WideDirection3d.Dot(axis, sweep).Sign > 0) axis = -axis;
                }
                candidate = new(mesh, new ContactAnchor(anchor), axis.GetNormal(false), triangleDistance, (_end - _start).Normalized);
                if (!admit(triangleIndex, ref candidate, axis)) continue;
            }
            found = true;
            impactDistance = triangleDistance;
            admittedHit = candidate;
        }

        if (found)
        {
            sphereCenterAtImpact = new FixedSegment(
                _start,
                _end).GetPointAtDistance(
                    impactDistance,
                    _length);
        }
        return found;
    }

    private bool TrySweepCompound(
        LSCompoundCollider compound,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance,
        MeshQueryScratch? scratch)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.MaxValue;

        bool found = false;
        for (int i = 0; i < compound.PartCount; i++)
        {
            found |= TryKeepEarlierSweep(
                TrySweep(compound.GetPartCollider(i), out Vector3d partHit, out Fixed64 partDistance, scratch),
                partHit,
                partDistance,
                ref sphereCenterAtImpact,
                ref impactDistance);
        }

        return found;
    }

    private bool TrySweepTriangle(
        Vector3d first,
        Vector3d second,
        Vector3d third,
        Vector3d normal,
        Vector3d start,
        Vector3d end,
        bool exactFaceProjection,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.MaxValue;

        var triangle = new FixedTriangle(first, second, third);
        Vector3d closestAtStart = triangle.ClosestPoint(start);
        if (Vector3d.DistanceSquared(start, closestAtStart) <= _radius * _radius)
        {
            sphereCenterAtImpact = start;
            impactDistance = Fixed64.Zero;
            return true;
        }

        bool found = false;
        found |= TryKeepEarlierSweep(
            TrySweepTriangleFace(triangle, normal, _radius, start, end, exactFaceProjection, out Vector3d frontHit, out Fixed64 frontDistance),
            frontHit,
            frontDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepTriangleFace(triangle, normal, -_radius, start, end, exactFaceProjection, out Vector3d backHit, out Fixed64 backDistance),
            backHit,
            backDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepTriangleEdge(first, second, start, end, out Vector3d firstEdgeHit, out Fixed64 firstEdgeDistance),
            firstEdgeHit,
            firstEdgeDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepTriangleEdge(second, third, start, end, out Vector3d secondEdgeHit, out Fixed64 secondEdgeDistance),
            secondEdgeHit,
            secondEdgeDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepTriangleEdge(third, first, start, end, out Vector3d thirdEdgeHit, out Fixed64 thirdEdgeDistance),
            thirdEdgeHit,
            thirdEdgeDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepSphere(start, end, _length, first, Fixed64.Zero, _radius, out Vector3d firstVertexHit, out Fixed64 firstVertexDistance),
            firstVertexHit,
            firstVertexDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepSphere(start, end, _length, second, Fixed64.Zero, _radius, out Vector3d secondVertexHit, out Fixed64 secondVertexDistance),
            secondVertexHit,
            secondVertexDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);
        found |= TryKeepEarlierSweep(
            TrySweepSphere(start, end, _length, third, Fixed64.Zero, _radius, out Vector3d thirdVertexHit, out Fixed64 thirdVertexDistance),
            thirdVertexHit,
            thirdVertexDistance,
            ref sphereCenterAtImpact,
            ref impactDistance);

        return found;
    }

    private bool TrySweepTriangleFace(
        FixedTriangle triangle,
        Vector3d normal,
        Fixed64 signedRadius,
        Vector3d start,
        Vector3d end,
        bool exactFaceProjection,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.Zero;

        Fixed64 denominator = Vector3d.Dot(end - start, normal);
        if (denominator == Fixed64.Zero)
            return false;

        Fixed64 signedStartDistance = Vector3d.Dot(start - triangle.A, normal);
        // Keep plane entry and the final center on the same authored chord;
        // a rounded unit direction can move a grazing trajectory across a face.
        if (!Fixed64.TryMultiplyDivide(signedRadius - signedStartDistance, _length,
                denominator, out Fixed64 distance)
            || distance < Fixed64.Zero || distance > _length)
            return false;

        Vector3d center = new FixedSegment(start, end).GetPointAtDistance(distance, _length);
        Vector3d pointOnPlane = center - normal * signedRadius;
        // Retriangulation must retain admitted micro faces; authored fallback keeps its original predicate.
        bool contains = exactFaceProjection
            ? WideTriangleRelations.ContainsProjection(triangle, Vector3d.Zero, FixedQuaternion.Identity,
                new FixedPointAnchor(pointOnPlane, FixedQuaternion.Identity, Vector3d.Zero))
            : triangle.ContainsProjection(pointOnPlane);
        if (!contains)
            return false;

        sphereCenterAtImpact = center;
        impactDistance = distance;
        return true;
    }

    private bool TrySweepTriangleEdge(
        Vector3d edgeStart,
        Vector3d edgeEnd,
        Vector3d start,
        Vector3d end,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        sphereCenterAtImpact = Vector3d.Zero;
        impactDistance = Fixed64.MaxValue;

        var query = new FixedSegment(start, end);
        var edgeAxis = new FixedSegment(edgeStart, edgeEnd);
        if (!query.TryGetFiniteCylinderIntersectionDistanceInterval(
                edgeAxis,
                Fixed64.Zero,
                _radius,
                _length,
                out Fixed64 entry,
                out _,
                out _,
                out _))
        {
            return false;
        }

        impactDistance = entry;
        sphereCenterAtImpact = query.GetPointAtDistance(entry, _length);
        return true;
    }

    private void BuildFiniteAxisSweepHit(
        Fixed64 distance,
        out Vector3d sphereCenterAtImpact,
        out Fixed64 impactDistance)
    {
        impactDistance = distance;
        sphereCenterAtImpact = new FixedSegment(_start, _end)
            .GetPointAtDistance(distance, _length);
    }

    private static bool TryKeepEarlierSweep(
        bool candidateFound,
        Vector3d candidateCenter,
        Fixed64 candidateDistance,
        ref Vector3d sphereCenterAtImpact,
        ref Fixed64 impactDistance)
    {
        if (!candidateFound || candidateDistance >= impactDistance)
            return false;

        sphereCenterAtImpact = candidateCenter;
        impactDistance = candidateDistance;
        return true;
    }

    private static void CreateSweepBounds(Vector3d start, Vector3d end, Fixed64 radius, out Vector3d min, out Vector3d max)
    {
        Vector3d radiusExtents = Vector3d.One * radius;
        min = Vector3d.Min(start, end) - radiusExtents;
        max = Vector3d.Max(start, end) + radiusExtents;
    }
}
