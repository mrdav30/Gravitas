//=======================================================================
// RaycastSegmentWorker.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.Queries;

/// <summary>
/// Stores segment data used by one context-owned raycast service while checking collider overlaps.
/// </summary>
public sealed class RaycastSegmentWorker
{
    private Vector3d _cachedOrigin;
    private Vector3d _cachedEnd;
    private Vector3d _cachedSegment;
    private Vector3d? _segmentDirection;
    private Fixed64 _segmentLength;
    private bool _segmentIsValid;
    private bool _calculateIntersections;
    private readonly SwiftList<int> _meshTriangleBuffer = new();

    // Sphere and finite-axis checks only need the chord. Normalize once if
    // a caller needs a hit direction or an axis-aligned box needs clipping.
    internal Vector3d SegmentDirection => _segmentDirection ??= _cachedSegment.Normalized;

    internal Fixed64 SegmentLength => _segmentLength;

    /// <summary>
    /// Prepares this worker for overlap checks against the line segment between two points.
    /// </summary>
    /// <param name="p1">Start of the segment in world coordinates.</param>
    /// <param name="p2">End of the segment in world coordinates.</param>
    /// <param name="calculateIntersectionPoints">Whether overlap checks should append intersection positions to the supplied output list.</param>
    public void PrepareSegmentCheck(Vector3d p1, Vector3d p2, bool calculateIntersectionPoints = true)
    {
        _cachedOrigin = p1;
        _cachedEnd = p2;
        _segmentDirection = null;
        _calculateIntersections = calculateIntersectionPoints;

        if (!Vector3d.TrySubtract(p2, p1, out Vector3d segment)
            || !Vector3d.TryGetMagnitude(segment, out _segmentLength))
        {
            _segmentLength = Fixed64.Zero;
            _cachedSegment = Vector3d.Zero;
            _segmentIsValid = false;
            return;
        }

        _cachedSegment = segment;
        _segmentIsValid = true;
    }

    /// <summary>
    /// Checks whether a sphere collider overlaps the prepared segment.
    /// </summary>
    /// <param name="sphereCollider">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckSphereOverlaps(LSSphereCollider sphereCollider, ref SwiftList<Vector3d> outputIntersectionPoints) =>
        CheckSphereOverlaps(
            new FixedBoundSphere(sphereCollider.Center, sphereCollider.ScaledRadius),
            ref outputIntersectionPoints);

    /// <summary>
    /// Checks whether a sphere overlaps this worker's prepared ray segment.
    /// </summary>
    /// <param name="sphere">The sphere bound.</param>
    /// <param name="outputIntersectionPoints">
    /// Caller-owned list. When collection is enabled, segment points reconstructed from the intersection distances are appended even if matching entries already exist.
    /// </param>
    /// <returns><see langword="true"/> when the prepared segment overlaps the sphere.</returns>
    public bool CheckSphereOverlaps(
        FixedBoundSphere sphere,
        ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        if (_cachedSegment.IsZero)
            return CheckPointInsideSphere(sphere, ref outputIntersectionPoints);

        var query = new FixedSegment(_cachedOrigin, _cachedEnd);
        if (!query.TryGetSphereIntersectionDistanceInterval(
                sphere,
                Fixed64.Zero,
                _segmentLength,
                out Fixed64 entry,
                out Fixed64 exit,
                out bool startContained,
                out bool endContainedStrict))
        {
            return false;
        }

        if (!_calculateIntersections)
            return true;

        AddFiniteAxisIntersectionInterval(
            entry,
            exit,
            startContained,
            endContainedStrict,
            ref outputIntersectionPoints);
        return true;
    }

    /// <summary>
    /// Checks whether a capsule collider overlaps the prepared segment.
    /// </summary>
    /// <param name="capsuleCollider">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckCapsuleOverlaps(LSCapsuleCollider capsuleCollider, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        var query = new FixedSegment(_cachedOrigin, _cachedEnd);
        if (!query.TryGetCapsuleIntersectionDistanceInterval(
                capsuleCollider.Center,
                capsuleCollider.Rotation,
                capsuleCollider.AxisLength,
                capsuleCollider.ScaledRadius,
                Fixed64.Zero,
                _segmentLength,
                out Fixed64 entry,
                out Fixed64 exit,
                out bool startContained,
                out bool endContainedStrict))
        {
            return false;
        }

        if (!_calculateIntersections)
            return true;

        AddFiniteAxisIntersectionInterval(
            entry,
            exit,
            startContained,
            endContainedStrict,
            ref outputIntersectionPoints);
        return true;
    }

    /// <summary>
    /// Checks whether a cylinder collider overlaps the prepared segment.
    /// </summary>
    /// <param name="cylinderCollider">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckCylinderOverlaps(LSCylinderCollider cylinderCollider, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        var query = new FixedSegment(_cachedOrigin, _cachedEnd);
        if (!query.TryGetFiniteCylinderIntersectionDistanceInterval(
                cylinderCollider.Center,
                cylinderCollider.Rotation,
                cylinderCollider.Height,
                cylinderCollider.ScaledRadius,
                Fixed64.Zero,
                Fixed64.Zero,
                _segmentLength,
                out Fixed64 entry,
                out Fixed64 exit,
                out bool startContained,
                out bool endContainedStrict))
        {
            return false;
        }

        if (!_calculateIntersections)
            return true;

        AddFiniteAxisIntersectionInterval(
            entry,
            exit,
            startContained,
            endContainedStrict,
            ref outputIntersectionPoints);
        return true;
    }

    /// <summary>
    /// Checks whether a cone collider overlaps the prepared segment.
    /// </summary>
    /// <param name="coneCollider">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckConeOverlaps(LSConeCollider coneCollider, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        var query = new FixedSegment(_cachedOrigin, _cachedEnd);
        if (!query.TryGetCenteredFiniteConeIntersectionDistanceInterval(
                coneCollider.Center,
                coneCollider.Rotation,
                coneCollider.Height,
                coneCollider.ScaledRadius,
                _segmentLength,
                out Fixed64 entry,
                out Fixed64 exit,
                out bool startContained,
                out bool endContainedStrict))
        {
            return false;
        }

        if (!_calculateIntersections)
            return true;

        AddFiniteAxisIntersectionInterval(
            entry,
            exit,
            startContained,
            endContainedStrict,
            ref outputIntersectionPoints);

        return true;
    }

    /// <summary>
    /// Checks whether a mesh collider overlaps the prepared segment.
    /// </summary>
    /// <param name="meshCollider">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, a point is appended only if its squared distance from every existing entry exceeds <see cref="Fixed64.Epsilon"/>.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    /// <remarks>A hit can add zero points. Start with an empty list to collect this collider’s intersections independently.</remarks>
    public bool CheckMeshOverlaps(LSMeshCollider meshCollider, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        if (!meshCollider.Mesh.GeometryFrame.IsRigid)
        {
            PhysicsMesh mesh = meshCollider.Mesh;
            mesh.GetTrianglesInWorldBounds(CreateSegmentBounds(_cachedOrigin, _cachedEnd), _meshTriangleBuffer);
            bool found = false;
            foreach (int index in _meshTriangleBuffer.AsReadOnlySpan())
            {
                mesh.GetGeometryTriangleVertices(index, out Vector3d a, out Vector3d b, out Vector3d c);
                if (!WideTriangleRelations.TryGetSegmentIntersection(new FixedTriangle(a, b, c), mesh.GeometryFrame,
                    new FixedSegment(_cachedOrigin, _cachedEnd), out Vector3d entry, out Vector3d exit)) continue;
                if (!_calculateIntersections) return true;
                AddIntersectionPoint(entry, ref outputIntersectionPoints);
                if (exit != entry) AddIntersectionPoint(exit, ref outputIntersectionPoints);
                found = true;
            }
            return found;
        }

        if (!meshCollider.Mesh.TryConvertWorldToRigidGeometry(
                _cachedOrigin,
                out Vector3d localOrigin)
            || !meshCollider.Mesh.TryConvertWorldToRigidGeometry(
                _cachedEnd,
                out Vector3d localEnd))
        {
            return false;
        }
        Vector3d localSegment = localEnd - localOrigin;
        Fixed64 localSegmentLengthSqr = localSegment.MagnitudeSquared;
        Fixed64 localSegmentLength = localSegmentLengthSqr == Fixed64.Zero ? Fixed64.Zero : localSegment.Magnitude;
        Vector3d localSegmentDirection = localSegmentLength == Fixed64.Zero ? Vector3d.Zero : localSegment.Normalized;

        _meshTriangleBuffer.FastClear();
        meshCollider.Mesh.GetTrianglesInGeometryBounds(CreateSegmentBounds(localOrigin, localEnd), _meshTriangleBuffer);
        bool intersects = false;
        for (int i = 0; i < _meshTriangleBuffer.Count; i++)
        {
            int triangleIndex = _meshTriangleBuffer[i];
            meshCollider.Mesh.GetGeometryTriangleVertices(triangleIndex, out Vector3d first, out Vector3d second, out Vector3d third);
            if (!TryAddLocalTriangleIntersection(
                    meshCollider.Mesh,
                    first,
                    second,
                    third,
                    meshCollider.Mesh.GetScaledLocalFaceNormal(triangleIndex),
                    localOrigin,
                    localEnd,
                    localSegmentDirection,
                    localSegmentLength,
                    localSegmentLengthSqr,
                    ref outputIntersectionPoints))
            {
                continue;
            }

            intersects = true;
            if (!_calculateIntersections)
                return true;
        }

        return intersects;
    }

    /// <summary>
    /// Checks whether a cuboid's axis-aligned bounds overlap the prepared segment.
    /// </summary>
    /// <param name="aabox">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckAABBoxOverlaps(LSCuboidCollider aabox, ref SwiftList<Vector3d> outputIntersectionPoints) =>
         CheckAABBoxOverlaps(aabox.BoundsMin, aabox.BoundsMax, ref outputIntersectionPoints);

    /// <summary>
    /// Checks whether an axis-aligned bounding box overlaps this worker's prepared ray segment.
    /// </summary>
    /// <param name="min">Component-wise bounds in world coordinates.</param>
    /// <param name="max">Component-wise bounds in world coordinates.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, points are appended even if matching points are already in the list.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    public bool CheckAABBoxOverlaps(Vector3d min, Vector3d max, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        if (_cachedSegment.IsZero)
            return CheckPointInsideBox(min, max, ref outputIntersectionPoints);

        Vector3d direction = SegmentDirection;
        if (!SweepBoundsUtility.TryClipSegment(
            _cachedOrigin,
            direction,
            _segmentLength,
            min,
            max,
            out Fixed64 entry,
            out Fixed64 exit))
        {
            return false;
        }

        if (_calculateIntersections)
        {
            outputIntersectionPoints.Add(_cachedOrigin + direction * entry);
            if (exit != entry)
                outputIntersectionPoints.Add(_cachedOrigin + direction * exit);
        }

        return true;
    }

    /// <summary>
    /// Checks whether an oriented bounding box overlaps this worker's prepared ray segment.
    /// </summary>
    /// <param name="oobox">Target geometry tested against the prepared segment.</param>
    /// <param name="outputIntersectionPoints">Caller-owned list. When collection is enabled, a point is appended only if its squared distance from every existing entry exceeds <see cref="Fixed64.Epsilon"/>.</param>
    /// <returns>True if the prepared segment overlaps the target.</returns>
    /// <remarks>A hit can add zero points. Start with an empty list to collect this collider’s intersections independently.</remarks>
    public bool CheckOBBoxOverlaps(LSCuboidCollider oobox, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_segmentIsValid)
            return false;

        var ray = new FixedRay(_cachedOrigin, _cachedSegment);
        if (!oobox.OrientedBox.TryGetRayIntersectionInterval(
                ray,
                Fixed64.One,
                out Fixed64 entry,
                out Fixed64 exit))
            return false;

        if (_calculateIntersections)
        {
            // The interval is clipped to this segment, so both parameters are
            // convex combinations of its representable endpoints.
            _ = ray.TryGetPoint(entry, out Vector3d entryPoint);
            Vector3d exitPoint = default;
            if (exit != entry)
                _ = ray.TryGetPoint(exit, out exitPoint);

            AddIntersectionPoint(entryPoint, ref outputIntersectionPoints);
            if (exit != entry)
                AddIntersectionPoint(exitPoint, ref outputIntersectionPoints);
        }

        return true;
    }

    private bool TryAddLocalTriangleIntersection(
        PhysicsMesh mesh,
        Vector3d first,
        Vector3d second,
        Vector3d third,
        Vector3d normal,
        Vector3d localOrigin,
        Vector3d localEnd,
        Vector3d localSegmentDirection,
        Fixed64 localSegmentLength,
        Fixed64 localSegmentLengthSqr,
        ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        var triangle = new FixedTriangle(first, second, third);
        if (localSegmentLengthSqr == Fixed64.Zero)
        {
            if (Vector3d.Dot(localOrigin - first, normal).Abs() > Fixed64.Epsilon
                || !triangle.ContainsProjection(localOrigin))
            {
                return false;
            }

            // localOrigin was obtained from this representable world endpoint.
            _ = mesh.GeometryFrame.TryGetPoint(localOrigin, out Vector3d worldOrigin);

            AddIntersectionPoint(worldOrigin, ref outputIntersectionPoints);
            return true;
        }

        Fixed64 denominator = Vector3d.Dot(normal, localSegmentDirection);
        if (denominator.Abs() <= Fixed64.Epsilon)
        {
            if (Vector3d.Dot(localOrigin - first, normal).Abs() > Fixed64.Epsilon)
                return false;

            bool found = false;
            if (triangle.ContainsProjection(localOrigin))
            {
                _ = mesh.GeometryFrame.TryGetPoint(localOrigin, out Vector3d worldOrigin);

                AddIntersectionPoint(worldOrigin, ref outputIntersectionPoints);
                found = true;
            }

            if (triangle.ContainsProjection(localEnd))
            {
                _ = mesh.GeometryFrame.TryGetPoint(localEnd, out Vector3d worldEnd);

                AddIntersectionPoint(worldEnd, ref outputIntersectionPoints);
                found = true;
            }

            return found;
        }

        Fixed64 distance = Vector3d.Dot(first - localOrigin, normal) / denominator;
        if (distance < Fixed64.Zero || distance > localSegmentLength)
            return false;

        Vector3d localPoint = localOrigin + localSegmentDirection * distance;
        if (!triangle.ContainsProjection(localPoint))
            return false;

        // A point on the local segment maps to the same convex combination of
        // the already-representable world endpoints.
        _ = mesh.GeometryFrame.TryGetPoint(localPoint, out Vector3d worldPoint);

        AddIntersectionPoint(worldPoint, ref outputIntersectionPoints);
        return true;
    }

    private void AddIntersectionPoint(Vector3d point, ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!_calculateIntersections)
            return;

        for (int i = 0; i < outputIntersectionPoints.Count; i++)
        {
            if (Vector3d.DistanceSquared(outputIntersectionPoints[i], point) <= Fixed64.Epsilon)
                return;
        }

        outputIntersectionPoints.Add(point);
    }

    private static FixedBoundVolume CreateSegmentBounds(Vector3d origin, Vector3d end)
    {
        Vector3d min = Vector3d.Min(origin, end);
        Vector3d max = Vector3d.Max(origin, end);
        return new FixedBoundVolume(min, max);
    }

    private bool CheckPointInsideSphere(
        FixedBoundSphere sphere,
        ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (!sphere.Contains(_cachedOrigin))
            return false;

        if (_calculateIntersections)
            outputIntersectionPoints.Add(_cachedOrigin);

        return true;
    }

    private void AddFiniteAxisIntersectionInterval(
        Fixed64 entry,
        Fixed64 exit,
        bool startContained,
        bool endInsideStrict,
        ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        AddSegmentIntersectionPoint(entry, ref outputIntersectionPoints);
        if (!startContained
            && exit != entry
            && (exit < _segmentLength || !endInsideStrict))
        {
            AddSegmentIntersectionPoint(exit, ref outputIntersectionPoints);
        }

    }

    private void AddSegmentIntersectionPoint(
        Fixed64 distance,
        ref SwiftList<Vector3d> outputIntersectionPoints) =>
        outputIntersectionPoints.Add(new FixedSegment(_cachedOrigin, _cachedEnd)
            .GetPointAtDistance(distance, _segmentLength));

    private bool CheckPointInsideBox(
        Vector3d min,
        Vector3d max,
        ref SwiftList<Vector3d> outputIntersectionPoints)
    {
        if (_cachedOrigin.X < min.X || _cachedOrigin.X > max.X
            || _cachedOrigin.Y < min.Y || _cachedOrigin.Y > max.Y
            || _cachedOrigin.Z < min.Z || _cachedOrigin.Z > max.Z)
        {
            return false;
        }

        if (_calculateIntersections)
            outputIntersectionPoints.Add(_cachedOrigin);

        return true;
    }

}
