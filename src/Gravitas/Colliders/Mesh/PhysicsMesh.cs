//=======================================================================
// PhysicsMesh.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Collections.Generic;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas.Colliders
{
    /// <summary>
    /// Owns immutable authored triangle topology and committed deterministic runtime mesh geometry.
    /// </summary>
    /// <content>Construction, geometry inspection, and shared state for mesh transformation, topology and queries.</content>
    public partial class PhysicsMesh
    {
        private const int SupportTreeVertexThreshold = 32;
        private const int SupportTreeLeafVertexCount = 8;
        private const int SupportTreeStackCapacity = 64;

        /// <summary>
        /// Maximum accepted vertex count for deterministic runtime mesh construction.
        /// </summary>
        public const int MaxVertexCount = 65535;

        /// <summary>
        /// Maximum accepted triangle count for deterministic runtime mesh construction.
        /// </summary>
        public const int MaxTriangleCount = 131072;


        private readonly Vector3d[] _localVertices;

        private Vector3d[] _scaledLocalVertices;
        private Vector3d[] _preparedScaledLocalVertices;
        private int[]? _supportVertexIndices;
        private SupportTreeNode[]? _supportTreeNodes;
        private SupportTreeNode[]? _preparedSupportTreeNodes;
        private int _supportTreeNodeCount;

        /// <summary>
        /// Holds the source vertices in local mesh space.
        /// </summary>
        internal ReadOnlySpan<Vector3d> LocalVertices => _localVertices;

        /// <summary>
        /// Holds the committed scaled vertices as center-relative local
        /// offsets. Collision relations apply <see cref="Rotation"/> without
        /// materializing absolute world points.
        /// </summary>
        internal ReadOnlySpan<Vector3d> ScaledLocalVertices => _scaledLocalVertices;

        /// <summary>
        /// Number of vertices in the immutable local mesh topology.
        /// </summary>
        public int VertexCount => _localVertices.Length;

        private readonly int[] _triangles;
        /// <summary>Gets the vertex indices for all triangles in source winding order.</summary>
        /// <value>Read-only view of mesh-owned storage. Triangle i uses entries 3i, 3i + 1, and 3i + 2.</value>
        public ReadOnlySpan<int> Triangles => _triangles;

        private readonly int _triangleCount;
        /// <summary>Gets the number of authored triangles.</summary>
        public int TriangleCount => _triangleCount;

        private readonly int[] _convexSatEdgeVertexPairs;
        internal ReadOnlySpan<int> ConvexSatEdgeVertexPairs => _convexSatEdgeVertexPairs;

        /// <summary>Gets the mesh collision mode.</summary>
        public MeshColliderMode Mode { get; }

        /// <summary>
        /// Gets whether the complete exact-position-welded triangle topology is one
        /// connected, consistently wound, closed two-manifold surface.
        /// </summary>
        public bool IsClosedSurface { get; private set; }

        /// <summary>
        /// Gets the current triangle surface area after local scale.
        /// </summary>
        public Fixed64 TotalArea => _scaledTotalArea;

        private int _triangleBvhBuildCount;
        private SwiftFixedBVH<int> _triangleBVH;
        private SwiftFixedBVH<int> _preparedTriangleBVH;

        /// <summary>
        /// Triangle acceleration structure in local mesh space.
        /// </summary>
        internal SwiftFixedBVH<int> TriangleBVH => _triangleBVH;

        /// <summary>Gets the number of committed triangle BVH builds.</summary>
        public int TriangleBvhBuildCount => _triangleBvhBuildCount;

        private FixedQuaternion _rotation = FixedQuaternion.Identity;

        /// <summary>
        /// Gets the committed world-space origin of the mesh's rigid frame.
        /// </summary>
        internal Vector3d Origin => _geometryFrame.IsRigid ? _geometryFrame.RigidOrigin : _position;

        /// <summary>
        /// Gets the committed local-to-world mesh orientation.
        /// </summary>
        internal FixedQuaternion Rotation => _rotation;

        private FixedBoundBox _bounds;
        /// <summary>Gets the committed world-space axis-aligned bounds.</summary>
        public FixedBoundBox Bounds => _bounds;

        private readonly FixedBoundBox _localBounds;

        /// <summary>
        /// Axis-aligned bounds of the source vertices in local mesh space.
        /// </summary>
        public FixedBoundBox LocalBounds => _localBounds;

        /// <summary>Creates a convex runtime mesh at a world-space pose.</summary>
        /// <param name="vertices">Authored local vertices copied at construction, from 3 through PhysicsMesh.MaxVertexCount.</param>
        /// <param name="triangles">Copied vertex indices in winding order. Supply three distinct, in-range indices per nondegenerate triangle, up to PhysicsMesh.MaxTriangleCount triangles.</param>
        /// <param name="position">Authoritative position in world coordinates.</param>
        /// <param name="rotation">Orientation relative to the world axes.</param>
        /// <exception cref="System.ArgumentNullException">A vertex or index array is null.</exception>
        /// <exception cref="System.ArgumentException">There are fewer than three vertices, the index count is not a positive multiple of three, a vertex is unused, or a triangle repeats an index or has area at most Fixed64.Epsilon.</exception>
        /// <exception cref="System.ArgumentOutOfRangeException">A triangle index is outside the vertex array, or the vertex or triangle count exceeds the mesh limit.</exception>
        public PhysicsMesh(Vector3d[] vertices, int[] triangles, Vector3d position, FixedQuaternion rotation)
            : this(vertices, triangles, position, rotation, MeshColliderMode.Convex) { }

        /// <summary>Creates a runtime mesh with an explicit collision mode and world-space pose.</summary>
        /// <param name="vertices">Authored local vertices copied at construction, from 3 through PhysicsMesh.MaxVertexCount.</param>
        /// <param name="triangles">Copied vertex indices in winding order. Supply three distinct, in-range indices per nondegenerate triangle, up to PhysicsMesh.MaxTriangleCount triangles.</param>
        /// <param name="position">Authoritative position in world coordinates.</param>
        /// <param name="rotation">Orientation relative to the world axes.</param>
        /// <param name="mode">Whether triangles define convex collision or a concave surface.</param>
        /// <exception cref="System.ArgumentNullException">A vertex or index array is null.</exception>
        /// <exception cref="System.ArgumentException">There are fewer than three vertices, the index count is not a positive multiple of three, a vertex is unused, or a triangle repeats an index or has area at most Fixed64.Epsilon. The mode must be Convex or Concave.</exception>
        /// <exception cref="System.ArgumentOutOfRangeException">A triangle index is outside the vertex array, or the vertex or triangle count exceeds the mesh limit.</exception>
        public PhysicsMesh(
            Vector3d[] vertices,
            int[] triangles,
            Vector3d position,
            FixedQuaternion rotation,
            MeshColliderMode mode)
            : this(vertices, triangles, mode, colliderOwned: false)
        {
            PrepareTransformation(position, rotation, Vector3d.One, Vector3d.One, null);
            PublishPreparedTransformation();
        }

        private readonly bool _colliderOwned;

        // Collider authoring cannot commit geometry until its owner and part scales are known.
        internal PhysicsMesh(Vector3d[] vertices, int[] triangles, MeshColliderMode mode, bool colliderOwned)
        {
            _colliderOwned = colliderOwned;
            ChronicleGuard.ThrowIfArgument(
                mode != MeshColliderMode.Convex && mode != MeshColliderMode.Concave,
                nameof(mode),
                "Unsupported mesh collider mode.");

            ValidateInput(vertices, triangles);

            Mode = mode;
            _localVertices = new Vector3d[vertices.Length];
            Array.Copy(vertices, _localVertices, vertices.Length);
            _scaledLocalVertices = new Vector3d[vertices.Length];
            _preparedScaledLocalVertices = new Vector3d[vertices.Length];
            _triangles = new int[triangles.Length];
            Array.Copy(triangles, _triangles, triangles.Length);
            _triangleCount = triangles.Length / 3; // 3 vertices per triangle
            _triangleBVH = new SwiftFixedBVH<int>(2 * TriangleCount - 1);
            _preparedTriangleBVH = new SwiftFixedBVH<int>(2 * TriangleCount - 1);
            _scaledFaceAreas = new Fixed64[TriangleCount];
            _preparedScaledFaceAreas = new Fixed64[TriangleCount];
            _scaledFaceNormals = new Vector3d[TriangleCount];
            _preparedScaledFaceNormals = new Vector3d[TriangleCount];

            _localBounds = CalculateBounds(_localVertices);

            // Positive admitted scales preserve authored incidence and planar fill.
            PrepareCoplanarPatches(_localVertices);
            int[] topologyTriangles = _weldedTriangleVertices;
            _convexSatEdgeVertexPairs = Mode == MeshColliderMode.Convex
                ? CreateConvexSatEdgeVertexPairs(_localVertices, topologyTriangles, _triangleCount)
                : Array.Empty<int>();
            if (Mode == MeshColliderMode.Concave)
            {
                IsClosedSurface = EvaluateClosedVolumeTopology(topologyTriangles, out _surfaceClosureValidationResult);
            }

            ReleaseTopologyPreparation();

            if (Mode == MeshColliderMode.Convex && _localVertices.Length > SupportTreeVertexThreshold)
            {
                _supportVertexIndices = CreateSupportVertexIndices(_localVertices.Length);
                _supportTreeNodes = new SupportTreeNode[(2 * _localVertices.Length) - 1];
                _preparedSupportTreeNodes = new SupportTreeNode[(2 * _localVertices.Length) - 1];
            }

        }

        /// <summary>Updates the mesh world-space position and rigid rotation.</summary>
        /// <exception cref="InvalidOperationException">The mesh is owned by a collider.</exception>
        /// <param name="position">Authoritative position in world coordinates.</param>
        /// <param name="rotation">Orientation relative to the world axes.</param>
        public void UpdatePosition(Vector3d position, FixedQuaternion rotation)
        {
            ChronicleGuard.ThrowIfTrue(_colliderOwned, nameof(PhysicsMesh),
                "Collider-owned mesh transformations must be changed through the collider or its host transform.");
            PrepareTransformation(position, rotation, _ownerScale, _partScale, null);
            PublishPreparedTransformation();
        }

        /// <summary>
        /// Updates the mesh center, normalized rigid rotation, and strictly positive authored scale.
        /// </summary>
        /// <exception cref="InvalidOperationException">The mesh is owned by a collider.</exception>
        /// <param name="position">Authoritative position in world coordinates.</param>
        /// <param name="rotation">Orientation relative to the world axes.</param>
        /// <param name="scale">Component-wise scale along the local axes.</param>
        public void UpdateTransform(Vector3d position, FixedQuaternion rotation, Vector3d scale)
        {
            ChronicleGuard.ThrowIfTrue(_colliderOwned, nameof(PhysicsMesh),
                "Collider-owned mesh transformations must be changed through the collider or its host transform.");
            PrepareTransformation(position, rotation, scale, Vector3d.One, null);
            PublishPreparedTransformation();
        }

        private static void ValidateInput(Vector3d[] vertices, int[] triangles)
        {
            ChronicleGuard.ThrowIfNull(vertices, nameof(vertices));
            ChronicleGuard.ThrowIfNull(triangles, nameof(triangles));
            ChronicleGuard.ThrowIfArgument(vertices.Length < 3, nameof(vertices), "Mesh must contain at least three vertices.");
            ChronicleGuard.ThrowIfArgument(triangles.Length == 0 || triangles.Length % 3 != 0, nameof(triangles), "Triangle index count must be a positive multiple of three.");
            ChronicleGuard.ThrowIfArgumentOutOfRange(vertices.Length > MaxVertexCount, vertices.Length, nameof(vertices), "Mesh exceeds the deterministic vertex limit.");

            int triangleCount = triangles.Length / 3;
            ChronicleGuard.ThrowIfArgumentOutOfRange(triangleCount > MaxTriangleCount, triangleCount, nameof(triangles), "Mesh exceeds the deterministic triangle limit.");

            var referencedVertices = new bool[vertices.Length];
            for (int i = 0; i < triangleCount; i++)
            {
                int index0 = triangles[i * 3];
                int index1 = triangles[i * 3 + 1];
                int index2 = triangles[i * 3 + 2];

                ChronicleGuard.ThrowIfArgumentOutOfRange((uint)index0 >= (uint)vertices.Length, vertices.Length, nameof(triangles));
                ChronicleGuard.ThrowIfArgumentOutOfRange((uint)index1 >= (uint)vertices.Length, vertices.Length, nameof(triangles));
                ChronicleGuard.ThrowIfArgumentOutOfRange((uint)index2 >= (uint)vertices.Length, vertices.Length, nameof(triangles));

                ChronicleGuard.ThrowIfArgument(
                    index0 == index1 || index1 == index2 || index2 == index0,
                    nameof(triangles),
                    "Triangle indices must be unique within each triangle.");

                Fixed64 area = new FixedTriangle(
                    vertices[index0],
                    vertices[index1],
                    vertices[index2]).Area;
                ChronicleGuard.ThrowIfArgument(area <= Fixed64.Epsilon, nameof(triangles), "Degenerate triangles are not supported.");

                referencedVertices[index0] = true;
                referencedVertices[index1] = true;
                referencedVertices[index2] = true;
            }

            for (int i = 0; i < referencedVertices.Length; i++)
                ChronicleGuard.ThrowIfArgument(!referencedVertices[i], nameof(vertices), "Every mesh vertex must be referenced by at least one triangle.");
        }

        private void BuildTriangleBVH(
            SwiftFixedBVH<int> bvh,
            ReadOnlySpan<Vector3d> vertices)
        {
            bvh.Clear();
            for (int i = 0; i < _triangleCount; i++)
            {
                int index0 = _triangles[i * 3];
                int index1 = _triangles[i * 3 + 1];
                int index2 = _triangles[i * 3 + 2];
                Vector3d min = Vector3d.Min(Vector3d.Min(vertices[index0], vertices[index1]), vertices[index2]);
                Vector3d max = Vector3d.Max(Vector3d.Max(vertices[index0], vertices[index1]), vertices[index2]);
                bvh.Insert(i, new FixedBoundVolume(min, max));
            }
        }

        private static FixedBoundBox CalculateBounds(Vector3d[] vertices)
        {
            Vector3d min = vertices[0];
            Vector3d max = vertices[0];
            for (int i = 1; i < vertices.Length; i++)
            {
                min = Vector3d.Min(min, vertices[i]);
                max = Vector3d.Max(max, vertices[i]);
            }

            return FixedBoundBox.FromMinMax(min, max);
        }

        /// <summary>Compares deterministic edge uses for topology validation.</summary>
        private static int CompareEdgeUses(EdgeUse first, EdgeUse second)
        {
            if (first.Key != second.Key)
                return first.Key < second.Key ? -1 : 1;

            if (first.TriangleIndex == second.TriangleIndex)
                return 0;

            return first.TriangleIndex < second.TriangleIndex ? -1 : 1;
        }

        /// <summary>Gets the projected mesh area facing a world-space direction.</summary>
        /// <param name="direction">Projection direction in world coordinates.</param>
        /// <returns>Projected area estimate in square world units.</returns>
        public Fixed64 GetFrontalArea(Vector3d direction)
        {
            Fixed64 directionMagnitude = direction.Magnitude;
            if (directionMagnitude <= Fixed64.Epsilon)
                return Fixed64.Zero;

            Vector3d normalizedDirection = direction / directionMagnitude;
            Fixed64 totalArea = Fixed64.Zero;
            for (int i = 0; i < _triangleCount; i++)
            {
                Fixed64 projection = Vector3d.Dot(GetFaceNormalWorld(i), normalizedDirection);
                if (projection > Fixed64.Zero)
                    totalArea += _scaledFaceAreas[i] * FixedMath.Min(projection, Fixed64.One);
            }

            return totalArea;
        }

        internal Signed192 GetQuadraticDragArea(Vector3d direction)
        {
            Signed192 totalArea = default;
            for (int i = 0; i < _triangleCount; i++)
            {
                Fixed64 projection = Vector3d.Dot(GetFaceNormalWorld(i), direction);
                if (projection > Fixed64.Zero)
                {
                    Fixed64 area = _scaledFaceAreas[i] * FixedMath.Min(projection, Fixed64.One);
                    totalArea = WideArithmetic.AddSigned192(totalArea, Signed192.Raw(area));
                }
            }
            return totalArea;
        }

        /// <summary>Gets one triangle's vertices in world space.</summary>
        /// <param name="index">Zero-based index into the triangle sequence.</param>
        /// <param name="first">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="second">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="third">Triangle vertex at the corresponding position in winding order.</param>
        /// <exception cref="System.InvalidOperationException">At least one triangle vertex lies outside the Fixed64 world-coordinate domain.</exception>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="TriangleCount"/>.</exception>
        public void GetTriangleVertices(int index, out Vector3d first, out Vector3d second, out Vector3d third)
        {
            if (TryGetTriangleVertices(index, out first, out second, out third))
                return;

            throw new InvalidOperationException(
                "At least one triangle vertex lies outside the Fixed64 world-coordinate domain.");
        }

        /// <summary>
        /// Attempts to materialize one triangle's absolute world vertices.
        /// Canonical collision and query paths should consume scaled-local
        /// geometry instead.
        /// </summary>
        /// <param name="index">Zero-based index into the triangle sequence.</param>
        /// <param name="first">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="second">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="third">Triangle vertex at the corresponding position in winding order.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        /// <remarks>If any world vertex is unrepresentable, all three outputs are reset to their default values.</remarks>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="TriangleCount"/>.</exception>
        public bool TryGetTriangleVertices(
            int index,
            out Vector3d first,
            out Vector3d second,
            out Vector3d third)
        {
            GetGeometryTriangleVertices(
                index,
                out Vector3d localFirst,
                out Vector3d localSecond,
                out Vector3d localThird);
            bool representable =
                _geometryFrame.TryGetPoint(localFirst, out first)
                & _geometryFrame.TryGetPoint(localSecond, out second)
                & _geometryFrame.TryGetPoint(localThird, out third);
            if (representable)
                return true;

            first = default;
            second = default;
            third = default;
            return false;
        }

        /// <summary>
        /// Gets one triangle's committed scaled vertices in local mesh space.
        /// </summary>
        /// <param name="index">Zero-based index into the triangle sequence.</param>
        /// <param name="first">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="second">Triangle vertex at the corresponding position in winding order.</param>
        /// <param name="third">Triangle vertex at the corresponding position in winding order.</param>
        /// <remarks>The returned scaled coordinates are expressed in the mesh-local chart.</remarks>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="TriangleCount"/>.</exception>
        public void GetLocalTriangleVertices(int index, out Vector3d first, out Vector3d second, out Vector3d third)
        {
            ChronicleGuard.ThrowIfElementIndexInvalid(index, _triangleCount);

            int triangleIndex = index * 3;
            first = _scaledLocalVertices[_triangles[triangleIndex]];
            second = _scaledLocalVertices[_triangles[triangleIndex + 1]];
            third = _scaledLocalVertices[_triangles[triangleIndex + 2]];
        }

        /// <summary>
        /// Gets one triangle's committed scaled normal in local mesh space.
        /// </summary>
        internal Vector3d GetScaledLocalFaceNormal(int index)
        {
            ChronicleGuard.ThrowIfElementIndexInvalid(index, _triangleCount);
            return _scaledFaceNormals[index];
        }

        /// <summary>
        /// Attempts to materialize one scaled vertex in world space.
        /// </summary>
        /// <param name="index">Zero-based index into the vertex sequence.</param>
        /// <param name="vertex">Materialized world-space vertex when representable.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="VertexCount"/>.</exception>
        public bool TryGetVertexWorld(int index, out Vector3d vertex)
        {
            ChronicleGuard.ThrowIfElementIndexInvalid(index, _localVertices.Length);
            return _sourceFrame.TryGetPoint(_localVertices[index], out vertex);
        }

        /// <summary>
        /// Materializes one scaled vertex in world space.
        /// </summary>
        /// <exception cref="InvalidOperationException">
        /// The conceptual vertex lies outside the representable world-coordinate
        /// domain.
        /// </exception>
        /// <param name="index">Zero-based index into the vertex sequence.</param>
        /// <returns>Position of the indexed vertex in world coordinates.</returns>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="VertexCount"/>.</exception>
        public Vector3d GetVertexWorld(int index)
        {
            if (TryGetVertexWorld(index, out Vector3d vertex))
                return vertex;

            throw new InvalidOperationException(
                "The selected vertex lies outside the Fixed64 world-coordinate domain.");
        }

        /// <summary>
        /// Attempts to materialize the world-space vertex with the greatest
        /// projection onto <paramref name="direction"/>, preserving source
        /// vertex order for ties.
        /// </summary>
        /// <param name="direction">Direction in world coordinates.</param>
        /// <param name="vertex">Materialized world-space vertex when representable.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        public bool TryGetSupportVertexWorld(
            Vector3d direction,
            out Vector3d vertex)
        {
            Vector3d localPoint = GetSupportVertexLocal(direction);
            return _geometryFrame.TryGetPoint(localPoint, out vertex);
        }

        /// <summary>
        /// Materializes the world-space vertex with the greatest projection
        /// onto <paramref name="direction"/>, preserving source vertex order
        /// for ties.
        /// </summary>
        /// <exception cref="InvalidOperationException">
        /// The conceptual support vertex lies outside the representable
        /// world-coordinate domain.
        /// </exception>
        /// <param name="direction">Direction in world coordinates.</param>
        /// <returns>World-space support point with maximum projection along the direction.</returns>
        public Vector3d GetSupportVertexWorld(Vector3d direction)
        {
            if (TryGetSupportVertexWorld(direction, out Vector3d vertex))
                return vertex;

            throw new InvalidOperationException(
                "The selected support vertex lies outside the Fixed64 world-coordinate domain.");
        }

        internal Vector3d GetSupportVertexLocal(Vector3d direction)
        {
            SupportDirection localDirection;
            if (!_geometryFrame.IsRigid)
            {
                WideAxis3 covector = _geometryFrame.GetSourceDirectionNumerators(direction);
                if (covector.IsZero) covector = new WideAxis3(Signed320.ExtendValue(Signed192.Signed(1)), default, default);
                localDirection = new SupportDirection(covector);
            }
            else
            {
                Vector3d compact = ConvertWorldDirectionToLocal(direction);
                localDirection = new SupportDirection(compact != Vector3d.Zero ? compact.Normalized : Vector3d.Right);
            }
            if (_supportTreeNodes != null && _supportVertexIndices != null)
                return GeometryVertices[FindSupportVertexIndex(localDirection)];

            int bestIndex = 0;
            for (int index = 1; index < VertexCount; index++)
                if (localDirection.Compare(GeometryVertices[index], GeometryVertices[bestIndex]) > 0) bestIndex = index;
            return GeometryVertices[bestIndex];
        }

        // Exact affine support changes the covector, not the source-space index.
        // Compact calls retain their existing projection and tie behavior.
        private readonly struct SupportDirection
        {
            private readonly Vector3d _compact;
            private readonly WideAxis3 _exact;
            private readonly bool _wide;
            internal SupportDirection(Vector3d compact) { _compact = compact; _exact = default; _wide = false; }
            internal SupportDirection(WideAxis3 exact) { _compact = default; _exact = exact; _wide = true; }
            internal int Compare(Vector3d first, Vector3d second) => _wide
                ? WideArithmetic.SubtractSigned576(Project(first), Project(second)).Sign
                : Vector3d.CompareProjection(first, second, _compact);
            internal Vector3d BoundsPoint(Vector3d min, Vector3d max) => _wide
                ? new Vector3d(_exact.X.Sign >= 0 ? max.X : min.X, _exact.Y.Sign >= 0 ? max.Y : min.Y, _exact.Z.Sign >= 0 ? max.Z : min.Z)
                : GetBoundsSupportPoint(min, max, _compact);
            private Signed576 Project(Vector3d point) => WideArithmetic.AddSigned576(WideArithmetic.AddSigned576(
                WideArithmetic.MultiplySigned320(_exact.X, Signed192.Raw(point.X)),
                WideArithmetic.MultiplySigned320(_exact.Y, Signed192.Raw(point.Y))),
                WideArithmetic.MultiplySigned320(_exact.Z, Signed192.Raw(point.Z)));
        }

        private int FindSupportVertexIndex(in SupportDirection localDirection)
        {
            int bestIndex = 0;
            Span<int> stack = stackalloc int[SupportTreeStackCapacity];
            int stackCount = 0;
            stack[stackCount++] = 0;

            while (stackCount > 0)
            {
                int nodeIndex = stack[--stackCount];
                SupportTreeNode node = _supportTreeNodes![nodeIndex];
                Vector3d upperPoint = localDirection.BoundsPoint(node.Min, node.Max);
                int upperComparison = localDirection.Compare(upperPoint, GeometryVertices[bestIndex]);
                if (upperComparison < 0 || (upperComparison == 0 && node.MinVertexIndex >= bestIndex))
                    continue;

                if (node.IsLeaf)
                {
                    SearchSupportLeaf(node, localDirection, ref bestIndex);
                    continue;
                }

                SupportTreeNode left = _supportTreeNodes[node.Left];
                SupportTreeNode right = _supportTreeNodes[node.Right];

                if (ComesBeforeSupportNode(left, right, localDirection))
                {
                    PushSupportNode(right, bestIndex, localDirection, stack, ref stackCount);
                    PushSupportNode(left, bestIndex, localDirection, stack, ref stackCount);
                    continue;
                }

                PushSupportNode(left, bestIndex, localDirection, stack, ref stackCount);
                PushSupportNode(right, bestIndex, localDirection, stack, ref stackCount);
            }

            return bestIndex;
        }

        private void SearchSupportLeaf(
            SupportTreeNode node,
            in SupportDirection localDirection,
            ref int bestIndex)
        {
            for (int i = 0; i < node.Count; i++)
            {
                int vertexIndex = _supportVertexIndices![node.Start + i];
                Vector3d vertex = GeometryVertices[vertexIndex];
                int projectionComparison = localDirection.Compare(vertex, GeometryVertices[bestIndex]);
                if (projectionComparison < 0 || (projectionComparison == 0 && vertexIndex >= bestIndex))
                    continue;

                bestIndex = vertexIndex;
            }
        }

        private void PushSupportNode(
            SupportTreeNode node,
            int bestIndex,
            in SupportDirection localDirection,
            Span<int> stack,
            ref int stackCount)
        {
            Vector3d upperPoint = localDirection.BoundsPoint(node.Min, node.Max);
            int upperComparison = localDirection.Compare(upperPoint, GeometryVertices[bestIndex]);
            if (upperComparison < 0 || (upperComparison == 0 && node.MinVertexIndex >= bestIndex))
                return;

            stack[stackCount++] = node.Index;
        }

        private static bool ComesBeforeSupportNode(
            SupportTreeNode left,
            SupportTreeNode right,
            in SupportDirection localDirection)
        {
            Vector3d leftPoint = localDirection.BoundsPoint(left.Min, left.Max);
            Vector3d rightPoint = localDirection.BoundsPoint(right.Min, right.Max);
            int projectionComparison = localDirection.Compare(leftPoint, rightPoint);
            if (projectionComparison != 0)
                return projectionComparison > 0;

            return left.MinVertexIndex < right.MinVertexIndex;
        }

        private int BuildSupportTreeNode(
            Vector3d[] vertices,
            int[] vertexIndices,
            SupportTreeNode[] nodes,
            SupportVertexIndexComparer comparer,
            ref int nodeCount,
            int start,
            int count)
        {
            int nodeIndex = nodeCount++;

            CalculateSupportRangeBounds(
                vertices,
                vertexIndices,
                start,
                count,
                out Vector3d min,
                out Vector3d max,
                out int minVertexIndex);
            if (count <= SupportTreeLeafVertexCount)
            {
                nodes[nodeIndex] = SupportTreeNode.CreateLeaf(
                    nodeIndex,
                    min,
                    max,
                    start,
                    count,
                    minVertexIndex);
                return nodeIndex;
            }

            int axis = GetDominantAxis(max - min);
            comparer.Reset(vertices, axis);
            Array.Sort(
                vertexIndices,
                start,
                count,
                comparer);

            int leftCount = count / 2;
            int rightCount = count - leftCount;
            int leftIndex = BuildSupportTreeNode(
                vertices,
                vertexIndices,
                nodes,
                comparer,
                ref nodeCount,
                start,
                leftCount);
            int rightIndex = BuildSupportTreeNode(
                vertices,
                vertexIndices,
                nodes,
                comparer,
                ref nodeCount,
                start + leftCount,
                rightCount);
            nodes[nodeIndex] = SupportTreeNode.CreateBranch(
                nodeIndex,
                min,
                max,
                leftIndex,
                rightIndex,
                minVertexIndex);
            return nodeIndex;
        }

        private void RefitSupportTree(
            Vector3d[] vertices,
            SupportTreeNode[] sourceNodes,
            SupportTreeNode[] targetNodes)
        {
            // Children follow their parent in the immutable preorder topology,
            // so reverse traversal makes both child bounds available first.
            for (int i = _supportTreeNodeCount - 1; i >= 0; i--)
            {
                SupportTreeNode source = sourceNodes[i];
                if (source.IsLeaf)
                {
                    CalculateSupportRangeBounds(
                        vertices,
                        _supportVertexIndices!,
                        source.Start,
                        source.Count,
                        out Vector3d min,
                        out Vector3d max,
                        out int minVertexIndex);
                    targetNodes[i] = SupportTreeNode.CreateLeaf(
                        source.Index,
                        min,
                        max,
                        source.Start,
                        source.Count,
                        minVertexIndex);
                    continue;
                }

                SupportTreeNode left = targetNodes[source.Left];
                SupportTreeNode right = targetNodes[source.Right];
                targetNodes[i] = SupportTreeNode.CreateBranch(
                    source.Index,
                    Vector3d.Min(left.Min, right.Min),
                    Vector3d.Max(left.Max, right.Max),
                    source.Left,
                    source.Right,
                    source.MinVertexIndex);
            }
        }

        private static void CalculateSupportRangeBounds(
            Vector3d[] vertices,
            int[] vertexIndices,
            int start,
            int count,
            out Vector3d min,
            out Vector3d max,
            out int minVertexIndex)
        {
            int firstIndex = vertexIndices[start];
            minVertexIndex = firstIndex;
            min = vertices[firstIndex];
            max = min;
            for (int i = 1; i < count; i++)
            {
                int vertexIndex = vertexIndices[start + i];
                Vector3d vertex = vertices[vertexIndex];
                min = Vector3d.Min(min, vertex);
                max = Vector3d.Max(max, vertex);
                if (vertexIndex < minVertexIndex)
                    minVertexIndex = vertexIndex;
            }
        }

        private static int[] CreateSupportVertexIndices(int vertexCount)
        {
            var indices = new int[vertexCount];
            for (int i = 0; i < indices.Length; i++)
                indices[i] = i;

            return indices;
        }

        private static int GetDominantAxis(Vector3d extents)
        {
            if (extents.X >= extents.Y && extents.X >= extents.Z)
                return 0;

            return extents.Y >= extents.Z ? 1 : 2;
        }

        private static Vector3d GetBoundsSupportPoint(Vector3d min, Vector3d max, Vector3d direction) =>
            new(
                direction.X >= Fixed64.Zero ? max.X : min.X,
                direction.Y >= Fixed64.Zero ? max.Y : min.Y,
                direction.Z >= Fixed64.Zero ? max.Z : min.Z);

        /// <summary>Gets a triangle face normal in world space.</summary>
        /// <param name="index">Zero-based index into the triangle sequence.</param>
        /// <returns>Normal for the indexed triangle in world coordinates.</returns>
        /// <exception cref="System.ArgumentOutOfRangeException"><paramref name="index"/> is negative or greater than or equal to <see cref="TriangleCount"/>.</exception>
        public Vector3d GetFaceNormalWorld(int index)
        {
            ChronicleGuard.ThrowIfElementIndexInvalid(index, _triangleCount);
            if (!_scaleIsExact)
            {
                GetGeometryTriangleVertices(index, out Vector3d a, out Vector3d b, out Vector3d c);
                return WideTriangleRelations.GetScaledTriangleLocalNormal(new FixedTriangle(a, b, c), _sourceFrame)
                    .Transform(_sourceFrame.GeometryBasis).GetNormal(false);
            }
            // A rounded unit face normal fits after any admitted rotation.
            bool represented = _rotation.TryRotate(_scaledFaceNormals[index], out Vector3d worldNormal);
            System.Diagnostics.Debug.Assert(represented);
            return worldNormal.Normalized;
        }

        /// <summary>Writes triangle indices overlapping world-space bounds into a caller-owned buffer.</summary>
        /// <param name="worldBounds">Axis-aligned search bounds in world coordinates.</param>
        /// <param name="result">Caller-owned list cleared before candidate triangle indices are written. A candidate can still require an exact intersection test.</param>
        public void GetTrianglesInWorldBounds(FixedBoundVolume worldBounds, SwiftList<int> result) =>
            GetTrianglesInWorldBounds(worldBounds, result, null);

        internal void GetTrianglesInWorldBounds(FixedBoundVolume worldBounds, SwiftList<int> result, int[]? traversal)
        {
            if (!_geometryFrame.IsRigid)
            {
                // Collider admission requires positive scale; inverse bounds
                // clip to the source domain and cannot be singular here.
                bool inverted = _sourceFrame.TryGetSourceBounds(worldBounds.Min, worldBounds.Max, out FixedBoundBox sourceBounds);
                System.Diagnostics.Debug.Assert(inverted);
                GetTrianglesInGeometryBounds(new FixedBoundVolume(sourceBounds.Min, sourceBounds.Max), result, traversal);
                return;
            }
            FixedBoundBox localBounds =
                FixedBoundBox.FromRelativeRotatedBoundsClippedToDomain(
                    Vector3d.Zero,
                    FixedQuaternion.Identity,
                    worldBounds.Min,
                    worldBounds.Max,
                    _geometryFrame.RigidOrigin,
                    _rotation);
            GetTrianglesInGeometryBounds(
                new FixedBoundVolume(localBounds.Min, localBounds.Max),
                result, traversal);
        }

        /// <summary>Writes triangle indices overlapping scaled-local bounds into a caller-owned buffer.</summary>
        /// <param name="localBounds">Axis-aligned search bounds in scaled mesh-local coordinates.</param>
        /// <param name="result">Caller-owned list cleared before candidate triangle indices are written. A candidate can still require an exact intersection test.</param>
        public void GetTrianglesInLocalBounds(FixedBoundVolume localBounds, SwiftList<int> result)
        {
            result.FastClear();
            if (_geometryUsesSource)
            {
                bool inverted = _sourceFrame.TryGetSourceBoundsFromScaledLocal(localBounds.Min, localBounds.Max, out FixedBoundBox source);
                System.Diagnostics.Debug.Assert(inverted);
                TriangleBVH.Query(new FixedBoundVolume(source.Min, source.Max), result);
            }
            else TriangleBVH.Query(localBounds, result);
        }

        /// <summary>
        /// Attempts to express a world point in the committed scaled-local
        /// mesh frame without saturating the relative displacement.
        /// </summary>
        /// <param name="worldPoint">Position expressed in world coordinates.</param>
        /// <param name="localPoint">Point in local coordinates before applying the frame rotation and translation.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        public bool TryConvertWorldToScaledLocal(
            Vector3d worldPoint,
            out Vector3d localPoint) =>
            _sourceFrame.TryGetScaledLocalPointIn(worldPoint, out localPoint);

        /// <summary>
        /// Expresses a world point in the committed scaled-local mesh frame.
        /// </summary>
        /// <exception cref="InvalidOperationException">
        /// The exact relative displacement lies outside the representable
        /// coordinate domain.
        /// </exception>
        /// <param name="worldPoint">Position expressed in world coordinates.</param>
        /// <returns>Position expressed in the destination local frame.</returns>
        public Vector3d ConvertWorldToScaledLocal(Vector3d worldPoint)
        {
            if (TryConvertWorldToScaledLocal(worldPoint, out Vector3d localPoint))
                return localPoint;

            throw new InvalidOperationException(
                "The world point cannot be represented in the mesh's scaled-local frame.");
        }

        /// <summary>
        /// Attempts to materialize a scaled-local mesh point in world space.
        /// </summary>
        /// <param name="scaledLocalPoint">Position in the scaled mesh-local coordinate frame.</param>
        /// <param name="worldPoint">Position expressed in world coordinates.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        public bool TryConvertScaledLocalToWorld(
            Vector3d scaledLocalPoint,
            out Vector3d worldPoint) =>
            _sourceFrame.GetScaledLocalPoint(scaledLocalPoint).TryGetPoint(out worldPoint);

        /// <summary>
        /// Materializes a scaled-local mesh point in world space.
        /// </summary>
        /// <exception cref="InvalidOperationException">
        /// The conceptual world point lies outside the representable
        /// coordinate domain.
        /// </exception>
        /// <param name="scaledLocalPoint">Position in the scaled mesh-local coordinate frame.</param>
        /// <returns>Absolute position in world coordinates.</returns>
        public Vector3d ConvertScaledLocalToWorld(Vector3d scaledLocalPoint)
        {
            if (TryConvertScaledLocalToWorld(
                    scaledLocalPoint,
                    out Vector3d worldPoint))
            {
                return worldPoint;
            }

            throw new InvalidOperationException(
                "The scaled-local point lies outside the Fixed64 world-coordinate domain.");
        }

        internal FixedPointAnchor CreatePointAnchor(
            Vector3d geometryPoint)
        {
            if (_geometryFrame.IsRigid)
                return FixedPointAnchor.FromValidatedFrame(_geometryFrame.RigidOrigin, _rotation, geometryPoint);

            // Production callers supply an admitted vertex or finite convex
            // witness: its offset from the mesh center is bounded by reach.
            bool represented = _geometryFrame.GetPoint(geometryPoint).TryGetLocalPointIn(_position,
                FixedQuaternion.Identity, out Vector3d offset);
            System.Diagnostics.Debug.Assert(represented);
            return FixedPointAnchor.FromValidatedFrame(_position, FixedQuaternion.Identity, offset);
        }

        /// <summary>
        /// Attempts to express a world-space direction in the committed
        /// scaled-local mesh frame.
        /// </summary>
        /// <param name="worldDirection">Direction expressed in world axes.</param>
        /// <param name="localDirection">Direction in mesh-local axes when conversion succeeds.</param>
        /// <returns>True if the requested result can be represented. Use the output only on success.</returns>
        public bool TryConvertWorldDirectionToLocal(
            Vector3d worldDirection,
            out Vector3d localDirection) =>
            _rotation.Inverse().TryRotate(
                worldDirection,
                out localDirection);

        /// <summary>
        /// Expresses a world-space direction in the committed scaled-local
        /// mesh frame.
        /// </summary>
        /// <param name="worldDirection">Direction expressed in world axes.</param>
        /// <returns>Direction expressed along the mesh's local axes.</returns>
        /// <exception cref="System.InvalidOperationException">The world direction cannot be represented in the mesh's scaled-local frame.</exception>
        public Vector3d ConvertWorldDirectionToLocal(
            Vector3d worldDirection)
        {
            if (TryConvertWorldDirectionToLocal(
                    worldDirection,
                    out Vector3d localDirection))
            {
                return localDirection;
            }

            throw new InvalidOperationException(
                "The world direction cannot be represented in the mesh's scaled-local frame.");
        }

        private readonly struct EdgeUse
        {
            private EdgeUse(long key, int direction, int triangleIndex)
            {
                Key = key;
                Direction = direction;
                TriangleIndex = triangleIndex;
            }

            public long Key { get; }

            public int StartVertexIndex => (int)(Key >> 32);

            // Mask explicitly: ARM64 Tier0 can retain upper key bits in a narrowed getter return.
            public int EndVertexIndex => (int)(Key & uint.MaxValue);

            public int Direction { get; }

            public int TriangleIndex { get; }

            public static EdgeUse Create(int start, int end, int triangleIndex)
            {
                int min = start < end ? start : end;
                int max = start < end ? end : start;
                long key = ((long)min << 32) | (uint)max;
                int direction = start == min ? 1 : -1;
                return new EdgeUse(key, direction, triangleIndex);
            }
        }

        private readonly struct TriangleUse
        {
            private TriangleUse(int a, int b, int c)
            {
                A = a;
                B = b;
                C = c;
            }

            public int A { get; }

            public int B { get; }

            public int C { get; }

            public static TriangleUse Create(int first, int second, int third)
            {
                int a = first;
                int b = second;
                int c = third;

                if (a > b)
                    (a, b) = (b, a);
                if (b > c)
                    (b, c) = (c, b);
                if (a > b)
                    (a, b) = (b, a);

                return new TriangleUse(a, b, c);
            }
        }

        private readonly struct SupportTreeNode
        {
            private SupportTreeNode(
                int index,
                Vector3d min,
                Vector3d max,
                int left,
                int right,
                int start,
                int count,
                int minVertexIndex)
            {
                Index = index;
                Min = min;
                Max = max;
                Left = left;
                Right = right;
                Start = start;
                Count = count;
                MinVertexIndex = minVertexIndex;
            }

            public int Index { get; }

            public Vector3d Min { get; }

            public Vector3d Max { get; }

            public int Left { get; }

            public int Right { get; }

            public int Start { get; }

            public int Count { get; }

            public int MinVertexIndex { get; }

            public bool IsLeaf => Count > 0;

            public static SupportTreeNode CreateLeaf(
                int index,
                Vector3d min,
                Vector3d max,
                int start,
                int count,
                int minVertexIndex) =>
                new(index, min, max, -1, -1, start, count, minVertexIndex);

            public static SupportTreeNode CreateBranch(
                int index,
                Vector3d min,
                Vector3d max,
                int left,
                int right,
                int minVertexIndex) =>
                new(index, min, max, left, right, 0, 0, minVertexIndex);
        }

        private sealed class SupportVertexIndexComparer : IComparer<int>
        {
            private Vector3d[] _vertices = Array.Empty<Vector3d>();
            private int _axis;

            public void Reset(Vector3d[] vertices, int axis)
            {
                _vertices = vertices;
                _axis = axis;
            }

            public int Compare(int first, int second)
            {
                Fixed64 firstValue = GetAxisValue(_vertices[first], _axis);
                Fixed64 secondValue = GetAxisValue(_vertices[second], _axis);
                int valueComparison = firstValue.CompareTo(secondValue);
                if (valueComparison != 0)
                    return valueComparison;

                return first.CompareTo(second);
            }

            private static Fixed64 GetAxisValue(Vector3d vertex, int axis)
            {
                return axis switch
                {
                    0 => vertex.X,
                    1 => vertex.Y,
                    _ => vertex.Z
                };
            }
        }
    }
}
