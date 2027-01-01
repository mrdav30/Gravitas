using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class GravitasQuery3DServiceRaycastTests
{
    private static readonly PhysicsLayerMask IncludeLayerZero = PhysicsLayerMask.FromLayer(0);

    [Fact]
    public void Raycast_DiagonalThroughOneCell_VisitsOnlyCollidersSharingAnActualVoxel()
    {
        using var context = GravitasWorldContext.CreateOwned();
        Vector3d end = new(7, 0, 7);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, end), out _));
        var corner = CreateSeamSphere(context, new Vector3d(0, 0, 7));
        var target = CreateSeamSphere(context, new Vector3d(4, 0, 4));
        var hits = new SwiftList<Physics3DHit>();

        // Both colliders are inside the enclosing box. Even though the corner
        // would miss geometrically, it must never receive this query's stamp.
        var previous = corner.RaycastVersion;
        Assert.Equal(1, context.Query3D.RaycastAll(Vector3d.Zero, end, PhysicsLayerMask.All, hits));
        Assert.Same(target, hits[0].Collider);
        Assert.Equal(previous, corner.RaycastVersion);
        Assert.Equal(context.Query3D.RaycastVersion, target.RaycastVersion);
    }

    [Theory]
    [InlineData(false, 0)]
    [InlineData(false, 1)]
    [InlineData(false, 2)]
    [InlineData(false, 3)]
    [InlineData(false, 4)]
    [InlineData(true, 0)]
    [InlineData(true, 1)]
    [InlineData(true, 2)]
    [InlineData(true, 3)]
    [InlineData(true, 4)]
    public void Raycast_AlongGridSeam_ReturnsEachSphereOnceInDistanceOrder(bool split, int quarterOffset)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Vector3d min = new(-1, 0, 0);
        Vector3d max = new(1, 0, 1);
        if (split)
        {
            Assert.True(context.World.TryAddGrid(new GridConfiguration(min, new Vector3d(1, 0, 0)), out _));
            Assert.True(context.World.TryAddGrid(new GridConfiguration(new Vector3d(-1, 0, 1), max), out _));
        }
        else
            Assert.True(context.World.TryAddGrid(new GridConfiguration(min, max), out _));

        // Register the farther sphere first so registration order cannot satisfy hit ordering.
        LSSphereCollider far = CreateSeamSphere(context, new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Half));
        LSSphereCollider near = CreateSeamSphere(context, Vector3d.Forward * Fixed64.Half);
        Fixed64 z = Fixed64.FromFraction(quarterOffset, 4);
        Vector3d start = new(-Fixed64.One, Fixed64.Zero, z);
        Vector3d end = new(Fixed64.One, Fixed64.Zero, z);
        var hits = new SwiftList<Physics3DHit>();

        bool found = context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out var closest, PhysicsLayerMask.All);
        int count = context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits);

        Assert.Equal((true, 2), (found, count));
        Assert.Same(near, closest.Collider);
        Assert.Equal(closest, hits[0]);
        Assert.Same(far, hits[1].Collider);
        Assert.True(hits[0].Distance < hits[1].Distance);
        if (z == Fixed64.Half)
            Assert.Equal(Fixed64.Quarter, closest.Distance);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void Raycast_AlongSparseGridSeam_FindsSphereInEitherAdjoiningPhysicalVoxel(int residentZ)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var gridIds = new ushort[2];
        for (int z = 0; z <= 1; z++)
            Assert.True(context.World.TryAddGrid(new GridConfiguration(new Vector3d(-1, 0, z), new Vector3d(1, 0, z),
                layout: new GridLayout(GridStorageKind.Sparse)), out gridIds[z]));

        LSSphereCollider sphere = CreateSeamSphere(context, Vector3d.Forward * Fixed64.Half);
        Vector3d start = new(-Fixed64.One, Fixed64.Zero, Fixed64.Half);
        Vector3d end = new(Fixed64.One, Fixed64.Zero, Fixed64.Half);
        var hits = new SwiftList<Physics3DHit>();
        Assert.False(context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out _, PhysicsLayerMask.All));
        Assert.Equal(0, context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits));

        // The other side stays a sparse hole. A ray on the common face must visit this side too.
        Assert.True(context.World.ActiveGrids[gridIds[residentZ]].TryAddVoxel(new VoxelIndex(1, 0, 0), out _));
        bool found = context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out var closest, PhysicsLayerMask.All);
        int count = context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits);

        Assert.Equal((true, 1), (found, count));
        Assert.Same(sphere, closest.Collider);
        Assert.Equal(Fixed64.Quarter, closest.Distance);
        Assert.Equal(closest, hits[0]);
    }

    [Fact]
    public void Raycast_AlongSparseGridSeam_RequiresAnAttachedPartitionAlongTheSegment()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        Assert.True(context.World.TryAddGrid(new GridConfiguration(new Vector3d(-1, 0, 0), new Vector3d(1, 0, 1),
            layout: new GridLayout(new GridDimensions(2), GridStorageKind.Sparse)), out ushort gridId));
        VoxelGrid grid = context.World.ActiveGrids[gridId];
        Assert.True(grid.TryAddVoxel(new VoxelIndex(1, 0, 0), out var first));
        Assert.True(grid.TryAddVoxel(new VoxelIndex(2, 0, 0), out var second));
        var circle = new LSCircleCollider2D(Fixed64.Half);
        circle.InitializeWithNoBody(new TestMatterAgent(context));
        LSSphereCollider sphere = CreateSeamSphere(context, Vector3d.Forward * Fixed64.Half);

        // The sphere protrudes into z=1, but this segment lies entirely in sparse holes.
        var hits = new SwiftList<Physics3DHit>();
        Vector3d holeStart = new(-1, 0, 1);
        Vector3d holeEnd = new(1, 0, 1);
        Assert.False(context.Query3D.Raycast(holeStart, Vector3d.Right, Fixed64.Two, out _, PhysicsLayerMask.All));
        Assert.Equal(0, context.Query3D.RaycastAll(holeStart, holeEnd, PhysicsLayerMask.All, hits));

        Vector3d start = new(-Fixed64.One, Fixed64.Zero, Fixed64.Half);
        Vector3d end = new(Fixed64.One, Fixed64.Zero, Fixed64.Half);
        Assert.True(grid.TryGetScanCell(first!.ScanCellKey, out var firstCell));
        Assert.True(firstCell!.TryRemovePartition<PhysicsPartition>(firstCell.WorldIndex));
        Assert.True(firstCell.TryGetPartition<PhysicsPartition2D>(firstCell.WorldIndex, out _));
        Assert.True(context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out var closest, PhysicsLayerMask.All));
        Assert.Same(sphere, closest.Collider);
        Assert.Equal(1, context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits));
        Assert.Equal(closest, hits[0]);

        Assert.True(grid.TryGetScanCell(second!.ScanCellKey, out var secondCell));
        Assert.True(secondCell!.TryRemovePartition<PhysicsPartition>(secondCell.WorldIndex));
        Assert.False(context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out _, PhysicsLayerMask.All));
        Assert.Equal(0, context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits));
        Assert.Empty(hits);
    }

    [Theory]
    [InlineData(HexOrientation.PointyTop)]
    [InlineData(HexOrientation.FlatTop)]
    public void Raycast_AlongHexLayerSeam_HitsOnTheCommonFace(HexOrientation orientation)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var metrics = GridTopologyMetrics.Hex(Fixed64.One, Fixed64.One, orientation);
        for (int y = 0; y <= 1; y++)
        {
            Vector3d center = new(0, y, 0);
            Assert.True(context.World.TryAddGrid(new GridConfiguration(center, center,
                topologyKind: GridTopologyKind.HexPrism, topologyMetrics: metrics), out _));
        }
        LSSphereCollider sphere = CreateSeamSphere(context, Vector3d.Up * Fixed64.Half);
        Vector3d start = new(-Fixed64.One, Fixed64.Half, Fixed64.Zero);
        Vector3d end = new(Fixed64.One, Fixed64.Half, Fixed64.Zero);
        var hits = new SwiftList<Physics3DHit>();
        bool found = context.Query3D.Raycast(start, Vector3d.Right, Fixed64.Two, out var closest, PhysicsLayerMask.All);
        int count = context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits);

        Assert.Equal((true, 1), (found, count));
        Assert.Same(sphere, closest.Collider);
        Assert.Equal(Fixed64.Quarter, closest.Distance);
        Assert.Equal(closest, hits[0]);
    }

    private static LSSphereCollider CreateSeamSphere(GravitasWorldContext context, Vector3d position)
    {
        var sphere = new LSSphereCollider { Radius = Fixed64.FromFraction(3, 4) };
        var transform = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
        sphere.InitializeWithNoBody(new TestMatterAgent(context, transform));
        return sphere;
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void Raycast_ShouldKeepTangentAtLastRepresentableDistance(int rawReduction)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var sphere = new LSSphereCollider { Radius = Fixed64.One };
        scene.InitializeStaticCollider(sphere, Vector3d.Up);
        Fixed64 length = Fixed64.MaxValue - Fixed64.FromRaw(rawReduction);
        Vector3d start = Vector3d.Left * length;
        var query = scene.Context.Query3D;
        var hits = new SwiftList<Physics3DHit>();

        bool found = query.Raycast(start, Vector3d.Right, length, out var closest, PhysicsLayerMask.All);
        int count = query.RaycastAll(start, Vector3d.Zero, PhysicsLayerMask.All, hits);

        Assert.Equal((true, 1), (found, count));
        Assert.Same(sphere, closest.Collider);
        Assert.Equal(length, closest.Distance);
        Assert.Equal(Vector3d.Zero, closest.Point);
        Assert.Equal(Vector3d.Down, closest.Normal);
        Assert.Equal(closest, hits[0]);
    }

    [Fact]
    public void Raycast_ShouldOrderMaximumDistanceTiesByColliderId()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var first = new LSSphereCollider { Radius = Fixed64.One };
        var second = new LSSphereCollider { Radius = Fixed64.One };
        scene.InitializeStaticCollider(first, Vector3d.Up);
        scene.InitializeStaticCollider(second, Vector3d.Down);
        var query = scene.Context.Query3D;
        Vector3d start = Vector3d.Left * Fixed64.MaxValue;
        var hits = new SwiftList<Physics3DHit>();

        Assert.Equal(2, query.RaycastAll(start, Vector3d.Zero, PhysicsLayerMask.All, hits));
        Assert.Same(first, hits[0].Collider);
        Assert.Same(second, hits[1].Collider);
        Assert.Equal(Fixed64.MaxValue, hits[0].Distance);
        Assert.Equal(Fixed64.MaxValue, hits[1].Distance);
        Assert.True(query.Raycast(start, Vector3d.Right, Fixed64.MaxValue, out var closest, PhysicsLayerMask.All));
        Assert.Equal(hits[0], closest);
    }

    [Fact]
    public void RaycastBatch_ShouldDistinguishDiagonalTangentsOneRawUnitApartNearMaximum()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var far = new LSSphereCollider { Radius = Fixed64.One };
        var near = new LSSphereCollider { Radius = Fixed64.One };
        scene.InitializeStaticCollider(far, Vector3d.Up);
        var nearPoint = new Vector3d(-Fixed64.MinIncrement, Fixed64.Zero, -Fixed64.MinIncrement);
        scene.InitializeStaticCollider(near, nearPoint + Vector3d.Up);

        // Rounding sqrt(2 * c²) for c and c - 1 gives MaxValue - 1 and MaxValue - 2 raw.
        var c = Fixed64.FromRaw(6_521_908_912_666_391_105L);
        var start = new Vector3d(-c, Fixed64.Zero, -c);
        var requests = new[] { new PhysicsRaycast3DRequest(start, Vector3d.Zero, PhysicsLayerMask.All) };
        var closest = new Physics3DHit[1];
        var hits = new SwiftList<Physics3DHit>();
        var ranges = new PhysicsQueryHitRange[1];
        var query = scene.Context.Query3D;

        Assert.Equal(2, query.RaycastAllBatch(requests, hits, ranges));
        Assert.Equal(2, ranges[0].Count);
        Assert.Same(near, hits[0].Collider);
        Assert.Equal(nearPoint, hits[0].Point);
        Assert.Equal(Fixed64.FromRaw(long.MaxValue - 2), hits[0].Distance);
        Assert.Same(far, hits[1].Collider);
        Assert.Equal(Fixed64.FromRaw(long.MaxValue - 1), hits[1].Distance);
        Assert.Equal(1, query.RaycastBatch(requests, closest));
        Assert.Equal(hits[0], closest[0]);
    }

    [Fact]
    public void Raycast_ShouldRejectUnrepresentableIntersectionDistance()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var collider = new UnsupportedTestCollider3D { RayIntersectionOverride = Vector3d.Right };
        scene.InitializeStaticCollider(collider, Vector3d.Zero);

        Assert.False(scene.Context.Query3D.Raycast(Vector3d.Left * Fixed64.MaxValue,
            Vector3d.Right, Fixed64.MaxValue, out var hit, PhysicsLayerMask.All));
        Assert.Equal(default, hit);
    }

    [Fact]
    public void RaycastAll_ShouldReturnHitsOrderedByDistanceWithinContext()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider near = CreateDynamicSphere(context, new Vector3d(0, 0, 0));
        LSSphereCollider far = CreateDynamicSphere(context, Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .RaycastAll(Vector(-2, 0, 0), Vector(4, 0, 0), IncludeLayerZero, hits);

        count.Should().Be(2);
        hits[0].Collider?.Id.Should().Be(near.Id);
        hits[1].Collider?.Id.Should().Be(far.Id);
        hits[0].Distance.Should().BeLessThan(hits[1].Distance);
    }

    [Fact]
    public void RaycastAll_WithFiniteAxisHitsOneSpatialRawApart_ShouldPreserveDistanceOrder()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        const long RawUnitsPerWhole = 4_294_967_296L;
        const long NearCenterRaw = 3L * RawUnitsPerWhole;

        LSCapsuleCollider far = CreateDynamicCapsule(
            context,
            new Vector3d(Fixed64.FromRaw(NearCenterRaw + 1L), Fixed64.Zero, Fixed64.Zero));
        LSCapsuleCollider near = CreateDynamicCapsule(
            context,
            new Vector3d(Fixed64.FromRaw(NearCenterRaw), Fixed64.Zero, Fixed64.Zero));
        var hits = new SwiftList<Physics3DHit>(2);

        int count = context.Query3D.RaycastAll(
            Vector(-4, 0, 0),
            Vector(6, 0, 0),
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[1].Collider.Should().BeSameAs(far);
        hits[0].Distance.Should().Be(Fixed64.FromRaw(6L * RawUnitsPerWhole));
        hits[1].Distance.Should().Be(Fixed64.FromRaw((6L * RawUnitsPerWhole) + 1L));
    }

    [Fact]
    public void Raycast_ShouldHitHorizontalVerticalAndDiagonalSegments()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);

        bool horizontalHit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit horizontal,
            IncludeLayerZero);
        bool verticalHit = context.Query3D.Raycast(
            Vector(0, -2, 0),
            Vector3d.Up,
            (Fixed64)4,
            out Physics3DHit vertical,
            IncludeLayerZero);
        bool diagonalHit = context.Query3D.Raycast(
            Vector(-2, -2, -2),
            new Vector3d(1, 1, 1).Normalized,
            (Fixed64)4,
            out Physics3DHit diagonal,
            IncludeLayerZero);

        horizontalHit.Should().BeTrue();
        verticalHit.Should().BeTrue();
        diagonalHit.Should().BeTrue();
        horizontal.Collider.Should().BeSameAs(collider);
        vertical.Collider.Should().BeSameAs(collider);
        diagonal.Collider.Should().BeSameAs(collider);
        horizontal.Distance.Should().BeLessThan(vertical.Distance + Fixed64.Epsilon);
    }

    [Fact]
    public void Raycast_ShouldReturnZeroDistanceWhenSegmentStartsInsideCollider()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            new Vector3d(Fixed64.FromFraction(1, 4), Fixed64.Zero, Fixed64.Zero),
            Vector3d.Right,
            (Fixed64)2,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        rayHit.Collider.Should().BeSameAs(collider);
        rayHit.Distance.Should().Be(Fixed64.Zero);
        rayHit.Point.Should().Be(new Vector3d(Fixed64.FromFraction(1, 4), Fixed64.Zero, Fixed64.Zero));
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 0)]
    [InlineData(1, -1)]
    public void Raycast_WithInvalidDirectionOrDistance_ShouldReturnFalse(int directionX, int maxDistance)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            Vector3d.Right * (Fixed64)directionX,
            Vector3d.Right * (Fixed64)directionX,
            (Fixed64)maxDistance,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        rayHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void Raycast_WithSmallRepresentableDirection_ShouldUseRobustNormalization()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero),
            (Fixed64)4,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        rayHit.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void Raycast_WithSaturatedDirectionalEndpoint_ShouldRejectBeforeTracing()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();

        bool hit = context.Query3D.Raycast(
            new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.Zero, Fixed64.Zero),
            Vector3d.Right,
            (Fixed64)2,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        rayHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void RaycastAll_WithZeroLengthSegment_ShouldReturnZeroAndClearResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit> { new() };

        int count = context.Query3D.RaycastAll(Vector3d.Zero, Vector3d.Zero, IncludeLayerZero, hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void RaycastAll_WithExtremeEndpointDifferences_ShouldRejectAndClearResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var hits = new SwiftList<Physics3DHit> { new() };
        Vector3d componentStart = new(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero);
        Vector3d componentEnd = new(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero);
        Vector3d magnitudeEnd = new(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero);

        context.Query3D.RaycastAll(componentStart, componentEnd, IncludeLayerZero, hits).Should().Be(0);
        context.Query3D.RaycastAll(Vector3d.Zero, magnitudeEnd, IncludeLayerZero, hits).Should().Be(0);

        hits.Should().BeEmpty();
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void Raycast_WithEqualDistanceHits_ShouldUseColliderIdTieBreaker()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider first = CreateDynamicSphere(context, Vector3d.Zero);
        _ = CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        rayHit.Collider.Should().BeSameAs(first);
    }

    [Fact]
    public void Raycast_WithOutOfOrderCompoundIntersections_ShouldReturnNearestSurface()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider compound = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right),
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Left)),
            Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            Vector(-4, 0, 0),
            Vector3d.Right,
            (Fixed64)8,
            out Physics3DHit raycastHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        raycastHit.Collider.Should().BeSameAs(compound);
        raycastHit.Point.Should().Be(new Vector3d(Fixed64.FromFraction(-3, 2), Fixed64.Zero, Fixed64.Zero));
        raycastHit.Distance.Should().Be(Fixed64.FromFraction(5, 2));
    }

    [Fact]
    public void Raycast_WhenExtensibleColliderReportsHitWithoutPoint_ShouldRejectMalformedHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicCollider(
            context,
            new UnsupportedTestCollider3D { ReportRayOverlapWithoutIntersection = true },
            Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit raycastHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        raycastHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void Raycast_ShouldHitCylinderSideAndCaps()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider collider = CreateDynamicCylinder(context, Vector3d.Zero);

        bool sideHit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit side,
            IncludeLayerZero);
        bool capHit = context.Query3D.Raycast(
            Vector(0, 2, 0),
            -Vector3d.Up,
            (Fixed64)4,
            out Physics3DHit cap,
            IncludeLayerZero);

        sideHit.Should().BeTrue();
        capHit.Should().BeTrue();
        side.Collider.Should().BeSameAs(collider);
        cap.Collider.Should().BeSameAs(collider);
        side.Point.Should().Be(new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        cap.Point.Should().Be(new Vector3d(Fixed64.Zero, Fixed64.Half, Fixed64.Zero));
        side.Normal.Should().Be(-Vector3d.Right);
        cap.Normal.Should().Be(Vector3d.Up);
    }

    [Fact]
    public void Raycast_ShouldClipRotatedCuboidInLocalSpace()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var collider = new LSCuboidCollider
        {
            Size = new Vector3d((Fixed64)2, Fixed64.One, Fixed64.One)
        };
        CreateDynamicCollider(
            context,
            collider,
            Vector3d.Zero,
            FixedQuaternion.FromAxisAngle(Vector3d.Up, FixedMath.DegToRad((Fixed64)45)));

        bool hit = context.Query3D.Raycast(
            Vector(-4, 0, 0),
            Vector3d.Right,
            (Fixed64)8,
            out Physics3DHit rayHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        rayHit.Collider.Should().BeSameAs(collider);
        rayHit.Point.X.Should().BeLessThan(Fixed64.Zero);
        rayHit.Point.Z.Abs().Should().BeLessThan(Fixed64.FromFraction(1, 256));
    }

    [Fact]
    public void RaycastAll_ShouldReturnNoHitsWhenSegmentMissesCollider()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .RaycastAll(Vector(-2, 2, 0), Vector(2, 2, 0), IncludeLayerZero, hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
    }

    [Fact]
    public void RaycastAll_ShouldResolveColliderIdsThroughOwningContext()
    {
        using GravitasWorldContext contextA = GravitasWorldContext.CreateOwned();
        using GravitasWorldContext contextB = GravitasWorldContext.CreateOwned();
        LSSphereCollider colliderA = CreateDynamicSphere(contextA, new Vector3d(0, 0, 0));
        LSSphereCollider colliderB = CreateDynamicSphere(contextB, new Vector3d(0, 0, 0));
        var hitsA = new SwiftList<Physics3DHit>();
        var hitsB = new SwiftList<Physics3DHit>();
        colliderA.Id.Should().Be(colliderB.Id);
        uint versionABefore = contextA.Query3D.RaycastVersion;
        uint versionBBefore = contextB.Query3D.RaycastVersion;

        int countA = contextA.Query3D
            .RaycastAll(Vector(-2, 0, 0), Vector(2, 0, 0), IncludeLayerZero, hitsA);
        int countB = contextB.Query3D
            .RaycastAll(Vector(-2, 0, 0), Vector(2, 0, 0), IncludeLayerZero, hitsB);

        countA.Should().Be(1);
        countB.Should().Be(1);
        hitsA[0].Collider.Should().BeSameAs(colliderA);
        hitsB[0].Collider.Should().BeSameAs(colliderB);
        contextA.Query3D.RaycastVersion.Should().Be(versionABefore + 1);
        contextB.Query3D.RaycastVersion.Should().Be(versionBBefore + 1);
    }

    [Fact]
    public void RaycastAll_WithColliderSpanningManyVoxels_ShouldReturnSingleColliderHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateLargeDynamicSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .RaycastAll(Vector(-4, 0, 0), Vector(4, 0, 0), IncludeLayerZero, hits);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void Raycast_WithEndOutsideOwnedGrid_ShouldStillReturnTraversedHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)12,
            out Physics3DHit raycastHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        raycastHit.Collider.Should().BeSameAs(collider);
        raycastHit.Distance.Should().Be(Fixed64.FromFraction(3, 2));
    }

    [Fact]
    public void RaycastVersionWrap_ShouldNotSuppressColliderFromPreviousVersionOneQuery()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);
        collider.RaycastVersion = 1;
        context.Query3D.RaycastVersion = uint.MaxValue;

        bool hit = context.Query3D.Raycast(
            Vector(-2, 0, 0),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit raycastHit,
            IncludeLayerZero);

        context.Query3D.RaycastVersion.Should().Be(1);
        hit.Should().BeTrue();
        raycastHit.Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void RaycastAll_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider near = CreateDynamicSphere(context, Vector3d.Zero);
        LSSphereCollider far = CreateDynamicSphere(context, Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .RaycastAll(Vector(-2, 0, 0), Vector(4, 0, 0), IncludeLayerZero, hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[1].Collider.Should().BeSameAs(far);

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(
            () => context.Query3D.RaycastAll(Vector(-2, 0, 0), Vector(4, 0, 0), IncludeLayerZero, hits));

        allocatedBytes.Should().Be(0);
    }

    private static Vector3d Vector(int x, int y, int z) => new((Fixed64)x, (Fixed64)y, (Fixed64)z);

    private static LSSphereCollider CreateDynamicSphere(GravitasWorldContext context, Vector3d position)
    {
        return CreateDynamicCollider(context, new LSSphereCollider(), position);
    }

    private static LSCylinderCollider CreateDynamicCylinder(GravitasWorldContext context, Vector3d position)
    {
        return CreateDynamicCollider(context, new LSCylinderCollider(), position);
    }

    private static LSCapsuleCollider CreateDynamicCapsule(GravitasWorldContext context, Vector3d position)
    {
        return CreateDynamicCollider(
            context,
            new LSCapsuleCollider
            {
                Radius = Fixed64.One,
                Size = Vector3d.One * Fixed64.Two
            },
            position);
    }

    private static LSSphereCollider CreateLargeDynamicSphere(GravitasWorldContext context, Vector3d position)
    {
        var collider = new LSSphereCollider { Radius = (Fixed64)3 };
        return CreateDynamicCollider(context, collider, position);
    }

    private static TCollider CreateDynamicCollider<TCollider>(GravitasWorldContext context, TCollider collider, Vector3d position)
        where TCollider : LSCollider
    {
        return CreateDynamicCollider(context, collider, position, FixedQuaternion.Identity);
    }

    private static TCollider CreateDynamicCollider<TCollider>(
        GravitasWorldContext context,
        TCollider collider,
        Vector3d position,
        FixedQuaternion rotation)
        where TCollider : LSCollider
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(context);
        var body = new SolidBody(agent, collider)
        {
            Mass = Fixed64.One
        };

        body.Initialize(position, rotation);
        return collider;
    }

    private static void EnsureGrid(GravitasWorldContext context)
    {
        if (context.World.ActiveGrids.Count > 0)
            return;

        GridConfiguration configuration = new(
            new Vector3d(-4, -4, -4),
            new Vector3d(6, 6, 6));

        context.World.TryAddGrid(configuration, out _).Should().BeTrue();
    }

}
