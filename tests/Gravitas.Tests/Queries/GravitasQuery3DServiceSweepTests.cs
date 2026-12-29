using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Constraints;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Topology;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class GravitasQuery3DServiceSweepTests
{
    private static readonly PhysicsLayerMask IncludeLayerZero = PhysicsLayerMask.FromLayer(0);
    private static readonly Fixed64 QueryTolerance = Fixed64.FromFraction(1, 1_000_000);
    private static readonly Fixed64 SweepContactTolerance = Fixed64.FromFraction(1, 4096);

    public static TheoryData<Vector3d> ExactChordEndpointCases => new()
    {
        {
            new Vector3d(
                new Fixed64(647_350_917),
                new Fixed64(145_103_258),
                new Fixed64(627_270_122))
        },
        {
            new Vector3d(
                new Fixed64(-647_350_917),
                new Fixed64(145_103_258),
                new Fixed64(627_270_122))
        },
        {
            new Vector3d(
                new Fixed64(627_270_122),
                new Fixed64(145_103_258),
                new Fixed64(647_350_917))
        }
    };

    public static TheoryData<Vector3d, Vector3d, Vector3d, Vector3d, Vector3d> ConvexSweepHitNormalCases => new()
    {
        { Vector3d.Right, Vector3d.Zero, Vector3d.Zero, Vector3d.Right, -Vector3d.Right },
        { -Vector3d.Right, Vector3d.Zero, Vector3d.Zero, Vector3d.Right, -Vector3d.Right },
        { Vector3d.Zero, Vector3d.Right, Vector3d.Zero, Vector3d.Right, -Vector3d.Right },
        {
            Vector3d.Zero,
            new Vector3d(-Fixed64.One, Fixed64.FromFraction(1, 2500), Fixed64.Zero),
            Vector3d.Zero,
            Vector3d.Right,
            new Vector3d(-Fixed64.One, Fixed64.FromFraction(1, 2500), Fixed64.Zero).Normalized
        },
        {
            new Vector3d(-Fixed64.Half, Fixed64.FromFraction(1, 100), Fixed64.Zero),
            -Vector3d.Right,
            Vector3d.Zero,
            Vector3d.Right,
            -Vector3d.Right
        },
        { Vector3d.Zero, Vector3d.Zero, Vector3d.Up, Vector3d.Right, Vector3d.Up },
        { Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Right, -Vector3d.Right },
        { Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero }
    };

    [Fact]
    public void ConvexShape_TriangleCannotProvideSweepSourceSurface()
    {
        ConvexShape triangle = new(
            MeshTestFixtures.CreateConvexCube(),
            0,
            Vector3d.Zero,
            Vector3d.Right,
            Vector3d.Forward);

        Action act = () => triangle.TryGetClosestPointOnSurface(Vector3d.Zero, out _);

        act.Should().Throw<InvalidOperationException>()
            .WithMessage("Triangle shapes are stationary mesh targets and cannot be sweep sources.");
    }

    [Fact]
    public void ConvexShape_CircleSlabCannotProvideTargetNormal()
    {
        ConvexShape circleSlab = ConvexShape.CreateCircleSlab(
            Vector3d.Zero,
            Fixed64.One,
            Fixed64.Half);

        Action act = () => circleSlab.TryGetPlanarSurfaceNormal(Vector3d.Zero, out _);

        act.Should().Throw<InvalidOperationException>()
            .WithMessage("Circle slabs are sweep sources and cannot be target shapes.");
    }

    [Fact]
    public void ConvexShape_SphereSourceProvidesExactGeometryAndRejectsTargetUse()
    {
        Vector3d center = new((Fixed64)3, (Fixed64)4, (Fixed64)5);
        ConvexShape sphere = ConvexShape.CreateSphere(center, (Fixed64)2);

        FixedPointAnchor support = sphere.GetSupportAnchor(Vector3d.Right);
        FixedPointAnchor fallbackSupport = sphere.GetSupportAnchor(Vector3d.Zero);

        support.TryGetPoint(out Vector3d point).Should().BeTrue();
        point.Should().Be(center + Vector3d.Right * (Fixed64)2);
        fallbackSupport.TryGetPoint(out Vector3d fallbackPoint).Should().BeTrue();
        fallbackPoint.Should().Be(center);
        sphere.TryGetClosestPointOnSurface(center, out Vector3d closest).Should().BeTrue();
        closest.Should().Be(point);
        sphere.TryGetClosestPointOnSurface(
                center + Vector3d.Up,
                out Vector3d upperSurface)
            .Should()
            .BeTrue();
        upperSurface.Should().Be(center + Vector3d.Up * (Fixed64)2);

        Action targetUse = () =>
            sphere.TryGetPlanarSurfaceNormal(Vector3d.Zero, out _);
        targetUse.Should().Throw<InvalidOperationException>()
            .WithMessage("Sphere query sources cannot be target shapes.");
    }

    [Fact]
    public void ConvexShape_CuboidAtScalarFace_ShouldFailSurfaceMaterializationWithoutThrowing()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    Fixed64.MaxValue - (Fixed64)4,
                    (Fixed64)(-4),
                    (Fixed64)(-4)),
                new Vector3d(
                    Fixed64.MaxValue.Floor(),
                    (Fixed64)4,
                    (Fixed64)4)),
            out _).Should().BeTrue();
        Vector3d center = new(
            Fixed64.MaxValue - Fixed64.FromFraction(1, 8),
            Fixed64.Zero,
            Fixed64.Zero);
        var cuboid = new LSCuboidCollider();
        cuboid.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                center,
                FixedQuaternion.Identity,
                Vector3d.One)));
        var shape = new ConvexShape(cuboid, Vector3d.Zero);

        bool succeeded = true;
        Vector3d closest = Vector3d.One;
        Action query = () =>
            succeeded = shape.TryGetClosestPointOnSurface(
                center,
                out closest);

        query.Should().NotThrow();
        succeeded.Should().BeFalse();
        closest.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void ConvexShape_CuboidOffsetBeyondQueryDomain_ShouldRejectClosestPoint()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            Vector3d.Zero);
        var shape = new ConvexShape(cuboid, -Vector3d.Right);

        bool succeeded = shape.TryGetClosestPointOnSurface(
            new Vector3d(
                Fixed64.MaxValue,
                Fixed64.Zero,
                Fixed64.Zero),
            out Vector3d closest);

        succeeded.Should().BeFalse();
        closest.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void ConvexShape_RotatedCuboidSweepOffset_ShouldRemainWorldSpace()
    {
        using PhysicsScenarioBuilder scenario =
            PhysicsScenarioBuilder.Create();
        ScenarioBody<LSCuboidCollider> cuboid = scenario.CreateBody(
            new LSCuboidCollider
            {
                Size = new Vector3d(
                    Fixed64.Two,
                    Fixed64.One,
                    Fixed64.One)
            },
            Vector3d.Zero,
            PhysicsScenarioBuilder.Yaw(90));
        Vector3d offset = Vector3d.Right;
        Vector3d queryPoint = Vector3d.Right * (Fixed64)3;
        var shape = new ConvexShape(cuboid.Collider, offset);
        var untranslatedShape =
            new ConvexShape(cuboid.Collider, Vector3d.Zero);
        FixedPointAnchor untranslatedAnchor =
            cuboid.Collider.OrientedBox.GetClosestPointAnchor(
                queryPoint - offset);
        untranslatedAnchor.TryGetPoint(out Vector3d untranslatedPoint)
            .Should().BeTrue();
        FixedPointAnchor untranslatedFallback =
            untranslatedShape.GetFallbackSurfaceAnchor(Vector3d.Right);
        untranslatedFallback.TryGetPoint(out Vector3d fallbackPoint)
            .Should().BeTrue();

        shape.TryGetClosestPointOnSurface(
                queryPoint,
                out Vector3d closest)
            .Should().BeTrue();

        closest.Should().Be(untranslatedPoint + offset);
        FixedPointAnchor translatedFallback =
            shape.GetFallbackSurfaceAnchor(Vector3d.Right);
        translatedFallback.TryGetPoint(out Vector3d translatedFallbackPoint)
            .Should().BeTrue();
        translatedFallbackPoint.Should().Be(fallbackPoint + offset);
    }

    [Fact]
    public void ConvexShape_TranslationAdmissionRequiresRepresentableCurrentAndFinalCenters()
    {
        var nearPositiveLimit = ConvexShape.CreateSphere(
            new Vector3d(
                Fixed64.MaxValue - Fixed64.One,
                Fixed64.Zero,
                Fixed64.Zero),
            Fixed64.One);
        ConvexShape clippedCurrentCenter = ConvexShape.CreateSphere(
                new Vector3d(
                    Fixed64.MaxValue,
                    Fixed64.Zero,
                    Fixed64.Zero),
                Fixed64.One)
            .WithSourceOffset(Vector3d.Right);

        nearPositiveLimit.CanTranslateCenter(Vector3d.Right)
            .Should().BeTrue();
        nearPositiveLimit.CanTranslateCenter(Vector3d.Right * (Fixed64)2)
            .Should().BeFalse();
        clippedCurrentCenter.CanTranslateCenter(Vector3d.Zero)
            .Should().BeFalse();
    }

    [Fact]
    public void ConvexShape_CommittedSourceBoundsPreserveShapeExtentsAndClipAtScalarFaces()
    {
        ConvexShape sphere = ConvexShape.CreateSphere(
            new Vector3d((Fixed64)3, (Fixed64)4, (Fixed64)5),
            (Fixed64)2);
        ConvexShape circleSlab = ConvexShape.CreateCircleSlab(
            new Vector3d((Fixed64)4, (Fixed64)4, (Fixed64)5),
            (Fixed64)2,
            Fixed64.One);
        var positiveFace = ConvexShape.CreateSphere(
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero), Fixed64.One);
        var negativeFace = ConvexShape.CreateSphere(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero), Fixed64.One);

        var sphereBounds = sphere.GetSourceBoundsRelativeTo(Vector3d.Zero, FixedQuaternion.Identity);
        var slabBounds = circleSlab.GetSourceBoundsRelativeTo(Vector3d.Zero, FixedQuaternion.Identity);
        var positiveBounds = positiveFace.GetSourceBoundsRelativeTo(Vector3d.Zero, FixedQuaternion.Identity);
        var negativeBounds = negativeFace.GetSourceBoundsRelativeTo(Vector3d.Zero, FixedQuaternion.Identity);

        sphereBounds.Min.Should().Be(new Vector3d(Fixed64.One, (Fixed64)2, (Fixed64)3));
        sphereBounds.Max.Should().Be(new Vector3d((Fixed64)5, (Fixed64)6, (Fixed64)7));
        slabBounds.Min.Should().Be(new Vector3d((Fixed64)2, (Fixed64)3, (Fixed64)3));
        slabBounds.Max.Should().Be(new Vector3d((Fixed64)6, (Fixed64)5, (Fixed64)7));
        positiveBounds.Min.X.Should().Be(Fixed64.MaxValue - Fixed64.One);
        positiveBounds.Max.X.Should().Be(Fixed64.MaxValue);
        negativeBounds.Min.X.Should().Be(Fixed64.MinValue);
        negativeBounds.Max.X.Should().Be(Fixed64.MinValue + Fixed64.One);
    }

    [Fact]
    public void ConvexShape_CuboidFallbackAnchorShouldSelectTheDominantSignedFace()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var cuboid = CreateDynamicCollider(
            context,
            new LSCuboidCollider(
                ColliderShapeDefinition.Cuboid(
                    new Vector3d((Fixed64)2, (Fixed64)4, (Fixed64)6))),
            Vector3d.Zero);
        var shape = new ConvexShape(cuboid, Vector3d.Zero);

        AssertFallbackAnchor(shape, Vector3d.Right, Vector3d.Right);
        AssertFallbackAnchor(shape, -Vector3d.Right, -Vector3d.Right);
        AssertFallbackAnchor(shape, Vector3d.Up, Vector3d.Up * (Fixed64)2);
        AssertFallbackAnchor(shape, -Vector3d.Up, -Vector3d.Up * (Fixed64)2);
        AssertFallbackAnchor(shape, Vector3d.Forward, Vector3d.Forward * (Fixed64)3);
        AssertFallbackAnchor(shape, -Vector3d.Forward, -Vector3d.Forward * (Fixed64)3);
    }

    [Fact]
    public void SweepSphere_ShouldReportTimeOfImpactAndTargetSurfacePoint()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be(Fixed64.One);
        sweepHit.Point.Should().Be(new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        sweepHit.Normal.Should().Be(-Vector3d.Right);
        sweepHit.Direction.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void SweptSphereWorker_WithTwoRawTransverseMotion_ShouldPreserveSphereTangency()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 raw = Fixed64.FromRaw(1);
        var target = new LSSphereCollider { Radius = raw };
        target.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d(Fixed64.Zero, raw * 3, Fixed64.Zero),
                FixedQuaternion.Identity,
                Vector3d.One)));
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            new Vector3d((Fixed64)(-100_000), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)100_000, raw * 2, Fixed64.Zero),
            raw);

        bool found = worker.TrySweep(
            target,
            out Vector3d centerAtImpact,
            out Fixed64 distance);

        found.Should().BeTrue();
        distance.Should().Be((Fixed64)100_000);
        centerAtImpact.Should().Be(new Vector3d(Fixed64.Zero, raw, Fixed64.Zero));
    }

    [Fact]
    public void SweepSphere_ShouldReturnStartingOverlapAtZeroDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d(Fixed64.FromFraction(1, 4), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)2,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be(Fixed64.Zero);
        sweepHit.Point.Should().Be(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        sweepHit.Normal.Should().Be(Vector3d.Right);
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 0)]
    [InlineData(1, -1)]
    public void SweepSphere_WithInvalidDirectionOrDistance_ShouldReturnFalse(int directionX, int maxDistance)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right * (Fixed64)directionX,
            (Fixed64)maxDistance,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphere_WithSmallRepresentableDirection_ShouldUseRobustNormalization()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            new Vector3d(Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero),
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void SweepSphere_WithSaturatedDirectionalEndpoint_ShouldRejectBeforeTracing()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();

        bool hit = context.Query3D.SweepSphere(
            new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)2,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphere_WithZeroRadius_ShouldReturnFalseWithoutTraversingCandidates()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Zero,
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 0)]
    [InlineData(1, -1)]
    public void SweepSphereAll_WithInvalidSegmentOrRadius_ShouldReturnZeroAndClearResults(int segmentLength, int radius)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit> { new() };

        int count = context.Query3D.SweepSphereAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)(-2 + segmentLength), Fixed64.Zero, Fixed64.Zero),
            (Fixed64)radius,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphereAll_WithUnrepresentableSegmentLength_ShouldReturnZeroAndClearResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d(100, 100, 0));
        var hits = new SwiftList<Physics3DHit> { new() };

        int count = context.Query3D.SweepSphereAll(
            Vector3d.Zero,
            new Vector3d(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphereAll_WithComponentOverflow_ShouldReturnZeroAndClearResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var hits = new SwiftList<Physics3DHit> { new() };

        int count = context.Query3D.SweepSphereAll(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Should().BeEmpty();
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SphereSweeps_ObliqueFaceEntry_ShouldCountBoundsMissAndOrderHitsByTravel()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var shape = ColliderShapeDefinition.Cuboid(new Vector3d(1, 6, 1));
        var far = CreateDynamicCollider(context, new LSCuboidCollider(shape), Vector3d.Right);
        var near = CreateDynamicCollider(context, new LSCuboidCollider(shape), -Vector3d.Right);
        // Same traversal cells, but outside the swept Z bounds.
        CreateDynamicCollider(context, new LSCuboidCollider(shape), new Vector3d(0, 0, 1));
        var hits = new SwiftList<Physics3DHit>();
        Vector3d start = new(-2, -1, 0);
        Vector3d end = new(2, 2, 0);

        // The center travels five units while advancing four along the face normal.
        context.Query3D.SweepSphereAll(start, end, Fixed64.Quarter, IncludeLayerZero, hits).Should().Be(2);
        context.Query3D.LastQueryCandidateCount.Should().Be(3);
        hits[0].Collider.Should().BeSameAs(near);
        hits[0].Distance.Should().Be(Fixed64.FromFraction(5, 16));
        hits[1].Collider.Should().BeSameAs(far);
        hits[1].Distance.Should().Be(Fixed64.FromFraction(45, 16));

        context.Query3D.SweepSphere(start, Fixed64.Quarter, Vector3d.Right, (Fixed64)4,
            out Physics3DHit closest, IncludeLayerZero).Should().BeTrue();
        closest.Collider.Should().BeSameAs(near);
        closest.Distance.Should().Be(Fixed64.Quarter);
    }

    [Fact]
    public void SweepSphereAll_ShouldVisitChangedRolesAcrossRepeatedVoxelLists()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        // The static list repeats across both kinematic targets. Their lists
        // have the same count but different IDs, with an empty gap between.
        var wall = CreateDynamicCollider(context, new LSCuboidCollider { Size = new Vector3d(10, 1, 1) },
            Vector3d.Zero, immovable: true);
        var left = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Left * 3, isKinematic: true);
        var right = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 3, isKinematic: true);
        var mover = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();
        Vector3d end = Vector3d.Right * 7;

        context.Query3D.SweepSphereAll(-end, end, Fixed64.Quarter, IncludeLayerZero, hits).Should().Be(4);
        context.Query3D.LastQueryCandidateCount.Should().Be(4);
        hits[0].Collider.Should().BeSameAs(wall);
        hits[1].Collider.Should().BeSameAs(left);
        hits[2].Collider.Should().BeSameAs(mover);
        hits[3].Collider.Should().BeSameAs(right);

        context.Query3D.SweepSphereAgainstStaticAll(
            end, -end, Fixed64.Quarter, IncludeLayerZero, hits, includeTriggers: false).Should().Be(3);
        context.Query3D.LastQueryCandidateCount.Should().Be(3);
        hits[0].Collider.Should().BeSameAs(wall);
        hits[1].Collider.Should().BeSameAs(right);
        hits[2].Collider.Should().BeSameAs(left);
    }

    [Fact]
    public void SweepSphereAll_ShouldKeepNewMembersAfterNarrowerOverlaps()
    {
        using var context = GravitasWorldContext.CreateOwned();
        // In ID order the wall is a suffix on the left and a prefix on the right.
        var left = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Left * 3, immovable: true);
        var wall = CreateDynamicCollider(context, new LSCuboidCollider { Size = new Vector3d(12, 1, 1) },
            Vector3d.Zero, immovable: true);
        var right = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 3, immovable: true);
        var hits = new SwiftList<Physics3DHit>();
        Vector3d end = Vector3d.Right * 8;

        context.Query3D.SweepSphereAll(-end, end, Fixed64.Quarter, IncludeLayerZero, hits).Should().Be(3);

        context.Query3D.LastQueryCandidateCount.Should().Be(3);
        hits[0].Collider.Should().BeSameAs(wall);
        hits[1].Collider.Should().BeSameAs(left);
        hits[2].Collider.Should().BeSameAs(right);
    }

    [Fact]
    public void SweepSphereAll_ShouldSuppressDuplicatesAndOrderByImpactDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider near = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider far = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[1].Collider.Should().BeSameAs(far);
        hits[0].Distance.Should().BeLessThan(hits[1].Distance);
    }

    [Fact]
    public void SweepSphere_ShouldKeepCloserHitWhenFartherColliderIsVisitedLater()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider far = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        LSSphereCollider near = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)8,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(near);
        sweepHit.Collider.Should().NotBeSameAs(far);
        sweepHit.Distance.Should().Be((Fixed64)2);
    }

    [Fact]
    public void SweepSphereAll_ShouldIncludeMovableKinematicImmovableAndBodylessTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider movable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider kinematic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2, isKinematic: true);
        LSSphereCollider immovable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 4, immovable: true);
        LSSphereCollider bodyless = CreateBodylessCollider(context, Vector3d.Right * 6);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits,
            source);

        count.Should().Be(4);
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, movable));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, kinematic));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, immovable));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, bodyless));
    }

    [Fact]
    public void StaticSweeps_ShouldAdmitEachColliderOnceAcrossVoxelsAndVersionWrap()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(new GridConfiguration(
            -Vector3d.One * 8, Vector3d.One * 8, new GridLayout(new GridDimensions(4)),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)2)), out _)
            .Should().BeTrue();
        var wall = CreateDynamicCollider(context,
            new LSCuboidCollider { Size = new Vector3d(Fixed64.One, (Fixed64)6, (Fixed64)6) }, Vector3d.Zero, immovable: true);
        wall.PartitionCoordinates!.Count.Should().BeGreaterThan(1);
        var trigger = CreateBodylessCollider(context, Vector3d.Right * 3);
        trigger.IsTrigger = true;
        var hits = new SwiftList<Physics3DHit>();
        Vector3d end = Vector3d.Right * 5;

        context.Query3D.SweepSphereAgainstStaticAll(
            -end, end, Fixed64.Half, IncludeLayerZero, hits, includeTriggers: false).Should().Be(1);
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(wall);
        hits[0].Direction.Should().Be(Vector3d.Right);

        context.Query3D.RaycastVersion = uint.MaxValue;
        context.Query3D.SweepSphereAgainstStaticAll(
            end, -end, Fixed64.Half, IncludeLayerZero, hits, includeTriggers: true).Should().Be(2);
        context.Query3D.LastQueryCandidateCount.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(trigger);
        hits[1].Collider.Should().BeSameAs(wall);
        hits[1].Direction.Should().Be(-Vector3d.Right);
    }

    [Fact]
    public void SweepSphereAgainstStaticAll_ShouldSkipMovableDynamicTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        _ = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAgainstStaticAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits,
            source,
            includeTriggers: false);

        count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphereAgainstStatic_ShouldSkipNearMovableDynamicAndHitStaticStyleTarget()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider movable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider kinematic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2, isKinematic: true);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAgainstStaticAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits,
            source,
            includeTriggers: true);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(kinematic);
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, movable));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweepSphereAgainstStaticAll_ShouldIncludeKinematicImmovableAndBodylessTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider kinematic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero, isKinematic: true);
        LSSphereCollider immovable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2, immovable: true);
        LSSphereCollider nonDynamic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 4, isDynamic: false);
        LSSphereCollider bodyless = CreateBodylessCollider(context, Vector3d.Right * 6);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAgainstStaticAll(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits,
            source,
            includeTriggers: false);

        count.Should().Be(4);
        context.Query3D.LastQueryCandidateCount.Should().Be(4);
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, kinematic));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, immovable));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, nonDynamic));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, bodyless));
    }

    [Fact]
    public void SweepExactSourceAgainstStaticAll_ShouldUseStaticMobilityAndTriggerFilters()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        _ = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider kinematic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2, isKinematic: true);
        LSSphereCollider immovable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 4, immovable: true);
        LSSphereCollider bodyless = CreateBodylessCollider(context, Vector3d.Right * 6);
        LSSphereCollider trigger = CreateBodylessCollider(context, Vector3d.Right * 8);
        trigger.IsTrigger = true;
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepExactSourceAgainstStaticAll(
            source,
            Vector3d.Right * (Fixed64)12,
            IncludeLayerZero,
            hits,
            excludedCollider: source,
            includeTriggers: false);

        count.Should().Be(3);
        context.Query3D.LastQueryCandidateCount.Should().Be(3);
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, kinematic));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, immovable));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, bodyless));
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, trigger));
    }

    [Fact]
    public void SweepExactSourceAgainstStaticAll_ShouldSkipNearMovableDynamicAndHitStaticStyleTarget()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider movable = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider kinematic = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2, isKinematic: true);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepExactSourceAgainstStaticAll(
            source,
            Vector3d.Right * (Fixed64)8,
            IncludeLayerZero,
            hits,
            excludedCollider: source,
            includeTriggers: true);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(kinematic);
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, movable));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweepSphere_ShouldBreakClosestHitTiesByColliderId()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider first = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.FromFraction(1, 4)));
        CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.Zero, Fixed64.Zero, -Fixed64.FromFraction(1, 4)));

        bool hit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            Fixed64.FromFraction(1, 4),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(first);
    }

    [Fact]
    public void SweepSphere_ShouldHonorLayerMaskAndExcludedCollider()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider self = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider ignoredByMask = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right);
        ignoredByMask.Layer = new PhysicsLayer(1);
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);

        bool hit = context.Query3D.SweepSphere(
            Vector3d.Zero,
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero,
            self);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Collider.Should().NotBeSameAs(self);
        sweepHit.Collider.Should().NotBeSameAs(ignoredByMask);
    }

    [Fact]
    public void SweepSphere_ShouldSupportCapsuleCuboidCylinderAndRotatedTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCapsuleCollider capsule = CreateDynamicCollider(context, new LSCapsuleCollider(), Vector3d.Zero);
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero));
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        LSCuboidCollider rotatedCuboid = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)12, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)45));

        AssertSweepHits(context, new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero), capsule);
        AssertSweepHits(context, new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero), cuboid);
        AssertSweepHits(context, new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero), cylinder);
        AssertSweepHits(context, new Vector3d((Fixed64)10, Fixed64.Zero, Fixed64.Zero), rotatedCuboid);
    }

    [Fact]
    public void SweepSphere_WhenToleranceAdmitsUnrepresentableContactDistance_ShouldRejectHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var cylinder = new LSCylinderCollider
        {
            Size = new Vector3d(Fixed64.One, Fixed64.MinIncrement, Fixed64.One)
        };
        scenario.InitializeStaticCollider(cylinder,
            Vector3d.Left * (Fixed64.Half + Fixed64.FromFraction(1, 8192)));
        Vector3d start = Vector3d.Right * Fixed64.MaxValue;
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(start, start + Vector3d.Left, Fixed64.MaxValue);

        // The admission tolerance can retain a zero-distance candidate whose
        // geometric separation is just beyond the public scalar range. The
        // contact resolver must still reject its unrepresentable distance.
        worker.TrySweep(cylinder, out Vector3d center, out Fixed64 distance).Should().BeTrue();
        distance.Should().Be(Fixed64.Zero);
        ContinuousCollisionContactPolicy.TryResolveSweptSphereContact(
            cylinder, center, Vector3d.Left, out _, out _).Should().BeFalse();
        Action query = () => scenario.Context.Query3D.SweepSphere(start, Fixed64.MaxValue,
            Vector3d.Left, Fixed64.One, out _, IncludeLayerZero);
        query.Should().Throw<ArgumentException>().WithMessage("*4,096*");
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void CompoundAdmission_ShouldRejectUnsupportedPartSpacingBeforeSweptSphereQueries()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var compound = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.Half,
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero)));
        Action initialize = () => compound.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
                FixedQuaternion.Identity, Vector3d.One)));
        initialize.Should().Throw<ArgumentException>();
        compound.Id.Should().Be(-1);
    }

    [Fact]
    public void SweepSphere_ShouldSupportMeshAndCompoundTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider mesh = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        LSCompoundCollider compound = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero))),
            Vector3d.Zero);

        bool meshHit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-3), Fixed64.One, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)6,
            out Physics3DHit meshSweepHit,
            IncludeLayerZero);
        bool compoundHit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)10,
            out Physics3DHit compoundSweepHit,
            IncludeLayerZero);

        meshHit.Should().BeTrue();
        meshSweepHit.Collider.Should().BeSameAs(mesh);
        meshSweepHit.Distance.Should().Be(Fixed64.FromFraction(5, 2));
        meshSweepHit.Point.Should().Be(new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero));
        compoundHit.Should().BeTrue();
        compoundSweepHit.Collider.Should().BeSameAs(compound);
        compoundSweepHit.Distance.Should().Be(Fixed64.One);
    }

    [Fact]
    public void SweptSphereWorker_WithNonUniformlyScaledMesh_ShouldUseCommittedTrianglePlane()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var mesh = new LSMeshCollider(
            new[]
            {
                Vector3d.Zero,
                Vector3d.Right,
                new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.One)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        mesh.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                Vector3d.Zero,
                FixedQuaternion.Identity,
                new Vector3d(Fixed64.One, Fixed64.One, (Fixed64)2))));
        Vector3d point = new(
            Fixed64.FromFraction(1, 3),
            Fixed64.FromFraction(1, 3),
            Fixed64.FromFraction(2, 3));
        Vector3d authoredNormal = new(
            Fixed64.Zero,
            -Fixed64.One,
            Fixed64.One);
        authoredNormal = authoredNormal.Normalized;
        Vector3d start = point - authoredNormal;
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(start, point + authoredNormal, Fixed64.FromFraction(1, 10));

        bool hit = worker.TrySweep(mesh, out Vector3d centerAtImpact, out Fixed64 distance);

        Fixed64 expectedDistance = Fixed64.FromRaw(3_842_237_992); // 1 - sqrt(10) / 30
        Vector3d expectedCenter = new FixedSegment(start, point + authoredNormal)
            .GetPointAtDistance(expectedDistance, (Fixed64)2);
        hit.Should().BeTrue();
        (distance - expectedDistance).Abs().Should().BeLessThanOrEqualTo(Fixed64.FromRaw(1));
        (centerAtImpact.X - expectedCenter.X).Abs().Should().BeLessThanOrEqualTo(Fixed64.FromRaw(1));
        (centerAtImpact.Y - expectedCenter.Y).Abs().Should().BeLessThanOrEqualTo(Fixed64.FromRaw(1));
        (centerAtImpact.Z - expectedCenter.Z).Abs().Should().BeLessThanOrEqualTo(Fixed64.FromRaw(1));

        AllocationTestHelper.MeasureSteadyState(
                () => worker.TrySweep(mesh, out _, out _))
            .Should()
            .Be(0);
    }

    [Fact]
    public void SweepSphereAll_ShouldCollapseMeshTrianglesToOwnerAndOrderMeshTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider near = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        LSMeshCollider far = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAll(
            new Vector3d((Fixed64)(-3), Fixed64.One, Fixed64.Zero),
            new Vector3d((Fixed64)6, Fixed64.One, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        AssertDistanceNear(hits[0].Distance, Fixed64.FromFraction(5, 2));
        hits[1].Collider.Should().BeSameAs(far);
        hits[1].Distance.Should().Be(Fixed64.FromFraction(9, 2));
    }

    [Fact]
    public void SphereSweeps_WithMeshTarget_ShouldReportTriangleCandidateCount()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        // A later candidate misses the sweep bounds and must not recount the mesh.
        _ = CreateDynamicCollider(context, new LSSphereCollider(),
            new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.One + Fixed64.Quarter));
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepSphereAll(
            new Vector3d((Fixed64)(-3), Fixed64.One, Fixed64.Zero),
            new Vector3d((Fixed64)3, Fixed64.One, Fixed64.Zero),
            Fixed64.Half,
            IncludeLayerZero,
            hits);

        count.Should().Be(1);
        context.Query3D.LastQueryCandidateCount.Should().Be(2);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);

        context.Query3D.SweepSphere(new Vector3d(-3, 1, 0), Fixed64.Half, Vector3d.Right,
            (Fixed64)6, out Physics3DHit closest, IncludeLayerZero).Should().BeTrue();
        closest.Collider.Should().BeSameAs(hits[0].Collider);
        context.Query3D.LastQueryCandidateCount.Should().Be(2);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);

        _ = context.Query3D.OverlapCircleAll(Vector3d.Zero, (Fixed64)2, IncludeLayerZero, hits);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepSphereWorker_AgainstConcaveClosedMesh_ShouldFindNearestFace()
    {
        LSMeshCollider mesh = MeshTestFixtures.CreateConvexCube(
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)(-6), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half);

        bool hit = worker.TrySweep(
            mesh,
            out Vector3d centerAtImpact,
            out Fixed64 distance);

        hit.Should().BeTrue();
        centerAtImpact.Should().Be(new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Zero));
        distance.Should().Be((Fixed64)3);
    }

    [Fact]
    public void SweptSphereWorker_WhenStartCannotEnterMeshFrame_ShouldReject()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        Fixed64 transverse = (Fixed64)1_600_000_000;
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    (Fixed64)(-4),
                    transverse - (Fixed64)4,
                    transverse - (Fixed64)4),
                new Vector3d(
                    (Fixed64)4,
                    transverse + (Fixed64)4,
                    transverse + (Fixed64)4)),
            out _).Should().BeTrue();
        LSMeshCollider mesh = MeshTestFixtures.CreateConvexCube(
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        mesh.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d(
                    Fixed64.Zero,
                    transverse,
                    transverse),
                FixedQuaternion.FromAxisAngle(
                    Vector3d.Right,
                    Fixed64.PiOver4),
                Vector3d.One)));
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.MaxValue);

        bool hit = worker.TrySweep(
            mesh,
            out Vector3d centerAtImpact,
            out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WhenOnlyEndCannotEnterMeshFrame_ShouldReject()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        LSMeshCollider mesh = CreateMeshAtScalarMinimum(context);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            new Vector3d(
                -Fixed64.One,
                Fixed64.Zero,
                Fixed64.Zero),
            Vector3d.Zero,
            Fixed64.MaxValue);

        bool hit = worker.TrySweep(
            mesh,
            out Vector3d centerAtImpact,
            out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweepConvexMesh_ShouldHitSphereTargetAsSource()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be((Fixed64)2);
        AssertSweepPointNear(sweepHit.Point, new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepCapsule_ShouldUseRotatedCapsuleSourceGeometry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCapsuleCollider source = CreateDynamicCollider(
            context,
            new LSCapsuleCollider { Size = new Vector3d(Fixed64.One, (Fixed64)3, Fixed64.One) },
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)90));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCapsule(
            source,
            new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        AssertDistanceNear(sweepHit.Distance, (Fixed64)2);
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepCuboidAll_ShouldSuppressSourceAndOrderTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider near = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider far = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepCuboidAll(
            source,
            new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[0].Distance.Should().Be((Fixed64)2);
        hits[1].Collider.Should().BeSameAs(far);
        hits[1].Distance.Should().Be((Fixed64)4);
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, source));
    }

    [Theory]
    [InlineData(ColliderType.Capsule)]
    [InlineData(ColliderType.Cylinder)]
    [InlineData(ColliderType.Cone)]
    [InlineData(ColliderType.Compound)]
    public void RegisteredSourceAllHitSweeps_ShouldSuppressSourceAndOrderTargets(ColliderType sourceType)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCollider source = CreateDynamicCollider(
            context,
            CreateAllHitSweepSource(sourceType),
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider near = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider far = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = source switch
        {
            LSCapsuleCollider capsule => context.Query3D.SweepCapsuleAll(
                capsule, Vector3d.Right * (Fixed64)6, IncludeLayerZero, hits),
            LSCylinderCollider cylinder => context.Query3D.SweepCylinderAll(
                cylinder, Vector3d.Right * (Fixed64)6, IncludeLayerZero, hits),
            LSConeCollider cone => context.Query3D.SweepConeAll(
                cone, Vector3d.Right * (Fixed64)6, IncludeLayerZero, hits),
            LSCompoundCollider compound => context.Query3D.SweepCompoundAll(
                compound, Vector3d.Right * (Fixed64)6, IncludeLayerZero, hits),
            _ => throw new InvalidOperationException($"Unsupported source type {sourceType}.")
        };

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[1].Collider.Should().BeSameAs(far);
        hits[0].Distance.Should().BeLessThan(hits[1].Distance);
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, source));
    }

    [Fact]
    public void SweepCuboid_WithZeroDisplacement_ShouldReturnFalseAndResetCounters()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        _ = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right);

        bool hit = context.Query3D.SweepCuboid(
            source,
            Vector3d.Zero,
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepCuboidAll_WithZeroDisplacement_ShouldClearResultsAndResetCounters()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        _ = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right);
        var hits = new SwiftList<Physics3DHit> { new() };

        int count = context.Query3D.SweepCuboidAll(
            source,
            Vector3d.Zero,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(0);
    }

    [Fact]
    public void ConvexSweep_WithUnrepresentableDisplacementLength_ShouldRejectAndClearResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        _ = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d(100, 100, 0));
        Vector3d displacement = new(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero);
        var hits = new SwiftList<Physics3DHit> { new() };

        bool closest = context.Query3D.SweepCuboid(
            source,
            displacement,
            IncludeLayerZero,
            out Physics3DHit closestHit);
        int allCount = context.Query3D.SweepCuboidAll(
            source,
            displacement,
            IncludeLayerZero,
            hits);

        closest.Should().BeFalse();
        closestHit.Should().Be(default(Physics3DHit));
        allCount.Should().Be(0);
        hits.Should().BeEmpty();
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepCuboidAll_WithStalePartitionColliderId_ShouldIgnoreStaleEntry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Left * 3);
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        int staleId = target.Id + 1_000;
        for (int i = 0; i < target.PartitionCoordinates!.Count; i++)
        {
            context.World.TryGetScanCell(target.PartitionCoordinates[i], out ScanCell? cell).Should().BeTrue();
            cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            partition!.ContainedDynamicObjects!.TryAddUnique(staleId).Should().BeTrue();
        }

        context.Physics.TryGetColliderById(staleId, out _).Should().BeFalse();
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepCuboidAll(
            source,
            Vector3d.Right * (Fixed64)6,
            IncludeLayerZero,
            hits);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void StaticOnlyExactSweep_WithDynamicColliderRetainedInStaticSet_ShouldRejectStaleMobility()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Left * 3);
        LSSphereCollider dynamicTarget = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        for (int i = 0; i < dynamicTarget.PartitionCoordinates!.Count; i++)
        {
            context.World.TryGetScanCell(dynamicTarget.PartitionCoordinates[i], out ScanCell? cell).Should().BeTrue();
            cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            partition!.ContainedStaticObjects ??= new SwiftSortedList<int>();
            partition.ContainedStaticObjects.TryAddUnique(dynamicTarget.Id).Should().BeTrue();
        }

        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepExactSourceAgainstStaticAll(
            source,
            Vector3d.Right * (Fixed64)6,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SweepCuboid_ShouldKeepCloserHitWhenFartherColliderIsVisitedLater()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider far = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        LSSphereCollider near = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCuboid(
            source,
            Vector3d.Right * (Fixed64)8,
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(near);
        sweepHit.Collider.Should().NotBeSameAs(far);
        sweepHit.Distance.Should().Be((Fixed64)3);
    }

    [Fact]
    public void SweepCuboid_ShouldSuppressTargetsLinkedToSource()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider linked = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider included = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Right * 2);
        _ = context.Constraints3D.RegisterJoint(CreateBallSocket(source.Body!, linked.Body!));

        bool hit = context.Query3D.SweepCuboid(
            source,
            Vector3d.Right * (Fixed64)8,
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(included);
        sweepHit.Collider.Should().NotBeSameAs(linked);
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweepCylinder_ShouldUseRotatedCylinderSourceGeometry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider source = CreateDynamicCollider(
            context,
            new LSCylinderCollider { Size = new Vector3d(Fixed64.One, (Fixed64)3, Fixed64.One) },
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)90));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCylinder(
            source,
            new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        AssertDistanceNear(sweepHit.Distance, (Fixed64)2);
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepCone_ShouldUseAnalyticConeSourceGeometry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider source = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)90));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCone(
            source,
            new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().BeLessThan((Fixed64)3);
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepCuboid_WithInitialCenterOverlap_ShouldReturnStableFallbackSurfacePointAndNormal()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            Vector3d.Zero);
        LSCuboidCollider target = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCuboid(
            source,
            Vector3d.Right * (Fixed64)2,
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be(Fixed64.Zero);
        sweepHit.Point.Should().Be(new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        sweepHit.Normal.Should().Be(-Vector3d.Right);
    }

    [Fact]
    public void ConvexSweepWorker_WithCenteredMeshParticipant_ShouldUseFallbackSearchDirection()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider mesh = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        LSSphereCollider sphere = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var meshSourceWorker = new ConvexSweepQueryWorker();
        var meshTargetWorker = new ConvexSweepQueryWorker();
        var circleSlabWorker = new ConvexSweepQueryWorker();

        meshSourceWorker.PrepareConvexMeshSource(mesh, Vector3d.Right * (Fixed64)2);
        bool meshSourceHit = meshSourceWorker.TrySweepPreparedSource(sphere, out Physics3DHit meshSourceResult);
        meshTargetWorker.PreparePrimitiveSource(sphere, Vector3d.Right * (Fixed64)2);
        bool meshTargetHit = meshTargetWorker.TrySweepPreparedSource(mesh, out Physics3DHit meshTargetResult);
        circleSlabWorker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)2);
        bool circleSlabHit = circleSlabWorker.TrySweepPreparedSource(sphere, out Physics3DHit circleSlabResult);

        meshSourceHit.Should().BeTrue();
        meshSourceResult.Collider.Should().BeSameAs(sphere);
        meshSourceResult.Distance.Should().Be(Fixed64.Zero);
        meshTargetHit.Should().BeTrue();
        meshTargetResult.Collider.Should().BeSameAs(mesh);
        meshTargetResult.Distance.Should().Be(Fixed64.Zero);
        circleSlabHit.Should().BeTrue();
        circleSlabResult.Collider.Should().BeSameAs(sphere);
        circleSlabResult.Distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void ConvexSweepWorker_WithSupportedLargeOverlappingCuboids_ShouldRemainDefined()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        var source = new LSCuboidCollider
        {
            Size = Vector3d.One * (Fixed64)4096
        };
        var target = new LSCuboidCollider
        {
            Size = Vector3d.One * (Fixed64)4096
        };
        source.InitializeWithNoBody(new TestMatterAgent(context));
        target.InitializeWithNoBody(new TestMatterAgent(context));
        var worker = new ConvexSweepQueryWorker();
        worker.PreparePrimitiveSource(source, Vector3d.Right);

        bool hit = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit result);

        hit.Should().BeTrue();
        result.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void SweepConvexMesh_ShouldHitCapsuleAndCylinderTargetsAsSource()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero));
        LSCapsuleCollider capsule = CreateDynamicCollider(
            context,
            new LSCapsuleCollider { Size = new Vector3d(Fixed64.One, (Fixed64)3, Fixed64.One) },
            Vector3d.Zero);
        LSCylinderCollider cylinder = CreateDynamicCollider(
            context,
            new LSCylinderCollider { Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            Vector3d.Right * 3);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepConvexMeshAll(
            source,
            new Vector3d((Fixed64)9, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(capsule);
        hits[0].Distance.Should().Be((Fixed64)2);
        AssertConvexNormalNear(hits[0].Normal, -Vector3d.Right);
        hits[1].Collider.Should().BeSameAs(cylinder);
        AssertDistanceNear(hits[1].Distance, (Fixed64)5);
        AssertConvexNormalNear(hits[1].Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepCuboid_AgainstOffsetSphere_ShouldUseClosestFeatureNormal()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider
            {
                Size = new Vector3d(Fixed64.One, Fixed64.One, (Fixed64)8)
            },
            new Vector3d((Fixed64)(-5), Fixed64.Zero, (Fixed64)3));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCuboid(
            source,
            Vector3d.Right * (Fixed64)10,
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        AssertDistanceNear(sweepHit.Distance, (Fixed64)4);
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepConvexMesh_ShouldReturnCompoundTargetOwnerThroughNearestPartGeometry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSCompoundCollider target = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero))),
            Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be((Fixed64)3);
        AssertSweepPointNear(sweepHit.Point, new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
    }

    [Fact]
    public void SweepConvexMesh_WithEqualDistanceCompoundParts_ShouldUseStablePartOrdering()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSCompoundCollider target = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, -Vector3d.Up),
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Up)),
            Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        // The cube's Y faces are tangent to the spheres: first contact occurs
        // when its right X face reaches zero, at distance 3.5, not the AABB entry 3.
        Fixed64 exactEntry = Fixed64.FromFraction(7, 2);
        sweepHit.Distance.Should().BeLessThanOrEqualTo(exactEntry);
        Fixed64 horizontalGap = exactEntry - sweepHit.Distance;
        Fixed64 separation = FixedMath.Sqrt(horizontalGap * horizontalGap + Fixed64.Quarter) - Fixed64.Half;
        separation.Should().BeLessThanOrEqualTo(SweepContactTolerance + QueryTolerance);
        sweepHit.Point.Y.Should().BeLessThan(Fixed64.Zero);
    }

    [Fact]
    public void SweepConvexMeshAll_ShouldSupportConcaveMeshTargetsAsOrderedTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.One, Fixed64.Zero));
        LSMeshCollider near = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                mode: MeshColliderMode.Concave,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        LSMeshCollider far = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                mode: MeshColliderMode.Concave,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Right * 2);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.SweepConvexMeshAll(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[0].Distance.Should().Be(Fixed64.FromFraction(7, 2));
        hits[1].Collider.Should().BeSameAs(far);
        hits[1].Distance.Should().Be(Fixed64.FromFraction(11, 2));
        context.Query3D.LastQueryCandidateCount.Should().Be(2);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(4);
    }

    [Fact]
    public void SweepConvexMesh_WithEqualDistanceConcaveTriangles_ShouldUseTriangleOrdinal()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.One, Fixed64.Zero));
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.Zero, Fixed64.Half, -Fixed64.Half),
                    new Vector3d(Fixed64.Zero, (Fixed64)1.5f, -Fixed64.Half),
                    new Vector3d(Fixed64.Zero, Fixed64.One, -Fixed64.FromFraction(1, 4)),
                    new Vector3d(Fixed64.Zero, Fixed64.Half, Fixed64.Half),
                    new Vector3d(Fixed64.Zero, (Fixed64)1.5f, Fixed64.Half),
                    new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.FromFraction(1, 4)),
                    new Vector3d(Fixed64.Zero, Fixed64.Half, Fixed64.Zero),
                    new Vector3d(Fixed64.Zero, (Fixed64)1.5f, Fixed64.Zero),
                    new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.FromFraction(1, 8))
                },
                new[] { 0, 1, 2, 3, 4, 5, 6, 7, 8 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool firstHit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit first);
        int firstCandidateCount = context.Query3D.LastMeshTriangleCandidateCount;
        bool secondHit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit second);

        firstHit.Should().BeTrue();
        secondHit.Should().BeTrue();
        first.Collider.Should().BeSameAs(target);
        AssertDistanceNear(first.Distance, Fixed64.FromFraction(7, 2));
        first.Point.Z.Should().BeLessThan(Fixed64.Zero);
        second.Collider.Should().BeSameAs(target);
        second.Point.Should().Be(first.Point);
        second.Normal.Should().Be(first.Normal);
        second.Distance.Should().Be(first.Distance);
        firstCandidateCount.Should().Be(3);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(3);
    }

    [Fact]
    public void ConvexSweepWorker_WithAdjacentConcaveFaces_ShouldUseReducerWinningTriangleNormal()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider source = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Half));
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.Zero, -Fixed64.One, Fixed64.Zero),
                    new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero),
                    new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)(-2)),
                    new Vector3d(Fixed64.One, Fixed64.Zero, (Fixed64)2)
                },
                new[] { 0, 1, 2, 0, 1, 3 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, Vector3d.Right * (Fixed64)6);
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        AssertDistanceNear(sweepHit.Distance, Fixed64.FromFraction(5, 2));
        AssertConvexNormalNear(sweepHit.Normal, -Vector3d.Right);
        worker.LastMeshTriangleCandidateCount.Should().Be(2);
    }

    [Fact]
    public void SweepConvexMesh_WithConcaveBroadCandidateExactMiss_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.One, Fixed64.Zero));
        Fixed64 gap = Fixed64.FromFraction(1, 5000);
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.Zero, (Fixed64)1.5f + gap, Fixed64.Half + gap),
                    new Vector3d(Fixed64.Zero, (Fixed64)2 + gap, Fixed64.Half + gap),
                    new Vector3d(Fixed64.Zero, (Fixed64)1.5f + gap, Fixed64.One + gap)
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        target.BoundsMin.Y.Should().BeLessThan(source.BoundsMax.Y + Fixed64.FromFraction(1, 4096));
        target.BoundsMin.Z.Should().BeLessThan(source.BoundsMax.Z + Fixed64.FromFraction(1, 4096));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweepConvexMesh_WithLaterFartherSuccessfulTriangle_ShouldRetainNearerHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.One, Fixed64.Zero));
        Fixed64 gap = Fixed64.FromFraction(1, 8192);
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(gap, Fixed64.Zero, -Fixed64.One),
                    new Vector3d(gap, (Fixed64)2, -Fixed64.One),
                    new Vector3d(gap, Fixed64.One, Fixed64.One),
                    new Vector3d(Fixed64.Zero, Fixed64.Zero, -Fixed64.One),
                    new Vector3d(Fixed64.Zero, (Fixed64)2, -Fixed64.One),
                    new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.One)
                },
                new[] { 0, 1, 2, 3, 4, 5 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool firstHit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit first);
        int firstCandidateCount = context.Query3D.LastMeshTriangleCandidateCount;
        bool secondHit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit second);

        firstHit.Should().BeTrue();
        secondHit.Should().BeTrue();
        first.Collider.Should().BeSameAs(target);
        first.Point.X.Should().Be(Fixed64.Zero);
        AssertDistanceNear(first.Distance, Fixed64.FromFraction(7, 2));
        second.Point.Should().Be(first.Point);
        second.Normal.Should().Be(first.Normal);
        second.Distance.Should().Be(first.Distance);
        firstCandidateCount.Should().Be(2);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);
    }

    [Fact]
    public void SweepConvexMesh_WithConcaveLowerBoundBeyondSweep_ShouldExcludeTriangle()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), (Fixed64)(-4), Fixed64.Zero));
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.FromFraction(9, 2), (Fixed64)5, -Fixed64.FromFraction(1, 4)),
                    new Vector3d((Fixed64)5, Fixed64.FromFraction(9, 2), -Fixed64.FromFraction(1, 4)),
                    new Vector3d((Fixed64)5, (Fixed64)5, Fixed64.FromFraction(1, 4))
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, (Fixed64)8, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweepConvexMesh_WithNextLowerBoundBeyondClosestHit_ShouldStopAtNearTriangle()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.One, Fixed64.Zero));
        LSMeshCollider target = CreateDynamicCollider(
            context,
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.Zero, Fixed64.Zero, -Fixed64.One),
                    new Vector3d(Fixed64.Zero, (Fixed64)2, -Fixed64.One),
                    new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.One),
                    new Vector3d(Fixed64.One, Fixed64.Zero, -Fixed64.One),
                    new Vector3d(Fixed64.One, (Fixed64)2, -Fixed64.One),
                    new Vector3d(Fixed64.One, Fixed64.One, Fixed64.One)
                },
                new[] { 0, 1, 2, 3, 4, 5 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool hit = context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Point.X.Should().Be(Fixed64.Zero);
        AssertDistanceNear(sweepHit.Distance, Fixed64.FromFraction(7, 2));
        context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);
    }

    [Fact]
    public void SweepConvexMesh_WithConcaveSource_ShouldThrow()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateUChannel(
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));

        Action query = () => context.Query3D.SweepConvexMesh(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out _);

        query.Should().Throw<ArgumentException>().WithMessage("*Concave mesh sources*");
    }

    [Fact]
    public void SweepCompound_ShouldSweepAuthoredConvexPartsAsSource()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var source = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.ConvexMesh(
                    MeshTestFixtures.CreateConvexCube().Mesh.LocalVertices.ToArray(),
                    MeshTestFixtures.CreateConvexCube().Mesh.Triangles.ToArray(),
                    new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero),
                    MeshInertiaPolicy.SurfaceApproximation),
                CompoundColliderPart.ConvexMesh(
                    MeshTestFixtures.CreateConvexCube().Mesh.LocalVertices.ToArray(),
                    MeshTestFixtures.CreateConvexCube().Mesh.Triangles.ToArray(),
                    new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero),
                    MeshInertiaPolicy.SurfaceApproximation)),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        bool hit = context.Query3D.SweepCompound(
            source,
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
            IncludeLayerZero,
            out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be(Fixed64.FromFraction(5, 2));
    }

    [Fact]
    public void ConvexSweepWorker_WithCompoundSourcePartsMissingTarget_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider source = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)2)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)(-2)))),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCompoundSource(source, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WhenCompoundPartCannotCompleteTranslation_ShouldRejectPart()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    Fixed64.MaxValue - (Fixed64)8,
                    (Fixed64)(-4),
                    (Fixed64)(-4)),
                new Vector3d(
                    Fixed64.MaxValue.Floor(),
                    (Fixed64)4,
                    (Fixed64)4)),
            out _).Should().BeTrue();
        Vector3d partCenter = new(
            Fixed64.MaxValue - Fixed64.One,
            Fixed64.Zero,
            Fixed64.Zero);
        var source = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Right));
        source.InitializeWithNoBody(
            new TestMatterAgent(context, new FixedTransform(partCenter - Vector3d.Right,
                FixedQuaternion.Identity, Vector3d.One)));
        var target = new LSSphereCollider();
        target.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                partCenter,
                FixedQuaternion.Identity,
                Vector3d.One)));
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCompoundSource(
            source,
            Vector3d.Right * (Fixed64)2);
        bool hit = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit result);

        hit.Should().BeFalse();
        result.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WithCompoundSourceMissBeforeHit_ShouldReturnLaterHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider source = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)2)),
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero)),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCompoundSource(source, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be((Fixed64)3);
    }

    [Fact]
    public void ConvexSweepWorker_WithCompoundSourceLaterFartherHit_ShouldKeepEarlierHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider source = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right),
                CompoundColliderPart.Sphere(Fixed64.Half, -Vector3d.Right)),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCompoundSource(source, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().Be((Fixed64)2);
    }

    [Fact]
    public void ConvexSweepWorker_WithCompoundSourceEqualDistanceParts_ShouldKeepLowerPartOrdinal()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider source = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.FromFraction(1, 4))),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, -Fixed64.FromFraction(1, 4)))),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCompoundSource(source, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Point.Z.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void ConvexSweepWorker_WithCompoundTargetPartsMissingSource_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero));
        LSCompoundCollider target = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)2)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)(-2)))),
            Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WithVerticalCircleSlabSource_ShouldHitSphere()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            new Vector3d(Fixed64.Zero, (Fixed64)(-4), Fixed64.Zero),
            Fixed64.Half,
            Fixed64.FromFraction(1, 4),
            new Vector3d(Fixed64.Zero, (Fixed64)8, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().BeGreaterThan(Fixed64.Zero);
        sweepHit.Direction.Should().Be(Vector3d.Up);
    }

    [Fact]
    public void ConvexSweepWorker_WithOffsetInitialOverlap_ShouldUseSamePoseSourceFeatureWitness()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Vector3d sourceCenter = new(10, 10, 0);
        LSCuboidCollider source = CreateDynamicCollider(context, new LSCuboidCollider(), sourceCenter);
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.FromFraction(41, 4), Fixed64.FromFraction(101, 10), Fixed64.Zero));
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, Vector3d.Right);
        bool found = worker.TrySweepPreparedSource(target, out Physics3DHit hit);

        found.Should().BeTrue();
        hit.Distance.Should().Be(Fixed64.Zero);
        Vector3d sourceFeature = source.ClosestPointOnSurface(target.Center);
        hit.Point.Should().Be(target.ClosestPointOnSurface(sourceFeature));
        hit.Point.Should().NotBe(target.ClosestPointOnSurface(sourceCenter));
        hit.Point.Should().NotBe(target.ClosestPointOnSurface(Vector3d.Zero));
    }

    [Fact]
    public void ConvexSweepWorker_WithMaximumRepresentableDisplacement_ShouldHitDeterministicallyAndRemainReusable()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider extremeTarget = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.MaxValue - Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider ordinaryTarget = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            -Vector3d.Right * Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero));
        bool first = worker.TrySweepPreparedSource(extremeTarget, out Physics3DHit firstHit);
        bool repeated = worker.TrySweepPreparedSource(extremeTarget, out Physics3DHit repeatedHit);

        worker.PrepareCircleSlabSource(
            -Vector3d.Right * (Fixed64)2,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            Vector3d.Right * (Fixed64)4);
        bool ordinary = worker.TrySweepPreparedSource(ordinaryTarget, out Physics3DHit ordinaryHit);

        first.Should().BeTrue();
        firstHit.Collider.Should().BeSameAs(extremeTarget);
        firstHit.Direction.Should().Be(Vector3d.Right);
        repeated.Should().BeTrue();
        repeatedHit.Collider.Should().BeSameAs(extremeTarget);
        repeatedHit.Distance.Should().Be(firstHit.Distance);
        repeatedHit.Direction.Should().Be(firstHit.Direction);
        ordinary.Should().BeTrue();
        ordinaryHit.Collider.Should().BeSameAs(ordinaryTarget);
        ordinaryHit.Direction.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void ConvexCircleSlabSweep_WithSphereCenterInsideSource_ShouldRefineSideAndCapFeatures()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider sideTarget = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider capTarget = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.Zero, Fixed64.FromFraction(3, 4), Fixed64.Zero));
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(Vector3d.Zero, Fixed64.One, Fixed64.One, Vector3d.Right);
        bool sideHit = worker.TrySweepPreparedSource(sideTarget, out Physics3DHit sideResult);
        bool capHit = worker.TrySweepPreparedSource(capTarget, out Physics3DHit capResult);

        sideHit.Should().BeTrue();
        capHit.Should().BeTrue();
        sideResult.Collider.Should().BeSameAs(sideTarget);
        capResult.Collider.Should().BeSameAs(capTarget);
        sideResult.Point.X.Should().BeGreaterThan(sideTarget.Center.X);
        capResult.Point.Y.Should().BeGreaterThan(capTarget.Center.Y);
    }

    [Fact]
    public void ConvexSweepWorker_WhenOnlyTranslatedBoundsClipAtScalarFaces_ShouldAdmitAndRemainReusable()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            Vector3d.Right * Fixed64.MaxValue);
        bool saturatedHit = worker.TrySweepPreparedSource(target, out Physics3DHit saturatedResult);

        worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            -Vector3d.Right * Fixed64.MaxValue);
        bool negativeSaturatedHit = worker.TrySweepPreparedSource(target, out Physics3DHit negativeSaturatedResult);

        worker.PrepareCircleSlabSource(
            -Vector3d.Right * (Fixed64)2,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            Vector3d.Right * (Fixed64)4);
        bool ordinaryHit = worker.TrySweepPreparedSource(target, out Physics3DHit ordinaryResult);

        saturatedHit.Should().BeTrue();
        saturatedResult.Collider.Should().BeSameAs(target);
        saturatedResult.Distance.Should().Be(Fixed64.Zero);
        negativeSaturatedHit.Should().BeTrue();
        negativeSaturatedResult.Collider.Should().BeSameAs(target);
        negativeSaturatedResult.Distance.Should().Be(Fixed64.Zero);
        ordinaryHit.Should().BeTrue();
        ordinaryResult.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void ConvexSweepWorker_WithSmallRepresentableSecondaryChordComponent_ShouldRetainExactTrajectory()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        var targetTransform = new FixedTransform(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);
        var target = new LSCylinderCollider
        {
            Size = Vector3d.One * Fixed64.FromFraction(1, 50)
        };
        target.InitializeWithNoBody(
            new TestMatterAgent(context, targetTransform));

        Vector3d displacement = new(
            new Fixed64(1_000_000_000),
            Fixed64.FromFraction(1, 10),
            Fixed64.Zero);
        targetTransform.LocalPosition = new Vector3d(
            new Fixed64(500_000_000),
            Fixed64.FromFraction(1, 20),
            Fixed64.Zero);
        target.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareSphereSource(
            Vector3d.Zero,
            Fixed64.Zero,
            displacement);
        bool found = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit hit);

        found.Should().BeTrue();
        hit.Collider.Should().BeSameAs(target);
        Fixed64 expectedDistance =
            new Fixed64(500_000_000)
            - Fixed64.FromFraction(1, 100);
        (hit.Distance - expectedDistance).Abs()
            .Should().BeLessThan(Fixed64.One);
    }

    [Theory]
    [MemberData(nameof(ExactChordEndpointCases))]
    public void ConvexSweepWorker_WithTinyTriangleAtAuthoredChordEndpoint_ShouldRetainTheEndpointCandidate(
        Vector3d displacement)
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        Fixed64 epsilon = Fixed64.FromFraction(1, 1000);
        var targetTransform = new FixedTransform(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);
        var target = new LSMeshCollider(
            new[]
            {
                new Vector3d(Fixed64.Zero, -epsilon, -epsilon),
                new Vector3d(Fixed64.Zero, Fixed64.Zero, epsilon),
                new Vector3d(Fixed64.Zero, epsilon, -epsilon)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        target.InitializeWithNoBody(
            new TestMatterAgent(context, targetTransform));

        targetTransform.LocalPosition = displacement;
        target.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        Vector3d.TryGetMagnitude(
            displacement,
            out Fixed64 length).Should().BeTrue();
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareSphereSource(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 100),
            displacement);
        bool firstFound = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit first);
        bool repeatedFound = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit repeated);

        worker.LastMeshTriangleCandidateCount.Should().Be(1);
        firstFound.Should().BeTrue();
        repeatedFound.Should().BeTrue();
        first.Collider.Should().BeSameAs(target);
        first.Distance.Should().BeLessThanOrEqualTo(length);
        (length - first.Distance)
            .Should().BeLessThan(Fixed64.FromFraction(1, 50));
        repeated.Distance.Should().Be(first.Distance);
        repeated.Anchor.Should().Be(first.Anchor);
    }

    [Fact]
    public void ConvexSweepWorker_WithLongRepresentableDisplacement_ShouldReachTarget()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 targetDistance = new(100_000_000);
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            Vector3d.Right * targetDistance);
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            Vector3d.Right * new Fixed64(100_000_010));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().BeGreaterThan(new Fixed64(99_000_000));
        sweepHit.Direction.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void ConvexSweepWorker_WithNearMaximumConcaveTriangle_ShouldNotUseSaturatedCentroid()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 targetX = Fixed64.MaxValue - (Fixed64)2;
        Fixed64 saturatedCentroidX = Fixed64.MaxValue / (Fixed64)3;
        var sourceTransform = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var targetTransform = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var source = new LSCuboidCollider();
        var target = new LSMeshCollider(
            new[]
            {
                new Vector3d(Fixed64.Zero, -Fixed64.One, -Fixed64.One),
                new Vector3d(Fixed64.Zero, Fixed64.One, -Fixed64.One),
                new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)2)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        source.InitializeWithNoBody(new TestMatterAgent(context, sourceTransform));
        target.InitializeWithNoBody(new TestMatterAgent(context, targetTransform));

        // Register cheap local shapes first, then move them beyond practical
        // partition spans so this remains a focused narrow-phase regression.
        sourceTransform.LocalPosition = new Vector3d(saturatedCentroidX, Fixed64.Zero, Fixed64.Zero);
        source.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        targetTransform.LocalPosition = new Vector3d(targetX, Fixed64.Zero, Fixed64.Zero);
        target.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        Vector3d displacement = new(targetX - saturatedCentroidX, Fixed64.Zero, Fixed64.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, displacement);
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Distance.Should().BeGreaterThan(Fixed64.Zero);
        AssertDistanceNear(sweepHit.Distance, displacement.X - Fixed64.Half);
        sweepHit.Direction.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void ConvexSweepWorker_WithUnrepresentableMeshFeature_ShouldReturnSemanticHitAnchor()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        var sourceTransform = new FixedTransform(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);
        var targetTransform = new FixedTransform(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Vector3d.One);
        var source = new LSCuboidCollider();
        var target = new LSMeshCollider(
            new[]
            {
                new Vector3d((Fixed64)2, -Fixed64.One, -Fixed64.One),
                new Vector3d((Fixed64)2, Fixed64.One, -Fixed64.One),
                new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.One),
                new Vector3d((Fixed64)(-2), -Fixed64.One, (Fixed64)9),
                new Vector3d((Fixed64)(-2), Fixed64.One, (Fixed64)9),
                new Vector3d((Fixed64)(-2), Fixed64.Zero, (Fixed64)11)
            },
            new[] { 0, 1, 2, 3, 4, 5 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        source.InitializeWithNoBody(
            new TestMatterAgent(context, sourceTransform));
        target.InitializeWithNoBody(
            new TestMatterAgent(context, targetTransform));

        sourceTransform.LocalPosition = new Vector3d(
            Fixed64.MaxValue - Fixed64.One,
            Fixed64.Zero,
            Fixed64.Zero);
        source.Size = Vector3d.One * (Fixed64)4;
        source.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        targetTransform.LocalPosition = new Vector3d(
            Fixed64.MaxValue - Fixed64.One,
            Fixed64.Zero,
            Fixed64.Zero);
        target.RebuildRuntimeShapeOnly(refreshMassProperties: false);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(
            source,
            -Vector3d.Right);
        bool hit = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit sweepHit);

        worker.LastMeshTriangleCandidateCount.Should().BeGreaterThan(0);
        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(target);
        sweepHit.Anchor.Origin.Should().Be(target.Mesh.Origin);
        sweepHit.Anchor.Rotation.Should().Be(target.Mesh.Rotation);
        sweepHit.Anchor.LocalPoint.X.Should().Be((Fixed64)2);
        sweepHit.TryGetPoint(out _).Should().BeFalse();
        sweepHit.Distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void ConvexSweepWorker_WhenRotatedMeshCandidateCannotEnterSweep_ShouldRejectCandidate()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        Fixed64 tenth = Fixed64.FromFraction(1, 10);
        var mesh = new LSMeshCollider(
            new[]
            {
                new Vector3d((Fixed64)1.4m, -tenth, Fixed64.Zero),
                new Vector3d((Fixed64)1.6m, tenth, Fixed64.Zero),
                new Vector3d((Fixed64)1.5m, Fixed64.Zero, tenth),
                new Vector3d(Fixed64.Zero, (Fixed64)4, Fixed64.Zero),
                new Vector3d(tenth, (Fixed64)4, Fixed64.Zero),
                new Vector3d(Fixed64.Zero, (Fixed64)4, tenth)
            },
            new[] { 0, 1, 2, 3, 4, 5 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        mesh.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                Vector3d.Zero,
                FixedQuaternion.FromAxisAngle(
                    Vector3d.Up,
                    Fixed64.PiOver4),
                Vector3d.One)));
        var worker = new ConvexSweepQueryWorker();
        worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)2);

        bool hit = worker.TrySweepPreparedSource(
            mesh,
            out Physics3DHit result);

        hit.Should().BeFalse();
        result.Should().Be(default(Physics3DHit));
        worker.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void ConvexSweepWorker_WhenInitialSupportMagnitudeIsUnrepresentable_ShouldContinueToRepresentableHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Vector3d targetCenter = new(Fixed64.MaxValue - Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero);
        Vector3d size = new(Fixed64.FromRaw(2), Fixed64.Two, (Fixed64)8180);
        var source = new LSCuboidCollider { Size = size };
        var target = new LSCuboidCollider { Size = size };
        source.InitializeWithNoBody(new TestMatterAgent(context));
        target.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(targetCenter, new FixedQuaternion(Fixed64.One, Fixed64.Zero,
                Fixed64.Zero, Fixed64.Zero), Vector3d.One)));
        FixedPointAnchor first = ConvexColliderSupport.GetSupportAnchor(source, Vector3d.Right, Vector3d.Zero);
        FixedPointAnchor second = ConvexColliderSupport.GetSupportAnchor(target, Vector3d.Left, Vector3d.Zero);
        first.TryGetOffsetFrom(second, out Vector3d initialDifference).Should().BeTrue();
        Vector3d.TryGetMagnitude(initialDifference, out _).Should().BeFalse();

        // Ordinary thin rods can still have a wide support difference after a long world-space sweep.
        var worker = new ConvexSweepQueryWorker();
        worker.PreparePrimitiveSource(source, targetCenter);
        worker.TrySweepPreparedSource(target, out Physics3DHit hit).Should().BeTrue();
        hit.Collider.Should().BeSameAs(target);
        hit.Distance.Should().BeGreaterThan(Fixed64.Zero);
        FixedMath.Abs(hit.Direction.Magnitude - Fixed64.One).Should().BeLessThan(QueryTolerance);
    }

    [Fact]
    public void ConvexSweepWorker_WithUnrepresentableDisplacementLength_ShouldReject()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(100, 100, 0));
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 4),
            Fixed64.FromFraction(1, 4),
            new Vector3d(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WhenConservativeAdvancementBudgetIsExhausted_ShouldReturnMiss()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var exhaustedWorker = new ConvexSweepQueryWorker(maxConservativeAdvancementIterations: 0);
        var defaultWorker = new ConvexSweepQueryWorker();

        exhaustedWorker.PrepareCircleSlabSource(
            -Vector3d.Right * (Fixed64)4,
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)8);
        bool exhaustedHit = exhaustedWorker.TrySweepPreparedSource(target, out Physics3DHit exhaustedResult);

        defaultWorker.PrepareCircleSlabSource(
            -Vector3d.Right * (Fixed64)4,
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)8);
        bool defaultHit = defaultWorker.TrySweepPreparedSource(target, out Physics3DHit defaultResult);

        exhaustedHit.Should().BeFalse();
        exhaustedResult.Should().Be(default(Physics3DHit));
        defaultHit.Should().BeTrue();
        defaultResult.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void ConvexSweepWorker_WhenAdvancementBudgetEndsInsideTarget_ShouldResolveEndpointBracket()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker(
            maxConservativeAdvancementIterations: 1);

        worker.PrepareCircleSlabSource(
            -Vector3d.Right * (Fixed64)4,
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)4);

        bool hit = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit result);

        hit.Should().BeTrue();
        result.Collider.Should().BeSameAs(target);
        result.Distance.Should().BeGreaterThan(Fixed64.Zero);
        result.Distance.Should().BeLessThanOrEqualTo((Fixed64)4);
        result.Normal.Should().NotBe(Vector3d.Zero);
    }

    [Fact]
    public void ConvexSweepWorker_WhenOnlyEndpointIsTangent_ShouldRaiseBracketFloor()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker(
            maxConservativeAdvancementIterations: 1);
        worker.PrepareCircleSlabSource(
            new Vector3d(
                (Fixed64)(-4),
                Fixed64.Zero,
                Fixed64.One),
            Fixed64.Half,
            Fixed64.Half,
            Vector3d.Right * (Fixed64)4);

        bool hit = worker.TrySweepPreparedSource(
            target,
            out Physics3DHit result);

        hit.Should().BeTrue();
        result.Collider.Should().BeSameAs(target);
        result.Distance.Should().Be((Fixed64)4);
    }

    [Fact]
    public void ConvexSweepWorker_WithCircleSlabSourceAndTargetBoundsMiss_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero));
        var worker = new ConvexSweepQueryWorker();

        worker.PrepareCircleSlabSource(
            new Vector3d((Fixed64)(-4), Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half,
            Fixed64.FromFraction(1, 4),
            Vector3d.Right);
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WithoutPreparedSource_ShouldRejectTarget()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
        worker.LastMeshTriangleCandidateCount.Should().Be(0);
    }

    [Fact]
    public void ConvexSweepWorker_WithZeroDisplacement_ShouldRejectTarget()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), -Vector3d.Right);
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, Vector3d.Zero);
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WhenSweptBoundsMissTarget_ShouldRejectBeforeNarrowPhase()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)(-6), Fixed64.Zero, Fixed64.Zero));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero));
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, Vector3d.Right);
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepLowerBound_ShouldResolveBothDirectionsAndRejectUnreachableAxes()
    {
        Vector3d overlapMin = -Vector3d.One;
        Vector3d overlapMax = Vector3d.Zero;
        Vector3d positiveTargetMin =
            new((Fixed64)2, -Fixed64.One, -Fixed64.One);
        Vector3d positiveTargetMax =
            new((Fixed64)3, Fixed64.Zero, Fixed64.Zero);
        Vector3d negativeSourceMin =
            new((Fixed64)2, -Fixed64.One, -Fixed64.One);
        Vector3d negativeSourceMax =
            new((Fixed64)3, Fixed64.Zero, Fixed64.Zero);
        Fixed64 length = (Fixed64)4;

        ConvexSweepQueryWorker.TryComputeSweepLowerBoundNumerator(
                overlapMin,
                overlapMax,
                overlapMin,
                overlapMax,
                Vector3d.Right * length,
                length,
                out Fixed64 overlappingEntry)
            .Should().BeTrue();
        overlappingEntry.Should().Be(Fixed64.Zero);

        ConvexSweepQueryWorker.TryComputeSweepLowerBoundNumerator(
                overlapMin,
                overlapMax,
                positiveTargetMin,
                positiveTargetMax,
                Vector3d.Right * length,
                length,
                out Fixed64 positiveEntry)
            .Should().BeTrue();
        positiveEntry.Should().Be((Fixed64)2 - Fixed64.Epsilon);

        ConvexSweepQueryWorker.TryComputeSweepLowerBoundNumerator(
                negativeSourceMin,
                negativeSourceMax,
                overlapMin,
                overlapMax,
                -Vector3d.Right * length,
                length,
                out Fixed64 negativeEntry)
            .Should().BeTrue();
        negativeEntry.Should().Be((Fixed64)2 - Fixed64.Epsilon);

        ConvexSweepQueryWorker.TryComputeSweepLowerBoundNumerator(
                overlapMin,
                overlapMax,
                positiveTargetMin,
                positiveTargetMax,
                -Vector3d.Right,
                Fixed64.One,
                out _)
            .Should().BeFalse();
        ConvexSweepQueryWorker.TryComputeSweepLowerBoundNumerator(
                overlapMin,
                overlapMax,
                positiveTargetMin,
                positiveTargetMax,
                Vector3d.Right,
                Fixed64.One,
                out _)
            .Should().BeFalse();
    }

    [Fact]
    public void ConvexSweepWorker_WithOverlappingBoundsButMovingAway_ShouldReject()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.FromFraction(4, 5), Fixed64.Zero, Fixed64.FromFraction(4, 5)));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(source, new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void ConvexSweepWorker_WithOverlappingBoundsButTooShortApproach_ShouldReject()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider source = CreateDynamicCollider(
            context,
            new LSSphereCollider(),
            new Vector3d(Fixed64.FromFraction(4, 5), Fixed64.Zero, Fixed64.FromFraction(4, 5)));
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        worker.PreparePrimitiveSource(
            source,
            new Vector3d(-Fixed64.FromFraction(1, 20), Fixed64.Zero, -Fixed64.FromFraction(1, 20)));
        bool hit = worker.TrySweepPreparedSource(target, out Physics3DHit sweepHit);

        hit.Should().BeFalse();
        sweepHit.Should().Be(default(Physics3DHit));
    }

    [Theory]
    [MemberData(nameof(ConvexSweepHitNormalCases))]
    public void ConvexSweepHitPolicy_ShouldResolveStableNormals(
        Vector3d point,
        Vector3d resultNormal,
        Vector3d fallbackNormal,
        Vector3d sweepDirection,
        Vector3d expected)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);

        Vector3d normal = ConvexSweepHitPolicy.ResolveHitNormal(
            target,
            point,
            resultNormal,
            fallbackNormal,
            sweepDirection,
            Vector3d.Zero);

        normal.Should().Be(expected);
    }

    [Fact]
    public void ConvexSweepHitPolicy_WithUnavailableSurfaceNormal_ShouldUseGjkNormal()
    {
        var target = new LSSphereCollider();

        Vector3d normal = ConvexSweepHitPolicy.ResolveHitNormal(
            target,
            Vector3d.Zero,
            -Vector3d.Up,
            Vector3d.Right,
            Vector3d.Right,
            Vector3d.Zero);

        normal.Should().Be(-Vector3d.Up);
    }

    [Fact]
    public void ConvexSweepWorker_WithUnsupportedPrimitiveSource_ShouldThrow()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider source = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateUChannel(
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        var worker = new ConvexSweepQueryWorker();

        Action query = () => worker.PreparePrimitiveSource(source, Vector3d.Right);

        query.Should().Throw<NotSupportedException>().WithMessage("*LSMeshCollider sources*");
    }

    [Theory]
    [InlineData(0, 1, "radius")]
    [InlineData(1, 0, "halfHeight")]
    public void ConvexSweepWorker_WithInvalidCircleSlabSource_ShouldThrow(
        int radius,
        int halfHeight,
        string parameterName)
    {
        var worker = new ConvexSweepQueryWorker();

        Action query = () => worker.PrepareCircleSlabSource(
            Vector3d.Zero,
            (Fixed64)radius,
            (Fixed64)halfHeight,
            Vector3d.Right);

        query.Should().Throw<ArgumentException>().Where(exception => exception.ParamName == parameterName);
    }

    [Fact]
    public void SweepSphere_ShouldOrientMeshNormalsAgainstSweepDirection()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSMeshCollider mesh = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.One,
                Fixed64.One,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);

        bool leftHit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)(-2), Fixed64.One, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit leftSweepHit,
            IncludeLayerZero);
        bool rightHit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)2, Fixed64.One, Fixed64.Zero),
            Fixed64.Half,
            -Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit rightSweepHit,
            IncludeLayerZero);

        leftHit.Should().BeTrue();
        leftSweepHit.Collider.Should().BeSameAs(mesh);
        leftSweepHit.Normal.Should().Be(-Vector3d.Right);
        rightHit.Should().BeTrue();
        rightSweepHit.Collider.Should().BeSameAs(mesh);
        rightSweepHit.Normal.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void SweptSphereWorker_WithNonzeroQuantizedLengthMeshEdge_ShouldKeepItsEarlierSideHit()
    {
        Fixed64 halfEdge = Fixed64.FromRaw(30_000);
        Vector3d edgeStart = new(Fixed64.Zero, -halfEdge, Fixed64.Zero);
        Vector3d edgeEnd = new(Fixed64.Zero, halfEdge, Fixed64.Zero);
        var mesh = new LSMeshCollider(
            new[]
            {
                edgeStart,
                edgeEnd,
                new Vector3d((Fixed64)10, Fixed64.Zero, Fixed64.Zero)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        var worker = new SweptSphereQueryWorker();
        Fixed64 radius = Fixed64.FromRaw(100_000);
        Vector3d start = new(Fixed64.FromRaw(-200_000), Fixed64.Zero, Fixed64.Zero);
        Vector3d end = new(Fixed64.FromRaw(200_000), Fixed64.Zero, Fixed64.Zero);
        (edgeEnd - edgeStart).MagnitudeSquared.Should().BeLessThanOrEqualTo(Fixed64.Epsilon);
        AssertSweptSphereBroadOverlap(start, end, radius, mesh);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(mesh, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        centerAtImpact.Should().Be(new Vector3d(-radius, Fixed64.Zero, Fixed64.Zero));
        distance.Should().Be(radius);
        worker.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweptSphereWorker_WithExtremeEdgeOnlyMeshContact_ShouldKeepTheFiniteEdgeRoot()
    {
        var mesh = new LSMeshCollider(
            new[]
            {
                Vector3d.Zero,
                new Vector3d(Fixed64.Zero, (Fixed64)10, Fixed64.Zero),
                new Vector3d((Fixed64)10, (Fixed64)10, Fixed64.Zero)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        var worker = new SweptSphereQueryWorker();
        Fixed64 height = Fixed64.FromFraction(2, 5);
        Vector3d start = new((Fixed64)(-100_000), (Fixed64)5, height);
        Vector3d end = new((Fixed64)100_000, (Fixed64)5, height);
        Fixed64 radius = Fixed64.Half;
        _ = mesh.Mesh;
        AssertSweptSphereBroadOverlap(start, end, radius, mesh);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(mesh, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        Fixed64 radialEntry = Fixed64.FromFraction(3, 10);
        centerAtImpact.Should().Be(new Vector3d(-radialEntry, (Fixed64)5, height));
        distance.Should().Be((Fixed64)100_000 - radialEntry);
        worker.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void SweptSphereWorker_WithUnrepresentableSegmentLength_ShouldRejectAndRemainReusable()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        worker.Prepare(-Vector3d.Right * 2, Vector3d.Right * 2, Fixed64.Half);
        worker.TrySweep(target, out _, out _).Should().BeTrue();

        worker.Prepare(
            new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero),
            Fixed64.Half);
        bool componentInvalidHit = worker.TrySweep(target, out _, out _);

        worker.Prepare(
            Vector3d.Zero,
            new Vector3d(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero),
            Fixed64.Half);
        bool invalidHit = worker.TrySweep(target, out Vector3d invalidCenter, out Fixed64 invalidDistance);

        worker.Prepare(-Vector3d.Right * 2, Vector3d.Right * 2, Fixed64.Half);
        bool ordinaryHit = worker.TrySweep(target, out Vector3d ordinaryCenter, out Fixed64 ordinaryDistance);

        componentInvalidHit.Should().BeFalse();
        invalidHit.Should().BeFalse();
        invalidCenter.Should().Be(Vector3d.Zero);
        invalidDistance.Should().Be(Fixed64.Zero);
        ordinaryHit.Should().BeTrue();
        ordinaryCenter.X.Should().Be(-Fixed64.One);
        ordinaryDistance.Should().Be(Fixed64.One);
    }

    [Fact]
    public void SweptSphereWorker_WithExtremeRangeSphereCrossing_ShouldPreserveEntryDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)(-100_000), Fixed64.Half, Fixed64.Zero);
        Vector3d end = new((Fixed64)100_000, Fixed64.Half, Fixed64.Zero);
        Fixed64 sourceRadius = Fixed64.Half;
        Fixed64 combinedRadius = target.ScaledRadius + sourceRadius;
        Fixed64 expectedOffset = FixedMath.Sqrt(
            combinedRadius * combinedRadius - Fixed64.Half * Fixed64.Half);
        Fixed64 expectedDistance = (Fixed64)100_000 - expectedOffset;
        worker.Prepare(start, end, sourceRadius);

        bool hit = worker.TrySweep(target, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        distance.Should().Be(expectedDistance);
        centerAtImpact.Should().Be(new Vector3d(-expectedOffset, Fixed64.Half, Fixed64.Zero));
    }

    [Fact]
    public void SweptSphereWorker_WithBroadOverlapExactMisses_ShouldDefaultCapsuleMeshAndCompoundOutputs()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCapsuleCollider capsule = CreateDynamicCollider(context, new LSCapsuleCollider(), Vector3d.Zero);
        LSMeshCollider mesh = CreateDynamicCollider(
            context,
            MeshTestFixtures.CreateVerticalQuad(
                Fixed64.Zero,
                -Fixed64.Half,
                Fixed64.Half,
                mode: MeshColliderMode.Concave,
                inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero);
        LSCompoundCollider compound = CreateDynamicCollider(
            context,
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Forward),
                CompoundColliderPart.Sphere(Fixed64.Half, -Vector3d.Forward)),
            Vector3d.Zero);

        AssertSweptSphereExactMissReturnsDefault(
            capsule,
            new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Half),
            new Vector3d(Fixed64.FromFraction(7, 10), Fixed64.Zero, Fixed64.FromFraction(7, 10)),
            Fixed64.FromFraction(1, 10));
        AssertSweptSphereExactMissReturnsDefault(
            mesh,
            new Vector3d(-Fixed64.FromFraction(1, 10), Fixed64.FromFraction(41, 20), Fixed64.FromFraction(11, 20)),
            new Vector3d(Fixed64.FromFraction(1, 10), Fixed64.FromFraction(43, 20), Fixed64.FromFraction(13, 20)),
            Fixed64.FromFraction(1, 20));
        AssertSweptSphereExactMissReturnsDefault(
            compound,
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            Fixed64.FromFraction(1, 10));
    }

    [Fact]
    public void SweptSphereWorkerRefreshesSupportMappedSourceWhenTheSegmentReverses()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var target = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        var start = Vector3d.Left * (Fixed64)2;
        var end = -start;

        worker.Prepare(start, end, Fixed64.Half);
        Assert.True(worker.TrySweep(target, out Vector3d forward, out Fixed64 forwardDistance));
        worker.Prepare(end, start, Fixed64.Half);
        Assert.True(worker.TrySweep(target, out Vector3d reverse, out Fixed64 reverseDistance));

        Assert.True(forward.X < Fixed64.Zero);
        Assert.True(reverse.X > Fixed64.Zero);
        Assert.Equal(forwardDistance, reverseDistance);
    }

    [Fact]
    public void SweptSphereWorker_ShouldDetectCylinderSideImpact()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        var worker = new SweptSphereQueryWorker();
        Vector3d origin = new((Fixed64)6, Fixed64.Zero, Fixed64.Zero);
        worker.Prepare(origin, origin + Vector3d.Right * (Fixed64)4, Fixed64.FromFraction(1, 4));

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        distance.Should().Be(Fixed64.FromFraction(5, 4));
        centerAtImpact.Should().Be(new Vector3d((Fixed64)7 + Fixed64.FromFraction(1, 4), Fixed64.Zero, Fixed64.Zero));
    }

    [Fact]
    public void SweptSphereWorker_ShouldDetectCylinderCapImpact()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new(Fixed64.Zero, (Fixed64)2, Fixed64.Zero);
        Vector3d end = new(Fixed64.Zero, (Fixed64)(-2), Fixed64.Zero);
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        AssertSweepPointNear(centerAtImpact, new Vector3d(Fixed64.Zero, Fixed64.FromFraction(3, 5), Fixed64.Zero));
        AssertDistanceNear(distance, Fixed64.FromFraction(7, 5));
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderDiagonalRimSeparation_ShouldRejectSharpExpansionHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = new(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        worker.Prepare(start, end, Fixed64.Half);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderDiagonalRimTangentAtEndpoint_ShouldReportEndpoint()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = new(Fixed64.FromFraction(4, 5), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        worker.Prepare(start, end, Fixed64.Half);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        centerAtImpact.Should().Be(end);
        distance.Should().Be(Fixed64.FromFraction(6, 5));
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderSideRootBeyondTravel_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Vector3d shortStart = new(-Fixed64.Half, Fixed64.Zero, -Fixed64.Half);
        Vector3d shortEnd = new(-Fixed64.FromFraction(9, 20), Fixed64.Zero, -Fixed64.FromFraction(9, 20));
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(shortStart, shortEnd, radius, cylinder);
        worker.Prepare(shortStart, shortEnd, radius);

        worker.TrySweep(cylinder, out Vector3d shortCenter, out Fixed64 shortDistance).Should().BeFalse();
        shortCenter.Should().Be(Vector3d.Zero);
        shortDistance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderSideRootsBehindSweep_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Vector3d start = new(Fixed64.Half, Fixed64.Zero, Fixed64.Half);
        Vector3d end = new(Fixed64.FromFraction(7, 10), Fixed64.Zero, Fixed64.FromFraction(7, 10));
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderSideMissInsideCandidateBounds_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Vector3d start = new(-Fixed64.One, Fixed64.Zero, Fixed64.FromFraction(1, 10));
        Vector3d end = new(-Fixed64.FromFraction(1, 10), Fixed64.Zero, Fixed64.One);
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void SweptSphereWorker_WithCylinderSideRootOutsideHeight_ShouldReturnFalse(int verticalSign)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Fixed64 sign = (Fixed64)verticalSign;
        Vector3d start = new(-Fixed64.Half, sign * Fixed64.FromFraction(11, 20), -Fixed64.Half);
        Vector3d end = new(Fixed64.Half, sign * Fixed64.FromFraction(31, 20), Fixed64.Half);
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderCapBehindSweep_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Vector3d start = new(Fixed64.Half, Fixed64.Zero, Fixed64.Half);
        Vector3d end = new(Fixed64.Half, Fixed64.One, Fixed64.Half);
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCylinderCapIntersectionOutsideRadius_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCylinderCollider cylinder = CreateDynamicCollider(context, new LSCylinderCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();

        Vector3d start = new(Fixed64.FromFraction(9, 20), (Fixed64)2, Fixed64.FromFraction(9, 20));
        Vector3d end = new(Fixed64.FromFraction(9, 20), (Fixed64)(-2), Fixed64.FromFraction(9, 20));
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cylinder);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cylinder, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_ShouldDetectConeSideImpactWithStableSurfaceDelta()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider cone = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        var worker = new SweptSphereQueryWorker();
        Vector3d origin = new((Fixed64)6, Fixed64.Zero, Fixed64.Zero);
        worker.Prepare(origin, origin + Vector3d.Right * (Fixed64)4, Fixed64.FromFraction(1, 4));

        bool hit = worker.TrySweep(cone, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        distance.Should().BeInRange(Fixed64.FromFraction(5, 4), Fixed64.FromFraction(7, 4));
        centerAtImpact.X.Should().BeInRange(Fixed64.FromFraction(29, 4), Fixed64.FromFraction(31, 4));
        centerAtImpact.Y.Should().Be(Fixed64.Zero);
        centerAtImpact.Z.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithConeStartingOverlap_ShouldReturnZeroDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider cone = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            Vector3d.Zero,
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            Fixed64.FromFraction(1, 4));

        bool hit = worker.TrySweep(cone, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        distance.Should().Be(Fixed64.Zero);
        centerAtImpact.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithConeSeparatedAndMovingAway_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider cone = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            new Vector3d((Fixed64)3, Fixed64.Zero, Fixed64.Zero),
            new Vector3d((Fixed64)5, Fixed64.Zero, Fixed64.Zero),
            Fixed64.FromFraction(1, 4));

        bool hit = worker.TrySweep(cone, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithConeNearSurfaceMovingAwayInsideSweptBounds_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider cone = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new(Fixed64.FromFraction(3, 5), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = start + Vector3d.Right * Fixed64.Half;
        Fixed64 radius = Fixed64.FromFraction(1, 4);
        AssertSweptSphereBroadOverlap(start, end, radius, cone);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cone, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithConeNearSurfaceShortSweep_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSConeCollider cone = CreateDynamicCollider(
            context,
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new(Fixed64.FromFraction(3, 5), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = start + Vector3d.Right * Fixed64.FromFraction(1, 2048);
        Fixed64 radius = Fixed64.FromFraction(1, 4);
        AssertSweptSphereBroadOverlap(start, end, radius, cone);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cone, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithRotatedCuboidBroadOverlapButLocalYSeparation_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        FixedQuaternion rotation = FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)45);
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero, rotation);
        var worker = new SweptSphereQueryWorker();
        Vector3d localStart = new(Fixed64.Zero, Fixed64.FromFraction(7, 10), Fixed64.Zero);
        Vector3d localEnd = new(Fixed64.One, Fixed64.FromFraction(7, 10), Fixed64.Zero);
        Vector3d start = rotation * localStart;
        Vector3d end = rotation * localEnd;
        Fixed64 radius = Fixed64.FromFraction(1, 10);
        AssertSweptSphereBroadOverlap(start, end, radius, cuboid);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCuboidRoundedEdgeSeparation_ShouldRejectSharpExpansionHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = new(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        worker.Prepare(start, end, Fixed64.Half);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCuboidRoundedEdgeImpact_ShouldReturnExactEntry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Fixed64 unit = Fixed64.FromRaw(429_496_729);
        Fixed64 half = Fixed64.Half;
        Vector3d start = new(half + unit * 10, half + unit * 3, Fixed64.Zero);
        Vector3d end = new(half, half + unit * 3, Fixed64.Zero);
        worker.Prepare(start, end, unit * 5);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        centerAtImpact.Should().Be(new Vector3d(half + unit * 4, half + unit * 3, Fixed64.Zero));
        AssertDistanceNear(distance, unit * 6);
    }

    [Fact]
    public void SweptSphereWorker_WithCuboidRoundedCornerSeparation_ShouldRejectSharpExpansionHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10));
        Vector3d end = new(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10));
        worker.Prepare(start, end, Fixed64.Half);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithCompoundCuboidRoundedEdgeSeparation_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCompoundCollider compound = CreateDynamicCollider(
            context,
            new LSCompoundCollider(CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero)),
            Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Vector3d start = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d end = new(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        worker.Prepare(start, end, Fixed64.Half);

        bool hit = worker.TrySweep(compound, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithRotatedCuboidRoundedEdgeSeparation_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        FixedQuaternion rotation = FixedQuaternion.FromEulerAnglesInDegrees(
            (Fixed64)17,
            (Fixed64)31,
            (Fixed64)(-23));
        LSCuboidCollider cuboid = CreateDynamicCollider(
            context,
            new LSCuboidCollider(),
            Vector3d.Zero,
            rotation);
        var worker = new SweptSphereQueryWorker();
        Vector3d localStart = new((Fixed64)2, Fixed64.FromFraction(9, 10), Fixed64.Zero);
        Vector3d localEnd = new(Fixed64.FromFraction(9, 10), Fixed64.FromFraction(9, 10), Fixed64.Zero);
        worker.Prepare(rotation * localStart, rotation * localEnd, Fixed64.Half);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_RoundedCuboidEdgePath_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(
            new Vector3d((Fixed64)2, Fixed64.FromFraction(4, 5), Fixed64.Zero),
            new Vector3d(Fixed64.Zero, Fixed64.FromFraction(4, 5), Fixed64.Zero),
            Fixed64.Half);

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(() =>
            worker.TrySweep(cuboid, out _, out _));

        allocatedBytes.Should().Be(0);
    }

    [Fact]
    public void SweptSphereWorker_WhenSmallestDirectionComponentReachesCuboidAtEndpoint_ShouldHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateDynamicCollider(context, new LSCuboidCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Fixed64 radius = Fixed64.FromFraction(1, 4);
        Fixed64 expandedMinX = -Fixed64.Half - radius;
        Vector3d start = new(expandedMinX - Fixed64.FromRaw(1), Fixed64.Zero, -Fixed64.Half);
        Vector3d end = new(expandedMinX, Fixed64.Zero, Fixed64.Half);
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(cuboid, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeTrue();
        centerAtImpact.Should().Be(end);
        distance.Should().Be(Fixed64.One);
    }

    [Fact]
    public void SweptSphereWorker_WithZeroLengthSegment_ShouldReturnFalse()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider sphere = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(Vector3d.Zero, Vector3d.Zero, Fixed64.FromFraction(1, 4));

        bool hit = worker.TrySweep(sphere, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweptSphereWorker_WithUnsupportedCollider_ShouldReturnFalse()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var unsupported = new UnsupportedTestCollider3D();
        scenario.InitializeStaticCollider(unsupported, Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(-Vector3d.Right * (Fixed64)2, Vector3d.Right * (Fixed64)2, Fixed64.Half);

        bool hit = worker.TrySweep(unsupported, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void SweepSphere_ShouldSupportVerticalAndDiagonalSweeps()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider vertical = CreateDynamicCollider(context, new LSSphereCollider(), Vector3d.Zero);
        LSSphereCollider diagonal = CreateDynamicCollider(context, new LSSphereCollider(), new Vector3d((Fixed64)4, Fixed64.Zero, (Fixed64)4));

        bool verticalHit = context.Query3D.SweepSphere(
            new Vector3d(Fixed64.Zero, (Fixed64)2, Fixed64.Zero),
            Fixed64.Half,
            Vector3d.Down,
            (Fixed64)4,
            out Physics3DHit verticalHitInfo,
            IncludeLayerZero);
        bool diagonalHit = context.Query3D.SweepSphere(
            new Vector3d((Fixed64)2, Fixed64.Zero, (Fixed64)2),
            Fixed64.Half,
            new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One),
            (Fixed64)4,
            out Physics3DHit diagonalHitInfo,
            IncludeLayerZero);

        verticalHit.Should().BeTrue();
        verticalHitInfo.Collider.Should().BeSameAs(vertical);
        diagonalHit.Should().BeTrue();
        diagonalHitInfo.Collider.Should().BeSameAs(diagonal);
    }

    private static void AssertSweepHits(GravitasWorldContext context, Vector3d origin, LSCollider expected)
    {
        bool hit = context.Query3D.SweepSphere(
            origin,
            Fixed64.FromFraction(1, 4),
            Vector3d.Right,
            (Fixed64)4,
            out Physics3DHit sweepHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        sweepHit.Collider.Should().BeSameAs(expected);
    }

    private static LSCollider CreateAllHitSweepSource(ColliderType sourceType) => sourceType switch
    {
        ColliderType.Capsule => new LSCapsuleCollider(),
        ColliderType.Cylinder => new LSCylinderCollider(),
        ColliderType.Cone => new LSConeCollider(),
        ColliderType.Compound => new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero)),
        _ => throw new ArgumentOutOfRangeException(nameof(sourceType), sourceType, null)
    };

    private static void AssertDistanceNear(Fixed64 actual, Fixed64 expected)
    {
        (actual - expected).Abs().Should().BeLessThan(QueryTolerance);
    }

    private static void AssertSweepPointNear(Vector3d actual, Vector3d expected)
    {
        Vector3d.TryGetMagnitude(actual - expected, out Fixed64 distance).Should().BeTrue();
        distance.Should().BeLessThan(SweepContactTolerance);
    }

    private static void AssertConvexNormalNear(Vector3d actual, Vector3d expected)
    {
        // Tolerance-terminated convex sweeps report a surface normal at their
        // approximate witness; exact components are not an angular contract.
        FixedMath.Abs(actual.Magnitude - Fixed64.One).Should().BeLessThanOrEqualTo(QueryTolerance);
        Vector3d.Dot(actual, expected).Should().BeGreaterThanOrEqualTo(Fixed64.One - QueryTolerance);
    }

    private static void AssertSweptSphereBroadOverlap(
        Vector3d start,
        Vector3d end,
        Fixed64 radius,
        LSCollider collider)
    {
        SweepBoundsUtility.CreateSweptSphereBounds(
            start,
            end,
            radius,
            Fixed64.FromFraction(1, 4096),
            out Vector3d min,
            out Vector3d max);
        SweepBoundsUtility.OverlapsInclusive(min, max, collider.BoundsMin, collider.BoundsMax).Should().BeTrue();
    }

    private static void AssertSweptSphereExactMissReturnsDefault(
        LSCollider collider,
        Vector3d start,
        Vector3d end,
        Fixed64 radius)
    {
        AssertSweptSphereBroadOverlap(start, end, radius, collider);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(start, end, radius);

        bool hit = worker.TrySweep(collider, out Vector3d centerAtImpact, out Fixed64 distance);

        hit.Should().BeFalse();
        centerAtImpact.Should().Be(Vector3d.Zero);
        distance.Should().Be(Fixed64.Zero);
    }

    private static JointDefinition3D CreateBallSocket(SolidBody first, SolidBody second) =>
        new(
            first,
            second,
            LocalFrame(Vector3d.Zero),
            LocalFrame(Vector3d.Zero),
            JointType3D.BallSocket,
            JointLimit3D.Unrestricted,
            JointMotor3D.Disabled,
            JointCollisionPolicy.SuppressLinked);

    private static void AssertFallbackAnchor(
        ConvexShape shape,
        Vector3d direction,
        Vector3d expectedPoint)
    {
        FixedPointAnchor anchor = shape.GetFallbackSurfaceAnchor(direction);

        anchor.TryGetPoint(out Vector3d point).Should().BeTrue();
        point.Should().Be(expectedPoint);
    }

    private static FixedTransform LocalFrame(Vector3d position) =>
        new(position, FixedQuaternion.Identity, Vector3d.One);

    private static TCollider CreateDynamicCollider<TCollider>(
        GravitasWorldContext context,
        TCollider collider,
        Vector3d position,
        FixedQuaternion? rotation = null,
        bool immovable = false,
        bool isKinematic = false,
        bool isDynamic = true)
        where TCollider : LSCollider
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(context);
        var body = new SolidBody(agent, collider)
        {
            Mass = Fixed64.One
        };

        PhysicsMobilityType motionType = !isDynamic || immovable
            ? PhysicsMobilityType.Static
            : isKinematic
                ? PhysicsMobilityType.Kinematic
                : PhysicsMobilityType.Dynamic;
        body.Initialize(position, rotation ?? FixedQuaternion.Identity, motionType);
        return collider;
    }

    private static LSSphereCollider CreateBodylessCollider(GravitasWorldContext context, Vector3d position)
    {
        EnsureGrid(context);
        var transform = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
        var agent = new TestMatterAgent(context, transform);
        var collider = new LSSphereCollider();
        collider.InitializeWithNoBody(agent);
        return collider;
    }

    private static LSMeshCollider CreateMeshAtScalarMinimum(
        GravitasWorldContext context)
    {
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    Fixed64.MinValue,
                    (Fixed64)(-4),
                    (Fixed64)(-4)),
                new Vector3d(
                    Fixed64.MinValue + (Fixed64)8,
                    (Fixed64)4,
                    (Fixed64)4)),
            out _).Should().BeTrue();
        LSMeshCollider mesh = MeshTestFixtures.CreateConvexCube(
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        mesh.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d(
                    Fixed64.MinValue,
                    Fixed64.Zero,
                    Fixed64.Zero),
                FixedQuaternion.Identity,
                Vector3d.One)));
        return mesh;
    }

    private static void EnsureGrid(GravitasWorldContext context)
    {
        if (context.World.ActiveGrids.Count > 0)
            return;

        GridConfiguration configuration = new(
            new Vector3d((Fixed64)(-8), (Fixed64)(-8), (Fixed64)(-8)),
            new Vector3d((Fixed64)16, (Fixed64)8, (Fixed64)8));

        context.World.TryAddGrid(configuration, out _).Should().BeTrue();
    }
}
