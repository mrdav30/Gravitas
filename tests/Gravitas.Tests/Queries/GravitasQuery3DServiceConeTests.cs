using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Topology;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class GravitasQuery3DServiceConeTests
{
    private static readonly PhysicsLayerMask IncludeLayerZero = PhysicsLayerMask.FromLayer(0);

    [Theory]
    [InlineData(1, false)]
    [InlineData(1, true)]
    [InlineData(1024, false)]
    [InlineData(1024, true)]
    public void OverlapConeQueries_ShouldRetainCapTangencyAndRejectThinAxialGaps(int scale, bool oblique)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 extent = (Fixed64)(8 * scale);
        context.World.TryAddGrid(new GridConfiguration(
            -Vector3d.One * extent, Vector3d.One * extent,
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)scale)), out _)
            .Should().BeTrue();
        FixedQuaternion rotation = oblique
            ? FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)19, (Fixed64)31, (Fixed64)7)
            : FixedQuaternion.Identity;
        Fixed64 radius = Fixed64.Quarter * scale;
        var target = new LSSphereCollider { Radius = radius };
        var transform = new FixedTransform(Vector3d.Zero, rotation, Vector3d.One);
        target.InitializeWithNoBody(new TestMatterAgent(context, transform));
        var hits = new SwiftList<Physics3DHit>();

        foreach (bool baseCap in new[] { false, true })
            foreach (Fixed64 gap in new[] { Fixed64.Zero, Fixed64.FromFraction(1, 64) })
            {
                Fixed64 axial = baseCap ? (Fixed64)(4 * scale) + radius + gap : -radius - gap;
                transform.LocalPosition = rotation * (Vector3d.Up * axial);
                target.Simulate();
                bool found = context.Query3D.OverlapCone(Vector3d.Zero, rotation * Vector3d.Up,
                    (Fixed64)(4 * scale), (Fixed64)(2 * scale), out _, IncludeLayerZero);
                int count = context.Query3D.OverlapConeAll(Vector3d.Zero, rotation * Vector3d.Up,
                    (Fixed64)(4 * scale), (Fixed64)(2 * scale), IncludeLayerZero, hits);

                found.Should().Be(gap == Fixed64.Zero, "the cap has axial gap {0} at scale {1}", gap, scale);
                count.Should().Be(gap == Fixed64.Zero ? 1 : 0);
            }
    }

    [Theory]
    [InlineData(1, false, 2, 2, 0, false)]
    [InlineData(1, false, 1, 3, 1, true)]
    [InlineData(1, false, 2, 3, 2, false)]
    [InlineData(1, true, 2, 2, 0, false)]
    [InlineData(1, true, 1, 3, 1, true)]
    [InlineData(1, true, 2, 3, 2, false)]
    [InlineData(256, false, 2, 2, 0, false)]
    [InlineData(256, false, 1, 3, 1, true)]
    [InlineData(256, false, 2, 3, 2, false)]
    [InlineData(256, true, 2, 2, 0, false)]
    [InlineData(256, true, 1, 3, 1, true)]
    [InlineData(256, true, 2, 3, 2, false)]
    [InlineData(1024, false, 2, 2, 0, false)]
    [InlineData(1024, false, 1, 3, 1, true)]
    [InlineData(1024, false, 2, 3, 2, false)]
    [InlineData(1024, true, 2, 2, 0, false)]
    [InlineData(1024, true, 1, 3, 1, true)]
    [InlineData(1024, true, 2, 3, 2, false)]
    public void OverlapConeQueries_ShouldPreserveClassificationAcrossScaleAndRigidRotation(
        int scale, bool oblique, int x, int y, int z, bool expected)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 extent = (Fixed64)(8 * scale);
        context.World.TryAddGrid(new GridConfiguration(
            -Vector3d.One * extent, Vector3d.One * extent,
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)scale)), out _)
            .Should().BeTrue();
        FixedQuaternion rotation = oblique
            ? FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)19, (Fixed64)31, (Fixed64)7)
            : FixedQuaternion.Identity;
        var target = new LSSphereCollider { Radius = Fixed64.Quarter * scale };
        target.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            rotation * new Vector3d(x * scale, y * scale, z * scale),
            rotation, Vector3d.One)));
        var hits = new SwiftList<Physics3DHit>();

        // At y=3 the cone radius is 1.5: (1,3,1) is strictly contained.
        // The other centers have gaps greater than the sphere's .25 radius.
        bool found = context.Query3D.OverlapCone(Vector3d.Zero, rotation * Vector3d.Up,
            (Fixed64)(4 * scale), (Fixed64)(2 * scale), out Physics3DHit closest, IncludeLayerZero);
        int count = context.Query3D.OverlapConeAll(Vector3d.Zero, rotation * Vector3d.Up,
            (Fixed64)(4 * scale), (Fixed64)(2 * scale), IncludeLayerZero, hits);

        found.Should().Be(expected);
        count.Should().Be(expected ? 1 : 0);
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
        if (expected)
        {
            closest.Collider.Should().BeSameAs(target);
            hits[0].Collider.Should().BeSameAs(target);
        }
    }

    [Fact]
    public void OverlapCone_ShouldHitPrimitiveTargetsAndOrderAllHitsByAxialDistance()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider sphere = scenario.CreateSphere(new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero)).Collider;
        LSCuboidCollider cuboid = scenario.CreateCuboid(new Vector3d((Fixed64)4, Fixed64.Half, Fixed64.Zero)).Collider;
        LSCapsuleCollider capsule = scenario.CreateCapsule(new Vector3d((Fixed64)6, Fixed64.One, Fixed64.Zero)).Collider;
        LSCylinderCollider cylinder = scenario.CreateCylinder(new Vector3d((Fixed64)8, Fixed64.One, Fixed64.Zero)).Collider;
        LSConeCollider cone = scenario.CreateBody(
            new LSConeCollider { Radius = Fixed64.Half, Size = new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One) },
            new Vector3d((Fixed64)10, Fixed64.One, Fixed64.Zero),
            FixedQuaternion.Identity).Collider;
        var hits = new SwiftList<Physics3DHit>();

        bool closest = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)12,
            (Fixed64)3,
            out Physics3DHit closestHit,
            IncludeLayerZero);
        int count = scenario.Context.Query3D.OverlapConeAll(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)12,
            (Fixed64)3,
            IncludeLayerZero,
            hits);

        closest.Should().BeTrue();
        closestHit.Collider.Should().BeSameAs(sphere);
        count.Should().Be(5);
        hits[0].Collider.Should().BeSameAs(sphere);
        hits[1].Collider.Should().BeSameAs(cuboid);
        hits[2].Collider.Should().BeSameAs(capsule);
        hits[3].Collider.Should().BeSameAs(cylinder);
        hits[4].Collider.Should().BeSameAs(cone);
        hits.Should().OnlyContain(hit => hit.Distance >= Fixed64.Zero);
    }

    [Fact]
    public void OverlapCone_WithSmallRepresentableDirection_ShouldUseRobustNormalization()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider target = scenario.CreateSphere(
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero)).Collider;

        bool found = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            new Vector3d(Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero),
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit hit,
            IncludeLayerZero);

        found.Should().BeTrue();
        hit.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void OverlapCone_WithSaturatedEndpoint_ShouldRejectBeforeCandidateCollection()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();

        Action query = () => scenario.Context.Query3D.OverlapCone(
            new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.Zero, Fixed64.Zero),
            Vector3d.Right,
            (Fixed64)2,
            Fixed64.One,
            out _,
            IncludeLayerZero);

        query.Should().Throw<ArgumentException>().WithParameterName("length");
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void OverlapCone_WithAcceptedAboveUnitDirectionAndUnrepresentableEndpoint_ShouldReject()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var direction = new Vector3d(
            Fixed64.One + Fixed64.Epsilon * Fixed64.Half,
            Fixed64.Zero,
            Fixed64.Zero);

        Action query = () => scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            direction,
            Fixed64.MaxValue,
            Fixed64.One,
            out _,
            IncludeLayerZero);

        query.Should().Throw<ArgumentException>().WithParameterName("length");
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void OverlapCone_WithConcaveFaceInteriorTangencyAndNoEdgeCrossing_ShouldHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider mesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.One, (Fixed64)(-10), (Fixed64)(-10)),
                    new Vector3d(Fixed64.One, (Fixed64)(-10), (Fixed64)10),
                    new Vector3d(Fixed64.One, (Fixed64)20, Fixed64.Zero),
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool found = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Up,
            (Fixed64)10,
            (Fixed64)5,
            out Physics3DHit hit,
            IncludeLayerZero);

        found.Should().BeTrue();
        hit.Collider.Should().BeSameAs(mesh);
        hit.Point.Should().Be(new Vector3d(Fixed64.One, Fixed64.Two, Fixed64.Zero));
        hit.Distance.Should().Be(Fixed64.Two);
    }

    [Fact]
    public void OverlapConeQueries_WithStalePartitionColliderId_ShouldIgnoreStaleEntry()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider target = scenario.CreateSphere(new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero)).Collider;
        int staleId = target.Id + 1_000;
        for (int i = 0; i < target.PartitionCoordinates!.Count; i++)
        {
            scenario.Context.World.TryGetScanCell(target.PartitionCoordinates[i], out ScanCell? cell).Should().BeTrue();
            cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            partition!.ContainedDynamicObjects!.TryAddUnique(staleId).Should().BeTrue();
        }

        scenario.Context.Physics.TryGetColliderById(staleId, out _).Should().BeFalse();
        var hits = new SwiftList<Physics3DHit>();

        bool found = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit closest,
            IncludeLayerZero);
        int closestCandidateCount = scenario.Context.Query3D.LastQueryCandidateCount;
        int count = scenario.Context.Query3D.OverlapConeAll(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            IncludeLayerZero,
            hits);

        found.Should().BeTrue();
        closest.Collider.Should().BeSameAs(target);
        count.Should().Be(1);
        hits.Should().ContainSingle().Which.Collider.Should().BeSameAs(target);
        closestCandidateCount.Should().Be(1);
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithConvexTargetInsideBoundsButOutsideVolume_ShouldRejectExactMiss()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        _ = scenario.CreateSphere(new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.Zero));

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)3,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        coneHit.Collider.Should().BeNull();
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithSphereTouchingBase_ShouldAcceptIterationBudget()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider sphere = scenario.CreateBody(
            new LSSphereCollider { Radius = Fixed64.Half },
            new Vector3d(-Fixed64.FromFraction(3, 4), Fixed64.FromFraction(5, 2), -Fixed64.FromFraction(3, 16)),
            FixedQuaternion.Identity).Collider;
        LSSphereCollider separated = scenario.CreateBody(
            new LSSphereCollider { Radius = Fixed64.Half },
            new Vector3d(-Fixed64.FromFraction(5, 4), Fixed64.FromFraction(5, 2), -Fixed64.FromFraction(3, 16)),
            FixedQuaternion.Identity).Collider;
        var hits = new SwiftList<Physics3DHit>();

        bool found = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Up,
            (Fixed64)2,
            Fixed64.One,
            out Physics3DHit hit,
            IncludeLayerZero);
        int count = scenario.Context.Query3D.OverlapConeAll(
            Vector3d.Zero,
            Vector3d.Up,
            (Fixed64)2,
            Fixed64.One,
            IncludeLayerZero,
            hits);

        found.Should().BeTrue();
        hit.Collider.Should().BeSameAs(sphere);
        hit.Distance.Should().Be((Fixed64)2);
        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(sphere);
        hits.Should().NotContain(candidate => ReferenceEquals(candidate.Collider, separated));
        sphere.BoundsMin.Y.Should().Be((Fixed64)2);
        separated.BoundsMax.X.Should().BeGreaterThanOrEqualTo(-Fixed64.One);
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(2);
    }

    [Fact]
    public void OverlapCone_WithUnsupportedTargetInsideBoundsButOutsideVolume_ShouldRejectConservativeMiss()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.InitializeStaticCollider(
            new UnsupportedTestCollider3D(),
            new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.Zero));

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)3,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        coneHit.Collider.Should().BeNull();
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithCenteredUnsupportedTargetNearBase_ShouldUseOriginDirectedFallback()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var target = new UnsupportedTestCollider3D();
        Vector3d center = new(Fixed64.FromFraction(15, 4), Fixed64.Zero, Fixed64.Zero);
        scenario.InitializeStaticCollider(target, center);

        bool firstHit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.FromFraction(1, 4),
            out Physics3DHit first,
            IncludeLayerZero);
        int firstCandidateCount = scenario.Context.Query3D.LastQueryCandidateCount;
        bool secondHit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.FromFraction(1, 4),
            out Physics3DHit second,
            IncludeLayerZero);

        firstHit.Should().BeTrue();
        secondHit.Should().BeTrue();
        first.Collider.Should().BeSameAs(target);
        first.Point.Should().Be(center);
        first.Normal.Should().Be(Vector3d.Up);
        first.Distance.Should().Be(Fixed64.FromFraction(15, 4));
        second.Collider.Should().BeSameAs(target);
        second.Point.Should().Be(first.Point);
        second.Normal.Should().Be(first.Normal);
        second.Distance.Should().Be(first.Distance);
        firstCandidateCount.Should().Be(1);
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithSupportedConvexIntersectionAndOutsideSurfaceProbes_ShouldUseClampedFallback()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider target = scenario.CreateBody(
            new LSSphereCollider { Radius = Fixed64.FromFraction(43, 50) },
            new Vector3d(Fixed64.Half, Fixed64.One, Fixed64.Zero),
            FixedQuaternion.Identity).Collider;

        bool firstHit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit first,
            IncludeLayerZero);
        int firstCandidateCount = scenario.Context.Query3D.LastQueryCandidateCount;
        bool secondHit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit second,
            IncludeLayerZero);

        firstHit.Should().BeTrue();
        secondHit.Should().BeTrue();
        first.Collider.Should().BeSameAs(target);
        first.Distance.Should().BeInRange(Fixed64.Zero, (Fixed64)4);
        first.Point.Y.Should().BeGreaterThan(first.Distance / (Fixed64)4);
        first.Normal.X.Should().BeLessThan(Fixed64.Zero);
        first.Normal.Y.Should().BeLessThan(Fixed64.Zero);
        first.Normal.Z.Should().Be(Fixed64.Zero);
        second.Collider.Should().BeSameAs(target);
        second.Point.Should().Be(first.Point);
        second.Normal.Should().Be(first.Normal);
        second.Distance.Should().Be(first.Distance);
        firstCandidateCount.Should().Be(1);
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_ShouldSupportMeshCompoundFilteringAndValidation()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider mesh = scenario.CreateBody(
            MeshTestFixtures.CreateConvexCube(inertiaPolicy: MeshInertiaPolicy.SurfaceApproximation),
            new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity).Collider;
        LSCompoundCollider compound = scenario.CreateBody(
            new LSCompoundCollider(CompoundColliderPart.Cone(Fixed64.Half, (Fixed64)2, Vector3d.Zero)),
            new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity).Collider;
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One),
                    new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.One),
                    new Vector3d((Fixed64)6, (Fixed64)2, Fixed64.One)
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;
        LSSphereCollider trigger = scenario.CreateStaticSphere(new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero));
        trigger.IsTrigger = true;
        LSSphereCollider masked = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero)).Collider;
        masked.Layer = new PhysicsLayer(2);
        var hits = new SwiftList<Physics3DHit>();

        int count = scenario.Context.Query3D.OverlapConeAll(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)10,
            (Fixed64)2,
            IncludeLayerZero,
            hits);
        Action zeroDirection = () => scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.One,
            Fixed64.Half,
            out _,
            IncludeLayerZero);
        Action invalidLength = () => scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Half,
            out _,
            IncludeLayerZero);

        count.Should().Be(4);
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, mesh));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, compound));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, concaveMesh));
        hits.Should().Contain(hit => ReferenceEquals(hit.Collider, trigger));
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, masked));
        zeroDirection.Should().Throw<ArgumentException>().WithParameterName("direction");
        invalidLength.Should().Throw<ArgumentException>().WithParameterName("length");
    }

    [Fact]
    public void OverlapCone_WithConcaveTriangleAcrossAxis_ShouldReportAxisIntersection()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)2, Fixed64.One, Fixed64.Zero),
                    new Vector3d((Fixed64)2, -Fixed64.Half, Fixed64.FromFraction(866, 1000)),
                    new Vector3d((Fixed64)2, -Fixed64.Half, -Fixed64.FromFraction(866, 1000))
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.Half,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().Be((Fixed64)2);
        coneHit.Point.X.Should().Be((Fixed64)2);
        coneHit.Point.Y.Abs().Should().BeLessThan(Fixed64.FromFraction(1, 1000));
        coneHit.Point.Z.Abs().Should().BeLessThan(Fixed64.FromFraction(1, 1000));
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithConcaveEqualDistanceTriangles_ShouldUseStableTriangleHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(1, 4), Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(1, 4), Fixed64.FromFraction(1, 4)),
                    new Vector3d((Fixed64)2, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)2, -Fixed64.FromFraction(1, 4), Fixed64.Zero),
                    new Vector3d((Fixed64)2, -Fixed64.FromFraction(1, 4), -Fixed64.FromFraction(1, 4)),
                    new Vector3d((Fixed64)2, -Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(3, 8), Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(3, 8), Fixed64.FromFraction(1, 8)),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(7, 16), Fixed64.Zero)
                },
                new[] { 0, 1, 2, 3, 4, 5, 6, 7, 8 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().Be((Fixed64)2);
        coneHit.Point.Should().Be(new Vector3d((Fixed64)2, Fixed64.FromFraction(1, 4), Fixed64.Zero));
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(3);
    }

    [Fact]
    public void OverlapCone_WithConcaveTriangleInsideBoundsButOutsideVolume_ShouldRejectWithoutHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.FromFraction(3, 2)),
                    new Vector3d((Fixed64)2, Fixed64.Half, Fixed64.FromFraction(3, 2)),
                    new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.FromFraction(7, 5))
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)2,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        coneHit.Collider.Should().BeNull();
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
        concaveMesh.Mode.Should().Be(MeshColliderMode.Concave);
    }

    [Fact]
    public void OverlapCone_WithConcaveGeneratorParallelTriangleOutsideVolume_ShouldRejectWithoutHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(Fixed64.One, Fixed64.One, Fixed64.Zero),
                    new Vector3d((Fixed64)3, (Fixed64)2, Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(3, 2), Fixed64.FromFraction(1, 10))
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)2,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        coneHit.Collider.Should().BeNull();
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
        concaveMesh.Mode.Should().Be(MeshColliderMode.Concave);
    }

    [Fact]
    public void OverlapCone_WithConcaveLaterCloserTriangle_ShouldReplaceFartherHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)3, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)3, -Fixed64.Half, Fixed64.Half),
                    new Vector3d((Fixed64)3, -Fixed64.Half, -Fixed64.Half),
                    new Vector3d((Fixed64)2, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)2, -Fixed64.Half, Fixed64.Half),
                    new Vector3d((Fixed64)2, -Fixed64.Half, -Fixed64.Half)
                },
                new[] { 0, 1, 2, 3, 4, 5 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().Be((Fixed64)2);
        coneHit.Point.X.Should().Be((Fixed64)2);
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);
    }

    [Fact]
    public void OverlapCone_WithConcaveLaterFartherTriangle_ShouldRetainNearerHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)2, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)2, -Fixed64.Half, Fixed64.Half),
                    new Vector3d((Fixed64)2, -Fixed64.Half, -Fixed64.Half),
                    new Vector3d((Fixed64)3, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)3, -Fixed64.Half, Fixed64.Half),
                    new Vector3d((Fixed64)3, -Fixed64.Half, -Fixed64.Half)
                },
                new[] { 0, 1, 2, 3, 4, 5 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().Be((Fixed64)2);
        coneHit.Point.X.Should().Be((Fixed64)2);
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(2);
    }

    [Fact]
    public void OverlapCone_WithConcaveHomogeneousGeneratorEdge_ShouldReportApexContact()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    Vector3d.Zero,
                    new Vector3d((Fixed64)2, Fixed64.One, Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.One, Fixed64.FromFraction(1, 10))
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)2,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().Be(Fixed64.Zero);
        coneHit.Point.Should().Be(Vector3d.Zero);
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithCompoundMissThenNearAndFarHits_ShouldKeepNearHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSCompoundCollider compound = scenario.CreateBody(
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.Zero)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Zero)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d((Fixed64)3, Fixed64.Zero, Fixed64.Zero))),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)2,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(compound);
        coneHit.Distance.Should().Be(Fixed64.FromFraction(3, 2));
        coneHit.Point.X.Should().Be(Fixed64.FromFraction(3, 2));
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithCompoundOnlyExactMissParts_ShouldReturnNoHit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        _ = scenario.CreateBody(
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.Zero)),
                CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d((Fixed64)3, (Fixed64)3, Fixed64.Zero))),
            Vector3d.Zero,
            FixedQuaternion.Identity);

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            (Fixed64)2,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeFalse();
        coneHit.Should().Be(default(Physics3DHit));
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithConcaveTriangleSpanningAxialLimits_ShouldClipOutOfRangeVertices()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSMeshCollider concaveMesh = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d(-Fixed64.One, Fixed64.Zero, Fixed64.Zero),
                    new Vector3d((Fixed64)5, Fixed64.Zero, Fixed64.Zero),
                    new Vector3d((Fixed64)2, Fixed64.FromFraction(1, 4), Fixed64.Zero)
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity).Collider;

        bool hit = scenario.Context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            out Physics3DHit coneHit,
            IncludeLayerZero);

        hit.Should().BeTrue();
        coneHit.Collider.Should().BeSameAs(concaveMesh);
        coneHit.Distance.Should().BeGreaterThanOrEqualTo(Fixed64.Zero);
        coneHit.Distance.Should().BeLessThan(Fixed64.FromFraction(1, 1000));
        scenario.Context.Query3D.LastMeshTriangleCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCone_WithFarSeparatedMesh_ShouldAvoidNarrowPhase()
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

        bool hit = context.Query3D.OverlapCone(
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.One,
            Fixed64.One,
            out Physics3DHit result,
            IncludeLayerZero);

        hit.Should().BeFalse();
        result.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
        context.Query3D.LastMeshTriangleCandidateCount
            .Should().Be(0);
    }

    [Fact]
    public void OverlapCone_NearWorldLimit_ShouldReturnFirstAxialHitWithoutRestrictingPosition()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var mesh = new LSMeshCollider(
            new[]
            {
                new Vector3d(-3, -1, 0),
                new Vector3d(3, -1, 0),
                new Vector3d(0, 1, 0)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        Fixed64 centerX = Fixed64.MaxValue - (Fixed64)4;
        scenario.Context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(Fixed64.MaxValue - (Fixed64)8, (Fixed64)(-4), (Fixed64)(-4)),
            new Vector3d(Fixed64.MaxValue.Floor(), (Fixed64)4, (Fixed64)4)), out _).Should().BeTrue();
        mesh.InitializeWithNoBody(new TestMatterAgent(scenario.Context,
            new FixedTransform(new Vector3d(centerX, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity, Vector3d.One)));
        var apex = new Vector3d(centerX + (Fixed64)2, Fixed64.Half, Fixed64.Zero);
        var hits = new SwiftList<Physics3DHit>(1);

        bool found = scenario.Context.Query3D.OverlapCone(
            apex, Vector3d.Down, Fixed64.One, Fixed64.One, out Physics3DHit closest, IncludeLayerZero);
        int count = scenario.Context.Query3D.OverlapConeAll(
            apex, Vector3d.Down, Fixed64.One, Fixed64.One, IncludeLayerZero, hits);

        // The right edge meets the expanding cone at t=1/2, with local x=3/2.
        found.Should().BeTrue();
        closest.Collider.Should().BeSameAs(mesh);
        closest.Distance.Should().BeInRange(Fixed64.Half - Fixed64.FromRaw(4), Fixed64.Half + Fixed64.FromRaw(4));
        closest.Point.X.Should().BeInRange(centerX + Fixed64.FromFraction(3, 2) - Fixed64.FromRaw(4), centerX + Fixed64.FromFraction(3, 2) + Fixed64.FromRaw(4));
        closest.Point.Y.Should().BeInRange(-Fixed64.FromRaw(4), Fixed64.FromRaw(4));
        closest.Point.Z.Should().Be(Fixed64.Zero);
        count.Should().Be(1);
        hits[0].Should().Be(closest);

        PhysicsOverlapCone3DRequest[] requests =
        {
            new(apex, Vector3d.Down, Fixed64.One, Fixed64.One, IncludeLayerZero),
            new(apex, Vector3d.Up, Fixed64.One, Fixed64.One, IncludeLayerZero)
        };
        var closestHits = new Physics3DHit[2];
        var ranges = new PhysicsQueryHitRange[2];
        scenario.Context.Query3D.OverlapConeBatch(requests, closestHits).Should().Be(1);
        scenario.Context.Query3D.OverlapConeAllBatch(requests, hits, ranges).Should().Be(1);
        closestHits[0].Should().Be(closest);
        closestHits[1].Should().Be(default(Physics3DHit));
        ranges[0].Count.Should().Be(1);
        ranges[1].Count.Should().Be(0);
        hits[ranges[0].Start].Should().Be(closest);
        long allocated = AllocationTestHelper.MeasureSteadyState(() =>
            scenario.Context.Query3D.OverlapConeAll(apex, Vector3d.Down, Fixed64.One,
                Fixed64.One, IncludeLayerZero, hits));
        allocated.Should().Be(0);
        hits[0].Should().Be(closest);
    }

    [Fact]
    public void OverlapConeAll_ShouldNotAllocateAfterWarmup()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        _ = scenario.CreateSphere(new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero));
        _ = scenario.CreateCuboid(new Vector3d((Fixed64)4, Fixed64.Half, Fixed64.Zero));
        _ = scenario.CreateBody(
            new LSMeshCollider(
                new[]
                {
                    new Vector3d((Fixed64)3, -Fixed64.Half, -Fixed64.Half),
                    new Vector3d((Fixed64)3, Fixed64.Half, Fixed64.Zero),
                    new Vector3d((Fixed64)3, -Fixed64.Half, Fixed64.Half)
                },
                new[] { 0, 1, 2 },
                MeshColliderMode.Concave,
                MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Zero,
            FixedQuaternion.Identity);
        var hits = new SwiftList<Physics3DHit>(8);

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(() =>
            scenario.Context.Query3D.OverlapConeAll(
                Vector3d.Zero,
                Vector3d.Right,
                (Fixed64)6,
                (Fixed64)2,
                IncludeLayerZero,
                hits));

        allocatedBytes.Should().Be(0);
    }
}
