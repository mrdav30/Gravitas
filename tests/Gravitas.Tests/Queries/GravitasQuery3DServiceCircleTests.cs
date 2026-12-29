using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Diagnostics;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class GravitasQuery3DServiceCircleTests
{
    private static readonly PhysicsLayerMask IncludeLayerZero = PhysicsLayerMask.FromLayer(0);

    [Fact]
    public void RotationalOverlap_DistinguishesTangencyFromARoundedSurfaceDistance()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var target = new LSSphereCollider { Radius = Fixed64.Half };
        scene.InitializeStaticCollider(target, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();
        Vector3d tangent = Vector3d.Right * (Fixed64.Half + Fixed64.Quarter);

        Assert.Equal(1, Query(tangent));
        Assert.Equal(Fixed64.Quarter, hits[0].Distance);
        // An orthogonal raw unit increases the exact squared distance but
        // leaves the rounded length and broad-phase overlap unchanged.
        Assert.Equal(0, Query(tangent + Vector3d.Forward * Fixed64.MinIncrement));
        Assert.Empty(hits);

        int Query(Vector3d center) => scene.Context.Query3D.OverlapSphereAgainstStaticAll(
            center, Fixed64.Quarter, IncludeLayerZero, hits);
    }

    [Fact]
    public void RotationalOverlap_RejectsEmptyCornersOfRotatedBoxes()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var box = new LSCuboidCollider { Size = new Vector3d(4, 2, 1) };
        scene.CreateBody(box, Vector3d.Zero, PhysicsScenarioBuilder.Yaw(45), immovable: true);
        var hits = new SwiftList<Physics3DHit>();

        Assert.Equal(1, Query(Vector3d.Zero));
        Assert.Same(box, hits[0].Collider);
        Assert.True((hits[0].Distance - Fixed64.Half).Abs() <= Fixed64.MinIncrement);
        Assert.NotEqual(Vector3d.Zero, hits[0].Normal);
        Assert.Equal(1, Query(box.Rotation * Vector3d.Forward * Fixed64.FromFraction(5, 8)));
        Assert.Equal(0, Query(Vector3d.Right * Fixed64.FromFraction(3, 2)));

        // Just beyond the top edge the rounded surface distance still equals the radius.
        Vector3d tangent = Vector3d.Up * Fixed64.FromFraction(5, 4);
        Assert.Equal(1, Query(tangent));
        Vector3d pastEdge = box.Rotation * Vector3d.Forward * (Fixed64.Half + Fixed64.MinIncrement * 8);
        Assert.Equal(0, Query(tangent + pastEdge));

        int Query(Vector3d center) => scene.Context.Query3D.OverlapSphereAgainstStaticAll(
            center, Fixed64.Quarter, IncludeLayerZero, hits);
    }

    [Fact]
    public void RotationalOverlap_RetainsAnEnclosingSurfaceBeyondWorldRange()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var center = new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero);
        var target = CreateBodylessSphere(context, center);

        Assert.True(GravitasQuery3DService.TryBuildSurfaceOverlapHit(
            target, center, Fixed64.Quarter, out Physics3DHit hit));
        Assert.False(hit.TryGetPoint(out _));
        Assert.Equal(Vector3d.Right, hit.Normal);
        Assert.Equal(target.ScaledRadius, hit.Distance);
    }

    [Fact]
    public void RotationalOverlap_SeparatesSolidAdmissionFromSurfaceRanking()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var enclosing = new LSSphereCollider { Radius = Fixed64.Two };
        scene.InitializeStaticCollider(enclosing, Vector3d.Zero);
        var nearer = new LSSphereCollider { Radius = Fixed64.One };
        scene.InitializeStaticCollider(nearer, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = scene.Context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Right * Fixed64.Half, Fixed64.Quarter, IncludeLayerZero, hits);

        Assert.Equal(2, count);
        Assert.Same(nearer, hits[0].Collider);
        Assert.Same(enclosing, hits[1].Collider);
        Assert.Equal(Vector3d.Right * Fixed64.Two, hits[1].Point);
        Assert.Equal(Vector3d.Right, hits[1].Normal);
        Assert.Equal(Fixed64.One + Fixed64.Half, hits[1].Distance);
    }

    [Fact]
    public void RotationalOverlap_CoversTallSolidsAndRejectsSeparatedNeighbors()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var size = new Vector3d(1, 6, 1);
        var capsule = new LSCapsuleCollider { Radius = Fixed64.Half, Size = size };
        var cylinder = new LSCylinderCollider { Radius = Fixed64.Half, Size = size };
        var cone = new LSConeCollider { Radius = Fixed64.Half, Size = size };
        scene.InitializeStaticCollider(capsule, Vector3d.Zero);
        scene.InitializeStaticCollider(cylinder, Vector3d.Zero);
        scene.InitializeStaticCollider(cone, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();
        Vector3d inside = Vector3d.Down * Fixed64.Two;
        Vector3d touch = inside + Vector3d.Right * (Fixed64.Half + Fixed64.Quarter);

        Assert.Equal(3, Query(inside));
        Assert.Equal(2, Query(touch));
        Assert.Same(capsule, hits[0].Collider);
        Assert.Same(cylinder, hits[1].Collider);
        Assert.Equal(0, Query(touch + Vector3d.Right * Fixed64.MinIncrement));

        int Query(Vector3d center) => scene.Context.Query3D.OverlapSphereAgainstStaticAll(
            center, Fixed64.Quarter, IncludeLayerZero, hits);
    }

    [Fact]
    public void RotationalOverlap_UsesCompoundPartsAndOnlyFillsClosedConvexMeshes()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var hull = MeshTestFixtures.CreateConvexCube();
        var shell = MeshTestFixtures.CreateConvexCube(MeshColliderMode.Concave);
        var open = MeshTestFixtures.CreateConvexQuadFloor();
        var compound = new LSCompoundCollider(
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Right * Fixed64.Quarter),
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Left * Fixed64.Quarter));
        var gap = new LSCompoundCollider(
            CompoundColliderPart.Sphere(Fixed64.Quarter, Vector3d.Right),
            CompoundColliderPart.Sphere(Fixed64.Quarter, Vector3d.Left));
        foreach (var collider in new LSCollider[] { hull, shell, compound, gap })
            scene.InitializeStaticCollider(collider, Vector3d.Zero);
        scene.InitializeStaticCollider(open, Vector3d.Up * Fixed64.Quarter);
        var hits = new SwiftList<Physics3DHit>();

        Assert.Equal(2, Query(Fixed64.Quarter - Fixed64.MinIncrement));
        Assert.Same(hull, hits[0].Collider);
        Assert.Same(compound, hits[1].Collider);
        Assert.Equal(3, Query(Fixed64.Quarter));
        Assert.Same(open, hits[0].Collider);

        int Query(Fixed64 radius) => scene.Context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero, radius, IncludeLayerZero, hits);
    }

    [Fact]
    public void OverlapCircleAll_ShouldSuppressDuplicateColliderHitsWithinContext()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .OverlapCircleAll(Vector3d.Zero, Fixed64.One * 2, IncludeLayerZero, hits);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void VolumeQueryVersionWrap_ShouldNotSuppressColliderFromPreviousVersionOneQuery()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider collider = scenario.CreateSphere(
            new Vector3d(Fixed64.Two, Fixed64.Zero, Fixed64.Zero)).Collider;
        collider.CircleQueryVersion = 1;
        scenario.Context.Query3D.CircleVersion = uint.MaxValue;
        var hits = new SwiftList<Physics3DHit>();

        int count = scenario.Context.Query3D.OverlapConeAll(
            Vector3d.Zero,
            Vector3d.Right,
            (Fixed64)4,
            Fixed64.One,
            IncludeLayerZero,
            hits);

        scenario.Context.Query3D.CircleVersion.Should().Be(1);
        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void OverlapCircleAll_ShouldReturnHitsOrderedBySurfaceDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider near = CreateDynamicSphere(context, new Vector3d(1, 0, 0));
        LSSphereCollider far = CreateDynamicSphere(context, new Vector3d(3, 0, 0));
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .OverlapCircleAll(Vector3d.Zero, (Fixed64)4, IncludeLayerZero, hits);

        count.Should().Be(2);
        hits[0].Collider.Should().BeSameAs(near);
        hits[1].Collider.Should().BeSameAs(far);
        hits[0].Distance.Should().Be(Fixed64.Half);
        hits[0].Point.Should().Be(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        hits[0].Normal.Should().Be(-Vector3d.Right);
        hits[0].Distance.Should().BeLessThan(hits[1].Distance);
    }

    [Fact]
    public void OverlapCircleAll_AtOpenMeshBoundsCenter_ShouldUseAuthoredSurface()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        LSMeshCollider mesh = MeshTestFixtures.CreateConvexQuadFloor();
        mesh.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One)));
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.OverlapCircleAll(
            Vector3d.Zero,
            Fixed64.FromFraction(1, 16),
            IncludeLayerZero,
            hits);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(mesh);
        hits[0].Point.Should().Be(Vector3d.Zero);
        hits[0].Distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void OverlapCircleAll_ShouldAdoptEverySupportedProjectionAndOrderPlanarTiesByColliderId()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        LSCollider[] colliders =
        {
            new LSSphereCollider { Radius = Fixed64.One },
            new LSCapsuleCollider
            {
                Radius = Fixed64.One,
                Size = new Vector3d(Fixed64.Two, (Fixed64)4, Fixed64.Two)
            },
            new LSCylinderCollider
            {
                Radius = Fixed64.One,
                Size = new Vector3d(Fixed64.Two, (Fixed64)4, Fixed64.Two)
            },
            new LSConeCollider
            {
                Radius = Fixed64.One,
                Size = new Vector3d(Fixed64.Two, (Fixed64)4, Fixed64.Two)
            },
            new LSCuboidCollider
            {
                Size = new Vector3d(Fixed64.Two, (Fixed64)4, Fixed64.Two)
            },
            MeshTestFixtures.CreateConvexQuadFloor(),
            new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Zero))
        };
        var colliderPosition = new Vector3d(Fixed64.Zero, (Fixed64)4, Fixed64.Zero);
        foreach (LSCollider collider in colliders)
        {
            collider.InitializeWithNoBody(new TestMatterAgent(
                context,
                new FixedTransform(
                    colliderPosition,
                    FixedQuaternion.Identity,
                    Vector3d.One)));
        }
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.OverlapCircleAll(
            new Vector3d(Fixed64.Zero, (Fixed64)(-3), Fixed64.Zero),
            Fixed64.Zero,
            IncludeLayerZero,
            hits);

        count.Should().Be(colliders.Length);
        for (int index = 0; index < colliders.Length; index++)
        {
            hits[index].Collider.Should().BeSameAs(colliders[index]);
            hits[index].Distance.Should().Be(Fixed64.Zero);
            hits[index].Direction.Should().Be(Vector3d.Zero);
        }
    }

    [Fact]
    public void OverlapCircle_ShouldReturnClosestLayerFilteredHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicSphere(context, new Vector3d(1, 0, 0), new PhysicsLayer(2));
        LSSphereCollider included = CreateDynamicSphere(context, new Vector3d(3, 0, 0));

        bool found = context.Query3D.OverlapCircle(
            Vector3d.Zero,
            (Fixed64)4,
            out Physics3DHit hit,
            IncludeLayerZero);

        found.Should().BeTrue();
        hit.Collider.Should().BeSameAs(included);
        hit.Distance.Should().Be(Fixed64.FromFraction(5, 2));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCircle_AtCuboidCenter_ShouldReportProjectedContainmentWithSurfaceAnchor()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid =
            CreateBodylessCuboid(context, Vector3d.Zero);

        context.Query3D.OverlapCircle(
                Vector3d.Zero,
                Fixed64.FromFraction(3, 5),
                out Physics3DHit hit,
                IncludeLayerZero)
            .Should().BeTrue();

        hit.Collider.Should().BeSameAs(cuboid);
        hit.Distance.Should().Be(Fixed64.Zero);
        hit.Direction.Should().Be(Vector3d.Zero);
        hit.Anchor.TryGetOffsetFrom(
                Vector3d.Zero,
                out Vector3d surfaceOffset)
            .Should().BeTrue();
        surfaceOffset.Should().Be(Vector3d.Right * Fixed64.Half);
    }

    [Fact]
    public void OverlapCircle_WhenSurfaceDistanceExceedsScalarDomain_ShouldReject()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        Fixed64 transverse = (Fixed64)1_600_000_000;
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    transverse - (Fixed64)4,
                    (Fixed64)(-4),
                    transverse - (Fixed64)4),
                new Vector3d(
                    transverse + (Fixed64)4,
                    (Fixed64)4,
                    transverse + (Fixed64)4)),
            out _).Should().BeTrue();
        var cuboid = new LSCuboidCollider();
        cuboid.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d(
                    transverse,
                    Fixed64.Zero,
                    transverse),
                FixedQuaternion.Identity,
                Vector3d.One)));

        Action query = () => context.Query3D.OverlapCircle(
            Vector3d.Zero,
            Fixed64.MaxValue,
            out _,
            IncludeLayerZero);
        bool surfaceHit = GravitasQuery3DService.TryBuildSurfaceOverlapHit(
            cuboid,
            Vector3d.Zero,
            Fixed64.MaxValue,
            out Physics3DHit surfaceResult);

        query.Should().Throw<ArgumentException>().WithMessage("*4,096*");
        surfaceHit.Should().BeFalse();
        surfaceResult.Should().Be(default(Physics3DHit));
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void SurfaceOverlapHit_WhenCuboidAnchorOffsetIsOutsideScalarDomain_ShouldReject()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        LSCuboidCollider cuboid = CreateBodylessCuboid(
            context,
            new Vector3d(
                Fixed64.MaxValue,
                Fixed64.Zero,
                Fixed64.Zero));

        bool hit = GravitasQuery3DService.TryBuildSurfaceOverlapHit(
            cuboid,
            new Vector3d(
                Fixed64.MinValue,
                Fixed64.Zero,
                Fixed64.Zero),
            Fixed64.MaxValue,
            out Physics3DHit result);

        hit.Should().BeFalse();
        result.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void SurfaceOverlapHit_WhenPrimitiveSurfaceOffsetIsOutsideScalarDomain_ShouldReject()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        LSSphereCollider sphere = CreateDynamicSphere(
            context,
            new Vector3d(
                Fixed64.MaxValue,
                Fixed64.Zero,
                Fixed64.Zero));

        bool hit = GravitasQuery3DService.TryBuildSurfaceOverlapHit(
            sphere,
            new Vector3d(
                Fixed64.MinValue,
                Fixed64.Zero,
                Fixed64.Zero),
            Fixed64.MaxValue,
            out Physics3DHit result);

        hit.Should().BeFalse();
        result.Should().Be(default(Physics3DHit));
    }

    [Fact]
    public void OverlapCircle_WithNoCandidate_ShouldEmitDeterministicMissDiagnostic()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Diagnostics.Enable();

        bool found = context.Query3D.OverlapCircle(
            Vector3d.Zero,
            Fixed64.One,
            out Physics3DHit hit,
            IncludeLayerZero);

        found.Should().BeFalse();
        hit.Collider.Should().BeNull();
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
        context.Diagnostics.EventCount.Should().Be(1);
        GravitasDiagnosticEvent diagnostic = context.Diagnostics.Events[0];
        diagnostic.Kind.Should().Be(GravitasDiagnosticEventKind.CircleQuery);
        diagnostic.Hit.Should().BeFalse();
        diagnostic.DataB.Should().Be(0);
    }

    [Fact]
    public void OverlapCircleAll_ShouldResolveColliderIdsThroughOwningContext()
    {
        using GravitasWorldContext contextA = GravitasWorldContext.CreateOwned();
        using GravitasWorldContext contextB = GravitasWorldContext.CreateOwned();
        LSSphereCollider colliderA = CreateDynamicSphere(contextA, Vector3d.Zero);
        LSSphereCollider colliderB = CreateDynamicSphere(contextB, Vector3d.Zero);
        var hitsA = new SwiftList<Physics3DHit>();
        var hitsB = new SwiftList<Physics3DHit>();
        colliderA.Id.Should().Be(colliderB.Id);

        int countA = contextA.Query3D
            .OverlapCircleAll(Vector3d.Zero, Fixed64.One * 2, IncludeLayerZero, hitsA);
        int countB = contextB.Query3D
            .OverlapCircleAll(Vector3d.Zero, Fixed64.One * 2, IncludeLayerZero, hitsB);

        countA.Should().Be(1);
        countB.Should().Be(1);
        hitsA[0].Collider.Should().BeSameAs(colliderA);
        hitsB[0].Collider.Should().BeSameAs(colliderB);
    }

    [Fact]
    public void OverlapCircleInDirection_ShouldFilterByDirectionAndDistance()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider right = CreateDynamicSphere(context, new Vector3d(2, 0, 0));
        CreateDynamicSphere(context, new Vector3d(-1, 0, 0));

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            (Fixed64)3,
            Vector3d.Right,
            out Physics3DHit hitInfo,
            (Fixed64)2,
            IncludeLayerZero);

        hit.Should().BeTrue();
        hitInfo.Collider.Should().BeSameAs(right);
        hitInfo.Distance.Should().Be((Fixed64)1.5f);
    }

    [Fact]
    public void OverlapCircleInDirection_WithZeroDirection_ShouldReturnNoHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicSphere(context, new Vector3d(1, 0, 0));

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            (Fixed64)3,
            Vector3d.Zero,
            out Physics3DHit hitInfo,
            (Fixed64)3,
            IncludeLayerZero);

        hit.Should().BeFalse();
        hitInfo.Collider.Should().BeNull();
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }

    [Fact]
    public void OverlapCircleInDirection_WhenCircleContainsProjection_ShouldReturnZeroDistanceHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateDynamicSphere(context, Vector3d.Zero);

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            Fixed64.Two,
            Vector3d.Right,
            out Physics3DHit hitInfo,
            Fixed64.Zero,
            IncludeLayerZero);

        hit.Should().BeTrue();
        hitInfo.Collider.Should().BeSameAs(collider);
        hitInfo.Distance.Should().Be(Fixed64.Zero);
        hitInfo.Direction.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void OverlapCircleInDirection_WithOnlyBroadPhaseCornerOverlap_ShouldReturnNoHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicSphere(
            context,
            new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One));

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            Fixed64.Half,
            new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.One),
            out Physics3DHit hitInfo,
            Fixed64.Two,
            IncludeLayerZero);

        hit.Should().BeFalse();
        hitInfo.Collider.Should().BeNull();
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCircleInDirection_WithPositiveSubrawGap_ShouldUseExactSeparationDirection()
    {
        static Fixed64 Raw(long value) => Fixed64.FromRaw(value);

        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        var collider = new LSCylinderCollider
        {
            Radius = Raw(2),
            Size = new Vector3d(Raw(4), Raw(1), Raw(4))
        };
        collider.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                Vector3d.Zero,
                new FixedQuaternion(
                    Fixed64.Zero,
                    Fixed64.Zero,
                    Raw(1),
                    Raw(2)),
                Vector3d.One)));
        var queryPosition = new Vector3d(Raw(2), Fixed64.Zero, Fixed64.Zero);

        context.Query3D.OverlapCircleInDirection(
                queryPosition,
                Raw(4),
                Vector3d.Left,
                out Physics3DHit towardSurface,
                Fixed64.Zero,
                IncludeLayerZero)
            .Should().BeTrue();
        context.Query3D.OverlapCircleInDirection(
                queryPosition,
                Raw(4),
                Vector3d.Right,
                out _,
                Fixed64.Zero,
                IncludeLayerZero)
            .Should().BeFalse();

        towardSurface.Collider.Should().BeSameAs(collider);
        towardSurface.Distance.Should().Be(Fixed64.Zero);
        towardSurface.Direction.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void OverlapCircleInDirection_OnDegenerateTriangleProjection_ShouldTreatExactPointAsContained()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        EnsureGrid(context);
        var collider = new LSMeshCollider(
            new[]
            {
                new Vector3d(Fixed64.Zero, -Fixed64.One, Fixed64.Zero),
                Vector3d.Zero,
                new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.One)
            },
            new[] { 0, 1, 2 },
            MeshColliderMode.Concave,
            MeshInertiaPolicy.SurfaceApproximation);
        collider.InitializeWithNoBody(new TestMatterAgent(context));

        context.Query3D.OverlapCircleInDirection(
                Vector3d.Zero,
                Fixed64.Zero,
                Vector3d.Right,
                out Physics3DHit hit,
                Fixed64.Zero,
                IncludeLayerZero)
            .Should().BeTrue();

        hit.Collider.Should().BeSameAs(collider);
        hit.Distance.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void OverlapCircleFamily_WithNegativeRadius_ShouldRejectBeforeMutatingResults()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var hits = new SwiftList<Physics3DHit> { new() };

        Action closest = () => context.Query3D.OverlapCircle(
            Vector3d.Zero,
            -Fixed64.MinIncrement,
            out _,
            IncludeLayerZero);
        Action directional = () => context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            -Fixed64.MinIncrement,
            Vector3d.Right,
            out _,
            Fixed64.One,
            IncludeLayerZero);
        Action all = () => context.Query3D.OverlapCircleAll(
            Vector3d.Zero,
            -Fixed64.MinIncrement,
            IncludeLayerZero,
            hits);

        closest.Should().Throw<ArgumentException>().WithParameterName("radius");
        directional.Should().Throw<ArgumentException>().WithParameterName("radius");
        all.Should().Throw<ArgumentException>().WithParameterName("radius");
        hits.Should().ContainSingle();
    }

    [Fact]
    public void OverlapCircleInDirection_WithSmallRepresentableDirection_ShouldUseRobustNormalization()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicSphere(context, new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero));

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            (Fixed64)3,
            new Vector3d(Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero),
            out Physics3DHit hitInfo,
            (Fixed64)3,
            IncludeLayerZero);

        hit.Should().BeTrue();
        hitInfo.Collider.Should().BeSameAs(target);
    }

    [Fact]
    public void OverlapCircleFamily_ShouldIgnoreQueryYAndDirectionY()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider target = CreateDynamicSphere(
            context,
            new Vector3d((Fixed64)2, (Fixed64)5, Fixed64.Zero));
        var query = new Vector3d(Fixed64.Zero, (Fixed64)(-3), Fixed64.Zero);
        var hits = new SwiftList<Physics3DHit>();

        context.Query3D.OverlapCircle(
                query,
                (Fixed64)3,
                out Physics3DHit closest,
                IncludeLayerZero)
            .Should().BeTrue();
        context.Query3D.OverlapCircleInDirection(
                query,
                (Fixed64)3,
                new Vector3d(Fixed64.MinIncrement, Fixed64.MaxValue, Fixed64.Zero),
                out Physics3DHit directional,
                (Fixed64)2,
                IncludeLayerZero)
            .Should().BeTrue();
        context.Query3D.OverlapCircleAll(
                query,
                (Fixed64)3,
                IncludeLayerZero,
                hits)
            .Should().Be(1);

        closest.Collider.Should().BeSameAs(target);
        directional.Collider.Should().BeSameAs(target);
        hits[0].Collider.Should().BeSameAs(target);
        closest.Distance.Should().Be((Fixed64)1.5m);
        directional.Distance.Should().Be(closest.Distance);
        hits[0].Distance.Should().Be(closest.Distance);
        closest.Direction.Should().Be(new Vector3d((Fixed64)1.5m, Fixed64.Zero, Fixed64.Zero));
    }

    [Fact]
    public void OverlapCircleInDirection_WithHitBeyondMaxDistance_ShouldReturnNoHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicSphere(context, new Vector3d(3, 0, 0));

        bool hit = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            (Fixed64)4,
            Vector3d.Right,
            out Physics3DHit hitInfo,
            Fixed64.One,
            IncludeLayerZero);

        hit.Should().BeFalse();
        hitInfo.Collider.Should().BeNull();
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapCircleAll_WithColliderSpanningManyVoxels_ShouldReturnSingleColliderHit()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateLargeDynamicSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D
            .OverlapCircleAll(Vector3d.Zero, (Fixed64)4, IncludeLayerZero, hits);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void OverlapQueries_ShouldRejectShapeMissesFromOverlappingProjectedBounds()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider broadMiss = CreateBodylessSphere(
            context,
            new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Half));
        LSCuboidCollider narrowMiss = CreateBodylessCuboid(
            context,
            new Vector3d(
                Fixed64.FromFraction(3, 5),
                Fixed64.Zero,
                Fixed64.FromFraction(3, 5)));
        Fixed64 radius = Fixed64.FromFraction(1, 8);
        var circleHits = new SwiftList<Physics3DHit>();
        var sphereHits = new SwiftList<Physics3DHit>();
        context.Diagnostics.Enable();

        broadMiss.Center.Magnitude.Should().BeGreaterThan(broadMiss.ScaledRadius + radius);
        narrowMiss.Center.Magnitude.Should().BeLessThanOrEqualTo(narrowMiss.ScaledRadius + radius);
        narrowMiss.ClosestPointOnSurface(Vector3d.Zero).Magnitude.Should().BeGreaterThan(radius);

        int circleCount = context.Query3D.OverlapCircleAll(Vector3d.Zero, radius, IncludeLayerZero, circleHits);
        int circleCandidates = context.Query3D.LastQueryCandidateCount;
        int sphereCount = context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            radius,
            IncludeLayerZero,
            sphereHits);

        circleCount.Should().Be(0);
        sphereCount.Should().Be(0);
        circleHits.Count.Should().Be(0);
        sphereHits.Count.Should().Be(0);
        circleCandidates.Should().Be(2);
        context.Query3D.LastQueryCandidateCount.Should().Be(2);
        context.Diagnostics.EventCount.Should().Be(1);
        GravitasDiagnosticEvent diagnostic = context.Diagnostics.Events[0];
        diagnostic.Kind.Should().Be(GravitasDiagnosticEventKind.CircleQuery);
        diagnostic.Hit.Should().BeFalse();
        diagnostic.DataB.Should().Be(0);
        diagnostic.ColliderAId.Should().Be(-1);
        diagnostic.ColliderAType.Should().Be(ColliderType.None);
    }

    [Fact]
    public void OverlapQueries_WithStalePartitionColliderId_ShouldIgnoreStaleEntry()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateBodylessSphere(context, Vector3d.Zero);
        // Finish normal topology reconciliation before injecting the stale entry;
        // otherwise that repair removes it before the query's defensive filter runs.
        context.RefreshQueryPartitions().Should().BeTrue();
        for (int i = 0; i < collider.PartitionCoordinates!.Count; i++)
        {
            context.World.TryGetScanCell(collider.PartitionCoordinates[i], out ScanCell? cell).Should().BeTrue();
            cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            partition!.ContainedStaticObjects!.TryAddUnique(collider.Id + 1).Should().BeTrue();
        }

        context.Physics.TryGetColliderById(collider.Id + 1, out _).Should().BeFalse();
        var circleHits = new SwiftList<Physics3DHit>();
        var sphereHits = new SwiftList<Physics3DHit>();

        int circleCount = context.Query3D.OverlapCircleAll(
            Vector3d.Zero,
            Fixed64.One,
            IncludeLayerZero,
            circleHits);
        int sphereCount = context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            Fixed64.One,
            IncludeLayerZero,
            sphereHits);

        circleCount.Should().Be(1);
        sphereCount.Should().Be(1);
        circleHits[0].Collider.Should().BeSameAs(collider);
        sphereHits[0].Collider.Should().BeSameAs(collider);
    }

    [Fact]
    public void OverlapCircleAll_AfterGridRemoval_ShouldIgnoreDetachedColliders()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider collider = CreateBodylessSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        context.Query3D.OverlapCircleAll(
            Vector3d.Zero,
            Fixed64.One,
            IncludeLayerZero,
            hits).Should().Be(1);

        context.World.TryRemoveGrid(0).Should().BeTrue();

        context.Query3D.OverlapCircleAll(
            Vector3d.Zero,
            Fixed64.One,
            IncludeLayerZero,
            hits).Should().Be(0);
        hits.Should().BeEmpty();
        collider.IsPartitioned.Should().BeTrue();
    }

    [Fact]
    public void ClosestOverlapQueries_ShouldKeepNearerHitWhenFartherCandidateIsProcessedLater()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateDynamicSphere(context, Vector3d.Right * 2);
        LSSphereCollider nearer = CreateDynamicSphere(context, Vector3d.Right);

        bool closestFound = context.Query3D.OverlapCircle(
            Vector3d.Zero,
            (Fixed64)3,
            out Physics3DHit closest,
            IncludeLayerZero);
        bool directionalFound = context.Query3D.OverlapCircleInDirection(
            Vector3d.Zero,
            (Fixed64)3,
            Vector3d.Right,
            out Physics3DHit directional,
            (Fixed64)3,
            IncludeLayerZero);

        closestFound.Should().BeTrue();
        directionalFound.Should().BeTrue();
        closest.Collider.Should().BeSameAs(nearer);
        directional.Collider.Should().BeSameAs(nearer);
        closest.Distance.Should().Be(Fixed64.Half);
        directional.Distance.Should().Be(Fixed64.Half);
    }

    [Fact]
    public void OverlapSphereAgainstStaticAll_ShouldFilterExcludedLayerTriggerAndMovableDynamicTargets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider excluded = CreateBodylessSphere(context, Vector3d.Right);
        LSSphereCollider included = CreateBodylessSphere(context, Vector3d.Right * 2);
        _ = CreateDynamicSphere(context, Vector3d.Right * 3);
        _ = CreateBodylessSphere(context, Vector3d.Right * 4, new PhysicsLayer(1));
        _ = CreateBodylessSphere(context, Vector3d.Right * 5, isTrigger: true);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            (Fixed64)6,
            IncludeLayerZero,
            hits,
            excluded,
            includeTriggers: false);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(included);
        hits.Should().NotContain(hit => ReferenceEquals(hit.Collider, excluded));
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapSphereAgainstStaticAll_ShouldSuppressLinkedTargetsForExcludedCollider()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> linked = scenario.CreateSphere(Vector3d.Right, immovable: true);
        ScenarioBody<LSSphereCollider> included = scenario.CreateSphere(Vector3d.Right * 2, immovable: true);
        _ = scenario.Context.Constraints3D.RegisterJoint(CreateBallSocket(source.Body, linked.Body));
        var hits = new SwiftList<Physics3DHit>();

        int count = scenario.Context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            (Fixed64)3,
            IncludeLayerZero,
            hits,
            source.Collider);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(included.Collider);
        scenario.Context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapSphereAgainstStaticAll_ShouldIncludeTriggerWhenRequested()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        LSSphereCollider trigger = CreateBodylessSphere(context, Vector3d.Right, isTrigger: true);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            (Fixed64)2,
            IncludeLayerZero,
            hits,
            excludedCollider: null,
            includeTriggers: true);

        count.Should().Be(1);
        hits[0].Collider.Should().BeSameAs(trigger);
        context.Query3D.LastQueryCandidateCount.Should().Be(1);
    }

    [Fact]
    public void OverlapSphereAgainstStaticAll_WithNonPositiveRadius_ShouldReturnNoHits()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        _ = CreateBodylessSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();

        int count = context.Query3D.OverlapSphereAgainstStaticAll(
            Vector3d.Zero,
            Fixed64.Zero,
            IncludeLayerZero,
            hits);

        count.Should().Be(0);
        hits.Count.Should().Be(0);
        context.Query3D.LastQueryCandidateCount.Should().Be(0);
    }


    private static LSSphereCollider CreateDynamicSphere(
        GravitasWorldContext context,
        Vector3d position,
        PhysicsLayer? layer = null)
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(context);
        var collider = new LSSphereCollider();
        if (layer.HasValue)
            collider.Layer = layer.Value;
        var body = new SolidBody(agent, collider)
        {
            Mass = Fixed64.One
        };

        body.Initialize(position, FixedQuaternion.Identity);
        return collider;
    }

    private static LSSphereCollider CreateBodylessSphere(
        GravitasWorldContext context,
        Vector3d position,
        PhysicsLayer? layer = null,
        bool isTrigger = false)
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(
            context,
            new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));
        var collider = new LSSphereCollider
        {
            IsTrigger = isTrigger
        };
        if (layer.HasValue)
            collider.Layer = layer.Value;

        collider.InitializeWithNoBody(agent);
        return collider;
    }

    private static LSCuboidCollider CreateBodylessCuboid(GravitasWorldContext context, Vector3d position)
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(
            context,
            new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));
        var collider = new LSCuboidCollider();
        collider.InitializeWithNoBody(agent);
        return collider;
    }

    private static LSSphereCollider CreateLargeDynamicSphere(GravitasWorldContext context, Vector3d position)
    {
        EnsureGrid(context);
        var agent = new TestMatterAgent(context);
        var collider = new LSSphereCollider { Radius = (Fixed64)3 };
        var body = new SolidBody(agent, collider)
        {
            Mass = Fixed64.One
        };

        body.Initialize(position, FixedQuaternion.Identity);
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

    private static JointDefinition3D CreateBallSocket(SolidBody first, SolidBody second)
    {
        return new JointDefinition3D(
            first,
            second,
            LocalFrame(Vector3d.Zero),
            LocalFrame(Vector3d.Zero),
            JointType3D.BallSocket,
            JointLimit3D.Unrestricted,
            JointMotor3D.Disabled,
            JointCollisionPolicy.SuppressLinked);
    }

    private static FixedTransform LocalFrame(Vector3d position) =>
        new(position, FixedQuaternion.Identity, Vector3d.One);
}
