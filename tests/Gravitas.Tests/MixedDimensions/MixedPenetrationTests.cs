using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed class MixedPenetrationTests
{
    private static readonly PhysicsQueryBudget Budget = new(0, 0, 1_000_000);

    [Theory]
    [InlineData(false, ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(true, ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(false, ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(true, ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(false, ColliderShapeDefinitionKind.Cone)]
    [InlineData(true, ColliderShapeDefinitionKind.Cone)]
    [InlineData(false, ColliderShapeDefinitionKind.ConvexMesh)]
    [InlineData(true, ColliderShapeDefinitionKind.ConvexMesh)]
    public void FlatPrismDistinguishesWallTouchFromOneRawCrossing(bool polygon, ColliderShapeDefinitionKind kind)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = Square(polygon);
        slab.MixedHalfThicknessOverride = Fixed64.One;
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var shape = SpatialShape(kind);
        // Even the widest ring of the cone is strictly between the slab caps.
        foreach (int gap in new[] { -1, 0, 1 })
        {
            var spatial = shape.CreateCollider();
            spatial.InitializeWithNoBody(Agent(context, Vector3d.Right * (Fixed64.One + Fixed64.FromRaw(gap))));
            AssertPair(spatial, slab, gap < 0);
        }
    }

    [Theory]
    [InlineData(ColliderShapeDefinitionKind.Sphere)]
    [InlineData(ColliderShapeDefinitionKind.Capsule)]
    [InlineData(ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(ColliderShapeDefinitionKind.Cone)]
    [InlineData(ColliderShapeDefinitionKind.ConvexMesh)]
    public void CapsuleSlabChecksStraightSpanAgainstTiltedShapes(ColliderShapeDefinitionKind kind)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)6) { MixedHalfThicknessOverride = Fixed64.Two };
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var spatial = SpatialShape(kind).CreateCollider();
        // Tilt about X preserves the half-unit X support. Neither rounded end reaches the target.
        spatial.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            Vector3d.Zero, FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Half), Vector3d.One)));
        foreach (int gap in new[] { 1, 0, -1 })
        {
            spatial.Position = Vector3d.Right * (Fixed64.One + Fixed64.Half + Fixed64.FromRaw(gap));
            AssertPair(spatial, slab, gap < 0);
        }
    }

    [Theory]
    [InlineData(ColliderShapeDefinitionKind.Sphere)]
    [InlineData(ColliderShapeDefinitionKind.Capsule)]
    [InlineData(ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(ColliderShapeDefinitionKind.Cone)]
    [InlineData(ColliderShapeDefinitionKind.ConvexMesh)]
    public void CapsuleSlabKeepsHalfRawEndDiskIntrusion(ColliderShapeDefinitionKind kind)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var spatial = SpatialShape(kind).CreateCollider();
        spatial.InitializeWithNoBody(Agent(context, new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Three + Fixed64.Half)));
        // Six units of full height touches at Z = 3. Odd heights move the disk center by half a raw unit.
        foreach (int delta in new[] { -1, 0, 1 })
        {
            var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)6 + Fixed64.FromRaw(delta))
                { MixedHalfThicknessOverride = Fixed64.Two };
            slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
            AssertPair(spatial, slab, delta > 0);
        }
    }

    [Theory]
    [InlineData(3, 0, 0)]
    [InlineData(-3, 0, 0)]
    [InlineData(0, 3, 0)]
    [InlineData(0, -3, 0)]
    [InlineData(0, 0, 6)]
    [InlineData(0, 0, -6)]
    public void CapsuleSlabTouchingMeshBoundsStillChargesEntireHull(int x, int y, int z)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)5) { MixedHalfThicknessOverride = Fixed64.One };
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var cube = MeshTestFixtures.CreateConvexCube();
        cube.InitializeWithNoBody(Agent(context, new Vector3d(x, y, z) * Fixed64.Half));
        var work = AssertPair(cube, slab, false);
        Assert.Equal(26UL, work.Geometry);
    }

    [Theory]
    [InlineData(long.MinValue)]
    [InlineData(0L)]
    [InlineData(long.MaxValue)]
    public void FlatSurfaceInsideCapsuleSlabStillPenetratesAtClippedBounds(long z)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var origin = new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.FromRaw(z));
        var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)5) { MixedHalfThicknessOverride = Fixed64.One };
        slab.InitializeWithNoBody(Agent(context, origin));
        var surface = new LSMeshCollider(
            new[] { new Vector3d(-2, -1, 0), new Vector3d(2, -1, 0), new Vector3d(0, 1, 0) },
            new[] { 0, 1, 2 }, MeshColliderMode.Convex, MeshInertiaPolicy.SurfaceApproximation);
        surface.InitializeWithNoBody(Agent(context, origin));
        Assert.Equal(surface.Bounds.Min.Z, surface.Bounds.Max.Z);
        AssertPair(surface, slab, true);
    }

    [Fact]
    public void YawedCapsuleSlabUsesTheCommittedPlanarAxisAtLargeCoordinates()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var origin = new Vector3d(1_900_000_000, 3, -1_900_000_000);
        var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)6);
        slab.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            origin, PhysicsScenarioBuilder.Yaw(37), Vector3d.One)));
        var sphere = ColliderShapeDefinition.Sphere(Fixed64.Half).CreateCollider();
        sphere.InitializeWithNoBody(Agent(context, origin));
        var tip = origin + new Vector3d(-FixedMath.Sin(slab.Rotation) * Fixed64.Two, Fixed64.Zero,
            FixedMath.Cos(slab.Rotation) * Fixed64.Two);
        foreach (int gap in new[] { 1, 0, -1 })
        {
            sphere.Position = tip + new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.One + Fixed64.Half + Fixed64.FromRaw(gap));
            AssertPair(sphere, slab, gap < 0);
        }
    }

    [Theory]
    [InlineData(MeshColliderMode.Convex)]
    [InlineData(MeshColliderMode.Concave)]
    public void CapsuleSlabTestsFiniteTriangleAtVerticalRim(MeshColliderMode mode)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)6) { MixedHalfThicknessOverride = Fixed64.One };
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        // The triangle in y + z = 4 just touches the end disk on the top cap.
        var triangle = new LSMeshCollider(
            new[] { new Vector3d(-1, 0, 4), new Vector3d(1, 0, 4), new Vector3d(0, 2, 2) },
            new[] { 0, 1, 2 }, mode, MeshInertiaPolicy.SurfaceApproximation);
        triangle.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        foreach (int gap in new[] { 1, 0, -1 })
        {
            triangle.Position = Vector3d.Up * Fixed64.FromRaw(gap);
            Assert.True(triangle.Bounds.Intersects(slab.MixedBounds3D));
            AssertPair(triangle, slab, gap < 0);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ObliquePrismWallDetectsSubRawIntrusionInsideOverlappingBounds(bool mesh)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var origin = new Vector3d(1_900_000_000, 0, -1_900_000_000);
        var slab = new LSPolygonCollider2D(new Vector2d(-12, 5), new Vector2d(-12, -5), new Vector2d(12, -5));
        slab.InitializeWithNoBody(Agent(context, origin));
        LSCollider spatial = mesh ? MeshTestFixtures.CreateConvexCube() : new LSCuboidCollider { Size = Vector3d.One };
        spatial.InitializeWithNoBody(Agent(context, origin));

        // The nearest corner crosses 5x + 12z = 0 by only 5/13 of a raw unit.
        foreach (int raw in new[] { 1, 0, -1 })
        {
            spatial.Position = origin + new Vector3d(Fixed64.Half + Fixed64.FromRaw(raw), Fixed64.Zero, Fixed64.Half);
            Assert.True(spatial.Bounds.Intersects(slab.MixedBounds3D));
            AssertPair(spatial, slab, raw < 0);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void YawedCuboidChecksFiniteCapsAndSeparatingAxes(bool polygon)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = Square(polygon);
        slab.MixedHalfThicknessOverride = Fixed64.One;
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var box = new LSCuboidCollider { Size = Vector3d.One };
        box.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            Vector3d.Zero, PhysicsScenarioBuilder.Yaw(45), Vector3d.One)));
        AssertPair(box, slab, true);
        box.Position = new Vector3d(1, 0, 1);
        Assert.True(box.Bounds.Intersects(slab.MixedBounds3D));
        AssertPair(box, slab, false);
        box.Position = Vector3d.Up * Fixed64.FromFraction(3, 2);
        AssertPair(box, slab, false);
        box.Position -= Vector3d.Up * Fixed64.MinIncrement;
        AssertPair(box, slab, true);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FiniteTrianglesTestTheCapAndEdgesWithoutFillingAnOpenSurface(bool polygon)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = Square(polygon);
        slab.MixedHalfThicknessOverride = Fixed64.Half;
        slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var triangle = new LSMeshCollider(
            new[] { new Vector3d(-1, 0, 2), new Vector3d(2, 0, -1), new Vector3d(2, 0, 2) },
            new[] { 0, 1, 2 }, MeshColliderMode.Convex, MeshInertiaPolicy.SurfaceApproximation);
        triangle.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        // The plane cuts the slab but x + z >= 1 only meets its corner.
        AssertPair(triangle, slab, false);
        triangle.Position = -Vector3d.Right * Fixed64.MinIncrement;
        AssertPair(triangle, slab, true);
        triangle.Position = new Vector3d(-Fixed64.Half, Fixed64.Half, Fixed64.Zero);
        AssertPair(triangle, slab, false);
        triangle.Position -= Vector3d.Up * Fixed64.MinIncrement;
        AssertPair(triangle, slab, true);
    }

    [Theory]
    [InlineData(ColliderShapeDefinition2DKind.AABBox)]
    [InlineData(ColliderShapeDefinition2DKind.ConvexPolygon)]
    [InlineData(ColliderShapeDefinition2DKind.Capsule)]
    public void OnlyClosedConvexMeshesBlockAContainedSlab(ColliderShapeDefinition2DKind kind)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var slab = kind == ColliderShapeDefinition2DKind.Capsule
            ? new LSCapsuleCollider2D(Fixed64.Half, Fixed64.Two)
            : Square(kind == ColliderShapeDefinition2DKind.ConvexPolygon);
        slab.MixedHalfThicknessOverride = Fixed64.Quarter;
        slab.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            Vector3d.Zero, PhysicsScenarioBuilder.Yaw(37), Vector3d.One)));
        foreach (var mode in new[] { MeshColliderMode.Concave, MeshColliderMode.Convex })
        {
            var cube = MeshTestFixtures.CreateConvexCube(mode);
            cube.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
                Vector3d.Zero, PhysicsScenarioBuilder.Yaw(19), new Vector3d(3, 2, 4))));
            AssertPair(cube, slab, mode == MeshColliderMode.Convex);
        }
    }

    [Fact]
    public void PairCheckUsesCommittedShapesAndBypassesPairFilteringInBothMode()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var slab = new LSCompoundCollider2D(
            new CompoundColliderPart2D(ColliderShapeDefinition2D.AABBox(Vector2d.One), Vector2d.Right * (Fixed64)4),
            new CompoundColliderPart2D(ColliderShapeDefinition2D.AABBox(Vector2d.One)));
        var spatial = new LSCompoundCollider(
            new CompoundColliderPart(ColliderShapeDefinition.Cuboid(Vector3d.One), Vector3d.Left * (Fixed64)4),
            new CompoundColliderPart(ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One))) { IsTrigger = true };
        var agent = Agent(context, Vector3d.Zero);
        slab.InitializeWithNoBody(agent);
        spatial.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        agent.Transform.LocalPosition = Vector3d.Up * (Fixed64)5;
        AssertPair(spatial, slab, true);
        slab.Rebuild();
        AssertPair(spatial, slab, false);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CommittedSlabReachIsCheckedEvenOutsideMixedMode(bool capsule)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var box = new LSCuboidCollider { Size = Vector3d.One };
        box.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        // Both footprints have reach 2,000. The thicknesses bracket the 4,096 limit.
        foreach (int y in new[] { 3574, 3575 })
        {
            LSCollider2D slab = capsule
                ? new LSCapsuleCollider2D(Fixed64.One, (Fixed64)4000)
                : new LSAABBoxCollider2D(new Vector2d(2400, 3200));
            slab.MixedHalfThicknessOverride = (Fixed64)y;
            slab.InitializeWithNoBody(Agent(context, Vector3d.Zero));
            if (y == 3574)
                AssertPair(box, slab, true);
            else
                Assert.Throws<ArgumentException>(() => CollisionDetectionMixed.CheckPenetration(box, slab, Budget, out _, out _));
        }
    }

    [Fact]
    public void PairCheckRequiresBoundCollidersInTheSameContext()
    {
        using var context = GravitasWorldContext.CreateOwned();
        using var other = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var stadium = new LSCapsuleCollider2D(Fixed64.Half, Fixed64.Two);
        var spatial = new LSSphereCollider();
        Assert.Throws<ArgumentNullException>(() => CollisionDetectionMixed.CheckPenetration(null!, stadium, Budget, out _, out _));
        Assert.Throws<ArgumentNullException>(() => CollisionDetectionMixed.CheckPenetration(spatial, null!, Budget, out _, out _));
        Assert.Throws<InvalidOperationException>(() => CollisionDetectionMixed.CheckPenetration(spatial, stadium, Budget, out _, out _));
        spatial.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        var foreign = Square(true);
        foreign.InitializeWithNoBody(Agent(other, Vector3d.Zero));
        Assert.Throws<ArgumentException>(() => CollisionDetectionMixed.CheckPenetration(spatial, foreign, Budget, out _, out _));
        stadium.InitializeWithNoBody(Agent(context, Vector3d.Zero));
        AssertPair(spatial, stadium, true);
    }

    private static ColliderShapeDefinition SpatialShape(ColliderShapeDefinitionKind kind) => kind switch
    {
        ColliderShapeDefinitionKind.Sphere => ColliderShapeDefinition.Sphere(Fixed64.Half),
        ColliderShapeDefinitionKind.Capsule => ColliderShapeDefinition.Capsule(Fixed64.Half, Fixed64.Two),
        ColliderShapeDefinitionKind.Cuboid => ColliderShapeDefinition.Cuboid(Vector3d.One),
        ColliderShapeDefinitionKind.Cylinder => ColliderShapeDefinition.Cylinder(Fixed64.Half, Fixed64.One),
        ColliderShapeDefinitionKind.Cone => ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One),
        _ => MeshTestFixtures.CreateConvexCubeDefinition()
    };

    private static PhysicsQueryWork AssertPair(LSCollider spatial, LSCollider2D planar, bool expected)
    {
        var before = spatial.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, CollisionDetectionMixed.CheckPenetration(
            spatial, planar, Budget, out bool? hit, out var work));
        Assert.Equal(expected, hit);
        Assert.Equal(0UL, work.Discovery);
        Assert.Equal(0UL, work.Candidates);
        var shortBudget = new PhysicsQueryBudget(0, 0, work.Geometry - 1);
        Assert.Equal(PhysicsQueryExecutionStatus.WorkBudgetExceeded, CollisionDetectionMixed.CheckPenetration(
            spatial, planar, shortBudget, out hit, out _));
        Assert.Null(hit);
        var exact = new PhysicsQueryBudget(0, 0, work.Geometry);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, CollisionDetectionMixed.CheckPenetration(
            spatial, planar, exact, out hit, out var repeated));
        Assert.Equal(expected, hit);
        Assert.Equal(work, repeated);
        Assert.Equal(before, spatial.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        return work;
    }

    private static LSCollider2D Square(bool polygon) => polygon
        ? new LSPolygonCollider2D(new Vector2d(-1, -1) * Fixed64.Half, new Vector2d(1, -1) * Fixed64.Half,
            new Vector2d(1, 1) * Fixed64.Half, new Vector2d(-1, 1) * Fixed64.Half)
        : new LSAABBoxCollider2D(Vector2d.One);

    private static TestMatterAgent Agent(GravitasWorldContext context, Vector3d position) =>
        new(context, new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));
}
