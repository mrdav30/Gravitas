using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyCompoundPolytopeClearanceTests
{
    private static readonly Vector3d PartOffset = Vector3d.Forward * (Fixed64)4;
    private static readonly CompoundColliderPart Core =
        CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, -PartOffset);

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void TryAdd_ShouldDistinguishOneRawPenetrationFromTouching(bool meshPart, bool meshTarget)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        CompoundColliderPart added = meshPart
            ? new CompoundColliderPart(MeshTestFixtures.CreateConvexCubeDefinition())
            : CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero);
        LSCollider obstacle = meshTarget
            ? MeshTestFixtures.CreateConvexCube()
            : new LSCuboidCollider { Size = Vector3d.One };
        scene.InitializeStaticCollider(obstacle, PartOffset + Vector3d.Right * (Fixed64.One - Fixed64.MinIncrement));
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        obstacle.Position = PartOffset + Vector3d.Right;
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(2, actor.Collider.PartCount);
    }

    [Fact]
    public void TryAdd_ShouldAcceptSeparatedRotatedBoxesWithOverlappingBounds()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        FixedQuaternion rotation = PhysicsScenarioBuilder.Yaw(45);
        var actor = scene.CreateBody(new LSCompoundCollider(Core), PartOffset, rotation);
        var size = new Vector3d((Fixed64)4, Fixed64.One, Fixed64.Half);
        var obstacle = new LSCuboidCollider { Size = size };
        Vector3d obstaclePosition = PartOffset + rotation * Vector3d.Forward;
        obstacle.InitializeWithNoBody(new TestMatterAgent(scene.Context,
            new FixedTransform(obstaclePosition, rotation, Vector3d.One)));

        var append = actor.Body.TryAddCompoundPart(CompoundColliderPart.Cuboid(size, Vector3d.Zero));
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
        Assert.True(actor.Collider.GetPartCollider(1).Bounds.Intersects(obstacle.Bounds));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void TryAdd_ShouldUseSubRawAuthoredMeshExtent(bool meshPart)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        var scale = new Vector3d(Fixed64.One + Fixed64.MinIncrement, Fixed64.One, Fixed64.One);
        ColliderShapeDefinition mesh = MeshTestFixtures.CreateConvexCubeDefinition();
        var added = meshPart
            ? new CompoundColliderPart(mesh, Vector3d.Zero, FixedQuaternion.Identity, scale)
            : CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero);
        LSCollider obstacle = meshPart ? new LSCuboidCollider { Size = Vector3d.One } : mesh.CreateRuntimeCollider();
        var target = scene.CreateBody(obstacle, PartOffset + Vector3d.Right, FixedQuaternion.Identity, immovable: true);
        target.Body.Agent.Transform.LocalScale = meshPart ? Vector3d.One : scale;
        obstacle.Simulate();
        Assert.True(obstacle.TryGetCommittedOwnerScale(out Vector3d targetScale));
        Assert.Equal(meshPart ? Vector3d.One : scale, targetScale);

        // Center distance is one unit and the authored mesh adds half a raw unit of reach.
        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        target.Body.SetPosition(PartOffset + Vector3d.Right * (Fixed64.One + Fixed64.MinIncrement));
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(2, actor.Collider.PartCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TryAdd_ShouldBlockSubRawConePenetrationIntoAuthoredMesh(bool meshPart)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        var scale = new Vector3d(Fixed64.One, Fixed64.One + Fixed64.MinIncrement, Fixed64.One);
        var cube = MeshTestFixtures.CreateConvexCubeDefinition();
        var cone = ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One);
        var added = meshPart
            ? new CompoundColliderPart(cube, Vector3d.Zero, FixedQuaternion.Identity, scale)
            : new CompoundColliderPart(cone);
        LSCollider obstacle = (meshPart ? cone : cube).CreateRuntimeCollider();
        Vector3d position = PartOffset + Vector3d.Up;
        var target = scene.CreateBody(obstacle, position, FixedQuaternion.Identity, immovable: true);
        if (!meshPart)
        {
            target.Body.Agent.Transform.LocalScale = scale;
            obstacle.Simulate();
        }

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        target.Body.SetPosition(position + Vector3d.Up * Fixed64.MinIncrement);
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
    }

    [Theory]
    [InlineData(MeshColliderMode.Convex, false)]
    [InlineData(MeshColliderMode.Concave, false)]
    [InlineData(MeshColliderMode.Convex, true)]
    public void TryAdd_ShouldUseFiniteConeSectionAgainstOpenMesh(MeshColliderMode mode, bool meshPart)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        Fixed64 q = Fixed64.Quarter;
        Vector3d[] vertices = [new(q, Fixed64.Zero, -q), new(q, Fixed64.Zero, q), new(Fixed64.Half, Fixed64.Zero, q)];
        var panel = new LSMeshCollider(vertices, [0, 1, 2], mode, MeshInertiaPolicy.SurfaceApproximation);
        var cone = ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One);
        var added = meshPart
            ? new CompoundColliderPart(MeshTestFixtures.CreateDefinition(panel), panel.LocalOffset)
            : new CompoundColliderPart(cone);
        LSCollider obstacle = meshPart ? cone.CreateRuntimeCollider() : panel;
        // At y = 0 the cone section has radius 1/4. The panel's inner edge
        // touches the section at its midpoint and enters after a one-raw move.
        Vector3d inward = Vector3d.Right * (meshPart ? Fixed64.MinIncrement : -Fixed64.MinIncrement);
        scene.InitializeStaticCollider(obstacle, PartOffset + inward);

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        obstacle.Position = PartOffset;
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
    }

    [Theory]
    [InlineData(MeshColliderMode.Convex, ColliderReconfigurationStatus.Blocked)]
    [InlineData(MeshColliderMode.Concave, ColliderReconfigurationStatus.Applied)]
    public void TryAddCone_ShouldOnlyFillClosedConvexMesh(MeshColliderMode mode, ColliderReconfigurationStatus expected)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        var cone = CompoundColliderPart.Cone(Fixed64.Quarter, Fixed64.Half, Vector3d.Zero);
        var shell = MeshTestFixtures.CreateConvexCube(mode, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(shell, PartOffset);

        var append = actor.Body.TryAddCompoundPart(cone);
        Assert.Equal(expected, append.Status);
        Assert.Same(expected == ColliderReconfigurationStatus.Blocked ? shell : null, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
    }

    [Fact]
    public void TryAdd_ShouldRespectTheHoleInAConcaveSurface()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        var added = CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero);
        Vector3d[] vertices =
        [
            new(-2, 0, -2), new(2, 0, -2), new(2, 0, 2), new(-2, 0, 2),
            new(-1, 0, -1), new(1, 0, -1), new(1, 0, 1), new(-1, 0, 1)
        ];
        int[] triangles = [0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        var ring = new LSMeshCollider(vertices, triangles, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(ring, PartOffset + Vector3d.Right * (Fixed64)2);

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(ring, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        ring.Position = PartOffset;
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TryAdd_ShouldBlockEnclosureByAClosedConvexMesh(bool appendPanel)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        var cube = MeshTestFixtures.CreateConvexCubeDefinition();
        Fixed64 q = Fixed64.Quarter;
        Vector3d[] panel = [new(-q, -q, Fixed64.Zero), new(q, -q, Fixed64.Zero), new(q, q, Fixed64.Zero), new(-q, q, Fixed64.Zero)];
        CompoundColliderPart added = appendPanel
            ? new CompoundColliderPart(ColliderShapeDefinition.ConvexMesh(
                panel, [0, 1, 2, 0, 2, 3], MeshInertiaPolicy.SurfaceApproximation))
            : new CompoundColliderPart(cube);
        LSCollider obstacle = appendPanel
            ? new LSMeshCollider(cube)
            : new LSCuboidCollider { Size = Vector3d.One * Fixed64.Half };
        scene.InitializeStaticCollider(obstacle, PartOffset);

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(1, actor.Collider.PartCount);
    }

    [Fact]
    public void TryAdd_ShouldRejectCrossingOpenMeshSurfacesAndAcceptRimTouch()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = CreateCompound(scene);
        int[] triangles = [0, 1, 2, 0, 2, 3];
        Vector3d[] firstVertices = [new(-1, -1, 0), new(1, -1, 0), new(1, 1, 0), new(-1, 1, 0)];
        Vector3d[] secondVertices = [new(0, -1, -1), new(0, -1, 1), new(0, 1, 1), new(0, 1, -1)];
        var added = new CompoundColliderPart(ColliderShapeDefinition.ConvexMesh(
            firstVertices, triangles, MeshInertiaPolicy.SurfaceApproximation));
        var wall = new LSMeshCollider(secondVertices, triangles, MeshColliderMode.Convex, MeshInertiaPolicy.SurfaceApproximation);
        Vector3d atRim = PartOffset + Vector3d.Right * Fixed64.Quarter + Vector3d.Forward;
        scene.InitializeStaticCollider(wall, atRim - Vector3d.Forward * Fixed64.MinIncrement);

        var append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(wall, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        wall.Position = atRim;
        append = actor.Body.TryAddCompoundPart(added);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
    }

    private static ScenarioBody<LSCompoundCollider> CreateCompound(PhysicsScenarioBuilder scene) =>
        scene.CreateBody(new LSCompoundCollider(Core), PartOffset, FixedQuaternion.Identity);

    private static PhysicsScenarioBuilder CreateScene()
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        return scene;
    }
}
