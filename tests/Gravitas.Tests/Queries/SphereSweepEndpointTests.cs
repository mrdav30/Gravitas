using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class SphereSweepEndpointTests
{
    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void Compound_ShouldMatchItsCuboidAtTheLastRepresentableDistance(int rawReduction)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var box = new LSCuboidCollider { Size = Vector3d.One };
        var compound = new LSCompoundCollider(CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero));
        scene.InitializeStaticCollider(box, Vector3d.Right);
        scene.InitializeStaticCollider(compound, Vector3d.Right);
        var worker = new SweptSphereQueryWorker();
        Fixed64 length = Fixed64.MaxValue - Fixed64.FromRaw(rawReduction);
        worker.Prepare(Vector3d.Left * length, Vector3d.Zero, Fixed64.Half);

        Assert.True(worker.TrySweep(box, out var center, out var distance));
        Assert.Equal(length, distance);
        Assert.Equal(Vector3d.Zero, center);
        Assert.True(worker.TrySweep(compound, out center, out distance));
        Assert.Equal(length, distance);
        Assert.Equal(Vector3d.Zero, center);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void TranslatedMesh_ShouldRequireLocalEndpointsOnlyForPublicSweeps(int rawReduction)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var mesh = MeshTestFixtures.CreateConvexCube();
        scene.InitializeStaticCollider(mesh, Vector3d.Right);
        Fixed64 length = Fixed64.MaxValue - Fixed64.FromRaw(rawReduction);
        Vector3d start = Vector3d.Left * length;
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(start, Vector3d.Zero, Fixed64.Half);

        Assert.False(worker.TrySweep(mesh, out var center, out var distance));
        Assert.Equal(Fixed64.Zero, distance);
        Assert.Equal(Vector3d.Zero, center);
        Assert.True(scene.Context.Query3D.TrySweepRelativeSphere(start, Vector3d.Zero,
            Fixed64.Half, mesh, out center, out distance));
        Assert.Equal(length, distance);
        Assert.Equal(Vector3d.Zero, center);
    }

    [Theory]
    [InlineData(1, 1, 0)] // Interior of the face.
    [InlineData(-1, 1, 1)] // Tangent to the forward edge.
    [InlineData(-3, -4, 5)] // Tangent to the origin alone.
    public void Mesh_ShouldKeepFirstContactAtMaximumDistance(int y, int z, int radius)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var mesh = new LSMeshCollider(
            new[] { Vector3d.Zero, Vector3d.Up * 4, Vector3d.Forward * 4 },
            new[] { 0, 1, 2 }, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(mesh, Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        var end = new Vector3d(0, y, z);
        worker.Prepare(end + Vector3d.Left * Fixed64.MaxValue, end, (Fixed64)radius);

        Assert.True(worker.TrySweep(mesh, out var center, out var distance));
        Assert.Equal(Fixed64.MaxValue, distance);
        Assert.Equal(end, center);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void SharedEdge_ShouldKeepFirstAdmittedTriangleAtMaximumDistance(bool acceptFirst)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var mesh = MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave);
        scene.InitializeStaticCollider(mesh, Vector3d.Zero);
        int visits = 0;
        ContinuousSurfaceTriangleAdmission admit = (index, ref hit, axis) => ++visits == 2 || acceptFirst;

        Assert.True(scene.Context.Query3D.TrySweepContinuousSurface(Vector3d.Up * Fixed64.MaxValue,
            Vector3d.Zero, Fixed64.Zero, mesh, admit, out var hit));
        Assert.Equal(acceptFirst ? 1 : 2, visits);
        Assert.Equal(Fixed64.MaxValue, hit.Distance);
        Assert.Equal(Vector3d.Zero, hit.Point);
        Assert.Equal(Vector3d.Up, hit.Normal);
    }

    [Fact]
    public void Mesh_ShouldRetainFaceContactWhenTheInitialPlaneGapExceedsTheScalarRange()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        // The second triangle keeps the chart centered without touching the cast.
        var mesh = new LSMeshCollider(
            new[]
            {
                new Vector3d(1, 0, 0), new Vector3d(1, 4, 0), new Vector3d(1, 0, 4),
                new Vector3d(-1, -4, -4), new Vector3d(-1, 0, -4), new Vector3d(-1, -4, 0)
            },
            new[] { 0, 1, 2, 3, 4, 5 }, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(mesh, Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        var end = new Vector3d(0, 1, 1);
        worker.Prepare(end + Vector3d.Left * Fixed64.MaxValue, end, Fixed64.One);

        Assert.True(worker.TrySweep(mesh, out var center, out var distance));
        Assert.Equal(Fixed64.MaxValue, distance);
        Assert.Equal(end, center);

        worker.Prepare(end + Vector3d.Left * Fixed64.MaxValue,
            end + Vector3d.Left * Fixed64.MinIncrement, Fixed64.One);
        Assert.False(worker.TrySweep(mesh, out _, out _));
    }

    [Fact]
    public void Mesh_ShouldKeepObliqueFaceWhenTheInitialProjectionOverflows()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        // The face lies on 3x + 4y = 25. At the endpoint the radius-five
        // sphere touches (3, 4, 0) in the interior of the triangle.
        var mesh = new LSMeshCollider(
            new[] { new Vector3d(7, 1, 0), new Vector3d(-1, 7, 5), new Vector3d(-1, 7, -5) },
            new[] { 0, 1, 2 }, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(mesh, Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        Fixed64 unit = Fixed64.FromRaw(long.MaxValue / 5);
        var start = new Vector3d(-unit * 3, -unit * 4, Fixed64.Zero);
        worker.Prepare(start, Vector3d.Zero, (Fixed64)5);

        Assert.True(worker.TrySweep(mesh, out var center, out var distance));
        Assert.Equal(unit * 5, distance);
        Assert.Equal(Vector3d.Zero, center);
    }

    [Fact]
    public void Mesh_ShouldRejectAnObliqueFaceOneRawUnitBeyondTheEndpoint()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        // x + 2y = one raw unit. Rounding the plane distances first
        // makes this gap disappear on a maximum-length chord.
        Fixed64 gap = Fixed64.MinIncrement;
        var mesh = new LSMeshCollider(
            new[]
            {
                new Vector3d(gap, Fixed64.Zero, (Fixed64)(-2)),
                new Vector3d((Fixed64)4 + gap, (Fixed64)(-2), (Fixed64)2),
                new Vector3d((Fixed64)(-4) + gap, (Fixed64)2, (Fixed64)2)
            },
            new[] { 0, 1, 2 }, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        scene.InitializeStaticCollider(mesh, Vector3d.Zero);
        var worker = new SweptSphereQueryWorker();
        worker.Prepare(Vector3d.Left * Fixed64.MaxValue, Vector3d.Zero, Fixed64.Zero);
        Assert.False(worker.TrySweep(mesh, out _, out _));
    }
}
