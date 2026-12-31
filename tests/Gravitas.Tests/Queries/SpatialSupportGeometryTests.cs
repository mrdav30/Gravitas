using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class SpatialSupportGeometryTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompetingTrianglesApplySlopePolicyBeforeDistance(bool floorFirst)
    {
        // Slope 4/3 has an upward normal component of 3/5. The flat
        // triangle on this same owner is farther down the probe.
        var target = TwoFaces(floorFirst, mirrored: false);
        using var context = CreateContext(target, out var source);
        var walkable = Fixed64.FromFraction(3, 4);
        Physics3DSupportQuery Probe(Fixed64 min, Fixed64 preferred) =>
            new(source, new Vector3d(0, 3, 0), Fixed64.Half, Vector3d.Up, (Fixed64)3,
                min, preferred, PhysicsLayerMask.All);

        var slope = Find(context, Probe(Fixed64.Half, Fixed64.Half));
        Assert.True(slope.Normal.Y > Fixed64.Half && slope.Normal.Y < walkable);
        Assert.True(slope.Distance < Fixed64.One);
        Physics3DHit ByAngle(Fixed64 limit) => Find(context, Physics3DSupportQuery.PreferAngle(
            source, new Vector3d(0, 3, 0), Fixed64.Half, Vector3d.Up, (Fixed64)3,
            Fixed64.Half, limit, PhysicsLayerMask.All));

        Fixed64 angle = Vector3d.Angle(Vector3d.Up, slope.Normal);
        Assert.Equal(slope, ByAngle(angle));
        Assert.Equal(Vector3d.Up, ByAngle(angle - Fixed64.MinIncrement).Normal);
        foreach (var min in new[] { Fixed64.Half, walkable })
        {
            var floor = Find(context, Probe(min, walkable));
            Assert.Same(target, floor.Collider);
            Assert.Equal(Vector3d.Up, floor.Normal);
            Assert.Equal(Vector3d.Zero, floor.Point);
            Assert.Equal(Fixed64.FromFraction(5, 2), floor.Distance);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SymmetricSlopeTieFollowsAuthoredTriangleOrder(bool reverse)
    {
        using var context = CreateContext(TwoFaces(reverse, mirrored: true), out var source);
        var hit = Find(context, new Physics3DSupportQuery(source, new Vector3d(0, 3, 0),
            Fixed64.Half, Vector3d.Up, Fixed64.One, Fixed64.Half, PhysicsLayerMask.All));
        Assert.True(reverse ? hit.Normal.X > Fixed64.Zero : hit.Normal.X < Fixed64.Zero);
        Assert.True(reverse ? hit.Point.X < Fixed64.Zero : hit.Point.X > Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CoplanarWallRejectsCoveredSeamsAndKeepsItsRealPerimeter(bool fan)
    {
        var corners = new[] { new Vector3d(0, -2, -2), new Vector3d(0, -2, 2),
            new Vector3d(0, 2, 2), new Vector3d(0, 2, -2) };
        var wall = new LSMeshCollider(
            fan ? new[] { corners[0], corners[1], corners[2], corners[3], Vector3d.Zero } : corners,
            fan ? new[] { 0, 1, 4, 1, 2, 4, 2, 3, 4, 3, 0, 4 } : new[] { 0, 1, 2, 0, 2, 3 },
            MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        using var context = CreateContext(wall, out var source);
        var offset = Fixed64.FromFraction(1, 4);
        Physics3DSupportQuery Probe(Fixed64 y, Fixed64 z) =>
            new(source, new Vector3d(offset, y, z), Fixed64.Half, Vector3d.Up,
                Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);

        // Sliding down the interior crosses a diagonal or the fan center.
        // Neither feature supplies an upward normal.
        var interior = Probe(Fixed64.One, Fixed64.Zero);
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(interior, out _));
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, context.Query3D.QuerySupport(
            interior, new PhysicsQueryBudget(8192, 8192, ulong.MaxValue), new PhysicsQueryScratch(512, 16, 4),
            out var bounded, out _));
        Assert.Null(bounded);

        var rim = Find(context, Probe((Fixed64)3, Fixed64.Zero));
        Assert.Equal(new Vector3d(0, 2, 0), rim.Point);
        // One triangle ends at the corner, while its neighbor still has
        // a nearer edge. The covered vertex cannot replace that edge.
        var nearCorner = Find(context, Probe((Fixed64)3, Fixed64.Two - offset));
        Assert.Equal(new Vector3d(Fixed64.Zero, Fixed64.Two, Fixed64.Two - offset), nearCorner.Point);
        var corner = Find(context, Probe((Fixed64)3, Fixed64.Two + offset));
        Assert.Equal(new Vector3d(0, 2, 2), corner.Point);
    }

    [Theory]
    [InlineData(ColliderType.Sphere)]
    [InlineData(ColliderType.Capsule)]
    [InlineData(ColliderType.Cylinder)]
    [InlineData(ColliderType.Cone)]
    [InlineData(ColliderType.Mesh)]
    public void ProbeReachesTheClosedEndpointEvenAtOneRawUnit(ColliderType type)
    {
        LSCollider target = type switch
        {
            ColliderType.Sphere => new LSSphereCollider { Radius = Fixed64.Half },
            ColliderType.Capsule => new LSCapsuleCollider { Radius = Fixed64.Half },
            ColliderType.Cylinder => new LSCylinderCollider { Radius = Fixed64.Half, Size = Vector3d.One },
            ColliderType.Cone => new LSConeCollider { Radius = Fixed64.Half, Size = Vector3d.One },
            ColliderType.Mesh => MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave),
            _ => throw new System.ArgumentOutOfRangeException(nameof(type))
        };
        using var context = CreateContext(target, out var source);
        var up = type switch
        {
            ColliderType.Cone => Vector3d.Down,
            ColliderType.Mesh => Vector3d.Up,
            _ => Vector3d.Right
        };
        var point = type == ColliderType.Mesh ? Vector3d.Zero : up * Fixed64.Half;
        Physics3DSupportQuery Probe(Fixed64 gap, Fixed64 distance) =>
            new(source, point + up * (Fixed64.Half + gap), Fixed64.Half, up,
                distance, Fixed64.One, PhysicsLayerMask.All);

        foreach (var gap in new[] { Fixed64.Zero, Fixed64.MinIncrement, Fixed64.Epsilon, Fixed64.One })
        {
            var hit = Find(context, Probe(gap, gap == Fixed64.Zero ? Fixed64.MinIncrement : gap));
            Assert.Same(target, hit.Collider);
            Assert.Equal(gap, hit.Distance);
            Assert.Equal(point, hit.Point);
            Assert.Equal(up, hit.Normal);
        }
        // A short positive sweep still has distinct initial, interior and
        // terminal contacts, on both sides of the general sweep cutoff.
        var travel = Fixed64.Epsilon + Fixed64.MinIncrement;
        Assert.Equal(Fixed64.Zero, Find(context, Probe(Fixed64.Zero, travel)).Distance);
        Assert.Equal(Fixed64.Epsilon, Find(context, Probe(Fixed64.Epsilon, travel)).Distance);
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(
            Probe(travel + Fixed64.MinIncrement, travel), out _));
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(
            Probe(Fixed64.Epsilon, Fixed64.Epsilon - Fixed64.MinIncrement), out _));
    }

    [Theory]
    [InlineData(false, -2, 3, 9)]
    [InlineData(true, -2, 3, 9)]
    [InlineData(false, 1, 0, 4)]
    [InlineData(true, 1, 0, 4)]
    public void DiagonalCylinderEntryUsesTheChordBeforeRoundingItsWitness(
        bool rotated, long dx, long dz, long expected)
    {
        using var context = CreateContext(new LSCylinderCollider { Radius = Fixed64.Half, Size = Vector3d.One },
            out var source, rotated);
        var center = new Vector3d(Fixed64.FromFraction(3, 8) + Fixed64.FromRaw(dx),
            Fixed64.Zero, Fixed64.Half + Fixed64.FromRaw(dz));
        // The first chord enters at about 8 2/3 raw, despite rounded samples
        // 10 and 12 lying outside. The second enters at about 4 1/3 raw.
        var hit = Find(context, new Physics3DSupportQuery(source, center, Fixed64.FromFraction(1, 8),
            new Vector3d(15, 0, -8), Fixed64.FromRaw(13), Fixed64.FromFraction(1, 8), PhysicsLayerMask.All));
        Assert.Equal(Fixed64.FromRaw(expected), hit.Distance);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void OffAxisCapContactStartsAtZeroDespiteRoundedRadialWitness(bool cone)
    {
        LSCollider target = cone
            ? new LSConeCollider { Radius = Fixed64.Half, Size = Vector3d.One }
            : new LSCylinderCollider { Radius = Fixed64.Half, Size = Vector3d.One };
        using var context = CreateContext(target, out var source);
        var up = cone ? Vector3d.Down : Vector3d.Up;
        var quarter = Fixed64.FromFraction(1, 4);
        var center = up + new Vector3d(quarter, Fixed64.Zero, quarter);
        var hit = Find(context, new Physics3DSupportQuery(source, center,
            Fixed64.Half, up, Fixed64.One, Fixed64.One, PhysicsLayerMask.All));
        Assert.Equal(Fixed64.Zero, hit.Distance);
        Assert.Equal(up, hit.Normal);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CylinderRetainsOutwardNormalInsideAndRejectsSeparatingCorner(bool rotated)
    {
        var cylinder = new LSCylinderCollider { Radius = Fixed64.Half, Size = Vector3d.One };
        using var context = CreateContext(cylinder, out var source, rotated);
        var inside = Find(context, new Physics3DSupportQuery(source,
            Vector3d.Right * Fixed64.FromFraction(1, 4), Fixed64.Half, Vector3d.Right,
            Fixed64.One, Fixed64.One, PhysicsLayerMask.All));
        Assert.Equal(Fixed64.Zero, inside.Distance);
        Assert.Equal(Vector3d.Right, inside.Normal);
        Assert.Equal(Vector3d.Right * Fixed64.Half, inside.Point);

        var offset = Fixed64.FromFraction(3, 4);
        var away = new Physics3DSupportQuery(source, new Vector3d(offset, Fixed64.Zero, offset),
            Fixed64.Half, -Vector3d.Right, Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(away, out _));
    }

    [Fact]
    public void TiltedCylinderKeepsItsRigidFrameAtTheSide()
    {
        var cylinder = new LSCylinderCollider { Radius = Fixed64.Half, Size = Vector3d.One };
        using var context = CreateContext(cylinder, out var source,
            orientation: FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.PiOver4));
        var query = new Physics3DSupportQuery(source, Vector3d.Right * Fixed64.Two, Fixed64.Half,
            Vector3d.Right, Fixed64.One, Fixed64.One, PhysicsLayerMask.All);
        Assert.Equal(Fixed64.One, Find(context, query).Distance);
        var offset = Fixed64.FromFraction(3, 4);
        var away = new Physics3DSupportQuery(source, new Vector3d(offset, -offset, offset),
            Fixed64.Half, -Vector3d.Right, Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(away, out _));
    }

    [Fact]
    public void OneRawDiagonalTravelUsesRequestedDistanceAtRoundedEndpoint()
    {
        var floor = MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave);
        using var context = CreateContext(floor, out var source);
        var gap = Fixed64.MinIncrement;
        var center = Vector3d.Up * (Fixed64.Half + gap);
        var hit = Find(context, new Physics3DSupportQuery(source, center, Fixed64.Half,
            Vector3d.One, gap, Fixed64.Half, PhysicsLayerMask.All));
        Assert.Equal(gap, hit.Distance);
        Assert.Equal(new Vector3d(-gap, Fixed64.Zero, -gap), hit.Point);
        Assert.Equal(Vector3d.Up, hit.Normal);
    }

    private static LSMeshCollider TwoFaces(bool reverse, bool mirrored)
    {
        var x = Fixed64.FromFraction(3, 4);
        var low = Fixed64.Half;
        var high = Fixed64.FromFraction(5, 2);
        return new LSMeshCollider(
            new[]
            {
                new Vector3d(-x, low, -Fixed64.One), new Vector3d(-x, low, Fixed64.One), new Vector3d(x, high, Fixed64.Zero),
                mirrored ? new Vector3d(x, low, Fixed64.One) : new Vector3d(-1, 0, -1),
                mirrored ? new Vector3d(x, low, -Fixed64.One) : new Vector3d(-1, 0, 1),
                mirrored ? new Vector3d(-x, high, Fixed64.Zero) : new Vector3d(1, 0, 0)
            },
            reverse ? new[] { 3, 4, 5, 0, 1, 2 } : new[] { 0, 1, 2, 3, 4, 5 },
            MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
    }

    private static GravitasWorldContext CreateContext(LSCollider target, out LSCollider source,
        bool rotated = false, FixedQuaternion? orientation = null)
    {
        var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        Assert.True(context.World.TryAddGrid(
            new GridConfiguration(new Vector3d(-4, -4, -4), new Vector3d(4, 4, 4)), out _));
        source = new LSSphereCollider { Radius = Fixed64.Half };
        var body = new SolidBody(new TestMatterAgent(context), source) { Mass = Fixed64.One };
        body.Initialize(new Vector3d(3, 3, 3), FixedQuaternion.Identity);
        // A half-turn flips the local axis but preserves the cylinder surface.
        var rotation = rotated
            ? new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero)
            : orientation ?? FixedQuaternion.Identity;
        target.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(Vector3d.Zero, rotation, Vector3d.One)));
        return context;
    }

    private static Physics3DHit Find(GravitasWorldContext context, Physics3DSupportQuery request)
    {
        Assert.Equal(Physics3DSupportQueryStatus.Found, context.Query3D.QuerySupport(request, out var result));
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, context.Query3D.QuerySupport(
            request, new PhysicsQueryBudget(8192, 8192, ulong.MaxValue), new PhysicsQueryScratch(512, 16, 8),
            out var bounded, out _));
        Assert.Equal(result, bounded!.Value);
        return result.Hit;
    }
}
