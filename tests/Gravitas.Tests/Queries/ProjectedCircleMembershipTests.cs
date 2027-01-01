using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed class ProjectedCircleMembershipTests
{
    private static readonly PhysicsLayerMask LayerZero = PhysicsLayerMask.FromLayer(0);

    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Fact]
    public void ProjectedCircles_RankEquidistantTargetsByIdAcrossMembershipChanges()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var extent = new Vector3d(2, 2, 2);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(-extent, extent), out _));
        var first = AddSphere(context, new Vector3d(1, 0, 1));
        var second = AddSphere(context, new Vector3d(1, 0, -1));
        AddSphere(context, Vector3d.Zero, layer: 1);
        var center = new Vector3d(0, 20, 0);
        var hits = new SwiftList<Physics3DHit>();
        PhysicsOverlapCircle3DRequest[] requests =
        {
            new(center, Fixed64.Quarter, LayerZero),
            new(center, Fixed64.Two, LayerZero)
        };
        var ranges = new PhysicsQueryHitRange[2];

        CheckOrder();
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out var cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        partition!.RemoveStaticObject(first.Id);
        Assert.True(context.Query3D.OverlapCircle(center, Fixed64.Two, out var remaining, LayerZero));
        Assert.Same(second, remaining.Collider);
        partition.AddStaticObject(first.Id);
        CheckOrder();

        void CheckOrder()
        {
            var queries = context.Query3D;
            Assert.True(queries.OverlapCircle(center, Fixed64.Two, out var nearest, LayerZero));
            Assert.Same(first, nearest.Collider);
            Assert.True(queries.OverlapCircleInDirection(center, Fixed64.Two, Vector3d.Right,
                out var forward, Fixed64.Two, LayerZero));
            Assert.Same(first, forward.Collider);
            Assert.Equal(2, queries.OverlapCircleAllBatch(requests, hits, ranges));
            Assert.False(ranges[0].HasHits);
            Assert.Equal((0, 2), (ranges[1].Start, ranges[1].Count));
            Assert.Same(first, hits[0].Collider);
            Assert.Same(second, hits[1].Collider);
            Assert.Equal(2, queries.LastBatchCandidateCount);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ProjectedCircles_TrackRemovalAndRestorationOfLastMembership(bool detach)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        LSSphereCollider sphere = AddSphere(context, Vector3d.Zero);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, sphere);

        if (detach)
            Assert.True(cell.TryRemovePartition<PhysicsPartition>(cell.WorldIndex));
        else
            partition!.RemoveStaticObject(sphere.Id);
        Assert.False(context.Query3D.Raycast(-Vector3d.Right, Vector3d.Right, Fixed64.Two, out _, LayerZero));
        AssertCircleHits(context, hits, null);

        if (detach)
        {
            // A new registration attaches a service-owned partition to the same live cell.
            AddSphere(context, Vector3d.Zero, layer: 1);
            Assert.True(cell.TryGetPartition(cell.WorldIndex, out partition));
            AssertCircleHits(context, hits, null);
        }
        partition!.AddStaticObject(sphere.Id);
        Assert.True(context.Query3D.Raycast(-Vector3d.Right, Vector3d.Right, Fixed64.Two, out var ray, LayerZero));
        Assert.Same(sphere, ray.Collider);
        AssertCircleHits(context, hits, sphere);
    }

    [Fact]
    public void ProjectedCircles_KeepOneHitUntilLastVerticalMembershipIsGone()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Up,
            new GridLayout(new GridDimensions(8, 1, 8))), out _));
        LSSphereCollider sphere = AddSphere(context, Vector3d.Up * Fixed64.Half);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? lower));
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Up, out ScanCell? upper));
        Assert.True(upper!.TryGetPartition(upper.WorldIndex, out PhysicsPartition? partition));
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, sphere);

        Assert.True(lower!.TryRemovePartition<PhysicsPartition>(lower.WorldIndex));
        AssertCircleHits(context, hits, sphere);
        partition!.RemoveStaticObject(sphere.Id);
        AssertCircleHits(context, hits, null);
    }

    [Fact]
    public void ProjectedCircles_DiscoverFirstDirectMembershipAndTrackOverlappingRoles()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        var other = new LSSphereCollider { Radius = Fixed64.Quarter, Layer = new PhysicsLayer(1) };
        var body = new SolidBody(new TestMatterAgent(context), other);
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        LSSphereCollider sphere = AddSphere(context, Vector3d.Up * (Fixed64)8);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, null);

        // The registered sphere has no geometric membership in this grid. Only direct additions make it visible.
        partition!.AddKinematicObject(sphere.Id);
        partition.AddKinematicObject(sphere.Id);
        AssertCircleHits(context, hits, sphere);
        partition.AddDynamicObject(sphere.Id);
        partition.SetDynamicObjectAwake(sphere.Id, false);
        partition.RemoveKinematicObject(sphere.Id);
        AssertCircleHits(context, hits, sphere);

        // Updating the sphere's pose outside this grid changes its projection while the direct membership survives.
        sphere.Position += Vector3d.Right * (Fixed64)4;
        AssertCircleHits(context, hits, null);
        AssertCircleHits(context, hits, sphere, x: 4);
        partition.RemoveDynamicObject(sphere.Id);
        Assert.Equal(1, partition.DynamicObjectCount);
        AssertCircleHits(context, hits, null, x: 4);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ProjectedCircles_ResolveRetainedRawIdAgainstCurrentRegistration(bool resetRegistry)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        LSSphereCollider original = AddSphere(context, new Vector3d(0, 8, 0));
        int id = original.Id;
        AddSphere(context, Vector3d.Zero, layer: 1);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        var hits = new SwiftList<Physics3DHit>();

        original.IsActive = false;
        partition!.AddKinematicObject(id);
        AssertCircleHits(context, hits, null);
        original.IsActive = true;
        AssertCircleHits(context, hits, original);

        if (resetRegistry)
            context.Physics.Reset();
        else
            original.Deactivate();
        AssertCircleHits(context, hits, null);
        Assert.Equal(1, partition.KinematicObjectCount);

        LSSphereCollider replacement = AddSphere(context, new Vector3d(4, 8, 0));
        Assert.Equal(id, replacement.Id);
        AssertCircleHits(context, hits, null);
        AssertCircleHits(context, hits, replacement, x: 4);
        partition.RemoveKinematicObject(id);
        AssertCircleHits(context, hits, null, x: 4);
    }

    [Fact]
    public void ProjectedCircles_KeepCollidingRawIdsSeparateAcrossRoleChanges()
    {
        using var context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        var target = AddSphere(context, Vector3d.Up * (Fixed64)8);
        AddSphere(context, Vector3d.Zero, layer: 1);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out var cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        var hits = new SwiftList<Physics3DHit>();

        // The raw ID and the target share low hash bits. The raw membership
        // occupies the target's usual slot before its first direct addition.
        int rawId = target.Id + (1 << 24);
        partition!.AddStaticObject(rawId);
        partition.AddKinematicObject(target.Id);
        AssertCircleHits(context, hits, target);
        partition.RemoveStaticObject(rawId);
        partition.AddStaticObject(target.Id);
        partition.RemoveKinematicObject(target.Id);
        AssertCircleHits(context, hits, target);
        partition.RemoveStaticObject(target.Id);
        AssertCircleHits(context, hits, null);
    }

    [Fact]
    public void ProjectedCircles_UseCurrentPoseWhenLastMembershipReturnsBeforeNextQuery()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        AddSphere(context, Vector3d.Zero, layer: 1);
        LSSphereCollider sphere = AddSphere(context, new Vector3d(0, 8, 0));
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        partition!.AddStaticObject(sphere.Id);
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, sphere);

        partition.RemoveStaticObject(sphere.Id);
        sphere.Position = new Vector3d(4, 8, 0);
        partition.AddStaticObject(sphere.Id);

        AssertCircleHits(context, hits, null);
        AssertCircleHits(context, hits, sphere, x: 4);
    }

    [Fact]
    public void ProjectedCircles_ResettingAnEmptySeparatePhysicsServicePreservesContextHits()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        LSSphereCollider sphere = AddSphere(context, Vector3d.Zero);
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, sphere);

        var separate = new GravitasPhysicsService(context);
        separate.Reset();

        AssertCircleHits(context, hits, sphere);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void ProjectedCircles_ReconcileDirectMembershipWhenPopulatingInactiveAndActiveState(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        AddSphere(context, Vector3d.Zero, layer: 1);
        LSSphereCollider target = AddSphere(context, new Vector3d(0, 8, 0));
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        partition!.AddKinematicObject(target.Id);
        var hits = new SwiftList<Physics3DHit>();
        AssertCircleHits(context, hits, target);

        object active = GravitasSerializationHarness.Serialize(target, transport);
        var inactiveSource = new LSSphereCollider { IsActive = false, Radius = Fixed64.Quarter };
        object inactive = GravitasSerializationHarness.Serialize(inactiveSource, transport);
        GravitasSerializationHarness.Populate(target, inactive, transport);
        Assert.False(target.IsActive);
        Assert.Equal(1, partition.KinematicObjectCount);
        AssertCircleHits(context, hits, null);
        GravitasSerializationHarness.Populate(target, active, transport);
        Assert.True(target.IsActive);
        AssertCircleHits(context, hits, target);
    }

    private static LSSphereCollider AddSphere(GravitasWorldContext context, Vector3d position, int layer = 0)
    {
        var sphere = new LSSphereCollider { Radius = Fixed64.Quarter, Layer = new PhysicsLayer(layer) };
        sphere.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One)));
        return sphere;
    }

    private static void AssertCircleHits(GravitasWorldContext context, SwiftList<Physics3DHit> hits,
        LSCollider? expected, int x = 0)
    {
        var center = new Vector3d(x, 20, 0);
        bool closest = context.Query3D.OverlapCircle(center, Fixed64.One, out var nearest, LayerZero);
        bool directional = context.Query3D.OverlapCircleInDirection(center, Fixed64.One, Vector3d.Right,
            out var forward, Fixed64.One, LayerZero);
        int count = context.Query3D.OverlapCircleAll(center, Fixed64.One, LayerZero, hits);

        bool found = expected != null;
        Assert.Equal((found, found, found ? 1 : 0), (closest, directional, count));
        Assert.Equal(count, hits.Count);
        if (expected != null)
        {
            Assert.Same(expected, nearest.Collider);
            Assert.Same(expected, forward.Collider);
            Assert.Same(expected, hits[0].Collider);
        }
    }
}
