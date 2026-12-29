using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids.Storage;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Checks physical residency and awake eligibility inside shared cells and overlapping grids.</content>
public sealed partial class MixedBroadPhaseTests
{
    [Fact]
    public void MixedMotion_AlternatingSparseAddresses_ShouldReuseGuardsAcrossDimensions()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(8), GridStorageKind.Sparse, sparseBlockSize: 2);
        var config = new GridConfiguration(Vector3d.Zero, new Vector3d(7, 0, 0), layout);
        VoxelIndex left = new(0, 0, 0), right = new(4, 0, 0);
        Assert.True(context.World.TryAddGrid(config, new[] { left, right }, out ushort slot));
        var grid = context.World.ActiveGrids[slot];
        var actor = CreateSphere3D(context, Vector3d.Zero, immovable: false);
        Step(context);

        // Native membership enters first. Mixed membership leaves last.
        // Crossing inside the same scan cell still changes address protection.
        bool onRight = false;
        var allocated = AllocationTestHelper.MeasureSteadyState(() =>
        {
            onRight = !onRight;
            actor.Body.ResetPosition(onRight ? new Vector3d(4, 0, 0) : Vector3d.Zero);
            Step(context);
        }, warmupIterations: 8, stabilizationIterations: 4, measurementIterations: 16);

        Assert.Equal(0, allocated);
        Assert.True(grid.TryRemoveVoxel(right));
        Assert.False(grid.TryRemoveVoxel(left));
        context.Reset();
        Assert.True(grid.TryRemoveVoxel(left));
    }

    [Fact]
    public void SparseGap_MixedCandidatesRequireACommonResidentVoxelEvenWithinOneCell()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(8, 3, 8), GridStorageKind.Sparse, sparseBlockSize: 2);
        var config = new GridConfiguration(Vector3d.Zero, new Vector3d(3, 0, 0), layout);
        VoxelIndex left = new(0, 0, 0), middle = new(1, 0, 0), right = new(2, 0, 0);
        Assert.True(context.World.TryAddGrid(config, new[] { left, right }, out ushort gridIndex));
        var grid = context.World.ActiveGrids[gridIndex];
        var sphere = CreateBodylessSphere3D(context, Vector3d.Right * Fixed64.FromFraction(1, 4));
        sphere.IsTrigger = true;
        var circle = CreateCircle2D(context, Vector2d.Right * Fixed64.FromFraction(9, 8), immovable: false);
        var spatial = new SwiftList<LSCollider>();
        var planar = new SwiftList<LSCollider2D>();

        // Bounds overlap in the missing middle voxel. Both shapes are resident.
        Step(context);
        Assert.Equal(0, context.MixedCollisions.LastBroadPhaseCandidateCount);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        Collect();
        Assert.Empty(spatial);
        Assert.Empty(planar);

        // A committed edit must refresh stationary shapes on the next query.
        Assert.True(grid.TryAddVoxel(middle, out _));
        Collect();
        Assert.Same(sphere, Assert.Single(spatial));
        Assert.Same(circle.Collider, Assert.Single(planar));
        Step(context);
        Assert.Equal(1, context.MixedCollisions.LastBroadPhaseCandidateCount);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        Assert.False(grid.TryRemoveVoxel(middle));
        sphere.Deactivate();
        Assert.False(grid.TryRemoveVoxel(middle));
        circle.Deactivate();
        Assert.True(grid.TryRemoveVoxel(middle));

        void Collect()
        {
            var bounds = circle.Collider.MixedBounds3D;
            context.MixedCollisions.Collect3DCandidatesInMixedBounds(bounds.Min, bounds.Max, PhysicsLayerMask.All, spatial);
            context.MixedCollisions.Collect2DCandidatesInMixedBounds(sphere.BoundsMin, sphere.BoundsMax, PhysicsLayerMask.All, planar);
        }
    }

    [Theory]
    [InlineData(false, 1, 1)]
    [InlineData(false, 3, 1)]
    [InlineData(false, 6, 0)]
    [InlineData(true, 1, 1)]
    [InlineData(true, 3, 1)]
    [InlineData(true, 6, 0)]
    public void MixedTrigger_OnlyAnAwakeMemberInASharedVoxelAdmitsADormantPair(bool planar, int x, int expected)
    {
        using var context = CreateMixedContext();
        var target = CreateBodylessSphere3D(context, Vector3d.Right);
        target.IsTrigger = true;
        var dormant = CreateCircle2D(context, Vector2d.Right, immovable: false);
        dormant.Mass = Fixed64.Zero;
        if (planar)
            CreateCircle2D(context, new Vector2d(x, 0), immovable: false).Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        else
            CreateSphere3D(context, new Vector3d(x, 0, 0), immovable: false).Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;

        Step(context);

        Assert.Equal(expected, context.MixedCollisions.LastBroadPhaseCandidateCount);
        Assert.Equal(expected, context.MixedCollisions.ActivePairCount);
    }

    [Fact]
    public void LiveOverlay_PreservesIndependentBodyWhileHostPublishesAndWithdrawsTerrain()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        // Reserve the lower tie-breaking slot so the same fixture also runs against packaged GridForge.
        Vector3d far = new Vector3d(16, 0, 0);
        context.World.TryAddGrid(new GridConfiguration(far, far), out ushort reserved).Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out ushort lower).Should().BeTrue();
        context.World.TryRemoveGrid(reserved).Should().BeTrue();
        LSSphereCollider body = CreateBodylessSphere3D(context, Vector3d.Zero);
        Step(context);
        AssertIndependentBody();

        Vector3d bridgeCenter = new Vector3d(2, 0, 0);
        RayAt(bridgeCenter).Should().BeNull();
        var overlay = new GridConfiguration(Vector3d.Zero, bridgeCenter, layout: new GridLayout(GridStorageKind.Sparse));
        context.World.TryAddGrid(overlay, new[] { new VoxelIndex(2, 0, 0) }, out ushort bridge).Should().BeTrue();
        context.World.TryGetGridAndVoxel(Vector3d.Zero, out _, out _).Should().BeFalse();
        LSSphereCollider terrain = CreateBodylessSphere3D(context, bridgeCenter);
        Step(context);
        AssertIndependentBody();
        RayAt(bridgeCenter).Should().BeSameAs(terrain);

        terrain.Deactivate();
        context.World.TryRemoveGrid(bridge).Should().BeTrue();
        Step(context);
        RayAt(bridgeCenter).Should().BeNull();
        AssertIndependentBody();

        LSCollider? RayAt(Vector3d center) =>
            context.Query3D.Raycast(center - Vector3d.Up, Vector3d.Up, (Fixed64)2, out var hit, PhysicsLayerMask.All)
                ? hit.Collider : null;

        void AssertIndependentBody()
        {
            RayAt(Vector3d.Zero).Should().BeSameAs(body);
            body.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
            body.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        }
    }

    [Fact]
    public void QueriesAndMembership_ShouldRetainBodiesUnderAnEmptySparseOverlay()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        Vector3d min = new Vector3d(-2, -2, -2);
        Vector3d max = new Vector3d(2, 2, 2);
        var overlay = new GridConfiguration(min, max, layout: new GridLayout(GridStorageKind.Sparse));
        context.World.TryAddGrid(overlay, out _).Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out ushort lower)
            .Should().BeTrue();
        context.World.TryGetGridAndVoxel(Vector3d.Zero, out _, out _).Should().BeFalse();

        LSSphereCollider sphere = CreateBodylessSphere3D(context, Vector3d.Zero);
        LSCollider2D circle = CreateCircle2D(context, Vector2d.Zero, immovable: true).Collider;
        Step(context);

        context.Query2D.Raycast(new Vector2d(-1, 0), new Vector2d(1, 0), out var hit2D)
            .Should().BeTrue();
        hit2D.Collider.Should().BeSameAs(circle);
        context.Query3D.Raycast(new Vector3d(-1, 0, 0), Vector3d.Right, (Fixed64)2,
            out var hit3D, PhysicsLayerMask.All).Should().BeTrue();
        hit3D.Collider.Should().BeSameAs(sphere);
        var candidates2D = new SwiftList<LSCollider2D>();
        var candidates3D = new SwiftList<LSCollider>();
        context.MixedCollisions.Collect2DCandidatesInMixedBounds(min, max, PhysicsLayerMask.All, candidates2D);
        context.MixedCollisions.Collect3DCandidatesInMixedBounds(min, max, PhysicsLayerMask.All, candidates3D);
        candidates2D.Should().ContainSingle().Which.Should().BeSameAs(circle);
        candidates3D.Should().ContainSingle().Which.Should().BeSameAs(sphere);

        circle.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        sphere.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        circle.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        sphere.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
    }
}
