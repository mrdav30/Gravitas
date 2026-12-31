using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids.Storage;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <summary>Checks planar candidate admission across changes in coverage, pose and contact state.</summary>
public sealed class Physics2DPartitionCandidateTransitionTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(8)]
    public void InterleavedVoxels_FinishCurrentAddressInRoleOrderBeforeRecollecting(int edge)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var layout = new GridLayout(new GridDimensions(edge));
        var metrics = GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128), layout, topologyMetrics: metrics), out _));

        // In a shared cell, dynamic ID order visits left, right, then left
        // again. The lower-ID wall must still follow the dynamic partner.
        var left = new Vector2d(100, 100);
        var right = new Vector2d(116, 100);
        var first = CreateCircle(context, left, PhysicsMobilityType.Dynamic);
        var wall = CreateCircle(context, left, PhysicsMobilityType.Static);
        var next = CreateCircle(context, right, PhysicsMobilityType.Dynamic);
        var end = CreateCircle(context, right, PhysicsMobilityType.Static);
        var last = CreateCircle(context, left, PhysicsMobilityType.Dynamic);
        var added = CreateCircle(context, right, PhysicsMobilityType.Static);
        added.Collider.IsActive = false;

        var order = new System.Collections.Generic.List<string>();
        first.Collider.OnContactEnter += other =>
        {
            order.Add(other == last ? "dynamic" : "first wall");
            if (other == last) added.Collider.IsActive = true;
        };
        last.Collider.OnContactEnter += other =>
        {
            if (other == wall) order.Add("last wall");
        };
        next.Collider.OnContactEnter += other => order.Add(other == end ? "existing" : "added");

        Step(context);

        Assert.Equal(new[] { "dynamic", "first wall", "last wall", "existing", "added" }, order);
        Assert.Equal(5, context.Physics2D.LastBroadPhaseCandidateCount);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(8)]
    public void SparseDiagonal_AdmitsExactlyOneContactWhenTheMinimumCornerIsMissing(int edge)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(edge), GridStorageKind.Sparse);
        var grid = new GridConfiguration(Vector3d.Zero, new Vector3d(2, 0, 2), layout);
        // Each axis has minimum zero, but (0, 0, 0) is absent. Both
        // circles share two real voxels on opposite sides of the hole.
        var residents = new[] { new VoxelIndex(0, 0, 1), new VoxelIndex(1, 0, 0) };
        Assert.True(context.World.TryAddGrid(grid, residents, out _));
        var center = new Vector2d(Fixed64.Half, Fixed64.Half);
        var mover = CreateCircle(context, center, PhysicsMobilityType.Dynamic);
        var target = CreateCircle(context, center, PhysicsMobilityType.Static);
        int enters = 0;
        mover.Collider.OnContactEnter += other =>
        {
            Assert.Same(target, other);
            enters++;
        };

        Step(context);

        Assert.Equal(1, context.Physics2D.LastBroadPhaseCandidateCount);
        Assert.Equal(1, enters);
    }

    [Fact]
    public void OverlayWithMatchingLocalIndices_RequiresARealSharedVoxelBeforeContact()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(8));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            Vector3d.Zero, new Vector3d(7, 0, 7), layout), out ushort lower));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(3, 0, 0), new Vector3d(10, 0, 7), layout), out _));
        var mover = CreateCircle(context, new Vector2d(1, 1), PhysicsMobilityType.Dynamic);
        var wall = CreateCircle(context, new Vector2d(4, 1), PhysicsMobilityType.Static);
        int enters = 0;
        mover.Collider.OnContactEnter += _ => enters++;

        // In the lower cell the wall is three voxels away. Its overlay
        // address has the mover's local indices but a different grid.
        var source = mover.Collider.Coverage;
        var target = wall.Collider.Coverage;
        Assert.True(source.MayShareVoxel(target));
        Assert.False(source.TryFirstPlanar(target, lower, out _));
        Step(context);
        Assert.Equal(0, context.Physics2D.LastBroadPhaseCandidateCount);
        Assert.Equal(0, enters);

        mover.ResetPosition(new Vector2d((Fixed64)4 - Fixed64.Half, Fixed64.One));
        Step(context);
        Assert.Equal(1, context.Physics2D.LastBroadPhaseCandidateCount);
        Assert.Equal(1, enters);
    }

    [Fact]
    public void CandidateWhoseCoverageChangedBeforeDispatchIsRejectedInEitherOrder()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var a = CreateCircle(context, Vector2d.Zero, PhysicsMobilityType.Dynamic).Collider;
        var b = CreateCircle(context, Vector2d.Zero, PhysicsMobilityType.Static).Collider;
        Assert.True(a.Coverage.TryFirstPlanar(b.Coverage, 0, out var address));
        b.Coverage.Clear();
        context.Physics2D.ProcessPartitionCandidate(a.Id, b.Id, address);
        context.Physics2D.ProcessPartitionCandidate(b.Id, a.Id, address);
        Assert.Equal(0, context.Physics2D.LastBroadPhaseCandidateCount);
    }

    [Fact]
    public void PartitionCandidate_RejectedThenTouchingInSamePass_ShouldAcceptOnlyOnce()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16)), out _)
            .Should().BeTrue();
        SolidBody2D moving = CreateCircle(context, new Vector2d(113, 116), PhysicsMobilityType.Dynamic);
        SolidBody2D target = CreateCircle(context, new Vector2d(119, 116), PhysicsMobilityType.Static);
        Assert.True(moving.Collider.Coverage.TryFirstPlanar(target.Collider.Coverage, moving.Collider.PartitionCoordinates![0].GridIndex, out var coordinate));
        int enters = 0;
        moving.Collider.OnContactEnter += _ => enters++;

        // A rejected link must not reserve its key: later collider changes in
        // this same distribution pass can make the original pair eligible.
        context.Physics2D.ProcessPartitionCandidate(moving.Collider.Id, target.Collider.Id, coordinate);
        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(0);
        moving.ResetPosition(new Vector2d(118, 116), Fixed64.Zero);
        context.Physics2D.ProcessPartitionCandidate(moving.Collider.Id, target.Collider.Id, coordinate);
        context.Physics2D.ProcessPartitionCandidate(moving.Collider.Id, target.Collider.Id, coordinate);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(1);
        enters.Should().Be(1);
    }

    [Fact]
    public void ContactCallback_ShouldAdmitNewPartnerInLaterIsolatedVoxelOnSameStep()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16)), out _)
            .Should().BeTrue();
        var left = CreateCircle(context, new Vector2d(100, 100), PhysicsMobilityType.Dynamic);
        var right = CreateCircle(context, new Vector2d(116, 100), PhysicsMobilityType.Dynamic);
        var target = CreateCircle(context, new Vector2d(116, 100), PhysicsMobilityType.Static);
        target.Collider.IsActive = false;
        Step(context);
        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(0);

        CreateCircle(context, new Vector2d(100, 100), PhysicsMobilityType.Static);
        // Keep an existing nomination beyond the newly enabled pair.
        // The callback must rebuild the remaining order before visiting it.
        var last = CreateCircle(context, new Vector2d(116, 116), PhysicsMobilityType.Dynamic);
        CreateCircle(context, new Vector2d(116, 116), PhysicsMobilityType.Static);
        left.Collider.OnContactEnter += _ => target.Collider.IsActive = true;
        int enters = 0;
        last.Collider.OnContactEnter += _ => Assert.Equal(1, enters);
        right.Collider.OnContactEnter += other =>
        {
            other.Should().BeSameAs(target);
            enters++;
        };

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(3);
        enters.Should().Be(1);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(8)]
    public void CallbackPublishingNewCoverageInsideOneRegion_AdmitsTheLaterContact(int edge)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var layout = new GridLayout(new GridDimensions(edge));
        var metrics = GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128), layout, topologyMetrics: metrics), out _));
        var left = CreateCircle(context, new Vector2d(100, 100), PhysicsMobilityType.Dynamic);
        CreateCircle(context, new Vector2d(100, 100), PhysicsMobilityType.Static);
        var mover = CreateCircle(context, new Vector2d(100, 116), PhysicsMobilityType.Dynamic);
        var destination = new Vector2d(116, 116);
        var target = CreateCircle(context, destination, PhysicsMobilityType.Static);
        left.Collider.OnContactEnter += _ =>
        {
            mover.ResetPosition(destination);
            // The query publishes the move before the next physical address.
            Assert.True(context.Query2D.OverlapCircle(destination, Fixed64.One, out var hit));
        };
        int enters = 0;
        mover.Collider.OnContactEnter += other =>
        {
            Assert.Same(target, other);
            enters++;
        };

        Step(context);

        Assert.Equal(1, enters);
        Assert.Equal(2, context.Physics2D.LastBroadPhaseCandidateCount);
    }

    [Theory]
    [InlineData(1, 100, 100)]
    [InlineData(8, 100, 100)]
    [InlineData(1, 107, 116)]
    [InlineData(8, 107, 116)]
    public void EarlierCallback_CanMoveSeparatedPartnersIntoContactBeforeTheirTurn(int edge, int x, int z)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var layout = new GridLayout(new GridDimensions(edge));
        var metrics = GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128), layout, topologyMetrics: metrics), out _));
        // The first callback can occur in an earlier voxel or at a lower
        // source ID in the same voxel. Both must see the later contact.
        var left = CreateCircle(context, new Vector2d(x, z), PhysicsMobilityType.Dynamic);
        CreateCircle(context, new Vector2d(x, z), PhysicsMobilityType.Static);
        var right = CreateCircle(context, new Vector2d(113, 116), PhysicsMobilityType.Dynamic);
        var target = CreateCircle(context, new Vector2d(119, 116), PhysicsMobilityType.Static);
        left.Collider.OnContactEnter += _ => right.ResetPosition(new Vector2d(118, 116));
        int enters = 0;
        right.Collider.OnContactEnter += other =>
        {
            Assert.Same(target, other);
            enters++;
        };

        Step(context);

        Assert.Equal(2, context.Physics2D.LastBroadPhaseCandidateCount);
        Assert.Equal(1, enters);
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(8, true)]
    [InlineData(1, false)]
    [InlineData(8, false)]
    public void SoleListenerAddedAfterWarmup_CanMoveAnUnrelatedPairIntoContact(int edge, bool useTrigger)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var layout = new GridLayout(new GridDimensions(edge));
        var metrics = GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128), layout, topologyMetrics: metrics), out _));
        var first = CreateCircle(context, new Vector2d(100, 100), PhysicsMobilityType.Dynamic);
        LSCollider2D listener;
        if (useTrigger)
        {
            listener = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = true };
            var pose = new FixedTransform(new Vector3d(100, 0, 100), FixedQuaternion.Identity, Vector3d.One);
            listener.InitializeWithNoBody(new TestMatterAgent(context, pose));
        }
        else
        {
            listener = CreateCircle(context, new Vector2d(101, 100), PhysicsMobilityType.Kinematic).Collider;
        }

        var mover = CreateCircle(context, new Vector2d(113, 116), PhysicsMobilityType.Dynamic);
        var wall = CreateCircle(context, new Vector2d(119, 116), PhysicsMobilityType.Static);
        Step(context);
        Assert.Equal(1, context.Physics2D.LastBroadPhaseCandidateCount);

        // Only the earlier static or kinematic member has a listener.
        // The later pair shares a voxel both before and after the move.
        int visits = 0;
        var destination = new Vector2d((Fixed64)118 + Fixed64.Half, (Fixed64)116);
        void Move(LSCollider2D other)
        {
            Assert.Same(first.Collider, other);
            visits++;
            mover.ResetPosition(destination);
        }
        if (useTrigger)
            listener.OnTriggerStay += Move;
        else
            listener.OnContact += body => Move(body.Collider);

        Step(context);

        Assert.Equal(1, visits);
        Assert.Equal(2, context.Physics2D.LastBroadPhaseCandidateCount);
        Assert.True(mover.Collider.TryGetCollisionPair(wall.Collider.Id, out var pair));
        Assert.True(pair!.IsColliding);
        Assert.True(mover.Position.X < destination.X);
    }

    [Fact]
    public void SharedVoxelPair_MovingFromSeparatedBoundsThroughContactAndBack_ShouldPreserveCandidatesAndEvents()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(96, 0, 96), new Vector3d(128, 0, 128),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16, Fixed64.One, (Fixed64)16)), out _)
            .Should().BeTrue();
        SolidBody2D moving = CreateCircle(context, new Vector2d(113, 116), PhysicsMobilityType.Dynamic);
        SolidBody2D target = CreateCircle(context, new Vector2d(119, 116), PhysicsMobilityType.Static);
        moving.Collider.PartitionCoordinates!.Count.Should().Be(1);
        target.Collider.PartitionCoordinates!.Count.Should().Be(1);
        moving.Collider.PartitionCoordinates[0].Should().Be(target.Collider.PartitionCoordinates[0]);
        int enters = 0;
        int exits = 0;
        moving.Collider.OnContactEnter += other =>
        {
            other.Should().BeSameAs(target);
            enters++;
        };
        moving.Collider.OnContactExit += other =>
        {
            other.Should().BeSameAs(target);
            exits++;
        };

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(0);
        enters.Should().Be(0);
        exits.Should().Be(0);

        moving.ResetPosition(new Vector2d(118, 116), Fixed64.Zero);
        CollisionDetection2D.BoundsOverlap(moving.Collider, target.Collider).Should().BeTrue();
        CollisionDetection2D.TryCollide(moving.Collider, target.Collider, out Contact2D touching).Should().BeTrue();
        touching.Depth.Should().Be(Fixed64.Zero);

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(1);
        enters.Should().Be(1);
        exits.Should().Be(0);

        moving.ResetPosition(new Vector2d((Fixed64)118 + Fixed64.Half, (Fixed64)116), Fixed64.Zero);

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(1);
        enters.Should().Be(1);
        exits.Should().Be(0);

        moving.ResetPosition(new Vector2d(113, 116), Fixed64.Zero);

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(0);
        enters.Should().Be(1);
        exits.Should().Be(1);
        moving.Collider.PartitionCoordinates![0].Should().Be(target.Collider.PartitionCoordinates![0]);

        moving.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(target.Collider.Layer);
        moving.ResetPosition(new Vector2d(118, 116), Fixed64.Zero);

        Step(context);

        context.Physics2D.LastBroadPhaseCandidateCount.Should().Be(0);
        enters.Should().Be(1);
        exits.Should().Be(1);
    }

    private static SolidBody2D CreateCircle(GravitasWorldContext context, Vector2d position, PhysicsMobilityType motionType)
    {
        var transform = new FixedTransform(new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity, Vector3d.One);
        var body = new SolidBody2D(new TestMatterAgent(context, transform), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One,
            SleepEnabled = false
        };
        body.Initialize(position, motionType: motionType);
        body.UseManualGrounding();
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
