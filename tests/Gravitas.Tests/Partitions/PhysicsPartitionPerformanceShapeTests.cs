using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

public sealed class PhysicsPartitionPerformanceShapeTests
{
    [Fact]
    public void LateSimulate_ShouldRepartitionTeleportedDynamicBodiesBeforeCollisionDistribution()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(8, 0, 0));
        first.Collider.PartitionChanged = false;
        second.Collider.PartitionChanged = false;

        Vector3d teleportedPosition = new(Fixed64.Half, Fixed64.Zero, Fixed64.Zero);
        second.Body.SetPosition(teleportedPosition);

        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        second.Body.Position3d.X.Should().BeGreaterThan(teleportedPosition.X);
        second.Collider.Bounds.Center.Should().Be(second.Body.Position3d);
        second.Collider.IsPartitioned.Should().BeTrue();
        first.Collider.TryGetCollisionPair(second.Collider.Id, out CollisionPair? pair).Should().BeTrue();
        pair!.Manifold.HasContact.Should().BeTrue();
    }

    [Fact]
    public void DynamicObjectRemoval_ShouldKeepPartitionActivationStableAcrossChurn()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        PhysicsPartition partition = context.Collisions.RentPartition();

        partition.AddDynamicObject(1);
        partition.AddDynamicObject(2);
        partition.AddDynamicObject(3);
        int activationId = partition.ActivationId;

        partition.RemoveDynamicObject(2);
        partition.AddDynamicObject(4);
        partition.RemoveDynamicObject(3);
        partition.RemoveDynamicObject(4);
        partition.RemoveDynamicObject(1);

        activationId.Should().BeGreaterThanOrEqualTo(0);
        partition.ActivationId.Should().Be(-1);
        context.Collisions.ActivePartitionCount.Should().Be(0);
        partition.ContainedDynamicObjects!.Count.Should().Be(0);
    }

    [Fact]
    public void DynamicObjectRemoval_ShouldKeepAwakeAndSleepingNeighborsAcrossBothEndsAndInterior()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        PhysicsPartition partition = context.Collisions.RentPartition();
        partition.RemoveDynamicObject(0);
        Assert.False(partition.IsAllocated);
        Assert.Null(partition.ContainedDynamicObjects);

        foreach (int id in new[] { 512, 0, 128, int.MaxValue, 384, 256 })
            partition.AddDynamicObject(id);

        partition.SetDynamicObjectAwake(128, false);
        partition.SetDynamicObjectAwake(512, false);
        partition.RemoveDynamicObject(0);
        partition.RemoveDynamicObject(int.MaxValue);
        partition.RemoveDynamicObject(256);
        partition.RemoveDynamicObject(512);
        partition.RemoveDynamicObject(256);

        var ids = new SwiftList<int>();
        partition.CopyAllColliderIds(ids);
        Assert.Equal(new[] { 128, 384 }, ids);
        Assert.Equal(1, partition.AwakeDynamicObjectCount);
        Assert.False(partition.ContainsAwakeDynamicObject(128));
        Assert.True(partition.ContainsAwakeDynamicObject(384));
        partition.RemoveDynamicObject(384);
        Assert.True(partition.IsAllocated);
        Assert.Equal(0, partition.AwakeDynamicObjectCount);
        partition.RemoveDynamicObject(128);
        Assert.False(partition.IsAllocated);
        context.Collisions.ReleasePartition(partition);
    }

    [Fact]
    public void DynamicObjectRemoval_ShouldIgnoreMissingIdsAndDeactivateOnlyAfterLastDynamic()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        PhysicsPartition partition = context.Collisions.RentPartition();
        partition.AddDynamicObject(1);
        partition.AddDynamicObject(2);
        int activationId = partition.ActivationId;

        partition.RemoveDynamicObject(99);
        partition.RemoveDynamicObject(1);

        partition.ActivationId.Should().Be(activationId);
        context.Collisions.ActivePartitionCount.Should().Be(1);
        partition.ContainedDynamicObjects!.Should().Contain(2);
        partition.AwakeDynamicObjectCount.Should().Be(1);

        partition.RemoveDynamicObject(2);
        partition.RemoveDynamicObject(2);

        partition.ActivationId.Should().Be(-1);
        context.Collisions.ActivePartitionCount.Should().Be(0);
        partition.ContainedDynamicObjects.Count.Should().Be(0);
        partition.AwakeDynamicObjectCount.Should().Be(0);
    }

    [Fact]
    public void Distribute_WithEmptyOrSleepingDynamicMembership_ShouldReturnWithoutOwnerAccess()
    {
        PhysicsPartition? covered = null;
        var dynamicIds = new SwiftList<int>();
        var staticIds = new SwiftList<int>();
        var partition = new PhysicsPartition();

        partition.TryDistribute(ref covered, null, dynamicIds, staticIds).Should().BeFalse();
        dynamicIds.Count.Should().Be(0);
        staticIds.Count.Should().Be(0);

        partition.ContainedDynamicObjects = new SwiftSortedList<int>();
        partition.TryDistribute(ref covered, null, dynamicIds, staticIds).Should().BeFalse();
        dynamicIds.Count.Should().Be(0);
        staticIds.Count.Should().Be(0);

        partition.ContainedDynamicObjects.Add(7);
        partition.TryDistribute(ref covered, null, dynamicIds, staticIds).Should().BeFalse();
        dynamicIds.Count.Should().Be(0);
        staticIds.Count.Should().Be(0);

        partition.ContainedAwakeDynamicObjects = new SwiftHashSet<int>();
        partition.TryDistribute(ref covered, null, dynamicIds, staticIds).Should().BeFalse();
        dynamicIds.Count.Should().Be(0);
        staticIds.Count.Should().Be(0);
    }

    [Fact]
    public void DuplicateMembershipAdds_ShouldNotReactivateOrDuplicatePartitionBuckets()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        PhysicsPartition partition = context.Collisions.RentPartition();

        partition.AddDynamicObject(1);
        partition.AddStaticObject(2);
        partition.AddKinematicObject(3);
        int activationId = partition.ActivationId;

        partition.AddDynamicObject(1);
        partition.AddStaticObject(2);
        partition.AddKinematicObject(3);

        partition.ActivationId.Should().Be(activationId);
        context.Collisions.ActivePartitionCount.Should().Be(1);
        partition.ContainedDynamicObjects!.Count.Should().Be(1);
        partition.ContainedStaticObjects!.Count.Should().Be(1);
        partition.ContainedKinematicObjects!.Count.Should().Be(1);
    }

    [Fact]
    public void ResetRetainedMembership_ShouldClearAllBucketsAndMarkPartitionEmpty()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Simulate();
        PhysicsPartition partition = context.Collisions.RentPartition();
        partition.AddDynamicObject(7);
        partition.AddKinematicObject(3);
        partition.AddStaticObject(11);
        partition.SetDynamicObjectAwake(7, awake: false);
        int activationId = partition.ActivationId;

        context.Collisions.DeactivatePartition(activationId);
        partition.ResetRetainedMembership();

        partition.IsEmpty.Should().BeTrue();
        partition.EmptySinceFrame.Should().Be(context.FrameCount);
        partition.IsAllocated.Should().BeFalse();
        partition.AwakeDynamicObjectCount.Should().Be(0);
        partition.ContainedDynamicObjects!.Count.Should().Be(0);
        partition.ContainedAwakeDynamicObjects!.Count.Should().Be(0);
        partition.ContainedKinematicObjects!.Count.Should().Be(0);
        partition.ContainedStaticObjects!.Count.Should().Be(0);
        context.Collisions.ReleasePartition(partition);
    }

    [Fact]
    public void StaticAndKinematicRemoval_ShouldMarkPartitionEmptyAndIgnoreMissingIds()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        PhysicsPartition partition = context.Collisions.RentPartition();

        partition.RemoveStaticObject(99);
        partition.RemoveKinematicObject(99);
        partition.AddStaticObject(11);
        partition.AddKinematicObject(3);

        partition.IsEmpty.Should().BeFalse();
        partition.RemoveStaticObject(12);
        partition.RemoveKinematicObject(4);
        partition.ContainedStaticObjects!.Should().Contain(11);
        partition.ContainedKinematicObjects!.Should().Contain(3);

        partition.RemoveStaticObject(11);
        partition.IsEmpty.Should().BeFalse();
        partition.RemoveKinematicObject(3);

        partition.IsEmpty.Should().BeTrue();
        partition.ContainedStaticObjects.Count.Should().Be(0);
        partition.ContainedKinematicObjects.Count.Should().Be(0);
        context.Collisions.ReleasePartition(partition);
    }

    [Fact]
    public void ResetRetainedMembership_WithFreshPartition_ShouldBeIdempotent()
    {
        var partition = new PhysicsPartition();

        partition.ResetRetainedMembership();
        partition.ResetRetainedMembership();

        partition.IsEmpty.Should().BeTrue();
        partition.EmptySinceFrame.Should().Be(0);
        partition.IsAllocated.Should().BeFalse();
        partition.AwakeDynamicObjectCount.Should().Be(0);
        partition.ContainsAwakeDynamicObject(7).Should().BeFalse();
    }

    [Fact]
    public void EmptyPartitionCopyHelpers_ShouldReturnEmptySortedBuffers()
    {
        var partition = new PhysicsPartition();
        var ids = new SwiftList<int>();

        partition.CopyAllColliderIds(ids);
        ids.Count.Should().Be(0);

        partition.CopyStaticStyleColliderIds(ids);
        ids.Count.Should().Be(0);
    }
}
