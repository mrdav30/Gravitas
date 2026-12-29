using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

public sealed class PhysicsPartitionAttachmentTests
{
    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void OccupiedPartition_RejectsSecondVoxelAndCanBeReusedAfterOriginalDetach(PhysicsRuntimeMode mode)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = mode;
        Vector3d end = new(3, 0, 0);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out _));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(end, end), out _));
        context.RefreshQueryPartitions();
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? first));
        Assert.True(context.World.ActiveGrids[1].TryGetScanCell(end, out ScanCell? second));

        if (mode == PhysicsRuntimeMode.TwoD)
        {
            var owner = context.Collisions2D;
            CheckAttachment<PhysicsPartition2D>(first!, second!,
                x => AddCircle(context, x),
                () => (owner.ActivePartitionCount, owner.RetainedPartitionCount, owner.InactivePartitionCount),
                partition => Assert.Same(owner, partition.Owner), (partition, ids) => partition.CopyAllColliderIds(ids));
        }
        else if (mode == PhysicsRuntimeMode.Mixed)
        {
            var owner = context.MixedCollisions;
            CheckAttachment<PhysicsMixedPartition>(first!, second!,
                x => AddSphere(context, x, mixed: true),
                () => (owner.ActivePartitionCount, owner.RetainedPartitionCount, owner.InactivePartitionCount),
                partition => Assert.Same(owner, partition.Owner), (partition, ids) => partition.Copy3DColliderIds(ids));
        }
        else
        {
            var owner = context.Collisions;
            CheckAttachment<PhysicsPartition>(first!, second!,
                x => AddSphere(context, x, mixed: false),
                () => (owner.ActivePartitionCount, owner.RetainedPartitionCount, owner.InactivePartitionCount),
                partition => Assert.Same(owner, partition.Owner), (partition, ids) => partition.CopyAllColliderIds(ids));
        }
    }

    [Fact]
    public void EmptyRetainedPartition_RejectsAnotherWorldsVoxelEvenWithTheSameLocalKey()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        using GravitasWorldContext otherContext = GravitasWorldContext.CreateOwned();
        var unitGrid = new GridConfiguration(Vector3d.Zero, Vector3d.Zero);
        Assert.True(context.World.TryAddGrid(unitGrid, out _));
        Assert.True(otherContext.World.TryAddGrid(unitGrid, out _));
        int id = AddSphere(context, 0, mixed: false);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? parent));
        Assert.True(otherContext.World.ActiveGrids[0].TryGetScanCell(Vector3d.Zero, out ScanCell? other));
        Assert.True(parent!.TryGetPartition(parent.WorldIndex, out PhysicsPartition? partition));
        partition!.RemoveDynamicObject(id);
        Assert.Equal(0, partition.DynamicObjectCount);

        Assert.False(other!.TryAddPartition(parent.WorldIndex, partition));
        Assert.False(other.TryAddPartition(other.WorldIndex, partition));
        Assert.False(other.TryRemovePartition<PhysicsPartition>(other.WorldIndex));
        Assert.False(other.TryGetPartition<PhysicsPartition>(other.WorldIndex, out _));
        Assert.True(parent.TryGetPartition(parent.WorldIndex, out PhysicsPartition? actual));
        Assert.Same(partition, actual);
        Assert.Same(context.Collisions, partition.Owner);
        Assert.Equal(parent.WorldIndex, partition.WorldIndex);
        Assert.Equal(1, context.Collisions.RetainedPartitionCount);
        Assert.Equal(0, context.Collisions.InactivePartitionCount);
        Assert.True(parent.TryRemovePartition<PhysicsPartition>(parent.WorldIndex));
        Assert.Equal(1, context.Collisions.InactivePartitionCount);
    }

    private static void CheckAttachment<TPartition>(ScanCell first, ScanCell second, Func<int, int> addBody,
        Func<(int Active, int Retained, int Pooled)> counts, Action<TPartition> assertAttached,
        Action<TPartition, SwiftList<int>> copyMembers) where TPartition : ScanCellPartition
    {
        var members = new SwiftList<int>();
        int originalId = addBody(0);
        Assert.True(first.TryGetPartition(first.WorldIndex, out TPartition? original));
        Assert.False(second.TryGetPartition<TPartition>(second.WorldIndex, out _));
        Assert.Equal((1, 1, 0), counts());

        Assert.False(second.TryAddPartition(second.WorldIndex, original!));

        Assert.False(second.TryGetPartition<TPartition>(second.WorldIndex, out _));
        Assert.False(second.TryRemovePartition<TPartition>(second.WorldIndex));
        Assert.True(first.TryGetPartition(first.WorldIndex, out TPartition? remaining));
        Assert.Same(original, remaining);
        Assert.Equal(first.WorldIndex, original!.WorldIndex);
        Assert.True(original.IsPartitioned);
        assertAttached(original);
        copyMembers(original, members);
        Assert.Equal(originalId, Assert.Single(members));
        Assert.Equal((1, 1, 0), counts());

        Assert.True(first.TryRemovePartition<TPartition>(first.WorldIndex));
        Assert.False(first.TryGetPartition<TPartition>(first.WorldIndex, out _));
        Assert.False(original.IsPartitioned);
        Assert.Equal(first.WorldIndex, original.WorldIndex);
        Assert.Equal((0, 0, 1), counts());

        int nextId = addBody(3);
        Assert.NotEqual(originalId, nextId);
        Assert.True(second.TryGetPartition(second.WorldIndex, out TPartition? reused));
        Assert.Same(original, reused);
        Assert.False(first.TryGetPartition<TPartition>(first.WorldIndex, out _));
        Assert.Equal(second.WorldIndex, reused!.WorldIndex);
        assertAttached(reused);
        copyMembers(reused, members);
        Assert.Equal(nextId, Assert.Single(members));
        Assert.Equal((1, 1, 0), counts());
    }

    private static int AddSphere(GravitasWorldContext context, int x, bool mixed)
    {
        var sphere = new LSSphereCollider { Radius = Fixed64.Quarter };
        var body = new SolidBody(new TestMatterAgent(context), sphere);
        body.Initialize(new Vector3d(x, 0, 0), FixedQuaternion.Identity);
        if (mixed)
            context.MixedCollisions.Refresh3DColliderPartition(sphere);
        return sphere.Id;
    }

    private static int AddCircle(GravitasWorldContext context, int x)
    {
        var circle = new LSCircleCollider2D(Fixed64.Quarter);
        var body = new SolidBody2D(new TestMatterAgent(context), circle);
        body.Initialize(new Vector2d(x, 0));
        return circle.Id;
    }
}
