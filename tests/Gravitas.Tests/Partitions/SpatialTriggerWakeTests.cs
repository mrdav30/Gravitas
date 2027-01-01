using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Materials;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Partitions;

/// <summary>Checks trigger admission when only a later shared voxel is awake.</summary>
public sealed class SpatialTriggerWakeTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void DirectEditAtFirstSharedCell_ShouldStillAdmitTriggerAtLaterCell(bool removeTrigger)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(1));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Right, layout), out _));
        var center = Vector3d.Right * Fixed64.Half;
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider()) { Mass = Fixed64.One };
        body.Initialize(center, FixedQuaternion.Identity);
        body.UseManualGrounding();
        var trigger = new LSSphereCollider { IsTrigger = true };
        trigger.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(center, FixedQuaternion.Identity, Vector3d.One)));
        int enters = 0;
        trigger.OnTriggerEnter += other =>
        {
            Assert.Same(body.Collider, other);
            enters++;
        };

        var cells = body.Collider.PartitionCoordinates!;
        Assert.Equal(2, cells.Count);
        Assert.True(context.World.TryGetScanCell(cells[0], out var first));
        Assert.True(first!.TryGetPartition(first.WorldIndex, out PhysicsPartition? partition));
        if (removeTrigger)
            partition!.RemoveStaticObject(trigger.Id);
        else
            partition!.SetDynamicObjectAwake(body.Collider.Id, false);

        context.Simulate();
        context.LateSimulate();
        Assert.Equal(1, enters);
    }

    [Theory]
    [InlineData(1, 1, true, 1, 1)]
    [InlineData(1, 1, false, 0, 1)]
    [InlineData(1, -1, true, 0, 1)]
    [InlineData(8, 1, true, 1, 1)]
    [InlineData(8, 1, false, 0, 1)]
    [InlineData(8, -1, true, 0, 1)]
    [InlineData(8, 0, true, 1, 1)]
    [InlineData(8, 0, true, 1, 32)]
    [InlineData(8, 1, true, 1, 1, true)]
    [InlineData(8, 1, false, 0, 1, true)]
    public void RetainedContactWake_OnlyOpensLaterAddresses(
        int edge, int direction, bool change, int expected, int groups, bool thirdParty = false)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        // Vertical stacks share several X addresses in a single wide cell.
        // Their first trigger address precedes the support, but the next follows it.
        var dimensions = direction == 0 ? new GridDimensions(edge, 1, 1) : new GridDimensions(edge);
        var bounds = new Vector3d(8 * groups - 1, 3, 0);
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, bounds, new GridLayout(dimensions)), out _));
        var supports = new LSSphereCollider[groups];
        var sleepers = new SolidBody[groups];
        var enters = new int[groups];
        for (int i = 0; i < groups; i++)
        {
            supports[i] = Static(Position(i, -1));
            sleepers[i] = Dynamic(Position(i, 0));
        }
        context.Simulate();
        context.LateSimulate();
        for (int i = 0; i < groups; i++)
        {
            var body = sleepers[i];
            Assert.True(supports[i].TryGetCollisionPair(body.Collider.Id, out _));
            body.Sleep();
            var observer = Dynamic(Position(i, -2));
            observer.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
            // A newly awake body can also admit its sleeping neighbor's
            // trigger in a cell that was already awake at the opposite end.
            var participant = thirdParty ? Dynamic(Position(i, 1), dormant: true) : body;
            var trigger = Static(Position(i, thirdParty ? 2 : 1));
            trigger.IsTrigger = true;
            int index = i;
            trigger.OnTriggerEnter += other =>
            {
                Assert.Same(participant.Collider, other);
                enters[index]++;
            };
            if (change)
                supports[i].Material = PhysicsMaterial.Frictionless;
            Assert.True(body.IsSleeping);
        }
        context.Simulate();
        context.LateSimulate();
        Assert.All(enters, count => Assert.Equal(expected, count));

        Vector3d Position(int group, int offset) =>
            new(8 * group + 2 + direction * offset, direction == 0 ? 1 - offset : 0, 0);

        SolidBody Dynamic(Vector3d position, bool dormant = false)
        {
            var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider())
            {
                Mass = dormant ? Fixed64.Zero : Fixed64.One
            };
            body.Initialize(position, FixedQuaternion.Identity);
            body.UseManualGrounding();
            return body;
        }

        LSSphereCollider Static(Vector3d position)
        {
            var shape = new LSSphereCollider();
            var pose = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
            shape.InitializeWithNoBody(new TestMatterAgent(context, pose));
            return shape;
        }
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(8, true)]
    [InlineData(8, false)]
    public void WakeBeforeFirstWitness_ShouldAdvancePairInPhysicalOrder(int edge, bool change)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(edge));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, new Vector3d(7, 0, 0), layout), out _));
        var support = Static(Fixed64.One);
        var sleeper = Dynamic((Fixed64)2, Fixed64.One);
        context.Simulate();
        context.LateSimulate();
        sleeper.Sleep();

        // One observer admits the retained support. The other initially
        // admits only the right-hand trigger at voxel 5. Waking the sleeper
        // opens voxel 3 for both triggers, so the lower ID must go first.
        Dynamic(Fixed64.Zero, Fixed64.One).Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        Dynamic((Fixed64)6, Fixed64.One).Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        var dormant = Dynamic(Fixed64.FromFraction(17, 4), Fixed64.Zero, large: true);
        var right = Static((Fixed64)4);
        var left = Static((Fixed64)3);
        right.IsTrigger = left.IsTrigger = true;
        if (change)
            support.Material = PhysicsMaterial.Frictionless;

        context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        context.Simulate();
        context.LateSimulate();
        var order = new List<int>();
        foreach (var item in context.Diagnostics.Events)
            if (item.Kind == GravitasDiagnosticEventKind.Contact && item.ColliderAId == dormant.Collider.Id)
                order.Add(item.ColliderBId);
        Assert.Equal(change ? new[] { right.Id, left.Id } : new[] { right.Id }, order);

        SolidBody Dynamic(Fixed64 x, Fixed64 mass, bool large = false)
        {
            var sphere = new LSSphereCollider { Radius = large ? Fixed64.One : Fixed64.Half };
            var body = new SolidBody(new TestMatterAgent(context), sphere) { Mass = mass };
            body.Initialize(new Vector3d(x, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            body.UseManualGrounding();
            return body;
        }

        LSSphereCollider Static(Fixed64 x)
        {
            var shape = new LSSphereCollider();
            var position = new Vector3d(x, Fixed64.Zero, Fixed64.Zero);
            var pose = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
            shape.InitializeWithNoBody(new TestMatterAgent(context, pose));
            return shape;
        }
    }

    [Theory]
    [InlineData(1, 1, 1)]
    [InlineData(1, 3, 1)]
    [InlineData(1, 4, 0)]
    [InlineData(8, 1, 1)]
    [InlineData(8, 3, 1)]
    [InlineData(8, 4, 0)]
    [InlineData(8, 3, 1, true)]
    [InlineData(8, 4, 0, true)]
    public void DormantPair_ShouldEnterOnceIfAnySharedVoxelIsAwake(
        int edge, int observerX, int expected, bool ignoreDynamics = false)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        var layout = new GridLayout(new GridDimensions(edge));
        Assert.True(context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, new Vector3d(7, 0, 0), layout), out _));
        var trigger = new LSSphereCollider();
        var transform = new FixedTransform(Vector3d.Right, FixedQuaternion.Identity, Vector3d.One);
        trigger.InitializeWithNoBody(new TestMatterAgent(context, transform));
        trigger.IsTrigger = true;
        var dormant = new SolidBody(new TestMatterAgent(context), new LSSphereCollider()) { Mass = Fixed64.Zero };
        dormant.Initialize(Vector3d.Right, FixedQuaternion.Identity);

        // The pair shares addresses 0 through 2. An observer at 3 activates
        // address 2 alone, while an observer at 4 cannot activate any of them.
        var observer = new SolidBody(new TestMatterAgent(context), new LSSphereCollider()) { Mass = Fixed64.One };
        observer.Initialize(new Vector3d(observerX, 0, 0), FixedQuaternion.Identity);
        observer.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        if (ignoreDynamics)
        {
            // The cell can nominate all static partners up front. A sleeping
            // source still needs an awake witness at a shared physical voxel.
            dormant.Collider.Layer = observer.Collider.Layer = new PhysicsLayer(2);
            dormant.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(dormant.Collider.Layer);
        }

        int enters = 0;
        trigger.OnTriggerEnter += other =>
        {
            Assert.Same(dormant.Collider, other);
            enters++;
        };

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(expected, enters);
    }
}
