using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Partitions;

/// <summary>Checks trigger admission when only a later shared voxel is awake.</summary>
public sealed class SpatialTriggerWakeTests
{
    [Theory]
    [InlineData(1, 1, 1)]
    [InlineData(1, 3, 1)]
    [InlineData(1, 4, 0)]
    [InlineData(8, 1, 1)]
    [InlineData(8, 3, 1)]
    [InlineData(8, 4, 0)]
    public void DormantPair_ShouldEnterOnceIfAnySharedVoxelIsAwake(int edge, int observerX, int expected)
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
