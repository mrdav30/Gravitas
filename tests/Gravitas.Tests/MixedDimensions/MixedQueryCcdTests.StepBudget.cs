using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Checks budget ownership when a mixed step drains both native queues.</content>
public sealed partial class MixedQueryCcdTests
{
    [Fact]
    public void LateSimulate_WhenPausedSpatialReceiverSpentPreviousBudget_ShouldPublishNewPlanarHit()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var receiver = CreateSphere3D(context, new Vector3d(-2, 0, 0)).Body;
        _ = CreateSphere3D(context, Vector3d.Right, immovable: true);
        var driver = CreateCircle2D(context, new Vector2d(0, -5));
        receiver.ContinuousCollisionMode = driver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddForce(new Vector3d(4, 0, 0));
        context.LateSimulate();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);

        context.Physics.SimulatePhysics = false;
        driver.AddForce(new Vector2d(0, 10));
        context.LateSimulate();

        receiver.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Z.Should().BeGreaterThan(receiver.Position3d.Z);
        context.Physics.HasProcessedMotion(receiver).Should().BeFalse();
    }

    [Fact]
    public void LateSimulate_WhenPausedPlanarReceiverSpentPreviousBudget_ShouldPublishNewSpatialHit()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var receiver = CreateCircle2D(context, new Vector2d(-2, 0));
        _ = CreateCircle2D(context, Vector2d.Right, immovable: true);
        var driver = CreateSphere3D(context, new Vector3d(0, 0, -5)).Body;
        receiver.ContinuousCollisionMode = driver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddForce(new Vector2d(4, 0));
        context.LateSimulate();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);

        context.Physics2D.SimulatePhysics = false;
        driver.AddForce(new Vector3d(0, 0, 10));
        context.LateSimulate();

        receiver.LinearVelocity.Y.Should().BeGreaterThan(Fixed64.Zero);
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Y.Should().BeGreaterThan(receiver.Position.Y);
        context.Physics2D.HasProcessedMotion(receiver).Should().BeFalse();
    }

    [Fact]
    public void LateSimulate_WhenSpatialCallbackLowersBudget_ShouldStillDrainBothQueues()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 2;
        var receiver3D = CreateSphere3D(context, new Vector3d(0, 0, -4)).Body;
        var driver3D = CreateSphere3D(context, new Vector3d(-5, 0, -4)).Body;
        var receiver2D = CreateCircle2D(context, new Vector2d(0, 4));
        var driver2D = CreateCircle2D(context, new Vector2d(-5, 4));
        receiver3D.ContinuousCollisionMode = driver3D.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver2D.ContinuousCollisionMode = driver2D.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver3D.Sleep();
        receiver2D.Sleep();
        driver3D.OnMoved += () => context.Settings.ContinuousCollisionMaxToiIterations = 1;
        driver3D.AddForce(new Vector3d(10, 0, 0));
        driver2D.AddForce(new Vector2d(10, 0));

        context.LateSimulate();

        context.Settings.ContinuousCollisionMaxToiIterations.Should().Be(1);
        context.Physics.LastContinuousCollisionIslandIterationCount.Should().Be(1, "3D drains first");
        context.Physics2D.LastContinuousCollisionIslandIterationCount.Should().Be(1, "the second iteration belongs to 2D");
        receiver2D.Position.X.Should().BeGreaterThan(Fixed64.Zero);
    }
}
