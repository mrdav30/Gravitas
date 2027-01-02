using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Checks budget ownership when a mixed step drains both native queues.</content>
public sealed partial class MixedQueryCcdTests
{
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
