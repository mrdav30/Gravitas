using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks that movement callbacks cannot invalidate an admitted continuation.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenCallbackLowersBudget_ShouldSweepToSecondWall(bool directService)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.Settings.ContinuousCollisionMaxToiIterations = 4;
        CreateStaticWall(scene, Fixed64.Zero);
        CreateStaticWall(scene, (Fixed64)(-3));
        var receiver = scene.CreateSphere(new Vector3d(-2, 0, 0)).Body;
        var trigger = scene.CreateSphere(new Vector3d(0, 8, 0)).Body;
        DisableGroundQueries(receiver);
        DisableGroundQueries(trigger);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddForce(new Vector3d(4, 0, 0));
        trigger.AddForce(Vector3d.Right);
        trigger.OnMoved += () =>
        {
            // The receiver has hit the right wall. Queue its return before changing the setting.
            receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
            var tail = receiver.GetContinuousCollisionTrajectorySegment(receiver.ContinuousCollisionTrajectoryCount - 1);
            receiver.ApplyContinuousCollisionHandoff(receiver.Position3d, new Vector3d(-6, 0, 0),
                Fixed64.One - tail.StartFraction).Should().BeTrue();
            context.Settings.ContinuousCollisionMaxToiIterations = 1;
        };

        if (directService)
            context.Physics.LateSimulate();
        else
            context.LateSimulate();

        context.Settings.ContinuousCollisionMaxToiIterations.Should().Be(1);
        receiver.Position3d.X.Should().BeGreaterThan((Fixed64)(-3));
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(2);
        receiver.HasPendingContinuousMotion.Should().BeFalse();
    }
}
