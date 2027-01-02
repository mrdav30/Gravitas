using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks continuation budgets and movement reports for stopped receivers.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void ContinuousHandoff_WhenCorrectionChangesOneComponent_ShouldKeepBothBufferedChanges(bool rotate, bool queued)
    {
        using var scene = CreateCcdScenario();
        scene.Context.Settings.ContinuousCollisionMaxToiIterations = queued ? 4 : 1;
        CreateStaticWall(scene, Fixed64.Zero);
        var receiver = scene.CreateSphere(new Vector3d(-2, 0, 0)).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.SetRotation(FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half));
        receiver.AddLinearImpulse(new Vector3d(4, 0, 0));
        int reports = 0;
        receiver.OnMoved += () =>
        {
            reports++;
            receiver.PositionChangePending.Should().BeTrue();
            receiver.RotationChangePending.Should().BeTrue();
        };

        scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        reports.Should().Be(1);
        var tail = receiver.GetContinuousCollisionTrajectorySegment(1);
        receiver.ApplyContinuousCollisionHandoff(
            rotate || queued ? receiver.Position3d : receiver.Position3d + Vector3d.Left,
            rotate ? FixedQuaternion.Identity : receiver.Rotation,
            Vector3d.Left, Vector3d.Zero, Fixed64.One - tail.StartFraction).Should().BeTrue();
        if (queued)
            scene.Context.Physics.ProcessQueuedContinuousCollisionHandoffs().Should().BeTrue();
        else
            receiver.PublishHandoffPose();

        reports.Should().Be(2);
        receiver.CheckChangedValues();
        receiver.PositionChangePending.Should().BeFalse();
        receiver.RotationChangePending.Should().BeFalse();
    }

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
