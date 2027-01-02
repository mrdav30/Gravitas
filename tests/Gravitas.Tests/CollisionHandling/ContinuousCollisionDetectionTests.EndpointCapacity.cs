using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks strikes at the end of the last available moving segment.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void ContinuousHandoff_WhenMovingReceiverHasFullTrajectory_ShouldAcceptOnlyEndpointStrike()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var receiver = scene.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(receiver);
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        var approach = Vector3d.Right * (Fixed64)2;
        receiver.ApplyContinuousCollisionHandoff(Vector3d.Zero, approach, Fixed64.Half).Should().BeTrue();
        receiver.ContinuousCollisionTrajectoryCount.Should().Be(2);
        var before = Fixed64.One - Fixed64.MinIncrement;
        receiver.ApplyContinuousCollisionHandoff(receiver.SampleContinuousCollisionPosition(before),
            Vector3d.Up, Fixed64.MinIncrement).Should().BeFalse();

        // A strike at t=1 changes momentum without cutting the approach.
        receiver.ApplyContinuousCollisionHandoff(Vector3d.Right, Vector3d.Up, Fixed64.Zero).Should().BeTrue();

        receiver.ContinuousCollisionTrajectoryCount.Should().Be(2);
        receiver.GetContinuousCollisionImpactLinearVelocity(before).Should().Be(approach);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(approach + Vector3d.Up);
        receiver.Position3d.Should().Be(Vector3d.Right);
        context.Physics.ProcessQueuedContinuousCollisionHandoffs(1).Should().Be(0);
    }

    [Fact]
    public void ContinuousHandoff_WhenLastMovingSegmentEndsAtObstacle_ShouldStopAtEndpoint()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(body);
        CreateStaticCcdSphere(context, Vector3d.Right * Fixed64.FromFraction(7, 4));
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        body.ApplyContinuousCollisionHandoff(Vector3d.Zero, Vector3d.Right * (Fixed64)2, Fixed64.Half)
            .Should().BeTrue();

        context.Physics.ProcessQueuedContinuousCollisionHandoffs(1).Should().Be(1);

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        body.Position3d.Should().Be(Vector3d.Right);
        body.LinearVelocity.Should().Be(Vector3d.Zero);
        body.ContinuousCollisionTrajectoryCount.Should().Be(2);
    }
}
