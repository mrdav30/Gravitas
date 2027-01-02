using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks strikes at the end of the last available moving segment.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Fact]
    public void ContinuousHandoff_WhenMovingReceiverHasFullTrajectory_ShouldAcceptOnlyEndpointStrike()
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        var approach = Vector2d.Right * (Fixed64)2;
        receiver.ApplyContinuousCollisionHandoff(Vector2d.Zero, approach, Fixed64.Half).Should().BeTrue();
        receiver.ContinuousCollisionTrajectoryCount.Should().Be(2);
        var before = Fixed64.One - Fixed64.MinIncrement;
        receiver.ApplyContinuousCollisionHandoff(receiver.SampleContinuousCollisionPosition(before),
            Vector2d.Forward, Fixed64.MinIncrement).Should().BeFalse();

        // A strike at t=1 changes momentum without cutting the approach.
        receiver.ApplyContinuousCollisionHandoff(Vector2d.Right, Vector2d.Forward, Fixed64.Zero).Should().BeTrue();

        receiver.ContinuousCollisionTrajectoryCount.Should().Be(2);
        receiver.GetContinuousCollisionImpactLinearVelocity(before).Should().Be(approach);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(approach + Vector2d.Forward);
        receiver.Position.Should().Be(Vector2d.Right);
        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(1).Should().Be(0);
    }

    [Fact]
    public void ContinuousHandoff_WhenLastMovingSegmentEndsAtObstacle_ShouldStopAtEndpoint()
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        _ = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Right * (Fixed64)2, immovable: true);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        body.ApplyContinuousCollisionHandoff(Vector2d.Zero, Vector2d.Right * (Fixed64)2, Fixed64.Half)
            .Should().BeTrue();

        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(1).Should().Be(1);

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        body.Position.Should().Be(Vector2d.Right);
        body.LinearVelocity.Should().Be(Vector2d.Zero);
        body.ContinuousCollisionTrajectoryCount.Should().Be(2);
    }
}
