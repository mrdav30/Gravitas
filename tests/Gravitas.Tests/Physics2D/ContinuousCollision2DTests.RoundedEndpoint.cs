using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks planar contact positions when elapsed time rounds to the frame end.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Fact]
    public void ContinuousMode_WhenImpactRoundsToFrameEnd_ShouldSampleTheActualStop()
    {
        using var context = CreateContext(frameRate: 32);
        _ = CreateBody(context, new LSAABBoxCollider2D(Vector2d.One), Vector2d.Zero, immovable: true);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), new Vector2d(-3, 0), immovable: false);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // The last 16 raw units of travel take less than half a raw tick.
        var travel = Fixed64.Two + Fixed64.FromRaw(16);
        body.AddLinearImpulse(Vector2d.Right * (travel / context.DeltaTime));

        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.ContinuousCollisionTrajectoryCount.Should().Be(1);
        body.Position.Should().Be(Vector2d.Left);
        body.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(body.Position);
    }
}
