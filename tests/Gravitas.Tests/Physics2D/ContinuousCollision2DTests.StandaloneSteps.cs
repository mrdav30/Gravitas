using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks CCD frame ownership when stepping a planar body directly.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void LateSimulate_WhenStandaloneStrikeFollowsStop_ShouldRetainRecoilAndImpactCount(int limit)
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = limit;
        _ = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Right, immovable: true);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-2, 0), immovable: false);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector2d(4, 0));
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(0, -4), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        striker.Agent.Transform.LocalPosition = Vector3d.Zero;

        // The receiver stops halfway through the step. The striker arrives at three quarters.
        receiver.LateSimulate();
        receiver.Position.Should().Be(Vector2d.Zero);
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        striker.LateSimulate();

        var recoil = receiver.LinearVelocity;
        recoil.Y.Should().BeGreaterThan(Fixed64.Zero);
        receiver.HasPendingContinuousMotion.Should().Be(limit > 1);
        if (limit > 1)
            receiver.LateSimulate();

        receiver.Position.Should().Be(limit > 1 ? recoil * Fixed64.Quarter : Vector2d.Zero);
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LastContinuousCollisionToiIterationLimitReached.Should().Be(limit == 1);
    }

    [Fact]
    public void LateSimulate_WhenNewHandoffFollowsStandaloneTurn_ShouldConsumeOnlyRemainingTime()
    {
        using var context = CreateContext(frameRate: 1);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        body.LateSimulate();
        body.ApplyContinuousCollisionHandoff(Vector2d.Zero, Vector2d.Right, Fixed64.Half).Should().BeTrue();

        body.LateSimulate();

        body.Position.Should().Be(Vector2d.Right * Fixed64.Half);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneSourceFollowsReceiver_ShouldSampleCompletedApproach()
    {
        using var context = CreateContext(frameRate: 1);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-2, 0), immovable: false);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(0, -3), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector2d.Right * Fixed64.Two);
        striker.Agent.Transform.LocalPosition = new Vector3d(0, 0, -1);

        receiver.LateSimulate();
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(Vector2d.Zero);
        striker.LateSimulate();

        striker.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LinearVelocity.Y.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneReceiverWasHitAtEndpoint_ShouldWaitForItsNextTurn()
    {
        using var context = CreateContext(frameRate: 1);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-3, 0), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        striker.Agent.Transform.LocalPosition = Vector3d.Left;

        striker.LateSimulate();
        var recoil = receiver.LinearVelocity;
        recoil.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.LateSimulate();
        receiver.Position.Should().Be(Vector2d.Zero);

        receiver.LateSimulate();
        receiver.Position.Should().Be(recoil);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneStepFollowsEndpointHit_ShouldIntegrateNewImpulse()
    {
        using var context = CreateContext(frameRate: 1);
        _ = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Right, immovable: true);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)2, immovable: false);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddLinearImpulse(Vector2d.Right * (Fixed64)2);

        body.LateSimulate();

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.Position.Should().Be(Vector2d.Zero);
        body.LinearVelocity.Should().Be(Vector2d.Zero);
        body.AddLinearImpulse(Vector2d.Left);

        body.LateSimulate();

        body.Position.Should().Be(Vector2d.Left);
        body.LinearVelocity.Should().Be(Vector2d.Left);
        body.LastContinuousCollisionToiIterationCount.Should().Be(0);
    }
}
