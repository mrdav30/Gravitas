using FixedMathSharp;
using FluentAssertions;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks CCD frame ownership when a host steps a spatial body directly.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void LateSimulate_WhenStandaloneStrikeFollowsStop_ShouldRetainRecoilAndImpactCount(int limit)
    {
        using var scene = CreateCcdScenario();
        scene.Context.Settings.ContinuousCollisionMaxToiIterations = limit;
        _ = scene.CreateStaticSphere(Vector3d.Right);
        var receiver = scene.CreateSphere(new Vector3d(-2, 0, 0)).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector3d(4, 0, 0));
        var striker = CreateKinematicCcdSphere(scene.Context, new Vector3d(0, 0, -4));
        striker.Agent.Transform.LocalPosition = Vector3d.Zero;

        // The receiver stops halfway through the step. The striker arrives at three quarters.
        receiver.LateSimulate();
        receiver.Position3d.Should().Be(Vector3d.Zero);
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        striker.LateSimulate();

        var recoil = receiver.LinearVelocity;
        recoil.Z.Should().BeGreaterThan(Fixed64.Zero);
        receiver.HasPendingContinuousMotion.Should().Be(limit > 1);
        if (limit > 1)
            receiver.LateSimulate();

        receiver.Position3d.Should().Be(limit > 1 ? recoil * Fixed64.Quarter : Vector3d.Zero);
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LastContinuousCollisionToiIterationLimitReached.Should().Be(limit == 1);
    }

    [Fact]
    public void LateSimulate_WhenNewHandoffFollowsStandaloneTurn_ShouldConsumeOnlyRemainingTime()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(body);
        body.LateSimulate();
        body.ApplyContinuousCollisionHandoff(Vector3d.Zero, Vector3d.Right, Fixed64.Half).Should().BeTrue();

        body.LateSimulate();

        body.Position3d.Should().Be(Vector3d.Right * Fixed64.Half);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneSourceFollowsReceiver_ShouldSampleCompletedApproach()
    {
        using var scene = CreateCcdScenario();
        var receiver = scene.CreateSphere(new Vector3d(-2, 0, 0)).Body;
        DisableGroundQueries(receiver);
        var striker = CreateKinematicCcdSphere(scene.Context, new Vector3d(0, 0, -3));
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector3d.Right * Fixed64.Two);
        striker.Agent.Transform.LocalPosition = new Vector3d(0, 0, -1);

        receiver.LateSimulate();
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(Vector3d.Zero);
        striker.LateSimulate();

        striker.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneReceiverWasHitAtEndpoint_ShouldWaitForItsNextTurn()
    {
        using var scene = CreateCcdScenario();
        var striker = CreateKinematicCcdSphere(scene.Context, new Vector3d(-3, 0, 0));
        var receiver = scene.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(receiver);
        striker.Agent.Transform.LocalPosition = Vector3d.Left;

        striker.LateSimulate();
        var recoil = receiver.LinearVelocity;
        recoil.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.LateSimulate();
        receiver.Position3d.Should().Be(Vector3d.Zero);

        receiver.LateSimulate();
        receiver.Position3d.Should().Be(recoil);
    }

    [Fact]
    public void LateSimulate_WhenStandaloneStepFollowsEndpointHit_ShouldIntegrateNewImpulse()
    {
        using var scene = CreateCcdScenario();
        _ = scene.CreateStaticSphere(Vector3d.Right);
        var body = scene.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        DisableGroundQueries(body);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddLinearImpulse(Vector3d.Right * (Fixed64)2);

        body.LateSimulate();

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.Position3d.Should().Be(Vector3d.Zero);
        body.LinearVelocity.Should().Be(Vector3d.Zero);
        body.AddLinearImpulse(Vector3d.Left);

        body.LateSimulate();

        body.Position3d.Should().Be(Vector3d.Left);
        body.LinearVelocity.Should().Be(Vector3d.Left);
        body.LastContinuousCollisionToiIterationCount.Should().Be(0);
    }
}
