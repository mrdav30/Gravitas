using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using SwiftCollections.Query;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks 3D recoil at a stop, including simultaneous strikes and small slides.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenUnsteppedReceiverIsHitAtFrameEnd_ShouldStartTravelNextStep(bool nearEnd)
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        var striker = CreateKinematicCcdSphere(context, new Vector3d(-3, 0, 0));
        var receiver = scenario.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(receiver);
        striker.Agent.Transform.LocalPosition = Vector3d.Left + (nearEnd ? Vector3d.Right * Fixed64.Epsilon : Vector3d.Zero);

        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        receiver.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.Position3d.Should().Be(Vector3d.Zero);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.Half).Should().Be(Vector3d.Zero);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(receiver.LinearVelocity);
        context.LateSimulate();
        receiver.Position3d.X.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void ContinuousHandoff_WhenNearEndStopPrecedesFinalImpulse_ShouldRetainIntermediateRecoil()
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        var striker = CreateKinematicCcdSphere(context, new Vector3d(-3, 0, 0));
        var receiver = scenario.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(receiver);
        striker.Agent.Transform.LocalPosition = Vector3d.Left + Vector3d.Right * Fixed64.Epsilon;

        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        var first = receiver.LinearVelocity;
        first.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.ApplyContinuousCollisionHandoff(Vector3d.Zero, Vector3d.Right, Fixed64.Zero).Should().BeTrue();

        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One - Fixed64.FromRaw(64)).Should().Be(first);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).X.Should().Be(first.X + Fixed64.One);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenSlideHasNoUsableTime_ShouldEndPathAtImpact(bool slide)
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        scenario.InitializeStaticCollider(new LSCuboidCollider { Size = new Vector3d(1, 8, 8) }, Vector3d.Zero);
        var receiver = scenario.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector3d((Fixed64)2 + Fixed64.Epsilon, Fixed64.Zero, slide ? Fixed64.One : Fixed64.Zero));

        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        context.Physics.QueryContinuousCollisionCandidates(new FixedBoundVolume(receiver.Position3d, receiver.Position3d))
            .Should().Equal(receiver.DynamicId);
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(receiver.Position3d);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(receiver.LinearVelocity);
    }

    [Fact]
    public void ContinuousHandoff_WhenEndpointCallbackAddsImpulse_ShouldReportReceiverMotionOnce()
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        var striker = CreateKinematicCcdSphere(context, new Vector3d(-3, 0, 0));
        var receiver = scenario.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(receiver);
        receiver.AddLinearImpulse(Vector3d.Right);
        striker.Agent.Transform.LocalPosition = Vector3d.Zero;
        striker.OnMoved += () => receiver.AddLinearImpulse(Vector3d.Up);
        int reports = 0;
        receiver.OnMoved += () => reports++;

        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        receiver.Position3d.Should().Be(Vector3d.Right);
        receiver.LinearVelocity.Y.Should().Be(Fixed64.One);
        reports.Should().Be(1);
    }

    [Fact]
    public void ContinuousHandoff_WhenStoppedReceiverIsStruckAtFrameEnd_ShouldKeepStoppedAxis()
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticCcdSphere(context, Vector3d.Right * Fixed64.FromFraction(3, 4));
        var receiver = scenario.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector3d.Right * (Fixed64)2);
        var striker = CreateKinematicCcdSphere(context, new Vector3d(0, 0, -3));
        striker.Agent.Transform.LocalPosition = new Vector3d(0, 0, -1);

        // Inspect both simultaneous contacts before the discrete solver can mask a lost stop.
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        striker.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.Half).X.Should().Be((Fixed64)2);
        receiver.LinearVelocity.X.Should().Be(Fixed64.Zero);
        receiver.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Theory]
    [InlineData(32, 5)] // An earlier hit replaces the stop. Its stored fraction rounds up.
    [InlineData(30, 2)] // Half a step rounds differently if remaining time is multiplied separately.
    public void ContinuousHandoff_WhenStoppedReceiverIsStruckTwiceAtSameTime_ShouldKeepBothResponses(
        int frameRate, int denominator)
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        context.SetFrameRate(frameRate);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticWall(scenario, Fixed64.Zero);
        var receiver = scenario.CreateSphere(Vector3d.Left * Fixed64.FromFraction(5, 8)).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector3d.Right * (Fixed64)8);
        var striker = CreateKinematicCcdSphere(context, new Vector3d(0, 0, -10));
        striker.Agent.Transform.LocalPosition += new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Quarter);
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);

        var fraction = Fixed64.FromFraction(1, denominator);
        var elapsed = context.DeltaTime * fraction;
        var impact = receiver.SampleContinuousCollisionPosition(elapsed / context.DeltaTime);
        receiver.ApplyContinuousCollisionHandoff(impact, receiver.Rotation, Vector3d.Left, Vector3d.Up,
            context.DeltaTime - elapsed).Should().BeTrue();

        var direction = new Vector3d(0, 0, 1);
        striker.ApplyKinematicContinuousCollisionHandoff(receiver, direction, -direction,
            fraction, Fixed64.One).Should().BeTrue();

        receiver.Position3d.Should().Be(impact);
        receiver.LinearVelocity.X.Should().Be(-Fixed64.One);
        receiver.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
        receiver.AngularVelocity.Should().Be(Vector3d.Up);
        receiver.GetContinuousCollisionImpactLinearVelocity(elapsed / context.DeltaTime)
            .Should().Be(receiver.LinearVelocity);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void ContinuousHandoff_WhenReceiverHasTinySlide_ShouldPublishOnlyAcceptedTravel(int budget)
    {
        using var scenario = CreateCcdScenario();
        var context = scenario.Context;
        context.Settings.ContinuousCollisionMaxToiIterations = budget;
        CreateStaticWall(scenario, Fixed64.Zero);
        var receiver = scenario.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        DisableGroundQueries(receiver);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.FromFraction(1, 8192)));
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        var impact = receiver.Position3d;
        var slide = receiver.LinearVelocity.Z;
        slide.Should().BeGreaterThan(Fixed64.Zero);
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);

        var tail = receiver.GetContinuousCollisionTrajectorySegment(1);
        if (budget > 1)
        {
            impact.Z.Should().BeGreaterThan(tail.StartPosition.Z);
            return;
        }

        impact.Should().Be(tail.StartPosition);
        receiver.ApplyContinuousCollisionHandoff(impact, Vector3d.Left, Fixed64.Quarter).Should().BeTrue();

        receiver.LinearVelocity.X.Should().Be(-Fixed64.One);
        receiver.LinearVelocity.Z.Should().Be(slide);
        receiver.HasPendingContinuousMotion.Should().BeFalse();
    }
}
