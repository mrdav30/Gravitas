using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks 2D recoil at a stop, including simultaneous strikes and small slides.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenUnsteppedReceiverIsHitAtFrameEnd_ShouldStartTravelNextStep(bool nearEnd)
    {
        using var context = CreateContext(frameRate: 1);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-3, 0), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        striker.Agent.Transform.LocalPosition = Vector3d.Left + (nearEnd ? Vector3d.Right * Fixed64.Epsilon : Vector3d.Zero);

        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        receiver.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.Position.Should().Be(Vector2d.Zero);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.Half).Should().Be(Vector2d.Zero);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(receiver.LinearVelocity);
        receiver.ReviseContinuousCollisionMotion();
        receiver.HasPendingContinuousMotion.Should().BeFalse();
        context.LateSimulate();
        receiver.Position.X.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void ContinuousHandoff_WhenNearEndStopPrecedesFinalImpulse_ShouldRetainIntermediateRecoil()
    {
        using var context = CreateContext(frameRate: 1);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-3, 0), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        striker.Agent.Transform.LocalPosition = Vector3d.Left + Vector3d.Right * Fixed64.Epsilon;

        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        var first = receiver.LinearVelocity;
        first.X.Should().BeGreaterThan(Fixed64.Zero);
        receiver.ApplyContinuousCollisionHandoff(Vector2d.Zero, Vector2d.Right, Fixed64.Zero).Should().BeTrue();

        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One - Fixed64.FromRaw(64)).Should().Be(first);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).X.Should().Be(first.X + Fixed64.One);
    }

    [Fact]
    public void ContinuousHandoff_WhenSlideHasNoUsableTime_ShouldEndPathAtImpact()
    {
        using var context = CreateContext(frameRate: 1);
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(1, 8)),
            Vector2d.Zero, immovable: true);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-3, 0), immovable: false);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector2d((Fixed64)2 + Fixed64.Epsilon, Fixed64.One));

        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(receiver.Position);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.One).Should().Be(receiver.LinearVelocity);
    }

    [Fact]
    public void ContinuousHandoff_WhenStoppedReceiverIsStruckAtFrameEnd_ShouldKeepStoppedAxis()
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        _ = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Right, immovable: true);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)2, immovable: false);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector2d.Right * (Fixed64)2);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(0, -3), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        striker.Agent.Transform.LocalPosition = new Vector3d(0, 0, -1);

        // Inspect both simultaneous contacts before the discrete solver can mask a lost stop.
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        striker.LastContinuousCollisionToiIterationCount.Should().Be(1);
        receiver.GetContinuousCollisionImpactLinearVelocity(Fixed64.Half).X.Should().Be((Fixed64)2);
        receiver.LinearVelocity.X.Should().Be(Fixed64.Zero);
        receiver.LinearVelocity.Y.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Theory]
    [InlineData(32, 5)] // An earlier hit replaces the stop. Its stored fraction rounds up.
    [InlineData(30, 2)] // Half a step rounds differently if remaining time is multiplied separately.
    public void ContinuousHandoff_WhenStoppedReceiverIsStruckTwiceAtSameTime_ShouldKeepBothResponses(
        int frameRate, int denominator)
    {
        using var context = CreateContext(frameRate: frameRate);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * Fixed64.FromFraction(5, 8), immovable: false);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(Vector2d.Right * (Fixed64)8);
        var striker = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(0, -10), immovable: false, isKinematic: true);
        striker.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        striker.Agent.Transform.LocalPosition += new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Quarter);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);

        var fraction = Fixed64.FromFraction(1, denominator);
        var elapsed = context.DeltaTime * fraction;
        var impact = receiver.SampleContinuousCollisionPosition(elapsed / context.DeltaTime);
        receiver.ApplyContinuousCollisionHandoffState(impact, receiver.Rotation, Vector2d.Left, Fixed64.One,
            context.DeltaTime - elapsed).Should().BeTrue();

        var direction = new Vector2d(0, 1);
        striker.ApplyKinematicContinuousCollisionHandoff(receiver, direction, -direction,
            fraction, Fixed64.One).Should().BeTrue();

        receiver.Position.Should().Be(impact);
        receiver.LinearVelocity.X.Should().Be(-Fixed64.One);
        receiver.LinearVelocity.Y.Should().BeGreaterThan(Fixed64.Zero);
        receiver.AngularVelocity.Should().Be(Fixed64.One);
        receiver.GetContinuousCollisionImpactLinearVelocity(elapsed / context.DeltaTime)
            .Should().Be(receiver.LinearVelocity);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void ContinuousHandoff_WhenReceiverHasTinySlide_ShouldPublishOnlyAcceptedTravel(int budget)
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = budget;
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        var receiver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)2, immovable: false);
        receiver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.AddLinearImpulse(new Vector2d((Fixed64)4, Fixed64.FromFraction(1, 8192)));
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        receiver.LastContinuousCollisionToiIterationCount.Should().Be(1);
        var impact = receiver.Position;
        var slide = receiver.LinearVelocity.Y;
        slide.Should().BeGreaterThan(Fixed64.Zero);
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);

        var tail = receiver.GetContinuousCollisionTrajectorySegment(1);
        if (budget > 1)
        {
            impact.Y.Should().BeGreaterThan(tail.StartPosition.Y);
            return;
        }

        impact.Should().Be(tail.StartPosition);
        receiver.ApplyContinuousCollisionHandoff(impact, Vector2d.Left, Fixed64.Quarter).Should().BeTrue();

        receiver.LinearVelocity.X.Should().Be(-Fixed64.One);
        receiver.LinearVelocity.Y.Should().Be(slide);
        receiver.HasPendingContinuousMotion.Should().BeFalse();
    }
}
