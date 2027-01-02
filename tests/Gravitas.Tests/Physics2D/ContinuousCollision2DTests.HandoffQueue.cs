using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks planar handoff queue ownership, receiver budgets and retained recoil.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Fact]
    public void ContinuousHandoff_WhenConsumptionThrows_ShouldCloseBatch()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1);
        SolidBody2D throwing = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero,
            immovable: false);
        SolidBody2D unread = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(Fixed64.Zero, (Fixed64)8),
            immovable: false);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        throwing.ApplyContinuousCollisionHandoff(
            throwing.Position,
            new Vector2d(Fixed64.MaxValue, Fixed64.MaxValue),
            Fixed64.One);
        unread.ApplyContinuousCollisionHandoff(unread.Position, Vector2d.Right, Fixed64.Half);

        Action process = () => context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 4);

        process.Should().Throw<ArgumentOutOfRangeException>();
        context.Physics2D.LastContinuousCollisionIslandCount.Should().Be(0);
        context.Physics2D.LastContinuousCollisionIslandIterationCount.Should().Be(0);
        context.Physics2D.LastContinuousCollisionIslandLimitReached.Should().BeFalse();
        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 4).Should().Be(0);
        throwing.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        unread.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();

        var replayHash = context.ComputeReplayHash();
        throwing.DiscardContinuousCollisionHandoff();
        unread.DiscardContinuousCollisionHandoff();
        context.ComputeReplayHash().Should().Be(replayHash);
    }

    [Fact]
    public void ContinuousHandoff_WhenQueuedStateIsSupersededByTerminalUpdates_ShouldNotConsumeStaleContinuation()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1);
        SolidBody2D noTime = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero,
            immovable: false);
        SolidBody2D noVelocity = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(Fixed64.Zero, (Fixed64)4),
            immovable: false);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        noTime.ApplyContinuousCollisionHandoff(Vector2d.Zero, Vector2d.Right, Fixed64.One);
        noTime.ApplyContinuousCollisionHandoff(Vector2d.Right * Fixed64.Half, Vector2d.Right, Fixed64.Zero);
        noVelocity.ApplyContinuousCollisionHandoff(noVelocity.Position, Vector2d.Right, Fixed64.One);
        noVelocity.ApplyContinuousCollisionHandoff(noVelocity.Position, Vector2d.Left, Fixed64.Half);

        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 2).Should().Be(0);

        context.Physics2D.LastContinuousCollisionIslandCount.Should().Be(0);
        context.Physics2D.LastContinuousCollisionIslandIterationCount.Should().Be(0);
        context.Physics2D.LastContinuousCollisionIslandLimitReached.Should().BeFalse();
        noTime.Position.Should().Be(Vector2d.Right * Fixed64.Half);
        noTime.LinearVelocity.Should().Be(Vector2d.Right * (Fixed64)2);
        noVelocity.Position.Should().Be(new Vector2d(Fixed64.Zero, (Fixed64)4));
        noVelocity.LinearVelocity.Should().Be(Vector2d.Zero);
        var replayHash = context.ComputeReplayHash();
        noTime.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        noVelocity.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        noTime.DiscardContinuousCollisionHandoff();
        noVelocity.DiscardContinuousCollisionHandoff();
        context.ComputeReplayHash().Should().Be(replayHash);
    }

    [Theory]
    // Piecewise target histories resolve the causal relay in four dequeues;
    // only smaller shared budgets discard the terminal continuation.
    [InlineData(5, 4, false)]
    [InlineData(4, 4, false)]
    [InlineData(3, 3, true)]
    public void ContinuousHandoff_WhenRelayReturnsToConsumedBody_ShouldRequeueOrDiscardAtBudget(
        int iterationBudget,
        int expectedIterations,
        bool expectedLimitReached)
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 4;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        SolidBody2D returning = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero,
            immovable: false);
        SolidBody2D middle = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Right * (Fixed64)2,
            immovable: false);
        SolidBody2D opposing = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Right * (Fixed64)4,
            immovable: false);
        returning.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        middle.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        opposing.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        // Perfectly elastic A -> B <- C impacts return the handoff to A after its first dequeue.
        returning.ApplyContinuousCollisionHandoff(
            returning.Position,
            Vector2d.Right * (Fixed64)6,
            Fixed64.One);
        opposing.ApplyContinuousCollisionHandoff(
            opposing.Position,
            Vector2d.Left * (Fixed64)6,
            Fixed64.One);

        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget)
            .Should().Be(expectedIterations);

        context.Physics2D.LastContinuousCollisionIslandCount.Should().Be(1);
        context.Physics2D.LastContinuousCollisionIslandIterationCount.Should().Be(expectedIterations);
        context.Physics2D.LastContinuousCollisionIslandLimitReached.Should().Be(expectedLimitReached);
        // A's final continuation has no hit. Its earlier impact with B still counts.
        returning.LastContinuousCollisionToiIterationCount.Should().Be(1);
        returning.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        var replayHash = context.ComputeReplayHash();
        returning.TryConsumeContinuousCollisionHandoff(
            updateSleepState: false,
            updateColliderState: false).Should().BeFalse();
        returning.DiscardContinuousCollisionHandoff();
        context.ComputeReplayHash().Should().Be(replayHash);

        context.LateSimulate();
        returning.LastContinuousCollisionToiIterationCount.Should().Be(0);
    }

    [Fact]
    public void ContinuousHandoff_WhenKinematicHitFractionRounds_ShouldObserveEqualTimeRecoil()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 32);
        var mover = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * Fixed64.FromFraction(5, 8), immovable: false);
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddLinearImpulse(Vector2d.Right * (Fixed64)8);
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        Fixed64 hitTime = Fixed64.FromFraction(3, 5);
        Fixed64 remaining = context.DeltaTime * (Fixed64.One - hitTime);

        mover.ApplyContinuousCollisionHandoff(mover.Position, Vector2d.Left, remaining).Should().BeTrue();

        mover.GetContinuousCollisionImpactLinearVelocity(hitTime).Should().Be(Vector2d.Left);
    }

    [Fact]
    public void ContinuousHandoff_WhenStruckAcrossStoppedSlide_ShouldRetainTangentialVelocity()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        SolidBody2D mover = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)2, immovable: false);
        SolidBody2D source = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)8, immovable: false);
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.Zero).Should().Be(Vector2d.Zero);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddForce(new Vector2d(4, 4));
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        var impact = mover.Position;
        var tail = mover.GetContinuousCollisionTrajectorySegment(1);
        var remaining = (Fixed64.One - tail.StartFraction) * Fixed64.Half;
        var slide = mover.LinearVelocity.Y;
        slide.Should().BeGreaterThan(Fixed64.Zero);
        var approach = mover.SampleContinuousCollisionLinearVelocity(Fixed64.Zero);
        mover.AddAngularImpulse(Fixed64.One);
        var spin = mover.AngularVelocity;
        spin.Should().NotBe(Fixed64.Zero);
        var before = mover.LinearVelocity;
        source.AddLinearImpulse(Vector2d.Right * (Fixed64)6);

        source.TryApplyContinuousCollisionDynamicResponse(mover, Vector2d.Left,
            impact + Vector2d.Left, impact, Fixed64.One - remaining, remaining).Should().BeTrue();

        mover.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
        mover.LinearVelocity.Y.Should().Be(slide);
        mover.AngularVelocity.Should().Be(spin);
        mover.LinearVelocity.Should().NotBe(approach);
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.Zero).Should().Be(approach);
        var earlier = tail.StartFraction + remaining * Fixed64.Half;
        mover.GetContinuousCollisionImpactLinearVelocity(earlier).Should().Be(before);
        mover.GetContinuousCollisionImpactAngularVelocity(earlier).Should().Be(spin);
        mover.SampleContinuousCollisionAngularVelocity(Fixed64.One).Should().Be(Fixed64.Zero);
        mover.SampleContinuousCollisionLinearVelocity(Fixed64.One).Should().Be(Vector2d.Zero);
        mover.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);

        // A second hit at the same time sees the first response. An earlier
        // replacement must see neither it nor a later change in spin.
        var first = mover.LinearVelocity;
        mover.ApplyContinuousCollisionHandoff(impact, Vector2d.Left, remaining).Should().BeTrue();
        var second = first + Vector2d.Left;
        mover.LinearVelocity.Should().Be(second);
        mover.ApplyContinuousCollisionHandoffState(impact, mover.Rotation, Vector2d.Right, -Fixed64.One,
            remaining * Fixed64.Half).Should().BeTrue();
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.One - remaining).Should().Be(second);
        mover.GetContinuousCollisionImpactAngularVelocity(earlier).Should().Be(spin);
        mover.GetContinuousCollisionImpactAngularVelocity(Fixed64.One).Should().Be(-Fixed64.One);

        mover.ApplyContinuousCollisionHandoff(impact, Vector2d.Left, Fixed64.One - earlier).Should().BeTrue();
        mover.LinearVelocity.Should().Be(before + Vector2d.Left);
        mover.AngularVelocity.Should().Be(spin);
        mover.GetContinuousCollisionImpactLinearVelocity(tail.StartFraction).Should().Be(before);
        mover.ContinuousCollisionTrajectoryCount.Should().Be(2);
    }

    [Theory]
    [InlineData(false, false, false)]
    [InlineData(true, false, false)]
    [InlineData(false, true, false)]
    [InlineData(true, true, false)]
    [InlineData(true, true, true)]
    [InlineData(false, true, true)]
    public void ContinuousHandoff_WhenBodyBudgetIsSpent_ShouldKeepRecoilWithoutUncheckedTravel(
        bool sliding, bool afterStop, bool spinning)
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        SolidBody2D mover = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)2, immovable: false);
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        if (spinning)
            mover.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        mover.AddForce(new Vector2d((Fixed64)4, sliding ? (Fixed64)4 : Fixed64.Zero));
        context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().Be(sliding || spinning);

        // A return at or after the stop must fit in the original approach and stationary tail.
        mover.ContinuousCollisionTrajectoryCount.Should().Be(2);
        var impact = mover.Position;
        var tail = mover.GetContinuousCollisionTrajectorySegment(mover.ContinuousCollisionTrajectoryCount - 1);
        var remaining = Fixed64.One - tail.StartFraction;
        if (afterStop)
        {
            remaining *= Fixed64.Half;
            // A different pose would need a third segment, even without further travel.
            mover.CanApplyContinuousCollisionHandoffState(
                impact + Vector2d.Left, mover.Rotation, remaining, out _).Should().BeFalse();
            mover.CanApplyContinuousCollisionHandoffState(
                impact, mover.Rotation + Fixed64.Half, remaining, out _).Should().BeFalse();
        }

        remaining.Should().BeGreaterThan(Fixed64.Zero);
        mover.ApplyContinuousCollisionHandoff(impact, Vector2d.Left, remaining).Should().BeTrue();
        if (spinning)
        {
            tail.StartRotation.Should().NotBe(Fixed64.Zero);
            tail.AngularVelocity.Should().Be(Fixed64.Zero);
            mover.Rotation.Should().Be(tail.StartRotation);
            mover.SampleContinuousCollisionRotation(Fixed64.One).Should().Be(tail.StartRotation);
            mover.AngularVelocity.Should().Be(Fixed64.One);
        }
        mover.ContinuousCollisionTrajectoryCount.Should().Be(2);
        mover.GetContinuousCollisionTrajectorySegment(1).StartFraction.Should().Be(tail.StartFraction);
        context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 1);

        mover.Position.Should().Be(impact);
        mover.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);
        mover.LinearVelocity.X.Should().Be(-Fixed64.One);
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeTrue();
        mover.HasPendingContinuousMotion.Should().BeFalse();

        // A return that cannot travel must not validate a hypothetical endpoint.
        // On the next frame, the old count must not suppress real travel validation.
        void CheckTail() => mover.ValidateContinuousCollisionHandoffPosition(
            Vector2d.Right * Fixed64.MaxValue, Vector2d.Right, default, remaining, mover.Rotation);
        CheckTail();
        context.Physics2D.BeginContinuousCollisionFrame();
        Assert.Throws<System.OverflowException>(CheckTail);

        context.LateSimulate();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(0);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        mover.Position.X.Should().Be(impact.X - Fixed64.One);
        if (spinning)
            mover.Rotation.Should().NotBe(tail.StartRotation);
    }
}
