using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void ContinuousHandoff_WhenMovementCallbackRequeuesAndThrows_ShouldCloseBatch()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> throwing = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> unread = scenario.CreateSphere(Vector3d.Up * (Fixed64)8);
        DisableGroundQueries(throwing.Body);
        DisableGroundQueries(unread.Body);
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        throwing.Body.ApplyContinuousCollisionHandoff(Vector3d.Zero, Vector3d.Right, Fixed64.Half);
        unread.Body.ApplyContinuousCollisionHandoff(unread.Body.Position3d, Vector3d.Right, Fixed64.Half);
        var expected = new InvalidOperationException("movement callback failure");
        throwing.Body.OnMoved += () =>
        {
            throwing.Body.ApplyContinuousCollisionHandoff(
                throwing.Body.Position3d,
                Vector3d.Right,
                Fixed64.Half);
            throw expected;
        };

        Action process = () => scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 4);

        process.Should().Throw<InvalidOperationException>().Which.Should().BeSameAs(expected);
        scenario.Context.Physics.LastContinuousCollisionIslandCount.Should().Be(1);
        scenario.Context.Physics.LastContinuousCollisionIslandIterationCount.Should().Be(1);
        scenario.Context.Physics.LastContinuousCollisionIslandLimitReached.Should().BeFalse();

        throwing.Body.OnMoved = null;
        scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 4).Should().Be(0);
        throwing.Body.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        unread.Body.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();

        var replayHash = scenario.Context.ComputeReplayHash();
        throwing.Body.DiscardContinuousCollisionHandoff();
        unread.Body.DiscardContinuousCollisionHandoff();
        scenario.Context.ComputeReplayHash().Should().Be(replayHash);
    }

    [Fact]
    public void ContinuousHandoff_WhenQueuedStateIsSupersededByTerminalUpdates_ShouldNotConsumeStaleContinuation()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> noTime = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> noVelocity = scenario.CreateSphere(Vector3d.Up * (Fixed64)4);
        DisableGroundQueries(noTime.Body);
        DisableGroundQueries(noVelocity.Body);
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        noTime.Body.ApplyContinuousCollisionHandoff(Vector3d.Zero, Vector3d.Right, Fixed64.One);
        noTime.Body.ApplyContinuousCollisionHandoff(Vector3d.Right * Fixed64.Half, Vector3d.Right, Fixed64.Zero);
        noVelocity.Body.ApplyContinuousCollisionHandoff(noVelocity.Body.Position3d, Vector3d.Right, Fixed64.One);
        noVelocity.Body.ApplyContinuousCollisionHandoff(noVelocity.Body.Position3d, Vector3d.Left, Fixed64.Half);

        scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 2).Should().Be(0);

        scenario.Context.Physics.LastContinuousCollisionIslandCount.Should().Be(0);
        scenario.Context.Physics.LastContinuousCollisionIslandIterationCount.Should().Be(0);
        scenario.Context.Physics.LastContinuousCollisionIslandLimitReached.Should().BeFalse();
        noTime.Body.Position3d.Should().Be(Vector3d.Right * Fixed64.Half);
        noTime.Body.LinearVelocity.Should().Be(Vector3d.Right * (Fixed64)2);
        noVelocity.Body.Position3d.Should().Be(Vector3d.Up * (Fixed64)4);
        noVelocity.Body.LinearVelocity.Should().Be(Vector3d.Zero);
        var replayHash = scenario.Context.ComputeReplayHash();
        noTime.Body.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        noVelocity.Body.TryConsumeContinuousCollisionHandoff(false, false).Should().BeFalse();
        noTime.Body.DiscardContinuousCollisionHandoff();
        noVelocity.Body.DiscardContinuousCollisionHandoff();
        scenario.Context.ComputeReplayHash().Should().Be(replayHash);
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
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 4;
        scenario.Context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        ScenarioBody<LSSphereCollider> returning = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> middle = scenario.CreateSphere(Vector3d.Right * (Fixed64)2);
        ScenarioBody<LSSphereCollider> opposing = scenario.CreateSphere(Vector3d.Right * (Fixed64)4);
        returning.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        middle.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        opposing.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        DisableGroundQueries(returning.Body);
        DisableGroundQueries(middle.Body);
        DisableGroundQueries(opposing.Body);
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        // Perfectly elastic A -> B <- C impacts return the handoff to A after its first dequeue.
        returning.Body.ApplyContinuousCollisionHandoff(
            returning.Body.Position3d,
            Vector3d.Right * (Fixed64)6,
            Fixed64.One);
        opposing.Body.ApplyContinuousCollisionHandoff(
            opposing.Body.Position3d,
            Vector3d.Left * (Fixed64)6,
            Fixed64.One);

        scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget)
            .Should().Be(expectedIterations);

        scenario.Context.Physics.LastContinuousCollisionIslandCount.Should().Be(1);
        scenario.Context.Physics.LastContinuousCollisionIslandIterationCount.Should().Be(expectedIterations);
        scenario.Context.Physics.LastContinuousCollisionIslandLimitReached.Should().Be(expectedLimitReached);
        // A's final continuation has no hit. Its earlier impact with B still counts.
        returning.Body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        returning.Body.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        var replayHash = scenario.Context.ComputeReplayHash();
        returning.Body.TryConsumeContinuousCollisionHandoff(
            updateSleepState: false,
            updateColliderState: false).Should().BeFalse();
        returning.Body.DiscardContinuousCollisionHandoff();
        scenario.Context.ComputeReplayHash().Should().Be(replayHash);

        scenario.Context.LateSimulate();
        returning.Body.LastContinuousCollisionToiIterationCount.Should().Be(0);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenBodyBudgetIsSpent_ShouldKeepRecoilWithoutUncheckedTravel(bool sliding)
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticWall(scenario, Fixed64.Zero);
        SolidBody mover = scenario.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        DisableGroundQueries(mover);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddForce(new Vector3d((Fixed64)4, Fixed64.Zero, sliding ? (Fixed64)4 : Fixed64.Zero));
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().Be(sliding);

        // A simultaneous return replaces the stopped tail without needing another trajectory slot.
        var impact = mover.Position3d;
        var tail = mover.GetContinuousCollisionTrajectorySegment(mover.ContinuousCollisionTrajectoryCount - 1);
        var remaining = Fixed64.One - tail.StartFraction;
        remaining.Should().BeGreaterThan(Fixed64.Zero);
        mover.ApplyContinuousCollisionHandoff(impact, Vector3d.Left, remaining).Should().BeTrue();
        scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 1);

        mover.Position3d.Should().Be(impact);
        mover.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);
        mover.LinearVelocity.X.Should().Be(-Fixed64.One);
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeTrue();
        mover.HasPendingContinuousMotion.Should().BeFalse();

        // A return that cannot travel must not validate a hypothetical endpoint.
        // On the next frame, the old count must not suppress real travel validation.
        void CheckTail() => mover.ValidateContinuousCollisionHandoffPosition(
            Vector3d.Right * Fixed64.MaxValue, Vector3d.Right, default, remaining, mover.Rotation);
        CheckTail();
        scenario.Context.Physics.BeginContinuousCollisionFrame();
        Assert.Throws<System.OverflowException>(CheckTail);

        scenario.Context.LateSimulate();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(0);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        mover.Position3d.X.Should().Be(impact.X - Fixed64.One);
    }
}
