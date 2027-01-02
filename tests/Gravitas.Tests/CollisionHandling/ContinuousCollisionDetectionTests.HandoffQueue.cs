using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks spatial handoff queue ownership, receiver budgets and movement notifications.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenSpentReceiverIsRewound_ShouldReportOnlyLiveCorrections(bool retire)
    {
        using var scene = CreateCcdScenario();
        scene.Context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticWall(scene, Fixed64.Zero);
        var receiver = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        var source = scene.CreateSphere(new Vector3d(-5, 0, 0)).Body;
        DisableGroundQueries(receiver);
        DisableGroundQueries(source);
        receiver.ContinuousCollisionMode = source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        int reports = 0;
        Vector3d reported = default;
        Vector3d sourceAtReport = default;
        receiver.OnMoved += () =>
        {
            reported = receiver.Position3d;
            // Start the later source only after the receiver has reached the wall.
            if (++reports == 1)
                source.AddLinearImpulse(new Vector3d(8, 0, 0));
            else
                sourceAtReport = source.Position3d;
        };
        if (retire)
            source.OnMoved += receiver.Deactivate;
        receiver.AddLinearImpulse(new Vector3d(4, 0, 0));

        scene.Context.LateSimulate();

        scene.Context.Physics.LastContinuousCollisionIslandIterationCount.Should().Be(0);
        if (retire)
        {
            receiver.Active.Should().BeFalse();
            reports.Should().Be(1);
            return;
        }
        receiver.LastContinuousCollisionToiIterationLimitReached.Should().BeTrue();
        receiver.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(new Vector3d(-2, 0, 0));
        reports.Should().Be(2);
        sourceAtReport.Should().Be(source.SampleContinuousCollisionPosition(Fixed64.One));
        sourceAtReport.X.Should().BeGreaterThan((Fixed64)(-4));
        reported.Should().Be(receiver.SampleContinuousCollisionPosition(Fixed64.One));
    }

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

    [Fact]
    public void ContinuousHandoff_WhenKinematicHitFractionRounds_ShouldObserveEqualTimeRecoil()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        var context = scenario.Context;
        context.SetFrameRate(32);
        CreateStaticWall(scenario, Fixed64.Zero);
        var mover = scenario.CreateSphere(Vector3d.Left * Fixed64.FromFraction(5, 8)).Body;
        DisableGroundQueries(mover);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddLinearImpulse(Vector3d.Right * (Fixed64)8);
        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        Fixed64 hitTime = Fixed64.FromFraction(3, 5);
        Fixed64 remaining = context.DeltaTime * (Fixed64.One - hitTime);

        mover.ApplyContinuousCollisionHandoff(mover.Position3d, Vector3d.Left, remaining).Should().BeTrue();

        mover.GetContinuousCollisionImpactLinearVelocity(hitTime).Should().Be(Vector3d.Left);
    }

    [Fact]
    public void ContinuousHandoff_WhenStruckAcrossStoppedSlide_ShouldRetainTangentialVelocity()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticWall(scenario, Fixed64.Zero);
        SolidBody mover = scenario.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        SolidBody source = scenario.CreateSphere(Vector3d.Left * (Fixed64)8).Body;
        DisableGroundQueries(mover);
        DisableGroundQueries(source);
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.Zero).Should().Be(Vector3d.Zero);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddForce(new Vector3d(4, 0, 4));
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        var impact = mover.Position3d;
        var tail = mover.GetContinuousCollisionTrajectorySegment(1);
        var remaining = (Fixed64.One - tail.StartFraction) * Fixed64.Half;
        var slide = mover.LinearVelocity.Z;
        slide.Should().BeGreaterThan(Fixed64.Zero);
        var approach = mover.SampleContinuousCollisionLinearVelocity(Fixed64.Zero);
        mover.AddAngularImpulse(Vector3d.Up);
        var spin = mover.AngularVelocity;
        spin.Should().NotBe(Vector3d.Zero);
        var before = mover.LinearVelocity;
        source.AddLinearImpulse(Vector3d.Right * (Fixed64)6);

        source.TryApplyContinuousCollisionDynamicResponse(mover, Vector3d.Left,
            impact + Vector3d.Left, impact, Fixed64.One - remaining, remaining).Should().BeTrue();

        mover.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
        mover.LinearVelocity.Z.Should().Be(slide);
        mover.AngularVelocity.Should().Be(spin);
        mover.LinearVelocity.Should().NotBe(approach);
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.Zero).Should().Be(approach);
        var earlier = tail.StartFraction + remaining * Fixed64.Half;
        mover.GetContinuousCollisionImpactLinearVelocity(earlier).Should().Be(before);
        mover.GetContinuousCollisionImpactAngularVelocity(earlier).Should().Be(spin);
        mover.SampleContinuousCollisionAngularVelocity(Fixed64.One).Should().Be(Vector3d.Zero);
        mover.SampleContinuousCollisionLinearVelocity(Fixed64.One).Should().Be(Vector3d.Zero);
        mover.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(impact);

        // A second hit at the same time sees the first response. An earlier
        // replacement must see neither it nor a later change in spin.
        var first = mover.LinearVelocity;
        mover.ApplyContinuousCollisionHandoff(impact, Vector3d.Left, remaining).Should().BeTrue();
        var second = first + Vector3d.Left;
        mover.LinearVelocity.Should().Be(second);
        mover.ApplyContinuousCollisionHandoff(impact, mover.Rotation, Vector3d.Right, -Vector3d.Up,
            remaining * Fixed64.Half).Should().BeTrue();
        mover.GetContinuousCollisionImpactLinearVelocity(Fixed64.One - remaining).Should().Be(second);
        mover.GetContinuousCollisionImpactAngularVelocity(earlier).Should().Be(spin);
        mover.GetContinuousCollisionImpactAngularVelocity(Fixed64.One).Should().Be(-Vector3d.Up);

        mover.ApplyContinuousCollisionHandoff(impact, Vector3d.Left, Fixed64.One - earlier).Should().BeTrue();
        mover.LinearVelocity.Should().Be(before + Vector3d.Left);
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
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 1;
        CreateStaticWall(scenario, Fixed64.Zero);
        SolidBody mover = scenario.CreateSphere(Vector3d.Left * (Fixed64)2).Body;
        DisableGroundQueries(mover);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        if (spinning)
            mover.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        mover.AddForce(new Vector3d((Fixed64)4, Fixed64.Zero, sliding ? (Fixed64)4 : Fixed64.Zero));
        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        mover.LastContinuousCollisionToiIterationCount.Should().Be(1);
        mover.LastContinuousCollisionToiIterationLimitReached.Should().Be(sliding || spinning);

        // A return at or after the stop must fit in the original approach and stationary tail.
        mover.ContinuousCollisionTrajectoryCount.Should().Be(2);
        var impact = mover.Position3d;
        var tail = mover.GetContinuousCollisionTrajectorySegment(mover.ContinuousCollisionTrajectoryCount - 1);
        var remaining = Fixed64.One - tail.StartFraction;
        if (afterStop)
        {
            remaining *= Fixed64.Half;
            // A different pose would need a third segment, even without further travel.
            mover.CanApplyContinuousCollisionHandoff(
                impact + Vector3d.Left, mover.Rotation, remaining, out _).Should().BeFalse();
            mover.CanApplyContinuousCollisionHandoff(
                impact, FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half), remaining, out _).Should().BeFalse();
        }

        remaining.Should().BeGreaterThan(Fixed64.Zero);
        int callbacks = 0;
        mover.OnMoved += () => callbacks++;
        mover.ApplyContinuousCollisionHandoff(impact, Vector3d.Left, remaining).Should().BeTrue();
        if (spinning)
        {
            tail.StartRotation.Should().NotBe(FixedQuaternion.Identity);
            tail.AngularVelocity.Should().Be(Vector3d.Zero);
            mover.Rotation.Should().Be(tail.StartRotation);
            mover.SampleContinuousCollisionRotation(Fixed64.One).Should().Be(tail.StartRotation);
            mover.AngularVelocity.Should().Be(Vector3d.Up);
        }
        mover.ContinuousCollisionTrajectoryCount.Should().Be(2);
        mover.GetContinuousCollisionTrajectorySegment(1).StartFraction.Should().Be(tail.StartFraction);
        scenario.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 1);
        scenario.Context.Physics.CompleteLateSimulatePhysicsStep();
        callbacks.Should().Be(0);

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
        if (spinning)
            mover.Rotation.Should().NotBe(tail.StartRotation);
    }
}
