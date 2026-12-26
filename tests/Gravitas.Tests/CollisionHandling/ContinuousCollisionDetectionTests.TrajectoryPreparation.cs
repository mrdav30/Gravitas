using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using SwiftCollections.Query;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void GroundCallback3D_ShouldIgnoreRetiredEditsAndIntegrateForcesOnce()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        var retired = scene.CreateSphere(new Vector3d(0, 0, 5)).Body;
        var target = scene.CreateSphere(new Vector3d(0, 0, -5)).Body;
        DisableGroundQueries(target);
        var probe = scene.CreateSphere(new Vector3d(0, 2, 0)).Body;
        scene.CreateSphere(Vector3d.Zero, immovable: true);
        int slot = retired.DynamicId;
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
        probe.CheckGround();
        probe.OnGrounded += _ =>
        {
            retired.AddLinearImpulse(new Vector3d(4, 0, 0));
            retired.Deactivate();
            var replacement = scene.CreateSphere(new Vector3d(-5, 0, 5)).Body;
            replacement.DynamicId.Should().Be(slot);
            target.AddLinearImpulse(Vector3d.Right);
            target.AddLinearImpulse(Vector3d.Right);
        };
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;
        target.AddForce(Vector3d.Right);

        context.Simulate();
        context.LateSimulate();

        target.Position3d.Should().Be(new Vector3d(3, 0, -5));
        target.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(target.Position3d);
        var retiredPath = new FixedBoundVolume(new Vector3d(0, 0, 5), new Vector3d(4, 0, 5));
        context.Physics.QueryContinuousCollisionCandidates(retiredPath).Should().BeEmpty();
    }

    [Fact]
    public void GroundCallback3D_AfterMotion_ShouldRefreshLaterTargetsAndKeepTheProbeApproach()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        var probe = scene.CreateSphere(new Vector3d(-1, 2, 0)).Body;
        var target = scene.CreateSphere(new Vector3d(0, 0, 5)).Body;
        DisableGroundQueries(target);
        scene.CreateSphere(Vector3d.Zero, immovable: true);
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
        probe.OnGrounded += grounded =>
        {
            if (!grounded)
                return;

            probe.AddLinearImpulse(Vector3d.Right);
            target.AddLinearImpulse(new Vector3d(4, 0, 0));
        };
        probe.AddLinearImpulse(Vector3d.Right);

        context.Simulate();
        context.LateSimulate();

        probe.IsGrounded.Should().BeTrue();
        probe.SampleContinuousCollisionPosition(Fixed64.Half).X.Should().Be(-Fixed64.Half);
        target.Position3d.Should().Be(new Vector3d(4, 0, 5));
        target.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(target.Position3d);
    }

    [Fact]
    public void GroundCallback3D_RecheckingSupportBeforeMotion_ShouldKeepEarlierMotionAndRefreshTheProbe()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        var earlier = scene.CreateSphere(new Vector3d(-5, 0, -5)).Body;
        earlier.AddLinearImpulse(new Vector3d(4, 0, 0));
        var probe = scene.CreateSphere(new Vector3d(0, 2, 0)).Body;
        scene.CreateSphere(Vector3d.Zero, immovable: true);
        var later = scene.CreateSphere(new Vector3d(0, 2, 5)).Body;
        scene.CreateSphere(new Vector3d(0, 0, 5), immovable: true);
        probe.GroundedDistanceRay = probe.GroundDownDistanceOnAir = (Fixed64)3;
        later.GroundedDistanceRay = later.GroundDownDistanceOnAir = (Fixed64)3;
        probe.CheckGround();
        later.CheckGround();
        later.OnGrounded += _ => probe.GroundedDistanceRay = probe.GroundDownDistanceOnAir = Fixed64.Zero;
        later.GroundedDistanceRay = later.GroundDownDistanceOnAir = Fixed64.Zero;
        probe.OnGrounded += _ =>
        {
            earlier.ResetPosition(new Vector3d(-5, 0, -5));
            probe.AddLinearImpulse(new Vector3d(4, 0, 0));
        };

        context.Simulate();
        context.LateSimulate();

        probe.Position3d.X.Should().Be((Fixed64)4);
        probe.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(probe.Position3d);
        earlier.SampleContinuousCollisionPosition(Fixed64.Half).X.Should().Be((Fixed64)(-3));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void GroundCallback3D_ShouldPublishMotionInEitherOrder(bool targetFirst, bool reset)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        var start = new Vector3d(0, 0, 5);
        var early = targetFirst ? scene.CreateSphere(start).Body : null;
        var probe = scene.CreateSphere(new Vector3d(0, 2, 0)).Body;
        var target = early ?? scene.CreateSphere(start).Body;
        DisableGroundQueries(target);
        scene.CreateSphere(Vector3d.Zero, immovable: true);
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
        probe.CheckGround();
        probe.IsGrounded.Should().BeTrue();
        int calls = 0;
        probe.OnGrounded += grounded =>
        {
            grounded.Should().BeFalse();
            calls++;
            if (reset)
                target.ResetPosition(new Vector3d(0, 0, -5));
            target.AddLinearImpulse(new Vector3d(4, 0, 0));
        };
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;

        context.Simulate();
        calls.Should().Be(0);
        context.LateSimulate();

        calls.Should().Be(1);
        target.Position3d.Should().Be(new Vector3d(4, 0, reset ? -5 : 5));
        var point = new FixedBoundVolume(target.Position3d, target.Position3d);
        context.Physics.QueryContinuousCollisionCandidates(point).Should().Equal(target.DynamicId);
        if (reset)
            context.Physics.QueryContinuousCollisionCandidates(new FixedBoundVolume(start, start)).Should().BeEmpty();
    }

    [Fact]
    public void TrajectorySampling3D_ShouldUseAuthoritativePoseUntilMotionIsPrepared()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Right);
        FixedQuaternion authoredRotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half);
        body.Body.SetRotation(authoredRotation);

        body.Body.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(Vector3d.Right);
        body.Body.SampleContinuousCollisionRotation(Fixed64.Half).Should().Be(authoredRotation);

        body.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        body.Body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        scenario.Context.AdvanceLateSimulateToken();
        body.Body.EnsureContinuousCollisionFramePrepared(scenario.Context.LateSimulateToken);

        body.Body.SampleContinuousCollisionPosition(Fixed64.One).Should().NotBe(Vector3d.Right);
        body.Body.SampleContinuousCollisionRotation(Fixed64.One).Should().NotBe(authoredRotation);
    }

    [Fact]
    public void DirtyCandidateRefreshAndQuery3D_ShouldNotAllocateAfterWarmup()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        body.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Right,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();
        var queryBounds = new FixedBoundVolume(
            Vector3d.Right - Vector3d.One,
            Vector3d.Right + Vector3d.One);

        void RefreshAndQuery()
        {
            scenario.Context.Physics.RefreshContinuousCollisionCandidate(body.Body);
            scenario.Context.Physics.QueryContinuousCollisionCandidates(queryBounds);
        }

        RefreshAndQuery();
        AllocationTestHelper.MeasureSteadyState(RefreshAndQuery)
            .Should()
            .Be(0);
    }

    [Fact]
    public void ClippedTrajectory3D_ShouldHaveStableReplayHashAfterSupersededTailReplacement()
    {
        using PhysicsScenarioBuilder directScenario = CreateCcdScenario();
        using PhysicsScenarioBuilder replacedScenario = CreateCcdScenario();
        directScenario.Context.Environment.MaxSpeed = (Fixed64)100;
        replacedScenario.Context.Environment.MaxSpeed = (Fixed64)100;
        directScenario.Context.Settings.ContinuousCollisionMaxToiIterations = 2;
        replacedScenario.Context.Settings.ContinuousCollisionMaxToiIterations = 2;
        ScenarioBody<LSSphereCollider> direct = directScenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> replaced = replacedScenario.CreateSphere(Vector3d.Zero);
        direct.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)100);
        replaced.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)100);
        directScenario.Context.AdvanceLateSimulateToken();
        replacedScenario.Context.AdvanceLateSimulateToken();
        direct.Body.EnsureContinuousCollisionFramePrepared(
            directScenario.Context.LateSimulateToken);
        replaced.Body.EnsureContinuousCollisionFramePrepared(
            replacedScenario.Context.LateSimulateToken);

        direct.Body.ApplyContinuousCollisionHandoff(
            Vector3d.Right * (Fixed64)25,
            FixedQuaternion.Identity,
            Vector3d.Left * (Fixed64)200,
            Vector3d.Zero,
            Fixed64.FromFraction(3, 4));
        direct.Body.ApplyContinuousCollisionHandoff(
            Vector3d.Left * (Fixed64)25,
            FixedQuaternion.Identity,
            Vector3d.Right * (Fixed64)50,
            Vector3d.Zero,
            Fixed64.Half);
        replaced.Body.ApplyContinuousCollisionHandoff(
            Vector3d.Right * (Fixed64)25,
            FixedQuaternion.Identity,
            Vector3d.Left * (Fixed64)200,
            Vector3d.Zero,
            Fixed64.FromFraction(3, 4));
        replaced.Body.ApplyContinuousCollisionHandoff(
            Vector3d.Right * (Fixed64)25,
            FixedQuaternion.Identity,
            Vector3d.Left * (Fixed64)200,
            Vector3d.Zero,
            Fixed64.FromFraction(1, 4));
        replaced.Body.ApplyContinuousCollisionHandoff(
            Vector3d.Left * (Fixed64)25,
            FixedQuaternion.Identity,
            Vector3d.Right * (Fixed64)50,
            Vector3d.Zero,
            Fixed64.Half);

        direct.Body.ContinuousCollisionTrajectoryCount.Should().Be(3);
        replaced.Body.ContinuousCollisionTrajectoryCount.Should().Be(3);
        directScenario.Context.ComputeReplayHash(
                GravitasReplayHashMode.Authoritative)
            .Should()
            .Be(replacedScenario.Context.ComputeReplayHash(
                GravitasReplayHashMode.Authoritative));
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(1)]
    public void StaticDeflection3D_ShouldExposeRedirectedMotionToLaterMovers(int firstSign)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        // The original lanes are four units apart. Only the redirected paths meet.
        var first = CreateDeflectedMover(scene, firstSign);
        var second = CreateDeflectedMover(scene, -firstSign);
        context.Simulate();
        context.LateSimulate();

        var lower = firstSign < 0 ? first : second;
        var upper = firstSign < 0 ? second : first;
        (upper.Position3d.Z - lower.Position3d.Z).Should().BeGreaterThanOrEqualTo(Fixed64.Half);
        lower.LinearVelocity.Z.Should().BeLessThan(Fixed64.Zero);
        upper.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
        lower.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        upper.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void StaticDeflection3D_ShouldReplacePreparedFutureOnce(bool kinematic, bool capped)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        if (capped)
            context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var mover = CreateDeflectedMover(scene, -1, kinematic);

        context.Simulate();
        context.LateSimulate();

        mover.LastContinuousCollisionToiIterationLimitReached.Should().Be(capped);
        mover.LinearVelocity.Z.Should().BeGreaterThan(Fixed64.Zero);
        if (capped)
            mover.Position3d.Z.Should().Be((Fixed64)(-2));
        else
            mover.Position3d.Z.Should().BeGreaterThan(Fixed64.Half);

        var point = new FixedBoundVolume(mover.Position3d, mover.Position3d);
        context.Physics.QueryContinuousCollisionCandidates(point).Should().Equal(mover.DynamicId);
        var oldEnd = new Vector3d(6, 0, -2);
        context.Physics.QueryContinuousCollisionCandidates(new FixedBoundVolume(oldEnd, oldEnd))
            .Should().BeEmpty();
    }

    private static SolidBody CreateDeflectedMover(PhysicsScenarioBuilder scene, int sign, bool kinematic = false)
    {
        scene.CreateBody(new LSSphereCollider { Radius = Fixed64.One },
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, (Fixed64)(3 * sign)),
            FixedQuaternion.Identity, immovable: !kinematic, isKinematic: kinematic);
        var body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.Quarter },
            new Vector3d(-2, 0, 2 * sign), FixedQuaternion.Identity).Body;
        DisableGroundQueries(body);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddLinearImpulse(new Vector3d(8, 0, 0));
        return body;
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void MovementCallback3D_ShouldPublishTheActualPath(bool reset, bool blocked)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        var trigger = scene.CreateSphere(new Vector3d(0, 0, 4)).Body;
        var mover = scene.CreateSphere(Vector3d.Zero).Body;
        DisableGroundQueries(trigger);
        DisableGroundQueries(mover);
        if (blocked)
            scene.CreateSphere(new Vector3d(4, 0, reset ? 8 : 0), immovable: true);
        trigger.OnMoved += () =>
        {
            if (reset)
                mover.ResetPosition(new Vector3d(0, 0, 8));
            mover.AddLinearImpulse(new Vector3d(8, 0, 0));
        };
        trigger.AddLinearImpulse(Vector3d.Right);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;

        context.Simulate();
        context.LateSimulate();

        mover.Position3d.X.Should().Be((Fixed64)(blocked ? 3 : 8));
        mover.LinearVelocity.Should().Be(Vector3d.Right * (Fixed64)(blocked ? 0 : 8));
        var point = new FixedBoundVolume(mover.Position3d, mover.Position3d);
        context.Physics.QueryContinuousCollisionCandidates(point).Should().Equal(mover.DynamicId);
    }

    [Fact]
    public void DirtyTrajectory3D_ShouldShadowPreparedFutureInPureAndMixedQueries()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Environment.MaxSpeed = (Fixed64)100;
        scenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        body.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)100);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        Vector3d impactPosition = Vector3d.Right * (Fixed64)25;

        body.Body.ApplyContinuousCollisionHandoff(
                impactPosition,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.FromFraction(3, 4))
            .Should()
            .BeTrue();

        var impactBounds = new FixedBoundVolume(
            impactPosition - Vector3d.One,
            impactPosition + Vector3d.One);
        var supersededBounds = new FixedBoundVolume(
            Vector3d.Right * (Fixed64)99 - Vector3d.One,
            Vector3d.Right * (Fixed64)101 + Vector3d.One);

        scenario.Context.Physics.QueryContinuousCollisionCandidates(impactBounds)
            .Contains(body.Body.DynamicId)
            .Should()
            .BeTrue();
        scenario.Context.Physics.QueryContinuousCollisionCandidates(supersededBounds)
            .Contains(body.Body.DynamicId)
            .Should()
            .BeFalse();
    }

    [Fact]
    public void HandoffTrajectory3D_ShouldClipPreparedFutureForStopAndReverse()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Environment.MaxSpeed = (Fixed64)100;
        ScenarioBody<LSSphereCollider> stopped = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> reversed = scenario.CreateSphere(Vector3d.Zero);
        Vector3d preparedVelocity = Vector3d.Right * (Fixed64)100;
        stopped.Body.ApplyCollisionLinearVelocityDelta(preparedVelocity);
        reversed.Body.ApplyCollisionLinearVelocityDelta(preparedVelocity);
        scenario.Context.AdvanceLateSimulateToken();
        stopped.Body.EnsureContinuousCollisionFramePrepared(scenario.Context.LateSimulateToken);
        reversed.Body.EnsureContinuousCollisionFramePrepared(scenario.Context.LateSimulateToken);
        Fixed64 impactFraction = Fixed64.FromFraction(1, 4);
        Fixed64 remainingTime = Fixed64.One - impactFraction;
        Vector3d impactPosition = Vector3d.Right * (Fixed64)25;

        stopped.Body.ApplyContinuousCollisionHandoff(
                impactPosition,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                remainingTime)
            .Should()
            .BeTrue();
        reversed.Body.ApplyContinuousCollisionHandoff(
                impactPosition,
                FixedQuaternion.Identity,
                -preparedVelocity,
                Vector3d.Zero,
                remainingTime)
            .Should()
            .BeTrue();

        stopped.Body.SampleContinuousCollisionPosition(Fixed64.FromFraction(1, 8))
            .Should()
            .Be(Vector3d.Right * Fixed64.FromFraction(25, 2));
        stopped.Body.SampleContinuousCollisionPosition(impactFraction)
            .Should()
            .Be(impactPosition);
        stopped.Body.SampleContinuousCollisionPosition(Fixed64.FromFraction(5, 8))
            .Should()
            .Be(impactPosition);
        reversed.Body.SampleContinuousCollisionPosition(Fixed64.FromFraction(1, 8))
            .Should()
            .Be(Vector3d.Right * Fixed64.FromFraction(25, 2));
        reversed.Body.SampleContinuousCollisionPosition(impactFraction)
            .Should()
            .Be(impactPosition);
        reversed.Body.SampleContinuousCollisionPosition(Fixed64.FromFraction(5, 8))
            .Should()
            .Be(Vector3d.Left * Fixed64.FromFraction(25, 2));

        stopped.Body.TryResolveContinuousCollisionMotionBound(
                impactFraction,
                Fixed64.One,
                Fixed64.Zero,
                out Fixed64 stoppedMotionBound)
            .Should()
            .BeTrue();
        reversed.Body.TryResolveContinuousCollisionMotionBound(
                impactFraction,
                Fixed64.One,
                Fixed64.Zero,
                out Fixed64 reversedMotionBound)
            .Should()
            .BeTrue();
        ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                Vector3d.Zero,
                Fixed64.Zero,
                Fixed64.Zero,
                Fixed64.One,
                out Fixed64 expectedStoppedMotionBound)
            .Should()
            .BeTrue();
        ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                Vector3d.Left * (Fixed64)75,
                Fixed64.Zero,
                Fixed64.Zero,
                Fixed64.One,
                out Fixed64 expectedReversedMotionBound)
            .Should()
            .BeTrue();
        stoppedMotionBound.Should().Be(expectedStoppedMotionBound);
        reversedMotionBound.Should().Be(expectedReversedMotionBound);

        FixedBoundVolume stoppedBounds =
            stopped.Body.ResolveContinuousCollisionTrajectoryBounds(Fixed64.Zero);
        FixedBoundVolume reversedBounds =
            reversed.Body.ResolveContinuousCollisionTrajectoryBounds(Fixed64.Zero);
        stoppedBounds.Min.X.Should().Be(Fixed64.Zero);
        stoppedBounds.Max.X.Should().Be((Fixed64)25);
        reversedBounds.Min.X.Should().Be((Fixed64)(-50));
        reversedBounds.Max.X.Should().Be((Fixed64)25);
    }

    [Fact]
    public void DirtyCandidateReservations3D_ShouldScaleWithRegisteredBodyCount()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 4;
        var bodies = new SolidBody[12];
        for (int i = 0; i < bodies.Length; i++)
        {
            bodies[i] = scenario.CreateSphere(Vector3d.Right * (Fixed64)(i * 4)).Body;
        }

        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();

        for (int i = 0; i < bodies.Length; i += 2)
        {
            scenario.Context.Physics.TryReserveContinuousCollisionCandidateRefresh(
                    bodies[i],
                    bodies[i + 1])
                .Should()
                .BeTrue();
        }
    }

    [Fact]
    public void FrozenAxisHandoff3D_ShouldPublishProjectedColliderAndCandidateBounds()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> mover = scenario.CreateSphere(Vector3d.Zero);
        mover.Body.FreezeAxes = BodyFreezeAxes3D.PositionX;
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        Vector3d rawImpactPosition = new((Fixed64)2, (Fixed64)3, (Fixed64)4);
        Vector3d projectedImpactPosition = new(Fixed64.Zero, (Fixed64)3, (Fixed64)4);

        mover.Body.ApplyContinuousCollisionHandoff(
                rawImpactPosition,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        mover.Body.Position3d.Should().Be(projectedImpactPosition);
        mover.Collider.Center.Should().Be(projectedImpactPosition);
        mover.Body.SampleContinuousCollisionPosition(Fixed64.Half)
            .Should()
            .Be(projectedImpactPosition);
        var rawImpactBounds = new FixedBoundVolume(
            rawImpactPosition - Vector3d.One * Fixed64.FromFraction(1, 10),
            rawImpactPosition + Vector3d.One * Fixed64.FromFraction(1, 10));
        scenario.Context.Physics.QueryContinuousCollisionCandidates(rawImpactBounds)
            .Should()
            .NotContain(mover.Body.DynamicId);
    }

    [Fact]
    public void Handoff3D_WhenRequestedPoseCannotPublishCollider_ShouldRemainAtomic()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        var collider = new LSSphereCollider
        {
            LocalOffset = Vector3d.Right
        };
        ScenarioBody<LSSphereCollider> mover = scenario.CreateBody(
            collider,
            Vector3d.Zero,
            FixedQuaternion.Identity);
        Vector3d originalCenter = collider.Center;
        var originalBounds = collider.Bounds;

        mover.Body.ApplyContinuousCollisionHandoff(
                new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero),
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeFalse();

        mover.Body.Position3d.Should().Be(Vector3d.Zero);
        collider.Center.Should().Be(originalCenter);
        collider.Bounds.Should().Be(originalBounds);
    }

    [Fact]
    public void ProxyRadius3D_WhenPublishedPoseLeadsBody_ShouldRemainCanonicalForOffsetCompound()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        var collider = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Right))
        {
            LocalOffset = Vector3d.Right * (Fixed64)3
        };
        ScenarioBody<LSCompoundCollider> mover = scenario.CreateBody(
            collider,
            Vector3d.Zero,
            FixedQuaternion.Identity);
        Fixed64 expectedRadius = mover.Body.ResolveContinuousCollisionProxyRadius();
        expectedRadius.Should().BeInRange(Fixed64.FromFraction(9, 2),
            Fixed64.FromFraction(9, 2) + Fixed64.FromRaw(2));
        mover.Body.ResolveContinuousCollisionProxyRadius()
            .Should()
            .Be(expectedRadius);

        collider.TryPrepareBodyPose(
                Vector3d.Right * (Fixed64)10,
                FixedQuaternion.Identity)
            .Should()
            .BeTrue();
        collider.PublishPreparedBodyPose();

        mover.Body.Position3d.Should().Be(Vector3d.Zero);
        collider.Center.Should().Be(Vector3d.Right * (Fixed64)13);
        mover.Body.ResolveContinuousCollisionProxyRadius()
            .Should()
            .Be(expectedRadius);
    }

    [Fact]
    public void DirtyCandidateIndex3D_WhenDynamicIdIsReused_ShouldDiscardRetiredBounds()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> original = scenario.CreateSphere(Vector3d.Zero);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        Vector3d retiredExcursion = Vector3d.Right * (Fixed64)10;
        original.Body.ApplyContinuousCollisionHandoff(
                retiredExcursion,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();
        int reusedId = original.Body.DynamicId;

        original.Body.Deactivate();
        ScenarioBody<LSSphereCollider> replacement = scenario.CreateSphere(Vector3d.Up * (Fixed64)10);
        replacement.Body.DynamicId.Should().Be(reusedId);
        var retiredBounds = new FixedBoundVolume(
            retiredExcursion - Vector3d.One,
            retiredExcursion + Vector3d.One);

        scenario.Context.Physics.QueryContinuousCollisionCandidates(retiredBounds)
            .Should()
            .NotContain(replacement.Body.DynamicId);
    }

    [Fact]
    public void PreparedKinematicTrajectory3D_ShouldConsumeCapturedHostEndpoint()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> mover = scenario.CreateSphere(
            Vector3d.Zero,
            isKinematic: true);
        Vector3d capturedPosition = new(Fixed64.One, Fixed64.Two, (Fixed64)3);
        FixedQuaternion capturedRotation = PhysicsScenarioBuilder.Yaw(45);
        mover.Body.Agent.Transform.LocalPosition = capturedPosition;
        mover.Body.Agent.Transform.LocalRotation = capturedRotation;

        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        mover.Body.Agent.Transform.LocalPosition = new Vector3d((Fixed64)4, (Fixed64)5, (Fixed64)6);
        mover.Body.Agent.Transform.LocalRotation = PhysicsScenarioBuilder.Yaw(90);

        scenario.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: true)
            .Should()
            .BeTrue();

        mover.Body.Position3d.Should().Be(capturedPosition);
        mover.Body.Rotation.Should().Be(capturedRotation);
        mover.Body.Agent.Transform.LocalPosition.Should().Be(capturedPosition);
        mover.Body.Agent.Transform.LocalRotation.Should().Be(capturedRotation);
    }

    [Fact]
    public void HandoffTrajectory3D_ShouldRetainIncreasingExcursionsAndReplaceEqualOrEarlierTail()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Environment.MaxSpeed = (Fixed64)100;
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 2;
        ScenarioBody<LSSphereCollider> mover = scenario.CreateSphere(Vector3d.Zero);
        mover.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)100);
        scenario.Context.AdvanceLateSimulateToken();
        mover.Body.EnsureContinuousCollisionFramePrepared(scenario.Context.LateSimulateToken);

        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Right * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Left * (Fixed64)200,
                Vector3d.Zero,
                Fixed64.FromFraction(3, 4))
            .Should()
            .BeTrue();
        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Left * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Right * (Fixed64)50,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(3);
        mover.Body.SampleContinuousCollisionPosition(Fixed64.FromFraction(1, 4))
            .Should()
            .Be(Vector3d.Right * (Fixed64)25);
        mover.Body.SampleContinuousCollisionPosition(Fixed64.Half)
            .Should()
            .Be(Vector3d.Left * (Fixed64)25);
        mover.Body.ResolveContinuousCollisionTrajectoryBounds(Fixed64.Zero).Min.X
            .Should()
            .Be((Fixed64)(-25));
        mover.Body.ResolveContinuousCollisionTrajectoryBounds(Fixed64.Zero).Max.X
            .Should()
            .Be((Fixed64)25);
        mover.Body.TryResolveContinuousCollisionMotionBound(
                Fixed64.Zero,
                Fixed64.One,
                Fixed64.Zero,
                out Fixed64 motionBound)
            .Should()
            .BeTrue();
        ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                Vector3d.Right * (Fixed64)25,
                Fixed64.Zero,
                Fixed64.Zero,
                Fixed64.One,
                out Fixed64 excursionMotionBound)
            .Should()
            .BeTrue();
        ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                Vector3d.Left * (Fixed64)50,
                Fixed64.Zero,
                Fixed64.Zero,
                Fixed64.One,
                out Fixed64 returnMotionBound)
            .Should()
            .BeTrue();
        motionBound.Should().Be(excursionMotionBound * Fixed64.Two + returnMotionBound);

        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Left * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(3);
        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Right * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.FromFraction(3, 4))
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(2);
        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Right * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.FromFraction(3, 4))
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(2);
        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Right * (Fixed64)25,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.Zero)
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(2);
        mover.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Zero,
                FixedQuaternion.Identity,
                Vector3d.Zero,
                Vector3d.Zero,
                Fixed64.One)
            .Should()
            .BeTrue();
        mover.Body.ContinuousCollisionTrajectoryCount.Should().Be(1);
        mover.Body.SampleContinuousCollisionPosition(Fixed64.One)
            .Should()
            .Be(Vector3d.Zero);
    }

    [Fact]
    public void SubthresholdHandoffVelocity3D_ShouldPublishStationaryTrajectory()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> mover = scenario.CreateSphere(Vector3d.Zero);
        scenario.Context.AdvanceLateSimulateToken();
        mover.Body.EnsureContinuousCollisionFramePrepared(scenario.Context.LateSimulateToken);
        Vector3d impactPosition = Vector3d.Right;

        mover.Body.ApplyContinuousCollisionHandoff(
            impactPosition,
            Vector3d.Right * Fixed64.FromRaw(2),
            Fixed64.Half);

        mover.Body.SampleContinuousCollisionPosition(Fixed64.One)
            .Should()
            .Be(impactPosition);
    }
}
