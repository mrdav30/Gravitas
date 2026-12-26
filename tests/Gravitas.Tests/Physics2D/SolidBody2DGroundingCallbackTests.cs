using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class SolidBody2DGroundingTests
{
    [Fact]
    public void GroundCallback2D_RecheckingSupportBeforeMotion_ShouldKeepEarlierMotionAndRefreshTheProbe()
    {
        using var context = CreateContext(frameRate: 1);
        context.Environment.Gravity = context.Environment.MinSpeed = Fixed64.Zero;
        context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var earlier = CreateCircle(context, new Vector2d(-5, 6));
        earlier.AddLinearImpulse(new Vector2d(4, 0));
        var probe = CreateSelectionProbe(context, GroundProbeMode2D.Ray, new Vector2d(0, 2));
        var later = CreateSelectionProbe(context, GroundProbeMode2D.Ray, new Vector2d(-4, 2));
        CreateStaticFloor(context, size: new Vector2d(16, 1));
        probe.CheckGround();
        later.CheckGround();
        later.OnGrounded += _ => probe.GroundedDistanceRay = probe.GroundDownDistanceOnAir = Fixed64.Zero;
        later.GroundDownDistanceOnAir = later.GroundedDistanceRay = Fixed64.Zero;
        probe.OnGrounded += _ =>
        {
            earlier.ResetPosition(new Vector2d(-5, 6));
            probe.AddLinearImpulse(new Vector2d(4, 0));
        };

        context.Simulate();
        context.LateSimulate();

        probe.Position.X.Should().Be((Fixed64)4);
        probe.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(probe.Position);
        earlier.SampleContinuousCollisionPosition(Fixed64.Half).X.Should().Be((Fixed64)(-3));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void GroundCallback2D_ShouldPublishMotionInEitherOrder(bool targetFirst, bool reset)
    {
        using var context = CreateContext(frameRate: 1);
        context.Environment.Gravity = context.Environment.MinSpeed = Fixed64.Zero;
        context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var start = new Vector2d(0, 5);
        var early = targetFirst ? CreateCircle(context, start) : null;
        var probe = CreateSelectionProbe(context, GroundProbeMode2D.Ray, new Vector2d(0, 2));
        var target = early ?? CreateCircle(context, start);
        CreateStaticFloor(context);
        probe.CheckGround();
        probe.IsGrounded.Should().BeTrue();
        int calls = 0;
        probe.OnGrounded += grounded =>
        {
            grounded.Should().BeFalse();
            calls++;
            if (reset)
                target.ResetPosition(new Vector2d(0, 7));
            target.AddLinearImpulse(new Vector2d(4, 0));
        };
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;

        context.Simulate();
        calls.Should().Be(0);
        context.LateSimulate();

        calls.Should().Be(1);
        target.Position.Should().Be(new Vector2d(4, reset ? 7 : 5));
        var point = DynamicCcdCandidateIndex2D.CreateBoundsBetween(target.Position, target.Position, Fixed64.Zero);
        context.Physics2D.QueryPlanarContinuousCollisionCandidates(point).Should().Equal(target.DynamicId);
        if (reset)
        {
            var old = DynamicCcdCandidateIndex2D.CreateBoundsBetween(start, start, Fixed64.Zero);
            context.Physics2D.QueryPlanarContinuousCollisionCandidates(old).Should().BeEmpty();
        }
    }

    [Theory]
    [InlineData(GroundProbeMode2D.Ray)]
    [InlineData(GroundProbeMode2D.SweptCircle)]
    public void QueryProbe_WhenCallbackMakesSupportTrigger_ShouldClearPublishedSupport(GroundProbeMode2D mode)
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateSelectionProbe(context, mode, new Vector2d(0, 2));
        LSAABBoxCollider2D support = CreateStaticFloor(context);
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (grounded)
                support.IsTrigger = true;
        };

        body.CheckGround();

        events.Should().Be("true;false;");
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
    }

    [Theory]
    [InlineData(GroundProbeMode2D.Ray)]
    [InlineData(GroundProbeMode2D.SweptCircle)]
    public void QueryProbe_WhenCallbackTightensPolicy_ShouldRejectPublishedSupport(GroundProbeMode2D mode)
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateSelectionProbe(context, mode, new Vector2d(0, 2));
        body.GroundMinNormalDot = Fixed64.Half;
        body.GroundUpDirection = Vector2d.One;
        CreateStaticFloor(context);
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (grounded)
                body.GroundMinNormalDot = Fixed64.One;
        };

        body.CheckGround();

        events.Should().Be("true;false;");
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
    }

    [Fact]
    public void FullStep_WhenEarlierGroundedCallbackChangesLaterPolicy_ShouldDiscardCollectedContact()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D first = CreateCircle(context, new Vector2d(Fixed64.Zero, Fixed64.FromFraction(3, 4)));
        SolidBody2D later = CreateCircle(context, new Vector2d((Fixed64)4, Fixed64.FromFraction(3, 4)));
        CreateStaticFloor(context, size: new Vector2d(16, 1));
        int laterGroundedCallbacks = 0;
        first.OnGrounded += grounded =>
        {
            if (grounded)
                later.GroundUpDirection = Vector2d.Right;
        };
        later.OnGrounded += grounded =>
        {
            if (grounded)
                laterGroundedCallbacks++;
        };

        Step(context);

        first.IsGrounded.Should().BeTrue();
        later.IsGrounded.Should().BeFalse();
        later.HasGroundPoint.Should().BeFalse();
        laterGroundedCallbacks.Should().Be(0);
    }

    [Theory]
    [InlineData(GroundProbeMode2D.Ray)]
    [InlineData(GroundProbeMode2D.SweptCircle)]
    public void QueryProbe_WhenSupportRebindsInGroundedCallback_ShouldRejectOldLifetime(GroundProbeMode2D mode)
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, new Vector2d(Fixed64.Zero, Fixed64.One));
        LSAABBoxCollider2D support = CreateStaticFloor(
            context,
            Vector2d.Zero,
            new Vector2d((Fixed64)2, Fixed64.One));
        body.GroundProbeMode = mode;
        body.GroundProbeRadius = Fixed64.Half;
        body.GroundDownDistanceOnAir = Fixed64.One;
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
                return;

            support.Deactivate();
            ReinitializeStaticFloor(context, support, new Vector2d((Fixed64)16, Fixed64.Zero));
        };

        body.CheckGround();

        events.Should().Be("true;false;");
        support.IsActive.Should().BeTrue();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
        body.GroundNormal.Should().Be(Vector2d.Zero);
    }

    [Fact]
    public void ClearManualGrounding_WhenCallbackReestablishesGround_ShouldPreserveCallbackState()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        Vector2d replacementPoint = new(Fixed64.One, Fixed64.Half);
        Vector2d replacementNormal = new(Fixed64.One, Fixed64.One);
        body.SetManualGrounding(Vector2d.Zero, Up);
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
                body.SetManualGrounding(replacementPoint, replacementNormal);
        };

        body.ClearManualGrounding();

        events.Should().Be("false;true;");
        body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(replacementPoint);
        body.GroundNormal.Should().Be(replacementNormal.Normalized);
    }

    [Fact]
    public void CheckGround_WhenCallbackReestablishesAutomaticGround_ShouldPreserveCallbackState()
    {
        using GravitasWorldContext context = CreateContext();
        CreateStaticFloor(context, layer: new PhysicsLayer(1));
        context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        SolidBody2D body = CreateCircle(context, new Vector2d(Fixed64.Zero, Fixed64.One));
        Vector2d expectedPoint = body.GroundPoint;
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
            {
                body.GroundedDistanceRay = (Fixed64)2;
                body.UseAutomaticGrounding();
            }
        };
        body.GroundedDistanceRay = Fixed64.Zero;

        body.CheckGround();

        events.Should().Be("false;true;");
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(expectedPoint);
        body.GroundNormal.Should().Be(Up);
    }

    [Fact]
    public void GroundingCallbacks_WhenBodiesDeactivate_ShouldFinishTheCapturedRefreshSet()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D first = CreateCircle(context, Vector2d.Zero);
        SolidBody2D survivor = CreateCircle(context, new Vector2d((Fixed64)8, Fixed64.Zero));
        SolidBody2D deactivatedOther = CreateCircle(context, new Vector2d((Fixed64)16, Fixed64.Zero));
        DisableProbeFallback(first);
        DisableProbeFallback(survivor);
        DisableProbeFallback(deactivatedOther);
        CreateStaticFloor(context, new Vector2d(Fixed64.Zero, -Fixed64.Half), new Vector2d((Fixed64)2, Fixed64.One));
        CreateStaticFloor(context, new Vector2d((Fixed64)8, -Fixed64.Half), new Vector2d((Fixed64)2, Fixed64.One));
        CreateStaticFloor(context, new Vector2d((Fixed64)16, -Fixed64.Half), new Vector2d((Fixed64)2, Fixed64.One));
        first.OnGrounded += grounded =>
        {
            if (!grounded)
                return;

            first.Deactivate();
            deactivatedOther.Deactivate();
        };

        Action step = () => Step(context);

        step.Should().NotThrow();
        first.Active.Should().BeFalse();
        deactivatedOther.Active.Should().BeFalse();
        survivor.Active.Should().BeTrue();
        survivor.IsGrounded.Should().BeTrue();
        survivor.GroundNormal.Should().Be(Up);
    }

    [Fact]
    public void GroundingCallback_WhenLaterCandidateSupportDeactivates_ShouldRejectThatCandidate()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D first = CreateCircle(context, Vector2d.Zero);
        SolidBody2D later = CreateCircle(context, new Vector2d((Fixed64)8, Fixed64.Zero));
        DisableProbeFallback(first);
        DisableProbeFallback(later);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        LSAABBoxCollider2D laterSupport = CreateStaticFloor(
            context,
            new Vector2d((Fixed64)8, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        bool laterWasGroundedWhenSupportDeactivated = false;
        first.OnGrounded += grounded =>
        {
            if (grounded)
            {
                laterWasGroundedWhenSupportDeactivated = later.IsGrounded;
                laterSupport.Deactivate();
            }
        };

        Step(context);

        first.IsGrounded.Should().BeTrue();
        laterWasGroundedWhenSupportDeactivated.Should().BeFalse();
        laterSupport.IsActive.Should().BeFalse();
        later.HasGroundPoint.Should().BeFalse();
        later.GroundNormal.Should().Be(Vector2d.Zero);
        later.IsGrounded.Should().BeFalse();
    }

    [Fact]
    public void GroundingCallback_WithRecursiveLateSimulate_ShouldPreserveTheOuterSnapshotRange()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D first = CreateCircle(context, Vector2d.Zero);
        SolidBody2D outerSurvivor = CreateCircle(context, new Vector2d((Fixed64)8, Fixed64.Zero));
        DisableProbeFallback(first);
        DisableProbeFallback(outerSurvivor);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        CreateStaticFloor(
            context,
            new Vector2d((Fixed64)8, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        SolidBody2D? recursiveBody = null;
        LSAABBoxCollider2D? recursiveSupport = null;
        first.OnGrounded += grounded =>
        {
            if (!grounded || recursiveBody != null)
                return;

            recursiveBody = CreateCircle(context, new Vector2d((Fixed64)16, Fixed64.Zero));
            DisableProbeFallback(recursiveBody);
            recursiveSupport = CreateStaticFloor(
                context,
                new Vector2d((Fixed64)16, -Fixed64.Half),
                new Vector2d((Fixed64)2, Fixed64.One));
            context.LateSimulate();
            recursiveBody.IsGrounded.Should().BeTrue();
            recursiveSupport.Deactivate();
        };

        Step(context);

        outerSurvivor.IsGrounded.Should().BeTrue();
        recursiveBody.Should().NotBeNull();
        recursiveBody!.IsGrounded.Should().BeTrue(
            "the body created by the nested step is outside the outer refresh snapshot");
        recursiveSupport!.IsActive.Should().BeFalse();
    }

    [Fact]
    public void BeginGroundingCallback_WithRecursiveLateSimulate_ShouldPreserveOuterPairCandidates()
    {
        using GravitasWorldContext context = CreateContext();
        LSAABBoxCollider2D firstSupport = CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        SolidBody2D first = CreateCircle(context, new Vector2d(Fixed64.Zero, Fixed64.One));
        first.CheckGround();
        first.IsGrounded.Should().BeTrue();
        SolidBody2D outerCandidate = CreateCircle(context, new Vector2d((Fixed64)8, Fixed64.Zero));
        DisableProbeFallback(outerCandidate);
        LSAABBoxCollider2D outerSupport = CreateStaticFloor(
            context,
            new Vector2d((Fixed64)8, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        bool recursed = false;
        first.OnGrounded += grounded =>
        {
            if (grounded || recursed)
                return;

            recursed = true;
            outerSupport.IsTrigger = true;
            context.LateSimulate();
            outerCandidate.IsGrounded.Should().BeFalse();
            outerSupport.IsTrigger = false;
        };
        first.SetMotionType(PhysicsMobilityType.Kinematic);

        Step(context);

        recursed.Should().BeTrue();
        firstSupport.IsActive.Should().BeTrue();
        outerSupport.IsTrigger.Should().BeFalse();
        outerCandidate.IsGrounded.Should().BeTrue();
        outerCandidate.GroundNormal.Should().Be(Up);
    }

    [Fact]
    public void ContactCandidate_WhenSupportRebindsInGroundedCallback_ShouldRejectOldLifetime()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        LSAABBoxCollider2D support = CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
                return;

            support.Deactivate();
            ReinitializeStaticFloor(context, support, new Vector2d((Fixed64)16, -Fixed64.Half));
        };

        Step(context);

        events.Should().Be("true;false;");
        support.IsActive.Should().BeTrue();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
        body.GroundNormal.Should().Be(Vector2d.Zero);
    }

    [Fact]
    public void ContactCandidate_WhenCallbackTakesManualOwnership_ShouldPreserveManualState()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        LSAABBoxCollider2D support = CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        Vector2d manualPoint = new((Fixed64)3, (Fixed64)4);
        Vector2d manualNormal = new(Fixed64.One, Fixed64.One);
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
                return;

            support.Deactivate();
            ReinitializeStaticFloor(context, support, new Vector2d((Fixed64)16, -Fixed64.Half));
            body.SetManualGrounding(manualPoint, manualNormal);
        };

        Step(context);

        events.Should().Be("true;");
        body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(manualPoint);
        body.GroundNormal.Should().Be(manualNormal.Normalized);
    }

    [Fact]
    public void ContactCandidate_WhenCallbackTakesManualOwnershipWithoutRewrite_ShouldPreserveAcceptedState()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        Vector2d acceptedPoint = Vector2d.Zero;
        Vector2d acceptedNormal = Vector2d.Zero;
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded)
                return;

            acceptedPoint = body.GroundPoint;
            acceptedNormal = body.GroundNormal;
            body.UseManualGrounding(clearGrounding: false);
        };

        Step(context);

        events.Should().Be("true;");
        body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(acceptedPoint);
        body.GroundNormal.Should().Be(acceptedNormal);
    }

    [Fact]
    public void ContactCandidate_WhenCallbackReprobesDifferentSupport_ShouldPreserveReplacementGround()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        body.GroundProbeMode = GroundProbeMode2D.Ray;
        body.GroundedDistanceRay = (Fixed64)2;
        body.GroundDownDistanceOnAir = (Fixed64)2;
        LSAABBoxCollider2D contactSupport = CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        LSAABBoxCollider2D replacementSupport = CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, (Fixed64)(-1.5f)),
            new Vector2d((Fixed64)2, Fixed64.One));
        bool reprobed = false;
        Vector2d replacementPoint = Vector2d.Zero;
        Vector2d replacementNormal = Vector2d.Zero;
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded || reprobed)
                return;

            reprobed = true;
            contactSupport.Deactivate();
            body.CheckGround();
            body.IsGrounded.Should().BeTrue();
            replacementPoint = body.GroundPoint;
            replacementNormal = body.GroundNormal;
        };

        Step(context);

        reprobed.Should().BeTrue();
        events.Should().Be("true;");
        contactSupport.IsActive.Should().BeFalse();
        replacementSupport.IsActive.Should().BeTrue();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(replacementPoint);
        body.GroundNormal.Should().Be(replacementNormal);
    }

    [Fact]
    public void ContactCandidate_WhenGroundedCallbackDeactivatesBody_ShouldClearAutomaticGrounding()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (grounded)
                body.Deactivate();
        };

        Step(context);

        events.Should().Be("true;false;");
        body.Active.Should().BeFalse();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
        body.GroundNormal.Should().Be(Vector2d.Zero);
    }

    [Fact]
    public void ContactCandidate_WhenGroundedCallbackFreezesPosition_ShouldClearAutomaticGrounding()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (grounded)
                body.FreezeAxes = BodyFreezeAxes2D.Position;
        };

        Step(context);

        events.Should().Be("true;false;");
        body.Active.Should().BeTrue();
        body.IsDynamic.Should().BeTrue();
        body.CanTranslate.Should().BeFalse();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeFalse();
        body.HasGroundPoint.Should().BeFalse();
        body.GroundNormal.Should().Be(Vector2d.Zero);
    }

    [Fact]
    public void ContactCandidate_WhenGroundedCallbackRebindsBody_ShouldPreserveNewLifetimeState()
    {
        using GravitasWorldContext context = CreateContext();
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        DisableProbeFallback(body);
        CreateStaticFloor(
            context,
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            new Vector2d((Fixed64)2, Fixed64.One));
        CreateStaticFloor(
            context,
            new Vector2d((Fixed64)16, Fixed64.Zero),
            new Vector2d((Fixed64)2, Fixed64.One));
        bool rebound = false;
        Vector2d reboundPoint = Vector2d.Zero;
        Vector2d reboundNormal = Vector2d.Zero;
        string events = string.Empty;
        body.OnGrounded += grounded =>
        {
            events += grounded ? "true;" : "false;";
            if (!grounded || rebound)
                return;

            rebound = true;
            body.Deactivate();
            body.GroundedDistanceRay = Fixed64.One;
            body.GroundDownDistanceOnAir = Fixed64.One;
            body.Initialize(new Vector2d((Fixed64)16, Fixed64.One));
            reboundPoint = body.GroundPoint;
            reboundNormal = body.GroundNormal;
        };

        Step(context);

        events.Should().Be("true;true;");
        body.Active.Should().BeTrue();
        body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.IsGrounded.Should().BeTrue();
        body.GroundPoint.Should().Be(reboundPoint);
        body.GroundNormal.Should().Be(reboundNormal);
    }
}
