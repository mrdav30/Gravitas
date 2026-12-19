using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedResponseTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void LeavingMixed_RetiresSleepingContactBeforeNativeStep(bool replaceSettings)
    {
        using GravitasWorldContext context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4));
        LSCollider2D platform = CreateBodylessBox2D(context, Vector2d.Zero, new Vector2d(4, 4));
        platform.MixedHalfThicknessOverride = Fixed64.Half;
        int exits3D = 0, exits2D = 0;
        sphere.Collider.OnMixedContactExit += _ => exits3D++;
        platform.OnMixedContactExit += _ => exits2D++;
        Step(context);
        sphere.Body.Sleep();
        Step(context);
        Assert.True(sphere.Body.IsSleeping);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);

        if (replaceSettings)
            context.ApplySettings(new PhysicsSettings(4, null) { RuntimeMode = PhysicsRuntimeMode.Both });
        else
            context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;

        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        Assert.False(sphere.Body.IsSleeping);
        Assert.Equal((1, 1), (exits3D, exits2D));
        sphere.Body.Sleep();
        Step(context);
        platform.Deactivate();
        Assert.True(sphere.Body.IsSleeping);
        Assert.Equal((1, 1), (exits3D, exits2D));
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, false)]
    [InlineData(PhysicsRuntimeMode.TwoD, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    [InlineData(PhysicsRuntimeMode.Both, true)]
    public void LeavingMixed_TriggersExitWithoutWakeAndEnterFreshOnReturn(PhysicsRuntimeMode mode, bool replaceSettings)
    {
        using GravitasWorldContext context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero);
        LSCollider2D trigger = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        int enters = 0, exits = 0;
        trigger.OnMixedTriggerEnter += _ => enters++;
        sphere.Collider.OnMixedTriggerExit += _ => exits++;
        Step(context);
        ChangeMode(PhysicsRuntimeMode.Mixed);
        Step(context);
        Assert.Equal((1, 0), (enters, exits));
        sphere.Body.Sleep();

        ChangeMode(mode);
        Assert.Equal((1, 1), (enters, exits));
        Assert.True(sphere.Body.IsSleeping);
        Step(context);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        ChangeMode(PhysicsRuntimeMode.Mixed);
        sphere.Body.Wake();
        Step(context);
        Assert.Equal((2, 1), (enters, exits));
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        ChangeMode(mode);
        Assert.Equal((2, 2), (enters, exits));
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);

        void ChangeMode(PhysicsRuntimeMode value)
        {
            if (replaceSettings)
                context.ApplySettings(new PhysicsSettings(4, null) { RuntimeMode = value });
            else
                context.Settings.RuntimeMode = value;
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void LeavingMixed_WakesOnlyPlanarParticipantsWithPlanarCoupling(bool sideContact)
    {
        using GravitasWorldContext context = CreateMixedContext();
        Vector3d axis = sideContact ? Vector3d.Right : Vector3d.Up;
        CreateBodylessSphere3D(context, axis * Fixed64.FromFraction(3, 4));
        SolidBody2D circle = CreateCircle2D(context, Vector2d.Zero);
        Step(context);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        circle.Sleep();
        Assert.True(circle.IsSleeping);

        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;

        Assert.Equal(!sideContact, circle.IsSleeping);
    }

    [Fact]
    public void LeavingMixed_ProtectsCommittedClockAndRegistriesUntilNotificationsFinish()
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero);
        var trigger = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        Step(context);
        var replacement = new PhysicsSettings(8, null) { RuntimeMode = PhysicsRuntimeMode.Both };
        var expected = new InvalidOperationException("rate observer");
        int exits = 0;
        sphere.Collider.OnMixedTriggerExit += _ =>
        {
            Assert.Equal(8, context.FrameRate);
            Assert.Same(replacement, context.Settings);
            Assert.Throws<InvalidOperationException>(() => replacement.RuntimeMode = PhysicsRuntimeMode.Mixed);
            Assert.Throws<InvalidOperationException>(() => context.ApplySettings(replacement));
            Assert.Throws<InvalidOperationException>(context.Simulate);
            Assert.Throws<InvalidOperationException>(context.LateSimulate);
            Assert.Throws<InvalidOperationException>(context.Physics.LateSimulate);
            Assert.Throws<InvalidOperationException>(context.Reset);
            Assert.Throws<InvalidOperationException>(context.Dispose);
            Assert.Throws<InvalidOperationException>(context.Physics.Reset);
            Assert.Throws<InvalidOperationException>(context.Physics2D.Reset);
            Assert.Throws<InvalidOperationException>(context.Collisions.Reset);
            Assert.Throws<InvalidOperationException>(context.Collisions2D.Reset);
        };
        trigger.OnMixedTriggerExit += _ => exits++;
        using (context.RegisterOnFrameRateChanged("observer", 0, () =>
        {
            Assert.Equal(1, exits);
            Assert.Throws<InvalidOperationException>(() => replacement.SetFrameRate(4));
            throw expected;
        }))
            Assert.Same(expected, Assert.Throws<InvalidOperationException>(() => context.ApplySettings(replacement)));

        Assert.Equal(8, context.FrameRate);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        context.SetFrameRate(4);
        Step(context);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Mixed_ContinuesContactDispatchWhenANativeServiceIsPaused(bool pausePlanar)
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4));
        CreateCircle2D(context, Vector2d.Zero);
        int enters = 0;
        sphere.Collider.OnMixedContactEnter += _ => enters++;
        context.Physics.SimulatePhysics = pausePlanar;
        context.Physics2D.SimulatePhysics = !pausePlanar;
        Step(context);
        Assert.Equal(1, enters);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
    }

    [Fact]
    public void LeavingMixed_CommitsBeforeOrderedExitsAndReportsAllFailures()
    {
        using GravitasWorldContext context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero);
        LSCollider2D first = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        LSCollider2D last = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        var next = new PhysicsSettings(2, null) { RuntimeMode = PhysicsRuntimeMode.Both };
        var firstFailure = new InvalidOperationException("first spatial exit");
        var lastFailure = new InvalidOperationException("last planar exit");
        var exits = new List<string>();
        sphere.Collider.OnMixedTriggerExit += other =>
        {
            Assert.Same(next, context.Settings);
            Assert.Equal(0, context.MixedCollisions.ActivePairCount);
            exits.Add(other == first ? "3D first" : "3D last");
            if (other == first)
                throw firstFailure;
        };
        first.OnMixedTriggerExit += _ =>
        {
            exits.Add("2D first");
            last.IsTrigger = false; // The pending exit still belongs to its trigger lifetime.
        };
        last.OnMixedTriggerExit += _ =>
        {
            exits.Add("2D last");
            throw lastFailure;
        };

        var errors = Assert.Throws<AggregateException>(() => context.ApplySettings(next));

        Assert.Equal(new[] { "3D first", "2D first", "3D last", "2D last" }, exits);
        Assert.Collection(errors.InnerExceptions,
            error => Assert.Same(firstFailure, error),
            error => Assert.Same(lastFailure, error));
        Assert.Same(next, context.Settings);
        last.IsTrigger = true;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
    }

    [Fact]
    public void LiveMixedPair_PreventsUnilateralResetFromRecyclingAnEndpoint()
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero);
        var trigger = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        int exits = 0;
        trigger.OnMixedTriggerExit += _ => exits++;
        Step(context);
        var ids = (sphere.Collider.Id, trigger.Id);
        Assert.Throws<InvalidOperationException>(context.Physics2D.Reset);
        Assert.Throws<InvalidOperationException>(context.Physics.Reset);
        Assert.Equal(ids, (sphere.Collider.Id, trigger.Id));
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        Assert.Equal(1, exits);
        context.Physics2D.Reset();
        context.Physics.Reset();
    }

    [Fact]
    public void LeavingMixed_ReusedRegistrationCannotReceiveAnOldExit()
    {
        using GravitasWorldContext context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero);
        LSCollider2D first = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        LSCollider2D last = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        int id = last.Id;
        int exits = 0, enters = 0;
        first.OnMixedTriggerExit += _ =>
        {
            last.Deactivate();
            last.InitializeWithNoBody(new TestMatterAgent(context));
            last.OnMixedTriggerEnter += _ => enters++;
        };
        sphere.Collider.OnMixedTriggerExit += _ => exits++;
        last.OnMixedTriggerExit += _ => exits++;

        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;

        Assert.Equal(id, last.Id);
        Assert.Equal(1, exits);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        Step(context);
        Assert.Equal(1, enters);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
    }
}
