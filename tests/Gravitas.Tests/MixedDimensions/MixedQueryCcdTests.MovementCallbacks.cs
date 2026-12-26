using FixedMathSharp;
using FluentAssertions;
using Gravitas.CollisionHandling;
using SwiftCollections.Query;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedQueryCcdTests
{
    [Fact]
    public void GroundCallback_ShouldNotRecaptureHostEndpointsForEditsBeforePreparation()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var first = CreateCircle2D(context, new Vector2d(-6, 2));
        var target = CreateCircle2D(context, new Vector2d(0, 5), isKinematic: true);
        var last = CreateCircle2D(context, new Vector2d(6, 2));
        CreateCircle2D(context, new Vector2d(-6, 0), immovable: true);
        CreateCircle2D(context, new Vector2d(6, 0), immovable: true);
        foreach (var probe in new[] { first, last })
        {
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
            probe.CheckGround();
            probe.IsGrounded.Should().BeTrue();
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;
        }
        first.OnGrounded += _ =>
        {
            target.SetPosition(new Vector2d(1, 5));
            target.Agent.Transform.LocalPosition = new Vector3d(2, 0, 5);
        };
        last.OnGrounded += _ => target.Agent.Transform.LocalPosition = new Vector3d(4, 0, 5);

        context.Simulate();
        context.LateSimulate();

        target.Position.Should().Be(new Vector2d(2, 5));
        target.SampleContinuousCollisionPosition(Fixed64.Zero).Should().Be(new Vector2d(1, 5));
    }

    [Fact]
    public void GroundCallback_WhenPreparationFails_ShouldDiscardEditsBeforeRetry()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var sphere = CreateSphere3D(context, new Vector3d(0, 0, 5)).Body;
        var circle = CreateCircle2D(context, new Vector2d(0, -5));
        var probe = CreateCircle2D(context, new Vector2d(-6, 2));
        CreateCircle2D(context, new Vector2d(-6, 0), immovable: true);
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
        probe.CheckGround();
        probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;
        probe.OnGrounded += _ =>
        {
            sphere.AddLinearImpulse(Vector3d.Right);
            circle.AddLinearImpulse(Vector2d.Right);
            throw new System.InvalidOperationException("ground callback failed");
        };

        context.Simulate();
        Assert.Throws<System.InvalidOperationException>(context.LateSimulate)
            .Message.Should().Be("ground callback failed");
        probe.OnGrounded = null;
        context.Simulate();
        context.LateSimulate();

        sphere.Position3d.Should().Be(new Vector3d(1, 0, 5));
        circle.Position.Should().Be(new Vector2d(1, -5));
        sphere.InitialContinuousCollisionPathIndexed.Should().BeTrue();
        circle.InitialContinuousCollisionPathIndexed.Should().BeTrue();
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, false, false, false)]
    [InlineData(PhysicsRuntimeMode.TwoD, false, false, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true, true, false)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true, true, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, true, false, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true, false, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false, true, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, false, true, true)]
    [InlineData(PhysicsRuntimeMode.Both, true, false, true)]
    public void GroundCallback_ShouldExposeCrossingOnTheNextStep(
        PhysicsRuntimeMode mode, bool spatialSource, bool spatialTarget, bool targetFirst)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Settings.RuntimeMode = mode;
        context.Environment.Gravity = Fixed64.Zero;
        var start = new Vector3d(-3, 0, 0);
        var earlySphere = targetFirst && spatialTarget ? CreateSphere3D(context, start).Body : null;
        var earlyCircle = targetFirst && !spatialTarget ? CreateCircle2D(context, start.ToVector2d()) : null;
        var sphere = spatialSource ? CreateSphere3D(context, new Vector3d(0, 0, -3)).Body : null;
        var circle = spatialSource ? null : CreateCircle2D(context, new Vector2d(0, -3));
        var target3D = spatialTarget ? earlySphere ?? CreateSphere3D(context, start).Body : null;
        var target2D = spatialTarget ? null : earlyCircle ?? CreateCircle2D(context, start.ToVector2d());

        // Register the probe last. In Mixed the planar callback can also
        // change a spatial target after the spatial index has been sorted.
        int calls = 0;
        void Launch(bool grounded)
        {
            if (grounded)
                return;

            calls++;
            target3D?.AddLinearImpulse(new Vector3d(6, 0, 0));
            target2D?.AddLinearImpulse(new Vector2d(6, 0));
        }

        if (mode == PhysicsRuntimeMode.ThreeD)
        {
            var probe = CreateSphere3D(context, new Vector3d(-6, 2, 0)).Body;
            CreateSphere3D(context, new Vector3d(-6, 0, 0), immovable: true);
            context.Simulate();
            context.LateSimulate();
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
            probe.CheckGround();
            probe.IsGrounded.Should().BeTrue();
            probe.OnGrounded += Launch;
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;
        }
        else
        {
            var probe = CreateCircle2D(context, new Vector2d(-6, 2));
            CreateCircle2D(context, new Vector2d(-6, 0), immovable: true);
            context.Simulate();
            context.LateSimulate();
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = (Fixed64)3;
            probe.CheckGround();
            probe.IsGrounded.Should().BeTrue();
            probe.OnGrounded += Launch;
            probe.GroundDownDistanceOnAir = probe.GroundedDistanceRay = Fixed64.Zero;
        }

        if (sphere != null)
        {
            sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            sphere.AddLinearImpulse(new Vector3d(0, 0, 6));
        }
        else
        {
            circle!.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            circle.AddLinearImpulse(new Vector2d(0, 6));
        }

        context.Simulate();
        context.LateSimulate();

        calls.Should().Be(1);
        if (mode == PhysicsRuntimeMode.Both)
        {
            sphere!.Position3d.Should().Be(new Vector3d(0, 0, 3));
            target2D!.Position.Should().Be(new Vector2d(3, 0));
            return;
        }

        (sphere?.Position3d.X ?? circle!.Position.X).Should().BeGreaterThan(Fixed64.Zero);
        (target3D?.Position3d.Z ?? target2D!.Position.Y).Should().BeInRange(Fixed64.One, (Fixed64)2);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MovementCallback_ShouldExposePlanarCrossingInEitherOrder(bool targetFirst)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var start = new Vector2d(-3, 0);
        var early = targetFirst ? CreateCircle2D(context, start) : null;
        var source = CreateCircle2D(context, new Vector2d(0, -3));
        var target = early ?? CreateCircle2D(context, start);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        trigger.OnMoved += () => target.AddLinearImpulse(new Vector2d(6, 0));
        trigger.AddLinearImpulse(Vector3d.Right);
        source.AddLinearImpulse(new Vector2d(0, 6));

        context.Simulate();
        context.LateSimulate();

        source.Position.X.Should().BeGreaterThan(Fixed64.Zero);
        target.Position.Y.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void MovementCallback_ShouldBlockASweepWithARelocatedKinematic(PhysicsRuntimeMode mode)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Settings.RuntimeMode = mode;
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        trigger.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        trigger.AddLinearImpulse(Vector3d.Right);
        var sphere = mode == PhysicsRuntimeMode.Both ? null : CreateSphere3D(context, new Vector3d(0, 0, -3)).Body;
        var circle = sphere == null ? CreateCircle2D(context, new Vector2d(0, -3)) : null;
        if (sphere != null)
        {
            sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            sphere.AddLinearImpulse(new Vector3d(0, 0, 6));
        }
        else
        {
            circle!.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            circle.AddLinearImpulse(new Vector2d(0, 6));
        }

        if (mode == PhysicsRuntimeMode.ThreeD)
        {
            var obstacle = CreateSphere3D(context, new Vector3d(6, 0, 6), isKinematic: true).Body;
            trigger.OnMoved += () => obstacle.ResetPosition(Vector3d.Zero);
        }
        else
        {
            var obstacle = CreateCircle2D(context, new Vector2d(6, 6), isKinematic: true);
            trigger.OnMoved += () =>
            {
                obstacle.Agent.Transform.LocalPosition = Vector3d.Zero;
                obstacle.SetPosition(Vector2d.Zero);
            };
        }

        context.Simulate();
        context.LateSimulate();

        (sphere?.Position3d.Z ?? circle!.Position.Y).Should().Be((Fixed64)(-1));
    }

    [Fact]
    public void MovementCallback_ShouldReplaceKinematicPathsAndInvalidateRepeatedPlanarLookup()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var witness = CreateSphere3D(context, new Vector3d(-6, 0, -5)).Body;
        var sphere = CreateSphere3D(context, Vector3d.Zero, isKinematic: true).Body;
        var circle = CreateCircle2D(context, Vector2d.Zero, isKinematic: true);
        var next = new Vector3d(0, 0, 8);
        var planar = new Vector2d(0, -8);
        var bounds = DynamicCcdCandidateIndex2D.CreateBoundsBetween(planar, planar, Fixed64.Zero);
        trigger.OnMoved += () =>
        {
            context.Physics2D.QueryPlanarContinuousCollisionCandidates(bounds).Should().BeEmpty();
            sphere.ResetPosition(next);
            circle.Agent.Transform.LocalPosition = new Vector3d(0, 0, -8);
            circle.SetPosition(planar);
        };
        bool observed = false;
        witness.OnMoved += () =>
        {
            context.Physics2D.QueryPlanarContinuousCollisionCandidates(bounds).Should().Equal(circle.DynamicId);
            context.Physics.QueryContinuousCollisionCandidates(new FixedBoundVolume(next, next))
                .Should().Equal(sphere.DynamicId);
            var old = new FixedBoundVolume(Vector3d.Zero, Vector3d.Zero);
            context.Physics.QueryContinuousCollisionCandidates(old).Should().BeEmpty();
            context.Physics2D.QueryMixedContinuousCollisionCandidates(old).Should().BeEmpty();
            observed = true;
        };
        trigger.AddLinearImpulse(Vector3d.Right);
        witness.AddLinearImpulse(Vector3d.Right);

        context.Simulate();
        context.LateSimulate();

        observed.Should().BeTrue();
        sphere.Position3d.Should().Be(next);
        circle.Position.Should().Be(planar);
    }

    [Fact]
    public void MovementCallback_ShouldKeepExactRemainingTimeAtANonIntegralStopFraction()
    {
        using var context = CreateMixedContext(frameRate: 7);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var sphere = CreateSphere3D(context, new Vector3d(0, 0, 3)).Body;
        var circle = CreateCircle2D(context, new Vector2d(0, -3));
        var remaining = Fixed64.FromFraction(1, 19);
        trigger.OnMoved += () =>
        {
            sphere.ApplyContinuousCollisionHandoff(sphere.Position3d, FixedQuaternion.Identity,
                Vector3d.Zero, Vector3d.Zero, remaining).Should().BeTrue();
            circle.ApplyContinuousCollisionHandoffState(circle.Position, Fixed64.Zero,
                Vector2d.Zero, Fixed64.Zero, remaining).Should().BeTrue();
            sphere.AddLinearImpulse(Vector3d.Right);
            circle.AddLinearImpulse(Vector2d.Right);
        };
        trigger.AddLinearImpulse(Vector3d.Right);

        context.Simulate();
        context.LateSimulate();

        sphere.Position3d.X.Should().Be(remaining);
        circle.Position.X.Should().Be(remaining);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void MovementCallback_ShouldNotRestartAStoppedReceiver(bool terminal, bool reset)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var sphere = CreateSphere3D(context, new Vector3d(-2, 0, 3)).Body;
        var circle = CreateCircle2D(context, new Vector2d(-2, -3));
        sphere.AddLinearImpulse(new Vector3d(4, 0, 0));
        circle.AddLinearImpulse(new Vector2d(4, 0));
        trigger.OnMoved += () =>
        {
            var remaining = terminal ? Fixed64.Zero : Fixed64.Half;
            int x = terminal ? 2 : 0;
            sphere.ApplyContinuousCollisionHandoff(new Vector3d(x, 0, 3), FixedQuaternion.Identity,
                Vector3d.Zero, Vector3d.Zero, remaining).Should().BeTrue();
            circle.ApplyContinuousCollisionHandoffState(new Vector2d(x, -3), Fixed64.Zero,
                Vector2d.Zero, Fixed64.Zero, remaining).Should().BeTrue();
            if (reset)
            {
                sphere.ResetPosition(new Vector3d(x, 0, 4));
                circle.ResetPosition(new Vector2d(x, -4));
            }

            sphere.AddLinearImpulse(new Vector3d(4, 0, 0));
            circle.AddLinearImpulse(new Vector2d(4, 0));
        };
        trigger.AddLinearImpulse(Vector3d.Right);

        context.Simulate();
        context.LateSimulate();

        sphere.SampleContinuousCollisionPosition(Fixed64.Quarter).Should().Be(new Vector3d(-1, 0, 3));
        circle.SampleContinuousCollisionPosition(Fixed64.Quarter).Should().Be(new Vector2d(-1, -3));
        sphere.Position3d.Should().Be(new Vector3d(2, 0, reset ? 4 : 3));
        circle.Position.Should().Be(new Vector2d(2, reset ? -4 : -3));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void MovementCallback_ShouldReviseOnlyTheRemainingHalfOfAHandoff(bool reset, bool queued)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var sphere = CreateSphere3D(context, new Vector3d(-2, 0, 3)).Body;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var circle = CreateCircle2D(context, new Vector2d(-2, -3));
        sphere.AddLinearImpulse(new Vector3d(4, 0, 0));
        circle.AddLinearImpulse(new Vector2d(4, 0));
        if (queued)
        {
            context.Simulate();
            context.LateSimulate();
        }

        trigger.OnMoved += () =>
        {
            // The spatial receiver already stepped. The planar one may still be waiting.
            sphere.ApplyContinuousCollisionHandoff(new Vector3d(0, 0, 3), FixedQuaternion.Identity,
                Vector3d.Right, Vector3d.Zero, Fixed64.Half).Should().BeTrue();
            circle.ApplyContinuousCollisionHandoffState(new Vector2d(0, -3), Fixed64.Zero,
                Vector2d.Right, Fixed64.Zero, Fixed64.Half).Should().BeTrue();
            if (reset)
            {
                sphere.ResetPosition(new Vector3d(0, 0, 4));
                circle.ResetPosition(new Vector2d(0, -4));
            }

            sphere.AddLinearImpulse(new Vector3d(reset ? 4 : 3, 0, 0));
            circle.AddLinearImpulse(new Vector2d(reset ? 4 : 3, 0));
        };
        if (queued)
        {
            trigger.ApplyContinuousCollisionHandoff(trigger.Position3d, Vector3d.Right, Fixed64.Half)
                .Should().BeTrue();
            context.Physics.ProcessQueuedContinuousCollisionHandoffs().Should().BeTrue();
            context.Physics2D.ProcessQueuedContinuousCollisionHandoffs().Should().BeTrue();
        }
        else
        {
            trigger.AddLinearImpulse(Vector3d.Right);
            context.Simulate();
            context.LateSimulate();
        }

        sphere.SampleContinuousCollisionPosition(Fixed64.Quarter).Should().Be(new Vector3d(-1, 0, 3));
        circle.SampleContinuousCollisionPosition(Fixed64.Quarter).Should().Be(new Vector2d(-1, -3));
        sphere.Position3d.Should().Be(new Vector3d(2, 0, reset ? 4 : 3));
        circle.Position.Should().Be(new Vector2d(2, reset ? -4 : -3));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MovementCallback_ShouldKeepCompletedMotionAndIntegrateForcesOnce(bool nestedFailure)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var nested = CreateSphere3D(context, new Vector3d(-6, 0, -5)).Body;
        var sphere = CreateSphere3D(context, new Vector3d(0, 0, 3)).Body;
        var circle = CreateCircle2D(context, new Vector2d(0, -3));
        sphere.AddForce(Vector3d.Right);
        circle.AddForce(Vector2d.Right);
        trigger.AddLinearImpulse(Vector3d.Right);
        trigger.OnMoved += () =>
        {
            trigger.AddLinearImpulse(Vector3d.Right);
            sphere.AddLinearImpulse(Vector3d.Right);
            circle.AddLinearImpulse(Vector2d.Right);
            if (nestedFailure)
                Assert.Throws<System.InvalidOperationException>(nested.NotifyAuthoritativeMovement);
            else
                nested.NotifyAuthoritativeMovement();
        };
        nested.OnMoved += () =>
        {
            sphere.AddAngularImpulse(Vector3d.Up * Fixed64.Half);
            circle.AddAngularImpulse(Fixed64.Half);
            trigger.AddLinearImpulse(Vector3d.Right);
            if (nestedFailure)
                throw new System.InvalidOperationException("nested notification failed");
        };

        context.Simulate();
        context.LateSimulate();

        trigger.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(new Vector3d(-5, 0, 5));
        sphere.Position3d.Should().Be(new Vector3d(2, 0, 3));
        circle.Position.Should().Be(new Vector2d(2, -3));
        sphere.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(new Vector3d(1, 0, 3));
        circle.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(new Vector2d(1, -3));
        sphere.AngularVelocity.Should().NotBe(Vector3d.Zero);
        circle.AngularVelocity.Should().NotBe(Fixed64.Zero);
        sphere.SampleContinuousCollisionAngularVelocity(Fixed64.Half).Should().Be(sphere.AngularVelocity);
        circle.SampleContinuousCollisionAngularVelocity(Fixed64.Half).Should().Be(circle.AngularVelocity);
    }

    [Fact]
    public void MovementCallback_ShouldDropFailedEditsAndIgnoreUnindexedRegistrations()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var sphere = CreateSphere3D(context, Vector3d.Zero).Body;
        var circle = CreateCircle2D(context, Vector2d.Zero);
        trigger.OnMoved = () =>
        {
            sphere.AddLinearImpulse(Vector3d.Right);
            circle.AddLinearImpulse(Vector2d.Right);
        };
        trigger.NotifyAuthoritativeMovement();
        context.AdvanceLateSimulateToken();
        context.Physics.PrepareContinuousCollisionFrame();
        context.Physics2D.PrepareContinuousCollisionFrame();

        trigger.OnMoved = () =>
        {
            sphere.AddLinearImpulse(Vector3d.Right);
            circle.AddLinearImpulse(Vector2d.Right);
            throw new System.InvalidOperationException("callback failed");
        };
        Assert.Throws<System.InvalidOperationException>(trigger.NotifyAuthoritativeMovement);
        trigger.OnMoved = () =>
        {
            // Newly registered bodies do not own slots in this frame's index.
            var added = CreateSphere3D(context, new Vector3d(0, 0, 3)).Body;
            var added2D = CreateCircle2D(context, new Vector2d(0, -3));
            added.AddLinearImpulse(Vector3d.Right);
            added2D.AddLinearImpulse(Vector2d.Right);
            var retired = CreateSphere3D(context, new Vector3d(0, 0, 5)).Body;
            var retired2D = CreateCircle2D(context, new Vector2d(0, -5));
            retired.AddLinearImpulse(Vector3d.Right);
            retired2D.AddLinearImpulse(Vector2d.Right);
            retired.Deactivate();
            retired2D.Deactivate();
        };
        trigger.NotifyAuthoritativeMovement();

        sphere.ContinuousCollisionFrameEnd.Should().Be(Vector3d.Right);
        circle.ContinuousCollisionFrameEnd.Should().Be(Vector2d.Right);
    }

    [Fact]
    public void MovementCallback_ShouldPreserveAlreadyConsumedPaths()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var sphere = CreateSphere3D(context, new Vector3d(0, 0, 3)).Body;
        var circle = CreateCircle2D(context, new Vector2d(0, -3));
        sphere.AddLinearImpulse(new Vector3d(4, 0, 0));
        circle.AddLinearImpulse(new Vector2d(4, 0));
        context.Simulate();
        context.LateSimulate();

        trigger.OnMoved = () =>
        {
            trigger.ResetPosition(Vector3d.Zero);
            sphere.ResetPosition(new Vector3d(5, 0, 3));
            circle.ResetPosition(new Vector2d(5, -3));
        };
        trigger.NotifyAuthoritativeMovement();

        trigger.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(new Vector3d(-6, 0, 5));
        sphere.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(new Vector3d(2, 0, 3));
        circle.SampleContinuousCollisionPosition(Fixed64.Half).Should().Be(new Vector2d(2, -3));
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, false, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    public void MovementCallback_ShouldExposeCrossingBeforeOrAfterTheTargetSteps(
        PhysicsRuntimeMode mode, bool targetFirst, bool priorStep = false)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Settings.RuntimeMode = mode;
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.MaxSpeed = (Fixed64)16;
        var trigger = CreateSphere3D(context, new Vector3d(-6, 0, 5)).Body;
        var start = new Vector3d(-3, 0, 0);
        var early = mode == PhysicsRuntimeMode.ThreeD && targetFirst ? CreateSphere3D(context, start).Body : null;
        var source = CreateSphere3D(context, new Vector3d(0, 0, -3)).Body;
        var target = mode == PhysicsRuntimeMode.ThreeD ? early ?? CreateSphere3D(context, start).Body : null;
        var planar = target == null ? CreateCircle2D(context, start.ToVector2d()) : null;
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // The discrete target cannot rescue a missed search by the source.
        if (priorStep)
        {
            context.Simulate();
            context.LateSimulate();
        }

        trigger.OnMoved += () =>
        {
            target?.AddLinearImpulse(new Vector3d(6, 0, 0));
            planar?.AddLinearImpulse(new Vector2d(6, 0));
        };
        trigger.AddLinearImpulse(Vector3d.Right);
        source.AddLinearImpulse(new Vector3d(0, 0, 6));
        context.Simulate();
        context.LateSimulate();

        if (mode == PhysicsRuntimeMode.Both)
        {
            source.Position3d.Should().Be(new Vector3d(0, 0, 3));
            planar!.Position.Should().Be(new Vector2d(3, 0));
            return;
        }

        source.Position3d.X.Should().BeGreaterThan(Fixed64.Zero);
        (target?.Position3d.Z ?? planar!.Position.Y).Should().BeInRange(Fixed64.One, (Fixed64)2);
    }
}
