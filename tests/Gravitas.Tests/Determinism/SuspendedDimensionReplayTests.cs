using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class SuspendedDimensionReplayTests
{
    [Theory]
    [InlineData(PhysicsRuntimeMode.Mixed, PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Mixed, PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both, PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Both, PhysicsRuntimeMode.TwoD)]
    public void CrossDimensionParent_HashBeforeSuspension_ShouldNotChangeLaterHashes(
        PhysicsRuntimeMode initial, PhysicsRuntimeMode active)
    {
        using var first = PhysicsScenarioBuilder.Create();
        using var second = PhysicsScenarioBuilder.Create();
        var observed = first.Context;
        var control = second.Context;
        CreateHierarchy(observed, initial, active);
        CreateHierarchy(control, initial, active);
        _ = observed.ComputeReplayHash();

        observed.Settings.RuntimeMode = control.Settings.RuntimeMode = active;
        AssertSameHashes(observed, control);
        Step(observed);
        Step(control);
        AssertSameHashes(observed, control);
        observed.Settings.RuntimeMode = control.Settings.RuntimeMode = initial;
        Step(observed);
        Step(control);
        AssertSameHashes(observed, control);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.Mixed, PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Mixed, PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both, PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Both, PhysicsRuntimeMode.TwoD)]
    public void SuspendedJoint_WithRecycledEndpoint_ShouldStillContributeToReplay(
        PhysicsRuntimeMode initial, PhysicsRuntimeMode active)
    {
        using var first = PhysicsScenarioBuilder.Create();
        using var second = PhysicsScenarioBuilder.Create();
        var observed = first.Context;
        var control = second.Context;
        observed.Settings.RuntimeMode = control.Settings.RuntimeMode = initial;
        Action disableObserved = RegisterJoint(first, active);
        Action disableControl = RegisterJoint(second, active);
        _ = observed.ComputeReplayHash();
        observed.Settings.RuntimeMode = control.Settings.RuntimeMode = active;
        AssertSameHashes(observed, control);
        disableObserved();
        observed.ComputeReplayHash().Should().NotBe(control.ComputeReplayHash());
        disableControl();
        AssertSameHashes(observed, control);
        observed.Settings.RuntimeMode = control.Settings.RuntimeMode = initial;
        Step(observed);
        Step(control);
        AssertSameHashes(observed, control);
    }

    private static Action RegisterJoint(PhysicsScenarioBuilder scene, PhysicsRuntimeMode active)
    {
        var context = scene.Context;
        if (active == PhysicsRuntimeMode.ThreeD)
        {
            SolidBody2D removed = Circle(-Vector2d.Right);
            int slot = removed.Collider.Id;
            SolidBody2D first = Circle(Vector2d.Zero);
            removed.Deactivate();
            SolidBody2D second = Circle(Vector2d.Right);
            second.Collider.Id.Should().Be(slot);
            scene.CreateSphere(Vector3d.Right).Collider.SetParent(second.Collider);
            var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(first, second,
                new JointFrame2D(Vector2d.Right * Fixed64.Half, Fixed64.Zero),
                new JointFrame2D(-Vector2d.Right * Fixed64.Half, Fixed64.Zero),
                JointType2D.Pin, JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
            return () => joint.IsEnabled = false;
        }
        else
        {
            SolidBody removed = scene.CreateSphere(-Vector3d.Right).Body;
            int slot = removed.Collider.Id;
            SolidBody first = scene.CreateSphere(Vector3d.Zero).Body;
            removed.Deactivate();
            SolidBody second = scene.CreateSphere(Vector3d.Right).Body;
            second.Collider.Id.Should().Be(slot);
            Circle(Vector2d.Right).Collider.SetParent(second.Collider);
            var joint = context.Constraints3D.RegisterJoint(new JointDefinition3D(first, second,
                new FixedTransform(Vector3d.Right * Fixed64.Half, FixedQuaternion.Identity, Vector3d.One),
                new FixedTransform(Vector3d.Left * Fixed64.Half, FixedQuaternion.Identity, Vector3d.One),
                JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked));
            return () => joint.IsEnabled = false;
        }

        SolidBody2D Circle(Vector2d position)
        {
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half));
            body.Initialize(position);
            return body;
        }
    }

    private static void CreateHierarchy(GravitasWorldContext context, PhysicsRuntimeMode initial, PhysicsRuntimeMode active)
    {
        context.Settings.RuntimeMode = initial;
        var sphere = new LSSphereCollider { Radius = Fixed64.One };
        sphere.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(-Vector3d.Right, FixedQuaternion.Identity, Vector3d.One)));
        var circle = new LSCircleCollider2D(Fixed64.One);
        circle.InitializeWithNoBody(new TestMatterAgent(context));
        if (active == PhysicsRuntimeMode.ThreeD)
            sphere.SetParent(circle);
        else
            circle.SetParent(sphere);
    }

    private static void AssertSameHashes(GravitasWorldContext observed, GravitasWorldContext control)
    {
        var expected = control.ComputeReplayHash();
        control.ComputeReplayHash().Should().Be(expected);
        observed.ComputeReplayHash().Should().Be(expected);
        observed.ComputeReplayHash().Should().Be(expected);
        observed.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            .Should().Be(control.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
