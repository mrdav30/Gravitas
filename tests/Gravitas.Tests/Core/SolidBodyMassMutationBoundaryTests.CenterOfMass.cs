using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed partial class SolidBodyMassMutationBoundaryTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CenterEdit_ShouldRejectChangesDuringStepAndAfterRegistrationReset(bool reset)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var sphere = Create3DBody(context);
        var circle = Create2DBody(context);
        sphere.LocalCenterOfMassOffset = Vector3d.Right;
        circle.LocalCenterOfMassOffset = Vector2d.Right;
        if (reset)
            context.Reset();
        else
            context.Simulate();

        sphere.LocalCenterOfMassOffset = Vector3d.Right;
        circle.LocalCenterOfMassOffset = Vector2d.Right;
        Assert.Throws<InvalidOperationException>(() => sphere.LocalCenterOfMassOffset = Vector3d.Up);
        Assert.Throws<InvalidOperationException>(() => circle.LocalCenterOfMassOffset = Vector2d.Forward);
        Assert.Throws<InvalidOperationException>(sphere.ResetCenterOfMassFromCollider);
        Assert.Throws<InvalidOperationException>(circle.ResetCenterOfMassFromCollider);
        Assert.Equal(Vector3d.Right, sphere.LocalCenterOfMassOffset);
        Assert.Equal(Vector2d.Right, circle.LocalCenterOfMassOffset);
        if (!reset)
        {
            context.LateSimulate();
            sphere.ResetCenterOfMassFromCollider();
            circle.ResetCenterOfMassFromCollider();
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void CenterEdit_ShouldRestoreExplicitOwnershipAndSleepAcrossSameValueChanges(
        GravitasSerializationTransport transport)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var sphere = Create3DBody(context);
        var circle = Create2DBody(context);
        sphere.Sleep();
        circle.Sleep();
        // An explicit zero changes future shape edits, even at a centered pose.
        sphere.LocalCenterOfMassOffset = Vector3d.Zero;
        circle.LocalCenterOfMassOffset = Vector2d.Zero;
        Assert.False(sphere.IsSleeping);
        Assert.False(circle.IsSleeping);
        sphere.Sleep();
        circle.Sleep();
        var spatial = GravitasSerializationHarness.Serialize(sphere, transport);
        var planar = GravitasSerializationHarness.Serialize(circle, transport);
        sphere.ResetCenterOfMassFromCollider();
        circle.ResetCenterOfMassFromCollider();
        GravitasSerializationHarness.Populate(sphere, spatial, transport);
        GravitasSerializationHarness.Populate(circle, planar, transport);
        sphere.LocalCenterOfMassOffset = Vector3d.Zero;
        circle.LocalCenterOfMassOffset = Vector2d.Zero;
        Assert.True(sphere.IsSleeping);
        Assert.True(circle.IsSleeping);
        sphere.ResetCenterOfMassFromCollider();
        circle.ResetCenterOfMassFromCollider();
        Assert.False(sphere.IsSleeping);
        Assert.False(circle.IsSleeping);
    }

    [Fact]
    public void CenterEdit_ShouldConfigureDetachedBodiesAndLeaveAcceptedMotionIntact()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var sphere = new SolidBody(new TestMatterAgent(context), new LSSphereCollider())
            { Mass = Fixed64.One, LocalCenterOfMassOffset = Vector3d.Right };
        var circle = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
            { Mass = Fixed64.One, LocalCenterOfMassOffset = Vector2d.Right };
        sphere.ResetCenterOfMassFromCollider();
        circle.ResetCenterOfMassFromCollider();
        sphere.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        circle.Initialize(Vector2d.Zero);
        sphere.AddLinearImpulse(Vector3d.Right);
        circle.AddLinearImpulse(Vector2d.Right);
        sphere.AddAngularImpulse(Vector3d.Up);
        circle.AddAngularImpulse(Fixed64.One);
        var spin3D = sphere.AngularVelocity;
        var spin2D = circle.AngularVelocity;
        Assert.NotEqual(Vector3d.Zero, spin3D);
        Assert.NotEqual(Fixed64.Zero, spin2D);

        Assert.Equal(0, AllocationTestHelper.MeasureSteadyState(() =>
        {
            sphere.LocalCenterOfMassOffset = Vector3d.Right;
            circle.LocalCenterOfMassOffset = Vector2d.Right;
            sphere.ResetCenterOfMassFromCollider();
            circle.ResetCenterOfMassFromCollider();
        }));

        Assert.Equal(Vector3d.Zero, sphere.LocalCenterOfMassOffset);
        Assert.Equal(Vector2d.Zero, circle.LocalCenterOfMassOffset);
        Assert.Equal(Vector3d.Right, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Right, circle.LinearVelocity);
        Assert.Equal(spin3D, sphere.AngularVelocity);
        Assert.Equal(spin2D, circle.AngularVelocity);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialCenterEdit_WhenInertiaThrows_ShouldPreserveOverrideAndSleepingGraph(bool reset)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var collider = new UnsupportedTestCollider3D { InertiaTensor = Fixed3x3.Identity };
        var body = new SolidBody(new TestMatterAgent(context), collider) { Mass = Fixed64.One };
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        var linked = Create3DBody(context);
        var joint = CreateJoint(body, linked);
        var pair = CreateContact(body, linked);
        body.LocalCenterOfMassOffset = Vector3d.Right;
        body.Sleep();
        pair.StoreWarmStartImpulse(7, Vector3d.Right, Fixed64.One, Fixed64.Half);
        joint.SetCachedImpulse(0, Fixed64.One);
        var inertia = body.InverseInertiaTensor;
        collider.ThrowOnInertiaCalculation = true;

        if (reset)
            Assert.Throws<InvalidOperationException>(body.ResetCenterOfMassFromCollider);
        else
            Assert.Throws<InvalidOperationException>(() => body.LocalCenterOfMassOffset = Vector3d.Up);

        Assert.Equal(Vector3d.Right, body.LocalCenterOfMassOffset);
        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Equal(inertia, body.InverseInertiaTensor);
        Assert.True(body.IsSleeping);
        Assert.True(pair.TryGetWarmStartImpulse(7, out _));
        Assert.Equal(Fixed64.One, joint.GetCachedImpulse(0));
        // A failed reset must retain explicit ownership, so this assignment does no work.
        body.LocalCenterOfMassOffset = Vector3d.Right;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarCenterEdit_WhenInertiaThrows_ShouldPreserveOverrideAndSleepingGraph(bool reset)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var collider = new UnsupportedTestCollider2D { MomentOfInertia = Fixed64.One };
        var body = new SolidBody2D(new TestMatterAgent(context), collider) { Mass = Fixed64.One };
        body.Initialize(Vector2d.Zero);
        var linked = Create2DBody(context);
        var joint = CreateJoint(body, linked);
        var pair = CreateContact(body, linked);
        body.LocalCenterOfMassOffset = Vector2d.Right;
        body.Sleep();
        pair.StoreWarmStartImpulse(default, 7, Fixed64.One, Fixed64.Half);
        joint.SetCachedImpulse(0, Fixed64.One);
        var inertia = body.InverseMomentOfInertia;
        collider.ThrowOnInertiaCalculation = true;

        if (reset)
            Assert.Throws<InvalidOperationException>(body.ResetCenterOfMassFromCollider);
        else
            Assert.Throws<InvalidOperationException>(() => body.LocalCenterOfMassOffset = Vector2d.Forward);

        Assert.Equal(Vector2d.Right, body.LocalCenterOfMassOffset);
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(inertia, body.InverseMomentOfInertia);
        Assert.True(body.IsSleeping);
        Assert.True(pair.TryGetWarmStartImpulse(default, 7, out _));
        Assert.Equal(Fixed64.One, joint.GetCachedImpulse(0));
        body.LocalCenterOfMassOffset = Vector2d.Right;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialCenterEdit_ShouldWakeAndInvalidateConnectedCachesOnlyOnChange(bool reset)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var body = Create3DBody(context);
        var other = Create3DBody(context);
        var pair = CreateContact(other, body);
        var joint = CreateJoint(other, body);
        if (reset)
            body.LocalCenterOfMassOffset = Vector3d.Right;
        var transform = body.Agent.Transform;
        var inertia = body.InverseInertiaTensor;
        int id = body.DynamicId;
        body.Sleep();
        pair.StoreWarmStartImpulse(7, Vector3d.Right, Fixed64.One, Fixed64.Half);
        joint.SetCachedImpulse(0, Fixed64.One);

        if (reset)
            body.LocalCenterOfMassOffset = Vector3d.Right;
        else
            body.ResetCenterOfMassFromCollider();
        Assert.True(body.IsSleeping);
        Assert.True(pair.TryGetWarmStartImpulse(7, out _));
        Assert.Equal(Fixed64.One, joint.GetCachedImpulse(0));

        if (reset)
            body.ResetCenterOfMassFromCollider();
        else
            body.LocalCenterOfMassOffset = Vector3d.Right;
        Assert.False(body.IsSleeping);
        Assert.False(pair.TryGetWarmStartImpulse(7, out _));
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(0));
        Assert.Equal(reset ? Vector3d.Zero : Vector3d.Right, body.WorldCenterOfMass);
        Assert.NotEqual(inertia, body.InverseInertiaTensor);
        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Same(transform, body.Agent.Transform);
        Assert.Equal(id, body.DynamicId);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarCenterEdit_ShouldWakeAndInvalidateConnectedCachesOnlyOnChange(bool reset)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var body = Create2DBody(context);
        var other = Create2DBody(context);
        var pair = CreateContact(other, body);
        var joint = CreateJoint(other, body);
        if (reset)
            body.LocalCenterOfMassOffset = Vector2d.Right;
        var transform = body.Agent.Transform;
        var inertia = body.InverseMomentOfInertia;
        int id = body.DynamicId;
        body.Sleep();
        pair.StoreWarmStartImpulse(default, 7, Fixed64.One, Fixed64.Half);
        joint.SetCachedImpulse(0, Fixed64.One);

        if (reset)
            body.LocalCenterOfMassOffset = Vector2d.Right;
        else
            body.ResetCenterOfMassFromCollider();
        Assert.True(body.IsSleeping);
        Assert.True(pair.TryGetWarmStartImpulse(default, 7, out _));
        Assert.Equal(Fixed64.One, joint.GetCachedImpulse(0));

        if (reset)
            body.ResetCenterOfMassFromCollider();
        else
            body.LocalCenterOfMassOffset = Vector2d.Right;
        Assert.False(body.IsSleeping);
        Assert.False(pair.TryGetWarmStartImpulse(default, 7, out _));
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(0));
        Assert.Equal(reset ? Vector2d.Zero : Vector2d.Right, body.WorldCenterOfMass);
        Assert.NotEqual(inertia, body.InverseMomentOfInertia);
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Same(transform, body.Agent.Transform);
        Assert.Equal(id, body.DynamicId);
    }
}
