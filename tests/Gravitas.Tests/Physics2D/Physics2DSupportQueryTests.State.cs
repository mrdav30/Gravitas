using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class Physics2DSupportQueryTests
{
    [Fact]
    public void SupportState_RequiresCurrentRegistrationsInOneWorld()
    {
        using var context = Physics2DTestWorld.CreateContext();
        using var other = Physics2DTestWorld.CreateContext();
        var source = Source(context).Collider;
        var floor = new LSAABBoxCollider2D(new Vector2d(4, 1));
        Assert.Throws<ArgumentNullException>(() => new Physics2DSupportState(null!));
        Assert.False(default(Physics2DSupportState).IsCurrent);
        Assert.False(new Physics2DSupportState(floor).IsCurrent);
        Initialize(context, floor, Vector2d.Zero);
        Assert.False(new Physics2DSupportState(floor, floor).IsCurrent);
        Assert.False(new Physics2DSupportState(Source(other).Collider, floor).IsCurrent);
        var state = new Physics2DSupportState(source, floor);
        Assert.True(state.IsCurrent);
        floor.Deactivate();
        Assert.False(state.IsCurrent);
        Initialize(context, floor, Vector2d.Zero);
        Assert.False(state.IsCurrent);
        var replacement = new Physics2DSupportState(source, floor);
        Assert.True(replacement.IsCurrent);
        context.Dispose();
        Assert.False(replacement.IsCurrent);
    }

    [Fact]
    public void SupportState_DistinguishesSourceAndSurfaceEditsFromRegistration()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var source = Source(context);
        var floor = new LSAABBoxCollider2D(new Vector2d(4, 1));
        Initialize(context, floor, Vector2d.Zero);
        var sample = AssertReadyBoundedWitness(context, Request(source, Vector2d.Forward, Fixed64.One));
        var pair = new Physics2DSupportState(source.Collider, sample.Hit.Collider);
        var actor = new Physics2DSupportState(source.Collider);
        Assert.True(pair.IsCurrent);
        floor.Material = PhysicsMaterial.Frictionless;
        Assert.True(sample.IsCurrentLifetime);
        Assert.False(pair.IsCurrent);
        Assert.True(actor.IsCurrent);
        source.Collider.Material = PhysicsMaterial.Bouncy;
        Assert.False(actor.IsCurrent);
    }

    [Fact]
    public void SupportState_RechecksPhysicalEligibilityAfterTheQuery()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.ApplySettings(new PhysicsSettings(4, new[,] { { true } }) { RuntimeMode = PhysicsRuntimeMode.TwoD });
        var source = Source(context).Collider;
        var floor = new LSAABBoxCollider2D(new Vector2d(4, 1));
        Initialize(context, floor, Vector2d.Zero);
        var state = new Physics2DSupportState(source, floor);
        Assert.True(state.IsCurrent);
        context.Settings.CollisionMatrix[0, 0] = false;
        Assert.False(state.IsCurrent);
        context.Settings.CollisionMatrix[0, 0] = true;
        Assert.True(state.IsCurrent);
        floor.IsTrigger = true;
        Assert.False(state.IsCurrent);
    }

    [Fact]
    public void SupportState_RejectsNewLinkedCollisionSuppression()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var source = Source(context);
        source.SetMotionType(PhysicsMobilityType.Dynamic);
        var floor = new SolidBody2D(new TestMatterAgent(context), new LSAABBoxCollider2D(new Vector2d(4, 1)));
        floor.Initialize(Vector2d.Zero, motionType: PhysicsMobilityType.Kinematic);
        var state = new Physics2DSupportState(source.Collider, floor.Collider);
        Assert.True(state.IsCurrent);
        context.Constraints2D.RegisterJoint(new JointDefinition2D(source, floor,
            JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin, JointLimit2D.Unrestricted,
            JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        Assert.False(state.IsCurrent);
    }
}
