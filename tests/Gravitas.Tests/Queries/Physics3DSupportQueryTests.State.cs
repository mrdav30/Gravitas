using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed partial class Physics3DSupportQueryTests
{
    [Fact]
    public void SupportState_RequiresCurrentRegistrationsInOneWorld()
    {
        using var context = CreateContext();
        using var other = CreateContext();
        var source = Source(context).Collider;
        var floor = new LSCuboidCollider { Size = FloorSize };
        Assert.Throws<ArgumentNullException>(() => new Physics3DSupportState(null!));
        Assert.False(default(Physics3DSupportState).IsCurrent);
        Assert.False(new Physics3DSupportState(floor).IsCurrent);
        Register(context, floor, FloorCenter);
        Assert.False(new Physics3DSupportState(floor, floor).IsCurrent);
        Assert.False(new Physics3DSupportState(Source(other).Collider, floor).IsCurrent);
        var state = new Physics3DSupportState(source, floor);
        Assert.True(state.IsCurrent);
        floor.Deactivate();
        Assert.False(state.IsCurrent);
        Register(context, floor, FloorCenter);
        Assert.False(state.IsCurrent);
        var replacement = new Physics3DSupportState(source, floor);
        Assert.True(replacement.IsCurrent);
        context.Dispose();
        Assert.False(replacement.IsCurrent);
    }

    [Fact]
    public void SupportState_DistinguishesSourceAndSurfaceEditsFromRegistration()
    {
        using var context = CreateContext();
        var source = Source(context);
        var floor = new LSCuboidCollider { Size = FloorSize };
        Register(context, floor, FloorCenter);
        var sample = Find(context, Request(source));
        var pair = new Physics3DSupportState(source.Collider, sample.Hit.Collider);
        var actor = new Physics3DSupportState(source.Collider);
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
        using var context = CreateContext();
        context.ApplySettings(new PhysicsSettings(32, new[,] { { true } }));
        var source = Source(context).Collider;
        var floor = new LSCuboidCollider { Size = FloorSize };
        Register(context, floor, FloorCenter);
        var state = new Physics3DSupportState(source, floor);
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
        using var context = CreateContext();
        var source = Source(context);
        var floor = new SolidBody(new TestMatterAgent(context), new LSCuboidCollider { Size = FloorSize });
        floor.Initialize(FloorCenter, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var state = new Physics3DSupportState(source.Collider, floor.Collider);
        Assert.True(state.IsCurrent);
        var frame = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        context.Constraints3D.RegisterJoint(new JointDefinition3D(source, floor, frame, frame,
            JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked));
        Assert.False(state.IsCurrent);
    }
}
