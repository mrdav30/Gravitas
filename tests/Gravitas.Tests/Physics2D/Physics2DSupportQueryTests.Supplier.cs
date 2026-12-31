using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class Physics2DSupportQueryTests
{
    [Fact]
    public void SingleShape_SamplesMaterialIndependentlyOfLaterEdits()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var request = Request(Source(context), Vector2d.Forward, Fixed64.One);
        var floor = new LSAABBoxCollider2D(new Vector2d(4, 1)) { Material = PhysicsMaterial.Bouncy };
        Initialize(context, floor, Vector2d.Zero);
        var sampled = AssertReadyBoundedWitness(context, request);
        Assert.Equal(default, sampled.PartId);
        floor.Material = PhysicsMaterial.Frictionless;
        Assert.True(sampled.IsCurrentLifetime);
        Assert.Equal(PhysicsMaterial.Bouncy, sampled.Material);
        Assert.Equal(PhysicsMaterial.Frictionless, AssertReadyBoundedWitness(context, request).Material);
    }

    [Fact]
    public void ReplacingPart_UpdatesSupplierWhileOwnerRegistrationSurvives()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var source = new LSCircleCollider2D(Fixed64.Half);
        Initialize(context, source, new Vector2d(10, 10));
        var request = new Physics2DSupportQuery(source, Vector2d.Forward, Fixed64.Half,
            Vector2d.Forward, Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);
        var compound = new LSCompoundCollider2D(
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right * (Fixed64)4),
            CompoundColliderPart2D.AABBox(new(4, 1), Vector2d.Zero, PhysicsMaterial.Frictionless))
        { Material = PhysicsMaterial.Bouncy };
        var body = new SolidBody2D(new TestMatterAgent(context), compound);
        body.Initialize(Vector2d.Zero, motionType: PhysicsMobilityType.Kinematic);
        var before = AssertReadyBoundedWitness(context, request);
        Assert.Same(body, before.Hit.Body);
        Assert.Equal(compound.GetPartIdAt(1), before.PartId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, body.TryRemoveCompoundPart(before.PartId).Status);
        var added = body.TryAddCompoundPart(CompoundColliderPart2D.AABBox(new(4, 1), Vector2d.Zero));
        Assert.Equal(ColliderReconfigurationStatus.Applied, added.Status);
        var after = AssertReadyBoundedWitness(context, request);
        Assert.True(before.IsCurrentLifetime);
        Assert.Same(compound, after.Hit.Collider);
        Assert.Equal(before.Hit.Point, after.Hit.Point);
        Assert.Equal(PhysicsMaterial.Frictionless, before.Material);
        Assert.Equal(PhysicsMaterial.Bouncy, after.Material);
        Assert.NotEqual(before.PartId, after.PartId);
        Assert.Equal(added.PartId, after.PartId);
    }

    [Fact]
    public void SupportSource_RequiresAnActiveRegistrationInTheSameLiveWorld()
    {
        using var context = Physics2DTestWorld.CreateContext();
        using var other = Physics2DTestWorld.CreateContext();
        var probe = context.Query2D;
        var foreign = Source(other).Collider;
        Assert.False(probe.IsSupportSource(null));
        Assert.False(probe.IsSupportSource(foreign));
        var local = Source(context).Collider;
        Assert.Equal(foreign.Id, local.Id);
        Assert.False(probe.IsSupportSource(foreign));
        Assert.True(probe.IsSupportSource(local));
        context.Dispose();
        Assert.False(probe.IsSupportSource(local));
    }

    [Fact]
    public void RetiringSource_IsRejectedDuringItsExitCallback()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Environment.Gravity = Fixed64.Zero;
        var source = new LSAABBoxCollider2D(new Vector2d(2, 2));
        Initialize(context, source, Vector2d.Zero);
        var mover = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
        { Mass = Fixed64.One };
        mover.Initialize(new(Fixed64.Zero, Fixed64.One + Fixed64.Quarter));
        mover.UseManualGrounding();
        context.Simulate();
        context.LateSimulate();
        var request = new Physics2DSupportQuery(source, Vector2d.Zero, Fixed64.Half,
            Vector2d.Forward, Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);
        bool exited = false;
        source.OnContactExit += contact =>
        {
            exited = true;
            Assert.True(source.IsActive);
            Assert.False(context.Query2D.IsSupportSource(source));
            Assert.Throws<ArgumentException>(() => context.Query2D.QuerySupport(request, out _));
        };
        source.Deactivate();
        Assert.True(exited);
    }
}
