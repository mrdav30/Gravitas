using System;
using Chronicler.Hashing;
using Chronicler.Serialization;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using Xunit;

namespace Gravitas.Tests.Runtime;

public sealed class BorrowedWorldRecoveryTests
{
    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, true)]
    [InlineData(PhysicsRuntimeMode.TwoD, false)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.Both, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    public void Reattach_AfterEmptyingPartitions_RepeatsFreshContacts(PhysicsRuntimeMode mode, bool pooling)
    {
        using var world = CreateWorld();
        ChronicleHash fresh = RunSession(world, mode, pooling);
        Assert.Equal(fresh, RunSession(world, mode, pooling));
    }

    private static ChronicleHash RunSession(GridWorld world, PhysicsRuntimeMode mode, bool pooling)
    {
        using var context = GravitasWorldContext.Attach(world);
        context.Settings.RuntimeMode = mode;
        context.Settings.PoolingEnabled = pooling;
        context.Environment.Gravity = Fixed64.Zero;
        context.SetFrameRate(4);

        // Both has two independent pairs at identical coordinates. Mixed has one cross pair.
        SolidBody? left3D = mode == PhysicsRuntimeMode.TwoD ? null : Sphere(context, Vector3d.Zero);
        SolidBody? right3D = mode is PhysicsRuntimeMode.ThreeD or PhysicsRuntimeMode.Both
            ? Sphere(context, Vector3d.Right) : null;
        SolidBody2D? left2D = mode is PhysicsRuntimeMode.TwoD or PhysicsRuntimeMode.Both
            ? Circle(context, Vector2d.Zero) : null;
        SolidBody2D? right2D = mode == PhysicsRuntimeMode.ThreeD ? null : Circle(context, Vector2d.Right);

        context.Simulate();
        context.LateSimulate();
        if (left3D != null) Assert.True(left3D.Position3d.X < Fixed64.Zero);
        if (right3D != null) Assert.True(right3D.Position3d.X > Fixed64.One);
        if (left2D != null) Assert.True(left2D.Position.X < Fixed64.Zero);
        if (right2D != null) Assert.True(right2D.Position.X > Fixed64.One);
        Assert.Equal(mode == PhysicsRuntimeMode.Mixed ? 1 : 0, context.MixedCollisions.ActivePairCount);
        ChronicleHash result = context.ComputeReplayHash();

        left3D?.Deactivate();
        right3D?.Deactivate();
        left2D?.Deactivate();
        right2D?.Deactivate();
        Assert.Equal(0, context.Physics.ColliderCount);
        Assert.Equal(0, context.Physics2D.ColliderCount);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        return result;
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.Both, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    public void Reattach_LivePreviousCollider_CannotRemoveReplacement(PhysicsRuntimeMode mode, bool planar)
    {
        using var world = CreateWorld();
        using var old = GravitasWorldContext.Attach(world);
        old.Settings.RuntimeMode = mode;
        var stale = RegisterStatic(old, planar);
        old.Simulate();
        old.LateSimulate();
        old.Dispose();

        using var current = GravitasWorldContext.Attach(world);
        current.Settings.RuntimeMode = mode;
        current.Environment.Gravity = Fixed64.Zero;
        var replacement = RegisterStatic(current, planar);
        Assert.Equal(stale.Id, replacement.Id);
        stale.Deactivate();
        Assert.Same(replacement.Collider, FindStatic(current, planar));

        // In Mixed the awakened body must see the other dimension's replacement.
        if (mode == PhysicsRuntimeMode.Mixed ? !planar : planar)
        {
            var body = Circle(current, Vector2d.Right);
            body.Sleep();
            Assert.True(body.IsSleeping);
            body.Wake();
            Assert.False(body.IsSleeping);
            current.Simulate();
            current.LateSimulate();
            Assert.True(body.Position.X > Fixed64.One);
            body.Deactivate();
        }
        else
        {
            var body = Sphere(current, Vector3d.Right);
            body.Sleep();
            Assert.True(body.IsSleeping);
            body.Wake();
            Assert.False(body.IsSleeping);
            current.Simulate();
            current.LateSimulate();
            Assert.True(body.Position3d.X > Fixed64.One);
            body.Deactivate();
        }
        replacement.Deactivate();
        Assert.Null(FindStatic(current, planar));
    }

    [Fact]
    public void Dispose_StaleOperationsCannotRepopulateBorrowedGrid()
    {
        using var world = CreateWorld();
        using var old = GravitasWorldContext.Attach(world);
        old.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var agent = new TestMatterAgent(old);
        var sphere = new LSSphereCollider { Radius = Fixed64.One };
        sphere.InitializeWithNoBody(agent);
        string payload = JsonRecordSerializer.Serialize(sphere);
        var planar = Circle(old, Vector2d.Right);
        var spatial = Sphere(old, Vector3d.Right);
        old.Dispose();

        using var current = GravitasWorldContext.Attach(world);
        current.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        sphere.Simulate();
        JsonRecordSerializer.Populate(sphere, payload);
        planar.FreezeAxes = BodyFreezeAxes2D.PositionX;
        spatial.FreezeAxes = BodyFreezeAxes3D.PositionX;
        Assert.Throws<ObjectDisposedException>(() => sphere.Position = Vector3d.Right);
        Assert.Equal(Vector3d.Zero, sphere.Position);
        Assert.Throws<ObjectDisposedException>(() => new LSSphereCollider().InitializeWithNoBody(agent));
        Assert.Throws<ObjectDisposedException>(() => new LSCircleCollider2D(Fixed64.One).InitializeWithNoBody(agent));
        Assert.Equal(0, old.Physics.ColliderCount);
        Assert.Equal(0, old.Physics2D.ColliderCount);

        Assert.Equal(0, old.Collisions.RetainedPartitionCount);
        Assert.Equal(0, old.Collisions2D.RetainedPartitionCount);
        Assert.Equal(0, old.MixedCollisions.RetainedPartitionCount);
        Assert.False(sphere.IsPartitioned);
        Assert.False(sphere.IsMixedPartitioned);
    }

    [Fact]
    public void Reset_BodylessRebindIsIndependentOfRetiredBodies()
    {
        using var world = CreateWorld();
        using var context = GravitasWorldContext.Attach(world);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var sphere = Sphere(context, Vector3d.Zero);
        var circle = Circle(context, Vector2d.Zero);
        context.Reset();
        sphere.Collider.InitializeWithNoBody(sphere.Agent);
        circle.Collider.InitializeWithNoBody(circle.Agent);
        Assert.Null(sphere.Collider.Body);
        Assert.Null(circle.Collider.Body);
        Assert.True(sphere.Collider.IsStatic);
        Assert.True(circle.Collider.IsStatic);
        var replacement3D = Sphere(context, new Vector3d(5, 0, 0));
        var replacement2D = Circle(context, new Vector2d(-5, 0));
        Assert.Equal(sphere.DynamicId, replacement3D.DynamicId);
        Assert.Equal(circle.DynamicId, replacement2D.DynamicId);
        Assert.Throws<InvalidOperationException>(() => sphere.SetMotionType(PhysicsMobilityType.Static));
        Assert.Throws<InvalidOperationException>(() => circle.SetMotionType(PhysicsMobilityType.Static));
        Assert.Throws<InvalidOperationException>(() => sphere.SetPosition(Vector3d.Right));
        Assert.Throws<InvalidOperationException>(() => circle.SetPosition(Vector2d.Right));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        Assert.Throws<InvalidOperationException>(() => sphere.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        Assert.Throws<InvalidOperationException>(() => circle.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        sphere.FreezeAxes = BodyFreezeAxes3D.PositionX;
        circle.FreezeAxes = BodyFreezeAxes2D.PositionX;
        sphere.Deactivate();
        circle.Deactivate();
        Assert.Same(sphere.Collider, FindStatic(context, false));
        Assert.Same(circle.Collider, FindStatic(context, true));
        Assert.Equal(1, context.Physics.BodyCount);
        Assert.Equal(1, context.Physics2D.BodyCount);
        context.Simulate();
        context.LateSimulate();
    }

    [Fact]
    public void DetachedBodyCannotOverwriteAReboundColliderPose()
    {
        using var world = CreateWorld();
        using var context = GravitasWorldContext.Attach(world);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var sphere = Sphere(context, Vector3d.Zero);
        var circle = Circle(context, Vector2d.Zero);
        sphere.Deactivate();
        circle.Deactivate();
        context.Reset();
        sphere.Collider.InitializeWithNoBody(sphere.Agent);
        circle.Collider.InitializeWithNoBody(circle.Agent);
        Assert.Throws<InvalidOperationException>(() => sphere.ResetPosition(Vector3d.Right));
        Assert.Throws<InvalidOperationException>(() => circle.SetPosition(Vector2d.Right));
        Assert.Equal(Vector3d.Zero, sphere.Agent.Transform.WorldPosition);
        Assert.Same(sphere.Collider, FindStatic(context, false));
        Assert.Same(circle.Collider, FindStatic(context, true));
    }

    [Fact]
    public void Reset_RetiredPoseCannotPublishMembershipInTheNextSession()
    {
        using var world = CreateWorld();
        using var context = GravitasWorldContext.Attach(world);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var sphere = new LSSphereCollider { Radius = Fixed64.One };
        sphere.InitializeWithNoBody(new TestMatterAgent(context));
        context.Reset();
        sphere.Position = Vector3d.Right;
        Assert.Equal(0, context.Collisions.RetainedPartitionCount);
        Assert.Equal(0, context.MixedCollisions.RetainedPartitionCount);
    }

    private static object? FindStatic(GravitasWorldContext context, bool planar)
    {
        if (planar)
            return context.Query2D.Raycast(new Vector2d(-3, 0), Vector2d.Zero, out var hit) ? hit.Collider : null;
        return context.Query3D.Raycast(new Vector3d(-3, 0, 0), Vector3d.Right, (Fixed64)3,
            out var spatialHit, PhysicsLayerMask.All) ? spatialHit.Collider : null;
    }

    private static (int Id, object Collider, Action Deactivate) RegisterStatic(
        GravitasWorldContext context, bool planar)
    {
        var agent = new TestMatterAgent(context);
        if (planar)
        {
            var circle = new LSCircleCollider2D(Fixed64.One);
            circle.InitializeWithNoBody(agent);
            return (circle.Id, circle, circle.Deactivate);
        }
        var sphere = new LSSphereCollider { Radius = Fixed64.One };
        sphere.InitializeWithNoBody(agent);
        return (sphere.Id, sphere, sphere.Deactivate);
    }

    private static SolidBody2D Circle(GravitasWorldContext context, Vector2d position)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
        { Mass = Fixed64.One };
        body.Initialize(position);
        return body;
    }

    private static SolidBody Sphere(GravitasWorldContext context, Vector3d position)
    {
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One })
        { Mass = Fixed64.One };
        body.Initialize(position, FixedQuaternion.Identity);
        return body;
    }

    private static GridWorld CreateWorld()
    {
        var world = new GridWorld();
        Assert.True(world.TryAddGrid(new GridConfiguration(new Vector3d(-8, -4, -8), new Vector3d(8, 4, 8)), out _));
        return world;
    }
}
