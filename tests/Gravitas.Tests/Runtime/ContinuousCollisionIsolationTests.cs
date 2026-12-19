using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Runtime;

public sealed class ContinuousCollisionIsolationTests
{
    [Theory]
    [InlineData(2)]
    [InlineData(1)]
    public void Both_CompetingRelaysMatchEachIsolatedService(int limit)
    {
        Relay planar = Run(PhysicsRuntimeMode.TwoD, limit).Planar;
        Relay spatial = Run(PhysicsRuntimeMode.ThreeD, limit).Spatial;
        Assert.Equal(limit, planar.Iterations);
        Assert.Equal(limit, spatial.Iterations);
        Assert.Equal(limit == 1, planar.LimitReached);
        Assert.Equal(limit == 1, spatial.LimitReached);
        Assert.Equal(1, planar.TriggerEnters);
        Assert.Equal(1, spatial.TriggerEnters);
        if (limit == 2)
        {
            Assert.True(planar.X > (Fixed64)2);
            Assert.True(spatial.X > (Fixed64)2);
        }

        var both = Run(PhysicsRuntimeMode.Both, limit);
        Assert.Equal(spatial, both.Spatial);
        Assert.Equal(planar, both.Planar);
    }

    private readonly record struct Relay(
        int Iterations, bool LimitReached, Fixed64 X, Fixed64 Velocity, int TriggerEnters, Fixed64 HitDistance);

    private static (Relay Planar, Relay Spatial) Run(PhysicsRuntimeMode mode, int limit)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = mode;
        context.SetFrameRate(1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Environment.MinSpeed = Fixed64.Zero;
        context.Environment.MaxSpeed = (Fixed64)30;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = limit;

        // Use coincident lanes. Neither service should see the other relay.
        SolidBody2D? receiver2D = null;
        SolidBody? receiver3D = null;
        int enters2D = 0, enters3D = 0;
        if (mode != PhysicsRuntimeMode.ThreeD)
        {
            CreateCircle(0).Sleep();
            receiver2D = CreateCircle(2);
            receiver2D.Sleep();
            CreateCircle(-8).Collider.OnTriggerEnter += _ => enters2D++;
            CreateCircle(-5).AddForce(Vector2d.Right * (Fixed64)10);
            new LSCircleCollider2D(Fixed64.Half) { IsTrigger = true }.InitializeWithNoBody(TriggerAgent());
        }
        if (mode != PhysicsRuntimeMode.TwoD)
        {
            CreateSphere(0).Sleep();
            receiver3D = CreateSphere(2);
            receiver3D.Sleep();
            CreateSphere(-8).Collider.OnTriggerEnter += _ => enters3D++;
            CreateSphere(-5).AddForce(Vector3d.Right * (Fixed64)10);
            new LSSphereCollider { IsTrigger = true }.InitializeWithNoBody(TriggerAgent());
        }

        context.Simulate();
        context.LateSimulate();

        Relay planar = default, spatial = default;
        if (receiver2D != null)
        {
            Assert.True(context.Query2D.Raycast(new Vector2d(8, 0), Vector2d.Zero, out var hit));
            Assert.Same(receiver2D.Collider, hit.Collider);
            planar = new(context.Physics2D.LastContinuousCollisionIslandIterationCount,
                context.Physics2D.LastContinuousCollisionIslandLimitReached, receiver2D.Position.X,
                receiver2D.LinearVelocity.X, enters2D, hit.Distance);
        }
        if (receiver3D != null)
        {
            Assert.True(context.Query3D.Raycast(new Vector3d(8, 0, 0), -Vector3d.Right, (Fixed64)8,
                out var hit, PhysicsLayerMask.All));
            Assert.Same(receiver3D.Collider, hit.Collider);
            spatial = new(context.Physics.LastContinuousCollisionIslandIterationCount,
                context.Physics.LastContinuousCollisionIslandLimitReached, receiver3D.Position3d.X,
                receiver3D.LinearVelocity.X, enters3D, hit.Distance);
        }
        return (planar, spatial);

        // Keep a live native trigger in each lane, outside the relay and ray.
        TestMatterAgent TriggerAgent() => new(context, new FixedTransform(
            new Vector3d(-8, 0, 0),
            FixedQuaternion.Identity, Vector3d.One));

        SolidBody2D CreateCircle(int x)
        {
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
            { Mass = Fixed64.One, ContinuousCollisionMode = ContinuousCollisionMode.Continuous };
            body.Initialize(new Vector2d(x, 0));
            return body;
        }

        SolidBody CreateSphere(int x)
        {
            var body = scene.CreateSphere(new Vector3d(x, 0, 0), mass: Fixed64.One).Body;
            body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            body.UseManualGrounding();
            return body;
        }
    }
}
