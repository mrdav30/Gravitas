using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class GroundSupportRefreshTests
{
    public enum Reach
    {
        Equal,
        ShortWhileGrounded,
        ReducedDuringSleep
    }

    [Theory]
    [InlineData(Reach.Equal, false)]
    [InlineData(Reach.Equal, true)]
    [InlineData(Reach.ShortWhileGrounded, false)]
    [InlineData(Reach.ShortWhileGrounded, true)]
    [InlineData(Reach.ReducedDuringSleep, false)]
    [InlineData(Reach.ReducedDuringSleep, true)]
    public void PlanarSleeperChecksGroundedReachBeforeMotionAndAfterRestore(Reach reach, bool swept)
    {
        using var live = PhysicsScenarioBuilder.Create();
        using var restored = PhysicsScenarioBuilder.Create();
        var a = Planar(live.Context);
        var b = Planar(restored.Context);
        const GravitasSerializationTransport transport = GravitasSerializationTransport.Json;
        GravitasSerializationHarness.Populate(b, GravitasSerializationHarness.Serialize(a, transport), transport);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        var first = new List<bool>();
        var second = new List<bool>();
        a.OnGrounded += first.Add;
        b.OnGrounded += second.Add;

        Step(live.Context);
        Step(restored.Context);

        Assert.Equal(a.IsSleeping, b.IsSleeping);
        Assert.Equal(a.IsGrounded, b.IsGrounded);
        Assert.Equal(a.Position, b.Position);
        Assert.Equal(a.LinearVelocity, b.LinearVelocity);
        Assert.Equal(first, second);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        // A grounded miss lets gravity act before the late planar probe
        // sees the floor again at the longer airborne reach.
        bool stayedAsleep = reach == Reach.Equal;
        Assert.Equal(stayedAsleep, a.IsSleeping);
        Assert.True(a.IsGrounded);
        Assert.Equal(!stayedAsleep, a.Position.Y < Fixed64.One);
        Assert.Equal(!stayedAsleep, a.LinearVelocity.Y < Fixed64.Zero);
        Assert.Equal(stayedAsleep ? System.Array.Empty<bool>() : new[] { false, true }, first);

        SolidBody2D Planar(GravitasWorldContext context)
        {
            Configure(context, PhysicsRuntimeMode.TwoD);
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
                { Mass = Fixed64.One, Gravity = -Vector2d.Forward };
            body.Initialize(Vector2d.Forward);
            body.GroundProbeMode = swept ? GroundProbeMode2D.SweptCircle : GroundProbeMode2D.Ray;
            body.GroundProbeRadius = Fixed64.Half;
            body.GroundDownDistanceOnAir = Fixed64.Two;
            body.GroundedDistanceRay = reach == Reach.ShortWhileGrounded ? Fixed64.Quarter : Fixed64.Two;
            new LSAABBoxCollider2D(new Vector2d(8, 1)).InitializeWithNoBody(new TestMatterAgent(context,
                new FixedTransform(-Vector3d.Forward * Fixed64.Half, FixedQuaternion.Identity, Vector3d.One)));
            body.CheckGround();
            Assert.True(body.IsGrounded);
            body.Sleep();
            if (reach == Reach.ReducedDuringSleep)
                body.GroundedDistanceRay = Fixed64.Quarter;
            Assert.True(body.IsSleeping);
            return body;
        }
    }

    [Theory]
    [InlineData(Reach.Equal, false)]
    [InlineData(Reach.Equal, true)]
    [InlineData(Reach.ShortWhileGrounded, false)]
    [InlineData(Reach.ShortWhileGrounded, true)]
    [InlineData(Reach.ReducedDuringSleep, false)]
    [InlineData(Reach.ReducedDuringSleep, true)]
    public void SpatialSleeperChecksGroundedReachBeforeMotionAndAfterRestore(Reach reach, bool swept)
    {
        using var live = PhysicsScenarioBuilder.Create();
        using var restored = PhysicsScenarioBuilder.Create();
        var a = Spatial(live, swept, reach);
        var b = Spatial(restored, swept, reach);
        a.Sleep();
        b.Sleep();
        if (reach == Reach.ReducedDuringSleep)
            a.GroundedDistanceRay = b.GroundedDistanceRay = Fixed64.Quarter;
        const GravitasSerializationTransport transport = GravitasSerializationTransport.Json;
        GravitasSerializationHarness.Populate(b, GravitasSerializationHarness.Serialize(a, transport), transport);
        Assert.True(a.IsSleeping && b.IsSleeping);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        var first = new List<bool>();
        var second = new List<bool>();
        a.OnGrounded += first.Add;
        b.OnGrounded += second.Add;

        Step(live.Context);
        Step(restored.Context);

        Assert.Equal(a.IsSleeping, b.IsSleeping);
        Assert.Equal(a.IsGrounded, b.IsGrounded);
        Assert.Equal(a.Position3d, b.Position3d);
        Assert.Equal(a.LinearVelocity, b.LinearVelocity);
        Assert.Equal(first, second);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        bool retained = reach == Reach.Equal;
        Assert.Equal(retained, a.IsSleeping);
        Assert.Equal(retained, a.IsGrounded);
        Assert.Equal(!retained, a.Position3d.Y < Fixed64.One);
        Assert.Equal(!retained, a.LinearVelocity.Y < Fixed64.Zero);
        Assert.Equal(retained ? System.Array.Empty<bool>() : new[] { false }, first);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void AwakeSpatialProbeCanSnapBeforeShorterGroundedReachApplies(bool swept, bool floorFirst)
    {
        using var live = PhysicsScenarioBuilder.Create();
        using var restored = PhysicsScenarioBuilder.Create();
        var a = Spatial(live, swept, Reach.ShortWhileGrounded, floorFirst);
        var b = Spatial(restored, swept, Reach.ShortWhileGrounded, floorFirst);
        const GravitasSerializationTransport transport = GravitasSerializationTransport.Json;
        GravitasSerializationHarness.Populate(b, GravitasSerializationHarness.Serialize(a, transport), transport);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        Assert.Equal(Fixed64.One, a.Position3d.Y);

        Step(live.Context);
        Step(restored.Context);

        Assert.True(a.IsGrounded && b.IsGrounded);
        Assert.Equal(Fixed64.Zero, a.Position3d.Y);
        Assert.Equal(a.Position3d, b.Position3d);
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
    }

    private static SolidBody Spatial(PhysicsScenarioBuilder scene, bool swept, Reach reach, bool floorFirst = false)
    {
        Configure(scene.Context, PhysicsRuntimeMode.ThreeD);
        if (floorFirst)
            AddFloor();
        var body = new SolidBody(new TestMatterAgent(scene.Context), new LSSphereCollider
        {
            Radius = Fixed64.Half,
            LocalOffset = Vector3d.Up * Fixed64.Half
        })
        {
            Mass = Fixed64.One,
            GroundProbeMode = swept ? GroundProbeMode.SweptSphere : GroundProbeMode.Ray,
            GroundOriginOffset = Fixed64.Quarter,
            GroundProbeRadius = Fixed64.Half,
            GroundDownDistanceOnAir = Fixed64.Two,
            GroundedDistanceRay = reach == Reach.ShortWhileGrounded ? Fixed64.Quarter : Fixed64.Two
        };
        body.Initialize(Vector3d.Up, FixedQuaternion.Identity);
        if (!floorFirst)
        {
            AddFloor();
            body.CheckGround();
        }
        Assert.True(body.IsGrounded);
        return body;

        void AddFloor() => scene.InitializeStaticCollider(new LSCuboidCollider { Size = new Vector3d(8, 1, 8) },
            -Vector3d.Up * Fixed64.Half);
    }

    private static void Configure(GravitasWorldContext context, PhysicsRuntimeMode mode)
    {
        context.Settings.RuntimeMode = mode;
        context.SetFrameRate(16);
        context.Environment.Gravity = Fixed64.One;
        context.Environment.MinSpeed = Fixed64.Zero;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
