using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class SupportOrderReplayTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(Transports))]
    public void PlanarGrounding_UsesLiveOrderAfterSlotReuseAndRestore(GravitasSerializationTransport transport)
    {
        foreach (var mode in new[] { GroundProbeMode2D.SweptCircle, GroundProbeMode2D.Ray })
        {
            using var live = PhysicsScenarioBuilder.Create();
            using var restored = PhysicsScenarioBuilder.Create();
            var (a, _, _) = Planar(live.Context, false, mode);
            var (b, _, _) = Planar(restored.Context, true, mode);
            Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
            GravitasSerializationHarness.Populate(b, GravitasSerializationHarness.Serialize(a, transport), transport);
            var firstEvents = new List<bool>();
            var secondEvents = new List<bool>();
            a.OnGrounded += firstEvents.Add;
            b.OnGrounded += secondEvents.Add;
            for (int i = 0; i < 3; i++)
            {
                Step(live.Context);
                Step(restored.Context);
                Assert.True(a.GroundNormal.X > Fixed64.Zero);
                Assert.Equal(a.GroundNormal, b.GroundNormal);
                Assert.Equal(a.GroundPoint, b.GroundPoint);
                Assert.Equal(firstEvents, secondEvents);
                Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
            }
            Assert.Equal(new[] { true }, firstEvents);
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void SpatialGrounding_UsesLiveOrderAfterSlotReuseAndRestore(GravitasSerializationTransport transport)
    {
        foreach (var mode in new[] { GroundProbeMode.Ray, GroundProbeMode.SweptSphere })
        {
            using var live = PhysicsScenarioBuilder.Create();
            using var restored = PhysicsScenarioBuilder.Create();
            var (a, left, _) = Spatial(live, false, mode);
            var (b, otherLeft, _) = Spatial(restored, true, mode);
            Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
            GravitasSerializationHarness.Populate(b, GravitasSerializationHarness.Serialize(a, transport), transport);
            var firstEvents = new List<bool>();
            var secondEvents = new List<bool>();
            a.OnGrounded += firstEvents.Add;
            b.OnGrounded += secondEvents.Add;
            a.CheckGround();
            b.CheckGround();
            Assert.Same(left.Transform, a.HitPlatform);
            Assert.Same(otherLeft.Transform, b.HitPlatform);
            Assert.True(a.GroundNormal.X > Fixed64.Zero);
            for (int i = 0; i < 3; i++)
            {
                Step(live.Context);
                Step(restored.Context);
                Assert.Equal(a.GroundNormal, b.GroundNormal);
                Assert.Equal(a.HitPoint, b.HitPoint);
                Assert.Equal(firstEvents, secondEvents);
                Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
            }
            Assert.Equal(new[] { true }, firstEvents);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void QuerySupport_PrefersFirstLiveOwnerEvenWhenItsSlotIsHigher(bool readDuringChurn)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var (body, left, right) = Planar(context, true, GroundProbeMode2D.SweptCircle, readDuringChurn);
        // The ordinary geometry query keeps its lower-ID tie rule.
        Assert.True(context.Query2D.SweepCircle(body.Position, -Vector2d.Forward,
            Fixed64.Half, PhysicsLayerMask.All, out var raw, body.Collider));
        Assert.Same(right, raw.Collider);
        var request = new Physics2DSupportQuery(body.Collider, body.Position, Fixed64.Half,
            Vector2d.Forward, (Fixed64)3, Fixed64.Half, PhysicsLayerMask.All);
        Assert.Equal(Physics2DSupportQueryStatus.Found, context.Query2D.QuerySupport(request, out var support));
        Assert.Same(left, support.Hit.Collider);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed,
            context.Query2D.QuerySupport(request, new PhysicsQueryBudget(8192, 8192, 8192),
                new PhysicsQueryScratch(128, 8), out var bounded, out _));
        Assert.Same(left, bounded!.Value.Hit.Collider);
        Assert.Equal(support.Hit.Normal, bounded.Value.Hit.Normal);
        body.CheckGround();
        Assert.Equal(support.Hit.Normal.Normalized, body.GroundNormal);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialGrounding_DistinguishesRawQueryOrderWithoutNeedingAHash(bool readDuringChurn)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var (body, left, right) = Spatial(scene, true, GroundProbeMode.SweptSphere, readDuringChurn);
        Assert.True(scene.Context.Query3D.SweepSphere(body.Position3d, Fixed64.Half,
            Vector3d.Down, (Fixed64)3, out var raw, PhysicsLayerMask.All, body.Collider));
        Assert.Same(right, raw.Collider);
        body.CheckGround();
        Assert.Same(left.Transform, body.HitPlatform);
    }

    [Fact]
    public void ContactGrounding_PrefersFirstLiveOwnerBeforeComparingFeatures()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var (body, left, right) = Planar(scene.Context, true, GroundProbeMode2D.SweptCircle);
        body.BeginAutomaticGroundingRefresh();
        body.TryAcceptContactGroundCandidate(body.Collider, right,
            new ManifoldContact2D(1, Vector2d.Right, Vector2d.Right, Fixed64.One, -Vector2d.Forward), true);
        body.TryAcceptContactGroundCandidate(body.Collider, left,
            new ManifoldContact2D(2, -Vector2d.Right, -Vector2d.Right, Fixed64.One, -Vector2d.Forward), true);
        body.CompleteAutomaticGroundingRefresh();
        Assert.Equal(-Vector2d.Right, body.GroundPoint);
    }

    private static (SolidBody2D, LSCircleCollider2D, LSCircleCollider2D) Planar(
        GravitasWorldContext context, bool recycle, GroundProbeMode2D mode, bool readDuringChurn = false)
    {
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        body.Initialize(new Vector2d(0, 2));
        body.GroundProbeMode = mode;
        body.GroundProbeRadius = Fixed64.Half;
        body.GroundedDistanceRay = body.GroundDownDistanceOnAir = (Fixed64)3;
        var temporary = recycle ? Support((Fixed64)8) : null;
        var left = Support(-Fixed64.Half);
        if (readDuringChurn)
            context.ComputeReplayHash();
        temporary?.Deactivate();
        var right = Support(Fixed64.Half);
        Assert.Equal(recycle, left.Id > right.Id);
        return (body, left, right);

        LSCircleCollider2D Support(Fixed64 x)
        {
            var collider = new LSCircleCollider2D(Fixed64.One);
            collider.InitializeWithNoBody(new TestMatterAgent(context,
                new FixedTransform(Vector3d.Right * x, FixedQuaternion.Identity, Vector3d.One)));
            return collider;
        }
    }

    private static (SolidBody, LSSphereCollider, LSSphereCollider) Spatial(
        PhysicsScenarioBuilder scene, bool recycle, GroundProbeMode mode, bool readDuringChurn = false)
    {
        var body = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.Half,
            LocalOffset = Vector3d.Up * Fixed64.Half
        }, new Vector3d(0, 2, 0), FixedQuaternion.Identity).Body;
        body.GroundProbeMode = mode;
        body.GroundProbeRadius = Fixed64.Half;
        body.GroundedDistanceRay = body.GroundDownDistanceOnAir = (Fixed64)3;
        var temporary = recycle ? Support((Fixed64)8) : null;
        var left = Support(-Fixed64.Half);
        if (readDuringChurn)
            scene.Context.ComputeReplayHash();
        temporary?.Deactivate();
        var right = Support(Fixed64.Half);
        Assert.Equal(recycle, left.Id > right.Id);
        return (body, left, right);

        LSSphereCollider Support(Fixed64 x)
        {
            var collider = new LSSphereCollider { Radius = Fixed64.One };
            scene.InitializeStaticCollider(collider, Vector3d.Right * x);
            return collider;
        }
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
