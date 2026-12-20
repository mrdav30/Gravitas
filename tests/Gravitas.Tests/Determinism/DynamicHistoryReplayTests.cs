using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class DynamicHistoryReplayTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(Transports))]
    public void NextDynamicId_DependsOnHostRetirementOrderAfterPopulate(GravitasSerializationTransport transport)
    {
        foreach (bool reversePlanar in new[] { true, false })
        {
            using var live = PhysicsScenarioBuilder.Create();
            using var matched = PhysicsScenarioBuilder.Create();
            using var reversed = PhysicsScenarioBuilder.Create();
            var source = RegisterHistory(live);
            var planar = GravitasSerializationHarness.Serialize(source.Circle, transport);
            var spatial = GravitasSerializationHarness.Serialize(source.Sphere, transport);
            Restore(matched, false, false);
            Restore(reversed, reversePlanar, !reversePlanar);

            // Current IDs and peak counts alone do not specify the next free slot.
            Assert.Equal(live.Context.ComputeReplayHash(), matched.Context.ComputeReplayHash());
            Assert.Equal(live.Context.ComputeReplayHash(), reversed.Context.ComputeReplayHash());
            var expected = Register(live, 0);
            var same = Register(matched, 0);
            var other = Register(reversed, 0);
            Assert.Equal(expected.Circle.DynamicId, same.Circle.DynamicId);
            Assert.Equal(expected.Sphere.DynamicId, same.Sphere.DynamicId);
            Assert.Equal(reversePlanar, expected.Circle.DynamicId != other.Circle.DynamicId);
            Assert.Equal(!reversePlanar, expected.Sphere.DynamicId != other.Sphere.DynamicId);
            Assert.Equal(live.Context.ComputeReplayHash(), matched.Context.ComputeReplayHash());
            Assert.NotEqual(live.Context.ComputeReplayHash(), reversed.Context.ComputeReplayHash());

            // Address the newly spawned actor through the returned handles.
            // Replaying a numeric slot from the other world could miss it.
            foreach (var actor in new[] { expected, same, other })
            {
                actor.Circle.AddLinearImpulse(Vector2d.Right);
                actor.Sphere.AddLinearImpulse(Vector3d.Right);
                var context = actor.Circle.Context;
                context.Simulate();
                context.LateSimulate();
                Assert.Equal(Vector2d.Right, actor.Circle.LinearVelocity);
                Assert.Equal(Vector3d.Right, actor.Sphere.LinearVelocity);
                Assert.Equal(Vector2d.Right * context.DeltaTime, actor.Circle.Position);
                Assert.Equal(Vector3d.Right * context.DeltaTime, actor.Sphere.Position3d);
            }
            Assert.Equal(live.Context.ComputeReplayHash(), matched.Context.ComputeReplayHash());
            Assert.NotEqual(live.Context.ComputeReplayHash(), reversed.Context.ComputeReplayHash());

            void Restore(PhysicsScenarioBuilder scene, bool reverse2D, bool reverse3D)
            {
                var shell = RegisterHistory(scene, reverse2D, reverse3D);
                shell.Circle.Sleep();
                shell.Sphere.Sleep();
                GravitasSerializationHarness.Populate(shell.Circle, planar, transport);
                GravitasSerializationHarness.Populate(shell.Sphere, spatial, transport);
                Assert.Equal(source.Circle.DynamicId, shell.Circle.DynamicId);
                Assert.Equal(source.Sphere.DynamicId, shell.Sphere.DynamicId);
                Assert.False(shell.Circle.IsSleeping);
                Assert.False(shell.Sphere.IsSleeping);
            }
        }
    }

    private static (SolidBody2D Circle, SolidBody Sphere) RegisterHistory(
        PhysicsScenarioBuilder scene, bool reverse2D = false, bool reverse3D = false)
    {
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.Environment.Gravity = context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var first = Register(scene, 4);
        var second = Register(scene, 8);
        var survivor = Register(scene, -8);
        (reverse2D ? second : first).Circle.Deactivate();
        (reverse2D ? first : second).Circle.Deactivate();
        (reverse3D ? second : first).Sphere.Deactivate();
        (reverse3D ? first : second).Sphere.Deactivate();
        Assert.Equal((1, 3), (context.Physics2D.BodyCount, context.Physics2D.BodySlotCount));
        Assert.Equal((1, 3), (context.Physics.BodyCount, context.Physics.BodySlotCount));
        return survivor;
    }

    private static (SolidBody2D Circle, SolidBody Sphere) Register(PhysicsScenarioBuilder scene, int x)
    {
        var circle = new SolidBody2D(new TestMatterAgent(scene.Context), new LSCircleCollider2D(Fixed64.Half))
            { Mass = Fixed64.One };
        circle.Initialize(new Vector2d(x, 0));
        circle.UseManualGrounding();
        var sphere = scene.CreateSphere(new Vector3d(x, 0, 0)).Body;
        sphere.UseManualGrounding();
        return (circle, sphere);
    }
}
