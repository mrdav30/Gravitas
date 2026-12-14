using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class RuntimeCompoundEditingMixedCheckpointTests
{
    [Theory]
    [InlineData(GravitasSerializationTransport.Json, false)]
    [InlineData(GravitasSerializationTransport.Json, true)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(GravitasSerializationTransport.MemoryPack, false)]
    [InlineData(GravitasSerializationTransport.MemoryPack, true)]
#endif
    public void PlanarEditAndCheckpointMatchAuthoredSlabDuringSpatialCcd(
        GravitasSerializationTransport transport, bool remove)
    {
        using var edited = CreateScene();
        using var restored = CreateScene();
        using var authored = CreateScene();
        var chassis = CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero);
        var extension = CompoundColliderPart2D.Capsule(Fixed64.Half, Fixed64.Two, new Vector2d(0, 3));
        var compound = new LSCompoundCollider2D(chassis);
        var target = CreatePlanarBody(edited, compound, Vector2d.Zero, PhysicsMobilityType.Static);
        var addition = target.TryAddCompoundPart(extension);
        Assert.Equal(ColliderReconfigurationStatus.Applied, addition.Status);
        Assert.Null(addition.NotificationFailure);

        var parts = new CompoundPartState2D();
        GravitasSerializationHarness.Populate(parts,
            GravitasSerializationHarness.Serialize(compound.CapturePartState(), transport), transport);
        var copy = CreatePlanarBody(restored, LSCompoundCollider2D.FromPartState(parts),
            Vector2d.Zero, PhysicsMobilityType.Static);
        GravitasSerializationHarness.Populate(copy, GravitasSerializationHarness.Serialize(target, transport), transport);
        if (remove)
        {
            Assert.Equal(addition.PartId, target.TryRemoveCompoundPart(addition.PartId).PartId);
            Assert.Equal(addition.PartId, copy.TryRemoveCompoundPart(addition.PartId).PartId);
        }
        CreatePlanarBody(authored, remove ? new LSCompoundCollider2D(chassis) : new LSCompoundCollider2D(chassis, extension),
            Vector2d.Zero, PhysicsMobilityType.Static);

        var expected = SweepSphere(authored);
        Assert.Equal(expected, SweepSphere(edited));
        Assert.Equal(expected, SweepSphere(restored));
        AssertCrossing(expected.Position.X, remove);
        ReplayConformanceHarness.AssertNextFramesMatch(edited.Context, restored.Context, frameCount: 3);
    }

    [Theory]
    [InlineData(GravitasSerializationTransport.Json, false)]
    [InlineData(GravitasSerializationTransport.Json, true)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(GravitasSerializationTransport.MemoryPack, false)]
    [InlineData(GravitasSerializationTransport.MemoryPack, true)]
#endif
    public void SpatialEditAndCheckpointMatchAuthoredCompoundDuringPlanarCcd(
        GravitasSerializationTransport transport, bool remove)
    {
        using var edited = CreateScene();
        using var restored = CreateScene();
        using var authored = CreateScene();
        var chassis = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero);
        var extension = CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(0, 0, 3));
        var target = edited.CreateBody(new LSCompoundCollider(chassis), Vector3d.Zero,
            FixedQuaternion.Identity, immovable: true);
        var addition = target.Body.TryAddCompoundPart(extension);
        Assert.Equal(ColliderReconfigurationStatus.Applied, addition.Status);
        Assert.Null(addition.NotificationFailure);

        var parts = new CompoundPartState();
        GravitasSerializationHarness.Populate(parts,
            GravitasSerializationHarness.Serialize(target.Collider.CapturePartState(), transport), transport);
        var copy = restored.CreateBody(LSCompoundCollider.FromPartState(parts), Vector3d.Zero,
            FixedQuaternion.Identity, immovable: true);
        GravitasSerializationHarness.Populate(copy.Body,
            GravitasSerializationHarness.Serialize(target.Body, transport), transport);
        if (remove)
        {
            Assert.Equal(addition.PartId, target.Body.TryRemoveCompoundPart(addition.PartId).PartId);
            Assert.Equal(addition.PartId, copy.Body.TryRemoveCompoundPart(addition.PartId).PartId);
        }
        authored.CreateBody(remove ? new LSCompoundCollider(chassis) : new LSCompoundCollider(chassis, extension),
            Vector3d.Zero, FixedQuaternion.Identity, immovable: true);

        var expected = SweepCircle(authored);
        Assert.Equal(expected, SweepCircle(edited));
        Assert.Equal(expected, SweepCircle(restored));
        AssertCrossing(expected.Position.X, remove);
        ReplayConformanceHarness.AssertNextFramesMatch(edited.Context, restored.Context, frameCount: 3);
    }

    private static PhysicsScenarioBuilder CreateScene()
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(1);
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        scene.Context.Settings.DefaultContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.MaxSpeed = (Fixed64)16;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        return scene;
    }

    private static SolidBody2D CreatePlanarBody(PhysicsScenarioBuilder scene, LSCollider2D collider,
        Vector2d position, PhysicsMobilityType role)
    {
        var transform = new FixedTransform(new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity, Vector3d.One);
        var body = new SolidBody2D(new TestMatterAgent(scene.Context, transform), collider) { Mass = Fixed64.One };
        body.Initialize(position, motionType: role);
        return body;
    }

    private static (Vector3d Position, Vector3d Velocity) SweepSphere(PhysicsScenarioBuilder scene)
    {
        var mover = scene.CreateSphere(new Vector3d(-4, 0, 3)).Body;
        mover.AddForce(Vector3d.Right * (Fixed64)8);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        return (mover.Position3d, mover.LinearVelocity);
    }

    private static (Vector2d Position, Vector2d Velocity) SweepCircle(PhysicsScenarioBuilder scene)
    {
        var mover = CreatePlanarBody(scene, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-4, 3), PhysicsMobilityType.Dynamic);
        mover.AddForce(Vector2d.Right * (Fixed64)8);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        return (mover.Position, mover.LinearVelocity);
    }

    private static void AssertCrossing(Fixed64 x, bool removed)
    {
        // A discrete step would cross from -4 to +4 without seeing the extension at Z = 3.
        if (removed)
            Assert.Equal((Fixed64)4, x);
        else
            Assert.True(x <= -Fixed64.Half);
    }
}
