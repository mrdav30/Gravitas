using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class RuntimeCompoundEditingCheckpointTests
{
    [Theory]
    [InlineData(GravitasSerializationTransport.Json, false)]
    [InlineData(GravitasSerializationTransport.Json, true)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(GravitasSerializationTransport.MemoryPack, false)]
    [InlineData(GravitasSerializationTransport.MemoryPack, true)]
#endif
    public void EditedCompoundContinuesFromCheckpointWithHostOwnedParts(
        GravitasSerializationTransport transport, bool cone)
    {
        using var source = CreateScenario();
        var chassis = CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, Vector3d.Zero);
        Vector3d offset = Vector3d.Right * Fixed64.Two;
        var bumper = cone
            ? CompoundColliderPart.Cone(Fixed64.Half, Fixed64.One, offset)
            : CompoundColliderPart.Cuboid(Vector3d.One, offset);
        var edited = source.CreateBody(new LSCompoundCollider(chassis), Vector3d.Zero,
            FixedQuaternion.Identity, mass: (Fixed64)3);
        Step(source.Context);

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryAddCompoundPart(bumper, out var blocker, out var appendFailure));
        Assert.Null(blocker);
        Assert.Null(appendFailure);
        Assert.Equal(2, edited.Collider.PartCount);
        edited.Body.AddForce(Vector3d.Forward * (Fixed64)3);
        Step(source.Context);
        edited.Body.AddTorque(Vector3d.Up * Fixed64.Quarter);

        CompoundColliderPart[] savedParts = edited.Collider.Parts.ToArray();
        object savedBody = GravitasSerializationHarness.Serialize(edited.Body, transport);
        using var destination = CreateScenario();
        var restored = destination.CreateBody(new LSCompoundCollider(savedParts), Vector3d.Zero,
            FixedQuaternion.Identity);
        Step(destination.Context);
        Step(destination.Context);
        GravitasSerializationHarness.Populate(restored.Body, savedBody, transport);

        Assert.Equal(edited.Body.Mass, restored.Body.Mass);
        Assert.Equal(edited.Body.LocalCenterOfMassOffset, restored.Body.LocalCenterOfMassOffset);
        Assert.Equal(edited.Body.InverseInertiaTensor, restored.Body.InverseInertiaTensor);
        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, destination.Context, frameCount: 4);

        edited.Body.RemoveCompoundPartAt(0, out var removalFailure);
        Assert.Null(removalFailure);
        restored.Body.RemoveCompoundPartAt(0, out removalFailure);
        Assert.Null(removalFailure);
        Assert.Equal(1, edited.Collider.PartCount);
        Assert.Equal(1, restored.Collider.PartCount);
        Assert.Equal(bumper.Shape, restored.Collider.Parts[0].Shape);
        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, destination.Context, frameCount: 4);
    }

    private static PhysicsScenarioBuilder CreateScenario()
    {
        var scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.SetFrameRate(8);
        scenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        scenario.Context.Environment.AirDensity = Fixed64.Zero;
        scenario.Context.Environment.DampingFactor = Fixed64.Zero;
        return scenario;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
