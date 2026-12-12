using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class RuntimeCompoundEditingCheckpointTests
{
    public static TheoryData<GravitasSerializationTransport> Transports =>
        GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(Transports))]
    public void EditedCompoundContinuesFromCheckpointWithHostOwnedParts(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder source = CreateScenario();
        var capsule = CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, Vector3d.Zero);
        var sphere = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right * Fixed64.Two);
        var edited = source.CreateBody(new LSCompoundCollider(capsule), Vector3d.Zero,
            FixedQuaternion.Identity, mass: (Fixed64)3);
        Step(source.Context);

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryAppendCompoundPart(sphere, out var blocker, out var appendFailure));
        Assert.Null(blocker);
        Assert.Null(appendFailure);
        Assert.Equal(2, edited.Collider.PartCount);
        edited.Body.AddForce(Vector3d.Forward * (Fixed64)3);
        Step(source.Context);
        edited.Body.AddTorque(Vector3d.Up * Fixed64.Quarter);

        CompoundColliderPart[] savedParts = edited.Collider.Parts.ToArray();
        object savedBody = GravitasSerializationHarness.Serialize(edited.Body, transport);
        using PhysicsScenarioBuilder destination = CreateScenario();
        var restored = destination.CreateBody(new LSCompoundCollider(savedParts), Vector3d.Zero,
            FixedQuaternion.Identity);
        Step(destination.Context);
        Step(destination.Context);
        GravitasSerializationHarness.Populate(restored.Body, savedBody, transport);

        Assert.Equal(edited.Body.Mass, restored.Body.Mass);
        Assert.Equal(edited.Body.LocalCenterOfMassOffset, restored.Body.LocalCenterOfMassOffset);
        Assert.Equal(edited.Body.InverseInertiaTensor, restored.Body.InverseInertiaTensor);
        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, destination.Context, frameCount: 4);

        edited.Body.RemoveLastCompoundPart(out var sourceRemovalFailure);
        restored.Body.RemoveLastCompoundPart(out var restoredRemovalFailure);
        Assert.Null(sourceRemovalFailure);
        Assert.Null(restoredRemovalFailure);
        Assert.Equal(1, edited.Collider.PartCount);
        Assert.Equal(1, restored.Collider.PartCount);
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
