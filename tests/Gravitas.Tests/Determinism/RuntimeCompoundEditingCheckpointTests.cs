using System;
using System.Text.Json.Nodes;
using Chronicler.Serialization;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class RuntimeCompoundEditingCheckpointTests
{
    [Theory]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinitionKind.Sphere)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinitionKind.Cone)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinitionKind.ConvexMesh)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinitionKind.Sphere)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinitionKind.Cone)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinitionKind.ConvexMesh)]
#endif
    public void EditedCompoundContinuesFromCheckpointWithCompactedPartIds(
        GravitasSerializationTransport transport, ColliderShapeDefinitionKind shapeKind)
    {
        using var source = CreateScenario();
        var chassis = CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, Vector3d.Zero);
        var temporary = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Left * Fixed64.Two);
        var shape = shapeKind switch
        {
            ColliderShapeDefinitionKind.Sphere => ColliderShapeDefinition.Sphere(Fixed64.Half),
            ColliderShapeDefinitionKind.Cuboid => ColliderShapeDefinition.Cuboid(Vector3d.One, PhysicsMaterial.Frictionless),
            ColliderShapeDefinitionKind.Cylinder => ColliderShapeDefinition.Cylinder(Fixed64.Half, Fixed64.One),
            ColliderShapeDefinitionKind.Cone => ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One),
            ColliderShapeDefinitionKind.ConvexMesh => MeshTestFixtures.CreateConvexCubeDefinition(MeshInertiaPolicy.SurfaceApproximation),
            _ => throw new System.ArgumentOutOfRangeException(nameof(shapeKind))
        };
        var bumper = new CompoundColliderPart(shape, Vector3d.Right * Fixed64.Two,
            FixedQuaternion.FromAxisAngle(Vector3d.Forward, Fixed64.Half),
            new Vector3d(Fixed64.One, Fixed64.Two, Fixed64.One), PhysicsMaterial.Bouncy);
        var edited = source.CreateBody(new LSCompoundCollider(chassis, temporary), Vector3d.Zero,
            FixedQuaternion.Identity, mass: (Fixed64)3);
        edited.Collider.Material = PhysicsMaterial.Frictionless;
        Step(source.Context);

        CompoundPartId chassisId = edited.Collider.GetPartIdAt(0);
        CompoundPartId temporaryId = edited.Collider.GetPartIdAt(1);
        var append = edited.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        CompoundPartId bumperId = append.PartId;
        Assert.Equal(bumperId, edited.Collider.GetPartIdAt(2));

        var removal = edited.Body.TryRemoveCompoundPart(temporaryId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(temporaryId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(bumperId, edited.Collider.GetPartIdAt(1));

        append = edited.Body.TryAddCompoundPart(temporary);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        CompoundPartId retiredId = append.PartId;
        removal = edited.Body.TryRemoveCompoundPart(retiredId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(retiredId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(2, edited.Collider.PartCount);

        edited.Body.AddForce(Vector3d.Forward * (Fixed64)3);
        Step(source.Context);
        edited.Body.AddTorque(Vector3d.Up * Fixed64.Quarter);

        object savedParts = GravitasSerializationHarness.Serialize(edited.Collider.CapturePartState(), transport);
        object savedBody = GravitasSerializationHarness.Serialize(edited.Body, transport);
        using var destination = CreateScenario();
        var partState = new CompoundPartState();
        Assert.Equal(0, partState.PartCount);
        GravitasSerializationHarness.Populate(partState, savedParts, transport);
        Assert.Equal(2, partState.PartCount);
        Assert.Equal(retiredId.Serial, partState.LastIssuedPartSerial);
        var restored = destination.CreateBody(LSCompoundCollider.FromPartState(partState), Vector3d.Zero,
            FixedQuaternion.Identity);
        Step(destination.Context);
        Step(destination.Context);
        GravitasSerializationHarness.Populate(restored.Body, savedBody, transport);

        Assert.Equal(edited.Body.Mass, restored.Body.Mass);
        Assert.Equal(edited.Body.LocalCenterOfMassOffset, restored.Body.LocalCenterOfMassOffset);
        Assert.Equal(edited.Body.InverseInertiaTensor, restored.Body.InverseInertiaTensor);
        Assert.Equal(chassisId, restored.Collider.GetPartIdAt(0));
        Assert.Equal(bumperId, restored.Collider.GetPartIdAt(1));
        Assert.Equal(PhysicsMaterial.Frictionless, restored.Collider.GetPartCollider(0).Material);
        Assert.Equal(PhysicsMaterial.Bouncy, restored.Collider.GetPartCollider(1).Material);
        Assert.True(restored.Collider.Parts[1].MatchesAuthoredPart(bumper));
        removal = restored.Body.TryRemoveCompoundPart(retiredId);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, removal.Status);
        Assert.Equal(default, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, destination.Context, frameCount: 4);

        var sourceAppend = edited.Body.TryAddCompoundPart(temporary);
        Assert.Equal(ColliderReconfigurationStatus.Applied, sourceAppend.Status);
        Assert.Null(sourceAppend.Blocker.Collider3D);
        Assert.Null(sourceAppend.NotificationFailure);
        var restoredAppend = restored.Body.TryAddCompoundPart(temporary);
        Assert.Equal(ColliderReconfigurationStatus.Applied, restoredAppend.Status);
        Assert.Null(restoredAppend.Blocker.Collider3D);
        Assert.Null(restoredAppend.NotificationFailure);
        Assert.Equal(retiredId.Serial + 1, restoredAppend.PartId.Serial);
        Assert.Equal(sourceAppend.PartId, restoredAppend.PartId);

        removal = edited.Body.TryRemoveCompoundPart(bumperId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(bumperId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        removal = restored.Body.TryRemoveCompoundPart(bumperId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(bumperId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(2, restored.Collider.PartCount);
        Assert.Equal(restoredAppend.PartId, restored.Collider.GetPartIdAt(1));
        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, destination.Context, frameCount: 4);
    }

    [Fact]
    public void ReplayHashDistinguishesAnExplicitOverrideEqualToTheShapeMaterial()
    {
        var shape = ColliderShapeDefinition.Sphere(Fixed64.Half, PhysicsMaterial.Bouncy);
        var inherited = new CompoundColliderPart(shape);
        var overridden = new CompoundColliderPart(shape, Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One, PhysicsMaterial.Bouncy);
        using var first = CreateScenario();
        using var second = CreateScenario();
        using var restored = CreateScenario();
        var body = first.CreateBody(new LSCompoundCollider(inherited), Vector3d.Zero, FixedQuaternion.Identity);
        var other = second.CreateBody(new LSCompoundCollider(overridden), Vector3d.Zero, FixedQuaternion.Identity);
        restored.CreateBody(LSCompoundCollider.FromPartState(PopulateState(CaptureStateJson(overridden))),
            Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(inherited.Material, overridden.Material);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.Body.TryReconfigureCompoundParts([inherited], out _, out _));
        Assert.Throws<ArgumentException>(() => other.Body.TryReconfigureCompoundParts([inherited], out _, out _));
        Assert.Equal(second.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        Assert.NotEqual(first.Context.ComputeReplayHash(), second.Context.ComputeReplayHash());
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundPartHistoryContributesToReplayHash(bool changeLiveId)
    {
        var part = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero);
        JsonObject state = CaptureStateJson(part);
        state["LastIssuedPartSerial"] = 2UL;
        var baseline = LSCompoundCollider.FromPartState(PopulateState(state));

        if (changeLiveId)
            state["Parts"]![0]!["Serial"] = 2UL;
        else
            state["LastIssuedPartSerial"] = 3UL;
        var changed = LSCompoundCollider.FromPartState(PopulateState(state));

        using var first = CreateScenario();
        using var second = CreateScenario();
        first.CreateBody(baseline, Vector3d.Zero, FixedQuaternion.Identity);
        second.CreateBody(changed, Vector3d.Zero, FixedQuaternion.Identity);

        Assert.True(baseline.Parts[0].MatchesAuthoredPart(changed.Parts[0]));
        Assert.Equal(!changeLiveId, baseline.GetPartIdAt(0) == changed.GetPartIdAt(0));
        Assert.NotEqual(first.Context.ComputeReplayHash(), second.Context.ComputeReplayHash());
    }

    [Theory]
    [InlineData(2, 2UL, 1UL, 2UL)]
    [InlineData(1, 2UL, 0UL, 2UL)]
    [InlineData(1, 2UL, 1UL, 1UL)]
    [InlineData(1, 2UL, 2UL, 1UL)]
    [InlineData(1, 2UL, 1UL, 3UL)]
    public void CompoundPartCheckpointRejectsInvalidIdentityState(int version, ulong lastIssued, ulong first, ulong second)
    {
        var part = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero);
        JsonObject state = CaptureStateJson(part, part);
        state["CompoundPartStateVersion"] = version;
        state["LastIssuedPartSerial"] = lastIssued;
        state["Parts"]![0]!["Serial"] = first;
        state["Parts"]![1]!["Serial"] = second;

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider.FromPartState(PopulateState(state)));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundPartCheckpointRequiresNonemptyMembership(bool omitParts)
    {
        JsonObject state = CaptureStateJson(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero));
        if (omitParts)
            state.Remove("Parts");
        else
            state["Parts"] = new JsonArray();

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider.FromPartState(PopulateState(state)));
    }

    [Fact]
    public void CompoundPartCheckpointRequiresAStateToRestore()
    {
        Assert.Throws<ArgumentNullException>("state", () => LSCompoundCollider.FromPartState(null!));
    }

    [Fact]
    public void CompoundPartCheckpointRejectsAnUndefinedShape()
    {
        JsonObject state = CaptureStateJson(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero));
        state["Parts"]![0]!["Kind"] = (byte)ColliderShapeDefinitionKind.Undefined;

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider.FromPartState(PopulateState(state)));
    }

    [Fact]
    public void CompoundPartAllocatorExhaustionSurvivesRetirementAndCheckpointRestore()
    {
        var part = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero);
        JsonObject state = CaptureStateJson(part);
        state["LastIssuedPartSerial"] = ulong.MaxValue - 1;
        using var source = CreateScenario();
        var body = source.CreateBody(LSCompoundCollider.FromPartState(PopulateState(state)),
            Vector3d.Zero, FixedQuaternion.Identity);

        var append = body.Body.TryAddCompoundPart(part);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        CompoundPartId finalId = append.PartId;
        Assert.Equal(ulong.MaxValue, finalId.Serial);
        Assert.Null(append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        var removal = body.Body.TryRemoveCompoundPart(finalId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(finalId, removal.PartId);
        Assert.Null(removal.NotificationFailure);

        using var destination = CreateScenario();
        CompoundPartState restoredState = new();
        JsonRecordSerializer.Populate(restoredState, JsonRecordSerializer.Serialize(body.Collider.CapturePartState()));
        var restored = destination.CreateBody(LSCompoundCollider.FromPartState(restoredState),
            Vector3d.Zero, FixedQuaternion.Identity);
        var before = destination.Context.ComputeReplayHash();

        Assert.False(restored.Collider.TryGetPartIndex(finalId, out int index));
        Assert.Equal(-1, index);
        Assert.Throws<OverflowException>(() => restored.Body.TryAddCompoundPart(part));
        Assert.Equal(before, destination.Context.ComputeReplayHash());
    }

    private static JsonObject CaptureStateJson(params CompoundColliderPart[] parts) =>
        JsonNode.Parse(JsonRecordSerializer.Serialize(new LSCompoundCollider(parts).CapturePartState()))!.AsObject();

    private static CompoundPartState PopulateState(JsonObject json)
    {
        CompoundPartState state = new();
        JsonRecordSerializer.Populate(state, json.ToJsonString());
        return state;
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
