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

public sealed class RuntimeCompoundEditing2DCheckpointTests
{
    private static readonly CompoundColliderPart2D Chassis = CompoundColliderPart2D.Capsule(
        Fixed64.Half, Fixed64.Two, Vector2d.Zero);
    private static readonly CompoundColliderPart2D Temporary = CompoundColliderPart2D.Circle(
        Fixed64.Half, -Vector2d.Right * (Fixed64)3);

    [Theory]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinition2DKind.Circle)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinition2DKind.Capsule)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinition2DKind.AABBox)]
    [InlineData(GravitasSerializationTransport.Json, ColliderShapeDefinition2DKind.ConvexPolygon)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinition2DKind.Circle)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinition2DKind.Capsule)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinition2DKind.AABBox)]
    [InlineData(GravitasSerializationTransport.MemoryPack, ColliderShapeDefinition2DKind.ConvexPolygon)]
#endif
    public void CompactedMembershipAndRetiredSerials_ShouldSurviveCheckpointAndContinueReplay(
        GravitasSerializationTransport transport, ColliderShapeDefinition2DKind kind)
    {
        using var source = CreateContext();
        using var destination = CreateContext();
        var compound = new LSCompoundCollider2D(Chassis, Temporary);
        var body = CreateBody(source, compound);
        compound.Material = PhysicsMaterial.Frictionless;
        Step(source);

        var shape = kind switch
        {
            ColliderShapeDefinition2DKind.Circle => ColliderShapeDefinition2D.Circle(Fixed64.Half, PhysicsMaterial.Frictionless),
            ColliderShapeDefinition2DKind.Capsule => ColliderShapeDefinition2D.Capsule(Fixed64.Half, Fixed64.Two),
            ColliderShapeDefinition2DKind.AABBox => ColliderShapeDefinition2D.AABBox(Vector2d.One),
            ColliderShapeDefinition2DKind.ConvexPolygon => ColliderShapeDefinition2D.ConvexPolygon(
                [new(-1, -1), new(1, -1), new(0, 1)]),
            _ => throw new ArgumentOutOfRangeException(nameof(kind))
        };
        var extension = new CompoundColliderPart2D(shape, Vector2d.Right * (Fixed64)3,
            Fixed64.Half, new Vector2d(Fixed64.One, Fixed64.Two), PhysicsMaterial.Bouncy);
        var chassisId = compound.GetPartIdAt(0);
        var firstTemporaryId = compound.GetPartIdAt(1);
        var append = body.TryAddCompoundPart(extension);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.NotificationFailure);
        var extensionId = append.PartId;

        Assert.Equal(firstTemporaryId, body.TryRemoveCompoundPart(firstTemporaryId).PartId);
        Assert.Equal(extensionId, compound.GetPartIdAt(1));
        append = body.TryAddCompoundPart(Temporary);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        var retiredId = append.PartId;
        Assert.Equal(retiredId, body.TryRemoveCompoundPart(retiredId).PartId);

        body.AddForce(Vector2d.Forward * (Fixed64)3);
        Step(source);
        body.AddTorque(Fixed64.Quarter);
        object membership = GravitasSerializationHarness.Serialize(compound.CapturePartState(), transport);
        object preparedBody = GravitasSerializationHarness.Serialize(body, transport);
        var savedParts = new CompoundPartState2D();
        Assert.Equal(0, savedParts.PartCount);
        GravitasSerializationHarness.Populate(savedParts, membership, transport);
        Assert.Equal(2, savedParts.PartCount);
        Assert.Equal(retiredId.Serial, savedParts.LastIssuedPartSerial);

        var restored = LSCompoundCollider2D.FromPartState(savedParts);
        var restoredBody = CreateBody(destination, restored);
        Step(destination);
        Step(destination);
        GravitasSerializationHarness.Populate(restoredBody, preparedBody, transport);

        Assert.Equal(chassisId, restored.GetPartIdAt(0));
        Assert.Equal(extensionId, restored.GetPartIdAt(1));
        Assert.Equal(PhysicsMaterial.Frictionless, restored.GetPartCollider(0).Material);
        Assert.Equal(PhysicsMaterial.Bouncy, restored.GetPartCollider(1).Material);
        Assert.Equal(extension.Shape, restored.Parts[1].Shape);
        Assert.Equal(extension.LocalOffset, restored.Parts[1].LocalOffset);
        Assert.Equal(extension.LocalRotation, restored.Parts[1].LocalRotation);
        Assert.Equal(extension.LocalScale, restored.Parts[1].LocalScale);
        Assert.Equal(extension.Material, restored.Parts[1].Material);
        Assert.Equal(body.LocalCenterOfMassOffset, restoredBody.LocalCenterOfMassOffset);
        Assert.Equal(body.MomentOfInertia, restoredBody.MomentOfInertia);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, restoredBody.TryRemoveCompoundPart(retiredId).Status);
        ReplayConformanceHarness.AssertNextFramesMatch(source, destination, frameCount: 4);

        var next = body.TryAddCompoundPart(Temporary);
        var restoredNext = restoredBody.TryAddCompoundPart(Temporary);
        Assert.Equal(ColliderReconfigurationStatus.Applied, next.Status);
        Assert.Equal(ColliderReconfigurationStatus.Applied, restoredNext.Status);
        Assert.Equal(retiredId.Serial + 1, next.PartId.Serial);
        Assert.Equal(next.PartId, restoredNext.PartId);
        Assert.Equal(extensionId, body.TryRemoveCompoundPart(extensionId).PartId);
        Assert.Equal(extensionId, restoredBody.TryRemoveCompoundPart(extensionId).PartId);
        Assert.Equal(next.PartId, restored.GetPartIdAt(1));
        Assert.Equal(extensionId, LSCompoundCollider2D.FromPartState(savedParts).GetPartIdAt(1));
        ReplayConformanceHarness.AssertNextFramesMatch(source, destination, frameCount: 4);
    }

    [Theory]
    [InlineData(2, 1UL, 2UL)]
    [InlineData(1, 0UL, 2UL)]
    [InlineData(1, 1UL, 1UL)]
    [InlineData(1, 1UL, 3UL)]
    public void Checkpoint_ShouldRejectInvalidVersionOrSerialSequence(int version, ulong first, ulong second)
    {
        JsonObject payload = CaptureMembershipJson(Chassis, Temporary);
        payload["CompoundPartState2DVersion"] = version;
        payload["Parts"]![0]!["Serial"] = first;
        payload["Parts"]![1]!["Serial"] = second;

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider2D.FromPartState(LoadMembership(payload)));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Checkpoint_ShouldRequireNonemptyMembership(bool omitParts)
    {
        JsonObject payload = CaptureMembershipJson(Chassis);
        if (omitParts)
            payload.Remove("Parts");
        else
            payload["Parts"] = new JsonArray();

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider2D.FromPartState(LoadMembership(payload)));
    }

    [Fact]
    public void Checkpoint_ShouldRejectUndefinedShapesAndNullMembership()
    {
        JsonObject payload = CaptureMembershipJson(Chassis);
        payload["Parts"]![0]!["Kind"] = (byte)ColliderShapeDefinition2DKind.Undefined;

        Assert.ThrowsAny<ArgumentException>(() => LSCompoundCollider2D.FromPartState(LoadMembership(payload)));
        Assert.Throws<ArgumentNullException>("state", () => LSCompoundCollider2D.FromPartState(null!));
    }

    [Fact]
    public void ReplayHashDistinguishesAnExplicitOverrideEqualToTheShapeMaterial()
    {
        var shape = ColliderShapeDefinition2D.Circle(Fixed64.Half, PhysicsMaterial.Bouncy);
        var inherited = new CompoundColliderPart2D(shape);
        var overridden = new CompoundColliderPart2D(shape, Vector2d.Zero, Fixed64.Zero, Vector2d.One, PhysicsMaterial.Bouncy);
        using var first = CreateContext();
        using var second = CreateContext();
        using var restored = CreateContext();
        var body = CreateBody(first, new LSCompoundCollider2D(inherited));
        var other = CreateBody(second, new LSCompoundCollider2D(overridden));
        CreateBody(restored, LSCompoundCollider2D.FromPartState(LoadMembership(CaptureMembershipJson(overridden))));

        Assert.Equal(inherited.Material, overridden.Material);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryReconfigureCompoundParts([inherited], out _, out _));
        Assert.Throws<ArgumentException>(() => other.TryReconfigureCompoundParts([inherited], out _, out _));
        Assert.Equal(second.ComputeReplayHash(), restored.ComputeReplayHash());
        Assert.NotEqual(first.ComputeReplayHash(), second.ComputeReplayHash());
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PartIdsAndRetiredSerials_ShouldContributeToTheReplayHash(bool changeLiveId)
    {
        JsonObject payload = CaptureMembershipJson(Chassis);
        payload["LastIssuedPartSerial"] = 2UL;
        var baseline = LSCompoundCollider2D.FromPartState(LoadMembership(payload));
        if (changeLiveId)
            payload["Parts"]![0]!["Serial"] = 2UL;
        else
            payload["LastIssuedPartSerial"] = 3UL;
        var changed = LSCompoundCollider2D.FromPartState(LoadMembership(payload));

        using var first = CreateContext();
        using var second = CreateContext();
        CreateBody(first, baseline);
        CreateBody(second, changed);

        Assert.Equal(baseline.Parts[0].Shape, changed.Parts[0].Shape);
        Assert.Equal(!changeLiveId, baseline.GetPartIdAt(0) == changed.GetPartIdAt(0));
        Assert.NotEqual(first.ComputeReplayHash(), second.ComputeReplayHash());
    }

    [Fact]
    public void ExhaustedAllocator_ShouldFailAtomicallyEvenAfterLoading()
    {
        JsonObject payload = CaptureMembershipJson(Chassis);
        payload["LastIssuedPartSerial"] = ulong.MaxValue;
        using var context = CreateContext();
        var compound = LSCompoundCollider2D.FromPartState(LoadMembership(payload));
        var body = CreateBody(context, compound);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<OverflowException>(() => body.TryAddCompoundPart(Temporary));
        Assert.Equal(1, compound.PartCount);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    private static JsonObject CaptureMembershipJson(params CompoundColliderPart2D[] parts) =>
        JsonNode.Parse(JsonRecordSerializer.Serialize(new LSCompoundCollider2D(parts).CapturePartState()))!.AsObject();

    private static CompoundPartState2D LoadMembership(JsonObject payload)
    {
        var state = new CompoundPartState2D();
        JsonRecordSerializer.Populate(state, payload.ToJsonString());
        return state;
    }

    private static GravitasWorldContext CreateContext()
    {
        var context = Physics2DTestWorld.CreateContext();
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        return context;
    }

    private static SolidBody2D CreateBody(GravitasWorldContext context, LSCompoundCollider2D collider)
    {
        var transform = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var body = new SolidBody2D(new TestMatterAgent(context, transform), collider)
        {
            Mass = (Fixed64)3,
            GravityScale = Fixed64.Zero
        };
        body.Initialize(Vector2d.Zero);
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
