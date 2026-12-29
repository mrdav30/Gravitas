using System;
using System.Collections.Generic;
using Chronicler.Serialization;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Spatial;
using Xunit;

namespace Gravitas.Tests.Serialization;

public sealed class SolidBodySerializationTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    public static TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType> CrossRoleTransports
    {
        get
        {
            var cases = new TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType>();
            AddCrossRoleCases(cases, GravitasSerializationTransport.Json);
#if !GRAVITAS_DISABLE_MEMORYPACK
            AddCrossRoleCases(cases, GravitasSerializationTransport.MemoryPack);
#endif
            return cases;
        }
    }

    public static TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType> StaticDynamicCrossRoleTransports
    {
        get
        {
            var cases = new TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType>();
            AddStaticDynamicCrossRoleCases(cases, GravitasSerializationTransport.Json);
#if !GRAVITAS_DISABLE_MEMORYPACK
            AddStaticDynamicCrossRoleCases(cases, GravitasSerializationTransport.MemoryPack);
#endif
            return cases;
        }
    }

    public static TheoryData<string, FixedQuaternion> RotationAdmissionCases => new()
    {
        { "zero", FixedQuaternion.Zero },
        { "scaled", new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero, (Fixed64)2) },
        { "saturated", new FixedQuaternion(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.MaxValue) },
        { "near-unit", new FixedQuaternion(Fixed64.Epsilon, Fixed64.Zero, Fixed64.Zero, Fixed64.One) }
    };

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_LegacyStepOffsetIsIgnoredAndOmittedOnSave(GravitasSerializationTransport transport)
    {
        using var live = PhysicsScenarioBuilder.Create();
        using var restored = PhysicsScenarioBuilder.Create();
        var source = live.CreateSphere(Vector3d.Up).Body;
        var target = restored.CreateSphere(Vector3d.Zero).Body;
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        object legacy = GravitasSerializationHarness.Set(payload, "StepOffset", Fixed64.Two);

        GravitasSerializationHarness.Populate(target, legacy, transport);

        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        var saved = GravitasSerializationHarness.Serialize(target, transport);
        if (saved is string json)
            Assert.DoesNotContain("StepOffset", json);
        else
            Assert.Equal((byte[])saved, (byte[])GravitasSerializationHarness.Remove(saved, "StepOffset"));
        live.Context.Simulate();
        live.Context.LateSimulate();
        restored.Context.Simulate();
        restored.Context.LateSimulate();
        Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_DissipationSettings_ShouldRetainSleepAndContinue(GravitasSerializationTransport transport)
    {
        using var sourceScenario = PhysicsScenarioBuilder.Create();
        SolidBody source = sourceScenario.CreateSphere(Vector3d.Zero).Body;
        source.LinearDragCoefficient = Fixed64.Half;
        source.AngularDragCoefficient = Fixed64.Quarter;
        source.AngularDampingScale = Fixed64.Two;
        source.LinearDragMode = LinearDragMode.Quadratic;
        source.QuadraticDragCoefficient = Fixed64.Half;
        source.CheckGround();
        source.Sleep();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using var targetScenario = PhysicsScenarioBuilder.Create();
        SolidBody target = targetScenario.CreateSphere(Vector3d.Zero).Body;
        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsSleeping.Should().BeTrue();
        target.LinearDragCoefficient.Should().Be(Fixed64.Half);
        target.AngularDragCoefficient.Should().Be(Fixed64.Quarter);
        target.AngularDampingScale.Should().Be(Fixed64.Two);
        target.LinearDragMode.Should().Be(LinearDragMode.Quadratic);
        target.QuadraticDragCoefficient.Should().Be(Fixed64.Half);
        targetScenario.Context.ComputeReplayHash().Should().Be(sourceScenario.Context.ComputeReplayHash());

        foreach (SolidBody body in new[] { source, target })
        {
            body.AddLinearImpulse(Vector3d.Right);
            body.AddAngularImpulse(Vector3d.Up * Fixed64.FromFraction(1, 16));
            body.Context.Simulate();
            body.Context.LateSimulate();
        }
        targetScenario.Context.ComputeReplayHash().Should().Be(sourceScenario.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_OmittedDissipationSettings_ShouldUseLegacyDefaults(GravitasSerializationTransport transport)
    {
        using var sourceScenario = PhysicsScenarioBuilder.Create();
        SolidBody source = sourceScenario.CreateSphere(Vector3d.Zero).Body;
        source.LinearDragCoefficient = Fixed64.Zero;
        source.AngularDragCoefficient = Fixed64.Zero;
        source.Sleep();
        // Both v3 drag keys are omitted at zero. The new scale is likewise omitted at its schema default.
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using var targetScenario = PhysicsScenarioBuilder.Create();
        SolidBody target = targetScenario.CreateSphere(Vector3d.Zero).Body;
        target.AngularDampingScale = Fixed64.Two;
        target.LinearDragMode = LinearDragMode.Quadratic;
        target.QuadraticDragCoefficient = Fixed64.Half;
        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsSleeping.Should().BeTrue();
        target.LinearDragCoefficient.Should().Be(Fixed64.Zero);
        target.AngularDragCoefficient.Should().Be(Fixed64.Zero);
        target.AngularDampingScale.Should().Be(Fixed64.One);
        target.LinearDragMode.Should().Be(LinearDragMode.Empirical);
        target.QuadraticDragCoefficient.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_NegativeDissipationSetting_ShouldRejectBeforePublishing(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody body = scene.CreateSphere(Vector3d.Zero).Body;
        body.Sleep();
        var originalHash = scene.Context.ComputeReplayHash();
        object saved = GravitasSerializationHarness.Serialize(body, transport);

        foreach (string key in new[]
            { nameof(SolidBody.LinearDragCoefficient), nameof(SolidBody.AngularDragCoefficient),
              nameof(SolidBody.AngularDampingScale), nameof(SolidBody.QuadraticDragCoefficient) })
        {
            object payload = transport == GravitasSerializationTransport.Json
                ? SerializationPayloadEditor.SetJsonValue((string)saved, -Fixed64.Epsilon, key)
#if !GRAVITAS_DISABLE_MEMORYPACK
                : SerializationPayloadEditor.SetMemoryPackValue((byte[])saved, -Fixed64.Epsilon, key);
#else
                : throw new NotSupportedException();
#endif
            Action populate = () => GravitasSerializationHarness.Populate(body, payload, transport);
            populate.Should().Throw<ArgumentOutOfRangeException>().WithParameterName(key);
            scene.Context.ComputeReplayHash().Should().Be(originalHash);
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_UnknownLinearDragMode_ShouldRejectBeforePublishing(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody body = scene.CreateSphere(Vector3d.Zero).Body;
        body.Sleep();
        var originalHash = scene.Context.ComputeReplayHash();
        object saved = GravitasSerializationHarness.Serialize(body, transport);
        const string key = nameof(SolidBody.LinearDragMode);
        var invalidMode = (LinearDragMode)byte.MaxValue;
        object payload = transport == GravitasSerializationTransport.Json
            ? SerializationPayloadEditor.SetJsonValue((string)saved, invalidMode, key)
#if !GRAVITAS_DISABLE_MEMORYPACK
            : SerializationPayloadEditor.SetMemoryPackValue((byte[])saved, invalidMode, key);
#else
            : throw new NotSupportedException();
#endif

        Action populate = () => GravitasSerializationHarness.Populate(body, payload, transport);

        populate.Should().Throw<ArgumentOutOfRangeException>().WithParameterName(key);
        scene.Context.ComputeReplayHash().Should().Be(originalHash);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_GroundNormalThreshold_ShouldRetainSavedSleepAndProbeTiming(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        SolidBody source = sourceScenario.CreateSphere(Vector3d.Zero).Body;
        source.GroundMinNormalDot = Fixed64.FromFraction(3, 4);
        source.CheckGround();
        source.Sleep();
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        SolidBody target = targetScenario.CreateSphere(Vector3d.Zero).Body;

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsSleeping.Should().BeTrue();
        target.GroundMinNormalDot.Should().Be(source.GroundMinNormalDot);
        targetScenario.Context.ComputeReplayHash().Should().Be(sourceScenario.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_LegacyZeroRotation_ShouldContinueLikeIdentity(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder control = PhysicsScenarioBuilder.Create();
        SolidBody source = control.CreateSphere(Vector3d.Right).Body;
        object saved = GravitasSerializationHarness.Serialize(source, transport);
        object legacy = transport == GravitasSerializationTransport.Json
            ? SerializationPayloadEditor.SetJsonValue((string)saved, FixedQuaternion.Zero, "Rotation")
#if !GRAVITAS_DISABLE_MEMORYPACK
            : SerializationPayloadEditor.SetMemoryPackValue((byte[])saved, FixedQuaternion.Zero, "Rotation");
#else
            : throw new NotSupportedException();
#endif
        using PhysicsScenarioBuilder restored = PhysicsScenarioBuilder.Create();
        SolidBody target = restored.CreateSphere(Vector3d.Right).Body;
        GravitasSerializationHarness.Populate(target, legacy, transport);
        target.Rotation.Should().Be(FixedQuaternion.Identity);
        restored.Context.ComputeReplayHash().Should().Be(control.Context.ComputeReplayHash());

        control.Context.Simulate();
        restored.Context.Simulate();
        control.Context.LateSimulate();
        restored.Context.LateSimulate();
        restored.Context.ComputeReplayHash().Should().Be(control.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_OmittedDefaultGroundNormalThreshold_ShouldRestoreHalf(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        SolidBody source = sourceScenario.CreateSphere(Vector3d.Zero).Body;
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        if (transport == GravitasSerializationTransport.Json)
            ((string)payload).Should().NotContain("GroundMinNormalDot");
        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        SolidBody target = targetScenario.CreateSphere(Vector3d.Zero).Body;
        target.GroundMinNormalDot = Fixed64.One;

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.GroundMinNormalDot.Should().Be(Fixed64.Half);
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(2)]
    public void RecordData_InvalidGroundNormalThreshold_ShouldRejectBeforePublishingBodyState(int value)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = scenario.CreateSphere(Vector3d.Zero).Body;
        var payload = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["GroundMinNormalDot"] = (Fixed64)value,
            ["HeightPos"] = (Fixed64)7
        });
        var before = scenario.Context.ComputeReplayHash();

        Action load = () => body.RecordData(payload);

        load.Should().Throw<ArgumentException>();
        scenario.Context.ComputeReplayHash().Should().Be(before);
    }

    [Theory]
    [InlineData((byte)4)]
    [InlineData(byte.MaxValue)]
    public void RecordData_WithUndefinedContinuousCollisionMode_ShouldRejectWithoutPublishingValue(byte rawValue)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        body.Body.ContinuousCollisionMode = ContinuousCollisionMode.Auto;
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["ContinuousCollisionMode"] = (ContinuousCollisionMode)rawValue
        });

        Action action = () => body.Body.RecordData(chronicler);

        action.Should().Throw<ArgumentOutOfRangeException>();
        body.Body.ContinuousCollisionMode.Should().Be(ContinuousCollisionMode.Auto);
    }

    [Fact]
    public void RecordData_WithUndefinedMotionType_ShouldRejectBeforeMutatingAuthoritativeState()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        Vector3d initialLinearVelocity = new(Fixed64.One, (Fixed64)2, (Fixed64)3);
        body.Body.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = initialLinearVelocity
        }));
        int dynamicId = body.Body.DynamicId;
        int colliderId = body.Collider.Id;
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotionType"] = (PhysicsMobilityType)byte.MaxValue,
            ["Debug"] = true,
            ["Position2d"] = new Vector2d((Fixed64)7, (Fixed64)8),
            ["HeightPos"] = (Fixed64)9,
            ["LinearVelocity"] = new Vector3d(Fixed64.Zero, Fixed64.Zero, (Fixed64)(-1))
        });

        Action action = () => body.Body.RecordData(chronicler);

        action.Should().Throw<ArgumentOutOfRangeException>();
        body.Body.MotionType.Should().Be(PhysicsMobilityType.Dynamic);
        body.Body.Debug.Should().BeFalse();
        body.Body.Position3d.Should().Be(Vector3d.Zero);
        body.Body.LinearVelocity.Should().Be(initialLinearVelocity);
        body.Body.DynamicId.Should().Be(dynamicId);
        body.Collider.Id.Should().Be(colliderId);
        scenario.Context.Physics.BodyCount.Should().Be(1);
    }

    [Fact]
    public void RecordData_WithUndefinedFreezeAxes_ShouldRejectBeforeMutatingAuthoritativeState()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["FreezeAxes"] = (BodyFreezeAxes3D)byte.MaxValue,
            ["Position2d"] = new Vector2d((Fixed64)7, (Fixed64)8),
            ["HeightPos"] = (Fixed64)9
        });

        Action action = () => body.Body.RecordData(chronicler);

        action.Should().Throw<ArgumentException>();
        body.Body.FreezeAxes.Should().Be(BodyFreezeAxes3D.None);
        body.Body.Position3d.Should().Be(Vector3d.Zero);
        body.Body.DynamicId.Should().Be(0);
        scenario.Context.Physics.BodyCount.Should().Be(1);
    }

    [Theory]
    [MemberData(nameof(CrossRoleTransports))]
    public void PopulateAcrossMotionTypes_ShouldReconcileRegistrationAndPreserveLoadedMotion(
        GravitasSerializationTransport transport,
        PhysicsMobilityType sourceMotionType,
        PhysicsMobilityType targetMotionType)
    {
        Vector3d loadedLinearVelocity = new((Fixed64)3, (Fixed64)(-2), Fixed64.Half);
        Vector3d loadedAngularVelocity = new(Fixed64.Half, Fixed64.One, (Fixed64)(-1));
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = CreateSphere(sourceScenario, sourceMotionType);
        source.Body.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = loadedLinearVelocity,
            ["AngularVelocity"] = loadedAngularVelocity
        }));
        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = CreateSphere(targetScenario, targetMotionType);
        LSSphereCollider targetCollider = target.Collider;
        FixedTransform targetTransform = target.Body.Agent.Transform;
        int colliderId = targetCollider.Id;

        GravitasSerializationHarness.Populate(target.Body, payload, transport);

        target.Body.MotionType.Should().Be(sourceMotionType);
        target.Body.LinearVelocity.Should().Be(loadedLinearVelocity);
        target.Body.AngularVelocity.Should().Be(loadedAngularVelocity);
        target.Body.Agent.Transform.Should().BeSameAs(targetTransform);
        target.Body.Collider.Should().BeSameAs(targetCollider);
        targetCollider.Body.Should().BeSameAs(target.Body);
        targetCollider.Id.Should().Be(colliderId);
        targetCollider.IsStatic.Should().Be(sourceMotionType == PhysicsMobilityType.Static);
        target.Body.DynamicId.Should().Be(sourceMotionType == PhysicsMobilityType.Static ? -1 : 0);
        targetScenario.Context.Physics.BodyCount.Should().Be(sourceMotionType == PhysicsMobilityType.Static ? 0 : 1);
    }

    [Theory]
    [MemberData(nameof(StaticDynamicCrossRoleTransports))]
    public void PopulateAcrossMotionTypesIntoDeactivatedShell_ShouldLoadRoleWithoutRegisteringBody(
        GravitasSerializationTransport transport,
        PhysicsMobilityType sourceMotionType,
        PhysicsMobilityType targetMotionType)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = CreateSphere(sourceScenario, sourceMotionType);
        source.Body.Deactivate();
        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = CreateSphere(targetScenario, targetMotionType);
        target.Body.Deactivate();

        GravitasSerializationHarness.Populate(target.Body, payload, transport);

        target.Body.Active.Should().BeFalse();
        target.Body.MotionType.Should().Be(sourceMotionType);
        target.Body.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetScenario.Context.Physics.BodyCount.Should().Be(0);
        targetScenario.Context.Physics.ColliderCount.Should().Be(0);
    }

    [Theory]
    [InlineData(PhysicsMobilityType.Dynamic)]
    [InlineData(PhysicsMobilityType.Static)]
    public void RecordData_SameOrDifferentRoleLoadAfterContextReset_ShouldRejectBeforeMutatingState(
        PhysicsMobilityType loadedMotionType)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = CreateSphere(scenario, PhysicsMobilityType.Dynamic);
        Vector3d originalPosition = body.Body.Position3d;
        scenario.Context.Reset();
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotionType"] = loadedMotionType,
            ["Position2d"] = Vector2d.Right
        });

        Action load = () => body.Body.RecordData(chronicler);

        load.Should().Throw<InvalidOperationException>();
        body.Body.MotionType.Should().Be(PhysicsMobilityType.Dynamic);
        body.Body.Position3d.Should().Be(originalPosition);
        body.Body.DynamicId.Should().Be(0);
        scenario.Context.Physics.BodyCount.Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(RotationAdmissionCases))]
    public void RecordData_LoadingRotation_ShouldNormalizeBeforePublishingRuntimeState(
        string _,
        FixedQuaternion loadedRotation)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["Rotation"] = loadedRotation
        });

        body.Body.RecordData(chronicler);

        FixedQuaternion expected = loadedRotation.Normalized;
        body.Body.Rotation.Should().Be(expected);
        body.Body.VisualRotation.Should().Be(expected);
        body.Body.RotationTransform.WorldRotation.Should().Be(expected);
        body.Collider.Rotation.Should().Be(expected);
    }

    [Fact]
    public void RecordData_BeforeHostBinding_ShouldDeferShapeRebuildUntilInitialization()
    {
        var collider = new LSSphereCollider();
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["Radius"] = (Fixed64)2
        });

        collider.RecordData(chronicler);

        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        collider.InitializeWithNoBody(new TestMatterAgent(scenario.Context));

        collider.Radius.Should().Be((Fixed64)2);
        collider.BoundsMin.Should().Be(Vector3d.One * (Fixed64)(-2));
        collider.BoundsMax.Should().Be(Vector3d.One * (Fixed64)2);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderIntoDeactivatedShell_ShouldNotPartitionUnregisteredIdentity(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        targetScenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSSphereCollider target = targetScenario.CreateStaticSphere(Vector3d.Zero);
        targetScenario.Context.MixedCollisions.Refresh3DColliderPartition(target);
        target.Deactivate();
        target.Id.Should().Be(-1);

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.IsActive.Should().BeTrue();
        target.Id.Should().Be(-1);
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        (target.PartitionCoordinates?.Count ?? 0).Should().Be(0);
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        targetScenario.Context.Physics.ColliderCount.Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveBodyIntoRegisteredShell_ShouldReleaseRuntimeRegistration(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = sourceScenario.CreateSphere(Vector3d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source.Body, transport);
        source.Body.Deactivate();
        object inactivePayload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = targetScenario.CreateSphere(Vector3d.Zero);
        targetScenario.Context.Physics.BodyCount.Should().Be(1);
        targetScenario.Context.Physics.ColliderCount.Should().Be(1);

        GravitasSerializationHarness.Populate(target.Body, inactivePayload, transport);

        target.Body.Active.Should().BeFalse();
        target.Body.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetScenario.Context.Physics.BodyCount.Should().Be(0);
        targetScenario.Context.Physics.ColliderCount.Should().Be(0);
        target.Collider.IsPartitioned.Should().BeFalse();
        target.Collider.IsMixedPartitioned.Should().BeFalse();

        target.Body.Deactivate();

        targetScenario.Context.Physics.BodyCount.Should().Be(0);
        targetScenario.Context.Physics.ColliderCount.Should().Be(0);

        GravitasSerializationHarness.Populate(target.Body, activePayload, transport);

        target.Body.Active.Should().BeFalse();
        target.Body.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetScenario.Context.Physics.BodyCount.Should().Be(0);
        targetScenario.Context.Physics.ColliderCount.Should().Be(0);

        target.Body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);

        target.Body.Active.Should().BeTrue();
        target.Body.DynamicId.Should().Be(0);
        target.Collider.Id.Should().Be(0);
        targetScenario.Context.Physics.BodyCount.Should().Be(1);
        targetScenario.Context.Physics.ColliderCount.Should().Be(1);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreAuthoritativeBodyAndColliderStateWithoutReplacingHostTransform(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = sourceScenario.CreateSphere(
            new Vector3d((Fixed64)3, Fixed64.Half, (Fixed64)(-2)),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, (Fixed64)35, Fixed64.Zero),
            mass: (Fixed64)4,
            isKinematic: true);
        source.Body.GroundProbeMode = GroundProbeMode.SweptSphere;
        source.Body.GroundProbeRadius = Fixed64.FromFraction(1, 3);
        source.Body.GroundMinNormalDot = Fixed64.FromFraction(3, 4);
        source.Body.FreezeAxes = BodyFreezeAxes3D.Position | BodyFreezeAxes3D.RotationY;
        source.Body.SleepEnabled = false;
        source.Body.SleepFrameThreshold = 9;
        source.Body.SleepLinearSpeedThreshold = Fixed64.FromFraction(1, 64);
        source.Body.SleepAngularSpeedThreshold = Fixed64.FromFraction(1, 32);
        source.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.Body.LocalCenterOfMassOffset = new Vector3d(Fixed64.FromFraction(1, 4), Fixed64.FromFraction(1, 8), -Fixed64.FromFraction(1, 2));
        source.Collider.Material = PhysicsMaterialTestHelper.WithFrictionAndRestitution(
            Fixed64.FromFraction(5, 4),
            Fixed64.FromFraction(3, 4));
        source.Body.GravityScale = Fixed64.FromFraction(3, 8);
        source.Collider.Radius = Fixed64.FromFraction(3, 2);
        source.Collider.LocalOffset = new Vector3d(Fixed64.Half, Fixed64.FromFraction(1, 4), -Fixed64.Half);
        source.Collider.Layer = new PhysicsLayer(4);
        source.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(new PhysicsLayer(2), new PhysicsLayer(7));
        source.Collider.Simulate();

        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = targetScenario.CreateSphere(
            Vector3d.Zero,
            FixedQuaternion.Identity,
            mass: Fixed64.One);
        FixedTransform targetTransform = target.Body.Agent.Transform;

        GravitasSerializationHarness.Populate(target.Body, payload, transport);

        target.Body.Active.Should().BeTrue();
        target.Body.Position3d.Should().Be(source.Body.Position3d);
        target.Body.Rotation.Should().Be(source.Body.Rotation);
        target.Body.Mass.Should().Be(source.Body.Mass);
        target.Body.FreezeAxes.Should().Be(source.Body.FreezeAxes);
        target.Body.IsPositionFullyFrozen.Should().BeTrue();
        target.Body.IsKinematic.Should().BeTrue();
        target.Body.GroundProbeMode.Should().Be(GroundProbeMode.SweptSphere);
        target.Body.GroundProbeRadius.Should().Be(Fixed64.FromFraction(1, 3));
        target.Body.GroundMinNormalDot.Should().Be(Fixed64.FromFraction(3, 4));
        target.Body.SleepEnabled.Should().BeFalse();
        target.Body.SleepFrameThreshold.Should().Be(9);
        target.Body.SleepLinearSpeedThreshold.Should().Be(Fixed64.FromFraction(1, 64));
        target.Body.SleepAngularSpeedThreshold.Should().Be(Fixed64.FromFraction(1, 32));
        target.Body.ContinuousCollisionMode.Should().Be(ContinuousCollisionMode.Continuous);
        target.Body.LocalCenterOfMassOffset.Should().Be(source.Body.LocalCenterOfMassOffset);
        target.Body.WorldCenterOfMass.Should().Be(source.Body.WorldCenterOfMass);
        target.Collider.Material.Should().Be(source.Collider.Material);
        target.Body.GravityScale.Should().Be(source.Body.GravityScale);
        target.Body.PositionTransform.Should().BeSameAs(targetTransform);
        target.Body.RotationTransform.Should().BeSameAs(targetTransform);
        targetTransform.LocalPosition.Should().Be(source.Body.Position3d);
        targetTransform.LocalRotation.Should().Be(source.Body.Rotation);
        target.Collider.Radius.Should().Be(source.Collider.Radius);
        target.Collider.LocalOffset.Should().Be(source.Collider.LocalOffset);
        target.Collider.Layer.Should().Be(source.Collider.Layer);
        target.Collider.IgnoredCollisionLayers.Should().Be(source.Collider.IgnoredCollisionLayers);
        target.Collider.IsTrigger.Should().BeFalse();
        target.Collider.Bounds.Center.Should().Be(source.Collider.Bounds.Center);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateSnapshot_WithQueuedTorque_ShouldReplaySameNextFrame(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder uninterruptedScenario = CreateReplayScenario();
        ScenarioBody<LSCuboidCollider> uninterrupted = uninterruptedScenario.CreateCuboid(Vector3d.Zero);
        uninterrupted.Body.AddTorque(new Vector3d(Fixed64.Zero, (Fixed64)4, Fixed64.Zero));

        object payload = GravitasSerializationHarness.Serialize(uninterrupted.Body, transport);

        using PhysicsScenarioBuilder restoredScenario = CreateReplayScenario();
        ScenarioBody<LSCuboidCollider> restored = restoredScenario.CreateCuboid(Vector3d.Zero);
        GravitasSerializationHarness.Populate(restored.Body, payload, transport);

        uninterruptedScenario.Context.LateSimulate();
        restoredScenario.Context.LateSimulate();

        restored.Body.AngularVelocity.Should().Be(uninterrupted.Body.AngularVelocity);
        restored.Body.Rotation.Should().Be(uninterrupted.Body.Rotation);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreManualGroundingAuthority(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = sourceScenario.CreateSphere(Vector3d.Zero);
        Vector3d hitPoint = new(Fixed64.Zero, Fixed64.FromFraction(5, 4), Fixed64.Zero);
        source.Body.SetManualGrounding(hitPoint, Vector3d.Up);

        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = targetScenario.CreateSphere(Vector3d.Zero);

        GravitasSerializationHarness.Populate(target.Body, payload, transport);
        target.Body.CheckGround();

        target.Body.GroundingMode.Should().Be(GroundingMode.Manual);
        target.Body.IsGrounded.Should().BeTrue();
        target.Body.HitPoint.Should().Be(hitPoint);
        target.Body.GroundNormal.Should().Be(Vector3d.Up);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreConeShapeStateAndMassProperties(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSConeCollider> source = sourceScenario.CreateBody(
            new LSConeCollider
            {
                Radius = Fixed64.FromFraction(3, 4),
                Size = new Vector3d(Fixed64.FromFraction(3, 2), (Fixed64)3, Fixed64.FromFraction(3, 2))
            },
            new Vector3d((Fixed64)2, Fixed64.One, Fixed64.Zero),
            FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, Fixed64.Zero, (Fixed64)45),
            mass: (Fixed64)5);
        source.Collider.LocalOffset = new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero);
        source.Collider.Simulate();

        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSConeCollider> target = targetScenario.CreateBody(
            new LSConeCollider(),
            Vector3d.Zero,
            FixedQuaternion.Identity,
            mass: Fixed64.One);

        GravitasSerializationHarness.Populate(target.Body, payload, transport);

        target.Collider.Radius.Should().Be(source.Collider.Radius);
        target.Collider.Size.Should().Be(source.Collider.Size);
        target.Collider.LocalOffset.Should().Be(source.Collider.LocalOffset);
        target.Collider.Center.Should().Be(source.Collider.Center);
        target.Collider.WorldAxis.Should().Be(source.Collider.WorldAxis);
        target.Collider.Height.Should().Be(source.Collider.Height);
        target.Collider.ScaledRadius.Should().Be(source.Collider.ScaledRadius);
        target.Body.LocalCenterOfMassOffset.Should().Be(source.Body.LocalCenterOfMassOffset);
        target.Body.InverseInertiaTensor.Should().Be(source.Body.InverseInertiaTensor);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreWasGroundedTransitionState(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> source = sourceScenario.CreateSphere(Vector3d.Zero);
        source.Body.SetManualGrounding(new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero), Vector3d.Up);
        source.Body.ClearManualGrounding();

        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = targetScenario.CreateSphere(Vector3d.Zero);

        GravitasSerializationHarness.Populate(target.Body, payload, transport);

        target.Body.IsGrounded.Should().BeFalse();
        target.Body.WasGrounded.Should().BeTrue();

        for (int step = 0; step < 2; step++)
        {
            source.Body.Context.Simulate();
            source.Body.Context.LateSimulate();
            target.Body.Context.Simulate();
            target.Body.Context.LateSimulate();
            Assert.Equal(step == 0, source.Body.WasGrounded);
            Assert.Equal(source.Body.WasGrounded, target.Body.WasGrounded);
            Assert.Equal(source.Body.Context.ComputeReplayHash(), target.Body.Context.ComputeReplayHash());
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ContradictoryLinearDirection_ShouldRejectBeforeDrag(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(4);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        var body = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(4, 1, 1) },
            Vector3d.Zero, FixedQuaternion.Identity, mass: Fixed64.One).Body;
        body.LinearDragCoefficient = Fixed64.Half;
        body.AddLinearImpulse(Vector3d.Right);
        Assert.Equal(Vector3d.Right, body.LinearVelocity);
        object saved = GravitasSerializationHarness.Serialize(body, transport);
        object edited = GravitasSerializationHarness.Set(saved, "LinearDirection", Vector3d.Up);
        Assert.ThrowsAny<ArgumentException>(() => GravitasSerializationHarness.Populate(body, edited, transport));
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        Assert.Equal(Fixed64.FromFraction(7, 8), body.LinearVelocity.X);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveCollider_ShouldClearExistingPartitionMembership(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);
        source.Deactivate();
        source.IsActive.Should().BeFalse();
        object inactivePayload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        targetScenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSSphereCollider target = targetScenario.CreateStaticSphere(Vector3d.Zero);
        targetScenario.Context.MixedCollisions.Refresh3DColliderPartition(target);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeTrue();
        WorldScanCellIndex mixedCoordinate = target.MixedPartitionCoordinates![0];
        SerializationPartitionAssertions.Mixed3DPartitionContains(
            targetScenario.Context,
            mixedCoordinate,
            target.Id).Should().BeTrue();

        GravitasSerializationHarness.Populate(target, inactivePayload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Mixed3DPartitionContains(
            targetScenario.Context,
            mixedCoordinate,
            target.Id).Should().BeFalse();

        GravitasSerializationHarness.Populate(target, inactivePayload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.IsActive.Should().BeTrue();
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeTrue();
        SerializationPartitionAssertions.Primary3DPartitionsShouldContain(
            targetScenario.Context,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.Mixed3DPartitionsShouldContain(
            targetScenario.Context,
            target.MixedPartitionCoordinates!,
            target.Id);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveCollider_ShouldClearPrimaryPartitionMembershipInPureRuntime(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);
        source.Deactivate();
        object inactivePayload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider target = targetScenario.CreateStaticSphere(Vector3d.Zero);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeFalse();
        WorldScanCellIndex coordinate = target.PartitionCoordinates![0];
        SerializationPartitionAssertions.Primary3DPartitionContains(
            targetScenario.Context,
            coordinate,
            target.Id).Should().BeTrue();

        GravitasSerializationHarness.Populate(target, inactivePayload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Primary3DPartitionContains(
            targetScenario.Context,
            coordinate,
            target.Id).Should().BeFalse();

        GravitasSerializationHarness.Populate(target, inactivePayload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.IsActive.Should().BeTrue();
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeFalse();
        SerializationPartitionAssertions.Primary3DPartitionsShouldContain(
            targetScenario.Context,
            target.PartitionCoordinates!,
            target.Id);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderShape_ShouldRefreshPrimaryAndMixedPartitionMembership(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        source.LocalOffset = new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero);
        source.Simulate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        targetScenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSSphereCollider target = targetScenario.CreateStaticSphere(Vector3d.Zero);
        targetScenario.Context.MixedCollisions.Refresh3DColliderPartition(target);
        WorldScanCellIndex[] primaryCoordinatesBeforeLoad =
            SerializationPartitionAssertions.CopyCoordinates(target.PartitionCoordinates!);
        WorldScanCellIndex[] mixedCoordinatesBeforeLoad =
            SerializationPartitionAssertions.CopyCoordinates(target.MixedPartitionCoordinates!);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeTrue();
        target.Radius.Should().Be(source.Radius);
        target.LocalOffset.Should().Be(source.LocalOffset);
        target.Bounds.Should().Be(source.Bounds);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeTrue();
        SerializationPartitionAssertions.Primary3DPartitionsShouldContain(
            targetScenario.Context,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.Mixed3DPartitionsShouldContain(
            targetScenario.Context,
            target.MixedPartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.StalePrimary3DPartitionsShouldBeCleared(
            targetScenario.Context,
            primaryCoordinatesBeforeLoad,
            target.PartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original primary partition");
        SerializationPartitionAssertions.StaleMixed3DPartitionsShouldBeCleared(
            targetScenario.Context,
            mixedCoordinatesBeforeLoad,
            target.MixedPartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original mixed partition");
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderShape_ShouldRefreshPrimaryPartitionMembershipInPureRuntime(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        source.LocalOffset = new Vector3d((Fixed64)6, Fixed64.Zero, Fixed64.Zero);
        source.Simulate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider target = targetScenario.CreateStaticSphere(Vector3d.Zero);
        WorldScanCellIndex[] primaryCoordinatesBeforeLoad =
            SerializationPartitionAssertions.CopyCoordinates(target.PartitionCoordinates!);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeTrue();
        target.LocalOffset.Should().Be(source.LocalOffset);
        target.Bounds.Should().Be(source.Bounds);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeFalse();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Primary3DPartitionsShouldContain(
            targetScenario.Context,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.StalePrimary3DPartitionsShouldBeCleared(
            targetScenario.Context,
            primaryCoordinatesBeforeLoad,
            target.PartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original primary partition");
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateTriggerColliderIntoBodyCollider_ShouldRejectInvalidLoadedState(GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider source = sourceScenario.CreateStaticSphere(Vector3d.Zero);
        source.IsTrigger = true;
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using PhysicsScenarioBuilder targetScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> target = targetScenario.CreateSphere(Vector3d.Zero);
        Action loadTriggerOntoBodyCollider = () => GravitasSerializationHarness.Populate(target.Collider, payload, transport);

        loadTriggerOntoBodyCollider.Should().Throw<ArgumentException>().WithParameterName(nameof(LSCollider.IsTrigger));
    }

    [Fact]
    public void JsonSnapshot_ShouldExcludeHostBindingsAndPresentationOnlyVisualState()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        body.Body.CanSetVisualPosition = true;
        body.Body.CanSetVisualRotation = true;
        body.Body.SetVisualPosition(new Vector3d((Fixed64)9, (Fixed64)8, (Fixed64)7));
        body.Body.SetVisualRotation(FixedQuaternion.FromEulerAnglesInDegrees(Fixed64.Zero, (Fixed64)45, Fixed64.Zero));

        string json = (string)GravitasSerializationHarness.Serialize(body.Body, GravitasSerializationTransport.Json);

        json.Should().NotContain("PositionTransform");
        json.Should().NotContain("RotationTransform");
        json.Should().NotContain("VisualPosition");
        json.Should().NotContain("LastVisualPosition");
        json.Should().NotContain("CanSetVisualPosition");
        json.Should().NotContain("VisualRotation");
        json.Should().NotContain("LastVisualRotation");
        json.Should().NotContain("CanSetVisualRotation");
        json.Should().NotContain("DefaultRotationSpeed");
        json.Should().NotContain("InteractionRotationSpeed");
        json.Should().NotContain("RotationSpeed");
        json.Should().NotContain("RotationInterpoleSpeed");
        json.Should().NotContain("SettingVisualsCounter");
        json.Should().NotContain("PositionChangedBuffer");
        json.Should().NotContain("RotationChangedBuffer");
        json.Should().NotContain("PositionCorrection");
    }

    private static void AddCrossRoleCases(
        TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType> cases,
        GravitasSerializationTransport transport)
    {
        cases.Add(transport, PhysicsMobilityType.Dynamic, PhysicsMobilityType.Kinematic);
        cases.Add(transport, PhysicsMobilityType.Dynamic, PhysicsMobilityType.Static);
        cases.Add(transport, PhysicsMobilityType.Kinematic, PhysicsMobilityType.Dynamic);
        cases.Add(transport, PhysicsMobilityType.Kinematic, PhysicsMobilityType.Static);
        cases.Add(transport, PhysicsMobilityType.Static, PhysicsMobilityType.Dynamic);
        cases.Add(transport, PhysicsMobilityType.Static, PhysicsMobilityType.Kinematic);
    }

    private static void AddStaticDynamicCrossRoleCases(
        TheoryData<GravitasSerializationTransport, PhysicsMobilityType, PhysicsMobilityType> cases,
        GravitasSerializationTransport transport)
    {
        cases.Add(transport, PhysicsMobilityType.Dynamic, PhysicsMobilityType.Static);
        cases.Add(transport, PhysicsMobilityType.Static, PhysicsMobilityType.Dynamic);
    }

    private static ScenarioBody<LSSphereCollider> CreateSphere(
        PhysicsScenarioBuilder scenario,
        PhysicsMobilityType motionType)
    {
        return scenario.CreateBody(
            new LSSphereCollider(),
            Vector3d.Zero,
            FixedQuaternion.Identity,
            isDynamic: motionType != PhysicsMobilityType.Static,
            isKinematic: motionType == PhysicsMobilityType.Kinematic);
    }

    private static PhysicsScenarioBuilder CreateReplayScenario()
    {
        PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.SetFrameRate(8);
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        scenario.Context.Environment.AirDensity = Fixed64.Zero;
        scenario.Context.Environment.DampingFactor = Fixed64.Zero;
        return scenario;
    }

}
