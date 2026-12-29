using System;
using System.Collections.Generic;
using System.Reflection;
using Chronicler.Serialization;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Spatial;
using Xunit;

namespace Gravitas.Tests.Serialization;

public sealed class SolidBody2DSerializationTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_PlanarDissipation_ShouldRestoreSettingsAndContinuation(GravitasSerializationTransport transport)
    {
        using var original = PhysicsScenarioBuilder.Create();
        SolidBody2D source = CreateDynamicCircle(original.Context);
        source.LinearDragCoefficient = Fixed64.Half;
        source.AngularDragCoefficient = Fixed64.Quarter;
        source.AngularDampingScale = Fixed64.Two;
        source.LinearDragMode = LinearDragMode.Quadratic;
        source.QuadraticDragCoefficient = Fixed64.Half;
        source.QuadraticDragReferenceDepth = Fixed64.Quarter;
        source.Sleep();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using var restored = PhysicsScenarioBuilder.Create();
        SolidBody2D target = CreateDynamicCircle(restored.Context);
        GravitasSerializationHarness.Populate(target, payload, transport);
        target.IsSleeping.Should().BeTrue();
        target.LinearDragCoefficient.Should().Be(Fixed64.Half);
        target.AngularDragCoefficient.Should().Be(Fixed64.Quarter);
        target.AngularDampingScale.Should().Be(Fixed64.Two);
        target.LinearDragMode.Should().Be(LinearDragMode.Quadratic);
        target.QuadraticDragCoefficient.Should().Be(Fixed64.Half);
        target.QuadraticDragReferenceDepth.Should().Be(Fixed64.Quarter);
        restored.Context.ComputeReplayHash().Should().Be(original.Context.ComputeReplayHash());

        foreach (SolidBody2D body in new[] { source, target })
        {
            body.AddLinearImpulse(Vector2d.Right);
            body.AddAngularImpulse(body.MomentOfInertia);
            body.Context.Simulate();
            body.Context.LateSimulate();
        }
        restored.Context.ComputeReplayHash().Should().Be(original.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_OmittedPlanarDissipation_ShouldRestoreZeroDefaults(GravitasSerializationTransport transport)
    {
        using var original = PhysicsScenarioBuilder.Create();
        SolidBody2D source = CreateDynamicCircle(original.Context);
        source.Sleep();
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        using var restored = PhysicsScenarioBuilder.Create();
        SolidBody2D target = CreateDynamicCircle(restored.Context);
        target.LinearDragCoefficient = Fixed64.One;
        target.AngularDragCoefficient = Fixed64.One;
        target.AngularDampingScale = Fixed64.One;
        target.LinearDragMode = LinearDragMode.Quadratic;
        target.QuadraticDragCoefficient = Fixed64.One;
        target.QuadraticDragReferenceDepth = Fixed64.Half;
        GravitasSerializationHarness.Populate(target, payload, transport);
        target.LinearDragCoefficient.Should().Be(Fixed64.Zero);
        target.AngularDragCoefficient.Should().Be(Fixed64.Zero);
        target.AngularDampingScale.Should().Be(Fixed64.Zero);
        target.LinearDragMode.Should().Be(LinearDragMode.Empirical);
        target.QuadraticDragCoefficient.Should().Be(Fixed64.Zero);
        target.QuadraticDragReferenceDepth.Should().Be(Fixed64.Zero);
        target.IsSleeping.Should().BeTrue();
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_NegativePlanarDissipation_ShouldRejectBeforePublishing(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateDynamicCircle(scene.Context);
        body.Sleep();
        var originalHash = scene.Context.ComputeReplayHash();
        object saved = GravitasSerializationHarness.Serialize(body, transport);
        foreach (string key in new[]
            { nameof(SolidBody2D.LinearDragCoefficient), nameof(SolidBody2D.AngularDragCoefficient),
              nameof(SolidBody2D.AngularDampingScale), nameof(SolidBody2D.QuadraticDragCoefficient),
              nameof(SolidBody2D.QuadraticDragReferenceDepth) })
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
        SolidBody2D body = CreateDynamicCircle(scene.Context);
        body.Sleep();
        var before = scene.Context.ComputeReplayHash();
        object saved = GravitasSerializationHarness.Serialize(body, transport);
        const string key = nameof(SolidBody2D.LinearDragMode);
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
        scene.Context.ComputeReplayHash().Should().Be(before);
    }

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

    [Theory]
    [InlineData(-1)]
    [InlineData(2)]
    public void RecordData_InvalidGroundNormalThreshold_ShouldRejectBeforePublishingState(int value)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D body = CreateDynamicCircle(context);
        var before = context.ComputeReplayHash();
        var payload = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["GroundMinNormalDot"] = (Fixed64)value,
            ["Position"] = new Vector2d(7, 8)
        });

        Action load = () => body.RecordData(payload);

        load.Should().Throw<ArgumentException>();
        context.ComputeReplayHash().Should().Be(before);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_GroundPolicy_ShouldPreserveSavedSleepAndAuthoritativeHash(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext();
        SolidBody2D source = CreateDynamicCircle(sourceContext);
        source.Gravity = -Vector2d.Right;
        source.GroundUpDirection = Vector2d.One;
        source.UseGravityDerivedGroundUpDirection = false;
        source.GroundMinNormalDot = Fixed64.FromFraction(3, 4);
        source.CheckGround();
        source.Sleep();
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext();
        SolidBody2D target = CreateDynamicCircle(targetContext);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsSleeping.Should().BeTrue();
        target.GroundMinNormalDot.Should().Be(source.GroundMinNormalDot);
        target.Gravity.Should().Be(source.Gravity);
        target.GroundUpDirection.Should().Be(source.GroundUpDirection);
        target.UseGravityDerivedGroundUpDirection.Should().BeFalse();
        targetContext.ComputeReplayHash().Should().Be(sourceContext.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_OmittedGroundNormalThreshold_ShouldRestoreHalf(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext();
        object payload = GravitasSerializationHarness.Serialize(CreateDynamicCircle(sourceContext), transport);
        if (transport == GravitasSerializationTransport.Json)
            ((string)payload).Should().NotContain("GroundMinNormalDot");
        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext();
        SolidBody2D target = CreateDynamicCircle(targetContext);
        target.GroundMinNormalDot = Fixed64.One;

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.GroundMinNormalDot.Should().Be(Fixed64.Half);
    }

    [Theory]
    [InlineData((byte)4)]
    [InlineData(byte.MaxValue)]
    public void RecordData_WithUndefinedContinuousCollisionMode_ShouldRejectWithoutPublishingValue(byte rawValue)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D body = CreateDynamicCircle(context);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Auto;
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["ContinuousCollisionMode"] = (ContinuousCollisionMode)rawValue
        });

        Action action = () => body.RecordData(chronicler);

        action.Should().Throw<ArgumentOutOfRangeException>();
        body.ContinuousCollisionMode.Should().Be(ContinuousCollisionMode.Auto);
    }

    [Fact]
    public void RecordData_WithUndefinedMotionType_ShouldRejectBeforeMutatingAuthoritativeState()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D body = CreateCircle(context, PhysicsMobilityType.Dynamic);
        Vector2d initialLinearVelocity = new(Fixed64.One, (Fixed64)2);
        body.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = initialLinearVelocity
        }));
        int dynamicId = body.DynamicId;
        int colliderId = body.Collider.Id;
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotionType"] = (PhysicsMobilityType)byte.MaxValue,
            ["Position"] = new Vector2d((Fixed64)7, (Fixed64)8),
            ["LinearVelocity"] = new Vector2d(Fixed64.Zero, (Fixed64)(-1))
        });

        Action action = () => body.RecordData(chronicler);

        action.Should().Throw<ArgumentOutOfRangeException>();
        body.MotionType.Should().Be(PhysicsMobilityType.Dynamic);
        body.Position.Should().Be(Vector2d.Zero);
        body.LinearVelocity.Should().Be(initialLinearVelocity);
        body.DynamicId.Should().Be(dynamicId);
        body.Collider.Id.Should().Be(colliderId);
        context.Physics2D.BodyCount.Should().Be(1);
    }

    [Fact]
    public void RecordData_WithUndefinedFreezeAxes_ShouldRejectBeforeMutatingAuthoritativeState()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D body = CreateCircle(context, PhysicsMobilityType.Dynamic);
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["FreezeAxes"] = (BodyFreezeAxes2D)byte.MaxValue,
            ["Position"] = new Vector2d((Fixed64)7, (Fixed64)8)
        });

        Action action = () => body.RecordData(chronicler);

        action.Should().Throw<ArgumentException>();
        body.FreezeAxes.Should().Be(BodyFreezeAxes2D.None);
        body.Position.Should().Be(Vector2d.Zero);
        body.DynamicId.Should().Be(0);
        context.Physics2D.BodyCount.Should().Be(1);
    }

    [Theory]
    [MemberData(nameof(CrossRoleTransports))]
    public void PopulateAcrossMotionTypes_ShouldReconcileRegistrationAndPreserveLoadedMotion(
        GravitasSerializationTransport transport,
        PhysicsMobilityType sourceMotionType,
        PhysicsMobilityType targetMotionType)
    {
        Vector2d loadedLinearVelocity = new((Fixed64)3, (Fixed64)(-2));
        Fixed64 loadedAngularVelocity = Fixed64.Half;
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D source = CreateCircle(sourceContext, sourceMotionType);
        source.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = loadedLinearVelocity,
            ["AngularVelocity"] = loadedAngularVelocity
        }));
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D target = CreateCircle(targetContext, targetMotionType);
        var targetCollider = (LSCircleCollider2D)target.Collider;
        FixedTransform targetTransform = target.Agent.Transform;
        int colliderId = targetCollider.Id;

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.MotionType.Should().Be(sourceMotionType);
        target.LinearVelocity.Should().Be(loadedLinearVelocity);
        target.AngularVelocity.Should().Be(loadedAngularVelocity);
        target.Agent.Transform.Should().BeSameAs(targetTransform);
        target.Collider.Should().BeSameAs(targetCollider);
        targetCollider.Body.Should().BeSameAs(target);
        targetCollider.Id.Should().Be(colliderId);
        targetCollider.IsStatic.Should().Be(sourceMotionType == PhysicsMobilityType.Static);
        target.DynamicId.Should().Be(sourceMotionType == PhysicsMobilityType.Static ? -1 : 0);
        targetContext.Physics2D.BodyCount.Should().Be(sourceMotionType == PhysicsMobilityType.Static ? 0 : 1);
    }

    [Theory]
    [MemberData(nameof(StaticDynamicCrossRoleTransports))]
    public void PopulateAcrossMotionTypesIntoDeactivatedShell_ShouldLoadRoleWithoutRegisteringBody(
        GravitasSerializationTransport transport,
        PhysicsMobilityType sourceMotionType,
        PhysicsMobilityType targetMotionType)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext();
        SolidBody2D source = CreateCircle(sourceContext, sourceMotionType);
        source.Deactivate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext();
        SolidBody2D target = CreateCircle(targetContext, targetMotionType);
        target.Deactivate();

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Active.Should().BeFalse();
        target.MotionType.Should().Be(sourceMotionType);
        target.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetContext.Physics2D.BodyCount.Should().Be(0);
        targetContext.Physics2D.ColliderCount.Should().Be(0);
    }

    [Theory]
    [InlineData(PhysicsMobilityType.Dynamic)]
    [InlineData(PhysicsMobilityType.Static)]
    public void RecordData_SameOrDifferentRoleLoadAfterContextReset_ShouldRejectBeforeMutatingState(
        PhysicsMobilityType loadedMotionType)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D body = CreateCircle(context, PhysicsMobilityType.Dynamic);
        Vector2d originalPosition = body.Position;
        context.Reset();
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotionType"] = loadedMotionType,
            ["Position"] = Vector2d.Right
        });

        Action load = () => body.RecordData(chronicler);

        load.Should().Throw<InvalidOperationException>();
        body.MotionType.Should().Be(PhysicsMobilityType.Dynamic);
        body.Position.Should().Be(originalPosition);
        body.DynamicId.Should().Be(0);
        context.Physics2D.BodyCount.Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_WithLegacyMultiTurnRotation_ShouldCanonicalizeAuthoritativeState(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext();
        SolidBody2D source = CreateDynamicCircle(sourceContext);
        FieldInfo rotationField = typeof(SolidBody2D).GetField(
            "_rotation",
            BindingFlags.Instance | BindingFlags.NonPublic)!;
        rotationField.SetValue(source, Fixed64.Pi * (Fixed64)3);
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext();
        SolidBody2D target = CreateDynamicCircle(targetContext);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Rotation.Should().Be(-Fixed64.Pi);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_WithKinematicYaw_ShouldPreserveTheRestoredAngleAcrossTheNextStep(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 16);
        Fixed64 yaw = Fixed64.FromRaw(123456789);
        SolidBody2D source = CreateCircle(sourceContext, PhysicsMobilityType.Kinematic);
        source.SetRotation(yaw);
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 16);
        SolidBody2D target = CreateCircle(targetContext, PhysicsMobilityType.Kinematic);
        GravitasSerializationHarness.Populate(target, payload, transport);
        target.Rotation.Should().Be(yaw);

        targetContext.Simulate();
        targetContext.LateSimulate();

        target.Rotation.Should().Be(yaw);
        target.Collider.Rotation.Should().Be(yaw);
        target.Position.Should().Be(Vector2d.Zero);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreAuthoritativeBodyAndColliderState(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var sourceCollider = new LSCircleCollider2D((Fixed64)2)
        {
            Layer = new PhysicsLayer(3),
            LocalOffset = new Vector2d(Fixed64.Half, Fixed64.FromFraction(1, 4)),
            MixedHalfThicknessOverride = Fixed64.FromFraction(3, 2),
            IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(new PhysicsLayer(2), new PhysicsLayer(7))
        };
        var sourceAgent = new TestMatterAgent(sourceContext);
        var source = new SolidBody2D(sourceAgent, sourceCollider)
        {
            Mass = (Fixed64)3,
            FreezeAxes = BodyFreezeAxes2D.All,
            Gravity = new Vector2d(Fixed64.Zero, (Fixed64)(-2)),
            GravityScale = Fixed64.FromFraction(3, 8),
            SleepEnabled = false,
            SleepFrameThreshold = 11,
            SleepLinearSpeedThreshold = Fixed64.FromFraction(1, 128),
            SleepAngularSpeedThreshold = Fixed64.FromFraction(1, 64),
            ContinuousCollisionMode = ContinuousCollisionMode.Continuous
        };
        sourceCollider.Material = PhysicsMaterialTestHelper.WithFrictionAndRestitution(
            Fixed64.FromFraction(5, 4),
            Fixed64.FromFraction(3, 4));
        source.Initialize(new Vector2d((Fixed64)5, (Fixed64)(-2)), Fixed64.FromFraction(1, 8));
        source.SetMotionType(PhysicsMobilityType.Kinematic);
        source.LocalCenterOfMassOffset = new Vector2d(Fixed64.FromFraction(1, 3), -Fixed64.FromFraction(1, 4));
        source.UseGravityDerivedGroundUpDirection = false;
        source.GroundUpDirection = Vector2d.Forward;
        source.GroundProbeMode = GroundProbeMode2D.SweptCircle;
        source.GroundProbeRadius = Fixed64.FromFraction(1, 3);
        source.GroundedDistanceRay = Fixed64.FromFraction(3, 4);
        source.GroundDownDistanceOnAir = Fixed64.FromFraction(5, 4);
        source.GroundMinNormalDot = Fixed64.FromFraction(3, 5);
        source.SetManualGrounding(
            new Vector2d((Fixed64)5, Fixed64.FromFraction(-3, 2)),
            Vector2d.Forward);

        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var targetCollider = new LSCircleCollider2D(Fixed64.Half);
        var target = new SolidBody2D(new TestMatterAgent(targetContext), targetCollider)
        {
            Mass = Fixed64.One
        };
        target.Initialize(Vector2d.Zero);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Active.Should().BeTrue();
        target.Position.Should().Be(source.Position);
        target.Rotation.Should().Be(source.Rotation);
        target.Mass.Should().Be(source.Mass);
        target.FreezeAxes.Should().Be(source.FreezeAxes);
        target.IsPositionFullyFrozen.Should().BeTrue();
        target.IsKinematic.Should().BeTrue();
        targetCollider.Material.Should().Be(sourceCollider.Material);
        target.Gravity.Should().Be(source.Gravity);
        target.GravityScale.Should().Be(source.GravityScale);
        target.SleepEnabled.Should().BeFalse();
        target.SleepFrameThreshold.Should().Be(source.SleepFrameThreshold);
        target.SleepLinearSpeedThreshold.Should().Be(source.SleepLinearSpeedThreshold);
        target.SleepAngularSpeedThreshold.Should().Be(source.SleepAngularSpeedThreshold);
        target.ContinuousCollisionMode.Should().Be(source.ContinuousCollisionMode);
        target.GroundingMode.Should().Be(GroundingMode.Manual);
        target.GroundProbeMode.Should().Be(source.GroundProbeMode);
        target.UseGravityDerivedGroundUpDirection.Should().BeFalse();
        target.GroundUpDirection.Should().Be(Vector2d.Forward);
        target.GroundProbeRadius.Should().Be(source.GroundProbeRadius);
        target.GroundedDistanceRay.Should().Be(source.GroundedDistanceRay);
        target.GroundDownDistanceOnAir.Should().Be(source.GroundDownDistanceOnAir);
        target.GroundMinNormalDot.Should().Be(source.GroundMinNormalDot);
        target.IsGrounded.Should().BeTrue();
        target.WasGrounded.Should().BeFalse();
        target.GroundPoint.Should().Be(source.GroundPoint);
        target.GroundNormal.Should().Be(Vector2d.Forward);
        target.LastGroundedPosition.Should().Be(source.LastGroundedPosition);
        target.IsRotationFullyFrozen.Should().BeTrue();
        target.LocalCenterOfMassOffset.Should().Be(source.LocalCenterOfMassOffset);
        target.WorldCenterOfMass.Should().Be(source.WorldCenterOfMass);
        targetCollider.Radius.Should().Be(sourceCollider.Radius);
        targetCollider.IsTrigger.Should().BeFalse();
        targetCollider.Layer.Should().Be(sourceCollider.Layer);
        targetCollider.IgnoredCollisionLayers.Should().Be(sourceCollider.IgnoredCollisionLayers);
        targetCollider.LocalOffset.Should().Be(sourceCollider.LocalOffset);
        targetCollider.MixedHalfThicknessOverride.Should().Be(sourceCollider.MixedHalfThicknessOverride);
        targetCollider.Bounds.Should().Be(sourceCollider.Bounds);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreWasGroundedTransitionState(GravitasSerializationTransport transport)
    {
        using var original = Physics2DTestWorld.CreateContext(frameRate: 8);
        using var restored = Physics2DTestWorld.CreateContext(frameRate: 8);
        var source = CreateDynamicCircle(original);
        var target = CreateDynamicCircle(restored);
        source.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);
        source.ClearManualGrounding();
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        GravitasSerializationHarness.Populate(target, payload, transport);
        Assert.False(target.IsGrounded);
        Assert.True(target.WasGrounded);

        for (int step = 0; step < 2; step++)
        {
            source.Context.Simulate();
            source.Context.LateSimulate();
            target.Context.Simulate();
            target.Context.LateSimulate();
            Assert.Equal(step == 0, source.WasGrounded);
            Assert.Equal(source.WasGrounded, target.WasGrounded);
            Assert.Equal(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreAutomaticAndManualClearedGroundingState(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext automaticContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        CreateStaticFloor(automaticContext);
        SolidBody2D automatic = CreateDynamicCircle(automaticContext, new Vector2d(Fixed64.Zero, Fixed64.One));
        automatic.GroundProbeMode = GroundProbeMode2D.Ray;
        automatic.CheckGround();

        object automaticPayload = GravitasSerializationHarness.Serialize(automatic, transport);

        using GravitasWorldContext automaticTargetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D automaticTarget = CreateDynamicCircle(automaticTargetContext);
        GravitasSerializationHarness.Populate(automaticTarget, automaticPayload, transport);

        automaticTarget.GroundingMode.Should().Be(GroundingMode.Automatic);
        automaticTarget.GroundProbeMode.Should().Be(GroundProbeMode2D.Ray);
        automaticTarget.IsGrounded.Should().BeTrue();
        automaticTarget.GroundPoint.Should().Be(automatic.GroundPoint);
        automaticTarget.GroundNormal.Should().Be(Vector2d.Forward);

        automatic.UseManualGrounding();
        object manualPayload = GravitasSerializationHarness.Serialize(automatic, transport);

        using GravitasWorldContext manualTargetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D manualTarget = CreateDynamicCircle(manualTargetContext);
        GravitasSerializationHarness.Populate(manualTarget, manualPayload, transport);

        manualTarget.GroundingMode.Should().Be(GroundingMode.Manual);
        manualTarget.IsGrounded.Should().BeFalse();
        manualTarget.WasGrounded.Should().BeTrue();
        manualTarget.GroundNormal.Should().Be(Vector2d.Zero);
        manualTarget.HasGroundPoint.Should().BeFalse();
    }

    [Fact]
    public void LoadPayload_WithInvalidGroundingValues_ShouldCanonicalize2DGroundingState()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D body = CreateDynamicCircle(context);
        body.UseGravityDerivedGroundUpDirection = false;
        body.GroundUpDirection = Vector2d.Right;
        body.GroundProbeRadius = Fixed64.Half;
        var chronicler = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["UseGravityDerivedGroundUpDirection"] = false,
            ["GroundUpDirection"] = Vector2d.Zero,
            ["GroundProbeRadius"] = -Fixed64.One,
            ["GroundNormal"] = Vector2d.Right * (Fixed64)2
        });

        body.RecordData(chronicler);

        body.UseGravityDerivedGroundUpDirection.Should().BeFalse();
        body.GroundUpDirection.Should().Be(Vector2d.Forward);
        body.GroundProbeRadius.Should().Be(Fixed64.Zero);
        body.GroundNormal.Should().Be(Vector2d.Right);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestoreCapsuleColliderShapeState(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var sourceCollider = new LSCapsuleCollider2D(Fixed64.Half, (Fixed64)3)
        {
            LocalOffset = new Vector2d(Fixed64.One, -Fixed64.Half)
        };
        var source = new SolidBody2D(new TestMatterAgent(sourceContext), sourceCollider)
        {
            Mass = (Fixed64)2
        };
        source.Initialize(new Vector2d((Fixed64)4, Fixed64.One), FixedMath.DegToRad((Fixed64)30));

        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var targetCollider = new LSCapsuleCollider2D(Fixed64.One, (Fixed64)5);
        var target = new SolidBody2D(new TestMatterAgent(targetContext), targetCollider)
        {
            Mass = Fixed64.One
        };
        target.Initialize(Vector2d.Zero);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Position.Should().Be(source.Position);
        target.Rotation.Should().Be(source.Rotation);
        targetCollider.Radius.Should().Be(sourceCollider.Radius);
        targetCollider.Height.Should().Be(sourceCollider.Height);
        targetCollider.LocalOffset.Should().Be(sourceCollider.LocalOffset);
        targetCollider.Bounds.Should().Be(sourceCollider.Bounds);
        targetCollider.Center.Should().Be(sourceCollider.Center);
        targetCollider.WorldAxis.Should().Be(sourceCollider.WorldAxis);
        targetCollider.AxisLength.Should().Be(sourceCollider.AxisLength);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldRestorePolygonColliderShapeStateAndReplayNextFrame(GravitasSerializationTransport transport)
    {
        Vector2d[] sourceVertices =
        {
            new(-Fixed64.One, -Fixed64.Half),
            new(Fixed64.One, -Fixed64.Half),
            new(Fixed64.One, Fixed64.Half),
            new(-Fixed64.One, Fixed64.Half)
        };

        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var sourceCollider = new LSPolygonCollider2D(sourceVertices)
        {
            LocalOffset = new Vector2d(Fixed64.Half, -Fixed64.FromFraction(1, 4))
        };
        var source = new SolidBody2D(new TestMatterAgent(sourceContext), sourceCollider)
        {
            Mass = (Fixed64)3
        };
        source.Initialize(new Vector2d((Fixed64)2, Fixed64.One), FixedMath.DegToRad((Fixed64)15));
        source.AddForce(new Vector2d((Fixed64)6, (Fixed64)(-2)));

        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var targetCollider = new LSPolygonCollider2D(
            new Vector2d(Fixed64.Zero, Fixed64.Zero),
            new Vector2d(Fixed64.One, Fixed64.Zero),
            new Vector2d(Fixed64.Zero, Fixed64.One));
        var target = new SolidBody2D(new TestMatterAgent(targetContext), targetCollider)
        {
            Mass = Fixed64.One
        };
        target.Initialize(Vector2d.Zero);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Position.Should().Be(source.Position);
        target.Rotation.Should().Be(source.Rotation);
        targetCollider.LocalOffset.Should().Be(sourceCollider.LocalOffset);
        targetCollider.Count.Should().Be(sourceCollider.Count);
        for (int i = 0; i < sourceCollider.Count; i++)
            targetCollider.GetWorldVertex(i).Should().Be(sourceCollider.GetWorldVertex(i));

        targetCollider.Bounds.Should().Be(sourceCollider.Bounds);
        target.LocalCenterOfMassOffset.Should().Be(source.LocalCenterOfMassOffset);
        target.MomentOfInertia.Should().Be(source.MomentOfInertia);
        target.InverseMomentOfInertia.Should().Be(source.InverseMomentOfInertia);

        sourceContext.LateSimulate();
        targetContext.LateSimulate();

        target.Position.Should().Be(source.Position);
        target.LinearVelocity.Should().Be(source.LinearVelocity);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateSnapshot_WithQueuedForce_ShouldReplaySameNextFrame(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext uninterruptedContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D uninterrupted = CreateDynamicCircle(uninterruptedContext);
        uninterrupted.AddForce(new Vector2d((Fixed64)8, (Fixed64)4));

        object payload = GravitasSerializationHarness.Serialize(uninterrupted, transport);

        using GravitasWorldContext restoredContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D restored = CreateDynamicCircle(restoredContext);
        GravitasSerializationHarness.Populate(restored, payload, transport);

        uninterruptedContext.LateSimulate();
        restoredContext.LateSimulate();

        restored.Position.Should().Be(uninterrupted.Position);
        restored.LinearVelocity.Should().Be(uninterrupted.LinearVelocity);
        restored.LinearSpeed.Should().Be(uninterrupted.LinearSpeed);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateSnapshot_WithQueuedTorque_ShouldReplaySameNextFrame(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext uninterruptedContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D uninterrupted = CreateDynamicCircle(uninterruptedContext);
        uninterrupted.SleepAngularSpeedThreshold = Fixed64.FromFraction(1, 64);
        uninterrupted.AddAngularImpulse((Fixed64)3);
        uninterrupted.AddTorque((Fixed64)4);

        object payload = GravitasSerializationHarness.Serialize(uninterrupted, transport);

        using GravitasWorldContext restoredContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D restored = CreateDynamicCircle(restoredContext);
        GravitasSerializationHarness.Populate(restored, payload, transport);

        restored.AngularVelocity.Should().Be(uninterrupted.AngularVelocity);
        restored.AngularSpeed.Should().Be(uninterrupted.AngularSpeed);
        restored.SleepAngularSpeedThreshold.Should().Be(uninterrupted.SleepAngularSpeedThreshold);

        uninterruptedContext.LateSimulate();
        restoredContext.LateSimulate();

        restored.AngularVelocity.Should().Be(uninterrupted.AngularVelocity);
        restored.AngularAcceleration.Should().Be(uninterrupted.AngularAcceleration);
        restored.AngularSpeed.Should().Be(uninterrupted.AngularSpeed);
        restored.Rotation.Should().Be(uninterrupted.Rotation);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Populate_ShouldNotWakeSleepingBodyWhenShapeStateChanges(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D source = CreateDynamicCircle(sourceContext);
        source.Sleep();

        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        var target = new SolidBody2D(new TestMatterAgent(targetContext), new LSCircleCollider2D((Fixed64)4))
        {
            Mass = Fixed64.One
        };
        target.Initialize(Vector2d.Zero);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsSleeping.Should().BeTrue();
        ((LSCircleCollider2D)target.Collider).Radius.Should().Be(((LSCircleCollider2D)source.Collider).Radius);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveBodyIntoRegisteredShell_ShouldReleaseRuntimeRegistration(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D source = CreateDynamicCircle(sourceContext);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);
        source.Deactivate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D target = CreateDynamicCircle(targetContext);
        targetContext.Physics2D.BodyCount.Should().Be(1);
        targetContext.Physics2D.ColliderCount.Should().Be(1);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Active.Should().BeFalse();
        target.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetContext.Physics2D.BodyCount.Should().Be(0);
        targetContext.Physics2D.ColliderCount.Should().Be(0);
        target.Collider.IsPartitioned.Should().BeFalse();
        target.Collider.IsMixedPartitioned.Should().BeFalse();

        target.Deactivate();

        targetContext.Physics2D.BodyCount.Should().Be(0);
        targetContext.Physics2D.ColliderCount.Should().Be(0);

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.Active.Should().BeFalse();
        target.DynamicId.Should().Be(-1);
        target.Collider.Id.Should().Be(-1);
        targetContext.Physics2D.BodyCount.Should().Be(0);
        targetContext.Physics2D.ColliderCount.Should().Be(0);

        target.Initialize(Vector2d.Zero);

        target.Active.Should().BeTrue();
        target.DynamicId.Should().Be(0);
        target.Collider.Id.Should().Be(0);
        targetContext.Physics2D.BodyCount.Should().Be(1);
        targetContext.Physics2D.ColliderCount.Should().Be(1);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveCollider_ShouldClearExistingPartitionMembership(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);
        source.Deactivate();
        source.IsActive.Should().BeFalse();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        targetContext.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSCircleCollider2D target = CreateStaticCircle(targetContext, Vector2d.Zero);
        targetContext.MixedCollisions.Refresh2DColliderPartition(target);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeTrue();
        WorldScanCellIndex mixedCoordinate = target.MixedPartitionCoordinates![0];
        SerializationPartitionAssertions.Mixed2DPartitionContains(
            targetContext,
            mixedCoordinate,
            target.Id).Should().BeTrue();

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Mixed2DPartitionContains(
            targetContext,
            mixedCoordinate,
            target.Id).Should().BeFalse();

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.IsActive.Should().BeTrue();
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeTrue();
        SerializationPartitionAssertions.Primary2DPartitionsShouldContain(
            targetContext,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.Mixed2DPartitionsShouldContain(
            targetContext,
            target.MixedPartitionCoordinates!,
            target.Id);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderIntoDeactivatedShell_ShouldNotRegisterInvalidId(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        object activePayload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        targetContext.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSCircleCollider2D target = CreateStaticCircle(targetContext, Vector2d.Zero);
        targetContext.MixedCollisions.Refresh2DColliderPartition(target);
        target.Deactivate();

        GravitasSerializationHarness.Populate(target, activePayload, transport);

        target.IsActive.Should().BeTrue();
        target.Id.Should().Be(-1);
        targetContext.Physics2D.ColliderCount.Should().Be(0);
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        (target.PartitionCoordinates?.Count ?? 0).Should().Be(0);
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateInactiveCollider_ShouldClearPrimaryPartitionMembershipInPureRuntime(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        source.Deactivate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D target = CreateStaticCircle(targetContext, Vector2d.Zero);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeFalse();
        WorldScanCellIndex coordinate = target.PartitionCoordinates![0];
        SerializationPartitionAssertions.Primary2DPartitionContains(
            targetContext,
            coordinate,
            target.Id).Should().BeTrue();

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Primary2DPartitionContains(
            targetContext,
            coordinate,
            target.Id).Should().BeFalse();

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeFalse();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
        target.PartitionCoordinates.Should().BeEmpty();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderShape_ShouldRefreshPrimaryAndMixedPartitionMembership(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        source.LocalOffset = new Vector2d((Fixed64)6, Fixed64.Zero);
        source.Simulate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        targetContext.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        LSCircleCollider2D target = CreateStaticCircle(targetContext, Vector2d.Zero);
        targetContext.MixedCollisions.Refresh2DColliderPartition(target);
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
        SerializationPartitionAssertions.Primary2DPartitionsShouldContain(
            targetContext,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.Mixed2DPartitionsShouldContain(
            targetContext,
            target.MixedPartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.StalePrimary2DPartitionsShouldBeCleared(
            targetContext,
            primaryCoordinatesBeforeLoad,
            target.PartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original primary partition");
        SerializationPartitionAssertions.StaleMixed2DPartitionsShouldBeCleared(
            targetContext,
            mixedCoordinatesBeforeLoad,
            target.MixedPartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original mixed partition");
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveColliderShape_ShouldRefreshPrimaryPartitionMembershipInPureRuntime(
        GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        source.LocalOffset = new Vector2d((Fixed64)6, Fixed64.Zero);
        source.Simulate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D target = CreateStaticCircle(targetContext, Vector2d.Zero);
        WorldScanCellIndex[] primaryCoordinatesBeforeLoad =
            SerializationPartitionAssertions.CopyCoordinates(target.PartitionCoordinates!);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.IsActive.Should().BeTrue();
        target.LocalOffset.Should().Be(source.LocalOffset);
        target.Bounds.Should().Be(source.Bounds);
        target.IsPartitioned.Should().BeTrue();
        target.IsMixedPartitioned.Should().BeFalse();
        (target.MixedPartitionCoordinates?.Count ?? 0).Should().Be(0);
        SerializationPartitionAssertions.Primary2DPartitionsShouldContain(
            targetContext,
            target.PartitionCoordinates!,
            target.Id);
        SerializationPartitionAssertions.StalePrimary2DPartitionsShouldBeCleared(
            targetContext,
            primaryCoordinatesBeforeLoad,
            target.PartitionCoordinates!,
            target.Id).Should().BeTrue("the loaded local offset should move the collider out of an original primary partition");
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateTriggerColliderIntoBodyCollider_ShouldRejectInvalidLoadedState(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        source.IsTrigger = true;
        object payload = GravitasSerializationHarness.Serialize(source, transport);

        using GravitasWorldContext targetContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        SolidBody2D target = CreateDynamicCircle(targetContext);
        Action loadTriggerOntoBodyCollider = () => GravitasSerializationHarness.Populate(target.Collider, payload, transport);

        loadTriggerOntoBodyCollider.Should().Throw<ArgumentException>().WithParameterName(nameof(LSCollider2D.IsTrigger));
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateUnboundCollider_ShouldApplyShapeStateWithoutPartitionRefresh(GravitasSerializationTransport transport)
    {
        using GravitasWorldContext sourceContext = Physics2DTestWorld.CreateContext(frameRate: 8);
        LSCircleCollider2D source = CreateStaticCircle(sourceContext, Vector2d.Zero);
        source.Radius = Fixed64.FromFraction(3, 2);
        source.LocalOffset = new Vector2d(Fixed64.Half, -Fixed64.Half);
        source.MixedHalfThicknessOverride = Fixed64.FromFraction(5, 4);
        source.Layer = new PhysicsLayer(3);
        source.Simulate();
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        var target = new LSCircleCollider2D(Fixed64.Half);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Radius.Should().Be(source.Radius);
        target.LocalOffset.Should().Be(source.LocalOffset);
        target.MixedHalfThicknessOverride.Should().Be(source.MixedHalfThicknessOverride);
        target.Layer.Should().Be(source.Layer);
        target.IsActive.Should().BeTrue();
        target.IsPartitioned.Should().BeFalse();
        target.IsMixedPartitioned.Should().BeFalse();
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateBoxCollider_ShouldRestoreSizeAndClosestPointGeometry(GravitasSerializationTransport transport)
    {
        var source = new LSAABBoxCollider2D(new Vector2d((Fixed64)6, (Fixed64)4));
        object payload = GravitasSerializationHarness.Serialize(source, transport);
        var target = new LSAABBoxCollider2D(Vector2d.One);

        GravitasSerializationHarness.Populate(target, payload, transport);

        target.Size.Should().Be(source.Size);
        target.HalfExtents.Should().Be(new Vector2d((Fixed64)3, (Fixed64)2));
        target.GetClosestPoint(new Vector2d((Fixed64)9, Fixed64.Zero))
            .Should().Be(new Vector2d((Fixed64)3, Fixed64.Zero));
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

    private static SolidBody2D CreateCircle(
        GravitasWorldContext context,
        PhysicsMobilityType motionType,
        Vector2d position = default)
    {
        var agent = new TestMatterAgent(context, new FixedTransform(
            new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity,
            Vector3d.One));
        var body = new SolidBody2D(agent, new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = (Fixed64)2
        };
        body.Initialize(position, motionType: motionType);
        return body;
    }

    private static SolidBody2D CreateDynamicCircle(GravitasWorldContext context, Vector2d position = default) =>
        CreateCircle(context, PhysicsMobilityType.Dynamic, position);

    private static LSCircleCollider2D CreateStaticCircle(GravitasWorldContext context, Vector2d position)
    {
        var agent = new TestMatterAgent(context, new FixedTransform(
            new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity,
            Vector3d.One));
        var collider = new LSCircleCollider2D(Fixed64.Half);
        collider.InitializeWithNoBody(agent);
        return collider;
    }

    private static void CreateStaticFloor(GravitasWorldContext context)
    {
        var agent = new TestMatterAgent(context);
        var collider = new LSAABBoxCollider2D(new Vector2d((Fixed64)8, Fixed64.One));
        collider.InitializeWithNoBody(agent);
    }

}
