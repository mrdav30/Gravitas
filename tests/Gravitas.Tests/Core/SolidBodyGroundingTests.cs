using System;
using Chronicler.Serialization;
using Chronicler.Timing;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids.Topology;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyGroundingTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Fact]
    public void Initialize_WithGroundBelow_ShouldProbeGroundImmediately()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);

        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.WasGrounded.Should().BeFalse();
        body.Body.HasHitPoint.Should().BeTrue();
        body.Body.TryGetHitPoint(out Vector3d hitPoint).Should().BeTrue();
        hitPoint.Y.Should().Be(Fixed64.Zero);
        body.Body.HitPoint.Y.Should().Be(Fixed64.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Up);
    }

    [Fact]
    public void Initialize_WithoutGround_ShouldStartAirborne()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();

        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeFalse();
        body.Body.HasHitPoint.Should().BeFalse();
        body.Body.TryGetHitPoint(out Vector3d hitPoint).Should().BeFalse();
        hitPoint.Should().Be(Vector3d.Zero);
        body.Body.HitPoint.Should().Be(Vector3d.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void LateSimulate_WhenAlreadyGrounded_ShouldExposeWasGrounded()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.WasGrounded.Should().BeTrue();
    }

    [Fact]
    public void CheckGround_WhenGroundNoLongerMatchesMask_ShouldPreservePreviousGroundedState()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(2);
        body.Body.CheckGround();

        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeTrue();
    }

    [Fact]
    public void LateSimulate_WithMovingPlatform_ShouldRefreshGroundPoint()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        StaticCollider<LSCuboidCollider> ground = CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        // Automatic height snapping uses a feet-origin body pose.
        ScenarioBody<LSSphereCollider> body = scenario.CreateBody(
            new LSSphereCollider { LocalOffset = Vector3d.Up * Fixed64.Half },
            Vector3d.Zero, FixedQuaternion.Identity);

        ground.Transform.LocalPosition = new Vector3d(Fixed64.Zero, -Fixed64.FromFraction(1, 4), Fixed64.Zero);
        ground.Collider.Simulate();
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.HitPoint.Y.Should().Be(Fixed64.FromFraction(1, 4));
        body.Body.HeightPos.Should().Be(Fixed64.FromFraction(1, 4));
    }

    [Fact]
    public void SkipGrounding_ShouldKeepBodyAirborneDuringSkipWindow()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.SetFrameRate(1);
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.SkipGrounding(Fixed64.One);
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeTrue();
        body.Body.HitPoint.Should().Be(Vector3d.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Zero);

        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.IsGrounded.Should().BeFalse();

        for (int i = 0; i < 8; i++)
        {
            scenario.Context.Simulate();
            scenario.Context.LateSimulate();
        }

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.WasGrounded.Should().BeFalse();
        body.Body.HitPoint.Y.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void SkipGrounding_ShouldRestoreStartedDeadline(GravitasSerializationTransport transport) =>
        AssertGroundingSkipContinuation(transport, startBeforeSave: true);

    [Theory]
    [MemberData(nameof(Transports))]
    public void SkipGrounding_ShouldRestorePendingWaitBeforeRateChange(GravitasSerializationTransport transport) =>
        AssertGroundingSkipContinuation(transport, startBeforeSave: false);

    private static void AssertGroundingSkipContinuation(
        GravitasSerializationTransport transport, bool startBeforeSave)
    {
        using var source = PhysicsScenarioBuilder.Create();
        using var target = PhysicsScenarioBuilder.Create();
        SolidBody uninterrupted = CreateGroundedSphere(source);
        SolidBody restored = CreateGroundedSphere(target);

        if (startBeforeSave)
        {
            source.Context.SetFrameRate(2);
            target.Context.SetFrameRate(2);
        }
        uninterrupted.SkipGrounding(Fixed64.FromFraction(3, 4));
        if (startBeforeSave)
        {
            Step(source.Context);
            Step(target.Context);
        }
        GravitasSerializationHarness.Populate(restored,
            GravitasSerializationHarness.Serialize(uninterrupted, transport), transport);
        restored.CheckGround();
        uninterrupted.CheckGround();
        Assert.False(restored.IsGrounded);
        Assert.Equal(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());

        if (!startBeforeSave)
        {
            // The first step may use a different rate than the step at request time.
            source.Context.SetFrameRate(2);
            target.Context.SetFrameRate(2);
            Step(source.Context);
            Step(target.Context);
        }
        Step(source.Context);
        Step(target.Context);
        uninterrupted.CheckGround();
        restored.CheckGround();
        Assert.False(uninterrupted.IsGrounded);
        Assert.False(restored.IsGrounded);
        Assert.Equal(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());

        Step(source.Context);
        Step(target.Context);
        uninterrupted.CheckGround();
        restored.CheckGround();
        Assert.True(uninterrupted.IsGrounded);
        Assert.True(restored.IsGrounded);
        Assert.Equal(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());
    }

    [Fact]
    public void SkipGrounding_ShouldHashDifferentDeadlines()
    {
        using var source = PhysicsScenarioBuilder.Create();
        using var target = PhysicsScenarioBuilder.Create();
        SolidBody shorter = CreateGroundedSphere(source);
        SolidBody longer = CreateGroundedSphere(target);
        shorter.SkipGrounding(Fixed64.One);
        longer.SkipGrounding(Fixed64.Two);
        Assert.NotEqual(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());
        Step(source.Context);
        Step(target.Context);

        Assert.False(shorter.IsGrounded);
        Assert.False(longer.IsGrounded);
        Assert.NotEqual(source.Context.ComputeReplayHash(), target.Context.ComputeReplayHash());
    }

    [Fact]
    public void SkipGrounding_NegativeDurationShouldRejectBeforeClearingGround()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(scenario);
        var before = scenario.Context.ComputeReplayHash();

        Assert.Throws<ArgumentException>(() => body.SkipGrounding(-Fixed64.One));

        Assert.True(body.IsGrounded);
        Assert.Equal(before, scenario.Context.ComputeReplayHash());
    }

    [Fact]
    public void SkipGrounding_ReplacementShouldSurviveTheEarlierDeadline()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(scenario);
        body.SkipGrounding(Fixed64.Zero);
        Step(scenario.Context);
        body.CheckGround();
        Assert.False(body.IsGrounded);

        body.SkipGrounding(Fixed64.One);
        Step(scenario.Context);
        body.CheckGround();
        Assert.False(body.IsGrounded);

        Step(scenario.Context);
        body.CheckGround();
        Assert.True(body.IsGrounded);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void SkipGrounding_LegacyActiveFlagShouldResumeAutomaticGrounding(
        GravitasSerializationTransport transport)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(scenario);
        body.SkipGrounding(Fixed64.One);
        object saved = GravitasSerializationHarness.Serialize(body, transport);
        object legacy = transport == GravitasSerializationTransport.Json
            ? SerializationPayloadEditor.SetJsonValue(
                SerializationPayloadEditor.RemoveJsonProperty((string)saved, "PendingGroundingSkipDuration"),
                true, "SkipGroundingCheck")
#if !GRAVITAS_DISABLE_MEMORYPACK
            : SerializationPayloadEditor.SetMemoryPackValue(
                SerializationPayloadEditor.RemoveMemoryPackEntry((byte[])saved, "PendingGroundingSkipDuration"),
                true, "SkipGroundingCheck");
#else
            : throw new ArgumentOutOfRangeException(nameof(transport));
#endif
        GravitasSerializationHarness.Populate(body, legacy, transport);
        Step(scenario.Context);
        body.CheckGround();
        Assert.True(body.IsGrounded);
    }

    [Fact]
    public void SkipGrounding_ShouldExpireAcrossWideClockRangeWithPhysicsDisabled()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(scenario);
        TimingTestUtility.SetClock(scenario.Context, (long)int.MaxValue + 1,
            new ChronicleTimestamp((long)int.MaxValue + 10, 0));
        scenario.Context.Physics.SimulatePhysics = false;
        body.SkipGrounding(Fixed64.One);

        Step(scenario.Context);
        body.CheckGround();
        Assert.False(body.IsGrounded);

        Step(scenario.Context);
        body.CheckGround();
        Assert.True(body.IsGrounded);
    }

    [Fact]
    public void SkipGrounding_OverflowShouldRejectAnImpossibleWaitAndCancelAFailedStart()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(scenario);
        TimingTestUtility.SetClock(scenario.Context, 10, new ChronicleTimestamp(long.MaxValue - 1, 0));
        var before = scenario.Context.ComputeReplayHash();
        Assert.Throws<OverflowException>(() => body.SkipGrounding(Fixed64.Two));
        Assert.Equal(before, scenario.Context.ComputeReplayHash());
        Assert.True(body.IsGrounded);

        body.SkipGrounding(Fixed64.One);
        Assert.Throws<OverflowException>(scenario.Context.Simulate);
        body.CheckGround();
        Assert.True(body.IsGrounded);
    }

    [Fact]
    public void SkipGrounding_ManualCancellationShouldRemoveOnlyTheSameBody()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.SetFrameRate(1);
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        SolidBody first = CreateEqualBody(Vector3d.Zero);
        SolidBody second = CreateEqualBody(Vector3d.Right * Fixed64.Two);
        first.SkipGrounding(Fixed64.One);
        second.SkipGrounding(Fixed64.One);
        second.UseManualGrounding();
        second.UseAutomaticGrounding();

        Step(scenario.Context);
        first.CheckGround();
        Assert.False(first.IsGrounded);
        Assert.True(second.IsGrounded);

        Step(scenario.Context);
        first.CheckGround();
        Assert.True(first.IsGrounded);

        SolidBody CreateEqualBody(Vector3d position)
        {
            var transform = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
            var body = new EqualBody(new TestMatterAgent(scenario.Context, transform),
                new LSSphereCollider { LocalOffset = Vector3d.Up * Fixed64.Two });
            body.Initialize(position, FixedQuaternion.Identity, PhysicsMobilityType.Dynamic);
            body.GroundProbeMode = GroundProbeMode.Ray;
            body.CheckGround();
            Assert.True(body.IsGrounded);
            return body;
        }
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void SkipGrounding_EndedContextShouldNotSaveItsWait(bool started, bool dispose)
    {
        using var source = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(source);
        body.SkipGrounding(Fixed64.Two);
        if (started)
            Step(source.Context);

        if (dispose)
            source.Context.Dispose();
        else
            source.Context.Reset();

        string saved = JsonRecordSerializer.Serialize(body);
        using var target = PhysicsScenarioBuilder.Create();
        SolidBody restored = CreateGroundedSphere(target);
        JsonRecordSerializer.Populate(restored, saved);
        restored.CheckGround();
        Assert.True(restored.IsGrounded);

        body.UseManualGrounding(clearGrounding: false);
        Assert.Equal(GroundingMode.Manual, body.GroundingMode);
    }

    [Fact]
    public void SkipGrounding_InactiveGridShouldStillAllowAnActiveWaitToBeSaved()
    {
        using var source = PhysicsScenarioBuilder.Create();
        using var target = PhysicsScenarioBuilder.Create();
        SolidBody body = CreateGroundedSphere(source);
        SolidBody restored = CreateGroundedSphere(target);
        body.SkipGrounding(Fixed64.One);
        Step(source.Context);
        Step(target.Context);
        source.Context.World.Dispose();

        JsonRecordSerializer.Populate(restored, JsonRecordSerializer.Serialize(body));
        restored.CheckGround();
        Assert.False(restored.IsGrounded);
        Step(target.Context);
        restored.CheckGround();
        Assert.True(restored.IsGrounded);
    }

    private sealed class EqualBody(IMatterAgent agent, LSCollider collider) : SolidBody(agent, collider)
    {
        public override bool Equals(object? obj) => obj is EqualBody;

        public override int GetHashCode() => 0;
    }

    private static SolidBody CreateGroundedSphere(PhysicsScenarioBuilder scenario)
    {
        scenario.Context.SetFrameRate(1);
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        // Probe from the feet while the raised collider stays separated from the floor.
        SolidBody body = scenario.CreateBody(
            new LSSphereCollider { LocalOffset = Vector3d.Up * Fixed64.Two },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.GroundProbeMode = GroundProbeMode.Ray;
        body.CheckGround();
        Assert.True(body.IsGrounded);
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }

    [Fact]
    public void UseManualGrounding_ShouldClearGroundStateAndSkipAutomaticProbe()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.UseManualGrounding();
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeTrue();
        body.Body.HitPoint.Should().Be(Vector3d.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void UseManualGrounding_ShouldDisableAutomaticProbeAndLeaveBodyAirborne()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.UseManualGrounding();
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeTrue();
        body.Body.HitPoint.Should().Be(Vector3d.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void SetManualGrounding_ShouldPreserveHostGroundStateDuringSimulation()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        Vector3d heightmapPoint = new(Fixed64.Zero, Fixed64.FromFraction(3, 2), Fixed64.Zero);

        body.Body.SetManualGrounding(heightmapPoint, Vector3d.Up);

        body.Body.WasGrounded.Should().BeTrue();

        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.Body.IsGrounded.Should().BeTrue();
        body.Body.WasGrounded.Should().BeTrue();
        body.Body.HitPoint.Should().Be(heightmapPoint);
        body.Body.GroundNormal.Should().Be(Vector3d.Up);
        body.Body.HeightPos.Should().Be(heightmapPoint.Y);
    }

    [Fact]
    public void ClearManualGrounding_ShouldKeepAutomaticProbeDisabled()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.SetManualGrounding(new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero), Vector3d.Up);
        body.Body.ClearManualGrounding();
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        body.Body.GroundingMode.Should().Be(GroundingMode.Manual);
        body.Body.IsGrounded.Should().BeFalse();
        body.Body.WasGrounded.Should().BeTrue();
        body.Body.HitPoint.Should().Be(Vector3d.Zero);
        body.Body.GroundNormal.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void UseAutomaticGrounding_ShouldResumeProbeOwnedGrounding()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(1));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.SetManualGrounding(new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero), Vector3d.Up);
        body.Body.UseAutomaticGrounding();

        body.Body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.Body.IsGrounded.Should().BeTrue();
        body.Body.HitPoint.Y.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void GroundingModeTransitions_ShouldRespectNoClearAndNoImmediateRefreshOptions()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        var platform = new FixedTransform(Vector3d.Down, FixedQuaternion.Identity, Vector3d.One);
        Vector3d manualPoint = new(Fixed64.Zero, Fixed64.Half, Fixed64.Zero);
        int groundedChanges = 0;
        body.Body.OnGrounded += _ => groundedChanges++;

        body.Body.SetManualGrounding(manualPoint, Vector3d.Up, platform);
        body.Body.UseManualGrounding(clearGrounding: false);
        body.Body.AddForce(Vector3d.Right);
        scenario.Context.LateSimulate();
        body.Body.UseAutomaticGrounding(checkGroundImmediately: false);

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.Body.HitPlatform.Should().BeSameAs(platform);
        body.Body.HitPoint.Should().Be(manualPoint);
        body.Body.LastGroundedPosition.Should().Be(Vector3d.Zero);
        body.Body.Position3d.X.Should().BeGreaterThan(Fixed64.Zero);
        groundedChanges.Should().Be(1);
    }

    [Fact]
    public void UseAutomaticGrounding_WhenInactive_ShouldOnlyChangeOwnershipMode()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        body.Body.UseManualGrounding();
        body.Body.Deactivate();

        body.Body.UseAutomaticGrounding();

        body.Body.Active.Should().BeFalse();
        body.Body.GroundingMode.Should().Be(GroundingMode.Automatic);
        body.Body.IsGrounded.Should().BeFalse();
    }

    [Fact]
    public void CheckGround_ShouldStoreSlopeNormal()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        FixedQuaternion slopeRotation = FixedQuaternion.FromEulerAnglesInDegrees(
            Fixed64.Zero,
            Fixed64.Zero,
            (Fixed64)15);
        CreateGround(scenario, new PhysicsLayer(1), rotation: slopeRotation);
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);

        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.IsGrounded.Should().BeTrue();
        body.Body.GroundNormal.Should().NotBe(Vector3d.Zero);
        body.Body.GroundNormal.Should().NotBe(Vector3d.Up);
        body.Body.GroundNormal.Y.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void CheckGround_ShouldHonorGroundCheckLayerMask()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        CreateGround(scenario, new PhysicsLayer(2));
        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);

        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);

        body.Body.IsGrounded.Should().BeFalse();

        scenario.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(2);
        body.Body.CheckGround();

        body.Body.IsGrounded.Should().BeTrue();
    }

    [Fact]
    public void AutomaticGrounding_WithUnmaterializableSurfaceWitness_ShouldPreserveGroundingWithoutChangingHeight()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        Fixed64 x = Fixed64.MaxValue - Fixed64.FromFraction(1, 16);
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    Fixed64.MaxValue - (Fixed64)8,
                    (Fixed64)(-8),
                    (Fixed64)(-8)),
                new Vector3d(
                    ScalarFaceGrid.LastCenter,
                    (Fixed64)8,
                    (Fixed64)8),
                topologyMetrics: GridTopologyMetrics.Rectangular(ScalarFaceGrid.CellWidth, Fixed64.One, Fixed64.One)),
            out _).Should().BeTrue();
        context.World.TryGetGrid(new Vector3d(x, Fixed64.Zero, Fixed64.Zero), out _).Should().BeTrue();
        context.Settings.GroundCheckLayerMask = PhysicsLayerMask.FromLayer(1);
        context.Environment.Gravity = Fixed64.Zero;
        var ground = new LSCuboidCollider
        {
            Layer = new PhysicsLayer(1),
            Size = new Vector3d(Fixed64.One, Fixed64.One, (Fixed64)4)
        };
        ground.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d(x, -Fixed64.Half, Fixed64.Zero),
                FixedQuaternion.FromEulerAnglesInDegrees(
                    Fixed64.Zero,
                    Fixed64.Zero,
                    (Fixed64)15),
                Vector3d.One)));
        var body = new SolidBody(
            new TestMatterAgent(context),
            // Keep the physical sphere above the sloped floor. The probe stays
            // at the feet and can still hit an unrepresentable surface point.
            new LSSphereCollider { LocalOffset = Vector3d.Up })
        {
            Mass = Fixed64.One,
            GroundProbeMode = GroundProbeMode.SweptSphere,
            GroundProbeRadius = Fixed64.Half,
            GroundOriginOffset = Fixed64.Half,
            GroundedDistanceRay = Fixed64.One,
            GroundDownDistanceOnAir = Fixed64.One
        };

        body.Initialize(
            new Vector3d(x, Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity);

        body.Collider.BoundsMin.Y.Should().BeGreaterThan(ground.BoundsMax.Y);
        body.IsGrounded.Should().BeTrue();
        body.HasHitPoint.Should().BeFalse();
        body.TryGetHitPoint(out Vector3d hitPoint).Should().BeFalse();
        hitPoint.Should().Be(Vector3d.Zero);
        Action readPoint = () => _ = body.HitPoint;
        readPoint.Should().Throw<InvalidOperationException>()
            .WithMessage("*TryGetHitPoint*");

        context.Simulate();
        context.LateSimulate();

        body.IsGrounded.Should().BeTrue();
        body.HeightPos.Should().Be(Fixed64.Zero);

        body.Sleep();
        body.CheckGround();
        body.IsSleeping.Should().BeTrue();
        body.HasHitPoint.Should().BeFalse();

        // Translate the same geometry into the scalar interior. A newly
        // representable witness changes support, while its repeated query does not.
        Vector3d interiorPosition = new(x - (Fixed64)2, Fixed64.Zero, Fixed64.Zero);
        ground.Transform.TrySetWorldPosition(interiorPosition + Vector3d.Down * Fixed64.Half)
            .Should().BeTrue();
        ground.Simulate();
        body.SetPosition(interiorPosition);
        body.Sleep();
        body.CheckGround();
        body.IsSleeping.Should().BeFalse();
        body.HasHitPoint.Should().BeTrue();
        Vector3d interiorPoint = body.HitPoint;

        body.Sleep();
        body.CheckGround();
        body.IsSleeping.Should().BeTrue();
        body.HitPoint.Should().Be(interiorPoint);
    }

    private static StaticCollider<LSCuboidCollider> CreateGround(
        PhysicsScenarioBuilder scenario,
        PhysicsLayer layer,
        Vector3d? center = null,
        FixedQuaternion? rotation = null)
    {
        FixedTransform transform = new(
            center ?? new Vector3d(Fixed64.Zero, -Fixed64.Half, Fixed64.Zero),
            rotation ?? FixedQuaternion.Identity,
            Vector3d.One);
        var agent = new TestMatterAgent(scenario.Context, transform);
        var collider = new LSCuboidCollider
        {
            Layer = layer,
            Size = new Vector3d((Fixed64)8, Fixed64.One, (Fixed64)8)
        };

        collider.InitializeWithNoBody(agent);
        return new StaticCollider<LSCuboidCollider>(collider, transform);
    }

    private readonly record struct StaticCollider<TCollider>(TCollider Collider, FixedTransform Transform)
        where TCollider : LSCollider;
}
