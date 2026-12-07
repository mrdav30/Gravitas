using Chronicler.Timing;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Determinism;

public sealed class GravitasReplayConformanceTests
{
    private readonly ITestOutputHelper _output;

    public GravitasReplayConformanceTests(ITestOutputHelper output) => _output = output;

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void WideClockReplayPreservesContactsAndPhaseProgression(PhysicsRuntimeMode mode)
    {
        using var first = CreateScenario();
        using var second = CreateScenario();
        using var control = CreateScenario();
        const long initialFrame = int.MaxValue - 2L;
        var origin = new ChronicleTimestamp(3155760000L, 0);
        TimingTestUtility.SetClock(first, initialFrame, origin);
        TimingTestUtility.SetClock(second, initialFrame, origin);
        TimingTestUtility.SetLateToken(first, initialFrame);
        TimingTestUtility.SetLateToken(second, initialFrame);
        int contacts = 0;
        if (mode == PhysicsRuntimeMode.TwoD)
            GetBody2D(first, 0).Collider.OnContactEnter += _ => contacts++;
        else if (mode == PhysicsRuntimeMode.Mixed)
            GetBody2D(first, 0).Collider.OnMixedContactEnter += _ => contacts++;

        for (int step = 1; step <= 8; step++)
        {
            first.Simulate();
            first.LateSimulate();
            second.Simulate();
            second.LateSimulate();
            control.Simulate();
            control.LateSimulate();
            if (mode == PhysicsRuntimeMode.ThreeD)
            {
                Assert.Equal(GetMover3D(control).Position3d, GetMover3D(first).Position3d);
                Assert.Equal(GetMover3D(control).Rotation, GetMover3D(first).Rotation);
                Assert.Equal(GetMover3D(control).LinearVelocity, GetMover3D(first).LinearVelocity);
            }
            else
            {
                Assert.Equal(GetBody2D(control, 0).Position, GetBody2D(first, 0).Position);
                Assert.Equal(GetBody2D(control, 0).Rotation, GetBody2D(first, 0).Rotation);
                Assert.Equal(GetBody2D(control, 0).LinearVelocity, GetBody2D(first, 0).LinearVelocity);
            }
            Assert.Equal(initialFrame + step, first.FrameCount);
            Assert.Equal(initialFrame + step, first.LateSimulateToken);
            Assert.True(first.ElapsedTime > origin);
            var hash = first.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
            Assert.Equal(hash, second.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
            _output.WriteLine($"wide-replay:{mode}:{step}:{hash}");
        }
        if (mode == PhysicsRuntimeMode.ThreeD)
        {
            Assert.True(GetMover3D(first).Position3d.X < Fixed64.Half, "CCD must stop the mover before the thin wall.");
            Assert.True(GetMover3D(first).LinearVelocity.X <= Fixed64.Zero);
        }
        else
            Assert.True(contacts > 0, "The trace must actually exercise collision contacts, not just an empty clock.");

        GravitasWorldContext CreateScenario()
        {
            var context = mode switch
            {
                PhysicsRuntimeMode.ThreeD => Create3DContinuousCollisionReplayScenario(),
                PhysicsRuntimeMode.TwoD => CreatePure2DReplayScenario(),
                _ => CreateMixedReplayScenario()
            };
            if (mode == PhysicsRuntimeMode.ThreeD)
                GetMover3D(context).ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)8);
            else
                GetBody2D(context, 0).ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)8);
            return context;
        }

        static SolidBody GetMover3D(GravitasWorldContext context)
        {
            Assert.True(context.Physics.TryGetColliderById(1, out var collider));
            return collider!.Body!;
        }
    }

    public static TheoryData<GravitasSerializationTransport> Transports =>
        GravitasSerializationTransportCases.All();

    [Fact]
    public void ReplayHashTrace_ShouldMatchForRepeated3DContinuousCollisionRuns()
    {
        ReplayConformanceHarness.AssertRepeatedRunsMatch(
            Create3DContinuousCollisionReplayScenario,
            frameCount: 10);
    }

    [Fact]
    public void ReplayHashTrace_ShouldMatchForRepeated3DMeshAndCompoundRuns()
    {
        ReplayConformanceHarness.AssertRepeatedRunsMatch(
            Create3DMeshAndCompoundReplayScenario,
            frameCount: 8);
    }

    [Fact]
    public void ReplayHashTrace_ShouldMatchForRepeatedPure2DRuns()
    {
        ReplayConformanceHarness.AssertRepeatedRunsMatch(
            CreatePure2DReplayScenario,
            frameCount: 12);
    }

    [Fact]
    public void ReplayHashTrace_ShouldMatchForRepeatedMixedRunsWithQueryCacheMutation()
    {
        ReplayConformanceHarness.AssertRepeatedRunsMatch(
            CreateMixedReplayScenario,
            frameCount: 10,
            beforeFrame: static (context, frame) =>
            {
                if ((frame & 1) == 0)
                {
                    _ = context.QueryMixed.SweepSphereAgainst2D(
                        new Vector3d((Fixed64)(-3), Fixed64.Zero, Fixed64.Zero),
                        new Vector3d((Fixed64)3, Fixed64.Zero, Fixed64.Zero),
                        Fixed64.Half,
                        PhysicsLayerMask.All,
                        out _);
                }
            });
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void ReplayHashTrace_ShouldMatchWithActiveDissipationAndOrderedDrive(PhysicsRuntimeMode mode)
    {
        ReplayConformanceHarness.AssertRepeatedRunsMatch(
            () =>
            {
                var scene = PhysicsScenarioBuilder.Create();
                var context = scene.Context;
                context.Settings.RuntimeMode = mode;
                context.SetFrameRate(64);
                context.Environment.Gravity = Fixed64.Zero;
                context.Environment.AirDensity = Fixed64.One;
                context.Environment.DampingFactor = Fixed64.Quarter;
                if (mode != PhysicsRuntimeMode.TwoD)
                {
                    SolidBody body = scene.CreateCuboid(Vector3d.Up * (Fixed64)4).Body;
                    body.AngularDragCoefficient = Fixed64.Quarter;
                    body.AngularDampingScale = Fixed64.Half;
                }
                if (mode != PhysicsRuntimeMode.ThreeD)
                {
                    SolidBody2D body = CreateCircle2D(context, Vector2d.Zero);
                    body.AngularDragCoefficient = Fixed64.Quarter;
                    body.AngularDampingScale = Fixed64.Half;
                }
                return context;
            },
            frameCount: 24,
            beforeFrame: (context, frame) =>
            {
                Fixed64 coefficient = frame % 4 == 0 ? Fixed64.Zero : Fixed64.Half;
                Fixed64 drive = frame % 8 < 4 ? Fixed64.One : -Fixed64.One;
                if (mode != PhysicsRuntimeMode.TwoD)
                {
                    Assert.True(context.Physics.TryGetColliderById(0, out var spatial));
                    var body3D = Assert.IsType<SolidBody>(spatial!.Body);
                    body3D.LinearDragCoefficient = coefficient;
                    body3D.AddForce(Vector3d.Right * drive);
                    body3D.AddTorque(Vector3d.Up * drive);
                }
                if (mode != PhysicsRuntimeMode.ThreeD)
                {
                    SolidBody2D body2D = GetBody2D(context, colliderId: 0);
                    body2D.LinearDragCoefficient = coefficient;
                    body2D.AddForce(Vector2d.Right * drive);
                    body2D.AddTorque(drive);
                }
            });
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void ReplayHashTrace_ShouldMatchAfterChroniclerRestore3D(
        GravitasSerializationTransport transport)
    {
        using PhysicsScenarioBuilder sourceScenario = Create3DScenario();
        ScenarioBody<LSCuboidCollider> source = sourceScenario.CreateCuboid(
            Vector3d.Zero,
            mass: (Fixed64)3);

        using PhysicsScenarioBuilder restoredScenario = Create3DScenario();
        ScenarioBody<LSCuboidCollider> restored = restoredScenario.CreateCuboid(
            Vector3d.Zero,
            mass: Fixed64.One);

        sourceScenario.Context.Environment.AirDensity = restoredScenario.Context.Environment.AirDensity = Fixed64.One;
        sourceScenario.Context.Environment.DampingFactor = restoredScenario.Context.Environment.DampingFactor = Fixed64.Quarter;
        source.Body.LinearDragMode = LinearDragMode.Quadratic;
        source.Body.QuadraticDragCoefficient = Fixed64.Half;
        source.Body.AddForce(new Vector3d((Fixed64)3, Fixed64.Zero, Fixed64.Zero));
        restored.Body.AddForce(new Vector3d((Fixed64)3, Fixed64.Zero, Fixed64.Zero));
        AdvanceBoth(sourceScenario.Context, restoredScenario.Context, frameCount: 4);

        source.Body.LinearDragCoefficient = Fixed64.Half;
        source.Body.AngularDragCoefficient = Fixed64.Half;
        source.Body.AngularDampingScale = Fixed64.Two;
        source.Body.AddTorque(new Vector3d(Fixed64.Zero, (Fixed64)2, Fixed64.Zero));
        Assert.NotEqual(Vector3d.Zero, source.Body.LinearAcceleration);
        object payload = GravitasSerializationHarness.Serialize(source.Body, transport);
        restored.Body.AddForce(Vector3d.Left);
        GravitasSerializationHarness.Populate(restored.Body, payload, transport);
        Assert.Equal(source.Body.LinearAcceleration, restored.Body.LinearAcceleration);

        ReplayConformanceHarness.AssertNextFramesMatch(
            sourceScenario.Context,
            restoredScenario.Context,
            frameCount: 16);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void ReplayHashTrace_ShouldMatchAfterChroniclerRestore2D(
        GravitasSerializationTransport transport)
    {
        foreach (bool mixed in new[] { false, true })
        {
            using GravitasWorldContext sourceContext = mixed ? CreateMixedReplayScenario() : CreatePure2DReplayScenario();
            using GravitasWorldContext restoredContext = mixed ? CreateMixedReplayScenario() : CreatePure2DReplayScenario();
            SolidBody2D source = GetBody2D(sourceContext, colliderId: 0);
            SolidBody2D restored = GetBody2D(restoredContext, colliderId: 0);

            sourceContext.Environment.AirDensity = restoredContext.Environment.AirDensity = Fixed64.One;
            sourceContext.Environment.DampingFactor = restoredContext.Environment.DampingFactor = Fixed64.Quarter;
            Assert.Equal(PhysicsMobilityType.Dynamic, source.MotionType);
            source.LinearDragMode = restored.LinearDragMode = LinearDragMode.Quadratic;
            source.QuadraticDragCoefficient = restored.QuadraticDragCoefficient = Fixed64.Half;
            source.QuadraticDragReferenceDepth = restored.QuadraticDragReferenceDepth = Fixed64.Half;
            AdvanceBoth(sourceContext, restoredContext, frameCount: 4);

            source.LinearDragCoefficient = Fixed64.Half;
            source.AngularDragCoefficient = Fixed64.Half;
            source.AngularDampingScale = Fixed64.Two;
            source.AddTorque((Fixed64)2);
            object payload = GravitasSerializationHarness.Serialize(source, transport);
            restored.LinearDragMode = LinearDragMode.Empirical;
            restored.AddForce(Vector2d.Left);
            GravitasSerializationHarness.Populate(restored, payload, transport);

            ReplayConformanceHarness.AssertNextFramesMatch(sourceContext, restoredContext, frameCount: 16);
        }
    }

    [Fact]
    public void ComputeReplayHash_Authoritative_ShouldNotAllocateAfterWarmup()
    {
        // Hashing must be allocation-free in front-phase dense-pair state and
        // post-late state; these warmups intentionally do not replay full frames.
        using PhysicsScenarioBuilder scenario3D = Create3DScenario();
        scenario3D.CreateSphere(Vector3d.Zero);
        scenario3D.Context.LateSimulate();

        using PhysicsScenarioBuilder dense3D = Create3DScenario();
        dense3D.CreateSphere(Vector3d.Zero);
        dense3D.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        dense3D.Context.Simulate();

        using GravitasWorldContext context2D = CreatePure2DReplayScenario();
        context2D.LateSimulate();

        using GravitasWorldContext mixedContext = CreateMixedReplayScenario();
        mixedContext.LateSimulate();

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(
            () =>
            {
                _ = scenario3D.Context.ComputeReplayHash();
                _ = scenario3D.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
                _ = dense3D.Context.ComputeReplayHash();
                _ = dense3D.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
                _ = context2D.ComputeReplayHash();
                _ = context2D.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
                _ = mixedContext.ComputeReplayHash();
                _ = mixedContext.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
            },
            warmupIterations: 16,
            stabilizationIterations: 8,
            measurementIterations: 16);

        allocatedBytes.Should().Be(0);
    }

    private static PhysicsScenarioBuilder Create3DScenario()
    {
        PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.SetFrameRate(8);
        scenario.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        scenario.Context.Environment.AirDensity = Fixed64.Zero;
        scenario.Context.Environment.DampingFactor = Fixed64.Zero;
        return scenario;
    }

    private static GravitasWorldContext Create3DContinuousCollisionReplayScenario()
    {
        PhysicsScenarioBuilder scenario = Create3DScenario();

        var wall = new LSCuboidCollider
        {
            Size = new Vector3d(Fixed64.FromFraction(1, 8), (Fixed64)4, (Fixed64)4)
        };
        scenario.InitializeStaticCollider(wall, new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Zero));

        ScenarioBody<LSSphereCollider> mover = scenario.CreateSphere(
            new Vector3d((Fixed64)(-2), Fixed64.Zero, Fixed64.Zero),
            mass: Fixed64.One);
        mover.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.Body.AddForce(Vector3d.Right * (Fixed64)10);

        return scenario.Context;
    }

    private static GravitasWorldContext Create3DMeshAndCompoundReplayScenario()
    {
        PhysicsScenarioBuilder scenario = Create3DScenario();

        Vector3d[] vertices =
        {
            new(-Fixed64.Half, -Fixed64.Half, Fixed64.Zero),
            new(Fixed64.Half, -Fixed64.Half, Fixed64.Zero),
            new(-Fixed64.Half, Fixed64.Half, Fixed64.Zero),
            new(Fixed64.Half, Fixed64.Half, Fixed64.Zero)
        };
        int[] triangles = { 0, 2, 1, 1, 2, 3 };
        var mesh = new LSMeshCollider(
            vertices,
            triangles,
            MeshColliderMode.Convex,
            MeshInertiaPolicy.SurfaceApproximation);
        scenario.InitializeStaticCollider(mesh, new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Zero));

        var compound = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero)),
            CompoundColliderPart.Cuboid(
                Vector3d.One,
                new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero)));
        ScenarioBody<LSCompoundCollider> body = scenario.CreateBody(
            compound,
            new Vector3d((Fixed64)(-1), Fixed64.Zero, Fixed64.Zero),
            FixedQuaternion.Identity,
            mass: (Fixed64)2);
        body.Body.AddForce(Vector3d.Right * (Fixed64)2);
        body.Body.AddTorque(new Vector3d(Fixed64.Zero, Fixed64.One, Fixed64.Zero));

        return scenario.Context;
    }

    private static GravitasWorldContext CreatePure2DReplayScenario()
    {
        GravitasWorldContext context = Physics2DTestWorld.CreateContext(frameRate: 8);
        context.Environment.Gravity = Fixed64.Zero;
        SolidBody2D mover = CreateCircle2D(context, Vector2d.Zero);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddForce(new Vector2d((Fixed64)5, Fixed64.Zero));
        mover.AddTorque(Fixed64.One);
        _ = CreateBox2D(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        return context;
    }

    private static GravitasWorldContext CreateMixedReplayScenario()
    {
        GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.SetFrameRate(8);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        EnsureGrid(context, extent: 24);

        var agent3D = new TestMatterAgent(
            context,
            new FixedTransform(
                new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero),
                FixedQuaternion.Identity,
                Vector3d.One));
        var body3D = new SolidBody(agent3D, new LSSphereCollider())
        {
            Mass = (Fixed64)2
        };
        body3D.Initialize(
            agent3D.Transform.LocalPosition,
            FixedQuaternion.Identity,
            PhysicsMobilityType.Static);

        SolidBody2D body2D = CreateCircle2D(context, new Vector2d((Fixed64)(-1), Fixed64.Zero));
        body2D.AddForce(new Vector2d((Fixed64)6, Fixed64.Zero));
        return context;
    }

    private static SolidBody2D CreateCircle2D(
        GravitasWorldContext context,
        Vector2d position,
        bool immovable = false)
    {
        var transform = new FixedTransform(
            new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity,
            Vector3d.One);
        var body = new SolidBody2D(
            new TestMatterAgent(context, transform),
            new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = (Fixed64)2
        };
        body.Initialize(position, motionType: immovable ? PhysicsMobilityType.Static : PhysicsMobilityType.Dynamic);
        return body;
    }

    private static SolidBody2D CreateBox2D(
        GravitasWorldContext context,
        Vector2d position,
        bool immovable)
    {
        var transform = new FixedTransform(
            new Vector3d(position.X, Fixed64.Zero, position.Y),
            FixedQuaternion.Identity,
            Vector3d.One);
        var body = new SolidBody2D(
            new TestMatterAgent(context, transform),
            new LSAABBoxCollider2D(Vector2d.One))
        {
            Mass = Fixed64.One
        };
        body.Initialize(position, motionType: immovable ? PhysicsMobilityType.Static : PhysicsMobilityType.Dynamic);
        return body;
    }

    private static SolidBody2D GetBody2D(GravitasWorldContext context, int colliderId)
    {
        context.Physics2D.TryGetColliderById(colliderId, out LSCollider2D? collider)
            .Should()
            .BeTrue();
        collider!.Body.Should().NotBeNull();
        return collider.Body!;
    }

    private static void AdvanceBoth(
        GravitasWorldContext first,
        GravitasWorldContext second,
        int frameCount)
    {
        for (int frame = 0; frame < frameCount; frame++)
        {
            first.Simulate();
            first.LateSimulate();
            second.Simulate();
            second.LateSimulate();
        }
    }

    private static void EnsureGrid(GravitasWorldContext context, int extent)
    {
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d((Fixed64)(-extent), (Fixed64)(-extent), (Fixed64)(-extent)),
                new Vector3d((Fixed64)extent, (Fixed64)extent, (Fixed64)extent)),
            out _).Should().BeTrue();
    }
}
