using System;
using System.Numerics;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class QuadraticBodyDragTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void IdenticalSpheres_ShouldDecayByTheSelectedLaw(bool quadratic)
    {
        using var scene = CreateScene(32);
        SolidBody light = scene.CreateSphere(Vector3d.Zero, mass: Fixed64.One).Body;
        SolidBody heavy = scene.CreateSphere(Vector3d.Up * 4, mass: (Fixed64)4).Body;
        foreach (SolidBody body in new[] { light, heavy })
        {
            body.LinearDragMode = quadratic ? LinearDragMode.Quadratic : LinearDragMode.Empirical;
            body.LinearDragCoefficient = Fixed64.One;
            body.QuadraticDragCoefficient = Fixed64.One;
            body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * 4);
        }

        Step(scene.Context);

        Fixed64 area = light.Collider.Area;
        Fixed64 step = scene.Context.DeltaTime;
        if (quadratic)
        {
            Assert.Equal(Expected(4, 4, Fixed64.One, Fixed64.One, area.m_rawValue, step, light.Mass), light.LinearVelocity.X);
            Assert.Equal(Expected(4, 4, Fixed64.One, Fixed64.One, area.m_rawValue, step, heavy.Mass), heavy.LinearVelocity.X);
            Assert.InRange(heavy.LinearVelocity.X.m_rawValue, light.LinearVelocity.X.m_rawValue + 1, ((Fixed64)4).m_rawValue);
        }
        else
        {
            Assert.Equal((Fixed64)4 * (Fixed64.One - area * step), light.LinearVelocity.X);
            Assert.Equal(light.LinearVelocity.X, heavy.LinearVelocity.X);
        }
    }

    [Theory]
    [InlineData(1_500_000_000, 2_000_000_000, 2_500_000_000L, 1, 1)]
    [InlineData(-1_073_741_824, 0, 1_073_741_824L, 32_768, 32)]
    public void LargePreparedSpeed_ShouldNarrowOnlyAfterDecay(int x, int y, long speed, int density, int coefficient)
    {
        using var scene = CreateScene(1);
        scene.Context.Environment.AirDensity = (Fixed64)density;
        SolidBody body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.One }, Vector3d.Zero, FixedQuaternion.Identity).Body;
        Configure(body, (Fixed64)coefficient);
        body.AddForce(new Vector3d(x, y, 0));

        Step(scene.Context);

        var area = body.Collider.Area.m_rawValue;
        Fixed64 expectedX = Expected(x, speed, (Fixed64)density, (Fixed64)coefficient, area, Fixed64.One, body.Mass);
        Fixed64 expectedY = Expected(y, speed, (Fixed64)density, (Fixed64)coefficient, area, Fixed64.One, body.Mass);
        Assert.NotEqual(Fixed64.Zero, expectedX);
        Assert.Equal(new Vector3d(expectedX, expectedY, Fixed64.Zero), body.LinearVelocity);
    }

    [Fact]
    public void NonIntegralSpeed_ShouldRoundEachVelocityComponentWithinOneRawUnit()
    {
        using var scene = CreateScene(4);
        SolidBody body = scene.CreateSphere(Vector3d.Zero).Body;
        Configure(body, Fixed64.One);
        body.ApplyCollisionLinearVelocityDelta(new Vector3d(1, 2, -3));

        Step(scene.Context);

        double retention = 1 / (1 + (double)body.Collider.Area * Math.Sqrt(14) / 8);
        foreach (var (raw, component) in new[]
                 {
                     (body.LinearVelocity.X.m_rawValue, 1),
                     (body.LinearVelocity.Y.m_rawValue, 2),
                     (body.LinearVelocity.Z.m_rawValue, -3)
                 })
        {
            long rounded = (long)Math.Round(component * retention * Fixed64.One.m_rawValue);
            Assert.InRange(raw, rounded - 1, rounded + 1);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AreaAndSmallFactors_ShouldSurviveUntilTheCompletedRatio(bool compound)
    {
        using var scene = CreateScene(4);
        Fixed64 radius = (Fixed64)4096;
        LSCollider collider;
        if (compound)
        {
            var parts = new CompoundColliderPart[64];
            Array.Fill(parts, CompoundColliderPart.Sphere(radius, Vector3d.Zero));
            collider = new LSCompoundCollider(parts);
        }
        else
        {
            collider = new LSSphereCollider { Radius = radius };
            scene.Context.Environment.AirDensity = Fixed64.FromFraction(1, 1 << 17);
        }

        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        Configure(body, compound ? Fixed64.Epsilon : Fixed64.FromFraction(1, 1 << 16));
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        Step(scene.Context);

        BigInteger area = (BigInteger)Fixed64.Pi.m_rawValue * 4096 * 4096 * (compound ? 64 : 1);
        Fixed64 expected = Expected(1, 1, scene.Context.Environment.AirDensity, body.QuadraticDragCoefficient,
            area, scene.Context.DeltaTime, body.Mass);
        Assert.Equal(expected, body.LinearVelocity.X);
    }

    [Theory]
    [InlineData(false, 8)]
    [InlineData(true, 2)]
    public void DirectionalAreaAndMassMutation_ShouldAffectTheNextStep(bool inZ, int area)
    {
        using var scene = CreateScene(16);
        SolidBody body = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(1, 2, 4) },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        Vector3d direction = inZ ? Vector3d.Forward : Vector3d.Right;
        Configure(body, Fixed64.One);
        body.FreezeAxes = BodyFreezeAxes3D.PositionY;
        body.AddForce((direction + Vector3d.Up) * 32);

        Step(scene.Context);

        long areaRaw = ((Fixed64)area).m_rawValue;
        Fixed64 step = scene.Context.DeltaTime;
        Assert.Equal(direction * Expected(2, 2, Fixed64.One, Fixed64.One, areaRaw, step, Fixed64.One), body.LinearVelocity);
        body.Mass = (Fixed64)4;
        body.AddLinearImpulse((direction * 2 - body.LinearVelocity) * 4);

        Step(scene.Context);

        Assert.Equal(direction * Expected(2, 2, Fixed64.One, Fixed64.One, areaRaw, step, (Fixed64)4), body.LinearVelocity);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void OpenMesh_ShouldOnlyUseItsFacingProjection(bool back)
    {
        using var scene = CreateScene(4);
        var collider = MeshTestFixtures.CreateConvexQuadFloor();
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        Configure(body, Fixed64.One);
        Vector3d direction = back ? -Vector3d.Up : Vector3d.Up;
        body.ApplyCollisionLinearVelocityDelta(direction);

        Step(scene.Context);

        Fixed64 retained = Expected(1, 1, Fixed64.One, Fixed64.One, back ? 0 : collider.Area.m_rawValue,
            scene.Context.DeltaTime, body.Mass);
        Assert.Equal(direction * retained, body.LinearVelocity);
    }

    [Theory]
    [InlineData(32, false)]
    [InlineData(64, false)]
    [InlineData(64, true)]
    public void FallingSpeed_ShouldFollowSplitStepOracleUntilAnExplicitCap(int rate, bool capped)
    {
        using var scene = CreateScene(rate);
        scene.Context.Environment.Gravity = (Fixed64)8;
        scene.Context.Environment.MaxFallSpeed = capped ? Fixed64.One : (Fixed64)100;
        SolidBody body = scene.CreateSphere(Vector3d.Up * 16).Body;
        Configure(body, Fixed64.One);
        body.UseManualGrounding();
        double q = (double)body.Collider.Area / 2;
        double dt = (double)scene.Context.DeltaTime;
        double expected = 0;
        for (int frame = 0; frame < rate; frame++)
        {
            expected = expected / (1 + q * expected * dt) + 8 * dt;
            if (capped)
                expected = Math.Min(expected, 1);
            Step(scene.Context);
            Assert.InRange(-(double)body.LinearVelocity.Y, expected - 0.000001, expected + 0.000001);
        }

        if (capped)
            Assert.Equal(Fixed64.One, -body.LinearVelocity.Y);
        else
        {
            double continuous = Math.Sqrt(8 / q) * Math.Tanh(Math.Sqrt(8 * q));
            Assert.InRange(expected, continuous, continuous + 8 * dt);
        }
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void PreparedMotion_ShouldKeepDragSettingsUntilTheNextCcdToken(PhysicsRuntimeMode mode)
    {
        using var scene = CreateScene(4);
        scene.Context.Settings.RuntimeMode = mode;
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        Configure(body, Fixed64.One);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * 4);
        long token = scene.Context.LateSimulateToken;
        Assert.True(body.EnsureContinuousCollisionFramePrepared(token));
        Assert.Equal(Expected(4, 4, Fixed64.One, Fixed64.One, Fixed64.One.m_rawValue, scene.Context.DeltaTime, body.Mass),
            body.LinearVelocity.X);
        var segment = body.GetContinuousCollisionTrajectorySegment(0);
        body.QuadraticDragCoefficient = Fixed64.Zero;
        body.LinearDragMode = LinearDragMode.Empirical;
        body.LinearDragCoefficient = Fixed64.Half;

        Assert.True(body.EnsureContinuousCollisionFramePrepared(token));
        Assert.Equal(segment, body.GetContinuousCollisionTrajectorySegment(0));
        Assert.Equal(segment.Displacement / scene.Context.DeltaTime,
            body.SampleContinuousCollisionLinearVelocity(Fixed64.Half));
        Vector3d velocity = body.LinearVelocity;
        Step(scene.Context);
        Assert.Equal(velocity * Fixed64.FromFraction(7, 8), body.LinearVelocity);
    }

    [Theory]
    [InlineData(0, 1, 1)]
    [InlineData(1, 0, 1)]
    [InlineData(1, 1, 0)]
    public void DisabledTermOrRest_ShouldNotChangeMomentum(int coefficient, int density, int initialSpeed)
    {
        using var scene = CreateScene(64);
        scene.Context.Environment.AirDensity = (Fixed64)density;
        SolidBody body = scene.CreateSphere(Vector3d.Zero).Body;
        Configure(body, (Fixed64)coefficient);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * initialSpeed);

        Step(scene.Context);

        Assert.Equal(Vector3d.Right * initialSpeed, body.LinearVelocity);
    }

    [Fact]
    public void Configuration_ShouldValidateAndHashDormantTuningWithoutWaking()
    {
        using var scene = CreateScene(64);
        SolidBody body = scene.CreateSphere(Vector3d.Zero).Body;
        body.Sleep();
        var original = scene.Context.ComputeReplayHash();
        Assert.Throws<ArgumentOutOfRangeException>(() => body.LinearDragMode = (LinearDragMode)255);
        Assert.Throws<ArgumentOutOfRangeException>(() => body.QuadraticDragCoefficient = -Fixed64.Epsilon);
        Assert.Equal(original, scene.Context.ComputeReplayHash());
        body.QuadraticDragCoefficient = Fixed64.One;
        var tuned = scene.Context.ComputeReplayHash();
        Assert.NotEqual(original, tuned);
        body.LinearDragMode = LinearDragMode.Quadratic;
        Assert.NotEqual(tuned, scene.Context.ComputeReplayHash());
        Assert.True(body.IsSleeping);
    }

    private static PhysicsScenarioBuilder CreateScene(int rate)
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(rate);
        var environment = scene.Context.Environment;
        environment.Gravity = Fixed64.Zero;
        environment.AirDensity = Fixed64.One;
        environment.DampingFactor = Fixed64.Zero;
        environment.MinSpeed = Fixed64.Zero;
        environment.MaxSpeed = (Fixed64)100;
        environment.MaxFallSpeed = (Fixed64)100;
        return scene;
    }

    private static void Configure(SolidBody body, Fixed64 coefficient)
    {
        body.LinearDragMode = LinearDragMode.Quadratic;
        body.QuadraticDragCoefficient = coefficient;
        body.SleepEnabled = false;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }

    private static Fixed64 Expected(long velocity, long speed, Fixed64 density, Fixed64 coefficient,
        BigInteger areaRaw, Fixed64 dt, Fixed64 mass)
    {
        // Exact reference fractions, with integer-valued speed and input velocity.
        var scale = BigInteger.One << 32;
        var massTerm = 2 * (BigInteger)mass.m_rawValue * BigInteger.Pow(scale, 3);
        var denominator = massTerm + density.m_rawValue * (BigInteger)coefficient.m_rawValue * areaRaw * speed * dt.m_rawValue;
        var quotient = BigInteger.DivRem(BigInteger.Abs(velocity) * scale * massTerm, denominator, out var remainder);
        if (2 * remainder > denominator || (2 * remainder == denominator && !quotient.IsEven))
            quotient++;
        return Fixed64.FromRaw((long)quotient * Math.Sign(velocity));
    }
}
