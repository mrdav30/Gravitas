using System;
using System.Numerics;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed class QuadraticPlanarDragTests
{
    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, 32, 2, true)]
    [InlineData(PhysicsRuntimeMode.TwoD, 64, 2, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, 32, 1, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, 64, 1, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, 32, 8, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, 64, 8, true)]
    [InlineData(PhysicsRuntimeMode.TwoD, 64, 2, false)]
    public void CargoCoast_ShouldKeepMaterialTuningAcrossMassesAndDepths(
        PhysicsRuntimeMode mode, int rate, int slabQuarters, bool quadratic)
    {
        using var scene = CreateScene(mode, rate);
        scene.Context.Environment.MaxSpeed = (Fixed64)8;
        scene.Context.Settings.Mixed2DHalfThickness = Fixed64.FromFraction(slabQuarters, 4);
        if (mode == PhysicsRuntimeMode.Mixed)
            scene.CreateSphere(new Vector3d(-8, 0, -8), immovable: true);

        (int Mass, Fixed64 Depth, int Speed)[] cases =
        {
            (1, Fixed64.Half, 8), (4, Fixed64.Half, 8), (1, Fixed64.One, 8),
            (1, Fixed64.Half, 2), (4, Fixed64.Half, 2)
        };
        var bodies = new SolidBody2D[cases.Length];
        var positions = new Fixed64[cases.Length];
        var speeds = new Fixed64[cases.Length];
        for (int i = 0; i < cases.Length; i++)
        {
            var (mass, depth, speed) = cases[i];
            Vector2d position = new(0, i * 4 - 8);
            SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), position, mass);
            body.LinearDragMode = quadratic ? LinearDragMode.Quadratic : LinearDragMode.Empirical;
            // Match the shallow, light hull's first step from speed eight.
            body.LinearDragCoefficient = Fixed64.FromFraction(2 * rate, rate + 2);
            body.QuadraticDragReferenceDepth = depth;
            body.AddLinearImpulse(Vector2d.Right * (Fixed64)(speed * mass));
            bodies[i] = body;
            speeds[i] = (Fixed64)speed;
        }

        for (int frame = 0; frame < 2 * rate; frame++)
        {
            Step(scene.Context);
            for (int i = 0; i < cases.Length; i++)
            {
                var (mass, depth, _) = cases[i];
                if (quadratic)
                {
                    decimal speed = speeds[i].m_rawValue / 4294967296m;
                    decimal drag = depth.m_rawValue / 4294967296m * speed / (2 * mass * rate);
                    speeds[i] = Fixed64.FromRaw((long)Math.Round(speeds[i].m_rawValue / (1 + drag)));
                    positions[i] += speeds[i] * scene.Context.DeltaTime;
                    Assert.Equal(speeds[i], bodies[i].LinearVelocity.X);
                    Assert.Equal(positions[i], bodies[i].Position.X);
                }
                else if (frame == 0 && i == 0)
                {
                    long calibrated = (long)Math.Round(8 * 4294967296m / (1 + 2m / rate));
                    Assert.InRange(bodies[i].LinearVelocity.X.m_rawValue, calibrated - 4, calibrated + 4);
                }
                Assert.Equal(Fixed64.Zero, bodies[i].LinearVelocity.Y);
            }
        }

        Assert.True(bodies[0].Position.X < (Fixed64)9);
        if (quadratic)
        {
            Assert.True(bodies[1].Position.X > (Fixed64)9);
            Assert.True(bodies[2].Position.X < bodies[0].Position.X);
        }
        else
        {
            Assert.Equal(bodies[0].Position.X, bodies[1].Position.X);
            Assert.Equal(bodies[0].Position.X, bodies[2].Position.X);
            Assert.Equal(bodies[3].Position.X, bodies[4].Position.X);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RectangleAndSpatialExtrusion_ShouldAgreeWhenFrontalAreasMatch(bool alongZ)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.Both, 4);
        SolidBody2D planar = CreateCargo(scene.Context, new LSAABBoxCollider2D(new Vector2d(2, 1)), Vector2d.Zero, 1);
        SolidBody spatial = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(Fixed64.Two, Fixed64.Half, Fixed64.One) },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        spatial.LinearDragMode = LinearDragMode.Quadratic;
        spatial.QuadraticDragCoefficient = Fixed64.One;
        Vector2d direction = alongZ ? Vector2d.Forward : Vector2d.Right;
        planar.AddLinearImpulse(direction * Fixed64.Two);
        spatial.AddLinearImpulse(new Vector3d(direction.X, Fixed64.Zero, direction.Y) * Fixed64.Two);

        Step(scene.Context);

        Fixed64 speed = Expected(2, 2, Fixed64.One, Fixed64.One, alongZ ? 2 : 1, Fixed64.Half, 4);
        Assert.Equal(direction * speed, planar.LinearVelocity);
        Assert.Equal(new Vector2d(spatial.LinearVelocity.X, spatial.LinearVelocity.Z), planar.LinearVelocity);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void MixedContact_ShouldStartFromQuadraticallyPreparedDisplacement(int thickness)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.Mixed, 4);
        scene.Context.Environment.MaxSpeed = (Fixed64)8;
        scene.Context.Settings.Mixed2DHalfThickness = (Fixed64)thickness;
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        int entered = 0;
        body.Collider.OnMixedContactEnter += _ => entered++;
        scene.CreateSphere(new Vector3d(2, 0, 0), immovable: true);
        body.AddLinearImpulse(Vector2d.Right * (Fixed64)8);

        Step(scene.Context);

        Fixed64 prepared = Expected(8, 8, Fixed64.One, Fixed64.One, 1, Fixed64.Half, 4);
        Assert.Equal(1, entered);
        Assert.Equal(prepared * scene.Context.DeltaTime, body.GetContinuousCollisionTrajectorySegment(0).Displacement.X);
        Assert.True(body.LinearVelocity.X < prepared);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    public void Configuration_ShouldUseTheNextPreparedTokenWithoutChangingTheExistingTrajectory(PhysicsRuntimeMode mode, bool remainQuadratic)
    {
        using var scene = CreateScene(mode, 4);
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddLinearImpulse(Vector2d.Right * (Fixed64)4);
        long token = scene.Context.LateSimulateToken;
        Assert.True(body.EnsureContinuousCollisionFramePrepared(token));
        var segment = body.GetContinuousCollisionTrajectorySegment(0);
        Vector2d velocity = body.LinearVelocity;
        if (!remainQuadratic)
            body.LinearDragMode = LinearDragMode.Empirical;
        body.LinearDragCoefficient = Fixed64.Half;
        body.QuadraticDragCoefficient = Fixed64.Two;
        body.QuadraticDragReferenceDepth = Fixed64.Two;

        Assert.True(body.EnsureContinuousCollisionFramePrepared(token));
        Assert.Equal(segment, body.GetContinuousCollisionTrajectorySegment(0));
        Assert.Equal(velocity, body.LinearVelocity);
        Assert.Equal(segment.Displacement / scene.Context.DeltaTime,
            body.SampleContinuousCollisionLinearVelocity(Fixed64.Half));

        Step(scene.Context);
        if (remainQuadratic)
        {
            decimal speed = velocity.X.m_rawValue / 4294967296m;
            long raw = (long)Math.Round(velocity.X.m_rawValue / (1 + speed / 2));
            Assert.Equal(Vector2d.Right * Fixed64.FromRaw(raw), body.LinearVelocity);
        }
        else
            Assert.Equal(velocity * Fixed64.FromFraction(7, 8), body.LinearVelocity);
    }

    [Theory]
    [InlineData(1_500_000_000, 2_000_000_000, 2_500_000_000L, 1, 1)]
    [InlineData(-1_073_741_824, 0, 1_073_741_824L, 32_768, 32)]
    [InlineData(int.MinValue, 0, 2_147_483_648L, 1, 1)]
    public void WideSpeedAndSubquantumRetention_ShouldRoundOnlyTheCompletedVelocity(
        int x, int y, long speed, int density, int coefficient)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.TwoD, 1);
        scene.Context.Environment.AirDensity = (Fixed64)density;
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        body.QuadraticDragCoefficient = (Fixed64)coefficient;
        body.AddForce(new Vector2d(x, y));

        Step(scene.Context);

        Fixed64 expectedX = Expected(x, speed, (Fixed64)density, (Fixed64)coefficient, 1, Fixed64.Half, 1);
        Fixed64 expectedY = Expected(y, speed, (Fixed64)density, (Fixed64)coefficient, 1, Fixed64.Half, 1);
        Assert.NotEqual(Fixed64.Zero, expectedX);
        Assert.Equal(new Vector2d(expectedX, expectedY), body.LinearVelocity);
    }

    [Fact]
    public void LargeReferenceAreaWithSmallTuning_ShouldPreserveTheCompletedRatio()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.TwoD, 1);
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.One), Vector2d.Zero, 1);
        body.QuadraticDragCoefficient = Fixed64.FromRaw(1);
        body.QuadraticDragReferenceDepth = Fixed64.MaxValue;
        body.AddLinearImpulse(Vector2d.Right);

        Step(scene.Context);

        Assert.Equal(Vector2d.Right * Expected(1, 1, Fixed64.One, Fixed64.FromRaw(1), 2, Fixed64.MaxValue, 1), body.LinearVelocity);
    }

    [Theory]
    [InlineData(0, 1, 1)]
    [InlineData(1, 0, 1)]
    [InlineData(1, 1, 0)]
    public void IndependentZeroSwitches_ShouldUseTheOriginalDriveAndGravityAdvance(int coefficient, int density, int depth)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.TwoD, 4);
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        scene.Context.Environment.AirDensity = (Fixed64)density;
        body.QuadraticDragCoefficient = (Fixed64)coefficient;
        body.QuadraticDragReferenceDepth = (Fixed64)depth;
        body.LinearDragCoefficient = Fixed64.One;
        body.Gravity = Vector2d.Right * Fixed64.FromRaw(2);
        body.AddForce(body.Gravity);
        body.AddLinearImpulse(Vector2d.Right);

        Step(scene.Context);

        Assert.Equal(Vector2d.Right * (Fixed64.One + Fixed64.FromRaw(1)), body.LinearVelocity);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SupportedDrive_ShouldPreserveBalanceAtFullAndSubquantumTuning(bool subquantum)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.TwoD, 4);
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        body.QuadraticDragCoefficient = subquantum ? Fixed64.FromRaw(1) : Fixed64.One;
        body.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);
        if (subquantum)
        {
            body.AddLinearImpulse(Vector2d.Forward);
            body.AddForce(-Vector2d.Forward);
        }
        else
        {
            body.Gravity = -Vector2d.Forward;
            body.AddForce(Vector2d.Forward);
        }

        Step(scene.Context);

        Assert.Equal(subquantum ? Vector2d.Forward : Vector2d.Zero, body.LinearVelocity);
    }

    [Fact]
    public void PassiveSettings_ShouldValidateAndHashConfigurationWithoutWaking()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.TwoD, 4);
        SolidBody2D body = CreateCargo(scene.Context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, 1);
        body.SleepEnabled = true;
        body.Sleep();
        var original = scene.Context.ComputeReplayHash();
        Assert.Throws<ArgumentOutOfRangeException>(() => body.LinearDragMode = (LinearDragMode)255);
        Assert.Throws<ArgumentOutOfRangeException>(() => body.QuadraticDragCoefficient = -Fixed64.Epsilon);
        Assert.Throws<ArgumentOutOfRangeException>(() => body.QuadraticDragReferenceDepth = -Fixed64.Epsilon);
        Assert.Equal(original, scene.Context.ComputeReplayHash());
        body.LinearDragMode = LinearDragMode.Empirical;
        var empirical = scene.Context.ComputeReplayHash();
        Assert.NotEqual(original, empirical);
        body.QuadraticDragReferenceDepth = Fixed64.One;
        var depth = scene.Context.ComputeReplayHash();
        Assert.NotEqual(empirical, depth);
        body.QuadraticDragCoefficient = Fixed64.Two;
        Assert.NotEqual(depth, scene.Context.ComputeReplayHash());
        Assert.True(body.IsSleeping);
    }

    private static PhysicsScenarioBuilder CreateScene(PhysicsRuntimeMode mode, int rate)
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = mode;
        scene.Context.SetFrameRate(rate);
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        return scene;
    }

    private static SolidBody2D CreateCargo(GravitasWorldContext context, LSCollider2D collider, Vector2d position, int mass)
    {
        collider.Material = PhysicsMaterial.Frictionless;
        var body = new SolidBody2D(new TestMatterAgent(context), collider)
        {
            Mass = (Fixed64)mass,
            LinearDragMode = LinearDragMode.Quadratic,
            QuadraticDragCoefficient = Fixed64.One,
            QuadraticDragReferenceDepth = Fixed64.Half,
            SleepEnabled = false
        };
        body.Initialize(position);
        body.UseManualGrounding();
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }

    private static Fixed64 Expected(long component, long speed, Fixed64 density, Fixed64 coefficient,
        int width, Fixed64 depth, int rate)
    {
        BigInteger massTerm = (2 * (BigInteger)rate) << 96;
        BigInteger denominator = massTerm + (BigInteger)density.m_rawValue * coefficient.m_rawValue * width * depth.m_rawValue * speed;
        var raw = BigInteger.DivRem((BigInteger.Abs(component) << 32) * massTerm, denominator, out var remainder);
        if (2 * remainder > denominator || (2 * remainder == denominator && !raw.IsEven))
            raw++;
        return Fixed64.FromRaw((long)raw * Math.Sign(component));
    }
}
