using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed class BodyDissipationParityTests
{
    [Fact]
    public void PlanarDragAreas_ShouldMeasureTheCommittedShapes()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var circle = new LSCircleCollider2D(Fixed64.One);
        var box = new LSAABBoxCollider2D(Vector2d.One);
        var stadium = new LSCapsuleCollider2D(Fixed64.Half, (Fixed64)3);
        var polygon = new LSPolygonCollider2D(
            new Vector2d(-Fixed64.Half, -Fixed64.Half), new Vector2d(Fixed64.Half, -Fixed64.Half),
            new Vector2d(Fixed64.Half, Fixed64.Half), new Vector2d(-Fixed64.Half, Fixed64.Half));
        var compound = new LSCompoundCollider2D(
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero),
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero),
            CompoundColliderPart2D.AABBox(new Vector2d(1, 2), Vector2d.Forward * (Fixed64)8));
        compound.GetAngularDragArea().TryGetMeasure(out Fixed64 authoredArea).Should().BeTrue();
        authoredArea.Should().Be(Fixed64.Two + Fixed64.Pi / 2);

        var nearLimit = new Vector2d(Fixed64.MaxValue, Fixed64.MaxValue);
        InitializeShape(scene.Context, circle, nearLimit, Fixed64.Zero, Vector3d.One);
        InitializeShape(scene.Context, box, Vector2d.Zero, Fixed64.Zero, Vector3d.One);
        InitializeShape(scene.Context, stadium, nearLimit, Fixed64.Pi / 2, new Vector3d(2, 1, 2));
        InitializeShape(scene.Context, polygon, nearLimit, Fixed64.Pi / 2, new Vector3d(2, 1, 3));
        InitializeShape(scene.Context, compound, Vector2d.Zero, Fixed64.Zero, Vector3d.One);

        ExpectAreas(circle, (Fixed64)2, (Fixed64)2, Fixed64.Pi);
        ExpectAreas(box, Fixed64.One, Fixed64.One, Fixed64.One);
        ExpectAreas(stadium, (Fixed64)2, (Fixed64)6, (Fixed64)8 + Fixed64.Pi);
        ExpectAreas(polygon, (Fixed64)2, (Fixed64)3, (Fixed64)6);
        ExpectAreas(compound, (Fixed64)4, (Fixed64)3, Fixed64.Two + Fixed64.Pi / 2);
    }

    [Fact]
    public void StadiumDragWidth_ShouldRetainSmallProjectionOfLongSpine()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var collider = new LSCapsuleCollider2D(Fixed64.Half, (Fixed64)4097);
        Fixed64 yaw = Fixed64.Pi / 4;
        InitializeShape(scene.Context, collider, Vector2d.Zero, yaw, Vector3d.One);
        Fixed64 sine = FixedMath.Sin(yaw);
        Vector2d direction = new(-sine, FixedMath.Cos(yaw) + Fixed64.FromRaw(1));
        Fixed64 width = Fixed64.One + sine * Fixed64.FromRaw(4096);
        collider.GetLinearDragArea(direction).TryGetMeasure(out Fixed64 positive).Should().BeTrue();
        collider.GetLinearDragArea(-direction).TryGetMeasure(out Fixed64 negative).Should().BeTrue();
        positive.Should().Be(width);
        negative.Should().Be(width);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, 4, 1, 1)]
    [InlineData(PhysicsRuntimeMode.Both, 64, 8, -1)]
    [InlineData(PhysicsRuntimeMode.Mixed, 4, 1, -1)]
    [InlineData(PhysicsRuntimeMode.Mixed, 64, 8, 1)]
    public void EnabledDrag_ShouldDecayDrivenVelocityAndSpin(PhysicsRuntimeMode mode, int rate, int sizeDivisor, int sign)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, mode, rate, sizeDivisor);
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.LinearDragCoefficient = Fixed64.One;
        body.AngularDragCoefficient = Fixed64.One;
        body.AddForce(Vector2d.Right * (Fixed64)(rate * sign));
        body.AddTorque(body.MomentOfInertia * (Fixed64)(rate * sign));

        Fixed64 linear = (Fixed64)sign * (Fixed64.One - Fixed64.FromFraction(1, rate * sizeDivisor));
        Fixed64 spin = (Fixed64)sign * (Fixed64.One - Fixed64.Pi / (4 * sizeDivisor * sizeDivisor * rate));
        StepAndExpect(scene.Context, body, Vector2d.Right * linear, spin);

        body.LinearDragCoefficient = Fixed64.MaxValue;
        body.AngularDragCoefficient = Fixed64.MaxValue;
        body.AngularDampingScale = Fixed64.One;
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.Zero);
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.Zero);
    }

    [Fact]
    public void EnabledLinearDrag_ShouldUseDrivenDirectionAndRespectCancellation()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        scene.Context.SetFrameRate(4);
        scene.Context.Environment.AirDensity = Fixed64.One;
        var body = new SolidBody2D(new TestMatterAgent(scene.Context), new LSAABBoxCollider2D(new Vector2d(2, 1)))
        {
            Mass = Fixed64.One,
            LinearDragCoefficient = Fixed64.Half,
            SleepEnabled = false
        };
        body.Initialize(Vector2d.Zero);
        body.AddLinearImpulse(Vector2d.Right);
        body.AddForce((Vector2d.Forward - Vector2d.Right) * (Fixed64)4);

        // Travel along Y sees the box's two-unit width, including after reversal.
        Vector2d retained = Vector2d.Forward * Fixed64.FromFraction(3, 4);
        StepAndExpect(scene.Context, body, retained, Fixed64.Zero);
        body.AddForce(-retained * (Fixed64)4);
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.Zero);
        body.AddForce(-Vector2d.Forward * (Fixed64)4);
        StepAndExpect(scene.Context, body, -retained, Fixed64.Zero);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void DisabledLinearDrag_ShouldKeepTheCombinedDriveAndGravityRounding(bool grounded, bool zeroDensity)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.Mixed, 4, 1);
        body.AngularDampingScale = Fixed64.One;
        if (zeroDensity)
        {
            scene.Context.Environment.AirDensity = Fixed64.Zero;
            body.LinearDragCoefficient = Fixed64.One;
        }
        if (grounded)
            body.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);

        // Each of these terms independently rounds to zero at 4 Hz. Their true sum gives one raw unit.
        body.Gravity = Vector2d.Right * Fixed64.FromRaw(2);
        body.AddForce(body.Gravity);
        body.AddLinearImpulse(Vector2d.Right);
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        body.LinearVelocity.X.m_rawValue.Should().Be(Fixed64.One.m_rawValue + 1);
        body.IsGrounded.Should().Be(grounded);
    }

    [Theory]
    [InlineData(1, 0.75)]
    [InlineData(-1, -0.117936)]
    public void EnabledPlanarDrag_ShouldRespectObliqueGroundAndFrozenAxis(int sign, double expected)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 4, 1);
        body.FreezeAxes = BodyFreezeAxes2D.PositionX | BodyFreezeAxes2D.Rotation;
        body.SetManualGrounding(Vector2d.Zero, new Vector2d(Fixed64.FromFraction(3, 5), Fixed64.FromFraction(4, 5)));
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.LinearDragCoefficient = Fixed64.One;
        body.AddForce(new Vector2d(32, 4 * sign));
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        body.LinearVelocity.X.Should().Be(Fixed64.Zero);
        ((double)body.LinearVelocity.Y).Should().BeApproximately(expected, 0.000001);
    }

    [Fact]
    public void EnabledPlanarDrag_ShouldSuppressGravityIntoRetainedSupportWhileSeparating()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 4, 1);
        body.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);
        body.Gravity = -Vector2d.Forward;
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.LinearDragCoefficient = Fixed64.One;
        body.AddLinearImpulse(Vector2d.Forward);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        body.LinearVelocity.Should().Be(Vector2d.Forward * Fixed64.FromFraction(3, 4));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void SupportedDrive_ShouldRetainForceBalanceWhenDragIsEnabled(bool separating, bool subquantumDrag)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 4, 1);
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.LinearDragCoefficient = subquantumDrag ? Fixed64.FromRaw(1) : Fixed64.One;
        body.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);
        if (separating)
        {
            body.AddLinearImpulse(Vector2d.Forward);
            body.AddForce(-Vector2d.Forward);
        }
        else
        {
            body.Gravity = -Vector2d.Forward;
            body.AddForce(Vector2d.Forward);
        }

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        body.LinearVelocity.Should().Be(separating ? Vector2d.Forward : Vector2d.Zero);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(4)]
    public void PlanarDrag_ShouldProjectObliqueSupportOnceAtFinalVelocity(long gravityRaw)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 4, 1);
        body.FreezeAxes = BodyFreezeAxes2D.PositionY;
        body.SetManualGrounding(Vector2d.Zero, new Vector2d(Fixed64.FromFraction(3, 5), Fixed64.FromFraction(4, 5)));
        body.Gravity = Vector2d.Right * Fixed64.FromRaw(gravityRaw);
        body.LinearDragCoefficient = Fixed64.One;
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.AddLinearImpulse(-Vector2d.Right);

        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        // Compute drag from the supported -0.64 speed. Its +0.16 correction
        // precedes one final projection of -0.84, independent of the tiny gravity.
        ((double)body.LinearVelocity.X).Should().BeApproximately(-0.5376, 0.000001);
        body.LinearVelocity.Y.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarDrag_ShouldNarrowTheCompletedSupportedVelocity(bool retryAfterOverflow)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Environment.MaxSpeed = Fixed64.MaxValue;
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 1, 1);
        body.SetManualGrounding(Vector2d.Zero, new Vector2d(Fixed64.FromFraction(5, 13), Fixed64.FromFraction(12, 13)));
        body.Gravity = new Vector2d(-2_000_000_000, 1_600_000_000);
        body.AddForce(new Vector2d(500_000_000, -2_000_000_000));
        scene.Context.Environment.AirDensity = Fixed64.One;
        long token = scene.Context.LateSimulateToken;
        if (retryAfterOverflow)
        {
            body.LinearDragCoefficient = Fixed64.One;
            Action prepare = () => body.EnsureContinuousCollisionFramePrepared(token);
            prepare.Should().Throw<OverflowException>();
            body.LinearVelocity.Should().Be(Vector2d.Zero);
        }

        body.LinearDragCoefficient = Fixed64.Quarter;
        body.EnsureContinuousCollisionFramePrepared(token).Should().BeTrue();

        // Supported drive projects to D, and supported total acceleration to
        // -D. The completed -1.25D fits even though the standalone -2D does not.
        ((double)body.LinearVelocity.X).Should().BeApproximately(-1_420_118_343, 8);
        ((double)body.LinearVelocity.Y).Should().BeApproximately(591_715_976, 8);
    }

    [Fact]
    public void UndersizedCoefficient_ShouldUseOversizedCompoundAngularAreaBeforeBounding()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        scene.Context.SetFrameRate(4);
        scene.Context.Environment.AirDensity = Fixed64.One;
        var parts = new CompoundColliderPart2D[64];
        Array.Fill(parts, CompoundColliderPart2D.Circle((Fixed64)4096, Vector2d.Zero));
        var collider = new LSCompoundCollider2D(parts);
        var body = new SolidBody2D(new TestMatterAgent(scene.Context), collider)
        {
            Mass = Fixed64.One,
            AngularDragCoefficient = Fixed64.FromRaw(1),
            SleepEnabled = false
        };
        body.Initialize(Vector2d.Zero);
        collider.GetAngularDragArea().TryGetMeasure(out _).Should().BeFalse();

        body.AddAngularImpulse(body.MomentOfInertia);
        // 64 × pi × 4096² × 2^-32 × 1/4 = pi/16, although the area alone exceeds Fixed64.
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.One - Fixed64.Pi / 16);
        body.AngularDragCoefficient = Fixed64.MaxValue;
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.Zero);
    }

    [Fact]
    public void AngularDamping_ShouldUsePreparedInertiaAndRespectConfigurationBoundaries()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.Mixed, 64, 1);
        scene.Context.Environment.DampingFactor = Fixed64.One;
        scene.Context.Environment.AirDensity = Fixed64.One;
        body.LinearDragCoefficient = Fixed64.One;
        body.AngularDampingScale = Fixed64.One;
        body.AddLinearImpulse(Vector2d.Right);
        body.AddAngularImpulse(body.MomentOfInertia);
        scene.Context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        long token = scene.Context.LateSimulateToken;

        body.AngularVelocity.Should().Be(Fixed64.One - body.InverseMomentOfInertia * scene.Context.DeltaTime);
        var prepared = body.GetContinuousCollisionTrajectorySegment(0);
        var preparedVelocity = body.SampleContinuousCollisionLinearVelocity(Fixed64.Half);
        preparedVelocity.Should().Be(Vector2d.Right * (Fixed64.One - scene.Context.DeltaTime));
        body.LinearDragCoefficient = Fixed64.Zero;
        body.AngularDampingScale = Fixed64.MaxValue;
        scene.Context.Environment.DampingFactor = Fixed64.MaxValue;
        body.EnsureContinuousCollisionFramePrepared(token).Should().BeTrue();
        body.GetContinuousCollisionTrajectorySegment(0).Should().Be(prepared);
        body.AngularVelocity.Should().Be(prepared.AngularVelocity);
        body.SampleContinuousCollisionLinearVelocity(Fixed64.Half).Should().Be(preparedVelocity);
        body.ApplyContinuousCollisionHandoff(body.Position, Vector2d.Zero, scene.Context.DeltaTime * Fixed64.Half)
            .Should().BeTrue();
        scene.Context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 1).Should().Be(1);
        body.AngularVelocity.Should().Be(prepared.AngularVelocity);
        body.LinearVelocity.Should().Be(preparedVelocity);

        StepAndExpect(scene.Context, body, preparedVelocity, Fixed64.Zero);
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 0)]
    public void ZeroDensity_ShouldDisableYawDragIndependentlyOfTorqueDamping(int damping, int retainedSpin)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 4, 1);
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = (Fixed64)damping;
        body.AngularDragCoefficient = Fixed64.One;
        body.AngularDampingScale = Fixed64.One;
        body.AddAngularImpulse(body.MomentOfInertia);

        // The unit-diameter disk has inverse inertia 8. Unit damping at 4 Hz
        // reaches rest even though the requested decay fraction fits in Fixed64.
        StepAndExpect(scene.Context, body, Vector2d.Zero, (Fixed64)retainedSpin);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void MixedSlabThickness_ShouldLeavePlanarDecayUnchangedDuringContact(int thickness)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Environment.MaxSpeed = (Fixed64)8;
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.Mixed, 4, 1);
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Settings.Mixed2DHalfThickness = (Fixed64)thickness;
        body.LinearDragCoefficient = Fixed64.One;
        body.AngularDragCoefficient = Fixed64.One;
        body.AddLinearImpulse(Vector2d.Right * (Fixed64)8);
        body.AddAngularImpulse(body.MomentOfInertia);
        int entered = 0;
        body.Collider.OnMixedContactEnter += _ => entered++;
        scene.CreateSphere(new Vector3d(2, 0, 0), immovable: true);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        entered.Should().Be(1);
        body.GetContinuousCollisionTrajectorySegment(0).Displacement.X.Should().Be(Fixed64.FromFraction(3, 2));
        body.GetContinuousCollisionTrajectorySegment(0).AngularVelocity.Should().Be(Fixed64.One - Fixed64.Pi / 16);
        body.LinearVelocity.X.Should().BeLessThan((Fixed64)6);
    }

    [Fact]
    public void UnitBoxes_ShouldShareTheSelectedPlanarAndSpatialDecay()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.SetFrameRate(64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.One;
        context.Environment.DampingFactor = Fixed64.Half;
        var planar = new SolidBody2D(new TestMatterAgent(context), new LSAABBoxCollider2D(Vector2d.One))
        {
            Mass = Fixed64.One,
            LinearDragCoefficient = Fixed64.Half,
            AngularDragCoefficient = Fixed64.Half,
            AngularDampingScale = Fixed64.One
        };
        planar.Initialize(Vector2d.Zero);
        SolidBody spatial = scene.CreateCuboid(Vector3d.Zero).Body;
        spatial.LinearDragCoefficient = Fixed64.Half;
        spatial.AngularDragCoefficient = Fixed64.Half;
        planar.AddLinearImpulse(Vector2d.Right);
        spatial.AddLinearImpulse(Vector3d.Right);
        planar.AddAngularImpulse(planar.MomentOfInertia);
        spatial.ApplyCollisionAngularVelocityDelta(-Vector3d.Up);

        context.Simulate();
        context.LateSimulate();

        planar.LinearVelocity.X.Should().Be(spatial.LinearVelocity.X);
        (planar.AngularVelocity + spatial.AngularVelocity.Y).Abs().m_rawValue.Should().BeLessThanOrEqualTo(1L);
    }

    [Fact]
    public void DissipationSettings_ShouldRejectNegativesAndPreserveSleep()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, PhysicsRuntimeMode.TwoD, 64, 1);
        body.LinearDragCoefficient.Should().Be(Fixed64.Zero);
        body.AngularDragCoefficient.Should().Be(Fixed64.Zero);
        body.AngularDampingScale.Should().Be(Fixed64.Zero);
        body.SleepEnabled = true;
        body.Sleep();
        Action linear = () => body.LinearDragCoefficient = -Fixed64.One;
        Action angular = () => body.AngularDragCoefficient = -Fixed64.One;
        Action damping = () => body.AngularDampingScale = -Fixed64.One;
        var original = scene.Context.ComputeReplayHash();
        linear.Should().Throw<ArgumentOutOfRangeException>();
        angular.Should().Throw<ArgumentOutOfRangeException>();
        damping.Should().Throw<ArgumentOutOfRangeException>();
        scene.Context.ComputeReplayHash().Should().Be(original);

        body.LinearDragCoefficient = Fixed64.One;
        var linearHash = scene.Context.ComputeReplayHash();
        linearHash.Should().NotBe(original);
        body.AngularDragCoefficient = Fixed64.One;
        var angularHash = scene.Context.ComputeReplayHash();
        angularHash.Should().NotBe(linearHash);
        body.AngularDampingScale = Fixed64.One;
        var dampingHash = scene.Context.ComputeReplayHash();
        dampingHash.Should().NotBe(angularHash);
        body.AngularDampingScale = Fixed64.One;
        scene.Context.ComputeReplayHash().Should().Be(dampingHash);
        body.IsSleeping.Should().BeTrue();
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, 4, 1)]
    [InlineData(PhysicsRuntimeMode.TwoD, 64, 8)]
    [InlineData(PhysicsRuntimeMode.Mixed, 4, 1)]
    [InlineData(PhysicsRuntimeMode.Mixed, 64, 8)]
    public void LargeAmbientDissipation_ShouldPreservePlanarFreeFlightAndDrivenMotion(
        PhysicsRuntimeMode mode, int rate, int sizeDivisor)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, mode, rate, sizeDivisor);
        Fixed64 inertia = body.MomentOfInertia;
        Vector2d velocity = new(Fixed64.One, Fixed64.Half);
        body.AddLinearImpulse(velocity);
        body.AddAngularImpulse(inertia);
        StepAndExpect(scene.Context, body, velocity, Fixed64.One);

        // Driving input can cancel existing motion exactly, without a passive
        // 3D term introducing a new direction in the planar integration owner.
        body.AddForce(-velocity * (Fixed64)rate);
        body.AddTorque(-inertia * (Fixed64)rate);
        StepAndExpect(scene.Context, body, Vector2d.Zero, Fixed64.Zero);

        body.AddForce(new Vector2d(4, 2));
        body.AddTorque(inertia * (Fixed64)4);
        Vector2d drivenVelocity = new Vector2d(4, 2) * scene.Context.DeltaTime;
        Fixed64 drivenSpin = (Fixed64)4 * scene.Context.DeltaTime;
        StepAndExpect(scene.Context, body, drivenVelocity, drivenSpin);

        body.AddForce(new Vector2d(-8, -4));
        body.AddTorque(-inertia * (Fixed64)8);
        StepAndExpect(scene.Context, body, -drivenVelocity, -drivenSpin);
        StepAndExpect(scene.Context, body, -drivenVelocity, -drivenSpin);

        (body.Collider.CollisionPairCount + body.Collider.CollisionPairHolderCount).Should().Be(0);
        scene.Context.MixedCollisions.ActivePairCount.Should().Be(0);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void LargeAmbientDissipation_ShouldPreserveFrozenAxesAndAllowedDrivenMotion(PhysicsRuntimeMode mode)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreateBody(scene.Context, mode, rate: 64, sizeDivisor: 8);
        body.FreezeAxes = BodyFreezeAxes2D.PositionX | BodyFreezeAxes2D.Rotation;
        body.AddLinearImpulse(Vector2d.One);
        body.AddAngularImpulse(Fixed64.One);
        body.AddForce(new Vector2d(1024, 4));
        body.AddTorque(Fixed64.One);

        Vector2d expected = Vector2d.Forward * (Fixed64.One + (Fixed64)4 * scene.Context.DeltaTime);
        StepAndExpect(scene.Context, body, expected, Fixed64.Zero);
    }

    private static SolidBody2D CreateBody(GravitasWorldContext context, PhysicsRuntimeMode mode, int rate, int sizeDivisor)
    {
        context.SetFrameRate(rate);
        context.Settings.RuntimeMode = mode;
        context.Environment.AirDensity = (Fixed64)1024;
        context.Environment.DampingFactor = (Fixed64)1024;
        context.Environment.MinSpeed = Fixed64.Zero;
        var collider = new LSCircleCollider2D(Fixed64.FromFraction(1, 2 * sizeDivisor))
        {
            Material = PhysicsMaterial.Frictionless
        };
        var body = new SolidBody2D(new TestMatterAgent(context), collider)
        {
            Mass = Fixed64.One,
            Gravity = Vector2d.Zero,
            SleepEnabled = false
        };
        body.Initialize(Vector2d.Zero);
        return body;
    }

    private static void InitializeShape(GravitasWorldContext context, LSCollider2D collider,
        Vector2d position, Fixed64 rotation, Vector3d scale)
    {
        var transform = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, scale);
        var body = new SolidBody2D(new TestMatterAgent(context, transform), collider) { Mass = Fixed64.One };
        body.Initialize(position, rotation);
    }

    private static void ExpectAreas(LSCollider2D collider, Fixed64 alongX, Fixed64 alongY, Fixed64 angular)
    {
        collider.GetLinearDragArea(Vector2d.Right).TryGetMeasure(out Fixed64 positive).Should().BeTrue();
        collider.GetLinearDragArea(-Vector2d.Right).TryGetMeasure(out Fixed64 negative).Should().BeTrue();
        collider.GetLinearDragArea(Vector2d.Forward).TryGetMeasure(out Fixed64 across).Should().BeTrue();
        collider.GetAngularDragArea().TryGetMeasure(out Fixed64 area).Should().BeTrue();
        positive.Should().Be(alongX);
        negative.Should().Be(alongX);
        across.Should().Be(alongY);
        area.Should().Be(angular);
    }

    private static void StepAndExpect(GravitasWorldContext context, SolidBody2D body, Vector2d velocity, Fixed64 spin)
    {
        Vector2d before = body.Position;
        context.Simulate();
        context.LateSimulate();
        body.LinearVelocity.Should().Be(velocity);
        body.AngularVelocity.Should().Be(spin);
        body.Position.Should().Be(before + velocity * context.DeltaTime);
        body.IsGrounded.Should().BeFalse();
    }
}
