using System;
using System.Numerics;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyDissipationTests
{
    [Fact]
    public void DefaultDissipation_ShouldPreserveTheV3Trajectory()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(32);
        SolidBody body = scene.CreateSphere(Vector3d.Up * (Fixed64)4).Body;
        body.AddLinearImpulse(Vector3d.Right * Fixed64.Half);
        body.AddAngularImpulse((Vector3d.Right + Vector3d.Up) * Fixed64.FromFraction(1, 16));
        body.AddForce(Vector3d.Forward * Fixed64.Quarter);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // Exact first-frame observations from v3.0.0 with the default environment and body tuning.
        body.LinearVelocity.X.m_rawValue.Should().Be(2_099_058_927L);
        body.Position3d.Y.m_rawValue.Should().Be(17_138_765_004L);
        body.AngularVelocity.X.m_rawValue.Should().Be(1_844_876_022L);
        body.Rotation.X.m_rawValue.Should().Be(28_824_890L);
    }

    [Fact]
    public void NegativeLinearDrag_ShouldRejectWithoutChangingTheCoefficient()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        Action assign = () => body.LinearDragCoefficient = -Fixed64.Epsilon;

        assign.Should().Throw<ArgumentOutOfRangeException>();
        body.LinearDragCoefficient.Should().Be((Fixed64)0.75f);
    }

    [Fact]
    public void PassiveConfiguration_ShouldRejectNegativeValuesAndLeaveSleepingBodiesAsleep()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        body.AngularDragCoefficient.Should().Be((Fixed64)0.75f);
        body.AngularDampingScale.Should().Be(Fixed64.One);
        body.Sleep();

        Action angularDrag = () => body.AngularDragCoefficient = -Fixed64.Epsilon;
        Action dampingScale = () => body.AngularDampingScale = -Fixed64.Epsilon;
        angularDrag.Should().Throw<ArgumentOutOfRangeException>();
        dampingScale.Should().Throw<ArgumentOutOfRangeException>();
        body.AngularDragCoefficient.Should().Be((Fixed64)0.75f);
        body.AngularDampingScale.Should().Be(Fixed64.One);

        var originalHash = scene.Context.ComputeReplayHash();
        body.LinearDragCoefficient = Fixed64.Zero;
        var linearDragHash = scene.Context.ComputeReplayHash();
        linearDragHash.Should().NotBe(originalHash);
        body.AngularDragCoefficient = Fixed64.Zero;
        var angularDragHash = scene.Context.ComputeReplayHash();
        angularDragHash.Should().NotBe(linearDragHash);
        body.AngularDampingScale = Fixed64.Zero;
        var dampingHash = scene.Context.ComputeReplayHash();
        dampingHash.Should().NotBe(angularDragHash);

        body.LinearDragCoefficient = Fixed64.Zero;
        body.AngularDragCoefficient = Fixed64.Zero;
        body.AngularDampingScale = Fixed64.Zero;
        scene.Context.ComputeReplayHash().Should().Be(dampingHash);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        body.IsSleeping.Should().BeTrue();
        body.LinearVelocity.Should().Be(Vector3d.Zero);
        body.AngularVelocity.Should().Be(Vector3d.Zero);
    }

    [Theory]
    [InlineData(8, 0)]
    [InlineData(3, 1)]
    public void LargeDragProduct_ShouldUseTheCompletedDecayFraction(int density, int retainedQuarters)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.AirDensity = (Fixed64)density;
        Fixed64 side = Fixed64.FromFraction(1, 8192);
        SolidBody body = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(Fixed64.One, side, side) },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = (Fixed64)(1 << 30);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // Area is 2^-26 and dt is 1/64, so the exact decay fraction is density / 4.
        body.LinearVelocity.Should().Be(Vector3d.Right * Fixed64.FromFraction(retainedQuarters, 4));
    }

    [Theory]
    [InlineData(false, 4_288_378_899L)]
    [InlineData(true, 3_451_652_440L)]
    public void EmpiricalDrag_ShouldRecoverDecayFromSmallFactorsOrOversizedCompoundArea(bool compound, long expectedSpeed)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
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
        }

        scene.Context.Environment.AirDensity = compound ? Fixed64.One : Fixed64.FromFraction(1, 1 << 17);
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = compound ? Fixed64.FromRaw(1) : Fixed64.FromFraction(1, 1 << 16);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // The completed decay is pi/2048 for the sphere and pi/16 for the compound.
        body.LinearVelocity.X.m_rawValue.Should().Be(expectedSpeed);
        if (compound)
            collider.GetFrontalArea(Vector3d.Right).Should().Be(Fixed64.MaxValue);
    }

    [Fact]
    public void EmpiricalDrag_ShouldRecoverDecayLostInTheStepProduct()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 2);
        scene.Context.Environment.AirDensity = Fixed64.FromFraction(11, 8);
        var collider = new LSCuboidCollider { Size = new Vector3d(Fixed64.One, Fixed64.FromFraction(5, 4), Fixed64.One) };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = Fixed64.FromRaw(1);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // Staged decay is a half-raw tie to zero. The full product gives 55/64 of a raw unit.
        body.LinearVelocity.X.Should().Be(Fixed64.One - Fixed64.FromRaw(1));
    }

    [Fact]
    public void EmpiricalDrag_ShouldRecoverOversizedMeshArea()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
        scene.Context.Environment.AirDensity = Fixed64.One;
        const int sheetCount = 192;
        var vertices = new Vector3d[sheetCount * 4];
        var triangles = new int[sheetCount * 6];
        for (int i = 0; i < sheetCount; i++)
        {
            int vertex = i * 4;
            int triangle = i * 6;
            int x = i - sheetCount / 2;
            vertices[vertex] = new Vector3d(x, -2048, -2048);
            vertices[vertex + 1] = new Vector3d(x, 2048, -2048);
            vertices[vertex + 2] = new Vector3d(x, 2048, 2048);
            vertices[vertex + 3] = new Vector3d(x, -2048, 2048);
            triangles[triangle] = vertex;
            triangles[triangle + 1] = vertex + 1;
            triangles[triangle + 2] = vertex + 2;
            triangles[triangle + 3] = vertex;
            triangles[triangle + 4] = vertex + 2;
            triangles[triangle + 5] = vertex + 3;
        }

        var collider = new LSMeshCollider(vertices, triangles, MeshColliderMode.Concave, MeshInertiaPolicy.SurfaceApproximation);
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = Fixed64.FromRaw(1);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // Each +X-facing sheet contributes 2^24 square units. The full decay is 3/16.
        collider.GetFrontalArea(Vector3d.Right).Should().Be(Fixed64.MaxValue);
        body.LinearVelocity.X.Should().Be(Fixed64.FromFraction(13, 16));
    }

    [Fact]
    public void EmpiricalDrag_ShouldPreserveRoundingAtRepresentableMaxCompoundArea()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
        scene.Context.Environment.AirDensity = Fixed64.FromFraction(3, 2);
        var parts = new CompoundColliderPart[130];
        Array.Fill(parts, CompoundColliderPart.Cuboid(new Vector3d(1, 4096, 4096), Vector3d.Zero), 0, 127);
        parts[127] = CompoundColliderPart.Cuboid(new Vector3d(1, 4096, 4095), Vector3d.Zero);
        parts[128] = CompoundColliderPart.Cuboid(new Vector3d(1, 4095, 1), Vector3d.Zero);
        parts[129] = CompoundColliderPart.Cuboid(
            new Vector3d(Fixed64.One, Fixed64.Quarter, (Fixed64)4 - Fixed64.FromRaw(4)), Vector3d.Zero);
        var collider = new LSCompoundCollider(parts);
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = Fixed64.FromRaw(1);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // The exact sum is one raw unit below 128 * 4096^2. The density product rounds to two raw units.
        collider.GetFrontalArea(Vector3d.Right).Should().Be(Fixed64.MaxValue);
        body.LinearVelocity.X.Should().Be(Fixed64.FromFraction(3, 4));
    }

    [Theory]
    [InlineData(0L, 4_294_967_296L)]
    [InlineData(long.MaxValue, 3_221_225_472L)]
    public void EmpiricalDrag_ShouldHonorCustomScalarArea(long area, long expectedSpeed)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
        scene.Context.Environment.AirDensity = Fixed64.FromFraction(3, 2);
        var collider = new UnsupportedTestCollider3D { FrontalArea = Fixed64.FromRaw(area) };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity,
            preventAngularForces: true).Body;
        body.LinearDragCoefficient = Fixed64.FromRaw(1);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        body.LinearVelocity.X.m_rawValue.Should().Be(expectedSpeed);
    }

    [Fact]
    public void RepresentableMaxDragProduct_ShouldPreserveSequentialRounding()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 44);
        scene.Context.Environment.AirDensity = Fixed64.MaxValue;
        var collider = new LSCuboidCollider
        {
            Size = new Vector3d(Fixed64.One, Fixed64.FromFraction(67, 65536), Fixed64.FromFraction(1, 65536))
        };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = Fixed64.One;
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        // The coefficient-density product exactly equals MaxValue. Rounding the area rate
        // before multiplying by the step consumes one more raw unit than fusing the products.
        body.LinearVelocity.X.m_rawValue.Should().Be(Fixed64.One.m_rawValue - 3_270_031_916L);
    }

    [Theory]
    [InlineData(8, 1, 4)]
    [InlineData(8, 32, 128)]
    [InlineData(32, 32, 0)]
    [InlineData(1, 4, 30)]
    public void LargeDampingProduct_ShouldResolveAgainstInertia(int scale, int speed, int retainedEighths)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.DampingFactor = (Fixed64)(1 << 30);
        SolidBody body = CreateHighInertiaCube(scene);
        body.FreezeAxes = BodyFreezeAxes3D.RotationY;
        body.AngularDampingScale = (Fixed64)scale;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Right * (Fixed64)speed);

        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        // The cube's principal inertia is 2^28. Compare the completed impulse to that
        // inertia at 64 Hz, including requests wider than Fixed64.
        body.AngularVelocity.Should().Be(Vector3d.Right * Fixed64.FromFraction(retainedEighths, 8));
    }

    [Fact]
    public void RepresentableMaxDampingProduct_ShouldPreserveSequentialRounding()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 56);
        scene.Context.Environment.DampingFactor = Fixed64.MaxValue;
        SolidBody body = CreateHighInertiaCube(scene);
        body.FreezeAxes = BodyFreezeAxes3D.RotationY;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Right * Fixed64.FromRaw(89_478_483L));

        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        // With inertia 2^28, the sequential impulse at 56 Hz leaves this raw speed.
        // Fusing the representable products leaves one additional raw unit.
        body.AngularVelocity.X.m_rawValue.Should().Be(76_695_842L);
    }

    [Fact]
    public void Drag_ShouldMatchAcrossMassesWhileForcesAndDampingRetainInertia()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Environment.DampingFactor = Fixed64.Quarter;
        SolidBody light = scene.CreateCuboid(Vector3d.Left * (Fixed64)4, mass: Fixed64.One).Body;
        SolidBody heavy = scene.CreateCuboid(Vector3d.Right * (Fixed64)4, mass: (Fixed64)4).Body;
        foreach (SolidBody body in new[] { light, heavy })
        {
            body.AngularDampingScale = Fixed64.Zero;
            body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
            body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        }

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Vector3d afterDrag = light.LinearVelocity;
        afterDrag.X.Should().BeLessThan(Fixed64.One);
        light.AngularVelocity.Y.Should().BeLessThan(Fixed64.One);
        heavy.LinearVelocity.Should().Be(afterDrag);
        heavy.AngularVelocity.Should().Be(light.AngularVelocity);

        scene.Context.Environment.AirDensity = Fixed64.Zero;
        foreach (SolidBody body in new[] { light, heavy })
        {
            body.AngularDampingScale = Fixed64.One;
            body.AddForce(Vector3d.Right * (Fixed64)4);
        }
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        (light.LinearVelocity - afterDrag).Should().Be(Vector3d.Right * Fixed64.FromFraction(1, 16));
        (heavy.LinearVelocity - afterDrag).Should().Be(Vector3d.Right * Fixed64.FromFraction(1, 64));
        light.AngularVelocity.Y.Should().BeLessThan(heavy.AngularVelocity.Y);

        Vector3d lightBeforeImpulse = light.LinearVelocity;
        Vector3d heavyBeforeImpulse = heavy.LinearVelocity;
        light.AddLinearImpulse(Vector3d.Right);
        heavy.AddLinearImpulse(Vector3d.Right);
        (light.LinearVelocity - lightBeforeImpulse).Should().Be(Vector3d.Right);
        (heavy.LinearVelocity - heavyBeforeImpulse).Should().Be(Vector3d.Right * Fixed64.Quarter);
    }

    [Theory]
    [InlineData("linear", PhysicsRuntimeMode.ThreeD)]
    [InlineData("angular", PhysicsRuntimeMode.ThreeD)]
    [InlineData("damping", PhysicsRuntimeMode.ThreeD)]
    [InlineData("linear", PhysicsRuntimeMode.Mixed)]
    [InlineData("angular", PhysicsRuntimeMode.Mixed)]
    [InlineData("damping", PhysicsRuntimeMode.Mixed)]
    public void StrongDissipation_ShouldStopWithoutReversalOrEnergyGain(string term, PhysicsRuntimeMode mode)
    {
        using var scene = CreateScene(mode, term == "damping" ? 64 : 4);
        Fixed64 size = term == "damping" ? Fixed64.FromFraction(1, 8) : Fixed64.One;
        SolidBody body = scene.CreateBody(new LSCuboidCollider { Size = Vector3d.One * size },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        ConfigureTerm(scene.Context, body, term, strong: true);

        foreach (Fixed64 sign in new[] { Fixed64.One, -Fixed64.One })
        {
            body.ResetPosition(Vector3d.Zero, FixedQuaternion.Identity);
            Vector3d velocity = Vector3d.Up * (Fixed64.FromFraction(3, 8) * sign);
            if (term == "linear") body.ApplyCollisionLinearVelocityDelta(velocity);
            else body.ApplyCollisionAngularVelocityDelta(velocity);
            scene.Context.Simulate();
            scene.Context.LateSimulate();

            body.LinearVelocity.Should().Be(Vector3d.Zero);
            body.AngularVelocity.Should().Be(Vector3d.Zero);
        }
    }

    [Theory]
    [InlineData("linear", -1)]
    [InlineData("linear", 0)]
    [InlineData("linear", 1)]
    [InlineData("angular", -1)]
    [InlineData("angular", 0)]
    [InlineData("angular", 1)]
    [InlineData("damping", -1)]
    [InlineData("damping", 0)]
    [InlineData("damping", 1)]
    public void Dissipation_ShouldOpposeTheDrivenMotionIncludingStartStopAndReversal(string term, int drivenSign)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        ConfigureTerm(scene.Context, body, term, strong: false);
        Vector3d initial = drivenSign == 1 ? Vector3d.Zero : Vector3d.Right;
        Vector3d driven = Vector3d.Right * (Fixed64)drivenSign;
        if (term == "linear")
        {
            body.ApplyCollisionLinearVelocityDelta(initial);
            body.AddForce((driven - initial) * (Fixed64)4);
        }
        else
        {
            body.ApplyCollisionAngularVelocityDelta(initial);
            Fixed3x3 inertia = body.Collider.CalculateInertiaTensor(body.Mass, body.LocalCenterOfMassOffset);
            body.AddTorque(inertia * ((driven - initial) * (Fixed64)4));
        }
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Vector3d after = term == "linear" ? body.LinearVelocity : body.AngularVelocity;
        if (drivenSign == 0) after.Should().Be(Vector3d.Zero);
        else
        {
            (after.X * (Fixed64)drivenSign).Should().BeGreaterThan(Fixed64.Zero);
            after.Magnitude.Should().BeLessThan(Fixed64.One);
            after.Y.Should().Be(Fixed64.Zero);
            after.Z.Should().Be(Fixed64.Zero);
        }
    }

    [Theory]
    [InlineData(10, 1)]
    [InlineData(100, 100)]
    [InlineData(1000, 1000)]
    public void Damping_WithRotatedAnisotropicFrozenAxes_ShouldReducePhysicalEnergy(int length, int thicknessDenominator)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.DampingFactor = (Fixed64)64;
        Vector3d axis = new Vector3d(1, 2, 1).Normalized;
        FixedQuaternion rotation = FixedQuaternion.FromAxisAngle(
            Vector3d.Cross(Vector3d.Right, axis).Normalized, FixedMath.Acos(axis.X));
        var collider = new LSCuboidCollider
        {
            Size = new Vector3d((Fixed64)length, Fixed64.FromFraction(1, thicknessDenominator), Fixed64.FromFraction(1, thicknessDenominator))
        };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, rotation).Body;
        body.FreezeAxes = BodyFreezeAxes3D.RotationZ;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Right);
        Fixed3x3 inertia = rotation.Conjugate().ToMatrix3x3()
            * collider.CalculateInertiaTensor(body.Mass, body.LocalCenterOfMassOffset)
            * rotation.ToMatrix3x3();
        Fixed64 before = Vector3d.Dot(body.AngularVelocity, inertia * body.AngularVelocity);

        // Inspect the actual integration used to build CCD motion, before separate gyroscopic integration.
        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        Vector3d.Dot(body.AngularVelocity, inertia * body.AngularVelocity).Should().BeLessThan(before);
        body.AngularVelocity.Z.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.RotationZ, 64, false, 0, 0)]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.None, 64, false, 0, 0)]
    [InlineData(PhysicsRuntimeMode.Mixed, BodyFreezeAxes3D.RotationZ, 64, false, 0, 0)]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.RotationZ, 0, true, 0, 0)]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.RotationZ, 128, false, -1, 2)]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.RotationZ, 256, false, 0, 0)]
    [InlineData(PhysicsRuntimeMode.ThreeD, BodyFreezeAxes3D.RotationZ, 32, false, 0, 0)]
    public void TensorDissipation_ShouldNotIncreaseExactEnergyWhenTheImpulseRoundsAcrossAxes(
        PhysicsRuntimeMode mode, BodyFreezeAxes3D frozenAxes, int dampingRaw, bool useGroundFriction,
        int expectedDeltaX, int expectedDeltaY)
    {
        using var scene = CreateScene(mode, 64);
        FixedQuaternion rotation = FixedQuaternion.FromAxisAngle(Vector3d.Forward, Fixed64.Pi / (Fixed64)12);
        var collider = new LSCuboidCollider { Size = new Vector3d(1, 32, 1) };
        if (useGroundFriction)
        {
            scene.Context.Environment.Gravity = Fixed64.One;
            // Mass 3/2 rounds the friction rate to raw 64, yielding one raw impulse at 64 Hz.
            Fixed64 friction = Fixed64.FromRaw(43);
            collider.Material = new PhysicsMaterial(friction, friction, Fixed64.Zero);
        }
        else
            scene.Context.Environment.DampingFactor = Fixed64.FromRaw(dampingRaw);

        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, rotation, mass: Fixed64.FromFraction(3, 2)).Body;
        body.FreezeAxes = frozenAxes;
        if (useGroundFriction)
            body.SetManualGrounding(Vector3d.Zero, Vector3d.Up);
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Right);
        Fixed3x3 inertia = body.Rotation.Conjugate().ToMatrix3x3()
            * collider.CalculateInertiaTensor(body.Mass, body.LocalCenterOfMassOffset)
            * body.Rotation.ToMatrix3x3();
        BigInteger before = ExactRotationalEnergyTwice(body.AngularVelocity, inertia);

        // Inspect the velocity used by CCD before the separate gyroscopic update.
        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        Vector3d prepared = body.AngularVelocity;
        BigInteger energyChange = ExactRotationalEnergyTwice(prepared, inertia) - before;
        Assert.True(energyChange.Sign <= 0, $"The Q96 energy form increased by {energyChange}.");
        prepared.Should().Be(new Vector3d(Fixed64.One + Fixed64.FromRaw(expectedDeltaX), Fixed64.FromRaw(expectedDeltaY), Fixed64.Zero));
        body.GetContinuousCollisionTrajectorySegment(0).AngularVelocity.Should().Be(prepared);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
    }

    private static BigInteger ExactRotationalEnergyTwice(Vector3d velocity, Fixed3x3 inertia)
    {
        BigInteger x = velocity.X.m_rawValue, y = velocity.Y.m_rawValue, z = velocity.Z.m_rawValue;
        return x * (inertia.M11.m_rawValue * x + inertia.M12.m_rawValue * y + inertia.M13.m_rawValue * z)
            + y * (inertia.M21.m_rawValue * x + inertia.M22.m_rawValue * y + inertia.M23.m_rawValue * z)
            + z * (inertia.M31.m_rawValue * x + inertia.M32.m_rawValue * y + inertia.M33.m_rawValue * z);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AngularDrag_ShouldApplyRadialDecayRegardlessOfAnisotropicInertia(bool freezeVertical)
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.AirDensity = Fixed64.One;
        var collider = new LSCuboidCollider { Size = new Vector3d(1, 2, 3) };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero,
            FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)15, (Fixed64)30, (Fixed64)45)).Body;
        body.FreezeAxes = freezeVertical ? BodyFreezeAxes3D.RotationY : BodyFreezeAxes3D.None;
        body.ApplyCollisionAngularVelocityDelta(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Half));
        Vector3d before = body.AngularVelocity;
        Fixed64 fraction = (Fixed64)0.75m * collider.GetFrontalArea(before.Normalized) * scene.Context.DeltaTime;

        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken).Should().BeTrue();

        body.AngularVelocity.Should().Be(before * (Fixed64.One - fraction));
        body.AngularVelocity.Y.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void ZeroLinearDragCoefficient_ShouldPreserveDrivenMotionDespiteDenseAir()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 4);
        scene.Context.Environment.AirDensity = (Fixed64)1024;
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        body.LinearDragCoefficient = Fixed64.Zero;
        body.AddForce(Vector3d.Right * (Fixed64)4);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        body.LinearVelocity.Should().Be(Vector3d.Right);
        body.Position3d.X.Should().Be(Fixed64.FromFraction(1, 4));
    }

    [Fact]
    public void LinearDrag_AfterDriveChangesDirection_ShouldUseTheNewFrontalArea()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.ThreeD, 64);
        scene.Context.Environment.AirDensity = Fixed64.One;
        var collider = new LSCuboidCollider { Size = new Vector3d(1, 2, 3) };
        SolidBody body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.LinearDragCoefficient = Fixed64.One;
        body.AddLinearImpulse(Vector3d.Right);
        body.AddForce((Vector3d.Forward - Vector3d.Right) * (Fixed64)64);
        Vector3d expected = Vector3d.Forward
            * (Fixed64.One - collider.GetFrontalArea(Vector3d.Forward) * scene.Context.DeltaTime);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        body.LinearVelocity.Should().Be(expected);
        body.Position3d.Should().Be(expected * scene.Context.DeltaTime);
    }

    [Fact]
    public void PreparedMotion_ShouldApplyDissipationOnlyOnceAndPublishTheSameCcdTrajectory()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.Mixed, 64);
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Environment.DampingFactor = Fixed64.Half;
        SolidBody body = scene.CreateCuboid(Vector3d.Zero).Body;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();
        long token = scene.Context.LateSimulateToken;
        Vector3d angular = body.AngularVelocity;
        Vector3d linear = body.LinearVelocity;
        var segment = body.GetContinuousCollisionTrajectorySegment(0);
        segment.AngularVelocity.Should().Be(angular);
        segment.Displacement.Should().Be(linear * scene.Context.DeltaTime);
        body.LinearDragCoefficient = Fixed64.Zero;
        body.AngularDragCoefficient = Fixed64.Zero;
        body.AngularDampingScale = Fixed64.Zero;
        body.EnsureContinuousCollisionFramePrepared(token).Should().BeTrue();
        body.GetContinuousCollisionTrajectorySegment(0).Should().Be(segment);
        body.ApplyContinuousCollisionHandoff(body.Position3d, Vector3d.Zero,
            scene.Context.DeltaTime * Fixed64.Half).Should().BeTrue();
        scene.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 1).Should().Be(1);
        body.AngularVelocity.Should().Be(angular);
        body.LinearVelocity.Should().Be(linear);

        scene.Context.Simulate();
        scene.Context.LateSimulate();
        body.AngularVelocity.Should().Be(angular);
        body.LinearVelocity.Should().Be(linear);
    }

    [Fact]
    public void CombinedDragAndConstrainedDamping_ShouldNotAllocateAfterWarmup()
    {
        using var scene = CreateScene(PhysicsRuntimeMode.Mixed, 64);
        scene.Context.Environment.AirDensity = Fixed64.One;
        scene.Context.Environment.DampingFactor = Fixed64.Half;
        FixedQuaternion rotation = FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)15, (Fixed64)30, (Fixed64)45);
        SolidBody body = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(1, 2, 3) },
            Vector3d.Zero, rotation).Body;
        body.FreezeAxes = BodyFreezeAxes3D.RotationZ;
        body.SleepEnabled = false;
        long allocated = AllocationTestHelper.MeasureSteadyState(() =>
        {
            body.ResetPosition(Vector3d.Zero, rotation);
            body.AddLinearImpulse(Vector3d.Right);
            body.AddAngularImpulse(Vector3d.Right);
            scene.Context.Simulate();
            scene.Context.LateSimulate();
        }, measurementIterations: 128);
        allocated.Should().Be(0);
        body.AngularSpeed.Should().BeGreaterThan(Fixed64.Zero);
        body.AngularVelocity.Z.Should().Be(Fixed64.Zero);
    }

    private static PhysicsScenarioBuilder CreateScene(PhysicsRuntimeMode mode, int rate)
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = mode;
        scene.Context.SetFrameRate(rate);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        scene.Context.Environment.MinSpeed = Fixed64.Zero;
        scene.Context.Environment.MaxSpeed = (Fixed64)100;
        return scene;
    }

    private static SolidBody CreateHighInertiaCube(PhysicsScenarioBuilder scene) =>
        scene.CreateBody(new LSCuboidCollider { Size = Vector3d.One * (Fixed64)64 },
            Vector3d.Zero, FixedQuaternion.Identity, mass: (Fixed64)393216).Body;

    private static void ConfigureTerm(GravitasWorldContext context, SolidBody body, string term, bool strong)
    {
        body.LinearDragCoefficient = Fixed64.One;
        if (term == "damping") context.Environment.DampingFactor = strong ? PhysicsEnvironment.DefaultDampingFactor : Fixed64.FromFraction(1, 4);
        else context.Environment.AirDensity = strong ? (Fixed64)64 : Fixed64.One;
    }
}
