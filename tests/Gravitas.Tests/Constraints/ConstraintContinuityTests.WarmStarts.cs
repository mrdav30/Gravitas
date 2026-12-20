using System;
using FixedMathSharp;
using Gravitas.Constraints;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed partial class ConstraintContinuityTests
{
    [Theory]
    [MemberData(nameof(Transports))]
    public void ColdSpatialJointRoundTrip_PreservesDisabledMotor(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var joint = scene.Context.Constraints3D.RegisterJoint(
            Ball(Sphere(scene, Fixed64.Zero), Sphere(scene, (Fixed64)2)));
        var before = Extended(scene);
        var motor = joint.Motor;

        Restore(joint, transport);

        Assert.Equal(motor.TargetLocalRotation, joint.Motor.TargetLocalRotation);
        Assert.Equal(before, Extended(scene));
    }

    [Theory]
    [InlineData(1, 0, 0, GravitasSerializationTransport.Json)]
    [InlineData(0, 1, 0, GravitasSerializationTransport.Json)]
    [InlineData(0, 0, 1, GravitasSerializationTransport.Json)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(1, 0, 0, GravitasSerializationTransport.MemoryPack)]
    [InlineData(0, 1, 0, GravitasSerializationTransport.MemoryPack)]
    [InlineData(0, 0, 1, GravitasSerializationTransport.MemoryPack)]
#endif
    public void MissingMotorTarget_WithOtherMotorFields_PreservesLegacyIdentity(int strength, int damping, int maximum,
        GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var joint = scene.Context.Constraints3D.RegisterJoint(
            Ball(Sphere(scene, Fixed64.Zero), Sphere(scene, (Fixed64)2)));
        var motor = new JointMotor3D(FixedQuaternion.Identity, (Fixed64)strength, (Fixed64)damping, (Fixed64)maximum);
        joint.SetMotor(motor);
        var payload = GravitasSerializationHarness.Serialize(joint, transport);
        joint.ClearMotor();

        GravitasSerializationHarness.Populate(joint, GravitasSerializationHarness.Remove(payload, "MotorTarget"), transport);

        Assert.Equal(motor, joint.Motor);
    }

    [Theory]
    [InlineData(true, 1, GravitasSerializationTransport.Json)]
    [InlineData(true, 3, GravitasSerializationTransport.Json)]
    [InlineData(false, 1, GravitasSerializationTransport.Json)]
    [InlineData(false, 3, GravitasSerializationTransport.Json)]
#if !GRAVITAS_DISABLE_MEMORYPACK
    [InlineData(true, 1, GravitasSerializationTransport.MemoryPack)]
    [InlineData(true, 3, GravitasSerializationTransport.MemoryPack)]
    [InlineData(false, 1, GravitasSerializationTransport.MemoryPack)]
    [InlineData(false, 3, GravitasSerializationTransport.MemoryPack)]
#endif
    public void OneIterationCoupledChain_WarmImpulsesDriveContinuation(bool planar, int middleMass,
        GravitasSerializationTransport transport)
    {
        using var warm = PhysicsScenarioBuilder.Create();
        using var warmControl = PhysicsScenarioBuilder.Create();
        using var cold = PhysicsScenarioBuilder.Create();
        using var coldControl = PhysicsScenarioBuilder.Create();
        var warmState = Prepare(warm, clear: false);
        var warmMatch = Prepare(warmControl, clear: false);
        var coldState = Prepare(cold, clear: true);
        var coldMatch = Prepare(coldControl, clear: true);
        Assert.Equal(warmState().Velocities, coldState().Velocities);
        var warmHash = warm.Context.ComputeReplayHash();
        var coldHash = cold.Context.ComputeReplayHash();
        Assert.Equal(warmHash, warmControl.Context.ComputeReplayHash());
        Assert.Equal(coldHash, coldControl.Context.ComputeReplayHash());
        Assert.NotEqual(Extended(warm), Extended(cold));

        Step(warm);
        Step(warmControl);
        Step(cold);
        Step(coldControl);

        Assert.Equal(warmState(), warmMatch());
        Assert.Equal(coldState(), coldMatch());
        Assert.Equal(Extended(warmControl), Extended(warm));
        Assert.Equal(Extended(coldControl), Extended(cold));
        // The equal-mass row cancels its own warm start exactly. A third
        // cannot be represented exactly, so the rounded response differs.
        if (middleMass == 1)
            Assert.Equal(warmState().Velocities, coldState().Velocities);
        else
            Assert.NotEqual(warmState().Velocities, coldState().Velocities);
        Assert.NotEqual(warmState().Impulses, coldState().Impulses);
        Assert.NotEqual(warmHash, coldHash);

        Func<(Vector3d Velocities, Vector2d Impulses)> Prepare(PhysicsScenarioBuilder scene, bool clear)
        {
            var context = scene.Context;
            context.SetFrameRate(32);
            context.Environment.Gravity = Fixed64.Zero;
            context.Environment.AirDensity = Fixed64.Zero;
            context.Environment.DampingFactor = Fixed64.Zero;
            context.Environment.MinSpeed = Fixed64.Zero;
            context.Settings.DiscreteSolverIterations = 1;
            if (planar)
            {
                context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
                var a = Circle(context, Fixed64.Zero);
                var b = Circle(context, (Fixed64)2);
                var c = Circle(context, (Fixed64)4);
                b.Mass = (Fixed64)middleMass;
                var first = context.Constraints2D.RegisterJoint(Pin(a, b));
                var second = context.Constraints2D.RegisterJoint(Pin(b, c));
                c.AddLinearImpulse(Vector2d.Right);
                Step(scene);
                if (clear)
                {
                    Restore(first, transport);
                    Restore(second, transport);
                }
                return () => (new Vector3d(a.LinearVelocity.X, b.LinearVelocity.X, c.LinearVelocity.X),
                    new Vector2d(first.LastSolveMetrics.IncrementalImpulseMagnitude, second.LastSolveMetrics.IncrementalImpulseMagnitude));
            }
            else
            {
                var a = Sphere(scene, Fixed64.Zero);
                var b = Sphere(scene, (Fixed64)2);
                var c = Sphere(scene, (Fixed64)4);
                b.Mass = (Fixed64)middleMass;
                var first = context.Constraints3D.RegisterJoint(Ball(a, b));
                var second = context.Constraints3D.RegisterJoint(Ball(b, c));
                // Use an explicit identity target to isolate signed impulse
                // history from the disabled motor's zero quaternion sentinel.
                var motor = new JointMotor3D(FixedQuaternion.Identity, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
                first.SetMotor(motor);
                second.SetMotor(motor);
                c.AddLinearImpulse(Vector3d.Right);
                Step(scene);
                if (clear)
                {
                    Restore(first, transport);
                    Restore(second, transport);
                }
                return () => (new Vector3d(a.LinearVelocity.X, b.LinearVelocity.X, c.LinearVelocity.X),
                    new Vector2d(first.LastSolveMetrics.IncrementalImpulseMagnitude, second.LastSolveMetrics.IncrementalImpulseMagnitude));
            }
        }
    }
}
