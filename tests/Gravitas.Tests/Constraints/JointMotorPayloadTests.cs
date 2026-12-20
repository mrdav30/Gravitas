using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed class JointMotorPayloadTests
{
    [Fact]
    public void JointPayload_FixedRejectsDriveAtEveryEntryPoint()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var a = scene.CreateSphere(Vector3d.Zero).Body;
        var b = scene.CreateSphere(Vector3d.Right).Body;
        var service = scene.Context.Constraints3D;
        var drive = new JointMotor3D(FixedQuaternion.Identity, Fixed64.One, Fixed64.Zero, Fixed64.One);
        var frame = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        const JointType3D type = JointType3D.Fixed;
        var definition = new RagdollDefinition3D([new(0, a), new(1, b)],
            [new(0, 1, type, frame, frame, JointLimit3D.Unrestricted, drive, JointCollisionPolicy.SuppressLinked)]);
        Assert.ThrowsAny<ArgumentException>(() => service.RegisterJoint(new JointDefinition3D(
            a, b, frame, frame, type, JointLimit3D.Unrestricted, drive, JointCollisionPolicy.SuppressLinked)));
        Assert.ThrowsAny<ArgumentException>(() => service.RegisterRagdoll(definition));

        definition.Joints[0] = new(0, 1, type, frame, frame);
        var runtime = service.RegisterRagdoll(definition);
        var joint = runtime.GetJoint(0);
        Assert.Equal(1, joint.Id);
        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);
        var metrics = joint.LastSolveMetrics;
        b.Sleep();
        Assert.ThrowsAny<ArgumentException>(() => joint.SetMotor(drive));
        Assert.ThrowsAny<ArgumentException>(() => service.SetRagdollPoseTargets(runtime, [drive]));
        var record = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotorTarget"] = FixedQuaternion.Identity, ["MotorStrength"] = Fixed64.One,
            ["MaxMotorImpulse"] = Fixed64.One
        });
        Assert.ThrowsAny<ArgumentException>(() => joint.RecordData(record));
        Assert.False(joint.Motor.IsEnabled);
        Assert.Equal(metrics, joint.LastSolveMetrics);
        Assert.True(b.IsSleeping);
    }

    [Fact]
    public void BiasDividesBeforeRoundingEvenWhenGainsExceedIntermediateRange()
    {
        Assert.Equal(Fixed64.Half, JointMotorDrive.Bias(Fixed64.One, Fixed64.One, Fixed64.One));
        Assert.Equal(-Fixed64.Half, JointMotorDrive.Bias(-Fixed64.One, Fixed64.One, Fixed64.One));
        Fixed64 bias = JointMotorDrive.Bias((Fixed64)2, Fixed64.MaxValue, Fixed64.MaxValue);
        Assert.Equal((Fixed64)2 - Fixed64.FromRaw(4), bias);
    }
}
