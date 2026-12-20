using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed partial class Constraint2DServiceTests
{
    [Theory]
    [InlineData(JointType2D.Pin, JointLimitKind2D.Slider)]
    [InlineData(JointType2D.Pin, JointLimitKind2D.Distance)]
    [InlineData(JointType2D.Weld, JointLimitKind2D.Distance)]
    [InlineData(JointType2D.Weld, JointLimitKind2D.Angular)]
    public void JointPayload_RejectsIrrelevantLimitsBeforeRegistration(JointType2D type, JointLimitKind2D kind)
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var moving = CreateBody(context, Vector2d.Zero);
        var limits = kind switch
        {
            JointLimitKind2D.Distance => JointLimit2D.Distance(Fixed64.One),
            JointLimitKind2D.Slider => JointLimit2D.Slider(Fixed64.One, Fixed64.One),
            _ => JointLimit2D.Angular(-Fixed64.One, Fixed64.One)
        };
        Assert.ThrowsAny<ArgumentException>(() => context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, moving, JointFrame2D.Identity, JointFrame2D.Identity, type,
            limits, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked)));
        Assert.Equal(0, context.Constraints2D.PeakJointCount);
    }

    [Theory]
    [InlineData(JointType2D.Pin, JointLimitKind2D.Distance)]
    [InlineData(JointType2D.Weld, JointLimitKind2D.Angular)]
    public void JointPayload_RejectsIncompatibleRecordBeforeChangingJoint(JointType2D type, JointLimitKind2D kind)
    {
        using var context = CreateConstraintContext();
        var a = CreateBody(context, Vector2d.Zero);
        var b = CreateBody(context, Vector2d.Right);
        Joint2D joint = context.Constraints2D.RegisterJoint(CreatePin(a, b));
        var record = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["Type"] = type, ["LimitKind"] = kind, ["IsEnabled"] = false
        });

        Assert.ThrowsAny<ArgumentException>(() => joint.RecordData(record));
        Assert.True(joint.IsEnabled);
        Assert.Equal(JointType2D.Pin, joint.Type);
        Assert.Equal(JointLimitKind2D.Unrestricted, joint.Limits.Kind);
    }

    [Theory]
    [InlineData(JointType2D.Weld)]
    [InlineData(JointType2D.Prismatic)]
    public void JointPayload_RejectsDriveOnLockedRotationAtEveryEntryPoint(JointType2D type)
    {
        using var context = CreateConstraintContext();
        var a = CreateBody(context, Vector2d.Zero);
        var b = CreateBody(context, Vector2d.Right);
        var service = context.Constraints2D;
        var drive = JointMotor2D.Angular(Fixed64.One, Fixed64.One, Fixed64.Zero, Fixed64.One);
        var frame = JointFrame2D.Identity;
        var definition = new RagdollDefinition2D([new(0, a), new(1, b)],
            [new(0, 1, type, frame, frame, JointLimit2D.Unrestricted, drive, JointCollisionPolicy.SuppressLinked)]);
        Assert.ThrowsAny<ArgumentException>(() => service.RegisterJoint(new JointDefinition2D(
            a, b, frame, frame, type, JointLimit2D.Unrestricted, drive, JointCollisionPolicy.SuppressLinked)));
        Assert.ThrowsAny<ArgumentException>(() => service.RegisterRagdoll(definition));

        definition.Joints[0] = new(0, 1, type, frame, frame);
        var runtime = service.RegisterRagdoll(definition);
        var joint = runtime.GetJoint(0);
        Assert.Equal(1, joint.Id);
        JointSolver2D.Solve(joint, false);
        var metrics = joint.LastSolveMetrics;
        b.Sleep();
        Assert.ThrowsAny<ArgumentException>(() => joint.SetMotor(drive));
        Assert.ThrowsAny<ArgumentException>(() => service.SetRagdollPoseTargets(runtime, [drive]));
        var record = new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["MotorKind"] = JointMotorKind2D.Angular, ["MotorStrength"] = Fixed64.One,
            ["MaxMotorImpulse"] = Fixed64.One
        });
        Assert.ThrowsAny<ArgumentException>(() => joint.RecordData(record));
        Assert.False(joint.Motor.IsEnabled);
        Assert.Equal(metrics, joint.LastSolveMetrics);
        Assert.True(b.IsSleeping);
    }
}
