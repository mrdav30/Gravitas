using System;
using Chronicler;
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
    public void PopulateRagdoll_LeavesSleepingLinksAndDisabledJointAlone2D(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var a = Circle(context, Fixed64.Zero);
        var b = Circle(context, (Fixed64)2);
        var runtime = Register(context, a, b);
        runtime.GetJoint(0).IsEnabled = false;
        a.Sleep();
        b.Sleep();

        Restore(runtime, transport);

        Assert.True(a.IsSleeping && b.IsSleeping);
        Assert.True(runtime.IsActive);
        Assert.False(runtime.GetJoint(0).IsEnabled);
        Assert.Equal(0, context.Constraints2D.EnabledJointCount);
        Assert.True(context.Constraints2D.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Step(scene);
        Assert.True(a.IsSleeping && b.IsSleeping);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateRagdoll_LeavesSleepingLinksAndDisabledJointAlone3D(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var a = Sphere(scene, Fixed64.Zero);
        var b = Sphere(scene, (Fixed64)2);
        var runtime = Register(context, a, b);
        runtime.GetJoint(0).IsEnabled = false;
        a.Sleep();
        b.Sleep();

        Restore(runtime, transport);

        Assert.True(a.IsSleeping && b.IsSleeping);
        Assert.True(runtime.IsActive);
        Assert.False(runtime.GetJoint(0).IsEnabled);
        Assert.Equal(0, context.Constraints3D.EnabledJointCount);
        Assert.True(context.Constraints3D.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Step(scene);
        Assert.True(a.IsSleeping && b.IsSleeping);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void JointHydration_ChangesCountsWithoutWakingEitherEndpoint2D(GravitasSerializationTransport transport)
    {
        foreach (bool owned in new[] { false, true })
        {
            using var scene = PhysicsScenarioBuilder.Create();
            var context = scene.Context;
            context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
            var a = Circle(context, Fixed64.Zero);
            var b = Circle(context, (Fixed64)2);
            var joint = owned ? Register(context, a, b).GetJoint(0) : context.Constraints2D.RegisterJoint(Pin(a, b));
            foreach (bool enabled in new[] { false, true })
            {
                joint.IsEnabled = enabled;
                var payload = GravitasSerializationHarness.Serialize(joint, transport);
                joint.IsEnabled = !enabled;
                a.Sleep();
                b.Sleep();
                GravitasSerializationHarness.Populate(joint, payload, transport);
                Assert.True(a.IsSleeping && b.IsSleeping);
                Assert.Equal(enabled, joint.IsEnabled);
                Assert.Equal(enabled ? 1 : 0, context.Constraints2D.EnabledJointCount);
                Assert.True(context.Constraints2D.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
            }
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void JointHydration_ChangesCountsWithoutWakingEitherEndpoint3D(GravitasSerializationTransport transport)
    {
        foreach (bool owned in new[] { false, true })
        {
            using var scene = PhysicsScenarioBuilder.Create();
            var context = scene.Context;
            var a = Sphere(scene, Fixed64.Zero);
            var b = Sphere(scene, (Fixed64)2);
            var joint = owned ? Register(context, a, b).GetJoint(0) : context.Constraints3D.RegisterJoint(Ball(a, b));
            foreach (bool enabled in new[] { false, true })
            {
                joint.IsEnabled = enabled;
                var payload = GravitasSerializationHarness.Serialize(joint, transport);
                joint.IsEnabled = !enabled;
                a.Sleep();
                b.Sleep();
                GravitasSerializationHarness.Populate(joint, payload, transport);
                Assert.True(a.IsSleeping && b.IsSleeping);
                Assert.Equal(enabled, joint.IsEnabled);
                Assert.Equal(enabled ? 1 : 0, context.Constraints3D.EnabledJointCount);
                Assert.True(context.Constraints3D.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
            }
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void Hydrate_RequiresMatchingLiveRolesAndRegisteredHandles(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var a = Circle(context, Fixed64.Zero);
        var b = Circle(context, (Fixed64)2);
        var x = Sphere(scene, Fixed64.Zero);
        var y = Sphere(scene, (Fixed64)2);
        var planar = Register(context, a, b);
        var spatial = Register(context, x, y);
        Check(planar, planar.GetJoint(0), planar.ActivateDynamic, planar.DeactivateToKinematic, () =>
        {
            b.Deactivate();
            b.Initialize(Vector2d.Right * (Fixed64)2);
            Register(context, a, b);
        });
        Check(spatial, spatial.GetJoint(0), spatial.ActivateDynamic, spatial.DeactivateToKinematic, () =>
        {
            y.Deactivate();
            y.Initialize(Vector3d.Right * (Fixed64)2, FixedQuaternion.Identity);
            Register(context, x, y);
        });

        void Check(IRecordable runtime, IRecordable joint, Action activate, Action deactivate, Action reuse)
        {
            var active = GravitasSerializationHarness.Serialize(runtime, transport);
            var disabledByDefault = GravitasSerializationHarness.Remove(active, "IsActive");
            var jointRecord = GravitasSerializationHarness.Serialize(joint, transport);
            deactivate();
            var inactive = GravitasSerializationHarness.Serialize(runtime, transport);
            Reject(runtime, active);
            var before = Extended(scene);
            GravitasSerializationHarness.Populate(runtime, disabledByDefault, transport);
            Assert.Equal(before, Extended(scene));
            activate();
            Reject(runtime, inactive);
            reuse();
            Reject(runtime, active);
            Reject(joint, jointRecord);
        }

        void Reject(IRecordable target, object payload)
        {
            var before = Extended(scene);
            Assert.Throws<InvalidOperationException>(() => GravitasSerializationHarness.Populate(target, payload, transport));
            Assert.Equal(before, Extended(scene));
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void ExistingGraph_KeepsCommandTargetsAndIssuedIdsOnRestore(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var a = Circle(context, Fixed64.Zero);
        var b = Circle(context, (Fixed64)2);
        var x = Sphere(scene, Fixed64.Zero);
        var y = Sphere(scene, (Fixed64)2);
        var planar = context.Constraints2D;
        var spatial = context.Constraints3D;
        Assert.True(planar.RemoveJoint(planar.RegisterJoint(Pin(a, b)).Id));
        Assert.True(spatial.RemoveJoint(spatial.RegisterJoint(Ball(x, y)).Id));
        var pair = Register(context, a, b);
        var coupled = Register(context, x, y);
        var pin = pair.GetJoint(0);
        var ball = coupled.GetJoint(0);
        var pinRecord = GravitasSerializationHarness.Serialize(pin, transport);
        var ballRecord = GravitasSerializationHarness.Serialize(ball, transport);
        var before = Extended(scene);
        pin.IsEnabled = ball.IsEnabled = false;

        // Legacy records omit the enabled flag. Its default belongs to the
        // record even when the destination was disabled before population.
        GravitasSerializationHarness.Populate(pin, GravitasSerializationHarness.Remove(pinRecord, "IsEnabled"), transport);
        GravitasSerializationHarness.Populate(ball, GravitasSerializationHarness.Remove(ballRecord, "IsEnabled"), transport);
        Restore(pair, transport);
        Restore(coupled, transport);

        Assert.Same(pin, planar.GetJoint(2));
        Assert.Same(ball, spatial.GetJoint(2));
        Assert.Equal(before, Extended(scene));
        Assert.True(planar.RemoveRagdoll(1));
        Assert.True(spatial.RemoveRagdoll(1));
        Assert.False(pin.IsActive);
        Assert.False(ball.IsActive);
        var nextPair = Register(context, a, b);
        var nextCoupled = Register(context, x, y);
        Assert.Equal((2, 3), (nextPair.Id, nextPair.GetJoint(0).Id));
        Assert.Equal((2, 3), (nextCoupled.Id, nextCoupled.GetJoint(0).Id));
    }

    private static RagdollRuntime2D Register(GravitasWorldContext context, SolidBody2D a, SolidBody2D b) =>
        context.Constraints2D.RegisterRagdoll(new RagdollDefinition2D([new(0, a), new(1, b)],
            [new(0, 1, JointType2D.Pin, new JointFrame2D(Vector2d.Right, Fixed64.Zero),
                new JointFrame2D(-Vector2d.Right, Fixed64.Zero))]));

    private static RagdollRuntime3D Register(GravitasWorldContext context, SolidBody a, SolidBody b) =>
        context.Constraints3D.RegisterRagdoll(new RagdollDefinition3D([new(0, a), new(1, b)],
            [new(0, 1, JointType3D.BallSocket, Frame(Fixed64.One), Frame(-Fixed64.One))]));

    private static void Restore(IRecordable record, GravitasSerializationTransport transport)
    {
        var payload = GravitasSerializationHarness.Serialize(record, transport);
        GravitasSerializationHarness.Populate(record, payload, transport);
    }
}
