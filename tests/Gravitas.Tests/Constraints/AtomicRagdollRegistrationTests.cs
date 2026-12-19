using System;
using System.Reflection;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed class AtomicRagdollRegistrationTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void NativeReset_RetiresOnlyItsOwnConstraintsBeforeSlotReuse(bool resetPlanar)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = context.Constraints2D;
        var spatial = context.Constraints3D;
        var a = Circle(context, 0);
        var b = Circle(context, 2);
        var x = scene.CreateSphere(Vector3d.Zero).Body;
        var y = scene.CreateSphere(Vector3d.Right).Body;
        RagdollRuntime2D RegisterPlanar() => planar.RegisterRagdoll(new RagdollDefinition2D(
            [new(0, a), new(1, b)], [Pin(0, 1)]));
        RagdollRuntime3D RegisterSpatial() => spatial.RegisterRagdoll(new RagdollDefinition3D(
            [new(0, x), new(1, y)], [Ball(0, 1)]));
        var old2D = RegisterPlanar();
        var old3D = RegisterSpatial();
        Assert.True(planar.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Assert.True(spatial.ShouldExcludeLinkedCollision(x.Collider, y.Collider));

        if (resetPlanar)
        {
            var ids = (a.Collider.Id, b.Collider.Id);
            context.Physics2D.Reset();
            a = Circle(context, 0);
            b = Circle(context, 2);
            Assert.Equal(ids, (a.Collider.Id, b.Collider.Id));
            Assert.False(planar.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
            Assert.True(spatial.ShouldExcludeLinkedCollision(x.Collider, y.Collider));
            var next = RegisterPlanar();
            Assert.Equal((2, 2), (next.Id, next.GetJoint(0).Id));
        }
        else
        {
            var ids = (x.Collider.Id, y.Collider.Id);
            context.Physics.Reset();
            x = scene.CreateSphere(Vector3d.Zero).Body;
            y = scene.CreateSphere(Vector3d.Right).Body;
            Assert.Equal(ids, (x.Collider.Id, y.Collider.Id));
            Assert.False(spatial.ShouldExcludeLinkedCollision(x.Collider, y.Collider));
            Assert.True(planar.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
            var next = RegisterSpatial();
            Assert.Equal((2, 2), (next.Id, next.GetJoint(0).Id));
        }

        Assert.Equal(!resetPlanar, old2D.IsRegistered);
        Assert.Equal(!resetPlanar, old2D.IsActive);
        Assert.Equal(!resetPlanar, old2D.GetJoint(0).IsActive);
        Assert.Equal(resetPlanar, old3D.IsRegistered);
        Assert.Equal(resetPlanar, old3D.IsActive);
        Assert.Equal(resetPlanar, old3D.GetJoint(0).IsActive);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void RetiringEndpoint2D_ExitCannotAttachNewConstraints(bool first, bool ragdoll)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var service = context.Constraints2D;
        var retiring = Circle(context, 0);
        var other = Circle(context, 1);
        int id = retiring.Collider.Id;
        var (a, b) = first ? (retiring, other) : (other, retiring);
        int exits = 0;
        other.Collider.OnContactExit += body =>
        {
            Assert.Same(retiring, body);
            exits++;
            if (ragdoll)
                Assert.Throws<ArgumentException>(() => service.RegisterRagdoll(new RagdollDefinition2D(
                    [new(0, a), new(1, b)], [], RagdollSelfCollisionPolicy.SuppressAllLinks)));
            else
                Assert.Throws<ArgumentException>(() => service.RegisterJoint(new JointDefinition2D(a, b,
                    JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin, JointLimit2D.Unrestricted,
                    JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked)));
        };
        context.Simulate();
        context.LateSimulate();

        retiring.Deactivate();

        Assert.Equal(1, exits);
        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.Equal(0, service.RegisteredJointCount);
        Assert.Equal(0, service.PeakJointCount);
        var replacement = Circle(context, 0);
        Assert.Equal(id, replacement.Collider.Id);
        Assert.False(service.ShouldExcludeLinkedCollision(replacement.Collider, other.Collider));
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void RetiringEndpoint3D_ExitCannotAttachNewConstraints(bool first, bool ragdoll)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Environment.Gravity = Fixed64.Zero;
        var service = context.Constraints3D;
        var retiring = scene.CreateSphere(Vector3d.Zero).Body;
        var other = scene.CreateSphere(Vector3d.Right * Fixed64.FromFraction(3, 4)).Body;
        int id = retiring.Collider.Id;
        var (a, b) = first ? (retiring, other) : (other, retiring);
        int exits = 0;
        other.Collider.OnContactExit += body =>
        {
            Assert.Same(retiring, body);
            exits++;
            if (ragdoll)
                Assert.Throws<ArgumentException>(() => service.RegisterRagdoll(new RagdollDefinition3D(
                    [new(0, a), new(1, b)], [], RagdollSelfCollisionPolicy.SuppressAllLinks)));
            else
            {
                var joint = Ball(0, 1);
                Assert.Throws<ArgumentException>(() => service.RegisterJoint(new JointDefinition3D(a, b,
                    joint.LocalFrameA, joint.LocalFrameB, joint.Type, joint.Limits, joint.Motor, joint.CollisionPolicy)));
            }
        };
        context.Simulate();
        context.LateSimulate();

        retiring.Deactivate();

        Assert.Equal(1, exits);
        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.Equal(0, service.RegisteredJointCount);
        Assert.Equal(0, service.PeakJointCount);
        var replacement = scene.CreateSphere(Vector3d.Zero);
        Assert.Equal(id, replacement.Collider.Id);
        Assert.False(service.ShouldExcludeLinkedCollision(replacement.Collider, other.Collider));
    }

    [Theory]
    [InlineData(false, PhysicsMobilityType.Static)]
    [InlineData(true, PhysicsMobilityType.Static)]
    [InlineData(true, PhysicsMobilityType.Dynamic)]
    public void OpenStep2D_RejectsBeforePublishingSuppressionOrOwnedJoints(bool withJoint, PhysicsMobilityType role)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var first = Circle(context, 0);
        var last = Circle(context, 1, role);
        var service = context.Constraints2D;
        var definition = new RagdollDefinition2D([new(0, first), new(1, last)],
            withJoint ? [Pin(0, 1)] : [], RagdollSelfCollisionPolicy.SuppressAllLinks);
        context.Simulate();
        context.Diagnostics.Enable();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<InvalidOperationException>(() => service.RegisterRagdoll(definition));

        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.Equal(0, service.RegisteredJointCount);
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, last.Collider));
        Assert.True(context.Diagnostics.Events.IsEmpty);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        context.LateSimulate();
        Assert.Equal(1, service.RegisterRagdoll(definition).Id);
    }

    [Theory]
    [InlineData(false, true)]
    [InlineData(true, true)]
    [InlineData(true, false)]
    public void OpenStep3D_RejectsBeforePublishingSuppressionOrOwnedJoints(bool withJoint, bool immovable)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var first = scene.CreateSphere(Vector3d.Zero).Body;
        var last = scene.CreateSphere(Vector3d.Right, immovable: immovable).Body;
        var service = context.Constraints3D;
        var definition = new RagdollDefinition3D([new(0, first), new(1, last)],
            withJoint ? [Ball(0, 1)] : [], RagdollSelfCollisionPolicy.SuppressAllLinks);
        context.Simulate();
        context.Diagnostics.Enable();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<InvalidOperationException>(() => service.RegisterRagdoll(definition));

        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.Equal(0, service.RegisteredJointCount);
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, last.Collider));
        Assert.True(context.Diagnostics.Events.IsEmpty);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        context.LateSimulate();
        Assert.Equal(1, service.RegisterRagdoll(definition).Id);
    }

    [Fact]
    public void DeactivatedLink_CannotJoinAnArticulation()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = Circle(context, 0);
        var sphere = scene.CreateSphere(Vector3d.Zero).Body;
        var planar = new RagdollDefinition2D([new(0, circle)], []);
        var spatial = new RagdollDefinition3D([new(0, sphere)], []);
        circle.Deactivate();
        sphere.Deactivate();

        Assert.Throws<ArgumentException>(() => context.Constraints2D.RegisterRagdoll(planar));
        Assert.Throws<ArgumentException>(() => context.Constraints3D.RegisterRagdoll(spatial));
        Assert.Equal(0, context.Constraints2D.RegisteredRagdollCount);
        Assert.Equal(0, context.Constraints3D.RegisteredRagdollCount);
    }

    [Fact]
    public void OversizedSuppression_RejectsBeforeLinkScanOrIdAllocation()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var definition = new RagdollDefinition2D(new RagdollLinkDefinition2D[46342], [],
            RagdollSelfCollisionPolicy.SuppressAllLinks);
        Assert.Throws<OverflowException>(() => context.Constraints2D.RegisterRagdoll(definition));
        Assert.Equal(0, context.Constraints2D.RegisteredRagdollCount);
        Assert.Equal(0, context.Constraints2D.PeakJointCount);
    }

    [Fact]
    public void CollideAllLinks_CannotHideAnInvalidJointPolicy()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var invalid = (JointCollisionPolicy)255;
        var planar = new RagdollDefinition2D([new(0, Circle(context, 0)), new(1, Circle(context, 2))],
            [new(0, 1, JointType2D.Pin, JointFrame2D.Identity, JointFrame2D.Identity,
                JointLimit2D.Unrestricted, JointMotor2D.Disabled, invalid)], RagdollSelfCollisionPolicy.CollideAllLinks);
        var ball = Ball(0, 1);
        var spatial = new RagdollDefinition3D(
            [new(0, scene.CreateSphere(Vector3d.Zero).Body), new(1, scene.CreateSphere(Vector3d.Right).Body)],
            [new(0, 1, ball.Type, ball.LocalFrameA, ball.LocalFrameB, ball.Limits, ball.Motor, invalid)],
            RagdollSelfCollisionPolicy.CollideAllLinks);
        Assert.Throws<ArgumentException>(() => context.Constraints2D.RegisterRagdoll(planar));
        Assert.Throws<ArgumentException>(() => context.Constraints3D.RegisterRagdoll(spatial));
        Assert.Equal(0, context.Constraints2D.PeakJointCount);
        Assert.Equal(0, context.Constraints3D.PeakJointCount);
    }

    [Fact]
    public void LastJointId_AdmitsOnlyBatchesFittingTheRemainingSlots()
    {
        // Exercise the arithmetic without allocating a billion-element table.
        const int last = (1 << 30) - 1;
        Assert.Equal(last, ConstraintJointCapacity.LastId(last - 2, 2));
        Assert.Equal(last, ConstraintJointCapacity.LastId(last, 0));
        Assert.Throws<OverflowException>(() => ConstraintJointCapacity.LastId(last - 1, 2));
        Assert.Throws<OverflowException>(() => ConstraintJointCapacity.LastId(last, int.MaxValue));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ExhaustedIds_RejectBothDimensionsBeforeAnyPublication(bool exhaustJoints)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = context.Constraints2D;
        var spatial = context.Constraints3D;
        var a = Circle(context, 0);
        var b = Circle(context, 2);
        var x = scene.CreateSphere(Vector3d.Zero).Body;
        var y = scene.CreateSphere(Vector3d.Right).Body;
        var definition2D = new RagdollDefinition2D([new(0, a), new(1, b)], [Pin(0, 1)]);
        var definition3D = new RagdollDefinition3D([new(0, x), new(1, y)], [Ball(0, 1)]);
        context.Diagnostics.Enable();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        int peak = exhaustJoints ? (1 << 30) - 1 : 0;
        SetCounter(planar, exhaustJoints ? peak : int.MaxValue);
        SetCounter(spatial, exhaustJoints ? peak : int.MaxValue);

        Assert.Throws<OverflowException>(() => planar.RegisterRagdoll(definition2D));
        Assert.Throws<OverflowException>(() => spatial.RegisterRagdoll(definition3D));
        Assert.Equal(peak, planar.PeakJointCount);
        Assert.Equal(peak, spatial.PeakJointCount);
        Assert.Equal(0, planar.RegisteredRagdollCount);
        Assert.Equal(0, spatial.RegisteredRagdollCount);
        Assert.False(planar.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Assert.False(spatial.ShouldExcludeLinkedCollision(x.Collider, y.Collider));
        Assert.True(context.Diagnostics.Events.IsEmpty);
        // Hashing walks every assigned slot. Restore the injected counters before comparing.
        SetCounter(planar, 0);
        SetCounter(spatial, 0);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        void SetCounter(object service, int value)
        {
            if (exhaustJoints)
                service.GetType().GetProperty(nameof(planar.PeakJointCount))!.SetValue(service, value);
            else
                service.GetType().GetField("_nextRagdollId", BindingFlags.Instance | BindingFlags.NonPublic)!
                    .SetValue(service, value);
        }
    }

    [Fact]
    public void LaterInvalidEndpointsAndMissingSpatialFrame_DoNotPublishTheValidPrefix()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = context.Constraints2D;
        var spatial = context.Constraints3D;
        var definition2D = new RagdollDefinition2D(
            [new(0, Circle(context, 0)), new(1, Circle(context, 2))], [Pin(0, 1), Pin(1, 1)]);
        var definition3D = new RagdollDefinition3D(
            [new(0, scene.CreateSphere(Vector3d.Zero).Body), new(1, scene.CreateSphere(Vector3d.Right).Body)],
            [Ball(0, 1), Ball(1, 1)]);
        context.Diagnostics.Enable();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentException>(() => planar.RegisterRagdoll(definition2D));
        Assert.Throws<ArgumentException>(() => spatial.RegisterRagdoll(definition3D));
        definition3D.Joints[1] = new(1, 0, JointType3D.BallSocket, Ball(1, 0).LocalFrameA, null!);
        Assert.Throws<ArgumentNullException>(() => spatial.RegisterRagdoll(definition3D));

        Assert.True(context.Diagnostics.Events.IsEmpty);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        definition2D.Joints[1] = Pin(1, 0);
        definition3D.Joints[1] = Ball(1, 0);
        Assert.Equal(1, planar.RegisterRagdoll(definition2D).GetJoint(0).Id);
        Assert.Equal(1, spatial.RegisterRagdoll(definition3D).GetJoint(0).Id);
    }

    [Theory]
    [InlineData(RagdollSelfCollisionPolicy.CollideAllLinks)]
    [InlineData(RagdollSelfCollisionPolicy.SuppressAdjacentLinks)]
    [InlineData(RagdollSelfCollisionPolicy.SuppressAllLinks)]
    public void Suppression2D_IsLocalAndReleasesOnlyTheRemovedOwnersShare(RagdollSelfCollisionPolicy policy)
    {
        using var context = GravitasWorldContext.CreateOwned();
        using var other = GravitasWorldContext.CreateOwned();
        var service = context.Constraints2D;
        var a = Circle(context, 0);
        var b = Circle(context, 2);
        var foreignA = Circle(other, 0);
        var foreignB = Circle(other, 2);
        Assert.Equal((a.Collider.Id, b.Collider.Id), (foreignA.Collider.Id, foreignB.Collider.Id));
        var standalone = service.RegisterJoint(new JointDefinition2D(a, b, JointFrame2D.Identity,
            JointFrame2D.Identity, JointType2D.Pin, JointLimit2D.Unrestricted, JointMotor2D.Disabled,
            JointCollisionPolicy.SuppressLinked));
        var definition = new RagdollDefinition2D([new(0, a), new(1, b)], [Pin(0, 1)], policy);
        var runtime = service.RegisterRagdoll(definition);

        Assert.False(service.ShouldExcludeLinkedCollision(a.Collider, foreignB.Collider));
        Assert.False(service.ShouldExcludeLinkedCollision(foreignA.Collider, b.Collider));
        Assert.False(service.ShouldExcludeLinkedCollision(foreignA.Collider, foreignB.Collider));
        Assert.True(service.RemoveRagdoll(runtime.Id));
        Assert.True(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Assert.True(service.RemoveJoint(standalone.Id));
        Assert.False(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        var next = service.RegisterRagdoll(definition);
        Assert.Equal((2, 3), (next.Id, next.GetJoint(0).Id));
        Assert.Equal(policy != RagdollSelfCollisionPolicy.CollideAllLinks,
            service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
    }

    [Theory]
    [InlineData(RagdollSelfCollisionPolicy.CollideAllLinks)]
    [InlineData(RagdollSelfCollisionPolicy.SuppressAdjacentLinks)]
    [InlineData(RagdollSelfCollisionPolicy.SuppressAllLinks)]
    public void Suppression3D_IsLocalAndReleasesOnlyTheRemovedOwnersShare(RagdollSelfCollisionPolicy policy)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        using var other = PhysicsScenarioBuilder.Create();
        var service = scene.Context.Constraints3D;
        var a = scene.CreateSphere(Vector3d.Zero).Body;
        var b = scene.CreateSphere(Vector3d.Right).Body;
        var foreignA = other.CreateSphere(Vector3d.Zero).Body;
        var foreignB = other.CreateSphere(Vector3d.Right).Body;
        Assert.Equal((a.Collider.Id, b.Collider.Id), (foreignA.Collider.Id, foreignB.Collider.Id));
        var joint = Ball(0, 1);
        var standalone = service.RegisterJoint(new JointDefinition3D(a, b, joint.LocalFrameA, joint.LocalFrameB,
            joint.Type, joint.Limits, joint.Motor, joint.CollisionPolicy));
        var definition = new RagdollDefinition3D([new(0, a), new(1, b)], [joint], policy);
        var runtime = service.RegisterRagdoll(definition);

        Assert.False(service.ShouldExcludeLinkedCollision(a.Collider, foreignB.Collider));
        Assert.False(service.ShouldExcludeLinkedCollision(foreignA.Collider, b.Collider));
        Assert.False(service.ShouldExcludeLinkedCollision(foreignA.Collider, foreignB.Collider));
        Assert.True(service.RemoveRagdoll(runtime.Id));
        Assert.True(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        Assert.True(service.RemoveJoint(standalone.Id));
        Assert.False(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
        var next = service.RegisterRagdoll(definition);
        Assert.Equal((2, 3), (next.Id, next.GetJoint(0).Id));
        Assert.Equal(policy != RagdollSelfCollisionPolicy.CollideAllLinks,
            service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
    }

    private static SolidBody2D Circle(GravitasWorldContext context, int x,
        PhysicsMobilityType type = PhysicsMobilityType.Dynamic)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
        {
            Mass = Fixed64.One
        };
        body.Initialize(new Vector2d(x, 0), Fixed64.Zero, type);
        return body;
    }

    private static RagdollJointDefinition2D Pin(int a, int b) =>
        new(a, b, JointType2D.Pin, JointFrame2D.Identity, JointFrame2D.Identity);

    private static RagdollJointDefinition3D Ball(int a, int b) =>
        new(a, b, JointType3D.BallSocket,
            new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One),
            new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One));
}
