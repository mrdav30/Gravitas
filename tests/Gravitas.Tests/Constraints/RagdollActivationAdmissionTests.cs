using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed partial class RagdollActivationAdmissionTests
{
    [Fact]
    public void KinematicRegistration2D_RejectsTwoLinksSharingAHostTransform()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var first = Circle(context, 0);
        var host = first.Agent.Transform;
        var driver = new SolidBody2D(new TestMatterAgent(context, host), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        driver.Initialize(new Vector2d(2, 0), Fixed64.Zero, PhysicsMobilityType.Kinematic);
        var service = context.Constraints2D;
        var definition = new RagdollDefinition2D([new(0, first), new(1, driver)], [],
            RagdollSelfCollisionPolicy.SuppressAllLinks);

        AssertSharedHostRejected(context, host, () => service.RegisterRagdoll(definition));

        Assert.Equal(PhysicsMobilityType.Dynamic, first.MotionType);
        Assert.True(driver.IsKinematic);
        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, driver.Collider));
    }

    [Fact]
    public void KinematicRegistration3D_RejectsTwoLinksSharingAHostTransform()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var first = scene.CreateSphere(Vector3d.Zero).Body;
        var host = first.PositionTransform;
        var driver = new SolidBody(new TestMatterAgent(context, host), new LSSphereCollider()) { Mass = Fixed64.One };
        driver.Initialize(new Vector3d(2, 0, 0), FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var service = context.Constraints3D;
        var definition = new RagdollDefinition3D([new(0, first), new(1, driver)], [],
            RagdollSelfCollisionPolicy.SuppressAllLinks);

        AssertSharedHostRejected(context, host, () => service.RegisterRagdoll(definition));

        Assert.Equal(PhysicsMobilityType.Dynamic, first.MotionType);
        Assert.True(driver.IsKinematic);
        Assert.Equal(0, service.RegisteredRagdollCount);
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, driver.Collider));
    }

    private static void AssertSharedHostRejected(GravitasWorldContext context, FixedTransform host, Action register)
    {
        var original = (host.LocalPosition, host.LocalRotation);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        Assert.Throws<ArgumentException>(register);
        Assert.Equal(original, (host.LocalPosition, host.LocalRotation));
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    [Theory]
    [InlineData(PoseFailure.UnrepresentablePosition)]
    [InlineData(PoseFailure.SingularScale)]
    [InlineData(PoseFailure.ProjectedShear)]
    [InlineData(PoseFailure.ProjectedShear, PhysicsRuntimeMode.Mixed)]
    public void RejectedLaterLink2D_PreservesHostAndBodyStateAndPermitsRetry(
        PoseFailure failure, PhysicsRuntimeMode mode = PhysicsRuntimeMode.TwoD)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = mode;
        var first = Circle(context, 0);
        var driver = Circle(context, 4, PhysicsMobilityType.Kinematic);
        var last = Circle(context, 2);
        if (failure == PoseFailure.ProjectedShear)
            last.ResetPosition(last.Position, Fixed64.HalfPi * Fixed64.Half);
        first.Sleep();
        var service = context.Constraints2D;
        var definition = new RagdollDefinition2D([new(0, first), new(1, driver), new(2, last)],
            [new(0, 1, JointType2D.Pin, JointFrame2D.Identity, JointFrame2D.Identity)],
            RagdollSelfCollisionPolicy.SuppressAllLinks);

        AssertRejectedPose(context, first.Agent.Transform, last.Agent.Transform, failure,
            last.Collider.ValidateCurrentRuntimeTransform,
            () => service.RegisterRagdoll(definition));

        Assert.True(first.IsSleeping);
        Assert.Equal(PhysicsMobilityType.Dynamic, first.MotionType);
        Assert.Equal(PhysicsMobilityType.Dynamic, last.MotionType);
        Assert.True(driver.IsKinematic);
        Assert.Equal((0, 0), (service.RegisteredRagdollCount, service.RegisteredJointCount));
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, last.Collider));
        var retry = service.RegisterRagdoll(definition);
        Assert.Equal((1, 1), (retry.Id, retry.GetJoint(0).Id));
        Assert.False(retry.GetJoint(0).IsEnabled);
        Assert.True(first.IsKinematic && last.IsKinematic);
        Assert.Equal(new Vector3d(0, 3, 0), first.Agent.Transform.WorldPosition);
    }

    [Theory]
    [InlineData(PoseFailure.UnrepresentablePosition)]
    [InlineData(PoseFailure.SingularScale)]
    [InlineData(PoseFailure.ProjectedShear)]
    public void RejectedLaterLink3D_PreservesHostAndBodyStateAndPermitsRetry(PoseFailure failure)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var first = scene.CreateSphere(Vector3d.Zero).Body;
        var driver = scene.CreateSphere(new Vector3d(4, 0, 0), isKinematic: true).Body;
        var last = scene.CreateSphere(new Vector3d(2, 0, 0)).Body;
        if (failure == PoseFailure.ProjectedShear)
            last.ResetPosition(last.Position3d, FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.HalfPi * Fixed64.Half));
        first.Sleep();
        var service = context.Constraints3D;
        var frame = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var definition = new RagdollDefinition3D([new(0, first), new(1, driver), new(2, last)],
            [new(0, 1, JointType3D.BallSocket, frame, frame)], RagdollSelfCollisionPolicy.SuppressAllLinks);

        AssertRejectedPose(context, first.PositionTransform, last.PositionTransform, failure,
            last.Collider.ValidateCurrentRuntimeTransform,
            () => service.RegisterRagdoll(definition));

        Assert.True(first.IsSleeping);
        Assert.Equal(PhysicsMobilityType.Dynamic, first.MotionType);
        Assert.Equal(PhysicsMobilityType.Dynamic, last.MotionType);
        Assert.True(driver.IsKinematic);
        Assert.Equal((0, 0), (service.RegisteredRagdollCount, service.RegisteredJointCount));
        Assert.False(service.ShouldExcludeLinkedCollision(first.Collider, last.Collider));
        var retry = service.RegisterRagdoll(definition);
        Assert.Equal((1, 1), (retry.Id, retry.GetJoint(0).Id));
        Assert.False(retry.GetJoint(0).IsEnabled);
        Assert.True(first.IsKinematic && last.IsKinematic);
        Assert.Equal(Vector3d.Zero, first.PositionTransform.WorldPosition);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void KinematicRegistration2D_PublishesWorldPosesInEitherLinkOrder(bool childFirst)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var root = Circle(context, 0);
        var child = Circle(context, 2);
        var driver = Circle(context, 4, PhysicsMobilityType.Kinematic);
        AttachThroughOffset(root.Agent.Transform, child.Agent.Transform);
        var first = childFirst ? child : root;
        var second = childFirst ? root : child;

        var runtime = context.Constraints2D.RegisterRagdoll(new RagdollDefinition2D(
            [new(0, first), new(1, second), new(2, driver)], []));

        Assert.Same(first, runtime.GetLink(0));
        Assert.Equal(root.Position, root.Agent.Transform.WorldPositionXZ);
        Assert.Equal(child.Position, child.Agent.Transform.WorldPositionXZ);
        context.Simulate();
        context.LateSimulate();
        Assert.Equal(new Vector2d(2, 0), child.Position);
        AssertDirectParentOnReactivation(root.Agent.Transform, child.Agent.Transform,
            runtime.ActivateDynamic, runtime.DeactivateToKinematic);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void KinematicRegistration3D_PublishesWorldPosesInEitherLinkOrder(bool childFirst)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var root = scene.CreateSphere(Vector3d.Zero).Body;
        var child = scene.CreateSphere(new Vector3d(2, 0, 0)).Body;
        var driver = scene.CreateSphere(new Vector3d(4, 0, 0), isKinematic: true).Body;
        AttachThroughOffset(root.PositionTransform, child.PositionTransform);
        var first = childFirst ? child : root;
        var second = childFirst ? root : child;

        var runtime = context.Constraints3D.RegisterRagdoll(new RagdollDefinition3D(
            [new(0, first), new(1, second), new(2, driver)], []));

        Assert.Same(first, runtime.GetLink(0));
        Assert.Equal(root.Position3d, root.PositionTransform.WorldPosition);
        Assert.Equal(child.Position3d, child.PositionTransform.WorldPosition);
        context.Simulate();
        context.LateSimulate();
        Assert.Equal(new Vector3d(2, 0, 0), child.Position3d);
        AssertDirectParentOnReactivation(root.PositionTransform, child.PositionTransform,
            runtime.ActivateDynamic, runtime.DeactivateToKinematic);
    }

    private static void AssertDirectParentOnReactivation(FixedTransform root, FixedTransform child,
        Action activate, Action deactivate)
    {
        // The host has removed the intermediate transform since registration.
        child.SetParentKeepingLocal(root);
        for (int i = 0; i < 2; i++)
        {
            activate();
            root.LocalPosition = new Vector3d(5 + i, 0, 0);
            child.LocalPosition = Vector3d.Right;
            deactivate();
            Assert.Equal(Vector3d.Zero, root.WorldPosition);
            Assert.Equal(new Vector3d(2, 0, 0), child.WorldPosition);
        }
    }

    private static void AttachThroughOffset(FixedTransform root, FixedTransform child)
    {
        // A host-only transform can separate two registered links.
        root.LocalPosition = new Vector3d(6, 0, 0);
        child.SetParentKeepingLocal(new FixedTransform(Vector3d.Right, FixedQuaternion.Identity, Vector3d.One, root));
    }

    private static void AssertRejectedPose(GravitasWorldContext context, FixedTransform first,
        FixedTransform last, PoseFailure failure, Action validateCurrentPose, Action register)
    {
        // The first host has not caught up to the simulated body. A later
        // rejection must preserve even this unpublished presentation pose.
        first.LocalPosition = new Vector3d(6, 3, 1);
        first.LocalRotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half);
        last.LocalRotation = FixedQuaternion.Identity;
        var parent = failure switch
        {
            PoseFailure.SingularScale => new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, new Vector3d(0, 1, 1)),
            // The current basis is orthogonal. Publishing the simulated 45-degree yaw would shear it.
            PoseFailure.ProjectedShear => new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, new Vector3d(2, 1, 1)),
            // Half-scale fits the current shape, but twice the distance back from this far parent cannot fit.
            _ => new FixedTransform(new Vector3d(Fixed64.MaxValue - (Fixed64)32, Fixed64.Zero, Fixed64.Zero),
                FixedQuaternion.Identity, Vector3d.One * Fixed64.Half)
        };
        last.SetParentKeepingLocal(parent);
        if (failure == PoseFailure.ProjectedShear)
            validateCurrentPose();
        var original = (first.LocalPosition, first.LocalRotation, last.LocalPosition, last.LocalRotation);
        context.Diagnostics.Enable();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        if (failure == PoseFailure.UnrepresentablePosition)
            Assert.Throws<InvalidOperationException>(register);
        else
            Assert.Throws<ArgumentException>(register);

        Assert.Equal(original, (first.LocalPosition, first.LocalRotation, last.LocalPosition, last.LocalRotation));
        Assert.Same(parent, last.Parent);
        Assert.True(context.Diagnostics.Events.IsEmpty);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        last.SetParentKeepingLocal(null);
    }

    private static SolidBody2D Circle(GravitasWorldContext context, int x,
        PhysicsMobilityType role = PhysicsMobilityType.Dynamic)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        body.Initialize(new Vector2d(x, 0), Fixed64.Zero, role);
        return body;
    }
}
