using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed partial class ConstraintContinuityTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void JointlessMembership_DistinguishesSuppressionBeforeContact(bool planar)
    {
        using var adjacent = PhysicsScenarioBuilder.Create();
        using var distant = PhysicsScenarioBuilder.Create();
        var suppressed = Graph(adjacent, pairAdjacent: true);
        var colliding = Graph(distant, pairAdjacent: false);
        var first = adjacent.Context.ComputeReplayHash();
        var second = distant.Context.ComputeReplayHash();
        var firstExtended = Extended(adjacent);
        var secondExtended = Extended(distant);

        Step(adjacent);
        Step(distant);

        Assert.Equal(Fixed64.Zero, suppressed());
        Assert.True(colliding() < Fixed64.Zero);
        Assert.NotEqual(first, second);
        Assert.NotEqual(firstExtended, secondExtended);

        Func<Fixed64> Graph(PhysicsScenarioBuilder scene, bool pairAdjacent)
        {
            var context = scene.Context;
            if (planar)
            {
                context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
                var a = Circle(context, Fixed64.Zero);
                var b = Circle(context, Fixed64.Half);
                var c = Circle(context, (Fixed64)4);
                var service = context.Constraints2D;
                service.RegisterRagdoll(new RagdollDefinition2D([new(1, a), new(2, pairAdjacent ? b : c)],
                    [], RagdollSelfCollisionPolicy.SuppressAllLinks));
                Assert.Equal(pairAdjacent, service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
                return () => a.Position.X;
            }
            else
            {
                var a = Sphere(scene, Fixed64.Zero);
                var b = Sphere(scene, Fixed64.Half);
                var c = Sphere(scene, (Fixed64)4);
                var service = context.Constraints3D;
                service.RegisterRagdoll(new RagdollDefinition3D([new(1, a), new(2, pairAdjacent ? b : c)],
                    [], RagdollSelfCollisionPolicy.SuppressAllLinks));
                Assert.Equal(pairAdjacent, service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
                return () => a.Position3d.X;
            }
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void TemporaryBodylessSlot_DoesNotIdentifyALiveJoint(bool planar)
    {
        using var first = PhysicsScenarioBuilder.Create();
        using var second = PhysicsScenarioBuilder.Create();
        var original = Add(first, false);
        var recycled = Add(second, true);
        Assert.NotEqual(original, recycled);
        var before = first.Context.ComputeReplayHash();
        var expected = second.Context.ComputeReplayHash();
        var beforeExtended = Extended(first);
        var expectedExtended = Extended(second);
        Step(first);
        Step(second);

        Assert.Equal(expected, before);
        Assert.Equal(expectedExtended, beforeExtended);
        Assert.Equal(first.Context.ComputeReplayHash(), second.Context.ComputeReplayHash());
        Assert.Equal(Extended(first), Extended(second));

        (int, int) Add(PhysicsScenarioBuilder scene, bool churn)
        {
            var context = scene.Context;
            if (planar)
            {
                context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
                var temporary = new LSCircleCollider2D(Fixed64.Half);
                if (churn)
                    temporary.InitializeWithNoBody(new TestMatterAgent(context, Frame((Fixed64)8)));
                var a = Circle(context, Fixed64.Zero);
                if (churn)
                    temporary.Deactivate();
                var b = Circle(context, (Fixed64)2);
                context.Constraints2D.RegisterJoint(Pin(a, b));
                b.AddLinearImpulse(Vector2d.Right);
                return (a.Collider.Id, b.Collider.Id);
            }
            else
            {
                var temporary = new LSSphereCollider { Radius = Fixed64.Half };
                if (churn)
                    temporary.InitializeWithNoBody(new TestMatterAgent(context, Frame((Fixed64)8)));
                var a = Sphere(scene, Fixed64.Zero);
                if (churn)
                    temporary.Deactivate();
                var b = Sphere(scene, (Fixed64)2);
                context.Constraints3D.RegisterJoint(Ball(a, b));
                b.AddLinearImpulse(Vector3d.Right);
                return (a.Collider.Id, b.Collider.Id);
            }
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RemovedRagdoll_ChangesNextCommandTarget(bool planar)
    {
        using var first = PhysicsScenarioBuilder.Create();
        using var second = PhysicsScenarioBuilder.Create();
        var fresh = Prepare(first, false);
        var reused = Prepare(second, true);
        var firstHash = first.Context.ComputeReplayHash();
        var secondHash = second.Context.ComputeReplayHash();
        Assert.Equal(1, fresh());
        Assert.Equal(2, reused());
        Assert.NotEqual(firstHash, secondHash);

        Func<int> Prepare(PhysicsScenarioBuilder scene, bool churn)
        {
            var context = scene.Context;
            if (planar)
            {
                context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
                var a = Circle(context, Fixed64.Zero);
                int Register() => context.Constraints2D.RegisterRagdoll(new RagdollDefinition2D([new(0, a)], [])).Id;
                if (churn)
                    Assert.True(context.Constraints2D.RemoveRagdoll(Register()));
                return Register;
            }
            else
            {
                var a = Sphere(scene, Fixed64.Zero);
                int Register() => context.Constraints3D.RegisterRagdoll(new RagdollDefinition3D([new(0, a)], [])).Id;
                if (churn)
                    Assert.True(context.Constraints3D.RemoveRagdoll(Register()));
                return Register;
            }
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void IdenticalJointDefinitions_MustPreserveWhichCommandTargetBelongsToRagdoll(bool planar)
    {
        using var first = PhysicsScenarioBuilder.Create();
        using var second = PhysicsScenarioBuilder.Create();
        var removeFirst = Prepare(first, true);
        var removeSecond = Prepare(second, false);
        var firstHash = first.Context.ComputeReplayHash();
        var secondHash = second.Context.ComputeReplayHash();

        // The same RemoveRagdoll(1) command retires a different joint.
        Assert.Equal((true, false), removeFirst());
        Assert.Equal((false, true), removeSecond());
        Assert.NotEqual(firstHash, secondHash);

        Func<(bool, bool)> Prepare(PhysicsScenarioBuilder scene, bool standaloneFirst)
        {
            var context = scene.Context;
            if (planar)
            {
                context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
                var service = context.Constraints2D;
                var a = Circle(context, Fixed64.Zero);
                var b = Circle(context, (Fixed64)2);
                if (standaloneFirst)
                    service.RegisterJoint(Pin(a, b));
                Register(context, a, b);
                if (!standaloneFirst)
                    service.RegisterJoint(Pin(a, b));
                return () =>
                {
                    Assert.True(service.RemoveRagdoll(1));
                    Assert.True(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
                    return (service.TryGetJoint(1, out _), service.TryGetJoint(2, out _));
                };
            }
            else
            {
                var service = context.Constraints3D;
                var a = Sphere(scene, Fixed64.Zero);
                var b = Sphere(scene, (Fixed64)2);
                if (standaloneFirst)
                    service.RegisterJoint(Ball(a, b));
                Register(context, a, b);
                if (!standaloneFirst)
                    service.RegisterJoint(Ball(a, b));
                return () =>
                {
                    Assert.True(service.RemoveRagdoll(1));
                    Assert.True(service.ShouldExcludeLinkedCollision(a.Collider, b.Collider));
                    return (service.TryGetJoint(1, out _), service.TryGetJoint(2, out _));
                };
            }
        }
    }

    private static SolidBody2D Circle(GravitasWorldContext context, Fixed64 x)
    {
        var body = new SolidBody2D(new TestMatterAgent(context, Frame(x)), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        body.Initialize(Vector2d.Right * x);
        return body;
    }

    private static SolidBody Sphere(PhysicsScenarioBuilder scene, Fixed64 x)
    {
        var body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
            Vector3d.Right * x, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        return body;
    }

    private static FixedTransform Frame(Fixed64 x) =>
        new(Vector3d.Right * x, FixedQuaternion.Identity, Vector3d.One);

    private static JointDefinition2D Pin(SolidBody2D a, SolidBody2D b) =>
        new(a, b, new JointFrame2D(Vector2d.Right, Fixed64.Zero),
            new JointFrame2D(-Vector2d.Right, Fixed64.Zero),
            JointType2D.Pin, JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked);

    private static JointDefinition3D Ball(SolidBody a, SolidBody b) =>
        new(a, b, Frame(Fixed64.One), Frame(-Fixed64.One), JointType3D.BallSocket, JointLimit3D.Unrestricted,
            JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked);

    private static Chronicler.Hashing.ChronicleHash Extended(PhysicsScenarioBuilder scene) =>
        scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

    private static void Step(PhysicsScenarioBuilder scene)
    {
        scene.Context.Simulate();
        scene.Context.LateSimulate();
    }
}
