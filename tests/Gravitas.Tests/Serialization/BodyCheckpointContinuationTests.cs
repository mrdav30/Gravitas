using System;
using Chronicler;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;
using static Gravitas.Tests.Serialization.GravitasSerializationHarness;

namespace Gravitas.Tests.Serialization;

public sealed class BodyCheckpointContinuationTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(Transports))]
    public void RestAfterSeveralImpulses_RetainsDirectionOfLastCappedVelocity(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        scene.Context.Environment.MaxSpeed = (Fixed64)7;
        body.AddLinearImpulse(Vector3d.Left * body.Mass);
        body.ApplyCollisionVelocityState(new Vector3d(10, 20, 30), Vector3d.Zero);
        Vector3d expected = body.LinearVelocity.Normalized;
        Assert.Equal((Fixed64)7, body.LinearSpeed);
        body.ApplyCollisionVelocityState(Vector3d.Zero, Vector3d.Zero);
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * Fixed64.MinIncrement);
        Assert.Equal(Vector3d.Zero, body.LinearVelocity);

        var hash = scene.Context.ComputeReplayHash();
        var stopped = Serialize(body, transport);
        body.Sleep();
        Populate(body, Set(stopped, "LinearDirection", expected), transport);
        Assert.Equal(hash, scene.Context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void OmittedGroundingTransition_OverridesPendingCaptureOnReusedShell(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = CreateCircle(context);
        var sphere = scene.CreateSphere(Vector3d.Zero).Body;
        circle.SetManualGrounding(Vector2d.Zero, Vector2d.Forward);
        circle.ClearManualGrounding();
        sphere.SetManualGrounding(Vector3d.Zero, Vector3d.Up);
        sphere.ClearManualGrounding();

        RestoreLegacy(circle);
        RestoreLegacy(sphere);
        Assert.True(circle.WasGrounded && sphere.WasGrounded);
        context.Simulate();
        context.LateSimulate();
        Assert.False(circle.WasGrounded);
        Assert.False(sphere.WasGrounded);

        void RestoreLegacy(IRecordable body)
        {
            var pending = context.ComputeReplayHash();
            var pendingWithCaches = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
            var saved = Serialize(body, transport);
            var legacy = Remove(saved, "GroundedTransitionCapturedForStep");
            Populate(body, legacy, transport);
            Assert.NotEqual(pending, context.ComputeReplayHash());
            Assert.NotEqual(pendingWithCaches, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void ContradictorySpeedsAndAngularDirection_RejectBeforeChangingShell(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = CreateCircle(context);
        var sphere = scene.CreateSphere(Vector3d.Zero).Body;
        circle.AddLinearImpulse(Vector2d.Right);
        circle.AddAngularImpulse(-circle.MomentOfInertia);
        sphere.AddLinearImpulse(Vector3d.Right);
        sphere.AddAngularImpulse(Vector3d.Up * Fixed64.Quarter);
        var planar = Serialize(circle, transport);
        var spatial = Serialize(sphere, transport);
        circle.Sleep();
        sphere.Sleep();

        foreach (var key in new[] { "LinearSpeed", "AngularSpeed" })
        {
            foreach (var speed in new[] { -Fixed64.One, Fixed64.Quarter, (Fixed64)20 })
            {
                Reject(circle, Set(planar, key, speed));
                Reject(sphere, Set(spatial, key, speed));
            }
        }
        var moved = Set(spatial, "Position2d", Vector2d.Right);
        Reject(sphere, Set(moved, "AngularDirection", Vector3d.Right));
        var oversized = Set(spatial, "LinearVelocity", new Vector3d(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero));
        Reject(sphere, oversized);
        Reject(sphere, Set(Remove(oversized, "LinearDirection"), "LinearSpeed", Fixed64.MaxValue - Fixed64.One));
        Reject(sphere, Set(Serialize(sphere, transport), "LinearSpeed", Fixed64.One));

        void Reject(IRecordable body, object edited)
        {
            var before = context.ComputeReplayHash();
            Assert.ThrowsAny<ArgumentException>(() => Populate(body, edited, transport));
            Assert.Equal(before, context.ComputeReplayHash());
        }
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void MissingMovingDirections_DeriveFromVelocityAndPreserveHistoryAtRest(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        body.AddLinearImpulse(Vector3d.Right);
        body.AddAngularImpulse(Vector3d.Up * Fixed64.Quarter);
        var moving = context.ComputeReplayHash();
        var saved = Serialize(body, transport);
        body.Sleep();
        var missing = Remove(Remove(saved, "LinearDirection"), "AngularDirection");
        Populate(body, missing, transport);
        Assert.Equal(moving, context.ComputeReplayHash());

        body.AddLinearImpulse(-Vector3d.Right);
        body.AddAngularImpulse(-Vector3d.Up * Fixed64.Quarter);
        Assert.True(body.IsAtRest);
        var rest = context.ComputeReplayHash();
        var stopped = Serialize(body, transport);
        body.AddLinearImpulse(Vector3d.Up);
        Populate(body, stopped, transport);
        Assert.Equal(rest, context.ComputeReplayHash());
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void CappedSpeeds_SurviveLowerLimitAndResumeWithCombinedDrive(GravitasSerializationTransport transport)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = CreateCircle(context);
        var sphere = scene.CreateSphere(Vector3d.Zero).Body;
        // The planar magnitude rounds to one near this cap. A spatial
        // diagonal instead retains the cap even after component rounding.
        context.Environment.MaxSpeed = Fixed64.One - Fixed64.MinIncrement;
        circle.AddLinearImpulse(Vector2d.Right * Fixed64.Two);
        Assert.True(circle.LinearVelocity.Magnitude > circle.LinearSpeed);
        context.Environment.MaxSpeed = (Fixed64)7;
        sphere.AddLinearImpulse(Vector3d.One * (Fixed64)10);
        Assert.NotEqual(sphere.LinearVelocity.Magnitude, sphere.LinearSpeed);
        context.Environment.MaxSpeed = Fixed64.Half;
        var before = context.ComputeReplayHash();
        var planar = Serialize(circle, transport);
        var spatial = Serialize(sphere, transport);
        circle.Sleep();
        sphere.Sleep();
        Populate(circle, planar, transport);
        Populate(sphere, spatial, transport);
        Assert.Equal(before, context.ComputeReplayHash());
        circle.AddLinearImpulse(-Vector2d.Right * Fixed64.Half);
        sphere.AddLinearImpulse(-sphere.LinearVelocity + Vector3d.Right * Fixed64.Half);
        Assert.Equal(Vector2d.Right * (Fixed64.Half - Fixed64.MinIncrement), circle.LinearVelocity);
        Assert.Equal(Vector3d.Right * Fixed64.Half, sphere.LinearVelocity);
    }

    private static SolidBody2D CreateCircle(GravitasWorldContext context)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
            { Mass = Fixed64.One };
        body.Initialize(Vector2d.Zero);
        return body;
    }
}
