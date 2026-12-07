using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Tests.Determinism;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class SolidBody2DColliderReconfigurationTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void StandingCapsule_ShouldHaveTheSameNativeClearanceInBoth(bool bounded)
    {
        Exercise(PhysicsRuntimeMode.Both).Should().Be(Exercise(PhysicsRuntimeMode.TwoD));

        (PhysicsQueryWork Blocked, PhysicsQueryWork Applied, Vector2d Position, Fixed64 Height) Exercise(PhysicsRuntimeMode mode)
        {
            using var scene = PhysicsScenarioBuilder.Create();
            SolidBody2D body = CreatePostureScene(scene, mode, out LSCollider2D native);
            GravitasWorldContext context = scene.Context;
            var posture = ColliderShapeDefinition2D.Capsule(Fixed64.Half, (Fixed64)3);
            var scratch = new PhysicsQueryScratch(0, 0);
            var budget = new PhysicsQueryBudget(2, 32, 128);
            Vector2d offset = Vector2d.Right * Fixed64.Quarter;
            Vector2d touching = Vector2d.Right;
            Vector2d penetrating = touching + Vector2d.Forward * Fixed64.FromRaw(1);
            int id = body.Collider.Id;
            var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
            int published = 0;
            Action publish = () => published++;

            TryChange(penetrating, out var blocked, out var blocker, out var blockedWork);
            blocked.Should().Be(ColliderReconfigurationStatus.Blocked);
            blocker.Should().BeSameAs(native);
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

            if (bounded)
            {
                var shortBudget = new PhysicsQueryBudget(2, blockedWork.Candidates - 1, blockedWork.Geometry);
                body.TryReconfigureCollider(posture, offset, penetrating, shortBudget, scratch,
                    out var result, out blocker, out var notification, out _, publish)
                    .Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
                result.Should().BeNull();
                blocker.Should().BeNull();
                notification.Should().BeNull();
                context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
            }
            published.Should().Be(0);

            TryChange(touching, out var applied, out blocker, out var appliedWork);
            applied.Should().Be(ColliderReconfigurationStatus.Applied);
            blocker.Should().BeNull();
            published.Should().Be(1);
            body.Collider.Id.Should().Be(id);
            body.Position.Should().Be(touching);
            body.Agent.Transform.WorldPosition.Should().Be(new Vector3d(1, 7, 0));
            var capsule = (LSCapsuleCollider2D)body.Collider;
            capsule.Height.Should().Be((Fixed64)3);
            context.Query2D.OverlapCircle(new Vector2d(Fixed64.FromFraction(5, 4), -Fixed64.One), Fixed64.Quarter,
                out var hit).Should().BeTrue();
            hit.Collider.Should().BeSameAs(capsule);

            return (blockedWork, appliedWork, body.Position, capsule.Height);

            void TryChange(Vector2d position, out ColliderReconfigurationStatus? result, out LSCollider2D? hitCollider,
                out PhysicsQueryWork work)
            {
                Exception? failure;
                if (bounded)
                    body.TryReconfigureCollider(posture, offset, position, budget, scratch,
                        out result, out hitCollider, out failure, out work, publish)
                        .Should().Be(PhysicsQueryExecutionStatus.Completed);
                else
                {
                    result = body.TryReconfigureCollider(posture, offset, position, out hitCollider, out failure, publish);
                    work = default;
                }
                failure.Should().BeNull();
            }
        }
    }

    [Theory]
    [MemberData(nameof(SolidBody2DSerializationTests.Transports), MemberType = typeof(SolidBody2DSerializationTests))]
    public void AcceptedBothPosture_ShouldRestoreAndContinueInTheSameMode(GravitasSerializationTransport transport)
    {
        using var source = PhysicsScenarioBuilder.Create();
        SolidBody2D body = CreatePostureScene(source, PhysicsRuntimeMode.Both, out _);
        var posture = ColliderShapeDefinition2D.Capsule(Fixed64.Half, (Fixed64)3);
        body.TryReconfigureCollider(posture, Vector2d.Right * Fixed64.Quarter, Vector2d.Right,
            new PhysicsQueryBudget(2, 32, 128), new PhysicsQueryScratch(0, 0), out var result, out _, out _, out _)
            .Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);

        using var restored = PhysicsScenarioBuilder.Create();
        SolidBody2D target = CreatePostureScene(restored, PhysicsRuntimeMode.Both, out _);
        GravitasSerializationHarness.Populate(target, GravitasSerializationHarness.Serialize(body, transport), transport);
        target.Position.Should().Be(body.Position);
        target.Agent.Transform.WorldPosition.Should().Be(body.Agent.Transform.WorldPosition);
        ((LSCapsuleCollider2D)target.Collider).Height.Should().Be(((LSCapsuleCollider2D)body.Collider).Height);
        target.AddLinearImpulse(-Vector2d.Forward);
        body.AddLinearImpulse(-Vector2d.Forward);

        ReplayConformanceHarness.AssertNextFramesMatch(source.Context, restored.Context, frameCount: 4);
    }

    private static SolidBody2D CreatePostureScene(PhysicsScenarioBuilder scene, PhysicsRuntimeMode mode, out LSCollider2D native)
    {
        scene.Context.Settings.RuntimeMode = mode;
        scene.Context.Environment.Gravity = Fixed64.Zero;
        SolidBody2D body = CreateBody(scene.Context, new LSCapsuleCollider2D(Fixed64.Half, Fixed64.One));
        Vector2d nativePosition = new(Fixed64.FromFraction(5, 4), Fixed64.Two);
        native = CreateObstacle(scene.Context, new LSCircleCollider2D(Fixed64.Half), nativePosition);
        CreateObstacle(scene.Context, new LSCircleCollider2D(Fixed64.Half), nativePosition);
        if (mode == PhysicsRuntimeMode.Both)
        {
            var spatial = scene.CreateSphere(new Vector3d(nativePosition.X, (Fixed64)7, Fixed64.Zero), immovable: true);
            (spatial.Collider.PartitionCoordinates?.Count ?? 0).Should().BeGreaterThan(0);
        }
        return body;
    }
}
