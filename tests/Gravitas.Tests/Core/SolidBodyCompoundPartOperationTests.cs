using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyCompoundPartOperationTests
{
    private static readonly CompoundColliderPart Chassis = CompoundColliderPart.Capsule(
        Fixed64.Half, Fixed64.Two, Vector3d.Zero);

    [Theory]
    [InlineData(ColliderShapeDefinitionKind.Sphere)]
    [InlineData(ColliderShapeDefinitionKind.Capsule)]
    [InlineData(ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(ColliderShapeDefinitionKind.Cylinder)]
    [InlineData(ColliderShapeDefinitionKind.Cone)]
    [InlineData(ColliderShapeDefinitionKind.ConvexMesh)]
    public void Add_ShouldBlockPositivePenetrationAndAllowExactTouch(ColliderShapeDefinitionKind kind)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        using PhysicsScenarioBuilder reference = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        CompoundColliderPart bumper = CreatePart(kind, offset);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var authored = reference.CreateBody(new LSCompoundCollider(Chassis, bumper), Vector3d.Zero, FixedQuaternion.Identity);
        var obstacle = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        Fixed64 top = kind == ColliderShapeDefinitionKind.Capsule ? Fixed64.One : Fixed64.Half;
        Vector3d tangent = offset + Vector3d.Up * (top + Fixed64.Half);
        scene.InitializeStaticCollider(obstacle, tangent - Vector3d.Up * Fixed64.MinIncrement);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        obstacle.Position = tangent;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
        Assert.Equal(2, actor.Collider.PartCount);
        Assert.Equal(bumper.Shape, actor.Collider.Parts[1].Shape);
        Assert.Equal(authored.Collider.Bounds, actor.Collider.Bounds);
        Assert.Equal(authored.Body.LocalCenterOfMassOffset, actor.Body.LocalCenterOfMassOffset);
        Assert.Equal(authored.Body.InverseInertiaTensor, actor.Body.InverseInertiaTensor);
    }

    [Theory]
    [InlineData(ColliderShapeDefinitionKind.Capsule)]
    [InlineData(ColliderShapeDefinitionKind.Cylinder)]
    public void AddCuboid_ShouldUseTheStrictKernelOfTheRoundBlocker(ColliderShapeDefinitionKind target)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        var bumper = CompoundColliderPart.Cuboid(Vector3d.One, offset);
        LSCollider obstacle = CreatePart(target, Vector3d.Zero).Shape.CreateRuntimeCollider();
        Fixed64 targetHalfHeight = target == ColliderShapeDefinitionKind.Capsule ? Fixed64.One : Fixed64.Half;
        Vector3d tangent = offset + Vector3d.Up * (Fixed64.Half + targetHalfHeight);
        scene.InitializeStaticCollider(obstacle, tangent - Vector3d.Up * Fixed64.MinIncrement);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);

        obstacle.Position = tangent;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
    }

    [Theory]
    [InlineData(ColliderShapeDefinitionKind.Cone, ColliderShapeDefinitionKind.Cuboid)]
    [InlineData(ColliderShapeDefinitionKind.Cuboid, ColliderShapeDefinitionKind.Cone)]
    [InlineData(ColliderShapeDefinitionKind.Cone, ColliderShapeDefinitionKind.ConvexMesh)]
    [InlineData(ColliderShapeDefinitionKind.ConvexMesh, ColliderShapeDefinitionKind.Cone)]
    [InlineData(ColliderShapeDefinitionKind.Cone, ColliderShapeDefinitionKind.Cone)]
    public void Add_ShouldBlockConePairPenetrationAndAllowExactAxialTouch(
        ColliderShapeDefinitionKind source, ColliderShapeDefinitionKind target)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        CompoundColliderPart bumper = CreatePart(source, offset);
        LSCollider obstacle = CreatePart(target, Vector3d.Zero).Shape.CreateRuntimeCollider();
        Vector3d tangent = offset + Vector3d.Up;
        scene.InitializeStaticCollider(obstacle, tangent - Vector3d.Up * Fixed64.MinIncrement);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);
        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        obstacle.Position = tangent;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
        Assert.Equal(2, actor.Collider.PartCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AddCone_ShouldSeparateSkewLateralTouchFromPenetration(bool reverse)
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Fixed64 radius = Fixed64.FromFraction(3, 4);
        Fixed64 height = Fixed64.FromFraction(5, 4);
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        var quarterTurn = new FixedQuaternion(Fixed64.Zero, Fixed64.Zero, -Fixed64.One, Fixed64.One);
        var bumper = CompoundColliderPart.Cone(radius, height, offset,
            reverse ? quarterTurn : FixedQuaternion.Identity, Vector3d.One);
        var obstacle = new LSConeCollider(ColliderShapeDefinition.Cone(radius, height));
        // Reflecting z about the midpoint and interchanging x and y
        // reduces the overlap to x = y = -t and z = separation / 2 in the
        // proximal cone's chart. The side permits z² < (3/8 + 3t/5)² - t²,
        // maximized at t = 45/128, where z = 15/32 is exact contact.
        Vector3d touch = offset + Vector3d.Forward * Fixed64.FromFraction(15, 16);
        var obstacleBody = scene.CreateBody(obstacle, touch - Vector3d.Forward * Fixed64.MinIncrement,
            reverse ? FixedQuaternion.Identity : quarterTurn, immovable: true).Body;
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);

        obstacleBody.SetPosition(touch);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);

        actor.Body.RemoveCompoundPartAt(1, out failure);
        Assert.Null(failure);
        obstacleBody.SetPosition(touch + Vector3d.Forward * Fixed64.MinIncrement);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
    }

    [Fact]
    public void AddCone_ShouldAcceptSkewBasePlaneTouchAfterABlockedRequest()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        Fixed64 scale = Fixed64.FromFraction(1, 256);
        Fixed64 height = (Fixed64)220 * scale;
        Fixed64 radius = (Fixed64)110 * scale;
        var bumper = CompoundColliderPart.Cone(radius, height, offset);
        var obstacle = new LSConeCollider(ColliderShapeDefinition.Cone(height, radius));
        Fixed64 q = Fixed64.FromRaw(960_383_883L);
        var tilt = new FixedQuaternion(-q, -3 * q, -q, 3 * q);
        Vector3d touching = offset + new Vector3d(219, -198, 55) * scale;
        var target = scene.CreateBody(obstacle, touching + Vector3d.Up * Fixed64.MinIncrement,
            tilt, immovable: true);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        target.Body.SetPosition(touching);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
    }

    [Fact]
    public void AddCone_ShouldSeparateOpposedBaseTouchFromPenetration()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        var bumper = CompoundColliderPart.Cone(Fixed64.Half, Fixed64.One, offset);
        var obstacle = new LSConeCollider(bumper.Shape);
        var halfTurn = new FixedQuaternion(Fixed64.One, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero);
        Vector3d touch = offset - Vector3d.Up;
        var target = scene.CreateBody(obstacle, touch + Vector3d.Up * Fixed64.MinIncrement,
            halfTurn, immovable: true);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryAddCompoundPart(bumper, out var blocker, out var failure));
        Assert.Same(obstacle, blocker);
        Assert.Null(failure);

        target.Body.SetPosition(touch);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryAddCompoundPart(bumper, out blocker, out failure));
        Assert.Null(blocker);
        Assert.Null(failure);
    }

    [Fact]
    public void RemoveAt_ShouldKeepSurvivorsAndRebuildTheShiftedPartContact()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var middle = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Backward * (Fixed64)3);
        var tail = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Forward * (Fixed64)3);
        var actor = scene.CreateBody(
            new LSCompoundCollider(Chassis, middle, tail), Vector3d.Zero, FixedQuaternion.Identity);
        var obstacle = scene.CreateSphere(
            tail.LocalOffset + Vector3d.Forward * Fixed64.FromFraction(3, 4), immovable: true).Collider;
        LSCollider firstPart = actor.Collider.GetPartCollider(0);
        LSCollider tailPart = actor.Collider.GetPartCollider(2);
        int id = actor.Collider.Id;
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        var oldPair = Assert.IsType<CollisionPair>(scene.Context.Physics.GetCollisionPair(id, obstacle.Id));
        Assert.Same(actor.Collider, oldPair.ColliderA);
        Assert.Equal(3, Assert.Single(oldPair.Manifold).FeatureNamespaceA);

        var callbackError = new InvalidOperationException("compound contact exit");
        int exits = 0;
        LSCollider? observedTail = null;
        actor.Collider.OnContactExit += OnExit;

        actor.Body.RemoveCompoundPartAt(1, out var failure);
        actor.Collider.OnContactExit -= OnExit;
        Assert.Same(callbackError, failure);
        Assert.Equal(1, exits);
        Assert.Same(tailPart, observedTail);
        Assert.Equal(2, actor.Collider.PartCount);
        Assert.Equal(id, actor.Collider.Id);
        Assert.True(scene.Context.Physics.TryGetColliderById(id, out var registered));
        Assert.Same(actor.Collider, registered);
        Assert.Same(firstPart, actor.Collider.GetPartCollider(0));
        Assert.Same(tailPart, actor.Collider.GetPartCollider(1));
        Assert.False(oldPair.Active);
        Assert.False(actor.Collider.TryGetCollisionPair(obstacle.Id, out _));

        actor.Body.SetPosition(Vector3d.Zero);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        var rebuilt = Assert.IsType<CollisionPair>(scene.Context.Physics.GetCollisionPair(id, obstacle.Id));
        Assert.Equal(2, Assert.Single(rebuilt.Manifold).FeatureNamespaceA);
        Assert.Equal(1, exits);

        void OnExit(SolidBody other)
        {
            exits++;
            observedTail = actor.Collider.GetPartCollider(1);
            throw callbackError;
        }
    }

    [Fact]
    public void RemoveAt_ShouldClearOtherWarmStartsBeforeTheFirstExitCallback()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        var front = CompoundColliderPart.Sphere(Fixed64.Half, offset);
        var rear = CompoundColliderPart.Sphere(Fixed64.Half, -offset);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis, front, rear),
            Vector3d.Zero, FixedQuaternion.Identity);
        Vector3d obstaclePosition = offset + Vector3d.Forward * Fixed64.FromFraction(3, 4);
        var firstObstacle = scene.CreateSphere(obstaclePosition, immovable: true).Collider;
        var secondObstacle = scene.CreateSphere(-obstaclePosition, immovable: true).Collider;
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        int id = actor.Collider.Id;
        var first = Assert.IsType<CollisionPair>(scene.Context.Physics.GetCollisionPair(id, firstObstacle.Id));
        var second = Assert.IsType<CollisionPair>(scene.Context.Physics.GetCollisionPair(id, secondObstacle.Id));
        Assert.NotEmpty(first.Manifold);
        Assert.NotEmpty(second.Manifold);
        const ulong cachedContact = 7;
        first.StoreWarmStartImpulse(cachedContact, Vector3d.Forward, Fixed64.One, Fixed64.Half);
        second.StoreWarmStartImpulse(cachedContact, Vector3d.Backward, Fixed64.One, Fixed64.Half);
        bool sawPendingPair = false;
        bool sawOldImpulse = false;
        actor.Collider.OnContactExit += other =>
        {
            CollisionPair pending = first.Active ? first : second;
            if (!pending.Active)
                return;

            sawPendingPair = true;
            sawOldImpulse |= pending.TryGetWarmStartImpulse(cachedContact, out _);
        };

        actor.Body.RemoveCompoundPartAt(1, out var failure);

        Assert.Null(failure);
        Assert.True(sawPendingPair);
        Assert.False(sawOldImpulse);
    }

    [Fact]
    public void RemoveAt_ShouldRejectInvalidIndicesAndPreserveTheFinalPart()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentOutOfRangeException>(() => actor.Body.RemoveCompoundPartAt(-1, out _));
        Assert.Throws<ArgumentOutOfRangeException>(() => actor.Body.RemoveCompoundPartAt(1, out _));
        Assert.Throws<InvalidOperationException>(() => actor.Body.RemoveCompoundPartAt(0, out _));

        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    private static PhysicsScenarioBuilder CreateScene()
    {
        PhysicsScenarioBuilder scene = PhysicsScenarioBuilder.Create();
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        scene.Context.SetFrameRate(1);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        return scene;
    }

    private static CompoundColliderPart CreatePart(ColliderShapeDefinitionKind kind, Vector3d offset) => kind switch
    {
        ColliderShapeDefinitionKind.Sphere => CompoundColliderPart.Sphere(Fixed64.Half, offset),
        ColliderShapeDefinitionKind.Capsule => CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, offset),
        ColliderShapeDefinitionKind.Cuboid => CompoundColliderPart.Cuboid(Vector3d.One, offset),
        ColliderShapeDefinitionKind.Cylinder => CompoundColliderPart.Cylinder(Fixed64.Half, Fixed64.One, offset),
        ColliderShapeDefinitionKind.Cone => CompoundColliderPart.Cone(Fixed64.Half, Fixed64.One, offset),
        ColliderShapeDefinitionKind.ConvexMesh => new(MeshTestFixtures.CreateConvexCubeDefinition(), offset),
        _ => throw new ArgumentOutOfRangeException(nameof(kind))
    };
}
