using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyCompoundPartOperationTests
{
    private static readonly CompoundColliderPart Chassis = CompoundColliderPart.Capsule(
        Fixed64.Half, Fixed64.Two, Vector3d.Zero);

    [Fact]
    public void BothEdits_ShouldClearAndPublishOnlyWithinTheOwningDimension()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        GravitasWorldContext context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;

        Vector3d spatialOffset = Vector3d.Right * (Fixed64)3;
        Vector2d planarOffset = -Vector2d.Right * (Fixed64)3;
        var spatialPart = CompoundColliderPart.Sphere(Fixed64.Half, spatialOffset);
        var planarPart = CompoundColliderPart2D.Circle(Fixed64.Half, planarOffset);
        var spatial = scene.CreateBody(new LSCompoundCollider(Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var planar = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero));
        var planarBody = new SolidBody2D(new TestMatterAgent(context), planar) { Mass = Fixed64.One };
        planarBody.Initialize(Vector2d.Zero, Fixed64.Zero, PhysicsMobilityType.Dynamic);
        CompoundPartId spatialChassisId = spatial.Collider.GetPartIdAt(0);

        var spatialBlocker = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        var spatialCrossing = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        var spatialCrossingPosition = new Vector3d(planarOffset.X, Fixed64.Zero, planarOffset.Y);
        var planarCrossingPosition = new Vector2d(spatialOffset.X, spatialOffset.Z);
        scene.InitializeStaticCollider(spatialBlocker, spatialOffset);
        scene.InitializeStaticCollider(spatialCrossing, spatialCrossingPosition);
        LSCircleCollider2D planarBlocker = RegisterPlanarObstacle(planarOffset);
        LSCircleCollider2D planarCrossing = RegisterPlanarObstacle(planarCrossingPosition);

        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        var blockedSpatial = spatial.Body.TryAddCompoundPart(spatialPart);
        var blockedPlanar = planarBody.TryAddCompoundPart(planarPart);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, blockedSpatial.Status);
        Assert.Same(spatialBlocker, blockedSpatial.Blocker.Collider3D);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, blockedPlanar.Status);
        Assert.Same(planarBlocker, blockedPlanar.Blocker.Collider2D);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        // Each append still overlaps a registered collider in the other dimension.
        spatialBlocker.Deactivate();
        planarBlocker.Deactivate();
        Assert.False(context.Query3D.OverlapCircle(spatialOffset, Fixed64.Quarter, out _, PhysicsLayerMask.All));
        Assert.False(context.Query2D.OverlapCircle(planarOffset, Fixed64.Quarter, out _));
        Assert.True(context.Query3D.OverlapCircle(spatialCrossingPosition, Fixed64.Quarter, out var spatialCrossingHit,
            PhysicsLayerMask.All));
        Assert.Same(spatialCrossing, spatialCrossingHit.Collider);
        Assert.True(context.Query2D.OverlapCircle(planarCrossingPosition, Fixed64.Quarter, out var planarCrossingHit));
        Assert.Same(planarCrossing, planarCrossingHit.Collider);

        var appendedSpatial = spatial.Body.TryAddCompoundPart(spatialPart);
        var appendedPlanar = planarBody.TryAddCompoundPart(planarPart);
        Assert.Equal(ColliderReconfigurationStatus.Applied, appendedSpatial.Status);
        Assert.Equal(ColliderReconfigurationStatus.Applied, appendedPlanar.Status);
        Assert.Null(appendedSpatial.NotificationFailure);
        Assert.Null(appendedPlanar.NotificationFailure);
        Assert.Equal(2UL, appendedSpatial.PartId.Serial);
        Assert.Equal(2UL, appendedPlanar.PartId.Serial);
        Assert.False(spatial.Collider.IsMixedPartitioned);
        Assert.False(planar.IsMixedPartitioned);
        Assert.True(context.Query3D.OverlapCircle(spatialOffset, Fixed64.Quarter, out var spatialHit, PhysicsLayerMask.All));
        Assert.Same(spatial.Collider, spatialHit.Collider);
        Assert.True(context.Query2D.OverlapCircle(planarOffset, Fixed64.Quarter, out var planarHit));
        Assert.Same(planar, planarHit.Collider);

        var nativeSpatialPosition = spatialOffset + Vector3d.Right * Fixed64.FromFraction(3, 4);
        var nativePlanarPosition = planarOffset - Vector2d.Right * Fixed64.FromFraction(3, 4);
        scene.InitializeStaticCollider(spatialBlocker, nativeSpatialPosition);
        LSCircleCollider2D nativePlanar = RegisterPlanarObstacle(nativePlanarPosition);
        context.Simulate();
        context.LateSimulate();
        Assert.True(spatial.Collider.TryGetCollisionPair(spatialBlocker.Id, out var spatialPair)
            || spatialBlocker.TryGetCollisionPair(spatial.Collider.Id, out spatialPair));
        Assert.True(planar.TryGetCollisionPair(nativePlanar.Id, out var planarPair)
            || nativePlanar.TryGetCollisionPair(planar.Id, out planarPair));
        Assert.True(spatialPair!.Manifold.HasContact);
        Assert.True(planarPair!.Manifold.HasContact);

        Assert.Equal(ColliderReconfigurationStatus.Applied, spatial.Body.TryRemoveCompoundPart(spatialChassisId).Status);
        Assert.Equal(ColliderReconfigurationStatus.Applied, planarBody.TryRemoveCompoundPartAt(0).Status);
        Assert.False(spatial.Collider.TryGetCollisionPair(spatialBlocker.Id, out _));
        Assert.False(spatialBlocker.TryGetCollisionPair(spatial.Collider.Id, out _));
        Assert.False(planar.TryGetCollisionPair(nativePlanar.Id, out _));
        Assert.False(nativePlanar.TryGetCollisionPair(planar.Id, out _));
        Assert.False(context.Query3D.OverlapCircle(Vector3d.Zero, Fixed64.Quarter, out _, PhysicsLayerMask.All));
        Assert.False(context.Query2D.OverlapCircle(Vector2d.Zero, Fixed64.Quarter, out _));
        Assert.Equal(appendedSpatial.PartId, spatial.Collider.GetPartIdAt(0));
        Assert.Equal(appendedPlanar.PartId, planar.GetPartIdAt(0));

        LSCircleCollider2D RegisterPlanarObstacle(Vector2d position)
        {
            var collider = new LSCircleCollider2D(Fixed64.Half);
            var transform = new FixedTransform(
                new Vector3d(position.X, Fixed64.Zero, position.Y), FixedQuaternion.Identity, Vector3d.One);
            collider.InitializeWithNoBody(new TestMatterAgent(context, transform));
            return collider;
        }
    }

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
        CompoundPartId chassisId = actor.Collider.GetPartIdAt(0);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Equal(default, append.PartId);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        obstacle.Position = tangent;
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(2, actor.Collider.PartCount);
        Assert.Equal(chassisId, actor.Collider.GetPartIdAt(0));
        Assert.Equal(authored.Collider.GetPartIdAt(1), append.PartId);
        Assert.Equal(append.PartId, actor.Collider.GetPartIdAt(1));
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

        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        obstacle.Position = tangent;
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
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
        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        obstacle.Position = tangent;
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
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

        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        obstacleBody.SetPosition(touch);
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);

        var removal = actor.Body.TryRemoveCompoundPartAt(1);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(append.PartId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        obstacleBody.SetPosition(touch + Vector3d.Forward * Fixed64.MinIncrement);
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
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

        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        target.Body.SetPosition(touching);
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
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

        var append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
        Assert.Same(obstacle, append.Blocker.Collider3D);
        Assert.Null(append.NotificationFailure);

        target.Body.SetPosition(touch);
        append = actor.Body.TryAddCompoundPart(bumper);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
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
        CompoundPartId firstId = actor.Collider.GetPartIdAt(0);
        CompoundPartId middleId = actor.Collider.GetPartIdAt(1);
        CompoundPartId tailId = actor.Collider.GetPartIdAt(2);
        int id = actor.Collider.Id;
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        var oldPair = Assert.IsType<CollisionPair>(scene.Context.Physics.GetCollisionPair(id, obstacle.Id));
        Assert.Same(actor.Collider, oldPair.ColliderA);
        Assert.Equal(3, Assert.Single(oldPair.Manifold).FeatureNamespaceA);

        var callbackError = new InvalidOperationException("compound contact exit");
        int exits = 0;
        LSCollider? observedTail = null;
        CompoundPartId observedTailId = default;
        actor.Collider.OnContactExit += OnExit;

        var removal = actor.Body.TryRemoveCompoundPartAt(1);
        actor.Collider.OnContactExit -= OnExit;
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(middleId, removal.PartId);
        Assert.Equal(default, removal.Blocker);
        Assert.Same(callbackError, removal.NotificationFailure);
        Assert.Equal(1, exits);
        Assert.Same(tailPart, observedTail);
        Assert.Equal(tailId, observedTailId);
        Assert.Equal(2, actor.Collider.PartCount);
        Assert.Equal(firstId, actor.Collider.GetPartIdAt(0));
        Assert.True(actor.Collider.TryGetPartIndex(tailId, out int tailIndex));
        Assert.Equal(1, tailIndex);
        Assert.False(actor.Collider.TryGetPartIndex(middleId, out int removedIndex));
        Assert.Equal(-1, removedIndex);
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
            observedTailId = actor.Collider.GetPartIdAt(1);
            throw callbackError;
        }
    }

    [Fact]
    public void PartIds_ShouldKeepDuplicatePartsDistinctAcrossMembershipApis()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var collider = new LSCompoundCollider(Chassis, Chassis);
        var actor = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity);
        CompoundPartId firstId = collider.GetPartIdAt(0);
        CompoundPartId secondId = collider.GetPartIdAt(1);
        Assert.Equal(1UL, firstId.Serial);
        Assert.Equal(2UL, secondId.Serial);
        var savedSecondId = new CompoundPartId(secondId.Serial);
        Assert.True(savedSecondId == secondId);
        Assert.True(savedSecondId != firstId);
        Assert.True(savedSecondId.Equals((object)secondId));
        Assert.False(savedSecondId.Equals((object)secondId.Serial));
        Assert.Equal(secondId.GetHashCode(), savedSecondId.GetHashCode());
        var extension = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Forward * (Fixed64)3);

        Assert.Equal(ColliderReconfigurationStatus.Unchanged,
            actor.Body.TryReconfigureCompoundParts(collider.Parts, out _, out _));
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts([Chassis, Chassis, extension], out _, out _));
        CompoundPartId thirdId = collider.GetPartIdAt(2);
        Assert.Equal(3UL, thirdId.Serial);

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts([Chassis, Chassis], out _, out _));
        Assert.False(collider.TryGetPartIndex(thirdId, out _));
        var fourthAppend = actor.Body.TryAddCompoundPart(extension);
        Assert.Equal(ColliderReconfigurationStatus.Applied, fourthAppend.Status);
        CompoundPartId fourthId = fourthAppend.PartId;
        Assert.Equal(4UL, fourthId.Serial);
        Assert.Equal(fourthId, collider.GetPartIdAt(2));

        var removal = actor.Body.TryRemoveCompoundPart(firstId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(firstId, removal.PartId);
        Assert.Equal(default, removal.Blocker);
        Assert.Null(removal.NotificationFailure);
        Assert.True(collider.TryGetPartIndex(savedSecondId, out int secondIndex));
        Assert.Equal(0, secondIndex);
        Assert.Equal(secondId, collider.GetPartIdAt(0));
        Assert.Equal(fourthId, collider.GetPartIdAt(1));
        removal = actor.Body.TryRemoveCompoundPart(firstId);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, removal.Status);
        Assert.Equal(default, removal.PartId);
        Assert.Equal(default, removal.Blocker);
        Assert.Null(removal.NotificationFailure);
        removal = actor.Body.TryRemoveCompoundPart(fourthId);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(fourthId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(1, collider.PartCount);
        Assert.Equal(secondId, collider.GetPartIdAt(0));

        actor.Body.Deactivate();
        Assert.Throws<InvalidOperationException>(() => actor.Body.TryRemoveCompoundPart(secondId));
        actor.Body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        Assert.Equal(secondId, collider.GetPartIdAt(0));
        var append = actor.Body.TryAddCompoundPart(extension);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(5UL, append.PartId.Serial);
        Assert.Equal(append.PartId, collider.GetPartIdAt(1));
    }

    [Fact]
    public void Add_ShouldReturnTheCommittedIdWhenAnExitRemovesTheNewPartAndThrows()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Forward * (Fixed64)3;
        var front = CompoundColliderPart.Sphere(Fixed64.Half, offset);
        var rear = CompoundColliderPart.Sphere(Fixed64.Half, -offset);
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis, front),
            Vector3d.Zero, FixedQuaternion.Identity);
        LSCollider obstacle = scene.CreateSphere(offset + Vector3d.Forward * Fixed64.FromFraction(3, 4),
            immovable: true).Collider;
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        Assert.True(actor.Collider.TryGetCollisionPair(obstacle.Id, out _));

        CompoundPartId observed = default;
        CompoundPartEditResult nestedRemoval = default;
        var callbackError = new InvalidOperationException("Exit callback failed after removing the part.");
        actor.Collider.OnContactExit += OnExit;
        var append = actor.Body.TryAddCompoundPart(rear);

        Assert.Equal(ColliderReconfigurationStatus.Applied, nestedRemoval.Status);
        Assert.Equal(observed, nestedRemoval.PartId);
        Assert.Null(nestedRemoval.NotificationFailure);
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Same(callbackError, append.NotificationFailure);
        Assert.Equal(2, actor.Collider.PartCount);
        Assert.NotEqual(default, observed);
        Assert.Equal(observed, append.PartId);
        Assert.False(actor.Collider.TryGetPartIndex(append.PartId, out _));

        var retry = actor.Body.TryAddCompoundPart(rear);
        Assert.Equal(ColliderReconfigurationStatus.Applied, retry.Status);
        Assert.Equal(default, retry.Blocker);
        Assert.Null(retry.NotificationFailure);
        Assert.Equal(append.PartId.Serial + 1, retry.PartId.Serial);
        Assert.Equal(retry.PartId, actor.Collider.GetPartIdAt(2));

        void OnExit(SolidBody other)
        {
            actor.Collider.OnContactExit -= OnExit;
            observed = actor.Collider.GetPartIdAt(2);
            nestedRemoval = actor.Body.TryRemoveCompoundPart(observed);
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

        var removal = actor.Body.TryRemoveCompoundPartAt(1);

        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Null(removal.NotificationFailure);
        Assert.True(sawPendingPair);
        Assert.False(sawOldImpulse);
    }

    [Fact]
    public void RemoveAt_ShouldRejectInvalidIndicesAndPreserveTheFinalPart()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Chassis, Chassis), Vector3d.Zero, FixedQuaternion.Identity);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        CompoundPartId lastId = actor.Collider.GetPartIdAt(0);
        CompoundPartId removedId = actor.Collider.GetPartIdAt(1);

        Assert.Equal(ColliderReconfigurationStatus.Unchanged, actor.Body.TryRemoveCompoundPartAt(-1).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, actor.Body.TryRemoveCompoundPartAt(2).Status);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        var removal = actor.Body.TryRemoveCompoundPartAt(1);
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(removedId, removal.PartId);
        before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentOutOfRangeException>(() => actor.Collider.GetPartIdAt(1));
        CompoundPartEditResult[] declined =
        [
            actor.Body.TryRemoveCompoundPartAt(0),
            actor.Body.TryRemoveCompoundPart(lastId),
            actor.Body.TryRemoveCompoundPart(default),
        ];
        Assert.All(declined, result =>
        {
            Assert.Equal(ColliderReconfigurationStatus.Unchanged, result.Status);
            Assert.Equal(default, result.PartId);
            Assert.Equal(default, result.Blocker);
            Assert.Null(result.NotificationFailure);
        });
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
