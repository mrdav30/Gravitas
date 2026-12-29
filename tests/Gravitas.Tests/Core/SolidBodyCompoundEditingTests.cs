using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class SolidBodyCompoundEditingTests
{
    private static readonly CompoundColliderPart Core = CompoundColliderPart.Capsule(
        Fixed64.Half, Fixed64.Two, Vector3d.Zero);
    private static readonly CompoundColliderPart Extension = CompoundColliderPart.Sphere(
        Fixed64.Half, Vector3d.Forward * Fixed64.Two);
    private static readonly CompoundColliderPart[] WithExtension = [Core, Extension];

    [Fact]
    public void ChangingMassAfterCompactionAndRegrowth_ShouldUseOnlyLiveParts()
    {
        using var editedScene = CreateScene();
        using var authoredScene = CreateScene();
        var heavy = CompoundColliderPart.Sphere(Fixed64.Two, Vector3d.Right * (Fixed64)5);
        var edited = editedScene.CreateBody(
            new LSCompoundCollider(Core, heavy, Extension), Vector3d.Zero, FixedQuaternion.Identity);
        var authored = authoredScene.CreateBody(
            new LSCompoundCollider(Core, Extension), Vector3d.Zero, FixedQuaternion.Identity);

        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.Body.TryRemoveCompoundPartAt(1).Status);
        CheckMass(Fixed64.Two);
        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.Body.TryRemoveCompoundPartAt(1).Status);
        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.Body.TryAddCompoundPart(Extension).Status);
        CheckMass((Fixed64)3);

        void CheckMass(Fixed64 mass)
        {
            edited.Body.Mass = authored.Body.Mass = mass;
            Assert.Equal(authored.Body.LocalCenterOfMassOffset, edited.Body.LocalCenterOfMassOffset);
            Assert.Equal(authored.Body.InverseInertiaTensor, edited.Body.InverseInertiaTensor);
        }
    }

    [Fact]
    public void Append_ShouldPublishTheSameShapeAndMassPropertiesAsAnAuthoredCompound()
    {
        using PhysicsScenarioBuilder editedScene = CreateScene(scanEdge: 1);
        using PhysicsScenarioBuilder authoredScene = CreateScene();
        var edited = editedScene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var authored = authoredScene.CreateBody(
            new LSCompoundCollider(Core, Extension), Vector3d.Zero, FixedQuaternion.Identity);
        int registration = edited.Collider.Id;
        LSCollider retainedCore = edited.Collider.GetPartCollider(0);
        var initialCenter = edited.Body.LocalCenterOfMassOffset;
        var initialInertia = edited.Body.InverseInertiaTensor;
        uint initialShapeVersion = edited.Collider.RuntimeShapeVersion;

        Assert.False(RaycastExtension(editedScene.Context, out _));
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts(WithExtension, out var blocker, out var failure));

        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Equal(registration, edited.Collider.Id);
        Assert.Equal(1, editedScene.Context.Physics.ColliderCount);
        Assert.True(editedScene.Context.Physics.TryGetColliderById(registration, out var registered));
        Assert.Same(edited.Collider, registered);
        Assert.Same(edited.Body, edited.Collider.Body);
        Assert.Same(retainedCore, edited.Collider.GetPartCollider(0));
        Assert.Equal(Extension.Shape, edited.Collider.Parts[1].Shape);
        Assert.Equal(initialShapeVersion + 1, edited.Collider.RuntimeShapeVersion);
        Assert.Equal(Vector3d.Zero, edited.Body.Position3d);
        Assert.Equal(Fixed64.One, edited.Body.Mass);
        Assert.NotEqual(initialCenter, edited.Body.LocalCenterOfMassOffset);
        Assert.NotEqual(initialInertia, edited.Body.InverseInertiaTensor);
        Assert.Equal(authored.Body.LocalCenterOfMassOffset, edited.Body.LocalCenterOfMassOffset);
        Assert.Equal(authored.Body.InverseInertiaTensor, edited.Body.InverseInertiaTensor);
        Assert.Equal(authored.Collider.BoundsMin, edited.Collider.BoundsMin);
        Assert.Equal(authored.Collider.BoundsMax, edited.Collider.BoundsMax);
        Assert.True(RaycastExtension(authoredScene.Context, out var expected));
        Assert.True(RaycastExtension(editedScene.Context, out var actual));
        Assert.Same(edited.Collider, actual.Collider);
        Assert.Equal(expected.Point, actual.Point);
        Assert.Equal(expected.Distance, actual.Distance);

        var expandedCoordinates = SerializationPartitionAssertions.CopyCoordinates(edited.Collider.PartitionCoordinates!);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts([Core], out blocker, out failure));

        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Equal(registration, edited.Collider.Id);
        Assert.Same(retainedCore, edited.Collider.GetPartCollider(0));
        Assert.Equal(1, edited.Collider.PartCount);
        Assert.Equal(initialCenter, edited.Body.LocalCenterOfMassOffset);
        Assert.Equal(initialInertia, edited.Body.InverseInertiaTensor);
        Assert.False(RaycastExtension(editedScene.Context, out _));
        Assert.True(SerializationPartitionAssertions.StalePrimary3DPartitionsShouldBeCleared(
            editedScene.Context, expandedCoordinates, edited.Collider.PartitionCoordinates!, registration));
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void Append_ShouldReportOldestNativeBlockerAfterRegistryCompaction(PhysicsRuntimeMode mode)
    {
        using var scene = CreateScene();
        scene.Context.Settings.RuntimeMode = mode;
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var retired = scene.CreateStaticSphere(Extension.LocalOffset);
        var oldest = scene.CreateStaticSphere(Extension.LocalOffset);
        var newest = scene.CreateStaticSphere(Extension.LocalOffset);
        retired.Deactivate(); // Moves newest ahead of oldest in dense storage.

        Assert.Same(oldest, actor.Body.TryAddCompoundPart(Extension).Blocker.Collider3D);
        oldest.Deactivate();
        Assert.Same(newest, actor.Body.TryAddCompoundPart(Extension).Blocker.Collider3D);
    }

    [Fact]
    public void Append_ShouldRollBackOnPenetrationAndAllowExactTouch()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var obstacle = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        scene.InitializeStaticCollider(obstacle, Extension.LocalOffset);
        var snapshot = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        var coordinates = SerializationPartitionAssertions.CopyCoordinates(actor.Collider.PartitionCoordinates!);
        var bounds = (actor.Collider.BoundsMin, actor.Collider.BoundsMax);
        var massState = (actor.Body.Mass, actor.Body.LocalCenterOfMassOffset, actor.Body.InverseInertiaTensor);
        uint version = actor.Collider.RuntimeShapeVersion;

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            actor.Body.TryReconfigureCompoundParts(WithExtension, out var blocker, out var failure));

        Assert.Same(obstacle, blocker.Collider3D);
        Assert.Null(failure);
        Assert.Equal(snapshot, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Assert.Equal(coordinates, SerializationPartitionAssertions.CopyCoordinates(actor.Collider.PartitionCoordinates!));
        Assert.Equal(bounds, (actor.Collider.BoundsMin, actor.Collider.BoundsMax));
        Assert.Equal(massState, (actor.Body.Mass, actor.Body.LocalCenterOfMassOffset, actor.Body.InverseInertiaTensor));
        Assert.Equal(version, actor.Collider.RuntimeShapeVersion);
        Assert.Equal(1, actor.Collider.PartCount);

        obstacle.Position = Extension.LocalOffset + Vector3d.Forward;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts(WithExtension, out blocker, out failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Equal(2, actor.Collider.PartCount);
    }

    [Fact]
    public void Append_ShouldRejectCombinedReachBeforeCheckingTheBlocker()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        Vector3d offset = Vector3d.Right * (Fixed64)2048;
        var actor = scene.CreateBody(
            new LSCompoundCollider(Core) { LocalOffset = offset }, Vector3d.Zero, FixedQuaternion.Identity);
        var distantPart = CompoundColliderPart.Sphere(Fixed64.Half, offset);
        scene.CreateStaticSphere(offset + offset);
        var before = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentException>(
            () => actor.Body.TryReconfigureCompoundParts([Core, distantPart], out _, out _));

        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(before, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    [Fact]
    public void Append_ShouldCheckClearanceAtTheAuthoredSphereCenterOfATransformedCompound()
    {
        using PhysicsScenarioBuilder editedScene = CreateScene();
        using PhysicsScenarioBuilder authoredScene = CreateScene();
        var position = new Vector3d(3, 1, -1);
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.HalfPi);
        var offset = Vector3d.Up * Fixed64.Half;
        var scale = new Vector3d(2, 3, 1);
        var edited = editedScene.CreateBody(
            new LSCompoundCollider(Core) { LocalOffset = offset, Material = PhysicsMaterial.Bouncy },
            position, rotation);
        var authored = authoredScene.CreateBody(
            new LSCompoundCollider(Core, Extension) { LocalOffset = offset, Material = PhysicsMaterial.Bouncy },
            position, rotation);
        edited.Body.Agent.Transform.LocalScale = authored.Body.Agent.Transform.LocalScale = scale;
        edited.Collider.Simulate();
        authored.Collider.Simulate();
        var expectedPart = authored.Collider.GetPartCollider(1);
        var obstruction = editedScene.CreateStaticSphere(expectedPart.Center);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            edited.Body.TryReconfigureCompoundParts(WithExtension, out var blocker, out var failure));
        Assert.Same(obstruction, blocker.Collider3D);
        Assert.Null(failure);

        obstruction.Position = expectedPart.Center + Vector3d.Up * (Fixed64)8;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts(WithExtension, out blocker, out failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        var actualPart = edited.Collider.GetPartCollider(1);
        Assert.Equal(expectedPart.Center, actualPart.Center);
        Assert.Equal(PhysicsMaterial.Bouncy, actualPart.Material);
        Assert.Equal(authored.Collider.Bounds, edited.Collider.Bounds);
        Assert.Equal(authored.Body.InverseInertiaTensor, edited.Body.InverseInertiaTensor);
    }

    [Fact]
    public void AppendedPart_ShouldMatchAuthoredCompoundCcdAndStopWhereTheOriginalShapePasses()
    {
        using PhysicsScenarioBuilder editedScene = CreateScene();
        using PhysicsScenarioBuilder authoredScene = CreateScene();
        using PhysicsScenarioBuilder originalScene = CreateScene();
        var edited = CreateFastMover(editedScene, new LSCompoundCollider(Core));
        var authored = CreateFastMover(authoredScene, new LSCompoundCollider(Core, Extension));
        var original = CreateFastMover(originalScene, new LSCompoundCollider(Core));
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts(WithExtension, out var blocker, out var failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);

        StepFastMover(editedScene.Context, edited.Body);
        StepFastMover(authoredScene.Context, authored.Body);
        StepFastMover(originalScene.Context, original.Body);

        Assert.Equal(authored.Body.Position3d, edited.Body.Position3d);
        Assert.Equal(authored.Body.LinearVelocity, edited.Body.LinearVelocity);
        Assert.Equal(authored.Body.AngularVelocity, edited.Body.AngularVelocity);
        Assert.True(edited.Body.Position3d.X <= -Fixed64.Half);
        Assert.Equal(Fixed64.Zero, edited.Body.LinearVelocity.X);
        Assert.True(original.Body.Position3d.X > Fixed64.Two);
        Assert.Equal((Fixed64)8, original.Body.LinearVelocity.X);
    }

    [Fact]
    public void RemoveContactingPart_ShouldPublishBeforeReportingExitFailure()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
        var obstacle = scene.CreateBody(
            new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half)),
            Extension.LocalOffset + Vector3d.Forward * Fixed64.FromFraction(3, 4),
            FixedQuaternion.Identity,
            immovable: true);
        int entered = 0;
        actor.Collider.OnContactEnter += other =>
        {
            Assert.Same(obstacle.Body, other);
            entered++;
        };
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.Equal(1, entered);
        int colliderId = actor.Collider.Id;
        CollisionPair pair = Assert.IsType<CollisionPair>(
            scene.Context.Physics.GetCollisionPair(colliderId, obstacle.Collider.Id));
        var callbackError = new InvalidOperationException("compound part contact exit");
        int exits = 0;
        var observed = (PartCount: 0, ColliderId: -1, Hit: true);
        actor.Collider.OnContactExit += other =>
        {
            exits++;
            observed = (actor.Collider.PartCount, actor.Collider.Id, RaycastExtension(scene.Context, out _));
            throw callbackError;
        };

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts([Core], out var blocker, out var failure));

        Assert.Equal(default, blocker);
        Assert.Same(callbackError, failure);
        Assert.Equal(1, exits);
        Assert.Equal((1, colliderId, false), observed);
        Assert.False(pair.Active);
        Assert.Null(scene.Context.Physics.GetCollisionPair(colliderId, obstacle.Collider.Id));
    }

    [Fact]
    public void EditDuringExit_ShouldKeepTheNestedEditAndRetireEachPairOnce()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        for (int i = 0; i < 2; i++)
            scene.CreateStaticSphere(Vector3d.Zero).IsTrigger = true;
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        Assert.Equal(2, actor.Collider.CollisionPairCount);
        uint initialVersion = actor.Collider.RuntimeShapeVersion;

        int exits = 0;
        actor.Collider.OnTriggerExit += _ =>
        {
            if (++exits != 1)
                return;
            Assert.Equal(2, actor.Collider.PartCount);
            Assert.Equal(ColliderReconfigurationStatus.Applied,
                actor.Body.TryReconfigureCompoundParts([Core], out var nestedBlocker, out var nestedFailure));
            Assert.Equal(default, nestedBlocker);
            Assert.Null(nestedFailure);
        };

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts(WithExtension, out var blocker, out var failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Equal(2, exits);
        Assert.Equal(0, actor.Collider.CollisionPairCount);
        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(initialVersion + 2, actor.Collider.RuntimeShapeVersion);
        Assert.False(RaycastExtension(scene.Context, out _));
    }

    [Fact]
    public void Edit_ShouldKeepExplicitCenterOfMassAndAuthoredRootDimensions()
    {
        using PhysicsScenarioBuilder editedScene = CreateScene();
        using PhysicsScenarioBuilder authoredScene = CreateScene();
        var radius = Fixed64.FromFraction(3, 4);
        var size = new Vector3d(2, 3, 4);
        var edited = editedScene.CreateBody(
            new LSCompoundCollider(Core) { Radius = radius, Size = size },
            Vector3d.Zero, FixedQuaternion.Identity);
        var authored = authoredScene.CreateBody(
            new LSCompoundCollider(Core, Extension) { Radius = radius, Size = size },
            Vector3d.Zero, FixedQuaternion.Identity);
        var center = Vector3d.Left * Fixed64.Quarter;
        edited.Body.LocalCenterOfMassOffset = center;
        authored.Body.LocalCenterOfMassOffset = center;
        edited.Body.AddLinearImpulse(Vector3d.Right);
        edited.Body.AddAngularImpulse(Vector3d.Up);
        var motion = (edited.Body.LinearVelocity, edited.Body.AngularVelocity);
        var originalInverseInertia = edited.Body.InverseInertiaTensor;

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts(WithExtension, out _, out var failure));
        Assert.Null(failure);
        Assert.Equal(center, edited.Body.LocalCenterOfMassOffset);
        Assert.Equal(authored.Body.InverseInertiaTensor, edited.Body.InverseInertiaTensor);
        Assert.Equal(motion, (edited.Body.LinearVelocity, edited.Body.AngularVelocity));
        Assert.Equal(radius, edited.Collider.Radius);
        Assert.Equal(size, edited.Collider.Size);

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts([Core], out _, out failure));

        Assert.Null(failure);
        Assert.Equal(center, edited.Body.LocalCenterOfMassOffset);
        Assert.Equal(originalInverseInertia, edited.Body.InverseInertiaTensor);
        Assert.Equal(motion, (edited.Body.LinearVelocity, edited.Body.AngularVelocity));
        Assert.Equal(radius, edited.Collider.Radius);
        Assert.Equal(size, edited.Collider.Size);
    }

    [Fact]
    public void Edit_ShouldRejectUnsupportedChangesAndAllowAnAuthoredNonSphereTailToBeRemoved()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var single = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var capsuleTail = scene.CreateBody(
            new LSCompoundCollider(Extension, Core), Vector3d.Right * (Fixed64)5, FixedQuaternion.Identity);
        var snapshot = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentException>(() => single.Body.TryReconfigureCompoundParts([], out _, out _));
        Assert.Throws<ArgumentException>(() => single.Body.TryReconfigureCompoundParts([Core, default], out _, out _));
        Assert.Throws<ArgumentException>(() => single.Body.TryReconfigureCompoundParts([Core, Extension, Extension], out _, out _));
        Assert.Throws<ArgumentException>(() => capsuleTail.Body.TryReconfigureCompoundParts([Core, Extension], out _, out _));

        Assert.Equal(snapshot, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Assert.Equal(1, single.Collider.PartCount);
        Assert.Equal(2, capsuleTail.Collider.PartCount);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            capsuleTail.Body.TryReconfigureCompoundParts([Extension], out var blocker, out var failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Equal(ColliderType.Sphere, capsuleTail.Collider.GetPartCollider(0).Shape);
    }

    [Fact]
    public void Edit_ShouldLeaveAnUnchangedListAloneAndRejectAnyChangeToRetainedDescriptors()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var coreWithMaterial = new CompoundColliderPart(
            Core.Shape, Core.LocalOffset, Core.LocalRotation, Core.LocalScale, PhysicsMaterial.Default);
        var actor = scene.CreateBody(new LSCompoundCollider(coreWithMaterial), Vector3d.Zero, FixedQuaternion.Identity);
        var snapshot = scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        uint version = actor.Collider.RuntimeShapeVersion;

        Assert.Equal(ColliderReconfigurationStatus.Unchanged,
            actor.Body.TryReconfigureCompoundParts([coreWithMaterial], out var blocker, out var failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);

        CompoundColliderPart[] changedDescriptors =
        [
            new(Extension.Shape, Core.LocalOffset, Core.LocalRotation, Core.LocalScale, PhysicsMaterial.Default),
            new(Core.Shape, Vector3d.Up),
            new(Core.Shape, Core.LocalOffset, FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.HalfPi)),
            new(Core.Shape, Core.LocalOffset, Core.LocalRotation, Vector3d.One * Fixed64.Two),
            Core,
            new(Core.Shape, Core.LocalOffset, Core.LocalRotation, Core.LocalScale, PhysicsMaterial.Frictionless)
        ];
        foreach (var descriptor in changedDescriptors)
            Assert.Throws<ArgumentException>(() => actor.Body.TryReconfigureCompoundParts([descriptor], out _, out _));

        Assert.Equal(version, actor.Collider.RuntimeShapeVersion);
        Assert.Equal(snapshot, scene.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    [Fact]
    public void Edit_ShouldRequireARegisteredCompoundBetweenFixedStepsInASupportedMode()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var compound = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var primitive = scene.CreateSphere(Vector3d.Right * (Fixed64)5);
        Assert.Throws<InvalidOperationException>(() => primitive.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));

        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        Assert.Throws<InvalidOperationException>(() => compound.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;

        scene.Context.Simulate();
        Assert.Throws<InvalidOperationException>(() => compound.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
        scene.Context.LateSimulate();
        Assert.Equal(1, compound.Collider.PartCount);

        compound.Body.Deactivate();
        Assert.Throws<InvalidOperationException>(() => compound.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
    }

    [Fact]
    public void Edit_ShouldRejectPendingHostScaleUntilItIsPublished()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        actor.Body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        var bounds = actor.Collider.Bounds;
        uint version = actor.Collider.RuntimeShapeVersion;

        Assert.Throws<InvalidOperationException>(() => actor.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
        Assert.Equal(1, actor.Collider.PartCount);
        Assert.Equal(bounds, actor.Collider.Bounds);
        Assert.Equal(version, actor.Collider.RuntimeShapeVersion);

        actor.Collider.Simulate();
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            actor.Body.TryReconfigureCompoundParts(WithExtension, out _, out var failure));
        Assert.Null(failure);
        Assert.Equal(2, actor.Collider.PartCount);
    }

    [Fact]
    public void Edit_ShouldRejectTheRetiringBodyDuringItsOwnExitCallback()
    {
        using PhysicsScenarioBuilder scene = CreateScene();
        var actor = scene.CreateBody(new LSCompoundCollider(Core), Vector3d.Zero, FixedQuaternion.Identity);
        var trigger = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half)) { IsTrigger = true };
        scene.InitializeStaticCollider(trigger, Vector3d.Zero);
        scene.Context.Simulate();
        scene.Context.LateSimulate();
        Exception? failure = null;
        actor.Collider.OnTriggerExit += other =>
        {
            Assert.Same(trigger, other);
            failure = Record.Exception(() => actor.Body.TryReconfigureCompoundParts(WithExtension, out _, out _));
        };

        actor.Body.Deactivate();

        Assert.IsType<InvalidOperationException>(failure);
        Assert.False(actor.Body.Active);
        Assert.Equal(1, actor.Collider.PartCount);
    }

    [Fact]
    public void Edit_ShouldRetainTheCommittedGeometryOfASurvivingConvexMesh()
    {
        using PhysicsScenarioBuilder editedScene = CreateScene();
        using PhysicsScenarioBuilder authoredScene = CreateScene();
        var mesh = new CompoundColliderPart(
            MeshTestFixtures.CreateConvexCubeDefinition(), Vector3d.Up * Fixed64.Half,
            FixedQuaternion.Identity, new Vector3d(2, 1, 1));
        var edited = editedScene.CreateBody(new LSCompoundCollider(mesh), Vector3d.Zero, FixedQuaternion.Identity);
        var authored = authoredScene.CreateBody(
            new LSCompoundCollider(mesh, Extension), Vector3d.Zero, FixedQuaternion.Identity);
        var originalLeaf = Assert.IsType<LSMeshCollider>(edited.Collider.GetPartCollider(0));
        int originalBvhBuilds = originalLeaf.Mesh.TriangleBvhBuildCount;
        var originalBounds = originalLeaf.Bounds;
        Physics3DHit original = RaycastMesh(editedScene.Context);
        var obstruction = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        editedScene.InitializeStaticCollider(obstruction, Extension.LocalOffset);

        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            edited.Body.TryReconfigureCompoundParts([mesh, Extension], out var blocker, out var failure));
        Assert.Same(obstruction, blocker.Collider3D);
        Assert.Null(failure);
        Assert.Same(originalLeaf, edited.Collider.GetPartCollider(0));
        Assert.Equal(originalBvhBuilds, originalLeaf.Mesh.TriangleBvhBuildCount);

        obstruction.Position = Extension.LocalOffset + Vector3d.Forward;
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts([mesh, Extension], out blocker, out failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Same(originalLeaf, edited.Collider.GetPartCollider(0));
        Assert.Equal(originalBvhBuilds, originalLeaf.Mesh.TriangleBvhBuildCount);
        Assert.Equal(originalBounds, originalLeaf.Bounds);
        Assert.Equal(authored.Collider.Bounds, edited.Collider.Bounds);
        Physics3DHit grown = RaycastMesh(editedScene.Context);
        Assert.Same(edited.Collider, grown.Collider);
        Assert.Equal(RaycastMesh(authoredScene.Context).Point, grown.Point);
        Assert.Equal(original.Point, grown.Point);

        Assert.Equal(ColliderReconfigurationStatus.Applied,
            edited.Body.TryReconfigureCompoundParts([mesh], out blocker, out failure));
        Assert.Equal(default, blocker);
        Assert.Null(failure);
        Assert.Same(originalLeaf, edited.Collider.GetPartCollider(0));
        Assert.Equal(originalBvhBuilds, originalLeaf.Mesh.TriangleBvhBuildCount);
        Assert.Equal(originalBounds, originalLeaf.Bounds);
        Assert.Equal(original.Point, RaycastMesh(editedScene.Context).Point);

        static Physics3DHit RaycastMesh(GravitasWorldContext context)
        {
            Assert.True(context.Query3D.Raycast(
                new Vector3d((Fixed64)(-3), Fixed64.Half, Fixed64.Zero), Vector3d.Right,
                (Fixed64)6, out Physics3DHit hit, PhysicsLayerMask.All));
            return hit;
        }
    }

    private static PhysicsScenarioBuilder CreateScene(int scanEdge = 8)
    {
        PhysicsScenarioBuilder scene = PhysicsScenarioBuilder.Create(scanEdge);
        scene.Context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        scene.Context.SetFrameRate(1);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        scene.Context.Environment.MinSpeed = Fixed64.Zero;
        scene.Context.Environment.MaxSpeed = (Fixed64)16;
        scene.Context.Environment.MaxFallSpeed = (Fixed64)16;
        return scene;
    }

    private static bool RaycastExtension(GravitasWorldContext context, out Physics3DHit hit) =>
        context.Query3D.Raycast(
            Extension.LocalOffset - Vector3d.Right * Fixed64.Two,
            Vector3d.Right,
            (Fixed64)4,
            out hit,
            PhysicsLayerMask.All);

    private static ScenarioBody<LSCompoundCollider> CreateFastMover(
        PhysicsScenarioBuilder scene, LSCompoundCollider collider)
    {
        var wall = new LSCuboidCollider
        {
            Size = new Vector3d(Fixed64.Quarter, Fixed64.Two, Fixed64.One)
        };
        scene.InitializeStaticCollider(wall, Extension.LocalOffset);
        var mover = scene.CreateBody(
            collider, Vector3d.Left * (Fixed64)4, FixedQuaternion.Identity, preventAngularForces: true);
        mover.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.Body.GroundedDistanceRay = Fixed64.Zero;
        mover.Body.GroundDownDistanceOnAir = Fixed64.Zero;
        return mover;
    }

    private static void StepFastMover(GravitasWorldContext context, SolidBody mover)
    {
        mover.AddLinearImpulse(Vector3d.Right * (Fixed64)8);
        context.Simulate();
        context.LateSimulate();
    }
}
