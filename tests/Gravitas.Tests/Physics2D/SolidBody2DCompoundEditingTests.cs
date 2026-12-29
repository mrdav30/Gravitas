using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed class SolidBody2DCompoundEditingTests
{
    private static readonly CompoundColliderPart2D Chassis = CompoundColliderPart2D.Capsule(
        Fixed64.Half, Fixed64.Two, Vector2d.Zero);
    private static readonly CompoundColliderPart2D Extension = CompoundColliderPart2D.Circle(
        Fixed64.Half, Vector2d.Forward * Fixed64.Two);

    [Fact]
    public void ChangingMassAfterCompactionAndRegrowth_ShouldUseOnlyLiveParts()
    {
        using var editedContext = CreateContext();
        using var authoredContext = CreateContext();
        var heavy = CompoundColliderPart2D.Circle(Fixed64.Two, Vector2d.Right * (Fixed64)5);
        var edited = CreateBody(editedContext, new LSCompoundCollider2D(Chassis, heavy, Extension));
        var authored = CreateBody(authoredContext, new LSCompoundCollider2D(Chassis, Extension));

        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.TryRemoveCompoundPartAt(1).Status);
        CheckMass(Fixed64.Two);
        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.TryRemoveCompoundPartAt(1).Status);
        Assert.Equal(ColliderReconfigurationStatus.Applied, edited.TryAddCompoundPart(Extension).Status);
        CheckMass((Fixed64)3);

        void CheckMass(Fixed64 mass)
        {
            edited.Mass = authored.Mass = mass;
            Assert.Equal(authored.LocalCenterOfMassOffset, edited.LocalCenterOfMassOffset);
            Assert.Equal(authored.MomentOfInertia, edited.MomentOfInertia);
        }
    }

    [Fact]
    public void AppendAndRemove_ShouldPublishAuthoredGeometryMassAndPartitionMembership()
    {
        using var editedContext = CreateContext(scanEdge: 1);
        using var authoredContext = CreateContext();
        var compound = new LSCompoundCollider2D(Chassis);
        var authored = new LSCompoundCollider2D(Chassis, Extension);
        var body = CreateBody(editedContext, compound);
        var authoredBody = CreateBody(authoredContext, authored);
        var retainedChassis = compound.GetPartCollider(0);
        int colliderId = compound.Id;
        uint version = compound.RuntimeShapeVersion;
        var initialCenter = body.LocalCenterOfMassOffset;
        var initialMoment = body.MomentOfInertia;
        var before = editedContext.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.False(editedContext.Query2D.OverlapCircle(Extension.LocalOffset, Fixed64.Quarter, out _));
        body.Sleep();
        var append = body.TryAddCompoundPart(Extension);

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(default, append.Blocker);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(append.PartId, compound.GetPartIdAt(1));
        Assert.Equal(colliderId, compound.Id);
        Assert.Equal(version + 1, compound.RuntimeShapeVersion);
        Assert.Same(body, compound.Body);
        Assert.True(editedContext.Physics2D.TryGetColliderById(colliderId, out var registered));
        Assert.Same(compound, registered);
        Assert.Same(retainedChassis, compound.GetPartCollider(0));
        Assert.False(body.IsSleeping);
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(Fixed64.One, body.Mass);
        Assert.NotEqual(initialCenter, body.LocalCenterOfMassOffset);
        Assert.NotEqual(initialMoment, body.MomentOfInertia);
        Assert.Equal(authoredBody.LocalCenterOfMassOffset, body.LocalCenterOfMassOffset);
        Assert.Equal(authoredBody.MomentOfInertia, body.MomentOfInertia);
        Assert.Equal(authored.Bounds, compound.Bounds);
        Assert.NotEqual(before, editedContext.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));

        Assert.True(authoredContext.Query2D.OverlapCircle(Extension.LocalOffset, Fixed64.Quarter, out var expected));
        Assert.True(editedContext.Query2D.OverlapCircle(Extension.LocalOffset, Fixed64.Quarter, out var actual));
        Assert.Same(compound, actual.Collider);
        Assert.Equal(expected.Point, actual.Point);
        var expandedCoordinates = SerializationPartitionAssertions.CopyCoordinates(compound.PartitionCoordinates!);
        SerializationPartitionAssertions.Primary2DPartitionsShouldContain(editedContext, compound.PartitionCoordinates!, colliderId);

        var removal = body.TryRemoveCompoundPart(append.PartId);

        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(append.PartId, removal.PartId);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(colliderId, compound.Id);
        Assert.Same(retainedChassis, compound.GetPartCollider(0));
        Assert.Equal(1, compound.PartCount);
        Assert.Equal(initialCenter, body.LocalCenterOfMassOffset);
        Assert.Equal(initialMoment, body.MomentOfInertia);
        Assert.False(editedContext.Query2D.OverlapCircle(Extension.LocalOffset, Fixed64.Quarter, out _));
        Assert.True(SerializationPartitionAssertions.StalePrimary2DPartitionsShouldBeCleared(
            editedContext, expandedCoordinates, compound.PartitionCoordinates!, colliderId));
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void Append_ShouldReportOldestNativeBlockerAfterRegistryCompaction(PhysicsRuntimeMode mode)
    {
        using var context = CreateContext();
        context.Settings.RuntimeMode = mode;
        var body = CreateBody(context, new LSCompoundCollider2D(Chassis));
        var retired = new LSCircleCollider2D(Fixed64.Half);
        var oldest = new LSCircleCollider2D(Fixed64.Half);
        var newest = new LSCircleCollider2D(Fixed64.Half);
        RegisterObstacle(context, retired, Extension.LocalOffset);
        RegisterObstacle(context, oldest, Extension.LocalOffset);
        RegisterObstacle(context, newest, Extension.LocalOffset);
        retired.Deactivate(); // Moves newest ahead of oldest in dense storage.

        Assert.Same(oldest, body.TryAddCompoundPart(Extension).Blocker.Collider2D);
        oldest.Deactivate();
        Assert.Same(newest, body.TryAddCompoundPart(Extension).Blocker.Collider2D);
    }

    public static IEnumerable<object[]> ClearanceShapePairs()
    {
        ColliderShapeDefinition2DKind[] shapes =
        [
            ColliderShapeDefinition2DKind.Circle, ColliderShapeDefinition2DKind.Capsule,
            ColliderShapeDefinition2DKind.AABBox, ColliderShapeDefinition2DKind.ConvexPolygon,
        ];

        foreach (var source in shapes)
        foreach (var target in shapes)
        foreach (int signedGapRaw in new[] { -1, 0, 1 })
            yield return [source, target, signedGapRaw];
    }

    [Theory]
    [MemberData(nameof(ClearanceShapePairs))]
    public void Append_ShouldClassifyOneRawUnitGapAndPenetrationForEveryLeafPair(
        ColliderShapeDefinition2DKind sourceKind, ColliderShapeDefinition2DKind targetKind, int signedGapRaw)
    {
        using var context = CreateContext();
        var compound = new LSCompoundCollider2D(Chassis);
        var body = CreateBody(context, compound);
        Vector2d offset = Vector2d.Right * (Fixed64)3;
        var appended = new CompoundColliderPart2D(CreateLeaf(sourceKind), offset);
        var targetOffset = Vector2d.Right * (Fixed64.One + Fixed64.FromRaw(signedGapRaw));
        var obstacle = new LSCompoundCollider2D(new CompoundColliderPart2D(CreateLeaf(targetKind), targetOffset));
        RegisterObstacle(context, obstacle, offset);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        var coordinates = SerializationPartitionAssertions.CopyCoordinates(compound.PartitionCoordinates!);
        uint version = compound.RuntimeShapeVersion;

        // Each authored leaf contains its centerline and has a horizontal half-extent of 1/2.
        var append = body.TryAddCompoundPart(appended);

        Assert.Null(append.NotificationFailure);
        if (signedGapRaw < 0)
        {
            Assert.Equal(ColliderReconfigurationStatus.Blocked, append.Status);
            Assert.Same(obstacle, append.Blocker.Collider2D);
            Assert.Equal(default, append.PartId);
            Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
            Assert.Equal(coordinates, SerializationPartitionAssertions.CopyCoordinates(compound.PartitionCoordinates!));
            Assert.Equal(version, compound.RuntimeShapeVersion);
            Assert.Equal(1, compound.PartCount);
        }
        else
        {
            Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
            Assert.Equal(default, append.Blocker);
            Assert.Equal(2UL, append.PartId.Serial);
            Assert.Equal(append.PartId, compound.GetPartIdAt(1));
        }
    }

    [Fact]
    public void AppendedPart_ShouldMatchAuthoredCompoundCcdAndStopWhereTheChassisPasses()
    {
        using var editedContext = CreateContext(frameRate: 1);
        using var authoredContext = CreateContext(frameRate: 1);
        using var chassisContext = CreateContext(frameRate: 1);
        var edited = CreateFastMover(editedContext, new LSCompoundCollider2D(Chassis));
        var authored = CreateFastMover(authoredContext, new LSCompoundCollider2D(Chassis, Extension));
        var unchanged = CreateFastMover(chassisContext, new LSCompoundCollider2D(Chassis));

        var append = edited.TryAddCompoundPart(Extension);

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.NotificationFailure);
        StepFastMover(editedContext, edited);
        StepFastMover(authoredContext, authored);
        StepFastMover(chassisContext, unchanged);

        Assert.Equal(authored.Position, edited.Position);
        Assert.Equal(authored.Rotation, edited.Rotation);
        Assert.Equal(authored.LinearVelocity, edited.LinearVelocity);
        Assert.Equal(authored.AngularVelocity, edited.AngularVelocity);
        Assert.True(edited.Position.X < (Fixed64)5);
        Assert.True(unchanged.Position.X > (Fixed64)5);
    }

    [Fact]
    public void TransformedOwner_ShouldCheckClearanceAtTheAuthoredPartAndRejectUncommittedScale()
    {
        using var editedContext = CreateContext();
        using var authoredContext = CreateContext();
        var position = new Vector2d(3, -2);
        var rotation = Fixed64.Pi / (Fixed64)7;
        var scale = new Vector3d(2, 1, 3);
        var extension = CompoundColliderPart2D.Capsule(Fixed64.Half, Fixed64.Two, Extension.LocalOffset,
            Fixed64.Quarter, new Vector2d(1, 2));
        var edited = new LSCompoundCollider2D(Chassis) { LocalOffset = Vector2d.Right * Fixed64.Half };
        var authored = new LSCompoundCollider2D(Chassis, extension) { LocalOffset = edited.LocalOffset };
        var editedBody = CreateBody(editedContext, edited, position, rotation: rotation, scale: scale);
        var authoredBody = CreateBody(authoredContext, authored, position, rotation: rotation, scale: scale);
        var expected = authored.GetPartCollider(1);
        var obstacle = new LSCircleCollider2D(Fixed64.Half);
        var obstacleBody = CreateBody(editedContext, obstacle, expected.Center, PhysicsMobilityType.Static);
        editedBody.Agent.Transform.LocalScale = new Vector3d(3, 1, 2);

        Assert.Throws<InvalidOperationException>(() => editedBody.TryAddCompoundPart(extension));
        Assert.Equal(1, edited.PartCount);
        editedBody.Agent.Transform.LocalScale = scale;

        var blocked = editedBody.TryAddCompoundPart(extension);

        Assert.Equal(ColliderReconfigurationStatus.Blocked, blocked.Status);
        Assert.Same(obstacle, blocked.Blocker.Collider2D);
        obstacleBody.SetPosition(expected.Center + Vector2d.Right * (Fixed64)9);

        var append = editedBody.TryAddCompoundPart(extension);

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(expected.Center, edited.GetPartCollider(1).Center);
        Assert.Equal(expected.Rotation, edited.GetPartCollider(1).Rotation);
        Assert.Equal(authored.Bounds, edited.Bounds);
        Assert.Equal(authoredBody.LocalCenterOfMassOffset, editedBody.LocalCenterOfMassOffset);
        Assert.Equal(authoredBody.MomentOfInertia, editedBody.MomentOfInertia);
    }

    [Fact]
    public void RemovingContactingPart_ShouldInvalidateOtherPairsBeforeExitAndPreserveTheSurvivingId()
    {
        using var context = CreateContext();
        var rear = CompoundColliderPart2D.Circle(Fixed64.Half, -Extension.LocalOffset);
        var compound = new LSCompoundCollider2D(Chassis, Extension, rear);
        var body = CreateBody(context, compound);
        // Keep linear X mobility so the pair is discovered, while freezing
        // both response degrees of freedom for these planar-Y contacts.
        body.FreezeAxes = BodyFreezeAxes2D.PositionY | BodyFreezeAxes2D.Rotation;
        var frontObstacle = new LSCircleCollider2D(Fixed64.Half);
        var rearObstacle = new LSCircleCollider2D(Fixed64.Half);
        var offset = Extension.LocalOffset + Vector2d.Forward * Fixed64.FromFraction(3, 4);
        CreateBody(context, frontObstacle, offset, PhysicsMobilityType.Static);
        CreateBody(context, rearObstacle, -offset, PhysicsMobilityType.Static);
        Step(context);

        var frontPair = FindPair(compound, frontObstacle);
        var rearPair = FindPair(compound, rearObstacle);
        Assert.True(frontPair.Manifold.HasContact);
        Assert.True(rearPair.Manifold.HasContact);
        var removedId = compound.GetPartIdAt(1);
        var rearId = compound.GetPartIdAt(2);
        var rearChild = compound.GetPartCollider(2);
        ContactGroupKey warmStartGroup = default;
        const ulong cachedContact = 7;
        frontPair.StoreWarmStartImpulse(warmStartGroup, cachedContact, Fixed64.One, Fixed64.Half);
        rearPair.StoreWarmStartImpulse(warmStartGroup, cachedContact, Fixed64.One, Fixed64.Half);
        bool sawPendingPair = false;
        bool sawOldImpulse = false;
        var observed = (Count: 0, Id: default(CompoundPartId));
        var error = new InvalidOperationException("compound exit");
        int exits = 0;
        compound.OnContactExit += OnExit;

        var removal = body.TryRemoveCompoundPartAt(1);

        compound.OnContactExit -= OnExit;
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Equal(removedId, removal.PartId);
        Assert.Same(error, removal.NotificationFailure);
        Assert.Equal((2, rearId), observed);
        Assert.Equal(2, exits);
        Assert.True(sawPendingPair);
        Assert.False(sawOldImpulse);
        Assert.False(frontPair.IsColliding);
        Assert.False(rearPair.IsColliding);
        Assert.Same(rearChild, compound.GetPartCollider(1));
        Assert.True(compound.TryGetPartIndex(rearId, out int slot));
        Assert.Equal(1, slot);
        Assert.False(compound.TryGetPartIndex(removedId, out int missing));
        Assert.Equal(-1, missing);

        Step(context);
        Assert.True(FindPair(compound, rearObstacle).Manifold.HasContact);
        Assert.False(compound.TryGetCollisionPair(frontObstacle.Id, out _));
        Assert.False(frontObstacle.TryGetCollisionPair(compound.Id, out _));

        void OnExit(SolidBody2D other)
        {
            if (++exits != 1)
                return;

            observed = (compound.PartCount, compound.GetPartIdAt(1));
            var pending = frontPair.IsColliding ? frontPair : rearPair;
            sawPendingPair = pending.IsColliding;
            sawOldImpulse = pending.TryGetWarmStartImpulse(warmStartGroup, cachedContact, out _);
            throw error;
        }
    }

    [Fact]
    public void OrderedReplacementAndDirectEdits_ShouldUseOneIdentitySequence()
    {
        using var context = CreateContext();
        var compound = new LSCompoundCollider2D(Chassis, Chassis);
        var body = CreateBody(context, compound);
        var first = compound.GetPartIdAt(0);
        var second = compound.GetPartIdAt(1);
        var before = context.ComputeReplayHash();

        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryReconfigureCompoundParts(compound.Parts, out _, out _));
        Assert.Throws<ArgumentException>(() => body.TryReconfigureCompoundParts([], out _, out _));
        Assert.Throws<ArgumentException>(() =>
            body.TryReconfigureCompoundParts([Chassis, Chassis, Extension, Extension], out _, out _));
        CompoundColliderPart2D[] changedPrefixes =
        [
            Extension,
            new(Chassis.Shape, Chassis.LocalOffset, Fixed64.Half),
            new(Chassis.Shape, Chassis.LocalOffset, Chassis.LocalRotation, Vector2d.One * Fixed64.Two),
            new(Chassis.Shape, Chassis.LocalOffset, Chassis.LocalRotation, Chassis.LocalScale, PhysicsMaterial.Default),
            CompoundColliderPart2D.Circle(Fixed64.Half, Chassis.LocalOffset)
        ];
        foreach (var changed in changedPrefixes)
            Assert.Throws<ArgumentException>(() => body.TryReconfigureCompoundParts([changed, Chassis], out _, out _));
        Assert.Equal(before, context.ComputeReplayHash());
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            body.TryReconfigureCompoundParts([Chassis, Chassis, Extension], out _, out _));
        var retired = compound.GetPartIdAt(2);
        Assert.Equal(3UL, retired.Serial);
        Assert.Equal(ColliderReconfigurationStatus.Applied,
            body.TryReconfigureCompoundParts([Chassis, Chassis], out _, out _));

        Assert.Equal(first, body.TryRemoveCompoundPart(first).PartId);
        Assert.Equal(second, compound.GetPartIdAt(0));
        var retained = context.ComputeReplayHash();
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryRemoveCompoundPartAt(-1).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryRemoveCompoundPartAt(1).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryRemoveCompoundPartAt(0).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryRemoveCompoundPart(second).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryRemoveCompoundPart(retired).Status);
        Assert.Equal(retained, context.ComputeReplayHash());
        Assert.Throws<ArgumentOutOfRangeException>(() => compound.GetPartIdAt(1));

        var append = body.TryAddCompoundPart(Extension);

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Equal(retired.Serial + 1, append.PartId.Serial);
        Assert.Equal(second, compound.GetPartIdAt(0));

        var styled = CompoundColliderPart2D.Circle(Fixed64.Half, -Extension.LocalOffset, PhysicsMaterial.Default);
        Assert.Equal(ColliderReconfigurationStatus.Applied, body.TryAddCompoundPart(styled).Status);
        Assert.Equal(ColliderReconfigurationStatus.Unchanged, body.TryReconfigureCompoundParts(compound.Parts, out _, out _));
        var differentStyle = CompoundColliderPart2D.Circle(Fixed64.Half, styled.LocalOffset, PhysicsMaterial.Frictionless);
        Assert.Throws<ArgumentException>(() =>
            body.TryReconfigureCompoundParts([Chassis, Extension, differentStyle], out _, out _));
    }

    [Fact]
    public void EditsWithPlanarPhysicsDisabled_ShouldFailBeforeChangingMembership()
    {
        using var context = CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        var compound = new LSCompoundCollider2D(Chassis, Extension);
        var body = CreateBody(context, compound);
        var before = context.ComputeReplayHash();

        Assert.Throws<InvalidOperationException>(() => body.TryAddCompoundPart(Extension));
        Assert.Throws<InvalidOperationException>(() => body.TryRemoveCompoundPartAt(1));
        Assert.Equal(before, context.ComputeReplayHash());
        Assert.Equal(2, compound.PartCount);
    }

    [Fact]
    public void CompoundEdits_ShouldRequireARegisteredCompoundAtAFixedStepBoundary()
    {
        using var context = CreateContext();
        var primitive = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), new Vector2d(-8, 0));
        Assert.Throws<InvalidOperationException>(() => primitive.TryAddCompoundPart(Extension));
        var compound = new LSCompoundCollider2D(Chassis);
        var body = CreateBody(context, compound);
        Assert.ThrowsAny<ArgumentException>(() => body.TryAddCompoundPart(default));
        context.Simulate();

        Assert.Throws<InvalidOperationException>(() => body.TryAddCompoundPart(Extension));
        Assert.Equal(1, compound.PartCount);
        context.LateSimulate();
        body.Deactivate();
        Assert.Throws<InvalidOperationException>(() => body.TryRemoveCompoundPartAt(0));
    }

    private static SolidBody2D CreateFastMover(GravitasWorldContext context, LSCompoundCollider2D collider)
    {
        RegisterObstacle(context, new LSCircleCollider2D(Fixed64.Half), new Vector2d(5, 2));
        var body = CreateBody(context, collider);
        body.FreezeAxes = BodyFreezeAxes2D.Rotation;
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        return body;
    }

    private static ColliderShapeDefinition2D CreateLeaf(ColliderShapeDefinition2DKind kind) => kind switch
    {
        ColliderShapeDefinition2DKind.Circle => ColliderShapeDefinition2D.Circle(Fixed64.Half),
        ColliderShapeDefinition2DKind.Capsule => ColliderShapeDefinition2D.Capsule(Fixed64.Half, Fixed64.Two),
        ColliderShapeDefinition2DKind.AABBox => ColliderShapeDefinition2D.AABBox(Vector2d.One),
        ColliderShapeDefinition2DKind.ConvexPolygon => ColliderShapeDefinition2D.ConvexPolygon(
        [
            new(-Fixed64.Half, -Fixed64.Half), new(Fixed64.Half, -Fixed64.Half),
            new(Fixed64.Half, Fixed64.Half), new(-Fixed64.Half, Fixed64.Half)
        ]),
        _ => throw new ArgumentOutOfRangeException(nameof(kind))
    };

    private static void StepFastMover(GravitasWorldContext context, SolidBody2D body)
    {
        body.AddForce(Vector2d.Right * (Fixed64)8);
        Step(context);
    }

    private static SolidBody2D CreateBody(GravitasWorldContext context, LSCollider2D collider,
        Vector2d position = default, PhysicsMobilityType mobility = PhysicsMobilityType.Dynamic,
        Fixed64 rotation = default, Vector3d? scale = null)
    {
        var transform = new FixedTransform(new Vector3d(position.X, Fixed64.Zero, position.Y), FixedQuaternion.Identity,
            scale ?? Vector3d.One);
        var body = new SolidBody2D(new TestMatterAgent(context, transform), collider)
        {
            Mass = Fixed64.One,
            GravityScale = Fixed64.Zero
        };
        body.Initialize(position, rotation, mobility);
        return body;
    }

    private static void RegisterObstacle(GravitasWorldContext context, LSCollider2D collider, Vector2d position)
    {
        var transform = new FixedTransform(new Vector3d(position.X, Fixed64.Zero, position.Y), FixedQuaternion.Identity, Vector3d.One);
        collider.InitializeWithNoBody(new TestMatterAgent(context, transform));
    }

    private static CollisionPair2D FindPair(LSCollider2D first, LSCollider2D second)
    {
        if (!first.TryGetCollisionPair(second.Id, out var pair))
            second.TryGetCollisionPair(first.Id, out pair);
        return Assert.IsType<CollisionPair2D>(pair);
    }

    private static GravitasWorldContext CreateContext(int frameRate = 4, int scanEdge = 8)
    {
        var context = Physics2DTestWorld.CreateContext(frameRate, scanEdge: scanEdge);
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        return context;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
