using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed class MixedColliderReconfigurationTests
{
    private static readonly PhysicsQueryBudget Budget = new(2, 32, 64);

    [Fact]
    public void ExplicitMixedEntryPointsRequireMixedAndConfirmUnchangedGeometryWithoutScanning()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = CreatePlanarBody(context, new LSCircleCollider2D(Fixed64.Half), Vector3d.Zero);
        var spatial = new SolidBody(CreateAgent(context, Vector3d.Zero), new LSSphereCollider());
        spatial.Initialize(Vector3d.Zero, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var planarShape = ColliderShapeDefinition2D.Circle(Fixed64.Half);
        var spatialShape = ColliderShapeDefinition.Sphere(spatial.Collider.Radius);
        var scratch = new PhysicsQueryScratch(0, 0);
        var noScan = new PhysicsQueryBudget(2, 0, 64);
        int published = 0;

        Check(PhysicsQueryExecutionStatus.UnsupportedRuntimeMode, null);
        published.Should().Be(0);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        Check(PhysicsQueryExecutionStatus.Completed, ColliderReconfigurationStatus.Unchanged);
        published.Should().Be(2);

        void Check(PhysicsQueryExecutionStatus expected, ColliderReconfigurationStatus? outcome)
        {
            planar.TryReconfigureColliderMixed(planarShape, Vector2d.Zero, Vector2d.Zero, noScan, scratch,
                out var result, out var blocker, out var failure, out var work, () => published++).Should().Be(expected);
            result.Should().Be(outcome);
            AssertNoBlocker(blocker);
            failure.Should().BeNull();
            work.Candidates.Should().Be(0);
            spatial.TryReconfigureColliderMixed(spatialShape, Vector3d.Zero, Vector3d.Zero, noScan, scratch,
                out result, out blocker, out failure, out work, () => published++).Should().Be(expected);
            result.Should().Be(outcome);
            AssertNoBlocker(blocker);
            failure.Should().BeNull();
            work.Candidates.Should().Be(0);
        }
    }

    [Theory]
    [InlineData(false, 0)]
    [InlineData(false, -1)]
    [InlineData(true, 0)]
    public void GrowingPlanarCapsuleUsesItsThicknessOverrideAgainstAnAlignedCuboid(bool below, int rawHeightOffset)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Settings.Mixed2DHalfThickness = Fixed64.Quarter;
        var capsule = new LSCapsuleCollider2D(Fixed64.Half, Fixed64.One)
        {
            MixedHalfThicknessOverride = Fixed64.One
        };
        var body = CreatePlanarBody(context, capsule, Vector3d.Up * (Fixed64)7);
        var overhang = new LSCompoundCollider(new CompoundColliderPart(ColliderShapeDefinition.Cuboid(Vector3d.One)));
        Fixed64 centerY = below ? Fixed64.FromFraction(11, 2) : Fixed64.FromFraction(17, 2);
        overhang.InitializeWithNoBody(CreateAgent(context,
            new Vector3d(Fixed64.Zero, centerY + Fixed64.FromRaw(rawHeightOffset), Fixed64.FromFraction(5, 4))));
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Capsule(Fixed64.Half, (Fixed64)3),
            Vector2d.Zero, Vector2d.Zero, Budget, new PhysicsQueryScratch(0, 0),
            out var result, out var blocker, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);

        failure.Should().BeNull();
        capsule.MixedHalfThickness.Should().Be(Fixed64.One);
        if (rawHeightOffset == 0)
        {
            result.Should().Be(ColliderReconfigurationStatus.Applied);
            AssertNoBlocker(blocker);
            capsule.Height.Should().Be((Fixed64)3);
        }
        else
        {
            result.Should().Be(ColliderReconfigurationStatus.Blocked);
            blocker.Dimension.Should().Be(GravitasColliderDimension.ThreeD);
            blocker.Collider3D.Should().BeSameAs(overhang);
            blocker.Collider2D.Should().BeNull();
            capsule.Height.Should().Be(Fixed64.One);
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void GrowingSpatialShapeRejectsSubRawPenetrationAtEmbeddedBoxRimAndAllowsTangency(bool capsule)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Settings.Mixed2DHalfThickness = Fixed64.Quarter;
        LSCollider2D box = capsule
            ? new LSCompoundCollider2D(
                new CompoundColliderPart2D(ColliderShapeDefinition2D.AABBox(Vector2d.One), Vector2d.Right * (Fixed64)4),
                new CompoundColliderPart2D(ColliderShapeDefinition2D.AABBox(Vector2d.One)))
            : new LSAABBoxCollider2D(Vector2d.One);
        box.MixedHalfThicknessOverride = Fixed64.One;
        box.InitializeWithNoBody(CreateAgent(context, Vector3d.Up * (Fixed64)7));
        var initialShape = capsule ? ColliderShapeDefinition.Capsule(Fixed64.Half, Fixed64.Two)
            : ColliderShapeDefinition.Sphere(Fixed64.Half);
        var body = scene.CreateBody(initialShape.CreateCollider(),
            new Vector3d(0, 10, 0), FixedQuaternion.Identity, isKinematic: true).Body;
        var posture = capsule ? ColliderShapeDefinition.Capsule(Fixed64.One, (Fixed64)3)
            : ColliderShapeDefinition.Sphere(Fixed64.One);
        var scratch = new PhysicsQueryScratch(0, 0);
        var touching = new Vector3d(Fixed64.Half, (Fixed64)9 + (capsule ? Fixed64.Half : Fixed64.Zero), Fixed64.Zero);
        var raw = Fixed64.FromRaw(1);
        // Distance from the finite rim is sqrt(raw² + (1 - raw)²).
        var penetrating = touching + new Vector3d(raw, -raw, Fixed64.Zero);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(posture, Vector3d.Zero, penetrating, Budget, scratch,
            out var result, out var blocker, out var failure, out var blockedWork).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Dimension.Should().Be(GravitasColliderDimension.TwoD);
        blocker.Collider2D.Should().BeSameAs(box);
        blocker.Collider3D.Should().BeNull();
        failure.Should().BeNull();
        context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

        var shortCandidates = new PhysicsQueryBudget(2, blockedWork.Candidates - 1, blockedWork.Geometry);
        var shortGeometry = new PhysicsQueryBudget(2, blockedWork.Candidates, blockedWork.Geometry - (capsule ? 3UL : 2UL));
        foreach (var limit in new[] { shortCandidates, shortGeometry })
        {
            body.TryReconfigureColliderMixed(posture, Vector3d.Zero, penetrating, limit, scratch,
                out result, out blocker, out failure, out _).Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
            result.Should().BeNull();
            AssertNoBlocker(blocker);
            failure.Should().BeNull();
        }

        body.TryReconfigureColliderMixed(posture, Vector3d.Zero, touching, Budget, scratch,
            out result, out blocker, out failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        AssertNoBlocker(blocker);
        failure.Should().BeNull();
        body.Position3d.Should().Be(touching);
        body.Collider.ScaledRadius.Should().Be(Fixed64.One);
    }

    [Fact]
    public void PlanarSearchUsesNativeThenOppositeRegistrationOrderAndSharesAllWorkLimits()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var removed = AddSpatialBox(context, Vector3d.Right * (Fixed64)8);
        var unitBox = ColliderShapeDefinition.Cuboid(Vector3d.One);
        var firstSpatial = new LSCompoundCollider(
            new CompoundColliderPart(unitBox, Vector3d.Right * (Fixed64)4), new CompoundColliderPart(unitBox));
        firstSpatial.InitializeWithNoBody(CreateAgent(context, Vector3d.Right));
        AddSpatialBox(context, -Vector3d.Right);
        int retiredId = removed.Id;
        removed.Deactivate();
        AddSpatialBox(context, Vector3d.Right).Id.Should().Be(retiredId);
        var body = CreatePlanarBody(context, new LSCircleCollider2D(Fixed64.Half), Vector3d.Zero);
        var farNative = new LSCircleCollider2D(Fixed64.Half);
        farNative.InitializeWithNoBody(CreateAgent(context, Vector3d.Right * (Fixed64)8));
        var firstNative = new LSCircleCollider2D(Fixed64.Half);
        firstNative.InitializeWithNoBody(CreateAgent(context, Vector3d.Right));

        var posture = ColliderShapeDefinition2D.Circle(Fixed64.One);
        var scratch = new PhysicsQueryScratch(0, 0);
        TryChange(Budget, out var outcome, out var blocker, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
        outcome.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Dimension.Should().Be(GravitasColliderDimension.TwoD);
        blocker.Collider2D.Should().BeSameAs(firstNative);
        blocker.Collider3D.Should().BeNull();

        firstNative.Deactivate();
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        TryChange(Budget, out outcome, out blocker, out var work).Should().Be(PhysicsQueryExecutionStatus.Completed);
        outcome.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Dimension.Should().Be(GravitasColliderDimension.ThreeD);
        blocker.Collider3D.Should().BeSameAs(firstSpatial);
        blocker.Collider2D.Should().BeNull();

        Exhaust(new PhysicsQueryBudget(work.Discovery - 1, work.Candidates, work.Geometry));
        Exhaust(new PhysicsQueryBudget(work.Discovery, work.Candidates - 1, work.Geometry));
        Exhaust(new PhysicsQueryBudget(work.Discovery, work.Candidates, work.Geometry - 1));

        var exactBudget = new PhysicsQueryBudget(work.Discovery, work.Candidates, work.Geometry);
        TryChange(exactBudget, out outcome, out blocker, out var repeatedWork).Should().Be(PhysicsQueryExecutionStatus.Completed);
        outcome.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Collider3D.Should().BeSameAs(firstSpatial);
        repeatedWork.Should().Be(work);
        context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

        void Exhaust(PhysicsQueryBudget limited)
        {
            TryChange(limited, out var result, out var hit, out _).Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
            result.Should().BeNull();
            AssertNoBlocker(hit);
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
        }

        PhysicsQueryExecutionStatus TryChange(PhysicsQueryBudget limit, out ColliderReconfigurationStatus? result,
            out ColliderReconfigurationBlocker hit, out PhysicsQueryWork charged)
        {
            var execution = body.TryReconfigureColliderMixed(posture, Vector2d.Zero, Vector2d.Zero, limit, scratch,
                out result, out hit, out var failure, out charged,
                () => Assert.Fail("A blocked or incomplete posture must not publish synchronized state."));
            failure.Should().BeNull();
            return execution;
        }
    }

    [Theory]
    [InlineData("target trigger")]
    [InlineData("inactive target")]
    [InlineData("ignore mask")]
    [InlineData("collision matrix")]
    [InlineData("same agent")]
    public void IneligibleCrossDimensionColliderDoesNotBlockClearance(string exclusion)
    {
        using var context = GravitasWorldContext.CreateOwned();
        if (exclusion == "collision matrix")
            context.ApplySettings(new PhysicsSettings(4, new[,] { { false } }));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var circle = new LSCircleCollider2D(Fixed64.Half);
        var body = CreatePlanarBody(context, circle, Vector3d.Zero);
        var obstacle = new LSCuboidCollider(ColliderShapeDefinition.Cuboid(Vector3d.One))
        {
            IsTrigger = exclusion == "target trigger"
        };
        obstacle.InitializeWithNoBody(exclusion == "same agent" ? body.Agent : CreateAgent(context, Vector3d.Right));
        if (exclusion == "ignore mask")
            obstacle.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(circle.Layer);
        if (exclusion == "inactive target")
            obstacle.IsActive = false;

        body.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One), Vector2d.Zero, Vector2d.Zero,
            Budget, new PhysicsQueryScratch(0, 0), out var result, out var blocker, out var failure, out _)
            .Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        AssertNoBlocker(blocker);
        failure.Should().BeNull();
    }

    [Fact]
    public void MixedModeTransitionDoesNotClearAgainstASaturatedCommittedSlab()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.Settings.Mixed2DHalfThickness = (Fixed64)1_500_000_000;
        var obstacle = new LSCircleCollider2D(Fixed64.One);
        obstacle.InitializeWithNoBody(CreateAgent(context, Vector3d.Zero));
        var initial = new Vector3d(5, 1_200_000_000, 0);
        var body = new SolidBody(CreateAgent(context, initial), new LSSphereCollider());
        body.Initialize(initial, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        context.Settings.Mixed2DHalfThickness = Fixed64.Half;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(Fixed64.One), Vector3d.Zero,
            new Vector3d(Fixed64.Zero, initial.Y, Fixed64.Zero), Budget, new PhysicsQueryScratch(0, 0),
            out var result, out var blocker, out var failure, out _)
            .Should().Be(PhysicsQueryExecutionStatus.Unrepresentable);

        result.Should().BeNull();
        AssertNoBlocker(blocker);
        failure.Should().BeNull();
        body.Position3d.Should().Be(initial);
        context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
    }

    [Fact]
    public void MixedPlanarPostureDoesNotPublishIfHostHierarchyWouldMoveTheSlabHeight()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Settings.Mixed2DHalfThickness = Fixed64.Half;
        var parent = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity,
            new Vector3d(Fixed64.One, Fixed64.FromFraction(3, 2), Fixed64.One));
        var local = Vector3d.Up * (Fixed64.One + Fixed64.FromRaw(1));
        var transform = new FixedTransform(local, FixedQuaternion.Identity, Vector3d.One, parent);
        var agent = new TestMatterAgent(context, transform);
        var body = new SolidBody2D(agent, new LSCapsuleCollider2D(Fixed64.Half, Fixed64.One));
        body.Initialize(Vector2d.Zero, motionType: PhysicsMobilityType.Kinematic);
        transform.LocalPosition = local;
        var slabY = transform.WorldPosition.Y;
        AddSpatialBox(context, new Vector3d(Fixed64.Zero, slabY + Fixed64.One, Fixed64.FromFraction(5, 4)));
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Capsule(Fixed64.Half, (Fixed64)3),
            Vector2d.Zero, Vector2d.Zero, Budget, new PhysicsQueryScratch(0, 0),
            out var result, out var blocker, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Unrepresentable);

        result.Should().BeNull();
        AssertNoBlocker(blocker);
        failure.Should().BeNull();
        transform.LocalPosition.Should().Be(local);
        context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
    }

    [Fact]
    public void CircularSlabAgainstMeshMustChargeItsExactSurfaceTestBeforeClassifying()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var body = CreatePlanarBody(context, new LSCapsuleCollider2D(Fixed64.Half, Fixed64.One), Vector3d.Right * (Fixed64)5);
        var mesh = new LSMeshCollider(
            new[] { new Vector3d(-2, 0, -2), new Vector3d(2, 0, -2), new Vector3d(0, 0, 2) },
            new[] { 0, 1, 2 }, MeshColliderMode.Concave);
        mesh.InitializeWithNoBody(CreateAgent(context, Vector3d.Zero));
        var posture = ColliderShapeDefinition2D.Capsule(Fixed64.One, Fixed64.Two);
        var scratch = new PhysicsQueryScratch(0, 0);

        body.TryReconfigureColliderMixed(posture, Vector2d.Zero, Vector2d.Zero, new PhysicsQueryBudget(2, 32, 4096), scratch,
            out var result, out var blocker, out _, out var work).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Collider3D.Should().BeSameAs(mesh);

        body.TryReconfigureColliderMixed(posture, Vector2d.Zero, Vector2d.Zero,
            new PhysicsQueryBudget(2, work.Candidates, work.Geometry - 1), scratch,
            out result, out blocker, out _, out _).Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
        result.Should().BeNull();
        AssertNoBlocker(blocker);
        body.Position.Should().Be(Vector2d.Right * (Fixed64)5);
    }

    [Fact]
    public void TiltedCuboidBlocksCapsuleGrowthAndDisjointGeometryDoesNotBlock()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var body = CreatePlanarBody(context, new LSCapsuleCollider2D(Fixed64.Half, Fixed64.One), Vector3d.Zero);
        var cuboid = new LSCuboidCollider(ColliderShapeDefinition.Cuboid(Vector3d.One));
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Half);
        cuboid.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(Vector3d.Zero, rotation, Vector3d.One)));
        var posture = ColliderShapeDefinition2D.Capsule(Fixed64.Half, (Fixed64)3);
        var scratch = new PhysicsQueryScratch(0, 0);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(posture, Vector2d.Zero, Vector2d.Zero, Budget, scratch,
            out var result, out var blocker, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Blocked);
        blocker.Collider3D.Should().BeSameAs(cuboid);
        failure.Should().BeNull();
        context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

        body.TryReconfigureColliderMixed(posture, Vector2d.Zero, Vector2d.Right * (Fixed64)4, Budget, scratch,
            out result, out blocker, out failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        AssertNoBlocker(blocker);
        failure.Should().BeNull();
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(0)]
    [InlineData(1)]
    public void SpatialSphereUsesStrictPolygonPrismClearanceAtTheRim(int xGapRaw)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        Fixed64 half = Fixed64.Half;
        var polygon = new LSPolygonCollider2D(new Vector2d(-half, -half), new Vector2d(half, -half),
            new Vector2d(half, half), new Vector2d(-half, half))
        {
            MixedHalfThicknessOverride = Fixed64.One
        };
        polygon.InitializeWithNoBody(CreateAgent(context, Vector3d.Up * (Fixed64)7));
        var start = Vector3d.Up * (Fixed64)30;
        var body = new SolidBody(CreateAgent(context, start),
            new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half)));
        body.Initialize(start, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var shape = ColliderShapeDefinition.Sphere((Fixed64)13);
        var scratch = new PhysicsQueryScratch(0, 0);
        // The prism rim is at x = 1/2, y = 8. Face and height gaps of
        // 5 and 12 give distance 13. One raw unit inward penetrates by less than half a raw unit.
        var candidate = new Vector3d(half + (Fixed64)5 + Fixed64.FromRaw(xGapRaw), (Fixed64)20, Fixed64.Zero);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        body.TryReconfigureColliderMixed(shape, Vector3d.Zero, candidate, Budget, scratch,
            out var result, out var blocker, out var failure, out var work).Should().Be(PhysicsQueryExecutionStatus.Completed);
        failure.Should().BeNull();
        if (xGapRaw < 0)
        {
            result.Should().Be(ColliderReconfigurationStatus.Blocked);
            blocker.Collider2D.Should().BeSameAs(polygon);
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

            body.TryReconfigureColliderMixed(shape, Vector3d.Zero, candidate,
                new PhysicsQueryBudget(Budget.DiscoveryLimit, work.Candidates, work.Geometry - 1), scratch,
                out result, out blocker, out failure, out _).Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
            result.Should().BeNull();
            AssertNoBlocker(blocker);
            failure.Should().BeNull();
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
        }
        else
        {
            result.Should().Be(ColliderReconfigurationStatus.Applied);
            AssertNoBlocker(blocker);
            body.Position3d.Should().Be(candidate);
        }
    }

    [Theory]
    [InlineData(-1, false)]
    [InlineData(0, false)]
    [InlineData(1, false)]
    [InlineData(-1, true)]
    [InlineData(0, true)]
    [InlineData(1, true)]
    public void SpatialCapsuleUsesStrictClearanceAtACompoundSlabRim(int xGapRaw, bool capsule)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        Fixed64 half = Fixed64.Half;
        var shape = capsule
            ? ColliderShapeDefinition2D.Capsule(half, Fixed64.Three)
            : ColliderShapeDefinition2D.ConvexPolygon(
                [new(-half, -half), new(half, -half), new(half, half), new(-half, half)]);
        var compound = new LSCompoundCollider2D(
            new CompoundColliderPart2D(shape, Vector2d.Right * (Fixed64)40),
            new CompoundColliderPart2D(shape))
        {
            MixedHalfThicknessOverride = Fixed64.One
        };
        compound.InitializeWithNoBody(CreateAgent(context, Vector3d.Up * (Fixed64)7));

        var start = Vector3d.Up * (Fixed64)40;
        var body = new SolidBody(CreateAgent(context, start), new LSCapsuleCollider(
            ColliderShapeDefinition.Capsule(half, Fixed64.Two)));
        body.Initialize(start, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var posture = ColliderShapeDefinition.Capsule((Fixed64)13, (Fixed64)27);
        var scratch = new PhysicsQueryScratch(0, 0);
        // The bottom core endpoint is at y = 20. Gaps of 5 and 12 from the
        // finite rim give exact distance 13.
        var candidate = new Vector3d(half + (Fixed64)5 + Fixed64.FromRaw(xGapRaw),
            (Fixed64)20 + half, Fixed64.Zero);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        var budget = new PhysicsQueryBudget(2, 32, 256);
        body.TryReconfigureColliderMixed(posture, Vector3d.Zero, candidate, budget, scratch,
            out var result, out var blocker, out var failure, out var work).Should().Be(PhysicsQueryExecutionStatus.Completed);

        failure.Should().BeNull();
        if (xGapRaw < 0)
        {
            result.Should().Be(ColliderReconfigurationStatus.Blocked);
            blocker.Collider2D.Should().BeSameAs(compound);
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);

            body.TryReconfigureColliderMixed(posture, Vector3d.Zero, candidate,
                new PhysicsQueryBudget(budget.DiscoveryLimit, work.Candidates, work.Geometry - 1), scratch,
                out result, out blocker, out failure, out _).Should().Be(PhysicsQueryExecutionStatus.WorkBudgetExceeded);
            result.Should().BeNull();
            AssertNoBlocker(blocker);
            failure.Should().BeNull();
            context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches).Should().Be(before);
        }
        else
        {
            result.Should().Be(ColliderReconfigurationStatus.Applied);
            AssertNoBlocker(blocker);
            body.Position3d.Should().Be(candidate);
        }
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(0)]
    public void SpatialCapsuleChecksTheInteriorOfItsCoreAgainstAPolygonCap(int heightGapRaw)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var polygon = new LSPolygonCollider2D(new Vector2d(-1, -1), new Vector2d(1, -1),
            new Vector2d(1, 1), new Vector2d(-1, 1))
        {
            MixedHalfThicknessOverride = Fixed64.One
        };
        polygon.InitializeWithNoBody(CreateAgent(context, Vector3d.Zero));
        var start = Vector3d.Up * (Fixed64)10;
        // Equal X and W make local Up exactly parallel to world Z.
        var rotation = new FixedQuaternion(Fixed64.Half, Fixed64.Zero, Fixed64.Zero, Fixed64.Half);
        var body = new SolidBody(CreateAgent(context, start), new LSCapsuleCollider(
            ColliderShapeDefinition.Capsule(Fixed64.Half, (Fixed64)8)));
        body.Initialize(start, rotation, PhysicsMobilityType.Kinematic);
        var candidate = new Vector3d(Fixed64.Zero, Fixed64.Two + Fixed64.FromRaw(heightGapRaw), Fixed64.Two);
        // The six-unit core covers z = -1 through 5 at this pose. Its
        // center is off the cap while the interior reaches the cap.
        var posture = ColliderShapeDefinition.Capsule(Fixed64.One, (Fixed64)8);
        body.TryReconfigureColliderMixed(posture, Vector3d.Zero, candidate, new PhysicsQueryBudget(2, 32, 256),
            new PhysicsQueryScratch(0, 0), out var result, out var blocker, out var failure, out _)
            .Should().Be(PhysicsQueryExecutionStatus.Completed);
        failure.Should().BeNull();

        if (heightGapRaw < 0)
        {
            result.Should().Be(ColliderReconfigurationStatus.Blocked);
            blocker.Collider2D.Should().BeSameAs(polygon);
            body.Position3d.Should().Be(start);
        }
        else
        {
            result.Should().Be(ColliderReconfigurationStatus.Applied);
            AssertNoBlocker(blocker);
        }
    }

    private static SolidBody2D CreatePlanarBody(GravitasWorldContext context, LSCollider2D collider, Vector3d position)
    {
        var body = new SolidBody2D(CreateAgent(context, position), collider) { Mass = Fixed64.One };
        body.Initialize(new Vector2d(position.X, position.Z), motionType: PhysicsMobilityType.Kinematic);
        return body;
    }

    private static LSCuboidCollider AddSpatialBox(GravitasWorldContext context, Vector3d position)
    {
        var collider = new LSCuboidCollider(ColliderShapeDefinition.Cuboid(Vector3d.One));
        collider.InitializeWithNoBody(CreateAgent(context, position));
        return collider;
    }

    private static TestMatterAgent CreateAgent(GravitasWorldContext context, Vector3d position) =>
        new(context, new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));

    private static void AssertNoBlocker(in ColliderReconfigurationBlocker blocker)
    {
        blocker.Dimension.Should().Be(GravitasColliderDimension.None);
        blocker.Collider2D.Should().BeNull();
        blocker.Collider3D.Should().BeNull();
    }
}
