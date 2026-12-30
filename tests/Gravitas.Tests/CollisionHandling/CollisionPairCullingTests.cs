using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class CollisionPairCullingTests
{
    [Fact]
    public void UpdateCollision_WithNegativeDistanceDelta_ShouldStillDistributeEveryEnabledCheck()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right * Fixed64.FromFraction(3, 2));
        scenario.Context.Environment.CullDistanceMax = 1;
        scenario.Context.Environment.CullTimeStep = 0;

        // The negative delta divides toward zero. Only the +1 turn defers a check.
        foreach (short expected in new short[] { 0, 1, 0, 0, 1 })
        {
            CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
            pair.UpdateCollision();
            pair.CullCounter.Should().Be(expected);
        }
    }

    [Theory]
    [InlineData(4, 8)]
    [InlineData(5, 7)]
    public void UpdateCollision_WithDiagonalVelocity_ShouldTruncateOnlyTheMagnitude(int eighths, int expected)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right * Fixed64.FromFraction(7, 2));
        scenario.Context.Environment.CullDistanceMax = 10;
        scenario.Context.Environment.CullVelocityStep = 1;
        Fixed64 component = Fixed64.FromFraction(eighths, 8);
        first.Body.ApplyCollisionLinearVelocityDelta(new Vector3d(component, -component, component));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);

        pair.UpdateCollision();

        // The distance score is eight. Only the larger diagonal reaches one unit of speed.
        pair.CullCounter.Should().Be((short)expected);
    }

    [Fact]
    public void UpdateCollision_ShouldDistributeOnlyEnabledDistanceChecksWithinEachWorld()
    {
        using PhysicsScenarioBuilder left = PhysicsScenarioBuilder.Create();
        using PhysicsScenarioBuilder right = PhysicsScenarioBuilder.Create();

        // A gap of eight gives a base score of eight or four as the step changes.
        Score(left, 10).Should().Be(8);
        Score(left, 0).Should().Be(0);
        Score(right, 6).Should().Be(4);
        Score(left, 6).Should().Be(5);
        Score(left, 6).Should().Be(3);

        static short Score(PhysicsScenarioBuilder scene, int maximum)
        {
            scene.Context.Environment.CullDistanceMax = maximum;
            var first = scene.CreateSphere(Vector3d.Zero);
            var second = scene.CreateSphere(Vector3d.Right * Fixed64.FromFraction(7, 2));
            CollisionPair pair = scene.CreatePair(first.Collider, second.Collider);
            pair.UpdateCollision();
            return pair.CullCounter;
        }
    }

    [Fact]
    public void UpdateCollision_WithUnchangedMeshTrigger_ShouldRetainItsContactWithoutMovingBodies()
    {
        using PhysicsScenarioBuilder scene = PhysicsScenarioBuilder.Create();
        var mover = scene.CreateBody(MeshTestFixtures.CreateConvexCube(), Vector3d.Zero, FixedQuaternion.Identity);
        var mesh = MeshTestFixtures.CreateConvexCube();
        mesh.IsTrigger = true;
        scene.InitializeStaticCollider(mesh, Vector3d.Right * Fixed64.Half);
        CollisionPair pair = scene.CreatePair(mover.Collider, mesh);
        pair.UpdateCollision();
        pair.Manifold.HasContact.Should().BeTrue();
        var contact = pair.Manifold[0];

        ClearPartitionFlags(mover.Collider, mesh);
        pair.UpdateCollision();

        pair.Manifold[0].Should().Be(contact);
        mover.Body.Position3d.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void UpdateCollision_AfterPairDeactivation_ShouldBeCompleteNoOp()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(Vector3d.Right * Fixed64.Half);
        CollisionPair pair = scenario.Context.Physics.GetCollisionPair(
            first.Collider.Id,
            second.Collider.Id)!;
        int exitCount = 0;
        first.Collider.OnContactExit += _ => exitCount++;
        second.Collider.OnContactExit += _ => exitCount++;
        scenario.Context.Diagnostics.Enable(eventCapacity: 4, drawCommandCapacity: 0);

        pair.UpdateCollision();
        pair.Manifold.HasContact.Should().BeTrue();
        pair.Deactivate();

        long lastFrame = pair.LastFrame;
        short cullCounter = pair.CullCounter;
        int diagnosticCount = scenario.Context.Diagnostics.EventCount;
        int exitCountAfterDeactivate = exitCount;
        var replayHash = scenario.Context.ComputeReplayHash(
            GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        pair.UpdateCollision();

        pair.Active.Should().BeFalse();
        pair.Manifold.HasContact.Should().BeFalse();
        pair.LastFrame.Should().Be(lastFrame);
        pair.CullCounter.Should().Be(cullCounter);
        scenario.Context.Diagnostics.EventCount.Should().Be(diagnosticCount);
        exitCount.Should().Be(exitCountAfterDeactivate);
        scenario.Context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches)
            .Should().Be(replayHash);
    }

    [Fact]
    public void UpdateCollision_WithPositiveCullCounter_ShouldRecheckMovedCollider()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(8, 0, 0));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);

        ClearPartitionFlags(first.Collider, second.Collider);
        pair.UpdateCollision();

        pair.Manifold.HasContact.Should().BeFalse();
        pair.CullCounter.Should().BeGreaterThan(0);

        ClearPartitionFlags(first.Collider, second.Collider);
        second.Body.SetPosition(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        second.Collider.Simulate();
        ClearPartitionFlags(first.Collider, second.Collider);

        pair.UpdateCollision();

        pair.Manifold.HasContact.Should().BeTrue();
        pair.CullCounter.Should().Be(0);
    }

    [Fact]
    public void UpdateCollision_WithUnchangedCulledPair_ShouldCountDownWithoutNarrowPhase()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(Vector3d.Right * (Fixed64)8);
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        ClearPartitionFlags(first.Collider, second.Collider);
        pair.UpdateCollision();
        short initialCounter = pair.CullCounter;
        initialCounter.Should().BeGreaterThan(0);
        ClearPartitionFlags(first.Collider, second.Collider);
        first.Body.CheckChangedValues();
        second.Body.CheckChangedValues();

        pair.UpdateCollision();

        pair.CullCounter.Should().Be((short)(initialCounter - 1));
        pair.Manifold.HasContact.Should().BeFalse();
    }

    [Fact]
    public void UpdateCollision_ShouldCullFastMovingPairsLessAggressivelyThanStationaryPairs()
    {
        using PhysicsScenarioBuilder stationaryScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> stationaryFirst = stationaryScenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> stationarySecond = stationaryScenario.CreateSphere(PhysicsScenarioBuilder.Vector(8, 0, 0));
        CollisionPair stationaryPair = stationaryScenario.CreatePair(stationaryFirst.Collider, stationarySecond.Collider);
        ClearPartitionFlags(stationaryFirst.Collider, stationarySecond.Collider);

        stationaryPair.UpdateCollision();

        short stationaryCullCounter = stationaryPair.CullCounter;
        stationaryCullCounter.Should().BeGreaterThan(0);

        using PhysicsScenarioBuilder fastScenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> fastFirst = fastScenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> fastSecond = fastScenario.CreateSphere(PhysicsScenarioBuilder.Vector(8, 0, 0));
        CollisionPair fastPair = fastScenario.CreatePair(fastFirst.Collider, fastSecond.Collider);
        fastFirst.Body.ApplyCollisionLinearVelocityDelta(new Vector3d((Fixed64)7, Fixed64.Zero, Fixed64.Zero));
        fastSecond.Body.ApplyCollisionLinearVelocityDelta(new Vector3d((Fixed64)(-7), Fixed64.Zero, Fixed64.Zero));
        ClearPartitionFlags(fastFirst.Collider, fastSecond.Collider);

        fastPair.UpdateCollision();

        fastPair.CullCounter.Should().BeLessThan(stationaryCullCounter);
    }

    [Fact]
    public void UpdateCollision_WithDisabledCullSteps_ShouldNotDivideByZero()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(8, 0, 0));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        scenario.Context.Environment.CullDistanceMax = 0;
        scenario.Context.Environment.CullVelocityStep = 0;
        scenario.Context.Environment.CullTimeStep = 0;
        ClearPartitionFlags(first.Collider, second.Collider);

        Action updateCollision = pair.UpdateCollision;

        updateCollision.Should().NotThrow();
        pair.CullCounter.Should().Be(0);
    }

    [Fact]
    public void UpdateCollision_WithShapeChangeOnly_ShouldRecheckActiveContact()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);

        pair.UpdateCollision();
        pair.Manifold.HasContact.Should().BeTrue();
        ClearBodyChangeFlags(first.Body, second.Body);
        ClearPartitionFlags(first.Collider, second.Collider);

        second.Collider.Radius = Fixed64.FromFraction(1, 16);
        second.Collider.Simulate();
        ClearPartitionFlags(first.Collider, second.Collider);

        pair.UpdateCollision();

        pair.Manifold.HasContact.Should().BeFalse();
    }

    [Fact]
    public void UpdateCollision_WithTouchingCuboids_ShouldKeepZeroDepthContact()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSCuboidCollider> first = scenario.CreateCuboid(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSCuboidCollider> second = scenario.CreateCuboid(PhysicsScenarioBuilder.Vector(1, 0, 0));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        ClearPartitionFlags(first.Collider, second.Collider);

        pair.UpdateCollision();

        pair.Manifold.HasContact.Should().BeTrue();
        pair.Manifold.PrimaryContact.Depth.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void UpdateCollision_WithDomainClippedOverlappingBounds_ShouldNotUseShortenedScopeAsARejector()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        Fixed64 halfExtent = (Fixed64)10;
        Vector3d size = new(
            halfExtent * Fixed64.Two,
            Fixed64.FromRaw(2),
            Fixed64.FromRaw(2));
        ScenarioBody<LSCuboidCollider> first = scenario.CreateBody(
            new LSCuboidCollider { Size = size },
            new Vector3d(
                Fixed64.MaxValue - Fixed64.One,
                Fixed64.Zero,
                Fixed64.Zero),
            FixedQuaternion.Identity);
        ScenarioBody<LSCuboidCollider> second = scenario.CreateBody(
            new LSCuboidCollider { Size = size },
            new Vector3d(
                Fixed64.MaxValue - (Fixed64)19,
                Fixed64.Zero,
                Fixed64.Zero),
            FixedQuaternion.Identity);
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        ClearPartitionFlags(first.Collider, second.Collider);

        first.Collider.BoundsMax.X.Should().Be(Fixed64.MaxValue);
        first.Collider.Bounds.Scope.X.Should().BeLessThan(halfExtent);
        pair.UpdateCollision();

        pair.Manifold.HasContact.Should().BeTrue();
        pair.Manifold.PrimaryContact.Depth.Should().Be(Fixed64.FromRaw(2));
    }

    [Fact]
    public void WakeSleepingBodiesForCollision_ShouldWakeOnlyLinkedSleepingBodyWhenOtherCanDriveCollision()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> sleepingA = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> awakeB = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(1, 0, 0));
        CollisionPair pair = scenario.CreatePair(sleepingA.Collider, awakeB.Collider);
        sleepingA.Body.Sleep();

        pair.WakeSleepingBodiesForCollision();

        sleepingA.Body.IsSleeping.Should().BeFalse();
        awakeB.Body.IsSleeping.Should().BeFalse();

        awakeB.Body.Sleep();

        pair.WakeSleepingBodiesForCollision();

        awakeB.Body.IsSleeping.Should().BeFalse();

        LSSphereCollider bodylessA = scenario.CreateStaticSphere(PhysicsScenarioBuilder.Vector(2, 0, 0));
        scenario.CreatePair(bodylessA, awakeB.Collider).WakeSleepingBodiesForCollision();
        scenario.CreatePair(awakeB.Collider, bodylessA).WakeSleepingBodiesForCollision();
    }

    private static void ClearPartitionFlags(LSCollider first, LSCollider second)
    {
        first.PartitionChanged = false;
        second.PartitionChanged = false;
    }

    private static void ClearBodyChangeFlags(SolidBody first, SolidBody second)
    {
        first.CheckChangedValues();
        second.CheckChangedValues();
        first.CheckChangedValues();
        second.CheckChangedValues();
        first.PositionChangePending.Should().BeFalse();
        second.PositionChangePending.Should().BeFalse();
        first.RotationChangePending.Should().BeFalse();
        second.RotationChangePending.Should().BeFalse();
    }
}
