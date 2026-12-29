using System;
using System.Collections.Generic;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Determinism;
using Gravitas.Tests.Serialization;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Exercises cross-dimensional shape changes, reconfiguration and replay.</content>
public sealed partial class MixedResponseTests
{
    [Fact]
    public void MixedReconfiguration_ShouldIgnoreThePlanarColliderRetiringDuringExit()
    {
        using var context = CreateMixedContext();
        var actor = CreateSphere3D(context, Vector3d.Zero);
        var obstacle = CreateBodylessCircle2D(context, Vector2d.Zero);
        Step(context);
        context.MixedCollisions.ActivePairCount.Should().Be(1);
        var budget = new PhysicsQueryBudget(2, 64, 128);
        var scratch = new PhysicsQueryScratch(0, 0);
        PhysicsQueryExecutionStatus? execution = null;
        ColliderReconfigurationStatus? outcome = null;
        ColliderReconfigurationBlocker blocker = default;
        Exception? failure = null;
        int exits = 0;

        actor.Collider.OnMixedContactExit += other =>
        {
            other.Should().BeSameAs(obstacle);
            exits++;
            execution = actor.Body.TryReconfigureColliderMixed(
                ColliderShapeDefinition.Sphere(Fixed64.One), Vector3d.Zero, Vector3d.Zero,
                budget, scratch, out outcome, out blocker, out failure, out _);
        };

        obstacle.Deactivate();

        exits.Should().Be(1);
        execution.Should().Be(PhysicsQueryExecutionStatus.Completed);
        outcome.Should().Be(ColliderReconfigurationStatus.Applied);
        blocker.Collider2D.Should().BeNull();
        failure.Should().BeNull();
        actor.Collider.Radius.Should().Be(Fixed64.One);
        context.MixedCollisions.ActivePairCount.Should().Be(0);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedReconfiguration_ShouldReuseWarmedPairSnapshot(bool planar)
    {
        using var context = CreateMixedContext();
        var actor2D = planar ? CreateCircle2D(context, Vector2d.Zero) : null;
        var actor3D = planar ? null : CreateSphere3D(context, Vector3d.Zero).Body;
        if (planar)
            CreateBodylessSphere3D(context, Vector3d.Zero).IsTrigger = true;
        else
            CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        Step(context);
        var budget = new PhysicsQueryBudget(2, 64, 128);
        var scratch = new PhysicsQueryScratch(0, 0);
        for (int i = 0; i < 16; i++) ChangeAndStep(i);

        long allocated = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 16; i++) ChangeAndStep(i);
        allocated = GC.GetAllocatedBytesForCurrentThread() - allocated;

        allocated.Should().Be(0);

        void ChangeAndStep(int i)
        {
            Fixed64 radius = (i & 1) == 0 ? Fixed64.One : Fixed64.Half;
            ColliderReconfigurationStatus? outcome;
            Exception? notification;
            var status = actor2D != null
                ? actor2D.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(radius),
                    Vector2d.Zero, Vector2d.Zero, budget, scratch, out outcome, out _, out notification, out _)
                : actor3D!.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(radius),
                    Vector3d.Zero, Vector3d.Zero, budget, scratch, out outcome, out _, out notification, out _);
            if (status != PhysicsQueryExecutionStatus.Completed || outcome != ColliderReconfigurationStatus.Applied
                || notification != null || context.MixedCollisions.ActivePairCount != 0)
                throw new InvalidOperationException("Expected one mixed pair to retire during posture publication.", notification);

            Step(context);
            if (context.MixedCollisions.ActivePairCount != 1)
                throw new InvalidOperationException("Expected the mixed trigger pair to be recreated.");
        }
    }

    [Fact]
    public void MixedReconfiguration_NestedExitShouldKeepOuterAndInnerPairSnapshotsSeparate()
    {
        using var context = CreateMixedContext();
        var outer = CreateCircle2D(context, new Vector2d(-4, 0));
        var inner = CreateCircle2D(context, new Vector2d(4, 0));
        var outerFirst = CreateBodylessSphere3D(context, new Vector3d(-4, 0, 0));
        var outerSecond = CreateBodylessSphere3D(context, new Vector3d(-4, 0, 0));
        var innerFirst = CreateBodylessSphere3D(context, new Vector3d(4, 0, 0));
        var innerSecond = CreateBodylessSphere3D(context, new Vector3d(4, 0, 0));
        outerFirst.IsTrigger = outerSecond.IsTrigger = innerFirst.IsTrigger = innerSecond.IsTrigger = true;
        Step(context);
        Change(outer, new Vector2d(-4, 0));
        Step(context);
        context.MixedCollisions.ActivePairCount.Should().Be(4);
        var exits = new List<LSCollider>();
        inner.Collider.OnMixedTriggerExit += exits.Add;
        outer.Collider.OnMixedTriggerExit += other =>
        {
            exits.Add(other);
            if (ReferenceEquals(other, outerFirst))
                Change(inner, new Vector2d(4, 5));
        };

        Change(outer, new Vector2d(-4, 5));

        exits.Should().Equal(outerFirst, innerFirst, innerSecond, outerSecond);
        context.MixedCollisions.ActivePairCount.Should().Be(0);

        void Change(SolidBody2D body, Vector2d position)
        {
            body.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One), Vector2d.Zero,
                position, new PhysicsQueryBudget(2, 64, 128), new PhysicsQueryScratch(0, 0),
                out var result, out _, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
            result.Should().Be(ColliderReconfigurationStatus.Applied);
            failure.Should().BeNull();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedReconfiguration_ShouldPublishBeforeOrderedExitsAndCollectFailures(bool planar)
    {
        using var context = CreateMixedContext();
        var actor2D = planar ? CreateCircle2D(context, Vector2d.Zero) : null;
        var actor3D = planar ? null : CreateSphere3D(context, Vector3d.Zero).Body;
        var exits = new List<int>();
        var publisherFailure = new InvalidOperationException("publisher");
        var exitFailure = new InvalidOperationException("first mixed exit");
        var target = Vector3d.Right * (Fixed64)5;
        const int published = 0;
        const int nativeExit = 1;
        const int mixedExit1 = 2;
        const int mixedExit2 = 3;

        if (actor2D != null)
        {
            var native = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
            var first = CreateBodylessSphere3D(context, Vector3d.Zero);
            var second = CreateBodylessSphere3D(context, Vector3d.Zero);
            first.IsTrigger = second.IsTrigger = true;
            actor2D.Collider.OnTriggerExit += other => { other.Should().BeSameAs(native); exits.Add(nativeExit); };
            actor2D.Collider.OnMixedTriggerExit += other =>
            {
                ActorHasPublishedPose();
                exits.Add(ReferenceEquals(other, first) ? mixedExit1 : mixedExit2);
                if (ReferenceEquals(other, first)) throw exitFailure;
            };
        }
        else
        {
            var native = CreateBodylessSphere3D(context, Vector3d.Zero);
            native.IsTrigger = true;
            var first = CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
            CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
            actor3D!.Collider.OnTriggerExit += other => { other.Should().BeSameAs(native); exits.Add(nativeExit); };
            actor3D.Collider.OnMixedTriggerExit += other =>
            {
                ActorHasPublishedPose();
                exits.Add(ReferenceEquals(other, first) ? mixedExit1 : mixedExit2);
                if (ReferenceEquals(other, first)) throw exitFailure;
            };
        }
        Step(context);
        context.MixedCollisions.ActivePairCount.Should().Be(2);
        var budget = new PhysicsQueryBudget(2, 64, 128);
        var scratch = new PhysicsQueryScratch(0, 0);
        ColliderReconfigurationStatus? outcome;
        Exception? notification;

        var status = actor2D != null
            ? actor2D.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One),
                Vector2d.Zero, new Vector2d(target.X, target.Z), budget, scratch,
                out outcome, out _, out notification, out _, Publish)
            : actor3D!.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(Fixed64.One),
                Vector3d.Zero, target, budget, scratch, out outcome, out _, out notification, out _, Publish);

        status.Should().Be(PhysicsQueryExecutionStatus.Completed);
        outcome.Should().Be(ColliderReconfigurationStatus.Applied);
        exits.Should().Equal(published, nativeExit, mixedExit1, mixedExit2);
        notification.Should().BeOfType<AggregateException>().Which.InnerExceptions
            .Should().Equal(publisherFailure, exitFailure);
        context.MixedCollisions.ActivePairCount.Should().Be(0);

        void Publish()
        {
            ActorHasPublishedPose();
            exits.Add(published);
            throw publisherFailure;
        }

        void ActorHasPublishedPose()
        {
            (actor2D?.Agent ?? actor3D!.Agent).Transform.WorldPosition.Should().Be(target);
            if (actor2D != null)
                actor2D.Collider.MixedBounds3D.Center.X.Should().Be(target.X);
            else
                actor3D!.Collider.Bounds.Center.X.Should().Be(target.X);
        }
    }

    [Fact]
    public void MixedReconfiguration_ResetInAnExitShouldDiscardTheOldPairSnapshot()
    {
        using var context = CreateMixedContext();
        var actor = CreateSphere3D(context, Vector3d.Zero);
        CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        Step(context);
        context.MixedCollisions.ActivePairCount.Should().Be(2);
        int exits = 0;
        actor.Collider.OnMixedTriggerExit += _ =>
        {
            if (++exits == 1)
                context.Reset();
        };

        actor.Body.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(Fixed64.One), Vector3d.Zero,
            Vector3d.Right * (Fixed64)5, new PhysicsQueryBudget(2, 64, 128), new PhysicsQueryScratch(0, 0),
            out var result, out _, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);

        result.Should().Be(ColliderReconfigurationStatus.Applied);
        failure.Should().BeNull();
        context.MixedCollisions.ActivePairCount.Should().Be(0);
        exits.Should().Be(1);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedReconfiguration_DisposeInPublisherShouldSkipOldPairExits(bool planar)
    {
        using var context = CreateMixedContext();
        var actor2D = planar ? CreateCircle2D(context, Vector2d.Zero) : null;
        var actor3D = planar ? null : CreateSphere3D(context, Vector3d.Zero).Body;
        var position = Vector3d.Right * (Fixed64)5;
        int exits = 0;
        CreateBodylessSphere3D(context, Vector3d.Zero).IsTrigger = true;
        CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        if (actor2D != null)
        {
            actor2D.Collider.OnTriggerExit += _ => exits++;
            actor2D.Collider.OnMixedTriggerExit += _ => exits++;
        }
        else
        {
            actor3D!.Collider.OnTriggerExit += _ => exits++;
            actor3D.Collider.OnMixedTriggerExit += _ => exits++;
        }
        Step(context);
        var budget = new PhysicsQueryBudget(2, 64, 128);
        var scratch = new PhysicsQueryScratch(0, 0);
        ColliderReconfigurationStatus? result;
        Exception? failure;

        var status = actor2D != null
            ? actor2D.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One),
                Vector2d.Zero, position.ToVector2d(), budget, scratch, out result, out _, out failure, out _, context.Dispose)
            : actor3D!.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(Fixed64.One),
                Vector3d.Zero, position, budget, scratch, out result, out _, out failure, out _, context.Dispose);

        status.Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        failure.Should().BeNull();
        (actor2D?.Agent ?? actor3D!.Agent).Transform.WorldPosition.Should().Be(position);
        context.IsDisposed.Should().BeTrue();
        exits.Should().Be(0);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedReconfiguration_ContextEndingInANativePlanarExitShouldDiscardRemainingExits(bool dispose)
    {
        using var context = CreateMixedContext();
        var actor = CreateCircle2D(context, Vector2d.Zero);
        CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        CreateBodylessCircle2D(context, Vector2d.Zero, isTrigger: true);
        CreateBodylessSphere3D(context, Vector3d.Zero).IsTrigger = true;
        Step(context);
        int nativeExits = 0;
        int mixedExits = 0;
        actor.Collider.OnTriggerExit += _ =>
        {
            if (++nativeExits != 1)
                return;
            if (dispose)
                context.Dispose();
            else
                context.Reset();
        };
        actor.Collider.OnMixedTriggerExit += _ => mixedExits++;

        actor.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One), Vector2d.Zero,
            Vector2d.Right * (Fixed64)5, new PhysicsQueryBudget(2, 64, 128), new PhysicsQueryScratch(0, 0),
            out var result, out _, out var failure, out _).Should().Be(PhysicsQueryExecutionStatus.Completed);

        result.Should().Be(ColliderReconfigurationStatus.Applied);
        failure.Should().BeNull();
        nativeExits.Should().Be(1);
        mixedExits.Should().Be(0);
    }

    [Theory]
    [MemberData(nameof(SolidBody2DSerializationTests.Transports), MemberType = typeof(SolidBody2DSerializationTests))]
    public void MixedReconfiguration_PublishedSlabShouldBeVisibleToQueryAndCcdAfterRestore(
        GravitasSerializationTransport transport)
    {
        using var context = CreateMixedContext(frameRate: 1);
        using var restored = CreateMixedContext(frameRate: 1);
        var oldPosition = Vector2d.Right * (Fixed64)6;
        var body = CreateCircle2D(context, oldPosition, immovable: true);
        var loaded = CreateCircle2D(restored, oldPosition, immovable: true);
        var sphere = CreateSphere3D(context, new Vector3d(-3, 0, 0)).Body;
        var loadedSphere = CreateSphere3D(restored, new Vector3d(-3, 0, 0)).Body;
        var mask = PhysicsLayerMask.FromLayer(0);
        var sweepStart = new Vector3d(-3, 0, 0);
        var sweepEnd = new Vector3d(3, 0, 0);
        context.QueryMixed.SweepSphereAgainst2D(sweepStart, sweepEnd, Fixed64.Half, mask, out _)
            .Should().BeFalse();
        Assert.True(context.World.TryGetGridAndVoxel(oldPosition, out _, out var oldVoxel));
        var oldAddress = oldVoxel!.WorldIndex;
        Assert.True(body.Collider.MixedCoverage.CoversVoxel(oldAddress));

        body.TryReconfigureColliderMixed(ColliderShapeDefinition2D.Circle(Fixed64.One), Vector2d.Zero, Vector2d.Zero,
            new PhysicsQueryBudget(2, 64, 128), new PhysicsQueryScratch(0, 0),
            out var result, out _, out var failure, out _, () =>
            {
                body.Collider.MixedPartitionCoordinates.Should().NotBeNullOrEmpty();
                Assert.False(body.Collider.MixedCoverage.CoversVoxel(oldAddress));
                context.QueryMixed.SweepSphereAgainst2D(sweepStart, sweepEnd, Fixed64.Half, mask, out var hit)
                    .Should().BeTrue();
                hit.Collider2D.Should().BeSameAs(body.Collider);
            }).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        failure.Should().BeNull();
        GravitasSerializationHarness.Populate(loaded, GravitasSerializationHarness.Serialize(body, transport), transport);
        restored.QueryMixed.SweepSphereAgainst2D(sweepStart, sweepEnd, Fixed64.Half, mask, out var restoredHit)
            .Should().BeTrue();
        restoredHit.Collider2D.Should().BeSameAs(loaded.Collider);

        Launch(context, sphere);
        Launch(restored, loadedSphere);
        ReplayConformanceHarness.AssertNextFramesMatch(context, restored, frameCount: 1);
        sphere.Position3d.X.Should().BeLessThan(Fixed64.Zero);
        sphere.LinearVelocity.X.Should().BeLessThan((Fixed64)6);

        static void Launch(GravitasWorldContext world, SolidBody spatial)
        {
            world.Environment.DampingFactor = Fixed64.Zero;
            world.Environment.AirDensity = Fixed64.Zero;
            spatial.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            spatial.AddLinearImpulse(Vector3d.Right * (Fixed64)6);
        }
    }

    [Fact]
    public void MixedReconfiguration_PublishedSpatialShapeShouldBeVisibleToPlanarCcdAfterRestore()
    {
        using var context = CreateMixedContext(frameRate: 1);
        using var restored = CreateMixedContext(frameRate: 1);
        var oldPosition = Vector3d.Right * (Fixed64)6;
        var target = CreateSphere3D(context, oldPosition, immovable: true);
        var targetLoaded = CreateSphere3D(restored, oldPosition, immovable: true);
        var source = CreateCircle2D(context, new Vector2d(-3, 0));
        var sourceLoaded = CreateCircle2D(restored, new Vector2d(-3, 0));

        target.Body.TryReconfigureColliderMixed(ColliderShapeDefinition.Sphere(Fixed64.One), Vector3d.Zero, Vector3d.Zero,
            new PhysicsQueryBudget(2, 64, 128), new PhysicsQueryScratch(0, 0), out var result, out _, out var failure,
            out _).Should().Be(PhysicsQueryExecutionStatus.Completed);
        result.Should().Be(ColliderReconfigurationStatus.Applied);
        failure.Should().BeNull();
        var transport = GravitasSerializationTransport.Json;
        GravitasSerializationHarness.Populate(targetLoaded.Body,
            GravitasSerializationHarness.Serialize(target.Body, transport), transport);
        Launch(source);
        Launch(sourceLoaded);

        ReplayConformanceHarness.AssertNextFramesMatch(context, restored, frameCount: 1);
        source.Position.X.Should().BeLessThan(Fixed64.Zero);
        source.LinearVelocity.X.Should().BeLessThan((Fixed64)6);

        static void Launch(SolidBody2D body)
        {
            body.Context.Environment.DampingFactor = Fixed64.Zero;
            body.Context.Environment.AirDensity = Fixed64.Zero;
            body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            body.AddLinearImpulse(Vector2d.Right * (Fixed64)6);
        }
    }
}
