using System;
using System.Collections.Generic;
using System.Reflection;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class ColliderReplayOrderTests
{
    // Accelerate only the preceding registration churn. All admission uses production paths.
    private static void Seed<T>(ColliderRegistry<T> registry, int order)
        where T : class, IPhysicsColliderRegistryItem =>
        typeof(ColliderRegistry<T>).GetField("_nextReplayOrder", BindingFlags.Instance | BindingFlags.NonPublic)!
            .SetValue(registry, order);

    private static TestMatterAgent Agent(GravitasWorldContext world, Fixed64 x) =>
        new(world, new FixedTransform(Vector3d.Right * x, FixedQuaternion.Identity, Vector3d.One));

    [Fact]
    public void PlanarExhaustionPreservesRegistrationAndOverlapHistory()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var world = scene.Context;
        world.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        var service = world.Physics2D;
        var agent = new TestMatterAgent(world, new FixedTransform(new Vector3d(0, 0, 3), FixedQuaternion.Identity, Vector3d.One));
        var owner = new SolidBody2D(agent, new LSCircleCollider2D(Fixed64.Half));
        owner.Initialize(new Vector2d(0, 3), motionType: PhysicsMobilityType.Kinematic);
        var sensor = owner.AttachCollider(1, new Vector2d(0, -3), Fixed64.Half, PhysicsLayerMask.All);
        var overlaps = new List<LSCollider2D>();
        sensor.OnOverlapEnter += overlaps.Add;

        var first = new LSAABBoxCollider2D(Vector2d.One);
        var last = new LSAABBoxCollider2D(Vector2d.One);
        first.InitializeWithNoBody(Agent(world, -Fixed64.Half));
        Seed(service.ColliderRegistry, int.MaxValue - 1);
        last.InitializeWithNoBody(Agent(world, Fixed64.Half));
        using var surface = service.CreateStaticSurface(new[] { last, first });
        Step(world);
        Assert.Equal(Vector2d.Zero, sensor.Center);
        Assert.Equal(new LSCollider2D[] { first, last }, overlaps);
        sensor.OnOverlapEnter -= overlaps.Add;
        sensor.OnOverlapStay += overlaps.Add;
        overlaps.Clear();

        var candidate = new LSCircleCollider2D(Fixed64.Half) { IsActive = false };
        var body = new SolidBody2D(new TestMatterAgent(world), candidate) { Mass = Fixed64.One };
        var before = world.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        Assert.Throws<OverflowException>(() => candidate.InitializeWithNoBody(Agent(world, Fixed64.One)));
        Assert.Throws<OverflowException>(() => body.Initialize(new Vector2d(1, 1)));
        Assert.False(candidate.IsActive);
        Assert.False(candidate.HasHostBinding);
        Assert.Equal(0, candidate.LifetimeVersion);
        Assert.False(body.Active);
        Assert.Equal(-1, body.DynamicId);
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(1, service.BodyCount);
        AssertRegistry(service.ColliderRegistry, owner.Collider, first, last, candidate);
        Assert.Same(surface, last.StaticSurface);
        Assert.Equal(before, world.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Step(world);
        Assert.Equal(new LSCollider2D[] { first, last }, overlaps);

        world.Reset();
        body.Initialize(new Vector2d(1, 1));
        Assert.Equal(0, ((IPhysicsColliderRegistryItem)candidate).ReplayOrder);
        Assert.True(service.TryGetColliderById(candidate.Id, out var live));
        Assert.Same(candidate, live);
    }

    [Fact]
    public void SpatialExhaustionPreservesRegistrationAndOverlapHistory()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var world = scene.Context;
        world.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        var service = world.Physics;
        var agent = new TestMatterAgent(world, new FixedTransform(new Vector3d(0, 3, 0), FixedQuaternion.Identity, Vector3d.One));
        var owner = new SolidBody(agent, new LSSphereCollider { Radius = Fixed64.Half });
        owner.Initialize(new Vector3d(0, 3, 0), FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var sensor = owner.AttachCollider(1, new Vector3d(0, -3, 0), Fixed64.Half, PhysicsLayerMask.All);
        var overlaps = new List<LSCollider>();
        sensor.OnOverlapEnter += overlaps.Add;

        var first = MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave);
        var last = MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave);
        first.InitializeWithNoBody(Agent(world, -Fixed64.Two));
        Seed(service.ColliderRegistry, int.MaxValue - 1);
        last.InitializeWithNoBody(Agent(world, Fixed64.Two));
        using var surface = service.CreateStaticSurface(new[] { last, first });
        Step(world);
        Assert.Equal(Vector3d.Zero, sensor.Center);
        Assert.Equal(new LSCollider[] { first, last }, overlaps);
        sensor.OnOverlapEnter -= overlaps.Add;
        sensor.OnOverlapStay += overlaps.Add;
        overlaps.Clear();

        var candidate = new LSSphereCollider { Radius = Fixed64.Half, IsActive = false };
        var body = new SolidBody(new TestMatterAgent(world), candidate) { Mass = Fixed64.One };
        var before = world.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);
        Assert.Throws<OverflowException>(() => candidate.InitializeWithNoBody(Agent(world, Fixed64.One)));
        Assert.Throws<OverflowException>(() => body.Initialize(Vector3d.One, FixedQuaternion.Identity));
        Assert.False(candidate.IsActive);
        Assert.False(candidate.HasHostBinding);
        Assert.Equal(0, candidate.LifetimeVersion);
        Assert.False(body.Active);
        Assert.Equal(-1, body.DynamicId);
        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Equal(1, service.BodyCount);
        AssertRegistry(service.ColliderRegistry, owner.Collider, first, last, candidate);
        Assert.Same(surface, last.StaticSurface);
        Assert.Equal(before, world.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Step(world);
        Assert.Equal(new LSCollider[] { first, last }, overlaps);

        world.Reset();
        body.Initialize(Vector3d.One, FixedQuaternion.Identity);
        Assert.Equal(0, ((IPhysicsColliderRegistryItem)candidate).ReplayOrder);
        Assert.True(service.TryGetColliderById(candidate.Id, out var live));
        Assert.Same(candidate, live);
    }

    private static void AssertRegistry<T>(ColliderRegistry<T> registry, T owner, T first, T last, T candidate)
        where T : class, IPhysicsColliderRegistryItem
    {
        Assert.Equal(-1, candidate.Id);
        Assert.Equal(-1, candidate.ServiceIndex);
        Assert.Equal(-1, candidate.ReplayOrder);
        Assert.Equal(3, registry.Count);
        Assert.Equal(3, registry.PeakCount);
        Assert.False(registry.TryGetById(3, out _));
        Assert.True(registry.TryGetById(last.Id, out var found));
        Assert.Same(last, found);
        Assert.Equal(int.MaxValue - 1, last.ReplayOrder);
        Assert.Equal(new[] { owner, first, last }, registry.PrepareReplayColliders().AsReadOnlySpan().ToArray());
    }

    [Fact]
    public void ExhaustedRegistryCannotConsumeARecycledSlotOnRetry()
    {
        var registry = new ColliderRegistry<LSCollider2D>();
        var removed = new LSCircleCollider2D(Fixed64.One);
        var survivor = new LSCircleCollider2D(Fixed64.One);
        int slot = registry.Register(removed);
        Seed(registry, int.MaxValue - 1);
        registry.Register(survivor);
        Assert.True(registry.Remove(removed));

        for (int attempt = 0; attempt < 2; attempt++)
        {
            Assert.Throws<OverflowException>(() => registry.Register(removed));
            Assert.False(registry.TryGetById(slot, out _));
            Assert.Equal(-1, removed.Id);
            Assert.Equal(1, registry.Count);
            Assert.Same(survivor, registry[0]);
            Assert.Equal(survivor.Id, registry.FirstRegistrationId);
        }
    }

    private static void Step(GravitasWorldContext world)
    {
        world.Simulate();
        world.LateSimulate();
    }
}
