using Chronicler.Hashing;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

/// <content>Verifies the order of retained pairs in the native and Mixed replay sections.</content>
public sealed partial class ReplayHashBranchCoverageTests
{
    [Theory]
    [InlineData(GravitasReplayHashMode.Authoritative)]
    [InlineData(GravitasReplayHashMode.AuthoritativeWithSolverCaches)]
    public void NativeReplayPairs_ShouldInterleaveOwnersByEarlierEndpointAfterSlotReuse(GravitasReplayHashMode mode)
    {
        using GravitasWorldContext context = CreateMixedContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.Environment.Gravity = Fixed64.Zero;

        // Both movers will reuse slots lower than any trigger. Each owns enough
        // contacts to grow beyond the collider's small link storage.
        var spare3D = CreateBodylessSphere3D(context, Vector3d.Zero);
        var spare2D = CreateBodylessCircle2D(context, Vector2d.Zero);
        var next3D = CreateBodylessSphere3D(context, Vector3d.Zero);
        var next2D = CreateBodylessCircle2D(context, Vector2d.Zero);
        var triggers3D = new LSSphereCollider[8];
        var triggers2D = new LSCircleCollider2D[8];
        for (int i = 0; i < triggers3D.Length; i++)
        {
            triggers3D[i] = CreateBodylessSphere3D(context, Vector3d.Zero);
            triggers2D[i] = CreateBodylessCircle2D(context, Vector2d.Zero);
            triggers3D[i].IsTrigger = true;
            triggers2D[i].IsTrigger = true;
        }

        Fixed64 offset = (Fixed64)3 / (Fixed64)4;
        next3D.Deactivate();
        next2D.Deactivate();
        var left3D = CreateBody3D(context, -Vector3d.Right * offset);
        var left2D = CreateBody2D(context, -Vector2d.Right * offset).Collider;
        spare3D.Deactivate();
        spare2D.Deactivate();
        var right3D = CreateBody3D(context, Vector3d.Right * offset);
        var right2D = CreateBody2D(context, Vector2d.Right * offset).Collider;
        right3D.Id.Should().BeLessThan(left3D.Id);
        right2D.Id.Should().BeLessThan(left2D.Id);

        context.Simulate();
        context.LateSimulate();
        var spatial = context.Physics.PrepareReplayColliders();
        var planar = context.Physics2D.PrepareReplayColliders();
        var expected3D = new ChronicleHashWriter();
        var expected2D = new ChronicleHashWriter();
        // Registration order is trigger 0 through 7, then left and right.
        // Each trigger contributes its left pair immediately before its right.
        for (int i = 0; i < triggers3D.Length; i++)
        {
            left3D.TryGetCollisionPair(triggers3D[i].Id, out var first3D).Should().BeTrue();
            right3D.TryGetCollisionPair(triggers3D[i].Id, out var second3D).Should().BeTrue();
            first3D!.ContributeReplayHash(ref expected3D, mode);
            second3D!.ContributeReplayHash(ref expected3D, mode);
            left2D.TryGetCollisionPair(triggers2D[i].Id, out var first2D).Should().BeTrue();
            right2D.TryGetCollisionPair(triggers2D[i].Id, out var second2D).Should().BeTrue();
            first2D!.ContributeReplayHash(ref expected2D, mode);
            second2D!.ContributeReplayHash(ref expected2D, mode);
        }

        ChronicleHash Spatial() => Hash((ref ChronicleHashWriter writer) =>
            context.Physics.ContributeReplayPairs(ref writer, mode, spatial));
        ChronicleHash Planar() => Hash((ref ChronicleHashWriter writer) =>
            context.Physics2D.ContributeReplayPairs(ref writer, mode, planar));

        Spatial().Should().Be(expected3D.ToHash());
        Planar().Should().Be(expected2D.ToHash());
        Spatial().Should().Be(expected3D.ToHash());
        Planar().Should().Be(expected2D.ToHash());

        AllocationTestHelper.MeasureSteadyState(() => context.ComputeReplayHash(mode)).Should().Be(0);

        foreach (var trigger in triggers3D) trigger.Deactivate();
        foreach (var trigger in triggers2D) trigger.Deactivate();
        spatial = context.Physics.PrepareReplayColliders();
        planar = context.Physics2D.PrepareReplayColliders();
        Spatial().Should().Be(new ChronicleHashWriter().ToHash());
        Planar().Should().Be(new ChronicleHashWriter().ToHash());
    }

    [Theory]
    [InlineData(GravitasReplayHashMode.Authoritative)]
    [InlineData(GravitasReplayHashMode.AuthoritativeWithSolverCaches)]
    public void MixedReplayPairs_ShouldWriteSpatialThenPlanarRegistrationOrderAfterSlotReuse(GravitasReplayHashMode mode)
    {
        using GravitasWorldContext context = CreateMixedContext();
        context.Environment.Gravity = Fixed64.Zero;
        var spare3D = CreateBodylessSphere3D(context, Vector3d.Zero);
        var spare2D = CreateBodylessCircle2D(context, Vector2d.Zero);
        Fixed64 offset = (Fixed64)3 / (Fixed64)4;
        var left = CreateBody3D(context, -Vector3d.Right * offset);
        var first = CreateBodylessCircle2D(context, Vector2d.Zero);
        spare3D.Deactivate();
        spare2D.Deactivate();
        var right = CreateBody3D(context, Vector3d.Right * offset);
        var second = CreateBodylessCircle2D(context, Vector2d.Zero);
        first.IsTrigger = second.IsTrigger = true;
        right.Id.Should().BeLessThan(left.Id);
        second.Id.Should().BeLessThan(first.Id);

        context.Simulate();
        context.LateSimulate();
        context.MixedCollisions.ActivePairCount.Should().Be(4);
        var spatial = context.Physics.PrepareReplayColliders();
        var planar = context.Physics2D.PrepareReplayColliders();

        // Triggers leave both poses unchanged, so each expected pair can be
        // reconstructed from its contact without reading the service dictionary.
        var expected = new ChronicleHashWriter();
        var manifold = new ContactManifold();
        foreach (var sphere in new[] { left, right })
        foreach (var circle in new[] { first, second })
        {
            CollisionDetectionMixed.TryBuildDiscreteManifold(sphere, circle, manifold).Should().BeTrue();
            var pair = new CollisionPairMixed(sphere, circle);
            pair.MarkColliding(context.FrameCount, manifold);
            pair.ContributeReplayHash(ref expected, mode);
        }

        ChronicleHash Mixed() => Hash((ref ChronicleHashWriter writer) =>
            context.MixedCollisions.ContributeReplayPairs(ref writer, mode, spatial, planar));
        Mixed().Should().Be(expected.ToHash());
        Mixed().Should().Be(expected.ToHash());
        AllocationTestHelper.MeasureSteadyState(() => context.ComputeReplayHash(mode)).Should().Be(0);

        first.Deactivate();
        second.Deactivate();
        context.MixedCollisions.ActivePairCount.Should().Be(0);
        Mixed().Should().Be(new ChronicleHashWriter().ToHash());
    }
}
