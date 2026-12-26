using Chronicler.Hashing;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class ContinuousCollision2DTests
{
    [Fact]
    public void RelativeSweep_ShouldPlaceTheAnchorOnTheMovingBoxAtImpact()
    {
        using var context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        var source = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        var target = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(1, 6)), new Vector2d(3, 1), immovable: false);
        target.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.ApplyCollisionLinearVelocityDelta(new Vector2d(0, -2));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();

        source.TryGetDynamicRelativeContinuousCollisionHit(target, source.Position, new Vector2d(4, 0),
            Fixed64.Half, (Fixed64)4, Fixed64.Zero, out var hit, out var closingSpeed).Should().BeTrue();
        hit.Collider.Should().BeSameAs(target.Collider);
        hit.Distance.Should().Be(Fixed64.Two);
        closingSpeed.Should().Be((Fixed64)4);
        hit.Normal.Should().Be(Vector2d.Left);
        hit.Anchor.Origin.Should().Be(new Vector2d(3, 0));
        hit.Anchor.LocalPoint.Should().Be(Vector2d.Left * Fixed64.Half);
        hit.Point.Should().Be(Vector2d.Right * Fixed64.FromFraction(5, 2));
        target.Collider.Center.Should().Be(new Vector2d(3, 1));
    }

    [Fact]
    public void RelativeSweep_ShouldRejectSubthresholdTravelDespiteCrossingTheBoxFace()
    {
        using var context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        Fixed64 travel = Fixed64.FromFraction(1, 8192);
        var source = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        var target = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(1, 4)),
            new Vector2d(Fixed64.One + travel * Fixed64.Half, Fixed64.Zero), immovable: false);
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();

        source.TryGetDynamicRelativeContinuousCollisionHit(target, source.Position, Vector2d.Right * travel,
            Fixed64.Half, travel, Fixed64.Zero, out _, out _).Should().BeFalse();
        source.TryGetDynamicRelativeContinuousCollisionHit(target, source.Position, Vector2d.Right,
            Fixed64.Half, Fixed64.One, Fixed64.Zero, out var hit, out _).Should().BeTrue();
        hit.Distance.Should().Be(travel * Fixed64.Half);
    }

    [Theory]
    [InlineData(ColliderType2D.Circle)]
    [InlineData(ColliderType2D.AABox)]
    [InlineData(ColliderType2D.ConvexPolygon)]
    [InlineData(ColliderType2D.Capsule)]
    [InlineData(ColliderType2D.Compound)]
    public void DynamicRelativeCircleHit_ShouldNotConstructSyntheticEndpoint(ColliderType2D targetType)
    {
        using var context = CreateLimitWorld(out Fixed64 targetX);
        var (source, target) = CreateApproachingPair(context, targetX, targetType);
        target.ApplyCollisionLinearVelocityDelta(Vector2d.Left * (Fixed64)3);
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();

        source.TryGetDynamicRelativeContinuousCollisionHit(
                target,
                source.Position,
                Vector2d.Right,
                Fixed64.Half,
                Fixed64.One,
                Fixed64.Zero,
                out Physics2DHit hit,
                out _)
            .Should()
            .BeTrue();
        hit.Distance.Should().Be(Fixed64.One / (Fixed64)4);
        hit.Normal.Should().Be(Vector2d.Left);
        hit.Collider.Should().BeSameAs(target.Collider);
        hit.Point.Should().Be(new Vector2d(targetX - Fixed64.FromFraction(5, 4), Fixed64.Zero));
        target.Collider.Center.Should().Be(target.Position);
    }

    [Fact]
    public void ContinuousCircleNearLimit_ShouldResolveBeforePassingTheMovingBox()
    {
        using var context = CreateLimitWorld(out Fixed64 targetX);
        var (source, target) = CreateApproachingPair(context, targetX, ColliderType2D.AABox);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.AddLinearImpulse(Vector2d.Right);
        target.AddLinearImpulse(Vector2d.Left * (Fixed64)3);

        context.Simulate();
        context.LateSimulate();

        source.LastContinuousCollisionToiIterationCount.Should().BeGreaterThan(0);
        source.Position.X.Should().BeLessThan(target.Position.X);
        source.LinearVelocity.X.Should().BeLessThanOrEqualTo(target.LinearVelocity.X);
    }

    private static GravitasWorldContext CreateLimitWorld(out Fixed64 targetX)
    {
        GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        context.SetFrameRate(1);
        context.Environment.Gravity = Fixed64.Zero;
        targetX = Fixed64.MaxValue - Fixed64.FromFraction(3, 2);
        context.World.TryAddGrid(
                new GridConfiguration(
                    new Vector3d(targetX - (Fixed64)16, Fixed64.Zero, (Fixed64)(-4)),
                    new Vector3d(Fixed64.MaxValue.Floor(), Fixed64.Zero, (Fixed64)4)),
                out _)
            .Should()
            .BeTrue();
        return context;
    }

    private static (SolidBody2D Source, SolidBody2D Target) CreateApproachingPair(
        GravitasWorldContext context, Fixed64 targetX, ColliderType2D targetType)
    {
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(targetX - Fixed64.Two, Fixed64.Zero),
            immovable: false);
        SolidBody2D target = CreateBody(
            context,
            targetType == ColliderType2D.AABox
                ? new LSAABBoxCollider2D(new Vector2d(1, 2))
                : CreateCollider(targetType),
            new Vector2d(targetX, Fixed64.Zero),
            immovable: false);
        target.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        return (source, target);
    }

    [Theory]
    [InlineData(ColliderType2D.Compound, -6, false)]
    [InlineData(ColliderType2D.Compound, -5, false)]
    [InlineData(ColliderType2D.Capsule, -6, true)]
    [InlineData(ColliderType2D.Capsule, -5, true)]
    [InlineData(ColliderType2D.Capsule, -8, false)]
    public void ObliqueCircleSweep_ShouldPreserveRoundedWitnessAcrossOrigins(
        ColliderType2D type, int targetYQuarters, bool rotate)
    {
        using var context = CreateContext(frameRate: 1);
        var source = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), Vector2d.Zero, immovable: false);
        var target = CreateBody(context, CreateCollider(type), Vector2d.Zero, immovable: false);
        if (rotate)
            target.SetRotation(Fixed64.FromFraction(1, 3));

        // Overflow both axes. Match the low bits of the origins so halfway
        // cases round identically, for both even and odd starting coordinates.
        var shift = new Vector2d(
            Fixed64.MaxValue - Fixed64.FromFraction(7, 2) - Fixed64.MinIncrement,
            Fixed64.MinValue + Fixed64.FromFraction(11, 4));
        Vector2d oneRaw = Vector2d.One * Fixed64.MinIncrement;
        Sweep(shift).Should().Be(Sweep(Vector2d.Zero));
        Sweep(shift + oneRaw).Should().Be(Sweep(oneRaw));

        (Fixed64 Distance, Vector2d Normal, Vector2d Offset) Sweep(Vector2d origin)
        {
            source.SetPosition(origin);
            target.SetPosition(origin + new Vector2d(Fixed64.Two, Fixed64.FromFraction(targetYQuarters, 4)));
            QueryDetection2D.TrySweepMoverShape(source.Collider, new Vector2d(4, -3), target.Collider,
                out var hit).Should().BeTrue();
            hit.Collider.Should().BeSameAs(target.Collider);
            hit.Anchor.TryGetOffsetFrom(target.Collider.Center, out var offset).Should().BeTrue();
            return (hit.Distance, hit.Normal, offset);
        }
    }

    [Fact]
    public void CircleMoverNearLowerLimit_ShouldRetainInitialOverlapAndRejectRecedingCapsule()
    {
        using var context = CreateContext(frameRate: 1);
        var start = new Vector2d(Fixed64.MinValue + Fixed64.Two, Fixed64.Zero);
        var circle = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), start, immovable: false);
        var capsule = CreateBody(context, new LSCapsuleCollider2D(Fixed64.Half, Fixed64.Two),
            start - Vector2d.Right * Fixed64.Half, immovable: false);
        Vector2d travel = Vector2d.Left * (Fixed64)4;
        QueryDetection2D.TrySweepMoverShape(circle.Collider, travel, capsule.Collider, out var hit)
            .Should().BeTrue();
        hit.Distance.Should().Be(Fixed64.Zero);
        hit.Normal.Should().Be(Vector2d.Right);

        capsule.SetPosition(start + Vector2d.Right * Fixed64.Two);
        QueryDetection2D.TrySweepMoverShape(circle.Collider, travel, capsule.Collider, out _)
            .Should().BeFalse();
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void ObliqueCircleBoxSweep_ShouldPreserveFullRelativeTravel(bool reverse)
    {
        using var context = CreateContext(frameRate: 1);
        Fixed64 x = Fixed64.MaxValue - Fixed64.FromFraction(3, 2);
        var circle = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(x - Fixed64.Two, Fixed64.Zero), immovable: false);
        var box = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(1, 2)),
            new Vector2d(x, Fixed64.Zero), immovable: false);
        var travel = new Vector2d(4, -3);
        var mover = reverse ? box : circle;
        var target = reverse ? circle : box;

        // A unit gap closes one quarter of the way along the 3-4-5 chord.
        QueryDetection2D.TrySweepMoverShape(mover.Collider, reverse ? -travel : travel,
            target.Collider, out var hit).Should().BeTrue();
        hit.Distance.Should().Be(Fixed64.FromFraction(5, 4));
        hit.Normal.Should().Be(reverse ? Vector2d.Right : Vector2d.Left);
        hit.Collider.Should().BeSameAs(target.Collider);
    }

    [Fact]
    public void DynamicRelativeHits_ShouldPreserveOneRawPhysicalDistanceOrdering()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero,
            immovable: false);
        SolidBody2D farther = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)11 + Fixed64.MinIncrement, Fixed64.Zero),
            immovable: false);
        SolidBody2D nearer = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)11, Fixed64.Zero),
            immovable: false);
        Vector2d displacement = Vector2d.Right * (Fixed64)100_000;
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();

        source.TryGetDynamicRelativeContinuousCollisionHit(
                farther,
                source.Position,
                displacement,
                Fixed64.Half,
                (Fixed64)100_000,
                Fixed64.Zero,
                out Physics2DHit fartherHit,
                out Fixed64 fartherClosingSpeed)
            .Should()
            .BeTrue();
        source.TryGetDynamicRelativeContinuousCollisionHit(
                nearer,
                source.Position,
                displacement,
                Fixed64.Half,
                (Fixed64)100_000,
                Fixed64.Zero,
                out Physics2DHit nearerHit,
                out Fixed64 nearerClosingSpeed)
            .Should()
            .BeTrue();

        (fartherHit.Distance - nearerHit.Distance)
            .Should()
            .Be(Fixed64.MinIncrement);
        farther.Collider.Id.Should().BeLessThan(nearer.Collider.Id);
        ContinuousCollisionCandidateOrdering.ShouldReplaceHit(
                nearerHit,
                nearerClosingSpeed,
                true,
                true,
                fartherHit,
                fartherClosingSpeed)
            .Should()
            .BeTrue();
    }

    [Fact]
    public void ContinuousMode_PiecewiseOutAndReturn2DTarget_ShouldBlockTranslationalSource()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 4;
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)(-5), Fixed64.Zero),
            immovable: false);
        SolidBody2D target = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(Fixed64.Zero, (Fixed64)3),
            immovable: false);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)10);
        target.ApplyCollisionLinearVelocityDelta(new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        target.ApplyContinuousCollisionHandoffState(
                Vector2d.Zero,
                Fixed64.Zero,
                new Vector2d(Fixed64.Zero, (Fixed64)6),
                Fixed64.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.LastContinuousCollisionToiIterationCount.Should().BeGreaterThan(0);
        source.Position.X.Should().BeLessThan((Fixed64)5);
    }

    [Fact]
    public void ContinuousMode_PiecewiseOutAndReturn2DTarget_ShouldReceiveKinematicHandoff()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        SolidBody2D target = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(Fixed64.Zero, (Fixed64)3),
            immovable: false);
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)(-5), Fixed64.Zero),
            immovable: false,
            isKinematic: true);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.Agent.Transform.LocalPosition = new Vector3d(
            (Fixed64)5,
            Fixed64.Zero,
            Fixed64.Zero);
        target.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        target.ApplyContinuousCollisionHandoffState(
                Vector2d.Zero,
                Fixed64.Zero,
                new Vector2d(Fixed64.Zero, (Fixed64)6),
                Fixed64.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.LastContinuousCollisionToiIterationCount.Should().Be(1);
        target.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void ContinuousMode_TargetReversingAtTouchBoundary_ShouldUseSeparatingSegment()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)(-5), Fixed64.Zero),
            immovable: false);
        SolidBody2D target = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(Fixed64.Zero, (Fixed64)4),
            immovable: false);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)10);
        target.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        target.ApplyContinuousCollisionHandoffState(
                new Vector2d(Fixed64.Zero, Fixed64.One),
                Fixed64.Zero,
                new Vector2d(Fixed64.Zero, (Fixed64)6),
                Fixed64.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.LastContinuousCollisionToiIterationCount.Should().Be(0);
        source.Position.X.Should().Be((Fixed64)5);
    }

    [Fact]
    public void ContinuousMode_PiecewiseCandidateRegistrationOrder_ShouldNotChangeOutcome()
    {
        var collisionFirst = RunPiecewiseRegistrationScenario(
            collisionTargetFirst: true);
        var decoyFirst = RunPiecewiseRegistrationScenario(
            collisionTargetFirst: false);

        collisionFirst.SourcePosition.Should().Be(decoyFirst.SourcePosition);
        collisionFirst.SourceVelocity.Should().Be(decoyFirst.SourceVelocity);
        collisionFirst.TargetPosition.Should().Be(decoyFirst.TargetPosition);
        collisionFirst.TargetVelocity.Should().Be(decoyFirst.TargetVelocity);
        collisionFirst.ToiIterations.Should().Be(decoyFirst.ToiIterations);
    }

    [Fact]
    public void ContinuousMode_PiecewiseCandidateReplay_ShouldBeRepeatable()
    {
        var first = RunPiecewiseRegistrationScenario(collisionTargetFirst: false);
        var repeated = RunPiecewiseRegistrationScenario(collisionTargetFirst: false);

        repeated.Should().Be(first);
    }

    [Fact]
    public void PiecewiseMovingPairReduction_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)(-5), Fixed64.Zero),
            immovable: false);
        SolidBody2D target = CreatePiecewiseTarget(context, Fixed64.Zero);
        source.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)10);
        target.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        target.ApplyContinuousCollisionHandoffState(
            Vector2d.Zero,
            Fixed64.Zero,
            new Vector2d(Fixed64.Zero, (Fixed64)6),
            Fixed64.Zero,
            Fixed64.Half);

        void ReduceTrajectory()
        {
            _ = source.TryGetDynamicRelativeContinuousCollisionHit(
                target,
                source.Position,
                Vector2d.Right * (Fixed64)10,
                Fixed64.Half,
                (Fixed64)10,
                Fixed64.Zero,
                out _,
                out _);
        }

        ReduceTrajectory();
        AllocationTestHelper.MeasureSteadyState(ReduceTrajectory)
            .Should()
            .Be(0);
    }

    private static (
        Vector2d SourcePosition,
        Vector2d SourceVelocity,
        Vector2d TargetPosition,
        Vector2d TargetVelocity,
        int ToiIterations,
        ChronicleHash ReplayHash) RunPiecewiseRegistrationScenario(
            bool collisionTargetFirst)
    {
        using GravitasWorldContext context = CreateContext(frameRate: 1, extent: 64);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        SolidBody2D source = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d((Fixed64)(-5), Fixed64.Zero),
            immovable: false);
        SolidBody2D collisionTarget;
        SolidBody2D decoy;
        if (collisionTargetFirst)
        {
            collisionTarget = CreatePiecewiseTarget(context, Fixed64.Zero);
            decoy = CreatePiecewiseTarget(context, (Fixed64)(-4));
        }
        else
        {
            decoy = CreatePiecewiseTarget(context, (Fixed64)(-4));
            collisionTarget = CreatePiecewiseTarget(context, Fixed64.Zero);
        }

        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)10);
        collisionTarget.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        decoy.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Zero, (Fixed64)(-6)));
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        collisionTarget.ApplyContinuousCollisionHandoffState(
            new Vector2d(Fixed64.Zero, Fixed64.Zero),
            Fixed64.Zero,
            new Vector2d(Fixed64.Zero, (Fixed64)6),
            Fixed64.Zero,
            Fixed64.Half);
        decoy.ApplyContinuousCollisionHandoffState(
            new Vector2d((Fixed64)(-4), Fixed64.Zero),
            Fixed64.Zero,
            new Vector2d(Fixed64.Zero, (Fixed64)6),
            Fixed64.Zero,
            Fixed64.Half);

        source.LateSimulate(updateSleepState: false, updateColliderState: true);

        return (
            source.Position,
            source.LinearVelocity,
            collisionTarget.Position,
            collisionTarget.LinearVelocity,
            source.LastContinuousCollisionToiIterationCount,
            context.ComputeReplayHash(GravitasReplayHashMode.Authoritative));
    }

    private static SolidBody2D CreatePiecewiseTarget(
        GravitasWorldContext context,
        Fixed64 x) =>
        CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(x, (Fixed64)3),
            immovable: false);
}
