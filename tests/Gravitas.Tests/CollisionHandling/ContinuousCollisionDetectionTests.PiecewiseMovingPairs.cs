using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void RelativeSweep_ShouldRejectSubthresholdTravelDespiteCrossingTheCuboidFace()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        Fixed64 travel = Fixed64.FromFraction(1, 8192);
        var source = scenario.CreateSphere(Vector3d.Zero);
        var target = scenario.CreateCuboid(Vector3d.Right * (Fixed64.One + travel * Fixed64.Half));
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();

        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
            target.Body, Vector3d.Zero, Vector3d.Right * travel,
            Fixed64.Half, travel, Fixed64.Zero, out _, out _).Should().BeFalse();
        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
            target.Body, Vector3d.Zero, Vector3d.Right,
            Fixed64.Half, Fixed64.One, Fixed64.Zero, out var hit, out _).Should().BeTrue();
        hit.Distance.Should().Be(travel * Fixed64.Half);
    }

    [Fact]
    public void DynamicRelativeSphereHit_ShouldNotConstructSyntheticEndpoint()
    {
        using PhysicsScenarioBuilder scene = CreateCcdScenario();
        GravitasWorldContext context = scene.Context;
        Vector3d center = AddLimitGrid(context, negative: false);
        Fixed64 targetX = center.X;
        SolidBody source = scene.CreateSphere(center - Vector3d.Right * Fixed64.Two).Body;
        SolidBody target = scene.CreateSphere(center).Body;
        target.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.ApplyCollisionVelocityState(
            Vector3d.Left * (Fixed64)3,
            Vector3d.Zero);
        context.AdvanceLateSimulateToken();
        target.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        target.SampleContinuousCollisionPosition(Fixed64.One).X
            .Should()
            .Be(targetX - (Fixed64)3);

        source.TryGetDynamicRelativeContinuousCollisionHit(
                target,
                source.Position3d,
                Vector3d.Right,
                Fixed64.Half,
                Fixed64.One,
                Fixed64.Zero,
                out Physics3DHit hit,
                out Fixed64 closingSpeed)
            .Should()
            .BeTrue();
        hit.Distance.Should().Be(Fixed64.One / (Fixed64)4);
        hit.Normal.Should().Be(Vector3d.Left);
        hit.Direction.Should().Be(Vector3d.Right);
        closingSpeed.Should().Be((Fixed64)4);
        // The moving target travels 3/4 unit left before its near surface is struck.
        hit.Point.Should().Be(new Vector3d(targetX - Fixed64.FromFraction(5, 4), Fixed64.Zero, Fixed64.Zero));
    }

    [Theory]
    [InlineData(1, false)]
    [InlineData(1, true)]
    [InlineData(-1, false)]
    [InlineData(-1, true)]
    [InlineData(1, false, true)]
    [InlineData(-1, true, true)]
    [InlineData(1, false, true, true)]
    [InlineData(-1, true, true, true)]
    [InlineData(0, true, true)]
    [InlineData(0, false, true)]
    public void RelativeSphereSweep_ShouldKeepObliqueTravelAndTargetOffsets(
        int limitSign, bool reverse, bool offset = false, bool radial = false)
    {
        using PhysicsScenarioBuilder scene = CreateCcdScenario();
        Vector3d axis = limitSign < 0 ? Vector3d.Left : Vector3d.Right;
        Vector3d center = limitSign == 0 ? Vector3d.Zero : AddLimitGrid(scene.Context, limitSign < 0);
        Vector3d arm = offset ? axis * Fixed64.Quarter : Vector3d.Zero;
        var sphere = scene.CreateBody(new LSSphereCollider { LocalOffset = arm },
            center - axis * Fixed64.Two - arm, FixedQuaternion.Identity);
        LSCollider shape = radial ? new LSSphereCollider() : new LSCuboidCollider { Size = new Vector3d(1, 2, 2) };
        shape.LocalOffset = arm;
        var other = scene.CreateBody(shape, center - arm, FixedQuaternion.Identity);
        Vector3d travel = ((radial ? Vector3d.Zero : Vector3d.Up) - axis) * (Fixed64)3;
        SolidBody source = reverse ? other.Body : sphere.Body;
        SolidBody target = reverse ? sphere.Body : other.Body;
        Vector3d displacement = reverse ? travel : axis;
        target.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.AddLinearImpulse(reverse ? axis : travel);
        scene.Context.AdvanceLateSimulateToken();
        scene.Context.Physics.PrepareContinuousCollisionFrame();
        uint version = shape.RuntimeShapeVersion;

        source.TryGetDynamicRelativeContinuousCollisionHit(
            target, source.Position3d, displacement, source.ResolveContinuousCollisionProxyRadius(),
            displacement.Magnitude, Fixed64.Zero, out Physics3DHit hit, out Fixed64 closing)
            .Should().BeTrue();

        // Both pairs close one unit in a quarter step. On the cuboid the
        // contact is still 1/4 unit inside the edge of the near face.
        hit.Distance.Should().Be(displacement.Magnitude * Fixed64.Quarter);
        hit.Normal.Should().Be(reverse ? axis : -axis);
        hit.Point.Should().Be(center - axis * Fixed64.FromFraction(5, 4));
        hit.Direction.Should().Be(displacement.Normalized);
        closing.Should().Be((Fixed64)4);
        shape.Center.Should().Be(center);
        shape.RuntimeShapeVersion.Should().Be(version);
    }

    [Theory]
    [InlineData(nameof(LSCapsuleCollider))]
    [InlineData(nameof(LSCylinderCollider))]
    [InlineData(nameof(LSConeCollider))]
    [InlineData(nameof(LSMeshCollider))]
    [InlineData(nameof(LSCompoundCollider))]
    [InlineData(nameof(LSCompoundCollider), true)]
    public void ObliqueSweep_ShouldMatchInteriorGeometryWhenTwoAxesOverflow(string shape, bool miss = false)
    {
        var interior = Sweep(atLimit: false);
        Sweep(atLimit: true).Should().Be(interior);

        (Fixed64 Distance, Vector3d Normal, Vector3d Point, Fixed64 Closing) Sweep(bool atLimit)
        {
            using PhysicsScenarioBuilder scene = CreateCcdScenario();
            Vector3d center = atLimit
                ? AddLimitGrid(scene.Context, negative: false, diagonal: true)
                : new Vector3d(-Fixed64.MinIncrement, Fixed64.Zero, -Fixed64.MinIncrement);
            LSCollider collider = shape switch
            {
                nameof(LSCapsuleCollider) => new LSCapsuleCollider(ColliderShapeDefinition.Capsule(Fixed64.Half, Fixed64.Two)),
                nameof(LSCylinderCollider) => new LSCylinderCollider(ColliderShapeDefinition.Cylinder(Fixed64.Half, Fixed64.Two)),
                nameof(LSConeCollider) => new LSConeCollider(ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.Two)),
                nameof(LSMeshCollider) => MeshTestFixtures.CreateConvexCube(),
                _ => new LSCompoundCollider(
                    CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero),
                    CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Up * Fixed64.Two))
            };
            // Passing below the cuboid misses both parts but reaches the compound proxy.
            var source = scene.CreateSphere(center - new Vector3d(2, miss ? 1 : 0, 2));
            var target = scene.CreateBody(collider, center, FixedQuaternion.Identity);
            target.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            target.Body.AddLinearImpulse(new Vector3d(-3, 1, -4));
            scene.Context.AdvanceLateSimulateToken();
            scene.Context.Physics.PrepareContinuousCollisionFrame();
            LSCollider leaf = collider is LSCompoundCollider group ? group.GetPartCollider(0) : collider;
            var bounds = leaf.Bounds;
            Vector3d originalCenter = leaf.Center;
            uint version = leaf.RuntimeShapeVersion;
            uint dependency = leaf.ContactDependencyVersion;

            source.Body.TryGetDynamicRelativeContinuousCollisionHit(
                target.Body, source.Body.Position3d, Vector3d.Right, Fixed64.Half, Fixed64.One,
                Fixed64.Zero, out Physics3DHit hit, out Fixed64 closing).Should().Be(!miss);

            leaf.Center.Should().Be(originalCenter);
            leaf.Bounds.Should().Be(bounds);
            leaf.RuntimeShapeVersion.Should().Be(version);
            leaf.ContactDependencyVersion.Should().Be(dependency);
            return miss ? default : (hit.Distance, hit.Normal, hit.Point - center, closing);
        }
    }

    [Theory]
    [InlineData(false, 0)]
    [InlineData(true, 0)]
    [InlineData(true, -1)]
    public void ObliqueSweep_ShouldReachMeshAcrossLongChord(bool longChord, int translation)
    {
        using PhysicsScenarioBuilder scene = CreateCcdScenario();
        var source = scene.CreateSphere(new Vector3d(2 + translation, 3, 0));
        var mesh = new LSMeshCollider(
            new[] { new Vector3d(-4, -4, -4), new Vector3d(4, 4, -4),
                    new Vector3d(-4, -4, 4), new Vector3d(4, 4, 4) },
            new[] { 0, 2, 1, 1, 2, 3 }, MeshColliderMode.Convex, MeshInertiaPolicy.SurfaceApproximation);
        var target = scene.CreateBody(mesh, new Vector3d(translation, 0, 0), FixedQuaternion.Identity);
        target.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.Body.AddLinearImpulse(Vector3d.Left * Fixed64.Two);
        scene.Context.AdvanceLateSimulateToken();
        scene.Context.Physics.PrepareContinuousCollisionFrame();
        Fixed64 distance = longChord ? Fixed64.MaxValue - Fixed64.Two : (Fixed64)8;

        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
            target.Body, source.Body.Position3d, Vector3d.Right * distance, Fixed64.Half, distance,
            Fixed64.Zero, out Physics3DHit hit, out _).Should().BeTrue();
        // The relative distance to first touch on x = y is 1 - sqrt(1/2).
        Fixed64 entry = Fixed64.One - FixedMath.Sqrt(Fixed64.Half);
        Fixed64 expected = longChord ? entry : entry * Fixed64.FromFraction(4, 5);
        FixedMath.Abs(hit.Distance - expected).Should().BeLessThanOrEqualTo(Fixed64.MinIncrement);
    }

    [Fact]
    public void ObliqueSweep_ShouldSelectFaceBeforeALaterSphere()
    {
        using PhysicsScenarioBuilder scene = CreateCcdScenario();
        Vector3d center = AddLimitGrid(scene.Context, negative: false);
        var source = scene.CreateSphere(center - Vector3d.Right * Fixed64.Two);
        var later = scene.CreateSphere(center + Vector3d.Right * Fixed64.FromFraction(1, 32));
        var face = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(1, 2, 2) },
            center, FixedQuaternion.Identity);
        later.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        face.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        later.Body.AddLinearImpulse(Vector3d.Left * (Fixed64)3);
        face.Body.AddLinearImpulse(new Vector3d(-3, 3, 0));
        scene.Context.AdvanceLateSimulateToken();
        scene.Context.Physics.PrepareContinuousCollisionFrame();

        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
            later.Body, source.Body.Position3d, Vector3d.Right, Fixed64.Half, Fixed64.One,
            Fixed64.Zero, out Physics3DHit sphereHit, out Fixed64 sphereSpeed).Should().BeTrue();
        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
            face.Body, source.Body.Position3d, Vector3d.Right, Fixed64.Half, Fixed64.One,
            Fixed64.Zero, out Physics3DHit faceHit, out Fixed64 faceSpeed).Should().BeTrue();
        sphereHit.Distance.Should().Be(Fixed64.FromFraction(33, 128));
        ContinuousCollisionCandidateOrdering.ShouldReplaceHit(
            faceHit, faceSpeed, true, true, sphereHit, sphereSpeed).Should().BeTrue();
    }

    [Fact]
    public void ContinuousMode_ObliqueCrossingAtLimit_ShouldResolveDuringTheStep()
    {
        using PhysicsScenarioBuilder scene = CreateCcdScenario();
        Vector3d center = AddLimitGrid(scene.Context, negative: false);
        var sphere = scene.CreateSphere(center - Vector3d.Right * Fixed64.Two);
        var box = scene.CreateBody(new LSCuboidCollider { Size = new Vector3d(1, 2, 2) },
            center, FixedQuaternion.Identity);
        sphere.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        box.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        sphere.Body.AddLinearImpulse(Vector3d.Right);
        box.Body.AddLinearImpulse(new Vector3d(-7, 6, 0));

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        sphere.Body.LastContinuousCollisionToiIterationCount.Should().BeGreaterThan(0);
        sphere.Body.LinearVelocity.X.Should().BeLessThan(Fixed64.One);
    }

    private static Vector3d AddLimitGrid(GravitasWorldContext context, bool negative, bool diagonal = false)
    {
        Fixed64 limit = negative ? Fixed64.MinValue : Fixed64.MaxValue;
        Fixed64 left = negative ? limit : limit.Floor() - (Fixed64)16;
        Vector3d min = new(left, (Fixed64)(-8), diagonal ? left : (Fixed64)(-8));
        context.World.TryAddGrid(new GridConfiguration(min, min + new Vector3d(16, 16, 16)), out _)
            .Should().BeTrue();
        Fixed64 coordinate = limit + Fixed64.FromFraction(negative ? 3 : -3, 2);
        return new Vector3d(coordinate, Fixed64.Zero, diagonal ? coordinate : Fixed64.Zero);
    }

    [Fact]
    public void DynamicRelativeHits_ShouldPreserveOneRawPhysicalDistanceOrdering()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> source = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> farther = scenario.CreateSphere(
            new Vector3d((Fixed64)11 + Fixed64.MinIncrement, Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> nearer = scenario.CreateSphere(
            new Vector3d((Fixed64)11, Fixed64.Zero, Fixed64.Zero));
        Vector3d displacement = Vector3d.Right * (Fixed64)100_000;
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();

        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
                farther.Body,
                source.Body.Position3d,
                displacement,
                Fixed64.Half,
                (Fixed64)100_000,
                Fixed64.Zero,
                out Physics3DHit fartherHit,
                out Fixed64 fartherClosingSpeed)
            .Should()
            .BeTrue();
        source.Body.TryGetDynamicRelativeContinuousCollisionHit(
                nearer.Body,
                source.Body.Position3d,
                displacement,
                Fixed64.Half,
                (Fixed64)100_000,
                Fixed64.Zero,
                out Physics3DHit nearerHit,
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
    public void ContinuousMode_PiecewiseOutAndReturn3DTarget_ShouldBlockTranslationalSource()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        scenario.Context.Settings.ContinuousCollisionMaxToiIterations = 4;
        ScenarioBody<LSSphereCollider> source = scenario.CreateSphere(
            new Vector3d((Fixed64)(-5), Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> target = scenario.CreateSphere(
            new Vector3d(Fixed64.Zero, (Fixed64)3, Fixed64.Zero));
        source.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        target.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)10);
        target.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Down * (Fixed64)6);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        target.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Zero,
                FixedQuaternion.Identity,
                Vector3d.Up * (Fixed64)6,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.Body.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.Body.LastContinuousCollisionToiIterationCount.Should().BeGreaterThan(0);
        source.Body.Position3d.X.Should().BeLessThan((Fixed64)5);
    }

    [Fact]
    public void ContinuousMode_PiecewiseOutAndReturn3DTarget_ShouldReceiveKinematicHandoff()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> target = scenario.CreateSphere(
            new Vector3d(Fixed64.Zero, (Fixed64)3, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> source = scenario.CreateSphere(
            new Vector3d((Fixed64)(-5), Fixed64.Zero, Fixed64.Zero),
            isKinematic: true);
        source.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.Body.Agent.Transform.LocalPosition = new Vector3d(
            (Fixed64)5,
            Fixed64.Zero,
            Fixed64.Zero);
        target.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Down * (Fixed64)6);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        target.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Zero,
                FixedQuaternion.Identity,
                Vector3d.Up * (Fixed64)6,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.Body.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.Body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        target.Body.LinearVelocity.X.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void ContinuousMode_TargetReversingAtTouchBoundary_ShouldUseSeparatingSegment()
    {
        using PhysicsScenarioBuilder scenario = CreateCcdScenario();
        ScenarioBody<LSSphereCollider> source = scenario.CreateSphere(
            new Vector3d((Fixed64)(-5), Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> target = scenario.CreateSphere(
            new Vector3d(Fixed64.Zero, (Fixed64)4, Fixed64.Zero));
        source.Body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)10);
        target.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Down * (Fixed64)6);
        scenario.Context.AdvanceLateSimulateToken();
        scenario.Context.Physics.PrepareContinuousCollisionFrame();
        target.Body.ApplyContinuousCollisionHandoff(
                Vector3d.Up,
                FixedQuaternion.Identity,
                Vector3d.Up * (Fixed64)6,
                Vector3d.Zero,
                Fixed64.Half)
            .Should()
            .BeTrue();

        source.Body.LateSimulate(updateSleepState: false, updateColliderState: true);

        source.Body.LastContinuousCollisionToiIterationCount.Should().Be(0);
        source.Body.Position3d.X.Should().Be((Fixed64)5);
    }
}
