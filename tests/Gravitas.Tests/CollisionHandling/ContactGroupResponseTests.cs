using FixedMathSharp;
using FluentAssertions;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class ContactGroupResponseTests
{
    [Fact]
    public void CentralWarmStart_ShouldRejectBothDeltasWhenTheSecondVelocityOverflows()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Environment.MaxSpeed = Fixed64.MaxValue;
        scenario.Context.Environment.MaxFallSpeed = Fixed64.MaxValue;
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right);
        first.Collider.Material = second.Collider.Material = PhysicsMaterial.Frictionless;
        var pair = scenario.CreatePair(first.Collider, second.Collider);
        Vector3d point = Vector3d.Right * Fixed64.Half;
        pair.Manifold.SetContact(point, point, Fixed64.Zero, Vector3d.Right);
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * Fixed64.MaxValue);
        pair.StoreWarmStartImpulse(id, Vector3d.Right, Fixed64.One, Fixed64.Zero);

        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: true, applyPositionCorrection: false);

        Assert.Equal(Vector3d.Zero, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Right * Fixed64.MaxValue, second.Body.LinearVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(id, out var cold));
        Assert.Equal(Fixed64.Zero, cold.NormalImpulse);
    }

    [Fact]
    public void CentralWarmStart_ShouldPartiallyUnloadAgainstAFrozenAxisWithoutChangingSpin()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Left);
        first.Body.FreezeAxes = BodyFreezeAxes3D.PositionX;
        first.Collider.Material = second.Collider.Material = PhysicsMaterial.Frictionless;
        var pair = scenario.CreatePair(first.Collider, second.Collider);
        Vector3d point = Vector3d.Left * Fixed64.Half;
        pair.Manifold.SetContact(point, point, Fixed64.Zero, Vector3d.Left);
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        first.Body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        pair.StoreWarmStartImpulse(id, Vector3d.Left, Fixed64.One, Fixed64.Zero);

        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: true, applyPositionCorrection: false);
        Assert.Equal(Vector3d.Zero, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Zero, second.Body.LinearVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(id, out var loaded));
        Assert.Equal(Fixed64.One, loaded.NormalImpulse);

        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Left * Fixed64.Half);
        Assert.False(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.Equal(Vector3d.Zero, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Zero, second.Body.LinearVelocity);
        Assert.Equal(Vector3d.Up, first.Body.AngularVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(id, out var retained));
        Assert.Equal(Fixed64.Half, retained.NormalImpulse);
        Assert.Equal(Fixed64.Zero, retained.TangentImpulse);
        Assert.Equal(Fixed64.Zero, retained.SecondaryTangentImpulse);
    }

    [Fact]
    public void Refinement_ShouldUseExactResponseWhenRelativeVelocityOutgrowsCompactArithmetic()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Environment.MaxSpeed = Fixed64.MaxValue;
        scenario.Context.Environment.MaxFallSpeed = Fixed64.MaxValue;
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right);
        first.Collider.Material = second.Collider.Material = PhysicsMaterial.Frictionless;
        var pair = scenario.CreatePair(first.Collider, second.Collider);
        pair.Manifold.SetContact(Vector3d.Zero, Vector3d.Right, Fixed64.Zero, Vector3d.Right);
        CollisionResponse.PrepareSolve(pair);
        CollisionResponse.CalculateImpulse(pair, true, true);

        // Each endpoint and the resulting impulse fit. Their relative speed does not.
        first.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * Fixed64.MaxValue);
        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Left * Fixed64.MaxValue);
        Assert.False(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.Equal(Vector3d.Zero, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Zero, second.Body.LinearVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(pair.Manifold.PrimaryContact.ContactId, out var load));
        Assert.Equal(Fixed64.MaxValue, load.NormalImpulse);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Refinement_ShouldReleaseOnlyTheRemainingLoadWhenAnotherContactSeparatesTheBodies(bool useFallback)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right);
        var pair = scenario.CreatePair(first.Collider, second.Collider);
        pair.Manifold.AddContact(Vector3d.Zero, Vector3d.Right, Fixed64.Zero,
            useFallback ? Vector3d.Zero : Vector3d.Right, PhysicsMaterial.Frictionless, PhysicsMaterial.Frictionless);
        ulong id = pair.Manifold.PrimaryContact.ContactId;

        first.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Left);
        CollisionResponse.PrepareSolve(pair);
        CollisionResponse.CalculateImpulse(pair, true, true);
        Assert.True(pair.TryGetWarmStartImpulse(id, out var initial));
        Assert.Equal(Fixed64.One, initial.NormalImpulse);

        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * Fixed64.Two);
        Assert.False(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.Equal(Vector3d.Right, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Right, second.Body.LinearVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(id, out var released));
        Assert.Equal(Fixed64.Zero, released.NormalImpulse);

        second.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
        Assert.True(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.Equal(Vector3d.Right, first.Body.LinearVelocity);
        Assert.Equal(Vector3d.Right * Fixed64.Two, second.Body.LinearVelocity);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Refinement_RechecksLinearAndAngularMotionAfterAnUnchangedPass(bool spin)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var wall = scenario.CreateCuboid(Vector3d.Left, immovable: true);
        var actor = scenario.CreateCuboid(Vector3d.Zero);
        wall.Collider.Material = actor.Collider.Material = PhysicsMaterial.Frictionless;
        var pair = scenario.CreatePair(wall.Collider, actor.Collider);
        Vector3d point = spin ? Vector3d.Up : Vector3d.Zero;
        pair.Manifold.SetContact(point, point, Fixed64.Zero, Vector3d.Right);
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        CollisionResponse.PrepareSolve(pair);
        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: true, applyPositionCorrection: true);
        actor.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Forward);
        Assert.True(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.True(pair.TryGetWarmStartImpulse(id, out var zero));
        Assert.Equal(Fixed64.Zero, zero.NormalImpulse);

        // Another constraint closes the same contact without moving the witness.
        if (spin)
            actor.Body.ApplyCollisionAngularVelocityDelta(Vector3d.Forward);
        else
            actor.Body.ApplyCollisionLinearVelocityDelta(Vector3d.Left);
        Assert.False(CollisionResponse.CalculateImpulse(pair, false, false));
        Assert.True(pair.TryGetWarmStartImpulse(id, out var loaded));
        Assert.True(loaded.NormalImpulse > Fixed64.Zero);
        Assert.Equal(Fixed64.One, actor.Body.LinearVelocity.Z);
        if (spin)
            Assert.True(actor.Body.AngularVelocity.Z < Fixed64.One);
        else
            Assert.Equal(Fixed64.Zero, actor.Body.LinearVelocity.X);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundNamespaces_ShouldRetainNineIndependentGroups(bool reverse)
    {
        var manifold = new ContactManifold();
        for (int step = 0; step < 9; step++)
        {
            int surface = reverse ? 8 - step : step;
            AddContact(manifold, surface, Vector3d.Right);
        }

        manifold.Count.Should().Be(9, "independent compound surfaces must not compete for four pair-wide slots");
        for (int index = 0; index < 9; index++)
            manifold[index].FeatureNamespaceA.Should().Be(index);
    }

    [Fact]
    public void IndependentWallNormals_ShouldBlockBothIncomingComponents()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var wall = scenario.CreateCuboid(Vector3d.Zero, immovable: true);
        var actor = scenario.CreateCuboid(new Vector3d(1, 0, 1), preventAngularForces: true);
        wall.Collider.Material = actor.Collider.Material = PhysicsMaterial.Frictionless;
        CollisionPair pair = scenario.CreatePair(wall.Collider, actor.Collider);
        AddContact(pair.Manifold, 0, Vector3d.Right);
        AddContact(pair.Manifold, 1, Vector3d.Forward);
        actor.Body.AddLinearImpulse(new Vector3d(-1, 0, -1) * actor.Body.Mass);

        CollisionResponse.CalculateImpulse(pair);

        actor.Body.LinearVelocity.Should().Be(Vector3d.Zero);
    }

    [Fact]
    public void SuppliedNormal_ShouldRemainAuthoritativeAgainstColliderCenters()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var wall = scenario.CreateCuboid(new Vector3d(4, 0, 0), immovable: true);
        var actor = scenario.CreateCuboid(Vector3d.Zero, preventAngularForces: true);
        wall.Collider.Material = actor.Collider.Material = PhysicsMaterial.Frictionless;
        CollisionPair pair = scenario.CreatePair(wall.Collider, actor.Collider);
        AddContact(pair.Manifold, 0, Vector3d.Right);
        actor.Body.AddLinearImpulse(Vector3d.Left * actor.Body.Mass);

        CollisionResponse.CalculateImpulse(pair);

        actor.Body.LinearVelocity.Should().Be(Vector3d.Zero,
            "a local concave-surface normal cannot be inferred from the whole collider centroid");
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void Restitution_ShouldRetainPreWarmStartTargetAcrossIterations(bool cached, bool exact)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var wall = scenario.CreateCuboid(Vector3d.Zero, immovable: true);
        var actor = scenario.CreateCuboid(new Vector3d(1, 0, 0), preventAngularForces: true);
        wall.Collider.Material = actor.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        CollisionPair pair = scenario.CreatePair(wall.Collider, actor.Collider);
        ContactAnchor first = exact
            ? new ContactAnchor(Vector3d.Right * Fixed64.MaxValue, Vector3d.Right)
            : ContactAnchor.FromWorldPoint(Vector3d.Zero);
        pair.Manifold.SetContact(first, ContactAnchor.FromWorldPoint(Vector3d.Zero), Fixed64.Zero, Vector3d.Right);
        actor.Body.AddLinearImpulse(Vector3d.Left * actor.Body.Mass);
        if (cached)
            pair.StoreWarmStartImpulse(pair.Manifold[0].ContactId, Vector3d.Right, Fixed64.Half, Fixed64.Zero);

        CollisionResponse.PrepareSolve(pair);
        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: true, applyPositionCorrection: true);
        actor.Body.LinearVelocity.Should().Be(Vector3d.Right);
        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: false, applyPositionCorrection: false);

        actor.Body.LinearVelocity.Should().Be(Vector3d.Right,
            "an additional solver iteration must not retract the impact's restitution target");
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PreparedContacts_ShouldKeepIncomingLeversAfterAnotherPairCorrectsPosition(bool grouped)
    {
        var control = Solve(Vector3d.Zero);
        var corrected = Solve(new Vector3d(1, 1, 0));

        corrected.Should().Be(control);
        control.Linear.X.Should().Be(Fixed64.Zero);
        if (grouped)
            control.Spin.Z.Should().BeGreaterThan(Fixed64.Zero);
        else
            control.Spin.Should().Be(Vector3d.Zero);

        (Vector3d Linear, Vector3d Spin) Solve(Vector3d correction)
        {
            using var scenario = PhysicsScenarioBuilder.Create();
            var wall = scenario.CreateCuboid(Vector3d.Left, immovable: true);
            var actor = scenario.CreateSphere(Vector3d.Zero);
            var pair = scenario.CreatePair(wall.Collider, actor.Collider);
            AddContact(pair.Manifold, 0, Vector3d.Right);
            if (grouped)
            {
                var point = ContactAnchor.FromWorldPoint(Vector3d.Right);
                pair.Manifold.AddContact(point, point, Fixed64.Zero, Vector3d.Up,
                    PhysicsMaterial.Frictionless, PhysicsMaterial.Frictionless, featureNamespaceA: 1);
            }
            actor.Body.AddLinearImpulse((Vector3d.Left - Vector3d.Up) * actor.Body.Mass);
            CollisionResponse.PrepareSolve(pair);
            actor.Body.ApplyCollisionPositionState(correction);
            CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: true, applyPositionCorrection: false);
            CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: false, applyPositionCorrection: false);
            return (actor.Body.LinearVelocity, actor.Body.AngularVelocity);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FrictionlessContact_ShouldUnwindEitherCachedTangent(bool secondary)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var wall = scenario.CreateCuboid(Vector3d.Left, immovable: true);
        var actor = scenario.CreateSphere(Vector3d.Zero);
        wall.Collider.Material = actor.Collider.Material = PhysicsMaterial.Frictionless;
        var pair = scenario.CreatePair(wall.Collider, actor.Collider);
        pair.Manifold.SetContact(Vector3d.Zero, Vector3d.Zero, Fixed64.Zero, Vector3d.Right);
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        // For a +X normal the solver's ordered tangent axes are -Z and +Y.
        actor.Body.AddLinearImpulse((secondary ? Vector3d.Up : -Vector3d.Forward) * actor.Body.Mass);
        pair.StoreWarmStartImpulse(id, Vector3d.Right, Fixed64.Zero,
            secondary ? Fixed64.Zero : actor.Body.Mass, secondary ? actor.Body.Mass : Fixed64.Zero);

        CollisionResponse.CalculateImpulse(pair, applyCachedImpulse: false, applyPositionCorrection: false);

        actor.Body.LinearVelocity.Should().Be(Vector3d.Zero);
        pair.TryGetWarmStartImpulse(id, out var cached).Should().BeTrue();
        cached.TangentImpulse.Should().Be(Fixed64.Zero);
        cached.SecondaryTangentImpulse.Should().Be(Fixed64.Zero);
    }


    private static void AddContact(ContactManifold manifold, int surface, Vector3d normal) =>
        manifold.AddContact(ContactAnchor.FromWorldPoint(Vector3d.Zero),
            ContactAnchor.FromWorldPoint(Vector3d.Zero), Fixed64.Zero, normal,
            PhysicsMaterial.Frictionless, PhysicsMaterial.Frictionless,
            featureNamespaceA: surface);
}
