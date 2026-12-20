using FixedMathSharp;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedResponseTests
{
    [Fact]
    public void RoughBodylessCapAbsorbsDiagonalSlipWithoutAReactionBody()
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Up, preventAngularForces: true).Body;
        var slab = CreateBodylessCircle2D(context, Vector2d.Zero);
        sphere.Collider.Material = slab.Material = new PhysicsMaterial(Fixed64.One, Fixed64.One, Fixed64.Zero);
        sphere.ApplyCollisionLinearVelocityDelta(new Vector3d(1, -4, 1));
        var point = Vector3d.Up * Fixed64.Half;

        CollisionResponseMixed.Resolve(new CollisionPairMixed(sphere.Collider, slab),
            new MixedContact(point, point, Vector3d.Down, Fixed64.Zero));

        Assert.Equal(Vector3d.Zero, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Zero, slab.Center);
    }

    [Fact]
    public void CapPreviewRejectsAnUnrepresentableDrivenTangentBeforePublishingMotion()
    {
        using var context = CreateMixedContext();
        var location = new Vector3d(Fixed64.Two, Fixed64.FromFraction(3, 4), Fixed64.Zero);
        var sphere = CreateSphere3D(context, location, preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero, radius: (Fixed64)4);
        slab.SetMotionType(PhysicsMobilityType.Kinematic);
        sphere.Collider.Material = slab.Collider.Material =
            new PhysicsMaterial(Fixed64.MaxValue, Fixed64.MaxValue, Fixed64.Zero);
        var pair = BuildMixedManifoldPair(sphere.Collider, slab.Collider);
        // Normal closing speed 4 is representable. At radius 2 the driven slab's
        // tangent speed is twice the largest representable linear velocity.
        var impact = new ContactResponseSnapshot(location, Vector3d.Zero,
            sphere.GetMotionAnchor(), ContactAnchor.FromWorldPoint(Vector3d.Zero),
            Vector3d.Down * (Fixed64)4, Vector3d.Zero, Vector3d.Zero,
            Vector3d.Down * Fixed64.MaxValue, Fixed64.MaxValue);
        ContactWarmStartCache cache = default;
        ExactContactImpulseState?[]? exact = null;

        Assert.False(CollisionResponseMixed.TrySolveManifoldVelocity(sphere.Collider, slab.Collider,
            pair.Manifold, impact, ref cache, ref exact, out _));
        Assert.Equal(Vector3d.Zero, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Zero, slab.LinearVelocity);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void CapSlipWithinTheLinearDeadzoneDoesNotWakeTheSlab(bool diagonal, bool repeated)
    {
        using var context = CreateMixedContext();
        context.Environment.MinSpeed = Fixed64.Zero;
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4),
            preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        var pair = BuildMixedManifoldPair(sphere.Collider, slab.Collider);
        if (repeated)
            pair.Manifold.AddContact(new ContactGroupKey(1, 0), pair.Manifold.PrimaryContact);
        var slip = new Vector3d(Fixed64.Epsilon, Fixed64.Zero, diagonal ? Fixed64.Epsilon : Fixed64.Zero);
        sphere.ApplyCollisionLinearVelocityDelta(Vector3d.Down + slip);
        slab.Sleep();

        CollisionResponseMixed.ResolveManifold(pair);

        Assert.True(slab.IsSleeping);
        Assert.Equal(slip, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Zero, slab.LinearVelocity);
    }

    [Fact]
    public void PenetrationCorrectionDoesNotChangeTheRollingFrictionLever()
    {
        var compact = Roll(Fixed64.One);
        var exact = Roll(Fixed64.MaxValue);
        // Both limits permit sticking. Only the second coefficient times
        // the normal impulse exceeds the scalar domain.
        Assert.True(compact.Spin != Fixed64.Zero);
        Assert.True((compact.Spin - exact.Spin).Abs() <= Fixed64.MinIncrement * 8);
        Assert.True((compact.Slab - exact.Slab).Abs() <= Fixed64.MinIncrement * 2);
        Assert.Equal(compact.Height, exact.Height);

        static (Fixed64 Spin, Fixed64 Slab, Fixed64 Height) Roll(Fixed64 friction)
        {
            using var context = CreateMixedContext();
            var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4)).Body;
            var slab = CreateCircle2D(context, Vector2d.Zero);
            sphere.Collider.Material = slab.Collider.Material = new PhysicsMaterial(friction, friction, Fixed64.Zero);
            var pair = BuildMixedManifoldPair(sphere.Collider, slab.Collider);
            sphere.ApplyCollisionLinearVelocityDelta(new Vector3d(1, -3, 0));
            CollisionResponseMixed.ResolveManifold(pair);
            return (sphere.AngularVelocity.Z, slab.LinearVelocity.X, sphere.HeightPos);
        }
    }

    [Fact]
    public void CapFrictionIncludesOffCenterYawInTheStickingImpulse()
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Right + Vector3d.Up,
            preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero, radius: Fixed64.One);
        var point = Vector3d.Right + Vector3d.Up * Fixed64.Half;
        var contact = new MixedContact(point, point, Vector3d.Down, Fixed64.Zero);
        sphere.ApplyCollisionLinearVelocityDelta(new Vector3d(1, -4, 1));

        CollisionResponseMixed.Resolve(new CollisionPairMixed(sphere.Collider, slab.Collider), contact);

        // Unit disk, I = 1/2. Along X the relative inverse mass is 2.
        // The unit arm adds 2 along Z, leaving a quarter impulse and half a radian/s yaw.
        Assert.Equal(new Vector2d(Fixed64.Half, Fixed64.Quarter), slab.LinearVelocity);
        Assert.Equal(Fixed64.Half, slab.AngularVelocity);
        Assert.Equal(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.One - Fixed64.Quarter), sphere.LinearVelocity);
    }

    [Theory]
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void CapSlipResolvesIndependentTangentAxes(bool frozenX, bool repeated)
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4),
            preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        if (frozenX)
            slab.FreezeAxes |= BodyFreezeAxes2D.PositionX;
        var pair = BuildMixedManifoldPair(sphere.Collider, slab.Collider);
        if (repeated)
            pair.Manifold.AddContact(new ContactGroupKey(1, 0), pair.Manifold.PrimaryContact);
        Fixed64 speed = frozenX ? Fixed64.One : Fixed64.FromFraction(1, 8192);
        sphere.ApplyCollisionLinearVelocityDelta(new Vector3d(frozenX ? Fixed64.One : Fixed64.Zero, -(Fixed64)4, speed));
        slab.Sleep();

        CollisionResponseMixed.ResolveManifold(pair);

        // The support supplies the full X reaction at a lock. Free Z shares equally.
        Assert.Equal(Vector3d.Forward * (speed * Fixed64.Half), sphere.LinearVelocity);
        Assert.Equal(Vector2d.Forward * (speed * Fixed64.Half), slab.LinearVelocity);
        Assert.False(slab.IsSleeping);
    }

    [Theory]
    [InlineData(1, 1, false)]
    [InlineData(1, 3, false)]
    [InlineData(3, 1, false)]
    [InlineData(1, 1, true)]
    [InlineData(1, 3, true)]
    [InlineData(3, 1, true)]
    public void CapStickingSharesHorizontalMomentum(int mass3D, int mass2D, bool repeated)
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4),
            preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        sphere.Mass = (Fixed64)mass3D;
        slab.Mass = (Fixed64)mass2D;
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        sphere.Collider.Material = slab.Collider.Material = new PhysicsMaterial(Fixed64.One, Fixed64.One, Fixed64.Zero);
        var pair = BuildMixedManifoldPair(sphere.Collider, slab.Collider);
        Assert.Equal(Vector3d.Down, pair.Manifold.PrimaryContact.Normal);
        if (repeated)
            pair.Manifold.AddContact(new ContactGroupKey(1, 0), pair.Manifold.PrimaryContact);
        sphere.ApplyCollisionLinearVelocityDelta((Vector3d.Right + Vector3d.Down) * (Fixed64)4);

        CollisionResponseMixed.ResolveManifold(pair);

        // Four units of closing speed provide more than the required friction.
        // With spin locked, no slip means both participants have p / (m1 + m2).
        Fixed64 common = Fixed64.FromFraction(4 * mass3D, mass3D + mass2D);
        Assert.True((common - slab.LinearVelocity.X).Abs() <= Fixed64.MinIncrement * 4);
        Assert.True((common - sphere.LinearVelocity.X).Abs() <= Fixed64.MinIncrement * 4);
        Assert.Equal(Fixed64.Zero, slab.LinearVelocity.Y);
        Assert.Equal(Vector2d.Zero, slab.Position);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void DrivenCapRetainsItsVelocityAndCarriesRider(bool exact)
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero, preventAngularForces: true).Body;
        var slab = CreatePreparedKinematicCircle2D(context, Vector2d.Right);
        sphere.Collider.Material = slab.Collider.Material = new PhysicsMaterial(Fixed64.One, Fixed64.One, Fixed64.Zero);
        sphere.ApplyCollisionLinearVelocityDelta(Vector3d.Down * Fixed64.Two);
        // The spatial lever exceeds the scalar domain. Rotation is locked,
        // so the same driven surface speed is attainable on both paths.
        var anchor = exact
            ? new ContactAnchor(Vector3d.Right * Fixed64.MaxValue, Vector3d.Right * Fixed64.MinIncrement)
            : ContactAnchor.FromWorldPoint(Vector3d.Zero);
        var contact = new MixedContact(anchor, ContactAnchor.FromWorldPoint(Vector3d.Zero), Vector3d.Down, Fixed64.Zero);

        CollisionResponseMixed.Resolve(new CollisionPairMixed(sphere.Collider, slab.Collider), contact);

        Assert.Equal(Vector3d.Right, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Right, slab.SampleContinuousCollisionLinearVelocity(Fixed64.One));
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 4096)]
    [InlineData(3, 4)]
    public void CapAndRimSlipRespectCoulombLimitAndDoNotAddEnergy(int x, int y)
    {
        using var context = CreateMixedContext();
        var sphere = CreateSphere3D(context, Vector3d.Zero, preventAngularForces: true).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        sphere.Collider.Material = slab.Collider.Material = new PhysicsMaterial(Fixed64.Quarter, Fixed64.Quarter, Fixed64.Zero);
        var normal = new Vector3d(x, -y, 0).Normalized;
        var incoming = normal + Vector3d.Forward * (Fixed64)4;
        sphere.ApplyCollisionLinearVelocityDelta(incoming);
        var contact = new MixedContact(Vector3d.Zero, Vector3d.Zero, normal, Fixed64.Zero);

        CollisionResponseMixed.Resolve(new CollisionPairMixed(sphere.Collider, slab.Collider), contact);

        var outgoing = sphere.LinearVelocity;
        var reaction = slab.LinearVelocity;
        var tolerance = Fixed64.MinIncrement * 16;
        Assert.True((reaction.X + outgoing.X - incoming.X).Abs() <= tolerance);
        Assert.True((reaction.Y + outgoing.Z - incoming.Z).Abs() <= tolerance);
        Assert.True(reaction.Y > Fixed64.Zero);
        // The 3D velocity change gives the entire impulse for unit mass.
        // Resolve the cone against its normal component, including at the rim.
        var impulse = incoming - outgoing;
        var load = Vector3d.Dot(impulse, normal);
        Assert.True((impulse - normal * load).Magnitude <= Fixed64.Quarter * load + tolerance);
        Assert.True(outgoing.MagnitudeSquared + reaction.MagnitudeSquared <= incoming.MagnitudeSquared);
    }
}
