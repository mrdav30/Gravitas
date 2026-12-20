using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class CollisionPositionProjectionTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ObliqueContact_WhenTravelIsBounded_PreservesMassRatioInEitherOrder(bool reverse)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        // The pair orders its endpoints by collider identity.
        var first = Circle(Fixed64.FromRaw(reverse ? 16 : 4));
        var second = Circle(Fixed64.FromRaw(reverse ? 4 : 16));
        var (light, heavy) = reverse ? (second, first) : (first, second);
        var normal = new Vector2d(3, 4).Normalized;
        if (reverse) normal = -normal;
        var pair = new CollisionPair2D(first.Collider, second.Collider);
        Assert.Same(reverse ? heavy.Collider : light.Collider, pair.ColliderA);
        pair.Manifold.SetContact(normal, -normal, Fixed64.One, normal);

        CollisionResponse2D.Resolve(pair);

        // Repairing the requested normal depth would require the lighter
        // body to travel 4/3 of that depth. Both endpoints share the limit.
        Fixed64 limit = Fixed64.One - CollisionResponse2D.PenetrationSlop;
        Assert.Equal(Vector2d.Left * limit, light.Position);
        Assert.Equal(Vector2d.Right * (limit * Fixed64.Quarter), heavy.Position);

        SolidBody2D Circle(Fixed64 mass)
        {
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
                { Mass = mass, FreezeAxes = BodyFreezeAxes2D.PositionY };
            body.Initialize(Vector2d.Zero);
            return body;
        }
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, 1)]
    [InlineData(PhysicsRuntimeMode.TwoD, 4)]
    [InlineData(PhysicsRuntimeMode.ThreeD, 1)]
    [InlineData(PhysicsRuntimeMode.ThreeD, 4)]
    [InlineData(PhysicsRuntimeMode.Mixed, 1)]
    [InlineData(PhysicsRuntimeMode.Mixed, 4)]
    public void ObliqueContact_RepairsNormalDepthAndPreservesFreeAxisCenterOfMass(
        PhysicsRuntimeMode mode, int inverseMass)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = mode;
        context.Environment.Gravity = Fixed64.Zero;
        Assert.True(context.World.TryAddGrid(new GridConfiguration(
            new Vector3d(-12, -12, -12), new Vector3d(12, 12, 12)), out _));

        // All three cases start with a 3:4:5 separation and one unit of penetration.
        // On the slab rim, measure from its nearest edge to the sphere center.
        bool rim = mode == PhysicsRuntimeMode.Mixed;
        SolidBody2D? circleA = mode == PhysicsRuntimeMode.TwoD
            ? Circle(Vector2d.Zero, 3) : null;
        SolidBody? sphereA = mode == PhysicsRuntimeMode.TwoD
            ? null : Sphere(rim ? Vector3d.Up * Fixed64.FromFraction(9, 2) : Vector3d.Zero, rim ? 6 : 3);
        SolidBody2D? circleB = mode == PhysicsRuntimeMode.ThreeD
            ? null : Circle(rim ? new Vector2d(4, 0) : new Vector2d(3, 4), rim ? 1 : 3);
        SolidBody? sphereB = mode == PhysicsRuntimeMode.ThreeD ? Sphere(new Vector3d(3, 0, 4), 3) : null;
        if (circleB != null)
        {
            circleB.Mass = Fixed64.One / (Fixed64)inverseMass;
            if (!rim) circleB.FreezeAxes = BodyFreezeAxes2D.PositionY;
        }
        else
        {
            sphereB!.Mass = Fixed64.One / (Fixed64)inverseMass;
            sphereB.FreezeAxes = BodyFreezeAxes3D.PositionZ;
        }

        Vector2d Separation() => rim
            ? new Vector2d(circleB!.Position.X - Fixed64.One - sphereA!.Position3d.X,
                sphereA.Position3d.Y - context.Settings.Mixed2DHalfThickness)
            : (circleB?.Position ?? sphereB!.Position3d.ToVector2d())
                - (circleA?.Position ?? sphereA!.Position3d.ToVector2d());

        var tolerance = Fixed64.FromRaw(64); // Normalization, depth, mass division and projection round independently.
        var fraction = mode == PhysicsRuntimeMode.TwoD
            ? CollisionResponse2D.PenetrationCorrectionPercent : CollisionResponse.PenetrationCorrectionPercent;
        for (int step = 0; step < 8; step++)
        {
            Vector2d before = Separation();
            Fixed64 excess = FixedMath.Max(Fixed64.Zero, (Fixed64)6 - before.Magnitude - CollisionResponse.PenetrationSlop);
            context.Simulate();
            context.LateSimulate();
            Vector2d after = Separation();
            Fixed64 repaired = Vector2d.Dot(after - before, before.Normalized);
            Fixed64 expected = fraction * excess;
            Assert.True((repaired - expected).Abs() <= tolerance, $"Step {step}: expected {expected}, repaired {repaired}.");
            Assert.True(after.Magnitude + tolerance >= before.Magnitude + expected);

            var a = circleA?.Position ?? sphereA!.Position3d.ToVector2d();
            var b = circleB?.Position ?? sphereB!.Position3d.ToVector2d();
            Assert.Equal(rim ? Fixed64.Zero : (Fixed64)4, b.Y);
            Assert.True((a.X * (Fixed64)inverseMass + b.X - (Fixed64)(rim ? 4 : 3)).Abs() <= tolerance);
            Assert.Equal(Fixed64.Zero, circleA?.AngularVelocity ?? Fixed64.Zero);
            Assert.Equal(Fixed64.Zero, circleB?.AngularVelocity ?? Fixed64.Zero);
            Assert.Equal(Vector3d.Zero, sphereA?.AngularVelocity ?? Vector3d.Zero);
            Assert.Equal(Vector3d.Zero, sphereB?.AngularVelocity ?? Vector3d.Zero);
            Assert.Equal(Vector2d.Zero, circleA?.LinearVelocity ?? Vector2d.Zero);
            Assert.Equal(Vector2d.Zero, circleB?.LinearVelocity ?? Vector2d.Zero);
            Assert.Equal(Vector3d.Zero, sphereA?.LinearVelocity ?? Vector3d.Zero);
            Assert.Equal(Vector3d.Zero, sphereB?.LinearVelocity ?? Vector3d.Zero);
        }

        SolidBody2D Circle(Vector2d position, int radius)
        {
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D((Fixed64)radius))
                { Mass = Fixed64.One, SleepEnabled = false };
            body.Initialize(position);
            body.UseManualGrounding();
            return body;
        }

        SolidBody Sphere(Vector3d position, int radius)
        {
            var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = (Fixed64)radius })
                { Mass = Fixed64.One, SleepEnabled = false };
            body.Initialize(position, FixedQuaternion.Identity);
            body.UseManualGrounding();
            return body;
        }
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, false)]
    [InlineData(PhysicsRuntimeMode.TwoD, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.ThreeD, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    public void GrazingContact_BoundsTravelAndSkipsCompletelyBlockedMotion(
        PhysicsRuntimeMode mode, bool blocked)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = mode;
        // This normal's free component is too small to square in Q32.32.
        // Solving an unrestricted depth along it would move the body billions of units.
        var x = blocked ? Fixed64.Zero : Fixed64.MinIncrement;
        var radius = Fixed64.One;
        var limit = (radius - CollisionResponse.PenetrationSlop) * CollisionResponse.PenetrationCorrectionPercent;
        var mass = mode == PhysicsRuntimeMode.ThreeD ? Fixed64.MaxValue : Fixed64.MinIncrement;
        if (mode == PhysicsRuntimeMode.TwoD)
        {
            var normal = new Vector2d(x, Fixed64.One);
            var first = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(radius));
            first.Initialize(Vector2d.Zero, motionType: PhysicsMobilityType.Static);
            var second = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(radius))
                { Mass = mass, FreezeAxes = BodyFreezeAxes2D.PositionY };
            second.Initialize(Vector2d.Zero);
            var pair = new CollisionPair2D(first.Collider, second.Collider);
            pair.Manifold.SetContact(normal, -normal, radius, normal);
            CollisionResponse2D.Resolve(pair);
            Assert.Equal(blocked ? Vector2d.Zero : Vector2d.Right * (radius - CollisionResponse2D.PenetrationSlop),
                second.Position);
            Assert.Equal(Vector2d.Zero, first.Position);
            return;
        }

        var wall = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = radius });
        wall.Initialize(Vector3d.Zero, FixedQuaternion.Identity, PhysicsMobilityType.Static);
        if (mode == PhysicsRuntimeMode.ThreeD)
        {
            var normal = new Vector3d(x, Fixed64.One, x);
            var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = radius })
                { Mass = mass, FreezeAxes = BodyFreezeAxes3D.PositionY };
            body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
            var pair = new CollisionPair(wall.Collider, body.Collider);
            pair.Manifold.SetContact(normal, -normal, radius, normal);
            CollisionResponse.CalculateImpulse(pair);
            Assert.Equal(Fixed64.Zero, body.Position3d.Y);
            Assert.Equal(body.Position3d.X, body.Position3d.Z);
            Assert.True((body.Position3d.Magnitude - (blocked ? Fixed64.Zero : limit)).Abs() <= Fixed64.MinIncrement);
        }
        else
        {
            var normal = new Vector3d(x, Fixed64.One, Fixed64.Zero);
            var slab = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(radius)) { Mass = mass };
            slab.Initialize(Vector2d.Zero);
            var contact = new MixedContact(normal, -normal, normal, radius);
            var pair = new CollisionPairMixed(wall.Collider, slab.Collider);
            pair.Manifold.SetContact(contact.Anchor3D, contact.Anchor2D, radius, normal);
            CollisionResponseMixed.Resolve(pair, contact, 0, 1, applyPositionCorrection: true, authoritativeNormal: true);
            Assert.Equal(blocked ? Vector2d.Zero : Vector2d.Right * limit, slab.Position);
        }
        Assert.Equal(Vector3d.Zero, wall.Position3d);
    }
}
