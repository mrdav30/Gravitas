using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class PlanarReboundTests
{
    private static readonly PhysicsMaterial Elastic = new(Fixed64.Zero, Fixed64.Zero, Fixed64.One);

    [Theory]
    [InlineData(1, false)]
    [InlineData(1, true)]
    [InlineData(2, false)]
    [InlineData(2, true)]
    [InlineData(6, false)]
    [InlineData(6, true)]
    public void ElasticCornerPreservesBothIncomingSpeeds(int iterations, bool reverse)
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 4);
        context.Settings.DiscreteSolverIterations = iterations;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        var circle = AddCircle(context, Vector2d.Zero);
        var right = new Vector2d(3, 1);
        var top = new Vector2d(1, 3);
        AddWall(context, reverse ? top : right);
        AddWall(context, reverse ? right : top);

        circle.AddForce(new Vector2d(16, 16));
        context.Simulate();
        context.LateSimulate();

        // The normal impulses at the two walls are independent. Each
        // reverses one velocity component without changing kinetic energy.
        Assert.Equal(new Vector2d(1, 1), circle.Position);
        Assert.Equal(new Vector2d(-4, -4), circle.LinearVelocity);
        Assert.Equal(Fixed64.Zero, circle.AngularVelocity);

        context.Simulate();
        context.LateSimulate();
        Assert.Equal(Vector2d.Zero, circle.Position);
        Assert.Equal(new Vector2d(-4, -4), circle.LinearVelocity);
    }

    [Theory]
    [InlineData(1, -1)]
    [InlineData(1, 0)]
    [InlineData(1, 1)]
    [InlineData(6, -1)]
    [InlineData(6, 0)]
    [InlineData(6, 1)]
    public void SecondImpactUsesIncomingSpeedBeforeWarmStart(int iterations, int thresholdDeltaRaw)
        => CheckSecondImpact(iterations, thresholdDeltaRaw, (Fixed64)16);

    [Fact]
    public void SpeedLimitedWarmStartDoesNotLeavePhantomLoadAtRestitutionThreshold()
        => CheckSecondImpact(iterations: 1, thresholdDeltaRaw: 0, maxSpeed: (Fixed64)7);

    private static void CheckSecondImpact(int iterations, int thresholdDeltaRaw, Fixed64 maxSpeed)
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 4);
        context.Settings.DiscreteSolverIterations = iterations;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.MaxSpeed = maxSpeed;
        var circle = AddCircle(context, Vector2d.Zero);
        var wall = AddWall(context, new Vector2d(3, 1));
        AddWall(context, new Vector2d(1, 3));
        circle.AddForce(new Vector2d(16, 16));
        context.Simulate();
        context.LateSimulate();

        Assert.True(circle.Collider.TryGetCollisionPair(wall.Id, out CollisionPair2D? pair)
            || wall.TryGetCollisionPair(circle.Collider.Id, out pair));
        Assert.NotNull(pair);
        ulong contact = pair.Manifold[0].ContactId;
        Assert.True(pair.TryGetWarmStartImpulse(default, contact, out var cached));
        Assert.Equal((Fixed64)8, cached.NormalImpulse);

        // Close the same X contact again by 1/256 unit, inside penetration
        // slop. Replaying the old impulse would push the circle past the
        // 7-unit limit. Charging all eight units despite clipping to seven
        // leaves a phantom unit of cached load after the circle stops.
        var speed = Fixed64.FromFraction(1, 64);
        context.Settings.RestitutionVelocityThreshold = Fixed64.FromRaw(speed.m_rawValue + thresholdDeltaRaw);
        circle.AddLinearImpulse(new Vector2d((Fixed64)4 + speed, (Fixed64)4));
        context.Simulate();
        context.LateSimulate();

        var rebound = thresholdDeltaRaw < 0 ? speed : Fixed64.Zero;
        Assert.Equal(contact, pair.Manifold[0].ContactId);
        Assert.Equal(-Vector2d.Right * rebound, circle.LinearVelocity);
        Assert.Equal(Fixed64.Zero, circle.AngularVelocity);
        Assert.True(pair.TryGetWarmStartImpulse(default, contact, out var replacement));
        Assert.Equal(speed + rebound, replacement.NormalImpulse);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ImpulseTransferredIntoRestingWallDoesNotCreateAnotherRestitutionTarget(bool wallFirst)
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 4);
        context.Settings.DiscreteSolverIterations = 8;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        var wallPosition = new Vector2d(5, 0);
        if (wallFirst) AddWall(context, wallPosition);
        var striker = AddCircle(context, Vector2d.Zero);
        var receiver = AddCircle(context, new Vector2d(3, 0));
        if (!wallFirst) AddWall(context, wallPosition);

        striker.AddForce(new Vector2d(16, 0));
        context.Simulate();
        context.LateSimulate();

        // Incoming wall speed is zero. The coupled solution returns the
        // striker at -4 and leaves the receiver at rest. Equal masses halve
        // the residual per sweep after the first, even with the wall first.
        var residual = Fixed64.FromFraction(4, 128);
        Assert.InRange((striker.LinearVelocity.X + (Fixed64)4).m_rawValue, 0L, residual.m_rawValue);
        Assert.InRange(receiver.LinearVelocity.X.m_rawValue, 0L, residual.m_rawValue);
        Assert.Equal(Fixed64.Zero, striker.AngularVelocity);
        Assert.Equal(Fixed64.Zero, receiver.AngularVelocity);
    }

    [Fact]
    public void LargeIslandReusesIncomingMotionStorageWithoutCarryingOverRebound()
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 4, extent: 96);
        context.Settings.DiscreteSolverIterations = 1;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        const int count = 40;
        var chain = new SolidBody2D[count];
        for (int i = 0; i < count; i++)
            chain[i] = AddCircle(context, Vector2d.Right * (Fixed64)(2 * i));

        // Each adjacent pair reaches exact touching at the end of the
        // quarter-second step. Repeat with a different approach speed.
        foreach (int divisor in new[] { 8, 16 })
        {
            Fixed64 momentum = Fixed64.Zero;
            for (int i = 0; i < count; i++)
            {
                Fixed64 speed = Fixed64.FromFraction(count - i, divisor);
                chain[i].SetPosition(Vector2d.Right * ((Fixed64)(2 * i) - speed * Fixed64.Quarter));
                chain[i].ApplyCollisionLinearVelocityDelta(Vector2d.Right * speed - chain[i].LinearVelocity);
                momentum += speed;
            }
            context.Simulate();
            context.LateSimulate();

            Fixed64 after = Fixed64.Zero;
            for (int i = 0; i < count; i++)
            {
                Assert.Equal(Vector2d.Right * (Fixed64)(2 * i), chain[i].Position);
                Assert.Equal(Fixed64.Zero, chain[i].AngularVelocity);
                after += chain[i].LinearVelocity.X;
            }
            Assert.Equal(momentum, after);
            // In the first row equal masses exchange velocities. Later
            // rows in this sweep cannot change the first body's speed.
            Assert.Equal(Fixed64.FromFraction(count - 1, divisor), chain[0].LinearVelocity.X);
            Assert.True(chain[^1].LinearVelocity.X > Fixed64.FromFraction(1, divisor));
        }
    }

    private static SolidBody2D AddCircle(GravitasWorldContext context, Vector2d position)
    {
        var circle = new SolidBody2D(new TestMatterAgent(context),
            new LSCircleCollider2D(Fixed64.One) { Material = Elastic }) { Mass = Fixed64.One };
        circle.Initialize(position);
        return circle;
    }

    private static LSCollider2D AddWall(GravitasWorldContext context, Vector2d position)
    {
        var shape = ColliderShapeDefinition2D.AABBox(new Vector2d(2, 2), Elastic);
        var wall = new SolidBody2D(new TestMatterAgent(context), new LSAABBoxCollider2D(shape));
        wall.Initialize(position, motionType: PhysicsMobilityType.Static);
        return wall.Collider;
    }
}
