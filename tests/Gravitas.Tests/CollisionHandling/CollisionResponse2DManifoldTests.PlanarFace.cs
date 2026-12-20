using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Response;

public sealed partial class CollisionResponse2DManifoldTests
{
    [Fact]
    public void PlanarFace_TinyClosingSpeedStillReboundsDuringSliding()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        // Keep the body's speed above the sleep threshold while normal
        // motion alone is tiny compared with the tangential motion.
        var speed = Fixed64.FromRaw(1024);
        moving.AddLinearImpulse(new Vector2d(speed, Fixed64.One));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, depth: Fixed64.Zero);

        pair.MarkColliding(context.FrameCount);

        Assert.Equal(new Vector2d(-speed, Fixed64.One), moving.LinearVelocity);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Theory]
    [InlineData(16, 8)]
    [InlineData(7, 7)]
    public void PlanarFace_KinematicImpactHonorsTranslationLocksAndSpeedLimit(int limit, int expected)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Environment.MaxSpeed = (Fixed64)limit;
        var receiver = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * (Fixed64)3, isKinematic: true);
        receiver.FreezeAxes = BodyFreezeAxes2D.PositionY;
        receiver.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        wall.Agent.Transform.LocalPosition = Vector3d.Right * Fixed64.Two;

        context.Simulate();
        context.LateSimulate();

        // At 4 Hz the wall moves at -4. Elastic separation at +4
        // relative speed would leave the receiver at -8 before the cap.
        Assert.Equal(Vector2d.Right * Fixed64.Two, wall.Position);
        Assert.Equal(Vector2d.Left * (Fixed64)expected, receiver.LinearVelocity);
        Assert.Equal(Fixed64.Zero, receiver.AngularVelocity);
    }

    [Fact]
    public void PlanarFace_RotationOnlyResponseReversesBothClosingEndpoints()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.Two, Fixed64.One)),
            new Vector2d(Fixed64.Two, Fixed64.One), immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Position;
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        moving.ApplyCollisionAngularVelocityDelta((Fixed64)(-3));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        Assert.True(CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount));
        Assert.Equal(2, pair.Manifold.Count);

        pair.MarkColliding(context.FrameCount);

        // Both normal velocities are proportional to one angular speed.
        // The load split is indeterminate but elastic reversal is unique.
        Assert.Equal(Vector2d.Zero, moving.LinearVelocity);
        Assert.InRange((moving.AngularVelocity - (Fixed64)3).m_rawValue, -2L, 2L);
    }

    [Fact]
    public void PlanarFace_DistinctNormalsResolveAsIndependentRows()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        var moving = CreateBox(context, Vector2d.Zero);
        var target = CreateBox(context, Vector2d.One * Fixed64.Two, immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.Collider.Material = target.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        var incoming = new Vector2d((Fixed64)3, (Fixed64)4);
        moving.AddLinearImpulse(incoming);
        var pair = new CollisionPair2D(moving.Collider, target.Collider);
        // Two distinct constraints at the shared corner, grouped manually.
        pair.Manifold.AddContact(default, new ManifoldContact2D(1,
            Vector2d.One, Vector2d.One, Fixed64.Zero, Vector2d.Right));
        pair.Manifold.AddContact(default, new ManifoldContact2D(2,
            Vector2d.One, Vector2d.One, Fixed64.Zero, Vector2d.Forward));

        pair.MarkColliding(context.FrameCount);

        Assert.Equal(-incoming, moving.LinearVelocity);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarFace_AsymmetricPatchBalancesTorqueAcrossRepeatedImpacts(bool wallFirst)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        SolidBody2D CreateWall() => CreateBody(context,
            new LSAABBoxCollider2D(new Vector2d(Fixed64.Two, Fixed64.One)),
            new Vector2d(Fixed64.Two, Fixed64.Quarter), immovable: true);
        var wall = wallFirst ? CreateWall() : null;
        var moving = CreateBox(context, Vector2d.Zero);
        wall ??= CreateWall();
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        Assert.Equal(wallFirst, pair.ColliderA == wall.Collider);
        Assert.True(CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount));
        Assert.Equal(2, pair.Manifold.Count);

        // The contact interval [-1/4, 3/4] straddles COM. Reversing a
        // mass-one box at speed 4 requires total load 8 and zero torque.
        // Reapply the same incoming motion, keeping the previous cache.
        for (int hit = 0; hit < 2; hit++)
        {
            moving.AddLinearImpulse(Vector2d.Right * (Fixed64)4 - moving.LinearVelocity);
            moving.ApplyCollisionAngularVelocityDelta(-moving.AngularVelocity);
            pair.MarkColliding(context.FrameCount);

            Assert.Equal(Fixed64.Zero, moving.LinearVelocity.Y);
            Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
            for (int i = 0; i < pair.Manifold.Count; i++)
            {
                var point = pair.Manifold[i];
                var speed = moving.LinearVelocity.X - point.PointA.Y * moving.AngularVelocity;
                // Warm application rounds each half separately. Allow
                // one raw unit for each endpoint's contribution.
                Assert.InRange((speed + (Fixed64)4).m_rawValue, -2L, 2L);
                Assert.True(pair.TryGetWarmStartImpulse(default, point.ContactId, out var impulse));
                var expected = point.PointA.Y < Fixed64.Zero ? (Fixed64)6 : Fixed64.Two;
                // Projecting inverse inertia onto the two unequal arms
                // rounds the matrix coefficients before the exact solve.
                Assert.InRange((impulse.NormalImpulse - expected).m_rawValue, -2L, 2L);
            }
        }
    }

    [Fact]
    public void PlanarFace_EachEndpointUsesItsOwnIncomingSpeedBeforeWarmStart()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Two;
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        moving.AddLinearImpulse(Vector2d.Right * (Fixed64)3);
        moving.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, depth: Fixed64.Zero);
        pair.StoreWarmStartImpulse(default, pair.Manifold[0].ContactId, Fixed64.Two, Fixed64.Zero);

        pair.MarkColliding(context.FrameCount);

        // At Y = -1, v + w = 4 must rebound. At Y = +1, v - w = 2
        // equals the threshold, so this endpoint must just stop.
        // Allow one raw unit per rounded linear and angular delta per row.
        var x = moving.LinearVelocity.X;
        var yaw = moving.AngularVelocity;
        Assert.InRange((x + yaw + (Fixed64)4).m_rawValue, -4L, 4L);
        Assert.InRange((x - yaw).m_rawValue, -4L, 4L);
    }

    [Fact]
    public void PlanarFace_OffCenterPatchLoadsOnlyTheNearEndpoint()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBody(context,
            new LSAABBoxCollider2D(new Vector2d(Fixed64.Two, Fixed64.One)),
            new Vector2d(Fixed64.Two, Fixed64.One), immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.Zero);
        moving.AddLinearImpulse(Vector2d.Right * (Fixed64)4);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        Assert.True(CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount));
        Assert.Equal(2, pair.Manifold.Count);

        pair.MarkColliding(context.FrameCount);

        // The whole patch [1/2, 1] is above COM. The nearer endpoint
        // arrests while the farther one opens. Inertia 2/3 gives
        // v = 4 - J, w = 3J/4 and v - w/2 = 0, hence J = 32/11.
        var x = moving.LinearVelocity.X;
        var yaw = moving.AngularVelocity;
        Assert.Equal(Fixed64.Zero, moving.LinearVelocity.Y);
        Assert.InRange((x - Fixed64.FromFraction(12, 11)).m_rawValue, -2L, 2L);
        Assert.InRange((yaw - Fixed64.FromFraction(24, 11)).m_rawValue, -2L, 2L);
        Assert.InRange((x - yaw * Fixed64.Half).m_rawValue, -2L, 2L);
        Assert.True(x - yaw < Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarFace_ElasticUnequalMassImpactConservesEnergyAndMomentum(bool heavyFirst)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        // The lighter box covers 3/4 unit during the first step at 4 Hz.
        var start = Vector2d.Right * Fixed64.FromFraction(11, 4);
        var heavy = heavyFirst ? CreateBox(context, start) : null;
        var light = CreateBox(context, Vector2d.Zero);
        heavy ??= CreateBox(context, start);
        heavy.Mass = Fixed64.Two;
        heavy.Collider.Material = light.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        light.AddLinearImpulse(Vector2d.Right * (Fixed64)3);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(Vector2d.Left, light.LinearVelocity);
        Assert.Equal(Vector2d.Right * Fixed64.Two, heavy.LinearVelocity);
        Assert.Equal(Fixed64.Zero, light.AngularVelocity);
        Assert.Equal(Fixed64.Zero, heavy.AngularVelocity);
        Assert.Equal((Fixed64)3, light.LinearVelocity.X + Fixed64.Two * heavy.LinearVelocity.X);
        Assert.Equal((Fixed64)9, light.LinearVelocity.MagnitudeSquared + Fixed64.Two * heavy.LinearVelocity.MagnitudeSquared);

        context.Simulate();
        context.LateSimulate();
        Assert.Equal(Fixed64.FromFraction(3, 4), heavy.Collider.MinX - light.Collider.MaxX);
    }

    [Fact]
    public void PlanarFace_LockedYawSlidingUsesTotalNormalLoadOnce()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Quarter, Fixed64.Zero);
        moving.AddLinearImpulse(Vector2d.One * (Fixed64)4);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, depth: Fixed64.Zero);

        pair.MarkColliding(context.FrameCount);

        // Normal load 4, sliding limit 1 over the whole two-point patch.
        Assert.Equal(Vector2d.Forward * (Fixed64)3, moving.LinearVelocity);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Theory]
    [InlineData(76000, 1, true)]
    [InlineData(76000, 1, false)]
    [InlineData(1500000, 1, true)]
    [InlineData(1499400, 512, true)]
    [InlineData(1499400, 512, false)]
    public void PlanarFace_NearlyLockedNormalReboundsWithoutGainingEnergy(long horizontal, int divisor, bool face)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Forward * Fixed64.Two, immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.PositionY | BodyFreezeAxes2D.Rotation;
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        Fixed64 speed = Fixed64.FromFraction(1, divisor);
        moving.AddLinearImpulse(Vector2d.Right * speed);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        var normal = new Vector2d(Fixed64.FromRaw(horizontal), Fixed64.One);
        pair.Manifold.SetContact(Vector2d.One, Vector2d.One, Fixed64.Zero, normal);
        var left = Vector2d.Forward + Vector2d.Left;
        if (face)
            pair.Manifold.AddContact(left, left, Fixed64.Zero, normal);

        pair.MarkColliding(context.FrameCount);

        // Only X can move. Both rows require vx' = -vx, even though
        // the projected inverse mass nx² rounds to 1, 523 or 524 raw units.
        // A single exact row still projects and publishes Q32.32
        // motion. Bound its relative error by the library tolerance
        // with one raw unit as the minimum representable allowance.
        Fixed64 tolerance = FixedMath.Max(Fixed64.MinIncrement, Fixed64.Epsilon * speed);
        Assert.True((moving.LinearVelocity.X + speed).Abs() <= tolerance);
        Assert.True(moving.LinearVelocity.MagnitudeSquared <= (speed + tolerance) * (speed + tolerance));
        Assert.Equal(Fixed64.Zero, moving.LinearVelocity.Y);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Fact]
    public void PlanarFace_OverflowingStaticFrictionLimitPreservesBothNormalLoads()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            new Gravitas.Materials.PhysicsMaterial(Fixed64.MaxValue, Fixed64.Zero, Fixed64.One);
        moving.AddLinearImpulse(Vector2d.Right * (Fixed64)4);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, depth: Fixed64.Zero);

        pair.MarkColliding(context.FrameCount);

        // Each load is 4, so its static limit exceeds Fixed64 even
        // though this purely normal collision needs no friction impulse.
        Assert.Equal(Vector2d.Left * (Fixed64)4, moving.LinearVelocity);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
        for (int i = 0; i < 2; i++)
        {
            Assert.True(pair.TryGetWarmStartImpulse(default, pair.Manifold[i].ContactId, out var impulse));
            Assert.Equal((Fixed64)4, impulse.NormalImpulse);
            Assert.Equal(Fixed64.Zero, impulse.TangentImpulse);
        }
    }

    [Fact]
    public void PlanarFace_OpposingRotationOnlyArmsCannotBothRebound()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Position;
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        moving.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, Fixed64.Zero);

        pair.MarkColliding(context.FrameCount);

        // With translation locked, reversing one end closes the other.
        // The second scalar row arrests that rotation in contact order.
        Assert.Equal(Vector2d.Zero, moving.LinearVelocity);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void PlanarFace_WideIntermediateFallsBackBeforePublishingEitherEndpoint(bool wideLever)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material = Gravitas.Materials.PhysicsMaterial.Frictionless;
        moving.AddLinearImpulse(Vector2d.Right);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);
        // The second diagonal or its product with a retained impulse
        // exceeds Fixed64. The center row alone stops this translation.
        var end = new Vector2d(Fixed64.One, wideLever ? (Fixed64)65536 : Fixed64.One);
        pair.Manifold.AddContact(end, end, Fixed64.Zero, Vector2d.Right);
        if (!wideLever)
            pair.StoreWarmStartImpulse(default, pair.Manifold[1].ContactId, Fixed64.MaxValue, Fixed64.Zero);

        CollisionResponse2D.Resolve(pair, applyCachedImpulse: false, applyPositionCorrection: false);

        Assert.Equal(Vector2d.Zero, moving.LinearVelocity);
        // If the far endpoint sorts first, a single sequential sweep
        // leaves at most the spin needed to offset its incoming speed.
        Assert.InRange(moving.AngularVelocity.m_rawValue, 0L, Fixed64.FromFraction(1, 65536).m_rawValue);
    }

    [Fact]
    public void PlanarFace_LongLeverDoesNotAmplifyRoundedNormalLoad()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var moving = CreateBox(context, Vector2d.Zero);
        var wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material = Gravitas.Materials.PhysicsMaterial.Frictionless;
        moving.AddLinearImpulse(Vector2d.Right);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        var near = new Vector2d(Fixed64.One, (Fixed64)2048);
        var far = new Vector2d(Fixed64.One, (Fixed64)4096);
        pair.Manifold.SetContact(near, near, Fixed64.Zero, Vector2d.Right);
        pair.Manifold.AddContact(far, far, Fixed64.Zero, Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        // One raw unit of final yaw uncertainty spans 2048 raw units at
        // the loaded endpoint. Rounding the load first exceeds that bound.
        var residual = moving.LinearVelocity.X - near.Y * moving.AngularVelocity;
        Assert.InRange(residual.m_rawValue, -2049L, 2049L);
        Assert.True(moving.LinearVelocity.X < far.Y * moving.AngularVelocity);
    }

    [Theory]
    [InlineData(-1)]
    [InlineData(0)]
    [InlineData(1)]
    public void PlanarFace_ThresholdUsesCombinedPointSpeedBeforeRounding(int yawOffsetRaw)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var threshold = Fixed64.FromFraction(9, 8);
        context.Settings.RestitutionVelocityThreshold = threshold;
        var size = new Vector2d(Fixed64.Two, Fixed64.One);
        var a = CreateBody(context, new LSAABBoxCollider2D(size), Vector2d.Zero);
        var b = CreateBody(context, new LSAABBoxCollider2D(size), Vector2d.Right * Fixed64.Two);
        a.Collider.Material = b.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.One);
        a.AddLinearImpulse(Vector2d.Right);
        var offset = Fixed64.FromRaw(yawOffsetRaw);
        var spin = Fixed64.FromFraction(1, 8) + offset;
        a.ApplyCollisionAngularVelocityDelta(-spin);
        b.ApplyCollisionAngularVelocityDelta(spin);
        var pair = new CollisionPair2D(a.Collider, b.Collider);
        Assert.True(CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount));
        Assert.Equal(2, pair.Manifold.Count);

        pair.MarkColliding(context.FrameCount);

        // At Y = +1/2 each angular contribution carries half the offset.
        // Rounding separately erases the one raw unit that enables rebound.
        // Allow one raw unit per component of the two endpoint responses.
        var translation = b.LinearVelocity.X - a.LinearVelocity.X;
        var rotation = (b.AngularVelocity - a.AngularVelocity) * Fixed64.Half;
        var target = yawOffsetRaw > 0 ? threshold + offset : Fixed64.Zero;
        Assert.InRange((translation - rotation - target).m_rawValue, -8L, 8L);
        Assert.InRange((translation + rotation).m_rawValue, -8L, 8L);
    }
}
