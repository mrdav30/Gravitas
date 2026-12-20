using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedResponseTests
{
    [Theory]
    [InlineData(true, true, true, false)]
    [InlineData(true, true, true, true)]
    [InlineData(false, true, true, false)]
    [InlineData(true, false, true, false)]
    [InlineData(true, true, false, false)]
    public void VerticalWake_RequiresAnAppliedPlanarImpulse(bool loaded, bool sliding, bool frictional, bool otherPairs)
    {
        using var context = CreateMixedContext(32);
        context.Environment.DampingFactor = context.Environment.AirDensity = Fixed64.Zero;
        var rider = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4),
            preventAngularForces: true).Body;
        rider.UseManualGrounding();
        rider.SleepEnabled = false;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        if (!frictional)
            slab.Collider.Material = PhysicsMaterial.Frictionless;
        // Deliberately eligible to sleep immediately unless joined to the active rider.
        slab.SleepLinearSpeedThreshold = Fixed64.One;
        slab.SleepFrameThreshold = 1;
        slab.Sleep();
        if (otherPairs)
        {
            // A driven surface and a static rider neither bridge nor suppress
            // an unrelated free pair in the same response pass.
            var up = Vector3d.Up * Fixed64.FromFraction(3, 4);
            CreateSphere3D(context, Vector3d.Right * (Fixed64)3 + up);
            CreateCircle2D(context, Vector2d.Right * (Fixed64)3).SetMotionType(PhysicsMobilityType.Kinematic);
            CreateBodylessSphere3D(context, Vector3d.Left * (Fixed64)3 + up);
            CreateCircle2D(context, Vector2d.Left * (Fixed64)3);
        }
        if (loaded) rider.AddLinearImpulse(Vector3d.Down);
        if (sliding) rider.AddLinearImpulse(Vector3d.Right);

        Step(context);

        Assert.Equal(otherPairs ? 3 : 1, context.MixedCollisions.ActivePairCount);
        bool exchanged = loaded && sliding && frictional;
        Assert.Equal(!exchanged, slab.IsSleeping);
        Assert.Equal(exchanged ? Fixed64.Half : Fixed64.Zero, slab.LinearVelocity.X);
        Assert.Equal((sliding ? Fixed64.One : Fixed64.Zero) - slab.LinearVelocity.X, rider.LinearVelocity.X);

        // No new normal load. A previous friction exchange cannot keep this slab awake.
        Step(context);
        Assert.True(slab.IsSleeping);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void VerticalWake_TwoRidersShareTheSlabsFrictionSolve(bool reverse, bool compound)
    {
        using var context = CreateMixedContext(32);
        context.Settings.DiscreteSolverIterations = 8;
        context.Environment.DampingFactor = context.Environment.AirDensity = Fixed64.Zero;
        var slab = compound ? CompoundSlab() : CreateCircle2D(context, Vector2d.Zero, radius: (Fixed64)4);
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        slab.Sleep();
        var first = Rider(reverse ? 2 : -2);
        var second = Rider(reverse ? -2 : 2);
        (reverse ? second : first).AddLinearImpulse(Vector3d.Right);

        Step(context);

        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        Assert.False(slab.IsSleeping);
        Assert.Equal(Fixed64.One, first.LinearVelocity.X + second.LinearVelocity.X + slab.LinearVelocity.X);
        // With three equal masses each sweep halves each rider/slab velocity difference.
        var tolerance = Fixed64.FromFraction(1, 1 << context.Settings.DiscreteSolverIterations);
        Assert.True((first.LinearVelocity.X - slab.LinearVelocity.X).Abs() <= tolerance);
        Assert.True((second.LinearVelocity.X - slab.LinearVelocity.X).Abs() <= tolerance);

        SolidBody2D CompoundSlab()
        {
            var surface = new LSCompoundCollider2D(
                CompoundColliderPart2D.Circle((Fixed64)4, Vector2d.Zero, PhysicsMaterial.Default))
                { Material = PhysicsMaterial.Frictionless };
            var body = new SolidBody2D(new TestMatterAgent(context), surface) { Mass = Fixed64.One };
            body.Initialize(Vector2d.Zero);
            return body;
        }

        SolidBody Rider(int x)
        {
            var position = Vector3d.Right * (Fixed64)x + Vector3d.Up * Fixed64.FromFraction(3, 4);
            var rider = CreateSphere3D(context, position, preventAngularForces: true).Body;
            rider.UseManualGrounding();
            rider.AddLinearImpulse(Vector3d.Down);
            return rider;
        }
    }

    [Theory]
    [InlineData(true, 1)]
    [InlineData(false, 1)]
    [InlineData(true, 6)]
    [InlineData(false, 6)]
    public void VerticalWake_AppliedFrictionPropagatesToASleepingSideContact(bool frictional, int radius)
    {
        using var context = CreateMixedContext(32);
        context.Environment.DampingFactor = context.Environment.AirDensity = Fixed64.Zero;
        var slab = CreateCircle2D(context, Vector2d.Zero, radius: (Fixed64)radius);
        var side = CreateSphere3D(context, Vector3d.Right * ((Fixed64)radius + Fixed64.Half),
            preventAngularForces: true).Body;
        side.UseManualGrounding();
        Step(context);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);

        var rider = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4),
            preventAngularForces: true).Body;
        rider.UseManualGrounding();
        if (!frictional)
            rider.Collider.Material = PhysicsMaterial.Frictionless;
        slab.Sleep();
        side.Sleep();
        rider.AddLinearImpulse(Vector3d.Right + Vector3d.Down);

        Step(context);

        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        Assert.Equal(!frictional, slab.IsSleeping);
        Assert.Equal(!frictional, side.IsSleeping);
        Assert.Equal(frictional, side.LinearVelocity.X > Fixed64.Zero);
    }

    [Fact]
    public void VerticalWake_RetainsRemoteTriggerPairsAndLeavesUnrelatedSleepersAlone()
    {
        using var context = CreateMixedContext(32);
        var slab = CreateCircle2D(context, Vector2d.Zero, radius: (Fixed64)4);
        var sidePosition = Vector3d.Right * Fixed64.FromFraction(9, 2);
        var side = CreateSphere3D(context, sidePosition).Body;
        var remoteSphere = CreateSphere3D(context, Vector3d.Left * (Fixed64)7).Body;
        var remoteCircle = CreateCircle2D(context, Vector2d.Left * (Fixed64)6);
        var trigger3D = CreateBodylessSphere3D(context, Vector3d.Left * (Fixed64)3);
        trigger3D.IsTrigger = true;
        var trigger2D = CreateBodylessCircle2D(context, sidePosition.ToVector2d(), isTrigger: true);
        int exits = 0;
        trigger2D.OnMixedTriggerExit += _ => exits++;
        trigger3D.OnMixedTriggerExit += _ => exits++;
        Step(context);
        Assert.Equal(4, context.MixedCollisions.ActivePairCount);
        remoteCircle.Sleep();
        remoteSphere.Sleep();
        slab.Sleep();
        side.Sleep();
        var rider = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(3, 4)).Body;
        rider.UseManualGrounding();
        rider.AddLinearImpulse(Vector3d.Right + Vector3d.Down);

        Step(context);

        Assert.Equal(5, context.MixedCollisions.ActivePairCount);
        Assert.Equal(0, exits);
        Assert.False(slab.IsSleeping);
        Assert.False(side.IsSleeping);
        Assert.True(remoteCircle.IsSleeping);
        Assert.True(remoteSphere.IsSleeping);
    }

    [Fact]
    public void VerticalWake_UnrelatedAwakeVoxelOccupantCannotReactivateADormantIsland()
    {
        using var context = CreateMixedContext(32);
        var left = CreateSphere3D(context, Vector3d.Left).Body;
        var right = CreateSphere3D(context, Vector3d.Right).Body;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        left.Sleep();
        right.Sleep();
        slab.Sleep();

        // This awakens distribution in both occupied voxels while the only
        // admitted constraints remain those of the sleeping component.
        var observer = CreateSphere3D(context, Vector3d.Zero).Body;
        observer.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        Step(context);

        Assert.Equal(2, context.MixedCollisions.LastBroadPhaseCandidateCount);
        Assert.Equal(0, CountMixedIslandEvents(context));
        Assert.True(left.IsSleeping && right.IsSleeping && slab.IsSleeping);
    }
}
