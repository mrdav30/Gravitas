using FixedMathSharp;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedQueryCcdTests
{
    [Fact]
    public void PlanarSweep_UnderDrivenVerticalContact_PreservesHorizontalVelocity()
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var slab = CreateCircle2D(context, -Vector2d.Right);
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(7, 2), isKinematic: true).Body;
        slab.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        slab.AddForce(Vector2d.Right * Fixed64.Two);
        sphere.ContinuousCollisionMode = ContinuousCollisionMode.Discrete;
        sphere.Agent.Transform.LocalPosition = Vector3d.Down * Fixed64.FromFraction(3, 2);

        context.Simulate();
        context.LateSimulate();

        // The driven target supplies no inverse mass. A vertical hit can
        // stop the sweep at contact but cannot remove planar momentum.
        Assert.True(slab.LastContinuousCollisionToiIterationCount > 0);
        Assert.Equal(Vector2d.Zero, slab.Position);
        Assert.Equal(Vector2d.Right * Fixed64.Two, slab.LinearVelocity);
        Assert.Equal(Fixed64.Zero, slab.AngularVelocity);
        Assert.Equal(Vector3d.Down * Fixed64.FromFraction(3, 2), sphere.Position3d);
    }

    [Theory]
    [InlineData(true, true)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void DrivenSphere_TransfersSlipOnlyWithARoughLoadedRim(bool rim, bool rough)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var slab = CreateCircle2D(context, Vector2d.Zero);
        var start = new Vector3d(rim ? Fixed64.FromFraction(4, 5) : Fixed64.Zero,
            Fixed64.FromFraction(17, 5), -Fixed64.One);
        var end = start + Vector3d.Down * (Fixed64)5 + Vector3d.Forward * Fixed64.Two;
        var sphere = CreateSphere3D(context, start, isKinematic: true).Body;
        slab.Collider.Material = sphere.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(rough ? Fixed64.Quarter : Fixed64.Zero, Fixed64.Zero);
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        slab.Sleep();
        sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        sphere.Agent.Transform.LocalPosition = end;

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(end, sphere.Position3d);
        Assert.False(sphere.LastContinuousCollisionToiIterationLimitReached);
        if (!rim)
        {
            // Neither participant can respond along a vertical normal.
            Assert.Equal(Vector2d.Zero, slab.LinearVelocity);
            Assert.Equal(Vector2d.Zero, slab.Position);
            Assert.True(slab.IsSleeping);
            return;
        }

        Assert.False(slab.IsSleeping);
        Assert.True(slab.LinearVelocity.X < Fixed64.Zero);
        if (rough)
            Assert.True(slab.LinearVelocity.Y > Fixed64.Quarter, slab.LinearVelocity.ToString());
        else
            AssertNear(slab.LinearVelocity.Y, Fixed64.Zero);
        AssertNear(slab.Position.Y, slab.LinearVelocity.Y * Fixed64.Half);
    }

    [Theory]
    [InlineData(false, true)]
    [InlineData(true, true)]
    [InlineData(false, false)]
    [InlineData(true, false)]
    public void VerticalCapImpact_TransfersOnlyAllowedMotionAtTimeOfImpact(bool planarSource, bool rough)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        var slab = CreateCircle2D(context, planarSource ? -Vector2d.Right : Vector2d.Zero);
        var sphere = CreateSphere3D(context, Vector3d.Up * Fixed64.FromFraction(7, 2)
            - (planarSource ? Vector3d.Zero : Vector3d.Right)).Body;
        slab.Collider.Material = sphere.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(rough ? Fixed64.One : Fixed64.Zero, Fixed64.Zero);
        sphere.FreezeAxes = BodyFreezeAxes3D.Rotation;
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        if (planarSource)
        {
            slab.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            slab.AddForce(Vector2d.Right * Fixed64.Two);
        }
        else
        {
            sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            sphere.AddForce(Vector3d.Right * Fixed64.Two);
            slab.Sleep();
        }
        sphere.AddForce(Vector3d.Down * (Fixed64)5);

        context.Simulate();
        context.LateSimulate();

        // At t = 1/2 the two centers align in X/Z and the sphere touches
        // the cap at Y = 1/2. Equal masses without spin need one unit of
        // tangent impulse to stick, well inside the five-unit rough limit.
        Fixed64 expectedSlab = rough ? Fixed64.One : planarSource ? Fixed64.Two : Fixed64.Zero;
        Fixed64 expectedSphere = Fixed64.Two - expectedSlab;
        Assert.Equal(Vector2d.Right * expectedSlab, slab.LinearVelocity);
        Assert.Equal(Vector3d.Right * expectedSphere, sphere.LinearVelocity);
        Assert.Equal(Vector2d.Right * (expectedSlab * Fixed64.Half), slab.Position);
        Assert.Equal(Vector3d.Up + Vector3d.Right * (expectedSphere * Fixed64.Half), sphere.Position3d);
        Assert.Equal(!rough && !planarSource, slab.IsSleeping);
        Assert.False(slab.LastContinuousCollisionToiIterationLimitReached);
        Assert.False(sphere.LastContinuousCollisionToiIterationLimitReached);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void RimImpact_BalancesHorizontalMomentumAndDissipatesSlip(bool planarSource, bool highFriction)
    {
        using var context = CreateMixedContext(frameRate: 1);
        context.Environment.Gravity = Fixed64.Zero;
        // At t = 1/2 the sphere is (3/10, 4/10, 0) from the nearest rim
        // point. A Z impulse is purely tangential at this oblique contact.
        var slab = CreateCircle2D(context, planarSource ? -Vector2d.Forward : Vector2d.Zero);
        var sphere = CreateSphere3D(context, new Vector3d(Fixed64.FromFraction(4, 5),
            Fixed64.FromFraction(17, 5), planarSource ? Fixed64.Zero : -Fixed64.One)).Body;
        slab.Collider.Material = sphere.Collider.Material = PhysicsMaterialTestHelper.WithFrictionAndRestitution(
            highFriction ? Fixed64.One : Fixed64.Quarter, Fixed64.Zero);
        sphere.FreezeAxes = BodyFreezeAxes3D.Rotation;
        slab.FreezeAxes = BodyFreezeAxes2D.Rotation;
        if (planarSource)
        {
            slab.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            slab.AddForce(Vector2d.Forward * Fixed64.Two);
        }
        else
        {
            sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            sphere.AddForce(Vector3d.Forward * Fixed64.Two);
        }
        sphere.AddForce(Vector3d.Down * (Fixed64)5);

        context.Simulate();
        context.LateSimulate();

        // Only the low-friction cone guarantees a leftward slab impulse.
        // Its X tangent component is bounded by 0.8 * 1/4 of the normal
        // impulse, while the normal contributes 0.6.
        if (!highFriction)
            Assert.True(slab.LinearVelocity.X < Fixed64.Zero, slab.LinearVelocity.ToString());
        Assert.True(slab.LinearVelocity.Y > Fixed64.Zero, slab.LinearVelocity.ToString());
        Assert.True(sphere.LinearVelocity.Z > Fixed64.Zero, sphere.LinearVelocity.ToString());
        Assert.Equal(Vector2d.Forward * Fixed64.Two, slab.LinearVelocity + sphere.LinearVelocity.ToVector2d());
        Assert.True(sphere.LinearVelocity.MagnitudeSquared + slab.LinearVelocity.MagnitudeSquared < (Fixed64)29);
        Assert.False(slab.LastContinuousCollisionToiIterationLimitReached);
        Assert.False(sphere.LastContinuousCollisionToiIterationLimitReached);
    }
}
