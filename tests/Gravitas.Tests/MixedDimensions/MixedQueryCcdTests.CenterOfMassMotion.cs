using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedQueryCcdTests
{
    [Theory]
    [InlineData(true, true, true)]
    [InlineData(true, false, true)]
    [InlineData(false, true, true)]
    [InlineData(false, false, true)]
    [InlineData(true, true, false)]
    [InlineData(true, false, false)]
    [InlineData(false, true, false)]
    [InlineData(false, false, false)]
    public void CenterOfMassMotion_MixedArcFollowsMassPivot(bool planarSpin, bool asTarget, bool orbital)
    {
        using var context = CreateMixedContext();
        context.Environment.Gravity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var radius = Fixed64.FromFraction(1, 8);
        var arm = (Fixed64)3;
        // Quarter turn from -X to +Z. The chord is over 0.8 units
        // from the arc midpoint, well beyond the sum of both radii.
        var diagonal = arm / FixedMath.Sqrt((Fixed64)2);
        var midpoint = new Vector2d(-diagonal, diagonal);
        var start = -Vector2d.Right * arm;
        var origin = orbital ? start : Vector2d.Zero;
        var position = planarSpin ? origin : midpoint;
        var circle = new SolidBody2D(new TestMatterAgent(context),
            new LSCircleCollider2D(radius) { LocalOffset = planarSpin && !orbital ? start : Vector2d.Zero }) { Mass = Fixed64.One };
        circle.Initialize(position);
        var spatial = planarSpin ? midpoint : origin;
        var sphere = CreateBody3D(context, new LSSphereCollider { Radius = radius,
                LocalOffset = !planarSpin && !orbital ? start.ToVector3d(Fixed64.Zero) : Vector3d.Zero },
            new Vector3d(spatial.X, Fixed64.Zero, spatial.Y)).Body;
        sphere.UseManualGrounding();
        bool planarSource = planarSpin != asTarget;
        circle.ContinuousCollisionMode = planarSource ? ContinuousCollisionMode.Continuous : ContinuousCollisionMode.Discrete;
        sphere.ContinuousCollisionMode = planarSource ? ContinuousCollisionMode.Discrete : ContinuousCollisionMode.Continuous;
        if (planarSpin)
        {
            if (orbital) circle.LocalCenterOfMassOffset = Vector2d.Right * arm;
            circle.ApplyCollisionAngularVelocityDelta(-Fixed64.Pi * (Fixed64)2);
        }
        else
        {
            if (orbital) sphere.LocalCenterOfMassOffset = Vector3d.Right * arm;
            sphere.ApplyCollisionAngularVelocityDelta(Vector3d.Up * (Fixed64)8);
        }

        context.Simulate();
        context.LateSimulate();

        if (!orbital)
        {
            Assert.Equal(0, circle.LastContinuousCollisionToiIterationCount);
            Assert.Equal(0, sphere.LastContinuousCollisionToiIterationCount);
            Assert.Equal(Vector2d.Zero, circle.LinearVelocity);
            Assert.Equal(Vector3d.Zero, sphere.LinearVelocity);
            if (planarSpin)
            {
                Assert.NotEqual(Fixed64.Zero, circle.Rotation);
                Assert.Equal(start, circle.WorldCenterOfMass);
            }
            else
            {
                Assert.NotEqual(FixedQuaternion.Identity, sphere.Rotation);
                Assert.Equal(start.ToVector3d(Fixed64.Zero), sphere.WorldCenterOfMass);
            }
            return;
        }

        Assert.True(planarSource ? circle.LastContinuousCollisionToiIterationLimitReached : sphere.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(2, circle.ContinuousCollisionTrajectoryCount);
        Assert.Equal(2, sphere.ContinuousCollisionTrajectoryCount);
        var planarTail = circle.GetContinuousCollisionTrajectorySegment(1);
        var spatialTail = sphere.GetContinuousCollisionTrajectorySegment(1);
        Assert.Equal(planarTail.StartFraction, spatialTail.StartFraction);
        Assert.True(planarTail.StartFraction > Fixed64.Zero && planarTail.StartFraction < Fixed64.One);
        Assert.Equal(circle.Position, planarTail.EndPosition);
        Assert.Equal(sphere.Position3d, spatialTail.EndPosition);
        // The spinning mass center starts at zero. Only post-impact
        // translation may move it, within one rounding per segment.
        if (planarSpin)
        {
            var drift = circle.WorldCenterOfMass - planarTail.Displacement;
            Assert.InRange(drift.X.m_rawValue, -2L, 2L);
            Assert.InRange(drift.Y.m_rawValue, -2L, 2L);
        }
        else
        {
            var drift = sphere.WorldCenterOfMass - spatialTail.Displacement;
            for (int axis = 0; axis < 3; axis++)
                Assert.InRange(drift[axis].m_rawValue, -2L, 2L);
        }
        Assert.Equal(1, planarSource ? circle.LastContinuousCollisionToiIterationCount : sphere.LastContinuousCollisionToiIterationCount);
        Assert.NotEqual(Vector2d.Zero, circle.LinearVelocity);
        Assert.NotEqual(Vector3d.Zero, sphere.LinearVelocity);
    }

    [Theory]
    [InlineData(true, true)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(false, false)]
    public void CenterOfMassMotion_KinematicArmSweepsAboutHostOrigin(bool planarSpin, bool continuous)
    {
        using var context = CreateMixedContext();
        context.Environment.Gravity = Fixed64.Zero;
        var radius = Fixed64.Quarter;
        var arm = (Fixed64)3;
        var diagonal = arm / FixedMath.Sqrt((Fixed64)2);
        // Sample the intermediate arc for CCD and a closing endpoint for discrete response.
        var receiver = continuous
            ? new Vector2d(-diagonal, diagonal)
            : new Vector2d(Fixed64.FromFraction(9, 20), arm);
        var mode = continuous ? ContinuousCollisionMode.Continuous : ContinuousCollisionMode.Discrete;
        var circle = new SolidBody2D(new TestMatterAgent(context),
            new LSCircleCollider2D(radius) { LocalOffset = planarSpin ? -Vector2d.Right * arm : Vector2d.Zero })
            { Mass = Fixed64.One, ContinuousCollisionMode = mode };
        circle.Initialize(planarSpin ? Vector2d.Zero : receiver,
            motionType: planarSpin ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Dynamic);
        var sphere = CreateBody3D(context,
            new LSSphereCollider { Radius = radius, LocalOffset = planarSpin ? Vector3d.Zero : -Vector3d.Right * arm },
            planarSpin ? receiver.ToVector3d(Fixed64.Zero) : Vector3d.Zero, isKinematic: !planarSpin).Body;
        sphere.UseManualGrounding();
        sphere.ContinuousCollisionMode = mode;
        if (planarSpin)
            circle.Agent.Transform.LocalRotationXZRadians = -RotationalMixedQuarterTurn;
        else
            sphere.Agent.Transform.LocalRotation = RotationalMixedQuarterTurn3D;

        context.Simulate();
        context.LateSimulate();

        if (planarSpin)
        {
            Assert.Equal(Vector2d.Zero, circle.Position);
            Assert.True(sphere.LinearVelocity.X > Fixed64.Zero);
        }
        else
        {
            Assert.Equal(Vector3d.Zero, sphere.Position3d);
            Assert.True(circle.LinearVelocity.X > Fixed64.Zero);
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void CenterOfMassMotion_RoundTranslationKeepsSpinningOriginAtCompoundImpact(bool planarSource)
    {
        using var context = CreateMixedContext(1);
        context.Environment.Gravity = Fixed64.Zero;
        // The round source starts with its center at -3 X and its origin at -4.
        // At half time its center touches the compound at -1 X for any spin.
        LSCollider2D planar = planarSource
            ? new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right }
            : new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero));
        LSCollider spatial = planarSource
            ? new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero))
            : new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right };
        var circle = new SolidBody2D(new TestMatterAgent(context), planar) { Mass = Fixed64.One };
        circle.Initialize(planarSource ? Vector2d.Left * (Fixed64)4 : Vector2d.Zero);
        var sphere = CreateBody3D(context, spatial, planarSource ? Vector3d.Zero : Vector3d.Left * (Fixed64)4).Body;
        sphere.UseManualGrounding();
        circle.UseManualGrounding();
        if (planarSource)
        {
            circle.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            circle.AddLinearImpulse(Vector2d.Right * (Fixed64)4);
            circle.ApplyCollisionAngularVelocityDelta(Fixed64.Pi);
        }
        else
        {
            sphere.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            sphere.AddLinearImpulse(Vector3d.Right * (Fixed64)4);
            sphere.ApplyCollisionAngularVelocityDelta(Vector3d.Up * (Fixed64)4);
        }
        context.Simulate();
        context.LateSimulate();
        Assert.True(planarSource ? sphere.LinearVelocity.X > Fixed64.Zero : circle.LinearVelocity.X > Fixed64.Zero);
        Assert.Equal(circle.WorldCenterOfMass, circle.Collider.Center);
        Assert.Equal(sphere.WorldCenterOfMass, sphere.Collider.Center);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    public void CenterOfMassMotion_PlanarImpactInducesSpinOnlyForRemainingTime(int budget)
    {
        using var context = CreateMixedContext(1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = budget;
        var circle = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        circle.Initialize(Vector2d.Left * (Fixed64)3);
        circle.UseManualGrounding();
        circle.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        circle.LocalCenterOfMassOffset = Vector2d.Forward;
        var compound = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero));
        _ = CreateBody3D(context, compound, Vector3d.Zero, immovable: true);
        circle.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)4);
        PrepareMixedContinuousCollisionFrame(context);

        // Isolate the CCD impulse before any later discrete-contact correction.
        circle.LateSimulate(updateSleepState: false, updateColliderState: false);

        // The normal passes one unit below the COM at half time. The
        // impulse creates spin while the first half of the step stays straight.
        Assert.NotEqual(Fixed64.Zero, circle.AngularVelocity);
        Assert.Equal(1, circle.LastContinuousCollisionToiIterationCount);
        Assert.Equal(budget == 1, circle.LastContinuousCollisionToiIterationLimitReached);
        Fixed64 tailTime = budget == 1 ? Fixed64.Zero : Fixed64.Half;
        Assert.Equal(circle.AngularVelocity * tailTime, circle.Rotation);
        Assert.Equal(Vector2d.Left + Vector2d.Forward + circle.LinearVelocity * tailTime, circle.WorldCenterOfMass);
        Assert.Equal(circle.Rotation, circle.SampleContinuousCollisionRotation(Fixed64.One));
        Assert.Equal(circle.Position, circle.SampleContinuousCollisionPosition(Fixed64.One));
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void CenterOfMassMotion_SpatialImpactPublishesOnlyTheCommittedSpin(int iterationBudget)
    {
        using var context = CreateMixedContext(1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = iterationBudget;
        var target = new LSCompoundCollider2D(
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero))
        { Material = PhysicsMaterial.Frictionless };
        target.InitializeWithNoBody(new TestMatterAgent(context));
        var body = CreateBody3D(context, new LSSphereCollider
        {
            Radius = Fixed64.Half,
            Material = PhysicsMaterial.Frictionless
        }, Vector3d.Left * (Fixed64)3).Body;
        body.UseManualGrounding();
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.LocalCenterOfMassOffset = Vector3d.Forward;
        body.ApplyCollisionLinearVelocityDelta(Vector3d.Right * (Fixed64)4);
        PrepareMixedContinuousCollisionFrame(context);

        body.LateSimulate(updateSleepState: false, updateColliderState: false);

        // The X impulse misses the mass center by one Z unit. Only the
        // remaining half-step can rotate, subject to the shared TOI budget.
        Assert.NotEqual(Vector3d.Zero, body.AngularVelocity);
        Assert.Equal(iterationBudget == 1, body.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(iterationBudget == 1, body.Rotation == FixedQuaternion.Identity);
        Assert.Equal(body.Rotation, body.SampleContinuousCollisionRotation(Fixed64.One));
        Assert.Equal(body.Position3d, body.SampleContinuousCollisionPosition(Fixed64.One));
        Assert.True(FixedMath.Abs(body.WorldCenterOfMass.Z - Fixed64.One) <= Fixed64.MinIncrement * 2);
    }
}
