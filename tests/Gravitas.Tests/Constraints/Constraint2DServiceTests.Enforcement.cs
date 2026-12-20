using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Diagnostics;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed partial class Constraint2DServiceTests
{
    [Theory]
    [InlineData(1, 1, false)]
    [InlineData(1, 1, true)]
    [InlineData(2, 0, false)]
    [InlineData(0, 2, false)]
    public void PlanarJoint_DistanceProjectsTheAppliedImpulseOnce(int x, int y, bool lockPosition)
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = 1;
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var offset = new Vector2d(x, y);
        var moving = CreateBody(context, offset);
        moving.FreezeAxes = lockPosition ? BodyFreezeAxes2D.Position : BodyFreezeAxes2D.PositionY;
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, moving, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Distance,
            JointLimit2D.Distance(Fixed64.One), JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));

        Step(context);

        var applied = joint.LastSolveMetrics.IncrementalImpulseMagnitude;
        Assert.Equal(1, joint.LastSolvedRowCount);
        Assert.Equal(lockPosition || x == 0, applied == Fixed64.Zero);
        if (x == 1 && !lockPosition)
        {
            // A diagonal unit row has half of its mobility available. The
            // requested closing speed is 40% of distance error at 4 Hz.
            var closingSpeed = (FixedMath.Sqrt(Fixed64.Two) - Fixed64.One) * Fixed64.FromFraction(8, 5);
            Assert.InRange((applied - Fixed64.Two * closingSpeed).m_rawValue, -8L, 8L);
        }
        // For unit mass the unlocked X component is -J cos(theta).
        // Normalization and the impulse product each round in Q32.32.
        var expected = -applied * offset.Normalized.X;
        Assert.InRange((moving.LinearVelocity.X - expected).m_rawValue, -2L, 2L);
        Assert.Equal(Fixed64.Zero, moving.LinearVelocity.Y);
        Assert.Equal(Fixed64.Zero, moving.AngularVelocity);
    }

    [Fact]
    public void PlanarJoint_FrozenLinearComponentStillProducesTorqueAtAnOffsetAnchor()
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var rotor = CreateBody(context, Vector2d.Forward);
        rotor.FreezeAxes = BodyFreezeAxes2D.PositionY;
        var frame = new JointFrame2D(Vector2d.Right, Fixed64.Zero);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, rotor, JointFrame2D.Identity, frame, JointType2D.Distance,
            JointLimit2D.Distance(Fixed64.One), JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));

        JointSolver2D.Solve(joint, applyCachedImpulse: false);

        // Both impulse components are equal. Only X moves the center, while
        // Y acts on a unit lever and supplies the entire angular impulse.
        Assert.True(rotor.LinearVelocity.X < Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, rotor.LinearVelocity.Y);
        Assert.Equal(rotor.LinearVelocity.X * rotor.EffectiveInverseMomentOfInertia, rotor.AngularVelocity);
    }

    [Theory]
    [InlineData(JointType2D.Distance, 0, 0)]
    [InlineData(JointType2D.Pin, 3, 2)]
    public void PlanarJoint_DisappearingRowRetiresWarmImpulse(
        JointType2D type, int cacheSlot, int remainingRows)
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        bool distance = type == JointType2D.Distance;
        var moving = CreateBody(context, distance ? Vector2d.Right : Vector2d.Zero, Fixed64.One);
        var limit = distance
            ? JointLimit2D.Distance(Fixed64.Zero)
            : JointLimit2D.Angular(-Fixed64.Half, Fixed64.Half);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, moving, JointFrame2D.Identity, JointFrame2D.Identity, type,
            limit, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        JointSolver2D.Solve(joint, applyCachedImpulse: false);
        var work = joint.AccumulatedImpulseMagnitude;
        moving.SetPosition(Vector2d.Zero);
        moving.SetRotation(Fixed64.Zero);
        Assert.NotEqual(Fixed64.Zero, joint.GetCachedImpulse(cacheSlot));

        JointSolver2D.Solve(joint, applyCachedImpulse: true);

        Assert.Equal(remainingRows, joint.LastSolvedRowCount);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(cacheSlot));
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.IncrementalImpulseMagnitude);
        Assert.Equal(work, joint.AccumulatedImpulseMagnitude);
    }

    public static TheoryData<int, int, bool> MotorAtTargetCases
    {
        get
        {
            var cases = new TheoryData<int, int, bool>();
            foreach (int halfUnits in new[] { 1, 2, 4 })
                foreach (int iterations in new[] { 1, 2, 6 })
                    foreach (bool fullStep in new[] { false, true })
                        cases.Add(halfUnits, iterations, fullStep);
            return cases;
        }
    }

    [Theory]
    [MemberData(nameof(MotorAtTargetCases))]
    public void PlanarJoint_MotorAtTargetDissipatesSpin(int halfUnits, int iterations, bool fullStep)
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = iterations;
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        // Place the full-step body one integration interval before the
        // target. Both paths then enter response at exactly zero error.
        var rotor = CreateBody(context, Vector2d.Zero, fullStep ? -context.DeltaTime : Fixed64.Zero);
        var motor = JointMotor2D.Angular(Fixed64.Zero, Fixed64.One, Fixed64.FromFraction(halfUnits, 2), (Fixed64)100);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, rotor, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin,
            JointLimit2D.Unrestricted, motor, JointCollisionPolicy.SuppressLinked));
        rotor.ApplyCollisionAngularVelocityDelta(Fixed64.One);

        if (fullStep)
            Step(context);
        else
            for (int i = 0; i < iterations; i++)
                JointSolver2D.Solve(joint, applyCachedImpulse: false);

        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.MotorErrorMagnitude);
        Assert.Equal(Vector2d.Zero, rotor.LinearVelocity);
        Assert.Equal(Fixed64.Zero, rotor.AngularVelocity);
        Assert.Equal(3, joint.LastSolvedRowCount);
        var stoppingImpulse = Fixed64.One / rotor.EffectiveInverseMomentOfInertia;
        Assert.Equal(stoppingImpulse, joint.AccumulatedImpulseMagnitude);
        Assert.Equal(iterations == 1 ? stoppingImpulse : Fixed64.Zero, joint.LastSolveMetrics.MotorImpulseMagnitude);

        // A one-sweep stop leaves a signed braking impulse for the next
        // warm start. Replaying it must not restart a stationary rotor.
        if (fullStep)
            Step(context);
        else
            JointSolver2D.Solve(joint, applyCachedImpulse: true);
        Assert.Equal(Fixed64.Zero, rotor.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(4));
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(-1, true)]
    [InlineData(-1, false)]
    public void PlanarJoint_AtWrapOnlyAFullAngleRangeAllowsOutwardSpin(int sign, bool fullRange)
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var rotor = CreateBody(context, Vector2d.Zero, (Fixed64)sign * Fixed64.Pi);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, rotor, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin,
            JointLimit2D.Angular(-Fixed64.Pi, fullRange ? Fixed64.Pi : Fixed64.Zero),
            JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        rotor.ApplyCollisionAngularVelocityDelta((Fixed64)sign);

        JointSolver2D.Solve(joint, false);

        Assert.Equal(fullRange ? (Fixed64)sign : Fixed64.Zero, rotor.AngularVelocity);
        Assert.Equal(fullRange ? 2 : 3, joint.LastSolvedRowCount);
    }

    [Fact]
    public void PlanarJoint_SwitchingLimitSidesDiscardsAnOpposingWarmImpulse()
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var rotor = CreateBody(context, Vector2d.Zero, Fixed64.One);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, rotor, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin,
            JointLimit2D.Angular(-Fixed64.Half, Fixed64.Half),
            JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        JointSolver2D.Solve(joint, applyCachedImpulse: false);
        rotor.SetRotation(-Fixed64.Half);
        rotor.ApplyCollisionAngularVelocityDelta(-rotor.AngularVelocity);
        Assert.True(joint.GetCachedImpulse(3) < Fixed64.Zero);

        JointSolver2D.Solve(joint, applyCachedImpulse: true);

        Assert.Equal(Fixed64.Zero, rotor.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(3));
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.IncrementalImpulseMagnitude);
    }

    [Theory]
    [InlineData(JointType2D.Pin, -1, -1)]
    [InlineData(JointType2D.Pin, -1, 1)]
    [InlineData(JointType2D.Pin, 1, -1)]
    [InlineData(JointType2D.Pin, 1, 1)]
    [InlineData(JointType2D.Pin, 0, -1)]
    [InlineData(JointType2D.Pin, 0, 1)]
    [InlineData(JointType2D.Prismatic, -1, -1)]
    [InlineData(JointType2D.Prismatic, -1, 1)]
    [InlineData(JointType2D.Prismatic, 1, -1)]
    [InlineData(JointType2D.Prismatic, 1, 1)]
    [InlineData(JointType2D.Prismatic, 0, -1)]
    [InlineData(JointType2D.Prismatic, 0, 1)]
    public void PlanarJoint_ExactStopAllowsOnlyInwardSpeed(JointType2D type, int side, int velocity)
    {
        using var context = CreateConstraintContext();
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        bool pin = type == JointType2D.Pin;
        var bound = side == 0 ? Fixed64.Zero : Fixed64.Half;
        var endpoint = (Fixed64)side * bound;
        var moving = CreateBody(context, pin ? Vector2d.Zero : Vector2d.Right * endpoint, pin ? endpoint : Fixed64.Zero);
        var limit = pin ? JointLimit2D.Angular(-bound, bound) : JointLimit2D.Slider(-bound, bound);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, moving, JointFrame2D.Identity, JointFrame2D.Identity, type,
            limit, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        if (pin)
            moving.ApplyCollisionAngularVelocityDelta((Fixed64)velocity);
        else
            moving.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)velocity);
        context.Diagnostics.Enable(eventCapacity: 8, drawCommandCapacity: 8);

        JointSolver2D.Solve(joint, applyCachedImpulse: false);

        var expected = side * velocity < 0 ? (Fixed64)velocity : Fixed64.Zero;
        Assert.Equal(expected, pin ? moving.AngularVelocity : moving.LinearVelocity.X);
        Assert.Equal(3, joint.LastSolvedRowCount);
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.LimitErrorMagnitude);
        foreach (var entry in context.Diagnostics.Events)
            Assert.NotEqual(GravitasDiagnosticEventKind.JointLimitReached, entry.Kind);
    }

    [Fact]
    public void PlanarJoint_OrderingPinMotorCannotDrivePastAnActiveAngularLimit()
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = 1;
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var rotor = CreateBody(context, Vector2d.Zero, Fixed64.FromFraction(3, 5));
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, rotor, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin,
            JointLimit2D.Angular(-Fixed64.Half, Fixed64.Half),
            JointMotor2D.Angular(Fixed64.One, (Fixed64)4, Fixed64.Zero, (Fixed64)100),
            JointCollisionPolicy.SuppressLinked));

        Step(context);

        // The motor wants +1.6 rad/s. Closing 40% of the 0.1 rad violation
        // at 4 Hz instead requires -0.16 rad/s after the limit impulse.
        Assert.Equal(4, joint.LastSolvedRowCount);
        Assert.True(joint.LastSolveMetrics.MotorImpulseMagnitude > Fixed64.Zero);
        Assert.InRange((rotor.AngularVelocity + Fixed64.FromFraction(4, 25)).m_rawValue, -8L, 8L);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarJoint_OrderingOffCenterSliderDrivePreservesYawLock(bool limited)
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = 1;
        var rail = CreateBody(context, Vector2d.Zero, immovable: true);
        var slider = CreateBody(context, Vector2d.Right * Fixed64.FromFraction(3, 5));
        var frame = new JointFrame2D(Vector2d.Forward, Fixed64.Zero);
        var limits = limited ? JointLimit2D.Slider(-Fixed64.Half, Fixed64.Half) : JointLimit2D.Unrestricted;
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            rail, slider, frame, frame, JointType2D.Prismatic, limits,
            JointMotor2D.Linear(Fixed64.One, (Fixed64)4, Fixed64.Zero, (Fixed64)100),
            JointCollisionPolicy.SuppressLinked));

        Step(context);

        Assert.Equal(limited ? 4 : 3, joint.LastSolvedRowCount);
        Assert.True(joint.LastSolveMetrics.MotorImpulseMagnitude > Fixed64.Zero);
        Assert.True(limited ? slider.LinearVelocity.X < Fixed64.Zero : slider.LinearVelocity.X > Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, slider.AngularVelocity);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(6)]
    public void PlanarJoint_OrderingLateStrikerCannotSpinAnAlignedWeld(int iterations)
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = iterations;
        var anchor = CreateBody(context, Vector2d.Zero, immovable: true);
        var square = new LSPolygonCollider2D(
            new Vector2d(-1, -1), new Vector2d(1, -1), new Vector2d(1, 1), new Vector2d(-1, 1))
        {
            Material = PhysicsMaterial.Frictionless
        };
        var target = new SolidBody2D(new TestMatterAgent(context), square) { Mass = Fixed64.One };
        target.Initialize(Vector2d.Zero);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            anchor, target, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Weld,
            JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        var striker = CreateBody(context, new Vector2d(Fixed64.FromFraction(-9, 4), Fixed64.FromFraction(3, 4)));
        striker.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)4);

        Step(context);

        Assert.True(striker.LinearVelocity.X < (Fixed64)4);
        Assert.Equal(3, joint.LastSolvedRowCount);
        Assert.True(joint.AccumulatedImpulseMagnitude > Fixed64.Zero);
        Assert.True(target.AngularVelocity.Abs() <= Fixed64.Epsilon, $"Remaining spin {target.AngularVelocity}");
    }

    [Fact]
    public void PlanarJoint_SliderMotorCapsEachSweepAndClearsItsWarmStartWhenRetargeted()
    {
        using var context = CreateConstraintContext();
        var rail = CreateBody(context, -Vector2d.Right * Fixed64.Two, immovable: true);
        var railFrame = new JointFrame2D(Vector2d.Right * Fixed64.Two, Fixed64.Zero);
        var slider = CreateBody(context, Vector2d.Zero);
        var motor = JointMotor2D.Linear(Fixed64.Half, (Fixed64)3, Fixed64.Half, Fixed64.Half);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            rail, slider, railFrame, JointFrame2D.Identity, JointType2D.Prismatic,
            JointLimit2D.Unrestricted, motor, JointCollisionPolicy.SuppressLinked));

        // The implicit target speed is (3 * 1/2) / (1 + 1/2) = 1.
        JointSolver2D.Solve(joint, applyCachedImpulse: true);
        Assert.Equal(Fixed64.Half, slider.LinearVelocity.X);
        Assert.Equal(1, joint.LastSolveMetrics.ClampedRowCount);
        JointSolver2D.Solve(joint, applyCachedImpulse: false);
        Assert.Equal(Vector2d.Right, slider.LinearVelocity);
        Assert.Equal(Fixed64.Half, joint.LastSolveMetrics.MotorImpulseMagnitude);
        Assert.Equal(Fixed64.Half, joint.GetCachedImpulse(4));

        slider.SleepEnabled = true;
        slider.Sleep();
        Assert.True(slider.IsSleeping);
        Assert.True(context.Constraints2D.SetJointMotorTarget(joint.Id, -Fixed64.Half));
        Assert.False(slider.IsSleeping);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(4));
        JointSolver2D.Solve(joint, applyCachedImpulse: true);
        Assert.Equal(-Fixed64.Half, slider.LinearVelocity.X);
        joint.IsEnabled = false;
        Step(context);
        Assert.Equal(0, joint.LastSolvedRowCount);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(4));
        Assert.Equal(-Fixed64.Half, slider.LinearVelocity.X);
    }

    [Fact]
    public void PlanarJoint_RagdollDrivePreservesAngularMomentumAcrossALargeMassRatio()
    {
        using var context = CreateConstraintContext();
        context.Settings.DiscreteSolverIterations = 1;
        var root = CreateBody(context, Vector2d.Zero, isKinematic: true);
        var child = CreateBody(context, Vector2d.Zero, isKinematic: true);
        root.Mass = (Fixed64)1024;
        var ragdoll = context.Constraints2D.RegisterRagdoll(CreateTwoLinkRagdoll(root, child));
        ragdoll.ActivateDynamic();
        var motor = JointMotor2D.Angular(Fixed64.Half, (Fixed64)3, Fixed64.Half, Fixed64.One);
        context.Constraints2D.SetRagdollPoseTargets(ragdoll, new[] { motor });

        Step(context);

        var joint = ragdoll.GetJoint(0);
        Assert.Equal(3, joint.LastSolvedRowCount);
        Assert.True(joint.LastSolveMetrics.MotorImpulseMagnitude > Fixed64.Zero);
        var speed = child.AngularVelocity - root.AngularVelocity;
        Assert.InRange((speed - Fixed64.One).m_rawValue, -8L, 8L);
        // Equal radii make moments proportional to mass. One raw unit of
        // rounding on the heavy link is magnified by the mass ratio.
        var residual = root.Mass * root.AngularVelocity + child.AngularVelocity;
        Assert.InRange(residual.m_rawValue, -1024L, 1024L);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarJoint_ExtendedSliderAllowsCoRotation(bool fullStep)
    {
        using var context = CreateConstraintContext();
        var rotation = fullStep ? -context.DeltaTime : Fixed64.Zero;
        var rail = CreateBody(context, Vector2d.Zero, rotation);
        var tangent = Vector2d.Forward * Fixed64.Two;
        var slider = CreateBody(context, Vector2d.Right * Fixed64.Two + tangent * rotation, rotation);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            rail, slider, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Prismatic,
            JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        rail.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        slider.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        slider.ApplyCollisionLinearVelocityDelta(tangent);

        if (fullStep)
            Step(context);
        else
            JointSolver2D.Solve(joint, applyCachedImpulse: false);

        // The moving rail passes the slider at omega * extension = 2.
        Assert.Equal(Vector2d.Zero, rail.LinearVelocity);
        Assert.Equal(tangent, slider.LinearVelocity);
        Assert.Equal(Fixed64.One, rail.AngularVelocity);
        Assert.Equal(Fixed64.One, slider.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.AccumulatedImpulseMagnitude);
    }

    [Fact]
    public void PlanarJoint_ExtendedSliderTransfersAngularMomentumToItsRail()
    {
        using var context = CreateConstraintContext();
        var rail = CreateBody(context, Vector2d.Zero);
        var slider = CreateBody(context, Vector2d.Right * Fixed64.Two);
        var joint = context.Constraints2D.RegisterJoint(new JointDefinition2D(
            rail, slider, JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Prismatic,
            JointLimit2D.Unrestricted, JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
        slider.ApplyCollisionLinearVelocityDelta(Vector2d.Forward);

        JointSolver2D.Solve(joint, applyCachedImpulse: false);

        // The normal row sees two unit masses plus the rail's squared lever
        // times inverse inertia. The angular lock then shares spin equally.
        var impulse = Fixed64.One / (Fixed64.Two + (Fixed64)4 * rail.EffectiveInverseMomentOfInertia);
        Assert.Equal(impulse, rail.LinearVelocity.Y);
        Assert.Equal(Fixed64.One - impulse, slider.LinearVelocity.Y);
        Assert.Equal(impulse * rail.EffectiveInverseMomentOfInertia, rail.AngularVelocity);
        Assert.Equal(rail.AngularVelocity, slider.AngularVelocity);
    }
}
