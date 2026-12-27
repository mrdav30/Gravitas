using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Tests.Serialization;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class ContinuousCollision2DTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SeparatedOrbits_KeepUnresolvedTargetMotionInTheSearch(bool extremeSpin)
    {
        using var context = CreateSpinContext(32);
        context.Environment.MaxSpeed = (Fixed64)(1 << 23);
        var source = CreateOrbit(Vector2d.Zero, Fixed64.One);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // The shapes cannot touch, but the target's arc bound can still exceed
        // the available clearance even at the search depth limit.
        CreateOrbit(Vector2d.Right * Fixed64.FromFraction(9, 2),
            extremeSpin ? (Fixed64)(1 << 21) : Fixed64.One);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(extremeSpin, source.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(extremeSpin ? 1 : 0, source.LastContinuousCollisionToiIterationCount);
        Assert.Equal(extremeSpin, source.Position == Vector2d.Zero);

        SolidBody2D CreateOrbit(Vector2d origin, Fixed64 speed)
        {
            var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), origin, immovable: false);
            body.SleepEnabled = false;
            body.LocalCenterOfMassOffset = Vector2d.Right;
            body.ApplyCollisionAngularVelocityDelta(speed);
            return body;
        }
    }

    [Fact]
    public void ScaledHandoff_RefreshesMassPropertiesWhenMotionResumes()
    {
        using var context = CreateSpinContext(1);
        var collider = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;

        Assert.True(body.ApplyContinuousCollisionHandoffState(Vector2d.Zero, Fixed64.Zero,
            Vector2d.Right, Fixed64.Zero, context.DeltaTime));
        Assert.True(body.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: true));

        Assert.Equal(Vector2d.Right * Fixed64.Two, body.LocalCenterOfMassOffset);
        Assert.Equal(collider.CalculateMomentOfInertia(body.Mass, body.LocalCenterOfMassOffset), body.MomentOfInertia);
    }

    [Fact]
    public void FailedScale_StillRejectsInvalidMomentOnMotion()
    {
        using var context = CreateSpinContext(1);
        var collider = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Zero));
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        body.Mass = Fixed64.MaxValue;
        body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        Assert.Throws<InvalidOperationException>(() => body.SetPosition(Vector2d.Right));

        body.AddLinearImpulse(Vector2d.Right * Fixed64.MaxValue);
        context.Simulate();
        var error = Assert.Throws<InvalidOperationException>(() => context.LateSimulate());
        Assert.Contains("moment of inertia", error.Message);
    }

    [Fact]
    public void PreparedOrbit_SameFrameHandoffReplacesTheSampledPath()
    {
        using var context = CreateSpinContext(1);
        var collider = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var before = body.SampleContinuousCollisionPosition(Fixed64.Half);
        Assert.NotEqual(Vector2d.Zero, before);
        Assert.Equal(before, body.SampleContinuousCollisionPosition(Fixed64.Half));

        // Replace the entire segment without changing its token or angular motion.
        Assert.True(body.ApplyContinuousCollisionHandoffState(Vector2d.Zero, Fixed64.Zero,
            Vector2d.Right, Fixed64.One, context.DeltaTime));
        Assert.Equal(before + Vector2d.Right * Fixed64.Half,
            body.SampleContinuousCollisionPosition(Fixed64.Half));
    }

    [Theory]
    [InlineData("position")]
    [InlineData("rotation")]
    [InlineData("travel")]
    [InlineData("spin")]
    [InlineData("pivot")]
    [InlineData("resampled pivot")]
    [InlineData("duration")]
    public void PreparedOrbit_UsesLiveMotionAfterAnEdit(string edit)
    {
        Assert.Equal(Move(false), Move(true));

        (Vector2d Position, Fixed64 Rotation) Move(bool prepareBeforeEdit)
        {
            using var context = CreateSpinContext(1);
            var collider = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right };
            var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
            body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
            context.AdvanceLateSimulateToken();
            if (prepareBeforeEdit)
                body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);

            switch (edit)
            {
                case "position":
                    body.SetPosition(Vector2d.Right);
                    break;
                case "rotation":
                    body.SetRotation(Fixed64.Quarter);
                    break;
                case "travel":
                    body.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
                    break;
                case "spin":
                    body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
                    break;
                case "pivot":
                case "resampled pivot":
                    body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
                    Assert.True(collider.RebuildRuntimeShapeOnly());
                    break;
                case "duration":
                    context.SetFrameRate(2);
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(edit));
            }

            if (prepareBeforeEdit && edit == "resampled pivot")
            {
                // The second sample shares the edited orbit. It cannot restore the old endpoint.
                body.SampleContinuousCollisionPosition(Fixed64.Half);
                body.SampleContinuousCollisionPosition(Fixed64.One);
            }

            body.LateSimulate();
            return (body.Position, body.Rotation);
        }
    }

    [Fact]
    public void PreparedOrbit_TracksSampleInputsAndRefreshedMassCenter()
    {
        using var context = CreateSpinContext(1);
        var collider = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var quarter = body.SampleContinuousCollisionPosition(Fixed64.Quarter);
        var midpoint = body.SampleContinuousCollisionPosition(Fixed64.Half);
        Assert.NotEqual(quarter, midpoint);

        body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        Assert.True(collider.RebuildRuntimeShapeOnly());
        Assert.Equal(Vector2d.Right * Fixed64.Two, body.LocalCenterOfMassOffset);
        var scaled = body.SampleContinuousCollisionPosition(Fixed64.Half);
        // Doubling the orbit arm can move the final rounding by one raw unit.
        for (int axis = 0; axis < 2; axis++)
            Assert.InRange(scaled[axis].m_rawValue - 2 * midpoint[axis].m_rawValue, -1L, 1L);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SeparatedMidpoints_KeepTheIsolatedOrbitAndShapePublications(bool offset)
    {
        Assert.Equal(Run(32), Run(2));

        (Vector2d Center, Fixed64 Rotation, uint Publications) Run(int spacing)
        {
            using var context = CreateSpinContext(32);
            var localOffset = offset ? Vector2d.Right * Fixed64.Quarter : Vector2d.Zero;
            var source = CreateParticipant(Vector2d.Zero);
            CreateParticipant(Vector2d.Right * (Fixed64)spacing);
            CreateParticipant(-Vector2d.Right * (Fixed64)spacing);
            uint initial = source.Collider.RuntimeShapeVersion;

            context.Simulate();
            context.LateSimulate();

            Assert.Equal(0, source.LastContinuousCollisionToiIterationCount);
            Assert.NotEqual(Fixed64.Zero, source.Rotation);
            return (source.Collider.Center, source.Rotation, source.Collider.RuntimeShapeVersion - initial);

            SolidBody2D CreateParticipant(Vector2d origin)
            {
                var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half) { LocalOffset = localOffset },
                    origin, immovable: false);
                if (origin == Vector2d.Zero)
                {
                    body.LocalCenterOfMassOffset = Vector2d.Right;
                    body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
                    body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
                }
                return body;
            }
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SeparatedMidpoints_RequireCurrentShapesAndStrictClearance(bool changeTarget)
    {
        using var context = CreateSpinContext(32);
        var first = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = Vector2d.Right * Fixed64.Quarter };
        var second = new LSCircleCollider2D(Fixed64.Half) { LocalOffset = -Vector2d.Right * Fixed64.Half };
        var source = CreateBody(context, first, Vector2d.Zero, immovable: false);
        var target = CreateBody(context, second, Vector2d.Right * (Fixed64)5, immovable: false);
        context.AdvanceLateSimulateToken();
        source.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        target.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var changed = changeTarget ? target : source;
        uint version = changed.Collider.RuntimeShapeVersion;

        // At rest the published shapes give an independent midpoint reference.
        Assert.True(SolidBody2D.TryGetCircleSeparationGap(first, second, out Fixed64 gap));
        Assert.False(CanSkip(gap));
        Assert.True(CanSkip(gap - Fixed64.MinIncrement));

        changed.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        // Even with ample clearance, a pending scale requires a rebuild.
        Assert.False(CanSkip(Fixed64.One));
        Assert.Equal(version, changed.Collider.RuntimeShapeVersion);

        bool CanSkip(Fixed64 bound)
        {
            Vector2d? midpoint = null;
            return source.CanSkipCircleSample(ref midpoint, target, Vector2d.Zero, Vector2d.Zero,
                Fixed64.Zero, Fixed64.Zero, Fixed64.Half, bound);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CenterOfMassMotion_FreeSpinAdvancesOnlyByLinearVelocity(bool translating)
    {
        using var context = CreateSpinContext(4);
        var collider = new LSCircleCollider2D(Fixed64.One) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        var velocity = translating ? Vector2d.Forward : Vector2d.Zero;
        body.AddLinearImpulse(velocity);
        body.AddAngularImpulse(body.MomentOfInertia);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(Fixed64.Quarter, body.Rotation);
        Assert.Equal(velocity, body.LinearVelocity);
        Assert.Equal(Vector2d.Right + velocity * context.DeltaTime, body.WorldCenterOfMass);
        Assert.Equal(body.WorldCenterOfMass, collider.Center);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    public void CenterOfMassMotion_OverriddenPivotSweepsIntermediateArc(bool spinnerIsTarget, bool fullTurn)
    {
        using var context = CreateSpinContext(1);
        // Stop at the first impact so the post-hit angular velocity
        // cannot carry the body beyond the tested arc in this step.
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        // A quarter turn about (2,0) takes the center from (0,0) to
        // (2,-2). The midpoint is over half a unit clear of their chord.
        var pivot = Vector2d.Right * (Fixed64)2;
        var turn = Fixed64.Pi * Fixed64.Half;
        var midpoint = pivot - Vector2d.Rotate(pivot, turn * Fixed64.Half);
        var radius = Fixed64.FromFraction(1, 8);
        var obstacle = CreateBody(context, new LSCircleCollider2D(radius),
            midpoint, immovable: !spinnerIsTarget);
        var spinner = CreateBody(context, new LSCircleCollider2D(radius),
            Vector2d.Zero, immovable: false);
        spinner.LocalCenterOfMassOffset = pivot;
        spinner.ContinuousCollisionMode = spinnerIsTarget
            ? ContinuousCollisionMode.Discrete : ContinuousCollisionMode.Continuous;
        obstacle.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        spinner.ApplyCollisionAngularVelocityDelta(fullTurn ? Fixed64.Pi * Fixed64.Two : turn);

        context.Simulate();
        context.LateSimulate();

        var mover = spinnerIsTarget ? obstacle : spinner;
        Assert.True(mover.LastContinuousCollisionToiIterationCount > 0);
        if (spinnerIsTarget)
        {
            Assert.NotEqual(Vector2d.Zero, spinner.LinearVelocity);
            Assert.NotEqual(Vector2d.Zero, obstacle.LinearVelocity);
        }
        else
        {
            Assert.InRange(spinner.Rotation.m_rawValue, 1L, turn.m_rawValue - 1);
            Assert.Equal(spinner.Rotation, spinner.SampleContinuousCollisionRotation(Fixed64.One));
            Assert.Equal(spinner.Position, spinner.SampleContinuousCollisionPosition(Fixed64.One));
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CenterOfMassMotion_KinematicArcUsesHostPivotForPointVelocity(bool asTarget)
    {
        using var context = CreateSpinContext(1);
        var offset = Vector2d.Right * Fixed64.Two;
        var turn = Fixed64.HalfPi;
        var midpoint = Vector2d.Rotate(offset, turn * Fixed64.Half);
        var radius = Fixed64.FromFraction(1, 8);
        var obstacle = CreateBody(context, new LSCircleCollider2D(radius), midpoint, immovable: false);
        var spinner = CreateBody(context, new LSCircleCollider2D(radius) { LocalOffset = offset },
            Vector2d.Zero, immovable: false, isKinematic: true);
        spinner.ContinuousCollisionMode = asTarget
            ? ContinuousCollisionMode.Discrete : ContinuousCollisionMode.Continuous;
        obstacle.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        spinner.Agent.Transform.LocalRotationXZRadians = turn;
        Fixed64 request = spinner.Agent.Transform.WorldRotationXZRadians;

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(Vector2d.Zero, spinner.Position);
        Assert.Equal(request, spinner.Rotation);
        // The point velocity at the circle's center has a positive tangent
        // component even though both origin and local COM are stationary.
        Assert.True(obstacle.LinearVelocity.Y > obstacle.LinearVelocity.X);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CenterOfMassMotion_OffsetCircleOnPivotHasNoOrbitalSweep(bool translates)
    {
        using var context = CreateSpinContext(1);
        var offset = Vector2d.Right * Fixed64.Two;
        var collider = new LSCircleCollider2D(Fixed64.FromFraction(1, 8)) { LocalOffset = offset };
        var body = CreateBody(context, collider, Vector2d.Zero, immovable: false);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        var velocity = translates ? Vector2d.Right : Vector2d.Zero;
        body.AddLinearImpulse(velocity);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.HalfPi);
        var wrongArc = Vector2d.Rotate(offset, Fixed64.HalfPi * Fixed64.Half);
        CreateBody(context, new LSCircleCollider2D(Fixed64.FromFraction(1, 8)), wrongArc, immovable: true);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(0, body.LastContinuousCollisionToiIterationCount);
        Assert.Equal(Fixed64.HalfPi, body.Rotation);
        Assert.Equal(offset + velocity, collider.Center);
        Assert.Equal(collider.Center, body.WorldCenterOfMass);
    }

    public static TheoryData<GravitasSerializationTransport> SpinTransports => GravitasSerializationTransportCases.All();

    [Theory]
    [MemberData(nameof(SpinTransports))]
    public void CenterOfMassMotion_PartialLockOnCompoundSurvivesMidSpinRestore(GravitasSerializationTransport transport)
    {
        using var live = CreateSpinContext(4);
        using var restored = CreateSpinContext(4);
        var source = Create(live);
        var target = Create(restored);
        var initial = source.WorldCenterOfMass;
        Assert.NotEqual(Vector2d.Zero, initial);

        for (int i = 1; i <= 48; i++)
        {
            live.Simulate();
            live.LateSimulate();
            restored.Simulate();
            restored.LateSimulate();
            if (i == 9)
            {
                var record = GravitasSerializationHarness.Serialize(source, transport);
                target.ResetPosition();
                GravitasSerializationHarness.Populate(target, record, transport);
            }

            Assert.Equal(live.ComputeReplayHash(), restored.ComputeReplayHash());
            Assert.Equal(source.Position, target.Position);
            Assert.Equal(source.Rotation, target.Rotation);
            Assert.Equal(Vector2d.Forward, source.LinearVelocity);
            // One rounding per accepted origin and a final COM read. The
            // telescoping rotation terms cancel across consecutive steps.
            long rawLimit = (i + 2L) / 2L;
            var expected = initial + Vector2d.Forward * Fixed64.FromFraction(i, 4);
            Assert.InRange((source.WorldCenterOfMass.X - expected.X).Abs().m_rawValue, 0L, rawLimit);
            Assert.InRange((source.WorldCenterOfMass.Y - expected.Y).Abs().m_rawValue, 0L, rawLimit);
        }

        static SolidBody2D Create(GravitasWorldContext context)
        {
            var compound = new LSCompoundCollider2D(
                CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right),
                CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right * Fixed64.Two));
            var body = CreateBody(context, compound, Vector2d.Zero, immovable: false);
            body.FreezeAxes = BodyFreezeAxes2D.PositionX;
            body.AddLinearImpulse(Vector2d.One);
            body.ApplyCollisionAngularVelocityDelta(Fixed64.Two);
            return body;
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CenterOfMassMotion_MovingRoundTargetRetainsSpinAfterImpact(bool targetFirst)
    {
        using var context = CreateSpinContext(1);
        SolidBody2D Create(bool movingTarget) => movingTarget
            ? CreateBody(context, new LSCircleCollider2D(Fixed64.Quarter) { LocalOffset = Vector2d.Right },
                Vector2d.Right * Fixed64.FromFraction(5, 2), immovable: false)
            : CreateBody(context, new LSCircleCollider2D(Fixed64.Quarter) { LocalOffset = Vector2d.Left },
                Vector2d.Right, immovable: false);
        var first = Create(targetFirst);
        var second = Create(!targetFirst);
        var target = targetFirst ? first : second;
        var source = targetFirst ? second : first;
        target.Collider.Material = source.Collider.Material = PhysicsMaterial.Frictionless;
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.AddLinearImpulse(Vector2d.Right * (Fixed64)8);
        source.ApplyCollisionAngularVelocityDelta(-Fixed64.One);
        target.AddLinearImpulse(Vector2d.Right * Fixed64.Two);
        target.ApplyCollisionAngularVelocityDelta(Fixed64.One);

        context.Simulate();
        context.LateSimulate();

        // The centers reach X=4 and 4.5 at t=1/2. Equal masses with no
        // restitution then move together at 5 units/s for the second half.
        Assert.Equal(-Fixed64.One, source.Rotation);
        Assert.Equal(Vector2d.Right * Fixed64.FromFraction(13, 2), source.WorldCenterOfMass);
        Assert.Equal(Vector2d.Right * (Fixed64)5, target.LinearVelocity);
        Assert.Equal(Fixed64.One, target.Rotation);
        Assert.Equal(Vector2d.Right * (Fixed64)7, target.WorldCenterOfMass);
        Assert.Equal(target.WorldCenterOfMass, target.Collider.Center);
    }

    [Fact]
    public void CenterOfMassMotion_ClippedHandoffPreservesPivotAndAngularTail()
    {
        using var context = CreateSpinContext(1);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Quarter),
            Vector2d.Zero, immovable: false);
        body.LocalCenterOfMassOffset = Vector2d.Right;
        body.FreezeAxes = BodyFreezeAxes2D.PositionX;
        body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var impact = body.SampleContinuousCollisionPosition(Fixed64.Half);

        Assert.True(body.ApplyContinuousCollisionHandoffState(impact, Fixed64.Half,
            Vector2d.One, Fixed64.Two, Fixed64.Half));

        Check(Fixed64.Quarter, Fixed64.Quarter, Vector2d.Right);
        Check(Fixed64.Half, Fixed64.Half, Vector2d.Right);
        Check(Fixed64.Half + Fixed64.Quarter, Fixed64.One, Vector2d.Right + Vector2d.Forward * Fixed64.Quarter);
        Assert.True(body.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: true));
        Assert.Equal(Vector2d.Right + Vector2d.Forward * Fixed64.Half, body.WorldCenterOfMass);
        Assert.Equal(Fixed64.One + Fixed64.Half, body.Rotation);

        void Check(Fixed64 time, Fixed64 angle, Vector2d expected)
        {
            Assert.Equal(angle, body.SampleContinuousCollisionRotation(time));
            Assert.True(Vector2d.TryTransformPoint(body.SampleContinuousCollisionPosition(time),
                body.LocalCenterOfMassOffset, angle, out var center));
            Assert.Equal(expected, center);
        }
    }

    [Fact]
    public void CenterOfMassMotion_FullTrajectoryRewindsTurnToLastStoredImpact()
    {
        using var context = CreateSpinContext(1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var driver = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Left * (Fixed64)3, immovable: false);
        var spinner = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero, immovable: false);
        CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.Quarter, (Fixed64)6)),
            Vector2d.Right * Fixed64.FromFraction(11, 5), immovable: true);
        driver.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        spinner.ContinuousCollisionMode = ContinuousCollisionMode.Discrete;
        spinner.LocalCenterOfMassOffset = Vector2d.Forward;
        driver.AddLinearImpulse(Vector2d.Right * (Fixed64)8);
        spinner.ApplyCollisionAngularVelocityDelta(Fixed64.One);

        context.Simulate();
        context.LateSimulate();

        // The driver's impact fills the trajectory. The rotating receiver
        // cannot append its subsequent wall hit, even after refinement.
        Assert.True(spinner.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(2, spinner.ContinuousCollisionTrajectoryCount);
        var tail = spinner.GetContinuousCollisionTrajectorySegment(1);
        Assert.Equal(tail.StartPosition, spinner.Position);
        Assert.Equal(tail.StartRotation, spinner.Rotation);
        Assert.Equal(spinner.Position, spinner.SampleContinuousCollisionPosition(Fixed64.One));
        Assert.Equal(spinner.Rotation, spinner.SampleContinuousCollisionRotation(Fixed64.One));
        Assert.NotEqual(Fixed64.Zero, spinner.AngularVelocity);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(8)]
    public void CenterOfMassMotion_EpsilonAngleCanSweepOffsetArc(int arm)
    {
        using var context = CreateSpinContext(2);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            Vector2d.Zero, immovable: false);
        body.LocalCenterOfMassOffset = Vector2d.Right * (Fixed64)arm;
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // At 2 Hz, the nonzero angular speed produces exactly epsilon
        // radians. The long arm sweeps across a gap of two epsilons.
        var speed = Fixed64.Epsilon * Fixed64.Two;
        CreateBody(context, new LSCircleCollider2D(Fixed64.Half),
            -Vector2d.Forward * (Fixed64.One + speed), immovable: true);
        body.ApplyCollisionAngularVelocityDelta(speed);
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();

        Assert.Equal(arm != 0, body.HasContinuousCollisionMotion);
        Assert.Equal(arm != 0, body.HasContinuousCollisionRotationalMotion);
        body.LateSimulate(updateSleepState: false, updateColliderState: false);

        Assert.Equal(arm != 0, body.LastContinuousCollisionToiIterationCount > 0);
    }

    [Fact]
    public void CenterOfMassMotion_FullTrajectoryRewindsGlancingHitAndRetainsLiveVelocity()
    {
        using var context = CreateSpinContext(1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var start = Vector2d.Left * Fixed64.Two;
        var mover = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), start, immovable: false);
        CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.Quarter, (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        Assert.True(mover.ApplyContinuousCollisionHandoffState(start, Fixed64.Zero,
            new Vector2d((Fixed64)4, Fixed64.One), Fixed64.Zero, Fixed64.FromFraction(3, 4)));

        Assert.True(mover.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: false));

        Assert.True(mover.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(Vector2d.Forward, mover.LinearVelocity);
        Assert.Equal(start, mover.Position);
        Assert.Equal(start, mover.SampleContinuousCollisionPosition(Fixed64.One));
    }

    [Fact]
    public void CenterOfMassMotion_AutoAdmissionUsesGeometryForInvariantCircle()
    {
        using var context = CreateSpinContext(1);
        var shape = new LSCircleCollider2D(Fixed64.FromFraction(1, 8)) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, shape, Vector2d.Zero, immovable: false);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Auto;
        body.AddLinearImpulse(Vector2d.Right * Fixed64.Two);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.HalfPi);
        CreateBody(context, new LSCircleCollider2D(Fixed64.FromFraction(1, 8)),
            Vector2d.Right * Fixed64.Two, immovable: true);

        context.Simulate();
        context.LateSimulate();

        Assert.True(body.LastContinuousCollisionToiIterationCount > 0);
        Assert.Equal(Fixed64.HalfPi, body.Rotation);
        Assert.Equal(Vector2d.Right * (Fixed64.Two - Fixed64.Quarter), shape.Center);
        Assert.Equal(shape.Center, body.WorldCenterOfMass);
    }

    [Fact]
    public void CenterOfMassMotion_InvariantOffsetIgnoresTangencyOfOriginProxy()
    {
        using var context = CreateSpinContext(1);
        var radius = Fixed64.FromFraction(1, 8);
        var shape = new LSCircleCollider2D(radius) { LocalOffset = Vector2d.Right * Fixed64.Two };
        var body = CreateBody(context, shape, Vector2d.Zero, immovable: false);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddLinearImpulse(Vector2d.Left * Fixed64.Two);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.HalfPi);
        CreateBody(context, new LSCircleCollider2D(radius), Vector2d.Right, immovable: true);
        // A turning neighbor selects the rotational arbiter. The broad-phase
        // origin moves away from the obstacle while the circle moves into it.
        var neighbor = CreateBody(context, new LSCircleCollider2D(radius),
            Vector2d.Forward * Fixed64.Two, immovable: false);
        neighbor.LocalCenterOfMassOffset = Vector2d.Right * Fixed64.Quarter;
        neighbor.ApplyCollisionAngularVelocityDelta(Fixed64.One);

        context.Simulate();
        context.LateSimulate();

        Assert.True(body.LastContinuousCollisionToiIterationCount > 0);
        Assert.True(shape.Center.X >= Fixed64.One + Fixed64.Quarter);
    }

    [Fact]
    public void CenterOfMassMotion_MinimumTravelCancelsAgainstArmBeforeMaterialization()
    {
        using var context = CreateSpinContext(1);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Quarter),
            -Vector2d.Right, immovable: false);
        body.LocalCenterOfMassOffset = Vector2d.Right * Fixed64.Two;
        body.ApplyCollisionLinearVelocityDelta(new Vector2d(Fixed64.MinValue, Fixed64.Zero));
        body.ApplyCollisionAngularVelocityDelta(Fixed64.HalfPi);
        context.AdvanceLateSimulateToken();

        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);

        // Origin + travel alone underflows. Recovering the arm after
        // a quarter turn brings the final X back into the supported range.
        Assert.Equal(new Vector2d(Fixed64.MinValue + Fixed64.One, -Fixed64.Two),
            body.ContinuousCollisionFrameEnd);
    }

    [Fact]
    public void CenterOfMassMotion_UnrepresentableCircleArmRetainsConservativeBound()
    {
        using var context = CreateSpinContext(1);
        var shape = new LSCircleCollider2D(Fixed64.One) { LocalOffset = -Vector2d.Right };
        var body = CreateBody(context, shape, Vector2d.Zero, immovable: false);
        body.LocalCenterOfMassOffset = Vector2d.Right * Fixed64.MaxValue;
        body.ApplyCollisionAngularVelocityDelta(Fixed64.Quarter);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        Assert.True(body.HasContinuousCollisionRotationalMotion);

        Assert.Equal(Fixed64.MaxValue, body.ResolveAngularMotionRadius(Fixed64.MaxValue));
    }

    [Fact]
    public void CenterOfMassMotion_LinearSweepPreflightsSpinningOrigin()
    {
        using var context = CreateSpinContext(1);
        var shape = new LSCircleCollider2D(Fixed64.Quarter) { LocalOffset = Vector2d.Right };
        var body = CreateBody(context, shape, Vector2d.Zero, immovable: false);
        var edge = new Vector2d(Fixed64.MaxValue, Fixed64.Zero);
        body.ValidateContinuousCollisionPosition(edge, Vector2d.Zero, Fixed64.One);
        body.ApplyCollisionAngularVelocityDelta(Fixed64.HalfPi);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);

        Assert.Throws<OverflowException>(() =>
            body.ValidateContinuousCollisionPosition(edge, Vector2d.Zero, Fixed64.One));
    }

    [Fact]
    public void CenterOfMassMotion_OverflowRejectsBeforeHandoffPublication()
    {
        using var context = CreateSpinContext(1);
        var body = CreateBody(context, new LSCircleCollider2D(Fixed64.Quarter),
            Vector2d.Zero, immovable: false);
        body.LocalCenterOfMassOffset = Vector2d.Right * Fixed64.Two;
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<OverflowException>(() => body.ApplyContinuousCollisionHandoffState(
            Vector2d.Zero, Fixed64.Zero, new Vector2d(Fixed64.MaxValue, Fixed64.Zero),
            Fixed64.HalfPi, Fixed64.One));

        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    private static GravitasWorldContext CreateSpinContext(int frameRate)
    {
        var context = CreateContext(frameRate);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        return context;
    }
}
