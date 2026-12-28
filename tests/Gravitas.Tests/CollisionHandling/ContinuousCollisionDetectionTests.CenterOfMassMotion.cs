using System;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed partial class ContinuousCollisionDetectionTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SeparatedOrbits_KeepUnresolvedTargetMotionInTheSearch(bool extremeSpin)
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(32);
        context.Environment.MaxSpeed = (Fixed64)(1 << 23);
        var source = CreateOrbit(Vector3d.Zero, Fixed64.One);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // The shapes cannot touch, but the target's arc bound can still exceed
        // the available clearance even at the search depth limit.
        CreateOrbit(Vector3d.Right * Fixed64.FromFraction(9, 2),
            extremeSpin ? (Fixed64)(1 << 21) : Fixed64.One);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(extremeSpin, source.LastContinuousCollisionToiIterationLimitReached);
        Assert.Equal(extremeSpin ? 1 : 0, source.LastContinuousCollisionToiIterationCount);
        Assert.Equal(extremeSpin, source.Position3d == Vector3d.Zero);

        SolidBody CreateOrbit(Vector3d origin, Fixed64 speed)
        {
            var body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
                origin, FixedQuaternion.Identity).Body;
            body.UseManualGrounding();
            body.SleepEnabled = false;
            body.LocalCenterOfMassOffset = Vector3d.Right;
            body.ApplyCollisionAngularVelocityDelta(Vector3d.Up * speed);
            return body;
        }
    }

    [Fact]
    public void TurningOffsetSphere_RefreshesMassAfterTemporaryScalePublication()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(1);
        var collider = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right };
        var body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);

        // A CCD query can publish geometry before the body consumes the new scale.
        var initial = body.InverseInertiaTensor;
        var scale = Vector3d.One * Fixed64.Two;
        body.Agent.Transform.LocalScale = scale;
        Assert.True(collider.RebuildRuntimeShapeOnly(refreshMassProperties: false));
        Assert.Equal(initial, body.InverseInertiaTensor);
        uint version = collider.RuntimeShapeVersion;

        body.LateSimulate();

        Assert.Equal(Vector3d.Right * Fixed64.Two, body.LocalCenterOfMassOffset);
        Assert.NotEqual(initial, body.InverseInertiaTensor);
        Assert.True(body.Rotation.TryTransformScaledPoint(body.Position3d, Vector3d.Right, scale, out var center));
        Assert.Equal(center, collider.Center);
        Assert.Equal(version + 1, collider.RuntimeShapeVersion);
    }

    [Fact]
    public void PreparedOrbit_SameFrameHandoffReplacesTheSampledPath()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(1);
        var collider = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right };
        var body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var before = body.SampleContinuousCollisionPosition(Fixed64.Half);
        Assert.NotEqual(Vector3d.Zero, before);
        Assert.Equal(before, body.SampleContinuousCollisionPosition(Fixed64.Half));

        // Replace the entire segment without changing its token or angular motion.
        Assert.True(body.ApplyContinuousCollisionHandoff(Vector3d.Zero, FixedQuaternion.Identity,
            Vector3d.Right, Vector3d.Up, context.DeltaTime));
        Assert.Equal(before + Vector3d.Right * Fixed64.Half,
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
    [InlineData("resampled duration")]
    public void PreparedOrbit_UsesLiveMotionAfterAnEdit(string edit)
    {
        Assert.Equal(Move(false), Move(true));

        (Vector3d Position, FixedQuaternion Rotation) Move(bool prepareBeforeEdit)
        {
            using var scene = CreateCcdScenario();
            var context = scene.Context;
            context.SetFrameRate(1);
            var collider = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right };
            var body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
            body.UseManualGrounding();
            body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
            context.AdvanceLateSimulateToken();
            if (prepareBeforeEdit)
                body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);

            switch (edit)
            {
                case "position":
                    body.SetPosition(Vector3d.Right);
                    break;
                case "rotation":
                    body.SetRotation(PhysicsScenarioBuilder.Yaw(90));
                    break;
                case "travel":
                    body.ApplyCollisionLinearVelocityDelta(Vector3d.Right);
                    break;
                case "spin":
                    body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
                    break;
                case "pivot":
                case "resampled pivot":
                    body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
                    Assert.True(collider.RebuildRuntimeShapeOnly());
                    break;
                case "duration":
                case "resampled duration":
                    context.SetFrameRate(2);
                    break;
                default:
                    throw new ArgumentOutOfRangeException(nameof(edit));
            }

            if (prepareBeforeEdit && edit is "resampled pivot" or "resampled duration")
            {
                // The second sample shares the edited orbit. It cannot restore the old endpoint.
                body.SampleContinuousCollisionPosition(Fixed64.Half);
                body.SampleContinuousCollisionPosition(Fixed64.One);
            }

            body.LateSimulate();
            return (body.Position3d, body.Rotation);
        }
    }

    [Fact]
    public void PreparedOrbit_TracksSampleInputsAndRefreshedMassCenter()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(1);
        var collider = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right };
        var body = scene.CreateBody(collider, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var quarter = body.SampleContinuousCollisionPosition(Fixed64.Quarter);
        var midpoint = body.SampleContinuousCollisionPosition(Fixed64.Half);
        Assert.NotEqual(quarter, midpoint);

        context.SetFrameRate(2);
        Assert.Equal(quarter, body.SampleContinuousCollisionPosition(Fixed64.Half));
        context.SetFrameRate(1);
        Assert.Equal(midpoint, body.SampleContinuousCollisionPosition(Fixed64.Half));

        body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        Assert.True(collider.RebuildRuntimeShapeOnly());
        Assert.Equal(Vector3d.Right * Fixed64.Two, body.LocalCenterOfMassOffset);
        var scaled = body.SampleContinuousCollisionPosition(Fixed64.Half);
        // Doubling the orbit arm can move the final rounding by one raw unit.
        for (int axis = 0; axis < 3; axis++)
            Assert.InRange(scaled[axis].m_rawValue - 2 * midpoint[axis].m_rawValue, -1L, 1L);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SeparatedMidpoints_KeepTheIsolatedOrbitAndShapePublications(bool offset)
    {
        Assert.Equal(Run(32), Run(2));

        (Vector3d Center, FixedQuaternion Rotation, uint Publications) Run(int spacing)
        {
            using var scene = CreateCcdScenario();
            var context = scene.Context;
            context.SetFrameRate(32);
            var localOffset = offset ? Vector3d.Right * Fixed64.Quarter : Vector3d.Zero;
            var source = CreateParticipant(Vector3d.Zero);
            CreateParticipant(Vector3d.Right * (Fixed64)spacing);
            CreateParticipant(-Vector3d.Right * (Fixed64)spacing);
            uint initial = source.Collider.RuntimeShapeVersion;

            context.Simulate();
            context.LateSimulate();

            Assert.Equal(0, source.LastContinuousCollisionToiIterationCount);
            Assert.NotEqual(FixedQuaternion.Identity, source.Rotation);
            return (source.Collider.Center, source.Rotation, source.Collider.RuntimeShapeVersion - initial);

            SolidBody CreateParticipant(Vector3d origin)
            {
                var body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = localOffset },
                    origin, FixedQuaternion.Identity).Body;
                body.UseManualGrounding();
                if (origin == Vector3d.Zero)
                {
                    body.LocalCenterOfMassOffset = Vector3d.Right;
                    body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
                    body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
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
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(32);
        var first = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = Vector3d.Right * Fixed64.Quarter };
        var second = new LSSphereCollider { Radius = Fixed64.Half, LocalOffset = -Vector3d.Right * Fixed64.Half };
        var source = scene.CreateBody(first, Vector3d.Zero, FixedQuaternion.Identity).Body;
        var target = scene.CreateBody(second, Vector3d.Right * (Fixed64)5, FixedQuaternion.Identity).Body;
        context.AdvanceLateSimulateToken();
        source.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        target.EnsureContinuousCollisionFramePrepared(context.LateSimulateToken);
        var changed = changeTarget ? target : source;
        uint version = changed.Collider.RuntimeShapeVersion;

        // At rest the published shapes give an independent midpoint reference.
        Assert.True(SolidBody.TryGetSphereSeparationGap(first, second, out Fixed64 gap));
        Assert.False(CanSkip(gap));
        Assert.True(CanSkip(gap - Fixed64.MinIncrement));

        changed.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;
        // Even with ample clearance, a pending scale requires a rebuild.
        Assert.False(CanSkip(Fixed64.One));
        Assert.Equal(version, changed.Collider.RuntimeShapeVersion);

        bool CanSkip(Fixed64 bound)
        {
            Vector3d? midpoint = null;
            return source.CanSkipSphereSample(ref midpoint, target, Vector3d.Zero, Vector3d.Zero,
                FixedQuaternion.Identity, Fixed64.Zero, context.DeltaTime, bound);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialCenterOfMass_EnclosingSolidBlocksTheSameOrbitAcrossOrigins(bool kinematic)
    {
        var centered = Run(false);
        var offset = Run(true);
        Assert.Equal(centered.Center, offset.Center);
        Assert.Equal(centered.Rotation, offset.Rotation);
        Assert.Equal(centered.Hash, Run(false).Hash);
        Assert.Equal(offset.Hash, Run(true).Hash);

        (Vector3d Center, FixedQuaternion Rotation, ChronicleHash Hash) Run(bool shiftOrigin)
        {
            using var scene = CreateCcdScenario();
            scene.Context.SetFrameRate(32);
            var source = scene.CreateBody(new LSSphereCollider
            {
                Radius = Fixed64.Half,
                LocalOffset = shiftOrigin ? -Vector3d.Right : Vector3d.Zero
            }, shiftOrigin ? Vector3d.Right : Vector3d.Zero, FixedQuaternion.Identity).Body;
            source.SleepEnabled = false;
            source.UseManualGrounding();
            source.LocalCenterOfMassOffset = shiftOrigin ? Vector3d.Zero : Vector3d.Right;
            source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            source.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
            var solid = new LSSphereCollider { Radius = Fixed64.Two };
            if (kinematic)
                scene.CreateBody(solid, Vector3d.Right, FixedQuaternion.Identity, isKinematic: true);
            else
                scene.InitializeStaticCollider(solid, Vector3d.Right);

            Assert.Equal(Vector3d.Zero, source.Collider.Center);
            Assert.Equal(Vector3d.Right, source.WorldCenterOfMass);
            scene.Context.Simulate();
            scene.Context.LateSimulate();

            Assert.Equal(1, source.LastContinuousCollisionToiIterationCount);
            Assert.True(source.LastContinuousCollisionToiIterationLimitReached);
            Assert.Equal(Vector3d.Up, source.AngularVelocity);
            return (source.Collider.Center, source.Rotation, scene.Context.ComputeReplayHash());
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialCenterOfMass_FreeSpinPreservesCenterTrajectory(bool translate)
    {
        using var scene = CreateCcdScenario();
        scene.Context.SetFrameRate(4);
        var body = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.One,
            LocalOffset = Vector3d.Right
        }, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.ContinuousCollisionMode = ContinuousCollisionMode.Discrete;
        body.AddAngularImpulse(Vector3d.Up);
        if (translate)
            body.AddLinearImpulse(Vector3d.Forward);
        Vector3d start = body.WorldCenterOfMass;
        Vector3d travel = body.LinearVelocity * scene.Context.DeltaTime;

        for (int i = 1; i <= 24; i++)
        {
            scene.Context.Simulate();
            scene.Context.LateSimulate();
            Assert.NotEqual(FixedQuaternion.Identity, body.Rotation);
            // One rounding of the origin per turn, then one to expose world COM.
            Vector3d drift = body.WorldCenterOfMass - (start + travel * (Fixed64)i);
            for (int axis = 0; axis < 3; axis++)
                Assert.InRange(Math.Abs(drift[axis].m_rawValue) * 2, 0, i + 1);
            Assert.Equal(body.WorldCenterOfMass, body.Collider.Center);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialCenterOfMass_ArcHitsObstacleOutsideEndpointChord(bool asMovingTarget)
    {
        using var scene = CreateCcdScenario();
        scene.Context.SetFrameRate(4);
        var radius = Fixed64.FromFraction(1, 8);
        // At 8 rad/s, normalized Euler turns 90 degrees. At half time,
        // q = normalize(0, 1/2, 0, 1) gives cos = 3/5 and sin = 4/5.
        // Distance to the chord is 1.2 / sqrt(2), greater than both radii combined.
        var middle = new Vector3d(-Fixed64.FromFraction(9, 5), Fixed64.Zero, Fixed64.FromFraction(12, 5));
        var obstacle = scene.CreateBody(new LSSphereCollider { Radius = radius },
            middle, FixedQuaternion.Identity, immovable: !asMovingTarget).Body;
        var arm = Vector3d.Right * (Fixed64)3;
        var spinner = scene.CreateBody(new LSSphereCollider { Radius = radius },
            -arm, FixedQuaternion.Identity).Body;
        spinner.UseManualGrounding();
        spinner.LocalCenterOfMassOffset = arm;
        spinner.ApplyCollisionAngularVelocityDelta(Vector3d.Up * (Fixed64)8);
        spinner.ContinuousCollisionMode = asMovingTarget
            ? ContinuousCollisionMode.Discrete
            : ContinuousCollisionMode.Continuous;
        if (asMovingTarget)
        {
            obstacle.UseManualGrounding();
            obstacle.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        }

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        var source = asMovingTarget ? obstacle : spinner;
        Assert.True(source.LastContinuousCollisionToiIterationCount > 0);
        if (asMovingTarget)
        {
            Assert.NotEqual(Vector3d.Zero, obstacle.LinearVelocity);
            Assert.NotEqual(Vector3d.Zero, spinner.LinearVelocity);
            Assert.NotEqual(Vector3d.Zero, spinner.AngularVelocity);
            // The post-hit spin must advance about the new mass trajectory.
            var tail = spinner.GetContinuousCollisionTrajectorySegment(spinner.ContinuousCollisionTrajectoryCount - 1);
            Assert.True(tail.StartFraction > Fixed64.Zero && tail.StartFraction < Fixed64.One);
            Assert.Equal(tail.EndPosition, spinner.Position3d);
            Assert.True(tail.StartRotation.TryTransformPoint(tail.StartPosition, tail.Displacement, arm, out var finalCenter));
            Assert.True((finalCenter - spinner.WorldCenterOfMass).Magnitude <= Fixed64.MinIncrement * 2);
        }
        else
        {
            // A static witness clips rotation without adding linear momentum.
            Assert.Equal(Vector3d.Zero, spinner.LinearVelocity);
            Assert.True(spinner.Position3d.Z > Fixed64.Zero && spinner.Position3d.Z < middle.Z);
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void SpatialCenterOfMass_SpinningOffsetSphereKeepsStraightCastAtImpact(bool asTarget)
    {
        using var scene = CreateCcdScenario();
        var mover = CreateRoundBody(-Vector3d.Right * (Fixed64)3, !asTarget);
        var target = CreateRoundBody(Vector3d.Zero, asTarget);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddLinearImpulse(Vector3d.Right * (Fixed64)4);
        var spinner = asTarget ? target : mover;
        spinner.ApplyCollisionAngularVelocityDelta(Vector3d.Up * (Fixed64)4);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.True(target.LinearVelocity.X > Fixed64.Zero);
        var tail = spinner.GetContinuousCollisionTrajectorySegment(spinner.ContinuousCollisionTrajectoryCount - 1);
        Assert.Equal(Fixed64.Half, tail.StartFraction);
        Assert.Equal(spinner.Rotation, tail.TargetRotation);
        Assert.Equal(spinner.Position3d, tail.EndPosition);
        Assert.Equal(spinner.WorldCenterOfMass, spinner.Collider.Center);
        Assert.Equal(Fixed64.Zero, spinner.WorldCenterOfMass.Z);

        SolidBody CreateRoundBody(Vector3d center, bool offset)
        {
            var sphere = new LSSphereCollider
            {
                Radius = Fixed64.Half,
                LocalOffset = offset ? Vector3d.Right : Vector3d.Zero
            };
            var body = scene.CreateBody(sphere, center - sphere.LocalOffset, FixedQuaternion.Identity).Body;
            body.UseManualGrounding();
            return body;
        }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void SpatialCenterOfMass_ScaledRoundShapeSpinsOnlyAboutItsActualPivot(bool kinematic)
    {
        using var scene = CreateCcdScenario();
        var agent = new TestMatterAgent(scene.Context, new FixedTransform(
            Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One * Fixed64.Two));
        var blade = new SolidBody(agent, new LSSphereCollider
        {
            Radius = Fixed64.FromFraction(1, 16),
            LocalOffset = Vector3d.Right
        });
        blade.Initialize(Vector3d.Zero, FixedQuaternion.Identity,
            kinematic ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Dynamic);
        blade.UseManualGrounding();
        blade.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        Assert.Equal(Vector3d.Right * Fixed64.Two, blade.LocalCenterOfMassOffset);
        Assert.Equal(!kinematic, blade.HasRotationInvariantCollider);

        var obstacle = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.FromFraction(1, 8) },
            PhysicsScenarioBuilder.Yaw(45) * (Vector3d.Right * Fixed64.Two), FixedQuaternion.Identity).Body;
        obstacle.UseManualGrounding();
        obstacle.Sleep();
        if (kinematic)
            blade.Agent.Transform.LocalRotation = PhysicsScenarioBuilder.Yaw(90);
        else
            blade.ApplyCollisionAngularVelocityDelta(Vector3d.Up * Fixed64.Two);
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.Equal(kinematic, obstacle.LinearVelocity != Vector3d.Zero);
        if (!kinematic)
        {
            Assert.Equal(Vector3d.Right * Fixed64.Two, blade.Collider.Center);
            Assert.Equal(0, blade.LastContinuousCollisionToiIterationCount);
            blade.LocalCenterOfMassOffset = Vector3d.Right;
            Assert.False(blade.HasRotationInvariantCollider);
        }
    }

    [Fact]
    public void SpatialCenterOfMass_TinySourcePassesClearOfRotatingNeighbor()
    {
        using var scene = CreateCcdScenario();
        var source = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.Epsilon },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        source.UseManualGrounding();
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.AddLinearImpulse(Vector3d.Right);
        var neighbor = scene.CreateBody(new LSCuboidCollider { Size = Vector3d.One },
            Vector3d.Up * Fixed64.FromFraction(3, 4), FixedQuaternion.Identity).Body;
        neighbor.UseManualGrounding();
        neighbor.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        scene.Context.AdvanceLateSimulateToken();
        scene.Context.Physics.PrepareContinuousCollisionFrame();
        Assert.True(source.HasNearbyRotationalContinuousCollisionTarget(
            Vector3d.Zero, Vector3d.Right, source.ResolveContinuousCollisionProxyRadius()));

        source.LateSimulate();

        Assert.Equal(Vector3d.Right, source.Position3d);
        Assert.Equal(0, source.LastContinuousCollisionToiIterationCount);
    }

    [Fact]
    public void SpatialCenterOfMass_SubEpsilonArcStillPublishesRotation()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateBody(new LSCuboidCollider { Size = Vector3d.One * Fixed64.Quarter },
            Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up * (Fixed64.Epsilon * 2));
        Assert.True(body.AngularVelocity.Y > Fixed64.Epsilon);
        Assert.True(body.AngularVelocity.Y * body.ResolveContinuousCollisionProxyRadius() <= Fixed64.Epsilon);

        body.LateSimulate();

        Assert.NotEqual(FixedQuaternion.Identity, body.Rotation);
        Assert.Equal(0, body.LastContinuousCollisionToiIterationCount);
    }

    [Fact]
    public void SpatialCenterOfMass_MinimumTravelCanBeOffsetByRotation()
    {
        using var scene = CreateCcdScenario();
        scene.Context.Environment.MaxSpeed = Fixed64.MaxValue;
        var body = scene.CreateSphere(-Vector3d.Right).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Right * Fixed64.Two;
        body.ContinuousCollisionMode = ContinuousCollisionMode.Discrete;
        body.ApplyCollisionLinearVelocityDelta(new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero));
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up * Fixed64.Two);
        Assert.Equal(Fixed64.MinValue, body.LinearVelocity.X);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.Equal(Fixed64.MinValue + Fixed64.One, body.WorldCenterOfMass.X);
        Assert.Equal(Fixed64.Two, body.Position3d.Z);
    }

    [Fact]
    public void SpatialCenterOfMass_SmallHandoffSpinStillSweepsALongArm()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Right * (Fixed64)1024;
        scene.Context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken);
        var spin = Vector3d.Up * Fixed64.FromFraction(1, 8192);

        Assert.True(body.ApplyContinuousCollisionHandoff(Vector3d.Zero, FixedQuaternion.Identity,
            Vector3d.Zero, spin, Fixed64.Half));
        Assert.True(body.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: true));

        Assert.True(body.Position3d.Z > Fixed64.FromFraction(1, 32));
        Assert.Equal(body.Position3d, body.SampleContinuousCollisionPosition(Fixed64.One));
    }

    [Fact]
    public void SpatialCenterOfMass_ThresholdSpinStillAdmitsLongArmHandoff()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Right * (Fixed64)1024;
        scene.Context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken);

        Assert.True(body.ApplyContinuousCollisionHandoff(Vector3d.Zero, FixedQuaternion.Identity,
            Vector3d.Zero, Vector3d.Up * Fixed64.Epsilon, Fixed64.One));
        Assert.True(body.HasContinuousCollisionRotationalMotion);
        Assert.True(body.HasContinuousCollisionMotion);
        Assert.True(body.TryConsumeContinuousCollisionHandoff(updateSleepState: false, updateColliderState: true));
        Assert.True(body.Position3d.Z > Fixed64.Epsilon);
    }

    [Fact]
    public void SpatialCenterOfMass_SeparatingProxyDoesNotHideClosingSphere()
    {
        using var scene = CreateCcdScenario();
        var obstacle = scene.CreateStaticSphere(Vector3d.Zero);
        var body = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.Quarter,
            LocalOffset = Vector3d.Left * (Fixed64)4
        }, Vector3d.Right * Fixed64.Two, FixedQuaternion.Identity).Body;
        // The proxy origin at +2 X moves away. The center at -2 X crosses the obstacle.
        var hit = new Physics3DHit(obstacle, Vector3d.Right * obstacle.ScaledRadius,
            Vector3d.Right, Fixed64.Zero, Vector3d.Right);

        Assert.False(body.CanExcludeInvariantTangentialContact(hit, body.Position3d, Vector3d.Right * (Fixed64)4,
            FixedQuaternion.Identity, FixedQuaternion.Identity, isKinematic: false));
    }

    [Fact]
    public void SpatialCenterOfMass_UnrepresentableSphereArmRetainsConservativeBound()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.One,
            LocalOffset = -Vector3d.Up
        }, Vector3d.Zero, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Up * Fixed64.MaxValue;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Up * Fixed64.Quarter);
        scene.Context.AdvanceLateSimulateToken();
        body.EnsureContinuousCollisionFramePrepared(scene.Context.LateSimulateToken);

        Assert.True(body.HasContinuousCollisionRotationalMotion);
        Assert.Equal(Fixed64.MaxValue, body.ResolveAngularMotionRadius(body.ResolveContinuousCollisionProxyRadius()));
    }

    [Fact]
    public void SpatialCenterOfMass_RejectsUnrepresentableRotatingOriginBeforeHandoff()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateSphere(Vector3d.Zero).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Right * Fixed64.Two;
        scene.Context.AdvanceLateSimulateToken();
        scene.Context.Physics.PrepareContinuousCollisionFrame();

        Assert.Throws<OverflowException>(() => body.ApplyContinuousCollisionHandoff(
            Vector3d.Right * (Fixed64.MaxValue - Fixed64.One), FixedQuaternion.Identity,
            Vector3d.Zero, Vector3d.Up * Fixed64.Two, Fixed64.One));

        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Equal(FixedQuaternion.Identity, body.Rotation);
        Assert.Equal(Vector3d.Zero, body.AngularVelocity);
    }

    [Fact]
    public void SpatialCenterOfMass_OffsetAloneDoesNotDisableAutoTranslation()
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.FromFraction(1, 8) },
            -Vector3d.Right, FixedQuaternion.Identity).Body;
        body.UseManualGrounding();
        body.LocalCenterOfMassOffset = Vector3d.Right * (Fixed64)3;
        body.ContinuousCollisionMode = ContinuousCollisionMode.Auto;
        scene.InitializeStaticCollider(new LSCuboidCollider
        {
            Size = new Vector3d(Fixed64.Quarter, Fixed64.Two, Fixed64.Two)
        }, Vector3d.Zero);
        body.AddLinearImpulse(Vector3d.Right * Fixed64.Two);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.True(body.Position3d.X < Fixed64.Zero);
        Assert.True(body.LastContinuousCollisionToiIterationCount > 0);
    }

    [Fact]
    public void SpatialCenterOfMass_LockedAxisHoldsCompoundCenterThroughRestore()
    {
        using var live = CreateCcdScenario();
        using var restored = CreateCcdScenario();
        var source = Create(live);
        var replay = Create(restored);
        source.AddLinearImpulse(new Vector3d(1, 1, 0));
        source.ApplyCollisionAngularVelocityDelta(Vector3d.Up * Fixed64.Two);
        Step(live);
        Step(restored);
        Assert.Equal(new Vector3d(1, 1, 0), source.WorldCenterOfMass);
        Assert.NotEqual(Fixed64.Zero, source.Position3d.X);
        var save = GravitasSerializationHarness.Serialize(source, GravitasSerializationTransport.Json);
        GravitasSerializationHarness.Populate(replay, save, GravitasSerializationTransport.Json);
        for (int i = 0; i < 3; i++)
        {
            Step(live);
            Step(restored);
            Assert.Equal(new Vector3d(1, i + 2, 0), source.WorldCenterOfMass);
            Assert.Equal(source.Position3d, replay.Position3d);
            Assert.Equal(source.Rotation, replay.Rotation);
            Assert.Equal(live.Context.ComputeReplayHash(), restored.Context.ComputeReplayHash());
        }

        static SolidBody Create(PhysicsScenarioBuilder scene)
        {
            var body = scene.CreateBody(new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero),
                CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right * Fixed64.Two)),
                Vector3d.Zero, FixedQuaternion.Identity).Body;
            body.UseManualGrounding();
            body.FreezeAxes = BodyFreezeAxes3D.PositionX;
            return body;
        }

        static void Step(PhysicsScenarioBuilder scene)
        {
            scene.Context.Simulate();
            scene.Context.LateSimulate();
        }
    }
}
