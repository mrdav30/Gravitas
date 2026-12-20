using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed class SpatialJointEnforcementTests
{
    [Theory]
    [InlineData(JointType3D.Fixed, 6)]
    [InlineData(JointType3D.Hinge, 5)]
    public void AlignedJointConstrainsAllLockedVelocityComponents(JointType3D type, int rows)
    {
        using var scene = CreateScene();
        Joint3D joint = AttachCube(scene, type, FixedQuaternion.Identity);
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.One);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Vector3d allowed = type == JointType3D.Hinge ? Vector3d.Right : Vector3d.Zero;
        for (int i = 0; i < 3; i++)
            Assert.True((joint.BodyB.AngularVelocity[i] - allowed[i]).Abs() <= Fixed64.Epsilon,
                $"Remaining spin {joint.BodyB.AngularVelocity}");
        Assert.Equal(rows, joint.LastSolvedRowCount);
        Assert.True(joint.LastSolveMetrics.IncrementalImpulseMagnitude > Fixed64.Zero);
    }

    [Theory]
    [InlineData(JointType3D.Fixed, 0)]
    [InlineData(JointType3D.Fixed, 1)]
    [InlineData(JointType3D.Fixed, 2)]
    [InlineData(JointType3D.Hinge, 1)]
    [InlineData(JointType3D.Hinge, 2)]
    public void OffCenterImpactCannotTurnAnAlignedJointAboutItsLockedAxis(JointType3D type, int lockedAxis)
    {
        using var scene = CreateScene();
        Joint3D joint = AttachCube(scene, type, FixedQuaternion.Identity);
        int approach = (lockedAxis + 2) % 3;
        Vector3d start = Vector3d.Zero, force = Vector3d.Zero;
        start[approach] = Fixed64.FromFraction(-5, 2);
        start[(lockedAxis + 1) % 3] = Fixed64.FromFraction(3, 4);
        force[approach] = (Fixed64)16;
        var striker = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.Half,
            Material = PhysicsMaterial.Frictionless
        }, start, FixedQuaternion.Identity).Body;
        striker.UseManualGrounding();
        striker.AddForce(force);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.True(striker.LinearVelocity[approach] < (Fixed64)4);
        Assert.True(joint.BodyB.AngularVelocity[lockedAxis].Abs() <= Fixed64.Epsilon,
            $"Forbidden spin {joint.BodyB.AngularVelocity}");
        Assert.Equal(type == JointType3D.Hinge ? 5 : 6, joint.LastSolvedRowCount);
        Assert.True(joint.AccumulatedImpulseMagnitude > Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void HingeTwistInsideLimitPreservesFreeVelocityForBothQuaternionSigns(bool negate)
    {
        using var scene = CreateScene();
        var twist = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Quarter);
        Joint3D joint = AttachCube(scene, JointType3D.Hinge, negate ? -twist : twist, JointLimit3D.Hinge(Fixed64.Half));
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.Right);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.Equal(Vector3d.Right, joint.BodyB.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.AngularLimitErrorMagnitude);
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.IncrementalImpulseMagnitude);
        Assert.Equal(5, joint.LastSolvedRowCount);
    }

    [Fact]
    public void ExactlyAntiparallelHingeAxesBeginToRealign()
    {
        using var scene = CreateScene();
        var halfTurn = new FixedQuaternion(Fixed64.Zero, Fixed64.One, Fixed64.Zero, Fixed64.Zero);
        Joint3D joint = AttachCube(scene, JointType3D.Hinge, halfTurn);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);
        Assert.True(joint.BodyB.AngularVelocity.Magnitude > Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, joint.BodyB.AngularVelocity.X);
        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.True((joint.BodyB.Rotation * Vector3d.Right).X > -Fixed64.One);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(2)]
    public void FixedHalfTurnsCorrectAboutTheSameAxisForEitherSign(int axis)
    {
        Vector3d direction = Vector3d.Zero;
        direction[axis] = Fixed64.One;
        var halfTurn = new FixedQuaternion(direction.X, direction.Y, direction.Z, Fixed64.Zero);
        using var scene = CreateScene();
        Joint3D joint = AttachCube(scene, JointType3D.Fixed, halfTurn);
        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);
        Vector3d canonical = joint.BodyB.AngularVelocity;
        Assert.True(canonical[axis] < Fixed64.Zero);
        joint.BodyB.ApplyCollisionAngularVelocityDelta(-canonical);
        joint.BodyB.SetRotation(-halfTurn);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.Equal(canonical, joint.BodyB.AngularVelocity);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(-1)]
    public void HingeMotorTakesTheShortPathAcrossTheHalfTurn(int sign)
    {
        using var scene = CreateScene();
        var current = FixedQuaternion.FromAxisAngle(Vector3d.Right, (Fixed64)(3 * sign));
        var target = FixedQuaternion.FromAxisAngle(Vector3d.Right, (Fixed64)(-3 * sign));
        Joint3D joint = AttachCube(scene, JointType3D.Hinge, current);
        joint.SetMotor(new JointMotor3D(target, Fixed64.One, Fixed64.Zero, Fixed64.One));

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Fixed64 expected = Fixed64.TwoPi - (Fixed64)6;
        Assert.True((joint.BodyB.AngularVelocity.X * sign - expected).Abs() <= Fixed64.FromFraction(1, 10000),
            $"Driven spin {joint.BodyB.AngularVelocity}");
    }

    [Fact]
    public void RotatedHingeFrameDrivesAndConstrainsTheCorrespondingWorldAxes()
    {
        using var scene = CreateScene();
        var anchor = scene.CreateSphere(Vector3d.Zero, immovable: true).Body;
        var rotor = scene.CreateSphere(Vector3d.Zero).Body;
        var frame = new FixedTransform(Vector3d.Zero,
            FixedQuaternion.FromAxisAngle(Vector3d.Forward, Fixed64.HalfPi), Vector3d.One);
        var target = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Quarter);
        var motor = new JointMotor3D(target, Fixed64.One, Fixed64.Zero, Fixed64.One);
        Joint3D joint = scene.Context.Constraints3D.RegisterJoint(new JointDefinition3D(anchor, rotor, frame, frame,
            JointType3D.Hinge, JointLimit3D.Unrestricted, motor, JointCollisionPolicy.SuppressLinked));
        rotor.ApplyCollisionAngularVelocityDelta(Vector3d.One);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.True(rotor.AngularVelocity.X.Abs() <= Fixed64.Epsilon);
        Assert.True((rotor.AngularVelocity.Y - Fixed64.Quarter).Abs() <= Fixed64.FromFraction(1, 10000));
        Assert.True(rotor.AngularVelocity.Z.Abs() <= Fixed64.Epsilon);
    }

    [Fact]
    public void DisappearingHingeLimitLeavesOnlyTheBoundedMotorInTheTwistAxis()
    {
        using var scene = CreateScene();
        var current = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.One);
        Joint3D joint = AttachCube(scene, JointType3D.Hinge, current, JointLimit3D.Hinge(Fixed64.Half));
        var target = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.HalfPi);
        joint.SetMotor(new JointMotor3D(target, Fixed64.One, Fixed64.Zero, Fixed64.Quarter));
        JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);
        Assert.True(joint.BodyB.AngularVelocity.X < Fixed64.Zero);
        Assert.True(joint.GetCachedImpulse(5) < Fixed64.Zero);
        Assert.Equal(Fixed64.Quarter, joint.GetCachedImpulse(6));
        Assert.Equal(7, joint.LastSolvedRowCount);

        joint.BodyB.SetRotation(FixedQuaternion.Identity);
        joint.BodyB.ApplyCollisionAngularVelocityDelta(-joint.BodyB.AngularVelocity);
        Assert.True(joint.GetCachedImpulse(5) < Fixed64.Zero);
        JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);

        Assert.True(joint.BodyB.AngularVelocity.X > Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(5));
        Assert.Equal(Fixed64.Quarter, joint.GetCachedImpulse(6));
        Assert.Equal(6, joint.LastSolvedRowCount);
    }

    [Theory]
    [InlineData(JointType3D.Hinge, 0, 1)]
    [InlineData(JointType3D.Hinge, 0, -1)]
    [InlineData(JointType3D.ConeTwist, 1, 1)]
    [InlineData(JointType3D.ConeTwist, 2, -1)]
    public void AngularStopsDoNotBrakeFasterInwardMotion(JointType3D type, int axis, int sign)
    {
        using var scene = CreateScene();
        var limits = type == JointType3D.Hinge
            ? JointLimit3D.Hinge(Fixed64.Half)
            : JointLimit3D.ConeTwist(Fixed64.Half, Fixed64.Half);
        Vector3d direction = Vector3d.Zero;
        direction[axis] = (Fixed64)sign;
        var rotation = FixedQuaternion.FromAxisAngle(direction, Fixed64.FromFraction(3, 5));
        Joint3D joint = AttachCube(scene, type, rotation, limits);
        joint.BodyB.ApplyCollisionAngularVelocityDelta(-direction);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.True(joint.LastSolveMetrics.AngularLimitErrorMagnitude > Fixed64.Zero);
        Assert.Equal(-direction, joint.BodyB.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.AccumulatedImpulseMagnitude);
    }

    [Theory]
    [InlineData(JointType3D.Hinge)]
    [InlineData(JointType3D.ConeTwist)]
    public void ZeroAngularLimitsLockVelocityAtAlignment(JointType3D type)
    {
        using var scene = CreateScene();
        var limits = type == JointType3D.Hinge
            ? JointLimit3D.Hinge(Fixed64.Zero)
            : JointLimit3D.ConeTwist(Fixed64.Zero, Fixed64.Zero);
        Joint3D joint = AttachCube(scene, type, FixedQuaternion.Identity, limits);
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.One);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.Equal(6, joint.LastSolvedRowCount);
        Assert.True(joint.BodyB.AngularVelocity.MagnitudeSquared <= Fixed64.Epsilon);
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.AngularLimitErrorMagnitude);
    }

    [Fact]
    public void NarrowConeStopsOutwardSwingAboutTheMeasuredAxis()
    {
        using var scene = CreateScene();
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.FromFraction(2, 10000));
        Joint3D joint = AttachCube(scene, JointType3D.ConeTwist, rotation,
            JointLimit3D.ConeTwist(Fixed64.FromFraction(1, 10000), Fixed64.Pi));
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.Up);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.True(joint.BodyB.AngularVelocity.Y < Fixed64.Zero);
        Assert.Equal(Fixed64.Zero, joint.BodyB.AngularVelocity.X);
        Assert.Equal(Fixed64.Zero, joint.BodyB.AngularVelocity.Z);
    }

    [Fact]
    public void ZeroConeSwingRepairsTiltButAllowsFreeTwist()
    {
        using var scene = CreateScene();
        var tilt = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Quarter);
        Joint3D joint = AttachCube(scene, JointType3D.ConeTwist, tilt,
            JointLimit3D.ConeTwist(Fixed64.Zero, Fixed64.Pi));
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.Forward);

        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        Assert.Equal(5, joint.LastSolvedRowCount);
        Assert.True(joint.BodyB.AngularVelocity.Y < Fixed64.Zero);
        Assert.Equal(Fixed64.One, joint.BodyB.AngularVelocity.Z);
        Assert.True((joint.LastSolveMetrics.AngularLimitErrorMagnitude - Fixed64.Quarter).Abs() <= Fixed64.FromFraction(1, 10000));
    }

    [Fact]
    public void ReversedTwistStopDiscardsThePreviousSidesWarmImpulse()
    {
        using var scene = CreateScene();
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.One);
        Joint3D joint = AttachCube(scene, JointType3D.Hinge, rotation, JointLimit3D.Hinge(Fixed64.Half));
        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);
        joint.BodyB.SetRotation(rotation.Inverse());
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.Right - joint.BodyB.AngularVelocity);
        Assert.True(joint.GetCachedImpulse(5) < Fixed64.Zero);

        JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);

        Assert.Equal(Vector3d.Right, joint.BodyB.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(5));
        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.IncrementalImpulseMagnitude);
    }

    [Fact]
    public void ReenabledFixedJointWakesAndSharesSpinAccordingToInertia()
    {
        using var scene = CreateScene();
        var heavy = scene.CreateSphere(Vector3d.Zero, mass: (Fixed64)1024).Body;
        var light = scene.CreateSphere(Vector3d.Zero).Body;
        var origin = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        Joint3D joint = scene.Context.Constraints3D.RegisterJoint(new JointDefinition3D(heavy, light, origin,
            origin, JointType3D.Fixed, JointLimit3D.Unrestricted, JointMotor3D.Disabled,
            JointCollisionPolicy.SuppressLinked));
        joint.IsEnabled = false;
        heavy.SleepEnabled = light.SleepEnabled = true;
        heavy.Sleep();
        light.Sleep();
        Assert.True(heavy.IsSleeping);
        Assert.True(light.IsSleeping);
        Assert.False(scene.Context.Constraints3D.TryGetJointForSolver(joint.Id, out _));

        joint.IsEnabled = true;
        Assert.False(heavy.IsSleeping);
        Assert.False(light.IsSleeping);
        light.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
        JointSolver3D.Solve(joint, false, scene.Context.InvDeltaTime);

        // Equal sphere radii make the inertia ratio equal to the mass ratio.
        Fixed64 shared = Fixed64.FromFraction(1, 1025);
        Assert.True((heavy.AngularVelocity.Y - shared).Abs() <= Fixed64.Epsilon);
        Assert.True((light.AngularVelocity.Y - shared).Abs() <= Fixed64.Epsilon);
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
    public void MotorAtTargetDissipatesSpin(int halfUnits, int iterations, bool fullStep)
    {
        using var scene = CreateScene();
        scene.Context.Settings.DiscreteSolverIterations = iterations;
        Joint3D joint = AttachCube(scene, JointType3D.BallSocket, FixedQuaternion.Identity);
        // From rest orientation, the integrated spin is (0, omega * dt / 2, 0, 1) before normalization.
        var target = fullStep
            ? new FixedQuaternion(Fixed64.Zero, scene.Context.DeltaTime * Fixed64.Half, Fixed64.Zero, Fixed64.One)
            : FixedQuaternion.Identity;
        joint.SetMotor(new JointMotor3D(target, Fixed64.One, Fixed64.FromFraction(halfUnits, 2), (Fixed64)2));
        joint.BodyB.ApplyCollisionAngularVelocityDelta(Vector3d.Up);

        if (fullStep)
        {
            scene.Context.Simulate();
            scene.Context.LateSimulate();
        }
        else
        {
            for (int i = 0; i < iterations; i++)
                JointSolver3D.Solve(joint, i == 0, scene.Context.InvDeltaTime);
        }

        Assert.Equal(Fixed64.Zero, joint.LastSolveMetrics.MotorErrorMagnitude);
        Assert.True(joint.BodyB.AngularVelocity.Y.Abs() <= Fixed64.Epsilon, $"Spin {joint.BodyB.AngularVelocity}");
        Assert.Equal(Fixed64.Zero, joint.BodyB.AngularVelocity.X);
        Assert.Equal(Fixed64.Zero, joint.BodyB.AngularVelocity.Z);
        Assert.True(joint.AccumulatedImpulseMagnitude > Fixed64.Zero);
        Assert.Equal(6, joint.LastSolvedRowCount);

        if (iterations == 1)
        {
            Assert.True(joint.GetCachedImpulse(7) < Fixed64.Zero);
            JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);
            Assert.True(joint.BodyB.AngularVelocity.Y.Abs() <= Fixed64.Epsilon);
            Assert.True(joint.GetCachedImpulse(7).Abs() <= Fixed64.Epsilon);
        }
    }

    [Fact]
    public void RagdollHingeProjectsTheTargetOntoTwistAndHonorsMotorChanges()
    {
        using var scene = CreateScene();
        var root = scene.CreateSphere(Vector3d.Zero);
        var child = scene.CreateSphere(Vector3d.Zero);
        var origin = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var swing = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.Half);
        var motor = new JointMotor3D(swing, Fixed64.One, Fixed64.Half, Fixed64.One);
        var ragdoll = scene.Context.Constraints3D.RegisterRagdoll(new RagdollDefinition3D(
            new[] { new RagdollLinkDefinition3D(0, root.Body), new RagdollLinkDefinition3D(1, child.Body) },
            new[] { new RagdollJointDefinition3D(0, 1, JointType3D.Hinge, origin, origin,
                JointLimit3D.Unrestricted, motor, JointCollisionPolicy.SuppressLinked) }));
        Joint3D joint = ragdoll.GetJoint(0);

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.Equal(Vector3d.Zero, child.Body.AngularVelocity);
        Assert.Equal(Vector3d.Zero, root.Body.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.AccumulatedImpulseMagnitude);
        var twist = FixedQuaternion.FromAxisAngle(Vector3d.Right, Fixed64.Quarter);
        joint.SetMotor(new JointMotor3D(swing * twist, Fixed64.One, Fixed64.Half, Fixed64.One));
        JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);
        Vector3d velocity = child.Body.AngularVelocity - root.Body.AngularVelocity;
        Assert.True((velocity.X - Fixed64.FromFraction(1, 6)).Abs() <= Fixed64.FromFraction(1, 10000),
            $"Driven twist {velocity.X}");
        Assert.Equal(Fixed64.Zero, velocity.Y);
        Assert.Equal(Fixed64.Zero, velocity.Z);
        Assert.True(joint.GetCachedImpulse(6) > Fixed64.Zero);

        joint.ClearMotor();
        JointSolver3D.Solve(joint, true, scene.Context.InvDeltaTime);
        Assert.Equal(velocity, child.Body.AngularVelocity - root.Body.AngularVelocity);
        Assert.Equal(Fixed64.Zero, joint.GetCachedImpulse(6));
        Assert.Equal(5, joint.LastSolvedRowCount);
    }

    private static PhysicsScenarioBuilder CreateScene()
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(4);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        scene.Context.Environment.MinSpeed = Fixed64.Zero;
        return scene;
    }

    private static Joint3D AttachCube(PhysicsScenarioBuilder scene, JointType3D type, FixedQuaternion rotation,
        JointLimit3D? limits = null)
    {
        var anchor = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.FromFraction(1, 8) },
            Vector3d.Zero, FixedQuaternion.Identity, immovable: true).Body;
        var cube = scene.CreateBody(new LSCuboidCollider
        {
            Size = new Vector3d(2, 2, 2),
            Material = PhysicsMaterial.Frictionless
        }, Vector3d.Zero, rotation).Body;
        cube.UseManualGrounding();
        var origin = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        return scene.Context.Constraints3D.RegisterJoint(new JointDefinition3D(anchor, cube, origin, origin,
            type, limits ?? JointLimit3D.Unrestricted, JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked));
    }
}
