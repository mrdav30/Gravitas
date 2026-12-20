using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class GroundMotionTests
{
    [Theory]
    [InlineData(GroundProbeMode.Ray, true)]
    [InlineData(GroundProbeMode.SweptSphere, true)]
    [InlineData(GroundProbeMode.Ray, false)]
    [InlineData(GroundProbeMode.SweptSphere, false)]
    public void SupportIsIndependentOfPermissionToSnap(GroundProbeMode probe, bool frozen)
    {
        using var scene = CreateScene();
        var floor = Floor(scene, Vector3d.Down);
        var body = Foot(scene, Vector3d.Up * Fixed64.Quarter, probe);
        body.FreezeAxes = frozen ? BodyFreezeAxes3D.PositionY : BodyFreezeAxes3D.None;
        body.CheckGround();
        Assert.True(body.IsGrounded);
        Assert.Equal(Fixed64.Quarter, body.HeightPos);
        var center = body.WorldCenterOfMass;

        Step(scene);

        Assert.True(body.IsGrounded);
        Assert.Same(floor.Transform, body.HitPlatform);
        Assert.Equal(Vector3d.Up, body.GroundNormal);
        Assert.Equal(Fixed64.Zero, body.HitPoint.Y);
        Assert.Equal(frozen ? Fixed64.Quarter : Fixed64.Zero, body.HeightPos);
        Assert.Equal(frozen ? center : center - Vector3d.Up * Fixed64.Quarter, body.WorldCenterOfMass);
    }

    [Fact]
    public void ManualWitnessCannotTranslateLockedCenterOfMassDuringFreeRotation()
    {
        using var scene = CreateScene();
        var body = Foot(scene, Vector3d.Up * Fixed64.Quarter, GroundProbeMode.Ray);
        body.FreezeAxes = BodyFreezeAxes3D.Position;
        body.SetManualGrounding(Vector3d.Zero, Vector3d.Up);
        var center = body.WorldCenterOfMass;
        var origin = body.Position3d;
        body.ApplyCollisionAngularVelocityDelta(Vector3d.Forward);

        Step(scene);

        Assert.Equal(GroundingMode.Manual, body.GroundingMode);
        Assert.True(body.IsGrounded);
        Assert.Equal(Vector3d.Zero, body.HitPoint);
        Assert.NotEqual(origin.Y, body.HeightPos);
        Assert.Equal(center, body.WorldCenterOfMass);
    }

    [Fact]
    public void ManualAndAutomaticWitnessesRemainUsableAcrossLockChanges()
    {
        using var scene = CreateScene();
        Floor(scene, Vector3d.Down);
        var body = Foot(scene, Vector3d.Up * Fixed64.Quarter, GroundProbeMode.Ray);
        body.FreezeAxes = BodyFreezeAxes3D.PositionY;
        body.SetManualGrounding(Vector3d.Up * Fixed64.Half, Vector3d.Up);
        Step(scene);
        Assert.True(body.IsGrounded);
        Assert.Equal(Fixed64.Half, body.HitPoint.Y);
        Assert.Equal(Fixed64.Quarter, body.HeightPos);

        body.FreezeAxes = BodyFreezeAxes3D.None;
        Step(scene);
        Assert.Equal(Fixed64.Half, body.HeightPos);

        body.FreezeAxes = BodyFreezeAxes3D.PositionY;
        body.UseAutomaticGrounding();
        Step(scene);
        Assert.True(body.IsGrounded);
        Assert.Equal(Fixed64.Zero, body.HitPoint.Y);
        Assert.Equal(Fixed64.Half, body.HeightPos);

        body.FreezeAxes = BodyFreezeAxes3D.None;
        Step(scene);
        Assert.Equal(Fixed64.Zero, body.HeightPos);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(6)]
    public void DescendingAQuarterUnitLedgeDoesNotDependOnWorldOrigin(int translation)
    {
        using var scene = CreateScene();
        var origin = new Vector3d(translation, translation, 0);
        Floor(scene, origin + Vector3d.Down - Vector3d.Right * (Fixed64)6);
        var lower = Floor(scene, origin + Vector3d.Down * (Fixed64.One + Fixed64.Quarter)
            + Vector3d.Right * (Fixed64)6);
        var body = Foot(scene, origin - Vector3d.Right * Fixed64.Half, GroundProbeMode.Ray);
        body.CheckGround();
        Assert.True(body.IsGrounded);
        body.AddLinearImpulse(Vector3d.Right * (Fixed64)4);

        Step(scene);

        Assert.True(body.IsGrounded);
        Assert.Same(lower.Transform, body.HitPlatform);
        Assert.Equal(Vector3d.Right * Fixed64.Half + Vector3d.Down * Fixed64.Quarter, body.Position3d - origin);
        Assert.Equal(body.HeightPos, body.HitPoint.Y);
    }

    [Fact]
    public void ChangingGroundedReachDuringCallbackInvalidatesTheWitness()
    {
        using var scene = CreateScene();
        var body = Foot(scene, Vector3d.Up * Fixed64.Quarter, GroundProbeMode.Ray);
        Floor(scene, Vector3d.Down);
        body.OnGrounded += grounded =>
        {
            if (grounded)
                body.GroundedDistanceRay = Fixed64.Zero;
        };

        body.CheckGround();

        Assert.False(body.IsGrounded);
        Assert.Null(body.HitPlatform);
    }

    [Fact]
    public void LosingSleepingSupportLetsTheCallbackTakeManualOwnership()
    {
        using var scene = CreateScene();
        Floor(scene, Vector3d.Down);
        var body = Foot(scene, Vector3d.Up * Fixed64.Quarter, GroundProbeMode.Ray);
        body.CheckGround();
        body.Sleep();
        body.OnGrounded += grounded =>
        {
            if (!grounded)
                body.SetManualGrounding(Vector3d.Up * Fixed64.Quarter, Vector3d.Up);
        };
        scene.Context.Settings.GroundCheckLayerMask = PhysicsLayerMask.None;

        Step(scene);

        Assert.Equal(GroundingMode.Manual, body.GroundingMode);
        Assert.True(body.IsGrounded);
        Assert.Equal(Fixed64.Quarter, body.HeightPos);
    }

    private static PhysicsScenarioBuilder CreateScene()
    {
        var scene = PhysicsScenarioBuilder.Create();
        scene.Context.SetFrameRate(4);
        scene.Context.Environment.Gravity = Fixed64.Zero;
        scene.Context.Environment.DampingFactor = Fixed64.Zero;
        scene.Context.Environment.AirDensity = Fixed64.Zero;
        scene.Context.Environment.MinSpeed = Fixed64.Zero;
        return scene;
    }

    private static LSCuboidCollider Floor(PhysicsScenarioBuilder scene, Vector3d center)
    {
        var floor = new LSCuboidCollider { Size = new Vector3d(12, 2, 12) };
        floor.InitializeWithNoBody(new TestMatterAgent(scene.Context,
            new FixedTransform(center, FixedQuaternion.Identity, Vector3d.One)));
        return floor;
    }

    private static SolidBody Foot(PhysicsScenarioBuilder scene, Vector3d position, GroundProbeMode probe)
    {
        Fixed64 radius = Fixed64.FromFraction(1, 8);
        var sphere = new LSSphereCollider { Radius = radius, LocalOffset = Vector3d.Up * radius };
        var body = scene.CreateBody(sphere, position, FixedQuaternion.Identity).Body;
        body.GroundProbeMode = probe;
        body.GroundedDistanceRay = body.GroundDownDistanceOnAir = Fixed64.One;
        return body;
    }

    private static void Step(PhysicsScenarioBuilder scene)
    {
        scene.Context.Simulate();
        scene.Context.LateSimulate();
    }
}
