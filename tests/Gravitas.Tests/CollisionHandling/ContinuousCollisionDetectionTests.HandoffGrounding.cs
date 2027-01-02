using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks support and movement reports when a later impact replaces a reported stop.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void ContinuousHandoff_WhenEndpointGroundingRetiresReceiver_ShouldSkipMovementReport()
    {
        using var scene = CreateCcdScenario();
        var striker = CreateKinematicCcdSphere(scene.Context, new Vector3d(-3, 0, 0));
        var receiver = scene.CreateSphere(Vector3d.Zero).Body;
        scene.InitializeStaticCollider(new LSCuboidCollider { Size = Vector3d.One },
            Vector3d.Right + Vector3d.Down * Fixed64.FromFraction(3, 2));
        receiver.GroundProbeMode = GroundProbeMode.Ray;
        receiver.GroundDownDistanceOnAir = (Fixed64)2;
        receiver.AddLinearImpulse(Vector3d.Right);
        striker.Agent.Transform.LocalPosition = Vector3d.Zero;
        int reports = 0;
        receiver.OnMoved += () => reports++;
        receiver.OnGrounded += _ => receiver.Deactivate();

        scene.Context.LateSimulate();

        Assert.False(receiver.Active);
        Assert.Equal(0, reports);
    }

    [Theory]
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void ContinuousHandoff_WhenRewound_ShouldReportCorrectedSupportBeforeMovement(
        bool lands, bool headOn)
    {
        using var scene = CreateCcdScenario();
        scene.Context.Settings.ContinuousCollisionMaxToiIterations = headOn ? 4 : 1;
        CreateStaticWall(scene, Fixed64.Zero);
        var floor = new LSCuboidCollider { Size = Vector3d.One };
        Fixed64 impactX = headOn ? Fixed64.FromFraction(-5, 2) : (Fixed64)(-2);
        scene.InitializeStaticCollider(floor,
            new Vector3d(lands ? impactX : -Fixed64.Half, -Fixed64.One - Fixed64.Half, Fixed64.Zero));
        var receiver = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        var source = scene.CreateSphere(new Vector3d(-5, 0, 0)).Body;
        if (!lands)
            receiver.FreezeAxes = BodyFreezeAxes3D.PositionY;
        receiver.GroundProbeMode = GroundProbeMode.Ray;
        receiver.GroundedDistanceRay = receiver.GroundDownDistanceOnAir = (Fixed64)2;
        DisableGroundQueries(source);
        receiver.ContinuousCollisionMode = source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        receiver.Collider.Material = source.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.Zero);

        int reports = 0;
        int transitions = 0;
        receiver.OnGrounded += grounded =>
        {
            Assert.Equal(reports == 0 ? !lands : lands, grounded);
            transitions++;
        };
        receiver.OnMoved += () =>
        {
            if (++reports == 1)
            {
                Assert.Equal(!lands, receiver.IsGrounded);
                // Opposing equal speeds stop both bodies even with time and budget left.
                // The overtaking hit instead stops the receiver at its impact limit.
                if (headOn)
                    source.ResetPosition(Vector3d.Left);
                source.AddLinearImpulse(new Vector3d(headOn ? -4 : 8, 0, 0));
                return;
            }

            Assert.Equal(lands ? 1 : 2, transitions);
            Assert.Equal(lands, receiver.IsGrounded);
            Assert.False(receiver.WasGrounded);
            Assert.Same(lands ? floor.Transform : null, receiver.HitPlatform);
            Assert.Equal(new Vector3d(impactX, Fixed64.Zero, Fixed64.Zero), receiver.Position3d);
        };
        receiver.AddLinearImpulse(new Vector3d(4, 0, 0));

        scene.Context.Simulate();
        scene.Context.LateSimulate();

        Assert.Equal(2, reports);
        Assert.Equal(lands, receiver.IsGrounded);
        Assert.Equal(lands, receiver.HasHitPoint);
        Assert.Equal(0, scene.Context.Physics.LastContinuousCollisionIslandIterationCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenQueuedCorrectionReplacesStop_ShouldReportOnceAtAcceptedPose(bool consume)
    {
        using var scene = CreateCcdScenario();
        var body = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        DisableGroundQueries(body);
        Assert.True(scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));
        int reports = 0;
        Vector3d reported = default;
        body.OnMoved += () =>
        {
            reported = body.Position3d;
            reports++;
        };

        var impact = new Vector3d(-2, 0, 0);
        if (consume)
            Assert.True(body.ApplyContinuousCollisionHandoff(impact, Vector3d.Zero, Fixed64.Half));
        Assert.True(body.ApplyContinuousCollisionHandoff(impact, Vector3d.Right, Fixed64.Half));
        Assert.Equal(consume ? 1 : 0, scene.Context.Physics.ProcessQueuedContinuousCollisionHandoffs(consume ? 1 : 0));
        scene.Context.Physics.CompleteLateSimulatePhysicsStep();

        Assert.Equal(1, reports);
        Assert.Equal(consume ? impact + Vector3d.Right * Fixed64.Half : impact, reported);
        Assert.Equal(reported, body.Position3d);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenQueuedReturnEndsAtFrameStart_ShouldDropDiscardedSupport(bool fromStop)
    {
        using var scene = CreateCcdScenario();
        scene.InitializeStaticCollider(new LSCuboidCollider { Size = Vector3d.One },
            new Vector3d(-1, -1, 0) + Vector3d.Down * Fixed64.Half);
        var start = new Vector3d(-3, 0, 0);
        var body = scene.CreateSphere(start).Body;
        body.FreezeAxes = BodyFreezeAxes3D.PositionY;
        body.GroundProbeMode = GroundProbeMode.Ray;
        body.GroundedDistanceRay = body.GroundDownDistanceOnAir = (Fixed64)2;
        body.AddLinearImpulse(new Vector3d(2, 0, 0));
        Assert.True(scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));
        Assert.True(body.IsGrounded);
        Assert.True(body.ApplyContinuousCollisionHandoff(fromStop ? body.Position3d : start + Vector3d.Right, body.Rotation,
            new Vector3d(fromStop ? -4 : -2, 0, 0), Vector3d.Zero, Fixed64.Half));

        Assert.True(scene.Context.Physics.ProcessQueuedContinuousCollisionHandoffs());
        scene.Context.Physics.CompleteLateSimulatePhysicsStep();

        Assert.Equal(start, body.Position3d);
        Assert.False(body.IsGrounded);
        Assert.Null(body.HitPlatform);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenReplacingFirstLanding_ShouldUseAirborneReachUnlessHostEdited(bool hostEdit)
    {
        using var scene = CreateCcdScenario();
        var floor = new LSCuboidCollider { Size = new Vector3d(3, 1, 1) };
        scene.InitializeStaticCollider(floor, new Vector3d(-1, -1, 0) + Vector3d.Down * Fixed64.Half);
        var body = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        body.FreezeAxes = BodyFreezeAxes3D.PositionY;
        body.GroundProbeMode = GroundProbeMode.Ray;
        body.GroundDownDistanceOnAir = (Fixed64)2;
        body.GroundedDistanceRay = Fixed64.Half;
        body.AddLinearImpulse(new Vector3d(2, 0, 0));
        Assert.True(scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));
        Assert.True(body.IsGrounded);
        Assert.False(body.WasGrounded);
        var impact = new Vector3d(-2, 0, 0);
        if (hostEdit)
        {
            body.SetManualGrounding(Vector3d.Down, Vector3d.Up);
            body.UseAutomaticGrounding(checkGroundImmediately: false);
        }

        Assert.True(body.ApplyContinuousCollisionHandoff(impact, body.Rotation, Vector3d.Zero, Vector3d.Zero, Fixed64.Half));
        scene.Context.Physics.CompleteLateSimulatePhysicsStep();

        Assert.Equal(!hostEdit, body.IsGrounded);
        Assert.Equal(hostEdit, body.WasGrounded);
        if (!hostEdit)
            Assert.Equal(impact + Vector3d.Down, body.HitPoint);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void ContinuousHandoff_WhenGroundCallbackTakesOwnershipOrRetires_ShouldRespectRegistration(bool retire, bool queued)
    {
        using var scene = CreateCcdScenario();
        scene.InitializeStaticCollider(new LSCuboidCollider { Size = Vector3d.One },
            new Vector3d(-2, -1, 0) + Vector3d.Down * Fixed64.Half);
        var receiver = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        receiver.GroundProbeMode = GroundProbeMode.Ray;
        receiver.GroundDownDistanceOnAir = (Fixed64)2;
        Assert.True(scene.Context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));
        int reports = 0;
        receiver.OnMoved += () => reports++;
        receiver.OnGrounded += _ =>
        {
            if (retire)
                receiver.Deactivate();
            else
                receiver.SetManualGrounding(Vector3d.Down, Vector3d.Up);
        };
        var impact = new Vector3d(-2, 0, 0);
        Assert.True(receiver.ApplyContinuousCollisionHandoff(
            queued ? impact + Vector3d.Left * Fixed64.Half : impact,
            queued ? Vector3d.Right : Vector3d.Zero, Fixed64.Half));

        Assert.Equal(queued, scene.Context.Physics.ProcessQueuedContinuousCollisionHandoffs());
        scene.Context.Physics.CompleteLateSimulatePhysicsStep();

        Assert.Equal(!retire, receiver.Active);
        Assert.Equal(retire ? 0 : 1, reports);
        if (!retire)
        {
            Assert.Equal(GroundingMode.Manual, receiver.GroundingMode);
            Assert.Equal(Vector3d.Down, receiver.HitPoint);
            Assert.Equal(impact, receiver.Position3d);
        }
    }
}
