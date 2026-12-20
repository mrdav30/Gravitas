using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Runtime;

public sealed class ContinuousCollisionTriggerTests
{
    // Exact receiver position from the two-handoff relay in both-ccd-relays-v1.
    private static readonly Fixed64 LandingX = Fixed64.FromRaw(19_864_223_747);

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD, true)]
    [InlineData(PhysicsRuntimeMode.TwoD, false)]
    [InlineData(PhysicsRuntimeMode.Both, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    public void PlanarReceiver_EntersTriggerAtCommittedPose(PhysicsRuntimeMode mode, bool relay)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        Configure(context, mode);
        var (middle, receiver, source) = PlanarBodies(context, relay);
        var trigger = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = true };
        trigger.InitializeWithNoBody(TriggerAgent(context));
        string events = "", mirrored = "";
        receiver.Collider.OnTriggerEnter += other => { Assert.Same(trigger, other); events += "E"; };
        receiver.Collider.OnTriggerStay += _ => events += "S";
        receiver.Collider.OnTriggerExit += _ => events += "X";
        trigger.OnTriggerEnter += other => { Assert.Same(receiver.Collider, other); mirrored += "E"; };
        trigger.OnTriggerStay += _ => mirrored += "S";
        trigger.OnTriggerExit += _ => mirrored += "X";
        var landing = Vector2d.Right * LandingX;

        Step(context);
        Assert.Equal(landing, receiver.Position);
        Assert.False(receiver.IsSleeping);
        Assert.Equal(("ES", "ES"), (events, mirrored));

        source.Sleep();
        middle.Sleep();
        receiver.ResetPosition(landing);
        Step(context);
        Assert.Equal(("ESS", "ESS"), (events, mirrored));
        receiver.ResetPosition(new Vector2d(8, 0));
        Step(context);
        Assert.Equal(("ESSX", "ESSX"), (events, mirrored));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void PlanarReceiver_SharesCommittedCellsWithSolidAndQueries(bool relay)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        Configure(context, PhysicsRuntimeMode.TwoD);
        var (_, receiver, _) = PlanarBodies(context, relay);
        var landing = Vector2d.Right * LandingX;
        // Tangency at the endpoint leaves horizontal travel unchanged.
        var solid = new LSCircleCollider2D(Fixed64.Half);
        solid.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            new Vector3d(LandingX, Fixed64.Zero, Fixed64.One), FixedQuaternion.Identity, Vector3d.One)));
        int enters = 0;
        solid.OnContactEnter += other => { Assert.Same(receiver, other); enters++; };

        Step(context);
        Assert.Equal(landing, receiver.Position);
        bool found = context.Query2D.Raycast(landing - Vector2d.Forward, landing, out var hit);
        Assert.Equal((1, true), (enters, found));
        Assert.Same(receiver.Collider, hit.Collider);
        Assert.Equal(Fixed64.Half, hit.Distance);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void PlanarReceiver_IndexesImpactWhenNoContinuationRuns(bool budgetExhausted)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        Configure(context, PhysicsRuntimeMode.TwoD);
        var receiver = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
        { Mass = Fixed64.One, ContinuousCollisionMode = ContinuousCollisionMode.Continuous };
        receiver.Initialize(Vector2d.Zero);
        var trigger = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = true };
        trigger.InitializeWithNoBody(TriggerAgent(context));
        int enters = 0;
        trigger.OnTriggerEnter += other => { Assert.Same(receiver.Collider, other); enters++; };
        var landing = Vector2d.Right * LandingX;

        Assert.True(context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));
        Assert.True(receiver.ApplyContinuousCollisionHandoff(
            landing, budgetExhausted ? Vector2d.Right : Vector2d.Zero, Fixed64.Half));
        Assert.Equal(0, context.Physics2D.ProcessQueuedContinuousCollisionHandoffs(iterationBudget: 0));
        context.Physics2D.CompleteLateSimulatePhysicsStep();

        Assert.Equal(budgetExhausted, context.Physics2D.LastContinuousCollisionIslandLimitReached);
        Assert.Equal(landing, receiver.Position);
        Assert.Equal(1, enters);
    }

    private static (SolidBody2D, SolidBody2D, SolidBody2D) PlanarBodies(GravitasWorldContext context, bool relay)
    {
        var middle = Circle(0);
        var receiver = Circle(2);
        var source = Circle(-5);
        if (relay)
        {
            middle.Sleep();
            receiver.Sleep();
            source.AddForce(Vector2d.Right * (Fixed64)10);
        }
        else receiver.ResetPosition(Vector2d.Right * LandingX);
        return (middle, receiver, source);

        SolidBody2D Circle(int x)
        {
            var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
            { Mass = Fixed64.One, ContinuousCollisionMode = ContinuousCollisionMode.Continuous };
            body.Initialize(new Vector2d(x, 0));
            return body;
        }
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.ThreeD, true)]
    [InlineData(PhysicsRuntimeMode.ThreeD, false)]
    [InlineData(PhysicsRuntimeMode.Both, true)]
    [InlineData(PhysicsRuntimeMode.Both, false)]
    [InlineData(PhysicsRuntimeMode.Mixed, true)]
    [InlineData(PhysicsRuntimeMode.Mixed, false)]
    public void SpatialReceiver_EntersTriggerAtCommittedPose(PhysicsRuntimeMode mode, bool relay)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        Configure(context, mode);
        var middle = Sphere(0);
        var receiver = Sphere(2);
        var source = Sphere(-5);
        var trigger = new LSSphereCollider { IsTrigger = true };
        trigger.InitializeWithNoBody(TriggerAgent(context));
        string events = "", mirrored = "";
        receiver.Collider.OnTriggerEnter += other => { Assert.Same(trigger, other); events += "E"; };
        receiver.Collider.OnTriggerStay += _ => events += "S";
        receiver.Collider.OnTriggerExit += _ => events += "X";
        trigger.OnTriggerEnter += other => { Assert.Same(receiver.Collider, other); mirrored += "E"; };
        trigger.OnTriggerStay += _ => mirrored += "S";
        trigger.OnTriggerExit += _ => mirrored += "X";
        var landing = Vector3d.Right * LandingX;
        if (relay)
        {
            middle.Sleep();
            receiver.Sleep();
            source.AddForce(Vector3d.Right * (Fixed64)10);
        }
        else receiver.ResetPosition(landing);

        Step(context);
        Assert.Equal(landing, receiver.Position3d);
        Assert.False(receiver.IsSleeping);
        Assert.Equal(("ES", "ES"), (events, mirrored));

        source.Sleep();
        middle.Sleep();
        receiver.ResetPosition(landing);
        Step(context);
        Assert.Equal(("ESS", "ESS"), (events, mirrored));
        receiver.ResetPosition(new Vector3d(8, 0, 0));
        Step(context);
        Assert.Equal(("ESSX", "ESSX"), (events, mirrored));

        SolidBody Sphere(int x)
        {
            var body = scene.CreateSphere(new Vector3d(x, 0, 0)).Body;
            body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            body.UseManualGrounding();
            return body;
        }
    }

    private static TestMatterAgent TriggerAgent(GravitasWorldContext context) => new(context,
        new FixedTransform(new Vector3d(Fixed64.FromFraction(9, 2), Fixed64.Zero, Fixed64.FromFraction(3, 4)),
            FixedQuaternion.Identity, Vector3d.One));

    private static void Configure(GravitasWorldContext context, PhysicsRuntimeMode mode)
    {
        context.Settings.RuntimeMode = mode;
        context.SetFrameRate(1);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Environment.MinSpeed = Fixed64.Zero;
        context.Environment.MaxSpeed = (Fixed64)30;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        context.Settings.ContinuousCollisionMaxToiIterations = 2;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
