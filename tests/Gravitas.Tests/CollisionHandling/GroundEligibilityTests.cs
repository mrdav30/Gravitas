using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Constraints;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class GroundEligibilityTests
{
    public enum Filter
    {
        Matrix,
        Hierarchy,
        Linked,
        IgnoreSource,
        IgnoreTarget,
        Trigger,
        Dynamic,
        Kinematic
    }

    public static TheoryData<Filter, bool> Cases
    {
        get
        {
            var cases = new TheoryData<Filter, bool>();
            foreach (var filter in System.Enum.GetValues<Filter>())
            {
                cases.Add(filter, false);
                cases.Add(filter, true);
            }
            return cases;
        }
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void PlanarProbeAgreesWithExplicitSupport(Filter filter, bool swept)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.ApplySettings(new PhysicsSettings(4, new[,] { { filter != Filter.Matrix } })
            { RuntimeMode = PhysicsRuntimeMode.TwoD });
        var source = PlanarProbe(context, swept);
        var floor = new LSAABBoxCollider2D(new Vector2d(8, 1)) { IsTrigger = filter == Filter.Trigger };
        if (filter == Filter.Trigger)
            floor.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
                -Vector3d.Forward * Fixed64.Half, FixedQuaternion.Identity, Vector3d.One)));
        else
            new SolidBody2D(new TestMatterAgent(context), floor) { Mass = Fixed64.One }
                .Initialize(-Vector2d.Forward * Fixed64.Half, motionType: Mobility(filter));
        switch (filter)
        {
            case Filter.Hierarchy: floor.SetParent(source.Collider); break;
            case Filter.Linked:
                context.Constraints2D.RegisterJoint(new JointDefinition2D(source, floor.Body!,
                    JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin, JointLimit2D.Unrestricted,
                    JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked));
                break;
            case Filter.IgnoreSource: floor.IgnoredCollisionLayers = PhysicsLayerMask.All; break;
            case Filter.IgnoreTarget: source.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All; break;
        }

        var request = new Physics2DSupportQuery(source.Collider, source.Position, Fixed64.Half,
            Vector2d.Forward, Fixed64.Two, Fixed64.Half, PhysicsLayerMask.All);
        bool eligible = filter == Filter.Kinematic;
        Assert.Equal(eligible ? Physics2DSupportQueryStatus.Found : Physics2DSupportQueryStatus.NoSupport,
            context.Query2D.QuerySupport(request, out _));

        source.CheckGround();

        Assert.Equal(eligible, source.IsGrounded);
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void SpatialProbeRequiresEligibleCarrier(Filter filter, bool swept)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.ApplySettings(new PhysicsSettings(4, new[,] { { filter != Filter.Matrix } }));
        var source = SpatialProbe(scene, swept);
        var floor = new LSCuboidCollider { Size = new Vector3d(8, 1, 8), IsTrigger = filter == Filter.Trigger };
        if (filter == Filter.Trigger)
            scene.InitializeStaticCollider(floor, -Vector3d.Up * Fixed64.Half);
        else
            scene.CreateBody(floor, -Vector3d.Up * Fixed64.Half, FixedQuaternion.Identity,
                immovable: Mobility(filter) == PhysicsMobilityType.Static,
                isKinematic: Mobility(filter) == PhysicsMobilityType.Kinematic);
        switch (filter)
        {
            case Filter.Hierarchy: floor.SetParent(source.Collider); break;
            case Filter.Linked:
                var origin = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
                context.Constraints3D.RegisterJoint(new JointDefinition3D(source, floor.Body!, origin, origin,
                    JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled,
                    JointCollisionPolicy.SuppressLinked));
                break;
            case Filter.IgnoreSource: floor.IgnoredCollisionLayers = PhysicsLayerMask.All; break;
            case Filter.IgnoreTarget: source.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All; break;
        }

        source.CheckGround();

        Assert.Equal(filter == Filter.Kinematic, source.IsGrounded);
        Assert.Same(filter == Filter.Kinematic ? floor.Transform : null, source.HitPlatform);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void EarlierCarrierBecomesEligibleWhileCurrentSupportRemainsValid(bool linked)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = PlanarProbe(context, swept: false);
        var sphere = SpatialProbe(scene, swept: false);
        var (left2D, left3D) = Carrier(-Fixed64.Half);
        Carrier(Fixed64.Half);
        if (!linked)
        {
            left2D.SetMotionType(PhysicsMobilityType.Dynamic);
            left3D.SetMotionType(PhysicsMobilityType.Dynamic);
        }
        var pin = linked ? context.Constraints2D.RegisterJoint(new JointDefinition2D(circle, left2D,
            JointFrame2D.Identity, JointFrame2D.Identity, JointType2D.Pin, JointLimit2D.Unrestricted,
            JointMotor2D.Disabled, JointCollisionPolicy.SuppressLinked)) : null;
        var origin = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var socket = linked ? context.Constraints3D.RegisterJoint(new JointDefinition3D(sphere, left3D, origin, origin,
            JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled,
            JointCollisionPolicy.SuppressLinked)) : null;
        circle.CheckGround();
        sphere.CheckGround();
        Assert.True(circle.GroundNormal.X < Fixed64.Zero);
        Assert.True(sphere.GroundNormal.X < Fixed64.Zero);

        if (linked)
        {
            Assert.True(context.Constraints2D.RemoveJoint(pin!.Id));
            Assert.True(context.Constraints3D.RemoveJoint(socket!.Id));
        }
        else
        {
            left2D.SetMotionType(PhysicsMobilityType.Kinematic);
            left3D.SetMotionType(PhysicsMobilityType.Kinematic);
        }
        circle.Sleep();
        sphere.Sleep();
        context.Simulate();
        context.LateSimulate();

        Assert.True(circle.GroundNormal.X > Fixed64.Zero, $"{circle.GroundNormal} {left2D.Position}");
        Assert.True(sphere.GroundNormal.X > Fixed64.Zero, $"{sphere.GroundNormal} {left3D.Position3d}");

        (SolidBody2D, SolidBody) Carrier(Fixed64 x)
        {
            var transform = new FixedTransform(new Vector3d(x, Fixed64.Zero, -Fixed64.One), FixedQuaternion.Identity, Vector3d.One);
            var planar = new SolidBody2D(new TestMatterAgent(context, transform), new LSCircleCollider2D(Fixed64.One))
                { Mass = Fixed64.One };
            planar.Initialize(new Vector2d(x, -Fixed64.One), motionType: PhysicsMobilityType.Kinematic);
            var spatial = scene.CreateBody(new LSSphereCollider { Radius = Fixed64.One },
                new Vector3d(x, -Fixed64.One, Fixed64.Zero), FixedQuaternion.Identity, isKinematic: true).Body;
            return (planar, spatial);
        }
    }

    public enum SupportChange { Matrix, Hierarchy, Layer, Removal }

    [Theory]
    [InlineData(SupportChange.Matrix, false)]
    [InlineData(SupportChange.Matrix, true)]
    [InlineData(SupportChange.Hierarchy, false)]
    [InlineData(SupportChange.Hierarchy, true)]
    [InlineData(SupportChange.Layer, false)]
    [InlineData(SupportChange.Layer, true)]
    [InlineData(SupportChange.Removal, false)]
    [InlineData(SupportChange.Removal, true)]
    public void SleepingProbesDropExcludedSupportBeforeMotion(SupportChange change, bool restore)
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.ApplySettings(new PhysicsSettings(16, new[,] { { true, false }, { false, true } })
            { RuntimeMode = PhysicsRuntimeMode.Both, GroundCheckLayerMask = PhysicsLayerMask.All });
        context.Environment.Gravity = Fixed64.One;
        context.Environment.MinSpeed = Fixed64.Zero;
        var planar = PlanarProbe(context, swept: true);
        planar.Gravity = -Vector2d.Forward;
        var spatial = SpatialProbe(scene, swept: false);
        var floor2D = new LSAABBoxCollider2D(new Vector2d(8, 1));
        floor2D.InitializeWithNoBody(new TestMatterAgent(context, new FixedTransform(
            -Vector3d.Forward * Fixed64.Half, FixedQuaternion.Identity, Vector3d.One)));
        var floor3D = new LSCuboidCollider { Size = new Vector3d(8, 1, 8) };
        scene.InitializeStaticCollider(floor3D, -Vector3d.Up * Fixed64.Half);
        planar.CheckGround();
        spatial.CheckGround();
        Assert.True(planar.IsGrounded);
        Assert.True(spatial.IsGrounded);
        planar.Sleep();
        spatial.Sleep();
        if (restore)
        {
            const GravitasSerializationTransport transport = GravitasSerializationTransport.Json;
            GravitasSerializationHarness.Populate(planar,
                GravitasSerializationHarness.Serialize(planar, transport), transport);
            GravitasSerializationHarness.Populate(spatial,
                GravitasSerializationHarness.Serialize(spatial, transport), transport);
        }
        Assert.True(planar.IsSleeping);
        Assert.True(spatial.IsSleeping);

        switch (change)
        {
            case SupportChange.Matrix:
                context.Settings.CollisionMatrix[0, 0] = false;
                break;
            case SupportChange.Hierarchy:
                floor2D.SetParent(planar.Collider);
                floor3D.SetParent(spatial.Collider);
                break;
            case SupportChange.Removal:
                floor2D.Deactivate();
                floor3D.Deactivate();
                break;
            case SupportChange.Layer:
                floor2D.Layer = floor3D.Layer = new PhysicsLayer(1);
                break;
        }
        context.Simulate();
        context.LateSimulate();

        Assert.False(planar.IsGrounded);
        Assert.False(spatial.IsGrounded);
        Assert.False(planar.IsSleeping);
        Assert.False(spatial.IsSleeping);
        Assert.True(planar.LinearVelocity.Y < Fixed64.Zero);
        Assert.True(spatial.LinearVelocity.Y < Fixed64.Zero);
        Assert.True(planar.Position.Y < Fixed64.One);
        Assert.True(spatial.Position3d.Y < Fixed64.One);
    }

    private static PhysicsMobilityType Mobility(Filter filter) => filter switch
    {
        Filter.Kinematic or Filter.Linked => PhysicsMobilityType.Kinematic,
        Filter.Dynamic => PhysicsMobilityType.Dynamic,
        _ => PhysicsMobilityType.Static
    };

    private static SolidBody2D PlanarProbe(GravitasWorldContext context, bool swept)
    {
        var source = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half))
            { Mass = Fixed64.One };
        source.Initialize(Vector2d.Forward);
        source.GroundProbeMode = swept ? GroundProbeMode2D.SweptCircle : GroundProbeMode2D.Ray;
        source.GroundProbeRadius = Fixed64.Half;
        source.GroundedDistanceRay = source.GroundDownDistanceOnAir = Fixed64.Two;
        source.GroundMinNormalDot = Fixed64.Half;
        return source;
    }

    private static SolidBody SpatialProbe(PhysicsScenarioBuilder scene, bool swept)
    {
        var source = scene.CreateBody(new LSSphereCollider
        {
            Radius = Fixed64.Half, LocalOffset = Vector3d.Up * Fixed64.Half
        }, Vector3d.Up, FixedQuaternion.Identity).Body;
        source.GroundProbeMode = swept ? GroundProbeMode.SweptSphere : GroundProbeMode.Ray;
        source.GroundProbeRadius = Fixed64.Half;
        source.GroundedDistanceRay = source.GroundDownDistanceOnAir = Fixed64.Two;
        source.GroundMinNormalDot = Fixed64.Half;
        return source;
    }
}
