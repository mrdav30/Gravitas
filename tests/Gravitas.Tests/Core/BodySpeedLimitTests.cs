using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class BodySpeedLimitTests
{
    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void PlanarForceAndTorqueRespectDefaultLimitBeforeTheSweep(PhysicsRuntimeMode mode)
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 1);
        context.Settings.RuntimeMode = mode;
        context.Environment.Gravity = context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var body = CreateCircle(context, new Vector2d(-4, 0));
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddForce(new Vector2d(8, 0));
        body.AddTorque(-(Fixed64)4);

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(new Vector2d(3, 0), body.Position);
        Assert.Equal(new Vector2d(7, 0), body.LinearVelocity);
        Assert.Equal((Fixed64)7, body.LinearSpeed);
        Assert.Equal(-(Fixed64)7, body.AngularVelocity);
        Assert.Equal((Fixed64)7, body.AngularSpeed);
    }

    [Fact]
    public void PlanarImpulsesLimitTheCombinedVelocityImmediately()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = (Fixed64)5;
        var body = CreateCircle(context, Vector2d.Zero);
        body.AddLinearImpulse(new Vector2d(3, 4));
        Assert.Equal(new Vector2d(3, 4), body.LinearVelocity);
        body.AddLinearImpulse(new Vector2d(3, 4));
        body.AddAngularImpulse((Fixed64)4);

        Assert.Equal(new Vector2d(3, 4), body.LinearVelocity);
        Assert.Equal((Fixed64)5, body.LinearSpeed);
        Assert.Equal((Fixed64)5, body.AngularVelocity);
        Assert.Equal((Fixed64)5, body.AngularSpeed);
        Assert.Equal(Vector2d.Zero, body.Position);
    }

    [Fact]
    public void SpatialControlReachesTheSameDefaultSweepEndpoint()
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 1);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One })
            { Mass = Fixed64.One };
        body.Initialize(new Vector3d(-4, 0, 0), FixedQuaternion.Identity);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        body.AddForce(new Vector3d(8, 0, 0));

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(new Vector3d(3, 0, 0), body.Position3d);
        Assert.Equal(new Vector3d(7, 0, 0), body.LinearVelocity);
    }

    [Fact]
    public void ZeroLimitStopsMotionAndNegativeAssignmentPreservesTheLimit()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var body = CreateCircle(context, Vector2d.Zero);
        body.AddLinearImpulse(Vector2d.Right);
        body.AddAngularImpulse(-Fixed64.One);
        context.Environment.MaxSpeed = Fixed64.Zero;
        Assert.Throws<ArgumentOutOfRangeException>(() => context.Environment.MaxSpeed = -Fixed64.MinIncrement);
        Assert.Equal(Fixed64.Zero, context.Environment.MaxSpeed);
        context.Simulate();
        context.LateSimulate();
        Assert.Equal(Vector2d.Zero, body.LinearVelocity);
        Assert.Equal(Fixed64.Zero, body.AngularVelocity);
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(Fixed64.Zero, body.Rotation);
    }

    [Theory]
    [InlineData(7, 1)]
    [InlineData(7, 100)]
    [InlineData(50000, 1)]
    public void RadialLimitSurvivesCheckpointAndRepeatedIntegration(int numerator, int denominator)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        Fixed64 limit = Fixed64.FromFraction(numerator, denominator);
        context.Environment.MaxSpeed = limit;
        var body = CreateCircle(context, Vector2d.Zero);
        body.AddLinearImpulse(new Vector2d(Fixed64.MinValue, Fixed64.MaxValue));
        Vector2d velocity = body.LinearVelocity;
        Assert.True(velocity.X < Fixed64.Zero && velocity.Y > Fixed64.Zero);
        Assert.True(Vector2d.CompareMagnitudeSquared(velocity, new Vector2d(limit, Fixed64.Zero)) <= 0);
        Assert.True(Vector2d.CompareMagnitudeSquared(velocity, new Vector2d(limit - Fixed64.FromRaw(2), Fixed64.Zero)) >= 0);
        Fixed64 speed = body.LinearSpeed;

        var payload = GravitasSerializationHarness.Serialize(body, GravitasSerializationTransport.Json);
        body.AddLinearImpulse(-velocity);
        GravitasSerializationHarness.Populate(body, payload, GravitasSerializationTransport.Json);
        Assert.Equal(velocity, body.LinearVelocity);
        Assert.Equal(speed, body.LinearSpeed);
        context.Simulate();
        context.LateSimulate();
        Assert.Equal(velocity, body.LinearVelocity);
        Assert.Equal(speed, body.LinearSpeed);
    }

    [Fact]
    public void LoweringLimitBeforeCheckpointStillCombinesSavedMotionWithNextDrive()
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 1);
        context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var body = CreateCircle(context, Vector2d.Zero);
        body.AddLinearImpulse(new Vector2d(5, 0));
        body.AddAngularImpulse(Fixed64.FromFraction(5, 2));
        context.Environment.MaxSpeed = Fixed64.Two;
        var payload = GravitasSerializationHarness.Serialize(body, GravitasSerializationTransport.Json);

        Advance();
        var expected = (body.Position, body.Rotation, body.LinearVelocity, body.AngularVelocity);
        Assert.Equal(new Vector2d(2, 0), body.LinearVelocity);
        Assert.Equal(Fixed64.Two, body.AngularVelocity);
        GravitasSerializationHarness.Populate(body, payload, GravitasSerializationTransport.Json);
        Assert.Equal((Fixed64)5, body.LinearSpeed);
        Assert.Equal((Fixed64)5, body.AngularSpeed);
        Advance();
        Assert.Equal(expected, (body.Position, body.Rotation, body.LinearVelocity, body.AngularVelocity));

        void Advance()
        {
            body.AddForce(new Vector2d(-3, 0));
            body.AddTorque(Fixed64.FromFraction(-3, 2));
            context.Simulate();
            context.LateSimulate();
        }
    }

    [Fact]
    public void SpatialCheckpointAlsoPreservesMotionUntilTheNextDrive()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.SetFrameRate(1);
        context.Environment.Gravity = context.Environment.AirDensity = context.Environment.DampingFactor = Fixed64.Zero;
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One })
            { Mass = Fixed64.One };
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        body.AddLinearImpulse(new Vector3d(5, 0, 0));
        body.AddAngularImpulse(new Vector3d(0, 2, 0));
        context.Environment.MaxSpeed = Fixed64.Two;
        var payload = GravitasSerializationHarness.Serialize(body, GravitasSerializationTransport.Json);
        var saved = (body.LinearVelocity, body.AngularVelocity, body.LinearSpeed, body.AngularSpeed);
        Assert.True(body.AngularSpeed > Fixed64.Two);
        Advance();
        var expected = (body.Position3d, body.Rotation, body.LinearVelocity, body.AngularVelocity);
        Assert.Equal(new Vector3d(2, 0, 0), body.Position3d);
        GravitasSerializationHarness.Populate(body, payload, GravitasSerializationTransport.Json);
        Assert.Equal(saved, (body.LinearVelocity, body.AngularVelocity, body.LinearSpeed, body.AngularSpeed));
        Advance();
        Assert.Equal(expected, (body.Position3d, body.Rotation, body.LinearVelocity, body.AngularVelocity));

        void Advance()
        {
            body.AddForce(new Vector3d(-3, 0, 0));
            context.Simulate();
            context.LateSimulate();
        }
    }

    [Fact]
    public void InconsistentSavedMotionStillHonorsFrozenAxesAboveTheLimit()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = CreateCircle(context, Vector2d.Zero);
        var spatial = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One });
        spatial.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        context.Environment.MaxSpeed = Fixed64.Two;
        planar.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = new Vector2d(3, 4),
            ["LinearSpeed"] = (Fixed64)5,
            ["FreezeAxes"] = BodyFreezeAxes2D.PositionX
        }));
        spatial.RecordData(new InvalidRecordPayloadChronicler(new Dictionary<string, object>
        {
            ["LinearVelocity"] = new Vector3d(3, 0, 4),
            ["AngularVelocity"] = new Vector3d(0, 3, 4),
            ["LinearSpeed"] = (Fixed64)5,
            ["AngularSpeed"] = (Fixed64)5,
            ["FreezeAxes"] = BodyFreezeAxes3D.PositionX | BodyFreezeAxes3D.RotationY
        }));
        Assert.Equal(new Vector2d(0, 2), planar.LinearVelocity);
        Assert.Equal(new Vector3d(0, 0, 2), spatial.LinearVelocity);
        Assert.Equal(new Vector3d(0, 0, 2), spatial.AngularVelocity);
    }

    [Fact]
    public void RestoreDoesNotApplyThresholdsAgainAtRoundingBoundaries()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var planar = CreateCircle(context, Vector2d.Zero);
        var spatial = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One })
            { Mass = Fixed64.One };
        spatial.Initialize(Vector3d.Zero, FixedQuaternion.Identity);

        // The reported planar magnitude rounds to one, but the component
        // must survive a checkpoint taken before the new limit is applied.
        Vector2d velocity = Vector2d.Right * (Fixed64.One + Fixed64.MinIncrement);
        planar.AddLinearImpulse(velocity);
        context.Environment.MaxSpeed = Fixed64.One;
        var payload = GravitasSerializationHarness.Serialize(planar, GravitasSerializationTransport.Json);
        GravitasSerializationHarness.Populate(planar, payload, GravitasSerializationTransport.Json);
        Assert.Equal(velocity, planar.LinearVelocity);

        // Spatial integration tests the low-speed threshold before capping.
        Fixed64 small = context.Environment.MinSpeed * Fixed64.Half;
        context.Environment.MaxSpeed = small;
        spatial.AddLinearImpulse(Vector3d.Right);
        Assert.Equal(Vector3d.Right * small, spatial.LinearVelocity);
        payload = GravitasSerializationHarness.Serialize(spatial, GravitasSerializationTransport.Json);
        GravitasSerializationHarness.Populate(spatial, payload, GravitasSerializationTransport.Json);
        Assert.Equal(Vector3d.Right * small, spatial.LinearVelocity);
    }

    [Fact]
    public void ObliqueVelocityKeepsItsDirectionAndStaysInsideTheLimit()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = Fixed64.One;
        var body = CreateCircle(context, Vector2d.Zero);
        body.AddLinearImpulse(new Vector2d(-2, 2));
        Assert.Equal(new Vector2d(Fixed64.FromRaw(-3_037_000_499), Fixed64.FromRaw(3_037_000_499)), body.LinearVelocity);
    }

    [Fact]
    public void HandoffChecksTheCappedEndpointNearTheWorldLimit()
    {
        using var context = Physics2DTestWorld.CreateContext(frameRate: 1);
        context.Environment.MaxSpeed = Fixed64.Two;
        var start = new Vector2d(Fixed64.MaxValue - Fixed64.Two, Fixed64.Zero);
        var body = CreateCircle(context, start);
        context.AdvanceLateSimulateToken();
        context.Physics2D.PrepareContinuousCollisionFrame();
        var incoming = new Vector2d(10, 0);
        body.ValidateContinuousCollisionPosition(start, incoming, Fixed64.Half);
        Assert.True(body.ApplyContinuousCollisionHandoff(start, Fixed64.Zero,
            incoming, -(Fixed64)8, Fixed64.Half));
        Assert.Equal(new Vector2d(2, 0), body.LinearVelocity);
        Assert.Equal(-Fixed64.Two, body.AngularVelocity);
        Assert.Equal(start + Vector2d.Right, body.SampleContinuousCollisionPosition(Fixed64.One));
    }

    private static SolidBody2D CreateCircle(GravitasWorldContext context, Vector2d position)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.One))
            { Mass = Fixed64.One };
        body.Initialize(position);
        return body;
    }
}
