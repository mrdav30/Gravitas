using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

/// <content>Checks spatial contact positions when elapsed time rounds to the frame end.</content>
public sealed partial class ContinuousCollisionDetectionTests
{
    [Fact]
    public void ContinuousMode_WhenImpactRoundsToFrameEnd_ShouldSampleTheActualStop()
    {
        using var scene = CreateCcdScenario();
        var context = scene.Context;
        context.SetFrameRate(32);
        context.Environment.MaxSpeed = (Fixed64)128;
        scene.InitializeStaticCollider(new LSCuboidCollider { Size = Vector3d.One }, Vector3d.Zero);
        var body = scene.CreateSphere(new Vector3d(-3, 0, 0)).Body;
        DisableGroundQueries(body);
        body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        // The last 16 raw units of travel take less than half a raw tick.
        var travel = Fixed64.Two + Fixed64.FromRaw(16);
        body.AddLinearImpulse(Vector3d.Right * (travel / context.DeltaTime));

        context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false).Should().BeTrue();

        body.LastContinuousCollisionToiIterationCount.Should().Be(1);
        body.ContinuousCollisionTrajectoryCount.Should().Be(1);
        body.Position3d.Should().Be(Vector3d.Left);
        body.SampleContinuousCollisionPosition(Fixed64.One).Should().Be(body.Position3d);
    }
}
