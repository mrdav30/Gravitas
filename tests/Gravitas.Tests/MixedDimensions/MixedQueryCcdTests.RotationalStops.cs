using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Checks stopped rotational paths before discrete response in native and mixed pairs.</content>
public sealed partial class MixedQueryCcdTests
{
    // A two-epsilon step with a gap of three quarters of the travel puts the
    // impact inside the last epsilon. The offset forces rotational sampling.
    private const int ShortStepRate = 1 << 23;
    private static readonly Fixed64 ShortStepSpeed = (Fixed64)(1 << 23);

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ContinuousHandoff_WhenRotatingSpatialSourceHasNoUsableTime_ShouldKeepImpactPose(bool mixed)
    {
        using var context = CreateMixedContext(frameRate: ShortStepRate);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.MaxSpeed = ShortStepSpeed;
        Fixed64 gap = ShortStepSpeed * context.DeltaTime * Fixed64.FromFraction(3, 4);
        var source = CreateBody3D(context, new LSSphereCollider { LocalOffset = Vector3d.Right },
            Vector3d.Left * (Fixed64.Two + gap)).Body;
        if (mixed)
            CreateCircle2D(context, Vector2d.Zero);
        else
            CreateSphere3D(context, Vector3d.Zero);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.LocalCenterOfMassOffset = Vector3d.Zero;
        Assert.False(source.HasRotationInvariantCollider);
        source.ApplyCollisionLinearVelocityDelta(Vector3d.Right * ShortStepSpeed);
        source.ApplyCollisionAngularVelocityDelta(Vector3d.Right * Fixed64.Two);

        Assert.True(context.Physics.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));

        Assert.Equal(1, source.LastContinuousCollisionToiIterationCount);
        Assert.False(source.LastContinuousCollisionToiIterationLimitReached);
        source.LinearVelocity.X.Should().BeInRange(Fixed64.One, ShortStepSpeed - Fixed64.One);
        var tail = source.GetContinuousCollisionTrajectorySegment(source.ContinuousCollisionTrajectoryCount - 1);
        (context.DeltaTime * (Fixed64.One - tail.StartFraction)).Should().BeInRange(Fixed64.MinIncrement, Fixed64.Epsilon);
        Assert.Equal(source.Position3d, source.SampleContinuousCollisionPosition(Fixed64.One));
        Assert.Equal(source.Rotation, source.SampleContinuousCollisionRotation(Fixed64.One));
        Assert.Equal(Vector3d.Zero, source.SampleContinuousCollisionLinearVelocity(Fixed64.One));
        Assert.Equal(Vector3d.Zero, source.SampleContinuousCollisionAngularVelocity(Fixed64.One));
        Assert.Equal(source.LinearVelocity, source.GetContinuousCollisionImpactLinearVelocity(Fixed64.One));
        Assert.Equal(source.AngularVelocity, source.GetContinuousCollisionImpactAngularVelocity(Fixed64.One));
    }

    [Fact]
    public void ContinuousHandoff_WhenRotatingPlanarSourceHitsSphereNearFrameEnd_ShouldKeepImpactPose()
    {
        using var context = CreateMixedContext(frameRate: ShortStepRate);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.MaxSpeed = ShortStepSpeed;
        Fixed64 gap = ShortStepSpeed * context.DeltaTime * Fixed64.FromFraction(3, 4);
        var source = CreateCircle2D(context, Vector2d.Left * (Fixed64.Two + gap));
        ((LSCircleCollider2D)source.Collider).LocalOffset = Vector2d.Right;
        CreateSphere3D(context, Vector3d.Zero);
        source.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        source.LocalCenterOfMassOffset = Vector2d.Zero;
        Assert.False(source.HasRotationInvariantCollider);
        source.ApplyCollisionLinearVelocityDelta(Vector2d.Right * ShortStepSpeed);
        source.ApplyCollisionAngularVelocityDelta(Fixed64.Two);

        Assert.True(context.Physics2D.BeginLateSimulateBodies(continuousCollisionFramePrepared: false));

        Assert.Equal(1, source.LastContinuousCollisionToiIterationCount);
        Assert.False(source.LastContinuousCollisionToiIterationLimitReached);
        source.LinearVelocity.X.Should().BeInRange(Fixed64.One, ShortStepSpeed - Fixed64.One);
        var tail = source.GetContinuousCollisionTrajectorySegment(source.ContinuousCollisionTrajectoryCount - 1);
        (context.DeltaTime * (Fixed64.One - tail.StartFraction)).Should().BeInRange(Fixed64.MinIncrement, Fixed64.Epsilon);
        Assert.Equal(source.Position, source.SampleContinuousCollisionPosition(Fixed64.One));
        Assert.Equal(source.Rotation, source.SampleContinuousCollisionRotation(Fixed64.One));
        Assert.Equal(Vector2d.Zero, source.SampleContinuousCollisionLinearVelocity(Fixed64.One));
        Assert.Equal(Fixed64.Zero, source.SampleContinuousCollisionAngularVelocity(Fixed64.One));
        Assert.Equal(source.LinearVelocity, source.GetContinuousCollisionImpactLinearVelocity(Fixed64.One));
        Assert.Equal(source.AngularVelocity, source.GetContinuousCollisionImpactAngularVelocity(Fixed64.One));
    }
}
