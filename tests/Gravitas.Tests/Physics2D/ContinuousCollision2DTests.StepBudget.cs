using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Xunit;

namespace Gravitas.Tests.Physics2D;

/// <content>Checks when a planar step adopts a changed collision limit.</content>
public sealed partial class ContinuousCollision2DTests
{
    [Fact]
    public void ContinuousMode_WhenBudgetIncreasesBetweenPhases_ShouldKeepOriginalSlideLimit()
    {
        using var context = CreateContext(frameRate: 1);
        context.Settings.ContinuousCollisionMaxToiIterations = 1;
        var mover = CreateBody(context, new LSCircleCollider2D(Fixed64.Half), new Vector2d(-2, 0), immovable: false);
        _ = CreateBody(context, new LSAABBoxCollider2D(new Vector2d(Fixed64.FromFraction(1, 10), (Fixed64)8)),
            Vector2d.Zero, immovable: true);
        mover.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        mover.AddForce(new Vector2d(4, 4));

        context.Simulate();
        context.Settings.ContinuousCollisionMaxToiIterations = 4;
        context.LateSimulate();

        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeTrue();
        mover.Position.Y.Should().BeLessThan((Fixed64)2);

        mover.AddForce(new Vector2d(4, 0));
        context.Simulate();
        context.LateSimulate();

        mover.LastContinuousCollisionToiIterationLimitReached.Should().BeFalse();
        mover.Position.Y.Should().BeGreaterThan((Fixed64)4);
    }
}
