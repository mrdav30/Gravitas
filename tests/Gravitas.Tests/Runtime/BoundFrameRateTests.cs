using System;
using FixedMathSharp;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Runtime;

public sealed class BoundFrameRateTests
{
    [Fact]
    public void BoundSettingsUpdateOnlyTheirClockBeforeNotifyingOnce()
    {
        using var context = GravitasWorldContext.CreateOwned();
        using var other = GravitasWorldContext.CreateOwned();
        context.SetFrameRate(4);
        other.SetFrameRate(8);
        int notifications = 0;
        using var hook = context.RegisterOnFrameRateChanged("test", 0, () =>
        {
            Assert.Equal(context.Settings.FrameRate, context.FrameRate);
            Assert.Equal(Fixed64.One / context.FrameRate, context.DeltaTime);
            notifications++;
        });

        var original = context.Settings;
        original.SetFrameRate(32);
        Assert.Equal(32, context.FrameRate);
        Assert.Equal(1, notifications);
        Assert.Equal(8, other.FrameRate);
        Assert.Equal(8, other.Settings.FrameRate);

        context.ApplySettings(new PhysicsSettings(16, null));
        original.SetFrameRate(2);
        Assert.Equal(2, original.FrameRate);
        Assert.Equal(16, context.FrameRate);
        Assert.Equal(2, notifications);
    }

    [Fact]
    public void RateObserverCanRetireAnAttachmentTargetWithoutBlockingLaterSteps()
    {
        using var scene = PhysicsScenarioBuilder.Create();
        var context = scene.Context;
        context.Environment.Gravity = Fixed64.Zero;
        var owner = scene.CreateSphere(Vector3d.Zero).Body;
        var offset = new Vector3d(2, 0, 0);
        var target = scene.CreateSphere(offset, immovable: true).Body;
        var attachment = owner.AttachCollider(1, offset, Fixed64.Half, PhysicsLayerMask.All);
        int exits = 0;
        attachment.OnOverlapExit += _ => exits++;
        context.Simulate();
        context.LateSimulate();

        using var hook = context.RegisterOnFrameRateChanged("retire", 0, target.Deactivate);
        context.SetFrameRate(4);
        Assert.Equal(1, exits);
        context.Simulate();
        context.LateSimulate();
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RateCannotChangeBetweenSimulateAndLateSimulate(bool throughSettings)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.SetFrameRate(4);
        int notifications = 0;
        using var hook = context.RegisterOnFrameRateChanged("test", 0, () => notifications++);
        context.Simulate();
        Action<int> change = throughSettings ? context.Settings.SetFrameRate : context.SetFrameRate;
        Assert.Throws<InvalidOperationException>(() => change(2));
        Assert.Equal(4, context.Settings.FrameRate);
        Assert.Equal(4, context.FrameRate);
        Assert.Equal(Fixed64.One / 4, context.DeltaTime);
        Assert.Equal(0, notifications);
        context.LateSimulate();
        change(2);
        Assert.Equal(2, context.FrameRate);
        Assert.Equal(1, notifications);
    }
}
