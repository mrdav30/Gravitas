using FixedMathSharp;
using FluentAssertions;
using Gravitas.Support;
#if !GRAVITAS_DISABLE_MEMORYPACK
using MemoryPack;
#endif
using System.Text.Json;
using Xunit;

namespace Gravitas.Tests.Serialization;

public sealed class PhysicsSettingsSerializationTests
{
    [Theory]
    [InlineData("{}", true)]
    [InlineData("{\"PoolingEnabled\":true}", true)]
    [InlineData("{\"PoolingEnabled\":false}", false)]
    public void SettingsSaver_PoolingPolicySurvivesReplacementAndNextFrame(string json, bool pooling)
    {
        using var source = GravitasWorldContext.CreateOwned();
        using var destination = GravitasWorldContext.CreateOwned();
        source.Settings.PoolingEnabled = pooling;
        destination.Settings.PoolingEnabled = !pooling;
        var saver = JsonSerializer.Deserialize<PhysicsSettingsSaver>(json)!;
        JsonSerializer.Deserialize<PhysicsSettingsSaver>(JsonSerializer.Serialize(saver))!.ApplyTo(destination);

        Assert.Equal(pooling, destination.Settings.PoolingEnabled);
        Assert.Equal(source.ComputeReplayHash(), destination.ComputeReplayHash());
        source.Simulate();
        source.LateSimulate();
        destination.Simulate();
        destination.LateSimulate();
        Assert.Equal(source.ComputeReplayHash(), destination.ComputeReplayHash());
    }

    [Fact]
    public void SettingsSaverJsonRoundTrip_ShouldPreserveRuntimeAndMixedSettings()
    {
        var source = new PhysicsSettingsSaver
        {
            FrameRate = 60,
            CollisionMatrix = new[]
            {
                new MatrixRow { row = new[] { true, false } },
                new MatrixRow { row = new[] { false, true } }
            },
            GroundCheckLayerMaskBits = PhysicsLayerMask.FromLayer(2).Bits,
            DefaultContinuousCollisionMode = ContinuousCollisionMode.Auto,
            ContinuousCollisionMaxToiIterations = 7,
            DiscreteSolverIterations = 11,
            RestitutionVelocityThreshold = Fixed64.FromFraction(7, 8),
            RetainedPartitionTimeToKillFrames = 120,
            RetainedPartitionRetirementSweepBudget = 8,
            RuntimeMode = PhysicsRuntimeMode.Mixed,
            Mixed2DHalfThickness = Fixed64.FromFraction(3, 2)
        };

        string json = JsonSerializer.Serialize(source);
        PhysicsSettingsSaver? clone = JsonSerializer.Deserialize<PhysicsSettingsSaver>(json);

        clone.Should().NotBeNull();
        PhysicsSettings settings = clone!.CreateSettings();
        settings.FrameRate.Should().Be(60);
        settings.CollisionMatrix[0, 1].Should().BeFalse();
        settings.GroundCheckLayerMask.Should().Be(PhysicsLayerMask.FromLayer(2));
        settings.DefaultContinuousCollisionMode.Should().Be(ContinuousCollisionMode.Auto);
        settings.ContinuousCollisionMaxToiIterations.Should().Be(7);
        settings.DiscreteSolverIterations.Should().Be(11);
        settings.RestitutionVelocityThreshold.Should().Be(Fixed64.FromFraction(7, 8));
        settings.RetainedPartitionTimeToKillFrames.Should().Be(120);
        settings.RetainedPartitionRetirementSweepBudget.Should().Be(8);
        settings.RuntimeMode.Should().Be(PhysicsRuntimeMode.Mixed);
        settings.Mixed2DHalfThickness.Should().Be(Fixed64.FromFraction(3, 2));
    }

#if !GRAVITAS_DISABLE_MEMORYPACK
    [Fact]
    public void LegacySettingsSaverMemoryPack_PreservesEnabledPoolingDefault()
    {
        // Eleven-member saver produced before PoolingEnabled was appended.
        byte[] payload = System.Convert.FromBase64String(
            "CwEAAAAwAAAA/////wAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAA=");
        var restored = MemoryPackSerializer.Deserialize<PhysicsSettingsSaver>(payload)!.CreateSettings();
        Assert.Equal(48, restored.FrameRate);
        Assert.True(restored.PoolingEnabled);
    }

    [Fact]
    public void SettingsSaverMemoryPackRoundTrip_ShouldPreserveRestitutionThreshold()
    {
        var source = new PhysicsSettingsSaver
        {
            FrameRate = 48,
            PoolingEnabled = false,
            RestitutionVelocityThreshold = Fixed64.FromFraction(9, 16)
        };

        byte[] payload = MemoryPackSerializer.Serialize(source);
        PhysicsSettingsSaver? clone = MemoryPackSerializer.Deserialize<PhysicsSettingsSaver>(payload);

        clone.Should().NotBeNull();
        PhysicsSettings settings = clone!.CreateSettings();
        settings.FrameRate.Should().Be(48);
        settings.PoolingEnabled.Should().BeFalse();
        settings.RestitutionVelocityThreshold.Should().Be(Fixed64.FromFraction(9, 16));
    }
#endif
}
