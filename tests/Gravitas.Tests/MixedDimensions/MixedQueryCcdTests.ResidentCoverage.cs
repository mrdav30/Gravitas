using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Storage;
using GridForge.Spatial;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedQueryCcdTests
{
    [Theory]
    [InlineData(-2)]
    [InlineData(2)]
    public void IndependentWallAcrossOverlaySeam_PreservesResidentContactsQueriesAndCcd(int lane)
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.ApplySettings(new PhysicsSettings(1, null));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;

        // Reserve the winning slot so this fixture also exercises released GridForge.
        Vector3d far = new Vector3d(16, 0, 0);
        context.World.TryAddGrid(new GridConfiguration(far, far), out ushort reserved).Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(new Vector3d(-5, -2, -5), new Vector3d(5, 2, 5)),
            out ushort lower).Should().BeTrue();
        context.World.TryRemoveGrid(reserved).Should().BeTrue();
        LSCollider wall = CreateBodyless3D(context, new LSCuboidCollider { Size = new Vector3d(1, 2, 8) }, Vector3d.Zero);
        LSCollider2D planar = CreateCircle2D(context, new Vector2d(0, 3), immovable: true).Collider;
        StepFrame();

        var overlay = new GridConfiguration(new Vector3d(-4, -1, 0), new Vector3d(4, 1, 4),
            layout: new GridLayout(GridStorageKind.Sparse));
        context.World.TryAddGrid(overlay, new[] { new VoxelIndex(4, 1, 3) }, out ushort upper).Should().BeTrue();
        StepFrame();
        context.World.TryGetGridAndVoxel(new Vector3d(0, 0, -2), out _, out _).Should().BeTrue();
        context.World.TryGetGridAndVoxel(new Vector3d(0, 0, 2), out _, out _).Should().BeFalse();
        wall.PartitionCoordinates.Should().Contain(address => address.GridIndex == lower);
        wall.PartitionCoordinates.Should().Contain(address => address.GridIndex == upper);
        wall.MixedPartitionCoordinates.Should().Contain(address => address.GridIndex == lower);
        wall.MixedPartitionCoordinates.Should().Contain(address => address.GridIndex == upper);
        planar.MixedPartitionCoordinates.Should().Contain(address => address.GridIndex == upper);
        AssertQueries();

        // The opposite lane exercises discrete contacts without disturbing the sweep.
        SolidBody2D touching = CreateCircle2D(context, new Vector2d(Fixed64.FromFraction(3, 4), (Fixed64)(-lane)));
        int enters = 0;
        touching.Collider.OnMixedContactEnter += other =>
        {
            other.Should().BeSameAs(wall);
            enters++;
        };
        SolidBody2D moving = CreateCircle2D(context, new Vector2d(-3, lane));
        moving.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        moving.AddForce(Vector2d.Right * (Fixed64)6);
        StepFrame();
        enters.Should().Be(1);
        moving.Position.Should().Be(new Vector2d(-1, lane));
        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.LastContinuousCollisionToiIterationCount.Should().Be(1);

        context.World.TryRemoveGrid(upper).Should().BeTrue();
        StepFrame();
        wall.PartitionCoordinates.Should().OnlyContain(address => address.GridIndex == lower);
        planar.MixedPartitionCoordinates.Should().OnlyContain(address => address.GridIndex == lower);
        wall.MixedPartitionCoordinates.Should().OnlyContain(address => address.GridIndex == lower);
        AssertQueries();

        void StepFrame()
        {
            context.Simulate();
            context.LateSimulate();
        }

        void AssertQueries()
        {
            context.Query3D.Raycast(new Vector3d(-3, 0, lane), Vector3d.Right, (Fixed64)6,
                out Physics3DHit ray, IncludeLayerZero).Should().BeTrue();
            ray.Collider.Should().BeSameAs(wall);
            ray.Distance.Should().Be(Fixed64.FromFraction(5, 2));
            context.QueryMixed.SweepCircleAgainst3D(new Vector2d(-3, lane), new Vector2d(3, lane),
                Fixed64.Half, Fixed64.Zero, Fixed64.Half, IncludeLayerZero, out PhysicsMixedHit sweep).Should().BeTrue();
            sweep.Collider3D.Should().BeSameAs(wall);
            sweep.Distance.Should().Be((Fixed64)2);
            sweep.Normal3DTo2D.Should().Be(-Vector3d.Right);
        }
    }
}
