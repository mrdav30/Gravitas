using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Storage;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedBroadPhaseTests
{
    [Fact]
    public void QueriesAndMembership_ShouldRetainBodiesUnderAnEmptySparseOverlay()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        Vector3d min = new Vector3d(-2, -2, -2);
        Vector3d max = new Vector3d(2, 2, 2);
        var overlay = new GridConfiguration(min, max, storageKind: GridStorageKind.Sparse);
        context.World.TryAddGrid(overlay, out _).Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out ushort lower)
            .Should().BeTrue();
        context.World.TryGetGridAndVoxel(Vector3d.Zero, out _, out _).Should().BeFalse();

        LSSphereCollider sphere = CreateBodylessSphere3D(context, Vector3d.Zero);
        LSCollider2D circle = CreateCircle2D(context, Vector2d.Zero, immovable: true).Collider;
        Step(context);

        context.Query2D.Raycast(new Vector2d(-1, 0), new Vector2d(1, 0), out var hit2D)
            .Should().BeTrue();
        hit2D.Collider.Should().BeSameAs(circle);
        context.Query3D.Raycast(new Vector3d(-1, 0, 0), Vector3d.Right, (Fixed64)2,
            out var hit3D, PhysicsLayerMask.All).Should().BeTrue();
        hit3D.Collider.Should().BeSameAs(sphere);
        var candidates2D = new SwiftList<LSCollider2D>();
        var candidates3D = new SwiftList<LSCollider>();
        context.MixedCollisions.Collect2DCandidatesInMixedBounds(min, max, PhysicsLayerMask.All, candidates2D);
        context.MixedCollisions.Collect3DCandidatesInMixedBounds(min, max, PhysicsLayerMask.All, candidates3D);
        candidates2D.Should().ContainSingle().Which.Should().BeSameAs(circle);
        candidates3D.Should().ContainSingle().Which.Should().BeSameAs(sphere);

        circle.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        sphere.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        circle.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        sphere.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
    }
}
