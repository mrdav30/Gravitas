using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Storage;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedBroadPhaseTests
{
    [Fact]
    public void LiveOverlay_PreservesIndependentBodyWhileHostPublishesAndWithdrawsTerrain()
    {
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        // Reserve the lower tie-breaking slot so the same fixture also runs against packaged GridForge.
        Vector3d far = new Vector3d(16, 0, 0);
        context.World.TryAddGrid(new GridConfiguration(far, far), out ushort reserved).Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, Vector3d.Zero), out ushort lower).Should().BeTrue();
        context.World.TryRemoveGrid(reserved).Should().BeTrue();
        LSSphereCollider body = CreateBodylessSphere3D(context, Vector3d.Zero);
        Step(context);
        AssertIndependentBody();

        Vector3d bridgeCenter = new Vector3d(2, 0, 0);
        RayAt(bridgeCenter).Should().BeNull();
        var overlay = new GridConfiguration(Vector3d.Zero, bridgeCenter, storageKind: GridStorageKind.Sparse);
        context.World.TryAddGrid(overlay, new[] { new VoxelIndex(2, 0, 0) }, out ushort bridge).Should().BeTrue();
        context.World.TryGetGridAndVoxel(Vector3d.Zero, out _, out _).Should().BeFalse();
        LSSphereCollider terrain = CreateBodylessSphere3D(context, bridgeCenter);
        Step(context);
        AssertIndependentBody();
        RayAt(bridgeCenter).Should().BeSameAs(terrain);

        terrain.Deactivate();
        context.World.TryRemoveGrid(bridge).Should().BeTrue();
        Step(context);
        RayAt(bridgeCenter).Should().BeNull();
        AssertIndependentBody();

        LSCollider? RayAt(Vector3d center) =>
            context.Query3D.Raycast(center - Vector3d.Up, Vector3d.Up, (Fixed64)2, out var hit, PhysicsLayerMask.All)
                ? hit.Collider : null;

        void AssertIndependentBody()
        {
            RayAt(Vector3d.Zero).Should().BeSameAs(body);
            body.PartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
            body.MixedPartitionCoordinates.Should().ContainSingle().Which.GridIndex.Should().Be(lower);
        }
    }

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
