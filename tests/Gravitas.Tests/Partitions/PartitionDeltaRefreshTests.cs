using System;
using System.Collections.Generic;
using System.Linq;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

public sealed class PartitionDeltaRefreshTests
{
    [Theory]
    [InlineData(4, -1, 3)]
    [InlineData(1, -13, 0)]
    public void MovingAcrossClippedPlanes_ShouldNotGrowTraceScratch(int subdivisions, int eighths, int planes)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var edge = Fixed64.FromFraction(1, subdivisions);
        var configuration = new GridConfiguration(Vector3d.Zero, Vector3d.One * 6,
            topologyMetrics: GridTopologyMetrics.Rectangular(edge));
        context.World.TryAddGrid(configuration, out var slot).Should().BeTrue();
        var (body, _) = CreateBody(context, new Vector3d(0, 3, 3), planar: false, mixed: false);
        var target = new Vector3d(Fixed64.FromFraction(eighths, 8), (Fixed64)3, (Fixed64)3);

        // The resident trace does not grow, but filtering by center can now
        // remove multiple planes or leave no physical coverage at all.
        long before = GC.GetAllocatedBytesForCurrentThread();
        Move(body, null, target, mixed: false);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        allocated.Should().Be(0);
        var grid = context.World.ActiveGrids[slot];
        for (int x = 0; x <= 4; x++)
        {
            grid.TryGetVoxel(new VoxelIndex(x, 3 * subdivisions, 3 * subdivisions), out var voxel).Should().BeTrue();
            body!.Collider.CoversVoxel(voxel!.WorldIndex).Should().Be(x < planes);
        }
    }

    [Theory]
    [InlineData(1, 7)]
    [InlineData(1, 9)]
    [InlineData(8, 4)]
    [InlineData(8, 0)]
    public void SpatialBox_ShouldRetainExactResidentsAndCellOrderAfterClipping(int subdivisions, int quarters)
    {
        using var context = GravitasWorldContext.CreateOwned();
        Fixed64 edge = Fixed64.FromFraction(1, subdivisions);
        int last = subdivisions == 1 ? 4 : 16;
        var layout = new GridLayout(new GridDimensions(2, 3, 2));
        var grid = new GridConfiguration(Vector3d.Zero, Vector3d.One * (last * edge), layout,
            topologyMetrics: GridTopologyMetrics.Rectangular(edge));
        context.World.TryAddGrid(grid, out var slot).Should().BeTrue();
        var center = Fixed64.FromFraction(quarters, 4);
        var (body, _) = CreateBody(context, Vector3d.One * center, planar: false, mixed: false);

        // A half-unit sphere covers centers inside its bounds plus one
        // cell edge. On the finer lattice this cuts several outer planes.
        var expected = new List<int>();
        for (int x = 0; x <= last; x++)
            for (int y = 0; y <= last; y++)
                for (int z = 0; z <= last; z++)
                {
                    var index = new VoxelIndex(x, y, z);
                    context.World.ActiveGrids[slot].TryGetVoxel(index, out var voxel).Should().BeTrue();
                    bool covered = Inside(x) && Inside(y) && Inside(z);
                    body!.Collider.CoversVoxel(voxel!.WorldIndex).Should().Be(covered);
                    if (covered && !expected.Contains(voxel.ScanCellKey))
                        expected.Add(voxel.ScanCellKey);
                }
        body!.Collider.PartitionCoordinates!.Select(cell => cell.CellKey).Should().Equal(expected);

        bool Inside(int coordinate) => (coordinate * edge - center).Abs() <= Fixed64.Half + edge;
    }

    [Theory]
    [InlineData(-1, 0, 0)]
    [InlineData(0, -1, 0)]
    [InlineData(0, 0, -1)]
    public void MovingBeyondLastCoveredPlane_ShouldRemoveAllSpatialMemberships(int x, int y, int z)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var configuration = new GridConfiguration(Vector3d.Zero, Vector3d.One,
            topologyMetrics: GridTopologyMetrics.Rectangular(Fixed64.FromFraction(1, 4)));
        context.World.TryAddGrid(configuration, out _).Should().BeTrue();
        var (body, _) = CreateBody(context, Vector3d.Zero, planar: false, mixed: false);
        var cells = body!.Collider.PartitionCoordinates!;
        cells.Should().NotBeEmpty();

        // The trace still reaches the boundary plane, but none of its
        // centers fall within one cell edge of the sphere.
        Move(body, null, new Vector3d(x, y, z), mixed: false);

        cells.Should().BeEmpty();
    }

    [Fact]
    public void PartitionCollider_WithForeignPartitionedCollider_ShouldRejectContextMismatch()
    {
        using GravitasWorldContext owner = CreateContext(mixed: false);
        using GravitasWorldContext other = CreateContext(mixed: false);
        var (_, body2D) = CreateBody(owner, new Vector3d(4, 4, 4), planar: true, mixed: false);
        body2D!.Collider.IsPartitioned.Should().BeTrue();

        Action partition = () => other.Collisions2D.PartitionCollider(body2D.Collider);

        partition.Should().Throw<ArgumentException>().WithParameterName("collider");
        body2D.Collider.IsPartitioned.Should().BeTrue();
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void MovingInsideCoveredVoxels_ShouldKeepMembershipsAndCoordinateStorage(bool planar, bool mixed)
    {
        using GravitasWorldContext context = CreateContext(mixed);
        var position = new Vector3d(4, 4, 4);
        var (body3D, body2D) = CreateBody(context, position, planar, mixed);
        SwiftList<WorldScanCellIndex> coordinates = Coordinates(body3D, body2D, mixed);
        var previousCoordinates = new WorldScanCellIndex[coordinates.Count];
        for (int i = 0; i < coordinates.Count; i++)
            previousCoordinates[i] = coordinates[i];
        coordinates.Count.Should().BeGreaterThan(0);
        IReadOnlyCollection<int> membership = GetDynamicMembership(context, coordinates[0], planar, mixed);
        var enumeration = membership.GetEnumerator();
        uint version = planar ? body2D!.Collider.BroadPhaseVersion : body3D!.Collider.BroadPhaseVersion;

        position.X += Fixed64.FromFraction(1, 4);
        Move(body3D, body2D, position, mixed);

        // A surviving voxel membership must never be transiently removed: besides
        // wasted work, that invalidates stable membership enumeration and activation.
        Action advance = () => enumeration.MoveNext();
        advance.Should().NotThrow();
        enumeration.Current.Should().Be(planar ? body2D!.Collider.Id : body3D!.Collider.Id);
        coordinates.Should().Equal(previousCoordinates);
        (planar
            ? (mixed ? body2D!.Collider.MixedPartitionCoordinates : body2D!.Collider.PartitionCoordinates)
            : (mixed ? body3D!.Collider.MixedPartitionCoordinates : body3D!.Collider.PartitionCoordinates))
            .Should().BeSameAs(coordinates);
        (planar ? body2D!.Collider.BroadPhaseVersion : body3D!.Collider.BroadPhaseVersion)
            .Should().BeGreaterThan(version);
    }

    [Fact]
    public void MovingWithinSameVoxels_ShouldRepairMissingIdAndRefreshAwakeState()
    {
        using GravitasWorldContext context = CreateContext(mixed: false);
        var (body, _) = CreateBody(context, new Vector3d(4, 4, 4), planar: false, mixed: false);
        int id = body!.Collider.Id;
        WorldScanCellIndex[] previous = body.Collider.PartitionCoordinates!.ToArray();
        WorldScanCellIndex cell = previous[0];
        context.World.TryGetScanCell(cell, out ScanCell? voxel).Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();

        partition!.RemoveDynamicObject(id);
        Move(body, null, new Vector3d(5, 4, 4), mixed: false);
        body.Collider.PartitionCoordinates.Should().Equal(previous);
        partition.ContainedDynamicObjects.Should().ContainSingle().Which.Should().Be(id);
        partition.ContainsAwakeDynamicObject(id).Should().BeTrue();

        partition.SetDynamicObjectAwake(id, false);
        partition.AddDynamicObject(id);
        partition.ContainsAwakeDynamicObject(id).Should().BeFalse();
        Move(body, null, new Vector3d(6, 4, 4), mixed: false);
        body.Collider.PartitionCoordinates.Should().Equal(previous);
        partition.ContainsAwakeDynamicObject(id).Should().BeTrue();
    }

    [Fact]
    public void UnchangedSpatialCoverage_ShouldRepairSwappedIdsAndPreserveOtherMembers()
    {
        using var context = CreateContext(mixed: false);
        var (first, _) = CreateBody(context, new Vector3d(4, 4, 4), planar: false, mixed: false);
        var (second, _) = CreateBody(context, new Vector3d(-20, 4, 4), planar: false, mixed: false);
        int a = first!.Collider.Id;
        int b = second!.Collider.Id;
        WorldScanCellIndex[] original = first.Collider.PartitionCoordinates!.ToArray();
        context.World.TryGetScanCell(original[0], out ScanCell? left).Should().BeTrue();
        context.World.TryGetScanCell(second.Collider.PartitionCoordinates![0], out ScanCell? right).Should().BeTrue();
        left!.TryGetPartition(left.WorldIndex, out PhysicsPartition? home).Should().BeTrue();
        right!.TryGetPartition(right.WorldIndex, out PhysicsPartition? away).Should().BeTrue();

        // Both IDs and both partitions keep the same total number of memberships.
        home!.RemoveDynamicObject(a);
        away!.RemoveDynamicObject(b);
        home.AddDynamicObject(b);
        away.AddDynamicObject(a);
        Move(first, null, new Vector3d(5, 4, 4), mixed: false);

        first.Collider.PartitionCoordinates.Should().Equal(original);
        home.ContainedDynamicObjects.Should().Equal(a, b);
        home.AwakeDynamicObjectCount.Should().Be(2);
        home.SetDynamicObjectAwake(b, false);
        home.SetDynamicObjectAwake(a, false);
        Move(first, null, new Vector3d(6, 4, 4), mixed: false);
        home.ContainsAwakeDynamicObject(a).Should().BeTrue();
        home.ContainsAwakeDynamicObject(b).Should().BeFalse();
    }

    [Fact]
    public void NestedSpatialCoverage_ShouldRetainRowsAndRemoveOnlyDepartures()
    {
        using var context = CreateContext(mixed: false);
        var wide = new Vector3d(4, 4, 0);
        var narrow = new Vector3d(4, 4, 4);
        var (body, _) = CreateBody(context, wide, planar: false, mixed: false);
        var coordinates = body!.Collider.PartitionCoordinates!;
        var original = coordinates.ToArray();
        int id = body.Collider.Id;

        using var reference = CreateContext(mixed: false);
        var (other, _) = CreateBody(reference, narrow, planar: false, mixed: false);
        var expected = other!.Collider.PartitionCoordinates!.Select(cell => cell.CellKey).ToArray();
        expected.Length.Should().BeLessThan(original.Length);
        WorldScanCellIndex survivor = original.Last(cell => expected.Contains(cell.CellKey));
        context.World.TryGetScanCell(survivor, out var voxel).Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
        int activation = partition!.ActivationId;
        var members = partition.ContainedDynamicObjects!.GetEnumerator();
        partition.SetDynamicObjectAwake(id, false);

        Move(body, null, narrow, mixed: false);
        coordinates.Select(cell => cell.CellKey).Should().Equal(expected);
        partition.ContainsAwakeDynamicObject(id).Should().BeTrue();
        var departed = original.Except(coordinates).ToArray();
        Array.IndexOf(original, departed[0]).Should().BeLessThan(Array.IndexOf(original, survivor));
        foreach (var cell in departed)
            GetDynamicMembership(context, cell, planar: false, mixed: false).Should().NotContain(id);

        Move(body, null, wide, mixed: false);
        coordinates.Should().Equal(original);
        foreach (var cell in original)
            GetDynamicMembership(context, cell, planar: false, mixed: false).Should().Contain(id);
        partition.ActivationId.Should().Be(activation);
        members.MoveNext().Should().BeTrue();
        members.Current.Should().Be(id);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CrossingRows_ShouldRepairEditedSurvivorsAndMoveProjectedBounds(bool sparse)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var grid = new GridConfiguration(Vector3d.Zero, new Vector3d(6, 6, 6),
            new GridLayout(new GridDimensions(1), sparse ? GridStorageKind.Sparse : GridStorageKind.Dense, sparse ? 4 : null));
        context.World.TryAddGrid(grid, out var slot).Should().BeTrue();
        if (sparse)
        {
            // Crossing z=4 starts another block after the first block's last X row.
            for (int x = 1; x <= 3; x++)
                for (int z = 1; z <= 4; z++)
                    context.World.ActiveGrids[slot].TryAddVoxel(new VoxelIndex(x, 2, z), out _).Should().BeTrue();
        }

        var start = new Vector3d(2, 2, 2);
        var end = new Vector3d(2, 2, 3);
        var (body, _) = CreateBody(context, start, planar: false, mixed: false);
        var coordinates = body!.Collider.PartitionCoordinates!;
        var original = coordinates.ToArray();
        int id = body.Collider.Id;
        var shared = original.Where(cell => cell.CellKey / 49 == 2).ToArray();
        PhysicsPartition missing = PartitionAt(shared[0]);
        PhysicsPartition sleeping = PartitionAt(shared[1]);
        PhysicsPartition untouched = PartitionAt(shared[2]);
        int activation = untouched.ActivationId;
        missing.RemoveDynamicObject(id);
        sleeping.SetDynamicObjectAwake(id, false);

        Move(body, null, end, mixed: false);
        missing.ContainsAwakeDynamicObject(id).Should().BeTrue();
        sleeping.ContainsAwakeDynamicObject(id).Should().BeTrue();
        var outbound = coordinates.ToArray();
        outbound.Select(cell => cell.CellKey).Should().BeEquivalentTo(original.Select(cell =>
            cell.CellKey + 49));
        CheckCrossing(start, end, original);

        Move(body, null, start, mixed: false);
        coordinates.Should().Equal(original);
        CheckCrossing(end, start, outbound);

        PhysicsPartition PartitionAt(WorldScanCellIndex index)
        {
            context.World.TryGetScanCell(index, out var voxel).Should().BeTrue();
            voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            return partition!;
        }

        void CheckCrossing(Vector3d from, Vector3d to, WorldScanCellIndex[] previous)
        {
            untouched.ActivationId.Should().Be(activation);
            body.Collider.PartitionCoordinates.Should().BeSameAs(coordinates);
            foreach (var cell in coordinates)
                PartitionAt(cell).ContainsAwakeDynamicObject(id).Should().BeTrue();
            foreach (var cell in previous.Except(coordinates))
                FindDynamicMembership(context, cell, false, false)?.Should().NotContain(id);

            var mask = PhysicsLayerMask.FromLayer(0);
            context.Query3D.OverlapCircle(from, Fixed64.Quarter, out _, mask).Should().BeFalse();
            context.Query3D.OverlapCircle(to, Fixed64.Quarter, out var hit, mask).Should().BeTrue();
            hit.Collider.Should().BeSameAs(body.Collider);
        }
    }

    [Theory]
    [InlineData(64)]
    [InlineData(65)]
    public void CrossingLongRow_ShouldRetainLastSurvivorAndPublishFirstArrival(int count)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, new Vector3d(0, 0, 100), new GridLayout(new GridDimensions(1))), out _)
            .Should().BeTrue();
        // Inclusive unit cells, extended by one cell of broad-phase padding.
        Fixed64 center = Fixed64.FromFraction(count - 1, 2) + (Fixed64)4;
        var start = Vector3d.Forward * center;
        var (body, _) = CreateBody(context, start, planar: false, mixed: false);
        body!.Collider.Radius = Fixed64.FromFraction(count - 3, 2);
        body.Collider.Simulate();
        var coordinates = body.Collider.PartitionCoordinates!;
        coordinates.Count.Should().Be(count);
        var original = coordinates.ToArray();

        Move(body, null, start - Vector3d.Forward, mixed: false);

        coordinates.Skip(1).Should().Equal(original.Take(count - 1));
        coordinates[0].CellKey.Should().Be(original[0].CellKey - 1);
        foreach (var cell in coordinates)
            ContainsAwake(context, cell, body, null).Should().BeTrue();
        FindDynamicMembership(context, original[^1], false, false)?.Should().NotContain(body.Collider.Id);
    }

    [Fact]
    public void CrossingIntoVacantVoxels_ShouldRespectPoolAndEmptyOrderAndKeepSharedPayloads()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(new GridConfiguration(Vector3d.Zero, new Vector3d(0, 0, 50), new GridLayout(new GridDimensions(1))), out _)
            .Should().BeTrue();
        var (body, _) = CreateBody(context, new Vector3d(0, 0, 12), planar: false, mixed: false);
        body!.Collider.Radius = (Fixed64)9;
        body.Collider.Simulate();
        var coordinates = body.Collider.PartitionCoordinates!;
        var previous = coordinates.Select(PartitionAt).ToArray();
        previous.Should().HaveCount(21);
        var activationIds = previous.Select(p => p.ActivationId).ToArray();
        PhysicsPartition shared = previous[5];
        shared.AddStaticObject(17);
        var sharedIndex = shared.WorldIndex;
        PhysicsPartition spare = context.Collisions.RentPartition();
        context.Collisions.ReleasePartition(spare);

        Move(body, null, new Vector3d(0, 0, 32), mixed: false);

        // One survivor and twenty arrivals. The inactive pool takes precedence,
        // followed by the dense tail of the nineteen emptied payloads.
        var current = coordinates.Select(PartitionAt).ToArray();
        current[0].Should().BeSameAs(previous[^1]);
        current[1].Should().BeSameAs(spare);
        current.Skip(2).Should().Equal(previous.SkipLast(1).Where(p => p != shared).Reverse());
        current.Select(p => p.ActivationId).Should().Equal(activationIds.Reverse());
        foreach (var partition in current)
        {
            partition.EmptyIndex.Should().Be(-1);
            partition.ContainsAwakeDynamicObject(body.Collider.Id).Should().BeTrue();
        }
        PartitionAt(sharedIndex).Should().BeSameAs(shared);
        shared.DynamicObjectCount.Should().Be(0);
        shared.StaticObjectCount.Should().Be(1);
        shared.EmptyIndex.Should().Be(-1);
        context.Collisions.ActivePartitionCount.Should().Be(21);
        context.Collisions.RetainedPartitionCount.Should().Be(22);

        var mask = PhysicsLayerMask.FromLayer(0);
        foreach (var partition in current.SkipLast(1))
            partition.RemoveDynamicObject(body.Collider.Id);
        context.Query3D.OverlapCircle(body.Position3d, Fixed64.Quarter, out var hit, mask).Should().BeTrue();
        hit.Collider.Should().BeSameAs(body.Collider);
        current[^1].RemoveDynamicObject(body.Collider.Id);
        context.Query3D.OverlapCircle(body.Position3d, Fixed64.Quarter, out _, mask).Should().BeFalse();

        PhysicsPartition PartitionAt(WorldScanCellIndex index)
        {
            context.World.TryGetScanCell(index, out var voxel).Should().BeTrue();
            voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            return partition!;
        }
    }

    [Fact]
    public void SpatialCoverage_ShouldRefreshPaddingWhenCrossingIntoLargerCells()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(new GridConfiguration(new Vector3d(-16, -16, -16),
            new Vector3d(0, 16, 16), new GridLayout(new GridDimensions(1)), topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)4)), out _)
            .Should().BeTrue();
        context.World.TryAddGrid(new GridConfiguration(new Vector3d(0, -16, -16),
            new Vector3d(16, 16, 16), new GridLayout(new GridDimensions(1)), topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16)), out _)
            .Should().BeTrue();

        var (body, _) = CreateBody(context, new Vector3d(-2, 6, 6), planar: false, mixed: false);
        Move(body, null, new Vector3d(0, 6, 6), mixed: false);

        // The coarse voxel starts at (0, 0, 0). Reusing the first grid's
        // four-unit padding would reject it on both Y and Z.
        var coordinates = body!.Collider.PartitionCoordinates!;
        coordinates.Select(cell => cell.GridIndex).Distinct().Should().HaveCount(2);
        foreach (var cell in coordinates)
            GetDynamicMembership(context, cell, planar: false, mixed: false).Should().Contain(body.Collider.Id);
    }

    [Fact]
    public void MovingBetweenGridsWithMatchingLocalIndices_ShouldRemoveOldMemberships()
    {
        using GravitasWorldContext context = CreateContext(mixed: false);
        context.World.TryAddGrid(new GridConfiguration(new Vector3d(64, -32, -32),
            new Vector3d(128, 32, 32), new GridLayout(new GridDimensions(1)), topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16)), out _)
            .Should().BeTrue();
        var (body, _) = CreateBody(context, new Vector3d(4, 4, 4), planar: false, mixed: false);
        SwiftList<WorldScanCellIndex> coordinates = body!.Collider.PartitionCoordinates!;
        WorldScanCellIndex[] old = coordinates.ToArray();
        foreach (WorldScanCellIndex cell in old)
            GetDynamicMembership(context, cell, planar: false, mixed: false).Should().Contain(body.Collider.Id);

        Move(body, null, new Vector3d(100, 4, 4), mixed: false);

        coordinates.Select(c => c.CellKey).Should().Equal(old.Select(c => c.CellKey));
        coordinates[0].GridIndex.Should().NotBe(old[0].GridIndex);
        foreach (WorldScanCellIndex cell in old)
            (FindDynamicMembership(context, cell, planar: false, mixed: false)?.Contains(body.Collider.Id) ?? false)
                .Should().BeFalse();
        foreach (WorldScanCellIndex cell in coordinates)
            GetDynamicMembership(context, cell, planar: false, mixed: false).Should().Contain(body.Collider.Id);
    }

    private static GravitasWorldContext CreateContext(bool mixed)
    {
        GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = mixed ? PhysicsRuntimeMode.Mixed : PhysicsRuntimeMode.Both;
        context.World.TryAddGrid(new GridConfiguration(new Vector3d(-32, -32, -32),
            new Vector3d(32, 32, 32), new GridLayout(new GridDimensions(1)), topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)16)), out _)
            .Should().BeTrue();
        return context;
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void CrossingVoxelBoundary_ShouldRemoveDeparturesAndMatchFreshCoverage(bool planar, bool mixed)
    {
        using GravitasWorldContext context = CreateContext(mixed);
        var (body3D, body2D) = CreateBody(context, new Vector3d(4, 4, 4), planar, mixed);
        SwiftList<WorldScanCellIndex> coordinates = Coordinates(body3D, body2D, mixed);
        var oldCoordinates = new WorldScanCellIndex[coordinates.Count];
        for (int i = 0; i < coordinates.Count; i++)
            oldCoordinates[i] = coordinates[i];
        int id = planar ? body2D!.Collider.Id : body3D!.Collider.Id;

        Move(body3D, body2D, new Vector3d(20, 4, 4), mixed);
        var (fresh3D, fresh2D) = CreateBody(context, new Vector3d(20, 4, 4), planar, mixed);

        coordinates.Should().Equal(Coordinates(fresh3D, fresh2D, mixed));
        Coordinates(body3D, body2D, mixed).Should().BeSameAs(coordinates);
        int departed = 0;
        foreach (WorldScanCellIndex coordinate in oldCoordinates)
        {
            if (coordinates.Contains(coordinate))
                continue;

            departed++;
            (FindDynamicMembership(context, coordinate, planar, mixed)?.Contains(id) ?? false)
                .Should().BeFalse();
        }
        departed.Should().BeGreaterThan(0);
        foreach (WorldScanCellIndex coordinate in coordinates)
            GetDynamicMembership(context, coordinate, planar, mixed).Contains(id).Should().BeTrue();

        Move(body3D, body2D, new Vector3d(256, 4, 4), mixed);
        coordinates.Count.Should().Be(0);
        if (mixed)
            (planar ? body2D!.Collider.IsMixedPartitioned : body3D!.Collider.IsMixedPartitioned).Should().BeFalse();
        else if (planar)
            body2D!.Collider.IsPartitioned.Should().BeFalse();
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void ChangedBounds_ShouldRepairExternallyRemovedSurvivingPartition(bool planar, bool mixed)
    {
        using GravitasWorldContext context = CreateContext(mixed);
        var (body3D, body2D) = CreateBody(context, new Vector3d(4, 4, 4), planar, mixed);
        SwiftList<WorldScanCellIndex> coordinates = Coordinates(body3D, body2D, mixed);
        WorldScanCellIndex removedCoordinate = coordinates[0];
        context.World.TryGetScanCell(removedCoordinate, out ScanCell? voxel).Should().BeTrue();
        bool removed = mixed ? voxel!.TryRemovePartition<PhysicsMixedPartition>(voxel.WorldIndex)
            : planar ? voxel!.TryRemovePartition<PhysicsPartition2D>(voxel.WorldIndex)
            : voxel!.TryRemovePartition<PhysicsPartition>(voxel.WorldIndex);
        removed.Should().BeTrue();

        Move(body3D, body2D, new Vector3d(Fixed64.FromFraction(17, 4), (Fixed64)4, (Fixed64)4), mixed);

        Coordinates(body3D, body2D, mixed).Should().Contain(removedCoordinate);
        GetDynamicMembership(context, removedCoordinate, planar, mixed)
            .Contains(planar ? body2D!.Collider.Id : body3D!.Collider.Id).Should().BeTrue();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void UnfreezingInitializedBody_ShouldSynchronizeSurvivingAwakeMembership(bool planar)
    {
        using GravitasWorldContext context = CreateContext(mixed: false);
        var (body3D, body2D) = CreateBody(context, new Vector3d(4, 4, 4), planar, mixed: false, frozen: true);
        SwiftList<WorldScanCellIndex> coordinates = Coordinates(body3D, body2D, mixed: false);
        WorldScanCellIndex surviving = coordinates[0];
        ContainsAwake(context, surviving, body3D, body2D).Should().BeFalse();

        if (planar)
            body2D!.FreezeAxes = BodyFreezeAxes2D.None;
        else
            body3D!.FreezeAxes = BodyFreezeAxes3D.None;

        ContainsAwake(context, surviving, body3D, body2D).Should().BeTrue();
        Resize(body3D, body2D);
        coordinates.Should().Contain(surviving);
        ContainsAwake(context, surviving, body3D, body2D).Should().BeTrue();

        if (planar)
            body2D!.FreezeAxes = BodyFreezeAxes2D.All;
        else
            body3D!.FreezeAxes = BodyFreezeAxes3D.All;
        ContainsAwake(context, surviving, body3D, body2D).Should().BeFalse();
    }

    [Fact]
    public void PlanarAwakeRefresh_ShouldNotGrowTheSetWhenMembershipIsUnchanged()
    {
        using var context = CreateContext(mixed: false);
        var position = new Vector3d(4, 4, 4);
        var (_, body) = CreateBody(context, position, planar: true, mixed: false);
        // Six awake IDs reach the initial SwiftHashSet growth threshold.
        for (int i = 1; i < 6; i++)
            CreateBody(context, position, planar: true, mixed: false);

        var coordinate = Coordinates(null, body, mixed: false)[0];
        context.World.TryGetScanCell(coordinate, out var voxel).Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition2D? partition).Should().BeTrue();
        partition!.AwakeDynamicObjectCount.Should().Be(6);
        int id = body!.Collider.Id;

        long before = GC.GetAllocatedBytesForCurrentThread();
        partition.SetDynamicObjectAwake(id, true);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        allocated.Should().Be(0);
        partition.ContainsAwakeDynamicObject(id).Should().BeTrue();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ChangedShape_ShouldResynchronizeSurvivingAwakeMembership(bool planar)
    {
        using GravitasWorldContext context = CreateContext(mixed: false);
        var (body3D, body2D) = CreateBody(context, new Vector3d(4, 4, 4), planar, mixed: false, frozen: true);
        WorldScanCellIndex surviving = Coordinates(body3D, body2D, mixed: false)[0];
        int id = planar ? body2D!.Collider.Id : body3D!.Collider.Id;
        // A direct duplicate add preserves a disabled awake bit. Shape
        // refresh must reconcile it against the body without removing the ID.
        if (planar)
            body2D!.FreezeAxes = BodyFreezeAxes2D.None;
        else
            body3D!.FreezeAxes = BodyFreezeAxes3D.None;
        context.World.TryGetScanCell(surviving, out ScanCell? voxel).Should().BeTrue();
        if (planar)
        {
            voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition2D? partition).Should().BeTrue();
            partition!.SetDynamicObjectAwake(id, awake: false);
            partition.AddDynamicObject(id);
        }
        else
        {
            voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
            partition!.SetDynamicObjectAwake(id, awake: false);
            partition.AddDynamicObject(id);
        }
        ContainsAwake(context, surviving, body3D, body2D).Should().BeFalse();
        var enumeration = GetDynamicMembership(context, surviving, planar, mixed: false).GetEnumerator();

        Resize(body3D, body2D);

        Action advance = () => enumeration.MoveNext();
        advance.Should().NotThrow();
        enumeration.Current.Should().Be(id);
        Coordinates(body3D, body2D, mixed: false).Should().Contain(surviving);
        ContainsAwake(context, surviving, body3D, body2D).Should().BeTrue();
    }

    private static void Resize(SolidBody? spatial, SolidBody2D? planar)
    {
        if (planar != null)
        {
            ((LSCircleCollider2D)planar.Collider).Radius = Fixed64.One;
            planar.Collider.Simulate();
        }
        else
        {
            spatial!.Collider.Radius = Fixed64.One;
            spatial.Collider.Simulate();
        }
    }

    private static bool ContainsAwake(
        GravitasWorldContext context, WorldScanCellIndex coordinate, SolidBody? spatial, SolidBody2D? planar)
    {
        context.World.TryGetScanCell(coordinate, out ScanCell? voxel).Should().BeTrue();
        if (planar != null)
        {
            voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition2D? partition).Should().BeTrue();
            return partition!.ContainsAwakeDynamicObject(planar.Collider.Id);
        }
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition3D).Should().BeTrue();
        return partition3D!.ContainsAwakeDynamicObject(spatial!.Collider.Id);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedChangedBounds_ShouldSynchronizeBodyAwakeMembership(bool planar)
    {
        using GravitasWorldContext context = CreateContext(mixed: true);
        var (body3D, body2D) = CreateBody(context, new Vector3d(4, 4, 4), planar, mixed: true);
        WorldScanCellIndex surviving = Coordinates(body3D, body2D, mixed: true)[0];
        if (planar)
        {
            body2D!.Sleep();
            ((LSCircleCollider2D)body2D.Collider).Radius = Fixed64.One;
            context.MixedCollisions.Refresh2DColliderPartition(body2D.Collider);
        }
        else
        {
            body3D!.Sleep();
            body3D.Collider.Radius = Fixed64.One;
            body3D.Collider.Simulate();
            context.MixedCollisions.Refresh3DColliderPartition(body3D.Collider);
        }

        Coordinates(body3D, body2D, mixed: true).Should().Contain(surviving);
        context.World.TryGetScanCell(surviving, out ScanCell? voxel).Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsMixedPartition? partition).Should().BeTrue();
        ((planar ? partition!.ContainedAwakeDynamic2DObjects : partition!.ContainedAwakeDynamic3DObjects)?
            .Contains(planar ? body2D!.Collider.Id : body3D!.Collider.Id) ?? false)
            .Should().Be(planar ? body2D!.IsAwakeForCollision : body3D!.IsAwakeForCollision);
    }

    private static (SolidBody? Spatial, SolidBody2D? Planar) CreateBody(
        GravitasWorldContext context, Vector3d position, bool planar, bool mixed, bool frozen = false)
    {
        var agent = new TestMatterAgent(context,
            new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));
        SolidBody? body3D = null;
        SolidBody2D? body2D = null;
        if (planar)
        {
            body2D = new SolidBody2D(agent, new LSCircleCollider2D(Fixed64.Half))
            {
                Mass = Fixed64.One,
                FreezeAxes = frozen ? BodyFreezeAxes2D.All : BodyFreezeAxes2D.None
            };
            body2D.Initialize(position.ToVector2d());
            if (mixed)
                context.MixedCollisions.Refresh2DColliderPartition(body2D.Collider);
        }
        else
        {
            body3D = new SolidBody(agent, new LSSphereCollider { Radius = Fixed64.Half })
            {
                Mass = Fixed64.One,
                FreezeAxes = frozen ? BodyFreezeAxes3D.All : BodyFreezeAxes3D.None
            };
            body3D.Initialize(position, FixedQuaternion.Identity);
            if (mixed)
                context.MixedCollisions.Refresh3DColliderPartition(body3D.Collider);
        }
        return (body3D, body2D);
    }

    private static SwiftList<WorldScanCellIndex> Coordinates(SolidBody? spatial, SolidBody2D? planar, bool mixed) =>
        (planar != null ? (mixed ? planar.Collider.MixedPartitionCoordinates : planar.Collider.PartitionCoordinates)
            : (mixed ? spatial!.Collider.MixedPartitionCoordinates : spatial!.Collider.PartitionCoordinates))!;

    private static void Move(SolidBody? spatial, SolidBody2D? planar, Vector3d position, bool mixed)
    {
        if (planar != null)
        {
            planar.ResetPosition(position.ToVector2d());
            if (mixed)
                planar.Context.MixedCollisions.Refresh2DColliderPartition(planar.Collider);
        }
        else
        {
            spatial!.ResetPosition(position);
            spatial.Collider.Simulate();
            if (mixed)
                spatial.Context.MixedCollisions.Refresh3DColliderPartition(spatial.Collider);
        }
    }

    private static IReadOnlyCollection<int> GetDynamicMembership(
        GravitasWorldContext context, WorldScanCellIndex coordinate, bool planar, bool mixed)
    {
        IReadOnlyCollection<int>? membership = FindDynamicMembership(context, coordinate, planar, mixed);
        membership.Should().NotBeNull();
        return membership!;
    }

    private static IReadOnlyCollection<int>? FindDynamicMembership(
        GravitasWorldContext context, WorldScanCellIndex coordinate, bool planar, bool mixed)
    {
        if (!context.World.TryGetScanCell(coordinate, out ScanCell? voxel))
            return null;
        if (mixed)
        {
            return voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsMixedPartition? partition)
                ? (planar ? partition!.ContainedDynamic2DObjects : partition!.ContainedDynamic3DObjects) : null;
        }
        if (planar)
        {
            return voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition2D? partition) ? partition!.ContainedDynamicObjects : null;
        }
        return voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? spatialPartition) ? spatialPartition!.ContainedDynamicObjects : null;
    }
}
