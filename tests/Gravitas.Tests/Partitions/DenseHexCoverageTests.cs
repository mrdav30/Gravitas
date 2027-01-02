using System;
using System.Collections.Generic;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Topology;
using GridForge.Spatial;
using GridForge.Utility;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

/// <summary>Checks spatial publication and exact contact witnesses on dense axial grids.</summary>
public sealed class DenseHexCoverageTests
{
    [Fact]
    public void AlternatingRows_ExcludeEmptyCornersAndRetainCapacityOnClear()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var grid = AddGrid(context, HexOrientation.FlatTop, Fixed64.One, Fixed64.One, new GridDimensions(16));
        var world = context.World;
        Assert.True(grid.TryGetVoxel(1, 1, 1, out var a));
        Assert.True(grid.TryGetVoxel(3, 1, 0, out var b));
        Assert.True(grid.TryGetVoxel(2, 1, 0, out var gap));
        var clip = FixedBoundBox.FromMinMax(a!.WorldPosition, b!.WorldPosition);
        Assert.True(GridTracer.Resident.TryGetDenseHexCoverage(grid, grid.BoundsMin, grid.BoundsMax,
            out var range, centerBounds: clip));
        var cells = new SwiftList<ScanCell>();
        var coverage = new PartitionCoverage();
        coverage.UpdateDenseHex(grid, cells, range);
        var cell = Assert.Single(cells).WorldIndex;
        var emptyCorner = new[] { gap! };
        Assert.False(coverage.SharesAddress(emptyCorner, true, gap!.Index, gap.Index));
        Assert.True(coverage.SharesAddress(new[] { b }, true, b.Index, b.Index));
        Assert.True(grid.TryGetVoxel(1, 2, 1, out var above));
        Assert.False(coverage.SharesAddress(new[] { above! }, true, above!.Index, above.Index));
        Assert.True(coverage.CoversVoxel(b.WorldIndex));
        var replaced = b.WorldIndex;
        replaced.GridSpawnToken++;
        Assert.False(coverage.CoversVoxel(replaced));
        var foreign = b.WorldIndex;
        foreign.WorldSpawnToken++;
        Assert.False(coverage.CoversVoxel(foreign));
        Assert.False(coverage.TryFirstBox(coverage, grid.GridIndex, out _));
        Assert.True(coverage.SharedAddresses(coverage, world, cell, out var first));
        Assert.Equal(a.WorldIndex, first);

        var visits = new SwiftList<PartitionCandidate>();
        Assert.True(coverage.SharedAddresses(coverage, world, cell, out _, visits: visits));
        Assert.Equal(2, visits.Count);
        Assert.Equal(a.WorldIndex, visits[0].Address);
        Assert.Equal(b.WorldIndex, visits[1].Address);

        var point = new PartitionCoverage();
        point.Update(world, emptyCorner, cells);
        Assert.False(point.IntersectsInCell(coverage, world, cell));
        Assert.False(point.IntersectsInCell(point, world, cell, coverage));
        // Q=1 exists, but only at R=1.
        Assert.True(grid.TryGetVoxel(1, 1, 0, out var adjacent));
        point.Update(world, new[] { adjacent! }, cells);
        Assert.False(point.IntersectsInCell(coverage, world, cell));
        point.Update(world, new[] { b }, cells);
        Assert.True(point.IntersectsInCell(point, world, cell, coverage));

        coverage.Clear();
        Assert.False(coverage.CoversVoxel(a.WorldIndex));
        Assert.False(coverage.SharesAddress(new[] { b }, true, b.Index, b.Index));
        Assert.False(coverage.ContainsCell(cell));
        long before = GC.GetAllocatedBytesForCurrentThread();
        coverage.UpdateDenseHex(grid, cells, range);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0, allocated);
        Assert.True(coverage.CoversVoxel(a.WorldIndex));
    }

    [Theory]
    [InlineData(HexOrientation.PointyTop, 1, 4)]
    [InlineData(HexOrientation.FlatTop, 1, 4)]
    [InlineData(HexOrientation.PointyTop, 8, 16)]
    [InlineData(HexOrientation.FlatTop, 8, 16)]
    public void MovingSphere_MatchesResidentCentersAndFirstCellOrderAcrossOverlays(
        HexOrientation orientation, int subdivisions, int layersPerUnit)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var radius = Fixed64.FromFraction(1, subdivisions);
        var layer = Fixed64.FromFraction(1, layersPerUnit);
        var grid = AddGrid(context, orientation, radius, layer, new GridDimensions(2, 3, 2));
        Assert.True(grid.TryGetVoxel(4, 4, 4, out var voxel));
        var center = voxel!.WorldPosition;
        var body = Sphere(context, center);
        var world = context.World;
        Check(grid);
        Assert.True(body.Collider.PartitionCoordinates!.Count > 1);

        // Cross staggered rows and vertical scan boundaries, leave the grid and return.
        var offset = new Vector3d(radius, layer * 3, radius * Fixed64.Half);
        Move(center + offset);
        Check(grid);
        Move(grid.BoundsMin - Vector3d.One * 4);
        Check(grid);
        Assert.Empty(body.Collider.PartitionCoordinates!);
        Move(center);
        Check(grid);

        var overlay = new GridConfiguration(center - Vector3d.One, center + Vector3d.One);
        Assert.True(world.TryAddGrid(overlay, out var slot));
        context.RefreshQueryPartitions();
        Check(grid, world.ActiveGrids[slot]);
        Assert.Contains(body.Collider.PartitionCoordinates!, cell => cell.GridIndex == slot);
        Assert.True(world.TryRemoveGrid(slot));
        context.RefreshQueryPartitions();
        Check(grid);

        Move(center + offset);
        Move(center);
        long before = GC.GetAllocatedBytesForCurrentThread();
        Move(center + offset);
        Move(center);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0, allocated);
        Check(grid);

        void Move(Vector3d position)
        {
            body.ResetPosition(position);
            body.Collider.Simulate();
        }

        void Check(params VoxelGrid[] grids)
        {
            var collider = body.Collider;
            var trace = new SwiftList<Voxel>();
            GridTracer.Resident.GetCoveredVoxelsInto(world, collider.BoundsMin, collider.BoundsMax,
                trace, new GridTraceScratch(), Fixed64.Half);
            var addresses = new HashSet<WorldVoxelIndex>();
            var cells = new List<WorldScanCellIndex>();
            foreach (var resident in trace)
            {
                var owner = world.ActiveGrids[resident.GridIndex];
                var padding = Vector3d.One * GridTopologyMetricUtility.GetMaxCellEdge(owner);
                var bounds = FixedBoundBox.FromMinMax(collider.BoundsMin - padding, collider.BoundsMax + padding);
                if (!bounds.Contains(resident.WorldPosition))
                    continue;
                addresses.Add(resident.WorldIndex);
                Assert.True(owner.TryGetScanCell(resident.ScanCellKey, out var cell));
                if (!cells.Contains(cell!.WorldIndex))
                    cells.Add(cell.WorldIndex);
            }

            Assert.Equal<WorldScanCellIndex>(cells, collider.PartitionCoordinates!);
            foreach (var owner in grids)
                foreach (var resident in owner.EnumerateVoxels())
                    Assert.Equal(addresses.Contains(resident.WorldIndex), collider.CoversVoxel(resident.WorldIndex));
        }
    }

    [Theory]
    [InlineData(HexOrientation.PointyTop)]
    [InlineData(HexOrientation.FlatTop)]
    public void PairSpanningCells_PublishesOneContactPerStep(HexOrientation orientation)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var grid = AddGrid(context, orientation, Fixed64.One, Fixed64.One, new GridDimensions(1));
        Assert.True(grid.TryGetVoxel(4, 4, 4, out var voxel));
        var left = Sphere(context, voxel!.WorldPosition);
        var right = Sphere(context, left.Position3d + Vector3d.Right * Fixed64.Half);
        left.FreezeAxes = right.FreezeAxes = BodyFreezeAxes3D.PositionX;
        Assert.True(left.Collider.PartitionCoordinates!.Count > 1);
        int enters = 0, contacts = 0;
        left.Collider.OnContactEnter += _ => enters++;
        left.Collider.OnContact += other =>
        {
            Assert.Same(right, other);
            contacts++;
        };

        for (int i = 0; i < 2; i++)
        {
            context.Simulate();
            context.LateSimulate();
        }

        Assert.Equal(1, enters);
        Assert.Equal(2, contacts);
    }

    [Theory]
    [InlineData(HexOrientation.PointyTop, 2, 1)]
    [InlineData(HexOrientation.FlatTop, 2, 1)]
    [InlineData(HexOrientation.PointyTop, 3, 0)]
    [InlineData(HexOrientation.FlatTop, 3, 0)]
    public void DormantPair_RequiresThirdBodyAtSharedLayer(HexOrientation orientation, int above, int expected)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var grid = AddGrid(context, orientation, Fixed64.One, Fixed64.One, new GridDimensions(2, 8, 2));
        Assert.True(grid.TryGetVoxel(4, 3, 4, out var voxel));
        var center = voxel!.WorldPosition;
        var trigger = new LSSphereCollider { Radius = Fixed64.Half, IsTrigger = true };
        trigger.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(center, FixedQuaternion.Identity, Vector3d.One)));
        var dormant = Sphere(context, center, dormant: true);
        // The pair spans layers 2–4. Both observers occupy the same scan height,
        // but only the lower observer reaches layer 4.
        var observer = Sphere(context, center + new Vector3d(0, above, 0));
        observer.Collider.IgnoredCollisionLayers = PhysicsLayerMask.All;
        int enters = 0;
        trigger.OnTriggerEnter += other =>
        {
            Assert.Same(dormant.Collider, other);
            enters++;
        };

        context.Simulate();
        context.LateSimulate();

        Assert.Equal(expected, enters);
    }

    private static VoxelGrid AddGrid(GravitasWorldContext context, HexOrientation orientation,
        Fixed64 radius, Fixed64 layer, GridDimensions dimensions)
    {
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        var min = new Vector3d(-2, -2, -2);
        var planar = new Vector3d(22 * radius, 8 * layer, 12 * radius);
        var span = orientation == HexOrientation.PointyTop ? planar : new Vector3d(planar.Z, planar.Y, planar.X);
        var configuration = new GridConfiguration(min, min + span, new GridLayout(dimensions),
            GridTopologyKind.HexPrism, GridTopologyMetrics.Hex(radius, layer, orientation));
        Assert.True(context.World.TryAddGrid(configuration, out var slot));
        return context.World.ActiveGrids[slot];
    }

    private static SolidBody Sphere(GravitasWorldContext context, Vector3d position, bool dormant = false)
    {
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.Half })
        {
            Mass = dormant ? Fixed64.Zero : Fixed64.One
        };
        body.Initialize(position, FixedQuaternion.Identity);
        body.UseManualGrounding();
        return body;
    }
}
