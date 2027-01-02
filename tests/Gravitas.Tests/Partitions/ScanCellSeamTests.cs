using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using GridForge.Grids;
using GridForge.Grids.Storage;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

/// <summary>Checks physical continuity across differently grouped grids and sparse world lifetimes.</summary>
public sealed class ScanCellSeamTests
{
    [Fact]
    public void BoxQueries_RespectHolesWorldLifetimesAndClearedCoverage()
    {
        using var world = new GridWorld();
        using var other = new GridWorld();
        var configuration = new GridConfiguration(Vector3d.Zero, new Vector3d(4, 0, 0));
        Assert.True(world.TryAddGrid(configuration, out ushort slot));
        Assert.True(other.TryAddGrid(configuration, out ushort foreign));
        var run = new[] { At(world, slot, 1), At(world, slot, 2) };
        Assert.True(PartitionCoverage.IsCompleteBox(run, out var min, out var max));
        var cells = new SwiftList<ScanCell>();
        var collider = new LSSphereCollider();
        Assert.False(Shares());

        var coverage = collider.Coverage;
        coverage.Update(other, new[] { At(other, foreign, 1) }, cells);
        Assert.False(Shares());
        coverage.Update(world, new[] { At(world, slot, 0), At(world, slot, 3) }, cells);
        Assert.False(Shares());
        coverage.Update(world, new[] { At(world, slot, 0), run[1] }, cells);
        Assert.True(Shares());
        coverage.Update(world, run, cells);
        Assert.True(Shares());
        coverage.Clear();
        Assert.False(Shares());

        bool Shares() => collider.SharesAddress(run, true, min, max);

        static Voxel At(GridWorld source, ushort id, int x)
        {
            Assert.True(source.ActiveGrids[id].TryGetVoxel(new VoxelIndex(x, 0, 0), out var voxel));
            return voxel!;
        }
    }

    [Fact]
    public void FirstCornerCrossing_ReusesStorageAndDropsDepartedCells()
    {
        using var world = new GridWorld();
        var configuration = new GridConfiguration(Vector3d.Zero, new Vector3d(2, 0, 1),
            new GridLayout(new GridDimensions(1)));
        Assert.True(world.TryAddGrid(configuration, out var slot));
        Voxel a = At(0, 0), b = At(0, 1), c = At(1, 0), d = At(1, 1), e = At(2, 0);
        Voxel[] corner = { a, b, c, d };
        var cells = new SwiftList<ScanCell>();
        var coverage = new PartitionCoverage();
        coverage.Update(world, new[] { a }, cells);

        long before = System.GC.GetAllocatedBytesForCurrentThread();
        coverage.Update(world, corner, cells);
        long allocated = System.GC.GetAllocatedBytesForCurrentThread() - before;
        Assert.Equal(0, allocated);
        Assert.Equal(4, cells.Count);
        for (int i = 0; i < corner.Length; i++)
        {
            Assert.Equal(corner[i].ScanCellKey, cells[i].WorldIndex.CellKey);
            Assert.True(coverage.ContainsCell(cells[i].WorldIndex));
        }

        coverage.Update(world, new[] { a, b, c, d, e }, cells);
        Assert.Equal(5, cells.Count);
        WorldScanCellIndex first = cells[0].WorldIndex, last = cells[4].WorldIndex;
        Assert.True(coverage.ContainsCell(last));
        coverage.Update(world, new[] { b }, cells);
        Assert.False(coverage.ContainsCell(first));
        Assert.False(coverage.ContainsCell(last));
        Assert.True(coverage.ContainsCell(cells[0].WorldIndex));
        coverage.Clear();
        Assert.False(coverage.ContainsCell(cells[0].WorldIndex));

        Voxel At(int x, int z)
        {
            Assert.True(world.ActiveGrids[slot].TryGetVoxel(new VoxelIndex(x, 0, z), out var voxel));
            return voxel!;
        }
    }

    [Fact]
    public void Coverage_RejectsReusedCellKeysAcrossSparseEditsGridsAndWorlds()
    {
        using var world = new GridWorld();
        using var other = new GridWorld();
        var layout = new GridLayout(new GridDimensions(1), GridStorageKind.Sparse);
        var configuration = new GridConfiguration(Vector3d.Zero, Vector3d.Right, layout);
        VoxelIndex left = new(0, 0, 0), right = new(1, 0, 0);
        var residents = new[] { left, right };
        Assert.True(world.TryAddGrid(configuration, residents, out var slot));
        Assert.True(other.TryAddGrid(configuration, residents, out var foreign));
        var grid = world.ActiveGrids[slot];
        Assert.True(other.ActiveGrids[foreign].TryGetScanCell(left, out var foreignCell));
        Assert.True(grid.TryGetVoxel(left, out var a));
        Assert.True(grid.TryGetScanCell(right, out var original));
        var retired = original!.WorldIndex;
        Assert.True(grid.TryRemoveVoxel(right));
        Assert.True(grid.TryAddVoxel(right, out _));
        Assert.True(grid.TryGetVoxel(right, out var b));

        var coverage = new PartitionCoverage();
        var cells = new SwiftList<ScanCell>();
        coverage.Update(world, new[] { a!, b! }, cells);
        Assert.Equal(2, cells.Count);
        var first = cells[0].WorldIndex;
        var replacement = cells[1].WorldIndex;
        Assert.False(coverage.ContainsCell(foreignCell!.WorldIndex));
        CheckIdentities();
        coverage.Update(world, new[] { b!, a! }, cells);
        CheckIdentities();

        coverage.Update(world, new[] { a! }, cells);
        Assert.True(world.TryRemoveGrid(slot));
        Assert.True(world.TryAddGrid(configuration, residents, out var reused));
        Assert.Equal(slot, reused);
        Assert.True(world.ActiveGrids[reused].TryGetScanCell(left, out var current));
        Assert.False(coverage.ContainsCell(current!.WorldIndex));

        void CheckIdentities()
        {
            Assert.True(coverage.ContainsCell(first));
            Assert.True(coverage.ContainsCell(replacement));
            Assert.False(coverage.ContainsCell(retired));
        }
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void SharedFace_OneContactAndOneRayHitSurviveUnloadingEitherSide(bool anisotropic, bool removeLower)
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        GridWorld world = context.World;
        var lowerLayout = new GridLayout(anisotropic ? new GridDimensions(8, 3, 8) : new GridDimensions(1));
        var upperLayout = new GridLayout(anisotropic ? new GridDimensions(16, 4, 16) : new GridDimensions(8));
        Assert.True(world.TryAddGrid(new GridConfiguration(new(-4, -4, -8), new(4, 4, 0), lowerLayout), out var lower));
        Assert.True(world.TryAddGrid(new GridConfiguration(new(-4, -4, 1), new(4, 4, 9), upperLayout), out var upper));

        // Both spheres straddle the face at Z = 1/2. Freeze the contact normal
        // so the second step can verify continuity with exactly the same poses.
        var first = Sphere(context, Vector3d.Forward * Fixed64.Half);
        var second = Sphere(context, first.Position3d + Vector3d.Right);
        first.FreezeAxes = second.FreezeAxes = BodyFreezeAxes3D.PositionX;
        var notifications = new List<SolidBody>();
        first.Collider.OnContactEnter += notifications.Add;
        second.Collider.OnContactEnter += notifications.Add;
        int contacts = 0;
        first.Collider.OnContact += _ => contacts++;
        var hits = new SwiftList<Physics3DHit>();
        Assert.True(world.ActiveGrids[lower].TryGetScanCell(Vector3d.Zero, out var lowerCell));
        Assert.True(world.ActiveGrids[upper].TryGetScanCell(Vector3d.Forward, out var upperCell));
        WorldScanCellIndex bottom = lowerCell!.WorldIndex;
        WorldScanCellIndex top = upperCell!.WorldIndex;

        first.Sleep();
        AssertMembership(bottom, awake: false);
        AssertMembership(top, awake: false);
        CheckRay();
        first.Wake();
        AssertMembership(bottom, awake: true);
        AssertMembership(top, awake: true);
        Step(context);
        Assert.Equal(new[] { second, first }, notifications);
        Assert.Equal(1, contacts);

        first.Sleep();
        Assert.True(world.TryRemoveGrid(removeLower ? lower : upper));
        CheckRay();
        Assert.False(world.TryGetScanCell(removeLower ? bottom : top, out _));
        WorldScanCellIndex survivor = removeLower ? top : bottom;
        AssertMembership(survivor, awake: false);
        first.Wake();
        AssertMembership(survivor, awake: true);
        Step(context);
        Assert.Equal(2, contacts);
        Assert.Equal(new[] { second, first }, notifications);

        void AssertMembership(WorldScanCellIndex index, bool awake)
        {
            Assert.True(world.TryGetScanCell(index, out var cell));
            Assert.True(cell!.TryGetPartition(index, out PhysicsPartition? partition));
            Assert.Equal(2, partition!.DynamicObjectCount);
            Assert.Equal(awake, partition.ContainsAwakeDynamicObject(first.Collider.Id));
        }

        void CheckRay()
        {
            // The segment lies on the shared face and only cuts the first sphere.
            var start = new Vector3d(-Fixed64.Half, (Fixed64)(-3), Fixed64.Half);
            var end = new Vector3d(-Fixed64.Half, (Fixed64)3, Fixed64.Half);
            Assert.Equal(1, context.Query3D.RaycastAll(start, end, PhysicsLayerMask.All, hits));
            Assert.Same(first.Collider, hits[0].Collider);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void BorrowedSparseWorld_EndsProtectionOnResetOrDisposal(bool reset)
    {
        using var world = new GridWorld();
        var layout = new GridLayout(new GridDimensions(8, 3, 8), GridStorageKind.Sparse, sparseBlockSize: 2);
        var grid = new GridConfiguration(Vector3d.Zero, new Vector3d(7, 0, 0), layout);
        VoxelIndex covered = new(0, 0, 0), free = new(6, 0, 0);
        Assert.True(world.TryAddGrid(grid, new[] { covered, free }, out var slot));
        var resident = world.ActiveGrids[slot];
        using var context = GravitasWorldContext.Attach(world);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;
        var actor = Sphere(context, Vector3d.Zero);
        var wall = new LSSphereCollider { Radius = Fixed64.One, IsTrigger = true };
        wall.InitializeWithNoBody(new TestMatterAgent(context));
        Step(context);
        actor.Sleep();

        Assert.True(resident.TryGetScanCell(covered, out var cell));
        var original = cell!.WorldIndex;
        Assert.True(resident.TryRemoveVoxel(free));
        Assert.False(resident.TryRemoveVoxel(covered));
        wall.Deactivate();
        Assert.False(resident.TryRemoveVoxel(covered));

        if (reset)
            context.Reset();
        else
            context.Dispose();

        Assert.True(resident.TryRemoveVoxel(covered));
        Assert.True(resident.TryAddVoxel(covered, out _));
        Assert.False(world.TryGetScanCell(original, out _));
        Assert.True(resident.TryGetScanCell(covered, out var replacement));
        Assert.False(replacement!.IsPartitioned);
    }

    [Fact]
    public void RetiredAndForeignAddressesCannotResolveNewRolesAtTheSameSlot()
    {
        using var context = GravitasWorldContext.CreateOwned();
        using var other = GravitasWorldContext.CreateOwned();
        var configuration = new GridConfiguration(Vector3d.Zero, Vector3d.Right);
        Assert.True(context.World.TryAddGrid(configuration, out var slot));
        var body = Sphere(context, Vector3d.Zero);
        Assert.True(context.World.ActiveGrids[slot].TryGetVoxel(Vector3d.Zero, out var voxel));
        var address = voxel!.WorldIndex;
        Assert.True(body.Collider.CoversVoxel(address));
        var foreign = address;
        foreign.WorldSpawnToken = other.World.SpawnToken;
        Assert.False(body.Collider.CoversVoxel(foreign));
        Assert.False(HasWakeSource(foreign));
        var missing = address;
        missing.VoxelIndex = new VoxelIndex(2, 0, 0);
        Assert.False(HasWakeSource(missing));
        Assert.True(HasWakeSource(address));
        Assert.True(new PartitionCandidate(address, int.MaxValue, 1, false).IsSpatialAwake(context));
        Assert.False(PartitionCandidate.IsPlanarAwake(context.World, address));
        Assert.True(context.World.TryRemoveGrid(slot));
        Assert.False(HasWakeSource(address));
        Assert.True(context.World.TryAddGrid(configuration, out _));
        context.RefreshQueryPartitions();
        Assert.False(HasWakeSource(address));
        Assert.False(body.Collider.CoversVoxel(address));
        Assert.False(new LSSphereCollider().CoversVoxel(address));
        Assert.False(new LSCircleCollider2D(Fixed64.Half).CoversVoxel(address));

        bool HasWakeSource(WorldVoxelIndex index) =>
            new PartitionCandidate(index, body.Collider.Id, 1, false).IsSpatialAwake(context);
    }

    [Fact]
    public void SharedAddresses_RequireActualMembersOfTheSameRegionIncludingTheWakeSource()
    {
        using var world = new GridWorld();
        var grid = new GridConfiguration(Vector3d.Zero, new Vector3d(20, 0, 0),
            new GridLayout(new GridDimensions(16)));
        Assert.True(world.TryAddGrid(grid, out var slot));
        var cells = new SwiftList<ScanCell>();
        var left = Footprint(0, 3, 8, 20);
        var right = Footprint(1, 3, 7, 8, 20);
        var sleeping = Footprint(2, 4, 6, 20);
        var awake = Footprint(1, 3, 5, 20);
        var outside = Footprint(20);
        var region = At(0).ScanCellKey;
        Assert.True(world.ActiveGrids[slot].TryGetScanCell(region, out var cell));
        var index = cell!.WorldIndex;
        Assert.False(outside.IntersectsInCell(left, world, index));
        Assert.False(left.IntersectsInCell(outside, world, index));
        Assert.False(left.IntersectsInCell(right, world, index, outside));
        Assert.False(left.IntersectsInCell(right, world, index, sleeping));
        Assert.True(left.IntersectsInCell(right, world, index, awake));
        var visits = new SwiftList<PartitionCandidate>();
        Assert.True(right.SharedAddresses(left, world, index, out var first, visits: visits,
            pair: new PartitionCandidate(default, 1, 2, false)));
        Assert.Equal(At(3).WorldIndex, first);
        Assert.Equal(2, visits.Count);
        Assert.True(left.IntersectsInCell(right, world, index));
        Assert.Contains(visits, visit => visit.Address == At(8).WorldIndex);

        PartitionCoverage Footprint(params int[] positions)
        {
            var coverage = new PartitionCoverage();
            coverage.Update(world, System.Array.ConvertAll(positions, At), cells);
            return coverage;
        }

        Voxel At(int x)
        {
            Assert.True(world.ActiveGrids[slot].TryGetVoxel(new VoxelIndex(x, 0, 0), out var result));
            return result!;
        }
    }

    private static SolidBody Sphere(GravitasWorldContext context, Vector3d position)
    {
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.One })
        {
            Mass = Fixed64.One
        };
        body.Initialize(position, FixedQuaternion.Identity);
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
