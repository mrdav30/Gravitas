using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed partial class Physics3DSupportQueryTests
{
    private static readonly PhysicsQueryBudget Ample = new(8192, 8192, ulong.MaxValue);

    [Fact]
    public void RegisteredSourceAndRetiredPartitionIdsCannotSupplySupport()
    {
        using var context = CreateContext();
        var source = new LSCuboidCollider { Size = FloorSize };
        Register(context, source, FloorCenter);
        var request = new Physics3DSupportQuery(source, Start, Fixed64.Half, Vector3d.Up,
            (Fixed64)3, Fixed64.Half, PhysicsLayerMask.All);
        Assert.True(context.World.ActiveGrids[0].TryGetScanCell(FloorCenter, out var cell));
        Assert.True(cell!.TryGetPartition(cell.WorldIndex, out PhysicsPartition? partition));
        partition!.AddStaticObject(int.MaxValue);
        try
        {
            Miss(context, request);
        }
        finally
        {
            partition.RemoveStaticObject(int.MaxValue);
        }
    }

    [Fact]
    public void IncompleteSearchDiscardsPartialSupportAndReleasesScratch()
    {
        using var context = CreateContext();
        var request = Request(Source(context));
        var floor = new LSCuboidCollider { Size = FloorSize };
        Register(context, floor, Vector3d.Up);
        Register(context, new LSCuboidCollider { Size = FloorSize }, FloorCenter);
        Step(context);

        var scratch = new PhysicsQueryScratch(512, 2);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed,
            context.Query3D.QuerySupport(request, Ample, scratch, out var expected, out var used));
        Assert.Same(floor, expected!.Value.Hit.Collider);
        var exact = new PhysicsQueryBudget(used.Discovery, used.Candidates, used.Geometry);
        var certification = Fail(new(used.Discovery - 1, used.Candidates, used.Geometry));
        Assert.Equal(used.Geometry, certification.Geometry);
        Fail(new(used.Discovery, used.Candidates - 1, used.Geometry));
        var partial = Fail(new(used.Discovery, used.Candidates, used.Geometry - 1));
        Assert.True(partial.Geometry > 0 && partial.Geometry < used.Geometry);
        Fail(default);
        Fail(exact, new PhysicsQueryScratch(0, 2));
        Fail(exact, new PhysicsQueryScratch(512, 1));

        Assert.Equal(PhysicsQueryExecutionStatus.Completed,
            context.Query3D.QuerySupport(request, exact, scratch, out var replay, out var work));
        Assert.Equal(expected, replay);
        Assert.Equal(used, work);

        PhysicsQueryWork Fail(PhysicsQueryBudget budget, PhysicsQueryScratch? limited = null)
        {
            Assert.Equal(limited == null ? PhysicsQueryExecutionStatus.WorkBudgetExceeded
                    : PhysicsQueryExecutionStatus.ScratchCapacityExceeded,
                context.Query3D.QuerySupport(request, budget, limited ?? scratch, out var hit, out var charged));
            Assert.Null(hit);
            return charged;
        }
    }

    [Fact]
    public void MeshNeedsTriangleStorageAndDoesNotOverwriteSynchronousCounters()
    {
        using var context = CreateContext();
        var request = Request(Source(context));
        var mesh = MeshTestFixtures.CreateConvexQuadFloor(MeshColliderMode.Concave);
        Register(context, mesh, Vector3d.Zero);
        Assert.Equal(Physics3DSupportQueryStatus.Found, context.Query3D.QuerySupport(request, out var expected));
        int triangles = context.Query3D.LastMeshTriangleCandidateCount;
        Assert.True(triangles > 0);
        var insufficient = new PhysicsQueryScratch(512, 1, mesh.Mesh.TriangleCount - 1);
        Assert.Equal(PhysicsQueryExecutionStatus.ScratchCapacityExceeded,
            context.Query3D.QuerySupport(request, Ample, insufficient, out var hit, out _));
        Assert.Null(hit);
        var scratch = new PhysicsQueryScratch(512, 1, mesh.Mesh.TriangleCount);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed,
            context.Query3D.QuerySupport(request, Ample, scratch, out hit, out var work));
        Assert.Equal(expected, hit!.Value);
        Assert.Equal(triangles, context.Query3D.LastMeshTriangleCandidateCount);
        var shortBudget = new PhysicsQueryBudget(work.Discovery, work.Candidates, work.Geometry - 1);
        Assert.Equal(PhysicsQueryExecutionStatus.WorkBudgetExceeded,
            context.Query3D.QuerySupport(request, shortBudget, scratch, out hit, out _));
        Assert.Null(hit);
    }

    [Fact]
    public void OnlyPhysicalCandidatesNeedIdStorage()
    {
        using var context = CreateContext();
        var request = Request(Source(context));
        Register(context, new LSSphereCollider { IsTrigger = true, Radius = Fixed64.Half }, Vector3d.Up);
        var actor = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.Half })
            { Mass = Fixed64.One };
        actor.Initialize(Vector3d.Up, FixedQuaternion.Identity);
        var floor = new LSCuboidCollider { Size = FloorSize };
        Register(context, floor, FloorCenter);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, context.Query3D.QuerySupport(
            request, Ample, new PhysicsQueryScratch(512, 1), out var hit, out _));
        Assert.Same(floor, hit!.Value.Hit.Collider);
    }

    [Theory]
    [InlineData(PhysicsRuntimeMode.TwoD)]
    [InlineData(PhysicsRuntimeMode.Both)]
    [InlineData(PhysicsRuntimeMode.Mixed)]
    public void SynchronousProbeUsesNativeIndexButBoundedRequiresPure3D(PhysicsRuntimeMode mode)
    {
        using var context = CreateContext();
        context.Settings.RuntimeMode = mode;
        var request = Request(Source(context));
        Register(context, new LSCuboidCollider { Size = FloorSize }, FloorCenter);
        Assert.Equal(Physics3DSupportQueryStatus.Found, context.Query3D.QuerySupport(request, out _));
        Assert.Equal(PhysicsQueryExecutionStatus.UnsupportedRuntimeMode, context.Query3D.QuerySupport(
            request, Ample, new PhysicsQueryScratch(512, 2), out var hit, out var work));
        Assert.Null(hit);
        Assert.Equal(default, work);
    }

    [Fact]
    public void SamplingWaitsForCompleteStepAndBoundedWaitsForTopologyReconciliation()
    {
        using var context = CreateContext();
        var request = Request(Source(context));
        var scratch = new PhysicsQueryScratch(512, 2);
        Assert.Throws<ArgumentNullException>(() => context.Query3D.QuerySupport(request, Ample, null!, out _, out _));
        scratch.Borrow();
        try
        {
            Assert.Throws<InvalidOperationException>(() => context.Query3D.QuerySupport(request, Ample, scratch, out _, out _));
        }
        finally
        {
            scratch.Release(0);
        }
        context.Simulate();
        Assert.Equal(Physics3DSupportQueryStatus.WorldNotReady, context.Query3D.QuerySupport(request, out _));
        WaitForView();
        context.LateSimulate();
        ulong sequence = context.ObservedGridChangeSequence;
        Assert.True(context.World.TryAddGrid(
            new GridConfiguration(new Vector3d(8, 8, 8), new Vector3d(12, 12, 12)), out _));
        WaitForView();
        Miss(context, request);
        var meter = new PhysicsQueryMeter(Ample);
        Assert.Equal(PhysicsQueryExecutionStatus.Stale, PhysicsQueryScratch.CheckView(context, sequence, ref meter));

        void WaitForView()
        {
            Assert.Equal(PhysicsQueryExecutionStatus.WorldNotReady,
                context.Query3D.QuerySupport(request, Ample, scratch, out var hit, out var work));
            Assert.Null(hit);
            Assert.Equal(default, work);
        }
    }

    [Fact]
    public void OverflowInEndpointOrRadiusPaddingIsNotACompletedMiss()
    {
        using var context = CreateContext();
        var source = Source(context);
        foreach (var axis in new[] { Vector3d.Right, Vector3d.Up, Vector3d.Forward })
        {
            Reject(axis * Fixed64.MaxValue, -axis);
            Reject(axis * Fixed64.MaxValue, axis);
            Reject(axis * Fixed64.MinValue, -axis);
        }

        void Reject(Vector3d center, Vector3d up)
        {
            var request = new Physics3DSupportQuery(source.Collider, center, Fixed64.Half, up,
                Fixed64.One, Fixed64.Half, PhysicsLayerMask.All);
            Assert.Equal(Physics3DSupportQueryStatus.Unrepresentable, context.Query3D.QuerySupport(request, out _));
            Assert.Equal(PhysicsQueryExecutionStatus.Unrepresentable, context.Query3D.QuerySupport(
                request, Ample, new PhysicsQueryScratch(512, 2), out var hit, out var work));
            Assert.Null(hit);
            Assert.Equal(default, work);
        }
    }
}
