using FixedMathSharp;
using FluentAssertions;
using Gravitas.CollisionHandling;
using SwiftCollections;
using SwiftCollections.Query;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class DynamicCcdCandidateIndexTests
{
    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void Query2D_FirstUseAndClearReuse_ShouldNotAllocateWhenResultsFit(bool allHits, bool grow)
    {
        const int count = 64;
        DynamicCcdPlanarBounds query = allHits
            ? new DynamicCcdPlanarBounds(-Fixed64.One, -Fixed64.One, (Fixed64)(count * 8), Fixed64.One)
            : CreatePlanarBounds((Fixed64)(31 * 8), Fixed64.Zero);
        int resultCapacity = allHits ? count : 1;
        var warmIndex = new DynamicCcdCandidateIndex2D(1);
        var warmResults = new SwiftList<int>(count);
        for (int i = count - 1; i >= 0; i--)
            warmIndex.AddOrUpdate(i, CreatePlanarBounds((Fixed64)(i * 8), Fixed64.Zero));
        // Warm sorting and query machinery on another owner; the measured index remains unqueried.
        warmIndex.Query(new DynamicCcdPlanarBounds(-Fixed64.One, -Fixed64.One,
            (Fixed64)(count * 8), Fixed64.One), warmResults);
        warmIndex.Query(query, warmResults);
        _ = System.GC.GetAllocatedBytesForCurrentThread();

        var index = new DynamicCcdCandidateIndex2D(grow ? 1 : count);
        var results = new SwiftList<int>(resultCapacity);
        for (int generation = 0; generation < 2; generation++)
        {
            int idOffset = generation * 1000;
            for (int i = count - 1; i >= 0; i--)
                index.AddOrUpdate(idOffset + i, CreatePlanarBounds((Fixed64)(i * 8), Fixed64.Zero));

            long before = System.GC.GetAllocatedBytesForCurrentThread();
            index.Query(query, results);
            long allocated = System.GC.GetAllocatedBytesForCurrentThread() - before;

            allocated.Should().Be(0);
            results.Count.Should().Be(resultCapacity);
            for (int i = 0; i < results.Count; i++)
                results[i].Should().Be(idOffset + (allHits ? i : 31));
            index.Clear();
        }
    }

    [Fact]
    public void PlanarFrame_FirstQueryAndRebuild_ShouldUseOnlyReservedStorage()
    {
        const int count = 257;
        var whole = new DynamicCcdPlanarBounds(Fixed64.MinValue, Fixed64.MinValue, Fixed64.MaxValue, Fixed64.MaxValue);
        var hits = new SwiftList<int>(count);
        var warm = new PlanarCcdFrameIndex();
        Fill(warm);
        warm.Query(whole, hits);
        _ = System.GC.GetAllocatedBytesForCurrentThread();

        var frame = new PlanarCcdFrameIndex();
        for (int generation = 0; generation < 2; generation++)
        {
            frame.Clear();
            Fill(frame);
            long before = System.GC.GetAllocatedBytesForCurrentThread();
            frame.Query(whole, hits);
            long allocated = System.GC.GetAllocatedBytesForCurrentThread() - before;
            allocated.Should().Be(0);
            hits.Count.Should().Be(count);
            hits[0].Should().Be(count - 1);
            hits[count - 1].Should().Be(0);
        }

        static void Fill(PlanarCcdFrameIndex index)
        {
            for (int i = 0; i < count; i++)
                index.Add(i, CreatePlanarBounds((Fixed64)(count - i), Fixed64.Zero));
        }
    }

    [Fact]
    public void PlanarFrame_ShouldRefreshMatchesWhenGrowingAndReturningToOneGroup()
    {
        var frame = new PlanarCcdFrameIndex();
        var hits = new SwiftList<int>(17);
        var near = CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero);
        var far = CreatePlanarBounds((Fixed64)16, Fixed64.Zero);
        for (int i = 0; i < 16; i++)
            frame.Add(i, near);
        frame.Query(far, hits);
        hits.Should().BeEmpty();

        frame.Add(16, far);
        frame.Query(far, hits);
        hits.Should().Equal(16);

        frame.Clear();
        frame.Add(7, near);
        frame.Query(near, hits);
        hits.Should().Equal(7);
        frame.Query(far, hits);
        hits.Should().BeEmpty();
    }

    [Fact]
    public void PlanarFrame_RepeatedAdmissionAfterQuery_ShouldReplaceTheOldPath()
    {
        var frame = new PlanarCcdFrameIndex();
        var hits = new SwiftList<int>(2);
        var first = CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero);
        var next = CreatePlanarBounds((Fixed64)16, Fixed64.Zero);
        frame.Add(8, first);
        frame.Add(3, next);
        frame.Query(first, hits);
        hits.Should().Equal(8);

        // A grounding callback can prepare the frame before the outer pass resumes.
        frame.Add(8, next);
        frame.Count.Should().Be(2);
        frame.Query(first, hits);
        hits.Should().BeEmpty();
        frame.Query(next, hits);
        hits.Should().Equal(3, 8);
    }

    [Fact]
    public void PlanarFrame_ShouldSkipSeparatedGroupsAndRebuildAfterReadmission()
    {
        var frame = new PlanarCcdFrameIndex();
        var hits = new SwiftList<int>(97);
        var query = new DynamicCcdPlanarBounds(Fixed64.Zero, Fixed64.Zero, (Fixed64)96, Fixed64.Zero);

        // The first group and the partial last group touch opposite ends.
        // All intervening paths overlap on X but miss by one raw unit on Z.
        for (int id = 96; id >= 0; id--)
        {
            Fixed64 z = id == 0 || id == 96 ? Fixed64.Zero : Fixed64.MinIncrement;
            frame.Add(id, new DynamicCcdPlanarBounds((Fixed64)id, z, (Fixed64)id, Fixed64.One));
        }

        frame.Query(query, hits);
        hits.Should().Equal(0, 96);

        // Move the first path past the last and admit a previously skipped path.
        frame.Add(0, new DynamicCcdPlanarBounds((Fixed64)97, Fixed64.Zero, (Fixed64)98, Fixed64.One));
        frame.Add(64, new DynamicCcdPlanarBounds((Fixed64)64, -Fixed64.One, (Fixed64)64, Fixed64.Zero));
        frame.Query(query, hits);
        hits.Should().Equal(64, 96);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarFrame_ShouldReturnOnlyTouchingPathsInCanonicalOrder(bool clusteredX)
    {
        const int count = 131;
        var frame = new PlanarCcdFrameIndex();
        var hits = new SwiftList<int>(count);
        frame.Query(default, hits);
        hits.Should().BeEmpty();

        // Permute registration. Equal coordinates must break ties by ID.
        for (int i = 0; i < count; i++)
        {
            int id = i * 37 % count;
            Fixed64 offset = (Fixed64)(id / 2);
            frame.Add(id, clusteredX
                ? new DynamicCcdPlanarBounds(-Fixed64.One, offset, Fixed64.One, offset + Fixed64.One)
                : new DynamicCcdPlanarBounds(offset, -Fixed64.One, offset + Fixed64.One, Fixed64.One));
        }

        var whole = new DynamicCcdPlanarBounds(Fixed64.MinValue, Fixed64.MinValue, Fixed64.MaxValue, Fixed64.MaxValue);
        frame.Query(whole, hits);
        hits.Count.Should().Be(count);
        for (int i = 0; i < count; i++)
            hits[i].Should().Be(i);

        for (int edge = 1; edge < count / 2; edge++)
        {
            Fixed64 x = clusteredX ? Fixed64.Zero : (Fixed64)edge;
            Fixed64 z = clusteredX ? (Fixed64)edge : Fixed64.Zero;
            frame.Query(new DynamicCcdPlanarBounds(x, z, x, z), hits);
            hits.Should().Equal(2 * edge - 2, 2 * edge - 1, 2 * edge, 2 * edge + 1);
        }
    }

    [Fact]
    public void Query_ShouldIncludeTargetsWhoseSweptBoundsOverlapAfterMovement()
    {
        var index = new DynamicCcdCandidateIndex(4);
        index.Add(
            dynamicId: 7,
            DynamicCcdCandidateIndex.CreateSweptSphereBounds(
                new Vector3d((Fixed64)5, Fixed64.Zero, Fixed64.Zero),
                -Vector3d.Right * (Fixed64)5,
                Fixed64.Half));
        index.Add(
            dynamicId: 11,
            DynamicCcdCandidateIndex.CreateSweptSphereBounds(
                new Vector3d((Fixed64)5, Fixed64.Zero, (Fixed64)16),
                -Vector3d.Right * (Fixed64)5,
                Fixed64.Half));
        index.Sort();

        var results = new SwiftList<int>(4);
        index.Query(
            DynamicCcdCandidateIndex.CreateSweptSphereBounds(
                new Vector3d((Fixed64)(-5), Fixed64.Zero, Fixed64.Zero),
                Vector3d.Right * (Fixed64)5,
                Fixed64.Half),
            results);

        results.Count.Should().Be(1);
        results[0].Should().Be(7);
    }

    [Fact]
    public void Query_ShouldUseStableBoundsThenDynamicIdOrdering()
    {
        var index = new DynamicCcdCandidateIndex(4);
        index.Add(30, CreateBounds(Fixed64.One, Fixed64.Zero));
        index.Add(10, CreateBounds(Fixed64.One, Fixed64.Zero));
        index.Add(20, CreateBounds(-Fixed64.One, Fixed64.Zero));
        index.Sort();

        var results = new SwiftList<int>(4);
        index.Query(new FixedBoundVolume(new Vector3d((Fixed64)(-4), -Fixed64.One, -Fixed64.One), new Vector3d((Fixed64)4, Fixed64.One, Fixed64.One)), results);

        results.Count.Should().Be(3);
        results[0].Should().Be(20);
        results[1].Should().Be(10);
        results[2].Should().Be(30);
    }

    [Fact]
    public void Query_ShouldUseFullBoundsTupleOrdering()
    {
        var index = new DynamicCcdCandidateIndex(8);
        index.Add(70, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero), new Vector3d(Fixed64.One, Fixed64.One, Fixed64.One)));
        index.Add(60, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero), new Vector3d(Fixed64.One, Fixed64.One, (Fixed64)2)));
        index.Add(50, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero), new Vector3d(Fixed64.One, (Fixed64)2, Fixed64.One)));
        index.Add(40, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Zero), new Vector3d((Fixed64)2, Fixed64.One, Fixed64.One)));
        index.Add(30, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Half), new Vector3d(Fixed64.One, Fixed64.One, Fixed64.One)));
        index.Add(20, new FixedBoundVolume(new Vector3d(Fixed64.Zero, Fixed64.Half, Fixed64.Zero), new Vector3d(Fixed64.One, Fixed64.One, Fixed64.One)));
        index.Add(10, new FixedBoundVolume(new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero), new Vector3d(Fixed64.One, Fixed64.One, Fixed64.One)));
        index.Sort();

        var results = new SwiftList<int>(8);
        index.Query(
            new FixedBoundVolume(
                new Vector3d(-Fixed64.One, -Fixed64.One, -Fixed64.One),
                new Vector3d((Fixed64)3, (Fixed64)3, (Fixed64)3)),
            results);

        results.Should().Equal(10, 70, 60, 50, 40, 30, 20);
    }

    [Fact]
    public void Query2D_ShouldIncludeTargetsWhoseSweptBoundsOverlapAfterMovement()
    {
        var index = new DynamicCcdCandidateIndex2D(4);
        index.AddOrUpdate(
            dynamicId: 7,
            DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
                new Vector2d((Fixed64)5, Fixed64.Zero),
                -Vector2d.Right * (Fixed64)5,
                Fixed64.Half));
        index.AddOrUpdate(
            dynamicId: 11,
            DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
                new Vector2d((Fixed64)5, (Fixed64)16),
                -Vector2d.Right * (Fixed64)5,
                Fixed64.Half));

        var results = new SwiftList<int>(4);
        index.Query(
            DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
                new Vector2d((Fixed64)(-5), Fixed64.Zero),
                Vector2d.Right * (Fixed64)5,
                Fixed64.Half),
            results);

        results.Count.Should().Be(1);
        results[0].Should().Be(7);
    }

    [Fact]
    public void Query2D_ShouldUseStableBoundsThenDynamicIdOrdering()
    {
        var index = new DynamicCcdCandidateIndex2D(4);
        index.AddOrUpdate(30, CreatePlanarBounds(Fixed64.One, Fixed64.Zero));
        index.AddOrUpdate(10, CreatePlanarBounds(Fixed64.One, Fixed64.Zero));
        index.AddOrUpdate(20, CreatePlanarBounds(-Fixed64.One, Fixed64.Zero));

        var results = new SwiftList<int>(4);
        index.Query(new DynamicCcdPlanarBounds((Fixed64)(-4), -Fixed64.One, (Fixed64)4, Fixed64.One), results);

        results.Count.Should().Be(3);
        results[0].Should().Be(20);
        results[1].Should().Be(10);
        results[2].Should().Be(30);
    }

    [Fact]
    public void Query2D_ShouldUseFullBoundsTupleOrdering()
    {
        var index = new DynamicCcdCandidateIndex2D(6);
        index.AddOrUpdate(50, new DynamicCcdPlanarBounds(Fixed64.Zero, Fixed64.Zero, Fixed64.One, Fixed64.One));
        index.AddOrUpdate(40, new DynamicCcdPlanarBounds(Fixed64.Zero, Fixed64.Zero, Fixed64.One, (Fixed64)2));
        index.AddOrUpdate(30, new DynamicCcdPlanarBounds(Fixed64.Zero, Fixed64.Zero, (Fixed64)2, Fixed64.One));
        index.AddOrUpdate(20, new DynamicCcdPlanarBounds(Fixed64.Zero, Fixed64.Half, Fixed64.One, Fixed64.One));
        index.AddOrUpdate(10, new DynamicCcdPlanarBounds(-Fixed64.Half, Fixed64.Zero, Fixed64.One, Fixed64.One));

        var results = new SwiftList<int>(6);
        index.Query(
            new DynamicCcdPlanarBounds(-Fixed64.One, -Fixed64.One, (Fixed64)3, (Fixed64)3),
            results);

        results.Should().Equal(10, 50, 40, 30, 20);
    }

    [Fact]
    public void Query3D_InterleavedImpacts_ShouldPreserveTiesAndRefreshByIdentity()
    {
        const int count = 64;
        var index = new DynamicCcdCandidateIndex(count, supportsUpdates: true);
        var results = new SwiftList<int>(count);
        var lane = CreateBounds(Fixed64.Zero, Fixed64.Zero);
        var other = CreateBounds(Fixed64.Two, Fixed64.Zero);
        for (int id = count; id > 0; id--)
        {
            index.AddOrUpdate(id, lane);
            index.Query(lane, results);
            results.Count.Should().Be(count - id + 1);
            results[0].Should().Be(id);
        }

        index.AddOrUpdate(32, other);
        index.Query(other, results);
        results.Should().Equal(32);
        index.Remove(1).Should().BeTrue();
        index.AddOrUpdate(32, lane);
        index.Query(lane, results);
        results.Should().Equal(System.Linq.Enumerable.Range(2, count - 1));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Query3D_AfterSuccessiveInsertions_ShouldFindAnIdShiftedByAnEarlierSort(bool remove)
    {
        var index = new DynamicCcdCandidateIndex(3, supportsUpdates: true);
        var results = new SwiftList<int>();
        var lane = CreateBounds(Fixed64.Zero, Fixed64.Zero);
        var other = CreateBounds(Fixed64.Two, Fixed64.Zero);
        index.AddOrUpdate(10, lane);
        index.AddOrUpdate(30, lane);
        index.AddOrUpdate(50, lane);
        index.Query(lane, results);
        results.Should().Equal(10, 30, 50);

        // The second insertion only shifts 50. The first also moved 10.
        index.AddOrUpdate(5, lane);
        index.Query(lane, results);
        results.Should().Equal(5, 10, 30, 50);
        index.AddOrUpdate(40, lane);
        index.Query(lane, results);
        results.Should().Equal(5, 10, 30, 40, 50);
        index.Remove(99).Should().BeFalse();

        if (remove)
            index.Remove(10).Should().BeTrue();
        else
            index.AddOrUpdate(10, other);

        index.Query(lane, results);
        results.Should().Equal(5, 30, 40, 50);
        index.Query(other, results);
        if (remove)
            results.Should().BeEmpty();
        else
            results.Should().Equal(10);
    }

    [Fact]
    public void Query3D_AppendedImpactPair_ShouldPreserveOrderAndShiftedIdentities()
    {
        var index = new DynamicCcdCandidateIndex(8, supportsUpdates: true);
        var results = new SwiftList<int>(8);
        var lane = CreateBounds(Fixed64.Zero, Fixed64.Zero);
        var other = CreateBounds(Fixed64.Two, Fixed64.Zero);
        index.AddOrUpdate(30, lane);
        index.AddOrUpdate(10, lane);
        index.AddOrUpdate(50, lane);
        index.Sort();

        index.AddOrUpdate(40, lane);
        index.AddOrUpdate(5, lane);
        index.Query(lane, results);
        results.Should().Equal(5, 10, 30, 40, 50);

        index.AddOrUpdate(30, other);
        index.Remove(40).Should().BeTrue();
        index.Query(lane, results);
        results.Should().Equal(5, 10, 50);
        index.Query(other, results);
        results.Should().Equal(30);

        index.AddOrUpdate(60, lane);
        index.AddOrUpdate(20, lane);
        index.AddOrUpdate(15, lane);
        index.Query(lane, results);
        results.Should().Equal(5, 10, 15, 20, 50, 60);
    }

    [Fact]
    public void Query3D_ShouldRetainEqualEntriesWhenCombiningBounds()
    {
        var index = new DynamicCcdCandidateIndex(4);
        var results = new SwiftList<int>(4);
        var lane = CreateBounds(Fixed64.Zero, Fixed64.Zero);
        index.Add(1, lane);
        index.Add(2, lane);
        index.Sort();

        index.Add(1, lane);
        index.Query(lane, results);
        results.Should().Equal(1, 1, 2);
    }

    [Fact]
    public void AddOrUpdate_ShouldPreserveIdentityAcrossOrderedAndCrossingUpdates()
    {
        var index3D = new DynamicCcdCandidateIndex(2, supportsUpdates: true);
        index3D.Add(7, CreateBounds(Fixed64.Zero, Fixed64.Zero));
        index3D.Add(9, CreateBounds((Fixed64)4, Fixed64.Zero));
        index3D.Sort();
        var results3D = new SwiftList<int>(2);
        index3D.AddOrUpdate(7, CreateBounds(Fixed64.One, Fixed64.Zero));
        index3D.Query(CreateBounds(Fixed64.One, Fixed64.Zero), results3D);
        results3D.Should().Equal(7);
        index3D.AddOrUpdate(7, CreateBounds((Fixed64)8, Fixed64.Zero));
        index3D.Query(CreateBounds((Fixed64)8, Fixed64.Zero), results3D);
        results3D.Should().Equal(7);
        index3D.AddOrUpdate(
            7,
            new FixedBoundVolume(
                new Vector3d((Fixed64)6, -Fixed64.Half, -Fixed64.Half),
                new Vector3d((Fixed64)10, Fixed64.Half, Fixed64.Half)));
        index3D.Query(CreateBounds((Fixed64)8, Fixed64.Zero), results3D);
        results3D.Should().Equal(7);
        index3D.AddOrUpdate(7, CreateBounds(Fixed64.One, Fixed64.Zero));
        index3D.Query(CreateBounds(Fixed64.One, Fixed64.Zero), results3D);

        var index2D = new DynamicCcdCandidateIndex2D(2);
        index2D.AddOrUpdate(11, CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero));
        index2D.AddOrUpdate(13, CreatePlanarBounds((Fixed64)4, Fixed64.Zero));
        var results2D = new SwiftList<int>(2);
        index2D.AddOrUpdate(11, CreatePlanarBounds(Fixed64.One, Fixed64.Zero));
        index2D.Query(CreatePlanarBounds(Fixed64.One, Fixed64.Zero), results2D);
        results2D.Should().Equal(11);
        index2D.AddOrUpdate(11, CreatePlanarBounds((Fixed64)8, Fixed64.Zero));
        index2D.Query(CreatePlanarBounds((Fixed64)8, Fixed64.Zero), results2D);
        results2D.Should().Equal(11);
        index2D.AddOrUpdate(
            11,
            new DynamicCcdPlanarBounds((Fixed64)6, -Fixed64.Half, (Fixed64)10, Fixed64.Half));
        index2D.Query(CreatePlanarBounds((Fixed64)8, Fixed64.Zero), results2D);
        results2D.Should().Equal(11);
        index2D.AddOrUpdate(11, CreatePlanarBounds(Fixed64.One, Fixed64.Zero));
        index2D.Query(CreatePlanarBounds(Fixed64.One, Fixed64.Zero), results2D);

        index3D.Count.Should().Be(2);
        results3D.Should().Equal(7);
        index2D.Count.Should().Be(2);
        results2D.Should().Equal(11);
    }

    [Fact]
    public void Remove_ShouldRepairMovedEntryIndicesAndRejectUnavailableIdentity()
    {
        var index3D = new DynamicCcdCandidateIndex(3, supportsUpdates: true);
        index3D.Add(1, CreateBounds(Fixed64.Zero, Fixed64.Zero));
        index3D.Add(2, CreateBounds(Fixed64.One, Fixed64.Zero));
        index3D.Add(3, CreateBounds(Fixed64.Two, Fixed64.Zero));
        index3D.Remove(1).Should().BeTrue();
        index3D.Remove(3).Should().BeTrue();
        index3D.Remove(9).Should().BeFalse();
        new DynamicCcdCandidateIndex(1).Remove(1).Should().BeFalse();

        var index2D = new DynamicCcdCandidateIndex2D(3);
        index2D.AddOrUpdate(1, CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero));
        index2D.AddOrUpdate(2, CreatePlanarBounds(Fixed64.One, Fixed64.Zero));
        index2D.AddOrUpdate(3, CreatePlanarBounds(Fixed64.Two, Fixed64.Zero));
        index2D.Remove(1).Should().BeTrue();
        index2D.Remove(3).Should().BeTrue();
        index2D.Remove(9).Should().BeFalse();
        new DynamicCcdCandidateIndex2D(1).Remove(1).Should().BeFalse();

        var results3D = new SwiftList<int>(1);
        index3D.Query(CreateBounds(Fixed64.One, Fixed64.Zero), results3D);
        var results2D = new SwiftList<int>(1);
        index2D.Query(CreatePlanarBounds(Fixed64.One, Fixed64.Zero), results2D);
        results3D.Should().Equal(2);
        results2D.Should().Equal(2);
    }

    [Fact]
    public void Query_ShouldAdmitCandidatesCoveredOnlyByExtremeProxyRadii()
    {
        Fixed64 radius3D = new Vector3d((Fixed64)20000, (Fixed64)40000, (Fixed64)40000).Magnitude;
        var index3D = new DynamicCcdCandidateIndex(1);
        index3D.Add(7, DynamicCcdCandidateIndex.CreateSweptSphereBounds(Vector3d.Zero, Vector3d.Zero, radius3D));
        index3D.Sort();
        var results3D = new SwiftList<int>(1);
        index3D.Query(CreateBounds((Fixed64)55000, Fixed64.Zero), results3D);

        Fixed64 radius2D = new Vector2d((Fixed64)60000, (Fixed64)80000).Magnitude;
        var index2D = new DynamicCcdCandidateIndex2D(1);
        index2D.AddOrUpdate(11, DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(Vector2d.Zero, Vector2d.Zero, radius2D));
        var results2D = new SwiftList<int>(1);
        index2D.Query(CreatePlanarBounds((Fixed64)75000, Fixed64.Zero), results2D);

        results3D.Should().Equal(7);
        results2D.Should().Equal(11);
    }

    [Fact]
    public void Query_ShouldAdmitFullDomainSpansFromEitherEndpoint()
    {
        var updatedFullDomainBounds3D = new FixedBoundVolume(
            new Vector3d(Fixed64.MinValue + Fixed64.One, Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero));
        var endpointQuery3D = new FixedBoundVolume(
            new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.Zero, Fixed64.Zero),
            new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero));
        var updatedFullDomainBounds2D = new DynamicCcdPlanarBounds(
            Fixed64.MinValue + Fixed64.One,
            Fixed64.Zero,
            Fixed64.MaxValue,
            Fixed64.Zero);
        var endpointQuery2D = new DynamicCcdPlanarBounds(
            Fixed64.MaxValue - Fixed64.One,
            Fixed64.Zero,
            Fixed64.MaxValue,
            Fixed64.Zero);

        var index3D = new DynamicCcdCandidateIndex(2, supportsUpdates: true);
        index3D.Add(5, CreateBounds(Fixed64.Zero, Fixed64.Zero));
        index3D.Add(
            7,
            new FixedBoundVolume(
                new Vector3d(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero),
                new Vector3d(Fixed64.MaxValue, Fixed64.Zero, Fixed64.Zero)));
        index3D.AddOrUpdate(7, updatedFullDomainBounds3D);
        var results3D = new SwiftList<int>(1);

        var index2D = new DynamicCcdCandidateIndex2D(2);
        index2D.AddOrUpdate(9, CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero));
        index2D.AddOrUpdate(
            11,
            new DynamicCcdPlanarBounds(
                Fixed64.MinValue,
                Fixed64.Zero,
                Fixed64.MaxValue,
                Fixed64.Zero));
        index2D.AddOrUpdate(11, updatedFullDomainBounds2D);
        var results2D = new SwiftList<int>(1);

        index3D.Query(endpointQuery3D, results3D);
        index2D.Query(endpointQuery2D, results2D);

        results3D.Should().Equal(7);
        results2D.Should().Equal(11);

        index3D.AddOrUpdate(7, CreateBounds(Fixed64.Zero, Fixed64.Zero));
        index2D.AddOrUpdate(11, CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero));
        index3D.Query(endpointQuery3D, results3D);
        index2D.Query(endpointQuery2D, results2D);
        results3D.Should().BeEmpty();
        results2D.Should().BeEmpty();

        index3D.AddOrUpdate(7, updatedFullDomainBounds3D);
        index2D.AddOrUpdate(11, updatedFullDomainBounds2D);
        index3D.Query(endpointQuery3D, results3D);
        index2D.Query(endpointQuery2D, results2D);
        results3D.Should().Equal(7);
        results2D.Should().Equal(11);

        index3D.Remove(7).Should().BeTrue();
        index2D.Remove(11).Should().BeTrue();
        index3D.Query(CreateBounds(Fixed64.Zero, Fixed64.Zero), results3D);
        index2D.Query(CreatePlanarBounds(Fixed64.Zero, Fixed64.Zero), results2D);

        results3D.Should().Equal(5);
        results2D.Should().Equal(9);
    }

    [Fact]
    public void MotionSegments_WithUnrepresentableEndpointDelta_ShouldPreserveEndpointsAndRefuseSeparationBound()
    {
        Vector3d start3D = new(Fixed64.MinValue, Fixed64.Zero, Fixed64.Zero);
        Vector3d end3D = new(Fixed64.MaxValue, Fixed64.One, Fixed64.Zero);
        var segment3D = new ContinuousCollisionMotionSegment3D(
            Fixed64.Zero,
            Fixed64.One,
            start3D,
            end3D,
            end3D - start3D,
            FixedQuaternion.Identity,
            Vector3d.Zero,
            FixedQuaternion.Identity,
            Fixed64.Zero,
            ContinuousCollisionRotationPath3D.IntegratedAngularVelocity);
        Vector2d start2D = new(Fixed64.MinValue, Fixed64.Zero);
        Vector2d end2D = new(Fixed64.MaxValue, Fixed64.One);
        var segment2D = new ContinuousCollisionMotionSegment2D(
            Fixed64.Zero,
            Fixed64.One,
            start2D,
            end2D,
            end2D - start2D,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Zero);

        segment3D.SamplePosition(Fixed64.One).Should().Be(end3D);
        segment2D.SamplePosition(Fixed64.One).Should().Be(end2D);
        segment3D.TryResolveMotionBound(
                Fixed64.Zero,
                Fixed64.One,
                Fixed64.One,
                out _)
            .Should()
            .BeFalse();
        segment2D.TryResolveMotionBound(
                Fixed64.Zero,
                Fixed64.One,
                Fixed64.One,
                out _)
            .Should()
            .BeFalse();
    }

    [Fact]
    public void CreateSweptBounds_ShouldPreserveAnisotropicExtents()
    {
        FixedBoundVolume bounds = DynamicCcdCandidateIndex.CreateSweptBounds(
            new Vector3d((Fixed64)(-2), Fixed64.One, (Fixed64)3),
            new Vector3d((Fixed64)4, (Fixed64)(-2), Fixed64.Two),
            new Vector3d(Fixed64.Half, Fixed64.One, Fixed64.Two));

        bounds.Min.Should().Be(new Vector3d(
            Fixed64.FromFraction(-5, 2),
            (Fixed64)(-2),
            Fixed64.One));
        bounds.Max.Should().Be(new Vector3d(
            Fixed64.FromFraction(5, 2),
            Fixed64.Two,
            (Fixed64)7));
    }

    [Fact]
    public void CreateSweptCircleBounds_ShouldCreatePlanarBounds()
    {
        DynamicCcdPlanarBounds bounds = DynamicCcdCandidateIndex2D.CreateSweptCircleBounds(
            new Vector2d((Fixed64)(-2), Fixed64.One),
            new Vector2d((Fixed64)4, (Fixed64)(-2)),
            Fixed64.Half);

        bounds.MinX.Should().Be(Fixed64.FromFraction(-5, 2));
        bounds.MinZ.Should().Be(Fixed64.FromFraction(-3, 2));
        bounds.MaxX.Should().Be(Fixed64.FromFraction(5, 2));
        bounds.MaxZ.Should().Be(Fixed64.FromFraction(3, 2));
    }

    private static FixedBoundVolume CreateBounds(Fixed64 x, Fixed64 z)
    {
        Vector3d center = new(x, Fixed64.Zero, z);
        Vector3d extents = new(Fixed64.Half, Fixed64.Half, Fixed64.Half);
        return new FixedBoundVolume(center - extents, center + extents);
    }

    private static DynamicCcdPlanarBounds CreatePlanarBounds(Fixed64 x, Fixed64 z)
    {
        return new DynamicCcdPlanarBounds(
            x - Fixed64.Half,
            z - Fixed64.Half,
            x + Fixed64.Half,
            z + Fixed64.Half);
    }
}
