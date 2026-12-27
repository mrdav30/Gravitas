using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Colliders;

public sealed class ColliderRuntimeStateTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PairState_FirstContact_ShouldPrepareBothRoles(bool holderFirst)
    {
        long start = GC.GetAllocatedBytesForCurrentThread();
        var state = new ColliderPairState<object>();
        var empty = state.Read();
        object? owned = empty.NextOwned();
        int? holder = empty.NextHolder();
        long readBytes = GC.GetAllocatedBytesForCurrentThread() - start;

        readBytes.Should().Be(0);
        owned.Should().BeNull();
        holder.Should().BeNull();

        object pair = new();
        if (holderFirst) state.TryAddCollisionPairHolder(7);
        else state.TryAddCollisionPair(7, pair);

        long before = GC.GetAllocatedBytesForCurrentThread();
        if (holderFirst) state.TryAddCollisionPair(8, pair);
        else state.TryAddCollisionPairHolder(8);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        allocated.Should().Be(0);
        state.SinglePartnerId.Should().BeNull();
        state.CollisionPairCount.Should().Be(1);
        state.CollisionPairHolderCount.Should().Be(1);
        state.TryGetCollisionPair(holderFirst ? 8 : 7, out object? found).Should().BeTrue();
        found.Should().BeSameAs(pair);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PairState_SinglePartner_ShouldFallBackAfterPromotion(bool holder)
    {
        var state = new ColliderPairState<object>();
        state.SinglePartnerId.Should().Be(-1);
        for (int id = 7; id >= 0; id--)
        {
            if (holder) state.TryAddCollisionPairHolder(id);
            else state.TryAddCollisionPair(id, new object());
            if (id == 7) state.SinglePartnerId.Should().Be(7);
        }

        for (int id = 0; id < 7; id++)
        {
            if (holder) state.TryRemoveCollisionPairHolder(id);
            else state.TryRemoveCollisionPair(id, out _);
        }

        state.SinglePartnerId.Should().BeNull();
        var cursor = state.Read();
        if (holder) cursor.NextHolder().Should().Be(7);
        else cursor.NextOwned().Should().NotBeNull();
    }

    [Fact]
    public void PairState_ShouldHandleEmptyAndAllocatedCollectionsDeterministically()
    {
        var state = new ColliderPairState<object>();
        object pair = new();

        state.TryGetCollisionPair(7, out object? missing).Should().BeFalse();
        missing.Should().BeNull();
        state.TryRemoveCollisionPair(7, out missing).Should().BeFalse();
        missing.Should().BeNull();
        state.TryRemoveCollisionPairHolder(7).Should().BeFalse();

        state.TryAddCollisionPair(7, pair).Should().BeTrue();
        state.TryGetCollisionPair(7, out object? found).Should().BeTrue();
        found.Should().BeSameAs(pair);
        state.TryRemoveCollisionPair(8, out missing).Should().BeFalse();
        state.TryRemoveCollisionPair(7, out found).Should().BeTrue();
        found.Should().BeSameAs(pair);
        state.SinglePartnerId.Should().Be(-1);

        state.TryAddCollisionPairHolder(7).Should().BeTrue();
        state.TryAddCollisionPairHolder(7).Should().BeFalse();
        state.TryRemoveCollisionPairHolder(7).Should().BeTrue();
        state.Clear();
    }

    [Fact]
    public void PairState_ShouldReuseFirstContactCapacityAcrossRoleChanges()
    {
        var state = new ColliderPairState<object>();
        object pair = new();
        state.TryAddCollisionPairHolder(0);
        state.TryRemoveCollisionPairHolder(0);

        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 6; i++)
        {
            state.TryAddCollisionPair(i, pair);
            state.TryAddCollisionPairHolder(i + 8);
        }
        long allocated = GC.GetAllocatedBytesForCurrentThread() - before;

        allocated.Should().Be(0);
        state.CollisionPairCount.Should().Be(6);
        state.CollisionPairHolderCount.Should().Be(6);
        state.Clear();
        state.Read().NextOwned().Should().BeNull();
        state.Read().NextHolder().Should().BeNull();
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void PairState_ShouldPreserveSwiftTraversalThroughGrowthAndReuse(bool ownersFirst)
    {
        var state = new ColliderPairState<object>();
        var pairs = new SwiftDictionary<int, object>();
        var holders = new SwiftHashSet<int>();

        void CheckOrder()
        {
            state.CollisionPairCount.Should().Be(pairs.Count);
            state.CollisionPairHolderCount.Should().Be(holders.Count);
            var cursor = state.Read();
            foreach (var entry in pairs)
            {
                cursor.NextOwned().Should().BeSameAs(entry.Value);
                state.TryGetCollisionPair(entry.Key, out var pair).Should().BeTrue();
                pair.Should().BeSameAs(entry.Value);
            }
            cursor.NextOwned().Should().BeNull();
            foreach (int holder in holders)
                cursor.NextHolder().Should().Be(holder);
            cursor.NextHolder().Should().BeNull();
        }

        void Add(int id, bool owned)
        {
            if (owned)
            {
                object pair = new();
                state.TryAddCollisionPair(id, pair).Should().Be(pairs.Add(id, pair));
            }
            else
                state.TryAddCollisionPairHolder(id).Should().Be(holders.Add(id));

            CheckOrder();
        }

        void Remove(int id)
        {
            pairs.TryGetValue(id, out var expected);
            state.TryRemoveCollisionPair(id, out var removed).Should().Be(pairs.Remove(id));
            removed.Should().BeSameAs(expected);
            state.TryRemoveCollisionPairHolder(id).Should().Be(holders.Remove(id));
            CheckOrder();
        }

        // Collide even after the first resize. Leave a hole before a duplicate,
        // then trigger growth in one direction while the other is still small.
        foreach (int id in new[] { 7, 39, 71, 103, 135, 167 })
        {
            Add(id, true);
            Add(id, false);
        }
        Remove(39);
        Add(103, true);
        Add(103, false);
        Add(0, true);
        Add(0, false);
        Add(71, ownersFirst);
        Remove(7);
        Add(199, ownersFirst);
        Add(231, !ownersFirst);
        for (int i = 8; i < 38; i++)
        {
            Add(7 + i * 32, ownersFirst);
            Add(7 + i * 32, !ownersFirst);
        }
        Remove(103);
        Remove(103);
        state.Clear();
        pairs.Clear();
        holders.Clear();
        CheckOrder();
        Add(0, true);
        Add(32, false);
    }

    [Fact]
    public void PartitionState2D_ShouldMatchStoredBoundsAndClearCoordinatesSafely()
    {
        var state = new ColliderPartitionState2D();
        Vector2d min = -Vector2d.One;
        Vector2d max = Vector2d.One;

        state.MatchesGridBounds(min, max, partitionKind: 2).Should().BeFalse();
        state.ClearCoordinates();

        state.SetPreviousGridBounds(min, max, partitionKind: 2);
        state.MarkPartitioned();

        state.MatchesGridBounds(min, max, partitionKind: 2).Should().BeTrue();
        state.MatchesGridBounds(min, max, partitionKind: 3).Should().BeFalse();
        state.Coordinates = new SwiftList<WorldVoxelIndex>
        {
            new(1, 0, 2, new VoxelIndex(1, 0, 1))
        };
        state.ClearCoordinates();

        state.Coordinates.Count.Should().Be(0);
    }
}
