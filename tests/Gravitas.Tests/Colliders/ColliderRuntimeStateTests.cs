using System;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Tests.Support;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Colliders;

public sealed class ColliderRuntimeStateTests
{
    [Theory]
    [InlineData(false, 256)]
    [InlineData(true, 256)]
    [InlineData(false, 1024)]
    [InlineData(true, 1024)]
    public void PairState_OnlyCompactBuffers_ShouldTransferBetweenColliders(bool holders, int capacity)
    {
        var pool = new ColliderPairState<object>.Pool(capacity);
        var grown = new ColliderPairState<object>();
        object pair = new();
        for (int id = 0; id < 7; id++)
            if (holders) grown.TryAddCollisionPairHolder(id);
            else grown.TryAddCollisionPair(id, pair);
        grown.Clear(pool);
        grown.GetPartnerMask().Should().Be(0UL);
        long reuseStart = GC.GetAllocatedBytesForCurrentThread();
        for (int id = 0; id < 7; id++)
            if (holders) grown.TryAddCollisionPairHolder(id);
            else grown.TryAddCollisionPair(id, pair);
        (GC.GetAllocatedBytesForCurrentThread() - reuseStart).Should().Be(0);

        // Warm the first closed-generic pop outside the measured interval.
        var warm = new ColliderPairState<object>();
        warm.TryAddCollisionPairHolder(0);
        warm.Clear(pool);
        warm.TryAddCollisionPairHolder(0, pool);

        // Saturate the service cache. A collider beyond the cap keeps its
        // existing links while fresh colliders can still draw from the cache.
        for (int i = 0; i < capacity; i++)
        {
            var retired = new ColliderPairState<object>();
            retired.TryAddCollisionPair(i, pair);
            retired.TryAddCollisionPairHolder(i + 8);
            retired.Clear(pool);
        }

        var excess = new ColliderPairState<object>();
        excess.TryAddCollisionPair(1, pair);
        var replacement = new ColliderPairState<object>();
        long start = GC.GetAllocatedBytesForCurrentThread();
        excess.Clear(pool);
        excess.TryAddCollisionPairHolder(2);
        replacement.TryAddCollisionPairHolder(3, pool);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - start;
        allocated.Should().Be(0);
        excess.GetPartnerMask().Should().Be(1UL << 2);
        replacement.GetPartnerMask().Should().Be(1UL << 3);
        replacement.Read().NextOwned().Should().BeNull();
    }

    [Fact]
    public void SpatialPool_ShouldReuseCompactLinksAcrossWholeFormationReplacement()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var pool = context.Physics.PairStorage!;
        var replacements = new ColliderPairState<CollisionPair>[1024];
        for (int i = 0; i < replacements.Length; i++)
        {
            var retired = new ColliderPairState<CollisionPair>();
            retired.TryAddCollisionPairHolder(i);
            retired.Clear(pool);
        }

        // The first pop can initialize SwiftStack's per-type empty array.
        // Return the buffer so all 1,024 fresh holders still have to rent.
        var warm = new ColliderPairState<CollisionPair>();
        pool.Rent(ref warm);
        warm.Clear(pool);

        long start = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < replacements.Length; i++)
            replacements[i].TryAddCollisionPairHolder(i, pool);
        long allocated = GC.GetAllocatedBytesForCurrentThread() - start;

        allocated.Should().Be(0);
        for (int i = 0; i < replacements.Length; i++)
            replacements[i].GetPartnerMask().Should().Be(1UL << i);
    }

    [Fact]
    public void FirstContact_ShouldReuseRetiredBuffersForFreshCollidersInBothDimensions()
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.Environment.Gravity = Fixed64.Zero;
        RetirePair();
        // Exercise the first pop for both closed storage types. Keep the
        // disabled interval between prewarming and the measured fresh pair.
        RetirePair();
        // A disabled interval must leave the existing pool untouched.
        context.Settings.PoolingEnabled = false;
        context.Physics.PairStorage.Should().BeNull();
        context.Physics2D.PairStorage.Should().BeNull();
        RetirePair();
        context.Settings.PoolingEnabled = true;

        var left = Spawn(Fixed64.Zero);
        var right = Spawn(Fixed64.Half);
        long start = GC.GetAllocatedBytesForCurrentThread();
        Step();
        long allocated = GC.GetAllocatedBytesForCurrentThread() - start;

        allocated.Should().Be(0);
        Check(left, 1);
        Check(right, 1);

        void RetirePair()
        {
            var first = Spawn(Fixed64.Zero);
            var second = Spawn(Fixed64.Half);
            Step();
            Check(first, 1);
            Check(second, 1);
            first.Spatial.Deactivate();
            first.Planar.Deactivate();
            second.Spatial.Deactivate();
            second.Planar.Deactivate();
            Check(first, 0);
            Check(second, 0);
        }

        (SolidBody Spatial, SolidBody2D Planar) Spawn(Fixed64 x)
        {
            var spatial = new SolidBody(new TestMatterAgent(context), new LSSphereCollider()) { Mass = Fixed64.One };
            spatial.Initialize(new Vector3d(x, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            var planar = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half)) { Mass = Fixed64.One };
            planar.Initialize(new Vector2d(x, Fixed64.Zero));
            return (spatial, planar);
        }

        void Step()
        {
            context.Simulate();
            context.LateSimulate();
        }

        static void Check((SolidBody Spatial, SolidBody2D Planar) bodies, int partners)
        {
            var (spatial, planar) = bodies;
            (spatial.Collider.CollisionPairCount + spatial.Collider.CollisionPairHolderCount).Should().Be(partners);
            (planar.Collider.CollisionPairCount + planar.Collider.CollisionPairHolderCount).Should().Be(partners);
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PairState_FirstContact_ShouldPrepareBothRoles(bool holderFirst)
    {
        // The first instrumented Gravitas call initializes Coverlet's hit counters.
        // Leave construction and the first cursor read inside the measured interval.
        _ = default(ColliderPairState<object>).CollisionPairCount;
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
        state.GetPartnerMask().Should().Be((1UL << 7) | (1UL << 8));
        state.CollisionPairCount.Should().Be(1);
        state.CollisionPairHolderCount.Should().Be(1);
        state.TryGetCollisionPair(holderFirst ? 8 : 7, out object? found).Should().BeTrue();
        found.Should().BeSameAs(pair);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PairState_PartnerMask_ShouldIncludeBothDirectionsAfterOnePromotes(bool holder)
    {
        var state = new ColliderPairState<object>();
        state.GetPartnerMask().Should().Be(0UL);
        for (int id = 7; id >= 0; id--)
        {
            if (holder) state.TryAddCollisionPairHolder(id);
            else state.TryAddCollisionPair(id, new object());
            if (id == 7) state.GetPartnerMask().Should().Be(1UL << 7);
        }

        for (int id = 0; id < 7; id++)
        {
            if (holder) state.TryRemoveCollisionPairHolder(id);
            else state.TryRemoveCollisionPair(id, out _);
        }

        if (holder) state.TryAddCollisionPair(11, new object());
        else state.TryAddCollisionPairHolder(11);
        state.GetPartnerMask().Should().Be((1UL << 7) | (1UL << 11));
        var cursor = state.Read();
        if (holder) cursor.NextHolder().Should().Be(7);
        else cursor.NextOwned().Should().NotBeNull();
    }

    [Fact]
    public void PairState_PartnerMask_ShouldKeepAliasedPartnerAfterBothDirectionsPromote()
    {
        var state = new ColliderPairState<object>();
        for (int id = 0; id < 8; id++)
        {
            state.TryAddCollisionPair(id, new object());
            state.TryAddCollisionPairHolder(id + 64);
        }

        state.TryRemoveCollisionPair(3, out _);
        state.GetPartnerMask().Should().Be(255UL);
        state.TryRemoveCollisionPairHolder(67);
        state.GetPartnerMask().Should().Be(247UL);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PairState_PartnerMask_ShouldFallBackForSparseOversizedStorage(bool holder)
    {
        var state = new ColliderPairState<object>();
        for (int id = 0; id <= 40; id++)
            if (holder) state.TryAddCollisionPairHolder(id);
            else state.TryAddCollisionPair(id, new object());

        for (int id = 0; id < 40; id++)
            if (holder) state.TryRemoveCollisionPairHolder(id);
            else state.TryRemoveCollisionPair(id, out _);

        state.GetPartnerMask().Should().Be(ulong.MaxValue);
    }

    [Fact]
    public void PairState_PartnerMask_ShouldRetainSharedBitsUntilBothDirectionsLeave()
    {
        var state = new ColliderPairState<object>();
        state.TryAddCollisionPair(63, new object()).Should().BeTrue();
        state.TryAddCollisionPairHolder(127).Should().BeTrue();
        state.TryAddCollisionPairHolder(7).Should().BeTrue();
        state.GetPartnerMask().Should().Be((1UL << 63) | (1UL << 7));

        state.TryRemoveCollisionPair(63, out _).Should().BeTrue();
        state.GetPartnerMask().Should().Be((1UL << 63) | (1UL << 7));
        state.TryRemoveCollisionPairHolder(127).Should().BeTrue();
        state.GetPartnerMask().Should().Be(1UL << 7);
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
        state.GetPartnerMask().Should().Be(0UL);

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
        state.Coordinates = new SwiftList<WorldScanCellIndex>
        {
            default
        };
        state.ClearCoordinates();

        state.Coordinates.Count.Should().Be(0);
    }
}
