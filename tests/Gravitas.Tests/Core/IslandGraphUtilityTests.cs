using System.Collections.Generic;
using FluentAssertions;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class IslandGraphUtilityTests
{
    [Fact]
    public void IslandGraphUtility_ShouldDeduplicateUnionCompressResolveAndWakeDeterministically()
    {
        var nodes = new SwiftList<TestIslandNode>
        {
            new(4, new TestIslandBody(isAwake: false)),
            new(2, new TestIslandBody(isAwake: true)),
            new(4, new TestIslandBody(isAwake: true)),
            new(6, new TestIslandBody(isAwake: false))
        };
        var comparer = new IslandNodeKeyComparer<TestIslandNode>();

        IslandGraphUtility.SortAndDeduplicate(nodes, comparer);

        nodes.Count.Should().Be(3);
        nodes[0].BodyKey.Should().Be(2);
        nodes[0].ParentIndex.Should().Be(0);
        nodes[1].BodyKey.Should().Be(4);
        nodes[1].ParentIndex.Should().Be(1);
        nodes[2].BodyKey.Should().Be(6);
        nodes[2].ParentIndex.Should().Be(2);

        int node2 = IslandGraphUtility.Find(nodes, 2);
        int node4 = IslandGraphUtility.Find(nodes, 4);
        int node6 = IslandGraphUtility.Find(nodes, 6);
        IslandGraphUtility.Find(nodes, 8).Should().Be(-1);

        IslandGraphUtility.Union(nodes, node4, node6);
        IslandGraphUtility.Union(nodes, node2, node6);
        IslandGraphUtility.CompressRoots(nodes);

        nodes[0].RootKey.Should().Be(2);
        nodes[1].RootKey.Should().Be(2);
        nodes[2].RootKey.Should().Be(2);
        IslandGraphUtility.ResolveConstraintRootKey(nodes, node4, node6).Should().Be(2);
        IslandGraphUtility.ResolveConstraintRootKey(nodes, -1, node6).Should().Be(2);
        IslandGraphUtility.ResolveConstraintRootKey(nodes, -1, -1).Should().Be(-1);

        IslandGraphUtility.GroupForWake(nodes);
        int start = 0;
        IslandGraphUtility.WakeBodies(nodes, -1, ref start).Should().BeFalse();
        IslandGraphUtility.WakeBodies(nodes, 2, ref start).Should().BeTrue();
        IslandGraphUtility.WakeBodies(nodes, 99, ref start).Should().BeFalse();
        nodes[0].Body.WakeCount.Should().Be(1);
        nodes[1].Body.WakeCount.Should().Be(1);
        nodes[2].Body.WakeCount.Should().Be(1);
    }

    [Fact]
    public void GroupForWake_ShouldOrderBodiesWithinAnAlreadyGroupedRoot()
    {
        var order = new List<int>();
        var nodes = new SwiftList<TestIslandNode>
        {
            new(9, new TestIslandBody(false), order) { RootKey = 1 },
            new(1, new TestIslandBody(true), order),
            new(7, new TestIslandBody(false), order) { RootKey = 1 }
        };

        IslandGraphUtility.GroupForWake(nodes);
        int start = 0;
        IslandGraphUtility.WakeBodies(nodes, 1, ref start).Should().BeTrue();
        order.Should().Equal(1, 7, 9);
    }

    [Fact]
    public void WakeBodies_ShouldKeepBodyOrderAndSkipUnrelatedRoots()
    {
        var order = new List<int>();
        var nodes = new SwiftList<TestIslandNode>
        {
            new(1, new TestIslandBody(false), order),
            new(3, new TestIslandBody(false), order),
            new(5, new TestIslandBody(true), order),
            new(7, new TestIslandBody(false), order),
            new(9, new TestIslandBody(true), order)
        };
        IslandGraphUtility.SortAndDeduplicate(nodes, new IslandNodeKeyComparer<TestIslandNode>());
        int Find(int key) => IslandGraphUtility.Find(nodes, key);
        IslandGraphUtility.UnionIfMovable(nodes, Find(7), Find(9));
        IslandGraphUtility.UnionIfMovable(nodes, Find(1), Find(7));
        IslandGraphUtility.UnionIfMovable(nodes, Find(3), Find(8));
        IslandGraphUtility.UnionIfMovable(nodes, Find(8), Find(5));
        IslandGraphUtility.CompressRoots(nodes);
        IslandGraphUtility.GroupForWake(nodes);

        // The only awake member of the first island comes last.
        int start = 0;
        IslandGraphUtility.WakeBodies(nodes, 1, ref start).Should().BeTrue();
        order.Should().Equal(1, 7, 9);

        // Skip the dormant root without waking or consuming its neighbor.
        IslandGraphUtility.WakeBodies(nodes, 5, ref start).Should().BeTrue();
        order.Should().Equal(1, 7, 9, 5);
    }

    private sealed class TestIslandBody
    {
        public TestIslandBody(bool isAwake)
        {
            IsAwake = isAwake;
        }

        public bool IsAwake { get; private set; }

        public int WakeCount { get; private set; }

        public void Wake()
        {
            IsAwake = true;
            WakeCount++;
        }
    }

    private struct TestIslandNode : IIslandNodeState
    {
        private readonly List<int>? _order;

        public TestIslandNode(int bodyKey, TestIslandBody body, List<int>? order = null)
        {
            _order = order;
            BodyKey = bodyKey;
            Body = body;
            ParentIndex = -1;
            RootKey = bodyKey;
        }

        public int BodyKey { get; }

        public TestIslandBody Body { get; }

        public int ParentIndex { get; set; }

        public int RootKey { get; set; }

        public bool IsAwakeForCollision => Body.IsAwake;

        public void WakeFromCollision()
        {
            _order?.Add(BodyKey);
            Body.Wake();
        }
    }
}
