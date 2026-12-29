//=======================================================================
// IslandGraphUtility.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections.Generic;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Builds and resolves collision island membership in deterministic body-key order.
/// </summary>
internal static class IslandGraphUtility
{
    public static void SortAndDeduplicate<TNode>(SwiftList<TNode> nodes, IComparer<TNode> comparer)
        where TNode : struct, IIslandNodeState
    {
        if (nodes.Count == 0)
            return;

        if (nodes.Count == 1)
        {
            TNode singleNode = nodes[0];
            singleNode.ParentIndex = 0;
            singleNode.RootKey = singleNode.BodyKey;
            nodes[0] = singleNode;
            return;
        }

        nodes.SortInPlace(comparer);

        int writeIndex = 0;
        int previousKey = -1;
        for (int readIndex = 0; readIndex < nodes.Count; readIndex++)
        {
            TNode node = nodes[readIndex];
            if (node.BodyKey == previousKey)
                continue;

            node.ParentIndex = writeIndex;
            node.RootKey = node.BodyKey;
            nodes[writeIndex++] = node;
            previousKey = node.BodyKey;
        }

        while (nodes.Count > writeIndex)
            nodes.RemoveAt(nodes.Count - 1);
    }

    public static int Find<TNode>(SwiftList<TNode> nodes, int key)
        where TNode : struct, IIslandNodeState
    {
        int low = 0;
        int high = nodes.Count - 1;
        while (low <= high)
        {
            int mid = low + ((high - low) >> 1);
            int midKey = nodes[mid].BodyKey;
            if (midKey == key)
                return mid;

            if (midKey < key)
                low = mid + 1;
            else
                high = mid - 1;
        }

        return -1;
    }

    // Immovable endpoints have no node. Sharing a static support must
    // never connect otherwise independent bodies.
    public static void UnionIfMovable<TNode>(SwiftList<TNode> nodes, int nodeA, int nodeB)
        where TNode : struct, IIslandNodeState
    {
        if (nodeA >= 0 && nodeB >= 0)
            Union(nodes, nodeA, nodeB);
    }

    public static void Union<TNode>(SwiftList<TNode> nodes, int nodeA, int nodeB)
        where TNode : struct, IIslandNodeState
    {
        int rootA = FindRoot(nodes, nodeA);
        int rootB = FindRoot(nodes, nodeB);
        if (rootA == rootB)
            return;

        int keyA = nodes[rootA].BodyKey;
        int keyB = nodes[rootB].BodyKey;
        int parent = keyA <= keyB ? rootA : rootB;
        int child = parent == rootA ? rootB : rootA;

        TNode childNode = nodes[child];
        childNode.ParentIndex = parent;
        childNode.RootKey = nodes[parent].BodyKey;
        nodes[child] = childNode;
    }

    public static int FindRoot<TNode>(SwiftList<TNode> nodes, int index)
        where TNode : struct, IIslandNodeState
    {
        int root = index;
        while (nodes[root].ParentIndex != root)
            root = nodes[root].ParentIndex;

        while (index != root)
        {
            TNode node = nodes[index];
            int parent = node.ParentIndex;
            node.ParentIndex = root;
            node.RootKey = nodes[root].BodyKey;
            nodes[index] = node;
            index = parent;
        }

        return root;
    }

    public static void CompressRoots<TNode>(SwiftList<TNode> nodes)
        where TNode : struct, IIslandNodeState
    {
        for (int i = 0; i < nodes.Count; i++)
        {
            int root = FindRoot(nodes, i);
            TNode node = nodes[i];
            node.RootKey = nodes[root].BodyKey;
            nodes[i] = node;
        }
    }

    public static int ResolveConstraintRootKey<TNode>(SwiftList<TNode> nodes, int nodeA, int nodeB)
        where TNode : struct, IIslandNodeState
    {
        if (nodeA >= 0)
            return nodes[nodeA].RootKey;

        return nodeB >= 0 ? nodes[nodeB].RootKey : -1;
    }

    public static void GroupForWake<TNode>(SwiftList<TNode> nodes)
        where TNode : struct, IIslandNodeState
    {
        // Once rows have their root keys, node indices are no longer used.
        // Directly gathered nodes can be out of body order even within one root.
        var order = new WakeOrder<TNode>();
        for (int i = 1; i < nodes.Count; i++)
        {
            if (order.Compare(nodes[i - 1], nodes[i]) > 0)
            {
                nodes.SortInPlace(order);
                return;
            }
        }
    }

    // Consume the rows in ascending root-key order. A row without a movable
    // endpoint has no matching group and must not advance past a later root.
    public static bool WakeBodies<TNode>(SwiftList<TNode> nodes, int rootKey, ref int start)
        where TNode : struct, IIslandNodeState
    {
        while (start < nodes.Count && nodes[start].RootKey < rootKey)
            start++;

        int first = start;
        while (start < nodes.Count && nodes[start].RootKey == rootKey)
            start++;

        return WakeRange(nodes, first, start);
    }

    private static bool WakeRange<TNode>(SwiftList<TNode> nodes, int first, int end)
        where TNode : struct, IIslandNodeState
    {
        int index = first;
        while (index < end && !nodes[index].IsAwakeForCollision)
            index++;
        if (index == end)
            return false;

        for (int i = first; i < end; i++)
            nodes[i].WakeFromCollision();
        return true;
    }

    private readonly struct WakeOrder<TNode> : IComparer<TNode>
        where TNode : struct, IIslandNodeState
    {
        public int Compare(TNode a, TNode b)
        {
            int order = a.RootKey.CompareTo(b.RootKey);
            return order != 0 ? order : a.BodyKey.CompareTo(b.BodyKey);
        }
    }
}
