//=======================================================================
// RagdollPoseBatch.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using SwiftCollections;

namespace Gravitas.Constraints;

/// <summary>Rehearses kinematic world poses against their final parents before publishing any link.</summary>
internal sealed partial class RagdollPoseBatch : IDisposable
{
    private readonly SwiftList<Pose> _poses = new();
    private int _count;

    internal void Add(int index, FixedTransform target, Vector3d position, FixedQuaternion rotation, bool write)
    {
        // A child can be authored before its parent. Build each missing path
        // once, then reverse just that suffix to keep parents before children.
        int start = _count;
        Pose? child = null;
        for (FixedTransform? node = target; node != null; node = node.Parent)
        {
            var existing = Find(node);
            var pose = existing ?? Rent(node);
            child?.Preview.SetParentKeepingLocal(pose.Preview);
            if (child == null)
            {
                if (pose.Index >= 0)
                    throw new ArgumentException("Ragdoll links cannot publish different poses to the same host transform.");
                pose.Index = index;
                pose.Write = write;
                pose.Position = position;
                pose.Rotation = rotation;
            }
            if (existing != null)
                break;
            child = pose;
        }
        _poses.AsSpan().Slice(start, _count - start).Reverse();
    }

    private Pose? Find(FixedTransform target)
    {
        for (int i = 0; i < _count; i++)
            if (ReferenceEquals(_poses[i].Target, target))
                return _poses[i];
        return null;
    }

    private Pose Rent(FixedTransform target)
    {
        if (_count == _poses.Count)
            _poses.Add(new Pose());
        var pose = _poses[_count++];
        pose.Target = target;
        pose.Index = -1;
        pose.Write = false;
        return pose;
    }

    internal ReadOnlySpan<Pose> Prepare()
    {
        var entries = _poses.AsReadOnlySpan().Slice(0, _count);
        foreach (var pose in entries)
        {
            pose.Preview.LocalScale = pose.Target.LocalScale;
            if (!pose.Write)
            {
                // Host-only ancestor or a link already under kinematic control.
                pose.Preview.LocalPosition = pose.Target.LocalPosition;
                pose.Preview.LocalRotation = pose.Target.LocalRotation;
            }
            else if (!pose.Preview.TrySetWorldPose(pose.Position, pose.Rotation))
                throw new InvalidOperationException("A ragdoll link cannot represent the requested world pose.");
        }
        return entries;
    }

    internal void Publish()
    {
        for (int i = 0; i < _count; i++)
        {
            var pose = _poses[i];
            if (!pose.Write)
                continue;
            pose.Target.LocalPosition = pose.Preview.LocalPosition;
            pose.Target.LocalRotation = pose.Preview.LocalRotation;
        }
    }

    public void Dispose()
    {
        while (_count > 0)
        {
            var pose = _poses[--_count];
            pose.Preview.SetParentKeepingLocal(null);
            pose.Target = null!;
        }
    }
}
