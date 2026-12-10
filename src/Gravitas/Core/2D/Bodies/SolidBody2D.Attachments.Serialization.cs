//=======================================================================
// SolidBody2D.Attachments.Serialization.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Globalization;
using Chronicler;
using Chronicler.Hashing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;
using Gravitas.Colliders;
using Gravitas.Support;

namespace Gravitas;

/// <content>Records body-owned planar attachment state and retained overlaps.</content>
public sealed partial class SolidBody2D
{
    private AttachmentCheckpoint[]? RecordAttachments(IChronicler chronicler)
    {
        bool loading = chronicler.Mode == SerializationMode.Loading;
        int shellCount = _attachments?.Count ?? 0;
        if (!loading && shellCount == 0)
            return null;
        Context.Physics2D.ThrowIfDispatchingAttachments();

        int count = shellCount;
        RecordValues.Look(chronicler, ref count, "ColliderAttachmentCount", 0);
        if (count == 0 && shellCount == 0)
            return null;

        if (loading)
            Context.ThrowIfFixedStepMutationNotAllowed();
        // Older payloads leave the host's authored shells in place with fresh overlap history.
        if (count == 0)
            return Array.Empty<AttachmentCheckpoint>();
        if (count != shellCount)
            throw new InvalidOperationException("The checkpoint requires matching body collider attachment shells.");

        var checkpoints = loading ? new AttachmentCheckpoint[count] : null;
        for (int i = 0; i < count; i++)
        {
            AttachmentCheckpoint checkpoint = RecordAttachment(chronicler, _attachments![i], i, loading);
            if (checkpoints != null)
                checkpoints[i] = checkpoint;
        }

        return checkpoints;
    }

    private AttachmentCheckpoint RecordAttachment(
        IChronicler chronicler, BodyColliderAttachment2D attachment, int index, bool loading)
    {
        string key = "ColliderAttachment" + index.ToString(CultureInfo.InvariantCulture);
        int id = attachment.Id;
        Vector2d localOffset = attachment.LocalOffset;
        Fixed64 radius = attachment.Radius;
        PhysicsLayerMask targetLayers = attachment.TargetLayers;
        Vector2d center = attachment.CommittedCenter;
        RecordValues.Look(chronicler, ref id, key + "Id", 0);
        RecordValues.Look(chronicler, ref localOffset, key + "LocalOffset", Vector2d.Zero);
        RecordValues.Look(chronicler, ref radius, key + "Radius", Fixed64.Zero);
        RecordValues.Look(chronicler, ref targetLayers, key + "TargetLayers", PhysicsLayerMask.None);
        RecordValues.Look(chronicler, ref center, key + "Center", Vector2d.Zero);
        if (loading)
        {
            if (id != attachment.Id)
                throw new InvalidOperationException("The checkpoint requires matching body collider attachment identities.");
            BodyColliderAttachment2D.ValidateGeometry(localOffset, radius);
        }

        ColliderLifetimeToken2D[]? overlaps = RecordAttachmentOverlaps(chronicler, attachment, key, loading);
        return new AttachmentCheckpoint(localOffset, radius, targetLayers, center, overlaps);
    }

    private ColliderLifetimeToken2D[]? RecordAttachmentOverlaps(
        IChronicler chronicler, BodyColliderAttachment2D attachment, string key, bool loading)
    {
        int count = attachment.Overlaps.Count;
        RecordValues.Look(chronicler, ref count, key + "OverlapCount", 0);
        if (loading && (count < 0 || count >= Context.Physics2D.ColliderCount))
            throw new InvalidOperationException("The checkpoint's overlap count must fit the registered target graph.");

        var overlaps = loading ? new ColliderLifetimeToken2D[count] : null;
        for (int i = 0; i < count; i++)
        {
            LSCollider2D? target = loading ? null : attachment.Overlaps[i].Collider;
            RecordLinks.Look(chronicler, ref target, key + "Overlap" + i.ToString(CultureInfo.InvariantCulture));
            if (overlaps != null)
            {
                // A registered target can be disabled between frames and still owe an exit.
                if (target == null || ReferenceEquals(target, Collider)
                    || !Context.Physics2D.TryGetColliderById(target.Id, out LSCollider2D? registered)
                    || !ReferenceEquals(target, registered))
                    throw new InvalidOperationException("A checkpoint overlap must resolve to a registered target in the owning context.");

                overlaps[i] = new ColliderLifetimeToken2D(target);
            }
        }

        if (overlaps != null)
        {
            Array.Sort(overlaps, static (first, second) => BodyColliderAttachment2D.CompareTargets(first.Collider, second.Collider));
            for (int i = 1; i < overlaps.Length; i++)
            {
                if (ReferenceEquals(overlaps[i - 1].Collider, overlaps[i].Collider))
                    throw new InvalidOperationException("A checkpoint cannot repeat an attachment overlap target.");
            }
        }

        return overlaps;
    }

    private void ApplyAttachmentCheckpoints(AttachmentCheckpoint[]? checkpoints)
    {
        if (checkpoints == null)
            return;

        for (int i = 0; i < _attachments!.Count; i++)
        {
            BodyColliderAttachment2D attachment = _attachments[i];
            attachment.Overlaps.Clear();
            if (checkpoints.Length != 0)
            {
                AttachmentCheckpoint checkpoint = checkpoints[i];
                attachment.RestoreConfiguration(checkpoint.LocalOffset, checkpoint.Radius, checkpoint.TargetLayers, checkpoint.Center);
                foreach (ColliderLifetimeToken2D target in checkpoint.Overlaps!)
                    attachment.Overlaps.Add(target);
            }
        }
    }

    private void ContributeAttachmentReplayHash(ref ChronicleHashWriter writer)
    {
        if (_attachments == null || _attachments.Count == 0)
            return;

        writer.WriteSection("body.2d.collider-attachments", 1);
        writer.WriteInt32(_attachments.Count);
        foreach (BodyColliderAttachment2D attachment in _attachments.AsReadOnlySpan())
        {
            writer.WriteInt32(attachment.Id);
            writer.WriteVector2d(attachment.LocalOffset);
            writer.WriteFixed64(attachment.Radius);
            writer.WriteInt32(attachment.TargetLayers.Bits);
            writer.WriteVector2d(attachment.CommittedCenter);
            writer.WriteInt32(attachment.Overlaps.Count);
            foreach (ColliderLifetimeToken2D target in attachment.Overlaps.AsReadOnlySpan())
                writer.WriteInt32(target.Collider.ReplayOrdinal);
        }
    }

    private readonly struct AttachmentCheckpoint
    {
        internal readonly Vector2d LocalOffset;
        internal readonly Fixed64 Radius;
        internal readonly PhysicsLayerMask TargetLayers;
        internal readonly Vector2d Center;
        internal readonly ColliderLifetimeToken2D[]? Overlaps;

        internal AttachmentCheckpoint(Vector2d localOffset, Fixed64 radius, PhysicsLayerMask targetLayers,
            Vector2d center, ColliderLifetimeToken2D[]? overlaps)
        {
            LocalOffset = localOffset;
            Radius = radius;
            TargetLayers = targetLayers;
            Center = center;
            Overlaps = overlaps;
        }
    }
}
