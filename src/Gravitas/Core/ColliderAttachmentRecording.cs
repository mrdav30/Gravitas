//=======================================================================
// ColliderAttachmentRecording.cs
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
using SwiftCollections;

namespace Gravitas;

/// <summary>Owns checkpoint validation and replay identity for both native attachment dimensions.</summary>
internal static class ColliderAttachmentRecording<TVector, TCollider>
    where TVector : struct
    where TCollider : class, IPhysicsColliderRegistryItem
{
    internal delegate void VectorWriter(ref ChronicleHashWriter writer, TVector vector);

    internal static Checkpoint[]? Record<TAttachment>(
        IChronicler chronicler, GravitasWorldContext context, TCollider owner,
        SwiftList<TAttachment>? attachments, ColliderRegistry<TCollider> registry,
        Action<TVector, Fixed64> validateGeometry)
        where TAttachment : class, IColliderAttachmentRecord<TVector, TCollider>
    {
        bool loading = chronicler.Mode == SerializationMode.Loading;
        int shellCount = attachments?.Count ?? 0;
        if (!loading && shellCount == 0)
            return null;
        context.ThrowIfDispatchingColliderAttachments();

        int count = shellCount;
        RecordValues.Look(chronicler, ref count, "ColliderAttachmentCount", 0);
        if (count == 0 && shellCount == 0)
            return null;

        if (loading)
            context.ThrowIfFixedStepMutationNotAllowed();
        // Older payloads leave the host's authored shells in place with fresh overlap history.
        if (count == 0)
            return Array.Empty<Checkpoint>();
        if (count != shellCount)
            throw new InvalidOperationException("The checkpoint requires matching body collider attachment shells.");

        var checkpoints = loading ? new Checkpoint[count] : null;
        for (int i = 0; i < count; i++)
        {
            Checkpoint checkpoint = RecordAttachment(chronicler, attachments![i], i, loading,
                owner, registry, validateGeometry);
            if (checkpoints != null)
                checkpoints[i] = checkpoint;
        }

        return checkpoints;
    }

    private static Checkpoint RecordAttachment<TAttachment>(IChronicler chronicler, TAttachment attachment,
        int index, bool loading, TCollider owner, ColliderRegistry<TCollider> registry,
        Action<TVector, Fixed64> validateGeometry)
        where TAttachment : class, IColliderAttachmentRecord<TVector, TCollider>
    {
        string key = "ColliderAttachment" + index.ToString(CultureInfo.InvariantCulture);
        int id = attachment.Id;
        TVector localOffset = attachment.LocalOffset;
        Fixed64 radius = attachment.Radius;
        PhysicsLayerMask targetLayers = attachment.TargetLayers;
        TVector center = attachment.CommittedCenter;
        RecordValues.Look(chronicler, ref id, key + "Id", 0);
        RecordValues.Look(chronicler, ref localOffset, key + "LocalOffset", default);
        RecordValues.Look(chronicler, ref radius, key + "Radius", Fixed64.Zero);
        RecordValues.Look(chronicler, ref targetLayers, key + "TargetLayers", PhysicsLayerMask.None);
        RecordValues.Look(chronicler, ref center, key + "Center", default);
        if (loading)
        {
            if (id != attachment.Id)
                throw new InvalidOperationException("The checkpoint requires matching body collider attachment identities.");
            validateGeometry(localOffset, radius);
        }

        TCollider[]? overlaps = RecordOverlaps(chronicler, attachment.Overlaps, key, loading, owner, registry);
        return new Checkpoint(localOffset, radius, targetLayers, center, overlaps);
    }

    private static TCollider[]? RecordOverlaps(IChronicler chronicler, SwiftList<TCollider> history,
        string key, bool loading, TCollider owner, ColliderRegistry<TCollider> registry)
    {
        int count = history.Count;
        RecordValues.Look(chronicler, ref count, key + "OverlapCount", 0);
        if (loading && (count < 0 || count >= registry.Count))
            throw new InvalidOperationException("The checkpoint's overlap count must fit the registered target graph.");

        var overlaps = loading ? new TCollider[count] : null;
        for (int i = 0; i < count; i++)
        {
            TCollider? target = loading ? null : history[i];
            RecordLinks.Look(chronicler, ref target, key + "Overlap" + i.ToString(CultureInfo.InvariantCulture));
            if (overlaps != null)
            {
                // A registered target can be disabled between frames and still owe an exit.
                if (target == null || ReferenceEquals(target, owner)
                    || !registry.TryGetById(target.Id, out TCollider? registered)
                    || !ReferenceEquals(target, registered))
                    throw new InvalidOperationException("A checkpoint overlap must resolve to a registered target in the owning context.");

                overlaps[i] = target;
            }
        }

        if (overlaps != null)
        {
            Array.Sort(overlaps, static (first, second) => default(ReplayOrderComparer<TCollider>).Compare(first, second));
            for (int i = 1; i < overlaps.Length; i++)
            {
                if (ReferenceEquals(overlaps[i - 1], overlaps[i]))
                    throw new InvalidOperationException("A checkpoint cannot repeat an attachment overlap target.");
            }
        }

        return overlaps;
    }

    internal static void Apply<TAttachment>(SwiftList<TAttachment>? attachments, Checkpoint[]? checkpoints)
        where TAttachment : class, IColliderAttachmentRecord<TVector, TCollider>
    {
        if (checkpoints == null)
            return;

        for (int i = 0; i < attachments!.Count; i++)
        {
            TAttachment attachment = attachments[i];
            attachment.Overlaps.Clear();
            if (checkpoints.Length != 0)
            {
                Checkpoint checkpoint = checkpoints[i];
                attachment.RestoreConfiguration(checkpoint.LocalOffset, checkpoint.Radius, checkpoint.TargetLayers, checkpoint.Center);
                foreach (TCollider target in checkpoint.Overlaps!)
                    attachment.Overlaps.Add(target);
            }
        }
    }

    internal static void ContributeReplayHash<TAttachment>(ref ChronicleHashWriter writer,
        SwiftList<TAttachment>? attachments, string section, VectorWriter writeVector)
        where TAttachment : class, IColliderAttachmentRecord<TVector, TCollider>
    {
        if (attachments == null || attachments.Count == 0)
            return;

        writer.WriteSection(section, 1);
        writer.WriteInt32(attachments.Count);
        foreach (TAttachment attachment in attachments.AsReadOnlySpan())
        {
            writer.WriteInt32(attachment.Id);
            writeVector(ref writer, attachment.LocalOffset);
            writer.WriteFixed64(attachment.Radius);
            writer.WriteInt32(attachment.TargetLayers.Bits);
            writeVector(ref writer, attachment.CommittedCenter);
            writer.WriteInt32(attachment.Overlaps.Count);
            foreach (TCollider target in attachment.Overlaps.AsReadOnlySpan())
                writer.WriteInt32(target.ReplayOrdinal);
        }
    }

    internal readonly struct Checkpoint
    {
        internal readonly TVector LocalOffset;
        internal readonly Fixed64 Radius;
        internal readonly PhysicsLayerMask TargetLayers;
        internal readonly TVector Center;
        internal readonly TCollider[]? Overlaps;

        internal Checkpoint(TVector localOffset, Fixed64 radius, PhysicsLayerMask targetLayers,
            TVector center, TCollider[]? overlaps)
        {
            LocalOffset = localOffset;
            Radius = radius;
            TargetLayers = targetLayers;
            Center = center;
            Overlaps = overlaps;
        }
    }
}
