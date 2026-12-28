//=======================================================================
// ContactManifold.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Collections;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Materials;

namespace Gravitas.CollisionHandling;

/// <summary>
/// Pair-owned deterministic contact manifold with up to four samples per
/// geometric surface group and no fixed pair-wide group or contact limit.
/// </summary>
/// <remarks>
/// Inspection flattens canonical structural group order, then ascending contact
/// identity within each group. Index zero is not necessarily the deepest contact;
/// use <see cref="PrimaryContact"/> for that purpose. Overflow capacity is retained
/// across updates and resets; reaching a new high-water mark can allocate.
/// </remarks>
public sealed partial class ContactManifold : IEnumerable<ManifoldContact>
{
    /// <summary>Maximum number of point samples retained per geometric surface group.</summary>
    public const int MaxContactsPerGroup = 4;

    private ContactGroup _firstGroup;
    private SwiftCollections.SwiftList<ContactGroup>? _additionalGroups;
    private int _count;
    private long _lastUpdatedFrame = -1;

    /// <summary>Number of independent surface regions currently retained; this has no fixed pair-wide cap.</summary>
    public int GroupCount { get; private set; }

    /// <summary>Gets the first flattened point index of a group in canonical structural order.</summary>
    /// <param name="groupIndex">Zero-based group index, less than the current group count.</param>
    /// <returns>Zero-based index of the group's first sample in the flattened manifold.</returns>
    /// <exception cref="System.IndexOutOfRangeException">The index is outside the active sequence.</exception>
    public int GetGroupStartIndex(int groupIndex)
    {
        ChronicleGuard.ThrowIfListIndexInvalid(groupIndex, GroupCount);
        int start = 0;
        for (int i = 0; i < groupIndex; i++)
            start += GetGroup(i).Count;
        return start;
    }

    /// <summary>Gets the number of retained samples in a group, from one through <see cref="MaxContactsPerGroup"/>.</summary>
    /// <param name="groupIndex">Zero-based group index, less than the current group count.</param>
    /// <returns>Number of retained samples belonging to that group.</returns>
    /// <exception cref="System.IndexOutOfRangeException">The index is outside the active sequence.</exception>
    public int GetGroupContactCount(int groupIndex)
    {
        ChronicleGuard.ThrowIfListIndexInvalid(groupIndex, GroupCount);
        return GetGroup(groupIndex).Count;
    }

    internal ref ContactGroup GetGroup(int index)
    {
        if (index == 0) return ref _firstGroup;
        return ref _additionalGroups!.InnerArray[index - 1];
    }

    internal int FindGroup(in ContactGroupKey key)
    {
        int low = 0, high = GroupCount - 1;
        while (low <= high)
        {
            int middle = low + ((high - low) >> 1);
            int order = GetGroup(middle).Key.CompareTo(key);
            if (order == 0) return middle;
            if (order < 0) low = middle + 1;
            else high = middle - 1;
        }
        return -1;
    }

    internal void ReserveGroups(int capacity)
    {
        ChronicleGuard.ThrowIfNegative(capacity, nameof(capacity));
        if (capacity <= 1) return;
        _additionalGroups ??= new SwiftCollections.SwiftList<ContactGroup>(capacity - 1);
        _additionalGroups.EnsureCapacity(capacity - 1);
    }

    /// <summary>
    /// Total number of active samples across all groups, without a fixed pair-wide cap.
    /// </summary>
    public int Count
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _count;
    }

    /// <summary>
    /// Gets whether this manifold currently contains narrow-phase contact data.
    /// </summary>
    public bool HasContact
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _count > 0;
    }

    /// <summary>
    /// Simulation frame in which the active contacts were last rebuilt.
    /// </summary>
    /// <value>The frame supplied to BeginUpdate, or -1 after a reset.</value>
    public long LastUpdatedFrame
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _lastUpdatedFrame;
    }

    /// <summary>
    /// Deepest contact in the manifold. Ties use the lowest contact identity.
    /// </summary>
    /// <exception cref="System.IndexOutOfRangeException">The manifold is empty.</exception>
    /// <value>The representative contact from the current update. Check HasContact before using its witness.</value>
    public ManifoldContact PrimaryContact
    {
        get
        {
            ChronicleGuard.ThrowIfListIndexInvalid(0, _count);

            ManifoldContact best = _firstGroup[0];
            foreach (ManifoldContact candidate in this)
            {
                if (candidate.Depth > best.Depth
                    || candidate.Depth == best.Depth && candidate.ContactId < best.ContactId)
                {
                    best = candidate;
                }
            }

            return best;
        }
    }

    /// <summary>Gets a contact in flattened structural-group/ascending-contact-identity order.</summary>
    /// <param name="index">Zero-based index into the active contact sequence.</param>
    /// <value>Contact at the flattened index for the current manifold update.</value>
    /// <exception cref="System.IndexOutOfRangeException">The index is outside the active sequence.</exception>
    public ManifoldContact this[int index]
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get
        {
            int firstCount = _firstGroup.Count;
            if ((uint)index < (uint)firstCount)
                return _firstGroup[index];

            ChronicleGuard.ThrowIfListIndexInvalid(index, _count);
            index -= firstCount;
            // Active groups have positive counts that sum to the validated count.
            ContactGroup[] additional = _additionalGroups!.InnerArray;
            int group = 0;
            ref ContactGroup current = ref additional[0];
            while (index >= current.Count)
            {
                index -= current.Count;
                current = ref additional[++group];
            }
            return current[index];
        }
    }

    /// <summary>
    /// Clears contacts and records the frame for a new narrow-phase pass.
    /// </summary>
    /// <param name="frame">Fixed simulation frame associated with this update.</param>
    public void BeginUpdate(long frame)
    {
        ClearContacts();
        _lastUpdatedFrame = frame;
    }

    /// <summary>
    /// Clears all contact data.
    /// </summary>
    public void Reset()
    {
        ClearContacts();
        _lastUpdatedFrame = -1;
    }

    /// <summary>
    /// Replaces the manifold with one contact.
    /// </summary>
    /// <param name="pointA">World-space witness on the corresponding participant.</param>
    /// <param name="pointB">World-space witness on the corresponding participant.</param>
    /// <param name="depth">Penetration depth in world units.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    public void SetContact(Vector3d pointA, Vector3d pointB, Fixed64 depth, Vector3d normal)
    {
        ClearContacts();
        AddContact(pointA, pointB, depth, normal);
    }

    /// <summary>
    /// Replaces the manifold with one rigid-frame contact.
    /// </summary>
    /// <param name="anchorA">Relative witness on the corresponding participant, retaining its reference frame.</param>
    /// <param name="anchorB">Relative witness on the corresponding participant, retaining its reference frame.</param>
    /// <param name="depth">Penetration depth in world units.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    /// <param name="depthIsClamped">Whether the stored depth is the saturated representation of a larger penetration.</param>
    public void SetContact(
        ContactAnchor anchorA,
        ContactAnchor anchorB,
        Fixed64 depth,
        Vector3d normal,
        bool depthIsClamped = false)
    {
        ClearContacts();
        AddContact(anchorA, anchorB, depth, normal, depthIsClamped);
    }

    /// <summary>
    /// Adds a contact, keeping up to four samples in the default surface group and exposing them by stable contact identity.
    /// </summary>
    /// <param name="pointA">World-space witness on the corresponding participant.</param>
    /// <param name="pointB">World-space witness on the corresponding participant.</param>
    /// <param name="depth">Penetration depth in world units.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    public void AddContact(Vector3d pointA, Vector3d pointB, Fixed64 depth, Vector3d normal)
    {
        AddContact(
            ContactAnchor.FromWorldPoint(pointA),
            ContactAnchor.FromWorldPoint(pointB),
            depth,
            normal);
    }

    /// <summary>
    /// Adds a rigid-frame contact, keeping up to four samples in the default surface group and
    /// exposing them by stable anchor identity.
    /// </summary>
    /// <param name="anchorA">Relative witness on the corresponding participant, retaining its reference frame.</param>
    /// <param name="anchorB">Relative witness on the corresponding participant, retaining its reference frame.</param>
    /// <param name="depth">Penetration depth in world units.</param>
    /// <param name="normal">Surface or contact normal in world axes.</param>
    /// <param name="depthIsClamped">Whether the stored depth is the saturated representation of a larger penetration.</param>
    public void AddContact(
        ContactAnchor anchorA,
        ContactAnchor anchorB,
        Fixed64 depth,
        Vector3d normal,
        bool depthIsClamped = false)
    {
        AddContactCore(
            anchorA,
            anchorB,
            depth,
            normal,
            hasMaterialOverride: false,
            default,
            default,
            depthIsClamped,
            featureNamespaceA: 0,
            featureNamespaceB: 0);
    }

    internal void AddContact(
        Vector3d pointA,
        Vector3d pointB,
        Fixed64 depth,
        Vector3d normal,
        PhysicsMaterial materialA,
        PhysicsMaterial materialB,
        bool depthIsClamped = false)
    {
        AddContactCore(
            ContactAnchor.FromWorldPoint(pointA),
            ContactAnchor.FromWorldPoint(pointB),
            depth,
            normal,
            hasMaterialOverride: true,
            materialA,
            materialB,
            depthIsClamped,
            featureNamespaceA: 0,
            featureNamespaceB: 0);
    }

    internal void AddContact(
        ContactAnchor anchorA,
        ContactAnchor anchorB,
        Fixed64 depth,
        Vector3d normal,
        PhysicsMaterial materialA,
        PhysicsMaterial materialB,
        bool depthIsClamped = false,
        int featureNamespaceA = 0,
        int featureNamespaceB = 0,
        ContactGroupKey group = default,
        int sampleIdentity = 0,
        ulong? contactIdentity = null)
    {
        AddContactCore(
            anchorA,
            anchorB,
            depth,
            normal,
            hasMaterialOverride: true,
            materialA,
            materialB,
            depthIsClamped,
            featureNamespaceA,
            featureNamespaceB,
            group, sampleIdentity, contactIdentity);
    }

    private void AddContactCore(
        ContactAnchor anchorA,
        ContactAnchor anchorB,
        Fixed64 depth,
        Vector3d normal,
        bool hasMaterialOverride,
        PhysicsMaterial materialA,
        PhysicsMaterial materialB,
        bool depthIsClamped,
        int featureNamespaceA,
        int featureNamespaceB,
        ContactGroupKey group = default,
        int sampleIdentity = 0,
        ulong? contactIdentity = null)
    {
        ulong contactId = contactIdentity ?? CreateContactId(
            anchorA,
            featureNamespaceA,
            anchorB,
            featureNamespaceB);
        // A continuous normal family can share paired anchors at zero depth.
        // Keep its reduced directions as distinct rows inside one feature group.
        if (sampleIdentity != 0) Mix(ref contactId, sampleIdentity);
        var contact = new ManifoldContact(
            contactId,
            anchorA,
            anchorB,
            depth,
            normal,
            hasMaterialOverride,
            materialA,
            materialB,
            depthIsClamped,
            featureNamespaceA,
            featureNamespaceB);

        AddContact(group.Remap(featureNamespaceA, featureNamespaceB, reverse: false), contact);
    }

    internal void AddContact(in ContactGroupKey key, in ManifoldContact contact)
    {
        if (GroupCount == 0)
        {
            _firstGroup.Key = key;
            _count = _firstGroup.Add(contact);
            GroupCount = 1;
            return;
        }

        int group = 0;
        while (group < GroupCount && GetGroup(group).Key.CompareTo(key) < 0)
            group++;
        if (group == GroupCount || GetGroup(group).Key.CompareTo(key) != 0)
        {
            ReserveGroups(GroupCount + 1);
            _additionalGroups!.Add(default);
            for (int i = GroupCount; i > group; i--)
                GetGroup(i) = GetGroup(i - 1);
            GetGroup(group) = new ContactGroup { Key = key };
            GroupCount++;
        }
        _count += GetGroup(group).Add(contact);
    }

    internal void CopyFrom(ContactManifold source, long frame)
    {
        if (ReferenceEquals(this, source)) return;
        BeginUpdate(frame);
        ReserveGroups(source.GroupCount);
        for (int i = 0; i < source.GroupCount; i++)
        {
            if (i == 0) _firstGroup = source.GetGroup(i);
            else _additionalGroups!.Add(source.GetGroup(i));
        }
        GroupCount = source.GroupCount;
        _count = source._count;
    }

    internal bool HasSameContacts(ContactManifold source)
    {
        if (GroupCount != source.GroupCount) return false;
        for (int group = 0; group < GroupCount; group++)
        {
            ref ContactGroup previous = ref GetGroup(group);
            ref ContactGroup incoming = ref source.GetGroup(group);
            if (previous.Key.CompareTo(incoming.Key) != 0 || previous.Count != incoming.Count) return false;
            for (int index = 0; index < previous.Count; index++)
                if (!SameConstraint(previous[index], incoming[index])) return false;
        }
        return true;
    }

    private static bool SameConstraint(in ManifoldContact previous, in ManifoldContact incoming) =>
        previous.ContactId == incoming.ContactId && previous.FeatureNamespaceA == incoming.FeatureNamespaceA
        && previous.FeatureNamespaceB == incoming.FeatureNamespaceB && previous.Normal == incoming.Normal
        && previous.Depth == incoming.Depth && previous.DepthIsClamped == incoming.DepthIsClamped
        && previous.HasMaterialOverride == incoming.HasMaterialOverride
        && previous.MaterialA == incoming.MaterialA && previous.MaterialB == incoming.MaterialB
        && SamePoint(previous.AnchorA, incoming.AnchorA) && SamePoint(previous.AnchorB, incoming.AnchorB);

    private static bool SamePoint(in ContactAnchor previous, in ContactAnchor incoming)
    {
        ExactLever3D delta = previous.GetLeverFrom(incoming);
        return delta.XNumerator.IsZero && delta.YNumerator.IsZero && delta.ZNumerator.IsZero;
    }

    internal bool ReferencesSuppliers(SwiftCollections.SwiftHashSet<int> suppliers, bool first, int fallbackSource)
    {
        for (int group = 0; group < GroupCount; group++)
        {
            ContactGroupKey key = GetGroup(group).Key;
            int source = first ? key.SourceIdA : key.SourceIdB;
            if (suppliers.Contains(source == 0 ? fallbackSource : source)) return true;
        }
        return false;
    }

    private void ClearContacts()
    {
        _count = GroupCount = 0;
        // Inactive samples contain only values. Overwrite them as the group fills.
        _firstGroup.Count = 0;
        _additionalGroups?.FastClear();
    }

    /// <summary>Returns an allocation-free enumerator over the active contacts.</summary>
    /// <returns>Enumerator over the current flattened contact sequence.</returns>
    /// <remarks>The enumerator reads live manifold storage. Finish enumeration before adding contacts, resetting, or starting another update.</remarks>
    public Enumerator GetEnumerator() => new(this);

    /// <summary>Enumerates the current contacts in flattened manifold order.</summary>
    /// <returns>An enumerator over the live manifold. Finish iterating before its next update.</returns>
    IEnumerator<ManifoldContact> IEnumerable<ManifoldContact>.GetEnumerator() => GetEnumerator();
    /// <summary>Enumerates the current contacts in flattened manifold order.</summary>
    /// <returns>An enumerator over the live manifold. Finish iterating before its next update.</returns>
    IEnumerator IEnumerable.GetEnumerator() => GetEnumerator();

    internal static ulong RemapContactIdentity(ulong contactId, int namespaceA, int namespaceB)
    {
        // Group provenance carries the ordered owners. Identity remains
        // invariant when compound dispatch reverses the paired anchors.
        Mix(ref contactId, System.Math.Min(namespaceA, namespaceB));
        Mix(ref contactId, System.Math.Max(namespaceA, namespaceB));
        return contactId;
    }

    internal static ulong CreateContactId(
        ContactAnchor anchorA,
        int featureNamespaceA,
        ContactAnchor anchorB,
        int featureNamespaceB)
    {
        if (CompareLocalFeature(
                featureNamespaceB,
                anchorB,
                featureNamespaceA,
                anchorA) < 0)
        {
            (anchorA, anchorB) = (anchorB, anchorA);
            (featureNamespaceA, featureNamespaceB) =
                (featureNamespaceB, featureNamespaceA);
        }

        ulong hash = 14695981039346656037UL;
        Mix(ref hash, featureNamespaceA);
        MixLocalFeature(ref hash, anchorA);
        Mix(ref hash, featureNamespaceB);
        MixLocalFeature(ref hash, anchorB);
        return hash;
    }

    private static int CompareLocalFeature(
        int leftNamespace,
        ContactAnchor left,
        int rightNamespace,
        ContactAnchor right)
    {
        int comparison = leftNamespace.CompareTo(rightNamespace);
        return comparison != 0
            ? comparison
            : left.CompareLocalFeature(right);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    private static void Mix(ref ulong hash, long value)
    {
        unchecked
        {
            hash ^= (ulong)value;
            hash *= 1099511628211UL;
        }
    }

    private static void MixLocalFeature(
        ref ulong hash,
        ContactAnchor anchor)
    {
        Mix(
            ref hash,
            unchecked((long)anchor.GetLocalFeatureHash64()));
    }


}
