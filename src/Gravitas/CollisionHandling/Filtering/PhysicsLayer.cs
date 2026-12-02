//=======================================================================
// PhysicsLayer.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using System.Text.Json.Serialization;
using MemoryPack;
using SwiftCollections;

namespace Gravitas.Support;

/// <summary>
/// Identifies one physics layer by index.
/// </summary>
/// <remarks>A default value selects layer zero. JSON and standard-package MemoryPack readers reject indices outside 0 through 31.
/// This value type contains a managed reference. Persist the numeric index when a host requires an unmanaged layout.</remarks>
[Serializable]
[MemoryPackable(GenerateType.NoGenerate)]
public partial struct PhysicsLayer : IEquatable<PhysicsLayer>
{
    /// <summary>
    /// Minimum valid physics layer index.
    /// </summary>
    public const int MinIndex = 0;

    /// <summary>
    /// Maximum valid physics layer index.
    /// </summary>
    public const int MaxIndex = 31;

    // A managed slot keeps MemoryPack from bypassing the formatter with an unmanaged copy.
    // All instances share these immutable slots, including copies later changed through Set.
    [Serializable]
    private sealed class LayerSlot
    {
        internal readonly int Index;

        internal LayerSlot(int index) => Index = index;
    }

    private static readonly LayerSlot[] Slots = CreateSlots();
    private LayerSlot? _slot;

    // Keep the original JSON member name subject to the caller's naming policy.
    [JsonInclude]
    private int _index
    {
        readonly get => Index;
        set => Set(value);
    }

    private static LayerSlot[] CreateSlots()
    {
        var slots = new LayerSlot[MaxIndex + 1];
        for (int i = 0; i < slots.Length; i++)
            slots[i] = new LayerSlot(i);
        return slots;
    }

    /// <summary>
    /// Creates a physics layer and optionally registers its display name.
    /// </summary>
    /// <param name="index">Layer index from 0 through 31.</param>
    /// <param name="layerName">Optional display name to register globally. Passing null preserves the existing registration.</param>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside 0 through 31.</exception>
    public PhysicsLayer(int index, string? layerName = null)
    {
        Set(index);
        if (layerName != null)
            LayerNamesCache[index] = layerName;
    }

    /// <summary>
    /// Gets the layer index.
    /// </summary>
    /// <value>Zero for a default-initialized layer.</value>
    [JsonIgnore]
    [MemoryPackIgnore]
    public readonly int Index
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _slot?.Index ?? MinIndex;
    }

    /// <summary>
    /// Gets the single bit corresponding to this layer index.
    /// </summary>
    /// <value>One shifted left by the index. Layer 31 sets the sign bit.</value>
    [JsonIgnore]
    [MemoryPackIgnore]
    public readonly int MaskBit
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => 1 << Index;
    }

    /// <summary>
    /// Replaces the layer index after validating its range.
    /// </summary>
    /// <param name="index">Layer index from 0 through 31.</param>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside 0 through 31.</exception>
    /// <remarks>On validation failure the previous index is preserved. Changing this value leaves registered names in place.</remarks>
    public void Set(int index)
    {
        ValidateIndex(index, nameof(index));
        _slot = Slots[index];
    }

    /// <summary>Compares the layer index for equality.</summary>
    /// <param name="other">Value to compare.</param>
    /// <returns>True if the other value is a PhysicsLayer with the same layer index.</returns>
    public readonly bool Equals(PhysicsLayer other) => Index == other.Index;

    /// <summary>Compares the layer index for equality.</summary>
    /// <param name="obj">Object to compare, or null.</param>
    /// <returns>True if the other value is a PhysicsLayer with the same layer index.</returns>
    public override readonly bool Equals(object? obj) => obj is PhysicsLayer other && Equals(other);

    /// <summary>Returns the hash used for this value.</summary>
    /// <returns>The numeric layer index.</returns>
    public override readonly int GetHashCode() => Index;

    /// <summary>Formats the layer index as a decimal integer.</summary>
    /// <returns>The numeric layer index formatted using the current culture.</returns>
    public override readonly string ToString() => Index.ToString();

    /// <summary>
    /// Determines whether two physics layers have the same index.
    /// </summary>
    /// <param name="left">First operand.</param>
    /// <param name="right">Second operand.</param>
    /// <returns>True if both operands have the same layer index.</returns>
    public static bool operator ==(PhysicsLayer left, PhysicsLayer right) => left.Equals(right);

    /// <summary>
    /// Determines whether two physics layers have different indices.
    /// </summary>
    /// <param name="left">First operand.</param>
    /// <param name="right">Second operand.</param>
    /// <returns>True if the operands differ in their layer index.</returns>
    public static bool operator !=(PhysicsLayer left, PhysicsLayer right) => !left.Equals(right);

    /// <summary>
    /// Maps registered layer indices to their names.
    /// </summary>
    /// <remarks>Shared by all contexts. Registering a name for an existing index replaces its previous name.</remarks>
    public static SwiftDictionary<int, string> LayerNamesCache = new();

    /// <summary>
    /// Given a layer number, returns the registered layer name.
    /// </summary>
    /// <param name="layer">Index to look up in the shared display-name registry.</param>
    /// <returns>The registered name, or null if the registry has no entry for the supplied key.</returns>
    public static string? LayerToName(int layer)
    {
        if (LayerNamesCache.TryGetValue(layer, out string name))
            return name;
        return null;
    }

    /// <summary>
    /// Given a layer name, returns the registered layer index or -1 if the layer name is invalid.
    /// </summary>
    /// <param name="layerName">Display name to match using case-sensitive string equality.</param>
    /// <returns>The first matching key in registry enumeration order, or -1 when no name matches.</returns>
    public static int NameToLayer(string layerName)
    {
        foreach (var kvp in LayerNamesCache)
        {
            if (kvp.Value == layerName)
                return kvp.Key;
        }

        return -1;
    }

    private static void ValidateIndex(int index, string paramName)
    {
        ChronicleGuard.ThrowIfArgumentOutOfRange(
            index < MinIndex || index > MaxIndex,
            index,
            paramName,
            "Physics layer index must be between 0 and 31 inclusive.");
    }
}
