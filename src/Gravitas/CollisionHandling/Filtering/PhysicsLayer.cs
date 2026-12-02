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
/// <remarks>A default value selects layer zero. Serialized indices must be in the range 0 through 31. Field-based restoration bypasses constructor validation, so an out-of-range index can select a different layer when shifted into a mask.</remarks>
[Serializable]
[MemoryPackable]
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

    [JsonInclude]
    [MemoryPackInclude]
    private int _index;

    /// <summary>
    /// Creates a physics layer and optionally registers its display name.
    /// </summary>
    /// <param name="index">Layer index from 0 through 31.</param>
    /// <param name="layerName">Optional display name to register globally. Passing null preserves the existing registration.</param>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside 0 through 31.</exception>
    public PhysicsLayer(int index, string? layerName = null)
    {
        ValidateIndex(index, nameof(index));
        _index = index;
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
        get => _index;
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
        get => 1 << _index;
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
        _index = index;
    }

    /// <summary>Compares the layer index for equality.</summary>
    /// <param name="other">Value to compare.</param>
    /// <returns>True if the other value is a PhysicsLayer with the same layer index.</returns>
    public readonly bool Equals(PhysicsLayer other) => _index == other._index;

    /// <summary>Compares the layer index for equality.</summary>
    /// <param name="obj">Object to compare, or null.</param>
    /// <returns>True if the other value is a PhysicsLayer with the same layer index.</returns>
    public override readonly bool Equals(object? obj) => obj is PhysicsLayer other && Equals(other);

    /// <summary>Returns the hash used for this value.</summary>
    /// <returns>The numeric layer index.</returns>
    public override readonly int GetHashCode() => _index;

    /// <summary>Formats the layer index as a decimal integer.</summary>
    /// <returns>The numeric layer index formatted using the current culture.</returns>
    public override readonly string ToString() => _index.ToString();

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
