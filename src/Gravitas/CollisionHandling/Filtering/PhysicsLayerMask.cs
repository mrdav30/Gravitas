//=======================================================================
// PhysicsLayerMask.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using System.Text.Json.Serialization;
using MemoryPack;

namespace Gravitas.Support;

/// <summary>
/// Represents an include mask for physics layer queries and filters.
/// </summary>
[Serializable]
[MemoryPackable]
public partial struct PhysicsLayerMask : IEquatable<PhysicsLayerMask>
{
    [JsonInclude]
    [MemoryPackInclude]
    private int _bits;

    /// <summary>
    /// Creates an include mask from its raw bit field.
    /// </summary>
    /// <param name="bits">Signed 32-bit field. Bit zero selects layer 0 and the sign bit selects layer 31.</param>
    public PhysicsLayerMask(int bits)
    {
        _bits = bits;
    }

    /// <summary>
    /// Gets the raw include-mask bits.
    /// </summary>
    /// <value>A set bit includes the corresponding layer. Zero is the default mask.</value>
    [JsonIgnore]
    [MemoryPackIgnore]
    public readonly int Bits
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _bits;
    }

    /// <summary>
    /// Gets a mask that includes no physics layers.
    /// </summary>
    /// <value>Zero bits set.</value>
    [JsonIgnore]
    [MemoryPackIgnore]
    public static PhysicsLayerMask None => new(0);

    /// <summary>
    /// Gets a mask that includes every physics layer.
    /// </summary>
    /// <value>All 32 bits set, including the sign bit.</value>
    [JsonIgnore]
    [MemoryPackIgnore]
    public static PhysicsLayerMask All => new(-1);

    /// <summary>
    /// Determines whether this mask includes the specified layer.
    /// </summary>
    /// <param name="layer">Layer whose bit is selected.</param>
    /// <returns>True if the corresponding bit is set.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly bool Includes(PhysicsLayer layer) => (_bits & layer.MaskBit) != 0;

    /// <summary>
    /// Determines whether this mask includes the specified layer index.
    /// </summary>
    /// <param name="layerIndex">Layer index from 0 through 31.</param>
    /// <returns>True if the corresponding bit is set.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside 0 through 31.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public readonly bool Includes(int layerIndex) => Includes(new PhysicsLayer(layerIndex));

    /// <summary>Compares the 32 mask bits for equality.</summary>
    /// <param name="other">Value to compare.</param>
    /// <returns>True if the other value is a PhysicsLayerMask with the same 32 mask bits.</returns>
    public readonly bool Equals(PhysicsLayerMask other) => _bits == other._bits;

    /// <summary>Compares the 32 mask bits for equality.</summary>
    /// <param name="obj">Object to compare, or null.</param>
    /// <returns>True if the other value is a PhysicsLayerMask with the same 32 mask bits.</returns>
    public override readonly bool Equals(object? obj) => obj is PhysicsLayerMask other && Equals(other);

    /// <summary>Returns the hash used for this value.</summary>
    /// <returns>The raw signed bit field.</returns>
    public override readonly int GetHashCode() => _bits;

    /// <summary>Formats the 32 mask bits as a decimal integer.</summary>
    /// <returns>The signed mask bits formatted using the current culture.</returns>
    public override readonly string ToString() => _bits.ToString();

    /// <summary>
    /// Creates an include mask containing one layer index.
    /// </summary>
    /// <param name="layerIndex">Layer index from 0 through 31.</param>
    /// <returns>A mask with exactly one bit set.</returns>
    /// <exception cref="ArgumentOutOfRangeException">The index is outside 0 through 31.</exception>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static PhysicsLayerMask FromLayer(int layerIndex) => FromLayer(new PhysicsLayer(layerIndex));

    /// <summary>
    /// Creates an include mask containing one layer.
    /// </summary>
    /// <param name="layer">Layer whose bit is selected.</param>
    /// <returns>A mask with exactly one bit set.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public static PhysicsLayerMask FromLayer(PhysicsLayer layer) => new(layer.MaskBit);

    /// <summary>
    /// Creates an include mask containing the specified layers.
    /// </summary>
    /// <param name="layers">Layers to include. The array is read during the call and duplicate indices have no additional effect.</param>
    /// <returns>The union of the selected bits, or None for an empty array.</returns>
    /// <exception cref="NullReferenceException">The supplied array is null.</exception>
    public static PhysicsLayerMask FromLayers(params PhysicsLayer[] layers)
    {
        int bits = 0;
        for (int i = 0; i < layers.Length; i++)
            bits |= layers[i].MaskBit;

        return new PhysicsLayerMask(bits);
    }

    /// <summary>
    /// Creates an include mask containing every layer except those specified.
    /// </summary>
    /// <param name="excludedLayers">Layers to omit. The array is read during the call and duplicate indices have no additional effect.</param>
    /// <returns>A mask containing every other layer, or All for an empty array.</returns>
    /// <exception cref="NullReferenceException">The supplied array is null.</exception>
    public static PhysicsLayerMask Excluding(params PhysicsLayer[] excludedLayers)
    {
        int bits = -1;
        for (int i = 0; i < excludedLayers.Length; i++)
            bits &= ~excludedLayers[i].MaskBit;

        return new PhysicsLayerMask(bits);
    }

    /// <summary>
    /// Determines whether two layer masks contain the same bits.
    /// </summary>
    /// <param name="left">First operand.</param>
    /// <param name="right">Second operand.</param>
    /// <returns>True if both operands have the same 32 mask bits.</returns>
    public static bool operator ==(PhysicsLayerMask left, PhysicsLayerMask right) => left.Equals(right);

    /// <summary>
    /// Determines whether two layer masks contain different bits.
    /// </summary>
    /// <param name="left">First operand.</param>
    /// <param name="right">Second operand.</param>
    /// <returns>True if the operands differ in their 32 mask bits.</returns>
    public static bool operator !=(PhysicsLayerMask left, PhysicsLayerMask right) => !left.Equals(right);
}
