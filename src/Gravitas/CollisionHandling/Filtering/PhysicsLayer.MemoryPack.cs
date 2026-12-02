//=======================================================================
// PhysicsLayer.MemoryPack.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Buffers;
using MemoryPack;
using MemoryPack.Formatters;
using MemoryPack.Internal;

namespace Gravitas.Support;

/// <content>Preserves the four-byte MemoryPack layer format and validates restored indices.</content>
public partial struct PhysicsLayer : IMemoryPackable<PhysicsLayer>
{
    /// <summary>Registers the four-byte layer formatter and its array formatter.</summary>
    [Preserve]
#if NET7_0_OR_GREATER
    static void IMemoryPackFormatterRegister.RegisterFormatter()
#else
    public static void RegisterFormatter()
#endif
    {
        if (!MemoryPackFormatterProvider.IsRegistered<PhysicsLayer>())
#if NET7_0_OR_GREATER
            MemoryPackFormatterProvider.Register(new MemoryPackableFormatter<PhysicsLayer>());
#else
            MemoryPackFormatterProvider.Register(new LayerFormatter());
#endif
        if (!MemoryPackFormatterProvider.IsRegistered<PhysicsLayer[]>())
            MemoryPackFormatterProvider.Register(new ArrayFormatter<PhysicsLayer>());
    }

    /// <summary>Writes a layer using its original four-byte signed index.</summary>
    /// <typeparam name="TBufferWriter">Type of the destination buffer writer.</typeparam>
    /// <param name="writer">Writer to append the index to.</param>
    /// <param name="value">Layer to serialize.</param>
    [Preserve]
#if NET7_0_OR_GREATER
    static void IMemoryPackable<PhysicsLayer>.Serialize<TBufferWriter>(ref MemoryPackWriter<TBufferWriter> writer, scoped ref PhysicsLayer value)
#else
    public static void Serialize<TBufferWriter>(ref MemoryPackWriter<TBufferWriter> writer, scoped ref PhysicsLayer value)
        where TBufferWriter : class, IBufferWriter<byte>
#endif
        => writer.WriteUnmanaged(value.Index);

    /// <summary>Reads and validates the four-byte index before replacing the destination layer.</summary>
    /// <param name="reader">Reader positioned at the layer index.</param>
    /// <param name="value">Destination layer. A rejected index preserves the previous value.</param>
    /// <exception cref="ArgumentOutOfRangeException">The stored index is outside 0 through 31.</exception>
    [Preserve]
#if NET7_0_OR_GREATER
    static void IMemoryPackable<PhysicsLayer>.Deserialize(ref MemoryPackReader reader, scoped ref PhysicsLayer value)
#else
    public static void Deserialize(ref MemoryPackReader reader, scoped ref PhysicsLayer value)
#endif
        => value.Set(reader.ReadUnmanaged<int>());

#if !NET7_0_OR_GREATER
    [Preserve]
    private sealed class LayerFormatter : MemoryPackFormatter<PhysicsLayer>
    {
        public override void Serialize<TBufferWriter>(ref MemoryPackWriter<TBufferWriter> writer, scoped ref PhysicsLayer value)
            => PhysicsLayer.Serialize(ref writer, ref value);

        public override void Deserialize(ref MemoryPackReader reader, scoped ref PhysicsLayer value)
            => PhysicsLayer.Deserialize(ref reader, ref value);
    }
#endif
}
