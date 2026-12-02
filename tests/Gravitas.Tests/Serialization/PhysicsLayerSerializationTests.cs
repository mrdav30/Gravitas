using System;
using System.Text.Json;
using Chronicler;
using Chronicler.Serialization;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
#if !GRAVITAS_DISABLE_MEMORYPACK
using MemoryPack;
#endif
using Xunit;

namespace Gravitas.Tests.Serialization;

public sealed class PhysicsLayerSerializationTests
{
#if !GRAVITAS_DISABLE_MEMORYPACK
    [Theory]
    [InlineData(-1)]
    [InlineData(32)]
    public void LayerMemoryPack_ShouldRejectInvalidIndexBeforeReplacingValue(int index)
    {
        byte[] bytes = MemoryPackSerializer.Serialize(index);
        PhysicsLayer layer = new(7);

        Assert.Throws<ArgumentOutOfRangeException>(() => MemoryPackSerializer.Deserialize(bytes, ref layer));
        Assert.Equal(7, layer.Index);
        Assert.Throws<ArgumentOutOfRangeException>(() => MemoryPackSerializer.Deserialize<PhysicsLayer[]>(MemoryPackSerializer.Serialize(new[] { 0, index })));
    }

    [Fact]
    public void LayerMemoryPack_ShouldPreserveLegacyScalarAndArrayBytes()
    {
        int[] indices = { 0, 31 };
        foreach (int index in indices)
        {
            byte[] bytes = BitConverter.GetBytes(index);
            PhysicsLayer layer = MemoryPackSerializer.Deserialize<PhysicsLayer>(bytes);
            Assert.Equal(index, layer.Index);
            Assert.Equal(1 << index, layer.MaskBit);
            Assert.Equal(bytes, MemoryPackSerializer.Serialize(layer));
        }

        byte[] array = MemoryPackSerializer.Serialize(indices);
        PhysicsLayer[] layers = MemoryPackSerializer.Deserialize<PhysicsLayer[]>(array)!;
        Assert.Equal(new[] { new PhysicsLayer(0), new PhysicsLayer(31) }, layers);
        Assert.Equal(array, MemoryPackSerializer.Serialize(layers));

        MemoryPackFormatterProvider.Register<PhysicsLayer>();
        Assert.Equal(layers, MemoryPackSerializer.Deserialize<PhysicsLayer[]>(array));
    }
#endif

    [Theory]
    [InlineData(-1)]
    [InlineData(32)]
    public void LayerJson_ShouldRejectInvalidStoredIndex(int index)
    {
        string json = $$"""{"_index":{{index}}}""";
        Assert.Throws<ArgumentOutOfRangeException>(() => JsonSerializer.Deserialize<PhysicsLayer>(json));
    }

    [Theory]
    [InlineData(0)]
    [InlineData(31)]
    public void LayerJson_ShouldPreserveLegacyIndexAndMask(int index)
    {
        string json = $$"""{"_index":{{index}}}""";
        PhysicsLayer layer = JsonSerializer.Deserialize<PhysicsLayer>(json);

        Assert.Equal(index, layer.Index);
        Assert.Equal(1 << index, layer.MaskBit);
        Assert.Equal(json, JsonSerializer.Serialize(layer));
    }

    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Fact]
    public void JsonNamingPolicy_ShouldReadAndWriteTheLegacyMemberName()
    {
        var options = new JsonSerializerOptions { PropertyNamingPolicy = JsonNamingPolicy.SnakeCaseUpper };
        const string json = """{"_INDEX":7}""";
        PhysicsLayer layer = JsonSerializer.Deserialize<PhysicsLayer>(json, options);
        Assert.Equal(7, layer.Index);
        Assert.Equal(json, JsonSerializer.Serialize(layer, options));
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateCollider_ShouldPreserveItsLayerOnInvalidSavedIndex(GravitasSerializationTransport transport)
    {
        var planar = new LSCircleCollider2D(Fixed64.One) { Layer = new PhysicsLayer(7) };
        var spatial = new LSSphereCollider { Layer = new PhysicsLayer(7) };

        AssertRejected(planar);
        Assert.Equal(7, planar.Layer.Index);
        AssertRejected(spatial);
        Assert.Equal(7, spatial.Layer.Index);

        void AssertRejected(IRecordable collider)
        {
            object saved = GravitasSerializationHarness.Serialize(collider, transport);
            object invalid = transport == GravitasSerializationTransport.Json
                ? SerializationPayloadEditor.SetJsonValue((string)saved, new { _index = 32 }, "Layer")
#if !GRAVITAS_DISABLE_MEMORYPACK
                : SerializationPayloadEditor.SetMemoryPackValue((byte[])saved, 32, "Layer");
#else
                : throw new ArgumentOutOfRangeException(nameof(transport));
#endif
            Assert.Throws<ArgumentOutOfRangeException>(() => GravitasSerializationHarness.Populate(collider, invalid, transport));
        }
    }
}
