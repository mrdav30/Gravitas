using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Colliders;

public sealed class ColliderElementAccessTests
{
    [Fact]
    public void CompoundPartAccessors_RequireAnExistingPart()
    {
        var compound = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Zero));

        AssertElementBounds(compound.PartCount, 0, compound.GetPartId);
        AssertElementBounds(compound.PartCount, ColliderType.Sphere, index => compound.GetPartCollider(index).Shape);
    }

    [Fact]
    public void CompoundPartAccessors2D_RequireAnExistingPart()
    {
        var compound = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Zero));

        AssertElementBounds(compound.PartCount, 0, compound.GetPartId);
        AssertElementBounds(compound.PartCount, ColliderType2D.Circle, index => compound.GetPartCollider(index).Shape);
    }

    [Fact]
    public void MeshDefinitionAccessors_UseTheirRespectiveBufferLengths()
    {
        LSMeshCollider mesh = MeshTestFixtures.CreateConvexCube();
        ColliderShapeDefinition shape = MeshTestFixtures.CreateDefinition(mesh);

        AssertElementBounds(shape.MeshVertexCount, mesh.Mesh.LocalVertices[^1], shape.GetMeshVertex);
        AssertElementBounds(shape.MeshTriangleIndexCount, mesh.Mesh.Triangles[^1], shape.GetMeshTriangleIndex);
    }

    [Fact]
    public void PolygonVertexAccessors_RequireAnExistingVertex()
    {
        ColliderShapeDefinition2D shape = ColliderShapeDefinition2D.Triangle(Vector2d.Zero, Vector2d.Right, Vector2d.Forward);
        var polygon = new LSPolygonCollider2D(shape);
        using GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        var body = new SolidBody2D(new TestMatterAgent(context), polygon);
        body.Initialize(Vector2d.Zero);

        AssertElementBounds(shape.PolygonVertexCount, Vector2d.Forward, shape.GetPolygonVertex);
        AssertElementBounds(polygon.Count, Vector2d.Forward, polygon.GetWorldVertex);
        AssertElementBounds(polygon.Count, (true, Vector2d.Forward), index =>
        {
            bool found = polygon.TryGetWorldVertex(index, out Vector2d vertex);
            return (found, vertex);
        });
    }

    private static void AssertElementBounds<T>(int count, T expectedLast, Func<int, T> read)
    {
        Assert.Equal(expectedLast, read(count - 1));
        foreach (int index in new[] { int.MinValue, -1, count, count + 1, int.MaxValue })
        {
            var error = Assert.Throws<ArgumentOutOfRangeException>("index", () => { read(index); });
            Assert.Equal(index, error.ActualValue);
        }
    }
}
