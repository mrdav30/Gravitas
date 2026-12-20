using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed partial class CollisionDetection2DTests
{
    [Theory]
    [InlineData(ColliderType2D.Circle, false)]
    [InlineData(ColliderType2D.Circle, true)]
    [InlineData(ColliderType2D.Capsule, false)]
    [InlineData(ColliderType2D.Capsule, true)]
    [InlineData(ColliderType2D.Compound, false)]
    [InlineData(ColliderType2D.Compound, true)]
    public void EquivalentExit_ContainedDiskMatchesTheIncomingSweep(ColliderType2D shape, bool polygon)
    {
        using var context = Create2DContext();
        var wall = CreateContactRectangle(polygon, new Vector2d(2, 2));
        CreateBody(context, wall, Vector2d.Zero);
        Fixed64 radius = Fixed64.FromFraction(1, 8);
        LSCollider2D disk = shape switch
        {
            ColliderType2D.Capsule => new LSCapsuleCollider2D(radius, radius * Fixed64.Two),
            ColliderType2D.Compound => new LSCompoundCollider2D(CompoundColliderPart2D.Circle(radius, Vector2d.Zero)),
            _ => new LSCircleCollider2D(radius)
        };
        var start = Vector2d.Right * Fixed64.Two;
        var body = CreateBody(context, disk, start);
        Assert.True(QueryDetection2D.TrySweepMoverShape(disk, -start, wall, out Physics2DHit hit));
        Assert.Equal(Vector2d.Right, hit.Normal);
        Assert.Equal(Vector2d.Right, hit.Point);
        Assert.Equal(Fixed64.One - radius, hit.Distance);

        // The entire disk fits inside. Its trailing edge must cross the +X face.
        body.SetPosition(Vector2d.Right * Fixed64.FromFraction(3, 4));
        Assert.True(CollisionDetection2D.TryCollide(disk, wall, out Contact2D contact));
        Assert.Equal(Vector2d.Left, contact.Normal);
        Assert.Equal(Fixed64.Quarter + radius, contact.Depth);
        Assert.Equal(hit.Point, contact.PointB);
        Assert.Equal(body.Position - Vector2d.Right * radius, contact.PointA);
        Assert.True(CollisionDetection2D.TryCollide(wall, disk, out Contact2D reversed));
        Assert.Equal(-contact.Normal, reversed.Normal);
        Assert.Equal(contact.Depth, reversed.Depth);
        Assert.Equal(contact.PointB, reversed.PointA);
        Assert.Equal(contact.PointA, reversed.PointB);
        var (collided, manifold) = BuildManifold(disk, wall);
        Assert.True(collided);
        var row = Assert.Single(manifold);
        Assert.Equal(contact.Depth, row.Depth);
        Assert.Equal(contact.Normal, row.Normal);
        Assert.Equal(contact.PointA, row.PointA);
        Assert.Equal(contact.PointB, row.PointB);

        var exit = body.Position - contact.Normal * contact.Depth;
        Assert.Equal(start - hit.Normal * hit.Distance, exit);
        body.SetPosition(exit);
        Assert.True(CollisionDetection2D.TryCollide(disk, wall, out Contact2D touch));
        Assert.Equal(Fixed64.Zero, touch.Depth);
        body.SetPosition(exit + Vector2d.Right * Fixed64.MinIncrement);
        Assert.False(CollisionDetection2D.TryCollide(disk, wall, out _));
        Assert.False(BuildManifold(disk, wall).Collided);
    }
}
