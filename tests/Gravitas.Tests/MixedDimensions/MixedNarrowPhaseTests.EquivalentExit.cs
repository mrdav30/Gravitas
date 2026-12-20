using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed partial class MixedNarrowPhaseTests
{
    [Theory]
    [InlineData(ColliderType.Sphere, false)]
    [InlineData(ColliderType.Sphere, true)]
    [InlineData(ColliderType.Capsule, false)]
    [InlineData(ColliderType.Capsule, true)]
    [InlineData(ColliderType.Compound, false)]
    [InlineData(ColliderType.Compound, true)]
    public void EquivalentExit_ContainedBallClearsTheNativeBoxAndFiniteSlab(ColliderType shape, bool polygon)
    {
        using var context = CreateMixedContext();
        var wall = new LSCuboidCollider { Size = new Vector3d(2, 1, 2) };
        LSCollider2D slab = polygon ? CreateSquarePolygon() : new LSAABBoxCollider2D(new Vector2d(2, 2));
        CreateBody3D(context, wall, Vector3d.Zero, FixedQuaternion.Identity);
        CreateBody2D(context, slab, Vector2d.Zero);
        var mask = PhysicsLayerMask.FromLayer(0);
        var start = Vector3d.Right * Fixed64.Two;
        Fixed64 radius = Fixed64.FromFraction(1, 8);
        Assert.True(context.Query3D.Raycast(start, Vector3d.Left, Fixed64.Two, out var ray, mask));
        Assert.True(context.Query3D.SweepSphere(start, radius, Vector3d.Left, Fixed64.Two, out var sweep, mask));
        Assert.True(context.QueryMixed.SweepSphereAgainst2D(start, Vector3d.Zero, radius, mask, out var mixed));
        Assert.Equal(Vector3d.Right, ray.Point);
        Assert.Equal(ray.Point, sweep.Point);
        Assert.Equal(ray.Point, mixed.Point2D);
        Assert.Equal(Fixed64.One - radius, sweep.Distance);
        Assert.Equal(sweep.Distance, mixed.Distance);
        Assert.Equal(Vector3d.Right, sweep.Normal);
        Assert.Equal(sweep.Normal, mixed.NormalFor3DSource);

        LSCollider ball = shape switch
        {
            ColliderType.Capsule => new LSCapsuleCollider { Radius = radius, Size = Vector3d.One * (radius * Fixed64.Two) },
            ColliderType.Compound => new LSCompoundCollider(CompoundColliderPart.Sphere(radius, Vector3d.Zero)),
            _ => new LSSphereCollider { Radius = radius }
        };
        // At +3/4 the +X face is closer than the caps, even for the finite slab.
        var center = Vector3d.Right * Fixed64.FromFraction(3, 4);
        var body = CreateBody3D(context, ball, center, FixedQuaternion.Identity).Body;
        Assert.True(CollisionDetectionMixed.TryCollide(ball, slab, out var contact));
        Assert.Equal(Vector3d.Left, contact.Normal3DTo2D);
        Assert.Equal(Fixed64.Quarter + radius, contact.Depth);
        Assert.Equal(center - Vector3d.Right * radius, contact.Point3D);
        Assert.Equal(ray.Point, contact.Point2D);
        var manifold = new ContactManifold();
        Assert.True(CollisionDetectionMixed.TryBuildDiscreteManifold(ball, slab, manifold));
        var row = Assert.Single(manifold);
        Assert.Equal(contact, MixedContact.FromManifoldContact(row));
        Assert.Equal(shape == ColliderType.Compound ? 1 : 0, row.FeatureNamespaceA);

        var pair = new CollisionPair(ball, wall);
        Assert.True(CollisionDetection.DoCollisionCheck(pair));
        var native = Assert.Single(pair.Manifold);
        bool ballFirst = pair.ColliderA == ball;
        Assert.Equal(contact.Depth, native.Depth);
        Assert.Equal(contact.Normal3DTo2D, ballFirst ? native.Normal : -native.Normal);
        Assert.Equal(contact.Point3D, ballFirst ? native.PointA : native.PointB);
        Assert.Equal(contact.Point2D, ballFirst ? native.PointB : native.PointA);

        var exit = center - contact.Normal3DTo2D * contact.Depth;
        Assert.Equal(start - sweep.Normal * sweep.Distance, exit);
        body.SetPosition(exit);
        Assert.True(CollisionDetection.DoCollisionCheck(pair));
        Assert.Equal(Fixed64.Zero, pair.Manifold.PrimaryContact.Depth);
        Assert.True(CollisionDetectionMixed.TryCollide(ball, slab, out var touch));
        Assert.Equal(Fixed64.Zero, touch.Depth);
        body.SetPosition(exit + Vector3d.Right * Fixed64.MinIncrement);
        Assert.False(CollisionDetection.DoCollisionCheck(pair));
        Assert.False(CollisionDetectionMixed.TryCollide(ball, slab, out _));
        Assert.False(CollisionDetectionMixed.TryBuildDiscreteManifold(ball, slab, manifold));
    }
}
