using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Core;

public sealed class ExplicitPoseMassTests
{
    [Theory]
    [InlineData(nameof(SolidBody2D.SetPosition))]
    [InlineData(nameof(SolidBody2D.SetRotation))]
    [InlineData(nameof(SolidBody2D.ResetPosition))]
    public void PlanarRejectedMoment_PreservesPoseAndRegistrationUntilRetry(string operation)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var collider = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Zero));
        var body = new SolidBody2D(new TestMatterAgent(context), collider);
        body.Initialize(Vector2d.Zero);
        context.Simulate();
        context.LateSimulate();
        body.Mass = Fixed64.One;
        body.AddLinearImpulse(Vector2d.Right);
        body.AddAngularImpulse(Fixed64.One);
        body.Mass = Fixed64.MaxValue;
        if (operation != nameof(SolidBody2D.ResetPosition))
        {
            body.Sleep();
            Assert.True(body.IsSleeping);
        }
        else
        {
            Assert.NotEqual(default, body.LinearVelocity);
            Assert.NotEqual(default, body.AngularVelocity);
        }
        var velocity = (body.LinearVelocity, body.AngularVelocity, body.IsSleeping);
        var geometry = (collider.Bounds, collider.RuntimeShapeVersion, collider.ContactDependencyVersion);
        var pure = collider.PartitionCoordinates![0];
        var mixed = collider.MixedPartitionCoordinates![0];
        var transform = body.Agent.Transform;
        transform.LocalScale = Vector3d.One * Fixed64.Two;
        var host = (transform.LocalPosition, transform.LocalRotation, transform.LocalScale);
        var inertia = (body.LocalCenterOfMassOffset, body.MomentOfInertia);
        var slab = collider.MixedBounds3D;
        Action change = operation switch
        {
            nameof(SolidBody2D.SetPosition) => () => body.SetPosition(Vector2d.Right),
            nameof(SolidBody2D.SetRotation) => () => body.SetRotation(Fixed64.HalfPi),
            _ => () => body.ResetPosition(Vector2d.Right, Fixed64.HalfPi)
        };

        Assert.Throws<InvalidOperationException>(change);

        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(Fixed64.Zero, body.Rotation);
        Assert.Equal(velocity, (body.LinearVelocity, body.AngularVelocity, body.IsSleeping));
        Assert.Equal(geometry, (collider.Bounds, collider.RuntimeShapeVersion, collider.ContactDependencyVersion));
        Assert.Equal(host, (transform.LocalPosition, transform.LocalRotation, transform.LocalScale));
        Assert.Contains(pure, collider.PartitionCoordinates!);
        Assert.Contains(mixed, collider.MixedPartitionCoordinates!);
        Assert.Equal(inertia, (body.LocalCenterOfMassOffset, body.MomentOfInertia));
        Assert.Equal(slab, collider.MixedBounds3D);
        Assert.True(context.Query2D.Raycast(-Vector2d.Right * Fixed64.Two, Vector2d.Zero, out var hit));
        Assert.Same(collider, hit.Collider);

        transform.LocalScale = Vector3d.One * Fixed64.Half;
        change();
        Assert.True(body.MomentOfInertia < inertia.MomentOfInertia);
        Assert.Equal(operation == nameof(SolidBody2D.SetRotation) ? Vector2d.Zero : Vector2d.Right, body.Position);
    }

    [Theory]
    [InlineData(nameof(SolidBody.SetPosition))]
    [InlineData(nameof(SolidBody.SetHeight))]
    [InlineData(nameof(SolidBody.SetRotation))]
    [InlineData(nameof(SolidBody.UpdateRotation))]
    [InlineData(nameof(SolidBody.ResetPosition))]
    public void SpatialRejectedTensor_PreservesPoseAndRegistrationUntilRetry(string operation)
    {
        using var context = Physics2DTestWorld.CreateContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var collider = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Zero));
        var body = new SolidBody(new TestMatterAgent(context), collider);
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        context.Simulate();
        context.LateSimulate();
        body.Mass = Fixed64.One;
        body.AddLinearImpulse(Vector3d.Right);
        body.AddAngularImpulse(Vector3d.Up);
        body.Mass = Fixed64.MaxValue;
        if (operation != nameof(SolidBody.ResetPosition))
        {
            body.Sleep();
            Assert.True(body.IsSleeping);
        }
        else
        {
            Assert.NotEqual(default, body.LinearVelocity);
            Assert.NotEqual(default, body.AngularVelocity);
        }
        var velocity = (body.LinearVelocity, body.AngularVelocity, body.IsSleeping);
        var geometry = (collider.Bounds, collider.RuntimeShapeVersion, collider.ContactDependencyVersion);
        var pure = collider.PartitionCoordinates![0];
        var mixed = collider.MixedPartitionCoordinates![0];
        var transform = body.Agent.Transform;
        transform.LocalScale = Vector3d.One * Fixed64.Two;
        var host = (transform.LocalPosition, transform.LocalRotation, transform.LocalScale);
        var inertia = (body.LocalCenterOfMassOffset, body.InverseInertiaTensor);
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.HalfPi);
        Action change = operation switch
        {
            nameof(SolidBody.SetPosition) => () => body.SetPosition(Vector3d.Right),
            nameof(SolidBody.SetHeight) => () => body.SetHeight(Fixed64.One),
            nameof(SolidBody.SetRotation) => () => body.SetRotation(rotation),
            nameof(SolidBody.UpdateRotation) => () => body.UpdateRotation(rotation, Fixed64.One),
            _ => () => body.ResetPosition(Vector3d.Right, rotation)
        };

        Assert.Throws<InvalidOperationException>(change);

        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Equal(FixedQuaternion.Identity, body.Rotation);
        Assert.Equal(velocity, (body.LinearVelocity, body.AngularVelocity, body.IsSleeping));
        Assert.Equal(geometry, (collider.Bounds, collider.RuntimeShapeVersion, collider.ContactDependencyVersion));
        Assert.Equal(host, (transform.LocalPosition, transform.LocalRotation, transform.LocalScale));
        Assert.Contains(pure, collider.PartitionCoordinates!);
        Assert.Contains(mixed, collider.MixedPartitionCoordinates!);
        Assert.Equal(inertia, (body.LocalCenterOfMassOffset, body.InverseInertiaTensor));
        Assert.True(context.Query3D.Raycast(-Vector3d.Right * Fixed64.Two, Vector3d.Right,
            Fixed64.Two, out var hit, PhysicsLayerMask.All));
        Assert.Same(collider, hit.Collider);

        transform.LocalScale = Vector3d.One * Fixed64.Half;
        change();
        Assert.True(body.InverseInertiaTensor.M11 > inertia.InverseInertiaTensor.M11);
    }

    [Theory]
    [InlineData(ColliderType2D.Circle)]
    [InlineData(ColliderType2D.AABox)]
    [InlineData(ColliderType2D.ConvexPolygon)]
    [InlineData(ColliderType2D.Capsule)]
    public void PlanarPart_UsesCandidateDimensionsBeforeCommitting(ColliderType2D shape)
    {
        using var context = Physics2DTestWorld.CreateContext();
        var part = shape switch
        {
            ColliderType2D.Circle => CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero),
            ColliderType2D.AABox => CompoundColliderPart2D.AABBox(Vector2d.One, Vector2d.Zero),
            ColliderType2D.ConvexPolygon => CompoundColliderPart2D.ConvexPolygon(
                [Vector2d.Zero, Vector2d.Right, Vector2d.One], Vector2d.Zero, Fixed64.HalfPi, Vector2d.One),
            _ => CompoundColliderPart2D.Capsule(Fixed64.Half, Fixed64.Two, Vector2d.Zero)
        };
        var collider = new LSCompoundCollider2D(part);
        var body = new SolidBody2D(new TestMatterAgent(context), collider);
        body.Initialize(Vector2d.Zero);
        body.Mass = Fixed64.MaxValue;
        var center = body.LocalCenterOfMassOffset;
        var moment = body.MomentOfInertia;
        body.Agent.Transform.LocalScale = Vector3d.One * (Fixed64)4;

        Assert.Throws<InvalidOperationException>(() => body.SetPosition(Vector2d.Right));
        Assert.Equal(Vector2d.Zero, body.Position);
        Assert.Equal(center, body.LocalCenterOfMassOffset);
        Assert.Equal(moment, collider.CalculateMomentOfInertia(body.Mass, center));

        body.Agent.Transform.LocalScale = Vector3d.One;
        body.SetPosition(Vector2d.Right);
        Assert.Equal(moment, body.MomentOfInertia);
    }

    [Theory]
    [InlineData(ColliderType.Sphere)]
    [InlineData(ColliderType.OBBox)]
    [InlineData(ColliderType.Capsule)]
    [InlineData(ColliderType.Cylinder)]
    [InlineData(ColliderType.Cone)]
    [InlineData(ColliderType.Mesh)]
    public void SpatialPart_UsesCandidateDimensionsBeforeCommitting(ColliderType shape)
    {
        using var context = GravitasWorldContext.CreateOwned();
        var part = shape switch
        {
            ColliderType.Sphere => CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero),
            ColliderType.OBBox => CompoundColliderPart.Cuboid(Vector3d.One, Vector3d.Zero),
            ColliderType.Capsule => CompoundColliderPart.Capsule(Fixed64.Half, Fixed64.Two, Vector3d.Zero),
            ColliderType.Cylinder => CompoundColliderPart.Cylinder(Fixed64.Half, Fixed64.One, Vector3d.Zero),
            ColliderType.Cone => CompoundColliderPart.Cone(Fixed64.Half, Fixed64.Two, Vector3d.Zero),
            _ => new CompoundColliderPart(MeshTestFixtures.CreateConvexCubeDefinition(), Vector3d.Zero,
                FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.PiOver4))
        };
        var collider = new LSCompoundCollider(part);
        var body = new SolidBody(new TestMatterAgent(context), collider);
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        body.Mass = Fixed64.MaxValue;
        var center = body.LocalCenterOfMassOffset;
        var tensor = collider.CalculateInertiaTensor(body.Mass, center);
        body.Agent.Transform.LocalScale = Vector3d.One * (Fixed64)4;

        Assert.Throws<InvalidOperationException>(() => body.SetPosition(Vector3d.Right));
        Assert.Equal(Vector3d.Zero, body.Position3d);
        Assert.Equal(center, body.LocalCenterOfMassOffset);
        Assert.Equal(tensor, collider.CalculateInertiaTensor(body.Mass, center));

        body.Agent.Transform.LocalScale = Vector3d.One;
        body.SetPosition(Vector3d.Right);
        Assert.Equal(tensor, collider.CalculateInertiaTensor(body.Mass, center));
    }

    [Fact]
    public void ExplicitPivot_RejectsParallelAxisOverflowEvenWhenCentroidMomentFits()
    {
        using var planar = Physics2DTestWorld.CreateContext();
        var circle = CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right * Fixed64.Half);
        var body2D = new SolidBody2D(new TestMatterAgent(planar), new LSCompoundCollider2D(circle));
        body2D.Initialize(Vector2d.Zero);
        body2D.LocalCenterOfMassOffset = Vector2d.Zero;
        body2D.Mass = Fixed64.MaxValue;
        body2D.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;

        using var spatial = GravitasWorldContext.CreateOwned();
        var sphere = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right * Fixed64.Half);
        var body3D = new SolidBody(new TestMatterAgent(spatial), new LSCompoundCollider(sphere));
        body3D.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        body3D.LocalCenterOfMassOffset = Vector3d.Zero;
        body3D.Mass = Fixed64.MaxValue;
        body3D.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;

        // The scaled center is one unit from the pivot. Its translation alone consumes MaxValue.
        Assert.Throws<InvalidOperationException>(() => body2D.ResetPosition(Vector2d.Right));
        Assert.Throws<InvalidOperationException>(() => body3D.ResetPosition(Vector3d.Right));
        Assert.Equal(Vector2d.Zero, body2D.Position);
        Assert.Equal(Vector3d.Zero, body3D.Position3d);

        body2D.Agent.Transform.LocalScale = Vector3d.One;
        body3D.Agent.Transform.LocalScale = Vector3d.One;
        body2D.ResetPosition(Vector2d.Right);
        body3D.ResetPosition(Vector3d.Right);
        Assert.Equal((Vector2d.Right, Vector2d.Zero), (body2D.Position, body2D.LocalCenterOfMassOffset));
        Assert.Equal((Vector3d.Right, Vector3d.Zero), (body3D.Position3d, body3D.LocalCenterOfMassOffset));
    }

    [Fact]
    public void ZeroMass_RescaleStillRefreshesBothAutomaticCenters()
    {
        using var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        var circle = CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Right);
        var sphere = CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Right);
        var planar = new SolidBody2D(new TestMatterAgent(context), new LSCompoundCollider2D(circle));
        var spatial = new SolidBody(new TestMatterAgent(context), new LSCompoundCollider(sphere));
        planar.Initialize(Vector2d.Zero);
        spatial.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        planar.Mass = spatial.Mass = Fixed64.Zero;
        planar.Agent.Transform.LocalScale = spatial.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;

        planar.SetPosition(Vector2d.Right);
        spatial.SetPosition(Vector3d.Right);

        Assert.Equal(Vector2d.Right * Fixed64.Two, planar.LocalCenterOfMassOffset);
        Assert.Equal(Vector3d.Right * Fixed64.Two, spatial.LocalCenterOfMassOffset);
        Assert.Equal(Fixed64.Zero, planar.MomentOfInertia);
        Assert.Equal(Fixed3x3.Zero, spatial.InverseInertiaTensor);
    }

    [Fact]
    public void OffsetChange_UsesTheExplicitPivotEvenWithUnchangedScale()
    {
        using var context = Physics2DTestWorld.CreateContext();
        var collider = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Zero));
        var body = new SolidBody2D(new TestMatterAgent(context), collider) { Mass = Fixed64.Two };
        body.Initialize(Vector2d.Zero);
        body.LocalCenterOfMassOffset = Vector2d.Zero;
        collider.LocalOffset = Vector2d.Right;

        body.SetRotation(Fixed64.HalfPi);

        Assert.Equal(Vector2d.Zero, body.LocalCenterOfMassOffset);
        Assert.Equal((Fixed64)3, body.MomentOfInertia);
    }

    [Fact]
    public void RotatedSurfaceMesh_UsesNewScaleAndAcceptedOrientation()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var part = new CompoundColliderPart(MeshTestFixtures.CreateConvexCubeDefinition(MeshInertiaPolicy.SurfaceApproximation),
            Vector3d.Right, FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.HalfPi));
        var collider = new LSCompoundCollider(part);
        var body = new SolidBody(new TestMatterAgent(context), collider) { Mass = Fixed64.One };
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        body.Agent.Transform.LocalScale = new Vector3d(Fixed64.Two, Fixed64.One, Fixed64.One);
        var rotation = FixedQuaternion.FromAxisAngle(Vector3d.Up, Fixed64.HalfPi);

        body.ResetPosition(Vector3d.Right, rotation);

        var control = new SolidBody(new TestMatterAgent(context), new LSCompoundCollider(part)) { Mass = Fixed64.One };
        control.Agent.Transform.LocalScale = body.Agent.Transform.LocalScale;
        control.Initialize(Vector3d.Zero, rotation);
        Assert.Equal(Vector3d.Right * Fixed64.Two, body.LocalCenterOfMassOffset);
        Assert.Equal(control.InverseInertiaTensor, body.InverseInertiaTensor);
    }

    [Fact]
    public void FrozenSpatialRotation_DoesNotRequireARepresentableTensor()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var collider = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Zero));
        var body = new SolidBody(new TestMatterAgent(context), collider) { FreezeAxes = BodyFreezeAxes3D.Rotation };
        body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
        body.Mass = Fixed64.MaxValue;
        body.Agent.Transform.LocalScale = Vector3d.One * Fixed64.Two;

        body.SetPosition(Vector3d.Right);
        Assert.Equal(Vector3d.Right, body.Position3d);
        Assert.Equal(Fixed3x3.Zero, body.InverseInertiaTensor);
    }
}
