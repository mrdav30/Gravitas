using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Diagnostics;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

public sealed class MixedCompoundClearanceTests
{
    private static readonly CompoundColliderPart2D PlanarCore = CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero);
    private static readonly CompoundColliderPart SpatialCore = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero);
    private static readonly Vector3d Origin = new(0, 7, 0);

    public static IEnumerable<object[]> LeafPairs()
    {
        foreach (var planar in Enum.GetValues<ColliderShapeDefinition2DKind>())
        foreach (var spatial in Enum.GetValues<ColliderShapeDefinitionKind>())
        {
            if (planar == ColliderShapeDefinition2DKind.Undefined || spatial == ColliderShapeDefinitionKind.Undefined)
                continue;

            for (int gap = -1; gap <= 1; gap++)
            {
                yield return [planar, spatial, gap, true];
                yield return [planar, spatial, gap, false];
            }
        }
    }

    [Theory]
    [MemberData(nameof(LeafPairs))]
    public void AppendOnlyTestsNewLeafAgainstOppositeCompoundOutsideGridCoverage(
        ColliderShapeDefinition2DKind planarKind, ColliderShapeDefinitionKind spatialKind, int gapRaw, bool editPlanar)
    {
        using var context = MixedContext();
        // The retained cores already overlap. Only the new leaf at X = 3
        // needs clearance. Both leaf families have horizontal reach 1/2.
        Fixed64 targetX = (Fixed64)4 + Fixed64.FromRaw(gapRaw);
        var planarPart = new CompoundColliderPart2D(PlanarLeaf(planarKind),
            Vector2d.Right * (editPlanar ? Fixed64.Three : targetX));
        var spatialPart = new CompoundColliderPart(SpatialLeaf(spatialKind),
            Vector3d.Right * (editPlanar ? targetX : Fixed64.Three));
        var planar = editPlanar ? new LSCompoundCollider2D(PlanarCore) : new LSCompoundCollider2D(PlanarCore, planarPart);
        var spatial = editPlanar ? new LSCompoundCollider(SpatialCore, spatialPart) : new LSCompoundCollider(SpatialCore);
        var body2D = RegisterPlanar(context, planar);
        var body3D = RegisterSpatial(context, spatial, Origin);
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        var edit = editPlanar ? body2D.TryAddCompoundPart(planarPart) : body3D.TryAddCompoundPart(spatialPart);

        Assert.Null(edit.NotificationFailure);
        if (gapRaw < 0)
        {
            Assert.Equal(ColliderReconfigurationStatus.Blocked, edit.Status);
            Assert.Equal(default, edit.PartId);
            Assert.Equal(editPlanar ? GravitasColliderDimension.ThreeD : GravitasColliderDimension.TwoD, edit.Blocker.Dimension);
            Assert.Same(editPlanar ? spatial : null, edit.Blocker.Collider3D);
            Assert.Same(editPlanar ? null : planar, edit.Blocker.Collider2D);
            Assert.Equal(1, editPlanar ? planar.PartCount : spatial.PartCount);
            Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        }
        else
        {
            Assert.Equal(ColliderReconfigurationStatus.Applied, edit.Status);
            Assert.Equal(GravitasColliderDimension.None, edit.Blocker.Dimension);
            Assert.Equal(2UL, edit.PartId.Serial);
            Assert.Equal(edit.PartId, editPlanar ? planar.GetPartIdAt(1) : spatial.GetPartIdAt(1));
        }
    }

    [Theory]
    [InlineData(true, -1)]
    [InlineData(true, 0)]
    [InlineData(true, 1)]
    [InlineData(false, -1)]
    [InlineData(false, 0)]
    [InlineData(false, 1)]
    public void VerticalClearanceUsesPlanarRootHeightAndThicknessOverride(bool editPlanar, int gapRaw)
    {
        using var context = MixedContext();
        var circle = CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right * Fixed64.Three);
        var sphere = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right * Fixed64.Three);
        var planar = editPlanar ? new LSCompoundCollider2D(PlanarCore) : new LSCompoundCollider2D(PlanarCore, circle);
        var spatial = editPlanar ? new LSCompoundCollider(SpatialCore, sphere) : new LSCompoundCollider(SpatialCore);
        var body2D = RegisterPlanar(context, planar);
        // The slab cap is at 8 with the override, but only 7.25 with the world setting.
        var body3D = RegisterSpatial(context, spatial, Origin + Vector3d.Up * (Fixed64.One + Fixed64.Half + Fixed64.FromRaw(gapRaw)));

        var edit = editPlanar ? body2D.TryAddCompoundPart(circle) : body3D.TryAddCompoundPart(sphere);

        Assert.Equal(gapRaw < 0 ? ColliderReconfigurationStatus.Blocked : ColliderReconfigurationStatus.Applied, edit.Status);
        Assert.Equal(Fixed64.One, planar.MixedHalfThickness);
        Assert.Equal(Origin.Y, planar.MixedSlabCenterY);
    }

    [Fact]
    public void SpatialAppendRejectsAnOverlappingStaleSlabUntilTheNewThicknessCommits()
    {
        using var context = MixedContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        context.Settings.Mixed2DHalfThickness = (Fixed64)1_500_000_000;
        var slab = new LSCapsuleCollider2D(Fixed64.Half, Fixed64.Two);
        slab.InitializeWithNoBody(Agent(context, Origin));
        var compound = new LSCompoundCollider(SpatialCore);
        var body = RegisterSpatial(context, compound, Origin);
        var cylinder = new CompoundColliderPart(ColliderShapeDefinition.Cylinder(Fixed64.Half, Fixed64.One),
            Vector3d.Up * Fixed64.Three);
        context.Settings.Mixed2DHalfThickness = Fixed64.Half;
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        Assert.Throws<ArgumentException>(() => body.TryAddCompoundPart(cylinder));
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Assert.Equal(1, compound.PartCount);
        slab.Rebuild();
        Assert.Equal(2UL, body.TryAddCompoundPart(cylinder).PartId.Serial);
    }

    [Fact]
    public void PlanarAppendValidatesRootOffsetAndSlabReachBeforeNativeClearance()
    {
        using var context = MixedContext();
        var planar = new LSCompoundCollider2D(PlanarCore) { LocalOffset = Vector2d.Right };
        var body = RegisterPlanar(context, planar, (Fixed64)3575);
        var obstacle = new LSCircleCollider2D(Fixed64.Half);
        obstacle.InitializeWithNoBody(Agent(context, Origin + Vector3d.Right * (Fixed64)1999));
        var before = context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

        // The root offset adds one to the leaf reach. With half-height 3575,
        // planar reach 1999 fits the 4096 envelope but 2000 exceeds it.
        var invalid = CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Right * (Fixed64)1998);
        var valid = CompoundColliderPart2D.Circle(Fixed64.One, Vector2d.Right * (Fixed64)1997);
        Assert.Throws<ArgumentException>(() => body.TryAddCompoundPart(invalid));
        Assert.Same(obstacle, body.TryAddCompoundPart(valid).Blocker.Collider2D);
        Assert.Equal(before, context.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches));
        Assert.Equal(1, planar.PartCount);
        obstacle.Deactivate();
        Assert.Equal(2UL, body.TryAddCompoundPart(valid).PartId.Serial);
    }

    [Fact]
    public void PlanarAppendSkipsIneligibleSpatialRootsAndReportsNativeBeforeOldestSpatialRegistration()
    {
        using var context = MixedContext();
        var body = RegisterPlanar(context, new LSCompoundCollider2D(PlanarCore));
        // Earlier eligible roots overlap the retained core but miss the new leaf.
        RegisterPlanar(context, new LSCompoundCollider2D(PlanarCore));
        RegisterSpatial(context, new LSCompoundCollider(SpatialCore), Origin);
        var part = CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Right * Fixed64.Three);
        Vector3d position = Origin + Vector3d.Right * Fixed64.Three;
        LSSphereCollider AddSphere(bool trigger = false)
        {
            var collider = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half)) { IsTrigger = trigger };
            collider.InitializeWithNoBody(Agent(context, position));
            return collider;
        }

        AddSphere(trigger: true);
        AddSphere().IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(body.Collider.Layer);
        var excluded = AddSphere();
        excluded.Layer = new PhysicsLayer(1);
        body.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(excluded.Layer);
        var retired = AddSphere();
        int reusedId = retired.Id;
        var oldest = AddSphere();
        retired.Deactivate();
        var newest = AddSphere();
        Assert.Equal(reusedId, newest.Id);
        var native = new LSCircleCollider2D(Fixed64.Half);
        native.InitializeWithNoBody(Agent(context, position));

        Assert.Same(native, body.TryAddCompoundPart(part).Blocker.Collider2D);
        native.Deactivate();
        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            body.TryReconfigureCompoundParts([PlanarCore, part], out var blocker, out var failure));
        Assert.Null(failure);
        Assert.Same(oldest, blocker.Collider3D);
        oldest.Deactivate();
        Assert.Same(newest, body.TryAddCompoundPart(part).Blocker.Collider3D);
        newest.Deactivate();
        Assert.Equal(2UL, body.TryAddCompoundPart(part).PartId.Serial);
    }

    [Fact]
    public void SpatialAppendSkipsIneligiblePlanarRootsAndReportsNativeBeforeOldestPlanarRegistration()
    {
        using var context = MixedContext();
        var body = RegisterSpatial(context, new LSCompoundCollider(SpatialCore), Origin);
        RegisterSpatial(context, new LSCompoundCollider(SpatialCore), Origin);
        RegisterPlanar(context, new LSCompoundCollider2D(PlanarCore));
        var part = CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Right * Fixed64.Three);
        Vector3d position = Origin + Vector3d.Right * Fixed64.Three;
        LSCircleCollider2D AddCircle(bool trigger = false)
        {
            var collider = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = trigger };
            collider.InitializeWithNoBody(Agent(context, position));
            return collider;
        }

        AddCircle(trigger: true);
        AddCircle().IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(body.Collider.Layer);
        var excluded = AddCircle();
        excluded.Layer = new PhysicsLayer(1);
        body.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(excluded.Layer);
        var retired = AddCircle();
        int reusedId = retired.Id;
        var oldest = AddCircle();
        retired.Deactivate();
        var newest = AddCircle();
        Assert.Equal(reusedId, newest.Id);
        var native = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half));
        native.InitializeWithNoBody(Agent(context, position));

        Assert.Same(native, body.TryAddCompoundPart(part).Blocker.Collider3D);
        native.Deactivate();
        Assert.Equal(ColliderReconfigurationStatus.Blocked,
            body.TryReconfigureCompoundParts([SpatialCore, part], out var blocker, out var failure));
        Assert.Null(failure);
        Assert.Same(oldest, blocker.Collider2D);
        oldest.Deactivate();
        Assert.Same(newest, body.TryAddCompoundPart(part).Blocker.Collider2D);
        newest.Deactivate();
        Assert.Equal(2UL, body.TryAddCompoundPart(part).PartId.Serial);
    }

    private static GravitasWorldContext MixedContext()
    {
        var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Settings.Mixed2DHalfThickness = Fixed64.Quarter;
        return context;
    }

    private static TestMatterAgent Agent(GravitasWorldContext context, Vector3d position) =>
        new(context, new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));

    private static SolidBody2D RegisterPlanar(GravitasWorldContext context, LSCompoundCollider2D collider,
        Fixed64? halfThickness = null)
    {
        collider.MixedHalfThicknessOverride = halfThickness ?? Fixed64.One;
        var body = new SolidBody2D(Agent(context, Origin), collider) { Mass = Fixed64.One };
        body.Initialize(Vector2d.Zero, motionType: PhysicsMobilityType.Kinematic);
        return body;
    }

    private static SolidBody RegisterSpatial(GravitasWorldContext context, LSCompoundCollider collider, Vector3d position)
    {
        var body = new SolidBody(Agent(context, position), collider);
        body.Initialize(position, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        return body;
    }

    private static ColliderShapeDefinition2D PlanarLeaf(ColliderShapeDefinition2DKind kind) => kind switch
    {
        ColliderShapeDefinition2DKind.Circle => ColliderShapeDefinition2D.Circle(Fixed64.Half),
        ColliderShapeDefinition2DKind.Capsule => ColliderShapeDefinition2D.Capsule(Fixed64.Half, Fixed64.Two),
        ColliderShapeDefinition2DKind.AABBox => ColliderShapeDefinition2D.AABBox(Vector2d.One),
        ColliderShapeDefinition2DKind.ConvexPolygon => ColliderShapeDefinition2D.ConvexPolygon(
        [
            new(-Fixed64.Half, -Fixed64.Half), new(Fixed64.Half, -Fixed64.Half),
            new(Fixed64.Half, Fixed64.Half), new(-Fixed64.Half, Fixed64.Half)
        ]),
        _ => throw new ArgumentOutOfRangeException(nameof(kind))
    };

    private static ColliderShapeDefinition SpatialLeaf(ColliderShapeDefinitionKind kind) => kind switch
    {
        ColliderShapeDefinitionKind.Sphere => ColliderShapeDefinition.Sphere(Fixed64.Half),
        ColliderShapeDefinitionKind.Capsule => ColliderShapeDefinition.Capsule(Fixed64.Half, Fixed64.Two),
        ColliderShapeDefinitionKind.Cuboid => ColliderShapeDefinition.Cuboid(Vector3d.One),
        ColliderShapeDefinitionKind.Cylinder => ColliderShapeDefinition.Cylinder(Fixed64.Half, Fixed64.One),
        ColliderShapeDefinitionKind.Cone => ColliderShapeDefinition.Cone(Fixed64.Half, Fixed64.One),
        ColliderShapeDefinitionKind.ConvexMesh => MeshTestFixtures.CreateConvexCubeDefinition(),
        _ => throw new ArgumentOutOfRangeException(nameof(kind))
    };
}
