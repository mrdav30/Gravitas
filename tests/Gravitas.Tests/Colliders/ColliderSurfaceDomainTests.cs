using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using Xunit;

namespace Gravitas.Tests.Colliders;

public sealed class ColliderSurfaceDomainTests
{
    [Fact]
    public void AxisAlignedBoxAtScalarFace_ShouldReturnRepresentableInwardClosestPoint()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var collider = new LSAABBoxCollider2D(Vector2d.One);
        Initialize(context, collider);
        Vector2d query = collider.Center - Vector2d.Right;

        collider.GetClosestPoint(query).Should().Be(
            collider.Center - Vector2d.Right * Fixed64.Half);
    }

    [Fact]
    public void Round2DSurfacesAtScalarFace_ShouldRejectOnlyUnrepresentableClosestPoints()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var circle = new LSCircleCollider2D(Fixed64.Half);
        var capsule = new LSCapsuleCollider2D(Fixed64.Half, Fixed64.Two);
        Initialize(context, circle);
        Initialize(context, capsule);

        FluentActions.Invoking(() => circle.GetClosestPoint(circle.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*coordinate*domain*");
        circle.GetClosestPoint(
                new Vector2d(Fixed64.MinValue, Fixed64.Zero))
            .Should().Be(
                circle.Center - Vector2d.Right * Fixed64.Half);
        FluentActions.Invoking(() => capsule.GetClosestPoint(capsule.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*coordinate*domain*");
    }

    [Fact]
    public void OffsetPolygonAtScalarFace_ShouldRejectUnrepresentableClosestPoint()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var collider = new LSPolygonCollider2D(
            new Vector2d(Fixed64.One, -Fixed64.One),
            new Vector2d(Fixed64.Two, -Fixed64.One),
            new Vector2d(Fixed64.Two, Fixed64.One),
            new Vector2d(Fixed64.One, Fixed64.One));
        Initialize(context, collider);

        FluentActions.Invoking(() => collider.GetClosestPoint(collider.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*coordinate*domain*");
        collider.TryGetClosestBoundaryAnchor(
                collider.Center,
                out _,
                out _)
            .Should().BeTrue();
        collider.TryGetClosestBoundaryAnchor(
                new Vector2d(Fixed64.MinValue, Fixed64.Zero),
                out _,
                out _)
            .Should().BeFalse();
    }

    [Fact]
    public void CompoundOffsetPolygonAtScalarFace_ShouldRejectUnrepresentableClosestPoint()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var collider = new LSCompoundCollider2D(
            CompoundColliderPart2D.ConvexPolygon(
                new[]
                {
                    new Vector2d(Fixed64.One, -Fixed64.One),
                    new Vector2d(Fixed64.Two, -Fixed64.One),
                    new Vector2d(Fixed64.Two, Fixed64.One),
                    new Vector2d(Fixed64.One, Fixed64.One)
                },
                Vector2d.Zero,
                Fixed64.Zero,
                Vector2d.One));
        Initialize(context, collider);

        FluentActions.Invoking(() =>
                collider.GetClosestPoint(collider.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*coordinate*domain*");
        collider.TryGetClosestBoundaryAnchor(
                new Vector2d(Fixed64.MinValue, Fixed64.Zero),
                out _,
                out _)
            .Should().BeFalse();
    }

    [Fact]
    public void CuboidArea_ShouldFollowExtentsAcrossTranslationAndResize()
    {
        using var context = CreatePositiveScalarFaceContext();
        var box = new LSCuboidCollider { Size = Vector3d.One };
        Initialize(context, box);

        box.Position = ScalarFaceCenter - Vector3d.Right * Fixed64.Two;
        box.Area.Should().Be((Fixed64)6);
        box.Size = new Vector3d(2, 1, 1);
        box.Simulate();
        box.Area.Should().Be((Fixed64)10);
    }

    [Fact]
    public void AxisAlignedCuboid_ShouldKeepExactExteriorAnchorsAndInteriorFaceTies()
    {
        using var context = CreatePositiveScalarFaceContext();
        var box = new LSCuboidCollider { Size = Vector3d.One };
        Initialize(context, box);
        Vector3d center = box.Center;
        Fixed64 raw = Fixed64.FromRaw(1);
        var diagonal = new Vector3d(-1, 1, 1);
        var corner = center + diagonal * Fixed64.Half;
        foreach (var (point, outward) in new[]
        {
            (center, Vector3d.Right),
            (center + Vector3d.Up * Fixed64.Half, Vector3d.Up),
            (center - Vector3d.Up * (Fixed64.Half + raw), -Vector3d.Up),
            (center + Vector3d.Forward * (Fixed64.Half + raw), Vector3d.Forward),
            (center - Vector3d.Forward, -Vector3d.Forward),
            (new Vector3d(Fixed64.MaxValue, Fixed64.One, raw), Vector3d.Up),
            (new Vector3d(Fixed64.MinValue, raw, raw), -Vector3d.Right),
            (corner + diagonal * raw, diagonal.Normalized),
            (corner + diagonal, diagonal.Normalized)
        })
        {
            var anchor = box.GetClosestSurfaceAnchor(point, out var normal, out bool contained);
            anchor.Should().Be(box.OrientedBox.GetClosestPointAnchor(point));
            contained.Should().Be(box.OrientedBox.Contains(point));
            normal.Should().Be(outward);
        }
    }

    [Fact]
    public void SphereSweepAgainstClippedCuboid_ShouldMatchOrientedFacesEdgesAndCorners()
    {
        using var context = CreatePositiveScalarFaceContext();
        var box = new LSCuboidCollider { Size = Vector3d.One };
        Initialize(context, box);
        var worker = new SweptSphereQueryWorker();
        Fixed64 radius = Fixed64.Half;
        Fixed64 edge = Fixed64.FromFraction(3, 4);
        Fixed64 miss = Fixed64.FromFraction(7, 8);
        Vector3d face = box.Center + Vector3d.Up;
        foreach (var (start, end) in new[]
        {
            (face, face - Vector3d.Right),
            (face + Vector3d.Up, face),
            (face - Vector3d.Right * edge, box.Center - Vector3d.Right * edge),
            (face + new Vector3d(-edge, Fixed64.Zero, edge), box.Center + new Vector3d(-edge, Fixed64.Zero, edge)),
            (face + new Vector3d(-miss, Fixed64.Zero, miss), box.Center + new Vector3d(-miss, Fixed64.Zero, miss))
        })
        {
            var segment = new FixedSegment(start, end);
            Fixed64 length = (end - start).Magnitude;
            bool expected = segment.TryGetSweptSphereOrientedBoxIntersectionDistance(
                box.OrientedBox, radius, length, out var distance);
            worker.Prepare(start, end, radius);
            worker.TrySweep(box, out var center, out var travel).Should().Be(expected);
            if (expected)
            {
                travel.Should().Be(distance);
                center.Should().Be(segment.GetPointAtDistance(distance, length));
            }
        }
    }

    [Fact]
    public void SphereNormal_ShouldRoundHalfRawRatiosToZeroAtMinimumOffsets()
    {
        using var context = GravitasWorldContext.CreateOwned();
        var sphere = new LSSphereCollider();
        sphere.InitializeWithNoBody(new TestMatterAgent(context));

        // Quarter / |MinValue| is exactly half a raw unit. Saturating the
        // denominator to MaxValue would instead round the component to one.
        var x = new Vector3d(Fixed64.MinValue, Fixed64.Quarter, Fixed64.Zero);
        var y = new Vector3d(Fixed64.Zero, Fixed64.MinValue, Fixed64.Quarter);
        var z = new Vector3d(Fixed64.Quarter, Fixed64.Zero, Fixed64.MinValue);
        sphere.GetNormalAtPoint(x).Should().Be(-Vector3d.Right);
        sphere.GetNormalAtPoint(y).Should().Be(-Vector3d.Up);
        sphere.GetNormalAtPoint(z).Should().Be(-Vector3d.Forward);
    }

    [Fact]
    public void SphereSurface_ShouldMatchZeroLengthCapsuleIncludingExactAnchorAndNormal()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var sphere = new LSSphereCollider { Radius = Fixed64.FromFraction(5, 7) };
        Initialize(context, sphere);
        Vector3d center = sphere.Center;
        Fixed64 raw = Fixed64.FromRaw(1);
        foreach (var (point, expectedInside) in new[]
        {
            (center, true),
            (center - Vector3d.Right * (sphere.ScaledRadius - raw), true),
            (center - Vector3d.Right * sphere.ScaledRadius, true),
            (center - Vector3d.Right * (sphere.ScaledRadius + raw), false),
            (center + new Vector3d(raw, -raw, raw + raw), true),
            (center + new Vector3d(-2, 0, 4), false),
            (center + new Vector3d(-3, 5, 7), false),
            (center + new Vector3d(-3, -5, 7), false)
        })
        {
            FixedSegment.TryGetClosestCenteredCapsuleSurfaceAnchor(
                point, center, FixedQuaternion.Identity, Vector3d.Up, Fixed64.Zero,
                sphere.ScaledRadius, Vector3d.Right, out var expected, out var expectedNormal, out _)
                .Should().BeTrue();
            var anchor = sphere.GetClosestSurfaceAnchor(point, out var normal);
            anchor.Should().Be(expected);
            normal.Should().Be(expectedNormal);
            sphere.GetClosestSurfaceAnchor(point, out var otherNormal, out bool contained).Should().Be(anchor);
            otherNormal.Should().Be(normal);
            contained.Should().Be(expectedInside);
        }

        // The same ray at a separation wider than a scalar still has an exact anchor.
        var near = sphere.GetClosestSurfaceAnchor(center + new Vector3d(-2, 1, 0), out var nearNormal);
        var far = new Vector3d(center.X - Fixed64.MaxValue - raw, (Fixed64)(1 << 30), Fixed64.Zero);
        sphere.GetClosestSurfaceAnchor(far, out var farNormal, out bool inside).Should().Be(near);
        farNormal.Should().Be(nearNormal);
        inside.Should().BeFalse();
    }

    [Fact]
    public void FiniteRound3DSurfacesAtScalarFace_ShouldRejectOnlyUnrepresentablePoints()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var sphere = new LSSphereCollider
        {
            Radius = Fixed64.Half
        };
        var capsule = new LSCapsuleCollider
        {
            Radius = Fixed64.Half,
            Size = new Vector3d(Fixed64.One, Fixed64.Two, Fixed64.One)
        };
        var cylinder = new LSCylinderCollider
        {
            Radius = Fixed64.Half,
            Size = Vector3d.One
        };
        var cone = new LSConeCollider
        {
            Radius = Fixed64.Half,
            Size = Vector3d.One
        };
        Initialize(context, sphere);
        Initialize(context, capsule);
        Initialize(context, cylinder);
        Initialize(context, cone);

        AssertSurfacePointOutsideDomain(sphere);
        AssertSurfacePointOutsideDomain(capsule);
        AssertSurfacePointOutsideDomain(cylinder);
        AssertSurfacePointOutsideDomain(cone);
        AssertRepresentableInwardSurface(sphere);
        AssertRepresentableInwardSurface(capsule);
        AssertRepresentableInwardSurface(cylinder);
        AssertRepresentableInwardSurface(cone);
    }

    [Fact]
    public void CompoundAtScalarFace_ShouldRankSemanticPartAnchorsExactly()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var collider = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Zero),
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                -Vector3d.Right * Fixed64.Two));
        Initialize(context, collider);

        Vector3d closest = collider.ClosestPointOnSurface(
            new Vector3d(
                Fixed64.MinValue,
                Fixed64.Zero,
                Fixed64.Zero));

        closest.Should().Be(new Vector3d(
            ScalarFaceCenter.X - Fixed64.FromFraction(5, 2),
            Fixed64.Zero,
            Fixed64.Zero));
        collider.GetNormalAtPoint(
                new Vector3d(
                    Fixed64.MinValue,
                    Fixed64.Zero,
                    Fixed64.Zero))
            .Should()
            .Be(Vector3d.Left);
    }

    [Fact]
    public void CompoundAtScalarScale_ShouldPreserveFirstAuthoredExactTie()
    {
        using GravitasWorldContext context =
            CreatePositiveScalarFaceContext();
        var collider = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Up),
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Down));
        Initialize(context, collider);

        Vector3d closest = collider.ClosestPointOnSurface(
            new Vector3d(
                Fixed64.MinValue,
                Fixed64.Zero,
                Fixed64.Zero));

        closest.Y.Should().Be(Fixed64.One);
    }

    [Fact]
    public void CompoundAtScalarFace_ShouldRejectUnrepresentableSelectedSurface()
    {
        using GravitasWorldContext context =
            CreatePositiveScalarFaceContext();
        var collider = new LSCompoundCollider(
            CompoundColliderPart.Sphere(
                Fixed64.Half,
                Vector3d.Zero));
        Initialize(context, collider);

        FluentActions.Invoking(() =>
                collider.ClosestPointOnSurface(collider.Center))
            .Should()
            .Throw<InvalidOperationException>()
            .WithMessage("*outside*representable*domain*");
    }

    [Fact]
    public void SphereCenter_ShouldSeparateSurfaceFallbackFromUndefinedPointNormal()
    {
        using GravitasWorldContext context =
            GravitasWorldContext.CreateOwned();
        var collider = new LSSphereCollider
        {
            Radius = Fixed64.Half
        };
        collider.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(
                Vector3d.Zero,
                FixedQuaternion.Identity,
                Vector3d.One)));

        collider.ClosestPointOnSurface(collider.Center)
            .Should()
            .Be(Vector3d.Right * Fixed64.Half);
        collider.GetNormalAtPoint(collider.Center)
            .Should()
            .Be(Vector3d.Zero);
        FixedPointAnchor anchor =
            collider.GetClosestSurfaceAnchor(
                collider.Center,
                out Vector3d anchorNormal);
        anchor.TryGetPoint(out Vector3d anchorPoint)
            .Should()
            .BeTrue();
        anchorPoint.Should().Be(Vector3d.Right * Fixed64.Half);
        anchorNormal.Should().Be(Vector3d.Right);
    }

    [Fact]
    public void CuboidAtScalarFace_ShouldRejectUnrepresentableSelectedSurface()
    {
        using GravitasWorldContext context = CreatePositiveScalarFaceContext();
        var collider = new LSCuboidCollider { Size = Vector3d.One };
        Initialize(context, collider);

        FluentActions.Invoking(() => collider.ClosestPointOnSurface(collider.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*coordinate*domain*");
    }

    private static void AssertSurfacePointOutsideDomain(LSCollider collider) =>
        FluentActions.Invoking(() => collider.ClosestPointOnSurface(collider.Center))
            .Should().Throw<InvalidOperationException>()
            .WithMessage("*outside*representable*domain*");

    private static void AssertRepresentableInwardSurface(LSCollider collider)
    {
        Vector3d query = new(
            Fixed64.MinValue,
            Fixed64.Zero,
            Fixed64.Zero);

        Vector3d closest = collider.ClosestPointOnSurface(query);
        closest.X.Should().BeLessThan(collider.Center.X);
        collider.GetNormalAtPoint(query).IsNormalized().Should().BeTrue();
        collider.GetNormalAtPoint(query).X.Should().BeLessThan(Fixed64.Zero);
    }

    private static void Initialize(
        GravitasWorldContext context,
        LSCollider collider)
    {
        var transform = new FixedTransform(
            ScalarFaceCenter,
            FixedQuaternion.Identity,
            Vector3d.One);
        collider.InitializeWithNoBody(new TestMatterAgent(context, transform));
    }

    private static void Initialize(
        GravitasWorldContext context,
        LSCollider2D collider)
    {
        var transform = new FixedTransform(
            ScalarFaceCenter,
            FixedQuaternion.Identity,
            Vector3d.One);
        collider.InitializeWithNoBody(new TestMatterAgent(context, transform));
    }

    private static GravitasWorldContext CreatePositiveScalarFaceContext()
    {
        GravitasWorldContext context = GravitasWorldContext.CreateOwned();
        context.World.TryAddGrid(
            new GridConfiguration(
                new Vector3d(
                    Fixed64.MaxValue - (Fixed64)4,
                    (Fixed64)(-4),
                    (Fixed64)(-4)),
                new Vector3d(
                    Fixed64.MaxValue.Floor(),
                    (Fixed64)4,
                    (Fixed64)4)),
            out _).Should().BeTrue();
        return context;
    }

    private static Vector3d ScalarFaceCenter => new(
        Fixed64.MaxValue - Fixed64.FromFraction(1, 8),
        Fixed64.Zero,
        Fixed64.Zero);
}
