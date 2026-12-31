using System;
using System.Reflection;
using Chronicler.Diagnostics;
using Chronicler.Hashing;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Materials;
using Gravitas.Tests.Support;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Response;

/// <content>Planar contact-response regressions and shared fixtures; grouped cases live in the Groups partial.</content>
public sealed partial class CollisionResponse2DManifoldTests
{
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Resolve_WithUnrepresentableLeverArm_ShouldPreserveResponse(
        bool positiveFace)
    {
        var first = RunUnrepresentableLeverResponse(positiveFace);
        var second = RunUnrepresentableLeverResponse(positiveFace);

        first.LeftLinearVelocity.X.Should().BeLessThan(Fixed64.Two);
        first.RightLinearVelocity.X.Should().BeGreaterThan(-Fixed64.Two);
        first.LeftAngularVelocity.Should().BeGreaterThan(Fixed64.Zero);
        first.RightAngularVelocity.Should().BeLessThan(Fixed64.Zero);
        first.Should().Be(second);
    }

    [Fact]
    public void Resolve_WithUnrepresentableLeverArm_ShouldApplyFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D left = CreateBox(context, Vector2d.Zero);
        SolidBody2D right = CreateBox(context, Vector2d.Right);
        left.Collider.Material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        right.Collider.Material = left.Collider.Material;
        left.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.Two, (Fixed64)4));
        right.ApplyCollisionLinearVelocityDelta(Vector2d.Left * Fixed64.Two);
        var pair = new CollisionPair2D(
            left.Collider,
            right.Collider);
        pair.Manifold.SetContact(
            new ContactAnchor2D(
                new Vector2d(
                    Fixed64.MaxValue,
                    Fixed64.Zero),
                new Vector2d(
                    Fixed64.MinIncrement,
                    Fixed64.One)),
            ContactAnchor2D.FromWorldPoint(
                right.Collider.Center + Vector2d.Forward),
            Fixed64.Half,
            Vector2d.Right);
        Fixed64 tangentialVelocity =
            (left.LinearVelocity - right.LinearVelocity).Y.Abs();

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        (left.LinearVelocity - right.LinearVelocity)
            .Y.Abs()
            .Should()
            .BeLessThan(tangentialVelocity);
    }

    [Fact]
    public void Resolve_WithUnrepresentableNormalAndFrictionImpulses_ShouldRetainStaticFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = Fixed64.MaxValue;
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: false);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        moving.Collider.Material = material;
        wall.Collider.Material = material;
        moving.Mass = Fixed64.MaxValue;
        wall.Mass = Fixed64.MaxValue;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        wall.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            new Vector2d((Fixed64)6, (Fixed64)4));
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Half,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        Fixed64 tangentialVelocity = moving.LinearVelocity.Y.Abs();

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        moving.LinearVelocity.X.Should().Be((Fixed64)3);
        wall.LinearVelocity.X.Should().Be((Fixed64)3);
        (moving.LinearVelocity - wall.LinearVelocity)
            .Y.Abs()
            .Should()
            .BeLessThan(tangentialVelocity);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithUnrepresentableFrictionLimit_ShouldUseExactFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var material = new PhysicsMaterial(
            Fixed64.MaxValue,
            Fixed64.MaxValue,
            Fixed64.Zero);
        moving.Collider.Material = material;
        wall.Collider.Material = material;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            new Vector2d((Fixed64)4, Fixed64.One));
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        moving.LinearVelocity.X.Should().Be(Fixed64.Zero);
        moving.LinearVelocity.Y.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Resolve_WhenExactNormalDeltaWouldOverflowCurrentVelocity_ShouldRejectAtomically(bool grouped)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = Fixed64.MaxValue;
        SolidBody2D left = CreateBox(context, Vector2d.Zero);
        SolidBody2D right = CreateBox(context, Vector2d.Right);
        left.Collider.Material = PhysicsMaterial.Frictionless;
        right.Collider.Material = PhysicsMaterial.Frictionless;
        left.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.MaxValue);
        right.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.MaxValue);
        right.ApplyCollisionAngularVelocityDelta(Fixed64.One);
        var pair = new CollisionPair2D(
            left.Collider,
            right.Collider);
        pair.Manifold.SetContact(
            new ContactAnchor2D(
                new Vector2d(Fixed64.MaxValue, Fixed64.Zero),
                new Vector2d(Fixed64.MinIncrement, Fixed64.Zero)),
            ContactAnchor2D.FromWorldPoint(
                right.Position + Vector2d.Forward),
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        if (grouped)
            pair.Manifold.AddContact(new ContactGroupKey(0, 0, region: 1, sourceIdB: right.Collider.Id + 1),
                new ManifoldContact2D(1UL, Vector2d.Zero, Vector2d.Zero, Fixed64.Zero, Vector2d.Zero));
        Vector2d leftLinear = left.LinearVelocity;
        Fixed64 leftAngular = left.AngularVelocity;
        Vector2d rightLinear = right.LinearVelocity;
        Fixed64 rightAngular = right.AngularVelocity;
        int errorCount = 0;
        string? error = null;
        DiagnosticLevel originalLevel = GravitasLogger.MinimumLevel;
        Action<DiagnosticLevel, string, string> originalHandler =
            GravitasLogger.LogHandler;
        try
        {
            GravitasLogger.MinimumLevel = DiagnosticLevel.Error;
            GravitasLogger.LogHandler = (level, message, _) =>
            {
                if (level != DiagnosticLevel.Error)
                    return;

                errorCount++;
                error = message;
            };
            CollisionResponse2D.Resolve(
                pair,
                applyCachedImpulse: false,
                applyPositionCorrection: false);
        }
        finally
        {
            GravitasLogger.MinimumLevel = originalLevel;
            GravitasLogger.LogHandler = originalHandler;
        }

        left.LinearVelocity.Should().Be(leftLinear);
        left.AngularVelocity.Should().Be(leftAngular);
        right.LinearVelocity.Should().Be(rightLinear);
        right.AngularVelocity.Should().Be(rightAngular);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out _)
            .Should()
            .BeFalse();
        errorCount.Should().Be(1);
        error.Should().Be(
            "2D contact response is outside the representable velocity domain.");
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Resolve_WhenBounceDeltaIsUnrepresentable_ShouldRejectBeforeMutation(
        bool diagnosticsEnabled)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = Fixed64.MaxValue;
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        PhysicsMaterial bouncy =
            PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        moving.Collider.Material = bouncy;
        wall.Collider.Material = bouncy;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.MaxValue);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        Vector2d velocity = moving.LinearVelocity;
        int errorCount = 0;
        DiagnosticLevel originalLevel = GravitasLogger.MinimumLevel;
        Action<DiagnosticLevel, string, string> originalHandler =
            GravitasLogger.LogHandler;
        try
        {
            GravitasLogger.MinimumLevel = diagnosticsEnabled
                ? DiagnosticLevel.Error
                : DiagnosticLevel.None;
            GravitasLogger.LogHandler = (level, _, _) =>
            {
                if (level == DiagnosticLevel.Error)
                    errorCount++;
            };
            CollisionResponse2D.Resolve(
                pair,
                applyCachedImpulse: false,
                applyPositionCorrection: false);
        }
        finally
        {
            GravitasLogger.MinimumLevel = originalLevel;
            GravitasLogger.LogHandler = originalHandler;
        }

        moving.LinearVelocity.Should().Be(velocity);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(
                default, pair.Manifold.PrimaryContact.ContactId,
                out _)
            .Should()
            .BeFalse();
        errorCount.Should().Be(diagnosticsEnabled ? 1 : 0);
    }

    [Theory]
    [InlineData(0, false, false)]
    [InlineData(1, false, false)]
    [InlineData(0, false, true)]
    [InlineData(1, false, true)]
    [InlineData(0, true, false)]
    [InlineData(1, true, false)]
    [InlineData(0, true, true)]
    [InlineData(1, true, true)]
    public void PlanarFace_SymmetricImpactSeparatesWithoutSpin(int restitution, bool lockYaw, bool fullStep)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Settings.RestitutionVelocityThreshold = Fixed64.Zero;
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, Vector2d.Right * (Fixed64)(fullStep ? 3 : 2), immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, (Fixed64)restitution);
        if (lockYaw)
            moving.FreezeAxes = BodyFreezeAxes2D.Rotation;

        if (fullStep)
        {
            moving.AddForce(Vector2d.Right * (Fixed64)16);
            context.Simulate();
            context.LateSimulate();
        }
        else
        {
            var pair = new CollisionPair2D(moving.Collider, wall.Collider);
            moving.ApplyCollisionLinearVelocityDelta(Vector2d.Right * (Fixed64)4);
            AddFaceContacts(pair, depth: Fixed64.Zero);
            pair.MarkColliding(context.FrameCount);
        }

        moving.LinearVelocity.Should().Be(Vector2d.Left * (Fixed64)(4 * restitution));
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ResolvePrepared_AfterAnotherContactMovesTheBody_ShouldKeepTheIncomingMomentArms(bool face)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, Vector2d.Right * Fixed64.Two, immovable: true);
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(Fixed64.Zero, Fixed64.Zero);
        moving.ApplyCollisionLinearVelocityDelta(Vector2d.Right * Fixed64.Two);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        if (face)
            AddFaceContacts(pair, Fixed64.Zero);
        else
            pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);

        ContactSolveState2D incoming = CollisionResponse2D.CaptureIncoming(pair);
        moving.ApplyCollisionPositionState(Vector2d.Forward * Fixed64.Half);
        CollisionResponse2D.ResolvePrepared(pair, incoming, applyCachedImpulse: false, applyPositionCorrection: false);

        moving.Position.Should().Be(Vector2d.Forward * Fixed64.Half);
        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        // Incorrect lever arms can still stop the box by shifting load between the two points.
        for (int i = 0; i < pair.Manifold.Count; i++)
        {
            pair.TryGetWarmStartImpulse(default, pair.Manifold[i].ContactId, out var impulse).Should().BeTrue();
            impulse.NormalImpulse.Should().Be(face ? Fixed64.One : Fixed64.Two);
        }
    }

    [Fact]
    public void ResolvePrepared_WhenCorrectionMovesTheBodyPastTheWall_ShouldUseTheLiveNormal()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, Vector2d.Right, immovable: true);
        moving.Collider.Material = wall.Collider.Material = PhysicsMaterial.Frictionless;
        moving.ApplyCollisionLinearVelocityDelta(Vector2d.Left);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);
        ContactSolveState2D incoming = CollisionResponse2D.CaptureIncoming(pair);

        moving.ApplyCollisionPositionState(Vector2d.Right * Fixed64.Two);
        CollisionResponse2D.ResolvePrepared(pair, incoming, applyCachedImpulse: false, applyPositionCorrection: false)
            .Should().BeFalse();

        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(default, pair.Manifold[0].ContactId, out var impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.One);
    }

    [Fact]
    public void Resolve_WithOffCenterSingleContact_ShouldStillIntroduceAngularVelocity()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        pair.Manifold.SetContact(
            new Vector2d(Fixed64.One, Fixed64.One),
            new Vector2d(Fixed64.One, Fixed64.One),
            Fixed64.Half,
            Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        moving.AngularVelocity.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithConfiguredRestitutionThreshold_ShouldControlBounce()
    {
        Fixed64 highThresholdVelocity = ResolveClosingVelocityAfterResponse(
            threshold: (Fixed64)5,
            initialVelocity: (Fixed64)4);
        Fixed64 zeroThresholdVelocity = ResolveClosingVelocityAfterResponse(
            threshold: Fixed64.Zero,
            initialVelocity: (Fixed64)4);

        highThresholdVelocity.Should().BeGreaterThan(zeroThresholdVelocity);
        highThresholdVelocity.Should().BeGreaterThanOrEqualTo(Fixed64.Zero);
        zeroThresholdVelocity.Should().BeLessThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithZeroContactNormal_ShouldUseColliderCenterFallback()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Zero);
        Fixed64 velocityBefore = moving.LinearVelocity.X;

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.X.Should().BeLessThan(velocityBefore);
    }

    [Fact]
    public void Resolve_WithOpposedContactNormal_ShouldFlipTowardSecondCollider()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, -Vector2d.Right);
        Fixed64 velocityBefore = moving.LinearVelocity.X;

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.X.Should().BeLessThan(velocityBefore);
    }

    [Fact]
    public void Resolve_WithZeroNormalAndNoFallbackDirection_ShouldIgnoreContact()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D first = CreateBox(context, Vector2d.Zero);
        SolidBody2D second = CreateBox(context, Vector2d.Zero);
        var pair = new CollisionPair2D(first.Collider, second.Collider);
        first.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        second.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)(-4), Fixed64.Zero));
        pair.Manifold.SetContact(Vector2d.Zero, Vector2d.Zero, Fixed64.Half, Vector2d.Zero);
        Vector2d firstVelocityBefore = first.LinearVelocity;
        Vector2d secondVelocityBefore = second.LinearVelocity;

        pair.MarkColliding(context.FrameCount);

        CollisionResponse2D.ResolvePrepared(pair, CollisionResponse2D.CaptureIncoming(pair),
            applyCachedImpulse: false, applyPositionCorrection: false).Should().BeFalse();
        first.LinearVelocity.Should().Be(firstVelocityBefore);
        second.LinearVelocity.Should().Be(secondVelocityBefore);
    }

    [Fact]
    public void Resolve_WithTriggerEmptyOrInfiniteMassPair_ShouldNotMutateBodies()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D triggerTarget = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero));
        var trigger = new LSAABBoxCollider2D(new Vector2d((Fixed64)2, (Fixed64)2))
        {
            IsTrigger = true
        };
        trigger.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One)));
        var triggerPair = new CollisionPair2D(trigger, triggerTarget.Collider);
        triggerPair.ColliderB.Should().BeSameAs(trigger);
        triggerPair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        triggerTarget.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        CollisionResponse2D.Resolve(triggerPair);
        triggerTarget.LinearVelocity.Should().Be(Vector2d.Right);

        var leadingTrigger = new LSCompoundCollider2D(
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero))
        {
            IsTrigger = true
        };
        leadingTrigger.InitializeWithNoBody(new TestMatterAgent(
            context,
            new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One)));
        SolidBody2D secondTriggerTarget = CreateBox(context, new Vector2d((Fixed64)3, Fixed64.Zero));
        var leadingTriggerPair = new CollisionPair2D(leadingTrigger, secondTriggerTarget.Collider);
        leadingTriggerPair.ColliderA.Should().BeSameAs(leadingTrigger);
        leadingTriggerPair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        secondTriggerTarget.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        Vector2d secondTriggerPosition = secondTriggerTarget.Position;
        CollisionResponse2D.Resolve(leadingTriggerPair);
        secondTriggerTarget.Position.Should().Be(secondTriggerPosition);
        secondTriggerTarget.LinearVelocity.Should().Be(Vector2d.Right);

        SolidBody2D emptyA = CreateBox(context, new Vector2d((Fixed64)4, Fixed64.Zero));
        SolidBody2D emptyB = CreateBox(context, new Vector2d((Fixed64)6, Fixed64.Zero));
        var emptyPair = new CollisionPair2D(emptyA.Collider, emptyB.Collider);
        emptyA.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        CollisionResponse2D.Resolve(emptyPair);
        emptyA.LinearVelocity.Should().Be(Vector2d.Right);

        SolidBody2D frozenA = CreateBox(context, new Vector2d((Fixed64)8, Fixed64.Zero), immovable: true);
        SolidBody2D frozenB = CreateBox(context, new Vector2d((Fixed64)10, Fixed64.Zero), immovable: true);
        var frozenPair = new CollisionPair2D(frozenA.Collider, frozenB.Collider);
        frozenPair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        CollisionResponse2D.Resolve(frozenPair);
        frozenPair.TryGetWarmStartImpulse(
            default, frozenPair.Manifold.PrimaryContact.ContactId,
            out _).Should().BeFalse();
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Resolve_WithBodylessExactParticipant_ShouldPreserveDynamicResponse(
        bool bodylessFirst)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D? moving = null;
        LSAABBoxCollider2D? bodyless = null;
        if (bodylessFirst)
        {
            bodyless = CreateBodylessBox(
                context,
                new Vector2d((Fixed64)2, Fixed64.Zero));
            moving = CreateBox(context, Vector2d.Zero);
        }
        else
        {
            moving = CreateBox(context, Vector2d.Zero);
            bodyless = CreateBodylessBox(
                context,
                new Vector2d((Fixed64)2, Fixed64.Zero));
        }

        moving.Collider.Material = PhysicsMaterial.Frictionless;
        bodyless.Material = PhysicsMaterial.Frictionless;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.Two);
        var pair = new CollisionPair2D(
            moving.Collider,
            bodyless);
        Vector2d normal =
            (pair.ColliderB.Center - pair.ColliderA.Center).Normalized;
        ContactAnchor2D exact = new(
            new Vector2d(Fixed64.MaxValue, Fixed64.Zero),
            new Vector2d(Fixed64.MinIncrement, Fixed64.Zero));
        pair.Manifold.SetContact(
            pair.ColliderA.Body == null
                ? ContactAnchor2D.FromWorldPoint(pair.ColliderA.Center)
                : exact,
            pair.ColliderB.Body == null
                ? ContactAnchor2D.FromWorldPoint(pair.ColliderB.Center)
                : exact,
            Fixed64.Zero,
            normal);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        moving.LinearVelocity.X.Should().BeLessThan(Fixed64.Two);
        moving.LinearVelocity.X.Should().BeGreaterThanOrEqualTo(
            Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenContactAxisIsFrozen_ShouldSkipUnresolvableCorrectionAndImpulse()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.PositionX | BodyFreezeAxes2D.Rotation;
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        Vector2d positionBefore = moving.Position;

        pair.MarkColliding(context.FrameCount);

        moving.Position.Should().Be(positionBefore);
        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        pair.TryGetWarmStartImpulse(
            default, pair.Manifold.PrimaryContact.ContactId,
            out ContactWarmStartImpulse impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.Zero);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithFrictionlessContact_ShouldPreserveTangentialVelocity()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.Collider.Material = PhysicsMaterial.Frictionless;
        wall.Collider.Material = PhysicsMaterial.Frictionless;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, (Fixed64)2));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        Fixed64 tangentialVelocity = moving.LinearVelocity.Y;

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.X.Should().BeLessThan((Fixed64)4);
        moving.LinearVelocity.Y.Should().Be(tangentialVelocity);
    }

    [Theory]
    [InlineData(0L)]
    [InlineData(1L)]
    public void Resolve_WithSlidingProjectile_ShouldCacheOnlyRemainingNormalImpulse(long closingSpeedRaw)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        var (shot, pair) = CreateProjectileContact(context, PhysicsMaterial.Frictionless);
        Fixed64 closingSpeed = Fixed64.FromRaw(closingSpeedRaw);
        shot.ApplyCollisionLinearVelocityDelta(new Vector2d(closingSpeed, Fixed64.One));

        CollisionResponse2D.Resolve(pair);

        shot.LinearVelocity.Should().Be(Vector2d.Forward);
        shot.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(default, pair.Manifold.PrimaryContact.ContactId, out var impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be(closingSpeed);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenWarmStartStopsNormalMotion_ShouldStillBounceFromIncomingVelocity()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        var (shot, pair) = CreateProjectileContact(context, new PhysicsMaterial(Fixed64.Zero, Fixed64.Zero, Fixed64.One));
        shot.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(default, id, Fixed64.One, Fixed64.Zero);

        CollisionResponse2D.Resolve(pair);

        shot.LinearVelocity.Should().Be(-Vector2d.Right);
        pair.TryGetWarmStartImpulse(default, id, out var impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be((Fixed64)2);
    }

    [Fact]
    public void Resolve_WhenWarmStartStopsNormalMotion_ShouldStillApplyFrictionFromCachedLoad()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        var (shot, pair) = CreateProjectileContact(context, new PhysicsMaterial(Fixed64.One, Fixed64.One, Fixed64.Zero));
        shot.ApplyCollisionLinearVelocityDelta(new Vector2d(Fixed64.One, (Fixed64)4));
        ulong id = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(default, id, Fixed64.One, Fixed64.Zero);

        CollisionResponse2D.Resolve(pair);

        shot.LinearVelocity.Should().Be(Vector2d.Forward * (Fixed64)3);
        shot.AngularVelocity.Should().BeLessThan(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(default, id, out var impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.One);
        impulse.TangentImpulse.Abs().Should().Be(Fixed64.One);
    }

    [Fact]
    public void Resolve_WithNearZeroTangentMobility_ShouldPreserveTangentialVelocity()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.Mass = Fixed64.MaxValue;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d(Fixed64.Zero, Fixed64.One));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);
        pair.StoreWarmStartImpulse(
            default, pair.Manifold.PrimaryContact.ContactId,
            Fixed64.One,
            Fixed64.Zero);
        Fixed64 tangentialVelocity = moving.LinearVelocity.Y;

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.Y.Should().Be(tangentialVelocity);
    }

    [Fact]
    public void Resolve_WithZeroConfiguredRestitutionThreshold_ShouldBounceLowSpeedContact()
    {
        Fixed64 velocity = ResolveClosingVelocityAfterResponse(
            threshold: Fixed64.Zero,
            initialVelocity: Fixed64.FromFraction(1, 8));

        velocity.Should().BeLessThan(Fixed64.Zero);
    }

    [Theory]
    [InlineData(4294967296L)]
    [InlineData(5L)]
    public void Resolve_WithTwoContacts_ShouldApplyPositionCorrectionOnceForPair(long massRaw)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        moving.Mass = Fixed64.FromRaw(massRaw);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        AddFaceContacts(pair, depth: Fixed64.Half);
        Fixed64 expectedCorrection = Fixed64.Half - CollisionResponse2D.PenetrationSlop;

        pair.MarkColliding(context.FrameCount);

        moving.Position.Should().Be(new Vector2d(-expectedCorrection, Fixed64.Zero));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void Resolve_WithTwoFrictionContacts_ShouldOpposeTangentialMotionAndCacheBothContacts(bool highFriction)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        Fixed64 friction = highFriction ? Fixed64.One : Fixed64.Quarter;
        moving.Collider.Material = wall.Collider.Material =
            PhysicsMaterialTestHelper.WithFrictionAndRestitution(friction, Fixed64.Half);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, (Fixed64)20));
        Fixed64 tangentialSpeed = moving.LinearVelocity.Y.Abs();
        AddFaceContacts(pair, depth: Fixed64.Half);

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.Y.Abs().Should().BeLessThan(tangentialSpeed);
        pair.TryGetWarmStartImpulse(default, pair.Manifold[0].ContactId, out ContactWarmStartImpulse first).Should().BeTrue();
        pair.TryGetWarmStartImpulse(default, pair.Manifold[1].ContactId, out ContactWarmStartImpulse second).Should().BeTrue();
        // At unit friction the center of pressure reaches the upper end.
        // A smaller coefficient keeps both ends loaded.
        if (highFriction)
            first.NormalImpulse.Should().Be(Fixed64.Zero);
        else
            first.TangentImpulse.Abs().Should().BeGreaterThan(Fixed64.Zero);
        first.TangentImpulse.Abs().Should().Be(first.NormalImpulse * friction);
        second.TangentImpulse.Abs().Should().Be(second.NormalImpulse * friction);
        second.TangentImpulse.Abs().Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithPositionFrozenDynamicBody_ShouldApplyOffCenterFrictionAsYawOnly()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D angularOnly = CreateBox(context, Vector2d.Zero);
        SolidBody2D moving = CreateBox(context, Vector2d.Right * (Fixed64)2);
        angularOnly.FreezeAxes = BodyFreezeAxes2D.Position;
        var material = new PhysicsMaterial(Fixed64.One, Fixed64.One, Fixed64.Zero);
        angularOnly.Collider.Material = material;
        moving.Collider.Material = material;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)(-4), (Fixed64)2));
        Fixed64 tangentialSpeedBefore = moving.LinearVelocity.Y.Abs();
        var pair = new CollisionPair2D(angularOnly.Collider, moving.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        angularOnly.LinearVelocity.Should().Be(Vector2d.Zero);
        angularOnly.AngularVelocity.Should().NotBe(Fixed64.Zero);
        moving.LinearVelocity.Y.Abs().Should().BeLessThan(tangentialSpeedBefore);
    }

    [Fact]
    public void Resolve_WithCapsuleSideContacts_ShouldOpposeTangentialMotionAndCacheContacts()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D capsule = CreateBody(context, new LSCapsuleCollider2D(Fixed64.Half, (Fixed64)4), Vector2d.Zero);
        capsule.SetRotation(FixedMath.DegToRad((Fixed64)90));
        SolidBody2D floor = CreateBody(
            context,
            new LSAABBoxCollider2D(new Vector2d((Fixed64)5, Fixed64.One)),
            new Vector2d(Fixed64.Zero, -Fixed64.Half),
            immovable: true);
        var pair = new CollisionPair2D(capsule.Collider, floor.Collider);
        CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount).Should().BeTrue();
        pair.Manifold.Count.Should().Be(2);
        capsule.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)20, (Fixed64)(-4)));
        Fixed64 tangentialSpeed = capsule.LinearVelocity.X.Abs();

        pair.MarkColliding(context.FrameCount);

        capsule.LinearVelocity.X.Abs().Should().BeLessThan(tangentialSpeed);
        for (int i = 0; i < pair.Manifold.Count; i++)
        {
            pair.TryGetWarmStartImpulse(default, pair.Manifold[i].ContactId, out ContactWarmStartImpulse impulse).Should().BeTrue();
            impulse.TangentImpulse.Abs().Should().BeGreaterThan(Fixed64.Zero);
        }
    }

    [Fact]
    public void Resolve_WithHighStaticAndZeroDynamicFriction_ShouldHoldTangentialMotion()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        PhysicsMaterial stickyStatic = new((Fixed64)100, Fixed64.Zero, Fixed64.Zero);
        moving.Collider.Material = stickyStatic;
        wall.Collider.Material = stickyStatic;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Half));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.Y.Abs().Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenStaticLimitIsExceeded_ShouldUseDynamicFriction()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.Collider.Material = new PhysicsMaterial(Fixed64.Half, Fixed64.Half, Fixed64.Zero);
        wall.Collider.Material = new PhysicsMaterial(Fixed64.Half, Fixed64.Half, Fixed64.Zero);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, (Fixed64)20));
        Fixed64 tangentialSpeed = moving.LinearVelocity.Y.Abs();
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.Y.Abs().Should().BeLessThan(tangentialSpeed);
        moving.LinearVelocity.Y.Abs().Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithMaterialManifold_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.Collider.Material = new PhysicsMaterial((Fixed64)2, Fixed64.One, Fixed64.Zero);
        wall.Collider.Material = new PhysicsMaterial(Fixed64.Half, Fixed64.FromFraction(1, 4), Fixed64.Half);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Zero, Vector2d.Right);
        Vector2d resetVelocity = new((Fixed64)4, (Fixed64)20);
        moving.ApplyCollisionLinearVelocityDelta(resetVelocity);
        CollisionResponse2D.Resolve(pair);
        moving.ApplyCollisionLinearVelocityDelta(resetVelocity - moving.LinearVelocity);
        moving.ApplyCollisionAngularVelocityDelta(-moving.AngularVelocity);

        long allocatedBytes = MeasureAllocatedBytes(() => CollisionResponse2D.Resolve(pair));

        allocatedBytes.Should().Be(0);
    }

    [Fact]
    public void Resolve_WithExactFrictionFallback_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D left = CreateBox(context, Vector2d.Zero);
        SolidBody2D right = CreateBox(context, Vector2d.Right);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        left.Collider.Material = material;
        right.Collider.Material = material;
        var pair = new CollisionPair2D(
            left.Collider,
            right.Collider);
        pair.Manifold.SetContact(
            new ContactAnchor2D(
                new Vector2d(
                    Fixed64.MaxValue,
                    Fixed64.Zero),
                new Vector2d(
                    Fixed64.MinIncrement,
                    Fixed64.One)),
            ContactAnchor2D.FromWorldPoint(
                right.Collider.Center + Vector2d.Forward),
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        Vector2d leftVelocity =
            new(Fixed64.Two, (Fixed64)4);
        Vector2d rightVelocity =
            Vector2d.Left * Fixed64.Two;

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(
            () =>
            {
                pair.StoreWarmStartImpulse(
                    default, contactId,
                    Fixed64.Zero,
                    Fixed64.Half);
                left.ApplyCollisionLinearVelocityDelta(
                    leftVelocity - left.LinearVelocity);
                left.ApplyCollisionAngularVelocityDelta(
                    -left.AngularVelocity);
                right.ApplyCollisionLinearVelocityDelta(
                    rightVelocity - right.LinearVelocity);
                right.ApplyCollisionAngularVelocityDelta(
                    -right.AngularVelocity);
                CollisionResponse2D.Resolve(
                    pair,
                    applyCachedImpulse: false,
                    applyPositionCorrection: false);
            },
            warmupIterations: 4,
            stabilizationIterations: 2,
            measurementIterations: 4);

        allocatedBytes.Should().Be(0);
    }

    [Fact]
    public void Resolve_WithPositionCorrectionCrossing2DPartitions_ShouldNotAllocateAfterWarmup()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext(extent: 128);
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        Fixed64 correctionStep = context.VoxelSize * (Fixed64)2;
        Fixed64 depth = correctionStep + CollisionResponse2D.PenetrationSlop;

        long allocatedBytes = AllocationTestHelper.MeasureSteadyState(
            () =>
            {
                moving.ApplyCollisionLinearVelocityDelta(-moving.LinearVelocity);
                moving.ApplyCollisionAngularVelocityDelta(-moving.AngularVelocity);
                pair.Manifold.SetContact(moving.Collider.Center, moving.Collider.Center, depth, Vector2d.Right);
                CollisionResponse2D.Resolve(pair);
            },
            warmupIterations: 4,
            stabilizationIterations: 2,
            measurementIterations: 4);

        allocatedBytes.Should().Be(0);
    }

    [Fact]
    public void Resolve_WithCompoundPartMaterial_ShouldUsePartRestitution()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        PhysicsMaterial zeroOwner = PhysicsMaterialTestHelper.WithRestitution(Fixed64.Zero);
        PhysicsMaterial bouncyPart = new(
            Fixed64.One,
            Fixed64.One,
            Fixed64.One,
            restitutionCombine: PhysicsMaterialCombine.Maximum);
        var compound = new LSCompoundCollider2D(
            CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero, bouncyPart));
        SolidBody2D wall = CreateBody(context, compound, Vector2d.Zero, immovable: true);
        SolidBody2D moving = CreateBody(
            context,
            new LSCircleCollider2D(Fixed64.Half),
            new Vector2d(-Fixed64.FromFraction(3, 4), Fixed64.Zero));
        wall.Collider.Material = zeroOwner;
        moving.Collider.Material = zeroOwner;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        CollisionDetection2D.TryCollide(pair, pair.Manifold, context.FrameCount).Should().BeTrue();

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.X.Should().BeLessThan(Fixed64.Zero);
    }

    [Fact]
    public void ResponseBody2D_Create_ShouldUseEffectiveMassAndScalarMoment()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D movable = CreateBox(context, Vector2d.Zero);
        ResponseBody2D movableBody = ResponseBody2D.Create(movable.Collider);
        movableBody.CanTranslate.Should().BeTrue();
        movableBody.CanRotate.Should().BeTrue();
        movableBody.InverseMass.Should().BeGreaterThan(Fixed64.Zero);
        movableBody.InverseMoment.Should().BeGreaterThan(Fixed64.Zero);

        movable.FreezeAxes = BodyFreezeAxes2D.Rotation;
        ResponseBody2D angularDisabled = ResponseBody2D.Create(movable.Collider);
        angularDisabled.CanTranslate.Should().BeTrue();
        angularDisabled.CanRotate.Should().BeFalse();
        angularDisabled.InverseMoment.Should().Be(Fixed64.Zero);

        SolidBody2D immovable = CreateBox(context, new Vector2d((Fixed64)4, Fixed64.Zero), immovable: true);
        ResponseBody2D immovableBody = ResponseBody2D.Create(immovable.Collider);
        immovableBody.CanTranslate.Should().BeFalse();
        immovableBody.CanRotate.Should().BeFalse();
        immovableBody.InverseMass.Should().Be(Fixed64.Zero);

        SolidBody2D kinematic = CreateBox(context, new Vector2d((Fixed64)8, Fixed64.Zero), isKinematic: true);
        ResponseBody2D kinematicBody = ResponseBody2D.Create(kinematic.Collider);
        kinematicBody.CanTranslate.Should().BeFalse();
        kinematicBody.CanRotate.Should().BeFalse();

        SolidBody2D zeroMass = CreateBox(context, new Vector2d((Fixed64)12, Fixed64.Zero));
        zeroMass.Mass = Fixed64.Zero;
        ResponseBody2D zeroMassBody = ResponseBody2D.Create(zeroMass.Collider);
        zeroMassBody.CanTranslate.Should().BeFalse();
        zeroMassBody.CanRotate.Should().BeFalse();
        zeroMassBody.InverseMass.Should().Be(Fixed64.Zero);

        SolidBody2D inactive = CreateBox(context, new Vector2d((Fixed64)16, Fixed64.Zero));
        inactive.Deactivate();
        ResponseBody2D inactiveBody = ResponseBody2D.Create(inactive.Collider);
        inactiveBody.CanTranslate.Should().BeFalse();
        inactiveBody.CanRotate.Should().BeFalse();
        inactiveBody.InverseMass.Should().Be(Fixed64.Zero);
        inactiveBody.InverseMoment.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithStaleCachedImpulse_ShouldClampWarmStartCacheAfterFreshSolve()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(default, contactId, Fixed64.One, Fixed64.One);

        pair.MarkColliding(context.FrameCount);

        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(default, contactId, out ContactWarmStartImpulse impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.Zero);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithOverflowingSeparatingSolve_ShouldCancelWarmStartVelocity()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        moving.Collider.Material = PhysicsMaterial.Frictionless;
        wall.Collider.Material = PhysicsMaterial.Frictionless;
        moving.Mass = Fixed64.MaxValue;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            Vector2d.Left * Fixed64.Two);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.One,
            Fixed64.Zero);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: true,
            applyPositionCorrection: false);

        moving.LinearVelocity.Should().Be(
            Vector2d.Left * Fixed64.Two);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.Zero);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenCompactFrictionAccumulatorOverflows_ShouldUseExactClamp()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D first = CreateBox(context, Vector2d.Zero);
        SolidBody2D second = CreateBox(context, Vector2d.Right);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        first.Collider.Material = material;
        second.Collider.Material = material;
        second.ApplyCollisionLinearVelocityDelta(
            new Vector2d(Fixed64.One, -Fixed64.One));
        var pair = new CollisionPair2D(
            first.Collider,
            second.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.MaxValue,
            Fixed64.MaxValue);
        int errorCount = 0;
        DiagnosticLevel originalLevel = GravitasLogger.MinimumLevel;
        Action<DiagnosticLevel, string, string> originalHandler =
            GravitasLogger.LogHandler;
        try
        {
            GravitasLogger.MinimumLevel = DiagnosticLevel.Error;
            GravitasLogger.LogHandler = (level, _, _) =>
            {
                if (level == DiagnosticLevel.Error)
                    errorCount++;
            };
            CollisionResponse2D.Resolve(
                pair,
                applyCachedImpulse: false,
                applyPositionCorrection: false);
        }
        finally
        {
            GravitasLogger.MinimumLevel = originalLevel;
            GravitasLogger.LogHandler = originalHandler;
        }

        errorCount.Should().Be(0);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().BeLessThan(Fixed64.MaxValue);
        impulse.TangentImpulse.Should().BeLessThan(Fixed64.MaxValue);
        impulse.TangentImpulse.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenMinimumFrictionCacheExceedsMaximumStaticLimit_ShouldUseDynamicLimit()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var material = new PhysicsMaterial(
            Fixed64.MaxValue,
            Fixed64.One,
            Fixed64.Zero);
        moving.Collider.Material = material;
        wall.Collider.Material = material;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.Zero,
            Fixed64.MinValue);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.One);
        impulse.TangentImpulse.Should().Be(-Fixed64.One);
    }

    [Fact]
    public void Resolve_WhenCompactTangentMassIsNearSingular_ShouldUseExactFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        moving.Collider.Material = material;
        wall.Collider.Material = material;
        moving.Mass = Fixed64.MaxValue;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            new Vector2d(
                Fixed64.FromFraction(1, 4),
                Fixed64.One));
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        Fixed64 tangentialSpeed = moving.LinearVelocity.Y;

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        moving.LinearVelocity.Y.Should().BeLessThan(tangentialSpeed);
        moving.LinearVelocity.Y.Should().BeGreaterThanOrEqualTo(
            Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithSubprecisionAngularPointVelocity_ShouldUseExactFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D rotating = CreateBox(
            context,
            Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            Vector2d.Right * Fixed64.Two,
            immovable: true);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        rotating.Collider.Material = material;
        wall.Collider.Material = material;
        rotating.FreezeAxes = BodyFreezeAxes2D.Position;
        Fixed64 angularVelocity =
            Fixed64.Epsilon + Fixed64.MinIncrement;
        rotating.ApplyCollisionAngularVelocityDelta(
            angularVelocity);
        var pair = new CollisionPair2D(
            rotating.Collider,
            wall.Collider);
        Fixed64 lever = Fixed64.FromFraction(1, 1024);
        pair.Manifold.SetContact(
            Vector2d.Right * lever,
            wall.Position,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.One,
            Fixed64.Zero);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        rotating.LinearVelocity.Should().Be(Vector2d.Zero);
        wall.LinearVelocity.Should().Be(Vector2d.Zero);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.One);
        impulse.TangentImpulse.Should().BeGreaterThan(Fixed64.Zero);
        rotating.AngularVelocity.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WhenTangentInverseMassSumOverflows_ShouldUseExactFriction()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D first = CreateBox(context, Vector2d.Zero);
        SolidBody2D second = CreateBox(context, Vector2d.Right);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.One,
            Fixed64.Zero);
        first.Collider.Material = material;
        second.Collider.Material = material;
        first.Mass = Fixed64.MinIncrement;
        second.Mass = Fixed64.MinIncrement;
        first.FreezeAxes = BodyFreezeAxes2D.Rotation;
        second.FreezeAxes = BodyFreezeAxes2D.Rotation;
        first.ApplyCollisionLinearVelocityDelta(Vector2d.Forward);
        var pair = new CollisionPair2D(
            first.Collider,
            second.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.One,
            Fixed64.Zero);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        first.LinearVelocity.Should().Be(
            Vector2d.Forward * Fixed64.Half);
        second.LinearVelocity.Should().Be(
            Vector2d.Forward * Fixed64.Half);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void Resolve_WhenExactFrictionFinalDeltaOverflows_ShouldRejectAtomically(
        bool minimumCache, bool grouped)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var material = new PhysicsMaterial(
            Fixed64.One,
            Fixed64.Zero,
            Fixed64.Zero);
        moving.Collider.Material = material;
        wall.Collider.Material = material;
        moving.Mass = Fixed64.Half;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(Vector2d.One);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        if (grouped)
            pair.Manifold.AddContact(new ContactGroupKey(0, 0, region: 1, sourceIdB: wall.Collider.Id + 1),
                new ManifoldContact2D(1UL, Vector2d.Zero, Vector2d.Zero, Fixed64.Zero, Vector2d.Zero));
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.One,
            minimumCache
                ? Fixed64.MinValue
                : Fixed64.MaxValue);
        int errorCount = 0;
        DiagnosticLevel originalLevel = GravitasLogger.MinimumLevel;
        Action<DiagnosticLevel, string, string> originalHandler =
            GravitasLogger.LogHandler;
        try
        {
            GravitasLogger.MinimumLevel = DiagnosticLevel.Error;
            GravitasLogger.LogHandler = (level, _, _) =>
            {
                if (level == DiagnosticLevel.Error)
                    errorCount++;
            };
            CollisionResponse2D.Resolve(
                pair,
                applyCachedImpulse: false,
                applyPositionCorrection: false);
        }
        finally
        {
            GravitasLogger.MinimumLevel = originalLevel;
            GravitasLogger.LogHandler = originalHandler;
        }

        errorCount.Should().Be(1);
        moving.LinearVelocity.Should().Be(Vector2d.Forward);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        wall.LinearVelocity.Should().Be(Vector2d.Zero);
        wall.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(default, contactId, out _)
            .Should()
            .BeFalse();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Resolve_WhenExactCacheRemovalScalarIsUnrepresentable_ShouldMaterializeBodyDelta(
        bool minimumCache)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        moving.Collider.Material = PhysicsMaterial.Frictionless;
        wall.Collider.Material = PhysicsMaterial.Frictionless;
        moving.Mass = Fixed64.MaxValue;
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(Vector2d.Right);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            Vector2d.Right,
            Vector2d.Right,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.Zero,
            minimumCache
                ? Fixed64.MinValue
                : Fixed64.MaxValue);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        moving.LinearVelocity.Should().Be(
            minimumCache
                ? Vector2d.Backward
                : Vector2d.Forward);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.Zero);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Resolve_WithUnrepresentableFirstWarmStart_ShouldColdSolveBothContacts(bool grouped)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            new Vector2d(Fixed64.One, Fixed64.One),
            new Vector2d(Fixed64.One, Fixed64.One),
            Fixed64.Zero,
            Vector2d.Right);
        pair.Manifold.AddContact(
            new Vector2d(Fixed64.One, -Fixed64.One),
            new Vector2d(Fixed64.One, -Fixed64.One),
            Fixed64.Zero,
            Vector2d.Right);
        if (grouped)
            pair.Manifold.AddContact(new ContactGroupKey(0, 0, region: 1, sourceIdB: wall.Collider.Id + 1),
                new ManifoldContact2D(1UL, Vector2d.Zero, Vector2d.Zero, Fixed64.Zero, Vector2d.Zero));
        ulong firstId = pair.Manifold[0].ContactId;
        ulong secondId = pair.Manifold[1].ContactId;
        pair.StoreWarmStartImpulse(
            default, firstId,
            Fixed64.MaxValue,
            Fixed64.Zero);
        pair.StoreWarmStartImpulse(
            default, secondId,
            Fixed64.Zero,
            Fixed64.Zero);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: true,
            applyPositionCorrection: false);

        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(
                default, firstId,
                out ContactWarmStartImpulse first)
            .Should()
            .BeTrue();
        pair.TryGetWarmStartImpulse(
                default, secondId,
                out ContactWarmStartImpulse second)
            .Should()
            .BeTrue();
        first.NormalImpulse.Should().Be(Fixed64.Zero);
        first.TangentImpulse.Should().Be(Fixed64.Zero);
        second.NormalImpulse.Should().Be(Fixed64.Zero);
        second.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Resolve_WithUnrepresentableCachedTorque_ShouldColdSolveWithoutPartialMutation(
        bool crossIsUnrepresentable)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        context.Environment.MaxSpeed = Fixed64.MaxValue;
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        Vector2d distantPoint =
            Vector2d.Right * (Fixed64.MaxValue / Fixed64.Two);
        pair.Manifold.SetContact(
            distantPoint,
            distantPoint,
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.Zero,
            crossIsUnrepresentable
                ? Fixed64.MaxValue
                : Fixed64.One);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: true,
            applyPositionCorrection: false);

        moving.LinearVelocity.Should().Be(Vector2d.Zero);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().Be(Fixed64.Zero);
        impulse.TangentImpulse.Should().Be(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithExactCachedNormalImpulse_ShouldWarmStart()
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(
            context,
            new Vector2d((Fixed64)2, Fixed64.Zero),
            immovable: true);
        moving.FreezeAxes = BodyFreezeAxes2D.Rotation;
        moving.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.Two);
        var pair = new CollisionPair2D(
            moving.Collider,
            wall.Collider);
        pair.Manifold.SetContact(
            new ContactAnchor2D(
                new Vector2d(Fixed64.MaxValue, Fixed64.Zero),
                new Vector2d(Fixed64.MinIncrement, Fixed64.Zero)),
            ContactAnchor2D.FromWorldPoint(wall.Collider.Center),
            Fixed64.Zero,
            Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;
        pair.StoreWarmStartImpulse(
            default, contactId,
            Fixed64.One,
            Fixed64.Zero);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: true,
            applyPositionCorrection: false);

        moving.LinearVelocity.X.Should().BeLessThan(Fixed64.Two);
        moving.AngularVelocity.Should().Be(Fixed64.Zero);
        pair.TryGetWarmStartImpulse(
                default, contactId,
                out ContactWarmStartImpulse impulse)
            .Should()
            .BeTrue();
        impulse.NormalImpulse.Should().BeGreaterThan(Fixed64.Zero);
    }

    [Fact]
    public void Resolve_WithClosingVelocity_ShouldRefreshWarmStartCache()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d((Fixed64)4, Fixed64.Zero));
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);
        ulong contactId = pair.Manifold.PrimaryContact.ContactId;

        pair.MarkColliding(context.FrameCount);

        pair.TryGetWarmStartImpulse(default, contactId, out ContactWarmStartImpulse impulse).Should().BeTrue();
        impulse.NormalImpulse.Should().BeGreaterThan(Fixed64.Zero);
    }

    private static void AddFaceContacts(CollisionPair2D pair, Fixed64 depth)
    {
        pair.Manifold.SetContact(
            new Vector2d(Fixed64.One, -Fixed64.One),
            new Vector2d(Fixed64.One, -Fixed64.One),
            depth,
            Vector2d.Right);
        pair.Manifold.AddContact(
            new Vector2d(Fixed64.One, Fixed64.One),
            new Vector2d(Fixed64.One, Fixed64.One),
            depth,
            Vector2d.Right);
    }

    private static LSAABBoxCollider2D CreateBodylessBox(
        GravitasWorldContext context,
        Vector2d position)
    {
        var collider = new LSAABBoxCollider2D(Vector2d.One);
        collider.InitializeWithNoBody(
            new TestMatterAgent(
                context,
                new FixedTransform(
                    position.ToVector3d(Fixed64.Zero),
                    FixedQuaternion.Identity,
                    Vector3d.One)));
        return collider;
    }

    private static (
        Vector2d LeftLinearVelocity,
        Fixed64 LeftAngularVelocity,
        Vector2d RightLinearVelocity,
        Fixed64 RightAngularVelocity,
        ChronicleHash ReplayHash) RunUnrepresentableLeverResponse(
            bool positiveFace)
    {
        using GravitasWorldContext context =
            Physics2DTestWorld.CreateContext();
        SolidBody2D left = CreateBox(context, Vector2d.Zero);
        SolidBody2D right = CreateBox(context, Vector2d.Right);
        left.Collider.Material = PhysicsMaterial.Frictionless;
        right.Collider.Material = PhysicsMaterial.Frictionless;
        left.ApplyCollisionLinearVelocityDelta(
            Vector2d.Right * Fixed64.Two);
        right.ApplyCollisionLinearVelocityDelta(
            Vector2d.Left * Fixed64.Two);
        var pair = new CollisionPair2D(
            left.Collider,
            right.Collider);
        Fixed64 face = positiveFace
            ? Fixed64.MaxValue
            : Fixed64.MinValue;
        Fixed64 outward = positiveFace
            ? Fixed64.MinIncrement
            : -Fixed64.MinIncrement;
        pair.Manifold.SetContact(
            new ContactAnchor2D(
                new Vector2d(face, Fixed64.Zero),
                new Vector2d(outward, Fixed64.One)),
            ContactAnchor2D.FromWorldPoint(
                right.Collider.Center + Vector2d.Forward),
            Fixed64.Half,
            Vector2d.Right);

        CollisionResponse2D.Resolve(
            pair,
            applyCachedImpulse: false,
            applyPositionCorrection: false);

        return (
            left.LinearVelocity,
            left.AngularVelocity,
            right.LinearVelocity,
            right.AngularVelocity,
            context.ComputeReplayHash(
                GravitasReplayHashMode.AuthoritativeWithSolverCaches));
    }

    private static Fixed64 ResolveClosingVelocityAfterResponse(Fixed64 threshold, Fixed64 initialVelocity)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        context.Settings.RestitutionVelocityThreshold = threshold;
        SolidBody2D moving = CreateBox(context, Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, new Vector2d((Fixed64)2, Fixed64.Zero), immovable: true);
        moving.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        wall.Collider.Material = PhysicsMaterialTestHelper.WithRestitution(Fixed64.One);
        moving.ApplyCollisionLinearVelocityDelta(new Vector2d(initialVelocity, Fixed64.Zero));
        var pair = new CollisionPair2D(moving.Collider, wall.Collider);
        pair.Manifold.SetContact(Vector2d.Right, Vector2d.Right, Fixed64.Half, Vector2d.Right);

        pair.MarkColliding(context.FrameCount);

        return moving.LinearVelocity.X;
    }

    private static SwiftList<CollisionPair2D> QueueResponsePair(GravitasWorldContext context, CollisionPair2D pair)
    {
        pair.RefreshContactDependencies();
        object key = typeof(GravitasPhysics2DService).GetMethod("CreatePairKey",
            BindingFlags.Static | BindingFlags.NonPublic)!.Invoke(null, new object[] { pair.Id1, pair.Id2 })!;
        typeof(GravitasPhysics2DService).GetMethod("RegisterPair", BindingFlags.Instance | BindingFlags.NonPublic)!
            .Invoke(context.Physics2D, new[] { key, (object)pair });
        var queued = (SwiftList<CollisionPair2D>)typeof(GravitasPhysics2DService)
            .GetField("_discreteResponsePairs", BindingFlags.Instance | BindingFlags.NonPublic)!
            .GetValue(context.Physics2D)!;
        queued.Add(pair);
        return queued;
    }

    private static (SolidBody2D Shot, CollisionPair2D Pair) CreateProjectileContact(
        GravitasWorldContext context, PhysicsMaterial material)
    {
        // The small circle's high inverse inertia requires an exact normal solve.
        Fixed64 radius = Fixed64.FromFraction(1, 32);
        SolidBody2D shot = CreateBody(context, new LSCircleCollider2D(radius), Vector2d.Zero);
        SolidBody2D wall = CreateBox(context, Vector2d.Right * (Fixed64.One + radius), immovable: true);
        shot.Collider.Material = wall.Collider.Material = material;
        var pair = new CollisionPair2D(shot.Collider, wall.Collider);
        Vector2d point = Vector2d.Right * radius;
        pair.Manifold.SetContact(point, point, Fixed64.Zero, Vector2d.Right);
        return (shot, pair);
    }

    private static SolidBody2D CreateBox(
        GravitasWorldContext context,
        Vector2d position,
        bool immovable = false,
        bool isKinematic = false)
    {
        return CreateBody(
            context,
            new LSAABBoxCollider2D(new Vector2d((Fixed64)2, (Fixed64)2)),
            position,
            immovable,
            isKinematic);
    }

    private static SolidBody2D CreateBody(
        GravitasWorldContext context,
        LSCollider2D collider,
        Vector2d position,
        bool immovable = false,
        bool isKinematic = false)
    {
        var body = new SolidBody2D(
            new TestMatterAgent(context, new FixedTransform(
                new Vector3d(position.X, Fixed64.Zero, position.Y),
                FixedQuaternion.Identity,
                Vector3d.One)),
            collider)
        {
            Mass = Fixed64.One
        };
        body.Initialize(
            position,
            motionType: immovable
                ? PhysicsMobilityType.Static
                : isKinematic
                    ? PhysicsMobilityType.Kinematic
                    : PhysicsMobilityType.Dynamic);
        return body;
    }

    private static long MeasureAllocatedBytes(Action action)
        => AllocationTestHelper.MeasureSinglePass(action);
}
