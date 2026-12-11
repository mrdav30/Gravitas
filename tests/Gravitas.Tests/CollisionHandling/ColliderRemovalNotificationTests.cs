using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests;

public sealed class ColliderRemovalNotificationTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialBodyRemoval_CompletesBeforePropagatingNativeExitFailure(bool trigger)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.ThreeD);
        var body = scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half }, Vector3d.Zero, FixedQuaternion.Identity);
        var other = CreateBodylessSphere(context, Vector3d.Zero, trigger);
        Step(context);
        int id = body.Collider.Id;
        Assert.NotNull(context.Physics.GetCollisionPair(id, other.Id));
        var failure = new InvalidOperationException("native spatial exit");
        int exits = 0;
        void Fail() { exits++; throw failure; }
        if (trigger) other.OnTriggerExit += _ => Fail();
        else other.OnContactExit += _ => Fail();

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(body.Body.Deactivate));
        Assert.False(body.Body.Active);
        Assert.False(body.Collider.IsActive);
        Assert.Equal(-1, body.Collider.Id);
        Assert.False(context.Physics.TryGetColliderById(id, out _));
        Assert.Equal(0, context.Physics.BodyCount);
        Assert.Equal(1, context.Physics.ColliderCount);
        Assert.Null(context.Physics.GetCollisionPair(id, other.Id));
        var hits = new SwiftList<Physics3DHit>();
        context.Query3D.OverlapCircleAll(body.Body.Position3d, Fixed64.One, PhysicsLayerMask.All, hits);
        Assert.DoesNotContain(hits, hit => ReferenceEquals(body.Collider, hit.Collider));
        body.Body.Deactivate();
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarBodyRemoval_CompletesBeforePropagatingNativeExitFailure(bool trigger)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        var other = CreateBodylessCircle(context, Vector2d.Zero, trigger);
        Step(context);
        int id = body.Collider.Id;
        Assert.True(body.Collider.TryGetCollisionPair(other.Id, out _));
        var failure = new InvalidOperationException("native planar exit");
        int exits = 0;
        void Fail() { exits++; throw failure; }
        if (trigger) other.OnTriggerExit += _ => Fail();
        else other.OnContactExit += _ => Fail();

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(body.Deactivate));
        Assert.False(body.Active);
        Assert.False(body.Collider.IsActive);
        Assert.Equal(-1, body.Collider.Id);
        Assert.False(context.Physics2D.TryGetColliderById(id, out _));
        Assert.Equal(0, context.Physics2D.BodyCount);
        Assert.Equal(1, context.Physics2D.ColliderCount);
        Assert.False(other.TryGetCollisionPair(id, out _));
        var hits = new SwiftList<Physics2DHit>();
        context.Query2D.OverlapCircleAll(body.Position, Fixed64.One, PhysicsLayerMask.All, hits);
        Assert.DoesNotContain(hits, hit => ReferenceEquals(body.Collider, hit.Collider));
        body.Deactivate();
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialBodylessRemoval_FinishesLaterPairsAndAttachmentsAfterExitFailure(bool trigger)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.ThreeD);
        var removed = CreateBodylessSphere(context, Vector3d.Zero, trigger);
        var first = scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
            -Vector3d.Right * Fixed64.FromFraction(3, 4), FixedQuaternion.Identity);
        var second = scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
            Vector3d.Right * Fixed64.FromFraction(3, 4), FixedQuaternion.Identity);
        var attachment = first.Body.AttachCollider(1, Vector3d.Zero, Fixed64.Two, PhysicsLayerMask.All);
        var overlapEntries = new List<LSCollider>();
        attachment.OnOverlapEnter += overlapEntries.Add;
        Step(context);
        int id = removed.Id;
        Assert.NotNull(context.Physics.GetCollisionPair(id, first.Collider.Id));
        Assert.NotNull(context.Physics.GetCollisionPair(id, second.Collider.Id));
        Assert.Contains(removed, overlapEntries);

        var nativeTargets = new List<LSCollider>();
        var firstFailure = new InvalidOperationException("first spatial exit");
        var laterFailure = new InvalidOperationException("later spatial exit");
        int failures = 0, counterpartExits = 0, attachmentExits = 0;
        bool registeredAfterRecursiveRemoval = false;
        void Fail() { throw ++failures == 1 ? firstFailure : laterFailure; }
        void RecordNative(LSCollider target)
        {
            nativeTargets.Add(target);
            if (nativeTargets.Count == 1)
            {
                removed.Deactivate();
                registeredAfterRecursiveRemoval = context.Physics.TryGetColliderById(id, out var original)
                    && ReferenceEquals(removed, original);
            }
            Fail();
        }
        if (trigger)
        {
            removed.OnTriggerExit += RecordNative;
            first.Collider.OnTriggerExit += _ => { counterpartExits++; Fail(); };
            second.Collider.OnTriggerExit += _ => { counterpartExits++; Fail(); };
        }
        else removed.OnContactExit += other => RecordNative(other.Collider);
        LSCollider? attachmentTarget = null;
        int idAtAttachmentExit = int.MinValue;
        bool registeredAtAttachmentExit = true;
        attachment.OnOverlapExit += target =>
        {
            attachmentTarget = target;
            idAtAttachmentExit = target.Id;
            registeredAtAttachmentExit = context.Physics.TryGetColliderById(id, out _);
            attachmentExits++;
            throw laterFailure;
        };

        Assert.Same(firstFailure, Assert.Throws<InvalidOperationException>(removed.Deactivate));
        Assert.Equal(new[] { first.Collider, second.Collider }, nativeTargets);
        Assert.Equal(trigger ? 2 : 0, counterpartExits);
        Assert.True(registeredAfterRecursiveRemoval);
        Assert.Same(removed, attachmentTarget);
        Assert.Equal(-1, idAtAttachmentExit);
        Assert.False(registeredAtAttachmentExit);
        Assert.False(removed.IsActive);
        Assert.Equal(2, context.Physics.ColliderCount);
        Assert.Equal(2, context.Physics.BodyCount);
        Assert.Null(context.Physics.GetCollisionPair(id, first.Collider.Id));
        Assert.Null(context.Physics.GetCollisionPair(id, second.Collider.Id));
        var hits = new SwiftList<Physics3DHit>();
        context.Query3D.OverlapCircleAll(Vector3d.Zero, Fixed64.Two, PhysicsLayerMask.All, hits);
        Assert.DoesNotContain(hits, hit => ReferenceEquals(removed, hit.Collider));
        removed.Deactivate();
        Step(context);
        Assert.Equal(2, nativeTargets.Count);
        Assert.Equal(1, attachmentExits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarBodylessRemoval_FinishesLaterPairsAndAttachmentsAfterExitFailure(bool trigger)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        var removed = CreateBodylessCircle(context, Vector2d.Zero, trigger);
        SolidBody2D first = CreateCircle(context, -Vector2d.Right * Fixed64.FromFraction(3, 4));
        SolidBody2D second = CreateCircle(context, Vector2d.Right * Fixed64.FromFraction(3, 4));
        var attachment = first.AttachCollider(1, Vector2d.Zero, Fixed64.Two, PhysicsLayerMask.All);
        var overlapEntries = new List<LSCollider2D>();
        attachment.OnOverlapEnter += overlapEntries.Add;
        Step(context);
        int id = removed.Id;
        Assert.True(removed.TryGetCollisionPair(first.Collider.Id, out _));
        Assert.True(removed.TryGetCollisionPair(second.Collider.Id, out _));
        Assert.Contains(removed, overlapEntries);

        var nativeTargets = new List<LSCollider2D>();
        var firstFailure = new InvalidOperationException("first planar exit");
        var laterFailure = new InvalidOperationException("later planar exit");
        int failures = 0, counterpartExits = 0, attachmentExits = 0;
        bool registeredAfterRecursiveRemoval = false;
        void Fail() { throw ++failures == 1 ? firstFailure : laterFailure; }
        void RecordNative(LSCollider2D target)
        {
            nativeTargets.Add(target);
            if (nativeTargets.Count == 1)
            {
                removed.Deactivate();
                registeredAfterRecursiveRemoval = context.Physics2D.TryGetColliderById(id, out var original)
                    && ReferenceEquals(removed, original);
            }
            Fail();
        }
        if (trigger)
        {
            removed.OnTriggerExit += RecordNative;
            first.Collider.OnTriggerExit += _ => { counterpartExits++; Fail(); };
            second.Collider.OnTriggerExit += _ => { counterpartExits++; Fail(); };
        }
        else removed.OnContactExit += other => RecordNative(other.Collider);
        LSCollider2D? attachmentTarget = null;
        int idAtAttachmentExit = int.MinValue;
        bool registeredAtAttachmentExit = true;
        attachment.OnOverlapExit += target =>
        {
            attachmentTarget = target;
            idAtAttachmentExit = target.Id;
            registeredAtAttachmentExit = context.Physics2D.TryGetColliderById(id, out _);
            attachmentExits++;
            throw laterFailure;
        };

        Assert.Same(firstFailure, Assert.Throws<InvalidOperationException>(removed.Deactivate));
        Assert.Equal(new[] { first.Collider, second.Collider }, nativeTargets);
        Assert.Equal(trigger ? 2 : 0, counterpartExits);
        Assert.True(registeredAfterRecursiveRemoval);
        Assert.Same(removed, attachmentTarget);
        Assert.Equal(-1, idAtAttachmentExit);
        Assert.False(registeredAtAttachmentExit);
        Assert.False(removed.IsActive);
        Assert.Equal(2, context.Physics2D.ColliderCount);
        Assert.Equal(2, context.Physics2D.BodyCount);
        Assert.False(context.Physics2D.TryGetColliderById(id, out _));
        Assert.False(removed.TryGetCollisionPair(first.Collider.Id, out _));
        Assert.False(removed.TryGetCollisionPair(second.Collider.Id, out _));
        var hits = new SwiftList<Physics2DHit>();
        context.Query2D.OverlapCircleAll(Vector2d.Zero, Fixed64.Two, PhysicsLayerMask.All, hits);
        Assert.DoesNotContain(hits, hit => ReferenceEquals(removed, hit.Collider));
        removed.Deactivate();
        Step(context);
        Assert.Equal(2, nativeTargets.Count);
        Assert.Equal(1, attachmentExits);
    }

    [Theory]
    [InlineData(false, true)]
    [InlineData(true, true)]
    [InlineData(true, false)]
    public void SpatialBodyRemoval_PreservesReplacementInTheResetLifetime(bool reuseBody, bool exitThrows)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.ThreeD);
        SolidBody body = CreateSphere(scenario, Vector3d.Zero);
        var first = CreateBodylessSphere(context, Vector3d.Zero, trigger: true);
        var later = CreateBodylessSphere(context, Vector3d.Zero, trigger: true);
        var oldAttachment = body.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All);
        Step(context);
        int id = body.Collider.Id, dynamicId = body.DynamicId;
        Assert.NotNull(context.Physics.GetCollisionPair(id, first.Id));
        Assert.NotNull(context.Physics.GetCollisionPair(id, later.Id));
        var failure = new InvalidOperationException("spatial exit reset");
        var replacementPosition = new Vector3d(6, 0, 0);
        SolidBody? replacement = null;
        BodyColliderAttachment3D? newAttachment = null;
        int exits = 0;
        bool registeredAfterRecursiveRemoval = false;
        void ResetRegistration()
        {
            if (++exits != 1) return;
            body.Deactivate();
            registeredAfterRecursiveRemoval = body.Active && context.Physics.TryGetColliderById(id, out _);
            context.Reset();
            if (reuseBody)
            {
                body.Initialize(replacementPosition, FixedQuaternion.Identity);
                replacement = body;
            }
            else replacement = CreateSphere(scenario, replacementPosition);
            newAttachment = replacement.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All);
            if (exitThrows)
                throw failure;
        }
        first.OnTriggerExit += _ => ResetRegistration();
        later.OnTriggerExit += _ => ResetRegistration();

        if (exitThrows)
            Assert.Same(failure, Assert.Throws<InvalidOperationException>(body.Deactivate));
        else
            body.Deactivate();
        Assert.True(registeredAfterRecursiveRemoval);
        Assert.Equal(1, exits);
        Assert.False(oldAttachment.IsAttached);
        Assert.Equal(reuseBody, body.Active);
        Assert.Equal(reuseBody ? id : -1, body.Collider.Id);
        Assert.Equal(reuseBody ? dynamicId : -1, body.DynamicId);
        Assert.NotNull(replacement);
        Assert.NotNull(newAttachment);
        Assert.True(newAttachment.IsAttached);
        Assert.Equal(id, replacement.Collider.Id);
        Assert.Equal(dynamicId, replacement.DynamicId);
        Assert.True(context.Physics.TryGetColliderById(id, out var registered));
        Assert.Same(replacement.Collider, registered);
        Assert.Equal(1, context.Physics.BodyCount);
        Assert.Equal(1, context.Physics.ColliderCount);

        replacement.AddLinearImpulse(Vector3d.Right);
        Step(context);
        Assert.Equal(replacementPosition + Vector3d.Right * Fixed64.Quarter, replacement.Position3d);
        Assert.Equal(replacement.Position3d, newAttachment.Center);
        Assert.Equal(1, exits);
    }

    [Fact]
    public void PlanarBodyRemoval_PreservesReplacementInTheResetLifetime()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        var first = CreateBodylessCircle(context, Vector2d.Zero, trigger: true);
        var later = CreateBodylessCircle(context, Vector2d.Zero, trigger: true);
        var oldAttachment = body.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All);
        Step(context);
        int id = body.Collider.Id, dynamicId = body.DynamicId;
        Assert.True(body.Collider.TryGetCollisionPair(first.Id, out _));
        Assert.True(body.Collider.TryGetCollisionPair(later.Id, out _));
        var failure = new InvalidOperationException("planar exit reset");
        var replacementPosition = new Vector2d(6, 0);
        SolidBody2D? replacement = null;
        BodyColliderAttachment2D? newAttachment = null;
        int exits = 0;
        bool registeredAfterRecursiveRemoval = false;
        void ResetAndFail()
        {
            if (++exits != 1) return;
            body.Deactivate();
            registeredAfterRecursiveRemoval = body.Active && context.Physics2D.TryGetColliderById(id, out _);
            context.Reset();
            replacement = CreateCircle(context, replacementPosition);
            newAttachment = replacement.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All);
            throw failure;
        }
        first.OnTriggerExit += _ => ResetAndFail();
        later.OnTriggerExit += _ => ResetAndFail();

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(body.Deactivate));
        Assert.True(registeredAfterRecursiveRemoval);
        Assert.Equal(1, exits);
        Assert.False(oldAttachment.IsAttached);
        Assert.False(body.Active);
        Assert.Equal(-1, body.Collider.Id);
        Assert.Equal(-1, body.DynamicId);
        Assert.NotNull(replacement);
        Assert.NotNull(newAttachment);
        Assert.True(newAttachment.IsAttached);
        Assert.Equal(id, replacement.Collider.Id);
        Assert.Equal(dynamicId, replacement.DynamicId);
        Assert.True(context.Physics2D.TryGetColliderById(id, out var registered));
        Assert.Same(replacement.Collider, registered);
        Assert.Equal(1, context.Physics2D.BodyCount);
        Assert.Equal(1, context.Physics2D.ColliderCount);

        replacement.AddLinearImpulse(Vector2d.Right);
        Step(context);
        Assert.Equal(replacementPosition + Vector2d.Right * Fixed64.Quarter, replacement.Position);
        Assert.Equal(replacement.Position, newAttachment.Center);
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarBodyRemoval_PreservesItsColliderReboundAsBodylessDuringReset(bool throwAfterReset)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        LSCollider2D collider = body.Collider;
        var trigger = CreateBodylessCircle(context, Vector2d.Zero, trigger: true);
        Step(context);
        Assert.True(collider.TryGetCollisionPair(trigger.Id, out _));
        int id = collider.Id;
        var position = new Vector2d(6, 0);
        var failure = new InvalidOperationException("planar body exit rebind");
        trigger.OnTriggerExit += _ =>
        {
            context.Reset();
            body.Agent.Transform.LocalPosition = new Vector3d(position.X, Fixed64.Zero, position.Y);
            collider.InitializeWithNoBody(body.Agent);
            if (throwAfterReset) throw failure;
        };

        if (throwAfterReset) Assert.Same(failure, Assert.Throws<InvalidOperationException>(body.Deactivate));
        else body.Deactivate();
        Assert.False(body.Active);
        Assert.Equal(-1, body.DynamicId);
        Assert.Equal(0, context.Physics2D.BodyCount);
        Assert.True(collider.IsActive);
        Assert.Null(collider.Body);
        Assert.Equal(id, collider.Id);
        Assert.True(context.Physics2D.TryGetColliderById(id, out var registered));
        Assert.Same(collider, registered);
        Step(context);
        var hits = new SwiftList<Physics2DHit>();
        context.Query2D.OverlapCircleAll(position, Fixed64.One, hits);
        Assert.Same(collider, Assert.Single(hits).Collider);
    }

    [Fact]
    public void PlanarBodyRemoval_AfterResetCannotRemoveTheReusedDynamicSlot()
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        SolidBody2D original = CreateCircle(context, Vector2d.Zero);
        int originalDynamicId = original.DynamicId;
        int originalColliderId = original.Collider.Id;
        context.Reset();
        var replacementPosition = new Vector2d(6, 0);
        SolidBody2D replacement = CreateCircle(context, replacementPosition);
        Assert.Equal(originalDynamicId, replacement.DynamicId);

        original.Deactivate();

        Assert.False(original.Active);
        Assert.Equal(-1, original.DynamicId);
        Assert.Equal(1, context.Physics2D.BodyCount);
        Assert.True(context.Physics2D.TryGetColliderById(originalColliderId, out var registered));
        Assert.Same(replacement.Collider, registered);
        replacement.AddLinearImpulse(Vector2d.Right);
        Step(context);
        Assert.Equal(replacementPosition + Vector2d.Right * Fixed64.Quarter, replacement.Position);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SpatialBodylessRemoval_PreservesTheSameShellReboundDuringReset(bool throwAfterReset)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.ThreeD);
        var agent = Agent(context, Vector3d.Zero);
        var trigger = new LSSphereCollider { Radius = Fixed64.Half, IsTrigger = true };
        trigger.InitializeWithNoBody(agent);
        SolidBody body = CreateSphere(scenario, Vector3d.Zero);
        Step(context);
        int id = trigger.Id;
        Assert.NotNull(context.Physics.GetCollisionPair(id, body.Collider.Id));
        var failure = new InvalidOperationException("spatial bodyless exit reset");
        var reboundPosition = new Vector3d(6, 0, 0);
        int exits = 0;
        trigger.OnTriggerExit += _ =>
        {
            exits++;
            context.Reset();
            agent.Transform.LocalPosition = reboundPosition;
            trigger.InitializeWithNoBody(agent);
            if (throwAfterReset) throw failure;
        };

        if (throwAfterReset) Assert.Same(failure, Assert.Throws<InvalidOperationException>(trigger.Deactivate));
        else trigger.Deactivate();
        Assert.True(trigger.IsActive);
        Assert.Equal(id, trigger.Id);
        Assert.True(context.Physics.TryGetColliderById(id, out var registered));
        Assert.Same(trigger, registered);
        Assert.Equal(1, context.Physics.ColliderCount);
        Step(context);
        var hits = new SwiftList<Physics3DHit>();
        context.Query3D.OverlapCircleAll(reboundPosition, Fixed64.One, PhysicsLayerMask.All, hits);
        Assert.Same(trigger, Assert.Single(hits).Collider);
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void PlanarBodylessRemoval_PreservesTheSameShellReboundDuringReset(bool throwAfterReset)
    {
        using GravitasWorldContext context = Physics2DTestWorld.CreateContext();
        Configure(context, PhysicsRuntimeMode.TwoD);
        var agent = Agent(context, Vector3d.Zero);
        var trigger = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = true };
        trigger.InitializeWithNoBody(agent);
        SolidBody2D body = CreateCircle(context, Vector2d.Zero);
        Step(context);
        int id = trigger.Id;
        Assert.True(trigger.TryGetCollisionPair(body.Collider.Id, out _));
        var failure = new InvalidOperationException("planar bodyless exit reset");
        var reboundPosition = new Vector2d(6, 0);
        int exits = 0;
        trigger.OnTriggerExit += _ =>
        {
            exits++;
            context.Reset();
            agent.Transform.LocalPosition = new Vector3d(reboundPosition.X, Fixed64.Zero, reboundPosition.Y);
            trigger.InitializeWithNoBody(agent);
            if (throwAfterReset) throw failure;
        };

        if (throwAfterReset) Assert.Same(failure, Assert.Throws<InvalidOperationException>(trigger.Deactivate));
        else trigger.Deactivate();
        Assert.True(trigger.IsActive);
        Assert.Equal(id, trigger.Id);
        Assert.True(context.Physics2D.TryGetColliderById(id, out var registered));
        Assert.Same(trigger, registered);
        Assert.Equal(1, context.Physics2D.ColliderCount);
        Step(context);
        var hits = new SwiftList<Physics2DHit>();
        context.Query2D.OverlapCircleAll(reboundPosition, Fixed64.One, hits);
        Assert.Same(trigger, Assert.Single(hits).Collider);
        Assert.Equal(1, exits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedPlanarBodylessRemoval_FinishesRemainingPairsUnlessContextResets(bool reset)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.Mixed);
        var removed = CreateBodylessCircle(context, Vector2d.Zero, trigger: true);
        var first = scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
            -Vector3d.Right * Fixed64.FromFraction(3, 4), FixedQuaternion.Identity);
        var second = scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half },
            Vector3d.Right * Fixed64.FromFraction(3, 4), FixedQuaternion.Identity);
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        var failure = new InvalidOperationException("first mixed planar exit");
        var laterFailure = new InvalidOperationException("later mixed planar exit");
        var targets = new List<LSCollider>();
        int nativeExits = 0;
        removed.OnMixedTriggerExit += other =>
        {
            targets.Add(other);
            if (reset && targets.Count == 1) context.Reset();
            throw targets.Count == 1 ? failure : laterFailure;
        };
        first.Collider.OnMixedTriggerExit += _ => nativeExits++;
        second.Collider.OnMixedTriggerExit += _ => nativeExits++;

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(removed.Deactivate));
        if (reset) Assert.Same(first.Collider, Assert.Single(targets));
        else Assert.Equal(new[] { first.Collider, second.Collider }, targets);
        Assert.Equal(reset ? 1 : 2, nativeExits);
        Assert.False(removed.IsActive);
        Assert.Equal(-1, removed.Id);
        Assert.Equal(0, context.Physics2D.ColliderCount);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        removed.Deactivate();
        Step(context);
        Assert.Equal(reset ? 1 : 2, targets.Count);
        Assert.Equal(reset ? 1 : 2, nativeExits);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void MixedSpatialBodylessRemoval_FinishesRemainingPairsUnlessContextResets(bool reset)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        Configure(context, PhysicsRuntimeMode.Mixed);
        var removed = CreateBodylessSphere(context, Vector3d.Zero, trigger: true);
        SolidBody2D first = CreateCircle(context, -Vector2d.Right * Fixed64.FromFraction(3, 4));
        SolidBody2D second = CreateCircle(context, Vector2d.Right * Fixed64.FromFraction(3, 4));
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        var failure = new InvalidOperationException("first mixed spatial exit");
        var laterFailure = new InvalidOperationException("later mixed spatial exit");
        var targets = new List<LSCollider2D>();
        int nativeExits = 0;
        removed.OnMixedTriggerExit += other =>
        {
            targets.Add(other);
            if (reset && targets.Count == 1) context.Reset();
            throw targets.Count == 1 ? failure : laterFailure;
        };
        first.Collider.OnMixedTriggerExit += _ => nativeExits++;
        second.Collider.OnMixedTriggerExit += _ => nativeExits++;

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(removed.Deactivate));
        if (reset)
        {
            Assert.Same(first.Collider, Assert.Single(targets));
            Assert.InRange(nativeExits, 0, 1);
        }
        else
        {
            Assert.Equal(new[] { first.Collider, second.Collider }, targets);
            Assert.Equal(2, nativeExits);
        }
        Assert.False(removed.IsActive);
        Assert.Equal(-1, removed.Id);
        Assert.Equal(0, context.Physics.ColliderCount);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        int exitsAfterRemoval = nativeExits;
        removed.Deactivate();
        Step(context);
        Assert.Equal(reset ? 1 : 2, targets.Count);
        Assert.Equal(exitsAfterRemoval, nativeExits);
    }

    private static void Configure(GravitasWorldContext context, PhysicsRuntimeMode mode)
    {
        context.Settings.RuntimeMode = mode;
        context.SetFrameRate(4);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
    }

    private static SolidBody2D CreateCircle(GravitasWorldContext context, Vector2d position)
    {
        var body = new SolidBody2D(new TestMatterAgent(context), new LSCircleCollider2D(Fixed64.Half)) { Mass = Fixed64.One };
        body.Initialize(position);
        return body;
    }

    private static SolidBody CreateSphere(PhysicsScenarioBuilder scenario, Vector3d position) =>
        scenario.CreateBody(new LSSphereCollider { Radius = Fixed64.Half }, position, FixedQuaternion.Identity).Body;

    private static LSCircleCollider2D CreateBodylessCircle(GravitasWorldContext context, Vector2d position, bool trigger)
    {
        var circle = new LSCircleCollider2D(Fixed64.Half) { IsTrigger = trigger };
        circle.InitializeWithNoBody(Agent(context, new Vector3d(position.X, Fixed64.Zero, position.Y)));
        return circle;
    }

    private static LSSphereCollider CreateBodylessSphere(GravitasWorldContext context, Vector3d position, bool trigger)
    {
        var sphere = new LSSphereCollider { Radius = Fixed64.Half, IsTrigger = trigger };
        sphere.InitializeWithNoBody(Agent(context, position));
        return sphere;
    }

    private static TestMatterAgent Agent(GravitasWorldContext context, Vector3d position) =>
        new(context, new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One));

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
