using System;
using System.Collections.Generic;
using System.Linq;
using System.Text.Json.Nodes;
using Chronicler;
using Chronicler.Serialization;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Support;
using Gravitas.Tests.Serialization;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.Physics2D;

public sealed class BodyColliderAttachment2DTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Fact]
    public void RoverSensor_UsesCommittedChassisAndTargetPosesInTheSameStep()
    {
        using var context = CreateContext(frameRate: 1);
        SolidBody2D chassis = CreateBody(context, Vector2d.Zero);
        SolidBody2D movingTarget = CreateBody(context, new Vector2d(5, 2));
        SolidBody2D oldPoseTarget = CreateBody(context, new Vector2d(2, 0));
        var attachment = chassis.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var entered = new List<LSCollider2D>();
        attachment.OnOverlapEnter += entered.Add;
        Fixed64 inertia = chassis.MomentOfInertia;

        Assert.Equal(1, attachment.Id);
        Assert.True(attachment.IsAttached);
        Assert.Equal(new Vector2d(2, 0), attachment.Center);
        chassis.AddLinearImpulse(new Vector2d(3, 0));
        chassis.AddAngularImpulse(inertia * Fixed64.HalfPi);
        movingTarget.AddLinearImpulse(new Vector2d(-2, 0));
        Step(context);

        Assert.Equal(new Vector2d(3, 0), chassis.Position);
        Assert.True(Vector2d.TryTransformPoint(chassis.Position, new Vector2d(2, 0), chassis.Rotation, out Vector2d center));
        Assert.Equal(center, attachment.Center);
        Assert.Equal(new Vector2d(3, 2), movingTarget.Position);
        Assert.Same(movingTarget.Collider, Assert.Single(entered));
        Assert.Equal(Vector2d.Zero, oldPoseTarget.LinearVelocity);
        Assert.Equal(new Vector2d(-2, 0), movingTarget.LinearVelocity);
        Assert.Equal(Fixed64.One, chassis.Mass);
        Assert.Equal(inertia, chassis.MomentOfInertia);
        Assert.Equal(3, context.Physics2D.ColliderCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Overlaps_ObserveThePostResponsePoseAcrossPartitionBoundaries(bool serviceStep)
    {
        using var context = CreateContext(frameRate: 16);
        var floor = new LSAABBoxCollider2D(new Vector2d(16, 2)) { Material = PhysicsMaterial.Frictionless };
        floor.InitializeWithNoBody(CreateAgent(context, new Vector2d(0, -1)));
        var collider = new LSCircleCollider2D((Fixed64)2) { Material = PhysicsMaterial.Frictionless };
        var owner = new SolidBody2D(CreateAgent(context, Vector2d.Zero), collider)
        { Mass = Fixed64.One, FreezeAxes = BodyFreezeAxes2D.Rotation, SleepEnabled = false };
        owner.Initialize(Vector2d.Zero);
        owner.UseManualGrounding();
        SolidBody2D target = CreateBody(context, new Vector2d(4, 2), PhysicsMobilityType.Static, new PhysicsLayer(1));
        var attachment = owner.AttachCollider(1, new Vector2d(4, 0), Fixed64.FromFraction(3, 4), PhysicsLayerMask.FromLayer(1));
        var entered = new List<LSCollider2D>();
        attachment.OnOverlapEnter += entered.Add;
        if (serviceStep)
        {
            context.Physics2D.Simulate();
            context.Physics2D.LateSimulate();
        }
        else Step(context);

        Assert.True(owner.Position.Y > Fixed64.One);
        Assert.Equal(owner.Position + new Vector2d(4, 0), attachment.Center);
        Assert.Same(target.Collider, Assert.Single(entered));
    }

    [Fact]
    public void Overlaps_UseTargetMaskAcrossMobilityAndSortAttachmentsById()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D sleeping = CreateBody(context, new Vector2d(3, 1));
        sleeping.SleepEnabled = true;
        sleeping.Sleep();
        var kinematic = CreateBody(context, new Vector2d(2, 0), PhysicsMobilityType.Kinematic);
        var stationary = CreateBody(context, new Vector2d(3, -1), PhysicsMobilityType.Static);
        var geometry = new LSCircleCollider2D(Fixed64.Quarter);
        geometry.InitializeWithNoBody(CreateAgent(context, new Vector2d(1, 1)));
        var trigger = new LSCircleCollider2D(Fixed64.Quarter) { IsTrigger = true };
        trigger.InitializeWithNoBody(CreateAgent(context, new Vector2d(1, -1)));
        _ = CreateBody(context, new Vector2d(2, 1), layer: new PhysicsLayer(1));
        var mask = PhysicsLayerMask.FromLayer(0);
        var later = owner.AttachCollider(20, new Vector2d(2, 0), (Fixed64)3, mask);
        var earlier = owner.AttachCollider(10, new Vector2d(2, 0), (Fixed64)3, mask);
        var last = owner.AttachCollider(30, new Vector2d(2, 0), (Fixed64)3, mask);
        var events = new List<(int Attachment, char Kind, int Target)>();
        Subscribe(later.Id, later);
        Subscribe(earlier.Id, earlier);
        Subscribe(last.Id, last);

        void Subscribe(int id, BodyColliderAttachment2D attachment)
        {
            attachment.OnOverlapEnter += target => events.Add((id, 'E', target.Id));
            attachment.OnOverlapStay += target => events.Add((id, 'S', target.Id));
        }

        Step(context);

        int[] targets = new[] { sleeping.Collider, kinematic.Collider, stationary.Collider, geometry, trigger }
            .Select(target => target.Id).Order().ToArray();
        var expected = new List<(int, char, int)>();
        foreach (int id in new[] { earlier.Id, later.Id, last.Id })
        {
            foreach (int target in targets)
            {
                expected.Add((id, 'E', target));
                expected.Add((id, 'S', target));
            }
        }
        Assert.Equal(expected, events);
        Assert.True(sleeping.IsSleeping);
    }

    [Fact]
    public void Reconfigure_ReconcilesEventsNextStepAndDetachRetiresCurrentOverlapOnce()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D first = CreateBody(context, new Vector2d(2, 0));
        SolidBody2D second = CreateBody(context, new Vector2d(4, 0), layer: new PhysicsLayer(1));
        var attachment = owner.AttachCollider(3, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.FromLayer(0));
        var entered = new List<LSCollider2D>();
        var exited = new List<LSCollider2D>();
        attachment.OnOverlapEnter += entered.Add;
        attachment.OnOverlapExit += exited.Add;
        int unexpectedCallbacks = 0;
        void Unsubscribed(LSCollider2D _) => unexpectedCallbacks++;
        attachment.OnOverlapEnter += Unsubscribed;
        attachment.OnOverlapStay += Unsubscribed;
        attachment.OnOverlapExit += Unsubscribed;
        attachment.OnOverlapEnter -= Unsubscribed;
        attachment.OnOverlapStay -= Unsubscribed;
        attachment.OnOverlapExit -= Unsubscribed;
        Step(context);

        attachment.Reconfigure(new Vector2d(4, 0), Fixed64.Quarter, PhysicsLayerMask.FromLayer(1));
        Assert.Same(first.Collider, Assert.Single(entered));
        Assert.Empty(exited);
        Step(context);
        Assert.Equal(new Vector2d(4, 0), attachment.Center);
        Assert.Equal(new[] { first.Collider, second.Collider }, entered);
        Assert.Same(first.Collider, Assert.Single(exited));

        attachment.Reconfigure(new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.FromLayer(0));
        Step(context);
        Assert.Equal(new[] { first.Collider, second.Collider, first.Collider }, entered);
        Assert.Equal(new[] { first.Collider, second.Collider }, exited);

        Assert.False(owner.DetachCollider(99));
        Assert.True(owner.DetachCollider(attachment.Id));
        Assert.False(attachment.IsAttached);
        Assert.False(owner.DetachCollider(attachment.Id));
        Assert.Equal(new[] { first.Collider, second.Collider, first.Collider }, exited);
        Assert.Throws<InvalidOperationException>(() => attachment.Reconfigure(Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All));
        Step(context);
        Assert.Equal(0, unexpectedCallbacks);
        Assert.Equal(3, exited.Count);
    }

    [Fact]
    public void TargetRetirement_ExitsBeforeReusingTheColliderObject()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D earlier = CreateBody(context, new Vector2d(2, 0));
        SolidBody2D target = CreateBody(context, new Vector2d(2, 1));
        SolidBody2D unrelated = CreateBody(context, new Vector2d(5, 0));
        var attachment = owner.AttachCollider(2, new Vector2d(2, 0), Fixed64.One, PhysicsLayerMask.All);
        var changes = new List<(char, LSCollider2D)>();
        attachment.OnOverlapEnter += collider => changes.Add(('E', collider));
        attachment.OnOverlapExit += collider => changes.Add(('X', collider));
        Step(context);

        unrelated.Deactivate();
        Assert.Equal(new[] { ('E', earlier.Collider), ('E', target.Collider) }, changes);
        target.Deactivate();
        Assert.Equal(('X', target.Collider), changes[^1]);
        Assert.Equal(3, changes.Count);
        target.Initialize(new Vector2d(2, 1));
        Step(context);

        Assert.Equal(('E', target.Collider), changes[^1]);
        Assert.Equal(4, changes.Count);
        Assert.True(attachment.IsAttached);
    }

    [Fact]
    public void Events_UseRegistrationOrderAfterAColliderSlotIsReused()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D retired = CreateBody(context, new Vector2d(2, 0));
        SolidBody2D earlier = CreateBody(context, new Vector2d(2, 1));
        int oldId = retired.Collider.Id;
        retired.Deactivate();
        SolidBody2D later = CreateBody(context, new Vector2d(2, -1));
        Assert.Equal(oldId, later.Collider.Id);
        Assert.True(later.Collider.Id < earlier.Collider.Id);
        var attachment = owner.AttachCollider(1, new Vector2d(2, 0), Fixed64.One, PhysicsLayerMask.All);
        var entered = new List<LSCollider2D>();
        attachment.OnOverlapEnter += entered.Add;

        Step(context);

        Assert.Equal(new[] { earlier.Collider, later.Collider }, entered);
    }

    [Fact]
    public void Events_GroupByBodyRegistrationOrderRegardlessOfAttachmentInsertion()
    {
        using var context = CreateContext();
        SolidBody2D earlier = CreateBody(context, Vector2d.Zero);
        SolidBody2D later = CreateBody(context, new Vector2d(8, 0));
        SolidBody2D latest = CreateBody(context, new Vector2d(16, 0));
        SolidBody2D firstTarget = CreateBody(context, new Vector2d(2, 0));
        SolidBody2D nextTarget = CreateBody(context, new Vector2d(10, 0));
        SolidBody2D lastTarget = CreateBody(context, new Vector2d(18, 0));
        var second = later.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var first = earlier.AttachCollider(2, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var last = latest.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var entered = new List<LSCollider2D>();
        second.OnOverlapEnter += entered.Add;
        first.OnOverlapEnter += entered.Add;
        last.OnOverlapEnter += entered.Add;

        Step(context);

        Assert.Equal(new[] { firstTarget.Collider, nextTarget.Collider, lastTarget.Collider }, entered);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ExitCallbackFailure_StillRetiresTheAttachmentAndDeliversOtherExits(bool removeOwner)
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D first = CreateBody(context, new Vector2d(2, 0));
        SolidBody2D second = CreateBody(context, new Vector2d(2, 1));
        var attachment = owner.AttachCollider(1, new Vector2d(2, 0), Fixed64.One, PhysicsLayerMask.All);
        var exited = new List<LSCollider2D>();
        var failure = new InvalidOperationException("first exit failed");
        attachment.OnOverlapExit += target =>
        {
            exited.Add(target);
            if (ReferenceEquals(target, first.Collider)) throw failure;
        };
        Step(context);

        var actual = Assert.Throws<InvalidOperationException>(() =>
        {
            if (removeOwner) owner.Deactivate();
            else owner.DetachCollider(attachment.Id);
        });

        Assert.Same(failure, actual);
        Assert.Equal(!removeOwner, owner.Active);
        Assert.False(attachment.IsAttached);
        Assert.Equal(new[] { first.Collider, second.Collider }, exited);
        Step(context);
        Assert.Equal(2, exited.Count);
    }

    [Fact]
    public void EnterCallbackFailure_PublishesHistoryAndBlocksReentrantMutation()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D target = CreateBody(context, new Vector2d(2, 0));
        string targetColliderRecord = JsonRecordSerializer.Serialize(target.Collider);
        var attachment = owner.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var failure = new InvalidOperationException("enter failed");
        int enters = 0, stays = 0;
        attachment.OnOverlapEnter += _ =>
        {
            enters++;
            Assert.Throws<InvalidOperationException>(() => owner.DetachCollider(attachment.Id));
            Assert.Throws<InvalidOperationException>(target.Deactivate);
            Assert.Throws<InvalidOperationException>(target.Collider.Simulate);
            Assert.Throws<InvalidOperationException>(context.Collisions2D.Reset);
            Assert.Throws<InvalidOperationException>(() => JsonRecordSerializer.Populate(target.Collider, targetColliderRecord));
            throw failure;
        };
        attachment.OnOverlapStay += _ => stays++;

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(() => Step(context)));
        Assert.Equal(1, enters);
        Assert.Equal(1, stays);
        Assert.True(attachment.IsAttached);
        Assert.True(target.Active);
        Step(context);
        Assert.Equal(1, enters);
        Assert.Equal(2, stays);
    }

    [Fact]
    public void Attachment_RequiresAnActivePure2DStepBoundaryAndResetRetiresIt()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;

        context.Simulate();
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.LateSimulate();
        var attachment = owner.AttachCollider(1, Vector2d.Zero, Fixed64.One, PhysicsLayerMask.All);
        Assert.Throws<InvalidOperationException>(() => context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed);
        var settings = new PhysicsSettings(4, null) { RuntimeMode = PhysicsRuntimeMode.Both };
        Assert.Throws<InvalidOperationException>(() => context.ApplySettings(settings));
        Assert.Equal(PhysicsRuntimeMode.TwoD, context.Settings.RuntimeMode);

        context.Reset();
        Assert.False(attachment.IsAttached);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
    }

    [Fact]
    public void InvalidAttachmentGeometryOrIdentity_DoesNotReplaceRegisteredState()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        var attachment = owner.AttachCollider(3, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        var before = context.ComputeReplayHash();

        Assert.ThrowsAny<ArgumentException>(() => owner.AttachCollider(0, Vector2d.Zero, Fixed64.Half, PhysicsLayerMask.All));
        Assert.ThrowsAny<ArgumentException>(() => owner.AttachCollider(3, Vector2d.Zero, Fixed64.Half, PhysicsLayerMask.All));
        Assert.ThrowsAny<ArgumentException>(() => owner.AttachCollider(4, new Vector2d(4096, 0), Fixed64.One, PhysicsLayerMask.All));
        Assert.ThrowsAny<ArgumentException>(() => attachment.Reconfigure(Vector2d.Zero, -Fixed64.One, PhysicsLayerMask.None));

        Assert.Equal(before, context.ComputeReplayHash());
        Assert.True(attachment.IsAttached);
        Assert.Equal(new Vector2d(2, 0), attachment.Center);
        owner.Deactivate();
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(3, Vector2d.Zero, Fixed64.Half, PhysicsLayerMask.All));
    }

    [Theory]
    [InlineData(true, 9, 0)]
    [InlineData(true, 7, 2)]
    [InlineData(false, -7, 2)]
    public void UnrepresentableWorldCircle_RejectsCreationWithoutAddingAnAttachment(bool positive, int offset, int radius)
    {
        using var context = CreateContext();
        Fixed64 x = positive ? Fixed64.MaxValue - (Fixed64)8 : Fixed64.MinValue + (Fixed64)8;
        SolidBody2D owner = CreateBody(context, new Vector2d(x, Fixed64.Zero));
        var before = context.ComputeReplayHash();

        Assert.Throws<OverflowException>(() =>
            owner.AttachCollider(1, new Vector2d(offset, 0), (Fixed64)radius, PhysicsLayerMask.All));

        Assert.Equal(before, context.ComputeReplayHash());
        Assert.False(owner.DetachCollider(1));
    }

    [Fact]
    public void WarmOverlapChanges_DoNotAllocate()
    {
        using var context = CreateContext();
        SolidBody2D owner = CreateBody(context, Vector2d.Zero);
        SolidBody2D target = CreateBody(context, new Vector2d(3, 0));
        var attachment = owner.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        int entered = 0, exited = 0;
        attachment.OnOverlapEnter += _ => entered++;
        attachment.OnOverlapExit += _ => exited++;
        var inside = new Vector2d(2, 0);
        var outside = new Vector2d(3, 0);

        long allocated = AllocationTestHelper.MeasureSteadyState(() =>
        {
            target.SetPosition(inside);
            Step(context);
            target.SetPosition(outside);
            Step(context);
        });

        Assert.Equal(0L, allocated);
        Assert.True(entered > 0);
        Assert.Equal(entered, exited);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void PopulateActiveOverlap_ContinuesWithStayAndKeepsReplayState(GravitasSerializationTransport transport)
    {
        using var source = CreateContext();
        SolidBody2D original = CreateBody(source, Vector2d.Zero);
        SolidBody2D sourceTarget = CreateBody(source, new Vector2d(2, 0), PhysicsMobilityType.Static);
        SolidBody2D secondSourceTarget = CreateBody(source, new Vector2d(2, 1), PhysicsMobilityType.Static);
        original.AttachCollider(11, new Vector2d(2, 0), Fixed64.One, PhysicsLayerMask.All);
        Step(source);
        object payload = GravitasSerializationHarness.Serialize(original, transport,
            TargetLinks(sourceTarget.Collider, secondSourceTarget.Collider));

        using var target = CreateContext();
        var firstSlot = new LSCircleCollider2D(Fixed64.Quarter);
        var secondSlot = new LSCircleCollider2D(Fixed64.Quarter);
        firstSlot.InitializeWithNoBody(CreateAgent(target, new Vector2d(-2, 0)));
        secondSlot.InitializeWithNoBody(CreateAgent(target, new Vector2d(-3, 0)));
        firstSlot.Deactivate();
        secondSlot.Deactivate();
        SolidBody2D restored = CreateBody(target, Vector2d.Zero);
        SolidBody2D targetColliderOwner = CreateBody(target, new Vector2d(2, 0), PhysicsMobilityType.Static);
        SolidBody2D secondTargetColliderOwner = CreateBody(target, new Vector2d(2, 1), PhysicsMobilityType.Static);
        Assert.NotEqual(sourceTarget.Collider.Id, targetColliderOwner.Collider.Id);
        var shell = restored.AttachCollider(11, new Vector2d(8, 0), Fixed64.Quarter, PhysicsLayerMask.None);
        int enters = 0;
        var stayed = new List<LSCollider2D>();
        var exited = new List<LSCollider2D>();
        shell.OnOverlapEnter += _ => enters++;
        shell.OnOverlapStay += stayed.Add;
        shell.OnOverlapExit += exited.Add;
        Step(target);

        GravitasSerializationHarness.Populate(restored, payload, transport,
            TargetLinks(targetColliderOwner.Collider, secondTargetColliderOwner.Collider));
        Assert.Equal(source.ComputeReplayHash(), target.ComputeReplayHash());
        Assert.Equal(new Vector2d(2, 0), shell.Center);
        Step(source);
        Step(target);
        Assert.Equal(0, enters);
        Assert.Equal(new[] { targetColliderOwner.Collider, secondTargetColliderOwner.Collider }, stayed);
        Assert.Empty(exited);
        Assert.Equal(source.ComputeReplayHash(), target.ComputeReplayHash());

        sourceTarget.SetPosition(new Vector2d(4, 0));
        targetColliderOwner.SetPosition(new Vector2d(4, 0));
        Step(source);
        Step(target);
        Assert.Equal(0, enters);
        Assert.Same(secondTargetColliderOwner.Collider, stayed[^1]);
        Assert.Same(targetColliderOwner.Collider, Assert.Single(exited));
        Assert.Equal(source.ComputeReplayHash(), target.ComputeReplayHash());
    }

    [Fact]
    public void RestoreRejectsMissingShellAndMismatchedLinkWithoutPublishingState()
    {
        using var source = CreateContext();
        SolidBody2D original = CreateBody(source, Vector2d.Zero);
        SolidBody2D sourceTarget = CreateBody(source, new Vector2d(2, 0));
        original.AttachCollider(11, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        Step(source);
        string payload = JsonRecordSerializer.Serialize(original, TargetLinks(sourceTarget.Collider));

        using var destination = CreateContext();
        SolidBody2D restored = CreateBody(destination, Vector2d.Zero);
        _ = CreateBody(destination, new Vector2d(2, 0));
        var destinationHash = destination.ComputeReplayHash();
        Assert.Contains("shells", Assert.Throws<InvalidOperationException>(() =>
            JsonRecordSerializer.Populate(restored, payload)).Message);
        Assert.Equal(destinationHash, destination.ComputeReplayHash());

        var shell = restored.AttachCollider(11, new Vector2d(8, 0), Fixed64.Quarter, PhysicsLayerMask.None);
        destinationHash = destination.ComputeReplayHash();
        Assert.Contains("owning context", Assert.Throws<InvalidOperationException>(() =>
            JsonRecordSerializer.Populate(restored, payload, TargetLinks(sourceTarget.Collider))).Message);
        Assert.Equal(destinationHash, destination.ComputeReplayHash());
        Assert.Equal(new Vector2d(8, 0), shell.Center);

        Assert.Contains("owning context", Assert.Throws<InvalidOperationException>(() =>
            JsonRecordSerializer.Populate(restored, payload, TargetLinks(restored.Collider))).Message);
        var unregistered = new LSCircleCollider2D(Fixed64.Quarter);
        Assert.Contains("owning context", Assert.Throws<InvalidOperationException>(() =>
            JsonRecordSerializer.Populate(restored, payload, TargetLinks(unregistered))).Message);
        Assert.Equal(destinationHash, destination.ComputeReplayHash());
    }

    [Fact]
    public void PopulateDisabledOverlapTarget_PreservesItsPendingExit()
    {
        using var source = CreateContext();
        SolidBody2D original = CreateBody(source, Vector2d.Zero);
        SolidBody2D sourceTarget = CreateBody(source, new Vector2d(2, 0));
        var originalAttachment = original.AttachCollider(11, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        Step(source);
        sourceTarget.Collider.IsActive = false;
        string payload = JsonRecordSerializer.Serialize(original, TargetLinks(sourceTarget.Collider));

        using var destination = CreateContext();
        SolidBody2D restored = CreateBody(destination, Vector2d.Zero);
        SolidBody2D restoredTarget = CreateBody(destination, new Vector2d(2, 0));
        var shell = restored.AttachCollider(11, new Vector2d(8, 0), Fixed64.Quarter, PhysicsLayerMask.None);
        Step(destination);
        restoredTarget.Collider.IsActive = false;
        JsonRecordSerializer.Populate(restored, payload, TargetLinks(restoredTarget.Collider));

        int sourceExits = 0, restoredExits = 0;
        originalAttachment.OnOverlapExit += target => { Assert.Same(sourceTarget.Collider, target); sourceExits++; };
        shell.OnOverlapExit += target => { Assert.Same(restoredTarget.Collider, target); restoredExits++; };
        Assert.Equal(source.ComputeReplayHash(), destination.ComputeReplayHash());
        Step(source);
        Step(destination);
        Assert.Equal((1, 1), (sourceExits, restoredExits));
        Assert.Equal(source.ComputeReplayHash(), destination.ComputeReplayHash());
    }

    [Theory]
    [InlineData("ColliderAttachmentCount", 2)]
    [InlineData("ColliderAttachment0Id", 12)]
    [InlineData("ColliderAttachment0OverlapCount", -1)]
    [InlineData("ColliderAttachment0OverlapCount", 4)]
    [InlineData("ColliderAttachment0OverlapCount", 2)]
    [InlineData("ColliderAttachment0Overlap0", 0)]
    public void MalformedAttachmentRecord_LeavesLiveStateUnchanged(string key, int value)
    {
        using var world = CreateContext();
        SolidBody2D body = CreateBody(world, Vector2d.Zero);
        SolidBody2D overlap = CreateBody(world, new Vector2d(2, 0));
        _ = CreateBody(world, new Vector2d(5, 0));
        body.AttachCollider(11, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        Step(world);
        ChronicleContext links = TargetLinks(overlap.Collider);
        var edited = JsonNode.Parse(JsonRecordSerializer.Serialize(body, links))!.AsObject();
        edited[key] = key == "ColliderAttachment0Overlap0" ? null : JsonValue.Create(value);
        if (key == "ColliderAttachment0OverlapCount" && value == 2)
            edited["ColliderAttachment0Overlap1"] = edited["ColliderAttachment0Overlap0"]!.DeepClone();
        var before = world.ComputeReplayHash();

        Assert.Throws<InvalidOperationException>(() => JsonRecordSerializer.Populate(body, edited.ToJsonString(), links));
        Assert.Equal(before, world.ComputeReplayHash());
    }

    [Fact]
    public void LegacyPayload_PreservesTheAttachedHandleAndClearsCurrentHistory()
    {
        using var world = CreateContext();
        SolidBody2D body = CreateBody(world, Vector2d.Zero);
        _ = CreateBody(world, new Vector2d(2, 0));
        string withoutAttachments = JsonRecordSerializer.Serialize(body);
        var attachment = body.AttachCollider(1, new Vector2d(2, 0), Fixed64.Half, PhysicsLayerMask.All);
        int enters = 0;
        attachment.OnOverlapEnter += _ => enters++;
        Step(world);
        Assert.Equal(1, enters);

        JsonRecordSerializer.Populate(body, withoutAttachments);
        Assert.True(attachment.IsAttached);
        Assert.Equal(new Vector2d(2, 0), attachment.LocalOffset);
        Step(world);
        Assert.Equal(2, enters);
    }

    private static ChronicleContext TargetLinks(LSCollider2D first, LSCollider2D? second = null)
    {
        var context = new ChronicleContext();
        context.Links.RegisterInstance("first-target", first);
        if (second != null)
            context.Links.RegisterInstance("second-target", second);
        return context;
    }

    private static GravitasWorldContext CreateContext(int frameRate = 4)
    {
        GravitasWorldContext context = Physics2DTestWorld.CreateContext(frameRate);
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        return context;
    }

    private static SolidBody2D CreateBody(GravitasWorldContext context, Vector2d position,
        PhysicsMobilityType motionType = PhysicsMobilityType.Dynamic, PhysicsLayer layer = default)
    {
        var body = new SolidBody2D(CreateAgent(context, position), new LSCircleCollider2D(Fixed64.Quarter) { Layer = layer })
        {
            Mass = Fixed64.One,
            SleepEnabled = false
        };
        body.Initialize(position, motionType: motionType);
        return body;
    }

    private static TestMatterAgent CreateAgent(GravitasWorldContext context, Vector2d position) =>
        new(context, new FixedTransform(new Vector3d(position.X, Fixed64.Zero, position.Y), FixedQuaternion.Identity, Vector3d.One));

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
