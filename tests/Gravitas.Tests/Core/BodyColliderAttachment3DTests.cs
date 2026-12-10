using System;
using System.Collections.Generic;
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

namespace Gravitas.Tests.Core;

public sealed class BodyColliderAttachment3DTests
{
    public static TheoryData<GravitasSerializationTransport> Transports => GravitasSerializationTransportCases.All();

    [Fact]
    public void Attachment_TracksCommittedPositionAndThreeAxisOrientation()
    {
        using var scenario = CreateScenario(frameRate: 1);
        SolidBody owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d offset = new(2, 1, 1);
        var attachment = owner.AttachCollider(1, offset, Fixed64.Quarter, PhysicsLayerMask.All);
        SolidBody oldTarget = CreateBody(scenario.Context, offset, PhysicsMobilityType.Static);
        Vector3d translated = new(3, 2, -1);
        owner.SetRotation(FixedQuaternion.FromEulerAnglesInDegrees((Fixed64)25, (Fixed64)50, (Fixed64)35));
        Assert.True(owner.Rotation.TryTransformPoint(translated, offset, out Vector3d expected));
        Vector3d income = new(-1, 1, 0);
        SolidBody movingTarget = CreateBody(scenario.Context, expected - income);
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;

        Assert.Same(owner, attachment.Body);
        Assert.Equal(offset, attachment.LocalOffset);
        Assert.Equal(Fixed64.Quarter, attachment.Radius);
        Assert.Equal(PhysicsLayerMask.All, attachment.TargetLayers);
        Assert.Equal(offset, attachment.Center);
        Fixed3x3 inertia = owner.InverseInertiaTensor;
        owner.AddLinearImpulse(translated);
        movingTarget.AddLinearImpulse(income);
        Step(scenario.Context);

        Assert.Equal(translated, owner.Position3d);
        Assert.Equal(expected, movingTarget.Position3d);
        Assert.Equal(expected, attachment.Center);
        Assert.Same(movingTarget.Collider, Assert.Single(entered));
        Assert.Equal(Vector3d.Zero, oldTarget.LinearVelocity);
        Assert.Equal(income, movingTarget.LinearVelocity);
        Assert.Equal(Fixed64.One, owner.Mass);
        Assert.Equal(inertia, owner.InverseInertiaTensor);
        Assert.Equal(3, scenario.Context.Physics.ColliderCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SphereOverlap_DistinguishesExactYTouchSeparationAndFullContainment(bool cuboid)
    {
        using var scenario = CreateScenario();
        SolidBody owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        Fixed64 sum = Fixed64.One + Fixed64.Half;
        LSCollider touching = CreateTarget(new Vector3d(center.X, center.Y + sum, center.Z));
        LSCollider separated = CreateTarget(new Vector3d(center.X, center.Y - sum - Fixed64.FromRaw(1), center.Z));
        LSCollider containing = CreateTarget(center, (Fixed64)2);
        LSCollider CreateTarget(Vector3d position, Fixed64? extent = null)
        {
            Fixed64 half = extent ?? Fixed64.One;
            LSCollider collider = cuboid
                ? new LSCuboidCollider { Size = new Vector3d(half * 2, half * 2, half * 2) }
                : new LSSphereCollider { Radius = half };
            scenario.InitializeStaticCollider(collider, position);
            return collider;
        }

        var attachment = owner.AttachCollider(1, center, Fixed64.Half, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;
        Step(scenario.Context);

        Assert.Equal(new[] { touching, containing }, entered);
        Assert.DoesNotContain(separated, entered);
    }

    [Fact]
    public void SphereOverlap_RejectsASubquantumDiagonalGapInsideCandidateBounds()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        Fixed64 threeQuarters = Fixed64.FromFraction(3, 4);
        var touching = new LSSphereCollider { Radius = Fixed64.One };
        var separated = new LSSphereCollider { Radius = Fixed64.One };
        scenario.InitializeStaticCollider(touching, center + new Vector3d(threeQuarters, Fixed64.One, Fixed64.Zero));
        scenario.InitializeStaticCollider(separated,
            center - new Vector3d(threeQuarters, Fixed64.One, Fixed64.FromRaw(1)));
        var attachment = owner.AttachCollider(1, center, Fixed64.Quarter, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;

        Step(scenario.Context);

        Assert.Same(touching, Assert.Single(entered));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void SphereOverlap_DistinguishesFiniteRimTangencyFromAnOutsideCorner(bool cone)
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d targetCenter = new(5, 5, 0);
        LSCollider target = cone
            ? new LSConeCollider { Radius = Fixed64.One, Size = new Vector3d(2, 2, 2) }
            : new LSCylinderCollider { Radius = Fixed64.One, Size = new Vector3d(2, 2, 2) };
        scenario.InitializeStaticCollider(target, targetCenter);
        // Move 3/16 radially and 4/16 axially beyond the base rim.
        Vector3d touch = targetCenter + new Vector3d(Fixed64.FromFraction(19, 16), -Fixed64.One - Fixed64.Quarter, Fixed64.Zero);
        Fixed64 radius = Fixed64.FromFraction(5, 16);
        var attachment = owner.AttachCollider(1, touch, radius, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        var exited = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;
        attachment.OnOverlapExit += exited.Add;
        Step(scenario.Context);
        Assert.Same(target, Assert.Single(entered));

        attachment.Reconfigure(touch + Vector3d.Forward * Fixed64.FromRaw(1), radius, PhysicsLayerMask.All);
        Step(scenario.Context);

        Assert.Same(target, Assert.Single(exited));
    }

    [Fact]
    public void SphereOverlap_UsesTheRotatedCapsuleAxisAndRoundEnd()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d targetCenter = new(5, 5, 0);
        var capsule = new LSCapsuleCollider { Radius = Fixed64.Half, Size = new Vector3d(1, 4, 1) };
        var target = CreateBody(scenario.Context, targetCenter, PhysicsMobilityType.Static, collider: capsule);
        target.SetRotation(FixedQuaternion.FromAxisAngle(Vector3d.Forward, Fixed64.HalfPi));
        var attachment = owner.AttachCollider(1, targetCenter + Vector3d.Left * (Fixed64)2, Fixed64.Quarter, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        var exited = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;
        attachment.OnOverlapExit += exited.Add;
        Step(scenario.Context);
        Assert.Same(capsule, Assert.Single(entered));

        attachment.Reconfigure(targetCenter + Vector3d.Up * (Fixed64)2, Fixed64.Quarter, PhysicsLayerMask.All);
        Step(scenario.Context);

        Assert.Same(capsule, Assert.Single(exited));
    }

    [Fact]
    public void SphereOverlap_ReportsCompoundRootOnceAcrossOverlappingParts()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        var compound = new LSCompoundCollider(
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Up * Fixed64.Half),
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Down * Fixed64.Half));
        scenario.InitializeStaticCollider(compound, center);
        var attachment = owner.AttachCollider(1, center, Fixed64.Quarter, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;

        Step(scenario.Context);

        Assert.Same(compound, Assert.Single(entered));
    }

    [Fact]
    public void SphereOverlap_SkipsEmptyCompoundSpaceAndUnsupportedShapes()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        var compound = new LSCompoundCollider(
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Up * Fixed64.Two),
            CompoundColliderPart.Sphere(Fixed64.One, Vector3d.Down * Fixed64.Two));
        Vector3d laterPartCenter = center + Vector3d.Down * Fixed64.Two;
        scenario.InitializeStaticCollider(compound, center);
        scenario.InitializeStaticCollider(new UnsupportedTestCollider3D(), laterPartCenter);
        var gap = owner.AttachCollider(1, center, Fixed64.Quarter, PhysicsLayerMask.All);
        var later = owner.AttachCollider(2, laterPartCenter, Fixed64.Quarter, PhysicsLayerMask.All);
        var empty = new List<LSCollider>();
        var hits = new List<LSCollider>();
        gap.OnOverlapEnter += empty.Add;
        later.OnOverlapEnter += hits.Add;

        Step(scenario.Context);

        Assert.Empty(empty);
        Assert.Same(compound, Assert.Single(hits));
    }

    [Fact]
    public void SphereOverlap_DistinguishesConvexMeshVolumeFromConcaveAndOpenSurfaces()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        var convex = MeshTestFixtures.CreateConvexCube();
        var concave = MeshTestFixtures.CreateConvexCube(MeshColliderMode.Concave);
        var open = MeshTestFixtures.CreateConvexQuadFloor();
        scenario.InitializeStaticCollider(convex, center);
        scenario.InitializeStaticCollider(concave, center);
        scenario.InitializeStaticCollider(open, center + Vector3d.Up * Fixed64.Quarter);
        var attachment = owner.AttachCollider(1, center, Fixed64.Quarter, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        var exited = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;
        attachment.OnOverlapExit += exited.Add;
        Step(scenario.Context);
        Assert.Equal(new LSCollider[] { convex, open }, entered);

        attachment.Reconfigure(center - Vector3d.Up * Fixed64.FromRaw(1), Fixed64.Quarter, PhysicsLayerMask.All);
        Step(scenario.Context);

        Assert.Same(open, Assert.Single(exited));
    }

    [Theory]
    [InlineData(MeshColliderMode.Convex)]
    [InlineData(MeshColliderMode.Concave)]
    public void SphereOverlap_UsesTheExactTiltedMeshFrameAtOneRawUnit(MeshColliderMode mode)
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, Vector3d.Zero);
        Vector3d center = new(5, 5, 0);
        var openMesh = MeshTestFixtures.CreateConvexQuadFloor(mode);
        Vector3d zAxis = new(0, 0, 1);
        FixedQuaternion tilt = FixedQuaternion.FromAxisAngle(zAxis, Fixed64.PiOver4);
        var transform = new FixedTransform(center, tilt, Vector3d.One);
        openMesh.InitializeWithNoBody(new TestMatterAgent(scenario.Context, transform));
        Fixed64 raw = Fixed64.FromRaw(1);

        // The sphere is roughly sqrt(2) raw units from the plane. The rounded local
        // center would put it one raw unit from the plane and report an overlap.
        Vector3d separated = center + new Vector3d(-raw, raw, Fixed64.Zero);
        // Rotation about Z preserves the quad's Z=2 edge and the one-raw-unit tangency there.
        Vector3d touching = center + new Vector3d(Fixed64.Zero, Fixed64.Zero, Fixed64.Two + raw);
        var miss = owner.AttachCollider(1, separated, raw, PhysicsLayerMask.All);
        var touch = owner.AttachCollider(2, touching, raw, PhysicsLayerMask.All);
        var misses = new List<LSCollider>();
        var hits = new List<LSCollider>();
        miss.OnOverlapEnter += misses.Add;
        touch.OnOverlapEnter += hits.Add;

        Step(scenario.Context);

        Assert.Empty(misses);
        Assert.Same(openMesh, Assert.Single(hits));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Attachment_ObservesNativeResponsePoseAcrossPartitionBoundary(bool serviceStep)
    {
        using var scenario = CreateScenario(frameRate: 16);
        scenario.InitializeStaticCollider(new LSCuboidCollider { Size = new Vector3d(16, 2, 16), Material = PhysicsMaterial.Frictionless },
            new Vector3d(0, -1, 0));
        var collider = new LSSphereCollider { Radius = (Fixed64)2, Material = PhysicsMaterial.Frictionless };
        var owner = CreateBody(scenario.Context, Vector3d.Zero, collider: collider);
        owner.FreezeAxes = BodyFreezeAxes3D.Rotation;
        var target = CreateBody(scenario.Context, new Vector3d(5, 2, 0), PhysicsMobilityType.Static, new PhysicsLayer(1));
        Vector3d offset = new(5, 0, 0);
        var attachment = owner.AttachCollider(1, offset, Fixed64.FromFraction(3, 4), PhysicsLayerMask.FromLayer(1));
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;

        if (serviceStep)
        {
            scenario.Context.Physics.Simulate();
            scenario.Context.Physics.LateSimulate();
        }
        else Step(scenario.Context);

        Assert.True(owner.Position3d.Y > Fixed64.One);
        Assert.Equal(owner.Position3d + offset, attachment.Center);
        Assert.Same(target.Collider, Assert.Single(entered));
    }

    [Fact]
    public void Attachment_UsesPostCcdPoseInsteadOfRequestedDestination()
    {
        using var scenario = CreateScenario(frameRate: 1);
        scenario.InitializeStaticCollider(new LSCuboidCollider { Size = new Vector3d(1, 6, 6), Material = PhysicsMaterial.Frictionless },
            Vector3d.Zero);
        SolidBody owner = CreateBody(scenario.Context, new Vector3d(-5, 0, 0),
            collider: new LSSphereCollider { Radius = Fixed64.Half, Material = PhysicsMaterial.Frictionless });
        owner.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        owner.FreezeAxes = BodyFreezeAxes3D.Rotation;
        var target = CreateBody(scenario.Context, new Vector3d(-1, 5, 0), PhysicsMobilityType.Static, new PhysicsLayer(1));
        Vector3d offset = new(0, 5, 0);
        var attachment = owner.AttachCollider(1, offset, Fixed64.One, PhysicsLayerMask.FromLayer(1));
        var entered = new List<LSCollider>();
        attachment.OnOverlapEnter += entered.Add;
        owner.AddLinearImpulse(new Vector3d(10, 0, 0));
        Step(scenario.Context);

        Assert.True(owner.Position3d.X >= (Fixed64)(-2) && owner.Position3d.X <= -Fixed64.Half);
        Assert.Equal(owner.Position3d + offset, attachment.Center);
        Assert.Same(target.Collider, Assert.Single(entered));
    }

    [Fact]
    public void LayerMaskAndOwnerExclusion_IncludeActiveTargetsInEveryRole()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        SolidBody owner = CreateBody(context, Vector3d.Zero);
        SolidBody awake = CreateBody(context, new Vector3d(1, 0, 0));
        SolidBody sleeping = CreateBody(context, new Vector3d(2, 0, 0));
        sleeping.SleepEnabled = true;
        sleeping.Sleep();
        SolidBody kinematic = CreateBody(context, new Vector3d(-1, 0, 0), PhysicsMobilityType.Kinematic);
        SolidBody stationary = CreateBody(context, new Vector3d(-2, 0, 0), PhysicsMobilityType.Static);
        var bodyless = new LSSphereCollider { Radius = Fixed64.Quarter };
        var trigger = new LSSphereCollider { Radius = Fixed64.Quarter, IsTrigger = true };
        scenario.InitializeStaticCollider(bodyless, new Vector3d(0, 1, 0));
        scenario.InitializeStaticCollider(trigger, new Vector3d(0, -1, 0));
        CreateBody(context, new Vector3d(0, 0, -1), PhysicsMobilityType.Static, new PhysicsLayer(1));
        CreateBody(context, new Vector3d(0, 0, 1), PhysicsMobilityType.Static).Collider.IsActive = false;
        var later = owner.AttachCollider(20, Vector3d.Zero, (Fixed64)3, PhysicsLayerMask.FromLayer(0));
        var earlier = owner.AttachCollider(10, Vector3d.Zero, (Fixed64)3, PhysicsLayerMask.FromLayer(0));
        var actual = new List<(int Id, char Kind, LSCollider Target)>();
        foreach (BodyColliderAttachment3D attachment in new[] { later, earlier })
        {
            attachment.OnOverlapEnter += target => actual.Add((attachment.Id, 'E', target));
            attachment.OnOverlapStay += target => actual.Add((attachment.Id, 'S', target));
        }

        Step(context);

        var targets = new[] { awake.Collider, sleeping.Collider, kinematic.Collider, stationary.Collider, bodyless, trigger };
        var expected = new List<(int, char, LSCollider)>();
        foreach (int id in new[] { earlier.Id, later.Id })
            foreach (LSCollider target in targets)
            {
                expected.Add((id, 'E', target));
                expected.Add((id, 'S', target));
            }
        Assert.Equal(expected, actual);
        Assert.True(sleeping.IsSleeping);
    }

    [Fact]
    public void Events_FollowOwnerRegistrationOrderAndObserveAllPublishedCenters()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        bool[,] collisionMatrix = { { true, false }, { false, true } };
        context.ApplySettings(new PhysicsSettings(context.Settings.FrameRate, collisionMatrix) { RuntimeMode = PhysicsRuntimeMode.ThreeD });
        var first = CreateBody(context, Vector3d.Zero);
        Vector3d secondPosition = new(-2, 0, 0);
        var second = CreateBody(context, secondPosition);
        Vector3d center = new(3, 3, 0);
        var target = CreateBody(context, center, PhysicsMobilityType.Static, new PhysicsLayer(1));
        var secondAttachment = second.AttachCollider(1, Vector3d.Zero, Fixed64.Quarter, PhysicsLayerMask.FromLayer(1));
        var firstAttachment = first.AttachCollider(2, center, Fixed64.Quarter, PhysicsLayerMask.FromLayer(1));
        secondAttachment.Reconfigure(center - secondPosition, Fixed64.Quarter, PhysicsLayerMask.FromLayer(1));
        var observed = new List<(char Kind, SolidBody Owner, LSCollider Target)>();
        firstAttachment.OnOverlapEnter += hit =>
        {
            Assert.Equal(center, secondAttachment.Center);
            observed.Add(('E', first, hit));
        };
        secondAttachment.OnOverlapEnter += hit => observed.Add(('E', second, hit));
        secondAttachment.OnOverlapExit += hit => observed.Add(('X', second, hit));

        Step(context);
        secondAttachment.Reconfigure(center - secondPosition, Fixed64.Quarter, PhysicsLayerMask.None);
        Step(context);

        Assert.Equal(new[] { ('E', first, target.Collider), ('E', second, target.Collider), ('X', second, target.Collider) }, observed);
    }

    [Fact]
    public void TargetRetirementAndReconfigure_ExitAndEnterInRegistrationOrder()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var first = CreateBody(context, new Vector3d(2, 0, 0), PhysicsMobilityType.Static);
        var second = CreateBody(context, new Vector3d(5, 0, 0), PhysicsMobilityType.Static);
        var attachment = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        var observed = new List<(char Kind, LSCollider Target)>();
        attachment.OnOverlapEnter += target => observed.Add(('E', target));
        attachment.OnOverlapExit += target => observed.Add(('X', target));
        Action<LSCollider> removed = _ => throw new InvalidOperationException("The handler was removed.");
        attachment.OnOverlapEnter += removed;
        attachment.OnOverlapStay += removed;
        attachment.OnOverlapExit += removed;
        attachment.OnOverlapEnter -= removed;
        attachment.OnOverlapStay -= removed;
        attachment.OnOverlapExit -= removed;
        Step(context);
        int retiredId = first.Collider.Id;

        first.Deactivate();
        Assert.Equal(('X', first.Collider), observed[^1]);
        var later = CreateBody(context, new Vector3d(5, 1, 0), PhysicsMobilityType.Static);
        Assert.Equal(retiredId, later.Collider.Id);
        attachment.Reconfigure(new Vector3d(5, 0, 0), Fixed64.One, PhysicsLayerMask.All);
        Step(context);

        Assert.Equal(new[] { ('E', first.Collider), ('X', first.Collider), ('E', second.Collider), ('E', later.Collider) }, observed);
        Assert.True(owner.DetachCollider(attachment.Id));
        Assert.Equal(('X', second.Collider), observed[^2]);
        Assert.Equal(('X', later.Collider), observed[^1]);
        Assert.False(attachment.IsAttached);
        Assert.False(owner.DetachCollider(attachment.Id));

        var replacement = owner.AttachCollider(1, new Vector3d(5, 0, 0), Fixed64.One, PhysicsLayerMask.All);
        var ownerExits = new List<LSCollider>();
        replacement.OnOverlapExit += ownerExits.Add;
        Step(context);
        owner.Deactivate();

        Assert.False(replacement.IsAttached);
        Assert.Equal(new[] { second.Collider, later.Collider }, ownerExits);
    }

    [Fact]
    public void FailedOverlapCallback_RejectsReentryAndKeepsHistoryForNextStep()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var target = CreateBody(context, new Vector3d(2, 0, 0));
        var attachment = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        var failure = new InvalidOperationException("enter failed");
        int enters = 0, stays = 0;
        string targetRecord = JsonRecordSerializer.Serialize(target.Collider);
        attachment.OnOverlapEnter += _ =>
        {
            enters++;
            Assert.Throws<InvalidOperationException>(owner.Deactivate);
            Assert.Throws<InvalidOperationException>(target.Deactivate);
            Assert.Throws<InvalidOperationException>(() => JsonRecordSerializer.Populate(target.Collider, targetRecord));
            Assert.Throws<InvalidOperationException>(context.Physics.LateSimulate);
            Assert.Throws<InvalidOperationException>(context.Collisions.Reset);
            Assert.Throws<InvalidOperationException>(context.Reset);
            Assert.Throws<InvalidOperationException>(() => owner.DetachCollider(attachment.Id));
            throw failure;
        };
        attachment.OnOverlapStay += _ => stays++;

        Assert.Same(failure, Assert.Throws<InvalidOperationException>(() => Step(context)));
        Assert.Equal((1, 1), (enters, stays));
        Step(context);
        Assert.Equal((1, 2), (enters, stays));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AttachmentCallback_CannotRunAnIndividualSimulationStep(bool stepBody)
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var target = CreateBody(context, new Vector3d(2, 0, 0));
        var attachment = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        Action run = stepBody ? target.LateSimulate : target.Collider.Simulate;
        bool stayed = false;
        attachment.OnOverlapStay += _ =>
        {
            Assert.Throws<InvalidOperationException>(run);
            stayed = true;
        };

        Step(context);

        Assert.True(stayed);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Shutdown_RetiresAllAttachmentHandlesWithoutExitCallbacks(bool dispose)
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        CreateBody(context, new Vector3d(2, 0, 0));
        var attachment = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        int exits = 0;
        attachment.OnOverlapExit += _ => exits++;
        Step(context);

        if (dispose) context.Dispose();
        else context.Reset();

        Assert.False(attachment.IsAttached);
        Assert.Equal(0, exits);
    }

    [Fact]
    public void Attachments_RequireNative3DAndFixedStepMutationBoundary()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Simulate();
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.LateSimulate();

        var attachment = owner.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All);
        Assert.Throws<InvalidOperationException>(() => context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed);
        Assert.Throws<InvalidOperationException>(() => context.ApplySettings(new PhysicsSettings(4, null) { RuntimeMode = PhysicsRuntimeMode.TwoD }));
        Assert.Equal(PhysicsRuntimeMode.ThreeD, context.Settings.RuntimeMode);
        Assert.ThrowsAny<ArgumentException>(() => owner.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        Assert.ThrowsAny<ArgumentException>(() => owner.AttachCollider(0, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        Assert.ThrowsAny<ArgumentException>(() => attachment.Reconfigure(new Vector3d(4096, 0, 0), Fixed64.One, PhysicsLayerMask.All));

        owner.Deactivate();
        Assert.False(attachment.IsAttached);
        Assert.Throws<InvalidOperationException>(() => owner.AttachCollider(1, Vector3d.Zero, Fixed64.One, PhysicsLayerMask.All));
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
    }

    [Fact]
    public void UnrepresentableAttachmentSphere_LeavesTheConfigurationUnchanged()
    {
        using var scenario = CreateScenario();
        var owner = CreateBody(scenario.Context, new Vector3d(Fixed64.MaxValue - Fixed64.One, Fixed64.Zero, Fixed64.Zero));
        Assert.Throws<OverflowException>(() => owner.AttachCollider(1, Vector3d.Right * (Fixed64)2, Fixed64.Quarter, PhysicsLayerMask.All));
        var attachment = owner.AttachCollider(1, Vector3d.Zero, Fixed64.Quarter, PhysicsLayerMask.All);

        Assert.Throws<OverflowException>(() => attachment.Reconfigure(Vector3d.Right * Fixed64.Half, Fixed64.One, PhysicsLayerMask.All));

        Assert.Equal(owner.Position3d, attachment.Center);
        Assert.Equal(Vector3d.Zero, attachment.LocalOffset);
        Assert.Equal(Fixed64.Quarter, attachment.Radius);
    }

    [Fact]
    public void OverflowingAttachment_DiscardsEarlierSamplesWithoutPublishingThem()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var target = CreateBody(context, new Vector3d(3, 0, 0));
        var safePosition = new Vector3d(Fixed64.MaxValue - (Fixed64)4, Fixed64.Zero, Fixed64.Zero);
        var nearLimit = CreateBody(context, safePosition);
        var first = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        nearLimit.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        var entered = new List<LSCollider>();
        first.OnOverlapEnter += entered.Add;
        Step(context);
        Vector3d priorCenter = first.Center;

        owner.SetPosition(Vector3d.Right);
        nearLimit.SetPosition(safePosition + new Vector3d(3, 0, 0));
        Assert.Throws<OverflowException>(() => Step(context));

        Assert.Equal(priorCenter, first.Center);
        Assert.Empty(entered);
        Assert.Empty(((IColliderAttachment<LSCollider>)first).History.Pending);
        nearLimit.SetPosition(safePosition);
        Step(context);

        Assert.Equal(target.Position3d, first.Center);
        Assert.Same(target.Collider, Assert.Single(entered));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void WarmMovingTargets_DoNotAllocate(bool attached)
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var inside = new Vector3d(2, 0, 0);
        var outside = new Vector3d(2, 1, 0);
        var target = CreateBody(context, outside);
        int enters = 0, exits = 0;
        if (attached)
        {
            var attachment = owner.AttachCollider(1, inside, Fixed64.Half, PhysicsLayerMask.All);
            attachment.OnOverlapEnter += _ => enters++;
            attachment.OnOverlapExit += _ => exits++;
        }

        long bytes = AllocationTestHelper.MeasureSteadyState(() =>
        {
            target.SetPosition(inside);
            Step(context);
            target.SetPosition(outside);
            Step(context);
        });

        Assert.Equal(0L, bytes);
        Assert.Equal(attached, enters > 0);
        Assert.Equal(enters, exits);
    }

    [Theory]
    [MemberData(nameof(Transports))]
    public void RestoreRetainedOverlaps_PreservesTargetOrderAcrossReusedSlots(GravitasSerializationTransport transport)
    {
        using var source = CreateScenario();
        var original = CreateBody(source.Context, Vector3d.Zero);
        var first = CreateBody(source.Context, new Vector3d(2, 0, 0), PhysicsMobilityType.Static);
        var second = CreateBody(source.Context, new Vector3d(2, 1, 0), PhysicsMobilityType.Static);
        original.AttachCollider(11, new Vector3d(2, 0, 0), Fixed64.One, PhysicsLayerMask.All);
        Step(source.Context);
        object payload = GravitasSerializationHarness.Serialize(original, transport, TargetLinks(first.Collider, second.Collider));

        using var destination = CreateScenario();
        var temporaryFirst = destination.CreateStaticSphere(new Vector3d(-5, 0, 0));
        var temporarySecond = destination.CreateStaticSphere(new Vector3d(-6, 0, 0));
        temporaryFirst.Deactivate();
        temporarySecond.Deactivate();
        var restored = CreateBody(destination.Context, Vector3d.Zero);
        var restoredFirst = CreateBody(destination.Context, first.Position3d, PhysicsMobilityType.Static);
        var restoredSecond = CreateBody(destination.Context, second.Position3d, PhysicsMobilityType.Static);
        Assert.NotEqual(first.Collider.Id, restoredFirst.Collider.Id);
        var shell = restored.AttachCollider(11, new Vector3d(8, 0, 0), Fixed64.Quarter, PhysicsLayerMask.None);
        int enters = 0;
        var stayed = new List<LSCollider>();
        shell.OnOverlapEnter += _ => enters++;
        shell.OnOverlapStay += stayed.Add;
        Step(destination.Context);

        GravitasSerializationHarness.Populate(restored, payload, transport, TargetLinks(restoredFirst.Collider, restoredSecond.Collider));
        Assert.Equal(new Vector3d(2, 0, 0), shell.Center);
        Assert.Equal(source.Context.ComputeReplayHash(), destination.Context.ComputeReplayHash());
        Step(source.Context);
        Step(destination.Context);
        Assert.Equal(0, enters);
        Assert.Equal(new[] { restoredFirst.Collider, restoredSecond.Collider }, stayed);
        Assert.Equal(source.Context.ComputeReplayHash(), destination.Context.ComputeReplayHash());
    }

    [Fact]
    public void LegacyRecordOmitsAttachmentFieldsAndMalformedRecordLeavesStateUnchanged()
    {
        using var scenario = CreateScenario();
        var context = scenario.Context;
        var owner = CreateBody(context, Vector3d.Zero);
        var target = CreateBody(context, new Vector3d(2, 0, 0));
        string legacy = JsonRecordSerializer.Serialize(owner);
        Assert.DoesNotContain("ColliderAttachment", legacy, StringComparison.Ordinal);
        var attachment = owner.AttachCollider(1, new Vector3d(2, 0, 0), Fixed64.Half, PhysicsLayerMask.All);
        int enters = 0;
        attachment.OnOverlapEnter += _ => enters++;
        Step(context);
        ChronicleContext links = TargetLinks(target.Collider);
        var malformed = JsonNode.Parse(JsonRecordSerializer.Serialize(owner, links))!.AsObject();
        malformed["ColliderAttachment0Id"] = 2;
        var before = context.ComputeReplayHash();

        Assert.Throws<InvalidOperationException>(() => JsonRecordSerializer.Populate(owner, malformed.ToJsonString(), links));
        Assert.Equal(before, context.ComputeReplayHash());
        JsonRecordSerializer.Populate(owner, legacy);
        Assert.True(attachment.IsAttached);
        Step(context);
        Assert.Equal(2, enters);
    }

    private static ChronicleContext TargetLinks(LSCollider first, LSCollider? second = null)
    {
        var context = new ChronicleContext();
        context.Links.RegisterInstance("first-target", first);
        if (second != null)
            context.Links.RegisterInstance("second-target", second);
        return context;
    }

    private static PhysicsScenarioBuilder CreateScenario(int frameRate = 4)
    {
        var scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        context.SetFrameRate(frameRate);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        context.Environment.AirDensity = Fixed64.Zero;
        context.Environment.DampingFactor = Fixed64.Zero;
        context.Environment.MaxSpeed = (Fixed64)32;
        return scenario;
    }

    private static SolidBody CreateBody(GravitasWorldContext context, Vector3d position,
        PhysicsMobilityType motionType = PhysicsMobilityType.Dynamic, PhysicsLayer layer = default, LSCollider? collider = null)
    {
        var transform = new FixedTransform(position, FixedQuaternion.Identity, Vector3d.One);
        collider ??= new LSSphereCollider { Radius = Fixed64.Quarter };
        collider.Layer = layer;
        var body = new SolidBody(new TestMatterAgent(context, transform), collider) { Mass = Fixed64.One, SleepEnabled = false };
        body.Initialize(position, FixedQuaternion.Identity, motionType);
        body.UseManualGrounding();
        return body;
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }
}
