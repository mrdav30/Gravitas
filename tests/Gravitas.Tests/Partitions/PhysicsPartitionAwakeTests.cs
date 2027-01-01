using System;
using System.Collections.Generic;
using Chronicler.Diagnostics;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Diagnostics;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Grids;
using GridForge.Spatial;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Partitions;

public sealed class PhysicsPartitionAwakeTests
{
    [Fact]
    public void SleepingDynamicBodies_ShouldRemainPartitionedButNotAwake()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        PhysicsPartition partition = GetFirstPartition(scenario, body.Collider);

        body.Body.Sleep();

        partition.ContainedDynamicObjects!.Contains(body.Collider.Id).Should().BeTrue();
        partition.ContainsAwakeDynamicObject(body.Collider.Id).Should().BeFalse();
        partition.AwakeDynamicObjectCount.Should().Be(0);
    }

    [Fact]
    public void Distribute_WithOnlySleepingDynamicBodies_ShouldSkipPairGeneration()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        first.Body.Sleep();
        second.Body.Sleep();

        scenario.Context.Collisions.CheckAndDistributeCollisions();

        first.Collider.TryGetCollisionPair(second.Collider.Id, out _).Should().BeFalse();
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CollectCandidates_ShouldRetainOnlyTheSeparatedPartnerWhenIdsShareABit(bool reverse)
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        LSSphereCollider SphereAt(Fixed64 x) => scenario.CreateBody(
            new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.FromFraction(1, 8))),
            new Vector3d(x, Fixed64.Half, Fixed64.Half), FixedQuaternion.Identity).Collider;

        var source = SphereAt(Fixed64.Quarter);
        var retained = SphereAt(Fixed64.Half + Fixed64.Quarter);
        for (int i = 0; i < 63; i++)
            scenario.CreateSphere(Vector3d.One * (Fixed64)12);
        var unrelated = SphereAt(Fixed64.Half + Fixed64.Quarter);
        unrelated.Id.Should().Be(retained.Id + 64);

        var owner = reverse ? retained : source;
        var holder = reverse ? source : retained;
        owner.TryAddCollisionPair(holder.Id, scenario.CreatePair(owner, holder)).Should().BeTrue();
        holder.TryAddCollisionPairHolder(owner.Id).Should().BeTrue();
        var candidates = new SwiftList<PartitionCandidate>();
        GetFirstPartition(scenario, source).CollectCandidates(
            candidates, new SwiftList<int>(), new SwiftList<LSCollider>());
        var targets = new List<int>();
        foreach (var candidate in candidates)
            if (candidate.Source == source.Id)
                targets.Add(candidate.Target);
        targets.Should().Equal(retained.Id);
    }

    [Fact]
    public void CandidateOrder_ShouldPreserveRoleAndFullTargetIdWhenReaddressed()
    {
        var dynamicTarget = new PartitionCandidate(default, 1, int.MaxValue, false).At(default);
        var firstStatic = new PartitionCandidate(default, 1, 0, true).At(default);
        var lastStatic = new PartitionCandidate(default, 1, int.MaxValue, true).At(default);
        var order = new PartitionCandidate.Order();
        order.Compare(dynamicTarget, firstStatic).Should().BeNegative();
        order.Compare(firstStatic, lastStatic).Should().BeNegative();
        lastStatic.Target.Should().Be(int.MaxValue);
        dynamicTarget.Target.Should().Be(int.MaxValue);
        firstStatic.Target.Should().Be(0);
    }

    [Fact]
    public void Distribute_InterleavedVoxelRuns_ShouldKeepSourceOrderWithinEachAddress()
    {
        using var scenario = PhysicsScenarioBuilder.Create(scanEdge: 8);
        LSCollider At(int x) => scenario.CreateSphere(new Vector3d(x, 2, 2)).Collider;
        var a = At(5);
        var b = At(2);
        var c = At(5);
        var d = At(2);
        var e = At(5);
        var f = At(2);
        GetFirstPartition(scenario, a).Should().BeSameAs(GetFirstPartition(scenario, b));

        // ID order emits right, left, right, left. Both left runs must come
        // first, and the two runs at each address must keep their order.
        scenario.Context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        CollectContacts(scenario.Context).Should().Equal(
            (b.Id, d.Id), (b.Id, f.Id), (d.Id, f.Id),
            (a.Id, c.Id), (a.Id, e.Id), (c.Id, e.Id));
    }

    [Fact]
    public void CollectCandidates_ShouldIgnoreUnregisteredIdsAndReplacePreviousMembers()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero).Collider;
        var wall = scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider;
        var second = scenario.CreateSphere(Vector3d.Zero).Collider;
        var cell = OrderedPartitions(scenario.Context, first)[0];
        cell.AddDynamicObject(1 << 20);
        cell.AddStaticObject(1 << 21);
        var members = new SwiftList<LSCollider> { wall };
        var candidates = new SwiftList<PartitionCandidate>();
        var indices = new SwiftList<int>();
        cell.CollectCandidates(candidates, indices, members);
        var pairs = new List<(int, int)>();
        foreach (var candidate in candidates)
            pairs.Add((candidate.Source, candidate.Target));
        pairs.Should().Equal((first.Id, second.Id), (first.Id, wall.Id), (second.Id, wall.Id));

        cell.RemoveDynamicObject(second.Id);
        candidates.FastClear();
        cell.CollectCandidates(candidates, indices, members);
        candidates.Count.Should().Be(1);
        candidates[0].Source.Should().Be(first.Id);
        candidates[0].Target.Should().Be(wall.Id);
    }

    [Fact]
    public void Distribute_IsolatedDynamicsShouldAdmitNewPartnersInVoxelOrder()
    {
        using var scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        var first = scenario.CreateSphere(Vector3d.Zero).Collider;
        var cells = OrderedPartitions(context, first);
        int a = Detach(context, first);
        int b = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int wall = Detach(context, scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider);
        int mover = Detach(context, scenario.CreateSphere(Vector3d.Zero, isKinematic: true).Collider);

        // Activate in reverse order, leaving isolated voxels between the pairs.
        for (int i = 6; i >= 0; i--)
            cells[i].AddDynamicObject(a);
        context.Diagnostics.Enable(eventCapacity: 16, drawCommandCapacity: 0);
        CollectContacts(context).Should().BeEmpty();

        cells[5].AddDynamicObject(b);
        cells[3].AddKinematicObject(mover);
        cells[1].AddStaticObject(wall);
        CollectContacts(context).Should().Equal((a, wall), (a, mover), (a, b));

        // Awake changes alone must take effect on the next visit.
        cells[1].SetDynamicObjectAwake(a, false);
        CollectContacts(context).Should().Equal((a, mover), (a, b));
        cells[1].SetDynamicObjectAwake(a, true);
        CollectContacts(context).Should().Equal((a, wall), (a, mover), (a, b));

        // Change the eligible voxels without changing the active count.
        cells[1].RemoveStaticObject(wall);
        cells[6].AddStaticObject(wall);
        CollectContacts(context).Should().Equal((a, mover), (a, b), (a, wall));
    }

    [Fact]
    public void Distribute_OverlappingMemberships_ShouldPreserveFirstContactOrderOnEachPass()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        var first = scenario.CreateSphere(Vector3d.Zero).Collider;
        var partitions = OrderedPartitions(context, first);

        // Keep the touching shapes, but control which voxel first presents each pair.
        int a = Detach(context, first);
        int b = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int c = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int d = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int e = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int wall = Detach(context, scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider);
        int mover = Detach(context, scenario.CreateSphere(Vector3d.Zero, isKinematic: true).Collider);

        foreach (int id in new[] { a, b, c, d, e })
        {
            partitions[0].AddDynamicObject(id);
            partitions[0].SetDynamicObjectAwake(id, false);
            partitions[6].AddDynamicObject(id);
        }
        partitions[1].AddDynamicObject(b);
        partitions[1].AddDynamicObject(d);
        foreach (int id in new[] { a, c, e })
            partitions[2].AddDynamicObject(id);
        // Across successive heights, BD repeats with a local wall, then AC is a
        // subset of ACE. BE has the same size as BD but must still emit a contact.
        partitions[3].AddDynamicObject(b);
        partitions[3].AddDynamicObject(d);
        partitions[3].AddStaticObject(wall);
        partitions[4].AddDynamicObject(a);
        partitions[4].AddDynamicObject(c);
        partitions[4].AddKinematicObject(mover);
        partitions[5].AddDynamicObject(b);
        partitions[5].AddDynamicObject(e);
        partitions[6].AddKinematicObject(mover);

        context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        for (int pass = 0; pass < 2; pass++)
        {
            CollectContacts(context).Should().Equal(
                (b, d), (a, c), (a, e), (c, e),
                (b, wall), (d, wall), (a, mover), (c, mover), (b, e),
                (a, b), (a, d), (b, c), (b, mover),
                (c, d), (d, e), (d, mover), (e, mover));
        }
    }

    [Fact]
    public void Distribute_ShouldRequireOneEarlierVoxelToCoverAllRoles()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var context = scenario.Context;
        var first = scenario.CreateSphere(Vector3d.Zero).Collider;
        var cells = OrderedPartitions(context, first);
        int a = Detach(context, first);
        int b = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int c = Detach(context, scenario.CreateSphere(Vector3d.Zero).Collider);
        int wall = Detach(context, scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider);
        int mover = Detach(context, scenario.CreateSphere(Vector3d.Zero, isKinematic: true).Collider);
        int otherWall = Detach(context, scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider);
        int otherMover = Detach(context, scenario.CreateSphere(Vector3d.Zero, isKinematic: true).Collider);

        // The earlier row includes B but lacks the mover. The adjacent cell
        // has the mover but lacks B. Their first contact belongs to cell 2.
        Fill(0, b, wall);
        Fill(1, c, wall, mover);
        Fill(2, b, wall, mover);
        Fill(3, b, wall, mover);
        Fill(4, b, otherWall, mover);
        Fill(5, b, otherWall, otherMover);
        Fill(6, b, otherWall, mover);
        Fill(7, b, otherWall);
        cells[7].AddKinematicObject(mover);
        cells[7].RemoveKinematicObject(mover);

        context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        CollectContacts(context).Should().Equal(
            (a, b), (a, wall), (b, wall),
            (a, c), (a, mover), (c, wall), (c, mover),
            (b, mover),
            (a, otherWall), (b, otherWall),
            (a, otherMover), (b, otherMover));

        void Fill(int index, int partner, int fixedId, int? kinematicId = null)
        {
            cells[index].AddDynamicObject(a);
            cells[index].AddDynamicObject(partner);
            cells[index].AddStaticObject(fixedId);
            if (kinematicId.HasValue)
                cells[index].AddKinematicObject(kinematicId.Value);
        }
    }

    [Fact]
    public void Distribute_AllDynamicsIgnoringEachOther_ShouldKeepStaticAndKinematicTargets()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var a = scenario.CreateSphere(Vector3d.Zero).Collider;
        var b = scenario.CreateSphere(Vector3d.Zero).Collider;
        var wall = scenario.CreateSphere(Vector3d.Zero, immovable: true).Collider;
        var mover = scenario.CreateSphere(Vector3d.Zero, isKinematic: true).Collider;
        a.Layer = new PhysicsLayer(2);
        b.Layer = new PhysicsLayer(31);
        a.IgnoredCollisionLayers = b.IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(a.Layer, b.Layer);
        scenario.Context.Diagnostics.Enable(eventCapacity: 16, drawCommandCapacity: 0);
        CollectContacts(scenario.Context).Should().Equal(
            (a.Id, wall.Id), (a.Id, mover.Id), (b.Id, wall.Id), (b.Id, mover.Id));

        // A stale membership cannot certify a group or hide a real target.
        GetFirstPartition(scenario, a).AddDynamicObject(100);
        CollectContacts(scenario.Context).Should().Equal(
            (a.Id, wall.Id), (a.Id, mover.Id), (b.Id, wall.Id), (b.Id, mover.Id));
    }

    [Fact]
    public void Distribute_ChangingSharedExclusions_ShouldRetireAndReadmitTheOnlyEligiblePair()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var a = scenario.CreateSphere(Vector3d.Zero).Collider;
        var b = scenario.CreateSphere(Vector3d.Zero).Collider;
        var c = scenario.CreateSphere(Vector3d.Zero).Collider;
        a.Layer = c.Layer = new PhysicsLayer(2);
        b.Layer = new PhysicsLayer(31);
        a.IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(a.Layer, b.Layer);
        b.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(b.Layer);
        c.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(c.Layer);
        int entries = 0, exits = 0;
        b.OnContactEnter += _ => entries++;
        b.OnContactExit += _ => exits++;

        AdvancePhysicsStep(scenario);
        entries.Should().Be(1);
        b.TryGetCollisionPair(c.Id, out _).Should().BeTrue();

        b.IgnoredCollisionLayers = c.IgnoredCollisionLayers = a.IgnoredCollisionLayers;
        AdvancePhysicsStep(scenario);
        exits.Should().Be(1);
        b.TryGetCollisionPair(c.Id, out _).Should().BeFalse();

        b.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(b.Layer);
        c.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(c.Layer);
        AdvancePhysicsStep(scenario);
        entries.Should().Be(2);
    }

    [Fact]
    public void Distribute_WithAwakeDynamicAgainstSleepingDynamic_ShouldCreatePairWithoutWakingSleepingBody()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> awake = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> sleeping = scenario.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        sleeping.Body.Sleep();

        scenario.Context.Collisions.CheckAndDistributeCollisions();

        awake.Collider.TryGetCollisionPair(sleeping.Collider.Id, out CollisionPair? pair).Should().BeTrue();
        pair!.Manifold.HasContact.Should().BeTrue();
        sleeping.Body.IsSleeping.Should().BeTrue();
    }

    [Fact]
    public void Simulate_WithAwakeDynamicAgainstSleepingDynamic_ShouldStillNotifyContactEnter()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> awake = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> sleeping = scenario.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        int awakeEnterCount = 0;
        int sleepingEnterCount = 0;
        awake.Collider.OnContactEnter += _ => awakeEnterCount++;
        sleeping.Collider.OnContactEnter += _ => sleepingEnterCount++;
        sleeping.Body.Sleep();

        scenario.Context.Simulate();
        scenario.Context.LateSimulate();

        awakeEnterCount.Should().Be(1);
        sleepingEnterCount.Should().Be(1);
        sleeping.Body.IsSleeping.Should().BeFalse();
    }

    [Fact]
    public void SleepingRestingContact_ShouldNotAgeOutAsFalseExit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        int firstExitCount = 0;
        int secondExitCount = 0;
        first.Collider.OnContactExit += _ => firstExitCount++;
        second.Collider.OnContactExit += _ => secondExitCount++;
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();
        first.Body.Sleep();
        second.Body.Sleep();

        for (int i = 0; i <= scenario.Context.FrameRate * 8; i++)
        {
            scenario.Context.Simulate();
            scenario.Context.LateSimulate();
        }

        firstExitCount.Should().Be(0);
        secondExitCount.Should().Be(0);
        first.Collider.TryGetCollisionPair(second.Collider.Id, out CollisionPair? pair).Should().BeTrue();
        pair!.Active.Should().BeTrue();
    }

    [Fact]
    public void Simulate_RepeatedOverlappingDynamics_ShouldProduceStableContactOrder()
    {
        CaptureContactOrder().Should().Equal(CaptureContactOrder());
    }

    [Fact]
    public void Distribute_AfterDifferentPartitionChurnOrders_ShouldProduceStableContactOrder()
    {
        CaptureChurnedContactOrder(new[] { 0, 1, 2, 3 })
            .Should()
            .Equal(CaptureChurnedContactOrder(new[] { 3, 2, 1, 0 }));
    }

    [Fact]
    public void ClearPartitionedObject_WhenPartitionBecomesEmpty_ShouldKeepScanCellPartitionForReuse()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        var originalCoordinate = body.Collider.PartitionCoordinates![0];
        scenario.Context.World.TryGetScanCell(originalCoordinate, out ScanCell? originalVoxel)
            .Should()
            .BeTrue();
        originalVoxel!.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? originalPartition).Should().BeTrue();

        scenario.Context.Collisions.ClearPartitionedObject(body.Collider, force: true).Should().BeTrue();

        originalVoxel.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? retainedPartition).Should().BeTrue();
        retainedPartition.Should().BeSameAs(originalPartition);
        retainedPartition!.ContainedDynamicObjects!.Count.Should().Be(0);
        retainedPartition.AwakeDynamicObjectCount.Should().Be(0);
        retainedPartition.IsAllocated.Should().BeFalse();
    }

    [Fact]
    public void MobilityChanges_ShouldMoveColliderBetweenDynamicKinematicAndStaticBuckets()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        int colliderId = body.Collider.Id;

        PhysicsPartition partition = GetFirstPartition(scenario, body.Collider);
        AssertPartitionMembership(partition, colliderId, dynamic: true, kinematic: false, @static: false);

        body.Body.SetMotionType(PhysicsMobilityType.Kinematic);
        body.Collider.Simulate();

        partition = GetFirstPartition(scenario, body.Collider);
        AssertPartitionMembership(partition, colliderId, dynamic: false, kinematic: true, @static: false);

        body.Body.SetMotionType(PhysicsMobilityType.Static);
        body.Collider.Simulate();

        partition = GetFirstPartition(scenario, body.Collider);
        AssertPartitionMembership(partition, colliderId, dynamic: false, kinematic: false, @static: true);

        body.Body.SetMotionType(PhysicsMobilityType.Dynamic);
        body.Collider.Simulate();

        partition = GetFirstPartition(scenario, body.Collider);
        AssertPartitionMembership(partition, colliderId, dynamic: true, kinematic: false, @static: false);
    }

    [Fact]
    public void RefreshPartitionAwakeState_ShouldLeaveStaticAndKinematicMembershipUnchanged()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> staticBody = scenario.CreateSphere(Vector3d.Zero, immovable: true);
        ScenarioBody<LSSphereCollider> kinematicBody = scenario.CreateSphere(new Vector3d((Fixed64)2, Fixed64.Zero, Fixed64.Zero));
        kinematicBody.Body.SetMotionType(PhysicsMobilityType.Kinematic);
        staticBody.Body.Sleep();
        kinematicBody.Body.Sleep();

        scenario.Context.Collisions.RefreshPartitionAwakeState(staticBody.Collider);
        scenario.Context.Collisions.RefreshPartitionAwakeState(kinematicBody.Collider);

        staticBody.Collider.IsPartitioned.Should().BeTrue();
        kinematicBody.Collider.IsPartitioned.Should().BeTrue();
        AssertPartitionMembership(GetFirstPartition(scenario, staticBody.Collider), staticBody.Collider.Id, dynamic: false, kinematic: false, @static: true);
        AssertPartitionMembership(GetFirstPartition(scenario, kinematicBody.Collider), kinematicBody.Collider.Id, dynamic: false, kinematic: true, @static: false);
    }

    [Fact]
    public void Reset_WithRetainedScanCellPartitions_ShouldDetachOwnedScanCellPartitions()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        WorldScanCellIndex coordinate = body.Collider.PartitionCoordinates![0];
        scenario.Context.World.TryGetScanCell(coordinate, out ScanCell? voxel).Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
        scenario.Context.Collisions.RetainedPartitionCount.Should().BeGreaterThan(0);

        scenario.Context.Reset();

        scenario.Context.Collisions.RetainedPartitionCount.Should().Be(0);
        scenario.Context.Collisions.ActivePartitionCount.Should().Be(0);
        scenario.Context.Collisions.InactivePartitionCount.Should().Be(0);
        voxel.TryGetPartition<PhysicsPartition>(voxel.WorldIndex, out _).Should().BeFalse();
        (partition!.ContainedDynamicObjects?.Count ?? 0).Should().Be(0);
        partition.AwakeDynamicObjectCount.Should().Be(0);
        (partition.ContainedKinematicObjects?.Count ?? 0).Should().Be(0);
        (partition.ContainedStaticObjects?.Count ?? 0).Should().Be(0);
        partition.IsAllocated.Should().BeFalse();

        ScenarioBody<LSSphereCollider> replacement = scenario.CreateSphere(Vector3d.Zero);
        WorldScanCellIndex replacementCoordinate = replacement.Collider.PartitionCoordinates![0];
        scenario.Context.World.TryGetScanCell(replacementCoordinate, out ScanCell? replacementVoxel).Should().BeTrue();
        replacementVoxel!.TryGetPartition(replacementVoxel.WorldIndex, out PhysicsPartition? replacementPartition).Should().BeTrue();
        replacementPartition!.ContainedDynamicObjects!.Contains(replacement.Collider.Id).Should().BeTrue();
        scenario.Context.Collisions.RetainedPartitionCount.Should().BeGreaterThan(0);
    }

    [Fact]
    public void Reset_WithDenseRetainedScanCellPartitions_ShouldDetachEveryOwnedScanCellPartition()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var coordinates = new List<WorldScanCellIndex>();

        for (int i = 0; i < 8; i++)
        {
            ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(
                new Vector3d((Fixed64)(i % 4), Fixed64.Zero, (Fixed64)(i / 4)));

            for (int j = 0; j < body.Collider.PartitionCoordinates!.Count; j++)
                coordinates.Add(body.Collider.PartitionCoordinates[j]);
        }

        scenario.Context.Collisions.RetainedPartitionCount.Should().BeGreaterThan(1);

        scenario.Context.Reset();

        scenario.Context.Collisions.RetainedPartitionCount.Should().Be(0);
        for (int i = 0; i < coordinates.Count; i++)
        {
            scenario.Context.World.TryGetScanCell(coordinates[i], out ScanCell? voxel).Should().BeTrue();
            voxel!.TryGetPartition<PhysicsPartition>(voxel.WorldIndex, out _).Should().BeFalse();
        }
    }

    [Fact]
    public void Simulate_WhenRetainedPartitionExceedsTimeToKill_ShouldRemoveItAndPoolPartition()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.RetainedPartitionTimeToKillFrames = 2;
        scenario.Context.Settings.RetainedPartitionRetirementSweepBudget = 1024;
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        WorldScanCellIndex originalCoordinate = body.Collider.PartitionCoordinates![0];
        scenario.Context.World.TryGetScanCell(originalCoordinate, out ScanCell? originalVoxel).Should().BeTrue();
        originalVoxel!.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? originalPartition).Should().BeTrue();
        int inactiveBeforeDeactivate = scenario.Context.Collisions.InactivePartitionCount;

        body.Collider.Deactivate();
        AdvancePhysicsStep(scenario);
        originalVoxel.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? retainedPartition).Should().BeTrue();
        retainedPartition.Should().BeSameAs(originalPartition);

        AdvancePhysicsStep(scenario);

        originalVoxel.TryGetPartition<PhysicsPartition>(originalVoxel.WorldIndex, out _).Should().BeFalse();
        scenario.Context.Collisions.InactivePartitionCount.Should().BeGreaterThan(inactiveBeforeDeactivate);
    }

    [Fact]
    public void Simulate_WhenColliderReturnsBeforePartitionTimeToKill_ShouldReuseRetainedPartition()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.RetainedPartitionTimeToKillFrames = 2;
        scenario.Context.Settings.RetainedPartitionRetirementSweepBudget = 1024;
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        WorldScanCellIndex originalCoordinate = body.Collider.PartitionCoordinates![0];
        scenario.Context.World.TryGetScanCell(originalCoordinate, out ScanCell? originalVoxel).Should().BeTrue();
        originalVoxel!.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? originalPartition).Should().BeTrue();

        scenario.Context.Collisions.ClearPartitionedObject(body.Collider, force: true).Should().BeTrue();
        body.Collider.Simulate();

        originalVoxel.TryGetPartition(originalVoxel.WorldIndex, out PhysicsPartition? reusedPartition).Should().BeTrue();
        reusedPartition.Should().BeSameAs(originalPartition);
        reusedPartition!.ContainedDynamicObjects!.Contains(body.Collider.Id).Should().BeTrue();
    }

    [Fact]
    public void SpuriousPartitionMutations_ShouldPreserveTrackedLifecycleAndEmitDiagnostics()
    {
        var unattached = new PhysicsPartition();
        unattached.SetDynamicObjectAwake(99, awake: true);
        unattached.ContainedDynamicObjects.Should().BeNull();
        unattached.ContainedAwakeDynamicObjects.Should().BeNull();

        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        PhysicsPartition partition = GetFirstPartition(scenario, body.Collider);
        int activationId = partition.ActivationId;
        int activePartitionCount = scenario.Context.Collisions.ActivePartitionCount;
        int retainedPartitionCount = scenario.Context.Collisions.RetainedPartitionCount;
        bool originalDebugLogging = GravitasLogger.EnableDebugLogging;
        DiagnosticLevel originalMinimumLevel = GravitasLogger.MinimumLevel;
        Action<DiagnosticLevel, string, string> originalLogHandler = GravitasLogger.LogHandler;
        var entries = new List<(DiagnosticLevel Level, string Message)>();

        try
        {
            GravitasLogger.EnableDebugLogging = true;
            GravitasLogger.MinimumLevel = DiagnosticLevel.Info;
            GravitasLogger.LogHandler = (level, message, _) => entries.Add((level, message));

            partition.RemoveDynamicObject(99);
            partition.RemoveStaticObject(99);
            partition.RemoveKinematicObject(99);

            partition.ActivationId.Should().Be(activationId);
            partition.IsPartitioned.Should().BeTrue();
            partition.IsEmpty.Should().BeFalse();
            partition.EmptySinceFrame.Should().Be(-1);
            partition.ContainedDynamicObjects!.Should().Contain(body.Collider.Id);
            partition.ContainedStaticObjects.Should().BeNull();
            partition.ContainedKinematicObjects.Should().BeNull();
            partition.ContainsAwakeDynamicObject(body.Collider.Id).Should().BeTrue();
            partition.AwakeDynamicObjectCount.Should().Be(1);
            scenario.Context.Collisions.ActivePartitionCount.Should().Be(activePartitionCount);
            scenario.Context.Collisions.RetainedPartitionCount.Should().Be(retainedPartitionCount);
            entries.Should().HaveCount(3);
            entries.Should().OnlyContain(entry => entry.Level == DiagnosticLevel.Info);
            entries.Should().Contain(entry => entry.Message.Contains("Dynamic item not removed - 99", StringComparison.Ordinal));
            entries.Should().Contain(entry => entry.Message.Contains("Static item not removed - 99", StringComparison.Ordinal));
            entries.Should().Contain(entry => entry.Message.Contains("Kinematic item not removed - 99", StringComparison.Ordinal));
        }
        finally
        {
            GravitasLogger.LogHandler = originalLogHandler;
            GravitasLogger.MinimumLevel = originalMinimumLevel;
            GravitasLogger.EnableDebugLogging = originalDebugLogging;
        }
    }

    [Fact]
    public void RetireExpiredRetainedPartitions_ShouldRetireNoMoreThanPartitionRetirementBudget()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.RetainedPartitionTimeToKillFrames = 0;
        scenario.Context.Settings.RetainedPartitionRetirementSweepBudget = 1;
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(Vector3d.Zero);
        int retainedBeforeClear = scenario.Context.Collisions.RetainedPartitionCount;
        retainedBeforeClear.Should().BeGreaterThan(1);
        int inactiveBeforeClear = scenario.Context.Collisions.InactivePartitionCount;

        scenario.Context.Collisions.ClearPartitionedObject(body.Collider, force: true).Should().BeTrue();
        scenario.Context.Collisions.RetireExpiredRetainedPartitions();

        scenario.Context.Collisions.RetainedPartitionCount.Should().Be(retainedBeforeClear - 1);
        scenario.Context.Collisions.InactivePartitionCount.Should().Be(inactiveBeforeClear + 1);
    }

    private static List<PhysicsPartition> OrderedPartitions(GravitasWorldContext context, LSCollider first)
    {
        var partitions = new List<PhysicsPartition>();
        foreach (WorldScanCellIndex index in first.PartitionCoordinates!)
        {
            Assert.True(context.World.TryGetScanCell(index, out ScanCell? voxel));
            Assert.True(voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition));
            partitions.Add(partition!);
        }
        var grid = context.World.ActiveGrids[0];
        partitions.Sort((left, right) =>
        {
            Assert.True(grid.TryGetScanCellRange(left.WorldIndex.CellKey, out var a, out _));
            Assert.True(grid.TryGetScanCellRange(right.WorldIndex.CellKey, out var b, out _));
            return (a.x, a.y, a.z).CompareTo((b.x, b.y, b.z));
        });
        return partitions;
    }

    private static int Detach(GravitasWorldContext context, LSCollider collider)
    {
        // Remove the roles directly so the test can rearrange them while keeping
        // the collider's actual, unchanged physical footprint.
        foreach (var partition in OrderedPartitions(context, collider))
        {
            partition.RemoveDynamicObject(collider.Id);
            partition.RemoveKinematicObject(collider.Id);
            partition.RemoveStaticObject(collider.Id);
        }
        return collider.Id;
    }

    private static List<(int, int)> CollectContacts(GravitasWorldContext context)
    {
        context.Diagnostics.Clear();
        context.Collisions.CheckAndDistributeCollisions();
        var contacts = new List<(int, int)>();
        foreach (var item in context.Diagnostics.Events)
            if (item.Kind == GravitasDiagnosticEventKind.Contact)
                contacts.Add((item.ColliderAId, item.ColliderBId));
        return contacts;
    }

    private static PhysicsPartition GetFirstPartition(PhysicsScenarioBuilder scenario, LSCollider collider)
    {
        scenario.Context.World.TryGetScanCell(collider.PartitionCoordinates![0], out GridForge.Grids.ScanCell? voxel)
            .Should().BeTrue();
        voxel!.TryGetPartition(voxel.WorldIndex, out PhysicsPartition? partition).Should().BeTrue();
        return partition!;
    }

    private static void AssertPartitionMembership(
        PhysicsPartition partition,
        int colliderId,
        bool dynamic,
        bool kinematic,
        bool @static)
    {
        (partition.ContainedDynamicObjects?.Contains(colliderId) ?? false).Should().Be(dynamic);
        (partition.ContainedKinematicObjects?.Contains(colliderId) ?? false).Should().Be(kinematic);
        (partition.ContainedStaticObjects?.Contains(colliderId) ?? false).Should().Be(@static);
    }

    private static void AdvancePhysicsStep(PhysicsScenarioBuilder scenario)
    {
        scenario.Context.Simulate();
        scenario.Context.LateSimulate();
    }

    private static int[] CaptureContactOrder()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Diagnostics.Enable(eventCapacity: 16, drawCommandCapacity: 0);
        scenario.CreateSphere(PhysicsScenarioBuilder.Vector(0, 0, 0));
        scenario.CreateSphere(new Vector3d(Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        scenario.CreateSphere(new Vector3d(Fixed64.One, Fixed64.Zero, Fixed64.Zero));

        scenario.Context.Simulate();

        var order = new List<int>();
        ReadOnlySpan<GravitasDiagnosticEvent> events = scenario.Context.Diagnostics.Events;
        for (int i = 0; i < events.Length; i++)
        {
            GravitasDiagnosticEvent diagnosticEvent = events[i];
            if (diagnosticEvent.Kind != GravitasDiagnosticEventKind.Contact)
                continue;

            order.Add((diagnosticEvent.ColliderAId << 16) | diagnosticEvent.ColliderBId);
        }

        return order.ToArray();
    }

    private static int[] CaptureChurnedContactOrder(int[] moveOrder)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider>[] bodies = new ScenarioBody<LSSphereCollider>[4];
        for (int i = 0; i < bodies.Length; i++)
            bodies[i] = scenario.CreateSphere(new Vector3d((Fixed64)(-8 + i * 4), Fixed64.Zero, Fixed64.Zero));

        for (int i = 0; i < moveOrder.Length; i++)
        {
            int index = moveOrder[i];
            bodies[index].Body.SetPosition(Vector3d.Zero);
            bodies[index].Collider.Simulate();
        }

        scenario.Context.Diagnostics.Enable(eventCapacity: 32, drawCommandCapacity: 0);
        scenario.Context.Collisions.CheckAndDistributeCollisions();

        var order = new List<int>();
        ReadOnlySpan<GravitasDiagnosticEvent> events = scenario.Context.Diagnostics.Events;
        for (int i = 0; i < events.Length; i++)
        {
            GravitasDiagnosticEvent diagnosticEvent = events[i];
            if (diagnosticEvent.Kind != GravitasDiagnosticEventKind.Contact)
                continue;

            order.Add((diagnosticEvent.ColliderAId << 16) | diagnosticEvent.ColliderBId);
        }

        return order.ToArray();
    }

}
