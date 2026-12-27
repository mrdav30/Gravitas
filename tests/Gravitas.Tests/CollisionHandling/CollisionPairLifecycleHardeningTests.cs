using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using FluentAssertions;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class CollisionPairLifecycleHardeningTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FullStep_ShouldAcquirePairAtInclusiveTouchAndNotifyExitAfterSeparation(bool staticFirst)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Environment.Gravity = Fixed64.Zero;
        Fixed64 radius = Fixed64.FromFraction(1, 8);
        var start = new Vector3d(Fixed64.Quarter, Fixed64.Quarter, Fixed64.Quarter);
        var separated = start + Vector3d.Right * Fixed64.Half;
        var touching = start + Vector3d.Right * Fixed64.Quarter;
        var shape = ColliderShapeDefinition.Sphere(radius);
        ScenarioBody<LSSphereCollider> CreateStatic() =>
            scenario.CreateBody(new LSSphereCollider(shape), separated, FixedQuaternion.Identity, immovable: true);

        var second = staticFirst ? CreateStatic() : default;
        var first = scenario.CreateBody(new LSSphereCollider(shape), start, FixedQuaternion.Identity);
        if (!staticFirst)
            second = CreateStatic();
        first.Body.UseManualGrounding();
        int enters = 0, exits = 0;
        first.Collider.OnContactEnter += _ => enters++;
        first.Collider.OnContactExit += _ => exits++;

        Step(scenario.Context);
        Assert.Contains(first.Collider.PartitionCoordinates!,
            coordinate => second.Collider.PartitionCoordinates!.Contains(coordinate));
        Assert.Equal(0, first.Collider.CollisionPairCount + second.Collider.CollisionPairCount);
        Assert.Equal(0, enters);

        first.Body.SetPosition(touching);
        Step(scenario.Context);
        CollisionPair pair = GetPair(first.Collider, second.Collider);
        Assert.True(pair.Manifold.HasContact);
        Assert.Equal(Fixed64.Zero, pair.Manifold.PrimaryContact.Depth);
        Assert.Equal(1, enters);

        first.Body.SetPosition(start);
        Step(scenario.Context);
        Assert.Same(pair, GetPair(first.Collider, second.Collider));
        Assert.Same(staticFirst ? second.Collider : first.Collider, pair.ColliderA);
        Assert.Equal(scenario.Context.Collisions.Version, pair.PartitionVersion);
        Assert.False(pair.Manifold.HasContact);
        Assert.Equal(1, exits);

        // Separation keeps the pair eligible for updates, but a new filter still applies.
        var physics = scenario.Context.Physics;
        int holder = pair.ColliderB.Id;
        int owner = pair.ColliderA.Id;
        Assert.Same(pair, physics.GetCollisionPair(holder, owner));
        first.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(second.Collider.Layer);
        Assert.Null(physics.GetCollisionPair(holder, owner));
        first.Collider.IgnoredCollisionLayers = PhysicsLayerMask.None;
        Assert.Same(pair, physics.GetCollisionPair(owner, holder));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FullStep_ReleasesRetiredContactIslandActorWhileContextRemainsLive(bool poolingEnabled)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        context.Settings.PoolingEnabled = poolingEnabled;
        WeakReference[] retired = StepAndRetireIslandActor(scenario);

        for (int i = 0; i < 1024; i++)
            Step(context);
        Assert.Equal(0, context.Physics.BodyCount);
        Assert.Equal(2, context.Physics.ColliderCount);
        Assert.Equal(0, context.Collisions.ActivePartitionCount);

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();

        Assert.All(retired, target => Assert.False(target.IsAlive));
        GC.KeepAlive(context);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static WeakReference[] StepAndRetireIslandActor(PhysicsScenarioBuilder scenario)
    {
        var actor = scenario.CreateSphere(Vector3d.Zero);
        actor.Body.UseManualGrounding();
        Fixed64 offset = Fixed64.FromFraction(3, 4);
        var left = scenario.CreateSphere(new Vector3d(-offset, Fixed64.Zero, Fixed64.Zero), immovable: true);
        var right = scenario.CreateSphere(new Vector3d(offset, Fixed64.Zero, Fixed64.Zero), immovable: true);
        Step(scenario.Context);
        Assert.True(GetPair(actor.Collider, left.Collider).Manifold.HasContact);
        Assert.True(GetPair(actor.Collider, right.Collider).Manifold.HasContact);
        actor.Body.Deactivate();
        return [new WeakReference(actor.Body), new WeakReference(actor.Collider), new WeakReference(actor.Body.Agent)];
    }

    [Fact]
    public void Simulate_WhenEnterCallbackCreatesRecursivePair_ShouldNotReuseNotifyingShell()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.PoolingEnabled = true;
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> removedSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        CollisionPair? notifyingPair = null;
        CollisionPair? recursivePair = null;
        ScenarioBody<LSSphereCollider> recursiveFirst = default;
        ScenarioBody<LSSphereCollider> recursiveSecond = default;
        string firstEvents = string.Empty;
        first.Collider.OnContactEnter += _ =>
        {
            firstEvents += "enter;";
            notifyingPair = GetPair(first.Collider, removedSupport.Collider);
            removedSupport.Body.Deactivate();
            recursiveFirst = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
            recursiveSecond = scenario.CreateSphere(
                new Vector3d((Fixed64)8 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
                immovable: true);
            Step(scenario.Context);
            recursivePair = GetPair(recursiveFirst.Collider, recursiveSecond.Collider);
        };
        first.Collider.OnContact += _ => firstEvents += "contact;";
        first.Collider.OnContactExit += _ => firstEvents += "exit;";

        Step(scenario.Context);

        notifyingPair.Should().NotBeNull();
        recursivePair.Should().NotBeNull();
        recursivePair.Should().NotBeSameAs(notifyingPair);
        recursivePair!.ColliderA.Should().BeOneOf(recursiveFirst.Collider, recursiveSecond.Collider);
        recursivePair.ColliderB.Should().BeOneOf(recursiveFirst.Collider, recursiveSecond.Collider);
        firstEvents.Should().Be("enter;exit;");
    }

    [Fact]
    public void Simulate_WhenContactCallbackThrows_ShouldRestoreUnprocessedQueueEntries()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        _ = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        _ = scenario.CreateSphere(
            new Vector3d((Fixed64)8 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string secondEvents = string.Empty;
        first.Collider.OnContactEnter += ThrowFromContact;
        second.Collider.OnContactEnter += _ => secondEvents += "enter;";
        second.Collider.OnContact += _ => secondEvents += "contact;";

        Action firstStep = () => Step(scenario.Context);
        firstStep.Should().Throw<InvalidOperationException>().WithMessage("callback failure");
        first.Collider.OnContactEnter -= ThrowFromContact;

        Step(scenario.Context);

        secondEvents.Should().Be("enter;contact;");

        static void ThrowFromContact(SolidBody _) => throw new InvalidOperationException("callback failure");
    }

    [Fact]
    public void Simulate_WhenFirstTriggerEnterThrows_ShouldResumeOnlyUnadmittedSide()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var trigger = new LSSphereCollider { IsTrigger = true };
        scenario.InitializeStaticCollider(trigger, Vector3d.Zero);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        int triggerEnters = 0;
        int triggerStays = 0;
        int bodyEnters = 0;
        int bodyStays = 0;
        trigger.OnTriggerEnter += _ =>
        {
            triggerEnters++;
            if (triggerEnters == 1)
                throw new InvalidOperationException("trigger failure");
        };
        trigger.OnTriggerStay += _ => triggerStays++;
        body.Collider.OnTriggerEnter += _ => bodyEnters++;
        body.Collider.OnTriggerStay += _ => bodyStays++;

        Action firstStep = () => Step(scenario.Context);
        firstStep.Should().Throw<InvalidOperationException>().WithMessage("trigger failure");

        Step(scenario.Context);

        triggerEnters.Should().Be(1);
        triggerStays.Should().Be(1);
        bodyEnters.Should().Be(1);
        bodyStays.Should().Be(1);
    }

    [Fact]
    public void GetCollisionPair_WithInvalidAndReversedIds_ShouldReturnNullOrStableOwnedPair()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(Vector3d.Right * Fixed64.Half);

        scenario.Context.Physics.GetCollisionPair(-1, second.Collider.Id).Should().BeNull();
        scenario.Context.Physics.GetCollisionPair(first.Collider.Id, -1).Should().BeNull();
        CollisionPair pair = scenario.Context.Physics.GetCollisionPair(second.Collider.Id, first.Collider.Id)!;

        pair.Should().NotBeNull();
        scenario.Context.Physics.GetCollisionPair(first.Collider.Id, second.Collider.Id).Should().BeSameAs(pair);
        pair.ColliderA.TryGetCollisionPair(pair.ColliderB.Id, out CollisionPair? owned).Should().BeTrue();
        owned.Should().BeSameAs(pair);
        pair.ColliderB.CollisionPairHolderCount.Should().Be(1);
    }

    [Fact]
    public void GetCollisionPair_WhenOnlySecondColliderOwnsPair_ShouldResolveHolderSide()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)4, Fixed64.Zero, Fixed64.Zero));
        CollisionPair pair = scenario.CreatePair(second.Collider, first.Collider);
        second.Collider.TryAddCollisionPair(first.Collider.Id, pair).Should().BeTrue();
        first.Collider.TryAddCollisionPairHolder(second.Collider.Id).Should().BeTrue();

        scenario.Context.Physics.GetCollisionPair(first.Collider.Id, second.Collider.Id).Should().BeSameAs(pair);
    }

    [Fact]
    public void IsLayerCollisionDisabled_WithSmallMatrix_ShouldHandleEachBoundsAndValueOutcome()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var settings = new PhysicsSettings(60, new[,] { { true } });
        scenario.Context.ApplySettings(settings);
        var inRange = new PhysicsLayer(0);
        var outOfRange = new PhysicsLayer(1);

        scenario.Context.Physics.IsLayerCollisionDisabled(outOfRange, inRange).Should().BeFalse();
        scenario.Context.Physics.IsLayerCollisionDisabled(inRange, outOfRange).Should().BeFalse();
        scenario.Context.Physics.IsLayerCollisionDisabled(inRange, inRange).Should().BeFalse();
        settings.CollisionMatrix[0, 0] = false;
        scenario.Context.Physics.IsLayerCollisionDisabled(inRange, inRange).Should().BeTrue();
    }

    [Fact]
    public void ProcessActiveCollisionPairs_WhenUntouchedPairExpires_ShouldDeactivateIt()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        pair.UpdateCollision();
        for (int i = 0; i < scenario.Context.FrameRate * 9; i++)
            scenario.Context.Simulate();

        scenario.Context.Physics.CompleteLateSimulatePhysicsStep();

        pair.Active.Should().BeFalse();
    }

    [Fact]
    public void ProcessActiveCollisionPairs_WhenQueuedColliderDeactivates_ShouldDeactivatePair()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        pair.UpdateCollision();
        first.Body.Deactivate();

        scenario.Context.Physics.CompleteLateSimulatePhysicsStep();

        pair.Active.Should().BeFalse();
    }

    [Fact]
    public void DeactivateCollider_WhenPairWasDirectlyDeactivated_ShouldRemoveBothRegistrations()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var first = scenario.CreateSphere(Vector3d.Zero);
        var second = scenario.CreateSphere(Vector3d.Right * Fixed64.Half);
        CollisionPair pair = scenario.Context.Physics.GetCollisionPair(first.Collider.Id, second.Collider.Id)!;
        pair.Deactivate();

        first.Body.Deactivate();

        Assert.Equal(0, pair.ColliderA.CollisionPairCount);
        Assert.Equal(0, pair.ColliderB.CollisionPairHolderCount);
    }

    [Fact]
    public void CreatePair_WhenPoolingIsDisabledAfterCachePopulation_ShouldNotReuseCachedShell()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.PoolingEnabled = true;
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(Vector3d.Right * Fixed64.Half);
        CollisionPair cached = scenario.Context.Physics.GetCollisionPair(first.Collider.Id, second.Collider.Id)!;
        scenario.Context.Physics.FullDeactivateCollisionPair(cached);
        scenario.Context.Settings.PoolingEnabled = false;
        ScenarioBody<LSSphereCollider> third = scenario.CreateSphere(Vector3d.Left * Fixed64.Half);

        CollisionPair unpooled = scenario.Context.Physics.GetCollisionPair(first.Collider.Id, third.Collider.Id)!;

        unpooled.Should().NotBeSameAs(cached);
        scenario.Context.Physics.FullDeactivateCollisionPair(unpooled);
        unpooled.Active.Should().BeFalse();
    }

    [Theory]
    [InlineData(1, false)]
    [InlineData(9, false)]
    [InlineData(1, true)]
    [InlineData(9, true)]
    public void RegisteredPairs_ShouldRetireWithoutAllocatingBeforeTheirFirstQueuedUpdate(int pairCount, bool togglePooling)
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        var colliders = new (LSCollider First, LSCollider Second)[pairCount];
        var pairs = new CollisionPair[pairCount];
        for (int i = 0; i < pairCount; i++)
        {
            Vector3d position = Vector3d.Right * (i * 4);
            colliders[i] = (scenario.CreateSphere(position).Collider,
                scenario.CreateSphere(position + Vector3d.Right * Fixed64.Half).Collider);
        }

        // Registration prepares return capacity while pooling is enabled. Creating
        // shells with pooling temporarily disabled must preserve that preparation.
        if (togglePooling)
            context.Settings.PoolingEnabled = false;
        for (int i = 0; i < pairCount; i++)
            pairs[i] = context.Physics.GetCollisionPair(colliders[i].First.Id, colliders[i].Second.Id)!;
        context.Settings.PoolingEnabled = true;

        long bytes = AllocationTestHelper.MeasureSinglePass(() =>
        {
            foreach (CollisionPair pair in pairs)
                context.Physics.FullDeactivateCollisionPair(pair);
        });

        Assert.Equal(0, bytes);
        foreach (CollisionPair pair in pairs)
        {
            Assert.False(pair.Active);
            Assert.Null(pair.ColliderA);
            Assert.Null(pair.ColliderB);
        }
        for (int i = 0; i < pairCount; i++)
        {
            CollisionPair? reused = context.Physics.GetCollisionPair(colliders[i].First.Id, colliders[i].Second.Id);
            Assert.Same(pairs[pairCount - i - 1], reused);
        }
    }

    [Fact]
    public void Deactivate_WhenExitCallbackRemovesAnotherHolderPair_ShouldClearEveryPairOnce()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(-Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> support = scenario.CreateSphere(Vector3d.Zero, immovable: true);
        int exits = 0;
        Step(scenario.Context);
        support.Collider.CollisionPairHolderCount.Should().Be(2);
        support.Collider.OnContactExit += other =>
        {
            exits++;
            if (ReferenceEquals(other, first.Body))
                second.Body.Deactivate();
        };

        Action deactivate = support.Body.Deactivate;

        deactivate.Should().NotThrow();
        exits.Should().Be(2);
        first.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairCount.Should().Be(0);
        support.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenLaterQueuedPairIsDeactivatedBeforeNotification_ShouldEmitNoPhantomExit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        _ = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> secondSupport = scenario.CreateSphere(
            new Vector3d((Fixed64)8 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string secondEvents = string.Empty;
        first.Collider.OnContactEnter += _ => secondSupport.Body.Deactivate();
        second.Collider.OnContactEnter += _ => secondEvents += "enter;";
        second.Collider.OnContactExit += _ => secondEvents += "exit;";

        Step(scenario.Context);

        secondEvents.Should().BeEmpty();
        second.Collider.CollisionPairCount.Should().Be(0);
        secondSupport.Body.Active.Should().BeFalse();
    }

    [Fact]
    public void Simulate_WhenSecondEnterCallbackDeactivatesFirst_ShouldFinishOnlyAdmittedLifecycles()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string firstEvents = string.Empty;
        string secondEvents = string.Empty;
        first.Collider.OnContactEnter += _ => firstEvents += "enter;";
        first.Collider.OnContact += _ => firstEvents += "contact;";
        first.Collider.OnContactExit += _ => firstEvents += "exit;";
        second.Collider.OnContactEnter += _ =>
        {
            secondEvents += "enter;";
            first.Body.Deactivate();
        };
        second.Collider.OnContact += _ => secondEvents += "contact;";
        second.Collider.OnContactExit += _ => secondEvents += "exit;";

        Step(scenario.Context);

        firstEvents.Should().Be("enter;contact;exit;");
        secondEvents.Should().Be("enter;exit;");
        first.Body.Active.Should().BeFalse();
        second.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenTriggerEnterDeactivatesBody_ShouldSkipStayAndExitOnlyAdmittedSide()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var trigger = new LSSphereCollider { IsTrigger = true };
        scenario.InitializeStaticCollider(trigger, Vector3d.Zero);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        string bodyEvents = string.Empty;
        string triggerEvents = string.Empty;
        body.Collider.OnTriggerEnter += _ => bodyEvents += "enter;";
        body.Collider.OnTriggerStay += _ => bodyEvents += "stay;";
        body.Collider.OnTriggerExit += _ => bodyEvents += "exit;";
        trigger.OnTriggerEnter += _ =>
        {
            triggerEvents += "enter;";
            body.Body.Deactivate();
        };
        trigger.OnTriggerStay += _ => triggerEvents += "stay;";
        trigger.OnTriggerExit += _ => triggerEvents += "exit;";

        Step(scenario.Context);

        bodyEvents.Should().BeEmpty();
        triggerEvents.Should().Be("enter;exit;");
        trigger.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenTriggerEnterDeactivatesItself_ShouldSkipStayAndFinishPendingExit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        var trigger = new LSSphereCollider { IsTrigger = true };
        scenario.InitializeStaticCollider(trigger, Vector3d.Zero);
        ScenarioBody<LSSphereCollider> body = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero));
        string bodyEvents = string.Empty;
        string triggerEvents = string.Empty;
        body.Collider.OnTriggerEnter += _ => bodyEvents += "enter;";
        body.Collider.OnTriggerStay += _ => bodyEvents += "stay;";
        body.Collider.OnTriggerExit += _ => bodyEvents += "exit;";
        trigger.OnTriggerEnter += _ =>
        {
            triggerEvents += "enter;";
            trigger.Deactivate();
        };
        trigger.OnTriggerStay += _ => triggerEvents += "stay;";
        trigger.OnTriggerExit += _ => triggerEvents += "exit;";

        Step(scenario.Context);

        trigger.IsActive.Should().BeFalse();
        triggerEvents.Should().Be("enter;exit;");
        bodyEvents.Should().BeEmpty();
        body.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Deactivate_WhenPreviouslyNotifiedPairSeparatedBeforeQueueTurn_ShouldDeliverExistingExit()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> secondSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string secondEvents = string.Empty;
        second.Collider.OnContactEnter += _ => secondEvents += "enter;";
        second.Collider.OnContactExit += _ => secondEvents += "exit;";
        Step(scenario.Context);
        secondEvents.Should().Be("enter;");
        CollisionPair pair = GetPair(second.Collider, secondSupport.Collider);
        secondSupport.Body.ResetPosition(new Vector3d((Fixed64)12, Fixed64.Zero, Fixed64.Zero));
        pair.UpdateCollisionDeferred();

        secondSupport.Body.Deactivate();

        secondEvents.Should().Be("enter;exit;");
        second.Collider.CollisionPairCount.Should().Be(0);
    }

    [Fact]
    public void Deactivate_WhenExitCallbackStepsRecursively_ShouldNotRediscoverDyingCollider()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> support = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        Step(scenario.Context);
        owner.Collider.OnContactExit += _ => Step(scenario.Context);

        owner.Body.Deactivate();

        owner.Collider.CollisionPairCount.Should().Be(0);
        owner.Collider.CollisionPairHolderCount.Should().Be(0);
        support.Collider.CollisionPairCount.Should().Be(0);
        support.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenContactCallbackStepsRecursively_ShouldNotifyAlreadyQueuedPairOnce()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        _ = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        _ = scenario.CreateSphere(
            new Vector3d((Fixed64)8 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string secondEvents = string.Empty;
        first.Collider.OnContactEnter += _ => Step(scenario.Context);
        second.Collider.OnContactEnter += _ => secondEvents += "enter;";
        second.Collider.OnContact += _ => secondEvents += "contact;";

        Step(scenario.Context);

        secondEvents.Should().Be("enter;contact;");
    }

    [Fact]
    public void NestedStep_ShouldKeepQuietBodyAwakeWhileItsContactNotificationIsInFlight()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        GravitasWorldContext context = scenario.Context;
        context.Environment.Gravity = Fixed64.Zero;
        AddQuietPair(Vector3d.Zero);
        SolidBody quiet = AddQuietPair(Vector3d.Right * (Fixed64)8);
        int nestedSteps = 0;
        quiet.Collider.OnContactEnter += _ =>
        {
            nestedSteps++;
            Step(context);
            Assert.False(quiet.IsSleeping);
        };

        Step(context);

        Assert.Equal(1, nestedSteps);
        Assert.False(quiet.IsSleeping);

        SolidBody AddQuietPair(Vector3d position)
        {
            SolidBody first = scenario.CreateSphere(position).Body;
            SolidBody second = scenario.CreateSphere(position + Vector3d.Right).Body;
            first.UseManualGrounding();
            second.UseManualGrounding();
            first.SleepFrameThreshold = 1;
            second.SleepEnabled = false;
            return first;
        }
    }

    [Fact]
    public void Simulate_WhenQueuedPairShellIsReused_ShouldProcessReplacementOnce()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.PoolingEnabled = true;
        ScenarioBody<LSSphereCollider> retired = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> retiredSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);

        Step(scenario.Context);
        CollisionPair retiredPair = GetPair(retired.Collider, retiredSupport.Collider);
        retiredSupport.Body.Deactivate();

        ScenarioBody<LSSphereCollider> replacement = scenario.CreateSphere(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> replacementSupport = scenario.CreateSphere(
            new Vector3d((Fixed64)8 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        string events = string.Empty;
        replacement.Collider.OnContactEnter += _ => events += "enter;";
        replacement.Collider.OnContact += _ => events += "contact;";

        Step(scenario.Context);

        CollisionPair replacementPair = GetPair(replacement.Collider, replacementSupport.Collider);
        replacementPair.Should().BeSameAs(retiredPair);
        events.Should().Be("enter;contact;");
        replacementPair.Active.Should().BeTrue();
    }

    [Fact]
    public void Simulate_WhenFirstEnterCallbackRebindsSecond_ShouldNotNotifyReboundLifetime()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int originalSecondId = second.Collider.Id;
        string firstEvents = string.Empty;
        string secondEvents = string.Empty;
        bool secondRebound = false;
        first.Collider.OnContactEnter += _ =>
        {
            firstEvents += "enter;";
            second.Body.Deactivate();
            second.Body.Initialize(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            second.Collider.Id.Should().Be(originalSecondId);
            secondRebound = true;
        };
        first.Collider.OnContact += _ => firstEvents += "contact;";
        first.Collider.OnContactExit += _ => firstEvents += "exit;";
        second.Collider.OnContactEnter += _ => secondEvents += secondRebound ? "new-enter;" : "old-enter;";
        second.Collider.OnContact += _ => secondEvents += secondRebound ? "new-contact;" : "old-contact;";
        second.Collider.OnContactExit += _ => secondEvents += secondRebound ? "new-exit;" : "old-exit;";

        Step(scenario.Context);

        second.Collider.Id.Should().Be(originalSecondId);
        second.Body.Active.Should().BeTrue();
        second.Body.Position3d.Should().Be(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        firstEvents.Should().Be("enter;exit;");
        secondEvents.Should().BeEmpty();
        first.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenFirstStayCallbackRebindsSecond_ShouldExitFirstWithoutNotifyingReboundLifetime()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int originalSecondId = second.Collider.Id;
        int firstStayCount = 0;
        bool secondRebound = false;
        string firstEvents = string.Empty;
        string secondEvents = string.Empty;
        first.Collider.OnContactEnter += _ => firstEvents += "enter;";
        first.Collider.OnContact += _ =>
        {
            firstEvents += "contact;";
            firstStayCount++;
            if (firstStayCount != 2)
                return;

            second.Body.Deactivate();
            second.Body.Initialize(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            second.Collider.Id.Should().Be(originalSecondId);
            secondRebound = true;
        };
        first.Collider.OnContactExit += _ => firstEvents += secondRebound ? "exit;" : "early-exit;";
        second.Collider.OnContactEnter += _ => secondEvents += secondRebound ? "new-enter;" : "old-enter;";
        second.Collider.OnContact += _ => secondEvents += secondRebound ? "new-contact;" : "old-contact;";
        second.Collider.OnContactExit += _ => secondEvents += secondRebound ? "new-exit;" : "old-exit;";

        Step(scenario.Context);

        CollisionPair originalPair = GetPair(first.Collider, second.Collider);
        originalPair.ColliderA.Should().BeSameAs(first.Collider);
        originalPair.ColliderB.Should().BeSameAs(second.Collider);
        originalPair.Active.Should().BeTrue();
        first.Collider.CollisionPairCount.Should().Be(1);
        second.Collider.CollisionPairHolderCount.Should().Be(1);
        firstEvents.Should().Be("enter;contact;");
        secondEvents.Should().Be("old-enter;old-contact;");

        Step(scenario.Context);

        second.Collider.Id.Should().Be(originalSecondId);
        second.Body.Active.Should().BeTrue();
        second.Body.Position3d.Should().Be(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        firstEvents.Should().Be("enter;contact;contact;exit;");
        secondEvents.Should().Be("old-enter;old-contact;");
        originalPair.Active.Should().BeFalse();
        first.Collider.CollisionPairCount.Should().Be(0);
        first.Collider.CollisionPairHolderCount.Should().Be(0);
        second.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenFirstExitCallbackRebindsSecond_ShouldNotExitFirstTwice()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int originalSecondId = second.Collider.Id;
        int firstExitCount = 0;
        bool secondRebound = false;
        string secondEvents = string.Empty;
        first.Collider.OnContactExit += _ =>
        {
            firstExitCount++;
            if (firstExitCount != 1)
                return;

            second.Body.Deactivate();
            second.Body.Initialize(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            second.Collider.Id.Should().Be(originalSecondId);
            secondRebound = true;
        };
        second.Collider.OnContactEnter += _ => secondEvents += secondRebound ? "new-enter;" : "old-enter;";
        second.Collider.OnContact += _ => secondEvents += secondRebound ? "new-contact;" : "old-contact;";
        second.Collider.OnContactExit += _ => secondEvents += secondRebound ? "new-exit;" : "old-exit;";

        Step(scenario.Context);

        CollisionPair originalPair = GetPair(first.Collider, second.Collider);
        originalPair.ColliderA.Should().BeSameAs(first.Collider);
        originalPair.ColliderB.Should().BeSameAs(second.Collider);

        first.Body.SetPosition(new Vector3d(-Fixed64.Half, Fixed64.Zero, Fixed64.Zero));
        Step(scenario.Context);

        firstExitCount.Should().Be(1);
        first.Body.Active.Should().BeTrue();
        second.Collider.Id.Should().Be(originalSecondId);
        second.Body.Active.Should().BeTrue();
        second.Body.Position3d.Should().Be(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        secondEvents.Should().Be("old-enter;old-contact;");
        originalPair.Active.Should().BeFalse();
        first.Collider.CollisionPairCount.Should().Be(0);
        first.Collider.CollisionPairHolderCount.Should().Be(0);
        second.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Simulate_WhenFirstEnterCallbackRebindsItself_ShouldNotResumeOldLifecycle()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int originalFirstId = first.Collider.Id;
        string firstEvents = string.Empty;
        string secondEvents = string.Empty;
        bool firstRebound = false;
        first.Collider.OnContactEnter += _ =>
        {
            firstEvents += "old-enter;";
            first.Body.Deactivate();
            first.Body.Initialize(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero), FixedQuaternion.Identity);
            first.Collider.Id.Should().Be(originalFirstId);
            firstRebound = true;
        };
        first.Collider.OnContact += _ => firstEvents += firstRebound ? "new-contact;" : "old-contact;";
        first.Collider.OnContactExit += _ => firstEvents += firstRebound ? "new-exit;" : "old-exit;";
        second.Collider.OnContactEnter += _ => secondEvents += "enter;";
        second.Collider.OnContact += _ => secondEvents += "contact;";
        second.Collider.OnContactExit += _ => secondEvents += "exit;";

        Step(scenario.Context);

        first.Collider.Id.Should().Be(originalFirstId);
        first.Body.Active.Should().BeTrue();
        first.Body.Position3d.Should().Be(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        firstEvents.Should().Be("old-enter;");
        secondEvents.Should().BeEmpty();
        first.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Deactivate_WhenExitCallbackRemovesAnotherOwnedPair_ShouldClearEveryPairOnce()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> firstSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> secondSupport = scenario.CreateSphere(
            new Vector3d(-Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int exits = 0;

        Step(scenario.Context);
        CollisionPair firstPair = GetPair(owner.Collider, firstSupport.Collider);
        CollisionPair secondPair = GetPair(owner.Collider, secondSupport.Collider);
        owner.Collider.OnContactExit += other =>
        {
            exits++;
            if (ReferenceEquals(other, firstSupport.Body))
                secondSupport.Body.Deactivate();
        };

        Action deactivate = owner.Body.Deactivate;

        deactivate.Should().NotThrow();
        exits.Should().Be(2);
        owner.Body.Active.Should().BeFalse();
        secondSupport.Body.Active.Should().BeFalse();
        firstPair.Active.Should().BeFalse();
        secondPair.Active.Should().BeFalse();
        firstSupport.Collider.CollisionPairHolderCount.Should().Be(0);
        scenario.Context.Physics.ColliderCount.Should().Be(1);
    }

    [Fact]
    public void Deactivate_WhenExitCallbackRebindsLaterSnapshotCollider_ShouldLeaveNewLifetimeUntouched()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> firstSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> reboundSupport = scenario.CreateSphere(
            new Vector3d(-Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        int reboundId = reboundSupport.Collider.Id;
        Step(scenario.Context);
        owner.Collider.OnContactExit += other =>
        {
            if (!ReferenceEquals(other, firstSupport.Body))
                return;

            reboundSupport.Body.Deactivate();
            reboundSupport.Body.Initialize(
                new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero),
                FixedQuaternion.Identity);
        };

        owner.Body.Deactivate();

        reboundSupport.Body.Active.Should().BeTrue();
        reboundSupport.Collider.Id.Should().Be(reboundId);
        reboundSupport.Body.Position3d.Should().Be(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        reboundSupport.Collider.CollisionPairCount.Should().Be(0);
        reboundSupport.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void NotifyExit_WhenFirstCallbackRebindsSecondLifetimeAndThrows_ShouldConsumeAdmissionOnce()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        scenario.Context.Settings.PoolingEnabled = true;
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> support = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        Step(scenario.Context);
        CollisionPair pair = GetPair(owner.Collider, support.Collider);
        int ownerExits = 0;
        int supportExits = 0;
        bool rebind = true;
        long supportLifetime = support.Collider.LifetimeVersion;
        Vector3d reboundPosition = new((Fixed64)12, Fixed64.Zero, Fixed64.Zero);
        owner.Collider.OnContactExit += _ =>
        {
            ownerExits++;
            if (!rebind)
                return;

            rebind = false;
            support.Body.Deactivate();
            support.Body.Initialize(reboundPosition, FixedQuaternion.Identity);
            throw new InvalidOperationException("owner exit failure");
        };
        support.Collider.OnContactExit += _ => supportExits++;
        support.Body.ResetPosition(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        pair.UpdateCollisionDeferred();

        Action notify = pair.NotifyCollidersOfContact;

        notify.Should().Throw<InvalidOperationException>().WithMessage("owner exit failure");
        ownerExits.Should().Be(1);
        supportExits.Should().Be(0);
        support.Body.Active.Should().BeTrue();
        support.Collider.LifetimeVersion.Should().BeGreaterThan(supportLifetime);
        support.Body.Position3d.Should().Be(reboundPosition);
        pair.Active.Should().BeFalse();
        owner.Collider.CollisionPairCount.Should().Be(0);
        support.Collider.CollisionPairHolderCount.Should().Be(0);

        ScenarioBody<LSSphereCollider> recursiveFirst = scenario.CreateSphere(new Vector3d((Fixed64)16, Fixed64.Zero, Fixed64.Zero));
        ScenarioBody<LSSphereCollider> recursiveSecond = scenario.CreateSphere(
            new Vector3d((Fixed64)16 + Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        Step(scenario.Context);

        GetPair(recursiveFirst.Collider, recursiveSecond.Collider).Should().NotBeSameAs(pair);
    }

    [Fact]
    public void Simulate_WhenDeferredExitDeactivatesCapturedPair_ShouldNotReenterSeparation()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> support = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        CollisionPair? pair = null;
        int ownerExits = 0;
        owner.Collider.OnContactEnter += _ =>
        {
            pair = GetPair(owner.Collider, support.Collider);
            scenario.Context.Physics.FullDeactivateCollisionPair(pair);
        };
        owner.Collider.OnContactExit += _ =>
        {
            ownerExits++;
            if (ownerExits == 1)
                pair!.Deactivate();
        };

        Step(scenario.Context);

        pair.Should().NotBeNull();
        pair!.Active.Should().BeFalse();
        ownerExits.Should().Be(1);
        owner.Collider.CollisionPairCount.Should().Be(0);
        owner.Collider.CollisionPairHolderCount.Should().Be(0);
        support.Collider.CollisionPairCount.Should().Be(0);
        support.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void NotifyEnter_WhenReentrantDeactivationExitThrows_ShouldFinishNotificationCleanup()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        int secondEnters = 0;
        int firstExits = 0;
        first.Collider.OnContactEnter += _ => scenario.Context.Physics.FullDeactivateCollisionPair(pair);
        first.Collider.OnContactExit += _ =>
        {
            firstExits++;
            throw new InvalidOperationException("deferred exit failure");
        };
        second.Collider.OnContactEnter += _ => secondEnters++;
        pair.UpdateCollisionDeferred();

        Action notify = pair.NotifyCollidersOfContact;

        notify.Should().Throw<InvalidOperationException>().WithMessage("deferred exit failure");
        firstExits.Should().Be(1);
        secondEnters.Should().Be(0);
        pair.IsNotificationInProgress.Should().BeFalse();
        pair.Active.Should().BeFalse();
        first.Collider.CollisionPairCount.Should().Be(0);
        second.Collider.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void NotifyEnter_WhenFirstCallbackThrows_ShouldRetainOnlyDeliveredAdmission()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        CollisionPair pair = scenario.CreatePair(first.Collider, second.Collider);
        int secondEnters = 0;
        int firstExits = 0;
        int secondExits = 0;
        first.Collider.OnContactEnter += _ => throw new InvalidOperationException("first enter failure");
        second.Collider.OnContactEnter += _ => secondEnters++;
        first.Collider.OnContactExit += _ => firstExits++;
        second.Collider.OnContactExit += _ => secondExits++;
        pair.UpdateCollisionDeferred();

        Action notify = pair.NotifyCollidersOfContact;

        notify.Should().Throw<InvalidOperationException>().WithMessage("first enter failure");
        secondEnters.Should().Be(0);
        pair.IsNotificationInProgress.Should().BeFalse();

        pair.Deactivate();

        firstExits.Should().Be(1);
        secondExits.Should().Be(0);
    }

    [Fact]
    public void NotifyExit_WhenBothCallbacksThrow_ShouldAggregateInPairOrderAndConsumeBothAdmissions()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> first = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> second = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        Step(scenario.Context);
        CollisionPair pair = GetPair(first.Collider, second.Collider);
        int colliderAExits = 0;
        int colliderBExits = 0;
        pair.ColliderA.OnContactExit += _ =>
        {
            colliderAExits++;
            throw new InvalidOperationException("collider A exit failure");
        };
        pair.ColliderB.OnContactExit += _ =>
        {
            colliderBExits++;
            throw new ArgumentException("collider B exit failure");
        };
        pair.ColliderB.Body!.ResetPosition(new Vector3d((Fixed64)8, Fixed64.Zero, Fixed64.Zero));
        pair.UpdateCollisionDeferred();

        Action notify = pair.NotifyCollidersOfContact;

        AggregateException exception = notify.Should().Throw<AggregateException>().Which.Flatten();
        exception.InnerExceptions.Should().HaveCount(2);
        exception.InnerExceptions[0].Should().BeOfType<InvalidOperationException>()
            .Which.Message.Should().Be("collider A exit failure");
        exception.InnerExceptions[1].Should().BeOfType<ArgumentException>()
            .Which.Message.Should().Be("collider B exit failure");
        colliderAExits.Should().Be(1);
        colliderBExits.Should().Be(1);

        LSCollider colliderA = pair.ColliderA;
        LSCollider colliderB = pair.ColliderB;
        Action cleanup = () => scenario.Context.Physics.FullDeactivateCollisionPair(pair);

        cleanup.Should().NotThrow();
        colliderAExits.Should().Be(1);
        colliderBExits.Should().Be(1);
        pair.Active.Should().BeFalse();
        colliderA.CollisionPairCount.Should().Be(0);
        colliderB.CollisionPairHolderCount.Should().Be(0);
    }

    [Fact]
    public void Deactivate_WhenExitCallbackThrows_ShouldFinishBothPairsBeforeRethrowing()
    {
        using PhysicsScenarioBuilder scenario = PhysicsScenarioBuilder.Create();
        ScenarioBody<LSSphereCollider> owner = scenario.CreateSphere(Vector3d.Zero);
        ScenarioBody<LSSphereCollider> firstSupport = scenario.CreateSphere(
            new Vector3d(Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        ScenarioBody<LSSphereCollider> secondSupport = scenario.CreateSphere(
            new Vector3d(-Fixed64.FromFraction(3, 4), Fixed64.Zero, Fixed64.Zero),
            immovable: true);
        Step(scenario.Context);
        CollisionPair firstPair = GetPair(owner.Collider, firstSupport.Collider);
        CollisionPair secondPair = GetPair(owner.Collider, secondSupport.Collider);
        int exits = 0;
        var failure = new InvalidOperationException("exit failure");
        owner.Collider.OnContactExit += _ =>
        {
            if (++exits == 1)
                throw failure;
        };

        Action firstDeactivate = owner.Body.Deactivate;
        firstDeactivate.Should().Throw<InvalidOperationException>().Which.Should().BeSameAs(failure);

        owner.Body.Active.Should().BeFalse();
        owner.Collider.IsActive.Should().BeFalse();
        owner.Collider.IsDeactivationInProgress.Should().BeFalse();
        firstPair.Active.Should().BeFalse();
        secondPair.Active.Should().BeFalse();
        firstSupport.Collider.CollisionPairHolderCount.Should().Be(0);
        secondSupport.Collider.CollisionPairHolderCount.Should().Be(0);
        exits.Should().Be(2);

        owner.Body.Deactivate();
        exits.Should().Be(2);
    }

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }

    private static CollisionPair GetPair(LSCollider first, LSCollider second)
    {
        if (first.TryGetCollisionPair(second.Id, out CollisionPair? firstPair) && firstPair != null)
            return firstPair;

        second.TryGetCollisionPair(first.Id, out CollisionPair? secondPair).Should().BeTrue();
        return secondPair!;
    }
}
