using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using Gravitas.Tests.Support;
using GridForge.Configuration;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Queries;

public sealed partial class Physics3DSupportQueryTests
{
    private static readonly Vector3d Start = new(0, 3, 0);
    private static readonly Vector3d FloorSize = new(3, 1, 3);
    private static readonly Vector3d FloorCenter = Vector3d.Down * Fixed64.Half;

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void WalkableFloorSurvivesNearerSteepContact(bool compound)
    {
        using var context = CreateContext();
        var source = Source(context);
        var slopeCenter = new Vector3d(Fixed64.FromFraction(4, 5), Fixed64.One, Fixed64.Zero);
        LSCollider floor = compound
            ? new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, slopeCenter),
                CompoundColliderPart.Cuboid(FloorSize, FloorCenter, PhysicsMaterial.Frictionless))
            : new LSCuboidCollider { Size = FloorSize, Material = PhysicsMaterial.Frictionless };
        if (!compound) Register(context, new LSSphereCollider { Radius = Fixed64.Half }, slopeCenter);
        Register(context, floor, compound ? Vector3d.Zero : FloorCenter);
        Step(context);

        // The incoming sphere meets the slope at dot 3/5, then the flat floor.
        // Ordinary sweep results retain just the nearest witness per owner.
        var hits = new SwiftList<Physics3DHit>(2);
        Assert.Equal(compound ? 1 : 2, context.Query3D.SweepSphereAll(
            Start, Vector3d.Zero, Fixed64.Half, PhysicsLayerMask.All, hits, source.Collider));
        var walkable = Fixed64.FromFraction(3, 4);
        Assert.True(hits[0].Normal.Y > Fixed64.Half && hits[0].Normal.Y < walkable);
        if (!compound)
        {
            Assert.Same(floor, hits[1].Collider);
            Assert.Equal(Vector3d.Up, hits[1].Normal);
        }

        // Exercise both exclusion and preference within the same owner.
        foreach (var minimum in new[] { walkable, Fixed64.Half })
        {
            var request = new Physics3DSupportQuery(source.Collider, Start, Fixed64.Half,
                Vector3d.Up, (Fixed64)3, minimum, walkable, PhysicsLayerMask.All);
            var support = Find(context, request);
            Assert.Same(floor, support.Hit.Collider);
            Assert.Equal(Vector3d.Up, support.Hit.Normal);
            Assert.Equal(Vector3d.Zero, support.Hit.Point);
            Assert.Equal(Fixed64.FromFraction(5, 2), support.Hit.Distance);
            Assert.Equal(PhysicsMaterial.Frictionless, support.Material);
            Assert.Equal(compound ? ((LSCompoundCollider)floor).GetPartIdAt(1) : default, support.PartId);
        }

        Physics3DSupportHit ByAngle(Fixed64 distance) => Find(context, Physics3DSupportQuery.PreferAngle(
            source.Collider, Start, Fixed64.Half, Vector3d.Up, distance,
            Fixed64.Half, Fixed64.Zero, PhysicsLayerMask.All));
        var flat = ByAngle((Fixed64)3);
        Assert.Equal(Vector3d.Up, flat.Hit.Normal);
        Assert.Equal(PhysicsMaterial.Frictionless, flat.Material);
        Assert.Same(floor, flat.Hit.Collider);
        Assert.Equal(compound ? ((LSCompoundCollider)floor).GetPartIdAt(1) : default, flat.PartId);

        var dot = hits[0].Normal.Y;
        // At the inclusive preference boundary the nearer slope wins.
        var preferred = Find(context, new Physics3DSupportQuery(source.Collider, Start, Fixed64.Half,
            Vector3d.Up, (Fixed64)3, Fixed64.Half, dot, PhysicsLayerMask.All));
        Assert.Equal(hits[0], preferred.Hit);

        // Limit travel to the slope. Equality qualifies, one raw unit more does not.
        var fallback = Find(context, new Physics3DSupportQuery(source.Collider, Start, Fixed64.Half,
            Vector3d.Up, Fixed64.Two, dot, walkable, PhysicsLayerMask.All));
        Assert.Equal(fallback, ByAngle(Fixed64.Two));
        Assert.Same(hits[0].Collider, fallback.Hit.Collider);
        Assert.Equal(hits[0].Normal, fallback.Hit.Normal);
        Assert.Equal(hits[0].Distance, fallback.Hit.Distance);
        Assert.Equal(compound ? ((LSCompoundCollider)floor).GetPartIdAt(0) : default, fallback.PartId);
        Miss(context, new Physics3DSupportQuery(source.Collider, Start, Fixed64.Half,
            Vector3d.Up, Fixed64.Two, dot + Fixed64.MinIncrement, PhysicsLayerMask.All));
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void EqualDistancePartsKeepAuthoredOrderAndSampledMaterial(bool reverse)
    {
        using var context = CreateContext();
        var source = Source(context);
        var smooth = CompoundColliderPart.Cuboid(FloorSize, FloorCenter, PhysicsMaterial.Frictionless);
        var rough = CompoundColliderPart.Cuboid(FloorSize, FloorCenter, PhysicsMaterial.Bouncy);
        var target = reverse ? new LSCompoundCollider(rough, smooth) : new LSCompoundCollider(smooth, rough);
        Register(context, target, Vector3d.Zero);
        var support = Find(context, Request(source));
        Assert.Equal(target.GetPartIdAt(0), support.PartId);
        Assert.Equal(reverse ? PhysicsMaterial.Bouncy : PhysicsMaterial.Frictionless, support.Material);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    [InlineData(256)]
    public void TinyTravelReachesTheClosedEndpointWithoutExtendingIt(long gapRaw)
    {
        using var context = CreateContext();
        var source = Source(context);
        Register(context, new LSCuboidCollider { Size = FloorSize }, FloorCenter);
        var gap = Fixed64.FromRaw(gapRaw);
        var center = Vector3d.Up * (Fixed64.Half + gap);
        Physics3DSupportQuery Probe(Fixed64 distance) => new(source.Collider, center, Fixed64.Half,
            Vector3d.Up, distance, Fixed64.One, PhysicsLayerMask.All);

        var result = Find(context, Probe(gapRaw == 0 ? Fixed64.MinIncrement : gap));
        Assert.Equal(gap, result.Hit.Distance);
        Assert.Equal(Vector3d.Zero, result.Hit.Point);
        Assert.Equal(Vector3d.Up, result.Hit.Normal);
        if (gapRaw > 1) Miss(context, Probe(gap - Fixed64.MinIncrement));
    }

    public enum Exclusion { None, Trigger, Dynamic, SourceIgnore, TargetIgnore, QueryMask, Matrix, Hierarchy }

    [Theory]
    [InlineData(Exclusion.None)]
    [InlineData(Exclusion.Trigger)]
    [InlineData(Exclusion.Dynamic)]
    [InlineData(Exclusion.SourceIgnore)]
    [InlineData(Exclusion.TargetIgnore)]
    [InlineData(Exclusion.QueryMask)]
    [InlineData(Exclusion.Matrix)]
    [InlineData(Exclusion.Hierarchy)]
    public void PhysicalFiltersApplyBeforeChoosingTheNearestFloor(Exclusion exclusion)
    {
        using var context = CreateContext();
        bool allowed = exclusion != Exclusion.Matrix;
        context.ApplySettings(new PhysicsSettings(32, new[,] { { true, allowed }, { allowed, true } }));
        var source = Source(context);
        var near = new LSCuboidCollider { Size = FloorSize, Layer = new PhysicsLayer(1) };
        if (exclusion == Exclusion.Trigger) near.IsTrigger = true;
        if (exclusion == Exclusion.Dynamic)
        {
            var moving = new SolidBody(new TestMatterAgent(context), near) { Mass = Fixed64.One };
            moving.Initialize(Vector3d.Up, FixedQuaternion.Identity);
        }
        else Register(context, near, Vector3d.Up);

        if (exclusion == Exclusion.SourceIgnore)
            source.Collider.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(near.Layer);
        if (exclusion == Exclusion.TargetIgnore)
            near.IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(source.Collider.Layer);
        if (exclusion == Exclusion.Hierarchy) near.SetParent(source.Collider);
        var layers = exclusion == Exclusion.QueryMask ? PhysicsLayerMask.FromLayer(0) : PhysicsLayerMask.All;

        var far = new LSCuboidCollider { Size = FloorSize };
        Register(context, far, FloorCenter);
        var support = Find(context, new Physics3DSupportQuery(source.Collider, Start, Fixed64.Half,
            Vector3d.Up, (Fixed64)3, Fixed64.Half, layers));
        Assert.Same(exclusion == Exclusion.None ? near : far, support.Hit.Collider);
        Assert.Equal(exclusion == Exclusion.None ? Fixed64.One : Fixed64.FromFraction(5, 2), support.Hit.Distance);
    }

    [Theory]
    [InlineData(PhysicsMobilityType.Static)]
    [InlineData(PhysicsMobilityType.Kinematic)]
    public void SamplePreservesMaterialAndExpiresOnRegistrationReuse(PhysicsMobilityType motion)
    {
        using var context = CreateContext();
        var source = Source(context);
        var floor = new SolidBody(new TestMatterAgent(context),
            new LSCuboidCollider { Size = FloorSize, Material = PhysicsMaterial.Bouncy });
        floor.Initialize(FloorCenter, FixedQuaternion.Identity, motion);
        var probe = Request(source);
        var sampled = Find(context, probe);
        Assert.Same(floor, sampled.Hit.Body);
        var registration = sampled.Registration;
        Assert.Same(floor.Collider, registration.CurrentCollider);
        floor.Collider.IsActive = false;
        Assert.Null(registration.CurrentCollider);
        floor.Collider.IsActive = true;
        Assert.Same(floor.Collider, registration.CurrentCollider);
        Assert.Equal(default, sampled.PartId);
        floor.Collider.Material = PhysicsMaterial.Frictionless;
        Assert.True(sampled.IsCurrentLifetime);
        Assert.Equal(PhysicsMaterial.Bouncy, sampled.Material);
        Assert.Equal(PhysicsMaterial.Frictionless, Find(context, probe).Material);
        floor.Deactivate();
        Assert.Null(registration.CurrentCollider);
        Assert.False(sampled.IsCurrentLifetime);
        Miss(context, probe);
        floor.Initialize(FloorCenter, FixedQuaternion.Identity, motion);
        Assert.False(sampled.IsCurrentLifetime);
        Assert.Null(registration.CurrentCollider);
        Assert.Null(sampled.Registration.CurrentCollider);
        Assert.Same(floor, Find(context, probe).Hit.Body);
    }

    [Fact]
    public void SuppressedLinkedFloorBecomesAvailableWhenJointIsRemoved()
    {
        using var context = CreateContext();
        var source = Source(context);
        var floor = new SolidBody(new TestMatterAgent(context), new LSCuboidCollider { Size = FloorSize });
        floor.Initialize(FloorCenter, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        var probe = Request(source);
        var frame = new FixedTransform(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        var joint = context.Constraints3D.RegisterJoint(new JointDefinition3D(source, floor, frame, frame,
            JointType3D.BallSocket, JointLimit3D.Unrestricted, JointMotor3D.Disabled, JointCollisionPolicy.SuppressLinked));
        Miss(context, probe);
        Assert.True(context.Constraints3D.RemoveJoint(joint.Id));
        Assert.Same(floor, Find(context, probe).Hit.Body);
    }

    [Theory]
    [InlineData(3037000256L, false)]
    [InlineData(3037000257L, true)]
    public void PreferredAngleDistinguishesNormalsWithTheSameUpDot(long y, bool prefersSphere)
    {
        using var context = CreateContext();
        var source = Source(context);
        var center = Vector3d.Up;
        var offset = new Vector3d(Fixed64.FromRaw(3037000250L), Fixed64.FromRaw(y), Fixed64.Zero);
        var sphere = new LSSphereCollider { Radius = Fixed64.Half };
        var floor = new LSCuboidCollider { Size = FloorSize };
        Register(context, sphere, center - offset);
        Register(context, floor, FloorCenter);
        Step(context);

        var nearest = Find(context, new Physics3DSupportQuery(source.Collider, center, Fixed64.Half,
            Vector3d.Up, Fixed64.Half, Fixed64.Half, PhysicsLayerMask.All));
        Assert.Same(sphere, nearest.Hit.Collider);
        Assert.Equal(Fixed64.FromRaw(3037000503L), nearest.Hit.Normal.Y);
        var angle = Vector3d.Angle(Vector3d.Up, nearest.Hit.Normal);
        Fixed64 limit = (Fixed64)45 - Fixed64.Epsilon;
        Assert.Equal(prefersSphere, angle <= limit);

        Physics3DSupportHit Choose(Fixed64 degrees) => Find(context, Physics3DSupportQuery.PreferAngle(
            source.Collider, center, Fixed64.Half, Vector3d.Up, Fixed64.Half, Fixed64.Half, degrees, PhysicsLayerMask.All));

        Assert.Same(prefersSphere ? (LSCollider)sphere : floor, Choose(limit).Hit.Collider);
        Assert.Same(sphere, Choose(angle).Hit.Collider);
        Assert.Same(floor, Choose(angle - Fixed64.MinIncrement).Hit.Collider);
    }

    [Fact]
    public void SourceMustBeActiveAndRegisteredInThisWorld()
    {
        using var context = CreateContext();
        using var foreign = CreateContext();
        var source = Source(context);
        var query = Request(source);
        Assert.True(context.Query3D.IsSupportSource(query.Source));
        Assert.False(context.Query3D.IsSupportSource(null));
        Assert.False(context.Query3D.IsSupportSource(new LSSphereCollider()));
        Assert.Equal(source.Collider.Id, Source(foreign).Collider.Id);
        Reject(foreign);
        source.Deactivate();
        Reject(context);

        void Reject(GravitasWorldContext world)
        {
            Assert.False(world.Query3D.IsSupportSource(query.Source));
            Assert.Throws<ArgumentException>(() => world.Query3D.QuerySupport(query, out _));
            Assert.Throws<ArgumentException>(() => world.Query3D.QuerySupport(
                query, default, new PhysicsQueryScratch(0, 0), out _, out _));
        }
    }

    [Fact]
    public void SourcePreflightFailsDuringExitAndAfterWorldDisposal()
    {
        using var context = CreateContext();
        var service = context.Query3D;
        var source = Source(context);
        var request = Request(source);
        var other = new LSSphereCollider { Radius = Fixed64.Half };
        Register(context, other, source.Position3d);
        Step(context);
        bool? allowed = null;
        other.OnContactExit += _ => allowed = service.IsSupportSource(request.Source);
        source.Deactivate();
        Assert.False(allowed);
        Assert.True(service.IsSupportSource(other));
        context.Dispose();
        Assert.False(service.IsSupportSource(other));
    }

    [Fact]
    public void ProbeValidatesRangeAndNormalizesUpBeforeTravel()
    {
        using var context = CreateContext();
        var source = Source(context);

        Physics3DSupportQuery Probe(Fixed64 radius, Vector3d up, Fixed64 distance, Fixed64 minimum, Fixed64 preferred)
            => new(source.Collider, Start, radius, up, distance, minimum, preferred, PhysicsLayerMask.All);
        var one = Fixed64.One;
        Assert.Throws<ArgumentNullException>(() => new Physics3DSupportQuery(null!, Start, one,
            Vector3d.Up, one, one, PhysicsLayerMask.All));
        Assert.Throws<ArgumentNullException>(() => context.Query3D.QuerySupport(default, out _));
        Assert.Throws<ArgumentException>(() => Probe(Fixed64.Zero, Vector3d.Up, one, one, one));
        Assert.Throws<ArgumentException>(() => Probe((Fixed64)4097, Vector3d.Up, one, one, one));
        Assert.Throws<ArgumentException>(() => Probe(one, Vector3d.Zero, one, one, one));
        Assert.Throws<ArgumentException>(() => Probe(one, Vector3d.Up, Fixed64.Zero, one, one));
        foreach (var invalid in new[] { Fixed64.Zero, Fixed64.Two })
        {
            Assert.Throws<ArgumentException>(() => Probe(one, Vector3d.Up, one, invalid, one));
            Assert.Throws<ArgumentException>(() => Probe(one, Vector3d.Up, one, one, invalid));
        }

        var wall = new LSCuboidCollider { Size = new Vector3d(1, 3, 3) };
        Register(context, wall, new Vector3d(-1, 3, 0));
        var side = Probe(Fixed64.Half, Vector3d.Right * (Fixed64)7, one, one, one);
        Assert.Equal(Vector3d.Right, side.Up);
        Assert.Null(side.MaximumPreferredAngle);
        Physics3DSupportQuery ByAngle(Fixed64 degrees) => Physics3DSupportQuery.PreferAngle(
            source.Collider, Start, Fixed64.Half, Vector3d.Right * (Fixed64)7, one, one, degrees, PhysicsLayerMask.All);
        Assert.Throws<ArgumentException>(() => ByAngle(-Fixed64.MinIncrement));
        Assert.Throws<ArgumentException>(() => ByAngle(Fixed64.OneEighty + Fixed64.MinIncrement));
        var inclusive = ByAngle(Fixed64.OneEighty);
        Assert.Equal(Fixed64.OneEighty, inclusive.MaximumPreferredAngle);
        Assert.Equal(side.Up, inclusive.Up);
        Assert.Equal(side.MinimumNormalDot, inclusive.PreferredNormalDot);
        var touching = Find(context, side);
        Assert.Equal(Fixed64.Zero, touching.Hit.Distance);
        Assert.Equal(Vector3d.Right, touching.Hit.Normal);
        Assert.Equal(Start - Vector3d.Right * Fixed64.Half, touching.Hit.Point);
    }

    private static GravitasWorldContext CreateContext()
    {
        var context = GravitasWorldContext.CreateOwned();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        context.Environment.Gravity = Fixed64.Zero;
        Assert.True(context.World.TryAddGrid(
            new GridConfiguration(new Vector3d(-4, -4, -4), new Vector3d(4, 4, 4)), out _));
        return context;
    }

    private static SolidBody Source(GravitasWorldContext context)
    {
        var body = new SolidBody(new TestMatterAgent(context), new LSSphereCollider { Radius = Fixed64.Half })
        { Mass = Fixed64.One };
        body.Initialize(new Vector3d(3, 3, 3), FixedQuaternion.Identity);
        body.UseManualGrounding();
        return body;
    }

    private static void Register(GravitasWorldContext context, LSCollider target, Vector3d center) =>
        target.InitializeWithNoBody(new TestMatterAgent(context,
            new FixedTransform(center, FixedQuaternion.Identity, Vector3d.One)));

    private static void Step(GravitasWorldContext context)
    {
        context.Simulate();
        context.LateSimulate();
    }

    private static Physics3DSupportQuery Request(SolidBody source) => new(source.Collider, Start, Fixed64.Half,
        Vector3d.Up, (Fixed64)3, Fixed64.Half, PhysicsLayerMask.All);

    private static Physics3DSupportHit Find(GravitasWorldContext context, Physics3DSupportQuery request)
    {
        Assert.Equal(Physics3DSupportQueryStatus.Found, context.Query3D.QuerySupport(request, out var result));
        Assert.Equal(context.FrameCount, result.SampledFrame);
        Assert.True(result.IsCurrentLifetime);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, context.Query3D.QuerySupport(
            request, new PhysicsQueryBudget(8192, 8192, 8192), new PhysicsQueryScratch(512, 16),
            out var bounded, out var work));
        Assert.True(work.Geometry > 0);
        Assert.Equal(result, bounded!.Value);
        return result;
    }

    private static void Miss(GravitasWorldContext context, Physics3DSupportQuery request)
    {
        Assert.Equal(Physics3DSupportQueryStatus.NoSupport, context.Query3D.QuerySupport(request, out var result));
        Assert.False(result.IsCurrentLifetime);
        Assert.Null(result.Hit.Collider);
        Assert.Equal(PhysicsQueryExecutionStatus.Completed, context.Query3D.QuerySupport(
            request, new PhysicsQueryBudget(8192, 8192, 8192), new PhysicsQueryScratch(512, 16),
            out var bounded, out _));
        Assert.Null(bounded);
    }
}
