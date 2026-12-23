using Chronicler.Hashing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using SwiftCollections;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed class SpatialArena : ArenaWorkload
{
    private readonly LSCollider _floor;
    private readonly SolidBody[] _players, _shots;
    private readonly Physics3DSupportHit[] _support;
    private readonly SwiftList<Physics3DHit>[] _seen;

    internal SpatialArena(GravitasWorldContext world, int count, bool objective) : base(world, count, objective)
    {
        world.Environment.Gravity = Fixed64.FromFraction(49, 5);
        _floor = Strategy3DWorkload.Box(world, new Vector3d(0, -1, 0), new Vector3d(136, 2, 136), 1);
        var zone = new LSCuboidCollider(ColliderShapeDefinition.Cuboid(Zone.ToVector3d((Fixed64)4), PhysicsMaterial.Frictionless))
        {
            IsTrigger = true, Layer = new PhysicsLayer(4),
            IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(new PhysicsLayer(1), new PhysicsLayer(2))
        };
        zone.InitializeWithNoBody(new BenchmarkMatterAgent(world, Vector3d.Zero));
        _players = new SolidBody[count];
        _shots = new SolidBody[count / 2];
        _support = new Physics3DSupportHit[count];
        _seen = new SwiftList<Physics3DHit>[count];
        for (int i = 0; i < count; i++)
        {
            var shape = new LSSphereCollider(ColliderShapeDefinition.Sphere(Fixed64.Half, PhysicsMaterial.Frictionless))
                { Layer = new PhysicsLayer(Team(i)) };
            int slot = i;
            shape.OnTriggerStay += other => Occupy(slot, other.Id == zone.Id);
            _players[i] = Strategy3DWorkload.Register(world, Home(i).ToVector3d(Fixed64.Half), shape, PhysicsMobilityType.Dynamic);
            _seen[i] = new SwiftList<Physics3DHit>(8);
        }
    }

    protected override int Id(int i) => _players[i].Collider.Id;
    protected override Vector2d Position(int i) => _players[i].Position3d.ToVector2d();

    protected override void Drive(int i, Fixed64 speed, Fixed64 yaw, bool spawn)
    {
        var p = _players[i];
        if (spawn)
        {
            var start = Home(i).ToVector3d(Fixed64.Half);
            p.Initialize(start, FixedQuaternion.Identity);
            Require(p.Active && p.DynamicId >= 0 && Id(i) >= 0 && p.Position3d == start &&
                p.LinearVelocity == Vector3d.Zero && p.AngularVelocity == Vector3d.Zero, Frame, "invalid respawn");
        }
        var facing = Facing(yaw);
        if (p.Rotation != facing)
            p.SetRotation(facing);
        p.AddLinearImpulse(Vector3d.Right * (speed - p.LinearVelocity.X));
    }

    private static FixedQuaternion Facing(Fixed64 yaw) => FixedQuaternion.FromAxisAngle(Vector3d.Up, -yaw).Normalized;

    protected override void Fire(int pair, int shooter, int sign)
    {
        var start = _players[shooter].Position3d + Vector3d.Forward * (Fixed64)sign;
        if (_shots[pair] == null)
            _shots[pair] = CreateShot(pair, start);
        else
            _shots[pair].Initialize(start, FixedQuaternion.Identity);
        _shots[pair].AddLinearImpulse(Vector3d.Forward * (ShotImpulse * (Fixed64)sign));
    }

    private SolidBody CreateShot(int pair, Vector3d start)
    {
        var shape = new LSSphereCollider(ColliderShapeDefinition.Sphere(ShotRadius, PhysicsMaterial.Frictionless))
            { Layer = new PhysicsLayer(2), IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(2) };
        shape.OnContactEnter += other => Contact(pair, other.Collider.Id);
        var shot = Strategy3DWorkload.Register(World, start, shape, PhysicsMobilityType.Dynamic);
        shot.Mass = ShotMass;
        shot.GravityScale = Fixed64.Zero;
        shot.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        return shot;
    }

    protected override int Sweep(int pair, int sign, PhysicsLayerMask enemies)
    {
        var origin = _shots[pair].Position3d;
        return World.Query3D.SweepSphere(origin, ShotRadius, Vector3d.Forward * (Fixed64)sign,
            ShotSpeed * World.DeltaTime, out var hit, enemies) ? hit.Collider.Id : -1;
    }

    protected override int CheckShot(int pair, int sign)
    {
        var shot = _shots[pair];
        Require(shot.Active && !shot.LastContinuousCollisionToiIterationLimitReached, Frame, "invalid CCD state");
        Require((shot.Position3d.Y - Fixed64.Half).Abs() < Fixed64.FromFraction(1, 16), Frame, "shot left firing height");
        CheckFlight(pair, sign, shot.Position3d.ToVector2d());
        return shot.LastContinuousCollisionToiIterationCount;
    }

    protected override void Retire(int pair, int victim)
    {
        Retire(_shots[pair]);
        Retire(_players[victim]);

        void Retire(SolidBody body)
        {
            body.Deactivate();
            Require(!body.Active && body.DynamicId < 0 && body.Collider.Id < 0, Frame, "body still registered");
        }
    }

    protected override void Query(int i)
    {
        var p = _players[i];
        var probe = new Physics3DSupportQuery(p.Collider, p.Position3d, Fixed64.Half, Vector3d.Up,
            Fixed64.Quarter, Fixed64.Half, Terrain);
        World.Query3D.QuerySupport(probe, out _support[i]);
        World.Query3D.OverlapCircleAll(p.Position3d, Reach, PhysicsLayerMask.FromLayer(Team(i ^ 1)), _seen[i]);
    }

    protected override int Observe(int i, Fixed64 yaw, ref ChronicleHashWriter writer)
    {
        var p = _players[i];
        Require(!p.LastContinuousCollisionToiIterationLimitReached, Frame, "player CCD limit");
        var s = _support[i];
        Require(s.IsCurrentLifetime && s.SampledFrame == Frame && s.Hit.Collider == _floor &&
            s.Hit.Normal == Vector3d.Up && (p.Position3d.Y - Fixed64.Half).Abs() < Fixed64.FromFraction(1, 16),
            Frame, "missing ground support");
        CheckMotion(p.IsSleeping, p.LinearVelocity.X, p.Rotation == Facing(yaw));
        writer.WriteInt32(s.Hit.Collider.Id);
        writer.WriteFixed64(s.Hit.Distance);
        writer.WriteVector3d(s.Hit.Normal);
        writer.WriteVector3d(s.Hit.Point);
        Strategy3DWorkload.WriteHits(ref writer, _seen[i]);
        return _seen[i].Count;
    }

    protected override int Occupancy(int i) =>
        PeakDynamic(World, _players[i].Collider.PartitionCoordinates, true, Frame);

    protected override int Pairs()
    {
        int contacts = 0;
        foreach (var p in _players)
            if (p.Active && Strategy3DWorkload.IsTouching(p.Collider, _floor, Frame))
                contacts++;
        return contacts;
    }

    protected override int SeenId(int i, int index) => _seen[i][index].Collider.Id;
}
