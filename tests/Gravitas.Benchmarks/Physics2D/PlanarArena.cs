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

internal sealed class PlanarArena : ArenaWorkload
{
    private readonly LSCollider2D[] _rails;
    private readonly SolidBody2D[] _players, _shots;
    private readonly Physics2DSupportHit[] _support;
    private readonly SwiftList<Physics2DHit>[] _seen;

    internal PlanarArena(GravitasWorldContext world, int count, bool objective) : base(world, count, objective)
    {
        world.Environment.Gravity = Fixed64.Zero;
        // One back rail per team and row. Top-down players have no height axis.
        _rails = new LSCollider2D[count / 8];
        for (int i = 0; i < _rails.Length; i++)
        {
            var position = new Vector2d(Fixed64.Zero, Home(i / 2 * 16 + i % 2).Y +
                (i % 2 == 0 ? -Fixed64.One : Fixed64.One));
            var rail = new LSAABBoxCollider2D(new Vector2d((Fixed64)136, Fixed64.Half)) { Layer = new PhysicsLayer(1) };
            _rails[i] = Strategy2DWorkload.Register(world, position, rail, PhysicsMobilityType.Static).Collider;
        }
        var zone = new LSAABBoxCollider2D(Zone)
        {
            IsTrigger = true, Layer = new PhysicsLayer(4),
            IgnoredCollisionLayers = PhysicsLayerMask.FromLayers(new PhysicsLayer(1), new PhysicsLayer(2))
        };
        zone.InitializeWithNoBody(new BenchmarkMatterAgent(world, Vector3d.Zero));
        _players = new SolidBody2D[count];
        _shots = new SolidBody2D[count / 2];
        _support = new Physics2DSupportHit[count];
        _seen = new SwiftList<Physics2DHit>[count];
        for (int i = 0; i < count; i++)
        {
            var shape = new LSCircleCollider2D(Fixed64.Half)
                { Material = PhysicsMaterial.Frictionless, Layer = new PhysicsLayer(Team(i)) };
            int slot = i;
            shape.OnTriggerStay += other => Occupy(slot, other.Id == zone.Id);
            _players[i] = Strategy2DWorkload.Register(world, Home(i), shape, PhysicsMobilityType.Dynamic);
            _seen[i] = new SwiftList<Physics2DHit>(8);
        }
    }

    protected override int Id(int i) => _players[i].Collider.Id;
    protected override Vector2d Position(int i) => _players[i].Position;

    protected override void Drive(int i, Fixed64 speed, Fixed64 yaw, bool spawn)
    {
        var p = _players[i];
        if (spawn)
        {
            var start = Home(i);
            p.Initialize(start);
            Require(p.Active && p.DynamicId >= 0 && Id(i) >= 0 && p.Position == start &&
                p.LinearVelocity == Vector2d.Zero && p.AngularVelocity == Fixed64.Zero, Frame, "invalid respawn");
        }
        if (p.Rotation != yaw)
            p.SetRotation(yaw);
        p.AddLinearImpulse(Vector2d.Right * (speed - p.LinearVelocity.X));
    }

    protected override void Fire(int pair, int shooter, int sign)
    {
        var start = _players[shooter].Position + Vector2d.Forward * (Fixed64)sign;
        if (_shots[pair] == null)
            _shots[pair] = CreateShot(pair, start);
        else
            _shots[pair].Initialize(start);
        _shots[pair].AddLinearImpulse(Vector2d.Forward * (ShotImpulse * (Fixed64)sign));
    }

    private SolidBody2D CreateShot(int pair, Vector2d start)
    {
        var shape = new LSCircleCollider2D(ShotRadius)
            { Material = PhysicsMaterial.Frictionless, Layer = new PhysicsLayer(2), IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(2) };
        shape.OnContactEnter += other => Contact(pair, other.Collider.Id);
        var shot = Strategy2DWorkload.Register(World, start, shape, PhysicsMobilityType.Dynamic);
        shot.Mass = ShotMass;
        shot.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
        return shot;
    }

    protected override int Sweep(int pair, int sign, PhysicsLayerMask enemies)
    {
        var origin = _shots[pair].Position;
        var end = origin + Vector2d.Forward * ((Fixed64)sign * ShotSpeed * World.DeltaTime);
        return World.Query2D.SweepCircle(origin, end, ShotRadius, enemies, out var hit) ? hit.Collider.Id : -1;
    }

    protected override int CheckShot(int pair, int sign)
    {
        var shot = _shots[pair];
        Require(shot.Active && !shot.LastContinuousCollisionToiIterationLimitReached, Frame, "invalid CCD state");
        CheckFlight(pair, sign, shot.Position);
        return shot.LastContinuousCollisionToiIterationCount;
    }

    protected override void Retire(int pair, int victim)
    {
        Retire(_shots[pair]);
        Retire(_players[victim]);

        void Retire(SolidBody2D body)
        {
            body.Deactivate();
            Require(!body.Active && body.DynamicId < 0 && body.Collider.Id < 0, Frame, "body still registered");
        }
    }

    private static Vector2d Inward(int i) => i % 2 == 0 ? Vector2d.Forward : Vector2d.Backward;

    protected override void Query(int i)
    {
        var p = _players[i];
        var probe = new Physics2DSupportQuery(p.Collider, p.Position, Fixed64.Half, Inward(i),
            Fixed64.Half, Fixed64.Half, Terrain);
        World.Query2D.QuerySupport(probe, out _support[i]);
        World.Query2D.OverlapCircleAll(p.Position, Reach, PhysicsLayerMask.FromLayer(Team(i ^ 1)), _seen[i]);
    }

    protected override int Observe(int i, Fixed64 yaw, ref ChronicleHashWriter writer)
    {
        var p = _players[i];
        Require(!p.LastContinuousCollisionToiIterationLimitReached, Frame, "player CCD limit");
        var s = _support[i];
        Require(s.IsCurrentLifetime && s.SampledFrame == Frame && s.Hit.Collider == _rails[i / 16 * 2 + i % 2] &&
            s.Hit.Normal == Inward(i), Frame, "missing rear cover");
        CheckMotion(p.IsSleeping, p.LinearVelocity.X, p.Rotation == yaw);
        writer.WriteInt32(s.Hit.Collider.Id);
        writer.WriteFixed64(s.Hit.Distance);
        writer.WriteVector2d(s.Hit.Normal);
        writer.WriteVector2d(s.Hit.Point);
        Strategy2DWorkload.WriteHits(ref writer, _seen[i]);
        return _seen[i].Count;
    }

    protected override int Occupancy(int i) =>
        PeakDynamic(World, _players[i].Collider.PartitionCoordinates, false, Frame);

    protected override int Pairs() => World.Physics2D.LastBroadPhaseCandidateCount;

    protected override int SeenId(int i, int index) => _seen[i][index].Collider.Id;
}
