using System;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Topology;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal abstract partial class ArenaWorkload
{
    internal const string Usage = "arena-3d|arena-2d <16|32|64|128> <dispersed|objective>";
    private const int MaxPlayers = 128;
    private const int Rate = 60, Warmup = 8, Last = Warmup + 2 * Rate;
    private const int Launch = 14, Impact = Launch + 1, Death = Impact + 1, Respawn = Death + 10;
    private const int Stagger = 4;
    protected static readonly Vector2d Zone = new(Fixed64.FromFraction(63, 4), (Fixed64)16);
    protected static readonly PhysicsLayerMask Terrain = PhysicsLayerMask.FromLayer(1);
    protected static readonly Fixed64 Reach = Fixed64.FromFraction(17, 4);
    protected static readonly Fixed64 ShotRadius = Fixed64.FromFraction(1, 8);
    protected static readonly Fixed64 ShotMass = Fixed64.FromFraction(1, 64);
    protected static readonly Fixed64 ShotSpeed = (Fixed64)120;
    protected static readonly Fixed64 ShotImpulse = ShotMass * ShotSpeed;
    protected readonly GravitasWorldContext World;
    protected int Frame { get; private set; }
    private readonly int _count, _pitch, _depth;
    private readonly int[] _targets, _occupiedFrame;
    private readonly bool[] _contacts;
    private ChronicleHashWriter _order;
    private bool _checkMembership;
    private int _seenCount, _occupants, _awake, _moving;
    private int _phase, _shooter, _hitCount, _enters, _commands;
    private int _waves = 1;
    private Fixed64 _offset;

    protected ArenaWorkload(GravitasWorldContext world, int count, bool objective)
    {
        World = world;
        _count = count;
        _pitch = objective ? 2 : 16;
        _depth = objective ? 8 : 16;
        _occupiedFrame = new int[count];
        _targets = new int[count / 2];
        _contacts = new bool[count / 2];
    }

    // Eight duels per row. Even and odd slots start four units apart.
    protected static int Team(int i) => i % 2 == 0 ? 0 : 3;
    protected Vector2d Home(int i) => new((Fixed64)((i / 2 % 8 * 2 - 7) * _pitch / 2) + _offset,
        (Fixed64)((i / 16 * 2 + 1 - _count / 16) * _depth / 2 + (i % 2 == 0 ? -2 : 2)));
    // Delay the entire duel, including retirement and return. Without shots
    // the roster stays intact but both teams still turn to aim on cue.
    private int ShotPhase(int pair) => _waves switch
    {
        0 => -1,
        Stagger => _phase - pair % Stagger,
        _ => _phase
    };

    private bool Alive(int i) => ShotPhase(i / 2) is < Death or >= Respawn || i % 2 == _shooter;
    private int Victim(int pair) => 2 * pair + (1 - _shooter);
    private int Sign => _shooter == 0 ? 1 : -1;
    private Fixed64 Yaw(int i) => (_waves == 0 ? _phase : ShotPhase(i / 2)) is Launch or Impact
        ? (i % 2 == 0 ? Fixed64.Zero : -Fixed64.Pi)
        : (_phase < 30 ? -Fixed64.Pi : Fixed64.Pi) * Fixed64.Half;

    protected abstract int Id(int i);
    protected abstract Vector2d Position(int i);
    protected abstract void Drive(int i, Fixed64 speed, Fixed64 yaw, bool spawn);
    protected abstract void Fire(int pair, int shooter, int sign);
    protected abstract void Retire(int pair, int victim);
    protected abstract void Query(int i);
    protected abstract int Observe(int i, Fixed64 yaw, ref ChronicleHashWriter writer);
    protected abstract int SeenId(int i, int index);
    protected abstract int Sweep(int pair, int sign, PhysicsLayerMask enemies);
    protected abstract int Occupancy(int i);
    protected abstract int Pairs();
    protected abstract int CheckShot(int pair, int sign);

    private void Command(int frame)
    {
        Frame = frame;
        // The short run stops after the first two rounds. Sustained play
        // adds a third second at rest before each new pair of rounds.
        int elapsed = frame - Warmup - 1;
        int tick = elapsed < 0 ? Rate + elapsed : elapsed % (3 * Rate);
        _shooter = tick >= Rate ? 1 : 0;
        _phase = tick - _shooter * Rate;
        _commands = _hitCount = _enters = _occupants = 0;
        _order = new ChronicleHashWriter();
        if (_phase > Rate)
            return; // Brake once on entry, then send no commands.

        if (_phase >= Death && _phase < Death + _waves)
            for (int pair = 0; pair < _targets.Length; pair++)
            {
                if (ShotPhase(pair) != Death)
                    continue;
                Require(_targets[pair] == Id(Victim(pair)), frame, "death without hit");
                _order.WriteInt32(Death);
                _order.WriteInt32(Victim(pair));
                _order.WriteInt32(_targets[pair]);
                Retire(pair, Victim(pair));
            }

        var speed = _phase == Rate ? Fixed64.Zero : (Fixed64)(_phase % 30 < 4 ? 9 : 3);
        if (_phase >= 30)
            speed = -speed;
        for (int i = 0; i < _count; i++)
            if (Alive(i))
            {
                bool spawn = ShotPhase(i / 2) == Respawn && i % 2 != _shooter;
                Drive(i, speed, Yaw(i), spawn);
                if (spawn)
                {
                    _order.WriteInt32(Respawn);
                    _order.WriteInt32(i);
                    _order.WriteInt32(Id(i));
                }
                _commands++;
            }

        if (_waves > 0 && _phase >= Launch && _phase < Impact + _waves)
            ProcessShots();

        _offset += speed * World.DeltaTime;
    }

    private void ProcessShots()
    {
        for (int pair = 0; pair < _targets.Length; pair++)
        {
            if (ShotPhase(pair) != Launch)
                continue;
            _contacts[pair] = false;
            Fire(pair, 2 * pair + _shooter, Sign);
        }

        // Sample the committed opponent poses before the step. Contact enter
        // alone misses glancing shots that separate before pair processing.
        for (int pair = 0; pair < _targets.Length; pair++)
        {
            int phase = ShotPhase(pair);
            if (phase is not (Launch or Impact))
                continue;
            var target = Sweep(pair, Sign, PhysicsLayerMask.FromLayer(Team(Victim(pair))));
            _targets[pair] = target;
            Require(target == (phase == Impact ? Id(Victim(pair)) : -1), Frame, "wrong shot target");
            if (target >= 0)
            {
                _order.WriteInt32(Impact);
                _order.WriteInt32(pair);
                _order.WriteInt32(target);
                _hitCount++;
            }
        }
    }

    protected void Occupy(int slot, bool correctZone)
    {
        Require(correctZone && Alive(slot) && _occupiedFrame[slot] != Frame, Frame, "invalid zone event");
        _occupiedFrame[slot] = Frame;
        _occupants++;
        _order.WriteInt32(1); // Zone stay
        _order.WriteInt32(slot);
        _order.WriteInt32(Id(slot));
    }

    protected void CheckMotion(bool sleeping, Fixed64 velocity, bool facing)
    {
        Require(facing, Frame, "incorrect facing");
        if (!sleeping)
            _awake++;
        if (velocity != Fixed64.Zero)
            _moving++;
    }

    protected void Contact(int pair, int target)
    {
        Require(ShotPhase(pair) == Impact && !_contacts[pair] && target == _targets[pair], Frame, "wrong or duplicate impact");
        _contacts[pair] = true;
        _enters++;
        _order.WriteInt32(2); // Contact enter
        _order.WriteInt32(pair);
        _order.WriteInt32(target);
    }

    protected void CheckFlight(int pair, int sign, Vector2d position)
    {
        var target = Home(Victim(pair));
        var gap = (target.Y - position.Y) * (Fixed64)sign;
        var separation = (Position(Victim(pair)) - position).Magnitude;
        Require(gap > Fixed64.Zero && (ShotPhase(pair) == Launch
            ? (gap - Fixed64.One).Abs() < Fixed64.FromFraction(1, 100) && (target.X - position.X).Abs() < Fixed64.Quarter
            : separation >= Fixed64.Half && separation < Fixed64.Half + Fixed64.Quarter),
            Frame, "projectile left its lane or crossed the target");
    }

    private void Queries()
    {
        for (int i = 0; i < _count; i++)
            if (Alive(i))
                Query(i);
    }


    private void CheckQueries(ref ChronicleHashWriter writer)
    {
        _seenCount = _moving = _awake = 0;
        for (int i = 0; i < _count; i++)
        {
            if (!Alive(i))
                continue;
            var position = Position(i);
            // The route never approaches a zone corner. Only X can cross a face.
            bool inside = position.Y.Abs() < Zone.Y * Fixed64.Half &&
                position.X.Abs() < Zone.X * Fixed64.Half + Fixed64.Half;
            Require(inside == (_occupiedFrame[i] == Frame), Frame, "capture zone membership changed");
            var error = position - Home(i);
            if (ShotPhase(i / 2) == Impact && i % 2 != _shooter)
                Require(error.Y * (Fixed64)Sign > Fixed64.Zero, Frame, "missing impact recoil");
            Require(error.X.Abs() < Fixed64.FromFraction(1, 32) && error.Y.Abs() < Fixed64.FromFraction(1, 16),
                Frame, "player left the commanded route");
            writer.WriteInt32(i);
            int count = Observe(i, Yaw(i), ref writer);
            _seenCount += count;
            if (!_checkMembership)
                continue;

            // Opponents in the same and adjacent files are within reach at the
            // objective, including the facing row behind the player.
            int expected = 0;
            for (int j = 1 - i % 2; j < _count; j += 2)
            {
                if (!Alive(j) || (Home(i) - Home(j)).MagnitudeSquared > (Reach + Fixed64.Half) * (Reach + Fixed64.Half))
                    continue;
                bool found = false;
                for (int k = 0; k < count; k++)
                    found |= SeenId(i, k) == Id(j);
                Require(found, Frame, "sensor missed a live opponent");
                expected++;
            }
            Require(count == expected, Frame, "unexpected or duplicate sensor hit");
        }
    }

    internal static int Verify(string[] args, bool spatial)
    {
        if (args.Length != 3 || args[1] is not ("16" or "32" or "64" or "128") ||
            args[2] is not ("dispersed" or "objective"))
        {
            Console.Error.WriteLine(Usage);
            return 1;
        }
        int count = int.Parse(args[1]);
        string id = string.Join("-", args) + "-v1";
        var frames = new Row[Last];
        var timings = new FrameTiming[Last];
        try
        {
            for (int pass = 0; pass < 3; pass++)
            {
                using var world = BenchmarkEnvironment.PrepareOwnedContext();
                var scene = Create(world, spatial, count, args[2] == "objective");
                scene.Run(pass, frames, timings);
            }
        }
        catch (InvalidOperationException error)
        {
            Console.Error.WriteLine($"{id} failed quality check: {error.Message}");
            return 2;
        }
        Report(id, frames, timings);
        return 0;
    }

    private static ArenaWorkload Create(GravitasWorldContext world, bool spatial, int count, bool objective)
    {
        Configure(world, Rate);
        // The handoff queue shares the TOI budget across all receivers.
        world.Settings.ContinuousCollisionMaxToiIterations = MaxPlayers / 2;
        world.Environment.MaxSpeed = StrategyMaxSpeed;
        world.Environment.DampingFactor = Fixed64.Zero;
        world.Environment.AirDensity = Fixed64.Zero;
        world.Settings.RuntimeMode = spatial ? PhysicsRuntimeMode.ThreeD : PhysicsRuntimeMode.TwoD;
        Require(world.World.TryAddGrid(new GridConfiguration(
            new Vector3d(-72, spatial ? -4 : 0, -72), new Vector3d(72, spatial ? 8 : 0, 72),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)8, spatial ? (Fixed64)4 : Fixed64.One, (Fixed64)8)), out _),
            0, "unable to create the arena grid");
        return spatial ? new SpatialArena(world, count, objective) : new PlanarArena(world, count, objective);
    }
}
