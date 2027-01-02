using System;
using System.Diagnostics;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using GridForge.Configuration;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

/// <summary>
/// A 32 Hz scripted fight. Both armies press toward the same line. The fourth
/// defending rank fires through its allies while the first ranks exchange blows.
/// Slot order is host order and survives the retirement of a registration.
/// </summary>
internal sealed class BattleWorkload
{
    internal const string Usage = "battle-2d|battle-3d 128|256|512|1024|2048 open|deep|choke|packed march|melee|fire|reuse|fresh|half|track off|digest";
    private const int Warmup = FormationWorkload.Warmup;
    private const int Clash = 9, Launch = 20, Impact = 21, LastStrike = 22, Death = 23, Refill = 24, Home = 32;
    private const int Health = 5;
    private const int DigestInterval = 8;
    private readonly GravitasWorldContext _world;
    private readonly int _count, _half, _width;
    private readonly string _mode;
    private readonly bool _digest, _packed, _choke;
    private long[] _hashTicks;
    private int _hashCount;
    private static readonly PhysicsLayerMask IgnoreAllies = PhysicsLayerMask.FromLayers(new PhysicsLayer(2), new PhysicsLayer(3));
    private readonly SolidBody[] _spatial;
    private readonly SolidBody2D[] _planar;
    private readonly LSCollider _floor;
    private readonly int[] _health, _generation, _pending;
    private readonly Vector2d[] _previous;
    private readonly bool[] _contacts;
    private int _tick, _live, _hits, _retired, _replaced, _strikes, _queries, _toi;
    private ChronicleHashWriter _events;
    private int IslandIterations => _world.Physics.LastContinuousCollisionIslandIterationCount
        + _world.Physics2D.LastContinuousCollisionIslandIterationCount;

    private bool Firing => _mode is not ("march" or "melee");
    private bool Replacing => Firing && _mode != "fire";
    private int Shots => _mode == "half" ? _width / 2 : _width;
    private bool DigestDue => _tick > 0 && _tick % DigestInterval == 0;

    internal static void Sustain(SustainedRun run, string[] args)
    {
        var scene = new BattleWorkload(run.World, args[2] == "battle-3d",
            int.Parse(args[3], System.Globalization.CultureInfo.InvariantCulture), args[4], args[5], args[6] == "digest");
        if (scene._digest && run.Measured && !run.Rehearsing)
            scene._hashTicks = new long[(run.Last - Warmup) / DigestInterval];
        var regions = new[] { scene };
        for (int frame = 1; frame <= run.Last; frame++)
        {
            int tick = frame <= Warmup ? 0 : 1 + (frame - Warmup - 1) % 64;
            var observation = Step(run.World, regions, static (s, t) => s.Command(t), static s => s.Resolve(),
                static (BattleWorkload s, int f, ref ChronicleHashWriter writer) => s.WriteRoster(ref writer),
                frame, tick, run.Measured, true, out var timing, true);
            run.Record(frame, scene.Stage(), timing, scene.Observe(frame, observation, run.Detailed));
        }
        if (scene._hashTicks is { } ticks)
        {
            Require(scene._hashCount == ticks.Length, run.Last, "missing scheduled digest");
            if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
                for (int i = 0; i < ticks.Length; i++)
                    Console.WriteLine(FormattableString.Invariant(
                        $"digest,{Warmup + (i + 1) * DigestInterval},{Milliseconds(ticks[i]):F6}"));
            Array.Sort(ticks);
            Console.WriteLine(FormattableString.Invariant(
                $"Scheduled digest {ticks.Length} samples p50 {Milliseconds(NearestRank(ticks, 50)):F3} ms max {Milliseconds(ticks[^1]):F3} ms"));
        }
    }

    private BattleWorkload(GravitasWorldContext world, bool spatial, int count, string layout, string mode, bool digest)
    {
        _world = world;
        _count = count;
        _half = count / 2;
        _packed = layout == "packed";
        _choke = layout == "choke";
        _width = count / (layout is "deep" or "choke" ? 16 : 8);
        _mode = mode;
        _digest = digest;
        _health = new int[count];
        _pending = new int[count];
        _generation = new int[count];
        _previous = new Vector2d[count];
        _contacts = new bool[_width];
        Configure(world, 32);
        // As in the arena, allow the island to process every synchronized shot.
        world.Settings.ContinuousCollisionMaxToiIterations = count / 2;
        world.Environment.MaxSpeed = (Fixed64)128;
        world.Environment.DampingFactor = world.Environment.AirDensity = Fixed64.Zero;
        world.Environment.Gravity = spatial ? Fixed64.FromFraction(49, 5) : Fixed64.Zero;
        world.Settings.RuntimeMode = spatial ? PhysicsRuntimeMode.ThreeD : PhysicsRuntimeMode.TwoD;
        int extent = _width + 8;
        Require(world.World.TryAddGrid(new GridConfiguration(
            new Vector3d(-extent, spatial ? -4 : 0, -16), new Vector3d(extent, spatial ? 8 : 0, 16)), out _),
            0, "battle grid unavailable");
        if (spatial)
        {
            _spatial = new SolidBody[count + _width];
            _floor = Strategy3DWorkload.Box(world, new Vector3d(0, -1, 0), new Vector3d(2 * extent - 4, 2, 30), 1);
        }
        else
            _planar = new SolidBody2D[count + _width];

        if (_choke)
        {
            var edge = Slot(_width - 1, Clash).X + (Fixed64)2;
            Gate(-edge);
            Gate(edge);
        }

        for (int i = 0; i < count; i++)
        {
            _health[i] = Health;
            Spawn(i, _previous[i] = Slot(i, 0));
            if (spatial) _spatial[i].Sleep();
            else _planar[i].Sleep();
        }
    }

    private void Gate(Fixed64 x)
    {
        if (_spatial == null)
            Strategy2DWorkload.Register(_world, new Vector2d(x, Fixed64.Zero),
                new LSAABBoxCollider2D(new Vector2d(1, 4)) { Layer = new PhysicsLayer(1) }, PhysicsMobilityType.Static);
        else
            Strategy3DWorkload.Box(_world, new Vector3d(x, Fixed64.One, Fixed64.Zero), new Vector3d(1, 2, 4), 1);
    }

    private Vector2d Position(int i) => _spatial == null ? _planar[i].Position : _spatial[i].Position3d.ToVector2d();
    private int Id(int i) => _spatial == null ? _planar[i].Collider.Id : _spatial[i].Collider.Id;
    private bool Dead(int i) => _health[i] == 0 && Replacing;

    // Four files at 1.25 pitch followed by a two-unit gap to the next group.
    // Leave one clear firing lane per group. Compress ranks only along travel.
    private Vector2d Slot(int i, int advance)
    {
        int file = i % _width;
        int rank = i % _half / _width;
        var x = Fixed64.FromFraction(10 * file + 6 * (file / 4) + 8 - 23 * (_width / 4), 8);
        var z = Fixed64.FromFraction(2 * rank + 1, 2);
        if (_choke && advance < 4)
            x += Fixed64.FromFraction((file < _width / 2 ? -1 : 1) * (4 - advance), 2);
        if (!_packed)
            z += Fixed64.FromFraction(rank, 16);
        if (advance == Clash)
            z -= Fixed64.FromFraction((_packed ? rank : 0) + 2, 128);
        else
            z += Fixed64.Quarter + Fixed64.FromFraction((8 - advance) * (32 + rank), 64);
        return new Vector2d(x, i < _half ? -z : z);
    }

    private void Spawn(int i, Vector2d p)
    {
        if (i >= _count || _mode != "fresh")
        {
            if (_planar?[i] != null)
            {
                _planar[i].Initialize(p);
                return;
            }
            if (_spatial?[i] != null)
            {
                _spatial[i].Initialize(p.ToVector3d(Fixed64.Half), FixedQuaternion.Identity);
                return;
            }
        }
        Create(i, p);
    }

    // Only new registrations need a listener closure.
    private void Create(int i, Vector2d p)
    {
        bool shot = i >= _count;
        var layer = new PhysicsLayer(shot ? 3 : i < _half ? 0 : 2);
        var radius = shot ? Fixed64.FromFraction(1, 8) : Fixed64.Half;
        if (_spatial == null)
        {
            var shape = new LSCircleCollider2D(radius) { Layer = layer, Material = PhysicsMaterial.Frictionless };
            if (shot) shape.IgnoredCollisionLayers = IgnoreAllies;
            if (i < _width) shape.OnContact += other => Contact(i, other.Collider.Id);
            var body = _planar[i] = Strategy2DWorkload.Register(_world, p, shape, PhysicsMobilityType.Dynamic);
            if (shot)
            {
                body.Mass = Fixed64.FromFraction(1, 64);
                body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            }
        }
        else
        {
            var start = p.ToVector3d(Fixed64.Half);
            var shape = new LSSphereCollider(ColliderShapeDefinition.Sphere(radius, PhysicsMaterial.Frictionless)) { Layer = layer };
            if (shot) shape.IgnoredCollisionLayers = IgnoreAllies;
            if (i < _width) shape.OnContact += other => Contact(i, other.Collider.Id);
            var body = _spatial[i] = Strategy3DWorkload.Register(_world, start, shape, PhysicsMobilityType.Dynamic);
            if (shot)
            {
                body.Mass = Fixed64.FromFraction(1, 64);
                body.GravityScale = Fixed64.Zero;
                body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
            }
        }
    }

    private void Contact(int i, int other)
    {
        if (other != Id(_half + i))
            return;
        Require(!_contacts[i], _tick, "duplicate contact");
        _contacts[i] = true;
        _events.WriteInt32(i);
    }

    private void Retire(int i)
    {
        if (_spatial == null) _planar[i].Deactivate();
        else _spatial[i].Deactivate();
        Require(Id(i) < 0, _tick, "registration survived retirement");
    }

    private void Command(int tick)
    {
        _tick = tick;
        _events = new ChronicleHashWriter();
        Array.Clear(_contacts);
        _hits = _retired = _replaced = _strikes = _queries = _toi = 0;
        if (tick is 0 or > Home + 1)
            return;

        if (Firing && tick == LastStrike)
        {
            for (int i = _count; i < _count + _live; i++)
                Retire(i);
            _live = 0;
        }

        int advance = tick <= Refill ? Math.Min(tick, Clash) : Math.Max(0, Home - tick);
        if (_mode == "march") advance = Math.Min(advance, Clash - 1);
        for (int i = 0; i < _count; i++)
        {
            if (tick == 1) _health[i] = Health;
            if (Dead(i))
            {
                Require(tick == Refill, tick, "unexpected missing actor");
                Require(_pending[i] == 0, tick, "stale damage at replacement");
                Spawn(i, _previous[i] = new Vector2d(Slot(i, Clash).X, Fixed64.FromFraction(-17, 32)));
                _generation[i]++;
                _health[i] = Health;
                _replaced++;
            }
            Require(_pending[i] <= _health[i], tick, "excess damage");
            _health[i] -= _pending[i];
            _pending[i] = 0;
            if (Dead(i))
            {
                Require(tick == Death && i < _width, tick, "unexpected casualty");
                Retire(i);
                _retired++;
                continue;
            }
            var velocity = (Slot(i, advance) - Position(i)) * (Fixed64)32;
            if (_spatial == null)
                _planar[i].AddLinearImpulse(velocity - _planar[i].LinearVelocity);
            else
                _spatial[i].AddLinearImpulse((velocity - _spatial[i].LinearVelocity.ToVector2d()).ToVector3d(Fixed64.Zero));
        }
        if (Firing && tick == Launch)
            Fire();
    }

    private static bool Aimed(int file) => file % 4 != 3;

    private void Fire()
    {
        for (int file = 0; file < Shots; file++)
        {
            int i = _count + file;
            var start = Position(_half + 3 * _width + file);
            if (!Aimed(file)) start += Vector2d.Right;
            Spawn(i, start);
            // Mass 1/64, speed 96. Three units per step under the shared speed cap.
            var impulse = Fixed64.FromFraction(-96, 64);
            if (_spatial == null) _planar[i].AddLinearImpulse(Vector2d.Forward * impulse);
            else _spatial[i].AddLinearImpulse(Vector3d.Forward * impulse);
            _live++;
        }
    }

    private void Resolve()
    {
        if (_tick is >= 10 and <= LastStrike && _mode != "march")
        {
            bool attack = (_tick - 10) % 4 == 0;
            if (attack || _mode == "track")
                Sense(attack);
        }

        if (_world.Physics.LastContinuousCollisionIslandLimitReached || _world.Physics2D.LastContinuousCollisionIslandLimitReached)
            throw new InvalidOperationException($"Frame {_world.FrameCount}: CCD island limit after {IslandIterations} handoffs");
        if (_live != 0 && _tick == Impact)
            ResolveShots();
        if (_digest && DigestDue)
        {
            long start = Stopwatch.GetTimestamp();
            var writer = new ChronicleHashWriter();
            WriteRoster(ref writer);
            var physics = _world.ComputeReplayHash();
            writer.WriteUInt64(physics.Low);
            writer.WriteUInt64(physics.High);
            var scheduled = writer.ToHash();
            if (_hashTicks != null)
                _hashTicks[_hashCount++] = Stopwatch.GetTimestamp() - start;
            _events.WriteUInt64(scheduled.Low);
            _events.WriteUInt64(scheduled.High);
        }
    }

    private void Sense(bool attack)
    {
        for (int i = 0; i < _count; i++)
        {
            var mask = PhysicsLayerMask.FromLayer(i < _half ? 2 : 0);
            int target = i < _half ? i + _half : i - _half;
            int id;
            if (_spatial == null)
                id = _world.Query2D.OverlapCircle(Position(i), Fixed64.FromFraction(3, 4), mask, out var hit) ? hit.Collider.Id : -1;
            else
                id = _world.Query3D.OverlapCircle(_spatial[i].Position3d, Fixed64.FromFraction(3, 4), out var hit, mask) ? hit.Collider.Id : -1;
            _queries++;
            Require(id == (i % _half < _width ? Id(target) : -1), _tick, "wrong strike target");
            if (id < 0) continue;
            _events.WriteInt32(i);
            _events.WriteInt32(target);
            if (!attack) continue;
            _pending[target]++;
            _strikes++;
        }
    }

    private void ResolveShots()
    {
        for (int file = 0; file < _live; file++)
        {
            int i = _count + file;
            int iterations = _spatial == null ? _planar[i].LastContinuousCollisionToiIterationCount
                : _spatial[i].LastContinuousCollisionToiIterationCount;
            _toi += iterations;
            Require(iterations == (Aimed(file) ? 1 : 0), _tick, "unexpected projectile impact");
            if (iterations == 0) continue;
            var separation = Position(i) - Position(file);
            Require(separation.X.Abs() < Fixed64.FromFraction(1, 32)
                && (separation.Y - Fixed64.FromFraction(5, 8)).Abs() < Fixed64.FromFraction(1, 32)
                && Position(file).Y < -Fixed64.Half, _tick, "wrong receiver or missing recoil");
            _events.WriteInt32(file);
            _pending[file]++;
            _hits++;
        }
    }

    private void WriteRoster(ref ChronicleHashWriter writer)
    {
        writer.WriteInt32(_tick);
        writer.WriteInt32(_live);
        for (int i = 0; i < _count; i++)
        {
            writer.WriteInt32(_generation[i]);
            writer.WriteInt32(_health[i]);
            writer.WriteInt32(_pending[i]);
        }
    }

    private SustainedWork Observe(int frame, ChronicleHash? roster, bool detailed)
    {
        int awake = 0, moving = 0, contacts = 0;
        for (int i = 0; i < _count + _live; i++)
        {
            if (i < _count && Dead(i)) continue;
            var p = Position(i);
            bool limit = _spatial == null ? _planar[i].LastContinuousCollisionToiIterationLimitReached
                : _spatial[i].LastContinuousCollisionToiIterationLimitReached;
            Require(!limit, frame, "CCD body limit");
            if (i >= _count)
            {
                if (_tick == Launch || !Aimed(i - _count))
                {
                    var expected = Slot(_half + 3 * _width + i - _count, Clash).Y - (Fixed64)(_tick == Launch ? 3 : 6);
                    Require((p.Y - expected).Abs() < Fixed64.FromFraction(1, 8), frame, "clipped or blocked flight");
                }
                continue;
            }
            if (_spatial == null ? !_planar[i].IsSleeping : !_spatial[i].IsSleeping) awake++;
            if (_previous[i] != p) moving++;
            if (_tick < Clash || _tick > Refill || _mode == "march")
            {
                int advance = _tick <= Refill ? Math.Min(_tick, Clash - 1) : Math.Max(0, Home - _tick);
                Require(p == Slot(i, advance), frame, "missed approach or withdrawal");
            }
            if (_tick is >= Clash and <= Refill && _mode != "march")
            {
                Require((p - Slot(i, Clash)).Magnitude <= Fixed64.FromFraction(1, 8), frame, "left formation");
                if (i < _width)
                    Require(Position(_half + i).Y - p.Y >= Fixed64.FromFraction(15, 16), frame, "front penetration");
                if (i % _half >= _width && !Dead(i - _width))
                    Require((Position(i - _width).Y - p.Y).Abs() >= Fixed64.FromFraction(15, 16), frame, "rank penetration");
            }
            _previous[i] = p;
            if (i < _width && _contacts[i]) contacts++;
            if (_spatial != null)
            {
                var pos = _spatial[i].Position3d;
                Require((pos.Y - Fixed64.Half).Abs() < Fixed64.FromFraction(1, 16), frame, "lost ground height");
                if (detailed)
                {
                    var probe = new Physics3DSupportQuery(_spatial[i].Collider, pos, Fixed64.Half,
                        Vector3d.Up, Fixed64.Quarter, Fixed64.Half, PhysicsLayerMask.FromLayer(1));
                    _world.Query3D.QuerySupport(probe, out var support);
                    Require(support.IsCurrentLifetime && support.SampledFrame == frame && support.Hit.Collider == _floor,
                        frame, "lost floor");
                }
            }
        }
        int casualties = 3 * Shots / 4;
        Require(_retired == (Replacing && _tick == Death ? casualties : 0) &&
            _replaced == (Replacing && _tick == Refill ? casualties : 0), frame, "wrong replacement count");
        if (_tick is Clash or Refill)
            Require(contacts == (_mode == "march" ? 0 : _width), frame, "incomplete clash or refill");
        Require(_tick != 64 || awake + moving == 0, frame, "failed to return to idle");
        int registered = _count - _retired;
        Require(_world.Physics.BodyCount + _world.Physics2D.BodyCount == registered + _live, frame, "wrong population");
        return new SustainedWork(registered, awake, _tick is > 0 and <= Home + 1 ? registered : 0, moving,
            _world.Collisions.ActivePartitionCount + _world.Collisions2D.ActivePartitionCount,
            contacts, _queries, roster, Live: _live, Hits: _hits, Toi: _toi, Order: _events.ToHash(),
            Seen: _strikes, Occupants: contacts * 2, Replaced: _replaced, Cleared: _retired,
            Misses: _tick == Impact ? _live - _hits : 0, IslandIterations: IslandIterations,
            Islands: _world.Physics.LastContinuousCollisionIslandCount + _world.Physics2D.LastContinuousCollisionIslandCount);
    }

    private string Stage() => _tick switch
    {
        < Clash => "approach",
        Clash => "clash",
        Launch when Firing => "launch",
        Impact when Firing => "impact",
        Death when Replacing => "retire",
        Refill when Replacing => "refill",
        <= Refill => _strikes > 0 ? "strike" : _queries > 0 ? "sense" : "hold",
        <= Home => "withdraw",
        <= Home + 16 => "settle",
        _ => "idle"
    };
}
