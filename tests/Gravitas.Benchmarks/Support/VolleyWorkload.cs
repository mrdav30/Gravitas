using System;
using Chronicler.Hashing;
using FixedMathSharp;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed partial class VolleyWorkload
{
    internal const string Usage = "volley-2d|volley-3d control OR <128|512|1024> <sync|spread> <continuous|auto|discrete>";
    private static readonly FormationScale Scale = new(ActorsPerRegion, "shared", false, 8);
    private const int First = 27;
    private const int Period = 5;
    private const int Groups = 4;
    private readonly GravitasWorldContext _world;
    private readonly FormationWorkload _formation;
    private readonly bool _spatial;
    private readonly ContinuousCollisionMode _mode;
    private readonly int _count, _batch;
    private readonly bool[] _hit;
    private int _hits;
    private ChronicleHashWriter _order;

    private VolleyWorkload(GravitasWorldContext world, bool spatial, int count, bool spread, ContinuousCollisionMode mode)
    {
        _world = world;
        _formation = FormationWorkload.Create(world, spatial, Scale);
        world.Environment.MaxSpeed = StrategyMaxSpeed;
        _spatial = spatial;
        _mode = mode;
        _count = count;
        _batch = spread ? count / Groups : count;
        _hit = new bool[count];
        if (spatial)
        {
            _shots3D = new SolidBody[count];
            _moving3D = new SolidBody[Columns / 4];
        }
        else
        {
            _shots2D = new SolidBody2D[count];
            _moving2D = new SolidBody2D[Columns / 4];
        }
        BuildRange();
    }

    private void Hit(int slot, int target)
    {
        Require(!_hit[slot] && _targets[Column(slot)] == target, (int)_world.FrameCount, "wrong or duplicate impact");
        _hit[slot] = true;
        _order.WriteInt32(slot);
        _order.WriteInt32(target);
        _hits++;
    }

    private static int Offset(int frame) => (frame - FormationWorkload.Warmup - 1) % Scale.Cycle
        + FormationWorkload.Warmup + 1 - First;

    // Repeat the reset traversal. The formation's third traversal assumes
    // no other registered bodies, but the moving targets stay registered.
    private static int Reset => FormationWorkload.Warmup + Scale.Cycle + 1;
    private static int FormationFrame(int frame) => frame < Reset ? frame : Reset + (frame - Reset) % Scale.Cycle;

    private void Command(int frame)
    {
        _hits = 0;
        _order = new ChronicleHashWriter();
        _formation.Command(FormationFrame(frame));
        MoveTargets(frame);
        int offset = Offset(frame);
        bool launch = offset % Period == 0;
        if (offset < 0 || (!launch && offset % Period != Period - 1))
            return;
        int start = offset / Period * _batch;
        for (int slot = start; slot < Math.Min(start + _batch, _count); slot++)
        {
            if (launch)
            {
                _hit[slot] = false;
                Launch(slot, frame >= First + Scale.Cycle);
            }
            else
                Retire(slot, frame);
        }
    }

    private readonly record struct Work(ChronicleHash? Queries, ChronicleHash Order, int Live, int Hits, int Misses,
        int Iterations, int Islands, int IslandIterations);

    private Work Observe(int frame, ChronicleHash? queries)
    {
        for (int i = 0; i < Columns / 4; i++)
        {
            var target = _spatial ? _moving3D[i].Position3d.ToVector2d() : _moving2D[i].Position;
            Require(target == MovingCenter(i, frame), frame, "kinematic target missed its command");
        }

        int offset = Offset(frame);
        int start = offset / Period * _batch;
        int age = offset % Period;
        int live = offset >= 0 && start < _count && age < Period - 1 ? _batch : 0;
        int misses = 0, iterations = 0;
        Require(_world.Physics.BodyCount + _world.Physics2D.BodyCount == Scale.Count + Columns / 4 + live,
            frame, "incorrect live count");
        for (int slot = start; slot < start + live; slot++)
        {
            Vector2d p, v;
            int toi;
            if (_spatial)
            {
                var shot = _shots3D[slot];
                Require(shot.Active && shot.Position3d.Y == (Fixed64)Height && shot.LinearVelocity.Y == Fixed64.Zero
                    && !shot.LastContinuousCollisionToiIterationLimitReached,
                    frame, "invalid spatial flight or TOI limit");
                p = shot.Position3d.ToVector2d();
                v = shot.LinearVelocity.ToVector2d();
                toi = shot.LastContinuousCollisionToiIterationCount;
            }
            else
            {
                var shot = _shots2D[slot];
                Require(shot.Active && !shot.LastContinuousCollisionToiIterationLimitReached,
                    frame, "invalid planar flight or TOI limit");
                p = shot.Position;
                v = shot.LinearVelocity;
                toi = shot.LastContinuousCollisionToiIterationCount;
            }
            iterations += toi;
            int kind = Column(slot) % 4;
            bool impact = age == Period - 2;
            bool blocked = impact && kind != 3;
            if (impact && !blocked)
                misses++;
            var expected = LaunchPosition(slot);
            expected.Y = blocked ? (Fixed64)(kind == 2 ? 49 : 50) - Radius
                : (Fixed64)(StartZ + (age + 1) * Speed / FormationWorkload.Rate);
            if (blocked && p.Y > expected.Y + Fixed64.One)
                throw new InvalidOperationException($"Frame {frame}, slot {slot}, {_mode} tunneled past Z {expected.Y} to {p.Y}");
            if (p != expected || v != (blocked ? Vector2d.Zero : new Vector2d(0, Speed))
                || _hit[slot] != blocked || toi != (blocked && _mode != ContinuousCollisionMode.Discrete ? 1 : 0))
                throw new InvalidOperationException($"Frame {frame}, slot {slot}, {_mode}: expected {expected}, got {p} at {v}, enter {_hit[slot]}, TOI {toi}");
        }
        Require(!_world.Physics.LastContinuousCollisionIslandLimitReached && !_world.Physics2D.LastContinuousCollisionIslandLimitReached,
            frame, "CCD island limit");
        Require(_hits + misses == (age == Period - 2 ? live : 0), frame, "incorrect hit count");
        return new Work(queries, _order.ToHash(), live, _hits, misses, iterations,
            _spatial ? _world.Physics.LastContinuousCollisionIslandCount : _world.Physics2D.LastContinuousCollisionIslandCount,
            _spatial ? _world.Physics.LastContinuousCollisionIslandIterationCount : _world.Physics2D.LastContinuousCollisionIslandIterationCount);
    }

    // Count the most crowded voxel touched by a live shot on the observation passes.
    private int PeakOccupancy(int frame, int live)
    {
        int peak = 0;
        int start = Offset(frame) / Period * _batch;
        for (int slot = start; slot < start + live; slot++)
        {
            var cells = _spatial ? _shots3D[slot].Collider.PartitionCoordinates : _shots2D[slot].Collider.PartitionCoordinates;
            peak = Math.Max(peak, PeakDynamic(_world, cells, _spatial, frame));
        }
        return peak;
    }

    private static Work Advance(VolleyWorkload[] regions, int frame, bool sample, out FrameTiming timing)
    {
        var query = Step(regions[0]._world, regions, static (s, f) => s.Command(f),
            static s => s._formation.Query(), static (VolleyWorkload s, int f, ref ChronicleHashWriter q) =>
                s._formation.CheckQueries(f, ref q), frame, frame, sample, sample, out timing);
        return regions[0].Observe(frame, query);
    }

    internal static void Sustain(SustainedRun run, bool spatial, int count, bool automatic)
    {
        var scene = new VolleyWorkload(run.World, spatial, count, spread: false,
            mode: automatic ? ContinuousCollisionMode.Auto : ContinuousCollisionMode.Continuous);
        var regions = new[] { scene };
        for (int f = 1; f <= run.Last; f++)
        {
            var shots = Advance(regions, f, run.Measured, out var timing);
            var actors = scene._formation.Observe(f, shots.Queries, Columns / 4 + shots.Live, hash: false);
            int offset = Offset(f);
            if (offset == Period - 2)
                Require(shots.Hits == count * 3 / 4 && shots.Misses == count / 4, f, "incomplete synchronized volley");
            var work = new SustainedWork(Scale.Count, actors.Awake, FormationWorkload.Commanded(f, Scale),
                actors.Moving, actors.Partitions, actors.Pairs, shots.Queries.HasValue ? 2 : 0, shots.Queries,
                Peak: run.Detailed ? scene.PeakOccupancy(f, shots.Live) : 0, Live: shots.Live,
                Hits: shots.Hits, Toi: shots.Iterations, Islands: shots.Islands, Order: shots.Order,
                Occupants: actors.Inside, Cleared: actors.Cleared, Misses: shots.Misses,
                IslandIterations: shots.IslandIterations);
            run.Record(f, Stage(f, offset), timing, work);
        }
    }

    private static string Stage(int frame, int offset)
    {
        if (frame <= FormationWorkload.Warmup)
            return "warmup";
        int tick = Scale.Tick(frame);
        if (tick <= 0)
            return FormationFrame(frame) == Reset ? "reset" : "rest";
        if (tick == Scale.Travel + 1)
            return "brake";
        if (tick > Scale.Travel)
            return tick <= Scale.Travel + 16 ? "settle" : "quiet";
        return offset switch
        {
            0 => "spawn",
            1 or 2 => "flight",
            Period - 2 => "impact",
            Period - 1 => "retire",
            _ => "march"
        };
    }

    internal static int Verify(string[] args, bool spatial)
    {
        bool control = args.Length == 2 && args[1] == "control";
        if (!control && (args.Length != 4 || args[1] is not ("128" or "512" or "1024") ||
            args[2] is not ("sync" or "spread") || args[3] is not ("continuous" or "auto" or "discrete")))
        {
            Console.Error.WriteLine(Usage);
            return 1;
        }
        int count = control ? 0 : int.Parse(args[1]);
        bool spread = !control && args[2] == "spread";
        var mode = control ? ContinuousCollisionMode.Discrete : Enum.Parse<ContinuousCollisionMode>(args[3], true);
        string id = string.Join("-", args) + "-v1";
        int last = FormationWorkload.Warmup + 2 * Scale.Cycle;
        var timings = new FrameTiming[last];
        var frames = new Frame[last];
        try
        {
            Run(reference: true, sample: false);
            Run(reference: false, sample: false);
            Run(reference: false, sample: true);
        }
        catch (InvalidOperationException error)
        {
            Console.Error.WriteLine($"{id} failed quality check: {error.Message}");
            return 2;
        }

        Report(id, frames, timings);
        return 0;

        void Run(bool reference, bool sample)
        {
            using var world = BenchmarkEnvironment.PrepareOwnedContext();
            var scene = new VolleyWorkload(world, spatial, count, spread, mode);
            var regions = new[] { scene };
            int gen0 = 0, gen1 = 0, gen2 = 0;
            int peak = 0, hits = 0, misses = 0, flightTicks = 0;
            for (int f = 1; f <= last; f++)
            {
                if (sample && f == FormationWorkload.Warmup + 1)
                {
                    gen0 = GC.CollectionCount(0);
                    gen1 = GC.CollectionCount(1);
                    gen2 = GC.CollectionCount(2);
                }
                Work work = Advance(regions, f, sample, out var timing);
                peak = Math.Max(peak, work.Live);
                hits += work.Hits;
                misses += work.Misses;
                flightTicks += work.Live;
                if (f == last - Scale.Cycle || f == last)
                {
                    Require(peak == (spread ? count / 4 : count) && hits == 3 * count / 4 &&
                        misses == count / 4 && flightTicks == 4 * count, f, "incomplete volley");
                    peak = hits = misses = flightTicks = 0;
                }

                // Full spatial hashing probes every collider pair. Keep it off the timed path.
                if (!sample || f == last)
                {
                    var actors = scene._formation.Observe(f, work.Queries, Columns / 4 + work.Live);
                    var row = new Frame(actors, work, scene.PeakOccupancy(f, work.Live));
                    if (reference)
                        frames[f - 1] = row;
                    else
                        Require(frames[f - 1] == row, f, "formation or volley replay diverged");
                }
                if (sample)
                {
                    timings[f - 1] = timing;
                    Require(frames[f - 1].Shots == work, f, "measured volley work or order diverged");
                }
                else if (reference && (f == FormationWorkload.Warmup || f == last - Scale.Cycle || f == last))
                {
                    long retained = GC.GetTotalMemory(forceFullCollection: true);
                    GC.KeepAlive(scene);
                    Console.WriteLine($"Untimed live managed heap frame {f}: {retained} bytes");
                }
            }
            if (sample)
                Console.WriteLine($"Collections after warmup (gen0/1/2) {GC.CollectionCount(0) - gen0}/" +
                    $"{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}");
        }
    }
}
