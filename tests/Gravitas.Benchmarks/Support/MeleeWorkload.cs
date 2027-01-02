using System;
using System.Linq;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Queries;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Topology;
using SwiftCollections;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

// Two equal teams, registered in rank order from the front outwards.
// Steering asks for a slightly compressed formation. Only physics can
// stop the two sides and determine their committed attack positions.
internal sealed partial class MeleeWorkload
{
    internal const string Usage = "melee-2d|melee-3d 128|256|512|1024 shared|split|narrow sync|spread|track";
    private const int Rate = FormationWorkload.Rate;
    private const int Warmup = FormationWorkload.Warmup;
    private const int Impact = Warmup + 9;
    private const int Hold = Impact + 16;
    private const int Return = Hold + 8;
    private const int Last = Return + 24;
    private readonly GravitasWorldContext _world;
    private readonly int _count, _width, _files, _queryFiles;
    private readonly string _attacks;
    private readonly SolidBody2D[] _planar;
    private readonly SolidBody[] _spatial;
    private readonly LSCollider _floor;

    private MeleeWorkload(GravitasWorldContext world, int count, string layout, string attacks, bool spatial)
    {
        _world = world;
        _count = count;
        _width = count / (layout == "narrow" ? 8 : 4);
        _queryFiles = layout == "split" ? _width / 4 : _width;
        _files = layout switch
        {
            "files-1" => 1,
            "files-2" => 2,
            "files-4" => 4,
            "files-8" => 8,
            _ => _queryFiles
        };
        _attacks = attacks;
        _parents = new int[count];
        _engaged = new bool[count];
        _previous = new Vector2d[count];
        _ranges = new PhysicsQueryHitRange[count];
        _targets = new int[count];
        Configure(world, Rate);
        world.Environment.MaxSpeed = (Fixed64)32;
        world.Environment.DampingFactor = Fixed64.Zero;
        world.Environment.AirDensity = Fixed64.Zero;
        world.Environment.Gravity = spatial ? Fixed64.FromFraction(49, 5) : Fixed64.Zero;
        world.Settings.RuntimeMode = spatial ? PhysicsRuntimeMode.ThreeD : PhysicsRuntimeMode.TwoD;
        int half = count / 8 + 40;
        Require(world.World.TryAddGrid(new GridConfiguration(
            new Vector3d(-half, spatial ? -4 : 0, -16), new Vector3d(half, spatial ? 8 : 0, 16),
            topologyMetrics: GridTopologyMetrics.Rectangular((Fixed64)8, spatial ? (Fixed64)4 : Fixed64.One, (Fixed64)8)), out _),
            0, "unable to create the encounter grid");
        if (spatial)
        {
            _floor = Strategy3DWorkload.Box(world, new Vector3d(0, -1, 0), new Vector3d(2 * half - 4, 2, 28), layer: 1);
            _spatial = new SolidBody[count];
            _requests3D = new PhysicsOverlapCircle3DRequest[count];
            _hits3D = new SwiftList<Physics3DHit>(4 * count);
        }
        else
        {
            _planar = new SolidBody2D[count];
            _requests2D = new PhysicsOverlapCircle2DRequest[count];
            _hits2D = new SwiftList<Physics2DHit>(4 * count);
        }
        for (int i = 0; i < count; i++)
        {
            var start = _previous[i] = Slot(i, 0);
            var layer = new PhysicsLayer(i < count / 2 ? 0 : 2);
            if (spatial)
            {
                var actor = _spatial[i] = Strategy3DWorkload.Sphere(world, start.ToVector3d(Fixed64.Half), Fixed64.Half);
                actor.Collider.Layer = layer;
                Require(actor.DynamicId == i, 0, "unexpected spatial body order");
                actor.Sleep();
            }
            else
            {
                var actor = _planar[i] = Strategy2DWorkload.Register(world, start,
                    new LSCircleCollider2D(Fixed64.Half) { Layer = layer, Material = PhysicsMaterial.Frictionless },
                    PhysicsMobilityType.Dynamic);
                Require(actor.DynamicId == i, 0, "unexpected planar body order");
                actor.Sleep();
            }
        }
    }

    private int Rank(int slot) => slot % (_count / 2) / _width;

    private Vector2d Slot(int slot, int advance)
    {
        int column = slot % _width;
        // A 1/16 gap breaks lateral contact but keeps adjacent enemies in reach.
        // The split control instead translates strips by whole voxels.
        int strip = 2 * (column / _files) + 1 - _width / _files;
        var shift = _files == _queryFiles ? (Fixed64)(8 * strip) : Fixed64.FromFraction(strip, 32);
        var x = Fixed64.FromFraction(2 * column + 1 - _width, 2);
        var z = Fixed64.FromFraction(2 * Rank(slot) + 1, 2);
        // Close pitch from 1 + 8/512 to 1, then ask for 1/32 overlap
        // across the front and 1/128 between ranks. The stronger opposing
        // pressure must push both first ranks back on every attack tick.
        int gap = Math.Max(0, 8 - advance);
        x += x * (advance == 9 ? Fixed64.FromFraction(-1, 4096) : Fixed64.FromFraction(gap, 512));
        z += advance == 9 ? Fixed64.FromFraction(-2 - Rank(slot), 128)
            : Fixed64.Quarter + Fixed64.FromFraction(gap, 2) + z * Fixed64.FromFraction(gap, 64);
        return new Vector2d(x + shift, slot < _count / 2 ? -z : z);
    }

    private void Command(int frame)
    {
        if (frame <= Warmup || frame > Return + 1)
            return;
        int advance = frame <= Hold ? Math.Min(frame - Warmup, 9) : Math.Max(0, Return - frame);
        for (int i = 0; i < _count; i++)
        {
            var target = Slot(i, advance);
            if (_spatial == null)
            {
                var actor = _planar[i];
                actor.AddLinearImpulse((target - actor.Position) * (Fixed64)Rate - actor.LinearVelocity);
            }
            else
            {
                var actor = _spatial[i];
                var velocity = (target - actor.Position3d.ToVector2d()) * (Fixed64)Rate;
                actor.AddLinearImpulse((velocity - actor.LinearVelocity.ToVector2d()).ToVector3d(Fixed64.Zero));
            }
        }
    }

    private static ChronicleHash? Advance(MeleeWorkload[] regions, int frame, int phase, bool sample, out FrameTiming timing)
    {
        bool scan = phase > Impact && phase <= Hold && (regions[0]._attacks != "sync" || (phase - Impact - 1) % 4 == 0);
        return Step(regions[0]._world, regions, static (s, f) => s.Command(f),
            static s => s.Query(), ObserveQueries, frame, phase, sample, true, out timing, scan);
    }

    internal static void Sustain(SustainedRun run, bool spatial, int count, string layout)
    {
        var scene = new MeleeWorkload(run.World, count, layout, "sync", spatial);
        var regions = new[] { scene };
        Fixed64 residual = default, displacement = default;
        for (int f = 1; f <= run.Last; f++)
        {
            // Repeat commands on the four-tick attack cadence. Pair stamps
            // and physical support always use the world's absolute frame.
            int phase = f <= Warmup ? f : Warmup + 1 + (f - Warmup - 1) % (2 * Rate);
            var query = Advance(regions, f, phase, run.Measured, out var timing);
            var row = scene.Observe(f, phase, query, hash: false);
            int peak = 0;
            if (run.Detailed)
                for (int i = 0; i < count; i++)
                {
                    var cells = spatial ? scene._spatial[i].Collider.PartitionCoordinates : scene._planar[i].Collider.PartitionCoordinates;
                    peak = Math.Max(peak, PeakDynamic(run.World, cells, spatial, f));
                }
            if (phase > Impact && phase <= Hold && (phase - Impact - 1) % 4 == 0)
                Require(row.Scans == count && row.Strikes == scene._width * 4, f, "incomplete melee volley");
            residual = FixedMath.Max(residual, row.Residual);
            displacement = FixedMath.Max(displacement, row.Displacement);
            int commanded = phase is > Warmup and <= Return + 1 ? count : 0;
            string stage = phase switch
            {
                < Impact => "approach",
                Impact => "impact",
                <= Hold => query.HasValue ? "strike" : "hold",
                <= Return => "withdraw",
                <= Return + 16 => "settle",
                _ => "quiet"
            };
            run.Record(f, stage, timing, new SustainedWork(count, row.Awake, commanded, row.Moving,
                row.Partitions, row.Contacts, row.Scans, query, Peak: peak, Hits: row.Strikes, Seen: row.Hits, Occupants: row.Engaged));
        }
        if (!run.Rehearsing)
            Console.WriteLine($"{run.Last - Warmup} ticks. Maximum residual {residual}, maximum slot displacement {displacement}");
    }

    internal static int Verify(string[] args, bool spatial)
    {
        if (args.Length != 4 || args[1] is not ("128" or "256" or "512" or "1024")
            || args[2] is not ("shared" or "split" or "narrow") || args[3] is not ("sync" or "spread" or "track"))
        {
            Console.Error.WriteLine(Usage);
            return 1;
        }

        string id = string.Join("-", args) + "-v1";
        var first = Run(null);
        var second = Run(null);
        var timings = new FrameTiming[Last];
        var measured = Run(timings);
        var trace = new ChronicleHashWriter();
        trace.WriteSection(id, 1);
        for (int i = 0; i < Last; i++)
        {
            var row = first[i];
            Require(row == second[i], i + 1, "encounter replay diverged");
            Require(row.Queries == measured[i].Queries, i + 1, "measured attack order diverged");
            trace.WriteUInt64(row.State.Low);
            trace.WriteUInt64(row.State.High);
            if (row.Queries is ChronicleHash query)
            {
                trace.WriteUInt64(query.Low);
                trace.WriteUInt64(query.High);
            }
        }
        Require(first[^1] == measured[^1], Last, "measured terminal encounter diverged");
        Console.WriteLine($"{id} matched {Last} frames. Trace {trace.ToHash()}");
        Report(first, timings, int.Parse(args[1]));
        return 0;

        Frame[] Run(FrameTiming[] samples)
        {
            using var world = BenchmarkEnvironment.PrepareOwnedContext();
            var scene = new MeleeWorkload(world, int.Parse(args[1]), args[2], args[3], spatial);
            var regions = new[] { scene };
            var frames = new Frame[Last];
            int gen0 = GC.CollectionCount(0), gen1 = GC.CollectionCount(1), gen2 = GC.CollectionCount(2);
            for (int f = 1; f <= Last; f++)
            {
                var query = Advance(regions, f, f, samples != null, out var timing);
                if (samples != null)
                    samples[f - 1] = timing;
                frames[f - 1] = samples == null || f == Last
                    ? scene.Observe(f, f, query, hash: true) : default(Frame) with { Queries = query };
            }
            if (samples != null)
                Console.WriteLine($"Collections during {Last} frames (gen0/1/2) {GC.CollectionCount(0) - gen0}/" +
                    $"{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}");
            else
                Require(frames.Sum(r => r.Scans) == scene._count * (scene._attacks == "track" ? 16 : 4) &&
                    frames.Sum(r => r.Strikes) == 16 * scene._width, Last, "incorrect strike or target scan schedule");
            return frames;
        }
    }
}
