using System;
using System.Collections.Generic;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Support;
using GridForge.Configuration;
using GridForge.Grids.Topology;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

// A single formation. Slot indices run left to right, then front to back.
internal abstract partial class FormationWorkload(GravitasWorldContext context, FormationScale scale)
{
    private int Width => scale?.Width ?? 16;
    protected int Count => scale?.Count ?? ActorsPerRegion;
    protected int GateCenter => scale == null ? 21 : 3;
    protected int GateDepth => scale == null ? 8 : 4;
    protected int WallWidth => scale == null ? 32 : 16;
    protected IEnumerable<Fixed64> Walls() => scale?.Walls() ?? new Fixed64[] { (Fixed64)(-26), (Fixed64)26 };
    protected static readonly PhysicsLayerMask Units = PhysicsLayerMask.FromLayer(0);
    private static readonly Vector2d TargetOffset = Vector2d.Right * Fixed64.FromFraction(3, 2);
    protected readonly GravitasWorldContext Context = context;

    internal const int Rate = 32;
    internal const int Warmup = 8;
    internal const int Quiet = Rate;
    internal const int March = Quiet + Rate;
    internal const int Turn = March + Rate;
    internal const int Passage = Turn + 3 * Rate;
    internal const int Halt = Passage + 1;
    internal const int Regroup = Halt + Rate;
    internal const int Settle = Regroup + Rate;
    internal const int Last = Settle + Rate;

    internal static int Verify(bool spatial, FormationScale scale = null, string id = null)
    {
        id ??= spatial ? "formation-3d-256-v1" : "formation-2d-256-v1";
        var baseline = Run(spatial, scale, null);
        var check = Run(spatial, scale, null);
        var timings = new FrameTiming[baseline.Length];
        var measured = Run(spatial, scale, timings);
        var trace = new ChronicleHashWriter();
        trace.WriteSection(id, 1);
        for (int i = 0; i < baseline.Length; i++)
        {
            var row = baseline[i];
            Require(row == check[i], i + 1, "formation replay diverged");
            Require(row.Queries == measured[i].Queries, i + 1, "measured queries diverged");
            trace.WriteUInt64(row.State.Low);
            trace.WriteUInt64(row.State.High);
            if (row.Queries is ChronicleHash query)
            {
                trace.WriteUInt64(query.Low);
                trace.WriteUInt64(query.High);
            }
        }
        Require(measured[^1] == baseline[^1], baseline.Length, "measured terminal formation diverged");
        Console.WriteLine($"{id} matched {baseline.Length} frames. Trace {trace.ToHash()}");
        FormationBudget.Report(timings, baseline, spatial, scale);
        return 0;
    }

    internal static FormationWorkload Create(GravitasWorldContext world, bool spatial, FormationScale scale, int rate = Rate)
    {
        Configure(world, rate);
        // Leave room for gravity on top of the scale route's 32 units/s march.
        world.Environment.MaxSpeed = (Fixed64)(scale == null ? 32 : 40);
        world.Environment.DampingFactor = Fixed64.Zero;
        world.Environment.AirDensity = Fixed64.Zero;
        world.Settings.RuntimeMode = spatial ? PhysicsRuntimeMode.ThreeD : PhysicsRuntimeMode.TwoD;
        int halfMap = scale?.HalfMap ?? 48;
        int cell = scale?.Cell ?? 8;
        var metrics = spatial ? Strategy3DWorkload.GridMetrics(cell)
            : GridTopologyMetrics.Rectangular((Fixed64)cell, Fixed64.One, (Fixed64)cell);
        Require(world.World.TryAddGrid(new GridConfiguration(
            new Vector3d(-halfMap, spatial ? -4 : 0, -40), new Vector3d(halfMap, spatial ? 8 : 0, 72),
            topologyMetrics: metrics), out _),
            0, "unable to create the formation grid");
        return spatial ? new SpatialFormation(world, scale) : new PlanarFormation(world, scale);
    }

    private static Frame[] Run(bool spatial, FormationScale scale, FrameTiming[] timings)
    {
        using var world = BenchmarkEnvironment.PrepareOwnedContext();
        var scene = Create(world, spatial, scale);
        int last = scale?.Last ?? Last;
        var regions = new[] { scene };
        var frames = new Frame[last];

        int gen0 = 0, gen1 = 0, gen2 = 0;
        for (int frame = 1; frame <= last; frame++)
        {
            if (timings != null && frame == Warmup + 1)
            {
                gen0 = GC.CollectionCount(0);
                gen1 = GC.CollectionCount(1);
                gen2 = GC.CollectionCount(2);
            }
            ChronicleHash? query = Step(world, regions, static (s, f) => s.Command(f),
                static s => s.Query(), ObserveQueries, frame, frame,
                sample: timings != null, measureScenarioBytes: true, out var timing);
            if (timings != null)
                timings[frame - 1] = timing;
            if (timings != null && frame == last)
                Console.WriteLine($"Measured collections (gen0 / gen1 / gen2): {GC.CollectionCount(0) - gen0} / " +
                    $"{GC.CollectionCount(1) - gen1} / {GC.CollectionCount(2) - gen2}");
            frames[frame - 1] = timings == null || frame == last
                ? scene.Observe(frame, query)
                : default(Frame) with { Queries = query };
        }
        return frames;
    }

    // March east for 16 units, then turn north. Narrow the files from
    // pitch 2 to 1.25 and expand again only after the rear clears the gate.
    protected Vector2d Slot(int slot, int frame)
    {
        if (scale != null)
            return scale.Slot(slot, scale.Tick(frame));

        int rank = slot / Width;
        int east = Math.Clamp(frame - Quiet, 0, Rate);
        int narrow = Math.Clamp(frame - March, 0, Rate) - Math.Clamp(frame - Halt, 0, Rate);
        Fixed64 pitch = Fixed64.Two - Fixed64.FromFraction(3 * narrow, 4 * Rate);
        Fixed64 x = Fixed64.FromFraction(east - Rate, 2)
            + Fixed64.FromFraction(2 * (slot % Width) - (Width - 1), 2) * pitch;

        // Ranks arrive four ticks apart. Each slows from 16 to 10 units/s
        // over the same ten-unit stretch (Z = 16..26), then resumes marching.
        int north = Math.Clamp(frame - March, 0, Passage - March);
        int slow = Math.Clamp(north - Rate - 4 * rank, 0, Rate);
        Fixed64 z = Fixed64.FromFraction(north, 2) - (Fixed64)(2 * rank)
            - Fixed64.FromFraction(6 * slow, Rate);
        return new Vector2d(x, z);
    }

    internal static int Commanded(int frame, FormationScale scale) =>
        scale?.Ordered(scale.Tick(frame)) ?? (frame > Quiet && frame <= Regroup + 1 ? ActorsPerRegion : 0);

    protected abstract void Retire(int frame);
    protected abstract void Spawn();

    internal void Command(int frame)
    {
        if (scale != null && (frame == Warmup + scale.Cycle + 1 || frame == Warmup + 2 * scale.Cycle + 1))
        {
            if (frame == Warmup + 2 * scale.Cycle + 1)
            {
                Retire(frame);
                Require(Context.Physics.BodyCount + Context.Physics2D.BodyCount == 0, frame, "actors remained registered");
            }
            Spawn();
        }
        int count = Commanded(frame, scale);
        if (count == 0)
            return;
        int files = count / (Count / Width);
        for (int rank = 0; rank < Count; rank += Width)
            for (int i = rank; i < rank + files; i++)
                Drive(i, (Slot(i, frame) - Position(i)) * (Fixed64)Rate);
    }

    protected Vector2d SelectionCenter => (Position(0) + Position(Width + 1)) * Fixed64.Half;
    protected Vector2d TargetCenter => Position(0) + TargetOffset;
    protected abstract int Id(int slot);

    // The query center is equidistant from the four corners. ID breaks ties.
    protected void CheckIds(int frame, int first, int second, int third, int fourth, int target)
    {
        // Respawned actors can reuse collider IDs in a different order.
        Span<int> expected = stackalloc int[] { Id(0), Id(1), Id(Width), Id(Width + 1) };
        expected.Sort();
        Require(first == expected[0] && second == expected[1] && third == expected[2] && fourth == expected[3],
            frame, "unexpected selection membership or order");
        Require(target == Id(1), frame, "local targeting missed the adjacent unit");
    }

    private static void ObserveQueries(FormationWorkload scene, int frame, ref ChronicleHashWriter writer) =>
        scene.CheckQueries(frame, ref writer);

    protected abstract void Drive(int slot, Vector2d velocity);
    protected abstract Vector2d Position(int slot);
    protected abstract bool Moving(int slot);
    protected abstract bool Sleeping(int slot);
    internal abstract void Query();
    internal abstract void CheckQueries(int frame, ref ChronicleHashWriter writer);
    protected abstract int CheckPhysics(int frame);

    internal Frame Observe(int frame, ChronicleHash? queries, int additionalBodies = 0, bool hash = true)
    {
        int awake = 0, moving = 0, inside = 0, cleared = 0;
        Fixed64 near = (Fixed64)(GateCenter - GateDepth / 2) - Fixed64.Half;
        Fixed64 far = (Fixed64)(GateCenter + GateDepth / 2) + Fixed64.Half;
        for (int i = 0; i < Count; i++)
        {
            var p = Position(i);
            if (!Sleeping(i))
                awake++;
            if (Moving(i))
                moving++;
            var expected = Slot(i, frame);
            if (p != expected)
                throw new InvalidOperationException($"Frame {frame}, slot {i}: {p}, expected {expected}");
            if (p.Y >= near && p.Y <= far)
            {
                if (scale != null)
                    scale.CheckClearance(frame, i, p.X);
                else
                    Require(p.X.Abs() + Fixed64.Half < (Fixed64)10, frame, "actor scraped a gate wall");
                inside++;
            }
            if (p.Y > far)
                cleared++;
        }
        if (scale == null)
            CheckProgress(frame, moving, awake, inside, cleared);
        else
            scale.Check(frame, awake, moving, inside, cleared);
        Require(Context.Physics.BodyCount + Context.Physics2D.BodyCount == Count + additionalBodies,
            frame, "incorrect formation population");
        int pairs = CheckPhysics(frame);
        return new Frame(hash ? Context.ComputeReplayHash() : default, queries, awake, moving, inside, cleared,
            Context.Collisions.ActivePartitionCount + Context.Collisions2D.ActivePartitionCount, pairs);
    }

    private void CheckProgress(int frame, int moving, int awake, int inside, int cleared)
    {
        bool travelling = frame > Quiet && frame <= Regroup && frame != Halt;
        Require(moving == (travelling ? Count : 0), frame, "unexpected moving population");
        Require(!travelling || awake == Count, frame, "a moving actor slept");
        if (frame <= Quiet || frame > Settle)
            Require(awake == 0, frame, "formation did not rest");

        // Check the route independently of the per-tick steering formula.
        if (frame == March)
            CheckCorners(frame, (Fixed64)15, 0);
        if (frame == Turn)
            CheckCorners(frame, Fixed64.FromFraction(75, 8), 16);
        if (frame == Turn + Rate)
            Require(inside == 7 * Width, frame, "unexpected passage occupancy");
        if (frame >= Passage)
            Require(cleared == Count, frame, "formation did not clear the passage");
        if (frame >= Regroup)
            CheckCorners(frame, (Fixed64)15, 58);
    }

    private void CheckCorners(int frame, Fixed64 halfSpan, int front)
    {
        Require(Position(0) == new Vector2d(-halfSpan, (Fixed64)front) &&
            Position(Count - 1) == new Vector2d(halfSpan, (Fixed64)(front - 30)),
            frame, "formation missed its waypoint");
    }

    internal readonly record struct Frame(ChronicleHash State, ChronicleHash? Queries,
        int Awake, int Moving, int Inside, int Cleared, int Partitions, int Pairs);
}
