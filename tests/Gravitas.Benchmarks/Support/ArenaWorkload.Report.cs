using System;
using System.Linq;
using Chronicler.Hashing;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal abstract partial class ArenaWorkload
{
    private const int PhysicsCap = 5;
    private readonly record struct Work(ChronicleHash Queries, ChronicleHash Order, int Players, int Awake, int Commanded, int Moving,
        int Occupants, int Seen,
        int Live, int Hits, int Enters, int Toi, int Islands, int Handoffs, int Partitions, int Pairs);
    private readonly record struct Row(ChronicleHash State, Work Work, int Peak);

    internal static void Sustain(SustainedRun run, bool spatial, int players, bool objective, string schedule)
    {
        var scene = Create(run.World, spatial, players, objective);
        scene._waves = schedule switch { "no-fire" => 0, "stagger" => Stagger, _ => 1 };
        scene._checkMembership = run.Detailed;
        var regions = new[] { scene };
        for (int f = 1; f <= run.Last; f++)
        {
            var w = scene.Advance(regions, f, run.Measured, out var timing);
            run.Record(f, scene.StageName(), timing, new SustainedWork(w.Players, w.Awake, w.Commanded, w.Moving,
                w.Partitions, w.Pairs, 2 * w.Players + w.Live, w.Queries, run.Detailed ? scene.PeakOccupancy() : 0,
                w.Live, w.Hits, w.Toi, w.Islands, w.Handoffs, w.Order, w.Seen, w.Occupants, w.Enters));
        }
    }

    private string StageName() => _phase switch
    {
        0 when Frame > Last && _shooter == 0 => "wake",
        < Launch => "approach",
        Launch when _waves == 0 => "aim",
        Impact when _waves == 0 => "strafe",
        < 30 when _waves == 0 => "full",
        Launch => "fire",
        // Later launches and earlier retirements can overlap an impact.
        _ when _phase < Impact + _waves => "impact",
        _ when _phase < Death + _waves => "retire",
        < Respawn => "reduced",
        _ when _phase < Respawn + _waves => "respawn",
        < 30 => "regroup",
        < Rate => "return",
        Rate => "brake",
        < Rate + 30 => "settle",
        _ => "idle"
    };

    private Work Advance(ArenaWorkload[] regions, int frame, bool sample, out FrameTiming timing)
    {
        var query = Step(World, regions, static (s, frame) => s.Command(frame), static s => s.Queries(),
            static (ArenaWorkload s, int frame, ref ChronicleHashWriter writer) => s.CheckQueries(ref writer),
            frame, frame, sample, sample, out timing, queryScheduled: true);
        return ObserveWork(query.Value);
    }

    private int PeakOccupancy()
    {
        int peak = 0;
        for (int i = 0; i < _count; i++)
            if (Alive(i))
                peak = Math.Max(peak, Occupancy(i));
        return peak;
    }

    private void Run(int pass, Row[] rows, FrameTiming[] timings)
    {
        _checkMembership = pass == 0;
        bool sample = pass == 2;
        var regions = new[] { this };
        int gen0 = 0, gen1 = 0, gen2 = 0;
        for (int f = 1; f <= Last; f++)
        {
            if (sample && f == Warmup + 1)
            {
                gen0 = GC.CollectionCount(0);
                gen1 = GC.CollectionCount(1);
                gen2 = GC.CollectionCount(2);
            }
            var work = Advance(regions, f, sample, out var timing);
            if (sample)
            {
                timings[f - 1] = timing;
                Require(rows[f - 1].Work == work, f, "measured work or order diverged");
                if (f != Last)
                    continue;
            }

            var row = new Row(World.ComputeReplayHash(), work, PeakOccupancy());
            if (pass == 0)
            {
                rows[f - 1] = row;
                if (f == Warmup || f == Warmup + Rate || f == Last)
                {
                    long retained = GC.GetTotalMemory(forceFullCollection: true);
                    GC.KeepAlive(this);
                    Console.WriteLine($"Untimed live managed heap frame {f}: {retained} bytes");
                }
            }
            else
                Require(rows[f - 1] == row, f, "arena replay diverged");
        }
        if (sample)
            Console.WriteLine($"Collections after warmup (gen0/1/2) {GC.CollectionCount(0) - gen0}/" +
                $"{GC.CollectionCount(1) - gen1}/{GC.CollectionCount(2) - gen2}");
    }

    private Work ObserveWork(ChronicleHash query)
    {
        var spatial = World.Physics;
        var planar = World.Physics2D;
        Require(!spatial.LastContinuousCollisionIslandLimitReached && !planar.LastContinuousCollisionIslandLimitReached,
            Frame, "CCD handoff limit");
        int live = 0, toi = 0;
        for (int pair = 0; pair < _targets.Length; pair++)
        {
            int phase = ShotPhase(pair);
            if (phase is not (Launch or Impact))
                continue;
            live++;
            int iterations = CheckShot(pair, Sign);
            Require(iterations == (phase == Impact ? 1 : 0), Frame, "incorrect shot TOI count");
            toi += iterations;
        }

        // Check population by wave independently of the lane assignments.
        int expectedPlayers = _count, expectedHits = 0;
        for (int wave = 0; wave < _waves; wave++)
        {
            if (_phase - wave is >= Death and < Respawn)
                expectedPlayers -= _targets.Length / _waves;
            if (_phase - wave == Impact)
                expectedHits = _targets.Length / _waves;
        }

        // Registration order changes on reuse. Receivers still due to simulate
        // consume recoil inline, only already processed bodies need the queue.
        int handoffs = spatial.LastContinuousCollisionIslandIterationCount + planar.LastContinuousCollisionIslandIterationCount;
        Require(_hitCount == expectedHits && _hitCount == toi && handoffs <= toi, Frame, "incorrect hit or handoff count");
        int players = spatial.BodyCount + planar.BodyCount - live;
        Require(players == expectedPlayers, Frame, "wrong player count");
        if (_phase < Rate)
            Require(players == _commands && _moving == players && _awake == players, Frame, "wrong active population");
        else
        {
            Require(_commands == (_phase == Rate ? players : 0) && _moving == 0, Frame, "players failed to stop");
            if (_phase >= Rate + 30)
                Require(_awake == 0, Frame, "players failed to sleep");
        }
        return new Work(query, _order.ToHash(), players, _awake, _commands, _moving, _occupants, _seenCount,
            live, _hitCount, _enters, toi,
            spatial.LastContinuousCollisionIslandCount + planar.LastContinuousCollisionIslandCount, handoffs,
            World.Collisions.ActivePartitionCount + World.Collisions2D.ActivePartitionCount, Pairs());
    }

    private static void Report(string id, Row[] frames, FrameTiming[] timings)
    {
        var trace = new ChronicleHashWriter();
        trace.WriteSection(id, 1);
        foreach (var row in frames)
        {
            Append(row.State);
            Append(row.Work.Queries);
            Append(row.Work.Order);
        }
        Console.WriteLine($"{id} matched {frames.Length} frames. Trace {trace.ToHash()}");
        Console.WriteLine($"60 Hz. Physics cap {PhysicsCap} ms, scenario ceiling 16.67 ms, host unassessed.");
        for (int pass = 0; pass < 2; pass++)
        {
            string name = pass == 0 ? "first" : "reuse";
            int first = Warmup + 1 + pass * Rate;
            Stage($"{name}-approach", first, first + Launch - 1);
            Stage($"{name}-fire", first + Launch, first + Launch);
            Stage($"{name}-impact", first + Impact, first + Impact);
            Stage($"{name}-retire", first + Death, first + Death);
            Stage($"{name}-reduced", first + Death + 1, first + Respawn - 1);
            Stage($"{name}-respawn", first + Respawn, first + Respawn);
            Stage($"{name}-regroup", first + Respawn + 1, first + 29);
            Stage($"{name}-return", first + 30, first + Rate - 1);
        }
        Stage("overall", Warmup + 1, Last);
        FormationBudget.WriteBacklog(timings.AsSpan(Warmup), Rate);
        if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
            WriteFrames(frames, timings);

        void Append(ChronicleHash hash)
        {
            trace.WriteUInt64(hash.Low);
            trace.WriteUInt64(hash.High);
        }

        void Stage(string label, int first, int last)
        {
            var rows = frames[(first - 1)..last];
            Console.WriteLine($"{label} {first}-{last} peak players {rows.Max(r => r.Work.Players)}, " +
                $"zone {rows.Max(r => r.Work.Occupants)}, shots {rows.Max(r => r.Work.Live)}, seen {rows.Sum(r => r.Work.Seen)}, hits {rows.Sum(r => r.Work.Hits)}, " +
                $"enters {rows.Sum(r => r.Work.Enters)}, queued {rows.Sum(r => r.Work.Handoffs)}");
            FormationBudget.Windows(first, timings[(first - 1)..last], Rate, PhysicsCap);
        }
    }

    private static void WriteFrames(Row[] frames, FrameTiming[] timings)
    {
        Console.WriteLine("frame,physics_ms,scenario_ms,physics_bytes,scenario_bytes,players,awake,commanded,moving,occupants,live,queries,seen,hits,enters,toi_iterations,islands,handoffs,partitions,pairs,peak_dynamic,query_hash,order,state");
        for (int i = Warmup; i < Last; i++)
        {
            var t = timings[i];
            var r = frames[i].Work;
            Console.Write(FormattableString.Invariant(
                $"{i + 1},{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes},"));
            Console.WriteLine($"{r.Players},{r.Awake},{r.Commanded},{r.Moving},{r.Occupants},{r.Live},{2 * r.Players + r.Live}," +
                $"{r.Seen},{r.Hits},{r.Enters},{r.Toi},{r.Islands},{r.Handoffs},{r.Partitions},{r.Pairs}," +
                $"{frames[i].Peak},{r.Queries},{r.Order},{frames[i].State}");
        }
    }
}
