using System;
using System.Linq;
using Chronicler.Hashing;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed partial class VolleyWorkload
{
    private readonly record struct Frame(FormationWorkload.Frame Actors, Work Shots, int PeakOccupancy);

    private static void Report(string id, Frame[] frames, FrameTiming[] timings)
    {
        var trace = new ChronicleHashWriter();
        trace.WriteSection(id, 1);
        foreach (var row in frames)
        {
            trace.WriteUInt64(row.Actors.State.Low);
            trace.WriteUInt64(row.Actors.State.High);
            if (row.Shots.Queries is ChronicleHash query)
            {
                trace.WriteUInt64(query.Low);
                trace.WriteUInt64(query.High);
            }
            trace.WriteInt32(row.Shots.Hits);
            trace.WriteUInt64(row.Shots.Order.Low);
            trace.WriteUInt64(row.Shots.Order.High);
        }
        Console.WriteLine($"{id} matched {frames.Length} frames. Trace {trace.ToHash()}");
        Console.WriteLine("256 units, 32 moving targets. Physics cap 10 ms, scenario ceiling 31.25 ms, host unassessed.");
        for (int pass = 0; pass < 2; pass++)
        {
            string name = pass == 0 ? "first" : "reuse";
            int begin = FormationWorkload.Warmup + 1 + pass * Scale.Cycle;
            int fire = First + pass * Scale.Cycle;
            Stage($"{name}-approach", begin, fire - 1);
            for (int group = 0; group < Groups; group++)
            {
                int f = fire + group * Period;
                if (frames[f - 1].Shots.Live == 0)
                {
                    Stage($"{name}-no-fire", f, fire + Groups * Period - 1);
                    break;
                }
                Stage($"{name}-spawn", f, f);
                Stage($"{name}-flight", f + 1, f + 2);
                Stage($"{name}-impact", f + 3, f + 3);
                Stage($"{name}-cleanup", f + 4, f + 4);
            }
            Stage($"{name}-volley-window", fire, fire + Groups * Period - 1);
            Stage($"{name}-recovery", fire + Groups * Period, begin + Scale.Cycle - 1);
        }
        Stage("overall", FormationWorkload.Warmup + 1, frames.Length);
        FormationBudget.WriteBacklog(timings.AsSpan(FormationWorkload.Warmup));
        if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
            WriteFrames(frames, timings);

        void Stage(string label, int first, int last)
        {
            var rows = frames[(first - 1)..last];
            Console.WriteLine($"{label} {first}-{last} peak live {rows.Max(r => r.Shots.Live)}, " +
                $"hits {rows.Sum(r => r.Shots.Hits)}, misses {rows.Sum(r => r.Shots.Misses)}, TOI {rows.Sum(r => r.Shots.Iterations)}");
            FormationBudget.Windows(first, timings[(first - 1)..last]);
        }
    }

    private static void WriteFrames(Frame[] frames, FrameTiming[] timings)
    {
        Console.WriteLine("frame,physics_ms,scenario_ms,physics_bytes,scenario_bytes,awake,commanded,moving,gate,cleared,active_partitions,pairs,queries,live,hits,misses,toi_iterations,islands,island_iterations,order,peak_dynamic,query_hash");
        for (int i = FormationWorkload.Warmup; i < frames.Length; i++)
        {
            var t = timings[i];
            var a = frames[i].Actors;
            var s = frames[i].Shots;
            Console.Write(FormattableString.Invariant(
                $"{i + 1},{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes},"));
            Console.Write($"{a.Awake},{FormationWorkload.Commanded(i + 1, Scale)},{a.Moving},{a.Inside},{a.Cleared}," +
                $"{a.Partitions},{a.Pairs},{(s.Queries.HasValue ? 2 : 0)},");
            Console.WriteLine($"{s.Live},{s.Hits},{s.Misses},{s.Iterations},{s.Islands},{s.IslandIterations},{s.Order},{frames[i].PeakOccupancy},{s.Queries}");
        }
    }
}
