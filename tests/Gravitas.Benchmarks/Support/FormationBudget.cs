using System;
using System.Diagnostics;
using System.Linq;
using static Gravitas.Benchmarks.FormationWorkload;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal static class FormationBudget
{
    private const int PhysicsMilliseconds = 10;
    private static readonly long Interval = Stopwatch.Frequency / Rate;

    internal static void Report(FrameTiming[] timings, Frame[] frames, bool spatial)
    {
        string pairs = spatial ? "floor contacts" : "planar candidates";
        Console.WriteLine(FormattableString.Invariant(
            $"Physics cap {PhysicsMilliseconds} ms. Scenario ceiling {1000.0 / Rate:F2} ms. Host unassessed."));
        Stage("asleep", Warmup + 1, Quiet);
        Stage("activation", Quiet + 1, Quiet + 1);
        Stage("march", Quiet + 2, March);
        Stage("turn", March + 1, Turn);
        Stage("passage", Turn + 1, Passage);
        Stage("halt", Halt, Halt);
        Stage("regroup", Halt + 1, Regroup);
        Stage("settle", Regroup + 1, Settle);
        Stage("recovered", Settle + 1, Last);
        Stage("overall", Warmup + 1, Last);
        WriteBacklog(timings.AsSpan(Warmup));
        if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
            WriteFrames(timings, frames);

        void Stage(string name, int first, int last)
        {
            var rows = frames[(first - 1)..last];
            var samples = timings[(first - 1)..last];
            int scans = rows.Count(row => row.Queries.HasValue);
            Console.WriteLine($"{name} {first}-{last} peaks: awake {rows.Max(x => x.Awake)}, " +
                $"commanded {Enumerable.Range(first, rows.Length).Max(Commanded)}, moving {rows.Max(x => x.Moving)}, " +
                $"gate {rows.Max(x => x.Inside)}, partitions {rows.Max(x => x.Partitions)}, {pairs} {rows.Max(x => x.Pairs)}. " +
                $"Cleared {rows[^1].Cleared}, queries {2 * scans}, hits {5 * scans}");
            Window("physics", first, samples.Select(x => x.StepTicks).ToArray(),
                samples.Select(x => x.StepBytes).ToArray(), Stopwatch.Frequency * PhysicsMilliseconds / 1000);
            Window("scenario", first, samples.Select(x => x.FrameTicks).ToArray(),
                samples.Select(x => x.FrameBytes).ToArray(), Interval);
        }
    }

    private static void Window(string name, int first, long[] ticks, long[] bytes, long limit)
    {
        int worst = first + Array.IndexOf(ticks, ticks.Max());
        int missed = 0, run = 0, longest = 0;
        foreach (long time in ticks)
        {
            run = time > limit ? run + 1 : 0;
            if (run > 0)
                missed++;
            longest = Math.Max(longest, run);
        }
        Array.Sort(ticks);
        long p99 = NearestRank(ticks, 99);
        double p50 = Milliseconds(NearestRank(ticks, 50));
        double p95 = Milliseconds(NearestRank(ticks, 95));
        Console.Write(FormattableString.Invariant(
            $"  {name} p50/p95/p99/max {p50:F3}/{p95:F3}/{Milliseconds(p99):F3}/{Milliseconds(ticks[^1]):F3} ms frame {worst}"));
        Console.WriteLine($", misses {missed}/{ticks.Length}, longest {longest}, " +
            $"bytes total/peak/frames {bytes.Sum()}/{bytes.Max()}/{bytes.Count(b => b > 0)}" +
            (p99 > limit ? " [p99 over]" : ""));
    }

    // Carry unfinished work across stage boundaries, including the initial wake.
    private static void WriteBacklog(ReadOnlySpan<FrameTiming> timings)
    {
        long debt = 0, peak = 0;
        int recovery = 0, longest = 0;
        foreach (var sample in timings)
        {
            debt = Math.Max(0, debt + sample.FrameTicks - Interval);
            peak = Math.Max(peak, debt);
            recovery = debt > 0 ? recovery + 1 : 0;
            longest = Math.Max(longest, recovery);
        }
        Console.WriteLine(FormattableString.Invariant(
            $"Scenario backlog peak {Milliseconds(peak):F3} ms, longest {longest} ticks, remaining {Milliseconds(debt):F3} ms"));
    }

    private static void WriteFrames(FrameTiming[] timings, Frame[] frames)
    {
        Console.WriteLine("frame,physics_ms,scenario_ms,physics_bytes,scenario_bytes,awake,commanded,moving,gate,cleared,active_partitions,pairs,query_frame");
        for (int i = Warmup; i < Last; i++)
        {
            var t = timings[i];
            var row = frames[i];
            Console.Write(FormattableString.Invariant(
                $"{i + 1},{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes},"));
            Console.WriteLine($"{row.Awake},{Commanded(i + 1)},{row.Moving},{row.Inside},{row.Cleared}," +
                $"{row.Partitions},{row.Pairs},{(row.Queries.HasValue ? 1 : 0)}");
        }
    }
}
