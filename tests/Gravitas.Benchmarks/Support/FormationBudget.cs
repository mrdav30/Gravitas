using System;
using System.Diagnostics;
using System.Linq;
using static Gravitas.Benchmarks.FormationWorkload;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal static class FormationBudget
{
    private const int PhysicsMilliseconds = 10;

    internal static void Report(FrameTiming[] timings, Frame[] frames, bool spatial, FormationScale scale)
    {
        string pairs = spatial ? "floor contacts" : "planar candidates";
        Console.WriteLine(FormattableString.Invariant(
            $"Physics cap {PhysicsMilliseconds} ms. Scenario ceiling {1000.0 / Rate:F2} ms. Host unassessed."));
        if (scale == null)
        {
            Stage("asleep", Warmup + 1, Quiet);
            Stage("activation", Quiet + 1, Quiet + 1);
            Stage("march", Quiet + 2, March);
            Stage("turn", March + 1, Turn);
            Stage("passage", Turn + 1, Passage);
            Stage("halt", Halt, Halt);
            Stage("regroup", Halt + 1, Regroup);
            Stage("settle", Regroup + 1, Settle);
            Stage("recovered", Settle + 1, Last);
        }
        else
        {
            int start = Warmup;
            foreach (string name in new[] { "fresh", "reset", "respawn" })
            {
                Stage($"{name}-entry", start + 1, start + 1);
                Stage($"{name}-rest", start + 2, start + 8);
                int wake = start + 8;
                Stage($"{name}-wake", wake + 1, wake + 4);
                Stage($"{name}-march", wake + 5, wake + 10);
                Stage($"{name}-passage", wake + 11, wake + scale.Travel);
                ReportPassage(frames, scale, wake);
                Stage($"{name}-settle", wake + scale.Travel + 1, wake + scale.Travel + 16);
                start += scale.Cycle;
                Stage($"{name}-recovered", start - 7, start);
            }
        }
        Stage("overall", Warmup + 1, frames.Length);
        WriteBacklog(timings.AsSpan(Warmup));
        if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
            WriteFrames(timings, frames, scale);

        void Stage(string name, int first, int last)
        {
            var rows = frames[(first - 1)..last];
            var samples = timings[(first - 1)..last];
            int scans = rows.Count(row => row.Queries.HasValue);
            Console.WriteLine($"{name} {first}-{last} peaks: awake {rows.Max(x => x.Awake)}, " +
                $"commanded {Enumerable.Range(first, rows.Length).Max(f => Commanded(f, scale))}, moving {rows.Max(x => x.Moving)}, " +
                $"gate {rows.Max(x => x.Inside)}, partitions {rows.Max(x => x.Partitions)}, {pairs} {rows.Max(x => x.Pairs)}. " +
                $"Cleared {rows[^1].Cleared}, queries {2 * scans}, hits {5 * scans}");
            Windows(first, samples);
        }
    }

    internal static void Windows(int first, FrameTiming[] samples, int rate = Rate,
        int physicsMilliseconds = PhysicsMilliseconds, int[] frames = null)
    {
        Window("physics", first, samples.Select(x => x.StepTicks).ToArray(),
            samples.Select(x => x.StepBytes).ToArray(), Stopwatch.Frequency * physicsMilliseconds / 1000, frames);
        Window("scenario", first, samples.Select(x => x.FrameTicks).ToArray(),
            samples.Select(x => x.FrameBytes).ToArray(), Stopwatch.Frequency / rate, frames);
    }

    private static void ReportPassage(Frame[] frames, FormationScale scale, int wake)
    {
        int first = wake + 10;
        int last = wake + scale.Travel - 1;
        int stalls = 0, peak = 0;
        for (int i = first; i <= last; i++)
        {
            if (frames[i].Moving < scale.Count)
                stalls++;
            peak = Math.Max(peak, frames[i].Inside);
        }
        // All openings have identical, individually checked slot trajectories.
        Console.WriteLine($"  {frames[last].Cleared - frames[first - 1].Cleared} cleared in {last - first + 1} ticks, " +
            $"{stalls} ticks with stopped units, peak {peak / scale.Groups} per opening across {scale.Groups} gates");
    }

    private static void Window(string name, int first, long[] ticks, long[] bytes, long limit, int[] frames)
    {
        int index = Array.IndexOf(ticks, ticks.Max());
        int worst = frames == null ? first + index : frames[index];
        int missed = 0, run = 0, longest = 0;
        for (int i = 0; i < ticks.Length; i++)
        {
            // In a repeating stage, consecutive samples can be separate rounds.
            if (frames != null && i > 0 && frames[i] != frames[i - 1] + 1)
                run = 0;
            run = ticks[i] > limit ? run + 1 : 0;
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
    internal static void WriteBacklog(ReadOnlySpan<FrameTiming> timings, int rate = Rate)
    {
        long interval = Stopwatch.Frequency / rate;
        long debt = 0, peak = 0;
        int recovery = 0, longest = 0;
        foreach (var sample in timings)
        {
            debt = Math.Max(0, debt + sample.FrameTicks - interval);
            peak = Math.Max(peak, debt);
            recovery = debt > 0 ? recovery + 1 : 0;
            longest = Math.Max(longest, recovery);
        }
        Console.WriteLine(FormattableString.Invariant(
            $"Scenario backlog peak {Milliseconds(peak):F3} ms, longest {longest} ticks, remaining {Milliseconds(debt):F3} ms"));
    }

    private static void WriteFrames(FrameTiming[] timings, Frame[] frames, FormationScale scale)
    {
        Console.WriteLine("frame,physics_ms,scenario_ms,physics_bytes,scenario_bytes,awake,commanded,moving,gate,cleared,active_partitions,pairs,query_frame");
        for (int i = Warmup; i < frames.Length; i++)
        {
            var t = timings[i];
            var row = frames[i];
            Console.Write(FormattableString.Invariant(
                $"{i + 1},{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes},"));
            Console.WriteLine($"{row.Awake},{Commanded(i + 1, scale)},{row.Moving},{row.Inside},{row.Cleared}," +
                $"{row.Partitions},{row.Pairs},{(row.Queries.HasValue ? 1 : 0)}");
        }
    }
}
