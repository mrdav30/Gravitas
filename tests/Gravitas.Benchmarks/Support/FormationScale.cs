using FixedMathSharp;
using System;
using System.Collections.Generic;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

// Grow frontage at fixed depth. Keep the floor and route constant across
// layout, wake and cell-size controls for the same population.
internal sealed record FormationScale(int Count, string Layout, bool Staggered, int Cell)
{
    internal int Ranks => Layout == "narrow" ? 16 : 8;
    internal int Width => Count / Ranks;
    internal int Groups => Layout == "split" ? 4 : 1;
    internal int HalfMap => Count / 8 + 48;
    internal int Travel => 18 + 2 * (Ranks - 1);
    internal int Cycle => Travel + 32;
    internal int Last => FormationWorkload.Warmup + 3 * Cycle;
    private Fixed64 Pitch => Layout == "dense" ? Fixed64.FromFraction(5, 4) : Fixed64.Two;
    private Fixed64 Opening => Pitch * (Fixed64)(Width / Groups);
    private Fixed64 Stride => Opening + (Fixed64)16;

    internal static int Verify(string[] args, bool spatial)
    {
        if (args.Length != 5 || args[1] is not ("256" or "512" or "1024" or "2048")
            || args[2] is not ("shared" or "narrow" or "dense" or "split")
            || args[3] is not ("mass" or "cohorts") || !(args[4] == "8" || spatial && args[4] == "16"))
        {
            Console.Error.WriteLine($"Usage: {args[0]} 256|512|1024|2048 shared|narrow|dense|split mass|cohorts " +
                (spatial ? "8|16" : "8"));
            return 1;
        }

        var scale = new FormationScale(int.Parse(args[1]), args[2], args[3] == "cohorts", int.Parse(args[4]));
        return FormationWorkload.Verify(spatial, scale, string.Join("-", args) + "-v1");
    }

    // Each traversal starts with eight resting frames, then orders, then
    // 24 ticks for braking and natural sleep. Keep the global query cadence.
    internal int Tick(int frame) => frame <= FormationWorkload.Warmup ? 0 :
        (frame - FormationWorkload.Warmup - 1) % Cycle - 7;

    internal int Ordered(int tick) => tick < 1 || tick > Travel + 1 ? 0 :
        Staggered && tick < 4 ? Count / 4 * tick : Count;

    private Fixed64 Center(int group) => Stride * Fixed64.FromFraction(2 * group + 1 - Groups, 2);

    internal IEnumerable<Fixed64> Walls()
    {
        for (int i = 0; i <= Groups; i++)
            yield return Center(i) - Stride * Fixed64.Half;
    }

    internal Vector2d Slot(int slot, int tick)
    {
        int rank = slot / Width;
        int column = slot % Width;
        int files = Width / Groups;
        Fixed64 x = Center(column / files)
            + Pitch * Fixed64.FromFraction(2 * (column % files) + 1 - files, 2);

        // All cohorts reach the same line on tick four. March at 32 units/s,
        // slowing to 24 for eight ticks per rank across the opening (Z = 0..6).
        int delay = Staggered ? 4 * column / Width : 0;
        int t = Math.Clamp(tick, 0, Travel);
        Fixed64 progress = t < 4 ? Fixed64.FromFraction(Math.Max(t - delay, 0), 4)
            : (Fixed64)(t - 3) - Fixed64.FromFraction(Math.Clamp(t - 10 - 2 * rank, 0, 8), 4);
        return new Vector2d(x, progress - (Fixed64)(7 + 2 * rank));
    }

    internal void Check(int frame, int awake, int moving, int inside, int cleared)
    {
        int tick = Tick(frame);
        int expected = tick <= Travel ? Ordered(tick) : 0;
        Require(moving == expected, frame, "unexpected marching population");
        if (tick <= Travel || tick > Travel + 16)
            Require(awake == expected, frame, "unexpected wake or sleep count");

        // A rank fully clears the far edge every other tick from 18 onward.
        int through = Math.Clamp((tick - 16) / 2, 0, Ranks);
        int entered = Math.Clamp((tick - 9) / 2, 0, Ranks);
        Require(cleared == through * Width && inside == (entered - through) * Width,
            frame, "unexpected throughput or gate occupancy");
    }

    internal void CheckClearance(int frame, int slot, Fixed64 x)
    {
        int group = (slot % Width) / (Width / Groups);
        Require((x - Center(group)).Abs() + Fixed64.Half < Opening * Fixed64.Half,
            frame, "actor scraped a gate wall");
    }
}
