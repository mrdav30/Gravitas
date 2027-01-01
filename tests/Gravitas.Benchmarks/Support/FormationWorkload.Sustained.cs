using System;
using Chronicler.Hashing;
using FixedMathSharp;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal abstract partial class FormationWorkload
{
    // Four five-second traversals. Keep the order of slots, the wake time
    // and the route fixed when comparing the two replacement schedules.
    internal static void Sustain(SustainedRun run, bool reuse)
    {
        var scale = new FormationScale(2048, "shared", false, 8);
        var formation = (PlanarFormation)Create(run.World, false, scale, run.Rate);
        var scenes = new[] { formation };
        var order = default(Traversal);
        Action<PlanarFormation, int> command = (scene, frame) => order.Apply(scene, scale, frame, reuse);
        for (int frame = 1; frame <= run.Last; frame++)
        {
            int elapsed = frame - Warmup - 1;
            int length = 5 * run.Rate;
            order = new Traversal(run.Rate, elapsed / length, Math.Max(0, elapsed % length + 1));
            var query = Step(run.World, scenes, command, static scene => scene.Query(), ObserveQueries,
                frame, frame, run.Measured, true, out var timing, order.Query);
            var work = order.Observe(formation, scale, frame, query, run.Detailed);
            run.Record(frame, order.Stage, timing, work);
        }
    }

    private readonly record struct Traversal(int Hz, int Round, int Tick)
    {
        private int Travel => Tick - Hz / 2;
        private bool Marching => Travel > 0 && Travel <= Hz;
        private bool Reset => Tick == 1 && Round > 0 && Round % 2 == 0;
        private bool Burst => Tick == 1 && Round % 4 == 1;
        private bool Batch => Tick is >= 1 and <= 4 && Round % 4 == 3;
        private int Replaced(int count) => Burst ? count : Batch ? count / 4 : 0;

        // Four checks during entry and 4 Hz thereafter, rounded up to a tick.
        internal bool Query => Tick > 0 && (Tick <= 4 || Tick * 4 / Hz != (Tick - 1) * 4 / Hz);

        internal string Stage => Tick == 0 ? "warmup" :
            Reset ? "reset" : Burst ? "burst" : Batch ? "batch" :
            Travel <= 0 ? "rest" : Travel == 1 ? "wake" :
            Marching ? "march" : Travel == Hz + 1 ? "stop" :
            Travel <= Hz + 16 ? "settle" : "quiet";

        internal void Apply(PlanarFormation scene, FormationScale scale, int frame, bool reuse)
        {
            if (Reset)
                scene.Spawn();
            int replaced = Replaced(scale.Count);
            if (replaced != 0)
                scene.Replace(frame, (Tick - 1) * replaced, replaced, reuse);
            if (!Marching && Travel != Hz + 1)
                return;

            Fixed64 dt = scene.Context.DeltaTime;
            for (int rank = 0; rank < scale.Count; rank += scale.Width)
            {
                var z = Destination(scale, rank);
                for (int i = rank; i < rank + scale.Width; i++)
                    scene.Drive(i, new Vector2d(Fixed64.Zero, (z - scene.Position(i).Y) / dt));
            }
        }

        private Fixed64 Destination(FormationScale scale, int rank)
        {
            // Each batch moves two ranks. Unreplaced ranks still rest at the exit.
            if (Batch && rank >= Tick * (scale.Count / 4) || Travel >= Hz)
                return scale.Slot(rank, scale.Travel).Y;
            if (Travel <= 0)
                return scale.Slot(rank, 0).Y;

            // Sample the original 32 Hz route at the requested elapsed time.
            // Use even raw coordinates to preserve the exact four-way query tie.
            int tick = Math.DivRem(Travel * Rate, Hz, out int part);
            Fixed64 start = scale.Slot(rank, tick).Y;
            Fixed64 end = scale.Slot(rank, tick + 1).Y;
            Fixed64 z = start + (end - start) * Fixed64.FromFraction(part, Hz);
            return Fixed64.FromRaw(z.m_rawValue & ~1L);
        }

        internal SustainedWork Observe(PlanarFormation scene, FormationScale scale, int frame,
            ChronicleHash? query, bool detailed)
        {
            var world = scene.Context;
            int registered = world.Physics2D.BodyCount;
            Require(registered == scale.Count && world.Physics2D.ColliderCount == registered + 2,
                frame, "incorrect formation or gate population");
            int awake = 0, moving = 0, inside = 0, cleared = 0, peak = 0;
            for (int rank = 0; rank < scale.Count; rank += scale.Width)
            {
                Fixed64 z = Destination(scale, rank);
                for (int i = rank; i < rank + scale.Width; i++)
                {
                    var p = scene.Position(i);
                    Require(p.Y == z && p.X == (Fixed64)(2 * (i - rank) + 1 - scale.Width),
                        frame, "unit missed its formation slot");
                    if (!scene.Sleeping(i))
                        awake++;
                    if (scene.Moving(i))
                        moving++;
                    if (detailed)
                        peak = Math.Max(peak, scene.Occupancy(i, frame));
                    if (p.Y > (Fixed64)5 + Fixed64.Half)
                        cleared++;
                    else if (p.Y >= Fixed64.Half)
                    {
                        scale.CheckClearance(frame, i, p.X);
                        inside++;
                    }
                }
            }
            Require(moving == (Marching ? registered : 0), frame, "unexpected moving population");
            if (Travel <= Hz || Travel > Hz + 16)
                Require(awake == moving, frame, "unexpected wake or sleep count");
            if (Travel >= Hz)
                Require(cleared == registered, frame, "formation did not clear the gate");
            int commanded = Marching || Travel == Hz + 1 ? registered : 0;
            return new SustainedWork(registered, awake, commanded, moving, world.Collisions2D.ActivePartitionCount,
                scene.CheckPhysics(frame), query.HasValue ? 2 : 0, query, Peak: peak,
                Hits: query.HasValue ? 5 : 0, Occupants: inside, Replaced: Replaced(registered), Cleared: cleared);
        }
    }
}
