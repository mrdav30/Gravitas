using System;
using System.Diagnostics;
using System.Globalization;
using System.Linq;
using System.Runtime.CompilerServices;
using System.Threading;
using Chronicler.Hashing;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal readonly record struct SustainedWork(int Registered, int Awake, int Commanded, int Moving,
    int Partitions, int Pairs, int Queries, ChronicleHash? QueryHash, int Peak = 0,
    int Live = 0, int Hits = 0, int Toi = 0, int Islands = 0, int Handoffs = 0,
    ChronicleHash Order = default, int Seen = 0, int Occupants = 0, int Enters = 0,
    int Replaced = 0, int Cleared = 0, int Misses = 0, int IslandIterations = 0);

// Run each pass in its own process. Expensive state capture and forced collections
// belong to replay. Both passes observe ordered work and the terminal state.
internal sealed class SustainedRun
{
    internal const string Usage = "sustain replay|measure (formation 20|30|32 [reuse] | volley-2d [auto] | volley-3d 512|1024 [auto] | melee-2d|melee-3d 128|256|512|1024 [split|narrow|files-1|files-2|files-4|files-8] | arena-2d|arena-3d 64|128 dispersed|objective [no-fire|stagger] | " + BattleWorkload.Usage + ")";
    private const int Warmup = FormationWorkload.Warmup;
    private readonly record struct Row(string Stage, FrameTiming Timing, SustainedWork Work, ChronicleHash State);
    private readonly Row[] _rows;
    private readonly int _cycle;
    private readonly Process _process;
    private readonly long _startupBytes = GC.GetAllocatedBytesForCurrentThread();
    private int _frame;
    private int _paceFrom;
    private long _loadStart, _loadBytes, _readyTicks, _readyBytes;

    internal GravitasWorldContext World { get; private set; }
    internal bool Rehearsing { get; private set; }
    internal int Last { get; private set; }
    internal int Rate { get; }
    internal bool Measured { get; }
    internal bool Detailed => !Measured;

    private SustainedRun(Process process, bool measured, int rate, int cycle, int cycles)
    {
        _process = process;
        Measured = measured;
        Rate = rate;
        _cycle = cycle;
        Last = Warmup + cycle * cycles;
        _rows = new Row[Last];
    }

    internal static int Execute(string[] args)
    {
        try
        {
            return Dispatch(args);
        }
        catch (InvalidOperationException error)
        {
            Console.Error.WriteLine($"Sustained quality check failed: {error.Message}");
            return 2;
        }
    }

    private static int Dispatch(string[] args)
    {
        if (args is [_, "replay" or "measure", ..])
        {
            switch (args[2..])
            {
                case ["battle-2d" or "battle-3d", "128" or "256" or "512" or "1024" or "2048",
                    "open" or "deep" or "choke" or "packed",
                    "march" or "melee" or "fire" or "reuse" or "fresh" or "half" or "track", "off" or "digest"]:
                    return Run(32, 64, 250, run => BattleWorkload.Sustain(run, args));
                case ["formation", "20" or "30" or "32"]:
                case ["formation", "20" or "30" or "32", "reuse"]:
                    int rate = int.Parse(args[3], CultureInfo.InvariantCulture);
                    return Run(rate, rate * 20, 25, run => FormationWorkload.Sustain(run, reuse: args.Length == 5));
                case ["melee-2d" or "melee-3d", "128" or "256" or "512" or "1024"]:
                case ["melee-2d" or "melee-3d", "128" or "256" or "512" or "1024",
                    "split" or "narrow" or "files-1" or "files-2" or "files-4" or "files-8"]:
                    return Run(32, 64, 250, run => MeleeWorkload.Sustain(run, args[2] == "melee-3d",
                        int.Parse(args[3], CultureInfo.InvariantCulture), args.Length == 5 ? args[4] : "shared"));
                case ["volley-2d"]:
                case ["volley-2d", "auto"]:
                    return Run(32, 64, 250, run => VolleyWorkload.Sustain(run, spatial: false, count: 128,
                        automatic: args.Length == 4));
                case ["volley-3d", "512" or "1024"]:
                case ["volley-3d", "512" or "1024", "auto"]:
                    return Run(32, 64, 250, run => VolleyWorkload.Sustain(run, spatial: true,
                        count: int.Parse(args[3], CultureInfo.InvariantCulture), automatic: args.Length == 5));
                case ["arena-2d" or "arena-3d", "64" or "128", "dispersed" or "objective"]:
                case ["arena-2d" or "arena-3d", "64" or "128", "dispersed" or "objective", "no-fire" or "stagger"]:
                    return Run(60, 180, 56, run => ArenaWorkload.Sustain(run, args[2] == "arena-3d",
                        int.Parse(args[3], CultureInfo.InvariantCulture), args[4] == "objective",
                        args.Length == 5 ? null : args[5]));
            }
        }
        Console.Error.WriteLine(Usage);
        return 1;

        int Run(int rate, int cycle, int cycles, Action<SustainedRun> play)
        {
            const int MaxCycles = 4096;
            string count = Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_SOAK_CYCLES");
            if (count != null && (!int.TryParse(count, NumberStyles.None, CultureInfo.InvariantCulture, out cycles)
                || cycles is < 1 or > MaxCycles))
            {
                Console.Error.WriteLine($"GRAVITAS_STRATEGY_SOAK_CYCLES must be an integer from 1 to {MaxCycles}.");
                return 1;
            }

            // A rehearsal may need more bursts than the match we want to measure.
            // Record skips its samples, so the match storage stays the same size.
            int maxRehearsal = Warmup + cycle * MaxCycles;
            int rehearsal = 0;
            string prefix = Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_REHEARSAL_FRAMES");
            if (prefix != null && (!int.TryParse(prefix, NumberStyles.None, CultureInfo.InvariantCulture, out rehearsal)
                || rehearsal != 0 && (rehearsal < Warmup || rehearsal > maxRehearsal)))
            {
                Console.Error.WriteLine($"GRAVITAS_STRATEGY_REHEARSAL_FRAMES must be 0 or {Warmup} through {maxRehearsal}.");
                return 1;
            }
            using var process = Process.GetCurrentProcess();
            var run = new SustainedRun(process, args[1] == "measure", rate, cycle, cycles);
            string pace = Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_PACE_FROM");
            if (run.Measured && pace != null &&
                (!int.TryParse(pace, NumberStyles.None, CultureInfo.InvariantCulture, out run._paceFrom)
                || (run._paceFrom != 1 && run._paceFrom != Warmup + 1)))
            {
                Console.Error.WriteLine($"GRAVITAS_STRATEGY_PACE_FROM must be 1 or {Warmup + 1}.");
                return 1;
            }
            string id = $"sustain-{string.Join('-', args[2..])}-{cycles}-v1";
            Console.WriteLine($"{id} {args[1]} {cycles} x {cycle} ticks, {rate} Hz, {Warmup} warmup");
            run.Capture(play, rehearsal);
            run.Report(id);
            return 0;
        }
    }

    private void Capture(Action<SustainedRun> play, int rehearsal)
    {
        int fullLength = Last;
        _loadBytes = GC.GetAllocatedBytesForCurrentThread();
        _loadStart = Stopwatch.GetTimestamp();
        WeakReference practice = null;
        if (rehearsal > 0)
        {
            // Exercise the same commands in a disposable world. Never advance
            // the match clock or include practice frames in its work or replay.
            Rehearsing = true;
            Last = rehearsal;
            practice = Play(play);
            Last = fullLength;
            Rehearsing = false;
        }
        long practiceTicks = Stopwatch.GetTimestamp() - _loadStart;
        long practiceBytes = GC.GetAllocatedBytesForCurrentThread() - _loadBytes;
        if (Detailed)
        {
            Memory("before");
            Require(practice == null || !practice.IsAlive, rehearsal, "rehearsal context retained");
        }
        var previous = Play(play);
        if (rehearsal > 0)
        {
            Console.WriteLine($"Rehearsal {rehearsal} frames including warmup");
            if (Measured)
                Console.WriteLine(FormattableString.Invariant($"Rehearsal including disposal {Milliseconds(practiceTicks):F3} ms, {practiceBytes} B"));
        }
        if (Measured)
        {
            Console.WriteLine(FormattableString.Invariant($"Load through match warmup {Milliseconds(_readyTicks):F3} ms, {_readyBytes} B"));
            return;
        }

        Memory("disposed");
        Require(!previous.IsAlive, Last, "disposed context retained");
        // Keep the same sample storage and pools. Check one complete new
        // cycle against the start of the long session before reporting.
        Last = Warmup + _cycle;
        var fresh = Play(play);
        Last = fullLength;
        Memory("fresh-disposed");
        Require(!fresh.IsAlive, Last, "fresh context retained");
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private WeakReference Play(Action<SustainedRun> play)
    {
        using var world = BenchmarkEnvironment.PrepareOwnedContext();
        World = world;
        _frame = 0;
        play(this);
        Require(_frame == Last, _frame, "incomplete sustained session");
        World = null;
        return new WeakReference(world);
    }

    private void Memory(string label) =>
        StrategySoak.WriteMemory(_process, _startupBytes, label, World, forceCollection: true);

    private int _gen0, _gen1, _gen2, _firstCollection;

    internal void Record(int frame, string stage, FrameTiming timing, SustainedWork work)
    {
        _frame++;
        Require(frame == _frame, frame, "missing sustained tick");
        if (Rehearsing)
            return;
        if (Measured && frame > Warmup && _firstCollection == 0 && GC.CollectionCount(0) != _gen0)
            _firstCollection = frame;
        if (Measured && frame == Last)
        {
            Console.WriteLine($"Measured collections {GC.CollectionCount(0) - _gen0}/{GC.CollectionCount(1) - _gen1}/{GC.CollectionCount(2) - _gen2}");
            if (_firstCollection != 0)
                Console.WriteLine($"First collection observed by frame {_firstCollection}");
        }
        var row = new Row(stage, timing, work, Detailed || frame == Last ? World.ComputeReplayHash() : default);
        ref var sample = ref _rows[frame - 1];
        if (sample.Stage != null)
        {
            Require(sample == row, frame, "fresh world diverged");
            return;
        }
        sample = row;
        if (Detailed)
        {
            int tick = frame - Warmup;
            if (tick == 0 || tick == _cycle || tick == (Last - Warmup) / _cycle / 2 * _cycle || frame == Last)
                Memory($"frame-{frame}");
        }
        else if (frame == Warmup)
        {
            _readyTicks = Stopwatch.GetTimestamp() - _loadStart;
            _readyBytes = GC.GetAllocatedBytesForCurrentThread() - _loadBytes;
            _gen0 = GC.CollectionCount(0);
            _gen1 = GC.CollectionCount(1);
            _gen2 = GC.CollectionCount(2);
        }
        if (_paceFrom != 0 && frame >= _paceFrom && frame < Last)
        {
            // Keep the original epoch through overruns. Checks between scenarios
            // consume real time but stay outside the timed physics and game work.
            long next = ScheduledStart(frame + 1);
            // A coarse sleep can consume nearly the entire 60 Hz interval.
            while (Stopwatch.GetTimestamp() < next)
                Thread.SpinWait(64);
        }
    }

    private long ScheduledStart(int frame) => _rows[_paceFrom - 1].Timing.StartTimestamp
        + (frame - _paceFrom) * Stopwatch.Frequency / Rate;

    private void Report(string id)
    {
        var work = new ChronicleHashWriter();
        var replay = new ChronicleHashWriter();
        work.WriteSection(id, 1);
        replay.WriteSection(id, 1);
        bool csv = Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1";
        if (Measured)
        {
            int cap = Rate switch { 20 => 15, 60 => 5, _ => 10 };
            Console.WriteLine(FormattableString.Invariant($"Physics cap {cap} ms, scenario ceiling {1000.0 / Rate:F3} ms, host unassessed."));
            var samples = _rows.Skip(Warmup).Select(row => row.Timing).ToArray();
            foreach (var stage in Enumerable.Range(Warmup, samples.Length).GroupBy(i => _rows[i].Stage))
            {
                Console.WriteLine(stage.Key);
                FormationBudget.Windows(0, stage.Select(i => _rows[i].Timing).ToArray(), Rate, cap,
                    stage.Select(i => i + 1).ToArray());
            }
            Console.WriteLine("overall");
            FormationBudget.Windows(Warmup + 1, samples, Rate, cap);
            FormationBudget.WriteBacklog(samples, Rate);
            if (_paceFrom != 0)
                ReportPacing(csv);
        }
        if (csv)
            Console.WriteLine("frame,cycle,stage,physics_ms,scenario_ms,physics_bytes,scenario_bytes,registered,awake,commanded,moving,partitions,pairs,queries,query_hash,live,hits,toi,islands,handoffs,order,seen,occupants,enters,replaced,cleared,misses,island_iterations,peak,state");
        for (int i = 0; i < _rows.Length; i++)
        {
            var (stage, t, w, state) = _rows[i];
            string fields = string.Create(CultureInfo.InvariantCulture,
                $"{w.Registered},{w.Awake},{w.Commanded},{w.Moving},{w.Partitions},{w.Pairs},{w.Queries},{w.QueryHash},{w.Live},{w.Hits},{w.Toi},{w.Islands},{w.Handoffs},{w.Order},{w.Seen},{w.Occupants},{w.Enters},{w.Replaced},{w.Cleared},{w.Misses},{w.IslandIterations}");
            work.WriteString(stage);
            work.WriteString(fields);
            replay.WriteUInt64(state.Low);
            replay.WriteUInt64(state.High);
            replay.WriteInt32(w.Peak);
            if (csv && i >= Warmup)
            {
                string windows = Measured ? FormattableString.Invariant(
                    $"{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes}") : ",,,";
                int? peak = Detailed ? w.Peak : null;
                ChronicleHash? hash = Detailed || i == _rows.Length - 1 ? state : null;
                Console.WriteLine($"{i + 1},{(i - Warmup) / _cycle + 1},{stage},{windows},{fields},{peak},{hash}");
            }
        }
        if (Detailed)
            Console.WriteLine($"Replay {replay.ToHash()}");
        Console.WriteLine($"Work {work.ToHash()} terminal {_rows[^1].State}");
    }

    private void ReportPacing(bool csv)
    {
        int late = 0, behind = 0, missed = 0;
        long maxDelay = 0, maxOverrun = 0;
        for (int frame = Warmup + 1; frame <= Last; frame++)
        {
            var timing = _rows[frame - 1].Timing;
            long delay = timing.StartTimestamp - ScheduledStart(frame);
            long deadline = ScheduledStart(frame + 1);
            long overrun = Math.Max(0, timing.StartTimestamp + timing.FrameTicks - deadline);
            if (delay > 0)
                late++;
            if (timing.StartTimestamp >= deadline)
                behind++;
            if (overrun > 0)
                missed++;
            maxDelay = Math.Max(maxDelay, delay);
            maxOverrun = Math.Max(maxOverrun, overrun);
            if (csv)
                Console.WriteLine(FormattableString.Invariant($"pace,{frame},{Milliseconds(delay):F6},{Milliseconds(overrun):F6}"));
        }
        Console.WriteLine($"Paced from frame {_paceFrom}, {Last - Warmup} gameplay ticks, late starts {late}, at least a tick behind {behind}, missed finishes {missed}");
        Console.WriteLine(FormattableString.Invariant($"Max start delay {Milliseconds(maxDelay):F3} ms, max finish overrun {Milliseconds(maxOverrun):F3} ms"));
    }
}

