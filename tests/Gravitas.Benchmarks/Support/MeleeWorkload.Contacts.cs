using System;
using System.Linq;
using Chronicler.Hashing;
using FixedMathSharp;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed partial class MeleeWorkload
{
    private readonly int[] _parents;
    private readonly bool[] _engaged;
    private readonly Vector2d[] _previous;

    private Vector3d Center(int i) => _spatial == null
        ? _planar[i].Position.ToVector3d(Fixed64.Zero) : _spatial[i].Position3d;

    private int Root(int i)
    {
        while (_parents[i] >= 0)
            i = _parents[i];
        return i;
    }

    private Frame Observe(int frame, int phase, ChronicleHash? query, bool hash)
    {
        int awake = 0, moving = 0, edges = 0, opposing = 0, largest = 1;
        Fixed64 depth = default, residual = default, displacement = default;
        bool pressing = phase >= Impact && phase <= Hold;
        Require(_world.Physics.BodyCount + _world.Physics2D.BodyCount == _count, frame, "missing actors");
        Array.Fill(_parents, -1);
        Array.Clear(_engaged);
        for (int i = 0; i < _count; i++)
        {
            var p = Center(i);
            if (_previous[i] != p.ToVector2d()) moving++;
            _previous[i] = p.ToVector2d();
            Require(i < _count / 2 ? p.Z < Fixed64.Zero : p.Z > Fixed64.Zero, frame, "unit crossed the front");
            if (pressing)
            {
                var target = Slot(i, 9);
                if (Rank(i) == 0)
                    Require(p.Z.Abs() > target.Y.Abs(), frame, "opposing rank failed to block advance");
                displacement = FixedMath.Max(displacement, (p.ToVector2d() - target).Magnitude);
            }
            if (phase >= Return)
                Require(p.ToVector2d() == Slot(i, 0), frame, "withdrawal missed home slot");

            if (_spatial == null)
            {
                var body = _planar[i];
                if (!body.IsSleeping) awake++;
                if (body.Collider.CollisionPairs is { } pairs)
                    foreach (var entry in pairs)
                    {
                        var pair = entry.Value;
                        if (pair.LastFrame == frame && pair.IsColliding && pair.Manifold.Count > 0)
                            Join(pair.ColliderA.Body.DynamicId, pair.ColliderB.Body.DynamicId, pair.Manifold[0].Depth);
                    }
            }
            else
            {
                var body = _spatial[i];
                if (!body.IsSleeping) awake++;
                Require((p.Y - Fixed64.Half).Abs() <= Fixed64.FromFraction(1, 16) &&
                    (body.IsSleeping || Strategy3DWorkload.IsTouching(body.Collider, _floor, frame)),
                    frame, "unit lost floor support");
                if (body.Collider.CollisionPairs is { } pairs)
                    foreach (var entry in pairs)
                    {
                        var pair = entry.Value;
                        if (pair.Active && pair.LastFrame == frame && pair.Manifold.HasContact &&
                            pair.ColliderA != _floor && pair.ColliderB != _floor)
                            Join(pair.ColliderA.Body.DynamicId, pair.ColliderB.Body.DynamicId, pair.Manifold[0].Depth);
                    }
            }
        }
        int engaged = _engaged.Count(x => x);
        if (opposing != (pressing ? _width : 0) || engaged != 2 * opposing ||
            pressing && (_parents.Count(x => x < 0) != _width / _files || largest != _count * _files / _width))
            throw new InvalidOperationException($"Frame {frame}: {opposing}/{_width} opposing, {engaged} engaged, largest {largest}");
        Require(residual <= Fixed64.FromFraction(1, 16) && displacement <= Fixed64.FromFraction(1, 8),
            frame, "excess penetration or slot displacement");
        if (phase > Warmup && phase <= Return)
            Require(awake == _count, frame, "missing active units");
        if (phase <= Warmup || phase > Return + 16)
            Require(awake == 0 && moving == 0 && edges == 0, frame, "encounter did not rest");
        return new Frame(hash ? _world.ComputeReplayHash() : default, query, awake, moving, edges, engaged, largest,
            depth, residual, displacement, _world.Collisions.ActivePartitionCount + _world.Collisions2D.ActivePartitionCount,
            query.HasValue ? _queries : 0, query.HasValue ? _hits : 0, query.HasValue ? _strikes : 0);

        // Only owning pair dictionaries are visited. Allied edges connect the
        // pressure graph, but only opposing endpoints count as directly engaged.
        void Join(int a, int b, Fixed64 penetration)
        {
            edges++;
            Require(a % _width / _files == b % _width / _files, frame, "contact crossed strips");
            if ((a < _count / 2) != (b < _count / 2))
            {
                Require(Rank(a) == 0 && Rank(b) == 0 && a % _width == b % _width, frame, "wrong opposing file");
                opposing++;
                _engaged[a] = _engaged[b] = true;
            }
            depth = FixedMath.Max(depth, penetration);
            residual = FixedMath.Max(residual, Fixed64.One - (Center(a) - Center(b)).Magnitude);
            int x = Root(a), y = Root(b);
            if (x == y)
                return;
            if (_parents[x] > _parents[y])
                (x, y) = (y, x);
            _parents[x] += _parents[y];
            _parents[y] = x;
            largest = Math.Max(largest, -_parents[x]);
        }
    }

    private readonly record struct Frame(ChronicleHash State, ChronicleHash? Queries,
        int Awake, int Moving, int Contacts, int Engaged, int Largest, Fixed64 Depth, Fixed64 Residual,
        Fixed64 Displacement, int Partitions, int Scans, int Hits, int Strikes);

    private static void Report(Frame[] frames, FrameTiming[] timings, int count)
    {
        Console.WriteLine($"Registered {count}. Physics cap 10 ms, scenario ceiling 31.25 ms, host unassessed.");
        Stage("approach", Warmup + 1, Impact - 1);
        Stage("impact", Impact, Impact);
        Stage("hold", Impact + 1, Hold);
        Stage("withdraw", Hold + 1, Return);
        Stage("settle", Return + 1, Return + 16);
        Stage("recovered", Return + 17, Last);
        Stage("overall", Warmup + 1, Last);
        FormationBudget.WriteBacklog(timings.AsSpan(Warmup));
        if (Environment.GetEnvironmentVariable("GRAVITAS_STRATEGY_FRAME_CSV") == "1")
        {
            Console.WriteLine("frame,physics_ms,scenario_ms,physics_bytes,scenario_bytes,awake,commanded,moving,contacts,engaged,largest,depth,residual,displacement,partitions,queries,hits,strikes");
            for (int i = Warmup; i < Last; i++)
            {
                var t = timings[i];
                var r = frames[i];
                Console.Write(FormattableString.Invariant(
                    $"{i + 1},{Milliseconds(t.StepTicks):F6},{Milliseconds(t.FrameTicks):F6},{t.StepBytes},{t.FrameBytes},"));
                Console.WriteLine(FormattableString.Invariant(
                    $"{r.Awake},{(i <= Return ? count : 0)},{r.Moving},{r.Contacts},{r.Engaged},{r.Largest},{(double)r.Depth:F6},{(double)r.Residual:F6},{(double)r.Displacement:F6},{r.Partitions},{r.Scans},{r.Hits},{r.Strikes}"));
            }
        }

        void Stage(string name, int first, int last)
        {
            var rows = frames[(first - 1)..last];
            Console.WriteLine($"{name} {first}-{last} peaks: awake {rows.Max(r => r.Awake)}, moving {rows.Max(r => r.Moving)}, " +
                $"contacts {rows.Max(r => r.Contacts)}, engaged {rows.Max(r => r.Engaged)}, largest {rows.Max(r => r.Largest)}, " +
                $"depth {rows.Max(r => r.Depth)}, residual {rows.Max(r => r.Residual)}, displacement {rows.Max(r => r.Displacement)}. " +
                $"Queries {rows.Sum(r => r.Scans)}, hits {rows.Sum(r => r.Hits)}, strikes {rows.Sum(r => r.Strikes)}");
            FormationBudget.Windows(first, timings[(first - 1)..last]);
        }
    }
}
