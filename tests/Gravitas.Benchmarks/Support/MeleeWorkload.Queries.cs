using System;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Queries;
using Gravitas.Support;
using SwiftCollections;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed partial class MeleeWorkload
{
    private readonly PhysicsOverlapCircle2DRequest[] _requests2D;
    private readonly PhysicsOverlapCircle3DRequest[] _requests3D;
    private readonly SwiftList<Physics2DHit> _hits2D;
    private readonly SwiftList<Physics3DHit> _hits3D;
    private readonly PhysicsQueryHitRange[] _ranges;
    private readonly int[] _targets;
    private int _queries, _hits, _strikes;

    private int Offset => (int)_world.FrameCount - Impact - 1;
    private int Stride => _attacks == "spread" ? 4 : 1;
    private int Attacker(int index) => index * Stride + Offset % Stride;
    private bool StrikeWindow => _attacks == "spread" || Offset % 4 == 0;

    private int HitSlot(int index) => _spatial == null
        ? _hits2D[index].Collider.Body.DynamicId : _hits3D[index].Collider.Body.DynamicId;

    // Resolve the first enemy in native hit order. Tracking refreshes targets
    // between strikes. Spreading rotates the attacking files across four ticks.
    private void Query()
    {
        var radius = Fixed64.FromFraction(13, 8);
        _queries = _count / Stride;
        for (int j = 0; j < _queries; j++)
        {
            int i = Attacker(j);
            var enemies = PhysicsLayerMask.FromLayer(i < _count / 2 ? 2 : 0);
            if (_spatial == null)
                _requests2D[j] = new(_planar[i].Position, radius, enemies);
            else
                _requests3D[j] = new(_spatial[i].Position3d, radius, enemies);
        }
        _hits = _spatial == null
            ? _world.Query2D.OverlapCircleAllBatch(_requests2D.AsSpan(0, _queries), _hits2D, _ranges)
            : _world.Query3D.OverlapCircleAllBatch(_requests3D.AsSpan(0, _queries), _hits3D, _ranges);
        _strikes = 0;
        for (int j = 0; j < _queries; j++)
        {
            var range = _ranges[j];
            _targets[j] = range.HasHits ? HitSlot(range.Start) : -1;
            if (StrikeWindow && range.HasHits)
                _strikes++;
        }
    }

    private static void ObserveQueries(MeleeWorkload scene, int frame, ref ChronicleHashWriter writer)
    {
        int end = 0;
        writer.WriteInt32(scene._queries);
        writer.WriteInt32(scene._strikes);
        for (int j = 0; j < scene._queries; j++)
        {
            int i = scene.Attacker(j);
            var range = scene._ranges[j];
            int enemy = (i + scene._count / 2) % scene._count - scene.Rank(i) * scene._width;
            // At 2.125 centre reach, the first rank sees its opposite,
            // adjacent files and the next rank. Rank two sees only its opposite.
            int file = i % scene._queryFiles;
            int left = file == 0 ? 0 : 1;
            int right = file == scene._queryFiles - 1 ? 0 : 1;
            int expected = scene.Rank(i) switch { 0 => 2 + left + right, 1 => 1, _ => 0 };
            Require(range.Start == end && range.Count == expected, frame, "incorrect melee hit range");
            Require(scene._targets[j] == (expected == 0 ? -1 : enemy), frame, "incorrect nearest enemy");
            for (int k = range.Start; k < range.End; k++)
            {
                int slot = scene.HitSlot(k);
                Require(slot >= enemy - left && slot <= enemy + right || slot == enemy + scene._width,
                    frame, "unexpected melee target");
                for (int h = range.Start; h < k; h++)
                    Require(slot != scene.HitSlot(h), frame, "duplicate melee target");
            }
            writer.WriteInt32(i);
            writer.WriteInt32(range.Count);
            writer.WriteInt32(scene._targets[j]);
            end = range.End;
        }
        Require(end == scene._hits, frame, "unclaimed melee hits");
        if (scene._spatial == null)
            Strategy2DWorkload.WriteHits(ref writer, scene._hits2D);
        else
            Strategy3DWorkload.WriteHits(ref writer, scene._hits3D);
    }
}
