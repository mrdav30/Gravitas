using System;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using Gravitas.Queries;
using SwiftCollections;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed class PlanarFormation : FormationWorkload
{
    private readonly SolidBody2D[] _actors;
    private readonly SwiftList<Physics2DHit> _selection = new(8);
    private readonly SwiftList<Physics2DHit> _targets = new(4);

    internal PlanarFormation(GravitasWorldContext world, FormationScale scale) : base(world, scale)
    {
        world.Environment.Gravity = Fixed64.Zero;
        foreach (Fixed64 x in Walls())
        {
            var wall = new LSAABBoxCollider2D(new Vector2d(WallWidth, GateDepth)) { Layer = new PhysicsLayer(1) };
            Strategy2DWorkload.Register(world, new Vector2d(x, (Fixed64)GateCenter), wall, PhysicsMobilityType.Static);
        }
        _actors = new SolidBody2D[Count];
        Spawn();
    }

    protected override void Retire(int frame) => Strategy2DWorkload.RetireActors(_actors, 0, frame);

    internal void Replace(int frame, int first, int count, bool reuse)
    {
        Strategy2DWorkload.RetireActors(_actors.AsSpan(0, first + count), first, frame, retain: reuse);
        Require(Context.Physics2D.BodyCount == Count - count, frame, "retirement left registered actors");
        Spawn(first, count);
    }

    protected override void Spawn() => Spawn(0, Count);

    private void Spawn(int first, int count)
    {
        for (int i = first; i < first + count; i++)
        {
            if (_actors[i] == null)
                _actors[i] = Strategy2DWorkload.Register(Context, Slot(i, 0),
                    new LSCircleCollider2D(Fixed64.Half), PhysicsMobilityType.Dynamic);
            else if (!_actors[i].Active)
                _actors[i].Initialize(Slot(i, 0));
            else
                _actors[i].ResetPosition(Slot(i, 0));
            _actors[i].Sleep();
        }
    }

    protected override void Drive(int slot, Vector2d velocity) =>
        _actors[slot].AddLinearImpulse(velocity - _actors[slot].LinearVelocity);

    protected override Vector2d Position(int slot) => _actors[slot].Position;
    protected override bool Moving(int slot) => _actors[slot].LinearVelocity != Vector2d.Zero;
    protected override bool Sleeping(int slot) => _actors[slot].IsSleeping;

    internal int Occupancy(int slot, int frame) =>
        PeakDynamic(Context, _actors[slot].Collider.PartitionCoordinates, false, frame);

    internal override void Query()
    {
        Context.Query2D.OverlapCircleAll(SelectionCenter, Fixed64.One, Units, _selection);
        Context.Query2D.OverlapCircleAll(TargetCenter, Fixed64.Quarter, Units, _targets);
    }

    internal override void CheckQueries(int frame, ref ChronicleHashWriter writer)
    {
        Require(_selection.Count == 4 && _targets.Count == 1, frame, "unexpected query counts");
        CheckIds(frame, _selection[0].Collider.Id, _selection[1].Collider.Id,
            _selection[2].Collider.Id, _selection[3].Collider.Id, _targets[0].Collider.Id);
        Strategy2DWorkload.WriteHits(ref writer, _selection);
        Strategy2DWorkload.WriteHits(ref writer, _targets);
    }

    protected override int Id(int slot) => _actors[slot].Collider.Id;

    protected override int CheckPhysics(int frame)
    {
        return Context.Physics2D.LastBroadPhaseCandidateCount;
    }
}
