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
    private readonly SolidBody2D[] _actors = new SolidBody2D[Count];
    private readonly SwiftList<Physics2DHit> _selection = new(8);
    private readonly SwiftList<Physics2DHit> _targets = new(4);

    internal PlanarFormation(GravitasWorldContext world) : base(world)
    {
        world.Environment.Gravity = Fixed64.Zero;
        foreach (int x in new[] { -26, 26 })
        {
            var wall = new LSAABBoxCollider2D(new Vector2d(32, 8)) { Layer = new PhysicsLayer(1) };
            Strategy2DWorkload.Register(world, new Vector2d(x, 21), wall, PhysicsMobilityType.Static);
        }
        for (int i = 0; i < Count; i++)
        {
            _actors[i] = Strategy2DWorkload.Register(world, Slot(i, 0),
                new LSCircleCollider2D(Fixed64.Half), PhysicsMobilityType.Dynamic);
            _actors[i].Sleep();
        }
    }

    protected override void Drive(int slot, Vector2d velocity) =>
        _actors[slot].AddLinearImpulse(velocity - _actors[slot].LinearVelocity);

    protected override Vector2d Position(int slot) => _actors[slot].Position;
    protected override bool Moving(int slot) => _actors[slot].LinearVelocity != Vector2d.Zero;
    protected override bool Sleeping(int slot) => _actors[slot].IsSleeping;

    protected override void Query()
    {
        Context.Query2D.OverlapCircleAll(SelectionCenter, Fixed64.One, Units, _selection);
        Context.Query2D.OverlapCircleAll(TargetCenter, Fixed64.Quarter, Units, _targets);
    }

    protected override void CheckQueries(int frame, ref ChronicleHashWriter writer)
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
        Require(Context.Physics2D.BodyCount == Count, frame, "incorrect planar population");
        return Context.Physics2D.LastBroadPhaseCandidateCount;
    }
}
