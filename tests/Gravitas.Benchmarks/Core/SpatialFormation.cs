using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using SwiftCollections;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed class SpatialFormation : FormationWorkload
{
    private readonly SolidBody[] _actors = new SolidBody[Count];
    private readonly LSCollider _floor;
    private readonly SwiftList<Physics3DHit> _selection = new(8);
    private readonly SwiftList<Physics3DHit> _targets = new(4);

    internal SpatialFormation(GravitasWorldContext world) : base(world)
    {
        world.Environment.Gravity = Fixed64.FromFraction(49, 5);
        _floor = Strategy3DWorkload.Box(world, new Vector3d(0, -1, 16), new Vector3d(88, 2, 104), layer: 1);
        foreach (int x in new[] { -26, 26 })
            Strategy3DWorkload.Box(world, new Vector3d(x, 2, 21), new Vector3d(32, 4, 8), layer: 1);
        for (int i = 0; i < Count; i++)
        {
            _actors[i] = Strategy3DWorkload.Sphere(world, Slot(i, 0).ToVector3d(Fixed64.Half), Fixed64.Half);
            _actors[i].Sleep();
        }
    }

    protected override void Drive(int slot, Vector2d velocity)
    {
        var actor = _actors[slot];
        actor.AddLinearImpulse((velocity - actor.LinearVelocity.ToVector2d()).ToVector3d(Fixed64.Zero));
    }

    protected override Vector2d Position(int slot) => _actors[slot].Position3d.ToVector2d();
    protected override bool Moving(int slot) => _actors[slot].LinearVelocity.ToVector2d() != Vector2d.Zero;
    protected override bool Sleeping(int slot) => _actors[slot].IsSleeping;
    protected override int Id(int slot) => _actors[slot].Collider.Id;

    protected override void Query()
    {
        Context.Query3D.OverlapCircleAll(SelectionCenter.ToVector3d(Fixed64.Half), Fixed64.One, Units, _selection);
        Context.Query3D.OverlapCircleAll(TargetCenter.ToVector3d(Fixed64.Half), Fixed64.Quarter, Units, _targets);
    }

    protected override void CheckQueries(int frame, ref ChronicleHashWriter writer)
    {
        Require(_selection.Count == 4 && _targets.Count == 1, frame, "unexpected query counts");
        CheckIds(frame, _selection[0].Collider.Id, _selection[1].Collider.Id,
            _selection[2].Collider.Id, _selection[3].Collider.Id, _targets[0].Collider.Id);
        Strategy3DWorkload.WriteHits(ref writer, _selection);
        Strategy3DWorkload.WriteHits(ref writer, _targets);
    }

    protected override int CheckPhysics(int frame)
    {
        Require(Context.Physics.BodyCount == Count, frame, "incorrect spatial population");
        int supported = 0;
        foreach (var actor in _actors)
        {
            Require((actor.Position3d.Y - Fixed64.Half).Abs() <= Fixed64.FromFraction(1, 16),
                frame, "unit left the floor support band");
            bool touching = Strategy3DWorkload.IsTouching(actor.Collider, _floor, frame);
            Require(actor.IsSleeping || touching, frame, "awake unit lost floor contact");
            if (touching)
                supported++;
        }
        return supported;
    }
}
