using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;
using Gravitas.Support;
using static Gravitas.Benchmarks.StrategyWorkload;

namespace Gravitas.Benchmarks;

internal sealed partial class VolleyWorkload
{
    private const int Columns = 128;
    private const int Speed = 128;
    private const int StartZ = 36;
    private const int Height = 4;
    private static readonly Fixed64 Radius = Fixed64.FromFraction(1, 32);
    private readonly int[] _targets = new int[Columns];
    private readonly SolidBody[] _shots3D;
    private readonly SolidBody2D[] _shots2D;
    private readonly SolidBody[] _moving3D;
    private readonly SolidBody2D[] _moving2D;

    private static Fixed64 Center(int column) => Fixed64.FromFraction(2 * column + 1 - Columns, 2);

    // Permute each row to distribute smaller cohorts across the front.
    private static int Column(int slot) => slot * 17 % Columns;

    private Vector2d LaunchPosition(int slot)
    {
        int file = slot / Columns;
        Fixed64 offset = Fixed64.FromFraction(2 * file + 1 - _count / Columns, 32);
        return new Vector2d(Center(Column(slot)) + offset, (Fixed64)StartZ);
    }

    private void BuildRange()
    {
        for (int column = 0; column < Columns; column += 4)
        {
            _targets[column] = Box(column, 50, Fixed64.One, false);
            _targets[column + 1] = Box(column + 1, 50, Fixed64.One, true);
            Box(column + 2, 50, Fixed64.One, false);
            _targets[column + 2] = Box(column + 2, 49, Fixed64.Quarter, false);
            _targets[column + 3] = -1;
        }
    }

    private int Box(int column, int near, Fixed64 depth, bool moving)
    {
        var position = new Vector2d(Center(column), (Fixed64)near + depth * Fixed64.Half);
        var size = new Vector2d(Fixed64.FromFraction(3, 4), depth);
        var mobility = moving ? PhysicsMobilityType.Kinematic : PhysicsMobilityType.Static;
        if (_spatial)
        {
            var collider = new LSCuboidCollider(ColliderShapeDefinition.Cuboid(
                size.ToVector3d(Fixed64.One), PhysicsMaterial.Frictionless)) { Layer = new PhysicsLayer(1) };
            var body = Strategy3DWorkload.Register(_world, position.ToVector3d((Fixed64)Height), collider, mobility);
            if (moving)
                _moving3D[column / 4] = body;
            return collider.Id;
        }
        else
        {
            var collider = new LSAABBoxCollider2D(size)
                { Layer = new PhysicsLayer(1), Material = PhysicsMaterial.Frictionless };
            var body = Strategy2DWorkload.Register(_world, position, collider, mobility);
            if (moving)
                _moving2D[column / 4] = body;
            return collider.Id;
        }
    }

    private static Vector2d MovingCenter(int i, int frame) =>
        new(Center(i * 4 + 1) + Fixed64.FromFraction(frame % 2 == 0 ? -1 : 1, 16),
            Fixed64.FromFraction(101, 2));

    private void MoveTargets(int frame)
    {
        for (int i = 0; i < Columns / 4; i++)
        {
            var p = MovingCenter(i, frame);
            if (_spatial)
                _moving3D[i].Agent.Transform.LocalPosition = p.ToVector3d((Fixed64)Height);
            else
                _moving2D[i].Agent.Transform.LocalPosition = p.ToVector3d(Fixed64.Zero);
        }
    }

    private void Launch(int slot, bool reuse)
    {
        Vector2d start = LaunchPosition(slot);
        if (_spatial)
        {
            var p = start.ToVector3d((Fixed64)Height);
            if (reuse)
                _shots3D[slot].Initialize(p, FixedQuaternion.Identity);
            else
                _shots3D[slot] = CreateSpatialShot(slot, p);
            _shots3D[slot].AddLinearImpulse(new Vector3d(0, 0, Speed));
        }
        else
        {
            if (reuse)
                _shots2D[slot].Initialize(start);
            else
                _shots2D[slot] = CreatePlanarShot(slot, start);
            _shots2D[slot].AddLinearImpulse(new Vector2d(0, Speed));
        }
    }

    private SolidBody CreateSpatialShot(int slot, Vector3d start)
    {
        var collider = new LSSphereCollider(ColliderShapeDefinition.Sphere(Radius, PhysicsMaterial.Frictionless))
            { Layer = new PhysicsLayer(2), IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(2) };
        collider.OnContactEnter += other => Hit(slot, other.Collider.Id);
        var body = Strategy3DWorkload.Register(_world, start, collider, PhysicsMobilityType.Dynamic);
        body.GravityScale = Fixed64.Zero;
        body.ContinuousCollisionMode = _mode;
        return body;
    }

    private SolidBody2D CreatePlanarShot(int slot, Vector2d start)
    {
        var collider = new LSCircleCollider2D(Radius)
        {
            Layer = new PhysicsLayer(2), IgnoredCollisionLayers = PhysicsLayerMask.FromLayer(2),
            Material = PhysicsMaterial.Frictionless
        };
        collider.OnContactEnter += other => Hit(slot, other.Collider.Id);
        var body = Strategy2DWorkload.Register(_world, start, collider, PhysicsMobilityType.Dynamic);
        body.ContinuousCollisionMode = _mode;
        return body;
    }

    private void Retire(int slot, int frame)
    {
        if (_spatial)
        {
            var shot = _shots3D[slot];
            shot.Deactivate();
            Require(!shot.Active && shot.DynamicId < 0 && shot.Collider.Id < 0, frame, "spatial shot remained registered");
        }
        else
        {
            var shot = _shots2D[slot];
            shot.Deactivate();
            Require(!shot.Active && shot.DynamicId < 0 && shot.Collider.Id < 0, frame, "planar shot remained registered");
        }
    }
}
