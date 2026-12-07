using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;

namespace Gravitas.Benchmarks;

[MemoryDiagnoser]
public class PlanarCargoDragBenchmarks
{
    private const int BodyCount = 64;
    private readonly SolidBody2D[] _cargo = new SolidBody2D[BodyCount];
    private readonly Vector2d[] _positions = new Vector2d[BodyCount];
    private readonly Vector2d[] _impulses = new Vector2d[BodyCount];
    private GravitasWorldContext _context;

    [Params(PhysicsRuntimeMode.TwoD, PhysicsRuntimeMode.Mixed)]
    public PhysicsRuntimeMode Mode { get; set; }

    [Params(false, true)]
    public bool Quadratic { get; set; }

    [GlobalSetup]
    public void Setup()
    {
        _context = BenchmarkPhysicsScene.CreateContext(80);
        _context.Settings.RuntimeMode = Mode;
        _context.SetFrameRate(64);
        _context.Environment.AirDensity = Fixed64.One;
        _context.Environment.DampingFactor = Fixed64.Zero;

        for (int i = 0; i < BodyCount; i++)
        {
            Vector2d position = new(i % 8 * 8, i / 8 * 8);
            LSCollider2D collider = i % 2 == 0 ? new LSCircleCollider2D(Fixed64.Half)
                : new LSCapsuleCollider2D(Fixed64.Quarter, Fixed64.Two);
            collider.Material = PhysicsMaterial.Frictionless;
            var body = new SolidBody2D(new BenchmarkMatterAgent(_context, Spatial(position)), collider)
            {
                Mass = (i & 2) == 0 ? Fixed64.One : (Fixed64)4,
                SleepEnabled = false,
                LinearDragCoefficient = Fixed64.FromFraction(64, 33)
            };
            if (Quadratic)
            {
                body.LinearDragMode = LinearDragMode.Quadratic;
                body.QuadraticDragCoefficient = Fixed64.One;
                body.QuadraticDragReferenceDepth = (i & 4) == 0 ? Fixed64.Half : Fixed64.One;
            }
            body.Initialize(position, Fixed64.Zero);
            body.UseManualGrounding();
            _positions[i] = position;
            _impulses[i] = Vector2d.Right * body.Mass * (i % 2 == 0 ? (Fixed64)8 : Fixed64.Two);
            _cargo[i] = body;

            // One column of the load meets a stationary stop. The other 56
            // cargo bodies exercise the same drag law in free motion.
            if (i % 8 == 0)
                CreateStop(position + Vector2d.Right * Fixed64.FromFraction(17, 16));
        }

        for (int step = 0; step < 32; step++)
            ResetAndStep64();
        Validate();
    }

    private void CreateStop(Vector2d position)
    {
        if (Mode == PhysicsRuntimeMode.Mixed)
        {
            var collider = new LSCuboidCollider { Size = Vector3d.One, Material = PhysicsMaterial.Frictionless };
            new SolidBody(new BenchmarkMatterAgent(_context, Spatial(position)), collider)
                .Initialize(Spatial(position), FixedQuaternion.Identity, PhysicsMobilityType.Static);
        }
        else
        {
            var collider = new LSAABBoxCollider2D(Vector2d.One) { Material = PhysicsMaterial.Frictionless };
            new SolidBody2D(new BenchmarkMatterAgent(_context, Spatial(position)), collider)
                .Initialize(position, Fixed64.Zero, PhysicsMobilityType.Static);
        }
    }

    [Benchmark]
    public long ResetAndStep64()
    {
        for (int i = 0; i < BodyCount; i++)
        {
            _cargo[i].ResetPosition(_positions[i], Fixed64.Zero);
            _cargo[i].AddLinearImpulse(_impulses[i]);
        }
        _context.Simulate();
        _context.LateSimulate();

        long checksum = 0;
        foreach (SolidBody2D body in _cargo)
            checksum += body.Position.X.m_rawValue ^ body.LinearVelocity.X.m_rawValue;
        return checksum;
    }

    public void Validate()
    {
        Fixed64 shallowerHeavy = _cargo[2].LinearVelocity.X;
        Fixed64 deeperHeavy = _cargo[6].LinearVelocity.X;
        if (shallowerHeavy >= (Fixed64)8 || deeperHeavy <= Fixed64.Zero
            || (Quadratic ? shallowerHeavy <= deeperHeavy : shallowerHeavy != deeperHeavy)
            || _cargo[0].LinearVelocity.X >= shallowerHeavy)
            throw new InvalidOperationException("Cargo step did not exercise passive decay, depth, and stop contact.");
    }

    private static Vector3d Spatial(Vector2d position) => new(position.X, Fixed64.Zero, position.Y);

    [GlobalCleanup]
    public void Cleanup() => _context.Dispose();
}
