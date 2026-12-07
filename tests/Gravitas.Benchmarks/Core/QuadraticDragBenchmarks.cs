using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;

namespace Gravitas.Benchmarks;

[MemoryDiagnoser]
public class QuadraticDragBenchmarks
{
    private const int BodyCount = 64;
    private static readonly Vector3d Impulse = new(Fixed64.FromFraction(3, 8), -Fixed64.Quarter, Fixed64.FromFraction(1, 8));
    private readonly SolidBody[] _bodies = new SolidBody[BodyCount];
    private readonly Vector3d[] _positions = new Vector3d[BodyCount];
    private GravitasWorldContext _context;

    [Params("Sphere", "Cuboid")]
    public string Shape { get; set; }

    [Params(false, true)]
    public bool Quadratic { get; set; }

    [GlobalSetup]
    public void Setup()
    {
        _context = BenchmarkPhysicsScene.CreateContext(80);
        _context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        _context.SetFrameRate(64);
        _context.Environment.Gravity = Fixed64.Zero;
        _context.Environment.AirDensity = Fixed64.One;
        _context.Environment.DampingFactor = Fixed64.Zero;
        for (int i = 0; i < BodyCount; i++)
        {
            Vector3d position = new(i % 8 * 8, 0, i / 8 * 8);
            LSCollider collider = Shape == "Sphere" ? new LSSphereCollider() : new LSCuboidCollider { Size = new Vector3d(1, 2, 3) };
            collider.Material = PhysicsMaterial.Frictionless;
            var body = new SolidBody(new BenchmarkMatterAgent(_context, position), collider)
            {
                Mass = i % 2 == 0 ? Fixed64.One : (Fixed64)4,
                SleepEnabled = false,
                AngularDragCoefficient = Fixed64.Zero,
                LinearDragCoefficient = Fixed64.One
            };
            if (Quadratic)
            {
                body.LinearDragMode = LinearDragMode.Quadratic;
                body.QuadraticDragCoefficient = Fixed64.One;
            }
            body.Initialize(position, FixedQuaternion.Identity);
            body.UseManualGrounding();
            _positions[i] = position;
            _bodies[i] = body;
        }

        for (int i = 0; i < 32; i++)
            ResetAndStep64();
        Validate();
    }

    [Benchmark]
    public long ResetAndStep64()
    {
        for (int i = 0; i < BodyCount; i++)
        {
            SolidBody body = _bodies[i];
            body.ResetPosition(_positions[i], FixedQuaternion.Identity);
            body.AddLinearImpulse(Impulse * body.Mass);
        }
        _context.Simulate();
        _context.LateSimulate();

        long checksum = 0;
        foreach (SolidBody body in _bodies)
            checksum += body.LinearVelocity.X.m_rawValue ^ body.LinearVelocity.Y.m_rawValue ^ body.LinearVelocity.Z.m_rawValue;
        return checksum;
    }

    public void Validate()
    {
        Fixed64 light = _bodies[0].LinearVelocity.X;
        Fixed64 heavy = _bodies[1].LinearVelocity.X;
        if (light <= Fixed64.Zero || heavy >= Impulse.X || (Quadratic ? light >= heavy : light != heavy))
            throw new InvalidOperationException("The drag workload did not produce the expected bounded mass response.");
    }

    [GlobalCleanup]
    public void Cleanup() => _context.Dispose();
}
