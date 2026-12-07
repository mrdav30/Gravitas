using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Materials;

namespace Gravitas.Benchmarks;

// Measure identical command and full-step workloads with planar dissipation
// enabled or disabled. The mixed cases also register a spatial collider.
[MemoryDiagnoser]
public class PlanarBodyDissipationBenchmarks
{
    private const int BodyCount = 64;
    private static readonly Fixed64 Rotation = Fixed64.Pi / 6;
    private GravitasWorldContext _context;
    private SolidBody2D[] _bodies;
    private Vector2d[] _positions;
    private Fixed64[] _angularImpulses;

    [Params("TwoDOff", "TwoDOn", "MixedOff", "MixedOn")]
    public string Scenario { get; set; }

    [GlobalSetup]
    public void Setup()
    {
        bool mixed = Scenario.StartsWith("Mixed", StringComparison.Ordinal);
        _context = BenchmarkPhysicsScene.CreateContext(80);
        _context.Settings.RuntimeMode = mixed ? PhysicsRuntimeMode.Mixed : PhysicsRuntimeMode.TwoD;
        _context.SetFrameRate(64);
        _context.Environment.AirDensity = Fixed64.One;
        _context.Environment.DampingFactor = Fixed64.Quarter;
        if (mixed)
        {
            var position = new Vector3d(-4, 0, -4);
            var spatial = new SolidBody(new BenchmarkMatterAgent(_context, position), new LSSphereCollider());
            spatial.Initialize(position, FixedQuaternion.Identity, PhysicsMobilityType.Static);
        }

        _bodies = new SolidBody2D[BodyCount];
        _positions = new Vector2d[BodyCount];
        _angularImpulses = new Fixed64[BodyCount];
        for (int i = 0; i < BodyCount; i++)
        {
            Vector2d position = new(i % 8 * 8, i / 8 * 8);
            LSCollider2D collider = i % 2 == 0
                ? new LSCircleCollider2D(Fixed64.Half)
                : new LSCapsuleCollider2D(Fixed64.Quarter, Fixed64.Two);
            collider.Material = PhysicsMaterial.Frictionless;
            var body = new SolidBody2D(new BenchmarkMatterAgent(_context, new Vector3d(position.X, Fixed64.Zero, position.Y)),
                collider)
            {
                Mass = Fixed64.One,
                SleepEnabled = false
            };
            if (Scenario.EndsWith("On", StringComparison.Ordinal))
            {
                body.LinearDragCoefficient = Fixed64.One;
                body.AngularDragCoefficient = Fixed64.One;
                body.AngularDampingScale = Fixed64.One;
            }
            body.Initialize(position, Rotation);
            body.UseManualGrounding();
            _bodies[i] = body;
            _positions[i] = position;
            _angularImpulses[i] = body.MomentOfInertia * Fixed64.Half;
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
            SolidBody2D body = _bodies[i];
            body.ResetPosition(_positions[i], Rotation);
            body.AddLinearImpulse(Vector2d.Right);
            body.AddAngularImpulse(_angularImpulses[i]);
        }
        _context.Simulate();
        _context.LateSimulate();
        long checksum = 0;
        foreach (SolidBody2D body in _bodies)
            checksum += body.LinearVelocity.X.m_rawValue ^ body.AngularVelocity.m_rawValue;
        return checksum;
    }

    public void Validate()
    {
        bool enabled = Scenario.EndsWith("On", StringComparison.Ordinal);
        foreach (SolidBody2D body in _bodies)
        {
            Fixed64 speed = body.LinearVelocity.X;
            Fixed64 spin = body.AngularVelocity;
            bool valid = enabled
                ? speed > Fixed64.Zero && speed < Fixed64.One && spin > Fixed64.Zero && spin < Fixed64.Half
                : speed == Fixed64.One && (spin - Fixed64.Half).Abs() <= Fixed64.Epsilon;
            if (!valid || body.LinearVelocity.Y != Fixed64.Zero)
                throw new InvalidOperationException("The planar benchmark did not preserve the expected bounded motion.");
        }
    }

    [GlobalCleanup]
    public void Cleanup() => _context?.Dispose();
}
