using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Configuration;

namespace Gravitas.Benchmarks;

[MemoryDiagnoser]
public class RotationalCcdSpacingBenchmarks
{
    private const int MeasuredSteps = 96;
    private GravitasWorldContext _context;

    [Params(PhysicsRuntimeMode.TwoD, PhysicsRuntimeMode.ThreeD)]
    public PhysicsRuntimeMode Mode { get; set; }

    [Params(false, true)]
    public bool ShiftOrigin { get; set; }

    // Sample both admission boundaries and the dense and separated controls.
    [Params(200, 300, 301, 500, 501, 503, 504, 600)]
    public int SpacingHundredths { get; set; }

    [IterationSetup]
    public void Setup()
    {
        _context = BenchmarkEnvironment.PrepareOwnedContext();
        if (!_context.World.TryAddGrid(
            new GridConfiguration(new Vector3d(-8, -4, -8), new Vector3d(100, 4, 100)), out _))
            throw new InvalidOperationException("Unable to create the orbit grid.");

        _context.Settings.RuntimeMode = Mode;
        _context.SetFrameRate(32);
        _context.Environment.Gravity = Fixed64.Zero;
        _context.Environment.AirDensity = Fixed64.Zero;
        _context.Environment.DampingFactor = Fixed64.Zero;

        // Both authorings put the initial shape at the grid point and the pivot one unit right.
        for (int i = 0; i < 64; i++)
        {
            var origin = new Vector3d(Fixed64.FromFraction(i % 16 * SpacingHundredths, 100),
                Fixed64.Zero, Fixed64.FromFraction(i / 16 * SpacingHundredths, 100));
            if (ShiftOrigin)
                origin += Vector3d.Right;
            var agent = new BenchmarkMatterAgent(_context, origin);
            if (Mode == PhysicsRuntimeMode.TwoD)
            {
                var circle = new LSCircleCollider2D(Fixed64.Half)
                {
                    LocalOffset = ShiftOrigin ? Vector2d.Left : Vector2d.Zero
                };
                var body = new SolidBody2D(agent, circle) { Mass = Fixed64.One, SleepEnabled = false };
                body.Initialize(origin.ToVector2d());
                body.LocalCenterOfMassOffset = ShiftOrigin ? Vector2d.Zero : Vector2d.Right;
                body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
                body.ApplyCollisionAngularVelocityDelta(Fixed64.One);
            }
            else
            {
                var sphere = new LSSphereCollider
                {
                    Radius = Fixed64.Half,
                    LocalOffset = ShiftOrigin ? Vector3d.Left : Vector3d.Zero
                };
                var body = new SolidBody(agent, sphere) { Mass = Fixed64.One, SleepEnabled = false };
                body.Initialize(origin, FixedQuaternion.Identity);
                body.UseManualGrounding();
                body.LocalCenterOfMassOffset = ShiftOrigin ? Vector3d.Zero : Vector3d.Right;
                body.ContinuousCollisionMode = ContinuousCollisionMode.Continuous;
                body.ApplyCollisionAngularVelocityDelta(Vector3d.Up);
            }
        }

        // Restart at the same orbital phase for every timed block.
        Step();
        for (int i = 0; i < 40; i++)
            Step();
    }

    [Benchmark(OperationsPerInvoke = MeasuredSteps)]
    public void Orbit()
    {
        for (int i = 0; i < MeasuredSteps; i++)
            Step();
    }

    private void Step()
    {
        _context.Simulate();
        _context.LateSimulate();
    }

    [IterationCleanup]
    public void Cleanup() => _context.Dispose();
}
