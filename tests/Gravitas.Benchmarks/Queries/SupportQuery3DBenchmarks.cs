using System;
using BenchmarkDotNet.Attributes;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Queries;
using Gravitas.Support;

namespace Gravitas.Benchmarks;

[MemoryDiagnoser]
public class SupportQuery3DBenchmarks
{
    private readonly PhysicsQueryScratch _scratch = new(512, 128, 128);
    private readonly PhysicsQueryBudget _budget = new(100_000, 100_000, 100_000);
    private GravitasWorldContext _context;
    private Physics3DSupportQuery _probe;
    private PhysicsQueryBudget _limited;

    [Params("Floor", "SteepFallback", "Compound", "Dense64", "Mesh128")]
    public string Scene { get; set; }

    [GlobalSetup]
    public void Setup()
    {
        _context = BenchmarkPhysicsScene.CreateContext(6);
        _context.Settings.RuntimeMode = PhysicsRuntimeMode.ThreeD;
        // The shared quad lies on the Y/Z plane. Probe along its surface normal.
        var up = Scene == "Mesh128" ? Vector3d.Right : Vector3d.Up;
        var center = up * Fixed64.Two;
        var source = new SolidBody(new BenchmarkMatterAgent(_context, center),
            new LSSphereCollider { Radius = Fixed64.Half });
        source.Initialize(center, FixedQuaternion.Identity, PhysicsMobilityType.Kinematic);
        source.UseManualGrounding();
        _probe = new Physics3DSupportQuery(source.Collider, center, Fixed64.Half, up,
            Fixed64.Two, Fixed64.Half, Fixed64.FromFraction(4, 5), PhysicsLayerMask.All);
        CreateTargets();

        for (int i = 0; i < 8; i++)
        {
            _context.Simulate();
            _context.LateSimulate();
            if (_context.Query3D.QuerySupport(_probe, out var support) != Physics3DSupportQueryStatus.Found
                || _context.Query3D.QuerySupport(_probe, _budget, _scratch, out var bounded, out var work)
                    != PhysicsQueryExecutionStatus.Completed
                || !bounded.HasValue || !support.Equals(bounded.Value) || work.Geometry == 0)
                throw new InvalidOperationException($"Support probes disagree for {Scene}.");

            var hit = support.Hit;
            if (Scene == "SteepFallback"
                ? hit.Normal.Y < _probe.MinimumNormalDot || hit.Normal.Y >= _probe.PreferredNormalDot
                : hit.Normal != up || hit.Point != Vector3d.Zero || hit.Distance != Fixed64.FromFraction(3, 2))
                throw new InvalidOperationException($"Unexpected surface for {Scene}.");

            // Stop at the final geometry charge, after earlier hits in the dense scene.
            _limited = new PhysicsQueryBudget(work.Discovery, work.Candidates, work.Geometry - 1);
            if (!ExhaustGeometryBudget())
                throw new InvalidOperationException($"Expected incomplete support for {Scene}.");
        }
    }

    private void CreateTargets()
    {
        var slope = new Vector3d(Fixed64.FromFraction(4, 5), Fixed64.One, Fixed64.Zero);
        var floor = Vector3d.Down * Fixed64.Half;
        var size = new Vector3d(3, 1, 3);
        if (Scene == "Mesh128")
            BenchmarkPhysicsScene.CreateStaticCollider(_context,
                BenchmarkPhysicsScene.CreateSubdividedVerticalQuadMesh(8, MeshColliderMode.Concave), Vector3d.Zero);
        else if (Scene == "SteepFallback")
            BenchmarkPhysicsScene.CreateStaticCollider(_context, new LSSphereCollider { Radius = Fixed64.Half }, slope);
        else if (Scene == "Compound")
            BenchmarkPhysicsScene.CreateStaticCollider(_context, new LSCompoundCollider(
                CompoundColliderPart.Sphere(Fixed64.Half, slope),
                CompoundColliderPart.Cuboid(size, floor)), Vector3d.Zero);
        else
            for (int i = Scene == "Dense64" ? 63 : 0; i >= 0; i--)
                BenchmarkPhysicsScene.CreateStaticCollider(_context, new LSCuboidCollider { Size = size },
                    floor + Vector3d.Down * Fixed64.FromFraction(i, 128));
    }

    [Benchmark]
    public bool Synchronous() =>
        _context.Query3D.QuerySupport(_probe, out _) == Physics3DSupportQueryStatus.Found;

    [Benchmark]
    public bool Bounded() =>
        _context.Query3D.QuerySupport(_probe, _budget, _scratch, out var hit, out _)
            == PhysicsQueryExecutionStatus.Completed && hit.HasValue;

    [Benchmark]
    public bool ExhaustGeometryBudget() =>
        _context.Query3D.QuerySupport(_probe, _limited, _scratch, out var hit, out _)
            == PhysicsQueryExecutionStatus.WorkBudgetExceeded && !hit.HasValue;

    [GlobalCleanup]
    public void Cleanup() => _context?.Dispose();
}
