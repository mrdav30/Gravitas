using BenchmarkDotNet.Attributes;
using Chronicler.Diagnostics;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Configuration;

namespace Gravitas.Benchmarks;

/// <summary>Hashes a completed step. ColliderCount includes both dimensions together.</summary>
[MemoryDiagnoser]
public class ReplayHashBenchmarks
{
    private GravitasWorldContext _sparse3DContext;
    private GravitasWorldContext _churned3DContext;
    private GravitasWorldContext _dense3DContext;
    private GravitasWorldContext _sparse2DContext;
    private GravitasWorldContext _dense2DContext;
    private GravitasWorldContext _churned2DContext;
    private GravitasWorldContext _mixedContext;
    private GravitasWorldContext _churnedMixedContext;
    private GravitasWorldContext _bothContext;

    [Params(64, 256)]
    public int ColliderCount { get; set; }

    [GlobalSetup]
    public void Setup()
    {
        int gridExtent = BenchmarkPhysicsScene.GridExtentForGrid(ColliderCount);

        _sparse3DContext = BenchmarkPhysicsScene.CreateContext(gridExtent, clearAllPools: true);
        BenchmarkPhysicsScene.CreateDynamicSphereGrid(_sparse3DContext, ColliderCount);
        CompleteStep(_sparse3DContext);

        _churned3DContext = BenchmarkPhysicsScene.CreateContext(gridExtent);
        CreateChurnedStaticColliders3D(_churned3DContext, ColliderCount);
        CompleteStep(_churned3DContext);

        _dense3DContext = BenchmarkPhysicsScene.CreateContext(gridExtent);
        BenchmarkPhysicsScene.CreateOverlappingDynamicSpherePairs(_dense3DContext, ColliderCount / 2);
        CompleteStep(_dense3DContext, spatialPairs: ColliderCount / 2);

        _sparse2DContext = Create2DContext(gridExtent);
        CreateCircleGrid2D(_sparse2DContext, ColliderCount);
        CompleteStep(_sparse2DContext);

        _dense2DContext = Create2DContext(gridExtent);
        for (int i = 0; i < ColliderCount / 2; i++)
        {
            Vector2d position = Position2DForGridIndex(i);
            CreateCircle2D(_dense2DContext, position);
            CreateCircle2D(_dense2DContext, position + new Vector2d(Fixed64.Half, Fixed64.Zero));
        }
        CompleteStep(_dense2DContext, planarPairs: ColliderCount / 2);

        _churned2DContext = Create2DContext(gridExtent);
        CreateChurnedStaticColliders2D(_churned2DContext, ColliderCount);
        CompleteStep(_churned2DContext);

        _mixedContext = CreateMixedContext(gridExtent);
        CreateMixedPairs(_mixedContext, ColliderCount / 2);
        CompleteStep(_mixedContext, mixedPairs: ColliderCount / 2);

        _churnedMixedContext = CreateMixedContext(gridExtent);
        CreateChurnedStaticColliders3D(_churnedMixedContext, ColliderCount / 2);
        CreateChurnedStaticColliders2D(_churnedMixedContext, ColliderCount / 2);
        CompleteStep(_churnedMixedContext);

        _bothContext = CreateMixedContext(gridExtent);
        _bothContext.Settings.RuntimeMode = PhysicsRuntimeMode.Both;
        CreateMixedPairs(_bothContext, ColliderCount / 2);
        CompleteStep(_bothContext);
    }

    private void CompleteStep(GravitasWorldContext context, int spatialPairs = 0, int planarPairs = 0, int mixedPairs = 0)
    {
        int spatialContacts = 0, planarContacts = 0, mixedContacts = 0;
        foreach (LSCollider collider in context.Physics.PrepareReplayColliders())
        {
            collider.OnContactEnter += _ => spatialContacts++;
            collider.OnMixedContactEnter += _ => mixedContacts++;
        }

        foreach (LSCollider2D collider in context.Physics2D.PrepareReplayColliders())
            collider.OnContactEnter += _ => planarContacts++;

        context.Simulate();
        context.LateSimulate();

        int spatial = 0, planar = 0;
        foreach (LSCollider collider in context.Physics.PrepareReplayColliders())
            spatial += collider.CollisionPairCount;
        foreach (LSCollider2D collider in context.Physics2D.PrepareReplayColliders())
            planar += collider.CollisionPairCount;

        // A native contact notifies both bodies. Count cross contacts on the spatial side only.
        ChronicleGuard.ThrowIfTrue(context.Physics.ColliderCount + context.Physics2D.ColliderCount != ColliderCount
            || spatial != spatialPairs || planar != planarPairs || context.MixedCollisions.ActivePairCount != mixedPairs
            || spatialContacts != 2 * spatialPairs || planarContacts != 2 * planarPairs
            || mixedContacts != mixedPairs,
            message: "Unexpected replay benchmark registrations, retained pairs or contacts.");
    }

    [GlobalCleanup]
    public void Cleanup()
    {
        _sparse3DContext?.Dispose();
        _churned3DContext?.Dispose();
        _dense3DContext?.Dispose();
        _sparse2DContext?.Dispose();
        _dense2DContext?.Dispose();
        _churned2DContext?.Dispose();
        _mixedContext?.Dispose();
        _churnedMixedContext?.Dispose();
        _bothContext?.Dispose();

        _sparse3DContext = null;
        _churned3DContext = null;
        _dense3DContext = null;
        _sparse2DContext = null;
        _dense2DContext = null;
        _churned2DContext = null;
        _mixedContext = null;
        _churnedMixedContext = null;
        _bothContext = null;
    }

    [Benchmark(Description = "replay-hash-3d-sparse")]
    public ChronicleHash ReplayHash3DSparse() =>
        _sparse3DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-3d-churned-ids")]
    public ChronicleHash ReplayHash3DChurnedIds() =>
        _churned3DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-3d-dense")]
    public ChronicleHash ReplayHash3DDense() =>
        _dense3DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-2d-sparse")]
    public ChronicleHash ReplayHash2DSparse() =>
        _sparse2DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-2d-dense")]
    public ChronicleHash ReplayHash2DDense() =>
        _dense2DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-2d-churned-ids")]
    public ChronicleHash ReplayHash2DChurnedIds() =>
        _churned2DContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-both")]
    public ChronicleHash ReplayHashBoth() =>
        _bothContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-mixed")]
    public ChronicleHash ReplayHashMixed() =>
        _mixedContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-mixed-churned-ids")]
    public ChronicleHash ReplayHashMixedChurnedIds() =>
        _churnedMixedContext.ComputeReplayHash();

    [Benchmark(Description = "replay-hash-with-solver-caches")]
    public ChronicleHash ReplayHashWithSolverCaches() =>
        _dense3DContext.ComputeReplayHash(GravitasReplayHashMode.AuthoritativeWithSolverCaches);

    private static GravitasWorldContext Create2DContext(int gridExtent)
    {
        GravitasWorldContext context = BenchmarkPhysicsScene.CreateContext(gridExtent);
        context.Settings.RuntimeMode = PhysicsRuntimeMode.TwoD;
        context.Environment.Gravity = Fixed64.Zero;
        return context;
    }

    private static GravitasWorldContext CreateMixedContext(int gridExtent)
    {
        GravitasWorldContext context = BenchmarkEnvironment.PrepareOwnedContext();
        context.Settings.RuntimeMode = PhysicsRuntimeMode.Mixed;
        context.Environment.Gravity = Fixed64.Zero;

        ChronicleGuard.ThrowIfTrue(
            !context.World.TryAddGrid(
                new GridConfiguration(
                    new Vector3d(-4, -4, -4),
                    new Vector3d(gridExtent, 4, gridExtent)),
                out _),
            message: "Unable to add replay-hash benchmark GridForge grid.");

        return context;
    }

    private static void CreateCircleGrid2D(GravitasWorldContext context, int count)
    {
        for (int i = 0; i < count; i++)
            _ = CreateCircle2D(context, Position2DForGridIndex(i));
    }

    private static void CreateMixedPairs(GravitasWorldContext context, int pairCount)
    {
        for (int i = 0; i < pairCount; i++)
        {
            Vector2d position = Position2DForGridIndex(i);
            _ = BenchmarkPhysicsScene.CreateStaticCollider(
                context,
                new LSSphereCollider { Radius = Fixed64.Half },
                new Vector3d(position.X, Fixed64.Zero, position.Y));
            _ = CreateCircle2D(context, position);
        }
    }

    // Retire a whole batch in order. Retiring each spare immediately would
    // repeatedly reuse one ID and leave live IDs in registration order.
    private const int RetiredBatches = 7;

    private static void CreateChurnedStaticColliders3D(GravitasWorldContext context, int liveCount)
    {
        LSSphereCollider Create(int i) => BenchmarkPhysicsScene.CreateStaticCollider(
            context, new LSSphereCollider(), Position3DForGridIndex(i));

        var retired = new LSSphereCollider[liveCount * RetiredBatches];
        for (int i = 0; i < retired.Length; i++)
            retired[i] = Create(i % liveCount);
        foreach (var collider in retired)
            collider.Deactivate();

        for (int i = 0; i < liveCount; i++)
            Create(i);

        var live = context.Physics.PrepareReplayColliders();
        ChronicleGuard.ThrowIfTrue(live[0].Id <= live[liveCount - 1].Id);
    }

    private static void CreateChurnedStaticColliders2D(GravitasWorldContext context, int liveCount)
    {
        var retired = new LSCircleCollider2D[liveCount * RetiredBatches];
        for (int i = 0; i < retired.Length; i++)
            retired[i] = CreateBodylessCircle2D(context, Position2DForGridIndex(i % liveCount));
        foreach (var collider in retired)
            collider.Deactivate();

        for (int i = 0; i < liveCount; i++)
            CreateBodylessCircle2D(context, Position2DForGridIndex(i));

        var live = context.Physics2D.PrepareReplayColliders();
        ChronicleGuard.ThrowIfTrue(live[0].Id <= live[liveCount - 1].Id);
    }

    private static SolidBody2D CreateCircle2D(
        GravitasWorldContext context,
        Vector2d position)
    {
        var agent = new BenchmarkMatterAgent(
            context,
            new Vector3d(position.X, Fixed64.Zero, position.Y));
        var body = new SolidBody2D(agent, new LSCircleCollider2D(Fixed64.Half))
        {
            Mass = Fixed64.One
        };
        body.Initialize(position);
        return body;
    }

    private static LSCircleCollider2D CreateBodylessCircle2D(
        GravitasWorldContext context,
        Vector2d position)
    {
        var agent = new BenchmarkMatterAgent(
            context,
            new Vector3d(position.X, Fixed64.Zero, position.Y));
        var collider = new LSCircleCollider2D(Fixed64.Half);
        collider.InitializeWithNoBody(agent);
        return collider;
    }

    private static Vector2d Position2DForGridIndex(int index)
    {
        const int columns = 8;
        int x = index % columns;
        int z = index / columns;
        return new Vector2d((Fixed64)(x * 2), (Fixed64)(z * 2));
    }

    private static Vector3d Position3DForGridIndex(int index)
    {
        const int columns = 8;
        int x = index % columns;
        int z = index / columns;
        return new Vector3d((Fixed64)(x * 2), Fixed64.Zero, (Fixed64)(z * 2));
    }
}
