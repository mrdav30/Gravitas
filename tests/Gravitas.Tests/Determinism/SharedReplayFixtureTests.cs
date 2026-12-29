using System;
using System.IO;
using System.Linq;
using FixedMathSharp;
using Gravitas.Support;
using Xunit;

namespace Gravitas.Tests.Determinism;

/// <summary>Compares physical outcomes and ordered observations against the shared replay fixtures.</summary>
public sealed class SharedReplayFixtureTests
{
    [Fact]
    public void SharedFixture_ShouldIgnoreAmbientLayerDisplayNames()
    {
        ReplayFixture fixture = ReplayFixture.Read(Path.Combine(AppContext.BaseDirectory,
            "Determinism", "Fixtures", "three-d-caches-v1.json"));
        var originalNames = PhysicsLayer.LayerNamesCache;
        try
        {
            PhysicsLayer.LayerNamesCache = new();
            using var unnamed = new ReplayFixtureRunner(fixture);
            ReplayFrame[] baseline = unnamed.Run();
            _ = new PhysicsLayer(0, "Fixture default");
            _ = new PhysicsLayer(1, "Unrelated host layer");
            using var named = new ReplayFixtureRunner(fixture);
            ReplayFrame[] afterNames = named.Run();
            for (int frame = 0; frame < baseline.Length; frame++)
            {
                ReplayFixture.AssertFrame(fixture, frame, baseline[frame]);
                ReplayFixture.AssertFrame(fixture, frame, afterNames[frame]);
            }
        }
        finally
        {
            PhysicsLayer.LayerNamesCache = originalNames;
        }
    }

    [Theory]
    [InlineData("two-d-lifecycle-v1")]
    [InlineData("three-d-lifecycle-v1")]
    [InlineData("both-lifecycle-v1")]
    [InlineData("mixed-lifecycle-v1")]
    [InlineData("three-d-caches-v1")]
    [InlineData("three-d-surface-contacts-v1")]
    [InlineData("joined-surfaces-v1")]
    [InlineData("joined-mixed-surfaces-v1")]
    [InlineData("both-pending-grounding-v1")]
    [InlineData("both-support-reuse-v1")]
    [InlineData("both-warm-chains-v1")]
    [InlineData("both-ccd-relays-v1")]
    [InlineData("mixed-suspend-2d-v1")]
    [InlineData("mixed-suspend-3d-v1")]
    public void OrderedCommands_MatchSharedExpectedFramesAndRepeatedRuns(string name)
    {
        ReplayFixture fixture = ReplayFixture.Read(Path.Combine(AppContext.BaseDirectory, "Determinism", "Fixtures", name + ".json"));
        // The recorded mixed cache hash includes partition and pool counts.
        // A one-voxel scan cell preserves those exact diagnostic expectations.
        bool mixedCaches = fixture.RuntimeMode == PhysicsRuntimeMode.Mixed && fixture.Expected[0].SolverCaches != null;
        int scanEdge = mixedCaches ? 1 : 8;
        using var first = new ReplayFixtureRunner(fixture, scanEdge: scanEdge);
        ReplayFrame[] actual = first.Run();
        // Capture before comparison so a deliberately failing new fixture still
        // leaves observations for review. It never writes expected values or
        // bypasses their comparison; installing expectations is a separate review.
        string? captureDirectory = Environment.GetEnvironmentVariable("GRAVITAS_REPLAY_CAPTURE_DIRECTORY");
        if (captureDirectory != null)
            ReplayCapture.Write(captureDirectory, fixture, actual);
        for (int frame = 0; frame < actual.Length; frame++)
            ReplayFixture.AssertFrame(fixture, frame, actual[frame]);

        AssertScenarioSemantics(fixture, actual, first);

        using var repeated = new ReplayFixtureRunner(fixture, scanEdge: scanEdge);
        ReplayFrame[] repeatedFrames = repeated.Run(hashBeforeSuspension: true);
        for (int frame = 0; frame < repeatedFrames.Length; frame++)
            ReplayFixture.AssertFrame(fixture, frame, repeatedFrames[frame]);
        if (mixedCaches)
            AssertSharedCellReplay(fixture);
        if (fixture.Commands.Any(command => command.Operation == "Restore"))
        {
            // Same host timeline and commands, but a reference free body continues
            // uninterrupted. Body populate does not promise solver-cache restore.
            using var uninterrupted = new ReplayFixtureRunner(fixture, skipRestore: true);
            ReplayFrame[] reference = uninterrupted.Run();
            for (int frame = 0; frame < actual.Length; frame++)
            {
                Assert.Null(actual[frame].SolverCaches);
                ReplayFixture.AssertFrame(fixture, frame, reference[frame]);
            }
        }
    }

    private static void AssertSharedCellReplay(ReplayFixture fixture)
    {
        using var first = new ReplayFixtureRunner(fixture);
        using var repeated = new ReplayFixtureRunner(fixture);
        var actual = first.Run();
        var replay = repeated.Run(hashBeforeSuspension: true);
        for (int i = 0; i < fixture.FrameCount; i++)
        {
            // Only the extended hash is layout-specific. Its value must still
            // reproduce exactly on the same layout, along with every observation.
            Assert.NotNull(actual[i].SolverCaches);
            Assert.Equal(ReplayFixture.Serialize(actual[i]), ReplayFixture.Serialize(replay[i]));
            var expected = fixture.Expected[i];
            Assert.Equal(expected.Authoritative, actual[i].Authoritative);
            Assert.Equal(expected.FrameCount, actual[i].FrameCount);
            Assert.Equal(expected.LateToken, actual[i].LateToken);
            Assert.Equal(expected.Events, actual[i].Events);
            Assert.Equal(expected.Queries, actual[i].Queries);
            Assert.Equal(expected.JointImpulseRaw, actual[i].JointImpulseRaw);
            Assert.Equal(ReplayFixture.Serialize(expected.Bodies), ReplayFixture.Serialize(actual[i].Bodies));
        }
    }

    private static void AssertScenarioSemantics(ReplayFixture fixture, ReplayFrame[] frames, ReplayFixtureRunner runner)
    {
        if (fixture.Name == "both-pending-grounding-v1")
        {
            for (int i = 0; i < frames.Length; i++)
                Assert.All(frames[i].Bodies, body => Assert.Equal(i == 0, body.WasGrounded));
            return;
        }
        if (fixture.Name == "both-support-reuse-v1")
        {
            Assert.Equal(2, runner.ReusedSlots);
            Assert.All(frames, frame => Assert.All(frame.Bodies, body =>
                Assert.True(body.GroundNormalRaw![0] > 0, "The earlier left support must win.")));
            return;
        }
        if (fixture.Name == "both-warm-chains-v1")
        {
            // In a single forward iteration the tip reaches the middle link
            // first. Only the following step can transfer motion to the root.
            foreach (int root in new[] { 10, 20 })
            {
                Assert.Equal(0, Body(frames[0], root).VelocityRaw[0]);
                Assert.True(Body(frames[0], root + 1).VelocityRaw[0] > 0);
                Assert.True(Body(frames[1], root).VelocityRaw[0] > 0);
            }
            foreach (ReplayFrame frame in frames)
            {
                var impulses = frame.JointImpulseRaw!;
                Assert.Equal(4, impulses.Length);
                Assert.Equal(impulses[..2], impulses[2..]);
                for (int i = 0; i < 3; i++)
                    Assert.Equal(Body(frame, 10 + i).VelocityRaw[0], Body(frame, 20 + i).VelocityRaw[0]);
            }
            Assert.True(frames[0].JointImpulseRaw![1] > 0);
            Assert.True(frames[1].JointImpulseRaw![0] > 0);
            return;
        }
        if (fixture.Name == "both-ccd-relays-v1")
        {
            AssertRelay(fixture, Assert.Single(frames), runner.Context, "2D", PhysicsRuntimeMode.TwoD);
            AssertRelay(fixture, frames[0], runner.Context, "3D", PhysicsRuntimeMode.ThreeD);
            return;
        }
        if (fixture.Name is "mixed-suspend-2d-v1" or "mixed-suspend-3d-v1")
        {
            var hierarchy = fixture.Commands.Single(command => command.Operation == "CrossParent");
            // Two overlapping bodies, each moving one eighth per active step.
            // The suspended parent misses one step and remains excluded on reentry.
            for (int frame = 0; frame < frames.Length; frame++)
            {
                Assert.Equal(frame * Fixed64.Eighth.m_rawValue, Body(frames[frame], hierarchy.OtherActor).PositionRaw[0]);
                Assert.Equal((frame + 1) * Fixed64.Eighth.m_rawValue, Body(frames[frame], hierarchy.Actor).PositionRaw[0]);
                Assert.Empty(frames[frame].Events);
            }
            Assert.Equal(PhysicsRuntimeMode.Mixed, runner.Context.Settings.RuntimeMode);
            return;
        }
        if (fixture.Name == "joined-mixed-surfaces-v1")
        {
            foreach (var (actor, seam, normalIndex, members) in new[]
            {
                (12, 0, 1, new[] { 10, 11 }),
                (22, 16, 2, new[] { 20, 21 })
            })
            {
                long previousX = fixture.Actors.Single(value => value.Id == actor).PositionRaw[0];
                foreach (ReplayFrame frame in frames)
                {
                    ReplayBodyState mover = Body(frame, actor);
                    Assert.True(mover.PositionRaw[0] > previousX, "Joined mixed contacts must preserve tangential progress.");
                    Assert.InRange(mover.PositionRaw[normalIndex], Fixed64.FromFraction(49, 100).m_rawValue,
                        Fixed64.FromFraction(51, 100).m_rawValue);
                    Assert.Equal(Fixed64.Two.m_rawValue, mover.VelocityRaw[0]);
                    previousX = mover.PositionRaw[0];
                }
                Assert.True(previousX > ((Fixed64)seam + Fixed64.Half).m_rawValue,
                    "The complete mixed mover must clear its joined seam.");
                foreach (int member in members)
                    Assert.Contains(frames.SelectMany(frame => frame.Events), value => value == $"mixed-enter:{actor}:{member}");
            }
            string[] pairs = { "12:10", "10:12", "12:11", "11:12", "22:20", "20:22", "22:21", "21:22" };
            foreach (string value in frames.SelectMany(frame => frame.Events))
            {
                Assert.StartsWith("mixed-", value);
                Assert.Contains(value[(value.IndexOf(':') + 1)..], pairs);
            }
            return;
        }
        if (fixture.Name == "joined-surfaces-v1")
        {
            foreach (int actor in new[] { 12, 22 })
            {
                long previousX = fixture.Actors.Single(value => value.Id == actor).PositionRaw[0];
                foreach (ReplayFrame frame in frames)
                {
                    ReplayBodyState mover = Body(frame, actor);
                    Assert.True(mover.PositionRaw[0] > previousX, "A covered seam must not stop tangential motion.");
                    Assert.True(mover.PositionRaw[1] >= Fixed64.FromFraction(49, 100).m_rawValue,
                        "Both joined floors must keep the complete rounded mover above their physical surface.");
                    Assert.Equal(Fixed64.One.m_rawValue, mover.VelocityRaw[0]);
                    previousX = mover.PositionRaw[0];
                }
                Assert.True(previousX > Fixed64.Half.m_rawValue, "The complete rounded mover must clear the join.");
            }
            Assert.DoesNotContain(frames.SelectMany(frame => frame.Events), value => value.StartsWith("mixed-", StringComparison.Ordinal));
            return;
        }
        if (fixture.Name == "three-d-surface-contacts-v1")
        {
            ReplayBodyState walls = Body(frames[0], 81);
            Assert.True(walls.VelocityRaw[0] >= 0 && walls.VelocityRaw[2] >= 0,
                "The combined mesh must block approach into both independent walls.");
            ReplayBodyState tab = Body(frames[0], 91);
            Assert.True(tab.VelocityRaw[1] <= 0,
                "The nonconvex square/tab face must stop upward approach.");
            Assert.Contains(frames[0].Events, value => value == "enter:81:80" || value == "enter:80:81");
            Assert.Contains(frames[0].Events, value => value == "enter:91:90" || value == "enter:90:91");
        }
        foreach (ReplayActor actor in fixture.Actors.Where(actor => actor.Continuous))
        {
            ReplayBodyState impact = Body(frames[0], actor.Id);
            // At 8 Hz the mass-one impulse requests four units from X=-2, crossing
            // the wall at X=1. Contact center is 1 - wall half-width 1/16
            // - sphere/circle radius 1/2 = 7/16, with no restitution.
            Assert.True(impact.ToiIterations > 0, $"Actor {actor.Id} must exercise a CCD impact.");
            Assert.Equal(Fixed64.FromFraction(7, 16).m_rawValue, impact.PositionRaw[0]);
            Assert.Equal(0, impact.VelocityRaw[0]);
            if (actor.Dimension == "3D")
            {
                Assert.Equal(actor.PositionRaw[1], impact.PositionRaw[1]);
                Assert.Equal(actor.PositionRaw[2], impact.PositionRaw[2]);
            }
            else
                Assert.Equal(actor.PositionRaw[2], impact.PositionRaw[1]);
            Assert.Contains(frames.SelectMany(frame => frame.Events), value =>
                value == $"enter:{actor.Id}:{actor.Id + 10}"
                || value == $"mixed-enter:{actor.Id}:{actor.Id + 10}");
        }

        ReplayCommand[] spawns = fixture.Commands.Where(command => command.Operation == "Spawn").ToArray();
        foreach (ReplayCommand spawn in spawns)
            Assert.True(Body(frames[spawn.Frame], spawn.Actor).Sleeping);
        foreach (ReplayCommand despawn in fixture.Commands.Where(command => command.Operation == "Despawn"))
        {
            Assert.DoesNotContain(frames[despawn.Frame].Bodies, body => body.Actor == despawn.Actor);
            Assert.Contains($"query:{despawn.Actor}:none", frames[despawn.Frame].Queries);
        }
        foreach (ReplayCommand command in fixture.Commands.Where(command => command.Operation == "Impulse"
            && spawns.Any(spawn => spawn.Actor == command.Actor)))
        {
            ReplayBodyState awake = Body(frames[command.Frame], command.Actor);
            Assert.False(awake.Sleeping);
            Assert.Equal(Fixed64.Eighth.m_rawValue, awake.PositionRaw[0]);
            Assert.Equal(Fixed64.One.m_rawValue, awake.VelocityRaw[0]);
        }
        Assert.Equal(fixture.Commands.Count(command => command.Operation == "Despawn"), runner.ReusedSlots);
        foreach (ReplayCommand query in fixture.Commands.Where(command => command.Operation == "Query"))
        {
            bool retired = fixture.Commands.Any(command => command.Actor == query.Actor
                && command.Operation == "Despawn" && command.Frame <= query.Frame);
            Assert.Contains($"query:{query.Actor}:{(retired ? "none" : query.Actor.ToString(System.Globalization.CultureInfo.InvariantCulture))}",
                frames[query.Frame].Queries);
        }
        foreach (ReplayCommand restore in fixture.Commands.Where(command => command.Operation == "Restore"))
            for (int frame = 0; frame < frames.Length; frame++)
            {
                // Free mass-one bodies move one eighth-unit each full step.
                ReplayBodyState free = Body(frames[frame], restore.Actor);
                Assert.Equal(Fixed64.FromFraction(frame + 1, 8).m_rawValue, free.PositionRaw[0]);
                Assert.Equal(Fixed64.One.m_rawValue, free.VelocityRaw[0]);
            }
        if (runner.Joints.Count > 0)
        {
            Assert.All(runner.Joints, joint => Assert.True(joint.LastSolvedRowCount > 0));
            Assert.Contains(frames.SelectMany(frame => frame.Events), value => value == "enter:60:70" || value == "enter:70:60");
            // Equal masses, no external force: the connected pair retains the
            // initial quarter-unit Z momentum while exchanging internal impulses.
            foreach (ReplayFrame frame in frames)
            {
                ReplayBodyState a = Body(frame, 60);
                ReplayBodyState b = Body(frame, 70);
                Assert.Equal(Fixed64.FromFraction(3, 4).m_rawValue, a.PositionRaw[0] + b.PositionRaw[0]);
                Assert.Equal(0, a.VelocityRaw[0] + b.VelocityRaw[0]);
                Assert.Equal(Fixed64.Quarter.m_rawValue, a.VelocityRaw[2] + b.VelocityRaw[2]);
            }
        }
        if (fixture.RuntimeMode == PhysicsRuntimeMode.Mixed)
            Assert.Contains(frames.SelectMany(frame => frame.Events), value => value.StartsWith("mixed-enter:", StringComparison.Ordinal));
        if (fixture.RuntimeMode == PhysicsRuntimeMode.Both)
            Assert.DoesNotContain(frames.SelectMany(frame => frame.Events), value => value.StartsWith("mixed-", StringComparison.Ordinal));
    }

    private static void AssertRelay(ReplayFixture fixture, ReplayFrame frame, GravitasWorldContext both,
        string dimension, PhysicsRuntimeMode mode)
    {
        var actors = fixture.Actors.Where(actor => actor.Dimension == dimension).ToArray();
        using var isolated = new ReplayFixtureRunner(fixture with
        {
            RuntimeMode = mode,
            Actors = actors,
            Commands = fixture.Commands.Where(command => actors.Any(actor => actor.Id == command.Actor)).ToArray()
        });
        ReplayFrame reference = Assert.Single(isolated.Run());
        foreach (ReplayActor actor in actors)
            Assert.Equal(ReplayFixture.Serialize(Body(reference, actor.Id)), ReplayFixture.Serialize(Body(frame, actor.Id)));
        Assert.True(Body(reference, actors[1].Id).PositionRaw[0] > actors[1].PositionRaw[0]);
        Assert.Equal((2, false), Budget(isolated.Context));
        Assert.Equal(Budget(isolated.Context), Budget(both));

        (int Iterations, bool LimitReached) Budget(GravitasWorldContext context) => mode == PhysicsRuntimeMode.TwoD
            ? (context.Physics2D.LastContinuousCollisionIslandIterationCount, context.Physics2D.LastContinuousCollisionIslandLimitReached)
            : (context.Physics.LastContinuousCollisionIslandIterationCount, context.Physics.LastContinuousCollisionIslandLimitReached);
    }

    private static ReplayBodyState Body(ReplayFrame frame, int id) => Assert.Single(frame.Bodies, body => body.Actor == id);
}
