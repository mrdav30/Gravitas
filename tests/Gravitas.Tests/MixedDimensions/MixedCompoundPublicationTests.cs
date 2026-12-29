using System;
using System.Collections.Generic;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Tests.Support;
using Xunit;

namespace Gravitas.Tests.MixedDimensions;

/// <content>Checks compound edits publish native and mixed coverage before dispatching exits.</content>
public sealed partial class MixedResponseTests
{
    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void CompoundEditPublishesMassAndBothMembershipsBeforeOrderedExits(bool planar)
    {
        using var context = CreateMixedContext();
        var actor = new CompoundActor(context, planar);
        var native = actor.AddTrigger(native: true);
        var first = actor.AddTrigger(native: false);
        var second = actor.AddTrigger(native: false);
        var extension = actor.AddTrigger(native: false, x: 5);
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
        var before = actor.Read();
        var observed = new List<(object Target, CompoundPublication State)>();
        var nativeFailure = new InvalidOperationException("native exit");
        var mixedFailure = new InvalidOperationException("first mixed exit");
        actor.Exit = target =>
        {
            var state = actor.Read();
            observed.Add((target, state));
            if (state.Parts != 2) return;
            if (target == native) throw nativeFailure;
            if (target == first) throw mixedFailure;
        };

        var append = actor.Append();

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        var failures = Assert.IsType<AggregateException>(append.NotificationFailure).Flatten().InnerExceptions;
        Assert.Equal(new Exception[] { nativeFailure, mixedFailure }, failures);
        var expanded = actor.Read();
        Assert.Equal(2, expanded.Parts);
        Assert.Equal(append.PartId, expanded.LastId);
        Assert.True(expanded.CenterX > before.CenterX);
        Assert.False(before.NativeCoversExtension);
        Assert.False(before.MixedCoversExtension);
        Assert.True(expanded.NativeCoversExtension);
        Assert.True(expanded.MixedCoversExtension);
        Assert.Equal(new[] { (native, expanded), (first, expanded), (second, expanded) }, observed);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);

        observed.Clear();
        Step(context);
        Assert.Equal(3, context.MixedCollisions.ActivePairCount);
        var removal = actor.Remove(append.PartId);

        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(append.PartId, removal.PartId);
        Assert.Equal(before, actor.Read());
        Assert.Equal(new[] { (native, before), (first, before), (second, before), (extension, before) }, observed);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
        actor.Exit = null;
        Step(context);
        Assert.Equal(2, context.MixedCollisions.ActivePairCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void RemovingAContactingPartCannotReplayItsMixedManifoldDuringNativeExit(bool planar)
    {
        using var context = CreateMixedContext();
        var actor = new CompoundActor(context, planar);
        var append = actor.Append();
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        actor.AddTrigger(native: true);
        int contacts = 0, exits = 0, nativeExits = 0;
        // Only the appended part touches this solid. The trigger on the core
        // will get its native exit before the mixed pair finishes retiring.
        var x = Fixed64.FromFraction(23, 4);
        if (planar)
        {
            var sphere = CreateBodylessSphere3D(context, Vector3d.Right * x);
            sphere.OnMixedContact += _ => contacts++;
            sphere.OnMixedContactExit += _ => exits++;
        }
        else
        {
            var circle = CreateBodylessCircle2D(context, Vector2d.Right * x);
            circle.OnMixedContact += _ => contacts++;
            circle.OnMixedContactExit += _ => exits++;
        }
        Step(context);
        Assert.Equal(1, contacts);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        actor.Exit = _ =>
        {
            if (++nativeExits == 1)
                Step(context);
        };

        var removal = actor.Remove(append.PartId);

        actor.Exit = null;
        Assert.Equal(ColliderReconfigurationStatus.Applied, removal.Status);
        Assert.Null(removal.NotificationFailure);
        Assert.Equal(1, nativeExits);
        Assert.Equal(1, contacts);
        Assert.Equal(1, exits);
        Assert.Equal(0, context.MixedCollisions.ActivePairCount);
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(false, true)]
    [InlineData(true, false)]
    [InlineData(true, true)]
    public void NativeExitThatRecreatesMixedPairsKeepsTheNewLifetimes(bool planar, bool pooling)
    {
        using var context = CreateMixedContext();
        context.Settings.PoolingEnabled = pooling;
        var actor = new CompoundActor(context, planar);
        var native = actor.AddTrigger(native: true);
        var mixed = actor.AddTrigger(native: false);
        Step(context);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        var before = actor.Read();
        var exits = new List<object>();
        CompoundPartEditResult nested = default;
        actor.Exit = target =>
        {
            exits.Add(target);
            if (target != native || exits.Count != 1) return;
            // Retire the old mixed pair in a nested removal, then create a
            // replacement with the same root IDs before the outer edit resumes.
            nested = actor.Remove(actor.Read().LastId);
            Step(context);
        };

        var append = actor.Append();

        actor.Exit = null;
        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.NotificationFailure);
        Assert.Equal(ColliderReconfigurationStatus.Applied, nested.Status);
        Assert.Null(nested.NotificationFailure);
        Assert.Equal(append.PartId, nested.PartId);
        Assert.Equal(before, actor.Read());
        Assert.Equal(new[] { native, mixed }, exits);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void NativeExitCanDisposeTheWorldWithMixedExitsPending(bool planar)
    {
        using var context = CreateMixedContext();
        var actor = new CompoundActor(context, planar);
        var native = actor.AddTrigger(native: true);
        actor.AddTrigger(native: false);
        Step(context);
        Assert.Equal(1, context.MixedCollisions.ActivePairCount);
        actor.Exit = target =>
        {
            if (target == native)
                context.Dispose();
        };

        var append = actor.Append();

        Assert.Equal(ColliderReconfigurationStatus.Applied, append.Status);
        Assert.Null(append.NotificationFailure);
        Assert.True(context.IsDisposed);
    }

    private readonly record struct CompoundPublication(int Parts, CompoundPartId LastId,
        Fixed64 CenterX, bool NativeCoversExtension, bool MixedCoversExtension);

    private sealed class CompoundActor
    {
        internal readonly Func<CompoundPublication> Read;
        internal readonly Func<CompoundPartEditResult> Append;
        internal readonly Func<CompoundPartId, CompoundPartEditResult> Remove;
        internal Action<object>? Exit;
        private readonly GravitasWorldContext _context;
        private readonly bool _planar;

        internal CompoundActor(GravitasWorldContext context, bool planar)
        {
            _context = context;
            _planar = planar;
            var agent = new TestMatterAgent(context);
            // The extension can occupy a new voxel without changing the cell count.
            Assert.True(context.World.TryGetGridAndVoxel(new Vector3d(5, 0, 0), out _, out var voxel));
            var extension = voxel!.WorldIndex;
            if (planar)
            {
                var root = new LSCompoundCollider2D(CompoundColliderPart2D.Circle(Fixed64.Half, Vector2d.Zero));
                var body = new SolidBody2D(agent, root) { Mass = Fixed64.One };
                body.Initialize(Vector2d.Zero);
                root.OnTriggerExit += target => Exit?.Invoke(target);
                root.OnMixedTriggerExit += target => Exit?.Invoke(target);
                Read = () => new(root.PartCount, root.GetPartIdAt(root.PartCount - 1),
                    body.LocalCenterOfMassOffset.X, root.CoversVoxel(extension), root.MixedCoverage.CoversVoxel(extension));
                Append = () => body.TryAddCompoundPart(CompoundColliderPart2D.Circle(Fixed64.Half, new Vector2d(5, 0)));
                Remove = body.TryRemoveCompoundPart;
            }
            else
            {
                var root = new LSCompoundCollider(CompoundColliderPart.Sphere(Fixed64.Half, Vector3d.Zero));
                var body = new SolidBody(agent, root) { Mass = Fixed64.One };
                body.Initialize(Vector3d.Zero, FixedQuaternion.Identity);
                root.OnTriggerExit += target => Exit?.Invoke(target);
                root.OnMixedTriggerExit += target => Exit?.Invoke(target);
                Read = () => new(root.PartCount, root.GetPartIdAt(root.PartCount - 1),
                    body.LocalCenterOfMassOffset.X, root.CoversVoxel(extension), root.MixedCoverage.CoversVoxel(extension));
                Append = () => body.TryAddCompoundPart(CompoundColliderPart.Sphere(Fixed64.Half, new Vector3d(5, 0, 0)));
                Remove = body.TryRemoveCompoundPart;
            }
        }

        internal object AddTrigger(bool native, int x = 0)
        {
            if (_planar == native)
                return CreateBodylessCircle2D(_context, new Vector2d(x, 0), isTrigger: true);
            var trigger = CreateBodylessSphere3D(_context, new Vector3d(x, 0, 0));
            trigger.IsTrigger = true;
            return trigger;
        }
    }
}
