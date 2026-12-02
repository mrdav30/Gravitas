using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using FluentAssertions;
using Gravitas.Support;
using SwiftCollections;
using Xunit;

namespace Gravitas.Tests.Runtime;

public sealed class LifecycleHookHandlerTests
{
    [Fact]
    public void DisposingRemovedRegistration_ShouldPreserveIdenticalReplacement()
    {
        var handler = new LifecycleHookHandler();
        var hooks = new SwiftList<OrderedLifecycleHook>();
        int calls = 0;
        Action callback = () => calls++;

        IDisposable first = handler.RegisterHook(hooks, "host", 0, callback);
        handler.UnregisterHook(hooks, "host");
        IDisposable replacement = handler.RegisterHook(hooks, "host", 0, callback);

        first.Dispose();
        handler.InvokeHooks(hooks);
        calls.Should().Be(1);

        replacement.Dispose();
        handler.InvokeHooks(hooks);
        calls.Should().Be(1);
    }

    [Fact]
    public void DisposingRegistration_ShouldAffectOnlyItsOwnListAndRegistration()
    {
        var handler = new LifecycleHookHandler();
        var simulate = new SwiftList<OrderedLifecycleHook>();
        var visualize = new SwiftList<OrderedLifecycleHook>();
        int calls = 0;
        Action callback = () => calls++;

        IDisposable first = handler.RegisterHook(simulate, "host", 0, callback);
        using IDisposable visual = handler.RegisterHook(visualize, "host", 0, callback);
        first.Dispose();
        handler.InvokeHooks(simulate);
        calls.Should().Be(0);
        handler.InvokeHooks(visualize);
        calls.Should().Be(1);

        using IDisposable replacement = handler.RegisterHook(simulate, "host", 0, callback);
        first.Dispose();
        handler.InvokeHooks(simulate);
        calls.Should().Be(2);
    }

    [Fact]
    public void RemovedRegistration_ShouldReleaseCallbackTargetWhileHandleIsAlive()
    {
        var handler = new LifecycleHookHandler();
        var hooks = new SwiftList<OrderedLifecycleHook>();
        var (handle, target) = RegisterSubscriber(handler, hooks);
        handler.UnregisterHook(hooks, "host");

        GC.Collect();
        GC.WaitForPendingFinalizers();
        GC.Collect();

        Assert.False(target.IsAlive);
        handle.Dispose();
        GC.KeepAlive(handle);
    }

    [MethodImpl(MethodImplOptions.NoInlining)]
    private static (IDisposable Handle, WeakReference Target) RegisterSubscriber(
        LifecycleHookHandler handler, SwiftList<OrderedLifecycleHook> hooks)
    {
        var subscriber = new List<int>();
        return (handler.RegisterHook(hooks, "host", 0, subscriber.Clear), new WeakReference(subscriber));
    }
}
