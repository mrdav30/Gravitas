using System;
using System.Collections.Generic;
using Gravitas.Support;

namespace Gravitas.Tests.Support.Coroutines;

internal static class CoroutineTestRoutines
{
    internal static IEnumerator<ILockedYieldInstruction> ParkCoroutine(GravitasWorldContext context)
    {
        // These tests observe at most one tick before stopping the parked work.
        yield return context.Coroutines.WaitForFrames(2);
    }

    internal static IEnumerator<ILockedYieldInstruction> DisposableWait(
        GravitasWorldContext context,
        Action onDispose)
    {
        try
        {
            yield return context.Coroutines.WaitForFrames(16);
        }
        finally
        {
            onDispose();
        }
    }

    internal static IEnumerator<ILockedYieldInstruction> CountAndDispose(int stepLimit, Action onStep, Action onDispose)
    {
        try
        {
            for (int step = 0; step < stepLimit; step++)
            {
                onStep();
                yield return null!;
            }
        }
        finally
        {
            onDispose();
        }
    }
}
