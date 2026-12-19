//=======================================================================
// GravitasReplayHashService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler.Hashing;
using FixedMathSharp.Chronicler;

namespace Gravitas;

/// <summary>
/// Computes a context replay hash from ordered authoritative state and the selected solver-cache data.
/// </summary>
internal static class GravitasReplayHashService
{
    public static ChronicleHash Compute(
        GravitasWorldContext context,
        GravitasReplayHashMode mode)
    {
        var writer = new ChronicleHashWriter();
        writer.WriteSection("gravitas.replay", 3);
        writer.WriteEnum(mode);
        writer.WriteEnum(context.Settings.RuntimeMode);
        writer.WriteInt32(context.FrameRate);
        writer.WriteFixed64(context.DeltaTime);
        writer.WriteFixed64(context.InvDeltaTime);
        writer.WriteInt64(context.FrameCount);
        writer.WriteInt64(context.ElapsedTime.WholeSeconds);
        writer.WriteUInt32(context.ElapsedTime.FractionalSecond);
        writer.WriteInt64(context.LateSimulateToken);

        PhysicsRuntimeMode runtimeMode = context.Settings.RuntimeMode;
        // A running collider can reference a suspended parent. Resolve both
        // registries on every read, independent of earlier hashes or slot reuse.
        var colliders3D = context.Physics.PrepareReplayColliders();
        var colliders2D = context.Physics2D.PrepareReplayColliders();

        context.Settings.ContributeReplayHash(ref writer);
        context.Environment.ContributeReplayHash(ref writer);
        context.Constraints3D.ContributeReplayHash(ref writer, mode);
        context.Constraints2D.ContributeReplayHash(ref writer, mode);

        if (runtimeMode.Runs3D())
            context.Physics.ContributeReplayHash(ref writer, mode, colliders3D);
        if (runtimeMode.Runs2D())
            context.Physics2D.ContributeReplayHash(ref writer, mode, colliders2D);
        if (runtimeMode.RunsMixedContacts())
            context.MixedCollisions.ContributeReplayHash(ref writer, mode, colliders3D, colliders2D);

        return writer.ToHash();
    }
}
