//=======================================================================
// RagdollPoseBatch.Pose.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;

namespace Gravitas.Constraints;

/// <content>Holds one reusable node in the parent-first pose preview.</content>
internal sealed partial class RagdollPoseBatch
{
    /// <summary>Pairs a host transform with its preview and optional link index.</summary>
    internal sealed class Pose
    {
        internal readonly FixedTransform Preview = new(Vector3d.Zero, FixedQuaternion.Identity, Vector3d.One);
        internal FixedTransform Target = null!;
        internal int Index;
        internal bool Write;
        internal Vector3d Position;
        internal FixedQuaternion Rotation;

        // A changing root was already checked at its simulated pose. Its
        // local scale and planar host Y stay fixed. Only a changed basis
        // can alter that shape. Children inherit their projected parents.
        internal bool NeedsProjectedValidation => Index >= 0
            && (!Write || Target.Parent != null || !Preview.LocalRotation.Equals(Target.LocalRotation));
    }
}
