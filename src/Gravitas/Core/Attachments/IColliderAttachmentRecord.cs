//=======================================================================
// IColliderAttachmentRecord.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas;

internal interface IColliderAttachmentRecord<TVector, TCollider>
    where TVector : struct
    where TCollider : class, IPhysicsColliderRegistryItem
{
    int Id { get; }
    TVector LocalOffset { get; }
    Fixed64 Radius { get; }
    PhysicsLayerMask TargetLayers { get; }
    TVector CommittedCenter { get; }
    SwiftList<TCollider> Overlaps { get; }

    void RestoreConfiguration(TVector localOffset, Fixed64 radius, PhysicsLayerMask targetLayers, TVector center);
}
