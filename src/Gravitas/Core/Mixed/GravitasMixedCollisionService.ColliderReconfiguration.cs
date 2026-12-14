//=======================================================================
// GravitasMixedCollisionService.ColliderReconfiguration.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;

namespace Gravitas;

internal sealed partial class GravitasMixedCollisionService
{
    // Registry order includes colliders outside loaded voxels. Pair admission uses
    // live identities and filters, while geometry uses the detached candidate.
    internal PhysicsQueryExecutionStatus FindReconfigurationBlocker(
        LSCollider source, LSCollider candidate, ref PhysicsQueryMeter meter, out ColliderReconfigurationBlocker blocker)
    {
        blocker = default;
        var physics = _context.Physics2D;
        int cursor = physics.FirstColliderRegistrationId;
        while (cursor >= 0)
        {
            if (!meter.ChargeCandidate())
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            var other = physics.GetColliderByRegistrationId(cursor, out cursor);
            if (other.IsTrigger || !RequireCollisionPair(source, other))
                continue;

            // After a pure-to-Mixed transition the last committed slab may
            // predate the admitted settings. Compound edits can supply every
            // spatial leaf, including kernels that require bounded thickness.
            if (source is LSCompoundCollider)
            {
                if (!candidate.Bounds.Intersects(other.MixedBounds3D))
                    continue;
                other.ValidateCommittedMixedGeometry();
            }
            var status = CollisionDetectionMixed.CheckPenetration(candidate, other, ref meter, out bool penetrates);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (penetrates)
            {
                blocker = new(other);
                break;
            }
        }
        return PhysicsQueryExecutionStatus.Completed;
    }

    internal PhysicsQueryExecutionStatus FindReconfigurationBlocker(
        LSCollider2D source, LSCollider2D candidate, ref PhysicsQueryMeter meter, out ColliderReconfigurationBlocker blocker)
    {
        blocker = default;
        var physics = _context.Physics;
        int cursor = physics.FirstColliderRegistrationId;
        while (cursor >= 0)
        {
            if (!meter.ChargeCandidate())
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            var other = physics.GetColliderByRegistrationId(cursor, out cursor);
            if (other.IsTrigger || !RequireCollisionPair(other, source))
                continue;

            var status = CollisionDetectionMixed.CheckPenetration(other, candidate, ref meter, out bool penetrates);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (penetrates)
            {
                blocker = new(other);
                break;
            }
        }
        return PhysicsQueryExecutionStatus.Completed;
    }
}
