//=======================================================================
// SolidBody2D.ColliderReconfiguration.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Diagnostics;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <content>Owns transactional native 2D collider replacement.</content>
public sealed partial class SolidBody2D
{
    private bool SupportsNativeColliderReconfiguration =>
        Context.Settings.RuntimeMode is PhysicsRuntimeMode.TwoD or PhysicsRuntimeMode.Both;

    /// <summary>
    /// Attempts to publish replacement native 2D geometry and a body-root pose
    /// without replacing body, collider, or host identity.
    /// </summary>
    /// <remarks>
    /// Supports circle-to-circle and capsule-to-capsule replacement in
    /// <see cref="PhysicsRuntimeMode.TwoD"/> and <see cref="PhysicsRuntimeMode.Both"/>.
    /// Clearance considers native 2D colliders. The definition contributes geometry;
    /// material, filters, hierarchy, events, rotation, motion, and host world Y
    /// are retained. Exact touching is allowed; any positive penetration,
    /// even below one raw unit, against an eligible registered collider rejects
    /// the change, including outside grid coverage. Triggers do not block it.
    /// This synchronous operation may scan the registry and allocate. It makes
    /// no work, timing, or allocation-failure recovery guarantee.
    /// The publisher runs once after physical publication or confirmation of
    /// unchanged state, and before pair separation. Rejection never invokes it.
    /// Notification failures do not roll back accepted state; pair retirement
    /// continues and failures are returned separately in stable order.
    /// </remarks>
    /// <param name="definition">The complete replacement geometry in the existing family.</param>
    /// <param name="localOffset">The unscaled collider offset from the body root.</param>
    /// <param name="position">The authoritative X/Z body-root position.</param>
    /// <param name="blocker">The first eligible penetrating collider in stable service order.</param>
    /// <param name="notificationException">Post-commit publisher or separation failures, aggregated when multiple.</param>
    /// <param name="publishSynchronizedState">Optional once-only publication of already prepared dependent state.</param>
    /// <returns>Whether the change was applied, already matched, or was blocked.</returns>
    /// <exception cref="ArgumentException">The definition, family, or candidate geometry is invalid.</exception>
    /// <exception cref="InvalidOperationException">The runtime mode, registration, fixed-step boundary, or host pose is unsafe.</exception>
    public ColliderReconfigurationStatus TryReconfigureCollider(
        ColliderShapeDefinition2D definition, Vector2d localOffset, Vector2d position,
        out LSCollider2D? blocker, out Exception? notificationException,
        Action? publishSynchronizedState = null)
    {
        blocker = null;
        notificationException = null;
        definition.EnsureDefined();
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(
            !SupportsNativeColliderReconfiguration,
            nameof(Context.Settings.RuntimeMode),
            "Native 2D collider reconfiguration requires TwoD or Both runtime mode.");
        ValidateReconfigurationFamily(definition);
        bool representable = TryGetReconfigurationWorldPosition(position, out Vector3d worldPosition);
        ChronicleGuard.ThrowIfTrue(!representable, nameof(position),
            "The host transform cannot represent the requested 2D body-root position.");

        LSCollider2D candidate = definition.CreateRuntimeCollider();
        candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position);
        if (MatchesReconfiguration(candidate, position))
        {
            notificationException = CompleteColliderReconfiguration(ColliderReconfigurationStatus.Unchanged, publishSynchronizedState);
            return ColliderReconfigurationStatus.Unchanged;
        }

        PhysicsQueryMeter meter = default;
        FindColliderReconfigurationBlocker(candidate, ref meter, bounded: false, mixed: false, out var found);
        blocker = found.Collider2D;
        if (blocker != null)
            return ColliderReconfigurationStatus.Blocked;

        ChronicleGuard.ThrowIfTrue(!TryCommitReconfigurationGeometry(candidate, position, worldPosition),
            nameof(position), "The host transform cannot represent the requested 2D body-root position.");
        notificationException = CompleteColliderReconfiguration(ColliderReconfigurationStatus.Applied, publishSynchronizedState);
        return ColliderReconfigurationStatus.Applied;
    }

    /// <summary>Attempts to replace registered circle or capsule geometry and its root pose within a bounded clearance query.</summary>
    /// <remarks>
    /// Supports native 2D clearance in <see cref="PhysicsRuntimeMode.TwoD"/> and <see cref="PhysicsRuntimeMode.Both"/>.
    /// The caller serializes this operation with world and collider mutation. An incomplete query leaves the
    /// live state unchanged and clears outcome outputs. Work limits cover detached preparation and clearance.
    /// Successful publication, mass properties, pair cleanup, and host notifications follow clearance.
    /// </remarks>
    /// <param name="definition">Replacement geometry from the supported native shape family.</param>
    /// <param name="localOffset">Displacement from the owner origin in its local coordinates.</param>
    /// <param name="position">Authoritative position in world coordinates.</param>
    /// <param name="budget">Independent work limits for discovery, candidate inspection and geometry.</param>
    /// <param name="scratch">Reusable caller-owned query storage. Capacity limits can prevent completion.</param>
    /// <param name="result">Posture outcome on completion, or null if the bounded check could not complete.</param>
    /// <param name="blocker">Collider preventing clearance when the posture is blocked.</param>
    /// <param name="notificationException">Exception raised by post-publication notification, if any. Inspect it even when geometry was committed.</param>
    /// <param name="work">Work charged during this attempt, including incomplete attempts.</param>
    /// <param name="publishSynchronizedState">Optional host callback for publishing synchronized state after clearance succeeds or the posture is unchanged.</param>
    /// <returns>Completed when the result is authoritative. Other statuses describe why the bounded attempt could not finish.</returns>
    /// <exception cref="System.ArgumentNullException"><paramref name="scratch"/> is null.</exception>
    /// <exception cref="System.InvalidOperationException">The supplied scratch is already in use.</exception>
    public PhysicsQueryExecutionStatus TryReconfigureCollider(
        ColliderShapeDefinition2D definition, Vector2d localOffset, Vector2d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out LSCollider2D? blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null)
    {
        var status = TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: false,
            out result, out var found, out notificationException, out work, publishSynchronizedState);
        blocker = found.Collider2D;
        return status;
    }

    /// <summary>Attempts bounded 2D collider reconfiguration with clearance in both dimensions.</summary>
    /// <remarks>
    /// Requires <see cref="PhysicsRuntimeMode.Mixed"/> and the existing circle or capsule family.
    /// Checks native blockers first, followed by opposite-dimension blockers, in registration order
    /// within each dimension. Both searches share the budget, and exact touching is allowed.
    /// A verified blocker identifies its dimension and registered root collider. If a relevant shape
    /// pair cannot be classified exactly or the budget runs out, the attempt is incomplete.
    /// Trigger pairs do not block clearance. An unchanged request skips clearance and still publishes.
    /// </remarks>
    /// <param name="definition">Replacement geometry in the collider's existing family.</param>
    /// <param name="localOffset">Unscaled collider offset from the body root.</param>
    /// <param name="position">Authoritative X/Z body-root position. The host world Y is retained.</param>
    /// <param name="budget">Work limits shared by detached preparation and both clearance searches.</param>
    /// <param name="scratch">Caller-owned query storage. Serialize this call with world mutation.</param>
    /// <param name="result">Posture outcome on completion, or null when the attempt is incomplete.</param>
    /// <param name="blocker">The first proven blocker, or the default value when there is none or the attempt is incomplete.</param>
    /// <param name="notificationException">A post-acceptance notification failure, or null.</param>
    /// <param name="work">Work charged, including on incomplete attempts.</param>
    /// <param name="publishSynchronizedState">Optional host publisher, called after physical acceptance and before pair exits.</param>
    /// <returns>Completed when the outcome is authoritative, or the reason the attempt could not complete.</returns>
    public PhysicsQueryExecutionStatus TryReconfigureColliderMixed(
        ColliderShapeDefinition2D definition, Vector2d localOffset, Vector2d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out ColliderReconfigurationBlocker blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null) =>
        TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: true,
            out result, out blocker, out notificationException, out work, publishSynchronizedState);

    private PhysicsQueryExecutionStatus TryReconfigureColliderBounded(
        ColliderShapeDefinition2D definition, Vector2d localOffset, Vector2d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch, bool mixed,
        out ColliderReconfigurationStatus? result, out ColliderReconfigurationBlocker blocker,
        out Exception? notificationException, out PhysicsQueryWork work, Action? publishSynchronizedState)
    {
        result = null;
        blocker = default;
        notificationException = null;
        work = default;
        ChronicleGuard.ThrowIfNull(scratch, nameof(scratch));
        definition.EnsureDefined();
        ThrowIfRuntimeRegistrationMissing();
        if (mixed ? Context.Settings.RuntimeMode != PhysicsRuntimeMode.Mixed : !SupportsNativeColliderReconfiguration)
            return PhysicsQueryExecutionStatus.UnsupportedRuntimeMode;
        ValidateReconfigurationFamily(definition);

        var meter = new PhysicsQueryMeter(budget);
        LSCollider2D? candidate = null;
        scratch.Borrow();
        try
        {
            ulong sequence = Context.ObservedGridChangeSequence;
            var status = PhysicsQueryScratch.CheckView(Context, sequence, ref meter, PhysicsQueryExecutionStatus.WorldNotReady);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (!PhysicsQueryScratch.ChargePosturePreparation(Agent.Transform, ref meter))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!TryGetReconfigurationWorldPosition(position, out Vector3d worldPosition))
                return PhysicsQueryExecutionStatus.Unrepresentable;

            candidate = scratch.GetPostureCandidate(definition);
            try
            {
                candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position);
            }
            catch (Exception exception) when (exception is ArgumentException or InvalidOperationException or OverflowException)
            {
                return PhysicsQueryExecutionStatus.Unrepresentable;
            }

            bool unchanged = MatchesReconfiguration(candidate, position);
            ColliderReconfigurationBlocker found = default;
            if (!unchanged)
            {
                status = FindColliderReconfigurationBlocker(candidate, ref meter, bounded: true, mixed, out found);
                if (status != PhysicsQueryExecutionStatus.Completed)
                    return status;
            }
            status = PhysicsQueryScratch.CheckView(Context, sequence, ref meter);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (found.Dimension != GravitasColliderDimension.None)
            {
                blocker = found;
                result = ColliderReconfigurationStatus.Blocked;
                return PhysicsQueryExecutionStatus.Completed;
            }

            if (!unchanged && !TryCommitReconfigurationGeometry(candidate, position, worldPosition, mixed))
                return PhysicsQueryExecutionStatus.Unrepresentable;
            result = unchanged ? ColliderReconfigurationStatus.Unchanged : ColliderReconfigurationStatus.Applied;
        }
        finally
        {
            candidate?.ClearBindingState();
            scratch.Release(0);
            work = meter.Work;
        }

        notificationException = CompleteColliderReconfiguration(result.Value, publishSynchronizedState);
        return PhysicsQueryExecutionStatus.Completed;
    }

    private void ValidateReconfigurationFamily(ColliderShapeDefinition2D definition)
    {
        ColliderType2D expectedShape = definition.Kind switch
        {
            ColliderShapeDefinition2DKind.Circle => ColliderType2D.Circle,
            ColliderShapeDefinition2DKind.Capsule => ColliderType2D.Capsule,
            _ => ColliderType2D.None
        };
        ChronicleGuard.ThrowIfArgument(
            expectedShape == ColliderType2D.None || Collider.Shape != expectedShape,
            nameof(definition),
            "2D collider reconfiguration requires the existing circle or capsule family.");
    }

    private bool TryGetReconfigurationWorldPosition(Vector2d position, out Vector3d worldPosition)
    {
        FixedTransform transform = Agent.Transform;
        worldPosition = new(position.X, transform.WorldPosition.Y, position.Y);
        FixedTransform? parent = transform.Parent;
        return parent == null || (parent.TryInverseTransformPoint(worldPosition, out Vector3d localPosition)
            && parent.TryTransformPoint(localPosition, out Vector3d roundTrip)
            && roundTrip.FuzzyEqualAbsolute(worldPosition, Fixed64.Epsilon));
    }

    private bool MatchesReconfiguration(LSCollider2D candidate, Vector2d position) =>
        _position == position && Collider.MatchesCommittedReconfigurationCandidate(candidate);

    private PhysicsQueryExecutionStatus FindColliderReconfigurationBlocker(
        LSCollider2D candidate, ref PhysicsQueryMeter meter, bool bounded, bool mixed, out ColliderReconfigurationBlocker blocker)
    {
        blocker = default;
        // The grid-backed query index excludes unpartitioned colliders. A rare
        // explicit posture transaction must not omit those registered blockers.
        var physics = Context.Physics2D;
        bool editingCompound = Collider is LSCompoundCollider2D;
        int count = physics.ColliderCount;
        int cursor = bounded ? physics.FirstColliderRegistrationId : 0;
        while (bounded ? cursor >= 0 : cursor < count)
        {
            if (bounded && !meter.ChargeCandidate())
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            LSCollider2D other = bounded ? physics.GetColliderByRegistrationId(cursor, out cursor)
                : physics.GetColliderByServiceIndex(cursor++);
            if (ReferenceEquals(other, Collider) || other.IsTrigger)
                continue;
            // Preserve metered posture work but avoid linked-body and
            // hierarchy checks for distant roots during a compound append.
            if (editingCompound && !CollisionDetection2D.BoundsOverlap(candidate, other))
                continue;
            if (bounded && !meter.ChargeCandidates(Context.Constraints2D.LinkedCollisionProbeLimit))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!physics.RequireCollisionPair(Collider, other))
                continue;

            var status = CollisionDetection2D.CheckPostureCandidatePenetration(candidate, other, ref meter, bounded, out bool penetrates);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (!penetrates)
                continue;

            blocker = new(other);
            return PhysicsQueryExecutionStatus.Completed;
        }
        return mixed
            ? Context.MixedCollisions.FindReconfigurationBlocker(Collider, candidate, ref meter, out blocker)
            : PhysicsQueryExecutionStatus.Completed;
    }

    private bool TryCommitReconfigurationGeometry(
        LSCollider2D candidate, Vector2d position, Vector3d worldPosition, bool preserveSlabHeight = false)
    {
        var massProperties = CalculateReconfigurationMassProperties(candidate);

        // All geometry and mass work has succeeded on detached state. There are
        // no host callbacks until every authoritative view has been published.
        FixedTransform transform = Agent.Transform;
        Vector3d oldLocalPosition = transform.LocalPosition;
        if (!transform.TrySetWorldPositionWithStrictHierarchy(worldPosition))
            return false;
        // Strict hierarchy publication permits an epsilon round trip. Mixed
        // clearance is exact, and the next refresh samples Y from the host.
        if (preserveSlabHeight && transform.WorldPosition.Y != candidate.MixedSlabCenterY)
        {
            transform.LocalPosition = oldLocalPosition;
            return false;
        }
        _position = position;
        Collider.PublishBodyReconfigurationCandidate(candidate);
        (_localCenterOfMassOffset, _momentOfInertia, _inverseMomentOfInertia) = massProperties;
        return true;
    }

    private (Vector2d CenterOfMass, Fixed64 Moment, Fixed64 InverseMoment) CalculateReconfigurationMassProperties(
        LSCollider2D candidate)
    {
        Vector2d centerOfMass = _centerOfMassOffsetExplicit
            ? _localCenterOfMassOffset
            : candidate.CalculateLocalCenterOfMassOffset();
        Fixed64 moment = _mass > Fixed64.Zero
            ? candidate.CalculateMomentOfInertia(_mass, centerOfMass)
            : Fixed64.Zero;
        return (centerOfMass, moment, moment > Fixed64.Zero ? Fixed64.One / moment : Fixed64.Zero);
    }

    private Exception? CompleteColliderReconfiguration(ColliderReconfigurationStatus result, Action? publisher)
    {
        if (result == ColliderReconfigurationStatus.Applied)
        {
            Context.Constraints2D.ClearSolverCachesForBody(this);
            Context.Physics2D.InvalidateContinuousCollisionStateForBodyMutation(this, DynamicId);
            InvalidateContinuousCollisionFrame();
            Context.Collisions2D.RefreshColliderPartitionAfterShapeChange(Collider);
            if (Context.Settings.RuntimeMode.RunsMixedContacts())
                Context.MixedCollisions.Refresh2DColliderPartition(Collider, rebuildShape: false);
            Wake();
        }

        var registration = result == ColliderReconfigurationStatus.Applied ? new ColliderLifetimeToken2D(Collider) : default;
        SwiftList<Exception>? failures = null;
        CaptureSynchronizedStatePublication(publisher, ref failures);
        if (result == ColliderReconfigurationStatus.Applied && registration.IsCurrentLifetime)
        {
            var mixed = Context.MixedCollisions;
            var pending = mixed.CaptureReconfigurationPairs(null, Collider);
            Context.Physics2D.InvalidatePairsForColliderReconfiguration(Collider, ref failures);
            mixed.RetireReconfigurationPairs(pending, ref failures);
        }
        return CollisionNotificationExceptions.ToException(failures);
    }

    private static void CaptureSynchronizedStatePublication(
        Action? publisher, ref SwiftList<Exception>? failures)
    {
        if (publisher == null)
            return;
        try
        {
            publisher();
        }
        catch (Exception exception)
        {
            CollisionNotificationExceptions.Capture(ref failures, exception);
        }
    }
}
