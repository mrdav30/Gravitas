//=======================================================================
// SolidBody.ColliderReconfiguration.cs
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

/// <content>Owns exact, transactional 3D collider reconfiguration.</content>
public partial class SolidBody
{
    /// <summary>
    /// Attempts to replace this registered body's primitive geometry and root
    /// pose without replacing its collider, body, or host identity.
    /// </summary>
    /// <remarks>
    /// Sphere, capsule, and finite-cylinder definitions are supported. The
    /// definition must match the collider's existing family. Material, filters,
    /// hierarchy, events, rotation, motion, and runtime identity are retained.
    /// Exact touching is accepted; any physically eligible 3D collider with
    /// positive penetration, even below one raw unit, rejects the transaction.
    /// <paramref name="publishSynchronizedState"/> runs exactly once after an
    /// applied physical state is committed, or after an unchanged state is
    /// confirmed, and before separation callbacks. It does not run for a blocked
    /// transaction. Publisher or separation-callback failures do not roll back
    /// an accepted transaction; pair retirement continues, then one failure is
    /// returned directly or several are aggregated through
    /// <paramref name="notificationException"/>. This keeps the transaction
    /// result distinct from post-commit host notification failure while allowing
    /// a coordinating caller to prevent observers from seeing split state.
    /// </remarks>
    /// <param name="definition">The replacement geometry definition.</param>
    /// <param name="localOffset">The replacement unscaled collider offset.</param>
    /// <param name="position">The replacement authoritative body-root position.</param>
    /// <param name="blocker">The first stable-order collider with positive candidate penetration.</param>
    /// <param name="notificationException">
    /// A synchronized-state publisher or separation-callback failure observed
    /// after an accepted transaction, or <see langword="null"/>. One failure is
    /// returned directly; multiple failures are combined in stable order as an
    /// <see cref="AggregateException"/>.
    /// </param>
    /// <param name="publishSynchronizedState">
    /// Optional dependent-state publisher invoked after the physical result is
    /// committed or confirmed unchanged and before separation callbacks.
    /// </param>
    /// <returns>The exact transaction result.</returns>
    /// <exception cref="ArgumentException">
    /// The definition is default, unsupported, or does not match the existing
    /// collider family.
    /// </exception>
    /// <exception cref="InvalidOperationException">
    /// The body is not registered, the fixed-step transaction is active, or the
    /// candidate geometry or host pose is not representable.
    /// </exception>
    public ColliderReconfigurationStatus TryReconfigureCollider(
        ColliderShapeDefinition definition,
        Vector3d localOffset,
        Vector3d position,
        out LSCollider? blocker,
        out Exception? notificationException,
        Action? publishSynchronizedState = null)
    {
        blocker = null;
        notificationException = null;
        definition.EnsureDefined();
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ValidateReconfigurationFamily(definition);
        ChronicleGuard.ThrowIfTrue(
            !CanPublishRootPosition(position),
            nameof(position),
            "The host transform cannot represent the requested body-root position.");

        LSCollider candidate = definition.CreateRuntimeCollider();
        candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position, Rotation);
        if (MatchesReconfiguration(definition, candidate, localOffset, position))
        {
            notificationException = NotifyColliderReconfiguration(ColliderReconfigurationStatus.Unchanged, publishSynchronizedState);
            return ColliderReconfigurationStatus.Unchanged;
        }

        PhysicsQueryMeter meter = default;
        FindColliderReconfigurationBlocker(candidate, ref meter, bounded: false, out blocker);
        if (blocker != null)
            return ColliderReconfigurationStatus.Blocked;

        ChronicleGuard.ThrowIfTrue(!TryCommitReconfigurationGeometry(definition, localOffset, position),
            nameof(FixedTransform), "Position transform cannot represent the requested world position.");
        notificationException = NotifyColliderReconfiguration(ColliderReconfigurationStatus.Applied, publishSynchronizedState);
        return ColliderReconfigurationStatus.Applied;
    }

    /// <summary>Attempts to replace registered sphere or capsule geometry and its root pose within a bounded clearance query.</summary>
    /// <remarks>
    /// Supports native 3D clearance in <see cref="PhysicsRuntimeMode.ThreeD"/> and <see cref="PhysicsRuntimeMode.Both"/>.
    /// The caller serializes this operation with world and collider mutation. An incomplete
    /// query leaves the live state unchanged and clears outcome outputs. Work limits cover detached preparation
    /// and clearance. Successful publication, mass properties, pair cleanup, and host notifications follow clearance.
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
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out LSCollider? blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null)
    {
        var status = TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: false,
            out result, out var found, out notificationException, out work, publishSynchronizedState);
        blocker = found.Collider3D;
        return status;
    }

    /// <summary>Attempts bounded 3D collider reconfiguration with clearance in both dimensions.</summary>
    /// <remarks>
    /// Requires <see cref="PhysicsRuntimeMode.Mixed"/> and the existing sphere or capsule family.
    /// Checks native blockers first, followed by opposite-dimension blockers, in registration order
    /// within each dimension. Both searches share the budget, and exact touching is allowed.
    /// A verified blocker identifies its dimension and registered root collider. If a relevant shape
    /// pair cannot be classified exactly or the budget runs out, the attempt is incomplete.
    /// Trigger pairs do not block clearance. An unchanged request skips clearance and still publishes.
    /// </remarks>
    /// <param name="definition">Replacement geometry in the collider's existing family.</param>
    /// <param name="localOffset">Unscaled collider offset from the body root.</param>
    /// <param name="position">Authoritative world-space body-root position.</param>
    /// <param name="budget">Work limits shared by detached preparation and both clearance searches.</param>
    /// <param name="scratch">Caller-owned query storage. Serialize this call with world mutation.</param>
    /// <param name="result">Posture outcome on completion, or null when the attempt is incomplete.</param>
    /// <param name="blocker">The first proven blocker, or the default value when there is none or the attempt is incomplete.</param>
    /// <param name="notificationException">A post-acceptance notification failure, or null.</param>
    /// <param name="work">Work charged, including on incomplete attempts.</param>
    /// <param name="publishSynchronizedState">Optional host publisher, called after physical acceptance and before pair exits.</param>
    /// <returns>Completed when the outcome is authoritative, or the reason the attempt could not complete.</returns>
    public PhysicsQueryExecutionStatus TryReconfigureColliderMixed(
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
        in PhysicsQueryBudget budget, PhysicsQueryScratch scratch,
        out ColliderReconfigurationStatus? result, out ColliderReconfigurationBlocker blocker,
        out Exception? notificationException, out PhysicsQueryWork work,
        Action? publishSynchronizedState = null) =>
        TryReconfigureColliderBounded(definition, localOffset, position, budget, scratch, mixed: true,
            out result, out blocker, out notificationException, out work, publishSynchronizedState);

    private PhysicsQueryExecutionStatus TryReconfigureColliderBounded(
        ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position,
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
        if (mixed ? Context.Settings.RuntimeMode != PhysicsRuntimeMode.Mixed : Context.Settings.RuntimeMode is not (PhysicsRuntimeMode.ThreeD or PhysicsRuntimeMode.Both))
            return PhysicsQueryExecutionStatus.UnsupportedRuntimeMode;
        ValidateReconfigurationFamily(definition);
        if (definition.Kind == ColliderShapeDefinitionKind.Cylinder)
            return PhysicsQueryExecutionStatus.UnsupportedGeometry;

        var meter = new PhysicsQueryMeter(budget);
        LSCollider? candidate = null;
        scratch.Borrow();
        try
        {
            ulong sequence = Context.ObservedGridChangeSequence;
            var status = PhysicsQueryScratch.CheckView(Context, sequence, ref meter, PhysicsQueryExecutionStatus.WorldNotReady);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            FixedTransform agentTransform = Agent.Transform;
            if (!PhysicsQueryScratch.ChargePosturePreparation(agentTransform, ref meter)
                || !ReferenceEquals(agentTransform, PositionTransform)
                    && !PhysicsQueryScratch.ChargePosturePreparation(PositionTransform, ref meter))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!CanPublishRootPosition(position))
                return PhysicsQueryExecutionStatus.Unrepresentable;

            candidate = scratch.GetPostureCandidate(definition);
            try
            {
                candidate.PrepareDetachedBodyReconfigurationCandidate(this, localOffset, position, Rotation);
            }
            catch (Exception exception) when (exception is ArgumentException or InvalidOperationException or OverflowException)
            {
                return PhysicsQueryExecutionStatus.Unrepresentable;
            }

            bool unchanged = MatchesReconfiguration(definition, candidate, localOffset, position);
            ColliderReconfigurationBlocker found = default;
            if (!unchanged)
            {
                status = FindColliderReconfigurationBlocker(candidate, ref meter, bounded: true, out var nativeBlocker);
                if (status != PhysicsQueryExecutionStatus.Completed)
                    return status;
                if (nativeBlocker != null)
                    found = new(nativeBlocker);
                else if (mixed)
                {
                    status = Context.MixedCollisions.FindReconfigurationBlocker(Collider, candidate, ref meter, out found);
                    if (status != PhysicsQueryExecutionStatus.Completed)
                        return status;
                }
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

            result = unchanged ? ColliderReconfigurationStatus.Unchanged : ColliderReconfigurationStatus.Applied;
        }
        finally
        {
            candidate?.ReleaseDetachedBodyReconfigurationCandidate();
            scratch.Release(0);
            work = meter.Work;
        }

        if (result == ColliderReconfigurationStatus.Applied && !TryCommitReconfigurationGeometry(definition, localOffset, position))
        {
            result = null;
            return PhysicsQueryExecutionStatus.Unrepresentable;
        }
        notificationException = NotifyColliderReconfiguration(result.Value, publishSynchronizedState);
        return PhysicsQueryExecutionStatus.Completed;
    }

    // The initial compound edit uses a sphere so native posture clearance can
    // test precisely the geometry introduced by the edit.
    internal ColliderReconfigurationStatus TryAppendCompoundPart(
        CompoundColliderPart part, out LSCollider? blocker, out Exception? notificationException)
    {
        LSCompoundCollider compound = RequireEditableCompound();
        ChronicleGuard.ThrowIfArgument(part.Shape.Kind != ColliderShapeDefinitionKind.Sphere,
            nameof(part), "The compound edit prototype appends sphere parts.");

        var parts = new CompoundColliderPart[compound.PartCount + 1];
        compound.Parts.CopyTo(parts);
        parts[^1] = part;
        LSCompoundCollider candidate = PrepareCompoundEdit(compound, parts);

        notificationException = null;
        PhysicsQueryMeter meter = default;
        FindColliderReconfigurationBlocker(candidate.GetPartCollider(parts.Length - 1), ref meter,
            bounded: false, out blocker);
        if (blocker != null)
            return ColliderReconfigurationStatus.Blocked;

        notificationException = CommitCompoundEdit(compound, candidate);
        return ColliderReconfigurationStatus.Applied;
    }

    internal void RemoveLastCompoundPart(out Exception? notificationException)
    {
        LSCompoundCollider compound = RequireEditableCompound();
        ChronicleGuard.ThrowIfTrue(compound.PartCount == 1,
            nameof(Collider), "A compound must retain at least one part.");
        ChronicleGuard.ThrowIfTrue(compound.Parts[^1].Shape.Kind != ColliderShapeDefinitionKind.Sphere,
            nameof(Collider), "The compound edit prototype removes only a trailing sphere part.");

        LSCompoundCollider candidate = PrepareCompoundEdit(compound, compound.Parts[..^1].ToArray());
        // The remaining geometry is a subset of the current compound. It can
        // already be in contact and requires no clearance check.
        notificationException = CommitCompoundEdit(compound, candidate);
    }

    private LSCompoundCollider RequireEditableCompound()
    {
        ThrowIfRuntimeRegistrationMissing();
        Context.ThrowIfFixedStepMutationNotAllowed();
        ChronicleGuard.ThrowIfTrue(Collider.IsDeactivationInProgress,
            nameof(Collider), "A compound cannot be edited during deactivation.");
        ChronicleGuard.ThrowIfTrue(Context.Settings.RuntimeMode != PhysicsRuntimeMode.ThreeD,
            nameof(Collider), "The compound edit prototype requires native ThreeD mode.");
        return Collider as LSCompoundCollider
            ?? throw new InvalidOperationException("The body must own a registered compound collider.");
    }

    private LSCompoundCollider PrepareCompoundEdit(LSCompoundCollider compound, CompoundColliderPart[] parts)
    {
        var candidate = new LSCompoundCollider(parts)
        {
            Material = compound.Material,
            Size = compound.Size,
            Radius = compound.Radius
        };
        candidate.PrepareDetachedBodyReconfigurationCandidate(this, compound.LocalOffset, Position3d, Rotation);
        ChronicleGuard.ThrowIfTrue(!compound.MatchesCommittedReconfigurationCandidate(candidate),
            nameof(Collider), "Publish pending compound pose or scale changes before editing its parts.");
        return candidate;
    }

    private Exception? CommitCompoundEdit(LSCompoundCollider compound, LSCompoundCollider candidate)
    {
        Vector3d centerOfMass = _centerOfMassOffsetExplicit
            ? _localCenterOfMassOffset : candidate.CalculateLocalCenterOfMassOffset();
        var inertia = CalculateInertiaState(candidate, Mass, centerOfMass);

        compound.PublishCompoundEdit(candidate);
        _localCenterOfMassOffset = centerOfMass;
        PublishInertiaState(inertia);
        Context.Constraints3D.ClearSolverCachesForBody(this);
        InvalidateContinuousCollisionTrajectory();
        Context.Physics.InvalidateContinuousCollisionStateForBodyMutation(this, DynamicId);
        compound.Simulate();
        Wake();
        return NotifyColliderReconfiguration(ColliderReconfigurationStatus.Applied, publishSynchronizedState: null);
    }

    private void ValidateReconfigurationFamily(ColliderShapeDefinition definition)
    {
        ColliderType expectedShape = GetSupportedRuntimeShape(definition.Kind);
        ChronicleGuard.ThrowIfArgument(
            expectedShape == ColliderType.None,
            nameof(definition),
            "Collider reconfiguration supports only sphere, capsule, and finite-cylinder definitions.");
        ChronicleGuard.ThrowIfArgument(
            Collider.Shape != expectedShape,
            nameof(definition),
            "Collider reconfiguration cannot replace the existing collider family.");
    }

    private bool MatchesReconfiguration(ColliderShapeDefinition definition, LSCollider candidate,
        Vector3d localOffset, Vector3d position) => Position3d == position
        && Collider.LocalOffset == localOffset
        && Collider.Radius == definition.Radius
        && Collider.Size == definition.Size
        && Collider.MatchesCommittedReconfigurationCandidate(candidate);

    private PhysicsQueryExecutionStatus FindColliderReconfigurationBlocker(
        LSCollider candidate, ref PhysicsQueryMeter meter, bool bounded, out LSCollider? blocker)
    {
        blocker = null;
        var physics = Context.Physics;
        int count = physics.ColliderCount;
        int cursor = bounded ? physics.FirstColliderRegistrationId : 0;
        while (bounded ? cursor >= 0 : cursor < count)
        {
            if (bounded && !meter.ChargeCandidate())
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            LSCollider other = bounded ? physics.GetColliderByRegistrationId(cursor, out cursor)
                : physics.GetColliderByServiceIndex(cursor++);
            if (ReferenceEquals(other, Collider) || other.IsTrigger)
                continue;
            if (bounded && !meter.ChargeCandidates(Context.Constraints3D.LinkedCollisionProbeLimit))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!physics.RequireCollisionPair(Collider, other))
                continue;
            if (bounded && !meter.ChargeGeometry(1))
                return PhysicsQueryExecutionStatus.WorkBudgetExceeded;
            if (!candidate.Bounds.Intersects(other.Bounds))
                continue;

            LSCollider first = candidate;
            LSCollider second = other;
            if (second.Priority > first.Priority)
                (first, second) = (second, first);

            CollisionType collisionType = ColliderSettings.GetCollisionType(
                first.Shape,
                second.Shape);
            if (collisionType == CollisionType.None)
                continue;

            var status = CollisionDetection.CheckPostureCandidatePenetration(candidate, other, ref meter, bounded, out bool penetrates);
            if (status != PhysicsQueryExecutionStatus.Completed)
                return status;
            if (!penetrates)
                continue;

            blocker = other;
            break;
        }

        return PhysicsQueryExecutionStatus.Completed;
    }

    private bool TryCommitReconfigurationGeometry(ColliderShapeDefinition definition, Vector3d localOffset, Vector3d position)
    {
        Collider.PrepareBodyReconfiguration(definition, localOffset, position, Rotation);
        if (!PositionTransform.TrySetWorldPositionWithStrictHierarchy(position, Agent.Transform))
            return false;

        Context.Constraints3D.ClearSolverCachesForBody(this);
        InvalidateContinuousCollisionTrajectory();

        Position3d = position;
        Collider.PublishPreparedBodyReconfiguration(definition, localOffset);
        Collider.Simulate();
        if (Context.Settings.RuntimeMode.RunsMixedContacts())
        {
            Context.Physics.InvalidateContinuousCollisionStateForBodyMutation(this, DynamicId);
            Context.MixedCollisions.Refresh3DColliderPartition(Collider);
        }
        Wake();
        return true;
    }

    private Exception? NotifyColliderReconfiguration(ColliderReconfigurationStatus result, Action? publishSynchronizedState)
    {
        var registration = result == ColliderReconfigurationStatus.Applied ? new ColliderLifetimeToken(Collider) : default;
        SwiftList<Exception>? notificationExceptions = null;
        CaptureSynchronizedStatePublication(
            publishSynchronizedState,
            ref notificationExceptions);
        if (result == ColliderReconfigurationStatus.Applied && registration.IsCurrentLifetime)
            Context.Physics.InvalidatePairsForColliderReconfiguration(
                Collider,
                ref notificationExceptions);
        if (result == ColliderReconfigurationStatus.Applied && registration.IsCurrentLifetime)
            Context.MixedCollisions.InvalidatePairsForColliderReconfiguration(
                Collider, null,
                ref notificationExceptions);
        return CollisionNotificationExceptions.ToException(notificationExceptions);
    }

    private static void CaptureSynchronizedStatePublication(
        Action? publishSynchronizedState,
        ref SwiftList<Exception>? notificationExceptions)
    {
        if (publishSynchronizedState == null)
            return;

        try
        {
            publishSynchronizedState();
        }
        catch (Exception exception)
        {
            CollisionNotificationExceptions.Capture(
                ref notificationExceptions,
                exception);
        }
    }

    private bool CanPublishRootPosition(Vector3d position)
    {
        FixedTransform? parent = PositionTransform.Parent;
        if (parent == null)
            return true;

        return parent.TryInverseTransformPoint(position, out Vector3d localPosition)
            && parent.TryTransformPoint(localPosition, out Vector3d roundTrip)
            && roundTrip.FuzzyEqualAbsolute(position, Fixed64.Epsilon);
    }

    private static ColliderType GetSupportedRuntimeShape(
        ColliderShapeDefinitionKind kind) =>
        kind switch
        {
            ColliderShapeDefinitionKind.Sphere => ColliderType.Sphere,
            ColliderShapeDefinitionKind.Capsule => ColliderType.Capsule,
            ColliderShapeDefinitionKind.Cylinder => ColliderType.Cylinder,
            _ => ColliderType.None
        };
}
