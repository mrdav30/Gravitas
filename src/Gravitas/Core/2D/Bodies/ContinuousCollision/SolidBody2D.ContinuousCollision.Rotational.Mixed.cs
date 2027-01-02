//=======================================================================
// SolidBody2D.ContinuousCollision.Rotational.Mixed.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Support;
using SwiftCollections;
using SwiftCollections.Query;

namespace Gravitas;

/// <content>Searches rotating planar trajectories against spatial targets and resolves mixed contact manifolds.</content>
public sealed partial class SolidBody2D
{
    // World scratch shared by all bodies. Consume the accepted contact before dispatching callbacks.
    private readonly ContactManifold _rotationalMixedKnownManifold;
    private readonly ContactManifold _rotationalMixedEarliestManifold;
    private bool _rotationalMixedKnownContactIsClosing;
    private bool _rotationalMixedEarliestContactIsClosing;
    private ContactWarmStartCache _mixedContinuousCollisionImpulses;
    private ExactContactImpulseState?[]? _mixedContinuousCollisionExactImpulses;
    private readonly SwiftList<LSCollider> _rotationalMixedStatic3DCandidates = new();
    private readonly SwiftList<int> _rotationalMixedMoving3DCandidateIds = new();
    private SwiftHashSet<StaticSurface>? _rotationalMixedSurfaceCandidates;
    private SwiftList<(LSMeshCollider Supplier, int Owner)>? _resolvedMixedSurfaceFamilies;

    private ReadOnlySpan<(LSMeshCollider Supplier, int Owner)> ResolvedMixedSurfaceFamilies(StaticSurface surface) =>
        _resolvedMixedSurfaceFamilies is { } families
            && _continuousCollisionHandoffIgnoredCollider3D is LSMeshCollider previous
            && previous.StaticSurface == surface ? families.AsReadOnlySpan() : default;

    internal void SetMixedContinuousCollisionSamplePose(
        Vector2d position,
        Fixed64 rotation)
    {
        _position = position;
        _rotation = rotation;
        Collider.RebuildRuntimeShapeOnly();
    }

    internal FixedBoundVolume ResolveMixedContinuousCollisionTrajectoryBounds(Fixed64 radius)
    {
        DynamicCcdPlanarBounds planarBounds =
            ResolveContinuousCollisionTrajectoryBounds(radius);
        return new FixedBoundVolume(
            new Vector3d(
                planarBounds.MinX,
                Collider.MixedSlabCenterY - Collider.MixedHalfThickness,
                planarBounds.MinZ),
            new Vector3d(
                planarBounds.MaxX,
                Collider.MixedSlabCenterY + Collider.MixedHalfThickness,
                planarBounds.MaxZ));
    }

    private readonly struct RotationalMixed3DHit
    {
        public RotationalMixed3DHit(
            Fixed64 safeTime,
            MixedContact contact,
            bool hasContact,
            bool hasClosingContact,
            Fixed64 contactTime,
            LSCollider target,
            ContactManifold manifold)
        {
            SafeTime = safeTime;
            Contact = contact;
            HasContact = hasContact;
            HasClosingContact = hasClosingContact;
            ContactTime = contactTime;
            Target = target;
            Manifold = manifold;
        }

        public Fixed64 SafeTime { get; }

        public MixedContact Contact { get; }

        public bool HasContact { get; }
        public bool HasClosingContact { get; }

        public Fixed64 ContactTime { get; }

        public LSCollider Target { get; }
        public ContactManifold Manifold { get; }
    }

    private bool TryFindEarliestMixedRotationalContinuousCollision(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularDistance,
        Fixed64 pivotRadius,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        bool reuseCandidates,
        out RotationalMixed3DHit hit)
    {
        hit = default;
        if (!Context.Settings.RuntimeMode.RunsMixedContacts())
            return false;

        _rotationalMixedSurfaceCandidates?.Clear();
        try
        {
            if (!reuseCandidates)
                GatherMixedRotationalContinuousCollisionCandidates(
                    startPosition,
                    displacement,
                    pivotRadius);

            bool found = false;
            Fixed64 earliestTime = Fixed64.One;
            int earliestOrder = int.MaxValue;
            MixedContact earliestContact = default;
            bool earliestHasContact = false;
            Fixed64 earliestContactTime = Fixed64.Zero;
            LSCollider? earliestTarget = null;

            for (int i = 0; i < _rotationalMixedStatic3DCandidates.Count; i++)
            {
                LSCollider target = _rotationalMixedStatic3DCandidates[i];
                if (target is LSMeshCollider { StaticSurface: { } surface }
                    && (!IsValidMixedRotationalContinuousCollisionTarget(target)
                        || !(_rotationalMixedSurfaceCandidates ??= new()).Add(surface))) continue;
                ConsiderMixedRotationalContinuousCollisionCandidate(
                    target,
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    angularDistance,
                    pivotRadius,
                    elapsedTime,
                    remainingTime,
                    ref found,
                    ref earliestTime,
                    ref earliestOrder,
                    ref earliestContact,
                    ref earliestHasContact,
                    ref earliestContactTime,
                    ref earliestTarget);
            }

            for (int i = 0; i < _rotationalMixedMoving3DCandidateIds.Count; i++)
            {
                SolidBody targetBody = Context.Physics.GetContinuousCollisionCandidate(
                    _rotationalMixedMoving3DCandidateIds[i]);
                if (!IsMovingMixedRotationalContinuousCollisionTarget(targetBody))
                {
                    continue;
                }

                ConsiderMixedRotationalContinuousCollisionCandidate(
                    targetBody.Collider,
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    angularDistance,
                    pivotRadius,
                    elapsedTime,
                    remainingTime,
                    ref found,
                    ref earliestTime,
                    ref earliestOrder,
                    ref earliestContact,
                    ref earliestHasContact,
                    ref earliestContactTime,
                    ref earliestTarget);
            }

            if (!found)
                return false;

            hit = new RotationalMixed3DHit(
                earliestTime,
                earliestContact,
                earliestHasContact,
                _rotationalMixedEarliestContactIsClosing,
                earliestContactTime,
                earliestTarget!,
                _rotationalMixedEarliestManifold);
            return true;
        }
        finally { _rotationalMixedSurfaceCandidates?.Clear(); }
    }

    private void GatherMixedRotationalContinuousCollisionCandidates(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 pivotRadius)
    {
        _rotationalMixedStatic3DCandidates.FastClear();
        _rotationalMixedMoving3DCandidateIds.FastClear();
        Vector3d start3D = new(
            startPosition.X,
            Collider.MixedSlabCenterY,
            startPosition.Y);
        Vector3d end3D = new(
            startPosition.X + displacement.X,
            Collider.MixedSlabCenterY,
            startPosition.Y + displacement.Y);
        FixedBoundVolume bounds = DynamicCcdCandidateIndex.CreateBoundsBetween(
            start3D,
            end3D,
            new Vector3d(
                pivotRadius,
                Collider.MixedHalfThickness,
                pivotRadius));
        Context.MixedCollisions.Collect3DCandidatesInMixedBounds(
            bounds.Min,
            bounds.Max,
            PhysicsLayerMask.All,
            _rotationalMixedStatic3DCandidates,
            staticStyleOnly: true,
            cachePartitionRefresh: true);
        _rotationalMixedStatic3DCandidates.SortInPlace(default(ReplayOrderComparer<LSCollider>));

        SwiftList<int> candidateIds =
            Context.Physics.QueryContinuousCollisionCandidates(bounds);
        _rotationalMixedMoving3DCandidateIds.EnsureCapacity(candidateIds.Count);
        for (int i = 0; i < candidateIds.Count; i++)
            _rotationalMixedMoving3DCandidateIds.Add(candidateIds[i]);
    }

    private void ConsiderMixedRotationalContinuousCollisionCandidate(
        LSCollider target,
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularDistance,
        Fixed64 pivotRadius,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        ref bool found,
        ref Fixed64 earliestTime,
        ref int earliestOrder,
        ref MixedContact earliestContact,
        ref bool earliestHasContact,
        ref Fixed64 earliestContactTime,
        ref LSCollider? earliestTarget)
    {
        // Kinematic clamps against immovable targets consume geometry/time only;
        // dynamic stopping and movable-target response still require full contacts.
        int candidateOrder = target is LSMeshCollider { StaticSurface: { } surface }
            ? surface.ContinuousOrder : ((IPhysicsColliderRegistryItem)target).ReplayOrder;
        if (!IsValidMixedRotationalContinuousCollisionTarget(target)
            || !TryFindEarliestMixedRotationalContinuousCollisionAgainstTarget(
                target,
                startPosition,
                displacement,
                startRotation,
                angularDelta,
                angularDistance,
                pivotRadius,
                elapsedTime,
                remainingTime,
                Fixed64.Zero,
                Fixed64.One,
                needsResponseContact: !IsKinematic || target.Body?.HasSolverMobility == true,
                out Fixed64 candidateTime,
                out MixedContact candidateContact,
                out bool candidateHasContact,
                out Fixed64 candidateContactTime)
            || !ContinuousCollisionMath.ShouldReplaceContinuousCollisionHit(
                candidateTime,
                candidateOrder,
                found,
                earliestTime,
                earliestOrder))
        {
            return;
        }

        found = true;
        earliestTime = candidateTime;
        earliestOrder = candidateOrder;
        earliestContact = candidateContact;
        earliestHasContact = candidateHasContact;
        earliestContactTime = candidateContactTime;
        earliestTarget = target;
        _rotationalMixedEarliestManifold.CopyFrom(_rotationalMixedKnownManifold, Context.FrameCount);
        _rotationalMixedEarliestContactIsClosing = _rotationalMixedKnownContactIsClosing;
    }

    private bool TryFindEarliestMixedRotationalContinuousCollisionAgainstTarget(
        LSCollider target,
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 angularDistance,
        Fixed64 pivotRadius,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        Fixed64 searchStart,
        Fixed64 searchEnd,
        bool needsResponseContact,
        out Fixed64 safeTime,
        out MixedContact contact,
        out bool hasContact,
        out Fixed64 contactTime)
    {
        safeTime = Fixed64.Zero;
        contact = default;
        hasContact = false;
        contactTime = Fixed64.Zero;
        _rotationalMixedKnownManifold.BeginUpdate(Context.FrameCount);
        _rotationalMixedKnownContactIsClosing = false;
        StaticSurface? surface = (target as LSMeshCollider)?.StaticSurface;
        ReadOnlySpan<(LSMeshCollider Supplier, int Owner)> resolved = surface == null
            ? default : ResolvedMixedSurfaceFamilies(surface);
        SolidBody? targetBody = target.Body;
        bool samplesTargetMotion = targetBody != null
            && IsMovingMixedRotationalContinuousCollisionTarget(targetBody);
        Vector2d originalSourcePosition = Position;
        Fixed64 originalSourceRotation = Rotation;
        Vector3d originalTargetPosition = targetBody?.Position3d ?? Vector3d.Zero;
        FixedQuaternion originalTargetRotation = targetBody?.Rotation
            ?? FixedQuaternion.Identity;
        if (samplesTargetMotion)
            targetBody!.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);

        try
        {
            SampleMixedRotationalContinuousPairPose(startPosition, displacement, startRotation, angularDelta,
                searchStart, elapsedTime, remainingTime, targetBody, samplesTargetMotion);
            // Resolve an actual closing start before midpoint refinement can
            // introduce penetration. Retain the complete native matched rows.
            if (needsResponseContact && (surface?.IntersectsMixedContinuous(Collider, resolved: resolved)
                    ?? CollisionDetectionMixed.IntersectsForContinuousCollision(target, Collider)))
            {
                BuildMixedRotationalContinuousContact(target,
                    ResolveRotationalFrameFraction(elapsedTime, remainingTime, searchStart),
                    out contact, out _rotationalMixedKnownContactIsClosing);
                if (_rotationalMixedKnownContactIsClosing)
                {
                    _rotationalMixedKnownManifold.CopyFrom(Context.CollisionScratch.MixedManifold, Context.FrameCount);
                    safeTime = contactTime = searchStart;
                    hasContact = true;
                    return true;
                }
            }
            Span<RotationalInterval> intervals =
                stackalloc RotationalInterval[
                    ContinuousCollisionMath.RotationalIntervalMaxDepth + 2];
            int intervalCount = 1;
            int processedNodeCount = 0;
            bool hasKnownContact = false;
            Fixed64 knownContactTime = Fixed64.One;
            intervals[0] = new RotationalInterval(
                searchStart,
                searchEnd,
                depth: 0);

            Fixed64 sourceRadius = ResolveAngularMotionRadius(pivotRadius);
            Fixed64 targetRadius = samplesTargetMotion
                ? targetBody!.ResolveAngularMotionRadius(targetBody.ResolveContinuousCollisionProxyRadius())
                : Fixed64.Zero;
            while (intervalCount > 0)
            {
                RotationalInterval interval = intervals[--intervalCount];
                Fixed64 midpoint =
                    (interval.LowerTime + interval.UpperTime) * Fixed64.Half;
                Fixed64 intervalSpan = interval.UpperTime - interval.LowerTime;
                SampleMixedRotationalContinuousPairPose(
                    startPosition,
                    displacement,
                    startRotation,
                    angularDelta,
                    midpoint,
                    elapsedTime,
                    remainingTime,
                    targetBody,
                    samplesTargetMotion);
                processedNodeCount++;

                bool hasMotionBound =
                    ContinuousCollisionMath.TryResolveRotationalIntervalMotionBound(
                        displacement,
                        angularDistance,
                        sourceRadius,
                        intervalSpan,
                        out Fixed64 motionBound);
                if (hasMotionBound && samplesTargetMotion)
                {
                    Fixed64 lowerFraction = ResolveRotationalFrameFraction(
                        elapsedTime,
                        remainingTime,
                        interval.LowerTime);
                    Fixed64 upperFraction = ResolveRotationalFrameFraction(
                        elapsedTime,
                        remainingTime,
                        interval.UpperTime);
                    bool targetBoundResolved = targetBody!.TryResolveContinuousCollisionMotionBound(
                        lowerFraction,
                        upperFraction,
                        targetRadius,
                        out Fixed64 targetMotionBound);
                    bool combinedBoundResolved = Fixed64.TryAdd(
                        motionBound,
                        targetMotionBound,
                        out motionBound);
                    hasMotionBound = targetBoundResolved & combinedBoundResolved;
                }

                bool sampleHasContact = surface != null ? surface.IntersectsMixedContinuous(Collider, resolved: resolved)
                    : CollisionDetectionMixed.IntersectsForContinuousCollision(target, Collider);
                if (sampleHasContact
                    && (!hasKnownContact || midpoint < knownContactTime))
                {
                    hasKnownContact = true;
                    knownContactTime = midpoint;
                }

                Fixed64 shapeGap = default;
                bool shapeGapSupported = false;
                bool hasShapeGap = surface == null && CollisionDetectionMixed.TryGetRotationalSeparationGap(
                    target,
                    Collider,
                    out shapeGap,
                    out shapeGapSupported);
                Fixed64 characteristicScale = target is LSSphereCollider sphere
                    ? FixedMath.Max(pivotRadius, sphere.ScaledRadius)
                    : pivotRadius;
                bool shapeGapCertifiesSeparation = shapeGapSupported
                    && hasShapeGap
                    && ContinuousCollisionMath.TrySubtractClosestFeatureUncertainty(
                        shapeGap,
                        characteristicScale,
                        out Fixed64 conservativeShapeGap)
                    && conservativeShapeGap > motionBound;
                bool fallbackBoundsCertifySeparation = !sampleHasContact && hasMotionBound && !shapeGapSupported
                    && (surface != null ? !surface.IntersectsMixedContinuous(Collider, motionBound, resolved)
                        : ContinuousCollisionBounds.AreSeparated(target, Collider, motionBound)
                            || !CollisionDetectionMixed.IntersectsForContinuousCollision(target, Collider, motionBound));
                if (!sampleHasContact
                    && hasMotionBound
                    && (shapeGapCertifiesSeparation || fallbackBoundsCertifySeparation))
                {
                    continue;
                }

                if (ContinuousCollisionMath.TryResolveRotationalSearchLimit(
                        interval,
                        processedNodeCount,
                        hasKnownContact,
                        knownContactTime,
                        out safeTime,
                        out contactTime,
                        out hasContact))
                {
                    // A later witness cannot authorize response at an earlier unresolved frontier.
                    if (hasContact && needsResponseContact && contactTime == safeTime)
                    {
                        // Reconstruct complete matched rows at the admitted response pose.
                        SampleMixedRotationalContinuousPairPose(startPosition, displacement, startRotation, angularDelta, contactTime,
                            elapsedTime, remainingTime, targetBody, samplesTargetMotion);
                        BuildMixedRotationalContinuousContact(target,
                            ResolveRotationalFrameFraction(elapsedTime, remainingTime, contactTime),
                            out contact, out _rotationalMixedKnownContactIsClosing);
                        _rotationalMixedKnownManifold.CopyFrom(Context.CollisionScratch.MixedManifold, Context.FrameCount);
                    }
                    return true;
                }

                int childDepth = interval.Depth + 1;
                if (sampleHasContact)
                {
                    intervals[intervalCount++] =
                        new RotationalInterval(
                            interval.LowerTime,
                            midpoint,
                            childDepth);
                    continue;
                }

                intervals[intervalCount++] =
                    new RotationalInterval(
                        midpoint,
                        interval.UpperTime,
                        childDepth);
                intervals[intervalCount++] =
                    new RotationalInterval(
                        interval.LowerTime,
                        midpoint,
                        childDepth);
            }

            return false;
        }
        finally
        {
            // Translational fallback may visit another candidate or rebuild
            // the impact manifold. Neither can inherit a sampled orientation.
            SetMixedContinuousCollisionSamplePose(originalSourcePosition, originalSourceRotation);
            if (targetBody != null)
                targetBody.SetMixedContinuousCollisionSamplePose(
                    originalTargetPosition,
                    originalTargetRotation);
        }
    }

    private void SampleMixedRotationalContinuousPairPose(
        Vector2d startPosition,
        Vector2d displacement,
        Fixed64 startRotation,
        Fixed64 angularDelta,
        Fixed64 sampleTime,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        SolidBody? targetBody,
        bool samplesTargetMotion)
    {
        Fixed64 rotation = CanonicalizeRotation(startRotation + angularDelta * sampleTime);
        SetMixedContinuousCollisionSamplePose(
            ResolveMotionPosition(startPosition, displacement * sampleTime, startRotation, rotation), rotation);

        if (!samplesTargetMotion)
            return;

        Fixed64 frameFraction = ResolveRotationalFrameFraction(
            elapsedTime,
            remainingTime,
            sampleTime);
        targetBody!.SetMixedContinuousCollisionSamplePose(
            targetBody.SampleContinuousCollisionPosition(frameFraction),
            targetBody.SampleContinuousCollisionRotation(frameFraction));
    }

    private bool TryGetExactSphereCircleTranslationalContact(
        SolidBody target,
        ContinuousCollisionMotionSegment3D targetSegment,
        FixedSegment targetPath,
        Vector3d targetDisplacement,
        Fixed64 targetTravelDistance,
        FixedSegment2d sourcePath,
        Vector2d sourceDisplacement,
        Fixed64 sourceTravelDistance,
        Fixed64 sourceStartRotation,
        Fixed64 sourceAngularDelta,
        out bool requiresRotationalFallback,
        out Fixed64 relativeContactDistance,
        out Fixed64 sourceContactDistance,
        out Fixed64 localClosingSpeed,
        out MixedContact contact)
    {
        requiresRotationalFallback = true;
        relativeContactDistance = default;
        sourceContactDistance = default;
        localClosingSpeed = default;
        contact = default;
        if (Collider is not LSCircleCollider2D circle
            || target.Collider is not LSSphereCollider sphere
            || (targetSegment.AngularDistance != Fixed64.Zero
                && !target.HasRotationInvariantCollider)
            || (sourceAngularDelta != Fixed64.Zero
                && !HasRotationInvariantCollider))
        {
            return false;
        }

        Vector2d originalSourcePosition = _position;
        Fixed64 originalSourceRotation = _rotation;
        Vector3d originalTargetPosition = target.Position3d;
        FixedQuaternion originalTargetRotation = target.Rotation;
        try
        {
            _position = sourcePath.Start;
            _rotation = sourceStartRotation;
            Collider.RebuildRuntimeShapeOnly();
            target.SetMixedContinuousCollisionSamplePose(
                targetPath.Start,
                targetSegment.StartRotation);
            Vector3d cylinderStart = new(
                circle.Center.X,
                circle.MixedSlabCenterY,
                circle.Center.Y);
            Vector3d sphereStart = sphere.Center;
            Vector3d cylinderDisplacement = sourceDisplacement.ToVector3d(Fixed64.Zero);
            Vector3d relativeDisplacement =
                ContinuousCollisionSweepRange.ValidateRelativeDisplacement(
                    targetDisplacement,
                    cylinderDisplacement,
                    out Fixed64 totalDistance);
            if (!WideFiniteAxisIntersection
                    .TryGetSphericallyExpandedFiniteCylinderDirectionFirstDistanceFromHalfAxisLength(
                        sphereStart,
                        relativeDisplacement,
                        cylinderStart,
                        Vector3d.Up,
                        circle.MixedHalfThickness,
                        circle.ScaledRadius,
                        sphere.ScaledRadius,
                        totalDistance,
                        out Fixed64 contactDistance))
            {
                requiresRotationalFallback = false;
                return false;
            }

            relativeContactDistance = contactDistance;
            _ = Fixed64.TryMultiplyDivide(
                sourceTravelDistance,
                contactDistance,
                totalDistance,
                out sourceContactDistance);
            Fixed64 candidateDistance = contactDistance;
            for (int attempt = 0; attempt < 2; attempt++)
            {
                _ = Fixed64.TryMultiplyDivide(
                    sourceTravelDistance,
                    candidateDistance,
                    totalDistance,
                    out Fixed64 sampleSourceDistance);
                _ = Fixed64.TryMultiplyDivide(
                    targetTravelDistance,
                    candidateDistance,
                    totalDistance,
                    out Fixed64 targetContactDistance);
                _position = sourcePath.GetPointAtDistance(
                    sampleSourceDistance,
                    sourceTravelDistance);
                _rotation = sourceStartRotation;
                Collider.RebuildRuntimeShapeOnly();
                target.SetMixedContinuousCollisionSamplePose(
                    targetPath.GetPointAtDistance(
                        targetContactDistance,
                        targetTravelDistance),
                    targetSegment.StartRotation);
                ContactManifold manifold = Context.CollisionScratch.MixedManifold;
                if (CollisionDetectionMixed.TryBuildManifold(target.Collider, Collider, manifold))
                {
                    // Relative displacement is sphere-minus-circle even when the source is 2D.
                    contact = MixedContact.FromManifoldContact(manifold.PrimaryContact);
                    bool closingResolved = Vector3d.TryDot(
                            relativeDisplacement,
                            contact.Normal3DTo2D,
                            out localClosingSpeed);
                    if (closingResolved
                        && localClosingSpeed > Fixed64.Epsilon)
                    {
                        return true;
                    }

                    if (closingResolved)
                        requiresRotationalFallback = false;

                    break;
                }

                if (candidateDistance >= totalDistance)
                    break;

                candidateDistance = FixedMath.Min(
                    totalDistance,
                    candidateDistance + Fixed64.MinIncrement);
            }

            relativeContactDistance = default;
            sourceContactDistance = default;
            localClosingSpeed = default;
            contact = default;
            return false;
        }
        finally
        {
            _position = originalSourcePosition;
            _rotation = originalSourceRotation;
            Collider.RebuildRuntimeShapeOnly();
            target.SetMixedContinuousCollisionSamplePose(
                originalTargetPosition,
                originalTargetRotation);
        }
    }

    private void BuildMixedRotationalContinuousContact(LSCollider target,
        Fixed64 frameFraction, out MixedContact contact, out bool contactIsClosing)
    {
        ContactManifold manifold = Context.CollisionScratch.MixedManifold;
        contact = default;
        contactIsClosing = false;
        // Admission already retained this geometric witness; closing rows only authorize response.
        if (target is LSMeshCollider { StaticSurface: { } surface })
        {
            manifold.BeginUpdate(Context.FrameCount);
            surface.AppendMixedContinuousContacts(Collider, manifold, ResolvedMixedSurfaceFamilies(surface));
        }
        else CollisionDetectionMixed.TryBuildDiscreteManifold(target, Collider, manifold);
        SolidBody? other = target.Body;
        ContactAnchor center3D = other?.GetMotionAnchor() ?? ContactAnchor.FromWorldPoint(target.Center);
        var center2D = new ContactAnchor(new Vector3d(_position.X, Collider.MixedSlabCenterY, _position.Y),
            FixedQuaternion.FromAxisAngle(Vector3d.Up, -_rotation),
            ExactContactLever2D.ToSpatial(MotionPivot));
        contactIsClosing = MixedContact.TrySelectClosingContact(manifold, center3D,
            other?.GetContinuousCollisionImpactLinearVelocity(frameFraction) ?? Vector3d.Zero,
            other?.GetContinuousCollisionImpactAngularVelocity(frameFraction) ?? Vector3d.Zero,
            center2D, IsKinematic ? SampleContinuousCollisionLinearVelocity(frameFraction) : _linearVelocity,
            IsKinematic ? SampleContinuousCollisionAngularVelocity(frameFraction) : _angularVelocity, out contact, Collider);
    }

    private bool IsValidMixedRotationalContinuousCollisionTarget(LSCollider target)
    {
        bool resolvedDomain = target is LSMeshCollider { StaticSurface: { } surface }
            && !ResolvedMixedSurfaceFamilies(surface).IsEmpty;
        return target.IsActive
            && !target.IsTrigger
            && (resolvedDomain || !ContinuousCollisionCandidateOrdering.IsIgnoredTarget(
                target,
                _continuousCollisionHandoffIgnoredCollider3D))
            && Context.MixedCollisions.RequireCollisionPair(target, Collider);
    }

    private bool IsMovingMixedRotationalContinuousCollisionTarget(SolidBody target)
    {
        if (target.IsKinematic)
            target.EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);

        return (IsKinematic || !target.ShouldOwnContinuousCollisionMovingPair(
                HasContinuousCollisionRotationalMotion))
            && IsValidMixedRotationalContinuousCollisionTarget(target.Collider)
            && (target.IsKinematic
                ? target.HasContinuousCollisionMotion
                : target.IsDynamic);
    }

    private bool TryApplyMixedTranslationalManifoldResponse(SolidBody target,
        Vector2d sourcePosition, Vector3d targetPosition, Fixed64 elapsedTime, Fixed64 remainingTime,
        MixedContact contact = default)
    {
        Fixed64 fraction = ResolveContinuousCollisionFrameFraction(elapsedTime);
        Fixed64 sourceRotation = SampleContinuousCollisionRotation(fraction);
        // The linear sweep holds orientation fixed. Sample the actual origin at impact.
        Vector2d sampledPosition = ResolveMotionPosition(sourcePosition, Vector2d.Zero, Rotation, sourceRotation);
        ContactManifold? manifold = null;
        if (!contact.HasContact)
        {
            // A compound or mesh must rebuild all rows, including supplier materials.
            FixedQuaternion targetRotation = target.SampleContinuousCollisionRotation(fraction);
            Vector2d originalSourcePosition = Position;
            Fixed64 originalSourceRotation = Rotation;
            Vector3d originalTargetPosition = target.Position3d;
            FixedQuaternion originalTargetRotation = target.Rotation;
            manifold = _rotationalMixedKnownManifold;
            try
            {
                SetMixedContinuousCollisionSamplePose(sampledPosition, sourceRotation);
                target.SetMixedContinuousCollisionSamplePose(targetPosition, targetRotation);
                if (!CollisionDetectionMixed.TryBuildManifold(target.Collider, Collider, manifold))
                    return false;
                contact = MixedContact.FromManifoldContact(manifold.PrimaryContact);
            }
            finally
            {
                SetMixedContinuousCollisionSamplePose(originalSourcePosition, originalSourceRotation);
                target.SetMixedContinuousCollisionSamplePose(originalTargetPosition, originalTargetRotation);
            }
        }
        if (!TryApplyMixedRotationalContinuousCollisionResponse(target.Collider, contact, Fixed64.Zero,
                sampledPosition, Vector2d.Zero, sourceRotation, Fixed64.Zero, elapsedTime, remainingTime, manifold))
            return false;
        // The rotational outer loop appends this segment itself; the translational owner needs it here.
        if (HasSolverMobility)
        {
            UpdateContinuousCollisionFrameTrajectory(sourcePosition, _linearVelocity, elapsedTime);
            Context.Physics2D.RefreshContinuousCollisionCandidate(this);
        }
        return true;
    }

    internal bool TryApplyMixedRotationalContinuousCollisionResponse(
        LSCollider targetCollider,
        MixedContact contact,
        Fixed64 localContactTime,
        Vector2d sourceSegmentStart,
        Vector2d sourceDisplacement,
        Fixed64 sourceSegmentStartRotation,
        Fixed64 sourceAngularDelta,
        Fixed64 elapsedTime,
        Fixed64 remainingTime,
        ContactManifold? manifold = null)
    {
        Fixed64 frameFraction = ResolveRotationalFrameFraction(
            elapsedTime,
            remainingTime,
            localContactTime);
        Fixed64 consumedTime = remainingTime * localContactTime;
        Fixed64 impactElapsedTime = elapsedTime + consumedTime;
        Fixed64 remainingAfterImpact = remainingTime - consumedTime;
        Fixed64 sourceRotation = CanonicalizeRotation(
            sourceSegmentStartRotation + sourceAngularDelta * localContactTime);
        Vector2d sourcePosition = ResolveMotionPosition(sourceSegmentStart,
            sourceDisplacement * localContactTime, sourceSegmentStartRotation, sourceRotation);
        Vector2d sourceLinearVelocity = IsKinematic
            ? SampleContinuousCollisionLinearVelocity(frameFraction)
            : _linearVelocity;
        Fixed64 sourceAngularVelocity = IsKinematic
            ? SampleContinuousCollisionAngularVelocity(frameFraction)
            : _angularVelocity;

        SolidBody? target = targetCollider.Body;
        Vector3d targetPosition = target?.SampleContinuousCollisionPosition(frameFraction)
            ?? targetCollider.Center;
        FixedQuaternion targetRotation = target?.SampleContinuousCollisionRotation(frameFraction)
            ?? FixedQuaternion.Identity;
        Vector3d targetLinearVelocity = target?.GetContinuousCollisionImpactLinearVelocity(frameFraction)
            ?? Vector3d.Zero;
        Vector3d targetAngularVelocity = target?.GetContinuousCollisionImpactAngularVelocity(frameFraction)
            ?? Vector3d.Zero;
        SolidBody? targetResponseBody = target?.HasSolverMobility == true ? target : null;
        SolidBody2D? sourceResponseBody = HasSolverMobility ? this : null;
        ContactAnchor targetCenter = new(targetPosition, targetRotation,
            target?.MotionPivot ?? Vector3d.Zero);
        Vector3d sourcePosition3D = new(sourcePosition.X, Collider.MixedSlabCenterY, sourcePosition.Y);
        var sourceCenter = new ContactAnchor(sourcePosition3D,
            FixedQuaternion.FromAxisAngle(Vector3d.Up, -sourceRotation),
            ExactContactLever2D.ToSpatial(MotionPivot));
        if (manifold == null)
        {
            _rotationalMixedKnownManifold.BeginUpdate(Context.FrameCount);
            _rotationalMixedKnownManifold.AddContact(default, contact.ToManifoldContact());
            manifold = _rotationalMixedKnownManifold;
        }
        if (!MixedContact.TrySelectClosingContact(manifold, targetCenter, targetLinearVelocity,
                targetAngularVelocity, sourceCenter, sourceLinearVelocity, sourceAngularVelocity, out _, Collider))
            return false;
        var impact = new ContactResponseSnapshot(targetPosition, sourcePosition3D, targetCenter, sourceCenter,
            targetLinearVelocity, targetAngularVelocity, ExactContactLever2D.ToSpatial(sourceLinearVelocity),
            new Vector3d(Fixed64.Zero, -sourceAngularVelocity, Fixed64.Zero), sourceAngularVelocity);
        if (!CollisionResponseMixed.TrySolveManifoldVelocity(targetCollider, Collider, manifold, impact,
                ref _mixedContinuousCollisionImpulses, ref _mixedContinuousCollisionExactImpulses,
                out ContactResponseSnapshot solved)) return false;
        Vector3d postTargetLinearVelocity = solved.LinearA;
        Vector3d postTargetAngularVelocity = solved.AngularA;
        Vector2d postSourceLinearVelocity = solved.LinearB.ToVector2d();
        Fixed64 postSourceAngularVelocity = solved.PlanarAngularB;
        Vector3d targetResolvedPosition = default;
        bool sourceStateAvailable = sourceResponseBody == null
            || CanAppendContinuousCollisionFrameSegment(impactElapsedTime)
                && Context.Physics2D.CanAdmitContinuousCollisionCandidateRefresh(this);
        bool targetStateAvailable = targetResponseBody == null
            || targetResponseBody.CanApplyContinuousCollisionHandoff(targetPosition, targetRotation,
                remainingAfterImpact, out targetResolvedPosition);
        if (!(sourceStateAvailable & targetStateAvailable)) return false;
        if (sourceResponseBody != null)
            ValidateContinuousCollisionPosition(sourcePosition, postSourceLinearVelocity,
                Context.DeltaTime - impactElapsedTime, sourceRotation, postSourceAngularVelocity);
        if (targetResponseBody != null)
            targetResponseBody.ValidateContinuousCollisionHandoffPosition(targetResolvedPosition, postTargetLinearVelocity,
                postTargetAngularVelocity, remainingAfterImpact, targetRotation);

        if (sourceResponseBody != null)
            _ = Context.Physics2D.TryReserveContinuousCollisionCandidateRefresh(this);

        if (targetResponseBody != null)
        {
            // Dirty overlay capacity is the registered-body count, so a valid
            // registered target cannot exhaust this reservation.
            _ = Context.Physics.TryReserveContinuousCollisionCandidateRefresh(
                targetResponseBody);
            targetResponseBody.ApplyContinuousCollisionHandoffReserved(
                targetResolvedPosition,
                targetRotation,
                postTargetLinearVelocity,
                postTargetAngularVelocity,
                remainingAfterImpact,
                ignoredCollider2D: Collider);
        }

        if (sourceResponseBody != null)
        {
            WakeFromCollision();
            _linearVelocity = postSourceLinearVelocity;
            _angularVelocity = postSourceAngularVelocity;
            RefreshLinearSpeed();
            RefreshAngularSpeed();
        }

        // This static-target path has no host callbacks between response and
        // the next search. Retain only closing, producer-certified face families;
        // the prepared local mapping keeps unknown provenance conservative.
        _resolvedMixedSurfaceFamilies?.Clear();
        if (targetCollider is LSMeshCollider { StaticSurface: { } surface })
            surface.CaptureMixedContinuousFamilies(manifold, impact, Collider, _resolvedMixedSurfaceFamilies ??= new());

        return true;
    }
}
