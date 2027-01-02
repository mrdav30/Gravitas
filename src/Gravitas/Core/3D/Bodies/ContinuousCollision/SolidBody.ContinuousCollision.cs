//=======================================================================
// SolidBody.ContinuousCollision.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using SwiftCollections.Query;

namespace Gravitas;

/// <content>Tracks spatial motion segments and samples the body trajectory for continuous collision detection.</content>
public partial class SolidBody
{
    private LSCollider? _continuousCollisionHandoffIgnoredCollider3D;
    private LSCollider2D? _continuousCollisionHandoffIgnoredCollider2D;

    // A callback can rebuild a trajectory under the same frame token.
    // Only the service knows when the original segment entered its index.
    internal bool InitialContinuousCollisionPathIndexed { get; set; }

    internal Vector3d ContinuousCollisionFrameStart
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => ResolveLegacyContinuousCollisionFrameStart();
    }

    internal Vector3d ContinuousCollisionFrameDisplacement
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => ResolveLegacyContinuousCollisionFrameDisplacement();
    }

    internal FixedQuaternion ContinuousCollisionFrameRotation
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionTrajectory[0].StartRotation;
    }

    internal Vector3d ContinuousCollisionFrameEnd
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1].EndPosition;
    }

    internal FixedQuaternion ContinuousCollisionFrameTargetRotation
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1].TargetRotation;
    }

    internal int ContinuousCollisionTrajectoryCount =>
        _continuousCollisionTrajectory.Count;

    internal ContinuousCollisionMotionSegment3D GetContinuousCollisionTrajectorySegment(
        int index) =>
        _continuousCollisionTrajectory[index];

    // Preserve the centered angular threshold. A smaller turn can still
    // translate an offset origin far enough to require continuous sampling.
    private bool HasAngularMotion(Fixed64 angle) =>
        angle > Fixed64.Epsilon || (angle > Fixed64.Zero
            && angle * ColliderGeometryPolicy.Magnitude(MotionPivot) > Fixed64.Epsilon);

    internal bool HasContinuousCollisionMotion
    {
        get
        {
            for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
            {
                ContinuousCollisionMotionSegment3D segment =
                    _continuousCollisionTrajectory[i];
                if (segment.Displacement.MagnitudeSquared > Fixed64.Epsilon
                    || HasAngularMotion(segment.AngularDistance))
                {
                    return true;
                }
            }

            return false;
        }
    }

    internal bool ShouldOwnContinuousCollisionMovingPair(bool otherHasRotationalMotion)
    {
        if (!IsKinematic || !ShouldUseContinuousCollision(out ContinuousCollisionMode mode))
            return false;

        EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
        if (!HasContinuousCollisionMotion)
            return false;
        if (mode == ContinuousCollisionMode.Continuous)
            return true;

        Fixed64 proxyRadius = ResolveContinuousCollisionProxyRadius();
        Vector3d displacement = ContinuousCollisionFrameDisplacement;

        Fixed64 angularDistance = ResolveKinematicAngularDistanceRadians(
            ContinuousCollisionFrameRotation,
            ContinuousCollisionFrameTargetRotation);
        bool requiresTargetSampling = angularDistance <= Fixed64.Epsilon
            && otherHasRotationalMotion;
        return requiresTargetSampling
            | angularDistance * proxyRadius > proxyRadius
            | !ContinuousCollisionMath.IsWithinProxyRadius(
                displacement,
                displacement.MagnitudeSquared,
                proxyRadius);
    }

    internal bool HasContinuousCollisionRotationalMotion
    {
        get
        {
            for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
            {
                if (HasAngularMotion(_continuousCollisionTrajectory[i].AngularDistance))
                    return true;
            }

            return false;
        }
    }

    // Different sources often test the same target at the same frame fraction.
    // Only the orbit position belongs to the trajectory. Collider state must
    // still be checked for every pair. A default sample always misses since
    // zero pivots take the linear path before the lookup.
    private (Fixed64 Fraction, Vector3d Pivot, Fixed64 DeltaTime, Vector3d Position) _lastOrbitSample;
    private bool _canReusePreparedEndpoint;

    private void SetOrbitSample(
        (Fixed64 Fraction, Vector3d Pivot, Fixed64 DeltaTime, Vector3d Position) sample,
        bool canReuseEndpoint = false)
    {
        _lastOrbitSample = sample;
        _canReusePreparedEndpoint = canReuseEndpoint;
    }

    // A receiver can run out of usable time before its own turn. At t=1
    // there is no stationary segment to distinguish the stop from the approach.
    // Keep the presence flag with the other body flags. Preparation clears
    // only the flag, and elapsed time zero is a valid impact.
    private bool _hasTerminalImpact;
    private Fixed64 _terminalImpactTime;
    private bool _standaloneTurnCompleted;

    internal bool HasContinuousCollisionApproach =>
        HasPendingContinuousMotion || _hasTerminalImpact || _continuousCollisionTrajectory.Count > 1;

    internal bool HasPendingContinuousMotion =>
        _continuousCollisionHandoffPending && _continuousCollisionHandoffToken == Context.LateSimulateToken;

    internal Vector3d SampleContinuousCollisionPosition(Fixed64 frameFraction)
    {
        if (_continuousCollisionTrajectory.Count == 0)
            return Position3d;

        var segment = ResolveContinuousCollisionSegment(frameFraction);
        var pivot = MotionPivot;
        if (pivot == Vector3d.Zero || segment.AngularVelocity == Vector3d.Zero)
            return segment.SamplePosition(frameFraction);

        bool sameOrbit = _lastOrbitSample.Pivot == pivot && _lastOrbitSample.DeltaTime == Context.DeltaTime;
        if (sameOrbit && _lastOrbitSample.Fraction == frameFraction)
            return _lastOrbitSample.Position;

        var position = ResolveMotionPosition(segment.StartPosition, segment.SampleDisplacement(frameFraction),
            segment.StartRotation, segment.SampleRotation(frameFraction, Context.DeltaTime));
        SetOrbitSample((frameFraction, pivot, Context.DeltaTime, position),
            canReuseEndpoint: _canReusePreparedEndpoint && sameOrbit);
        return position;
    }

    internal FixedQuaternion SampleContinuousCollisionRotation(Fixed64 frameFraction) =>
        _continuousCollisionTrajectory.Count == 0
            ? Rotation
            : ResolveContinuousCollisionSegment(frameFraction).SampleRotation(
                frameFraction,
                Context.DeltaTime);

    internal Vector3d SampleContinuousCollisionLinearVelocity(Fixed64 frameFraction)
    {
        if (_continuousCollisionTrajectory.Count == 0)
            return ProjectLinearMotion(_linearVelocity);

        ContinuousCollisionMotionSegment3D segment =
            ResolveContinuousCollisionSegment(frameFraction);
        Fixed64 duration = (segment.EndFraction - segment.StartFraction) * Context.DeltaTime;
        return ProjectLinearMotion(segment.Displacement / duration);
    }

    internal Vector3d SampleContinuousCollisionAngularVelocity(Fixed64 frameFraction) =>
        _continuousCollisionTrajectory.Count == 0
            ? _angularVelocity
            : ResolveContinuousCollisionSegment(frameFraction).AngularVelocity;

    private Vector3d ResolveLegacyContinuousCollisionFrameStart()
    {
        ContinuousCollisionMotionSegment3D segment =
            _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        if (segment.StartFraction == Fixed64.Zero)
            return segment.StartPosition;

        Vector3d frameDisplacement = ResolveLegacyContinuousCollisionFrameDisplacement();
        return segment.StartPosition - frameDisplacement * segment.StartFraction;
    }

    private Vector3d ResolveLegacyContinuousCollisionFrameDisplacement()
    {
        ContinuousCollisionMotionSegment3D segment =
            _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        Fixed64 remainingFraction = Fixed64.One - segment.StartFraction;
        return segment.Displacement / remainingFraction;
    }

    internal bool HasPreparedContinuousMotion => _continuousCollisionFrameToken == Context.LateSimulateToken;

    internal void ReviseContinuousCollisionMotion()
    {
        // Kinematics follow the host pose. A reset also needs fresh preparation.
        // For other edits, forces are already integrated for this step.
        if (IsKinematic)
            InvalidateContinuousCollisionTrajectory();
        if (!HasPreparedContinuousMotion)
        {
            EnsureContinuousCollisionFramePrepared(Context.LateSimulateToken);
            return;
        }

        Fixed64 elapsed = Fixed64.Zero;
        if (HasPendingContinuousMotion)
        {
            elapsed = Context.DeltaTime - _continuousCollisionHandoffRemainingTime;
        }
        else if (_hasTerminalImpact)
        {
            // An impulse received after the last usable instant changes
            // next-step momentum without scheduling another continuation.
            elapsed = _terminalImpactTime;
            if (Context.DeltaTime - elapsed <= Fixed64.Epsilon)
                return;

            _continuousCollisionHandoffToken = Context.LateSimulateToken;
            _continuousCollisionHandoffRemainingTime = Context.DeltaTime - elapsed;
            _continuousCollisionHandoffPending = true;
        }

        AppendContinuousCollisionSegment(Position3d, Rotation, _linearVelocity, _angularVelocity, elapsed);
    }

    internal bool EnsureContinuousCollisionFramePrepared(long token, bool refreshGroundSupport = false)
    {
        if (_continuousCollisionFrameToken == token)
            return !refreshGroundSupport || RefreshAutomaticGroundSupport();

        // A paused mixed receiver never drained its handoff. Its recoil carries
        // forward, but the ignored partner belongs only to the previous step.
        if (_continuousCollisionHandoffPending & _continuousCollisionHandoffToken != token)
            DiscardContinuousCollisionHandoff();

        // Publish pending authoring before inertia integration and CCD indexing;
        // rotational samples must not introduce a different geometry epoch.
        Collider.RebuildRuntimeShapeOnly(geometryOnly: true);
        // Grounding queries can invoke host callbacks; only body/service entry points opt in.
        if (refreshGroundSupport && !RefreshAutomaticGroundSupport())
            return false;

        Vector3d startPosition = Position3d;
        FixedQuaternion startRotation = Rotation;
        Vector3d displacement;
        Vector3d endPosition;
        FixedQuaternion targetRotation;
        Vector3d angularVelocity;
        Fixed64 angularDistance;
        ContinuousCollisionRotationPath3D rotationPath;
        if (IsKinematic)
        {
            _continuousCollisionAngularVelocityStepStart = Vector3d.Zero;
            Vector3d targetPosition = ProjectLinearEndpoint(
                startPosition,
                _positionTransform.WorldPosition);
            endPosition = targetPosition;
            if (ShouldUseContinuousCollision(out _))
            {
                displacement = ContinuousCollisionSweepRange.ValidateEndpoint(
                    startPosition,
                    targetPosition,
                    out _);
            }
            else
            {
                displacement = targetPosition - startPosition;
            }

            targetRotation = _rotationTransform.WorldRotation.Normalized;
            angularVelocity = FixedQuaternion.ToAngularVelocity(
                targetRotation,
                startRotation,
                Context.DeltaTime);
            angularDistance = ResolveKinematicAngularDistanceRadians(
                startRotation,
                targetRotation);
            rotationPath = ContinuousCollisionRotationPath3D.KinematicSlerp;
        }
        else
        {
            _continuousCollisionAngularVelocityStepStart = _angularVelocity;
            if (!_isSleeping)
            {
                if (CanTranslate)
                {
                    ApplyLinearForces();
                    UpdateLinearVelocity();
                }

                if (CanRotate)
                {
                    ApplyAngularTorques();
                    UpdateAngularVelocity();
                }
            }

            displacement = ProjectLinearMotion(_linearVelocity) * Context.DeltaTime;
            angularVelocity = _angularVelocity;
            targetRotation = IntegrateAngularRotation(
                startRotation,
                angularVelocity,
                Context.DeltaTime);
            endPosition = ResolveMotionPosition(startPosition, displacement, startRotation, targetRotation);
            angularDistance = angularVelocity.Magnitude * Context.DeltaTime;
            rotationPath = ContinuousCollisionRotationPath3D.IntegratedAngularVelocity;
        }

        _continuousCollisionFrameToken = token;
        _handoffPosePending = false;
        SetSingleContinuousCollisionSegment(new ContinuousCollisionMotionSegment3D(
            Fixed64.Zero,
            Fixed64.One,
            startPosition,
            endPosition,
            displacement,
            startRotation,
            angularVelocity,
            targetRotation,
            angularDistance,
            rotationPath));
        return true;
    }

    private void InvalidateContinuousCollisionTrajectory()
    {
        _continuousCollisionFrameToken = -1;
        _handoffPosePending = false;
        InitialContinuousCollisionPathIndexed = false;
        _continuousCollisionAngularVelocityStepStart = Vector3d.Zero;
        SetOrbitSample(default);
        _recoil.Clear();
        _hasTerminalImpact = false;
        _standaloneTurnCompleted = false;
        _continuousCollisionTrajectory.FastClear();
    }

    private void SetSingleContinuousCollisionSegment(
        ContinuousCollisionMotionSegment3D segment)
    {
        // The segment keeps the endpoint even when queries sample another fraction.
        // Only preparation can enable reuse. A handoff or changed orbit clears it.
        SetOrbitSample((Fixed64.One, MotionPivot, Context.DeltaTime, segment.EndPosition),
            canReuseEndpoint: MotionPivot != Vector3d.Zero);
        _recoil.Clear();
        _hasTerminalImpact = false;
        _standaloneTurnCompleted = false;
        _continuousCollisionTrajectory.FastClear();
        _continuousCollisionTrajectory.Add(segment);
        InitialContinuousCollisionPathIndexed = false;
    }

    private void AppendContinuousCollisionSegment(
        Vector3d positionAtElapsedTime,
        Vector3d velocity,
        Fixed64 elapsedTime)
    {
        Fixed64 startFraction = FixedMath.Clamp01(elapsedTime / Context.DeltaTime);
        FixedQuaternion startRotation = SampleContinuousCollisionRotation(startFraction);
        AppendContinuousCollisionSegment(
            ResolveMotionPosition(positionAtElapsedTime, Vector3d.Zero, Rotation, startRotation),
            startRotation,
            velocity,
            _angularVelocity,
            elapsedTime);
    }

    private void AppendContinuousCollisionSegment(
        Vector3d positionAtElapsedTime,
        FixedQuaternion rotationAtElapsedTime,
        Vector3d linearVelocity,
        Vector3d angularVelocity,
        Fixed64 elapsedTime,
        bool stopped = false)
    {
        Fixed64 deltaTime = Context.DeltaTime;
        Fixed64 startFraction = FixedMath.Clamp01(elapsedTime / deltaTime);
        Fixed64 remainingTime = FixedMath.Max(Fixed64.Zero, deltaTime - elapsedTime);
        // A terminal impact has no travel to validate or publish. Freeze
        // the segment before evaluating its endpoint, including rotating casts.
        bool terminal = stopped || remainingTime <= Fixed64.Epsilon;
        if (terminal)
        {
            linearVelocity = angularVelocity = Vector3d.Zero;
        }

        Vector3d displacement = ProjectLinearMotion(linearVelocity) * remainingTime;
        FixedQuaternion targetRotation = IntegrateAngularRotation(
            rotationAtElapsedTime,
            angularVelocity,
            remainingTime);
        Vector3d endPosition = ResolveMotionPosition(positionAtElapsedTime, displacement, rotationAtElapsedTime, targetRotation);
        _continuousCollisionFrameToken = Context.LateSimulateToken;
        InitialContinuousCollisionPathIndexed = false;
        // A handoff can replace the whole trajectory under the same frame token.
        SetOrbitSample(default);
        RemoveSupersededContinuousCollisionSegments(
            startFraction,
            positionAtElapsedTime,
            rotationAtElapsedTime);
        // No segment follows a frame-end strike. Keep its velocity distinct
        // from the approach when another source arrives at that instant.
        _hasTerminalImpact = terminal;
        _terminalImpactTime = elapsedTime;
        if (startFraction >= Fixed64.One && _continuousCollisionTrajectory.Count > 0)
            return;

        _continuousCollisionTrajectory.Add(new ContinuousCollisionMotionSegment3D(
            startFraction,
            Fixed64.One,
            positionAtElapsedTime,
            endPosition,
            displacement,
            rotationAtElapsedTime,
            angularVelocity,
            targetRotation,
            angularVelocity.Magnitude * remainingTime,
            ContinuousCollisionRotationPath3D.IntegratedAngularVelocity));
    }

    private void ValidateContinuousCollisionPosition(Vector3d position, Vector3d velocity, Fixed64 remainingTime)
    {
        Vector3d displacement = ResolveCommittedLinearVelocity(velocity) * remainingTime;
        _ = AddPositionDisplacement(position, displacement);
        if (MotionPivot == Vector3d.Zero || _angularVelocity == Vector3d.Zero)
            return;

        // A straight cast holds the shape at the initial rotation. Validate
        // both actual poses before publishing the response or its trajectory.
        Fixed64 fraction = ResolveContinuousCollisionFrameFraction(Context.DeltaTime - remainingTime);
        FixedQuaternion impactRotation = SampleContinuousCollisionRotation(fraction);
        Vector3d impactPosition = ResolveMotionPosition(position, Vector3d.Zero, Rotation, impactRotation);
        _ = ResolveMotionPosition(impactPosition, displacement, impactRotation,
            IntegrateAngularRotation(impactRotation, remainingTime));
    }

    private Vector3d ResolveCommittedLinearVelocity(Vector3d velocity)
    {
        velocity = ProjectLinearMotion(velocity);
        // An unchanged collision velocity skips refresh, including newly changed environment limits.
        return velocity == _linearVelocity
            ? velocity
            : ResolveLimitedVelocity(velocity, velocity.Magnitude, out _);
    }

    internal bool CanAppendContinuousCollisionSegment(Fixed64 elapsedTime)
    {
        Fixed64 startFraction = FixedMath.Clamp01(elapsedTime / Context.DeltaTime);
        int retainedCount = _continuousCollisionTrajectory.Count;
        while (retainedCount > 0
            && _continuousCollisionTrajectory[retainedCount - 1].StartFraction >= startFraction)
        {
            retainedCount--;
        }

        // At t=1 the impact changes momentum without adding a segment.
        return elapsedTime == Context.DeltaTime || retainedCount <= Context.ContinuousCollisionIterationLimit;
    }

    internal bool TryResolveContinuousCollisionMotionBound(
        Fixed64 lowerFraction,
        Fixed64 upperFraction,
        Fixed64 pivotRadius,
        out Fixed64 motionBound)
    {
        motionBound = Fixed64.Zero;
        for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
        {
            ContinuousCollisionMotionSegment3D segment = _continuousCollisionTrajectory[i];
            Fixed64 lower = FixedMath.Max(lowerFraction, segment.StartFraction);
            Fixed64 upper = FixedMath.Min(upperFraction, segment.EndFraction);
            if (upper <= lower)
                continue;

            if (!segment.TryResolveMotionBound(lower, upper, pivotRadius, out Fixed64 segmentBound)
                || !Fixed64.TryAdd(motionBound, segmentBound, out motionBound))
            {
                motionBound = default;
                return false;
            }
        }

        return true;
    }

    internal FixedBoundVolume ResolveContinuousCollisionTrajectoryBounds(Fixed64 radius)
    {
        Vector3d min = Position3d;
        Vector3d max = Position3d;
        for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
        {
            ContinuousCollisionMotionSegment3D segment = _continuousCollisionTrajectory[i];
            min = Vector3d.Min(min, Vector3d.Min(segment.StartPosition, segment.EndPosition));
            max = Vector3d.Max(max, Vector3d.Max(segment.StartPosition, segment.EndPosition));
        }

        Vector3d extents = Vector3d.One * radius;
        return new FixedBoundVolume(min - extents, max + extents);
    }

    private void RemoveSupersededContinuousCollisionSegments(
        Fixed64 startFraction,
        Vector3d positionAtElapsedTime,
        FixedQuaternion rotationAtElapsedTime)
    {
        while (_continuousCollisionTrajectory.Count > 0
            && _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1]
                .StartFraction >= startFraction)
        {
            _continuousCollisionTrajectory.RemoveAt(
                _continuousCollisionTrajectory.Count - 1);
        }

        if (_continuousCollisionTrajectory.Count == 0)
            return;

        int predecessorIndex = _continuousCollisionTrajectory.Count - 1;
        ContinuousCollisionMotionSegment3D predecessor =
            _continuousCollisionTrajectory[predecessorIndex];
        // A distance just short of the endpoint can round to the full
        // step duration. Preserve the actual hit without spending a slot.
        bool atEnd = startFraction == Fixed64.One;
        if (predecessor.EndFraction <= startFraction && (!atEnd || predecessor.EndPosition == positionAtElapsedTime))
            return;

        Fixed64 localFraction = (startFraction - predecessor.StartFraction)
            / (predecessor.EndFraction - predecessor.StartFraction);
        // The stored displacement is pivot travel. Only the endpoint error
        // belongs to translation when the origin also follows a rotation.
        Vector3d displacement = atEnd
            ? predecessor.Displacement + (positionAtElapsedTime - predecessor.EndPosition)
            : MotionPivot == Vector3d.Zero
                ? positionAtElapsedTime - predecessor.StartPosition
                : predecessor.Displacement * localFraction;
        _continuousCollisionTrajectory[predecessorIndex] =
            new ContinuousCollisionMotionSegment3D(
                predecessor.StartFraction,
                startFraction,
                predecessor.StartPosition,
                positionAtElapsedTime,
                displacement,
                predecessor.StartRotation,
                predecessor.AngularVelocity,
                rotationAtElapsedTime,
                predecessor.AngularDistance * localFraction,
                predecessor.RotationPath);
    }

    private ContinuousCollisionMotionSegment3D ResolveContinuousCollisionSegment(
        Fixed64 frameFraction) =>
        _continuousCollisionTrajectory[
            GetContinuousCollisionTrajectorySegmentIndex(frameFraction)];

    internal int GetContinuousCollisionTrajectorySegmentIndex(
        Fixed64 frameFraction)
    {
        for (int i = _continuousCollisionTrajectory.Count - 1; i > 0; i--)
        {
            ContinuousCollisionMotionSegment3D segment =
                _continuousCollisionTrajectory[i];
            if (frameFraction >= segment.StartFraction)
                return i;
        }

        return 0;
    }

    internal void GetContinuousCollisionTrajectorySegmentRange(
        Fixed64 startFraction,
        out int startIndex,
        out int endExclusive)
    {
        startIndex = startFraction <= Fixed64.Zero
            ? 0
            : GetContinuousCollisionTrajectorySegmentIndex(startFraction);
        endExclusive = _continuousCollisionTrajectory.Count;
    }
}
