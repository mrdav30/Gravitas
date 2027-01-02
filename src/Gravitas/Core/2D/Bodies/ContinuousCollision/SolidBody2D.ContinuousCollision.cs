//=======================================================================
// SolidBody2D.ContinuousCollision.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;

namespace Gravitas;

/// <content>Tracks planar motion segments and samples the body trajectory for continuous collision detection.</content>
public sealed partial class SolidBody2D
{
    private LSCollider? _continuousCollisionHandoffIgnoredCollider3D;
    private LSCollider2D? _continuousCollisionHandoffIgnoredCollider2D;

    // A callback can rebuild a trajectory under the same frame token.
    // Only the service knows when the original segment entered its index.
    internal bool InitialContinuousCollisionPathIndexed { get; set; }

    internal Vector2d ContinuousCollisionFrameStart
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => ResolveLegacyContinuousCollisionFrameStart();
    }

    internal Vector2d ContinuousCollisionFrameDisplacement
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => ResolveLegacyContinuousCollisionFrameDisplacement();
    }

    internal Fixed64 ContinuousCollisionFrameRotation
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionTrajectory[0].StartRotation;
    }

    internal Vector2d ContinuousCollisionFrameEnd
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1].EndPosition;
    }

    internal Fixed64 ContinuousCollisionFrameTargetRotation
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get
        {
            ContinuousCollisionMotionSegment2D segment =
                _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
            return CanonicalizeRotation(segment.StartRotation + segment.AngularDelta);
        }
    }

    internal int ContinuousCollisionTrajectoryCount =>
        _continuousCollisionTrajectory.Count;

    internal ContinuousCollisionMotionSegment2D GetContinuousCollisionTrajectorySegment(
        int index) =>
        _continuousCollisionTrajectory[index];

    internal bool HasContinuousCollisionMotion
    {
        get
        {
            for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
            {
                ContinuousCollisionMotionSegment2D segment =
                    _continuousCollisionTrajectory[i];
                if (segment.Displacement.MagnitudeSquared > Fixed64.Epsilon
                    || HasContinuousCollisionTurn(segment.AngularDistance))
                {
                    return true;
                }
            }

            return false;
        }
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
        Vector2d displacement = ContinuousCollisionFrameDisplacement;

        Fixed64 angularDistance = Fixed64.Zero;
        for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
            angularDistance += _continuousCollisionTrajectory[i].AngularDistance;

        bool requiresTargetSampling = angularDistance <= Fixed64.Epsilon
            && otherHasRotationalMotion;
        return requiresTargetSampling
            | angularDistance * proxyRadius > proxyRadius
            | !ContinuousCollisionMath.IsWithinProxyRadius(
                displacement,
                displacement.MagnitudeSquared,
                proxyRadius);
    }

    // A sub-epsilon turn can sweep a significant arc around an offset
    // pivot. Keep the angle until the arbiter checks the physical reach.
    private bool HasContinuousCollisionTurn(Fixed64 angularDistance) =>
        angularDistance > Fixed64.Epsilon
        || (angularDistance != Fixed64.Zero && MotionPivot != Vector2d.Zero);

    internal bool HasContinuousCollisionRotationalMotion
    {
        get
        {
            for (int i = 0; i < _continuousCollisionTrajectory.Count; i++)
            {
                if (HasContinuousCollisionTurn(_continuousCollisionTrajectory[i].AngularDistance))
                    return true;
            }

            return false;
        }
    }

    // Different sources often test the same target at the same frame fraction.
    // Only the orbit position belongs to the trajectory. Collider state must
    // still be checked for every pair. A default sample always misses since
    // zero pivots take the linear path before the lookup.
    private (Fixed64 Fraction, Vector2d Pivot, Vector2d Position) _lastOrbitSample;
    private bool _canReusePreparedEndpoint;

    private void SetOrbitSample(
        (Fixed64 Fraction, Vector2d Pivot, Vector2d Position) sample,
        bool canReuseEndpoint = false)
    {
        _lastOrbitSample = sample;
        _canReusePreparedEndpoint = canReuseEndpoint;
    }

    internal Vector2d SampleContinuousCollisionPosition(Fixed64 frameFraction)
    {
        if (_continuousCollisionTrajectory.Count == 0)
            return _position;

        var segment = ResolveContinuousCollisionSegment(frameFraction);
        var pivot = MotionPivot;
        if (pivot == Vector2d.Zero || segment.AngularDelta == Fixed64.Zero)
            return segment.SamplePosition(frameFraction);

        bool sameOrbit = _lastOrbitSample.Pivot == pivot;
        if (sameOrbit && _lastOrbitSample.Fraction == frameFraction)
            return _lastOrbitSample.Position;

        var position = ResolveMotionPosition(segment.StartPosition, segment.SampleDisplacement(frameFraction),
            segment.StartRotation, segment.SampleRotation(frameFraction));
        SetOrbitSample((frameFraction, pivot, position),
            canReuseEndpoint: _canReusePreparedEndpoint && sameOrbit);
        return position;
    }

    internal Fixed64 SampleContinuousCollisionRotation(Fixed64 frameFraction) =>
        _continuousCollisionTrajectory.Count == 0
            ? _rotation
            : CanonicalizeRotation(
                ResolveContinuousCollisionSegment(frameFraction).SampleRotation(frameFraction));

    internal Vector2d SampleContinuousCollisionLinearVelocity(Fixed64 frameFraction)
    {
        if (_continuousCollisionTrajectory.Count == 0)
            return ProjectLinearMotion(_linearVelocity);

        ContinuousCollisionMotionSegment2D segment =
            ResolveContinuousCollisionSegment(frameFraction);
        Fixed64 duration = (segment.EndFraction - segment.StartFraction) * Context.DeltaTime;
        return ProjectLinearMotion(segment.Displacement / duration);
    }

    internal Fixed64 SampleContinuousCollisionAngularVelocity(Fixed64 frameFraction) =>
        _continuousCollisionTrajectory.Count == 0
            ? _angularVelocity
            : ResolveContinuousCollisionSegment(frameFraction).AngularVelocity;

    private Vector2d ResolveLegacyContinuousCollisionFrameStart()
    {
        ContinuousCollisionMotionSegment2D segment =
            _continuousCollisionTrajectory[_continuousCollisionTrajectory.Count - 1];
        if (segment.StartFraction == Fixed64.Zero)
            return segment.StartPosition;

        Vector2d frameDisplacement = ResolveLegacyContinuousCollisionFrameDisplacement();
        return segment.StartPosition - frameDisplacement * segment.StartFraction;
    }

    private Vector2d ResolveLegacyContinuousCollisionFrameDisplacement()
    {
        ContinuousCollisionMotionSegment2D segment =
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
            InvalidateContinuousCollisionFrame();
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

        AppendContinuousCollisionFrameSegment(_position, _rotation, _linearVelocity, _angularVelocity, elapsed);
    }

    internal bool EnsureContinuousCollisionFramePrepared(long token, bool refreshGroundSupport = false)
    {
        if (_continuousCollisionFrameToken == token)
            return !refreshGroundSupport || RefreshAutomaticGroundSupportBeforeMotion();

        // A paused mixed receiver never drained its handoff. Its recoil carries
        // forward, but the ignored partner belongs only to the previous step.
        if (_continuousCollisionHandoffPending & _continuousCollisionHandoffToken != token)
            DiscardContinuousCollisionHandoff();

        // Publish pending authoring before inertia integration and CCD indexing;
        // rotational samples must not introduce a different geometry epoch.
        Collider.Rebuild(geometryOnly: true);

        // Only the body and service owners opt into grounding callbacks;
        // target sampling remains a callback-free trajectory operation.
        if (refreshGroundSupport && !RefreshAutomaticGroundSupportBeforeMotion())
            return false;

        Vector2d startPosition = _position;
        Fixed64 startRotation = _rotation;
        Vector2d displacement;
        Vector2d endPosition;
        Fixed64 angularDelta;
        Fixed64 angularVelocity;
        if (IsKinematic)
        {
            Vector2d targetPosition = ProjectLinearEndpoint(
                startPosition,
                Agent.Transform.WorldPositionXZ);
            endPosition = targetPosition;
            displacement = ShouldUseContinuousCollision(out _)
                ? ContinuousCollisionSweepRange.ValidateEndpoint(
                    startPosition,
                    targetPosition,
                    out _)
                : targetPosition - startPosition;

            Fixed64 targetRotation = ReadHostRotation(Agent.Transform);
            angularDelta = CanonicalizeRotation(targetRotation - startRotation);
            angularVelocity = angularDelta / Context.DeltaTime;
        }
        else
        {
            PrepareMovableContinuousCollisionMotion();
            displacement = ProjectLinearMotion(_linearVelocity) * Context.DeltaTime;
            angularVelocity = _angularVelocity;
            angularDelta = angularVelocity * Context.DeltaTime;
            endPosition = ResolveMotionPosition(startPosition, displacement, startRotation, startRotation + angularDelta);
        }

        _continuousCollisionFrameToken = token;
        SetContinuousCollisionFrameSegment(new ContinuousCollisionMotionSegment2D(
            Fixed64.Zero,
            Fixed64.One,
            startPosition,
            endPosition,
            displacement,
            startRotation,
            angularDelta,
            angularVelocity));
        return true;
    }

    private void PrepareMovableContinuousCollisionMotion()
    {
        if (_isSleeping)
            return;

        Fixed64 deltaTime = Context.DeltaTime;
        if (CanTranslate)
        {
            Vector2d gravity = Gravity * _gravityScale;
            Fixed64 density = Context.Environment.AirDensity;
            if (density != Fixed64.Zero && HasLinearDrag)
                PrepareLinearMotionWithDrag(gravity, density, deltaTime);
            else
            {
                // Combining drive and gravity retains the pre-drag planar rounding.
                _linearAccelerationStore = RemoveIntoGroundComponent(_deltaAcceleration + gravity);
                _linearVelocity += ProjectLinearMotion(_linearAccelerationStore * deltaTime);
                _linearVelocity = RemoveIntoGroundComponent(_linearVelocity);
            }
            _deltaAcceleration = Vector2d.Zero;
            _linearAccelerationStore = Vector2d.Zero;
            RefreshLinearSpeed();
        }
        else
        {
            _linearAccelerationStore = Vector2d.Zero;
            _deltaAcceleration = Vector2d.Zero;
        }

        if (CanRotate)
        {
            _angularAccelerationStore = _deltaAngularAcceleration;
            _deltaAngularAcceleration = Fixed64.Zero;
            _angularVelocity += _angularAccelerationStore * deltaTime;
            if ((_angularDragCoefficient != Fixed64.Zero || _angularDampingScale != Fixed64.Zero) && _angularVelocity != Fixed64.Zero)
                ApplyAngularDissipation(deltaTime);
            RefreshAngularSpeed();
        }
        else
        {
            _angularAccelerationStore = Fixed64.Zero;
            _deltaAngularAcceleration = Fixed64.Zero;
        }
    }

    private void SetContinuousCollisionFrameSegment(ContinuousCollisionMotionSegment2D segment)
    {
        // The segment keeps the endpoint even when queries sample another fraction.
        // Only preparation can enable reuse. A handoff or changed orbit clears it.
        SetOrbitSample((Fixed64.One, MotionPivot, segment.EndPosition),
            canReuseEndpoint: MotionPivot != Vector2d.Zero);
        _recoil.Clear();
        _hasTerminalImpact = false;
        _standaloneTurnCompleted = false;
        _continuousCollisionTrajectory.FastClear();
        _continuousCollisionTrajectory.Add(segment);
        InitialContinuousCollisionPathIndexed = false;
    }

    private void AppendContinuousCollisionFrameSegment(
        Vector2d positionAtElapsedTime,
        Vector2d velocity,
        Fixed64 elapsedTime)
    {
        Fixed64 startFraction = FixedMath.Clamp01(elapsedTime / Context.DeltaTime);
        Fixed64 rotationAtElapsedTime = SampleContinuousCollisionRotation(startFraction);
        // Translational sweeps hold the orientation fixed. Convert their
        // virtual impact origin to the rotating pose for the new segment.
        AppendContinuousCollisionFrameSegment(
            ResolveMotionPosition(positionAtElapsedTime, Vector2d.Zero, _rotation, rotationAtElapsedTime),
            rotationAtElapsedTime,
            velocity,
            _angularVelocity,
            elapsedTime);
    }

    private void AppendContinuousCollisionFrameSegment(
        Vector2d positionAtElapsedTime,
        Fixed64 rotationAtElapsedTime,
        Vector2d velocity,
        Fixed64 angularVelocity,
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
            velocity = Vector2d.Zero;
            angularVelocity = Fixed64.Zero;
        }

        Vector2d displacement = ProjectLinearMotion(velocity) * remainingTime;
        Vector2d endPosition = ResolveMotionPosition(positionAtElapsedTime, displacement,
            rotationAtElapsedTime, rotationAtElapsedTime + angularVelocity * remainingTime);
        _continuousCollisionFrameToken = Context.LateSimulateToken;
        InitialContinuousCollisionPathIndexed = false;
        // A handoff can replace the whole trajectory under the same frame token.
        SetOrbitSample(default);
        RemoveSupersededContinuousCollisionFrameSegments(
            startFraction,
            positionAtElapsedTime);
        // No segment follows a frame-end strike. Keep its velocity distinct
        // from the approach when another source arrives at that instant.
        _hasTerminalImpact = terminal;
        _terminalImpactTime = elapsedTime;
        if (startFraction >= Fixed64.One && _continuousCollisionTrajectory.Count > 0)
            return;

        _continuousCollisionTrajectory.Add(new ContinuousCollisionMotionSegment2D(
            startFraction,
            Fixed64.One,
            positionAtElapsedTime,
            endPosition,
            displacement,
            rotationAtElapsedTime,
            angularVelocity * remainingTime,
            angularVelocity));
    }

    internal void ValidateContinuousCollisionPosition(Vector2d position, Vector2d velocity, Fixed64 remainingTime)
    {
        // A fixed-orientation sweep needs both its virtual endpoint and
        // the rotating origin stored in the post-impact trajectory.
        Vector2d travel = ResolveCommittedLinearVelocity(velocity) * remainingTime;
        _ = AddPositionDisplacement(position, travel);
        if (MotionPivot == Vector2d.Zero || _angularVelocity == Fixed64.Zero)
            return;

        Fixed64 rotation = SampleContinuousCollisionRotation(
            ResolveContinuousCollisionFrameFraction(Context.DeltaTime - remainingTime));
        Vector2d origin = ResolveMotionPosition(position, Vector2d.Zero, _rotation, rotation);
        _ = ResolveMotionPosition(origin, travel, rotation, rotation + _angularVelocity * remainingTime);
    }

    private Vector2d ResolveCommittedLinearVelocity(Vector2d velocity)
    {
        velocity = ProjectLinearMotion(velocity);
        return velocity == _linearVelocity ? velocity : ResolveLinearVelocity(velocity, out _);
    }

    // Step durations are at most one; keep the existing product rounding before checking the final coordinate.
    private void ValidateContinuousCollisionPosition(
        Vector2d position, Vector2d velocity, Fixed64 remainingTime,
        Fixed64 rotation, Fixed64 angularVelocity)
    {
        velocity = ResolveCommittedLinearVelocity(velocity);
        if (angularVelocity != _angularVelocity)
            angularVelocity = ResolveAngularVelocity(angularVelocity, out _);
        _ = ResolveMotionPosition(position, velocity * remainingTime,
            rotation, rotation + angularVelocity * remainingTime);
    }

    internal bool CanAppendContinuousCollisionFrameSegment(Fixed64 elapsedTime)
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
            ContinuousCollisionMotionSegment2D segment = _continuousCollisionTrajectory[i];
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

    internal DynamicCcdPlanarBounds ResolveContinuousCollisionTrajectoryBounds(Fixed64 radius)
    {
        ContinuousCollisionMotionSegment2D first = _continuousCollisionTrajectory[0];
        Fixed64 minX = FixedMath.Min(first.StartPosition.X, first.EndPosition.X);
        Fixed64 minZ = FixedMath.Min(first.StartPosition.Y, first.EndPosition.Y);
        Fixed64 maxX = FixedMath.Max(first.StartPosition.X, first.EndPosition.X);
        Fixed64 maxZ = FixedMath.Max(first.StartPosition.Y, first.EndPosition.Y);
        for (int i = 1; i < _continuousCollisionTrajectory.Count; i++)
        {
            ContinuousCollisionMotionSegment2D segment = _continuousCollisionTrajectory[i];
            minX = FixedMath.Min(minX, FixedMath.Min(segment.StartPosition.X, segment.EndPosition.X));
            minZ = FixedMath.Min(minZ, FixedMath.Min(segment.StartPosition.Y, segment.EndPosition.Y));
            maxX = FixedMath.Max(maxX, FixedMath.Max(segment.StartPosition.X, segment.EndPosition.X));
            maxZ = FixedMath.Max(maxZ, FixedMath.Max(segment.StartPosition.Y, segment.EndPosition.Y));
        }

        return new DynamicCcdPlanarBounds(
            minX - radius,
            minZ - radius,
            maxX + radius,
            maxZ + radius);
    }

    private void RemoveSupersededContinuousCollisionFrameSegments(
        Fixed64 startFraction,
        Vector2d positionAtElapsedTime)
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
        ContinuousCollisionMotionSegment2D predecessor =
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
        Vector2d displacement = atEnd
            ? predecessor.Displacement + (positionAtElapsedTime - predecessor.EndPosition)
            : MotionPivot == Vector2d.Zero
                ? positionAtElapsedTime - predecessor.StartPosition
                : predecessor.Displacement * localFraction;
        _continuousCollisionTrajectory[predecessorIndex] =
            new ContinuousCollisionMotionSegment2D(
                predecessor.StartFraction,
                startFraction,
                predecessor.StartPosition,
                positionAtElapsedTime,
                displacement,
                predecessor.StartRotation,
                predecessor.AngularDelta * localFraction,
                predecessor.AngularVelocity);
    }

    private ContinuousCollisionMotionSegment2D ResolveContinuousCollisionSegment(
        Fixed64 frameFraction) =>
        _continuousCollisionTrajectory[
            GetContinuousCollisionTrajectorySegmentIndex(frameFraction)];

    internal int GetContinuousCollisionTrajectorySegmentIndex(
        Fixed64 frameFraction)
    {
        for (int i = _continuousCollisionTrajectory.Count - 1; i > 0; i--)
        {
            ContinuousCollisionMotionSegment2D segment =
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

    private void InvalidateContinuousCollisionFrame()
    {
        _continuousCollisionFrameToken = -1;
        InitialContinuousCollisionPathIndexed = false;
        SetOrbitSample(default);
        _recoil.Clear();
        _hasTerminalImpact = false;
        _standaloneTurnCompleted = false;
        _continuousCollisionTrajectory.FastClear();
    }
}
