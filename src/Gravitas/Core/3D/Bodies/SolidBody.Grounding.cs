//=======================================================================
// SolidBody.Grounding.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using Chronicler.Timing;
using FixedMathSharp;
using FixedMathSharp.Chronicler;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;
using SwiftCollections;

namespace Gravitas;

/// <content>Maintains spatial ground probes, platform contacts, and grounded-state transitions.</content>
public partial class SolidBody
{
    #region Grounding

    private Fixed64 _pendingGroundingSkipDuration;
    private ChronicleTimestamp _groundingSkipDeadline;
    private object? _groundingSkipLifetime;

    /// <summary>
    /// Selects whether Gravitas probes for ground automatically or preserves host-supplied grounding state.
    /// </summary>
    public GroundingMode GroundingMode { get; private set; } = GroundingMode.Automatic;

    // how close to the actor's feet (or whatever touches the ground) do we check for grounding
    /// <summary>Vertical offset applied to the origin of automatic ground probes.</summary>
    public Fixed64 GroundOriginOffset = (Fixed64)0.5f;

    /// <summary>Automatic ground-probe distance used while grounded.</summary>
    public Fixed64 GroundedDistanceRay = (Fixed64)0.5f;

    /// <summary>Automatic ground-probe distance used while airborne.</summary>
    public Fixed64 GroundDownDistanceOnAir = (Fixed64)0.5f;

    /// <summary>
    /// Selects the deterministic query primitive used for ground checks.
    /// </summary>
    public GroundProbeMode GroundProbeMode
    {
        get => _groundProbeMode;
        set
        {
            if (_groundProbeMode == value) return;
            _groundProbeMode = value;
            if (GroundingMode == GroundingMode.Automatic) _lastGroundCheckFrame = -1;
        }
    }

    private GroundProbeMode _groundProbeMode = GroundProbeMode.Auto;

    /// <summary>
    /// Optional explicit radius for swept-sphere ground probes. Nonpositive values derive it from the collider.
    /// </summary>
    /// <exception cref="System.ArgumentException">Ground probe radius must not exceed 4,096 world units.</exception>
    public Fixed64 GroundProbeRadius
    {
        get => _groundProbeRadius;
        set
        {
            ChronicleGuard.ThrowIfArgument(value > ColliderGeometryPolicy.MaximumGeometryReach,
                nameof(value), "Ground probe radius must not exceed 4,096 world units.");
            if (_groundProbeRadius == value) return;
            _groundProbeRadius = value;
            if (GroundingMode == GroundingMode.Automatic) _lastGroundCheckFrame = -1;
        }
    }

    private Fixed64 _groundProbeRadius;

    private Fixed64 _groundMinNormalDot = Fixed64.Half;

    /// <summary>
    /// Minimum normalized support-normal dot product with world up, in [0, 1].
    /// Defaults to one half (slopes through 60 degrees). Zero permits any
    /// upward-facing normal; horizontal, downward-facing and zero normals never support.
    /// </summary>
    public Fixed64 GroundMinNormalDot
    {
        get => _groundMinNormalDot;
        set
        {
            ValidateGroundMinNormalDot(value);
            if (_groundMinNormalDot == value)
                return;

            _groundMinNormalDot = value;
            if (GroundingMode == GroundingMode.Automatic)
            {
                // Cached support and sleeping motion were accepted under the old
                // slope policy. Reconsider them on the next authoritative step.
                _lastGroundCheckFrame = -1;
                Wake();
            }
        }
    }

    private long _lastGroundCheckFrame = -1;
    private const int _groundCheckFrameThreshold = 10;
    private readonly Fixed64 _groundCheckThreshold = (Fixed64)0.01f;

    private Vector3d _groundNormal = Vector3d.Zero;
    /// <summary>Gets the world-space normal of the current supporting surface.</summary>
    public Vector3d GroundNormal => _groundNormal;

    private FixedTransform? _hitPlatform;
    private ColliderLifetimeToken _groundSupport;
    private long _groundingStateVersion;
    private bool _pendingAirborneSnap;
    private long _groundFilterVersion;
    private int _groundLayerBits;
    private uint _groundSupportVersion;
    private uint _groundProbeShapeVersion;
    private Fixed64 _groundSupportOriginOffset;
    private Fixed64 _groundSupportProbeDistance;
    /// <summary>Gets the transform of the current supporting collider, if available.</summary>
    public FixedTransform? HitPlatform => _hitPlatform;

    private Vector3d _hitPlatformPosition;

    private Vector3d _hitPoint;
    private bool _hasHitPoint;

    /// <summary>
    /// Gets whether the current ground point is representable.
    /// </summary>
    public bool HasHitPoint => _hasHitPoint;

    /// <summary>
    /// Gets the current materialized ground point.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// No representable ground point is available.
    /// </exception>
    public Vector3d HitPoint =>
        _hasHitPoint || !_isGrounded
            ? _hitPoint
            : throw new InvalidOperationException(
                "No representable ground point is available. Use TryGetHitPoint.");

    /// <summary>
    /// Attempts to get the current materialized ground point.
    /// </summary>
    /// <param name="hitPoint">World-space support witness.</param>
    /// <returns>True if the body has a current materialized support point.</returns>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public bool TryGetHitPoint(out Vector3d hitPoint)
    {
        hitPoint = _hitPoint;
        return _hasHitPoint;
    }

    /// <summary>Raised when the grounded state changes.</summary>
    public Action<bool>? OnGrounded;

    private bool _isGrounded;
    /// <summary>Gets whether the body currently has valid ground support.</summary>
    public bool IsGrounded
    {
        get => _isGrounded;
        private set
        {
            if (_isGrounded == value)
                return;
            _isGrounded = value;
            OnGrounded?.Invoke(value);
        }
    }

    private bool _wasGrounded;
    private bool _groundedTransitionCapturedForStep;
    // WasGrounded can predate an explicit host probe. A rewind needs the
    // support policy actually used when this body began moving.
    private bool _groundedBeforeMotion;

    /// <summary>
    /// Gets whether this body was grounded before the latest authoritative grounding refresh or manual grounding change.
    /// </summary>
    public bool WasGrounded => _wasGrounded;

    private Vector3d _lastGroundedPosition;
    /// <summary>Gets the body position captured before its latest grounded movement.</summary>
    public Vector3d LastGroundedPosition => _lastGroundedPosition;

    #endregion

    /// <summary>Temporarily disables automatic ground probes and clears grounded state.</summary>
    /// <param name="secs">Duration in seconds of simulation time.</param>
    /// <remarks>
    /// The latest request replaces any earlier skip. The duration starts on the next
    /// simulate phase before host coroutines run. A zero duration suppresses that step's
    /// probes and expires on the next clock advance. Manual grounding cancels the skip.
    /// </remarks>
    /// <exception cref="ArgumentException">The duration is negative.</exception>
    /// <exception cref="OverflowException">The deadline exceeds the simulation clock range.</exception>
    public void SkipGrounding(Fixed64 secs)
    {
        ChronicleGuard.ThrowIfArgument(secs < Fixed64.Zero, nameof(secs), "Wait duration cannot be negative.");
        // One clock quantum keeps even a zero wait active during its first phase.
        Fixed64 duration = FixedMath.Max(secs, Fixed64.FromRaw(1));
        _ = Context.ElapsedTime + FixedChronicleTime.FromFixed64(duration);
        SetGroundingSkip(duration, default);
        CaptureGroundedTransitionState();
        ClearGrounding();
    }

    /// <summary>
    /// Gives the host ownership of grounded state and disables automatic ground probes.
    /// </summary>
    /// <param name="clearGrounding">Whether to clear existing support while transferring control to the host.</param>
    public void UseManualGrounding(bool clearGrounding = true)
    {
        GroundingMode = GroundingMode.Manual;
        ClearGroundingSkip();
        if (clearGrounding)
        {
            CaptureGroundedTransitionState();
            ClearGrounding();
        }
    }

    /// <summary>
    /// Returns grounded-state ownership to Gravitas and optionally refreshes the automatic probe immediately.
    /// </summary>
    /// <param name="checkGroundImmediately">Whether to refresh support when automatic probing resumes.</param>
    public void UseAutomaticGrounding(bool checkGroundImmediately = true)
    {
        GroundingMode = GroundingMode.Automatic;
        if (checkGroundImmediately && Active)
            CheckGround();
    }

    /// <summary>
    /// Sets host-owned grounded state for manual grounding sources such as deterministic heightmaps.
    /// </summary>
    /// <param name="hitPoint">World-space support witness.</param>
    /// <param name="groundNormal">World-space support normal with squared magnitude greater than Fixed64.Epsilon.</param>
    /// <param name="hitPlatform">Optional transform of the supporting platform.</param>
    /// <exception cref="System.ArgumentException">The squared magnitude of the supplied normal is at most Fixed64.Epsilon.</exception>
    public void SetManualGrounding(Vector3d hitPoint, Vector3d groundNormal, FixedTransform? hitPlatform = null)
    {
        ChronicleGuard.ThrowIfArgument(
            groundNormal.MagnitudeSquared <= Fixed64.Epsilon,
            nameof(groundNormal),
            "Manual grounding normal must be non-zero.");

        GroundingMode = GroundingMode.Manual;
        ClearGroundingSkip();
        CaptureGroundedTransitionState();
        SetGroundingState(hitPoint, groundNormal.Normalized, hitPlatform);
    }

    /// <summary>
    /// Clears host-owned grounded state while leaving automatic probes disabled.
    /// </summary>
    public void ClearManualGrounding()
    {
        GroundingMode = GroundingMode.Manual;
        ClearGroundingSkip();
        CaptureGroundedTransitionState();
        ClearGrounding();
    }

    internal void StartGroundingSkip(ChronicleTimestamp startTime)
    {
        Fixed64 duration = _pendingGroundingSkipDuration;
        _pendingGroundingSkipDuration = Fixed64.Zero;
        _groundingSkipDeadline = startTime + FixedChronicleTime.FromFixed64(duration);
    }

    private void ClearGroundingSkip()
    {
        if (_pendingGroundingSkipDuration != Fixed64.Zero)
            Context.CancelGroundingSkip(this);
        _pendingGroundingSkipDuration = Fixed64.Zero;
        _groundingSkipDeadline = default;
        _groundingSkipLifetime = null;
    }

    private void SetGroundingSkip(Fixed64 pendingDuration, ChronicleTimestamp deadline)
    {
        ClearGroundingSkip();
        if (pendingDuration == Fixed64.Zero && deadline == ChronicleTimestamp.Zero)
            return;

        _groundingSkipLifetime = Context.CaptureClockLifetime();
        _pendingGroundingSkipDuration = pendingDuration;
        _groundingSkipDeadline = deadline;
        if (pendingDuration != Fixed64.Zero)
            Context.QueueGroundingSkip(this);
    }

    private void GetGroundingSkip(out Fixed64 pendingDuration, out ChronicleTimestamp deadline)
    {
        pendingDuration = Fixed64.Zero;
        deadline = default;
        if (!Context.TryReadClockLifetime(_groundingSkipLifetime, out ChronicleTimestamp elapsedTime))
            return;

        pendingDuration = _pendingGroundingSkipDuration;
        if (_groundingSkipDeadline > elapsedTime)
            deadline = _groundingSkipDeadline;
    }

    private bool IsGroundingSkipped()
    {
        if (_groundingSkipLifetime == null)
            return false;

        GetGroundingSkip(out Fixed64 pendingDuration, out ChronicleTimestamp deadline);
        if (pendingDuration != Fixed64.Zero || deadline != ChronicleTimestamp.Zero)
            return true;

        ClearGroundingSkip();
        return false;
    }

    /// <summary>Immediately refreshes automatic grounded state.</summary>
    public void CheckGround()
    {
        CaptureGroundedTransitionState();
        CheckGround(force: true, grounded: IsGrounded);
    }

    private static void ValidateGroundMinNormalDot(Fixed64 value) =>
        ChronicleGuard.ThrowIfArgument(value < Fixed64.Zero || value > Fixed64.One,
            nameof(value), "Ground support normal threshold must be between zero and one.");

    private bool CheckGroundForSimulation(bool rewind = false)
    {
        // An explicit change since the body's turn takes precedence.
        bool grounded = rewind && !_groundedTransitionCapturedForStep ? _groundedBeforeMotion : IsGrounded;
        if (OnGrounded == null)
        {
            CheckGround(force: rewind, grounded);
            return true;
        }

        // The probe has already moved. Only other bodies can have new paths.
        var registration = new ColliderLifetimeToken(Collider);
        using var changes = Context.CaptureMotionChanges(this);
        CheckGround(force: rewind, grounded);
        changes.Publish();
        return registration.IsActive;
    }

    private bool HasCurrentGroundSupport => _isGrounded
        && (GroundingMode == GroundingMode.Manual || _lastGroundCheckFrame >= 0);

    internal void WakeForContactChange()
    {
        if (!IsSleeping)
            return;
        if (GroundingMode == GroundingMode.Automatic)
            _lastGroundCheckFrame = -1;
        WakeFromCollision();
    }

    private bool RefreshAutomaticGroundSupport()
    {
        if (GroundingMode != GroundingMode.Automatic || !_isGrounded)
            return true;

        // Initialization and forced probes can precede the first awake snap.
        // Rebuild at that reach even when the support reference was not saved.
        bool pendingSnap = _pendingAirborneSnap && !IsSleeping;
        Fixed64 reach = pendingSnap ? GroundDownDistanceOnAir : GroundedDistanceRay;
        if (_lastGroundCheckFrame >= 0 && HasCurrentGroundSupportDependency()
            && _groundSupportProbeDistance == reach
            && _groundFilterVersion == Context.Physics.GroundFilterVersion
            && _groundLayerBits == Context.Settings.GroundLayerBits(Collider.Layer))
            return true;

        var registration = new ColliderLifetimeToken(Collider);
        long lastGroundCheckFrame = _lastGroundCheckFrame;
        CaptureGroundedStepState();
        // Support can change again between indexing and this body's turn.
        using var changes = Context.CaptureMotionChanges();
        CheckGround(force: true, grounded: !pendingSnap);
        changes.Publish();
        if (!registration.IsActive)
            return false;

        // Reconstructing a retained witness must not advance the saved probe clock.
        if (lastGroundCheckFrame >= 0 && _isGrounded && GroundingMode == GroundingMode.Automatic)
            _lastGroundCheckFrame = lastGroundCheckFrame;
        return true;
    }

    private bool HasCurrentGroundSupportDependency() =>
        _groundSupport.Collider != null && _groundSupport.IsActive
        && _groundSupportVersion == _groundSupport.Collider.ContactDependencyVersion
        && _groundProbeShapeVersion == Collider.ContactDependencyVersion
        && _groundSupportOriginOffset == GroundOriginOffset
        && IsValidGroundCollider(_groundSupport.Collider);

    private void CaptureGroundedTransitionState()
    {
        _wasGrounded = _isGrounded;
        _groundedTransitionCapturedForStep = true;
    }

    private void CaptureGroundedStepState()
    {
        _groundedBeforeMotion = IsGrounded;
        if (!_groundedTransitionCapturedForStep)
            CaptureGroundedTransitionState();
    }

    private void CompleteGroundedStepState() => _groundedTransitionCapturedForStep = false;

    private void CheckGround(bool force, bool grounded)
    {
        if (GroundingMode == GroundingMode.Manual)
            return;

        if (IsGroundingSkipped())
        {
            ClearGrounding();
            return;
        }

        // Only perform SphereCast if enough frames have passed
        bool hitPlatformMoved = _hitPlatform != null && _hitPlatform.WorldPosition != _hitPlatformPosition;
        bool frameGuard = !force
            && !hitPlatformMoved
            && Vector3d.Distance(_lastPosition, Position3d) < _groundCheckThreshold
            && _lastGroundCheckFrame >= 0
            && Context.FrameCount - _lastGroundCheckFrame < _groundCheckFrameThreshold;
        if (frameGuard)
            return;

        _lastGroundCheckFrame = Context.FrameCount;
        // We want origin to be close to the actor's feet
        Vector3d origin = Position3d;
        // but not to close...
        origin.Y += GroundOriginOffset;

        Fixed64 dis = grounded ? GroundedDistanceRay : GroundDownDistanceOnAir;

        GroundProbeMode mode = ResolveGroundProbeMode();
        Fixed64 radius = mode == GroundProbeMode.SweptSphere
            ? ResolveGroundProbeRadius()
            : Fixed64.Zero;
        Vector3d end = origin + Vector3d.Down * dis;
        Physics3DHit hit;
        bool foundGround;
        // Finish using the shared results before a grounding callback can probe another body.
        var hits = Context.Physics.GroundProbeHits;
        try
        {
            foundGround = TryFindGroundHit(mode, radius, origin, end, hits, out hit);
        }
        finally
        {
            hits.Clear();
        }
        Context.Diagnostics.EmitGroundProbe(this, mode, origin, end, radius, foundGround, hit);

        if (!foundGround)
        {
            ClearGrounding();
            return;
        }

        var registration = new ColliderLifetimeToken(Collider);
        _groundSupport = new ColliderLifetimeToken(hit.Collider!);
        _groundSupportVersion = hit.Collider!.ContactDependencyVersion;
        _groundProbeShapeVersion = Collider.ContactDependencyVersion;
        _groundSupportOriginOffset = GroundOriginOffset;
        _groundSupportProbeDistance = dis;
        _pendingAirborneSnap = dis != GroundedDistanceRay;
        _groundFilterVersion = Context.Physics.GroundFilterVersion;
        _groundLayerBits = Context.Settings.GroundLayerBits(Collider.Layer);
        Fixed64 groundedReach = GroundedDistanceRay;
        long groundingStateVersion = SetGroundingState(hit.Anchor, hit.Normal, hit.Collider.Transform);
        // Callbacks may replace this body, its support, or automatic grounding ownership.
        if (registration.IsCurrentLifetime && _groundingStateVersion == groundingStateVersion
            && GroundingMode == GroundingMode.Automatic
            && (!registration.IsActive || _lastGroundCheckFrame < 0
                || groundedReach != GroundedDistanceRay || !HasCurrentGroundSupportDependency()))
            ClearGrounding();
    }

    private bool TryFindGroundHit(
        GroundProbeMode mode,
        Fixed64 radius,
        Vector3d origin,
        Vector3d end,
        SwiftList<Physics3DHit> hits,
        out Physics3DHit hit)
    {
        var layers = Context.Settings.GroundCheckLayerMask;
        int hitCount = mode == GroundProbeMode.SweptSphere && radius > Fixed64.Epsilon
            ? Context.Query3D.SweepSphereAll(origin, end, radius, layers, hits, Collider)
            : Context.Query3D.RaycastAll(origin, end, layers, hits);

        // Raw hits remain sorted by distance and collider ID. Resolve only
        // the nearest eligible distance group in live registration order.
        hit = default;
        bool found = false;
        for (int i = 0; i < hitCount; i++)
        {
            Physics3DHit current = hits[i];
            if (found && current.Distance != hit.Distance)
                break;
            if (!IsValidGroundHit(current))
                continue;
            if (!found || default(ReplayOrderComparer<LSCollider>).Compare(current.Collider, hit.Collider) < 0)
            {
                hit = current;
                found = true;
            }
        }

        return found;
    }

    private bool IsValidGroundHit(Physics3DHit hit)
    {
        LSCollider hitCollider = hit.Collider!;
        if (ReferenceEquals(hitCollider, Collider))
            return false;

        if (!IsValidGroundCollider(hitCollider))
            return false;

        // A sweep can start tangent to a wall or inside geometry. Its valid
        // intersection witness is not necessarily upward support. Reject those
        // normals before normalization, even with the most permissive slope limit.
        return hit.Normal.Y > Fixed64.Zero
            && hit.Normal.Normalized.Y >= GroundMinNormalDot;
    }

    private bool IsValidGroundCollider(LSCollider collider) =>
        !collider.IsTrigger
        && (collider.IsStatic || collider.Body!.IsKinematic)
        && Context.Settings.GroundCheckLayerMask.Includes(collider.Layer)
        && Context.Physics.RequireCollisionPair(Collider, collider);

    private GroundProbeMode ResolveGroundProbeMode()
    {
        if (GroundProbeMode != GroundProbeMode.Auto)
            return GroundProbeMode;

        return Collider is LSSphereCollider
            || Collider is LSCapsuleCollider
            || Collider is LSCylinderCollider
            || (Collider is LSCuboidCollider && ResolveGroundProbeRadius() > Fixed64.FromFraction(1, 8))
            || (Collider is LSCompoundCollider && ResolveGroundProbeRadius() > Fixed64.FromFraction(1, 8))
                ? GroundProbeMode.SweptSphere
                : GroundProbeMode.Ray;
    }

    private Fixed64 ResolveGroundProbeRadius()
    {
        if (GroundProbeRadius > Fixed64.Zero)
            return GroundProbeRadius;

        return Collider switch
        {
            LSSphereCollider or
            LSCapsuleCollider or
            LSCylinderCollider or
            LSCuboidCollider or
            LSCompoundCollider =>
                Collider.CanonicalGroundProbeRadius,
            _ => Fixed64.Zero
        };
    }

    private void ClearGrounding()
    {
        _groundingStateVersion++;
        if (GroundingMode == GroundingMode.Automatic && _isGrounded)
            WakeFromCollision();
        ResetGroundCalculations();
        IsGrounded = false;
    }

    private void ApplyGroundedHeightOrReset()
    {
        _pendingAirborneSnap = false;
        if (_isGrounded)
        {
            // Snapping translates the whole body. Keep the support witness and
            // the origin recovered from COM rotation when vertical travel is locked.
            if ((_freezeAxes & BodyFreezeAxes3D.PositionY) == BodyFreezeAxes3D.None
                && TryGetHitPoint(out Vector3d hitPoint))
                HeightPos = hitPoint.Y;
            return;
        }

        ResetGroundCalculations();
    }

    private void SetGroundingState(Vector3d hitPoint, Vector3d groundNormal, FixedTransform? hitPlatform)
    {
        _groundingStateVersion++;
        _pendingAirborneSnap = false;
        _groundSupport = default;
        _groundSupportVersion = 0;
        _hitPlatform = hitPlatform;
        _hitPlatformPosition = _hitPlatform?.WorldPosition ?? Vector3d.Zero;
        _hitPoint = hitPoint;
        _hasHitPoint = true;
        _groundNormal = groundNormal;

        RefreshGroundNormalForce();
        IsGrounded = true;
    }

    private long SetGroundingState(ContactAnchor anchor, Vector3d groundNormal, FixedTransform hitPlatform)
    {
        long groundingStateVersion = ++_groundingStateVersion;
        bool hadPoint = _hasHitPoint;
        Vector3d oldPoint = _hitPoint;
        _hitPlatform = hitPlatform;
        _hitPlatformPosition = hitPlatform.WorldPosition;
        _hasHitPoint = anchor.TryGetWorldPoint(out _hitPoint);
        if (_isGrounded
            && (_groundNormal != groundNormal || hadPoint != _hasHitPoint
                || (_hasHitPoint && oldPoint != _hitPoint)))
            WakeFromCollision();
        _groundNormal = groundNormal;

        RefreshGroundNormalForce();
        IsGrounded = true;
        return groundingStateVersion;
    }

    private void RefreshGroundNormalForce()
    {
        if (!_isGrounded && _groundNormal.MagnitudeSquared <= Fixed64.Epsilon)
        {
            _normalForce = Vector3d.Zero;
            return;
        }

        Vector3d weightVector = Weight * Vector3d.Down;
        Fixed64 weightInNormalDirection = Vector3d.Dot(weightVector, _groundNormal);
        _normalForce = weightInNormalDirection * _groundNormal;
    }

    private void ResetGroundCalculations()
    {
        _pendingAirborneSnap = false;
        _hitPlatform = null;
        _groundSupport = default;
        _groundSupportVersion = 0;
        _hitPlatformPosition = Vector3d.Zero;
        _hitPoint = Vector3d.Zero;
        _hasHitPoint = false;
        _groundNormal = Vector3d.Zero;
        _normalForce = Vector3d.Zero;
    }

}
