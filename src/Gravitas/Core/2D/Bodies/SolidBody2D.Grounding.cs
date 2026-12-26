//=======================================================================
// SolidBody2D.Grounding.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.CollisionHandling;
using Gravitas.Queries;

namespace Gravitas;

/// <content>Maintains planar ground probes, support contacts, and grounded-state transitions.</content>
public sealed partial class SolidBody2D
{
    private static readonly Vector2d DefaultGroundUpDirection = Vector2d.Forward;

    private GroundingMode _groundingMode = GroundingMode.Automatic;
    private GroundProbeMode2D _groundProbeMode = GroundProbeMode2D.Auto;
    private bool _useGravityDerivedGroundUpDirection = true;
    private Vector2d _groundUpDirection = DefaultGroundUpDirection;
    private Fixed64 _groundProbeRadius;
    private Fixed64 _groundedDistanceRay = Fixed64.Half;
    private Fixed64 _groundMinNormalDot = Fixed64.Half;
    private long _lastGroundCheckFrame = -1;
    private const int GroundCheckFrameThreshold = 10;
    private readonly Fixed64 _groundCheckPositionThreshold = Fixed64.FromFraction(1, 100);

    private bool _isGrounded;
    private bool _wasGrounded;
    private bool _groundedTransitionCapturedForStep;
    private long _groundingStateVersion;
    private long _groundFilterVersion;
    private int _groundLayerBits;
    private Fixed64? _groundProbeDistance;
    private Vector2d _groundNormal;
    private bool _hasGroundPoint;
    private Vector2d _groundPoint;
    private Vector2d _lastGroundedPosition;
    private LSCollider2D? _groundCollider;
    private uint _groundColliderContactDependencyVersion;
    private long _groundColliderLifetimeVersion;
    private uint _groundOwnContactDependencyVersion;

    private bool _hasGroundContactCandidate;
    private Fixed64 _groundContactCandidateUpDot;
    private Fixed64 _groundContactCandidateDepth;
    private int _groundContactCandidateOrder;
    private ulong _groundContactCandidateId;
    private Vector2d _groundContactCandidateNormal;
    private bool _groundContactCandidateHasPoint;
    private Vector2d _groundContactCandidatePoint;
    private ColliderLifetimeToken2D _groundContactCandidateRegistration;

    /// <summary>
    /// Selects whether Gravitas owns planar support detection or preserves host-supplied state.
    /// </summary>
    public GroundingMode GroundingMode => _groundingMode;

    /// <summary>
    /// Selects the pure 2D query primitive used when probing for planar support.
    /// </summary>
    public GroundProbeMode2D GroundProbeMode
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _groundProbeMode;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            if (_groundProbeMode == value)
                return;
            _groundProbeMode = value;
            _lastGroundCheckFrame = -1;
        }
    }

    /// <summary>
    /// Gets or sets whether non-zero planar gravity defines the support up direction.
    /// </summary>
    public bool UseGravityDerivedGroundUpDirection
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _useGravityDerivedGroundUpDirection;
        set
        {
            if (_useGravityDerivedGroundUpDirection == value)
                return;
            Vector2d previousUp = ResolveGroundUpDirection();
            _useGravityDerivedGroundUpDirection = value;
            if (previousUp != ResolveGroundUpDirection())
                InvalidateAutomaticGroundSupport();
        }
    }

    /// <summary>
    /// Gets or sets the fallback support up direction in the X/Z simulation plane.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D ground up direction must be non-zero.</exception>
    public Vector2d GroundUpDirection
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _groundUpDirection;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value.MagnitudeSquared <= Fixed64.Epsilon,
                nameof(value),
                "2D ground up direction must be non-zero.");
            Vector2d normalized = value.Normalized;
            if (_groundUpDirection == normalized)
                return;
            Vector2d previousUp = ResolveGroundUpDirection();
            _groundUpDirection = normalized;
            if (previousUp != ResolveGroundUpDirection())
                InvalidateAutomaticGroundSupport();
        }
    }

    /// <summary>
    /// Optional explicit radius for swept-circle support probes. A zero value derives the radius from the collider.
    /// </summary>
    /// <exception cref="System.ArgumentException">2D ground probe radius cannot be negative.</exception>
    public Fixed64 GroundProbeRadius
    {
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        get => _groundProbeRadius;
        set
        {
            ChronicleGuard.ThrowIfArgument(value < Fixed64.Zero, nameof(value), "2D ground probe radius cannot be negative.");
            ColliderGeometryPolicy.ValidateReach(value, nameof(value));
            if (_groundProbeRadius == value)
                return;
            _groundProbeRadius = value;
            _lastGroundCheckFrame = -1;
        }
    }

    /// <summary>
    /// Probe distance used while the body is already grounded.
    /// </summary>
    public Fixed64 GroundedDistanceRay
    {
        get => _groundedDistanceRay;
        set
        {
            if (_groundedDistanceRay == value)
                return;
            _groundedDistanceRay = value;
            _lastGroundCheckFrame = -1;
        }
    }

    /// <summary>
    /// Probe distance used while the body is airborne.
    /// </summary>
    public Fixed64 GroundDownDistanceOnAir { get; set; } = Fixed64.Half;

    /// <summary>
    /// Minimum normalized support-normal dot product with resolved up, in [0, 1].
    /// Defaults to one half (slopes through 60 degrees). Zero permits any
    /// positive up-dot; horizontal, downward-facing and zero normals never support.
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
            InvalidateAutomaticGroundSupport();
        }
    }

    /// <summary>
    /// Gets whether this body currently has planar support.
    /// </summary>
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

    /// <summary>
    /// Gets whether this body was grounded before the latest authoritative grounding refresh or manual grounding change.
    /// </summary>
    public bool WasGrounded => _wasGrounded;

    /// <summary>
    /// Gets the current support normal in the X/Z simulation plane.
    /// </summary>
    public Vector2d GroundNormal => _groundNormal;

    /// <summary>
    /// Gets whether the current support point can be represented in the X/Z
    /// simulation plane.
    /// </summary>
    public bool HasGroundPoint => _hasGroundPoint;

    /// <summary>
    /// Gets the current support point in the X/Z simulation plane.
    /// </summary>
    /// <exception cref="InvalidOperationException">
    /// No grounded point is available or the conceptual contact point is
    /// outside the scalar range.
    /// </exception>
    public Vector2d GroundPoint =>
        _hasGroundPoint
            ? _groundPoint
            : throw new InvalidOperationException(
                "No representable ground point is available. Use TryGetGroundPoint.");

    /// <summary>
    /// Attempts to get the current support point.
    /// </summary>
    /// <param name="point">World-space point, usable only when the method returns true.</param>
    /// <returns>True if the body has a current materialized support point.</returns>
    public bool TryGetGroundPoint(out Vector2d point)
    {
        point = _hasGroundPoint ? _groundPoint : default;
        return _hasGroundPoint;
    }

    /// <summary>
    /// Gets the body position captured when the current support state was accepted.
    /// </summary>
    public Vector2d LastGroundedPosition => _lastGroundedPosition;

    /// <summary>
    /// Raised when grounded state changes.
    /// </summary>
    public Action<bool>? OnGrounded;

    /// <summary>
    /// Gives the host ownership of grounded state and disables automatic support refresh.
    /// </summary>
    /// <param name="clearGrounding">Whether to clear existing support while transferring control to the host.</param>
    public void UseManualGrounding(bool clearGrounding = true)
    {
        _groundingMode = GroundingMode.Manual;
        if (!clearGrounding)
            return;

        CaptureGroundedTransitionState();
        ClearGrounding();
    }

    /// <summary>
    /// Returns grounded-state ownership to Gravitas and optionally refreshes support immediately.
    /// </summary>
    /// <param name="checkGroundImmediately">Whether to refresh support when automatic probing resumes.</param>
    public void UseAutomaticGrounding(bool checkGroundImmediately = true)
    {
        _groundingMode = GroundingMode.Automatic;
        if (checkGroundImmediately && Active)
        {
            CaptureGroundedTransitionState();
            CheckGround(force: true);
        }
    }

    /// <summary>
    /// Sets host-owned planar grounded state for manual support sources such as deterministic tilemaps.
    /// </summary>
    /// <param name="groundPoint">World-space support witness.</param>
    /// <param name="groundNormal">World-space support normal with squared magnitude greater than Fixed64.Epsilon.</param>
    /// <exception cref="System.ArgumentException">The squared magnitude of the supplied normal is at most Fixed64.Epsilon.</exception>
    public void SetManualGrounding(Vector2d groundPoint, Vector2d groundNormal)
    {
        ChronicleGuard.ThrowIfArgument(
            groundNormal.MagnitudeSquared <= Fixed64.Epsilon,
            nameof(groundNormal),
            "Manual 2D grounding normal must be non-zero.");

        _groundingMode = GroundingMode.Manual;
        CaptureGroundedTransitionState();
        SetGroundingState(groundPoint, groundNormal.Normalized, null);
    }

    /// <summary>
    /// Clears host-owned planar grounded state while leaving automatic support disabled.
    /// </summary>
    public void ClearManualGrounding()
    {
        _groundingMode = GroundingMode.Manual;
        CaptureGroundedTransitionState();
        ClearGrounding();
    }

    /// <summary>
    /// Forces an immediate automatic support probe when Gravitas owns grounding.
    /// </summary>
    public void CheckGround()
    {
        if (_groundingMode == GroundingMode.Manual)
            return;

        CaptureGroundedTransitionState();
        CheckGround(force: true);
    }

    internal void BeginAutomaticGroundingRefresh()
    {
        if (!CanUseAutomaticGrounding)
        {
            ClearGroundingForAutomaticRefresh();
            return;
        }

        CaptureGroundedStepState();
        ClearGroundContactCandidate();
    }

    internal void TryAcceptContactGroundCandidate(
        LSCollider2D ownCollider,
        LSCollider2D otherCollider,
        ManifoldContact2D contact,
        bool ownColliderIsA)
    {
        if (!CanUseAutomaticGrounding || !ReferenceEquals(ownCollider, Collider))
            return;

        if (!IsValidGroundCollider(otherCollider))
            return;

        Vector2d normal = ownColliderIsA ? -contact.Normal : contact.Normal;
        if (normal.MagnitudeSquared <= Fixed64.Epsilon)
            return;

        normal = normal.Normalized;
        if (!IsValidGroundNormal(normal, out Fixed64 upDot))
            return;

        Vector2d point;
        bool hasPoint = ownColliderIsA
            ? contact.TryGetPointA(out point)
            : contact.TryGetPointB(out point);
        int otherOrder = ((IPhysicsColliderRegistryItem)otherCollider).ReplayOrder;
        if (_hasGroundContactCandidate)
        {
            int compare = CompareGroundContactCandidate(
                upDot,
                contact.Depth,
                otherOrder,
                contact.ContactId);
            if (compare >= 0)
                return;
        }

        _hasGroundContactCandidate = true;
        _groundContactCandidateUpDot = upDot;
        _groundContactCandidateDepth = contact.Depth;
        _groundContactCandidateOrder = otherOrder;
        _groundContactCandidateId = contact.ContactId;
        _groundContactCandidateNormal = normal;
        _groundContactCandidateHasPoint = hasPoint;
        _groundContactCandidatePoint = point;
        _groundContactCandidateRegistration = new ColliderLifetimeToken2D(otherCollider);
    }

    internal void CompleteAutomaticGroundingRefresh()
    {
        if (!CanUseAutomaticGrounding)
        {
            CompleteGroundedStepState();
            return;
        }

        ColliderLifetimeToken2D candidateRegistration = _groundContactCandidateRegistration;
        if (_hasGroundContactCandidate
            && candidateRegistration.IsActive
            && IsValidGroundCollider(candidateRegistration.Collider))
        {
            var bodyRegistration = new ColliderLifetimeToken2D(Collider);
            long groundingStateVersion = SetGroundingState(
                _groundContactCandidatePoint,
                _groundContactCandidateNormal,
                candidateRegistration.Collider,
                _groundContactCandidateHasPoint);
            if (!RevalidateAutomaticGroundingWrite(
                    groundingStateVersion,
                    bodyRegistration,
                    candidateRegistration))
            {
                return;
            }

            ClearGroundContactCandidate();
            CompleteGroundedStepState();
            return;
        }

        ClearGroundContactCandidate();
        CheckGround(force: false);
        CompleteGroundedStepState();
    }

    internal void CheckGroundForSimulation() => CheckGround(force: false);

    private bool RefreshAutomaticGroundSupportBeforeMotion()
    {
        if (_groundingMode != GroundingMode.Automatic || !_isGrounded)
            return true;

        // Reconstruct a loaded dependency and recheck changed support through
        // the same query. Equivalent witnesses preserve saved sleep state.
        if (_lastGroundCheckFrame < 0 || !HasCurrentGroundCollider()
            || ProbeNeedsRefresh())
        {
            var registration = new ColliderLifetimeToken2D(Collider);
            CaptureGroundedStepState();
            // Support can change again between indexing and this body's turn.
            using var changes = Context.CaptureMotionChanges();
            CheckGround(force: true);
            changes.Publish();
            return registration.IsActive;
        }
        return true;
    }

    // A contact witness is owned by the manifold. An unrelated filter change
    // cannot invalidate it through a disabled or shorter fallback probe.
    private bool ProbeNeedsRefresh() =>
        _groundProbeDistance is Fixed64 distance
        && (distance != GroundedDistanceRay
            || _groundFilterVersion != Context.Physics2D.GroundFilterVersion
            || _groundLayerBits != Context.Settings.GroundLayerBits(Collider.Layer));

    private bool HasCurrentGroundCollider() =>
        _groundCollider != null
        && Collider.ContactDependencyVersion == _groundOwnContactDependencyVersion
        && _groundCollider.LifetimeVersion == _groundColliderLifetimeVersion
        && _groundCollider.ContactDependencyVersion == _groundColliderContactDependencyVersion
        && IsValidGroundCollider(_groundCollider);

    internal void WakeForContactChange()
    {
        if (!_isSleeping)
            return;

        if (_groundingMode == GroundingMode.Automatic)
            _lastGroundCheckFrame = -1;
        WakeFromCollision();
    }

    internal Vector2d RemoveIntoGroundComponent(Vector2d value)
    {
        value = ProjectLinearMotion(value);
        if (!_isGrounded || _groundNormal.MagnitudeSquared <= Fixed64.Epsilon)
            return value;

        // Motion preparation precedes support refresh. A changed automatic
        // policy must not suppress motion using the previous support normal.
        if (_groundingMode == GroundingMode.Automatic
            && (_lastGroundCheckFrame < 0 || !IsValidGroundNormal(_groundNormal, out _)))
            return value;

        Fixed64 intoGround = Vector2d.Dot(value, _groundNormal);
        return intoGround < Fixed64.Zero
            ? ProjectLinearMotion(value - _groundNormal * intoGround)
            : value;
    }

    private bool CanUseAutomaticGrounding =>
        Active && CanTranslate && _groundingMode == GroundingMode.Automatic;

    private void CheckGround(bool force)
    {
        if (_groundingMode == GroundingMode.Manual)
            return;

        if (!CanUseAutomaticGrounding)
        {
            ClearGrounding();
            return;
        }

        bool frameGuard = !force
            && _isGrounded
            && HasCurrentGroundCollider()
            && Vector2d.Distance(_lastGroundedPosition, _position) < _groundCheckPositionThreshold
            && _lastGroundCheckFrame >= 0
            && Context.FrameCount - _lastGroundCheckFrame < GroundCheckFrameThreshold;
        if (frameGuard)
            return;

        _lastGroundCheckFrame = Context.FrameCount;
        Vector2d up = ResolveGroundUpDirection();
        Vector2d down = -up;
        Fixed64 distance = _isGrounded ? GroundedDistanceRay : GroundDownDistanceOnAir;
        if (distance <= Fixed64.Zero)
        {
            ClearGrounding();
            return;
        }

        GroundProbeMode2D mode = ResolveGroundProbeMode();
        Fixed64 radius = mode == GroundProbeMode2D.SweptCircle
            ? ResolveGroundProbeRadius()
            : Fixed64.Zero;
        Vector2d start = _position;
        Vector2d end = start + down * distance;
        bool foundGround = TryFindGroundHit(mode, radius, start, end, out Physics2DHit hit);
        Context.Diagnostics.EmitGroundProbe(this, mode, start, end, radius, foundGround, hit);

        if (!foundGround)
        {
            ClearGrounding();
            return;
        }

        var bodyRegistration = new ColliderLifetimeToken2D(Collider);
        var supportRegistration = new ColliderLifetimeToken2D(hit.Collider);
        bool hasGroundPoint = hit.TryGetPoint(out Vector2d groundPoint);
        long groundingStateVersion = SetGroundingState(
            groundPoint,
            hit.Normal.Normalized,
            hit.Collider,
            hasGroundPoint,
            distance);
        RevalidateAutomaticGroundingWrite(groundingStateVersion, bodyRegistration, supportRegistration);
    }

    private bool TryFindGroundHit(
        GroundProbeMode2D mode,
        Fixed64 radius,
        Vector2d start,
        Vector2d end,
        out Physics2DHit hit)
    {
        if (mode == GroundProbeMode2D.SweptCircle && radius > Fixed64.Epsilon)
            return Context.Query2D.SweepCircleForGrounding(start, end, radius, this, out hit);

        return Context.Query2D.RaycastForGrounding(start, end, this, out hit);
    }

    // Query reducers apply this pure body policy to each collider's already
    // reduced witness, preserving compound-part ordering before ground filtering.
    internal bool IsValidGroundHit(Physics2DHit hit)
    {
        LSCollider2D hitCollider = hit.Collider;
        if (ReferenceEquals(hitCollider, Collider))
            return false;

        if (!IsValidGroundCollider(hitCollider))
            return false;

        return IsValidGroundNormal(hit.Normal.Normalized, out _);
    }

    private bool IsValidGroundCollider(LSCollider2D collider) =>
        !collider.IsTrigger
        && (collider.IsStatic || collider.Body!.IsKinematic)
        && Context.Settings.GroundCheckLayerMask.Includes(collider.Layer)
        && Context.Physics2D.RequireCollisionPair(Collider, collider);

    private GroundProbeMode2D ResolveGroundProbeMode()
    {
        if (_groundProbeMode != GroundProbeMode2D.Auto)
            return _groundProbeMode;

        return ResolveGroundProbeRadius() > Fixed64.Epsilon
            ? GroundProbeMode2D.SweptCircle
            : GroundProbeMode2D.Ray;
    }

    private Fixed64 ResolveGroundProbeRadius()
    {
        if (_groundProbeRadius > Fixed64.Zero)
            return _groundProbeRadius;

        return Collider switch
        {
            LSCircleCollider2D or
            LSCapsuleCollider2D or
            LSAABBoxCollider2D or
            LSPolygonCollider2D or
            LSCompoundCollider2D =>
                Collider.CanonicalGroundProbeRadius,
            _ => Fixed64.Zero
        };
    }

    private static void ValidateGroundMinNormalDot(Fixed64 value) =>
        ChronicleGuard.ThrowIfArgument(value < Fixed64.Zero || value > Fixed64.One,
            nameof(value), "2D ground support normal threshold must be between zero and one.");

    private bool IsValidGroundNormal(Vector2d normalizedNormal, out Fixed64 upDot)
    {
        upDot = Vector2d.Dot(normalizedNormal, ResolveGroundUpDirection());
        // Zero means any upward support, not walls or an absent normal. Both
        // query and contact support apply the same inclusive slope boundary.
        return upDot > Fixed64.Zero && upDot >= _groundMinNormalDot;
    }

    private void InvalidateAutomaticGroundSupport()
    {
        if (_groundingMode != GroundingMode.Automatic)
            return;
        _lastGroundCheckFrame = -1;
        // A callback can change another body's policy after contacts have been
        // collected but before that body's grounding refresh completes.
        ClearGroundContactCandidate();
        Wake();
    }

    private Vector2d ResolveGroundUpDirection()
    {
        if (_useGravityDerivedGroundUpDirection && Gravity.MagnitudeSquared > Fixed64.Epsilon)
            return (-Gravity).Normalized;

        return _groundUpDirection;
    }

    private void CaptureGroundedTransitionState()
    {
        _wasGrounded = _isGrounded;
        _groundedTransitionCapturedForStep = true;
    }

    private void CaptureGroundedStepState()
    {
        if (!_groundedTransitionCapturedForStep)
            CaptureGroundedTransitionState();
    }

    private void CompleteGroundedStepState() => _groundedTransitionCapturedForStep = false;

    private void ClearGrounding()
    {
        if (_isGrounded && _groundingMode == GroundingMode.Automatic)
            WakeFromCollision();
        _groundingStateVersion++;
        _groundNormal = Vector2d.Zero;
        _hasGroundPoint = false;
        _groundPoint = Vector2d.Zero;
        _groundCollider = null;
        _groundColliderContactDependencyVersion = 0;
        _groundColliderLifetimeVersion = 0;
        _groundOwnContactDependencyVersion = 0;
        IsGrounded = false;
    }

    private void ClearGroundingForAutomaticRefresh()
    {
        if (_groundingMode != GroundingMode.Automatic)
            return;

        CaptureGroundedStepState();
        ClearGrounding();
        CompleteGroundedStepState();
    }

    private long SetGroundingState(
        Vector2d groundPoint,
        Vector2d groundNormal,
        LSCollider2D? groundCollider,
        bool hasGroundPoint = true,
        Fixed64? probeDistance = null)
    {
        bool changedSupport = _isGrounded
            && (_groundNormal != groundNormal
                || _hasGroundPoint != hasGroundPoint
                || hasGroundPoint && _groundPoint != groundPoint);
        long groundingStateVersion = ++_groundingStateVersion;
        _hasGroundPoint = hasGroundPoint;
        _groundPoint = groundPoint;
        _groundNormal = groundNormal;
        _lastGroundedPosition = _position;
        _lastGroundCheckFrame = Context.FrameCount;
        _groundCollider = groundCollider;
        _groundColliderContactDependencyVersion = groundCollider?.ContactDependencyVersion ?? 0;
        _groundColliderLifetimeVersion = groundCollider?.LifetimeVersion ?? 0;
        _groundOwnContactDependencyVersion = Collider.ContactDependencyVersion;
        _groundProbeDistance = probeDistance;
        if (probeDistance.HasValue)
        {
            _groundFilterVersion = Context.Physics2D.GroundFilterVersion;
            _groundLayerBits = Context.Settings.GroundLayerBits(Collider.Layer);
        }
        if (changedSupport && _groundingMode == GroundingMode.Automatic)
            WakeFromCollision();
        IsGrounded = true;
        return groundingStateVersion;
    }

    private void ResetGroundingForInitialize(Vector2d position)
    {
        _groundingStateVersion++;
        _isGrounded = false;
        _wasGrounded = false;
        _groundedTransitionCapturedForStep = false;
        _groundNormal = Vector2d.Zero;
        _hasGroundPoint = false;
        _groundPoint = Vector2d.Zero;
        _lastGroundedPosition = position;
        _groundCollider = null;
        _groundColliderContactDependencyVersion = 0;
        _groundColliderLifetimeVersion = 0;
        _groundOwnContactDependencyVersion = 0;
        _lastGroundCheckFrame = -1;
        ClearGroundContactCandidate();
    }

    private bool RevalidateAutomaticGroundingWrite(
        long groundingStateVersion,
        in ColliderLifetimeToken2D bodyRegistration,
        in ColliderLifetimeToken2D supportRegistration)
    {
        if (!bodyRegistration.IsCurrentLifetime)
            return false;

        if (_groundingStateVersion != groundingStateVersion)
            return true;

        if (_groundingMode == GroundingMode.Automatic
            && (!bodyRegistration.IsActive
                || !CanUseAutomaticGrounding
                || !supportRegistration.IsActive
                || !HasCurrentGroundCollider()
                || _lastGroundCheckFrame < 0
                || !IsValidGroundNormal(_groundNormal, out _)))
        {
            ClearGrounding();
        }

        return bodyRegistration.IsCurrentLifetime;
    }

    private void ClearGroundContactCandidate()
    {
        _hasGroundContactCandidate = false;
        _groundContactCandidateUpDot = Fixed64.Zero;
        _groundContactCandidateDepth = Fixed64.Zero;
        _groundContactCandidateOrder = int.MaxValue;
        _groundContactCandidateId = ulong.MaxValue;
        _groundContactCandidateNormal = Vector2d.Zero;
        _groundContactCandidateHasPoint = false;
        _groundContactCandidatePoint = Vector2d.Zero;
        _groundContactCandidateRegistration = default;
    }

    private int CompareGroundContactCandidate(
        Fixed64 upDot,
        Fixed64 depth,
        int colliderOrder,
        ulong contactId)
    {
        if (upDot != _groundContactCandidateUpDot)
            return upDot > _groundContactCandidateUpDot ? -1 : 1;

        if (depth != _groundContactCandidateDepth)
            return depth > _groundContactCandidateDepth ? -1 : 1;

        if (colliderOrder != _groundContactCandidateOrder)
            return colliderOrder < _groundContactCandidateOrder ? -1 : 1;

        if (contactId != _groundContactCandidateId)
            return contactId < _groundContactCandidateId ? -1 : 1;

        return 0;
    }
}
