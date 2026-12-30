//=======================================================================
// CollisionPair.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using FixedMathSharp;
using Gravitas.Colliders;
using GridForge.Grids;
using GridForge.Grids.Topology;
using SwiftCollections;

namespace Gravitas.CollisionHandling;



/// <summary>
/// Owns deterministic 3D pair lifecycle, culling, contact, and notification state.
/// </summary>
/// <remarks>The service releases the collider endpoints when it returns a retired pair to the pool.</remarks>
/// <content>Owns contact groups, cached impulses and discrete response lifecycle.</content>
public partial class CollisionPair
{
    /// <summary>Stores the host-controlled pair diagnostic flag.</summary>
    public bool Debug = true;

    /// <summary>Gets whether this pooled pair currently represents two registered colliders.</summary>
    public bool Active { get; private set; }

    private bool _isPooledForDeactivation;

    /// <summary>Gets the world context that owns this pair.</summary>
    public GravitasWorldContext Context { get; private set; } = null!;

    /// <summary>Gets the GridForge world owned by <see cref="Context"/>.</summary>
    public GridWorld World => Context.World;

    // stores order in which they come in
    /// <summary>Gets the first collider ID used to identify the pair.</summary>
    public int Id1 { get; private set; }
    /// <summary>Gets the second collider ID used to identify the pair.</summary>
    public int Id2 { get; private set; }

    /// <summary>Gets the collider selected to lead narrow-phase dispatch.</summary>
    public LSCollider ColliderA { get; private set; } = null!;
    /// <summary>Gets the other collider in the pair.</summary>
    public LSCollider ColliderB { get; private set; } = null!;

    /// <summary>Tracks the collision-service partition pass that last processed this pair.</summary>
    public uint PartitionVersion;
    /// <summary>Tracks reuse of this pooled pair instance.</summary>
    public ushort PairVersion = 1;

    /// <summary>Gets the last simulation frame in which this pair was updated.</summary>
    public long LastFrame { get; private set; }
    /// <summary>Gets the last simulation frame in which this pair had contact.</summary>
    public long LastCollidedFrame { get; private set; }

    private Fixed64 _fastCollideDistance;
    private Fixed64 _fastDistance;
    /// <summary>Gets the narrow-phase dispatch type for this collider combination.</summary>
    public CollisionType CollisionType { get; private set; }
    private bool _doPhysics = true;

    /// <summary>Gets the remaining deferred updates before this pair is checked again.</summary>
    public short CullCounter { get; private set; }
    private bool _preventDistanceCull;
    private Fixed64 _fastDistanceOffset;
    private uint _lastColliderABroadPhaseVersion;
    private uint _lastColliderBBroadPhaseVersion;

    private bool _isColliding;
    private bool _isCollidingChanged;
    private bool _notificationInProgress;
    private bool _separationPending;
    private bool _colliderANotified;
    private bool _colliderBNotified;
    private SolidBody? _pendingBodyA;
    private SolidBody? _pendingBodyB;
    private long _lifetimeVersion;
    private uint _lastColliderAContactDependencyVersion;
    private uint _lastColliderBContactDependencyVersion;
    private bool _surfaceContactChanged;
    private ulong? _surfaceCollisionLayers;

    private bool ContactDependenciesChanged => _surfaceContactChanged
        || ColliderA.ContactDependencyVersion != _lastColliderAContactDependencyVersion
        || ColliderB.ContactDependencyVersion != _lastColliderBContactDependencyVersion
        || _surfaceCollisionLayers.HasValue && _surfaceCollisionLayers != CurrentSurfaceCollisionLayers;

    private ulong? CurrentSurfaceCollisionLayers
    {
        get
        {
            if (ColliderA.IsTrigger || ColliderB.IsTrigger) return null;
            LSCollider? mover = ColliderA is LSMeshCollider { StaticSurface: not null } ? ColliderB
                : ColliderB is LSMeshCollider { StaticSurface: not null } ? ColliderA : null;
            return mover == null ? null : Context.Settings.GetCollisionLayerMask(default, mover.Layer, false, true);
        }
    }

    internal (ulong? Layers, ContactManifold? Before) BeginCollisionLayerUpdate()
    {
        ulong? layers = CurrentSurfaceCollisionLayers;
        if (!_isColliding || !layers.HasValue || !_surfaceCollisionLayers.HasValue || layers == _surfaceCollisionLayers)
            return (layers, null);
        ContactManifold before = Context.CollisionScratch.SurfaceContactSnapshot3D;
        before.CopyFrom(Manifold, Manifold.LastUpdatedFrame);
        return (layers, before);
    }

    internal void CompleteCollisionLayerUpdate((ulong? Layers, ContactManifold? Before) previous)
    {
        if (previous.Before != null && !previous.Before.HasSameContacts(Manifold))
        {
            ClearWarmStart(); WakeSleepingContactParticipants();
        }
        _surfaceCollisionLayers = previous.Layers;
    }

    internal bool IsNotificationInProgress => _notificationInProgress;

    internal bool HasContactTransition => _isCollidingChanged;

    internal long LifetimeVersion => _lifetimeVersion;

    /// <summary>Gets the deterministic contact manifold owned by this pair.</summary>
    public ContactManifold Manifold { get; } = new();

    private ContactWarmStartCache _warmStart;

    internal ContactSolveState3D ResponseSnapshot;

    internal CollisionPair(LSCollider c1, LSCollider c2) => Initialize(c1, c2);

    internal void ReleaseEndpointsForPooling()
    {
        // A pending retirement token may still refer to this shell before it is reused.
        _lifetimeVersion++;
        ColliderA = ColliderB = null!;
    }

    /// <summary>
    /// Initializes the CollisionPair with the given colliders.
    /// </summary>
    /// <param name="c1">The first collider.</param>
    /// <param name="c2">The second collider.</param>
    internal void Initialize(LSCollider c1, LSCollider c2)
    {
        ChronicleGuard.ThrowIfNull(c1, nameof(c1));
        ChronicleGuard.ThrowIfNull(c2, nameof(c2));
        ChronicleGuard.ThrowIfArgument(c1 == c2, nameof(c2), "Cannot create a CollisionPair with the same collider.");
        GravitasWorldContext context = c1.Context;
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(context, c2.Context),
            nameof(c2),
            "Colliders must be in the same context to create a CollisionPair.");

        Context = context;
        _lifetimeVersion++;

        Reset();

        AssignPriority(c1, c2);
        Id1 = ColliderA.Id;
        Id2 = ColliderB.Id;

        CollisionType = ColliderSettings.GetCollisionType(ColliderA.Shape, ColliderB.Shape);

        // Calculate the square of the sum of the radii of the bounding spheres
        _fastCollideDistance = ColliderA!.Bounds.Scope.Magnitude + ColliderB!.Bounds.Scope.Magnitude;
        _fastCollideDistance *= _fastCollideDistance;

        _doPhysics = (ColliderA.Body != null || ColliderB.Body != null)
            && !ColliderA.IsTrigger && !ColliderB.IsTrigger;

        // Immediately check collision. If collision distance is too large, do
        // not cull based on distance.
        CullCounter = 0;
        _preventDistanceCull = _fastCollideDistance > Context.Environment.CullFastDistanceMax;
        _fastDistanceOffset = Fixed64.FromRaw((int)_fastCollideDistance) + (Fixed64.One * 2) * (Fixed64.One * 2);

        LastCollidedFrame = Context.FrameCount;
        RefreshBroadPhaseVersions();
        _lastColliderAContactDependencyVersion = ColliderA.ContactDependencyVersion;
        _lastColliderBContactDependencyVersion = ColliderB.ContactDependencyVersion;
        _surfaceContactChanged = false;
        PairVersion++;
        Active = true;
    }

    /// <summary>Orders the colliders for stable narrow-phase dispatch.</summary>
    /// <param name="c1">Collider to assign to the pair before narrow-phase ordering.</param>
    /// <param name="c2">Collider to assign to the pair before narrow-phase ordering.</param>
    public void AssignPriority(LSCollider c1, LSCollider c2)
    {
        if (ShouldFirstColliderLead(c1, c2))
        {
            ColliderA = c1;
            ColliderB = c2;
            return;
        }

        ColliderA = c2;
        ColliderB = c1;
    }

    private static bool ShouldFirstColliderLead(LSCollider c1, LSCollider c2)
    {
        if (c1.Priority != c2.Priority)
            return c1.Priority > c2.Priority;

        if (c1.Body == null || c2.Body == null)
            return true;

        if (c1.Body.LinearSpeed != c2.Body.LinearSpeed)
            return c1.Body.LinearSpeed > c2.Body.LinearSpeed;

        return true;
    }

    /// <summary>Updates the pair for the current simulation frame and dispatches collision state changes.</summary>
    public void UpdateCollision() => UpdateCollision(CollisionResponseDispatchMode.Immediate);

    internal void UpdateCollisionDeferred() => UpdateCollision(CollisionResponseDispatchMode.Deferred);

    private void UpdateCollision(CollisionResponseDispatchMode responseMode)
    {
        if (!Active)
            return;

        UpdateLastFrame();
        DeactivateAndPoolIfRequired();

        if (CullCounter > 0 && IsCullStateInvalidated())
            CullCounter = 0;

        if (CullCounter <= 0)
        {
            ProcessCollision(responseMode);
            RefreshBroadPhaseVersions();
            if (_isCollidingChanged && !_isColliding)
                Manifold.Reset();

            HandleCullingIfNotColliding();
            return;
        }

        CullCounter--;  // Culled and one step closer to checking again.
    }

    private void UpdateLastFrame() => LastFrame = Context.FrameCount;

    private void DeactivateAndPoolIfRequired()
    {
        if (_isPooledForDeactivation)
            return;

        Context.Physics.PoolForDeactivation(this);
        _isPooledForDeactivation = true;
    }

    private void ProcessCollision(CollisionResponseDispatchMode responseMode)
    {
        bool contactChanged = RefreshPhysicalContactState();
        if (!ShouldPerformCollisionCheck())
        {
            if (_isColliding && _doPhysics)
                WakeSleepingContactParticipants();
            _isCollidingChanged = _isColliding;
            _isColliding = false;
            Manifold.Reset();
            ClearWarmStart();
            return;
        }

        bool result = CheckCollision(contactChanged);
        if (result)
            Context.Diagnostics.EmitContact(this, result);

        if (result ^ _isColliding)
        {
            if (_isColliding && _doPhysics)
                WakeSleepingContactParticipants();
            _isColliding = result;
            _isCollidingChanged = true;
        }

        if (!result || !Manifold.HasContact)
        {
            ClearWarmStart();
            return;
        }

        if (!_doPhysics)
            return;

        if (responseMode == CollisionResponseDispatchMode.Deferred)
        {
            Context.Physics.QueueDiscreteResponsePair(this);
            return;
        }

        WakeSleepingBodiesForCollision();
        CollisionResponse.CalculateImpulse(this);
    }

    internal void WakeSleepingBodiesForCollision()
    {
        SolidBody? bodyA = ColliderA.Body;
        SolidBody? bodyB = ColliderB.Body;
        if (bodyA == null || bodyB == null)
            return;

        bool bodyAAwake = bodyA.IsAwakeForCollision;
        bool bodyBAwake = bodyB.IsAwakeForCollision;

        if (bodyA.IsSleeping && bodyBAwake)
            bodyA.Wake();
        if (bodyB.IsSleeping && bodyAAwake)
            bodyB.Wake();
    }

    /// <summary>Raises contact or separation notifications for the current pair state.</summary>
    public void NotifyCollidersOfContact()
    {
        SwiftList<Exception>? notificationExceptions = null;
        NotifyCollidersOfContact(ref notificationExceptions);
        CollisionNotificationExceptions.ThrowIfAny(notificationExceptions);
    }

    private void NotifyCollidersOfContact(ref SwiftList<Exception>? notificationExceptions)
    {
        bool isColliding = _isColliding;
        bool isChanged = _isCollidingChanged;

        var registrationA = new ColliderLifetimeToken(ColliderA);
        var registrationB = new ColliderLifetimeToken(ColliderB);
        LSCollider colliderA = registrationA.Collider;
        LSCollider colliderB = registrationB.Collider;
        SolidBody? bodyA = colliderA.Body;
        SolidBody? bodyB = colliderB.Body;
        bool isTriggerPair = colliderA.IsTrigger || colliderB.IsTrigger;
        bool shouldRaiseTriggerA = isTriggerPair && ColliderTriggerEventPolicy.ShouldRaise(colliderA, colliderB);
        bool shouldRaiseTriggerB = isTriggerPair && ColliderTriggerEventPolicy.ShouldRaise(colliderB, colliderA);
        _notificationInProgress = true;
        try
        {
            if (isColliding)
            {
                bool notifyEnterA = isChanged && !_colliderANotified;
                _colliderANotified = true;
                colliderA.NotifyContact(
                    colliderB,
                    bodyB,
                    isColliding: true,
                    notifyEnterA,
                    allowInactive: false,
                    registrationA,
                    registrationB,
                    isTriggerPair,
                    shouldRaiseTriggerA);
                if (registrationA.IsActive && registrationB.IsActive && !_separationPending)
                {
                    bool notifyEnterB = isChanged && !_colliderBNotified;
                    _colliderBNotified = true;
                    colliderB.NotifyContact(
                        colliderA,
                        bodyA,
                        isColliding: true,
                        notifyEnterB,
                        allowInactive: false,
                        registrationB,
                        registrationA,
                        isTriggerPair,
                        shouldRaiseTriggerB);
                }
            }
            else
            {
                NotifySeparation(
                    registrationA,
                    registrationB,
                    bodyA,
                    bodyB,
                    isChanged,
                    isTriggerPair,
                    shouldRaiseTriggerA,
                    shouldRaiseTriggerB,
                    ref notificationExceptions);
            }
        }
        catch (Exception exception)
        {
            CollisionNotificationExceptions.Capture(ref notificationExceptions, exception);
        }

        try
        {
            EndNotification(
                registrationA,
                registrationB,
                isTriggerPair,
                shouldRaiseTriggerA,
                shouldRaiseTriggerB);
        }
        catch (Exception exception)
        {
            CollisionNotificationExceptions.Capture(ref notificationExceptions, exception);
        }

        _isCollidingChanged &= _isColliding
            & !(_colliderANotified & _colliderBNotified);

    }

    private void EndNotification(
        in ColliderLifetimeToken registrationA,
        in ColliderLifetimeToken registrationB,
        bool isTriggerPair,
        bool shouldRaiseTriggerA,
        bool shouldRaiseTriggerB)
    {
        try
        {
            if (!_separationPending)
                return;

            SolidBody? bodyA = _pendingBodyA;
            SolidBody? bodyB = _pendingBodyB;
            ClearPendingNotificationState();
            SwiftList<Exception>? notificationExceptions = null;
            NotifySeparation(
                registrationA,
                registrationB,
                bodyA,
                bodyB,
                isChanged: true,
                isTriggerPair,
                shouldRaiseTriggerA,
                shouldRaiseTriggerB,
                ref notificationExceptions);
            CollisionNotificationExceptions.ThrowIfAny(notificationExceptions);
        }
        finally
        {
            ClearPendingNotificationState();
            _notificationInProgress = false;
        }
    }

    private void NotifySeparation(
        in ColliderLifetimeToken registrationA,
        in ColliderLifetimeToken registrationB,
        SolidBody? bodyA,
        SolidBody? bodyB,
        bool isChanged,
        bool isTriggerPair,
        bool shouldRaiseTriggerA,
        bool shouldRaiseTriggerB,
        ref SwiftList<Exception>? notificationExceptions)
    {
        bool notifyA = _colliderANotified;
        bool notifyB = _colliderBNotified;
        _colliderANotified = false;
        _colliderBNotified = false;

        if (notifyA)
        {
            try
            {
                registrationA.Collider.NotifyContact(
                    registrationB.Collider,
                    bodyB,
                    isColliding: false,
                    isChanged,
                    allowInactive: true,
                    registrationA,
                    registrationB,
                    isTriggerPair,
                    shouldRaiseTriggerA);
            }
            catch (Exception exception)
            {
                CollisionNotificationExceptions.Capture(ref notificationExceptions, exception);
            }
        }

        if (notifyB && registrationB.IsCurrentLifetime)
        {
            try
            {
                registrationB.Collider.NotifyContact(
                    registrationA.Collider,
                    bodyA,
                    isColliding: false,
                    isChanged,
                    allowInactive: true,
                    registrationB,
                    registrationA,
                    isTriggerPair,
                    shouldRaiseTriggerB);
            }
            catch (Exception exception)
            {
                CollisionNotificationExceptions.Capture(ref notificationExceptions, exception);
            }
        }

    }

    private void ClearPendingNotificationState()
    {
        _separationPending = false;
        _pendingBodyA = null;
        _pendingBodyB = null;
    }

    private void HandleCullingIfNotColliding()
    {
        if (_isColliding)
        {
            LastCollidedFrame = Context.FrameCount;
            return;
        }

        CalculateCullScore();
    }

    internal bool TryRefreshRetainedContact()
    {
        if (!_isColliding)
            return true;
        bool joined = ColliderA is LSMeshCollider { StaticSurface: not null }
            || ColliderB is LSMeshCollider { StaticSurface: not null };
        bool contactChanged = RefreshPhysicalContactState();
        // A sleeping participant does not make a moved or reshaped support's old manifold valid.
        // The broad-phase pass already checked live eligibility this frame.
        // An overlap can legitimately leave its selected rows to another member.
        if (LastFrame != Context.FrameCount && (!Manifold.HasContact || joined)
            || contactChanged || BroadPhaseVersionChanged())
        {
            if (!BoundsOverlapInclusive(ColliderA, ColliderB)
                || !CollisionDetection.DoCollisionCheck(this))
                return false;
            RefreshBroadPhaseVersions();
        }

        if (ColliderA.Body?.IsSleeping == true || ColliderB.Body?.IsSleeping == true)
            LastCollidedFrame = Context.FrameCount;
        return true;
    }

    private bool RefreshPhysicalContactState()
    {
        bool doPhysics = (ColliderA.Body != null || ColliderB.Body != null)
            && !ColliderA.IsTrigger && !ColliderB.IsTrigger;
        bool contactChanged = _doPhysics != doPhysics || ContactDependenciesChanged;
        // A changed solid constraint can carry frictional load even if its new geometry still overlaps.
        if (_isColliding)
        {
            if (_doPhysics != doPhysics)
            {
                ClearWarmStart();
                WakeSleepingContactParticipants();
            }
            else if (_doPhysics)
            {
                if (ColliderB.ContactDependencyVersion != _lastColliderBContactDependencyVersion)
                    ColliderA.Body?.WakeForContactChange();
                if (ColliderA.ContactDependencyVersion != _lastColliderAContactDependencyVersion)
                    ColliderB.Body?.WakeForContactChange();
            }
        }
        _doPhysics = doPhysics;
        _lastColliderAContactDependencyVersion = ColliderA.ContactDependencyVersion;
        _lastColliderBContactDependencyVersion = ColliderB.ContactDependencyVersion;
        _surfaceContactChanged = false;
        return contactChanged;
    }

    private void WakeSleepingContactParticipants()
    {
        ColliderA.Body?.WakeForContactChange();
        ColliderB.Body?.WakeForContactChange();
    }

    private bool CheckCollision(bool contactChanged)
    {
        // Child material overrides are manifold data and can change without a bounds publication.
        if (!contactChanged && !BroadPhaseVersionChanged() && _isColliding
            && ColliderA is not LSMeshCollider { StaticSurface: not null }
            && ColliderB is not LSMeshCollider { StaticSurface: not null })
            return _isColliding;

        return CollisionDetection.DoCollisionCheck(this);
    }

    private bool IsCullStateInvalidated()
    {
        return ColliderA.PartitionChanged
            || ColliderB.PartitionChanged
            || BroadPhaseVersionChanged() || ContactDependenciesChanged;
    }

    private bool BroadPhaseVersionChanged()
    {
        return ColliderA.BroadPhaseVersion != _lastColliderABroadPhaseVersion
            || ColliderB.BroadPhaseVersion != _lastColliderBBroadPhaseVersion;
    }

    private void RefreshBroadPhaseVersions()
    {
        _lastColliderABroadPhaseVersion = ColliderA.BroadPhaseVersion;
        _lastColliderBBroadPhaseVersion = ColliderB.BroadPhaseVersion;
    }

    private bool ShouldPerformCollisionCheck()
    {
        // Center distance remains a scheduling signal only. Canonical geometry
        // may extend beyond a scalar face while its conservative broad-phase
        // bounds are clipped to the representable domain, which can shorten
        // Bounds.Scope without shortening the physical shape.
        _fastDistance = Vector3d.DistanceSquared(ColliderA.Center, ColliderB.Center);

        // Inclusive bounds overlap preserves zero-depth touching contacts for the manifold pass.
        return BoundsOverlapInclusive(ColliderA, ColliderB);
    }

    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    internal static bool BoundsOverlapInclusive(LSCollider colliderA, LSCollider colliderB)
    {
        return colliderA.BoundsMin.X <= colliderB.BoundsMax.X
            && colliderA.BoundsMax.X >= colliderB.BoundsMin.X
            && colliderA.BoundsMin.Y <= colliderB.BoundsMax.Y
            && colliderA.BoundsMax.Y >= colliderB.BoundsMin.Y
            && colliderA.BoundsMin.Z <= colliderB.BoundsMax.Z
            && colliderA.BoundsMax.Z >= colliderB.BoundsMin.Z;
    }

    private void CalculateCullScore()
    {
        int distanceScore = 0;
        int velocityScore = 0;
        if (!_preventDistanceCull)
        {
            int distanceMax = Context.Environment.CullDistanceMax;
            if (distanceMax > 0)
            {
                int delta = (int)(_fastDistance - _fastDistanceOffset);
                int bias = Context.Collisions.NextCullBias();
                // The step is positive, so two nonpositive terms always clamp to zero.
                // Consume the distributor even when the grid lookup can be skipped.
                if (delta > 0 || bias > 0)
                    distanceScore = Math.Clamp(delta / GetCullDistanceStep(distanceMax) + bias, 0, distanceMax);
            }

            int cullVelocityStep = Context.Environment.CullVelocityStep;
            if (cullVelocityStep > 0)
            {
                Vector3d relative = ColliderA.Velocity - ColliderB.Velocity;
                // Three components within ±0.5 give a squared speed of at most 0.75.
                // The integer speed is then exactly zero, even with a unit step.
                int speed = relative.FuzzyEqualAbsolute(Vector3d.Zero, Fixed64.Half) ? 0 : (int)relative.Magnitude;
                velocityScore = Math.Clamp(speed / cullVelocityStep, 0, Context.Environment.CullVelocityMax);
            }
        }

        int timeScore = 0;
        int cullTimeStep = Context.Environment.CullTimeStep;
        if (cullTimeStep > 0)
            timeScore = (int)Math.Clamp((Context.FrameCount - LastCollidedFrame) / cullTimeStep, 0, Context.Environment.CullTimeMax);

        CullCounter = (short)Math.Clamp(distanceScore + timeScore - velocityScore, 0, short.MaxValue);
    }

    /// <summary>
    /// Defines the step value for distance-based culling. The score is increased
    /// when the distance between objects increases. Higher values make the culling more aggressive for distant objects.
    /// </summary>
    private int GetCullDistanceStep(int distanceMax)
    {
        Fixed64 paddedEdge = GridTopologyMetricUtility.GetRepresentativeCellEdge(World) + Fixed64.Two;
        return Math.Max(1, (paddedEdge * paddedEdge / distanceMax).CeilToInt());
    }

    /// <summary>Clears transient contact and notification state before reuse.</summary>
    public void Reset()
    {
        Manifold.Reset();
        ClearWarmStart();
        _isColliding = false;
        _surfaceCollisionLayers = null;
        _isCollidingChanged = false;
        _isPooledForDeactivation = false;
        _notificationInProgress = false;
        _colliderANotified = false;
        _colliderBNotified = false;
        ClearPendingNotificationState();
    }

    internal void StoreWarmStartImpulse(
        ulong contactId,
        Vector3d normal,
        Fixed64 normalImpulse,
        Fixed64 tangentImpulse,
        Fixed64 secondaryTangentImpulse = default) =>
        _warmStart.Set(contactId, normal, normalImpulse, tangentImpulse, secondaryTangentImpulse);

    internal bool TryGetWarmStartImpulse(ulong contactId, out ContactWarmStartImpulse impulse) =>
        _warmStart.TryGet(contactId, out impulse);

    internal void ClearWarmStart()
    {
        _warmStart.Clear();
        ResponseSnapshot = default;
    }

    internal void InvalidateSurfaceContact(LSCollider member, SwiftHashSet<int> suppliers)
    {
        if (!Manifold.ReferencesSuppliers(suppliers, ColliderA == member, member.Id + 1)) return;
        _surfaceContactChanged = true;
        ClearWarmStart();
        if (_isColliding && _doPhysics) WakeSleepingContactParticipants();
    }

    internal void StoreWarmStartImpulse(in ContactGroupKey group, ulong contactId,
        Vector3d normal, Fixed64 normalImpulse, Fixed64 tangentImpulse,
        Fixed64 secondaryTangentImpulse) =>
        _warmStart.Set(group, contactId, normal, normalImpulse, tangentImpulse, secondaryTangentImpulse);

    internal bool TryGetWarmStartImpulse(in ContactGroupKey group, ulong contactId,
        out ContactWarmStartImpulse impulse) => _warmStart.TryGet(group, contactId, out impulse);

    internal void RemoveWarmStartImpulse(in ContactGroupKey group, ulong contactId) =>
        _warmStart.Remove(group, contactId);

    internal void RetainWarmStarts() => _warmStart.Retain(Manifold);

    /// <summary>
    /// Deactivates the CollisionPair.
    /// </summary>
    public void Deactivate()
    {
        SwiftList<Exception>? notificationExceptions = null;
        Deactivate(ref notificationExceptions);
        CollisionNotificationExceptions.ThrowIfAny(notificationExceptions);
    }

    internal void Deactivate(ref SwiftList<Exception>? notificationExceptions)
    {
        if (_isColliding && _doPhysics)
            WakeSleepingContactParticipants();
        bool notifySeparation = _isColliding || _colliderANotified || _colliderBNotified;
        if (notifySeparation)
        {
            _isColliding = false;
            _isCollidingChanged = true;
            if (_notificationInProgress)
            {
                _separationPending = true;
                _pendingBodyA = ColliderA.Body;
                _pendingBodyB = ColliderB.Body;
            }
        }

        Manifold.Reset();
        ClearWarmStart();
        _isPooledForDeactivation = false;
        Active = false;

        if (notifySeparation && !_notificationInProgress)
            NotifyCollidersOfContact(ref notificationExceptions);
    }
}
