//=======================================================================
// GravitasConstraint3DService.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using Chronicler.Hashing;
using FixedMathSharp;
using Gravitas.Colliders;
using Gravitas.Constraints;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Owns deterministic 3D joints and ragdoll articulation state for one world context.
/// </summary>
public sealed class GravitasConstraint3DService
{
    private const int DefaultJointCapacity = 64;

    private readonly GravitasWorldContext _context;
    private readonly ConstraintEndpointJointIndex<SolidBody> _jointIdsByBody = new();
    private readonly SwiftDictionary<SolidBody, RagdollRuntime3D> _ragdollByBody = new();
    private readonly SwiftDictionary<int, RagdollRuntime3D> _ragdollsById = new();
    private readonly SuppressedColliderPairs _suppressedColliderPairs = new();
    private Joint3D?[] _joints = new Joint3D?[DefaultJointCapacity];
    private RagdollRuntime3D? _firstRagdoll;
    private RagdollRuntime3D? _lastRagdoll;
    private int _nextRagdollId;
    private int _registeredRagdollCount;
    private int _enabledJointCount;

    internal GravitasConstraint3DService(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
    }

    /// <summary>
    /// Gets the owning world context.
    /// </summary>
    public GravitasWorldContext Context => _context;

    /// <summary>
    /// Gets the highest joint ID allocated in this context.
    /// </summary>
    public int PeakJointCount { get; private set; }

    /// <summary>
    /// Gets the number of registered active joints.
    /// </summary>
    public int RegisteredJointCount { get; private set; }

    /// <summary>
    /// Gets the number of registered ragdoll runtimes.
    /// </summary>
    public int RegisteredRagdollCount => _registeredRagdollCount;

    internal int EnabledJointCount => _enabledJointCount;

    internal bool HasActiveJoints => _enabledJointCount > 0;

    internal void ClearSolverCachesForBody(SolidBody body)
    {
        if (!_jointIdsByBody.TryGetLast(body, out int jointId))
            return;

        do
        {
            _joints[jointId]!.ClearSolverCache();
        }
        while (_jointIdsByBody.TryGetPrevious(body, jointId, out jointId));
    }

    /// <summary>
    /// Registers a context-owned deterministic 3D joint.
    /// </summary>
    /// <param name="definition">Authored joint binding two registered bodies in this context.</param>
    /// <returns>New active joint owned by this service.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.ArgumentException">The bodies are identical, inactive, retiring or attached to another context, or the joint type, limits, motor or collision policy is incompatible.</exception>
    /// <exception cref="System.ArgumentNullException">A required body or local frame is missing.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive or a body registration is stale.</exception>
    /// <exception cref="System.OverflowException">The context has exhausted its joint IDs.</exception>
    public Joint3D RegisterJoint(in JointDefinition3D definition)
    {
        _context.ThrowIfDisposed();
        ValidateDefinition(definition);
        definition.BodyA.ThrowIfRuntimeRegistrationMissing();
        definition.BodyB.ThrowIfRuntimeRegistrationMissing();
        int id = PeakJointCount + 1;
        ConstraintJointCapacity.EnsureCanStore(ref _joints, id);
        var joint = CreateJoint(id, definition);
        PublishJoint(joint);
        return joint;
    }

    private Joint3D CreateJoint(int id, in JointDefinition3D definition)
    {
        JointFrame3D frameA = JointFrame3D.FromTransform(definition.LocalFrameA, nameof(definition.LocalFrameA));
        JointFrame3D frameB = JointFrame3D.FromTransform(definition.LocalFrameB, nameof(definition.LocalFrameB));
        return new Joint3D(this, id, definition, frameA, frameB);
    }

    private void PublishJoint(Joint3D joint)
    {
        int id = joint.Id;
        PeakJointCount = id;
        _joints[id] = joint;
        _jointIdsByBody.Add(joint.BodyA, joint.BodyB, id);
        RegisteredJointCount++;
        _enabledJointCount++;

        if (joint.CollisionPolicy == JointCollisionPolicy.SuppressLinked)
            _suppressedColliderPairs.Add(joint.BodyA.Collider.Id, joint.BodyB.Collider.Id);

        _context.Diagnostics.EmitJointRegistered(joint);
    }

    /// <summary>
    /// Removes a context-owned joint and releases its filter state.
    /// </summary>
    /// <param name="jointId">Context-local registration identifier.</param>
    /// <returns>True when an active registration was removed.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">Ragdoll-owned joints cannot be removed independently. Remove the owning ragdoll instead. The bound grid world is inactive.</exception>
    public bool RemoveJoint(int jointId)
    {
        _context.ThrowIfDisposed();
        if (!TryGetJoint(jointId, out Joint3D? joint))
            return false;

        ChronicleGuard.ThrowIfTrue(
            joint!.OwningRagdoll?.IsRegistered == true,
            nameof(jointId),
            "Ragdoll-owned joints cannot be removed independently. Remove the owning ragdoll instead.");
        return RemoveJointCore(joint);
    }

    private bool RemoveJointCore(Joint3D joint)
    {
        int jointId = joint.Id;
        _joints[jointId] = null;
        _jointIdsByBody.Remove(jointId);
        RegisteredJointCount--;
        if (joint.IsEnabled)
            _enabledJointCount--;
        joint.IsActive = false;
        joint.ClearSolverCache();
        if (joint.CollisionPolicy == JointCollisionPolicy.SuppressLinked)
            _suppressedColliderPairs.Remove(joint.BodyA.Collider.Id, joint.BodyB.Collider.Id);

        _context.Diagnostics.EmitJointRemoved(joint);
        return true;
    }

    /// <summary>
    /// Gets a registered joint by context-local ID.
    /// </summary>
    /// <param name="jointId">Context-local registration identifier.</param>
    /// <returns>The registered joint for the requested ID or index.</returns>
    public Joint3D GetJoint(int jointId)
    {
        if (!TryGetJoint(jointId, out Joint3D? joint))
            throw new ArgumentOutOfRangeException(nameof(jointId), "No active joint exists with the supplied ID.");

        return joint!;
    }

    /// <summary>
    /// Tries to get a registered joint by context-local ID.
    /// </summary>
    /// <param name="jointId">Context-local registration identifier.</param>
    /// <param name="joint">Joint participating in the operation.</param>
    /// <returns>True if the identifier resolves to an active registration. Use the output only on success.</returns>
    public bool TryGetJoint(int jointId, out Joint3D? joint)
    {
        if ((uint)jointId >= (uint)_joints.Length)
        {
            joint = null;
            return false;
        }

        joint = _joints[jointId];
        return joint != null && joint.IsActive;
    }

    /// <summary>
    /// Registers a ragdoll articulation and its owned joints.
    /// </summary>
    /// <param name="definition">Authored link and joint definitions identifying the bodies in this context.</param>
    /// <returns>Registered articulation with its context-owned joints.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <remarks>Register between fixed steps. The entire definition and initial activation are admitted before publication.</remarks>
    /// <exception cref="ArgumentException">A link, joint, collision policy or runtime shape is invalid.</exception>
    /// <exception cref="OverflowException">The required joint IDs, ragdoll ID or pair count exceed storage capacity.</exception>
    /// <exception cref="InvalidOperationException">The world is inactive, a step is open, a registration is stale or a host pose cannot be represented.</exception>
    public RagdollRuntime3D RegisterRagdoll(RagdollDefinition3D definition)
    {
        _context.ThrowIfDisposed();
        _context.ThrowIfFixedStepMutationNotAllowed();
        ValidateLinks(definition);
        for (int i = 0; i < definition.Joints.Length; i++)
            ValidateDefinition(ResolveJoint(definition, definition.Joints[i]));

        int id = checked(_nextRagdollId + 1);
        int lastJointId = ConstraintJointCapacity.LastId(PeakJointCount, definition.Joints.Length);
        ConstraintJointCapacity.EnsureCanStore(ref _joints, lastJointId);

        var links = new SolidBody[definition.Links.Length];
        bool startsActive = true;
        for (int i = 0; i < links.Length; i++)
        {
            links[i] = definition.Links[i].Body;
            startsActive &= !links[i].IsKinematic;
        }

        var joints = new Joint3D[definition.Joints.Length];
        bool collideAll = definition.SelfCollisionPolicy == RagdollSelfCollisionPolicy.CollideAllLinks;
        for (int i = 0; i < joints.Length; i++)
            joints[i] = CreateJoint(PeakJointCount + i + 1, ResolveJoint(definition, definition.Joints[i], collideAll));

        RagdollRuntime3D.PrepareActivation(links, startsActive);
        for (int i = 0; i < joints.Length; i++)
            PublishJoint(joints[i]);
        if (definition.SelfCollisionPolicy == RagdollSelfCollisionPolicy.SuppressAllLinks)
            AddAllRagdollPairSuppressions(links);

        var runtime = new RagdollRuntime3D(this, id, links, joints, definition.SelfCollisionPolicy, startsActive);
        _nextRagdollId = id;
        AppendRagdoll(runtime);
        _ragdollsById.Add(runtime.Id, runtime);
        for (int i = 0; i < links.Length; i++)
            _ragdollByBody.Add(links[i], runtime);
        for (int i = 0; i < joints.Length; i++)
            joints[i].OwningRagdoll = runtime;
        return runtime;
    }

    /// <summary>
    /// Removes a registered ragdoll and every joint and collision suppression it owns.
    /// </summary>
    /// <param name="ragdollId">Context-local registration identifier.</param>
    /// <returns>True when an active registration was removed.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public bool RemoveRagdoll(int ragdollId)
    {
        _context.ThrowIfDisposed();
        if (!_ragdollsById.TryGetValue(ragdollId, out RagdollRuntime3D? ragdoll))
            return false;

        RemoveRagdollCore(ragdoll);
        return true;
    }

    /// <summary>
    /// Updates a joint motor target while preserving the joint's authored motor gains and impulse cap.
    /// </summary>
    /// <param name="jointId">Context-local registration identifier.</param>
    /// <param name="targetLocalRotation">Desired relative orientation in joint-local axes.</param>
    /// <returns>True if the joint is active and its motor was updated. An unknown or inactive ID returns false.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public bool SetJointMotorTarget(int jointId, FixedQuaternion targetLocalRotation)
    {
        _context.ThrowIfDisposed();
        if (!TryGetJoint(jointId, out Joint3D? joint))
            return false;

        JointMotor3D current = joint!.Motor;
        joint.SetMotor(new JointMotor3D(
            targetLocalRotation,
            current.AngularDriveStrength,
            current.AngularDriveDamping,
            current.MaximumMotorImpulse));
        return true;
    }

    /// <summary>
    /// Disables a joint motor target and clears its cached solver impulses.
    /// </summary>
    /// <param name="jointId">Context-local registration identifier.</param>
    /// <returns>True if the joint is active and its motor was updated. An unknown or inactive ID returns false.</returns>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.InvalidOperationException">The bound grid world is inactive.</exception>
    public bool ClearJointMotorTarget(int jointId)
    {
        _context.ThrowIfDisposed();
        if (!TryGetJoint(jointId, out Joint3D? joint))
            return false;

        joint!.ClearMotor();
        return true;
    }

    /// <summary>
    /// Applies caller-owned motor payloads to every joint in a ragdoll runtime.
    /// </summary>
    /// <param name="ragdoll">Registered articulation owned by this service.</param>
    /// <param name="motors">One value per owned joint in runtime order. The service reads each value during the call.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="ragdoll"/> is null.</exception>
    /// <exception cref="System.ObjectDisposedException">The owning world context has been disposed.</exception>
    /// <exception cref="System.ArgumentException">The ragdoll belongs to another service or the motor count differs from its joint count. An enabled motor targets a fixed joint.</exception>
    /// <exception cref="System.InvalidOperationException">Removed ragdolls cannot mutate simulation state. The bound grid world is inactive.</exception>
    /// <remarks>
    /// Ownership, registration and motor count are checked before any joint changes. Motors are then validated and applied in joint order.
    /// Each successful update clears that joint’s solver cache and wakes its linked bodies. Earlier updates remain in effect if a later update throws.
    /// </remarks>
    public void SetRagdollPoseTargets(RagdollRuntime3D ragdoll, ReadOnlySpan<JointMotor3D> motors)
    {
        _context.ThrowIfDisposed();
        ChronicleGuard.ThrowIfNull(ragdoll, nameof(ragdoll));
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(ragdoll.Service, this),
            nameof(ragdoll),
            "Ragdoll targets must be applied through the owning constraint service.");
        ChronicleGuard.ThrowIfTrue(
            !ragdoll.IsRegistered,
            nameof(ragdoll),
            "Removed ragdolls cannot mutate simulation state.");
        ChronicleGuard.ThrowIfArgument(
            motors.Length != ragdoll.JointCount,
            nameof(motors),
            "Ragdoll pose target count must match the ragdoll joint count.");

        for (int i = 0; i < motors.Length; i++)
        {
            Joint3D joint = ragdoll.GetJoint(i);
            joint.SetMotor(motors[i]);
        }
    }

    /// <summary>
    /// Gets whether the supplied 3D colliders should be excluded because a registered articulation links them.
    /// </summary>
    /// <param name="colliderA">Collider at the corresponding endpoint of the potential link.</param>
    /// <param name="colliderB">Collider at the corresponding endpoint of the potential link.</param>
    /// <returns>True if both colliders belong to this context and a joint or ragdoll suppresses their contact.</returns>
    public bool ShouldExcludeLinkedCollision(LSCollider colliderA, LSCollider colliderB)
    {
        return colliderA != null && colliderB != null
            && _suppressedColliderPairs.Contains(colliderA.Id, colliderB.Id)
            && ReferenceEquals(colliderA.Context, _context)
            && ReferenceEquals(colliderB.Context, _context);
    }

    internal long LinkedCollisionReleaseVersion => _suppressedColliderPairs.ReleaseVersion;

    internal ulong LinkedCollisionProbeLimit => _suppressedColliderPairs.LookupProbeLimit;

    internal bool TryGetJointForSolver(int jointId, out Joint3D? joint)
    {
        if (!TryGetJoint(jointId, out joint))
            return false;

        if (!joint!.IsEnabled || !joint.HasSolverParticipant())
        {
            joint = null;
            return false;
        }

        return true;
    }

    internal void RemoveJointsForBody(SolidBody body)
    {
        if (_ragdollByBody.TryGetValue(body, out RagdollRuntime3D? ragdoll))
            RemoveRagdollCore(ragdoll);

        while (_jointIdsByBody.TryGetLast(body, out int jointId))
            RemoveJointCore(GetJoint(jointId));
    }

    internal void UpdateJointCollisionPolicy(
        Joint3D joint,
        JointCollisionPolicy oldPolicy,
        JointCollisionPolicy newPolicy)
    {
        if (!joint.IsActive || oldPolicy == newPolicy)
            return;

        if (oldPolicy == JointCollisionPolicy.SuppressLinked)
            _suppressedColliderPairs.Remove(joint.BodyA.Collider.Id, joint.BodyB.Collider.Id);
        if (newPolicy == JointCollisionPolicy.SuppressLinked)
            _suppressedColliderPairs.Add(joint.BodyA.Collider.Id, joint.BodyB.Collider.Id);
    }

    internal void UpdateJointEnabledState(
        Joint3D joint,
        bool oldEnabled,
        bool newEnabled)
    {
        if (!joint.IsActive || oldEnabled == newEnabled)
            return;

        _enabledJointCount += newEnabled ? 1 : -1;
    }

    internal void Reset(bool endSession)
    {
        RagdollRuntime3D? ragdoll = _firstRagdoll;
        while (ragdoll != null)
        {
            RagdollRuntime3D? next = ragdoll.NextRegistered;
            ragdoll.Invalidate();
            ragdoll = next;
        }

        for (int i = 1; i <= PeakJointCount && i < _joints.Length; i++)
        {
            Joint3D? joint = _joints[i];
            if (joint == null)
                continue;

            joint.IsActive = false;
            joint.ClearSolverCache();
            joint.OwningRagdoll = null;
            _joints[i] = null;
        }

        _suppressedColliderPairs.Clear();
        _jointIdsByBody.Clear();
        _ragdollByBody.Clear();
        _ragdollsById.Clear();
        _firstRagdoll = null;
        _lastRagdoll = null;
        if (endSession)
        {
            PeakJointCount = 0;
            _nextRagdollId = 0;
        }
        RegisteredJointCount = 0;
        _registeredRagdollCount = 0;
        _enabledJointCount = 0;
    }

    internal void ContributeReplayHash(
        ref ChronicleHashWriter writer,
        GravitasReplayHashMode mode)
    {
        writer.WriteSection("constraints.3d", 2);
        writer.WriteInt32(PeakJointCount);
        writer.WriteInt32(RegisteredJointCount);
        for (int jointId = 1; jointId <= PeakJointCount; jointId++)
        {
            bool hasJoint = TryGetJoint(jointId, out Joint3D? joint);
            writer.WriteBool(hasJoint);
            if (hasJoint)
                joint!.ContributeReplayHash(ref writer, mode);
        }

        // A removed articulation still advances the next public command target.
        writer.WriteInt32(_nextRagdollId);
        writer.WriteInt32(_registeredRagdollCount);
        for (RagdollRuntime3D? ragdoll = _firstRagdoll;
             ragdoll != null;
             ragdoll = ragdoll.NextRegistered)
        {
            writer.WriteInt32(ragdoll.Id);
            writer.WriteEnum(ragdoll.SelfCollisionPolicy);
            writer.WriteBool(ragdoll.IsActive);
            // Link membership and joint policies determine suppression. The
            // indices are host-visible and removal releases only owned joints.
            writer.WriteInt32(ragdoll.LinkCount);
            for (int i = 0; i < ragdoll.LinkCount; i++)
                writer.WriteInt32(ragdoll.GetLink(i).Collider.ReplayOrdinal);
            writer.WriteInt32(ragdoll.JointCount);
            for (int i = 0; i < ragdoll.JointCount; i++)
                writer.WriteInt32(ragdoll.GetJoint(i).Id);
        }
    }

    private void ValidateDefinition(in JointDefinition3D definition)
    {
        ChronicleGuard.ThrowIfNull(definition.BodyA, nameof(definition.BodyA));
        ChronicleGuard.ThrowIfNull(definition.BodyB, nameof(definition.BodyB));
        ChronicleGuard.ThrowIfNull(definition.LocalFrameA, nameof(definition.LocalFrameA));
        ChronicleGuard.ThrowIfNull(definition.LocalFrameB, nameof(definition.LocalFrameB));
        ChronicleGuard.ThrowIfArgument(
            ReferenceEquals(definition.BodyA, definition.BodyB),
            nameof(definition),
            "A joint cannot link a body to itself.");
        ChronicleGuard.ThrowIfArgument(
            !ReferenceEquals(definition.BodyA.Context, _context) || !ReferenceEquals(definition.BodyB.Context, _context),
            nameof(definition),
            "Both joint bodies must belong to this constraint service context.");
        ChronicleGuard.ThrowIfArgument(
            !definition.BodyA.Active || !definition.BodyB.Active
                || definition.BodyA.Collider.IsDeactivationInProgress || definition.BodyB.Collider.IsDeactivationInProgress,
            nameof(definition),
            "Joint bodies must be active before registration.");
        ChronicleGuard.ThrowIfArgument(
            !Joint3D.IsSupportedType(definition.Type),
            nameof(definition.Type),
            "Unsupported 3D joint type.");
        ChronicleGuard.ThrowIfArgument(
            definition.CollisionPolicy != JointCollisionPolicy.SuppressLinked
                && definition.CollisionPolicy != JointCollisionPolicy.Collide,
            nameof(definition.CollisionPolicy),
            "Unsupported joint collision policy.");
        definition.Limits.Validate();
        definition.Motor.Validate();
        Joint3D.ValidatePayload(definition.Type, definition.Limits, definition.Motor);
    }

    private void ValidateLinks(RagdollDefinition3D definition)
    {
        ChronicleGuard.ThrowIfNull(definition, nameof(definition));
        ChronicleGuard.ThrowIfNull(definition.Links, nameof(definition.Links));
        ChronicleGuard.ThrowIfNull(definition.Joints, nameof(definition.Joints));
        ChronicleGuard.ThrowIfArgument(definition.Links.Length == 0, nameof(definition.Links), "A ragdoll must contain at least one link.");
        _suppressedColliderPairs.ValidateRagdoll(definition.SelfCollisionPolicy, definition.Links.Length);

        for (int i = 0; i < definition.Links.Length; i++)
        {
            RagdollLinkDefinition3D link = definition.Links[i];
            ChronicleGuard.ThrowIfNull(link.Body, nameof(definition.Links));
            ChronicleGuard.ThrowIfNull(link.Collider, nameof(definition.Links));
            ChronicleGuard.ThrowIfArgument(
                !ReferenceEquals(link.Body.Context, _context),
                nameof(definition.Links),
                "All ragdoll links must belong to this context.");
            ChronicleGuard.ThrowIfArgument(
                !link.Body.Active || link.Body.Collider.IsDeactivationInProgress,
                nameof(definition.Links),
                "Ragdoll links must have active 3D colliders.");
            ChronicleGuard.ThrowIfArgument(
                !ReferenceEquals(link.Body.Collider, link.Collider),
                nameof(definition.Links),
                "Ragdoll link collider must match the link body's collider.");
            ChronicleGuard.ThrowIfArgument(
                _ragdollByBody.ContainsKey(link.Body),
                nameof(definition.Links),
                "A body cannot belong to more than one registered ragdoll.");

            for (int j = i + 1; j < definition.Links.Length; j++)
            {
                ChronicleGuard.ThrowIfArgument(
                    link.LinkId == definition.Links[j].LinkId,
                    nameof(definition.Links),
                    "Ragdoll link IDs must be unique.");
                ChronicleGuard.ThrowIfArgument(
                    ReferenceEquals(link.Body, definition.Links[j].Body),
                    nameof(definition.Links),
                    "Ragdoll bodies must be unique.");
            }
        }
    }

    private static JointDefinition3D ResolveJoint(
        RagdollDefinition3D definition, in RagdollJointDefinition3D joint, bool collideAll = false)
    {
        SolidBody bodyA = ResolveRagdollLink(definition.Links, joint.LinkAId);
        SolidBody bodyB = ResolveRagdollLink(definition.Links, joint.LinkBId);
        ChronicleGuard.ThrowIfArgument(
            joint.LinkAId == joint.LinkBId,
            nameof(definition.Joints),
            "A ragdoll joint cannot link a body to itself.");
        return new JointDefinition3D(
            bodyA,
            bodyB,
            joint.LocalFrameA,
            joint.LocalFrameB,
            joint.Type,
            joint.Limits,
            joint.Motor,
            collideAll ? JointCollisionPolicy.Collide : joint.CollisionPolicy);
    }

    private static SolidBody ResolveRagdollLink(RagdollLinkDefinition3D[] links, int linkId)
    {
        for (int i = 0; i < links.Length; i++)
        {
            if (links[i].LinkId == linkId)
                return links[i].Body;
        }

        throw new ArgumentException("Ragdoll joint references an unknown link ID.", nameof(linkId));
    }

    private void AddAllRagdollPairSuppressions(SolidBody[] links)
    {
        for (int i = 0; i < links.Length; i++)
        {
            for (int j = i + 1; j < links.Length; j++)
                _suppressedColliderPairs.Add(links[i].Collider.Id, links[j].Collider.Id);
        }
    }

    private void RemoveRagdollCore(RagdollRuntime3D ragdoll)
    {
        _ragdollsById.Remove(ragdoll.Id);
        for (int i = 0; i < ragdoll.LinkCount; i++)
            _ragdollByBody.Remove(ragdoll.GetLink(i));

        if (ragdoll.SelfCollisionPolicy == RagdollSelfCollisionPolicy.SuppressAllLinks)
        {
            for (int i = 0; i < ragdoll.LinkCount; i++)
            {
                for (int j = i + 1; j < ragdoll.LinkCount; j++)
                {
                    _suppressedColliderPairs.Remove(
                        ragdoll.GetLink(i).Collider.Id,
                        ragdoll.GetLink(j).Collider.Id);
                }
            }
        }

        UnlinkRagdoll(ragdoll);
        ragdoll.Invalidate();

        for (int i = 0; i < ragdoll.JointCount; i++)
        {
            Joint3D joint = ragdoll.GetJoint(i);
            joint.OwningRagdoll = null;
            RemoveJointCore(joint);
        }
    }

    private void AppendRagdoll(RagdollRuntime3D ragdoll)
    {
        ragdoll.PreviousRegistered = _lastRagdoll;
        if (_lastRagdoll == null)
            _firstRagdoll = ragdoll;
        else
            _lastRagdoll.NextRegistered = ragdoll;

        _lastRagdoll = ragdoll;
        _registeredRagdollCount++;
    }

    private void UnlinkRagdoll(RagdollRuntime3D ragdoll)
    {
        if (ragdoll.PreviousRegistered == null)
            _firstRagdoll = ragdoll.NextRegistered;
        else
            ragdoll.PreviousRegistered.NextRegistered = ragdoll.NextRegistered;

        if (ragdoll.NextRegistered == null)
            _lastRagdoll = ragdoll.PreviousRegistered;
        else
            ragdoll.NextRegistered.PreviousRegistered = ragdoll.PreviousRegistered;

        _registeredRagdollCount--;
    }
}
