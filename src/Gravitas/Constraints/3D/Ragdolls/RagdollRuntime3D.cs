//=======================================================================
// RagdollRuntime3D.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System.Runtime.CompilerServices;
using Chronicler;

namespace Gravitas.Constraints;

/// <summary>
/// Runtime handle for a context-owned 3D ragdoll articulation.
/// </summary>
public sealed class RagdollRuntime3D : IRecordable
{
    private readonly GravitasConstraint3DService _service;
    private readonly SolidBody[] _links;
    private readonly Joint3D[] _joints;
    private bool _isActive;

    internal RagdollRuntime3D(
        GravitasConstraint3DService service,
        int id,
        SolidBody[] links,
        Joint3D[] joints,
        RagdollSelfCollisionPolicy selfCollisionPolicy,
        bool startsActive)
    {
        _service = service;
        Id = id;
        _links = links;
        _joints = joints;
        SelfCollisionPolicy = selfCollisionPolicy;
        IsRegistered = true;
        CommitActivation(startsActive);
    }

    internal GravitasConstraint3DService Service => _service;

    internal RagdollRuntime3D? PreviousRegistered { get; set; }

    internal RagdollRuntime3D? NextRegistered { get; set; }

    /// <summary>
    /// Gets this context-local ragdoll ID.
    /// </summary>
    public int Id { get; }

    /// <summary>
    /// Gets ragdoll-internal collision filtering behavior.
    /// </summary>
    public RagdollSelfCollisionPolicy SelfCollisionPolicy { get; }

    /// <summary>
    /// Gets whether this articulation remains registered with its owning constraint service.
    /// </summary>
    public bool IsRegistered { get; private set; }

    /// <summary>
    /// Gets whether the ragdoll links are currently dynamic.
    /// </summary>
    public bool IsActive => _isActive;

    /// <summary>
    /// Gets the number of links in this ragdoll.
    /// </summary>
    public int LinkCount => _links.Length;

    /// <summary>
    /// Gets the number of joints in this ragdoll.
    /// </summary>
    public int JointCount => _joints.Length;

    /// <summary>
    /// Gets a ragdoll link by runtime index.
    /// </summary>
    /// <param name="index">Zero-based index into the runtime links.</param>
    /// <returns>Body associated with the indexed runtime link.</returns>
    public SolidBody GetLink(int index) => _links[index];

    /// <summary>
    /// Gets a ragdoll joint by runtime index.
    /// </summary>
    /// <param name="index">Zero-based index into the runtime joints.</param>
    /// <returns>The registered joint for the requested ID or index.</returns>
    public Joint3D GetJoint(int index) => _joints[index];

    /// <summary>
    /// Switches all links to dynamic simulation and enables ragdoll joints.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void ActivateDynamic() => ApplyActivationState(isActive: true);

    /// <summary>
    /// Switches all links to kinematic host control and disables ragdoll joints.
    /// </summary>
    [MethodImpl(MethodImplOptions.AggressiveInlining)]
    public void DeactivateToKinematic() => ApplyActivationState(isActive: false);

    /// <summary>
    /// Records the activation flag without changing link motion, sleep or joint enablement.
    /// </summary>
    /// <param name="chronicler">Active recording pass. A reading pass populates the existing instance.</param>
    /// <remarks>Restore body and joint records before the ragdoll flag.</remarks>
    /// <exception cref="System.InvalidOperationException">The ragdoll was removed or link roles disagree with the saved flag.</exception>
    public void RecordData(IChronicler chronicler)
    {
        ChronicleGuard.ThrowIfTrue(
            !IsRegistered,
            nameof(RagdollRuntime3D),
            "Removed ragdolls cannot participate in serialization.");
        bool isActive = _isActive;
        RecordValues.Look(chronicler, ref isActive, "IsActive", false);

        var expected = isActive ? PhysicsMobilityType.Dynamic : PhysicsMobilityType.Kinematic;
        foreach (var link in _links)
            ChronicleGuard.ThrowIfTrue(
                link.MotionType != expected,
                nameof(IsActive),
                "Ragdoll activation must agree with the motion type of every link.");

        if (chronicler.Mode == SerializationMode.Loading)
            _isActive = isActive;
    }

    internal static void PrepareActivation(SolidBody[] links, bool isActive)
    {
        var target = isActive ? PhysicsMobilityType.Dynamic : PhysicsMobilityType.Kinematic;
        foreach (var link in links)
            link.PrepareMotionTypeTransition(target);

        if (isActive)
            return;

        using var poses = links[0].Context.RagdollPoses;
        for (int i = 0; i < links.Length; i++)
        {
            var link = links[i];
            poses.Add(i, link.PositionTransform, link.Position3d, link.Rotation, !link.IsKinematic);
        }
        foreach (var pose in poses.Prepare())
            if (pose.NeedsProjectedValidation)
                links[pose.Index].Collider.ValidateProjectedPose(pose.Preview);
        // First live write. All fallible admission must finish before this point.
        poses.Publish();
    }

    private void ApplyActivationState(bool isActive)
    {
        ChronicleGuard.ThrowIfTrue(
            !IsRegistered,
            nameof(RagdollRuntime3D),
            "Removed ragdolls cannot mutate simulation state.");

        PrepareActivation(_links, isActive);
        CommitActivation(isActive);
        _links[0].Context.Diagnostics.EmitRagdollActivated(Id, LinkCount, JointCount, isActive);
    }

    private void CommitActivation(bool isActive)
    {
        var targetMotionType = isActive ? PhysicsMobilityType.Dynamic : PhysicsMobilityType.Kinematic;
        for (int i = 0; i < _links.Length; i++)
        {
            if (_links[i].MotionType != targetMotionType)
                _links[i].CommitMotionTypeTransition(targetMotionType);

            if (isActive)
                _links[i].Wake();
        }

        for (int i = 0; i < _joints.Length; i++)
            _joints[i].IsEnabled = isActive;

        _isActive = isActive;
    }

    internal void Invalidate()
    {
        IsRegistered = false;
        _isActive = false;
        PreviousRegistered = null;
        NextRegistered = null;
    }
}
