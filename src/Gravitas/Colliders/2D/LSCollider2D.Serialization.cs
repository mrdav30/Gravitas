//=======================================================================
// LSCollider2D.Serialization.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using Chronicler;
using FixedMathSharp;
using Gravitas.Materials;
using Gravitas.Support;

namespace Gravitas.Colliders;

/// <content>Records planar collider state and refreshes geometry and partition membership after loading.</content>
public abstract partial class LSCollider2D
{
    /// <inheritdoc/>
    /// <exception cref="System.ArgumentException">2D mixed half-thickness override must be greater than zero.</exception>
    public void RecordData(IChronicler chronicler)
    {
        if (chronicler.Mode == SerializationMode.Loading)
            _context?.ThrowIfDispatchingColliderAttachments();
        RecordValues.Look(chronicler, ref _isActive, "Active", true);
        RecordValues.Look(chronicler, ref _isTrigger, "IsTrigger", false);
        RecordValues.Look(chronicler, ref _layer, "Layer", new());
        RecordValues.Look(chronicler, ref _ignoredCollisionLayers, "IgnoredCollisionLayers", PhysicsLayerMask.None);
        RecordValues.Look(chronicler, ref _material, "Material", PhysicsMaterial.Default);
        RecordValues.Look(chronicler, ref _localOffset, "LocalOffset", Vector2d.Zero);
        RecordValues.Look(chronicler, ref _mixedHalfThicknessOverride, "MixedHalfThicknessOverride");
        RecordShapeData(chronicler);

        if (chronicler.Mode == SerializationMode.Loading)
        {
            ChronicleGuard.ThrowIfArgument(_mixedHalfThicknessOverride <= Fixed64.Zero,
                nameof(MixedHalfThicknessOverride), "2D mixed half-thickness override must be greater than zero.");
            ThrowIfLoadedTriggerHasBody(nameof(IsTrigger));
            ApplyLoadedState();
        }
    }

    /// <summary>Records derived authored shape data.</summary>
    /// <param name="chronicler">Active recording pass. A reading pass populates the existing instance.</param>
    protected virtual void RecordShapeData(IChronicler chronicler) { }

    private void ThrowIfLoadedTriggerHasBody(string operation)
    {
        ChronicleGuard.ThrowIfArgument(
            _isTrigger && _body != null,
            operation,
            "Loaded 2D trigger state is invalid for a collider attached to a SolidBody2D.");
    }

    private void ApplyLoadedState()
    {
        // The record populates the field directly. Refresh inherited part
        // materials without waking the restored body through its setter.
        OnMaterialChanged();
        _runtimeShapeState.MarkDirty();
        if (_context == null)
            return;

        RebuildRuntimeShapeState();

        if (_id < 0)
            return;

        if (!_isActive)
        {
            if (IsPartitioned)
                _context.Collisions2D.ClearPartitionedCollider(this, force: true);
            MarkUnpartitioned();
            ClearPartitionCoordinates();

            if (IsMixedPartitioned)
                _context.MixedCollisions.ClearPartitioned2DCollider(this, force: true);
            MarkMixedUnpartitioned();
            ClearMixedPartitionCoordinates();
            return;
        }

        _context.Collisions2D.RefreshColliderPartition(this);
        if (_context.Settings.RuntimeMode.RunsMixedContacts())
            _context.MixedCollisions.Refresh2DColliderPartition(this);
    }
}
