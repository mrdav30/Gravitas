//=======================================================================
// GravitasWorldContext.MotionChanges.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using SwiftCollections;

namespace Gravitas;

/// <content>Publishes motion changes made by callbacks before subsequent CCD searches.</content>
public sealed partial class GravitasWorldContext
{
    private bool _capturingMotionChanges;
    private SolidBody? _movementSource;
    private SwiftPackedSet<SolidBody>? _changedSpatialMotion;
    private SwiftPackedSet<SolidBody2D>? _changedPlanarMotion;

    // A ground probe can edit a later body before its first preparation.
    // That body will capture the edit itself. Revising it again could read
    // a different kinematic destination after it has been captured.
    private bool TracksMotion(SolidBody body) =>
        _capturingMotionChanges && (_movementSource != null || body.HasPreparedContinuousMotion);

    private bool TracksMotion(SolidBody2D body) =>
        _capturingMotionChanges && (_movementSource != null || body.HasPreparedContinuousMotion);

    // A reset can replace the future, but it cannot erase a completed
    // approach or give a pending receiver a second full step.
    internal bool RetainMotionOnReset(SolidBody body) =>
        TracksMotion(body)
        && (_movementSource == body || body.HasContinuousCollisionApproach || Physics.HasProcessedMotion(body));

    internal bool RetainMotionOnReset(SolidBody2D body) =>
        TracksMotion(body) && (body.HasContinuousCollisionApproach || Physics2D.HasProcessedMotion(body));

    internal void RecordMotionChange(SolidBody body)
    {
        if (TracksMotion(body) && _movementSource != body)
            (_changedSpatialMotion ??= new()).Add(body);
    }

    internal void RecordMotionChange(SolidBody2D body)
    {
        if (TracksMotion(body))
            (_changedPlanarMotion ??= new()).Add(body);
    }

    internal void NotifyMovement(SolidBody source, Action callback)
    {
        using var changes = CaptureMotionChanges(source);
        callback();
        changes.Publish();
    }

    // A nested notification shares the outer edit set, including when the
    // caller catches its exception. Only the owner may publish or clear it.
    internal MotionChanges CaptureMotionChanges(SolidBody? source = null)
    {
        if (_capturingMotionChanges)
            return default;

        _capturingMotionChanges = true;
        _movementSource = source;
        return new MotionChanges(this);
    }

    internal readonly struct MotionChanges : IDisposable
    {
        private readonly GravitasWorldContext? _owner;

        internal MotionChanges(GravitasWorldContext owner) => _owner = owner;

        internal void Publish()
        {
            if (_owner == null)
                return;

            if (_owner._changedSpatialMotion != null)
            {
                foreach (var body in _owner._changedSpatialMotion.AsReadOnlySpan())
                    _owner.Physics.RefreshChangedMotion(body);
            }

            if (_owner._changedPlanarMotion != null)
            {
                foreach (var body in _owner._changedPlanarMotion.AsReadOnlySpan())
                    _owner.Physics2D.RefreshChangedMotion(body);
            }
        }

        public void Dispose()
        {
            if (_owner == null)
                return;

            _owner._capturingMotionChanges = false;
            _owner._movementSource = null;
            _owner._changedSpatialMotion?.Clear();
            _owner._changedPlanarMotion?.Clear();
        }
    }
}
