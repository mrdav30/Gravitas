//=======================================================================
// GravitasForceDeltaDiagnosticView.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using FixedMathSharp;
using Gravitas.Colliders;

namespace Gravitas.Diagnostics;

/// <summary>
/// Typed read-only view over a force-delta diagnostic event.
/// </summary>
public readonly struct GravitasForceDeltaDiagnosticView
{
    internal GravitasForceDeltaDiagnosticView(GravitasDiagnosticEvent diagnosticEvent) => Event = diagnosticEvent;

    /// <summary>Gets the underlying diagnostic event.</summary>
    /// <value>A copy of the captured payload. Its values remain available after the diagnostic sink clears its buffers.</value>
    public GravitasDiagnosticEvent Event { get; }

    /// <summary>Gets the simulation frame in which the force was captured.</summary>
    public long Frame => Event.Frame;

    /// <summary>Gets the event's sequence within its capture buffer.</summary>
    public int Sequence => Event.Sequence;

    /// <summary>Gets the context-local body identifier.</summary>
    public int BodyId => Event.BodyId;

    /// <summary>Gets the body's context-local collider identifier.</summary>
    public int ColliderId => Event.ColliderAId;

    /// <summary>Gets the body's collider type.</summary>
    public ColliderType ColliderType => Event.ColliderAType;

    /// <summary>Gets the applied force.</summary>
    public Vector3d Force => Event.Vector;

    /// <summary>Gets the resulting acceleration delta.</summary>
    public Vector3d AccelerationDelta => Event.PointA;

    /// <summary>Gets the magnitude of the applied force.</summary>
    public Fixed64 ForceMagnitude => Event.ScalarA;
}
