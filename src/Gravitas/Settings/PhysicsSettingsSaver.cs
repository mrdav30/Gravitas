//=======================================================================
// PhysicsSettingsSaver.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Text.Json.Serialization;
using Chronicler;
using FixedMathSharp;
using Gravitas.Support;
using MemoryPack;

namespace Gravitas;

/// <summary>
/// Serializes optional physics settings and applies them to an explicit world context.
/// </summary>
[Serializable]
[MemoryPackable]
public sealed partial class PhysicsSettingsSaver : DefaultSaver
{
    /// <summary>
    /// Optional fixed-step frame rate in simulation frames per second.
    /// </summary>
    [JsonInclude]
    public int? FrameRate;

    /// <summary>
    /// Optional square layer-to-layer collision matrix.
    /// </summary>
    [JsonInclude]
    public MatrixRow[]? CollisionMatrix;

    /// <summary>
    /// Optional include-mask bits for ground and support checks.
    /// </summary>
    [JsonInclude]
    public int? GroundCheckLayerMaskBits;

    /// <summary>
    /// Optional default continuous-collision mode.
    /// </summary>
    [JsonInclude]
    public ContinuousCollisionMode? DefaultContinuousCollisionMode;

    /// <summary>
    /// Optional maximum same-frame continuous-collision time-of-impact iterations.
    /// </summary>
    [JsonInclude]
    public int? ContinuousCollisionMaxToiIterations;

    /// <summary>
    /// Optional discrete 3D constraint-island solver iteration count.
    /// </summary>
    [JsonInclude]
    public int? DiscreteSolverIterations;

    /// <summary>
    /// Optional closing-speed threshold below which restitution is disabled.
    /// </summary>
    [JsonInclude]
    public Fixed64? RestitutionVelocityThreshold;

    /// <summary>
    /// Optional number of frames an empty partition remains retained for reuse.
    /// </summary>
    [JsonInclude]
    public int? RetainedPartitionTimeToKillFrames;

    /// <summary>
    /// Optional maximum retained partitions checked per retirement sweep.
    /// </summary>
    [JsonInclude]
    public int? RetainedPartitionRetirementSweepBudget;

    /// <summary>
    /// Optional dimensional runtime mode.
    /// </summary>
    [JsonInclude]
    public PhysicsRuntimeMode? RuntimeMode;

    /// <summary>
    /// Optional Y-axis half-thickness for 2D colliders embedded in mixed queries and contacts.
    /// </summary>
    [JsonInclude]
    public Fixed64? Mixed2DHalfThickness;

    /// <summary>
    /// Optional pooling policy. Earlier records omit it and use the enabled default.
    /// </summary>
    [JsonInclude]
    public bool? PoolingEnabled;

    [NonSerialized]
    [MemoryPackIgnore]
    private GravitasWorldContext? _context;

    /// <summary>
    /// Binds the context used by the inherited early-apply phase.
    /// </summary>
    /// <param name="context">Context retained for subsequent early-apply operations.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    public void BindContext(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        _context = context;
    }

    /// <summary>
    /// Creates and applies these settings to the specified context.
    /// </summary>
    /// <param name="context">Context to receive the restored settings.</param>
    /// <exception cref="System.ArgumentNullException"><paramref name="context"/> is null.</exception>
    /// <exception cref="System.InvalidOperationException">A saved collision matrix row is null or has a different length from the number of rows.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">A saved frame rate or integer setting is outside its accepted range.</exception>
    /// <remarks>Applies a newly constructed settings object to the supplied context. Use BindContext to select a target for subsequent early-apply calls.</remarks>
    /// <exception cref="System.ArgumentException">A saved mode, restitution threshold or mixed half-thickness is invalid.</exception>
    public void ApplyTo(GravitasWorldContext context)
    {
        ChronicleGuard.ThrowIfNull(context, nameof(context));
        context.ApplySettings(CreateSettings());
    }

    /// <summary>
    /// Creates validated physics settings, using defaults for omitted values.
    /// </summary>
    /// <returns>A new settings object populated from the saved fields and their restore defaults.</returns>
    /// <exception cref="System.InvalidOperationException">A saved collision matrix row is null or has a different length from the number of rows.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">A saved frame rate or integer setting is outside its accepted range.</exception>
    /// <remarks>A null or empty saved matrix selects the registered-layer default. A supplied square matrix is copied into new settings storage.</remarks>
    /// <exception cref="System.ArgumentException">A saved mode, restitution threshold or mixed half-thickness is invalid.</exception>
    public PhysicsSettings CreateSettings()
    {
        var settings = new PhysicsSettings(
            FrameRate,
            CreateCollisionMatrix(),
            GroundCheckLayerMaskBits.HasValue
                ? new PhysicsLayerMask(GroundCheckLayerMaskBits.Value)
                : null);

        if (DefaultContinuousCollisionMode.HasValue)
            settings.DefaultContinuousCollisionMode = DefaultContinuousCollisionMode.Value;
        if (ContinuousCollisionMaxToiIterations.HasValue)
            settings.ContinuousCollisionMaxToiIterations = ContinuousCollisionMaxToiIterations.Value;
        if (DiscreteSolverIterations.HasValue)
            settings.DiscreteSolverIterations = DiscreteSolverIterations.Value;
        if (RestitutionVelocityThreshold.HasValue)
            settings.RestitutionVelocityThreshold = RestitutionVelocityThreshold.Value;
        if (RetainedPartitionTimeToKillFrames.HasValue)
            settings.RetainedPartitionTimeToKillFrames = RetainedPartitionTimeToKillFrames.Value;
        if (RetainedPartitionRetirementSweepBudget.HasValue)
            settings.RetainedPartitionRetirementSweepBudget = RetainedPartitionRetirementSweepBudget.Value;
        if (RuntimeMode.HasValue)
            settings.RuntimeMode = RuntimeMode.Value;
        if (Mixed2DHalfThickness.HasValue)
            settings.Mixed2DHalfThickness = Mixed2DHalfThickness.Value;

        if (PoolingEnabled.HasValue)
            settings.PoolingEnabled = PoolingEnabled.Value;

        return settings;
    }

    /// <summary>
    /// Applies these settings to the context bound by <see cref="BindContext"/>.
    /// </summary>
    /// <exception cref="System.InvalidOperationException">No context has been bound, or a restored settings invariant prevents application. BindContext supplies the target for this phase.</exception>
    protected override void OnEarlyApply()
    {
        ChronicleGuard.ThrowIfTrue(
            _context == null,
            nameof(PhysicsSettingsSaver),
            "PhysicsSettingsSaver requires an explicit GravitasWorldContext. Call BindContext or ApplyTo before applying.");

        ApplyTo(_context!);
    }

    private bool[,]? CreateCollisionMatrix()
    {
        int numberOfLayers = CollisionMatrix?.Length ?? 0;
        if (CollisionMatrix == null || numberOfLayers == 0)
            return null;

        bool[,] matrix = new bool[numberOfLayers, numberOfLayers];
        for (int i = 0; i < numberOfLayers; ++i)
        {
            bool[] row = CollisionMatrix[i].row;
            ChronicleGuard.ThrowIfTrue(
                row == null || row.Length != numberOfLayers,
                nameof(CollisionMatrix),
                "Physics settings collision matrix rows must be square.");

            for (int j = 0; j < numberOfLayers; ++j)
                matrix[i, j] = row[j];
        }

        return matrix;
    }
}
