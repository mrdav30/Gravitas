//=======================================================================
// PhysicsSettings.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using FixedMathSharp;
using Gravitas.Support;
using SwiftCollections;

namespace Gravitas;

/// <summary>
/// Stores context-local configuration for deterministic physics simulation.
/// </summary>
/// <content>Owns validated settings, their context binding and registered-layer defaults.</content>
public sealed partial class PhysicsSettings
{
    internal GravitasWorldContext? Owner;

    /// <summary>
    /// Default fixed-step frame rate in simulation frames per second.
    /// </summary>
    public const int DefaultFrameRate = 32;

    /// <summary>
    /// Maximum supported fixed-step frame rate.
    /// </summary>
    /// <remarks>
    /// Higher values quantize <see cref="GravitasWorldContext.DeltaTime"/> at or below
    /// <see cref="Fixed64.Epsilon"/>, which would make integration and CCD degeneracy
    /// checks disagree about whether a step has meaningful duration.
    /// </remarks>
    public const int MaxResolvableFrameRate = (int)(FixedMath.ONE_L / (FixedMath.DEFAULT_TOLERANCE_L + 1));

    /// <summary>
    /// Maximum number of physics layers represented by a layer mask.
    /// </summary>
    public const int MaxLayers = 32;

    /// <summary>
    /// Default number of frames an empty partition remains retained for reuse.
    /// </summary>
    public const int DefaultRetainedPartitionTimeToKillFrames = DefaultFrameRate * 10;

    /// <summary>
    /// Default maximum number of retained partitions checked per retirement sweep.
    /// </summary>
    public const int DefaultRetainedPartitionRetirementSweepBudget = 64;

    /// <summary>
    /// Default maximum same-frame time-of-impact iterations for continuous collision.
    /// </summary>
    public const int DefaultContinuousCollisionMaxToiIterations = 4;

    /// <summary>
    /// Default projected-impulse iteration count for discrete 3D constraint islands.
    /// </summary>
    public const int DefaultDiscreteSolverIterations = 6;

    /// <summary>
    /// Default closing-speed threshold below which restitution is disabled.
    /// </summary>
    public static readonly Fixed64 DefaultRestitutionVelocityThreshold = (Fixed64)0.25f;

    /// <summary>
    /// Default Y-axis half-thickness for 2D colliders embedded in mixed queries and contacts.
    /// </summary>
    public static readonly Fixed64 DefaultMixed2DHalfThickness = Fixed64.Half;

    /// <summary>
    /// Default include mask used for ground and support checks.
    /// </summary>
    public static readonly PhysicsLayerMask DefaultGroundCheckLayerMask = PhysicsLayerMask.FromLayer(new PhysicsLayer(0));

    /// <summary>
    /// Gets the fixed-step frame rate in simulation frames per second.
    /// </summary>
    /// <value>Fixed steps per second. The default is 32.</value>
    public int FrameRate { get; internal set; }

    private readonly bool[,] _collisionMatrix;

    /// <summary>
    /// Gets the layer-to-layer physical collision enablement matrix.
    /// </summary>
    /// <value>Live settings-owned reference to the supplied or generated matrix. Editing an element changes layer filtering.</value>
    public bool[,] CollisionMatrix => _collisionMatrix;

    // A retained winner staying valid does not rule out another support
    // becoming eligible. The source row is live and can change in place.
    internal int GroundLayerBits(PhysicsLayer source) =>
        GroundCheckLayerMask.Bits & unchecked((int)GetCollisionLayerMask(source, default, true, false));

    // Raw matrix edits have no setter notification. Retained joined contacts
    // need the exact eligible-layer bits, including enabled out-of-table layers.
    internal ulong GetCollisionLayerMask(PhysicsLayer row, PhysicsLayer column,
        bool watchRow, bool watchColumn)
    {
        ulong mask = 0;
        int rows = _collisionMatrix.GetLength(0), columns = _collisionMatrix.GetLength(1);
        // CLR rectangular arrays are contiguous in row-major order. Read the
        // same cells with one-dimensional bounds checks; empty tables enable all layers.
        ReadOnlySpan<bool> cells = _collisionMatrix.Length == 0 ? default
            : MemoryMarshal.CreateReadOnlySpan(ref _collisionMatrix[0, 0], _collisionMatrix.Length);
        if (watchRow)
        {
            uint enabled = uint.MaxValue;
            if (row.Index < rows)
            {
                ReadOnlySpan<bool> values = cells.Slice(row.Index * columns, Math.Min(columns, MaxLayers));
                for (int layer = 0; layer < values.Length; layer++)
                    if (!values[layer]) enabled &= ~(1u << layer);
            }
            mask = enabled;
        }
        if (watchColumn)
        {
            uint enabled = uint.MaxValue;
            if (column.Index < columns)
                for (int layer = 0; layer < Math.Min(rows, MaxLayers); layer++)
                    if (!cells[layer * columns + column.Index]) enabled &= ~(1u << layer);
            mask |= (ulong)enabled << MaxLayers;
        }
        return mask;
    }

    /// <summary>
    /// Gets or sets whether reusable runtime collision objects are pooled.
    /// </summary>
    /// <value>Initially true.</value>
    public bool PoolingEnabled { get; set; } = true;

    /// <summary>
    /// Gets or sets the include mask used for ground and support checks.
    /// </summary>
    /// <value>The default mask includes only layer zero.</value>
    public PhysicsLayerMask GroundCheckLayerMask { get; set; }

    private int _retainedPartitionTimeToKillFrames = DefaultRetainedPartitionTimeToKillFrames;
    private int _retainedPartitionRetirementSweepBudget = DefaultRetainedPartitionRetirementSweepBudget;
    private ContinuousCollisionMode _defaultContinuousCollisionMode = ContinuousCollisionMode.Discrete;
    private int _continuousCollisionMaxToiIterations = DefaultContinuousCollisionMaxToiIterations;
    private int _discreteSolverIterations = DefaultDiscreteSolverIterations;
    private Fixed64 _restitutionVelocityThreshold = DefaultRestitutionVelocityThreshold;
    private PhysicsRuntimeMode _runtimeMode = PhysicsRuntimeMode.ThreeD;
    private Fixed64 _mixed2DHalfThickness = DefaultMixed2DHalfThickness;

    /// <summary>
    /// Gets or sets how many simulation frames an empty scan-cell partition should stay attached for fast reuse.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The assigned value is negative.</exception>
    /// <value>Nonnegative frame count. Zero allows retirement on the next sweep.</value>
    public int RetainedPartitionTimeToKillFrames
    {
        get => _retainedPartitionTimeToKillFrames;
        set
        {
            ChronicleGuard.ThrowIfNegative(value, nameof(value));
            _retainedPartitionTimeToKillFrames = value;
        }
    }

    /// <summary>
    /// Gets or sets the maximum retained partitions checked for retirement during one collision distribution step.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The assigned value is negative.</exception>
    /// <value>Nonnegative number of partitions. Zero disables sweeps.</value>
    public int RetainedPartitionRetirementSweepBudget
    {
        get => _retainedPartitionRetirementSweepBudget;
        set
        {
            ChronicleGuard.ThrowIfNegative(value, nameof(value));
            _retainedPartitionRetirementSweepBudget = value;
        }
    }

    /// <summary>
    /// Gets or sets the default tunneling policy used by bodies configured to inherit from the context.
    /// A context default of <see cref="ContinuousCollisionMode.Inherit"/> resolves to
    /// <see cref="ContinuousCollisionMode.Discrete"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">The value is not a declared continuous-collision mode.</exception>
    public ContinuousCollisionMode DefaultContinuousCollisionMode
    {
        get => _defaultContinuousCollisionMode;
        [MethodImpl(MethodImplOptions.AggressiveInlining)]
        set
        {
            value.ThrowIfInvalid(nameof(value));
            _defaultContinuousCollisionMode = value;
        }
    }

    /// <summary>
    /// Gets or sets the maximum same-frame continuous-collision TOI iterations one body or handoff queue may consume.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The assigned value must be positive.</exception>
    /// <value>Positive maximum per fixed frame, initially four.</value>
    /// <remarks>
    /// The context reads this limit at the start of Simulate, or at LateSimulate when run alone.
    /// Changes during the step apply to the next step. Both gives each native queue this budget.
    /// Mixed shares it across the two queues.
    /// </remarks>
    public int ContinuousCollisionMaxToiIterations
    {
        get => _continuousCollisionMaxToiIterations;
        set
        {
            ChronicleGuard.ThrowIfNegativeOrZero(value, nameof(value));
            _continuousCollisionMaxToiIterations = value;
        }
    }

    /// <summary>
    /// Gets or sets the bounded projected-impulse iteration count used for 3D discrete
    /// contact and joint constraint islands. Multipoint 3D pairs use this budget
    /// even when alone; a single contact row uses the direct one-pass path.
    /// </summary>
    /// <exception cref="System.ArgumentOutOfRangeException">The assigned value must be positive.</exception>
    /// <value>Positive iteration count, initially six.</value>
    public int DiscreteSolverIterations
    {
        get => _discreteSolverIterations;
        set
        {
            ChronicleGuard.ThrowIfNegativeOrZero(value, nameof(value));
            _discreteSolverIterations = value;
        }
    }

    /// <summary>
    /// Gets or sets the closing speed at or below which contact response uses zero restitution.
    /// </summary>
    /// <exception cref="System.ArgumentException">Restitution velocity threshold cannot be negative.</exception>
    public Fixed64 RestitutionVelocityThreshold
    {
        get => _restitutionVelocityThreshold;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value < Fixed64.Zero,
                nameof(value),
                "Restitution velocity threshold cannot be negative.");
            _restitutionVelocityThreshold = value;
        }
    }

    /// <summary>
    /// Gets or sets the default half-thickness used when pure 2D colliders are embedded into mixed 2D/3D contacts.
    /// </summary>
    /// <value>Positive distance in world units on either side of the embedded center plane. The default is one half.</value>
    /// <exception cref="System.ArgumentException">The new value is invalid or the resulting mixed slabs exceed the supported geometry reach.</exception>
    /// <exception cref="System.InvalidOperationException">A bound context is inside a fixed step when a different value is requested.</exception>
    public Fixed64 Mixed2DHalfThickness
    {
        get => _mixed2DHalfThickness;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                value <= Fixed64.Zero,
                nameof(value),
                "Mixed 2D half-thickness must be greater than zero.");
            if (_mixed2DHalfThickness == value)
                return;
            Owner?.ValidateMixedGeometry(_runtimeMode, value);
            _mixed2DHalfThickness = value;
        }
    }

    /// <summary>
    /// Gets or sets which dimensional physics service this context should advance.
    /// </summary>
    /// <value>TwoD, ThreeD, Both, or Mixed. Both steps the pure services independently. Mixed also enables cross-dimensional contacts.</value>
    /// <remarks>Change bound settings between steps. Leaving Mixed commits the new mode before delivering
    /// ordered exits. Observer exceptions do not roll back the transition.</remarks>
    /// <exception cref="System.ArgumentException">The new value is invalid or the resulting mixed slabs exceed the supported geometry reach.</exception>
    /// <exception cref="System.InvalidOperationException">A bound context is inside a fixed step when a different value is requested.</exception>
    public PhysicsRuntimeMode RuntimeMode
    {
        get => _runtimeMode;
        set
        {
            ChronicleGuard.ThrowIfArgument(
                !value.IsValid(),
                nameof(value),
                "Physics runtime mode must be TwoD, ThreeD, Both, or Mixed.");
            if (_runtimeMode == value)
                return;
            if (Owner == null)
                _runtimeMode = value;
            else
                Owner.ApplyRuntimeMode(value);
        }
    }

    /// <summary>
    /// Creates physics settings, using registered-layer defaults for omitted values.
    /// </summary>
    /// <param name="frameRate">Fixed steps per second, from 1 through MaxResolvableFrameRate. Null selects DefaultFrameRate.</param>
    /// <param name="collisionMatrix">Layer-pair matrix retained by reference. Null builds a matrix from the currently registered names.</param>
    /// <param name="groundCheckLayerMask">Included support layers, or null to use the default grounding mask.</param>
    /// <exception cref="System.ArgumentOutOfRangeException">The specified rate is outside the supported range of 1 through PhysicsSettings.MaxResolvableFrameRate.</exception>
    public PhysicsSettings(
        int? frameRate,
        bool[,]? collisionMatrix,
        PhysicsLayerMask? groundCheckLayerMask = null)
    {
        SetFrameRate(frameRate ?? DefaultFrameRate);
        _collisionMatrix = collisionMatrix ?? GetRegisteredCollisionMatrix();
        GroundCheckLayerMask = groundCheckLayerMask ?? DefaultGroundCheckLayerMask;
    }

    /// <summary>
    /// Sets the fixed-step frame rate after validating its representable range.
    /// </summary>
    /// <param name="frameRate">Fixed simulation steps per second.</param>
    /// <remarks>When bound, this also updates the context clock before notifying observers.</remarks>
    /// <exception cref="InvalidOperationException">A bound context is stepping, notifying settings observers or inactive.</exception>
    /// <exception cref="System.ArgumentOutOfRangeException">The specified rate is outside the supported range of 1 through PhysicsSettings.MaxResolvableFrameRate.</exception>
    public void SetFrameRate(int frameRate)
    {
        if (Owner != null)
        {
            Owner.SetFrameRate(frameRate);
            return;
        }
        ThrowIfInvalidFrameRate(frameRate);
        FrameRate = frameRate;
    }

    internal void CommitRuntimeMode(PhysicsRuntimeMode mode) => _runtimeMode = mode;

    internal static void ThrowIfInvalidFrameRate(int frameRate)
    {
        ChronicleGuard.ThrowIfNegativeOrZero(frameRate, nameof(frameRate));
        if (frameRate > MaxResolvableFrameRate)
        {
            throw new ArgumentOutOfRangeException(
                nameof(frameRate),
                frameRate,
                $"Frame rate cannot exceed {MaxResolvableFrameRate}.");
        }
    }

    /// <summary>
    /// Creates settings with default values and the currently registered layer matrix.
    /// </summary>
    /// <returns>A new settings object using the current registered-layer defaults.</returns>
    public static PhysicsSettings DefaultSettings()
    {
        bool[,] collisionMatrix = GetRegisteredCollisionMatrix();
        return new PhysicsSettings(DefaultFrameRate, collisionMatrix);
    }

    /// <summary>
    /// Creates a fully enabled square collision matrix sized to the registered layer names.
    /// </summary>
    /// <returns>New all-true square matrix whose dimension is the count of nonempty registered names. With no named layers it is 0 by 0.</returns>
    /// <remarks>Only nonempty names at indices 0 through 31 contribute to the dimension. Sparse registrations do not reserve intervening rows.</remarks>
    public static bool[,] GetRegisteredCollisionMatrix()
    {
        SwiftList<string> layersList = new();

        for (int i = 0; i < MaxLayers; ++i)
        {
            string? layerName = PhysicsLayer.LayerToName(i);
            // Check if the layer has a name
            if (!string.IsNullOrEmpty(layerName))
                layersList.Add(layerName);
        }

        string[] layerNames = layersList.ToArray();
        int numberOfLayers = layerNames.Length;

        if (numberOfLayers == 0)
            return new bool[0, 0];

        bool[,] collisionMatrix = new bool[numberOfLayers, numberOfLayers];
        for (int i = 0; i < numberOfLayers; ++i)
            for (int j = 0; j < numberOfLayers; ++j)
                collisionMatrix[i, j] = true;

        return collisionMatrix;
    }
}
