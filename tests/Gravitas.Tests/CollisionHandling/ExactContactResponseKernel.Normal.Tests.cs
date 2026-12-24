using System;
using FixedMathSharp;
using FixedMathSharp.Geometry;
using Gravitas.CollisionHandling;
using Xunit;

namespace Gravitas.Tests.CollisionHandlingTests;

public sealed class ExactContactResponseKernelNormalTests
{
    [Fact]
    public void SharedFrameLever_ShouldRotateTheFullLocalDifference()
    {
        var rotation = new FixedQuaternion(Fixed64.Zero, Fixed64.One, Fixed64.Zero, Fixed64.One).Normalized;
        Vector3d origin = Vector3d.Up * Fixed64.MaxValue;
        var point = new FixedPointAnchor(origin, rotation, Vector3d.Right * Fixed64.MaxValue, Vector3d.Up);
        var center = new FixedPointAnchor(origin, rotation, Vector3d.Left * Fixed64.MaxValue, Vector3d.Up);
        ExactLever3D lever = ExactLever3D.Create(point, center);

        Assert.True(ExactLever3D.TryGetTransformedScaledCrossProduct(lever, Vector3d.Up,
            Fixed3x3.Identity, Fixed64.Half, Fixed64.One, Fixed64.One, out Vector3d delta));
        Assert.Equal(Vector3d.Right * Fixed64.MaxValue, delta);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void ZeroCurrentNormalSpeed_ShouldKeepLoadAndHonorIncomingBounce(bool bounce)
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(lever, Vector3d.Up, Vector3d.Zero,
            Vector3d.Left, Fixed64.One, Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(lever, Vector3d.Zero, Vector3d.Zero,
            Vector3d.Right, Fixed64.One, Fixed3x3.Zero);
        var impact = new ContactResponseSnapshot(null, null,
            Vector3d.Right * Fixed64.Two, Vector3d.Zero, Vector3d.Zero, Vector3d.Zero);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(first, second,
            Vector3d.Right, bounce ? Fixed64.One : Fixed64.Zero, Fixed64.Zero,
            Fixed64.Half, Fixed64.One, Fixed64.One, out var response, impact));

        Fixed64 added = bounce ? Fixed64.One : Fixed64.Zero;
        Assert.Equal(bounce, response.HasAppliedImpulse);
        Assert.True(response.TryGetAccumulatedImpulse(out var load));
        Assert.Equal(Fixed64.Half + added, load);
        Assert.Equal(Vector3d.Left * added, response.FirstLinearVelocityDelta);
        Assert.Equal(Vector3d.Right * added, response.SecondLinearVelocityDelta);
    }

    [Fact]
    public void ClosingSpeedBelowOneRawUnit_ShouldStillApplyAnImpulse()
    {
        // The lever turns one raw unit of angular speed into a quarter-raw
        // closing speed. Dividing by the inverse mass restores one raw unit.
        var first = new ExactContactResponseOperand3D(
            CreateLever(Vector3d.Up * Fixed64.Quarter, Vector3d.Zero),
            Vector3d.Zero, Vector3d.Backward * Fixed64.MinIncrement,
            Vector3d.Left, Fixed64.Quarter, Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(CreateLever(Vector3d.Zero, Vector3d.Zero),
            Vector3d.Zero, Vector3d.Zero, Vector3d.Right, Fixed64.Zero, Fixed3x3.Zero);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(first, second,
            Vector3d.Right, Fixed64.Zero, Fixed64.Zero, Fixed64.Zero,
            Fixed64.One, Fixed64.One, out var response));
        Assert.True(response.TryGetNormalVelocity(out var speed));
        Assert.Equal(Fixed64.Zero, speed);
        Assert.True(response.IsClosing);
        Assert.True(response.TryGetAppliedImpulse(out var impulse));
        Assert.Equal(Fixed64.MinIncrement, impulse);
    }

    [Fact]
    public void AccumulatedNormal_ShouldBounceWhenFrozenImpactSpeedExceedsFixedRange()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(lever, Vector3d.Right * Fixed64.Two,
            Vector3d.Zero, Vector3d.Left, Fixed64.One, Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(lever, Vector3d.Zero,
            Vector3d.Zero, Vector3d.Right, Fixed64.One, Fixed3x3.Zero);
        var impact = new ContactResponseSnapshot(null, null,
            Vector3d.Right * Fixed64.MaxValue, Vector3d.Zero,
            Vector3d.Left * Fixed64.MaxValue, Vector3d.Zero);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            first, second, Vector3d.Right, Fixed64.MinIncrement, Fixed64.One, Fixed64.Zero,
            Fixed64.One, Fixed64.One, out ExactNormalResponse3D response, impact));
        Fixed64 expectedDelta = Fixed64.One + Fixed64.Half;
        Assert.Equal(Vector3d.Left * expectedDelta, response.FirstLinearVelocityDelta);
        Assert.Equal(Vector3d.Right * expectedDelta, response.SecondLinearVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldMatchRepresentableLinearImpulse()
    {
        ExactLever3D firstLever = CreateLever(Vector3d.Up, Vector3d.Zero);
        ExactLever3D secondLever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            firstLever,
            Vector3d.Right,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.One,
            Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(
            secondLever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.One,
            Fixed3x3.Zero);

        bool resolved = ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D response);

        Assert.True(resolved);
        Assert.True(response.IsClosing);
        Assert.True(response.HasAppliedImpulse);
        Assert.True(response.TryGetNormalVelocity(out Fixed64 normalVelocity));
        Assert.Equal(-Fixed64.One, normalVelocity);
        Assert.True(response.TryGetAppliedImpulse(out Fixed64 impulse));
        Assert.Equal(Fixed64.Half, impulse);
        Assert.False(response.TryGetAccumulatedImpulse(out _));
        Assert.Equal(Vector3d.Left * Fixed64.Half, response.FirstLinearVelocityDelta);
        Assert.Equal(Vector3d.Zero, response.FirstAngularVelocityDelta);
        Assert.Equal(Vector3d.Right * Fixed64.Half, response.SecondLinearVelocityDelta);
        Assert.Equal(Vector3d.Zero, response.SecondAngularVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldKeepWideOffDiagonalTermsThroughCancellation()
    {
        Fixed64 diagonal = Fixed64.MaxValue;
        Fixed64 offDiagonal = diagonal - Fixed64.Half;
        var inverseInertia = new Fixed3x3(
            Fixed64.One, Fixed64.Zero, Fixed64.Zero,
            Fixed64.Zero, diagonal, offDiagonal,
            Fixed64.Zero, offDiagonal, diagonal);
        var first = new ExactContactResponseOperand3D(
            CreateLever(Vector3d.One, Vector3d.Zero), Vector3d.Right * Fixed64.Two,
            Vector3d.Zero, Vector3d.Left, Fixed64.One, inverseInertia);
        var second = new ExactContactResponseOperand3D(CreateLever(Vector3d.Zero, Vector3d.Zero), Vector3d.Zero,
            Vector3d.Zero, Vector3d.Zero, Fixed64.Zero, Fixed3x3.Zero);

        // The torque's Y and Z components have opposite signs. Each cancels
        // the other axis's contribution down to half, giving angular mass 1.
        Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
            first, second, Vector3d.Right, Fixed64.Zero, Fixed64.Zero, out ExactNormalResponse3D response));
        Assert.Equal(Vector3d.Left, response.FirstLinearVelocityDelta);
        Assert.Equal(new Vector3d(Fixed64.Zero, -Fixed64.Half, Fixed64.Half),
            response.FirstAngularVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldRetainUnrepresentablePointSpeedAndEffectiveMass()
    {
        ExactLever3D firstLever = CreateFullDomainLever();
        ExactLever3D secondLever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            firstLever,
            Vector3d.Zero,
            -Vector3d.Forward * Fixed64.Two,
            Vector3d.Zero,
            Fixed64.One,
            Fixed3x3.Identity);
        var second = new ExactContactResponseOperand3D(
            secondLever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);

        bool resolved = ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D response);

        Assert.True(resolved);
        Assert.True(response.IsClosing);
        Assert.False(response.TryGetNormalVelocity(out _));
        Assert.Equal(Vector3d.Forward * Fixed64.Two, response.FirstAngularVelocityDelta);
        Assert.Equal(Vector3d.Zero, response.SecondAngularVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldApplyAngularDeltaWhenImpulseRoundsToZero()
    {
        ExactLever3D firstLever = CreateFullDomainLever();
        ExactLever3D secondLever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        Fixed64 maximum = Fixed64.MaxValue;
        var maximumInertia = new Fixed3x3(
            maximum, Fixed64.Zero, Fixed64.Zero,
            Fixed64.Zero, maximum, Fixed64.Zero,
            Fixed64.Zero, Fixed64.Zero, maximum);
        var first = new ExactContactResponseOperand3D(
            firstLever,
            Vector3d.Zero,
            -Vector3d.Forward,
            Vector3d.Zero,
            Fixed64.Zero,
            maximumInertia);
        var second = new ExactContactResponseOperand3D(
            secondLever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);

        bool resolved = ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D response);

        Assert.True(resolved);
        Assert.True(response.HasAppliedImpulse);
        Assert.True(response.TryGetAppliedImpulse(out Fixed64 impulse));
        Assert.Equal(Fixed64.Zero, impulse);
        Assert.Equal(Vector3d.Forward, response.FirstAngularVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldPermitUnrepresentableSharedImpulseWhenFinalDeltasFit()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Right * (Fixed64)6,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.MinIncrement * Fixed64.Two,
            Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.MinIncrement * Fixed64.Two,
            Fixed3x3.Zero);

        bool resolved = ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D response);

        Assert.True(resolved);
        Assert.False(response.TryGetAppliedImpulse(out _));
        Assert.Equal(
            Vector3d.Left * (Fixed64)3,
            response.FirstLinearVelocityDelta);
        Assert.Equal(
            Vector3d.Right * (Fixed64)3,
            response.SecondLinearVelocityDelta);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.One,
            Fixed64.One,
            out ExactNormalResponse3D accumulated));
        Assert.True(accumulated.IsClosing);
        Assert.Equal(Vector3d.Left * (Fixed64)3, accumulated.FirstLinearVelocityDelta);
        Assert.False(accumulated.TryGetAppliedImpulse(out _));
        Assert.False(accumulated.TryGetAccumulatedImpulse(out _));
    }

    [Fact]
    public void AccumulatedNormalResponse_ShouldClampSeparatingImpulseAndCache()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Left,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.One,
            Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.One,
            Fixed3x3.Zero);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Half,
            Fixed64.One,
            Fixed64.One,
            out ExactNormalResponse3D response));

        Assert.False(response.IsClosing);
        Assert.True(response.TryGetAppliedImpulse(out Fixed64 impulse));
        Assert.Equal(-Fixed64.Half, impulse);
        Assert.True(response.TryGetAccumulatedImpulse(out Fixed64 accumulated));
        Assert.Equal(Fixed64.Zero, accumulated);
        Assert.Equal(Vector3d.Right * Fixed64.Half, response.FirstLinearVelocityDelta);
        Assert.Equal(Vector3d.Left * Fixed64.Half, response.SecondLinearVelocityDelta);
    }

    [Fact]
    public void NormalResponse_ShouldHandleRestingAndSeparatingMovableContacts()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var resting = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.One,
            Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.One,
            Fixed3x3.Zero);

        Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
            resting,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D restingResponse));
        Assert.False(restingResponse.IsClosing);
        Assert.False(restingResponse.HasAppliedImpulse);

        var separating = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Left,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.One,
            Fixed3x3.Zero);
        Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
            separating,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D separatingResponse));
        Assert.False(separatingResponse.HasAppliedImpulse);
        Assert.Equal(Vector3d.Zero, separatingResponse.FirstLinearVelocityDelta);
        Assert.Equal(Vector3d.Zero, separatingResponse.SecondLinearVelocityDelta);
    }

    [Fact]
    public void AccumulatedNormalResponse_ShouldReleaseOnlyTheRequiredCachedImpulse()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Left,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.One,
            Fixed3x3.Zero);
        var second = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.One,
            Fixed3x3.Zero);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.One,
            Fixed64.One,
            Fixed64.One,
            out ExactNormalResponse3D response));

        Assert.True(response.TryGetAppliedImpulse(out Fixed64 impulse));
        Assert.Equal(-Fixed64.Half, impulse);
        Assert.True(response.TryGetAccumulatedImpulse(out Fixed64 accumulated));
        Assert.Equal(Fixed64.Half, accumulated);

        Assert.True(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.One,
            Fixed64.One,
            out ExactNormalResponse3D emptyCacheResponse));
        Assert.False(emptyCacheResponse.HasAppliedImpulse);
        Assert.True(emptyCacheResponse.TryGetAccumulatedImpulse(out Fixed64 emptyCache));
        Assert.Equal(Fixed64.Zero, emptyCache);
    }

    [Fact]
    public void NormalResponse_ShouldRejectUnrepresentableFinalAngularVelocity()
    {
        ExactLever3D lever = CreateLever(Vector3d.Up, Vector3d.Zero);
        var first = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            -Vector3d.Forward * Fixed64.MaxValue,
            Vector3d.Left,
            Fixed64.Zero,
            Fixed3x3.Identity);
        var second = new ExactContactResponseOperand3D(
            CreateLever(Vector3d.Zero, Vector3d.Zero),
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed3x3.Zero);

        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.One,
            Fixed64.Zero,
            out _));
    }

    [Fact]
    public void NormalResponse_ShouldRejectOnlyClosingImmobileOrUnrepresentableFinalStates()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var closing = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Right,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);
        var separating = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Left,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);
        var immobile = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);

        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            closing,
            immobile,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out _));
        Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
            separating,
            immobile,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out ExactNormalResponse3D separated));
        Assert.False(separated.HasAppliedImpulse);

        var overflowing = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Right * Fixed64.MaxValue,
            Vector3d.Zero,
            Vector3d.Left,
            Fixed64.MaxValue,
            Fixed3x3.Zero);
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            overflowing,
            immobile,
            Vector3d.Right,
            Fixed64.MaxValue,
            Fixed64.Zero,
            out _));
    }

    [Fact]
    public void NormalResponse_ShouldValidateSemanticInputs()
    {
        ExactLever3D lever = CreateLever(Vector3d.Zero, Vector3d.Zero);
        var valid = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);
        var invalidLever = new ExactContactResponseOperand3D(
            default,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);
        var invalidMass = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            -Fixed64.One,
            Fixed3x3.Zero);

        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            invalidLever, valid, Vector3d.Right, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, invalidLever, Vector3d.Right, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            invalidMass, valid, Vector3d.Right, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, invalidMass, Vector3d.Right, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, valid, Vector3d.Zero, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, valid, Vector3d.Right * Fixed64.Two, Fixed64.Zero, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, valid, Vector3d.Right, -Fixed64.One, Fixed64.Zero, out _));
        Assert.False(ExactContactResponseKernel.TryGetNormalResponse(
            valid, valid, Vector3d.Right, Fixed64.Zero, -Fixed64.One, out _));
        Assert.False(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            valid,
            valid,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            -Fixed64.One,
            Fixed64.One,
            Fixed64.One,
            out _));
        Assert.False(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            valid,
            valid,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Zero,
            -Fixed64.One,
            Fixed64.One,
            out _));
        Assert.False(ExactContactResponseKernel.TryGetAccumulatedNormalResponse(
            valid,
            valid,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.Zero,
            Fixed64.One,
            -Fixed64.One,
            out _));
    }

    [Fact]
    public void NormalResponse_ShouldNotAllocateAfterWarmup()
    {
        ExactLever3D lever = CreateFullDomainLever();
        var first = new ExactContactResponseOperand3D(
            lever,
            Vector3d.Zero,
            -Vector3d.Forward,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Identity);
        var second = new ExactContactResponseOperand3D(
            CreateLever(Vector3d.Zero, Vector3d.Zero),
            Vector3d.Zero,
            Vector3d.Zero,
            Vector3d.Zero,
            Fixed64.Zero,
            Fixed3x3.Zero);
        Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
            first,
            second,
            Vector3d.Right,
            Fixed64.Zero,
            Fixed64.Zero,
            out _));
        long before = GC.GetAllocatedBytesForCurrentThread();

        for (int iteration = 0; iteration < 16; iteration++)
        {
            Assert.True(ExactContactResponseKernel.TryGetNormalResponse(
                first,
                second,
                Vector3d.Right,
                Fixed64.Zero,
                Fixed64.Zero,
                out _));
        }

        Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
    }

    private static ExactLever3D CreateFullDomainLever() =>
        CreateLever(
            new Vector3d(Fixed64.Zero, Fixed64.MaxValue, Fixed64.Zero),
            new Vector3d(Fixed64.Zero, Fixed64.MinValue, Fixed64.Zero));

    private static ExactLever3D CreateLever(Vector3d point, Vector3d center)
    {
        var pointAnchor = new FixedPointAnchor(
            point,
            FixedQuaternion.Identity,
            Vector3d.Zero);
        var centerAnchor = new FixedPointAnchor(
            center,
            FixedQuaternion.Identity,
            Vector3d.Zero);
        return ExactLever3D.Create(pointAnchor, centerAnchor);
    }
}
