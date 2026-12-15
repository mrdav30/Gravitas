//=======================================================================
// CompoundMassScratch.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Colliders;

// Evaluation overwrites every live entry before reading it, so candidates can
// borrow the owner's workspace even when publication fails. Use only the
// live prefix and trim after shrinking below half capacity.
internal readonly struct CompoundMassScratch<TPoint> where TPoint : struct
{
    internal readonly TPoint[] Points;
    internal readonly ExactMassWeight[] Weights;

    internal CompoundMassScratch(int count)
    {
        Points = new TPoint[count];
        Weights = new ExactMassWeight[count];
    }

    internal CompoundMassScratch<TPoint> ForEdit(int count) =>
        count <= Points.Length && Points.Length - count <= count
            ? this
            : new CompoundMassScratch<TPoint>(count);
}
