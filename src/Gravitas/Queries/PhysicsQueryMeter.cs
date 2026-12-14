//=======================================================================
// PhysicsQueryMeter.cs
//=======================================================================
// MIT License, Copyright (c) 2026-present David Oravsky (mrdav30)
// See LICENSE file in the project root for full license information.
//=======================================================================

namespace Gravitas.Queries;

internal struct PhysicsQueryMeter
{
    private readonly PhysicsQueryBudget _budget;
    private ulong _discovery;
    private ulong _candidates;
    private ulong _geometry;

    internal PhysicsQueryMeter(in PhysicsQueryBudget budget) => _budget = budget;
    internal readonly PhysicsQueryWork Work => new(_discovery, _candidates, _geometry);
    internal readonly ulong DiscoveryRemaining => _budget.DiscoveryLimit - _discovery;

    internal void AddDiscovery(ulong work) => _discovery += work;

    internal bool ChargeCandidate() => ChargeCandidates(1);

    internal bool ChargeCandidates(ulong count) => TryCharge(ref _candidates, _budget.CandidateLimit, count);

    internal bool ChargeGeometry(ulong count) => TryCharge(ref _geometry, _budget.GeometryLimit, count);

    // Compare before multiplying. A pair of individually admissible shapes
    // can require more projections than fit in a single work counter.
    internal bool ChargeGeometryProduct(ulong count, ulong unitsPerItem)
    {
        System.Diagnostics.Debug.Assert(unitsPerItem > 0);
        if (count > (_budget.GeometryLimit - _geometry) / unitsPerItem)
            return false;
        _geometry += count * unitsPerItem;
        return true;
    }

    private static bool TryCharge(ref ulong used, ulong limit, ulong count)
    {
        if (count > limit - used)
            return false;
        used += count;
        return true;
    }
}
