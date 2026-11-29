using FixedMathSharp;

namespace Gravitas.Tests.Support;

internal static class ScalarFaceGrid
{
    // In Q32.32, (2^31 - 1) * (2^32 + 2) = 2^63 - 2 raw units.
    // This puts the last center one raw unit below MaxValue while its unit-scale
    // spacing keeps even the absolute lattice index representable.
    internal static readonly Fixed64 CellWidth = Fixed64.One + Fixed64.FromRaw(2);
    internal static readonly Fixed64 LastCenter = new Fixed64(int.MaxValue) * CellWidth;
}
