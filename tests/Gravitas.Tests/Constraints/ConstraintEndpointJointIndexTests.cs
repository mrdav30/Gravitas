using System;
using System.Threading.Tasks;
using Gravitas.Constraints;
using Xunit;

namespace Gravitas.Tests.Constraints;

public sealed class ConstraintEndpointJointIndexTests
{
    [Fact(Timeout = 5_000)]
    public async Task Add_WhenJointIdExceedsCapacity_ThrowsInsteadOfOverflowingGrowth()
    {
        var index = new ConstraintEndpointJointIndex<object>();
        object bodyA = new();
        object bodyB = new();

        await Task.Run(() => Assert.Throws<OverflowException>(() => index.Add(bodyA, bodyB, 1 << 30)));

        Assert.False(index.TryGetLast(bodyA, out _));
        Assert.False(index.TryGetLast(bodyB, out _));
    }
}
