using System;
using Xunit;

namespace Py.Tests;

public unsafe class TickRingAllocationTests
{
    [Fact]
    public void NonPowerOfTwoHistoryKeepsOnlyAlignedRows()
    {
        var history = TickRing.Create(65, 2050);
        try
        {
            Assert.Equal(2112, history.Stride);
            Assert.Equal(65 * 2112, history.Data.Capacity);
            for (int t = -3; t < 100; t++)
            {
                byte* data = history.Begin(t);
                Assert.Equal(0, (long)data & 63);
                data[history.Stride - 1] = (byte)t;
                Assert.True(history.Commit(t, history.Stride));
            }
            Assert.False(history.Has(34));
            for (int t = 35; t < 100; t++)
            {
                byte* data = history.Get(t, out int size);
                Assert.Equal(history.Stride, size);
                Assert.Equal((byte)t, data[size - 1]);
            }
        }
        finally { history.Dispose(); }
    }

    [Theory]
    [InlineData(1, int.MaxValue)]
    [InlineData(int.MaxValue, 64)]
    [InlineData(65536, 65536)]
    public void RejectsUnaddressableHistoryBeforeAllocation(int count, int size) =>
        Assert.Throws<ArgumentOutOfRangeException>(() => TickRing.Create(count, size));
}
