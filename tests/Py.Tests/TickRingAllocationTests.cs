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

    [Fact]
    public void GrowStridePreservesOnlyCommittedRowsAndRetainsTheIndex()
    {
        var ring = TickRing.Create(5, 65);
        try
        {
            byte* source = stackalloc byte[128];
            for (int tick = -7; tick <= 1; tick++)
            {
                new Span<byte>(source, 128).Fill((byte)tick);
                Assert.True(ring.Put(tick, source, 127 + tick));
            }
            ring.Forget(-1);
            ring.Begin(0)[0] = 23;
            var data = ring.Data.Ptr;
            var ticks = ring.Ticks.Ptr;
            var lengths = ring.Lengths.Ptr;
            Assert.True(ring.GrowStride(129));
            Assert.True(data != ring.Data.Ptr);
            Assert.True(ticks == ring.Ticks.Ptr && lengths == ring.Lengths.Ptr);
            Assert.Equal(192, ring.Stride);
            Assert.Equal(5 * 192, ring.Data.Capacity);
            for (int tick = -3; tick <= 1; tick++)
            {
                byte* dst = ring.Get(tick, out int n);
                if (tick is -1 or 0)
                {
                    Assert.True(dst == null);
                    continue;
                }
                Assert.True(dst != null);
                Assert.Equal(0L, (long)dst & 63);
                Assert.Equal(127 + tick, n);
                Assert.False(new ReadOnlySpan<byte>(dst, n).ContainsAnyExcept((byte)tick));
            }
            Assert.False(ring.Has(-4));
            Assert.True(ring.Put(2, ring.Get(1, out int length), length));
            Assert.False(ring.Has(-3));
        }
        finally { ring.Dispose(); }
    }

    [Fact]
    public void InvalidOrSmallerStridesNeverReplaceTheAllocation()
    {
        var ring = TickRing.Create(5, 65);
        try
        {
            byte* data = ring.Begin(-2);
            *data = 47;
            Assert.True(ring.Commit(-2, 1));
            Assert.False(ring.GrowStride(0));
            Assert.False(ring.GrowStride(int.MaxValue));
            Assert.False(ring.GrowStride(1 << 29));
            Assert.True(ring.GrowStride(65));
            Assert.True(ring.GrowStride(128));
            Assert.True(data == ring.Get(-2, out int n));
            Assert.Equal(1, n);
            Assert.Equal(47, *data);
        }
        finally { ring.Dispose(); }
        Assert.False(ring.GrowStride(256));
    }

    [Theory]
    [InlineData(1, int.MaxValue)]
    [InlineData(int.MaxValue, 64)]
    [InlineData(65536, 65536)]
    public void RejectsUnaddressableHistoryBeforeAllocation(int count, int size) =>
        Assert.Throws<ArgumentOutOfRangeException>(() => TickRing.Create(count, size));
}
