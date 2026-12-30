using System;
using System.Collections.Generic;
using Xunit;

namespace Py.Tests;

public class TickRingSignedOrderTests
{
    static int Row(long tick, int capacity)
    {
        decimal row = (decimal)tick % capacity;
        return (int)(row < 0 ? row + capacity : row);
    }

    static long Expected(Dictionary<int, long> rows, long atMost, int window, int capacity)
    {
        long newest = long.MinValue;
        int limit = Math.Min(window, capacity);
        foreach (long tick in rows.Values)
        {
            decimal distance = (decimal)atMost - tick;
            if (distance >= 0 && distance < limit && tick > newest) newest = tick;
        }
        return newest;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(5)]
    [InlineData(8)]
    [InlineData(17)]
    [InlineData(65)]
    public void NewestNeverCrossesTheSignedLowerBoundary(int capacity)
    {
        var ring = TickRing.Create(capacity, 1);
        try
        {
            Assert.True(ring.Commit(long.MaxValue, 0));
            Assert.True(ring.Has(long.MaxValue));
            Assert.False(ring.Commit(long.MinValue, 0));
            Assert.False(ring.Has(long.MinValue));

            long[] queries = [long.MinValue, long.MinValue + 1, long.MinValue + 2, long.MinValue + 3,
                -5, -1, 0, 1, 5, long.MaxValue - 1, long.MaxValue];
            int[] windows = [-1, 0, 1, 2, 3, capacity, capacity + 1, int.MaxValue];
            var rows = new Dictionary<int, long> { [Row(long.MaxValue, capacity)] = long.MaxValue };
            var actual = new List<(long AtMost, int Window, long Expected, long Actual)>();
            foreach (long q in queries)
                foreach (int w in windows)
                {
                    long expected = Expected(rows, q, w, capacity);
                    long value = ring.Newest(q, w);
                    if (expected != value) actual.Add((q, w, expected, value));
                }

            long[] additions = [long.MinValue + 1, long.MinValue + 3, -3, -1, 0, 1,
                long.MaxValue - 2, long.MaxValue - 1, long.MaxValue];
            foreach (long tick in additions)
            {
                Assert.True(ring.Commit(tick, 0));
                rows[Row(tick, capacity)] = tick;
                Assert.True(ring.Has(tick));
                foreach (long q in queries)
                    foreach (int w in windows)
                    {
                        long expected = Expected(rows, q, w, capacity);
                        long value = ring.Newest(q, w);
                        if (expected != value) actual.Add((q, w, expected, value));
                    }
            }

            Assert.Empty(actual);
        }
        finally { ring.Dispose(); }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(5)]
    [InlineData(8)]
    public void NewestKeepsOrdinaryWindowsAndForgetSemantics(int capacity)
    {
        var ring = TickRing.Create(capacity, 1);
        try
        {
            var rows = new Dictionary<int, long>();
            for (long tick = -9; tick <= 9; tick++)
            {
                Assert.True(ring.Commit(tick, 0));
                rows[Row(tick, capacity)] = tick;
                for (long query = -10; query <= 10; query++)
                    for (int window = -1; window <= capacity + 1; window++)
                        Assert.Equal(Expected(rows, query, window, capacity), ring.Newest(query, window));
            }
            ring.Forget(9);
            rows.Remove(Row(9, capacity));
            Assert.False(ring.Has(9));
            Assert.Equal(Expected(rows, 9, capacity, capacity), ring.Newest(9, capacity));
        }
        finally { ring.Dispose(); }
    }
}
