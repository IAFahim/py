using System;
using System.Collections.Generic;
using Xunit;

namespace Py.Tests;

public class HitboxIdTests
{
    [Theory]
    [InlineData(1)]
    [InlineData(7)]
    [InlineData(64)]
    [InlineData(4096)]
    public void RecycledBodyIdsStaySortedAndUnique(int width)
    {
        var h = PoseHistory.Create(2, width);
        try
        {
            var ids = new SortedSet<int>();
            Assert.False(h.Track(-1));
            Assert.False(h.IsTracked(-1));
            Assert.False(h.Untrack(-1));
            Assert.True(h.Track(int.MaxValue));
            ids.Add(int.MaxValue);
            var rng = new Random(87);
            for (int i = 0; i < 20000; i++)
            {
                int id = rng.Next(width * 2);
                Assert.Equal(ids.Contains(id), h.IsTracked(id));
                if (rng.Next(3) == 0) Assert.Equal(ids.Remove(id), h.Untrack(id));
                else Assert.Equal(ids.Count < width && ids.Add(id), h.Track(id));
                Assert.Equal(ids.Count, h.TrackedCount);
                if (i % 997 == 0) Assert.Equal(ids, h.Tracked.AsSpan().ToArray());
            }
            Assert.True(h.Untrack(int.MaxValue));
            Assert.False(h.IsTracked(int.MaxValue));
            ids.Remove(int.MaxValue);
            Assert.Equal(ids, h.Tracked.AsSpan().ToArray());
        }
        finally { h.Dispose(); }
    }
}
