using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class NetAllocationFailureTests
{
    static int failAt;
    static int attempts;
    static int freed;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment)
    {
        if (++attempts == failAt) return null;
        return NativeMemory.AlignedAlloc(bytes, alignment);
    }

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p)
    {
        freed++;
        NativeMemory.AlignedFree(p);
    }

    static void AssertCleanup(int failure, Action create)
    {
        long live = PyMemory.Live;
        attempts = freed = 0;
        failAt = failure;
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        try
        {
            Assert.Throws<OutOfMemoryException>(create);
            Assert.Equal(failure, attempts);
            Assert.Equal(failure - 1, freed);
            Assert.Equal(live, PyMemory.Live);
        }
        finally
        {
            PyMemory.ResetAllocator();
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    public void NetLinkReleasesBuffersWhenAnyAllocationFails(int failure) =>
        AssertCleanup(failure, () => NetLink.Create(NetLinkSettings.Lossless(0, 1200, 32)).Dispose());

    [Fact]
    public void TickRingFailedGrowthKeepsTheOldRowAndAnyBorrowedPointerValid()
    {
        var ring = TickRing.Create(65, 2050);
        try
        {
            byte* data = ring.Begin(67);
            *data = 29;
            Assert.True(ring.Commit(67, 1));
            AssertCleanup(1, () => ring.GrowStride(8192));
            Assert.Equal(2112, ring.Stride);
            Assert.True(data == ring.Get(67, out int n));
            Assert.Equal(1, n);
            Assert.Equal(29, *data);
            int row = ring.Row(67);
            ring.Lengths.Ptr[row] = int.MaxValue;
            long live = PyMemory.Live;
            Assert.False(ring.GrowStride(8192));
            Assert.Equal(live, PyMemory.Live);
            Assert.True(data == ring.Get(67, out _));
        }
        finally { ring.Dispose(); }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    public void TickRingReleasesBuffersWhenAnyAllocationFails(int failure) =>
        AssertCleanup(failure, () => TickRing.Create(65, 2050).Dispose());
}
