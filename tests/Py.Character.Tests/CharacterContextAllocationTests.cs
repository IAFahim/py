using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Xunit;

namespace Py.Character.Tests;

[Collection("Writer memory")]
public unsafe class CharacterContextAllocationTests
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

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    [InlineData(3)]
    [InlineData(4)]
    [InlineData(5)]
    [InlineData(6)]
    [InlineData(7)]
    [InlineData(8)]
    [InlineData(9)]
    [InlineData(10)]
    public void RejectedCreationReleasesEveryAcquiredBuffer(int failure)
    {
        long before = PyMemory.Live;
        attempts = freed = 0;
        failAt = failure;
        Assert.False(PyMemory.Custom);
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        try
        {
            Assert.Throws<OutOfMemoryException>(() => CharacterContext.Create(32, 17).Dispose());
            Assert.Equal(failure, attempts);
            Assert.Equal((failure - 1, 0L), (freed, PyMemory.Live - before));
            Assert.Equal(before, PyMemory.Live);
        }
        finally { PyMemory.ResetAllocator(); }
    }

    [Fact]
    public void SuccessfulCreationKeepsItsIdAndOwnsTenBuffersUntilDisposed()
    {
        long before = PyMemory.Live;
        attempts = freed = 0;
        failAt = 0;
        Assert.False(PyMemory.Custom);
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        var c = default(CharacterContext);
        try
        {
            c = CharacterContext.Create(32, 17);
            Assert.Equal(17, c.Id);
            Assert.Equal(0.1f, c.QueryMargin);
            Assert.Equal(32, c.Hits.Capacity);
            Assert.Equal(0, c.DeferredCount);
            Assert.Equal(10, attempts);
            Assert.Equal(before + 10, PyMemory.Live);
            c.Dispose();
            Assert.Equal(10, freed);
            Assert.Equal(before, PyMemory.Live);
        }
        finally
        {
            c.Dispose();
            PyMemory.ResetAllocator();
        }
    }
}
