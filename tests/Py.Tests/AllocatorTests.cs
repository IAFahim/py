using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class AllocatorTests
{
    static long allocs;
    static long frees;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment)
    {
        Interlocked.Increment(ref allocs);
        return NativeMemory.AlignedAlloc(bytes, alignment);
    }

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p)
    {
        Interlocked.Increment(ref frees);
        NativeMemory.AlignedFree(p);
    }

    [Fact]
    public void CustomAllocatorServesStepAllocationsAndGivesTheSameBits()
    {
        ulong expected = Digest(99ul, 90);
        long a0 = Interlocked.Read(ref allocs), f0 = Interlocked.Read(ref frees);
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        try
        {
            Assert.True(PyMemory.Custom);
            Assert.Equal(expected, Digest(99ul, 90));
        }
        finally
        {
            PyMemory.ResetAllocator();
        }
        Assert.False(PyMemory.Custom);
        long made = Interlocked.Read(ref allocs) - a0;
        Assert.True(made > 0);
        Assert.Equal(made, Interlocked.Read(ref frees) - f0);
    }

    [Fact]
    public void BlocksGoBackToTheAllocatorThatMadeThemAfterASwitch()
    {
        long a0 = Interlocked.Read(ref allocs), f0 = Interlocked.Read(ref frees);
        var w = SolverSimdTests.MixedPile(60, 5ul);
        try
        {
            for (int t = 0; t < 20; t++) w.Step(2);
            Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
            var b = new Buf<long>(8);
            for (int i = 0; i < 1000; i++) b.Add(i);
            Assert.Equal(999L, b[999]);
            for (int t = 0; t < 20; t++) w.Step(2);
            PyMemory.ResetAllocator();
            for (int i = 0; i < 5000; i++) b.Add(i);
            Assert.Equal(4999L, b[5999]);
            b.Dispose();
            for (int t = 0; t < 20; t++) w.Step(1);
        }
        finally
        {
            PyMemory.ResetAllocator();
            w.Dispose();
        }
        Assert.Equal(Interlocked.Read(ref allocs) - a0, Interlocked.Read(ref frees) - f0);
        Assert.False(PyMemory.SetAllocator(&Allocate, null));
    }

    static ulong Digest(ulong seed, int ticks)
    {
        var w = SolverSimdTests.MixedPile(200, seed);
        try
        {
            for (int t = 0; t < ticks; t++) w.Step(t % 2 + 1);
            return w.Digest();
        }
        finally
        {
            w.Dispose();
        }
    }
}
