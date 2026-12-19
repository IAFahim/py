using System;
using System.Collections.Generic;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class RecoveryTests
{
    static readonly HashSet<nint> Blocks = new();
    static int countdown;
    static int twice;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment)
    {
        if (Volatile.Read(ref countdown) > 0 && Interlocked.Decrement(ref countdown) == 0) return null;
        void* p = NativeMemory.AlignedAlloc(bytes, alignment);
        lock (Blocks) Blocks.Add((nint)p);
        return p;
    }

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p)
    {
        lock (Blocks)
        {
            if (!Blocks.Remove((nint)p))
            {
                twice++;
                return;
            }
        }
        NativeMemory.AlignedFree(p);
    }

    static World Scene(int shape, bool persistent)
    {
        var w = SolverSimdTests.MixedPile(30, 5ul);
        w.Solver.PersistentContacts = persistent;
        int terrain = Terrain(ref w);
        w.AddStatic(terrain, new Pose(Q.Identity, new V3(0f, 0.1f, 0f)), Filter.Default);
        var children = stackalloc ChildShape[2];
        int ball = w.Shapes.AddSphere(V3.Zero, 0.3f);
        children[0] = new ChildShape { Shape = ball, Local = new Pose(Q.Identity, new V3(-0.3f, 0f, 0f)) };
        children[1] = new ChildShape { Shape = ball, Local = new Pose(Q.Identity, new V3(0.3f, 0f, 0f)) };
        int pair = w.Shapes.AddCompound(new ReadOnlySpan<ChildShape>(children, 2));
        for (int t = 0; t < 4; t++) w.Step();
        for (int i = 0; i < shape; i++)
        {
            var at = new V3((i % 8 - 4) * 0.7f, 0.5f + i / 64 * 0.6f, (i / 8 % 8 - 4) * 0.7f);
            w.AddDynamic(i % 3 == 0 ? pair : ball, new Pose(Q.Identity, at), 1f, Filter.Default);
        }
        int pusher = w.AddKinematic(ball, new Pose(Q.Identity, new V3(0f, 0.6f, 0f)), Filter.Default);
        w.MotionRef(pusher).Linear = new V3(1f, 0f, 0f);
        return w;
    }

    static int Terrain(ref World w)
    {
        const int side = 9;
        var verts = new V3[side * side];
        var tris = new int[(side - 1) * (side - 1) * 6];
        for (int z = 0; z < side; z++)
            for (int x = 0; x < side; x++)
                verts[z * side + x] = new V3(x - 4f, ((x * 7 + z * 3) % 5) * 0.05f, z - 4f);
        int k = 0;
        for (int z = 0; z + 1 < side; z++)
            for (int x = 0; x + 1 < side; x++)
            {
                int a = z * side + x;
                tris[k++] = a; tris[k++] = a + side; tris[k++] = a + 1;
                tris[k++] = a + 1; tris[k++] = a + side; tris[k++] = a + side + 1;
            }
        return w.Shapes.AddMesh(verts, tris);
    }

    static bool Throws(Action work)
    {
        try { work(); }
        catch (OutOfMemoryException) { return true; }
        catch (InvalidOperationException e)
        {
            Assert.IsType<OutOfMemoryException>(e.InnerException);
            return true;
        }
        return false;
    }

    static void Tracked(Action work)
    {
        long live = PyMemory.Live;
        twice = 0;
        countdown = 0;
        Blocks.Clear();
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        try
        {
            work();
            Assert.Equal(0, twice);
            Assert.Empty(Blocks);
        }
        finally
        {
            countdown = 0;
            PyMemory.ResetAllocator();
        }
        Assert.Equal(live, PyMemory.Live);
    }

    [Theory]
    [InlineData(1, false, 220, 4)]
    [InlineData(1, true, 220, 4)]
    [InlineData(4, false, 220, 4)]
    [InlineData(4, true, 220, 4)]
    [InlineData(4, true, 9000, 1)]
    public void RestoreRecoversFromEveryFailedAllocationOfAStep(int workers, bool persistent, int bodies, int ticks) => Tracked(() =>
    {
        var good = Scene(bodies, persistent);
        ulong start = good.Digest();
        for (int t = 0; t < ticks; t++) good.Step();
        ulong end = good.Digest();
        good.Dispose();
        int failures = 0;
        for (int n = 1; ; n++)
        {
            var w = Scene(bodies, persistent);
            var snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            Volatile.Write(ref countdown, n);
            bool threw = Throws(() => { for (int t = 0; t < ticks; t++) w.Step(workers); });
            int left = Interlocked.Exchange(ref countdown, 0);
            Assert.Equal(left <= 0, threw);
            if (threw)
            {
                failures++;
                w.Restore(snap, workers);
                Assert.True(start == w.Digest(), $"restore after allocation {n}");
                for (int t = 0; t < ticks; t++) w.Step(workers);
            }
            Assert.True(end == w.Digest(), $"steps after allocation {n}");
            w.Dispose();
            NativeMemory.Free(snap);
            Assert.True(twice == 0, $"freed twice after allocation {n}");
            Assert.True(Blocks.Count == 0, $"{Blocks.Count} blocks left after allocation {n}");
            if (!threw) break;
        }
        Assert.True(failures > 40, $"only {failures} allocations failed");
    });

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void RestoreRecoversFromEveryFailedAllocationOfARestore(int workers) => Tracked(() =>
    {
        var big = Scene(220, true);
        for (int t = 0; t < 3; t++) big.Step();
        var snap = (byte*)NativeMemory.Alloc((nuint)big.SnapshotSize);
        big.Capture(snap);
        ulong start = big.Digest();
        for (int t = 0; t < 3; t++) big.Step();
        ulong end = big.Digest();
        big.Dispose();
        int failures = 0;
        for (int n = 1; ; n++)
        {
            var w = Scene(1, true);
            w.Step();
            Volatile.Write(ref countdown, n);
            bool threw = Throws(() => w.Restore(snap, workers));
            Interlocked.Exchange(ref countdown, 0);
            if (threw)
            {
                failures++;
                w.Restore(snap, workers);
            }
            Assert.True(start == w.Digest(), $"restore after allocation {n}");
            for (int t = 0; t < 3; t++) w.Step(workers);
            Assert.True(end == w.Digest(), $"steps after allocation {n}");
            w.Dispose();
            Assert.True(twice == 0, $"freed twice after allocation {n}");
            Assert.True(Blocks.Count == 0, $"{Blocks.Count} blocks left after allocation {n}");
            if (!threw) break;
        }
        NativeMemory.Free(snap);
        Assert.True(failures > 5, $"only {failures} allocations failed");
    });

    [Fact]
    public void AWorkersExceptionAlwaysReachesTheCaller() => Tracked(() =>
    {
        for (int round = 0; round < 4000; round++)
        {
            var w = World.Create(64);
            int ball = w.Shapes.AddSphere(V3.Zero, 1f);
            for (int i = 0; i < 24; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 0.5f, 0f, 0f)), 1f, Filter.Default);
            w.Digest(2);
            Volatile.Write(ref countdown, 1 + round % 24);
            Throws(() => w.Step(2));
            Interlocked.Exchange(ref countdown, 0);
            w.Dispose();
        }
    });

    [Fact]
    public void AJoinReportsOnlyItsOwnWorldsException() => Tracked(() =>
    {
        int own = 0;
        for (int round = 0; round < 400; round++)
        {
            var w = World.Create(64);
            int ball = w.Shapes.AddSphere(V3.Zero, 1f);
            for (int i = 0; i < 24; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 0.5f, 0f, 0f)), 1f, Filter.Default);
            var p = &w;
            World.Open(p, 2);
            Exception? helper = null;
            var t = new Thread(() =>
            {
                SpinWait.SpinUntil(() => p->StepJoined > 0);
                try { World.Join(p); }
                catch (Exception e) { helper = e; }
            }) { IsBackground = true };
            t.Start();
            Volatile.Write(ref countdown, 1 + round % 24);
            Exception? leader = null;
            try { World.Join(p); }
            catch (Exception e) { leader = e; }
            t.Join();
            Interlocked.Exchange(ref countdown, 0);
            if (leader is InvalidOperationException)
            {
                Assert.NotNull(helper);
                Assert.Same(helper, leader.InnerException);
                own++;
            }
            w.Dispose();
        }
        Assert.True(own > 0, "no helper failed");
    });
}
