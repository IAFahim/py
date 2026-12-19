using System;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class StepFailureTests
{
    static int leader;
    static int failing;
    static int refused;

    const int Nobody = 0, TheLeader = 1, TheHelpers = 2;

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void* Allocate(nuint bytes, nuint alignment)
    {
        int who = Environment.CurrentManagedThreadId == Volatile.Read(ref leader) ? TheLeader : TheHelpers;
        if (who == Volatile.Read(ref failing))
        {
            Interlocked.Increment(ref refused);
            return null;
        }
        return NativeMemory.AlignedAlloc(bytes, alignment);
    }

    [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
    static void Release(void* p) => NativeMemory.AlignedFree(p);

    static void Within(int seconds, Action work)
    {
        Exception? thrown = null;
        var t = new Thread(() =>
        {
            try { work(); }
            catch (Exception e) { thrown = e; }
        }) { IsBackground = true };
        t.Start();
        Assert.True(t.Join(TimeSpan.FromSeconds(seconds)), "stuck");
        if (thrown != null) throw new Xunit.Sdk.XunitException(thrown.ToString());
    }

    static int FailUntil(int who, int rounds, Func<int, bool> round)
    {
        int threw = 0;
        Assert.True(PyMemory.SetAllocator(&Allocate, &Release));
        try
        {
            for (int i = 0; i < rounds && threw < 5; i++)
            {
                Volatile.Write(ref leader, Environment.CurrentManagedThreadId);
                refused = 0;
                if (round(i)) threw++;
                else Assert.Equal(0, Volatile.Read(ref refused));
                Volatile.Write(ref failing, Nobody);
            }
        }
        finally
        {
            Volatile.Write(ref failing, Nobody);
            PyMemory.ResetAllocator();
        }
        return threw;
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

    static ulong After()
    {
        var w = SolverSimdTests.MixedPile(400, 3ul);
        try
        {
            for (int t = 0; t < 20; t++) w.Step(4);
            return w.Digest(3);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(TheLeader)]
    [InlineData(TheHelpers)]
    public void AStepThatRunsOutOfMemoryThrowsAndFreesItsWorkers(int who) => Within(120, () =>
    {
        ulong expected = After();
        int threw = FailUntil(who, 200, i =>
        {
            var w = SolverSimdTests.MixedPile(400, (ulong)i);
            try
            {
                w.Digest(4);
                Volatile.Write(ref failing, who);
                bool failed = Throws(() => w.Step(4));
                Volatile.Write(ref failing, Nobody);
                Assert.Equal(0, w.StepWorkersOut);
                return failed;
            }
            finally { w.Dispose(); }
        });
        Assert.True(threw > 0);
        Within(60, () => Assert.Equal(expected, After()));
    });

    [Fact]
    public void OneWorkerRunsEveryColorOfASolverPhase()
    {
        var a = SolverSimdTests.MixedPile(400, 11ul);
        var b = SolverSimdTests.MixedPile(400, 11ul);
        try
        {
            for (int t = 0; t < 30; t++)
            {
                a.Step();
                b.Step();
            }
            StepShared* x = a.Jobs(out _, out _, out int bodies, out _), y = b.Jobs(out _, out _, out _, out _);
            foreach (int phase in new[] { StepPhase.WarmStart, StepPhase.Solve, StepPhase.Relax })
            {
                var before = new ReadOnlySpan<byte>(x->States, bodies * sizeof(BodyState)).ToArray();
                StepShared.Run(x, phase, 0);
                StepShared.Colors(y, phase);
                var ran = new ReadOnlySpan<byte>(x->States, bodies * sizeof(BodyState));
                Assert.False(ran.SequenceEqual(before));
                Assert.True(ran.SequenceEqual(new ReadOnlySpan<byte>(y->States, bodies * sizeof(BodyState))));
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Theory]
    [InlineData(TheLeader)]
    [InlineData(TheHelpers)]
    public void JoinsLeaveWhenAnotherOneRunsOutOfMemory(int who) => Within(120, () =>
    {
        int threw = FailUntil(who, 200, i =>
        {
            var w = SolverSimdTests.MixedPile(400, (ulong)i);
            var p = &w;
            try
            {
                World.Open(p, 4);
                int helpers = 0;
                var threads = new Thread[3];
                Volatile.Write(ref failing, who);
                for (int k = 0; k < threads.Length; k++)
                {
                    threads[k] = new Thread(() =>
                    {
                        SpinWait.SpinUntil(() => p->StepJoined > 0);
                        if (Throws(() => World.Join(p))) Interlocked.Increment(ref helpers);
                    }) { IsBackground = true };
                    threads[k].Start();
                }
                bool failed = false;
                try { World.Join(p); }
                catch (Exception e) when (e is OutOfMemoryException || e is InvalidOperationException) { failed = true; }
                foreach (var t in threads) Assert.True(t.Join(TimeSpan.FromSeconds(30)), "a join is stuck");
                Volatile.Write(ref failing, Nobody);
                Assert.Equal(who == TheLeader || !failed, helpers == 0);
                return failed;
            }
            finally
            {
                Volatile.Write(ref failing, Nobody);
                w.Dispose();
            }
        });
        Assert.True(threw > 0);
    });
}
