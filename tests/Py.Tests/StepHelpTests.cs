using System;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class StepHelpTests
{
    const int Ticks = 60;

    static readonly int[] Counts = { 1, 2, 3, 4, 8, 13, 64 };

    static ulong[] Serial(int seed, int ticks)
    {
        var digests = new ulong[ticks];
        var w = SolverSimdTests.MixedPile(400, (ulong)seed);
        try
        {
            for (int t = 0; t < ticks; t++)
            {
                w.Step();
                digests[t] = w.Digest();
            }
        }
        finally
        {
            w.Dispose();
        }
        return digests;
    }

    static World* Make(int seed)
    {
        var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
        *w = SolverSimdTests.MixedPile(400, (ulong)seed);
        return w;
    }

    static void Free(World* w)
    {
        w->Dispose();
        NativeMemory.Free(w);
    }

    static ulong Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    sealed class Helpers
    {
        readonly Thread[] threads;
        readonly World* world;
        volatile bool stop;
        long ran;

        public Helpers(World* world, int count, int seed)
        {
            this.world = world;
            threads = new Thread[count];
            for (int i = 0; i < count; i++)
            {
                ulong s = 0x9E3779B97F4A7C15ul * (ulong)(seed * 16 + i + 1);
                threads[i] = new Thread(() => Loop(s)) { IsBackground = true };
                threads[i].Start();
            }
        }

        public long Ran => Interlocked.Read(ref ran);

        void Loop(ulong s)
        {
            while (!stop)
            {
                ulong r = Next(ref s);
                switch ((int)(r % 8))
                {
                    case 0:
                        Thread.SpinWait((int)(r >> 40) % 2000);
                        break;
                    case 1:
                        Thread.Yield();
                        break;
                    case 2:
                        if ((r >> 20) % 16 == 0) Thread.Sleep(1);
                        break;
                    default:
                        for (int n = (int)(r >> 32) % 6; n >= 0; n--)
                            if (World.Help(world) > 0) Interlocked.Increment(ref ran);
                        break;
                }
            }
        }

        public void Stop()
        {
            stop = true;
            foreach (var t in threads) t.Join();
        }
    }

    static void StepUntilAHelperRuns(World* w, int seed, Helpers team)
    {
        var serial = Make(seed);
        try
        {
            for (int t = 0; t < Ticks; t++) serial->Step();
            for (int t = 0; t < 2000 && team.Ran == 0; t++)
            {
                World.Open(w, 64);
                Thread.Yield();
                World.Join(w);
                serial->Step();
                Assert.Equal(serial->Digest(), w->Digest());
            }
        }
        finally
        {
            Free(serial);
        }
    }

    [Theory]
    [InlineData(0, 1)]
    [InlineData(1, 2)]
    [InlineData(2, 3)]
    [InlineData(3, 4)]
    [InlineData(5, 5)]
    [InlineData(8, 6)]
    public void HelpersAtRandomGiveTheSameBits(int helpers, int seed)
    {
        var expected = Serial(seed, Ticks);
        var w = Make(seed);
        var team = new Helpers(w, helpers, seed);
        ulong pick = (ulong)seed * 0x2545F4914F6CDD1Dul + 1;
        int opened = 0;
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                ulong r = Next(ref pick);
                int workers = Counts[(int)(r % (ulong)Counts.Length)];
                if (workers > 1) opened++;
                switch ((int)(r >> 32) % 3)
                {
                    case 0:
                        World.Open(w, workers);
                        World.Join(w);
                        break;
                    case 1:
                        w->Step(workers);
                        break;
                    default:
                        World.Open(w, workers);
                        var follower = new Thread(() => World.Join(w));
                        follower.Start();
                        World.Join(w);
                        follower.Join();
                        break;
                }
                Assert.Equal(expected[t], (r >> 40) % 2 == 0 ? w->Digest() : w->Digest(workers));
            }
            if (helpers > 0 && opened > 10 && team.Ran == 0) StepUntilAHelperRuns(w, seed, team);
        }
        finally
        {
            team.Stop();
            Free(w);
        }
        if (helpers > 0 && opened > 10) Assert.True(team.Ran > 0);
    }

    [Theory]
    [InlineData(4, 4)]
    [InlineData(8, 64)]
    [InlineData(3, 2)]
    public void HelpersThatLeaveMidStepCannotHoldIt(int helpers, int workers)
    {
        var expected = Serial(9, Ticks);
        var w = Make(9);
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                World.Open(w, workers);
                var team = new Thread[helpers];
                for (int i = 0; i < helpers; i++)
                {
                    int quota = 1 + (t + i) % 3;
                    team[i] = new Thread(() =>
                    {
                        while (quota > 0)
                        {
                            int r = World.Help(w);
                            if (r < 0) return;
                            if (r > 0) quota--;
                        }
                    }) { IsBackground = true };
                    team[i].Start();
                }
                var leader = new Thread(() => World.Join(w)) { IsBackground = true };
                leader.Start();
                Assert.True(leader.Join(TimeSpan.FromSeconds(30)));
                foreach (var h in team) Assert.True(h.Join(TimeSpan.FromSeconds(30)));
                Assert.Equal(expected[t], w->Digest());
            }
        }
        finally
        {
            Free(w);
        }
    }

    [Fact]
    public void HelpSaysWhetherAStepIsOpen()
    {
        var w = Make(11);
        try
        {
            Assert.Equal(-1, World.Help(w));
            w->Step();
            Assert.Equal(-1, World.Help(w));
            w->Step(4);
            Assert.Equal(-1, World.Help(w));
            World.Open(w, 4);
            Assert.Equal(0, World.Help(w));
            World.Join(w);
            Assert.Equal(-1, World.Help(w));
            World.Open(w, 1);
            Assert.Equal(0, World.Help(w));
            World.Join(w);
            Assert.Equal(-1, World.Help(w));
        }
        finally
        {
            Free(w);
        }
    }

    [Fact]
    public void HelpAllocatesNothingWarm()
    {
        var w = Make(13);
        long helperBytes = -1, ran = 0;
        int phase = 0;
        var helper = new Thread(() =>
        {
            while (Volatile.Read(ref phase) == 0) World.Help(w);
            long before = GC.GetAllocatedBytesForCurrentThread();
            while (Volatile.Read(ref phase) == 1)
                if (World.Help(w) > 0) ran++;
            helperBytes = GC.GetAllocatedBytesForCurrentThread() - before;
        });
        helper.Start();
        try
        {
            for (int t = 0; t < 200; t++)
            {
                World.Open(w, 4);
                World.Join(w);
            }
            Volatile.Write(ref phase, 1);
            Thread.Sleep(5);
            long before = GC.GetAllocatedBytesForCurrentThread(), live = PyMemory.Live;
            for (int t = 0; t < 40; t++)
            {
                World.Open(w, 4);
                World.Join(w);
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.Equal(live, PyMemory.Live);
        }
        finally
        {
            Volatile.Write(ref phase, 2);
            helper.Join();
            Free(w);
        }
        Assert.Equal(0L, helperBytes);
    }
}
