using System;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

[Collection(nameof(Alone))]
public unsafe class StepTeamTests
{
    const int Ticks = 60;

    static ulong[] Serial(int seed)
    {
        var digests = new ulong[Ticks];
        var w = SolverSimdTests.MixedPile(400, (ulong)seed);
        try
        {
            for (int t = 0; t < Ticks; t++)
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

    static void RunJoins(World* world, int joins, int threads, bool late)
    {
        int next = 0;
        void Work()
        {
            while (Interlocked.Increment(ref next) <= joins) World.Join(world);
        }
        var pool = new Thread[threads - 1];
        for (int i = 0; i < pool.Length; i++)
        {
            int delay = late ? i : 0;
            pool[i] = new Thread(() =>
            {
                if (delay > 0) Thread.Sleep(delay);
                Work();
            });
            pool[i].Start();
        }
        Work();
        foreach (var t in pool) t.Join();
    }

    [Theory]
    [InlineData(1, 1, false)]
    [InlineData(4, 1, false)]
    [InlineData(64, 1, false)]
    [InlineData(4, 2, false)]
    [InlineData(4, 4, true)]
    [InlineData(8, 3, true)]
    [InlineData(64, 8, false)]
    public void JoinsFromAnyThreadsGiveTheSameBits(int workers, int threads, bool late)
    {
        var expected = Serial(workers);
        var w = SolverSimdTests.MixedPile(400, (ulong)workers);
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                World.Open(&w, workers);
                RunJoins(&w, workers, threads, late);
                Assert.Equal(expected[t], w.Digest());
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WorkersGrowWithTheAwakeBodies()
    {
        var small = SolverSimdTests.MixedPile(100, 1ul);
        var big = SolverSimdTests.MixedPile(1000, 1ul);
        try
        {
            Assert.Equal(1, small.WorkersFor(12));
            Assert.Equal(1 + big.AwakeCount / 250, big.WorkersFor(12));
            Assert.Equal(2, big.WorkersFor(2));
            Assert.Equal(1, big.WorkersFor(0));
        }
        finally
        {
            small.Dispose();
            big.Dispose();
        }
    }

    [Fact]
    public void MoreJoinsThanWorkersLeaveAtOnce()
    {
        var expected = Serial(5);
        var w = SolverSimdTests.MixedPile(400, 5ul);
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                World.Open(&w, 1 + t % 3);
                RunJoins(&w, 12, 6, false);
                Assert.Equal(expected[t], w.Digest());
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WorkerCountsMayChangeEveryStep()
    {
        var expected = Serial(7);
        var w = SolverSimdTests.MixedPile(400, 7ul);
        var counts = new[] { 3, 64, 1, 2, 9, 5 };
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                w.Step(counts[t % counts.Length]);
                Assert.Equal(expected[t], w.Digest(counts[(t + 1) % counts.Length]));
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void JoinedStepsAllocateNothingWarm()
    {
        var w = SolverSimdTests.MixedPile(400, 3ul);
        try
        {
            for (int t = 0; t < 200; t++)
            {
                World.Open(&w, 4);
                for (int i = 0; i < 4; i++) World.Join(&w);
            }
            long before = GC.GetAllocatedBytesForCurrentThread(), live = PyMemory.Live;
            for (int t = 0; t < 20; t++)
            {
                World.Open(&w, 4);
                for (int i = 0; i < 4; i++) World.Join(&w);
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.Equal(live, PyMemory.Live);
        }
        finally
        {
            w.Dispose();
        }
    }
}
