using System;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class StepPoolEndTests
{
    static World Make(int seed)
    {
        var w = World.Create(64);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        var r = new FuzzRng((ulong)seed);
        w.AddStatic(box, new Pose(Q.Identity, new V3(0f, -1f, 0f)), Filter.Default);
        for (int i = 0; i < 40; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(r.R(-4f, 4f), r.R(0f, 6f), r.R(-4f, 4f))), 1f, Filter.Default);
        return w;
    }

    [Fact]
    public void EveryWorkerHasLeftWhenAStepReturns()
    {
        for (int round = 0; round < 200; round++)
        {
            var w = Make(round);
            try
            {
                w.Step(4);
                Assert.Equal(0, w.StepWorkersOut);
            }
            finally
            {
                w.Dispose();
            }
        }
    }

    [Fact]
    public void WorldsMadeAndFreedAroundParallelStepsKeepTheirBits()
    {
        ulong expected;
        {
            var w = Make(7);
            for (int t = 0; t < 30; t++) w.Step(1);
            expected = w.Digest();
            w.Dispose();
        }
        int bad = 0;
        var threads = new Thread[2];
        for (int k = 0; k < threads.Length; k++)
        {
            threads[k] = new Thread(() =>
            {
                for (int round = 0; round < 40; round++)
                {
                    var keep = Make(7);
                    for (int t = 0; t < 30; t++)
                    {
                        var temp = Make(round + t);
                        temp.Step(4);
                        temp.Dispose();
                        keep.Step(1);
                    }
                    if (keep.Digest() != expected) Interlocked.Increment(ref bad);
                    keep.Dispose();
                }
            });
            threads[k].Start();
        }
        foreach (var t in threads) t.Join();
        Assert.Equal(0, bad);
    }
}
