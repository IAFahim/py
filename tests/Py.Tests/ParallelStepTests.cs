using System;
using Py;
using Xunit;

namespace Py.Tests;

public class ParallelStepTests
{
    [Fact]
    public void FourWorkersGiveTheSameBitsAsOne()
    {
        var one = SolverSimdTests.MixedPile(300, 0x9e3779b97f4a7c15ul);
        var four = SolverSimdTests.MixedPile(300, 0x9e3779b97f4a7c15ul);
        try
        {
            for (int t = 0; t < 240; t++)
            {
                one.Step(1);
                four.Step(4);
                Assert.Equal(one.ManifoldCount, four.ManifoldCount);
                Assert.Equal(one.ContactPointCount, four.ContactPointCount);
                Assert.Equal(one.Events.Length, four.Events.Length);
                if (t % 40 == 39) SolverSimdTests.AssertSameBits(ref one, ref four);
            }
            SolverSimdTests.AssertSameBits(ref one, ref four);
        }
        finally
        {
            one.Dispose();
            four.Dispose();
        }
    }

    [Fact]
    public void ChangingTheWorkerCountBetweenStepsKeepsTheBits()
    {
        var one = SolverSimdTests.MixedPile(200, 12345ul);
        var mixed = SolverSimdTests.MixedPile(200, 12345ul);
        try
        {
            for (int t = 0; t < 180; t++)
            {
                one.Step();
                mixed.Step(1 + t % 5);
            }
            SolverSimdTests.AssertSameBits(ref one, ref mixed);
        }
        finally
        {
            one.Dispose();
            mixed.Dispose();
        }
    }

    [Fact]
    public void ScalarSolverAndOverflowColorMatchAcrossWorkers()
    {
        var one = SolverSimdTests.Plank(100);
        var three = SolverSimdTests.Plank(100);
        one.ScalarSolver = true;
        three.ScalarSolver = true;
        try
        {
            for (int t = 0; t < 120; t++)
            {
                one.Step(1);
                three.Step(3);
            }
            Assert.True(three.ColorLaneCount(World.MaxColors) > 0);
            SolverSimdTests.AssertSameBits(ref one, ref three);
        }
        finally
        {
            one.Dispose();
            three.Dispose();
        }
    }
}

[CollectionDefinition(nameof(Alone), DisableParallelization = true)]
public class Alone
{
}

[Collection(nameof(Alone))]
public class ParallelAllocationTests
{
    [Fact]
    public void WarmParallelStepsAllocateNothing()
    {
        var w = SolverSimdTests.MixedPile(300, 777ul);
        try
        {
            for (int t = 0; t < 120; t++) w.Step(4);
            long least = long.MaxValue;
            for (int r = 0; r < 400 && least > 0; r++)
            {
                long before = GC.GetTotalAllocatedBytes(true);
                for (int t = 0; t < 2; t++) w.Step(4);
                least = Math.Min(least, GC.GetTotalAllocatedBytes(true) - before);
            }
            Assert.Equal(0, least);
        }
        finally
        {
            w.Dispose();
        }
    }
}
