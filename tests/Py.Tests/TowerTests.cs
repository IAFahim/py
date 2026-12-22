using System;
using Py;
using Xunit;

namespace Py.Tests;

public class TowerTests
{
    static World Tower(int height, int iterations, bool sleeping, float contactHertz, out int top, float stackScale = 0f)
    {
        var w = World.Create(height + 8);
        w.SolverIterations = iterations;
        w.Solver.ContactHertz = contactHertz;
        w.Solver.StackMassScale = stackScale;
        if (!sleeping) w.Solver.SleepVelocity = -1f;
        int g = w.Shapes.AddBox(V3.Zero, new V3(20f, 0.5f, 20f), Q.Identity);
        w.AddStatic(g, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        top = -1;
        for (int i = 0; i < height; i++) top = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f + i, 0f)), 1f, Filter.Default);
        return w;
    }

    static (float Sideways, float Drop) Run(int height, int iterations, bool sleeping, float contactHertz, int workers, float stackScale = 0f)
    {
        var w = Tower(height, iterations, sleeping, contactHertz, out int top, stackScale);
        try
        {
            for (int t = 0; t < 600; t++) w.Step(workers);
            var p = w.Bodies[top].Pose.pos;
            return (MathF.Sqrt(p.x * p.x + p.z * p.z), 0.5f + height - 1 - p.y);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(20)]
    [InlineData(25)]
    public void TowerStandsWithoutSleepingAtEightIterations(int height)
    {
        var (sideways, drop) = Run(height, 8, false, 0f, 1);
        Assert.InRange(sideways, 0f, 0.02f);
        Assert.InRange(drop, 0f, 0.05f);
    }

    [Fact]
    public void ExplicitContactHertzStillAppliesAtEightIterations()
    {
        var (defaultSideways, _) = Run(20, 8, false, 0f, 1);
        var (pinnedSideways, _) = Run(20, 8, false, 30f, 1);
        Assert.InRange(defaultSideways, 0f, 0.02f);
        Assert.True(pinnedSideways > 0.1f, pinnedSideways.ToString());
    }

    [Fact]
    public void TowerStandsWithDefaultSettings()
    {
        var (sideways, drop) = Run(20, 4, true, 0f, 1);
        Assert.InRange(sideways, 0f, 0.03f);
        Assert.InRange(drop, 0f, 0.12f);
    }

    [Fact]
    public void TowerIsBitIdenticalOnOneAndFourWorkers()
    {
        var a = Tower(20, 8, false, 0f, out int top);
        var b = Tower(20, 8, false, 0f, out _);
        try
        {
            for (int t = 0; t < 600; t++)
            {
                a.Step(1);
                b.Step(4);
            }
            for (int i = 0; i < a.BodyCount; i++)
            {
                Assert.Equal(a.Bodies[i].Pose, b.Bodies[i].Pose);
                Assert.Equal(a.Motions[i].Linear, b.Motions[i].Linear);
                Assert.Equal(a.Motions[i].Angular, b.Motions[i].Angular);
            }
            Assert.True(top > 0);
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    static World Pyramid(int baseCount, float stackScale, out int top)
    {
        var w = World.Create(baseCount * baseCount + 8);
        w.Solver.StackMassScale = stackScale;
        int g = w.Shapes.AddBox(V3.Zero, new V3(baseCount + 10f, 0.5f, baseCount + 10f), Q.Identity);
        w.AddStatic(g, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        top = -1;
        for (int row = 0; row < baseCount; row++)
        {
            int inRow = baseCount - row;
            for (int i = 0; i < inRow; i++) top = w.AddDynamic(box, new Pose(Q.Identity, new V3(i - (inRow - 1) * 0.5f, 0.5f + row, 0f)), 1f, Filter.Default);
        }
        return w;
    }

    [Theory]
    [InlineData(20)]
    [InlineData(30)]
    public void StackMassScaleHoldsTallTowersAtFourIterations(int height)
    {
        var (sideways, drop) = Run(height, 4, false, 0f, 1, 0.8f);
        Assert.InRange(sideways, 0f, 0.03f);
        Assert.InRange(drop, 0f, 0.1f);
    }

    [Fact]
    public void StackMassScaleLetsTheTowerPyramidAndPileSleep()
    {
        var w = Pyramid(20, 0.8f, out int top);
        var tower = Tower(20, 4, true, 0f, out int towerTop, 0.8f);
        try
        {
            var start = w.Bodies[top].Pose.pos;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                tower.Step();
            }
            Assert.Equal(0, w.AwakeCount);
            Assert.Equal(0, tower.AwakeCount);
            Assert.InRange(M.Length(w.Bodies[top].Pose.pos - start), 0f, 0.05f);
            Assert.InRange(tower.Bodies[towerTop].Pose.pos.y, 19.4f, 19.5f);
        }
        finally
        {
            w.Dispose();
            tower.Dispose();
        }
    }

    [Fact]
    public void StackMassScaleKeepsScalarSimdAndWorkerBits()
    {
        var a = Pyramid(10, 0.8f, out _);
        var b = Pyramid(10, 0.8f, out _);
        var c = Pyramid(10, 0.8f, out _);
        b.ScalarSolver = true;
        try
        {
            for (int t = 0; t < 300; t++)
            {
                a.Step(1);
                b.Step(1);
                c.Step(4);
            }
            for (int i = 0; i < a.BodyCount; i++)
            {
                Assert.Equal(a.Bodies[i].Pose, b.Bodies[i].Pose);
                Assert.Equal(a.Bodies[i].Pose, c.Bodies[i].Pose);
                Assert.Equal(a.Motions[i].Linear, b.Motions[i].Linear);
                Assert.Equal(a.Motions[i].Linear, c.Motions[i].Linear);
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
            c.Dispose();
        }
    }

    [Fact]
    public void StackMassScaleRoundTripsThroughSnapshots()
    {
        var w = Tower(5, 4, true, 0f, out _, 0.8f);
        var r = World.Create(16);
        try
        {
            var buffer = new byte[w.SnapshotSize];
            unsafe
            {
                fixed (byte* p = buffer)
                {
                    w.Capture(p);
                    r.Restore(p);
                }
            }
            Assert.Equal(0.8f, r.Solver.StackMassScale);
            Assert.Equal(0.8f, r.Solver.StackMassScaleOr);
            Assert.Equal(1f, new SolverSettings().StackMassScaleOr);
            Assert.Equal(1f, new SolverSettings { StackMassScale = 1.5f }.StackMassScaleOr);
        }
        finally
        {
            w.Dispose();
            r.Dispose();
        }
    }
}
