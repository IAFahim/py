using Py;
using Xunit;

namespace Py.Tests;

public class SleepTests
{
    static World Stack(int height, out int box)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        for (int i = 0; i < height; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f + i * 1.01f, 0f)), 1f, Filter.Default);
        return w;
    }

    static void Run(ref World w, int steps)
    {
        for (int i = 0; i < steps; i++) w.Step();
    }

    [Theory]
    [InlineData(-1f, 1)]
    [InlineData(1f, 4)]
    public void RelocatedStaticWakesOnlyTheNewlyOverlappingIsland(float side, int workers)
    {
        var w = Stack(1, out int box);
        try
        {
            int neighbor = w.AddDynamic(box, new Pose(Q.Identity, new V3(8f, 0.5f, 0f)), 1f, Filter.Default);
            int obstacle = w.AddStatic(box, new Pose(Q.Identity, new V3(side * 20f, 0.5f, 0f)), Filter.Default);
            int oldSupported = w.AddDynamic(box, new Pose(Q.Identity, new V3(side * 20f, 1.5f, 0f)), 1f, Filter.Default);
            Run(ref w, 240);
            Assert.True(w.IsSleeping(1));
            Assert.True(w.IsSleeping(neighbor));
            Assert.True(w.IsSleeping(oldSupported));
            var before = w.Bodies[1].Pose;
            var neighborBefore = w.Bodies[neighbor].Pose;
            var oldBefore = w.Bodies[oldSupported].Pose;
            w.SetStaticPose(obstacle, new Pose(Q.Identity, before.pos + new V3(side * 0.75f, 0f, 0f)));
            Assert.False(w.IsSleeping(1));
            Assert.True(w.IsSleeping(neighbor));
            Assert.False(w.IsSleeping(oldSupported));
            Assert.Equal(2, w.AwakeCount);
            for (int i = 0; i < 8; i++) w.Step(workers);
            Assert.True(side * (w.Bodies[1].Pose.pos.x - before.pos.x) < 0f);
            Assert.True(w.Bodies[oldSupported].Pose.pos.y < oldBefore.pos.y);
            Assert.True(w.IsSleeping(neighbor));
            Assert.Equal(neighborBefore, w.Bodies[neighbor].Pose);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void RestingStackFallsAsleepAndStopsMoving()
    {
        var w = Stack(3, out _);
        try
        {
            Run(ref w, 240);
            Assert.Equal(0, w.AwakeCount);
            for (int i = 1; i <= 3; i++)
            {
                Assert.True(w.IsSleeping(i));
                Assert.Equal(V3.Zero, w.Motions[i].Linear);
                Assert.Equal(V3.Zero, w.Motions[i].Angular);
            }
            var before = new Pose[4];
            for (int i = 1; i <= 3; i++) before[i] = w.Bodies[i].Pose;
            Run(ref w, 60);
            for (int i = 1; i <= 3; i++)
            {
                Assert.Equal(before[i].pos, w.Bodies[i].Pose.pos);
                Assert.Equal(before[i].rot, w.Bodies[i].Pose.rot);
            }
            Assert.Equal(0, w.ContactPointCount);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void NegativeSleepVelocityKeepsEverythingAwake()
    {
        var w = Stack(3, out _);
        w.Solver.SleepVelocity = -1f;
        try
        {
            Run(ref w, 240);
            Assert.Equal(3, w.AwakeCount);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void PushWakesTheWholeIsland()
    {
        var w = Stack(3, out _);
        try
        {
            Run(ref w, 240);
            Assert.Equal(0, w.AwakeCount);
            w.AddPush(new Push { Body = 3, VelocityChange = new V3(2f, 0f, 0f) });
            w.Step();
            Assert.Equal(3, w.AwakeCount);
            Assert.True(w.Motions[3].Linear.x > 1f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void FallingBodyWakesASleepingStack()
    {
        var w = Stack(2, out int box);
        try
        {
            Run(ref w, 240);
            Assert.Equal(0, w.AwakeCount);
            int drop = w.AddDynamic(box, new Pose(Q.Identity, new V3(0.3f, 6f, 0f)), 1f, Filter.Default);
            int woke = -1;
            for (int i = 0; i < 120 && woke < 0; i++)
            {
                w.Step();
                if (!w.IsSleeping(2)) woke = i;
            }
            Assert.InRange(woke, 30, 90);
            Assert.False(w.IsSleeping(1));
            Assert.False(w.IsSleeping(drop));
            Run(ref w, 400);
            Assert.True(w.Bodies[drop].Pose.pos.y > 2f);
            Assert.Equal(0, w.AwakeCount);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void RemovingTheSupportWakesTheBodiesAbove()
    {
        var w = Stack(3, out _);
        try
        {
            Run(ref w, 240);
            float y = w.Bodies[3].Pose.pos.y;
            w.Remove(1);
            Assert.Equal(2, w.AwakeCount);
            Run(ref w, 120);
            Assert.InRange(w.Bodies[3].Pose.pos.y, y - 1.1f, y - 0.9f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void SleepingBodiesKeepReportingStayWithoutLeaving()
    {
        var w = Stack(1, out _);
        w.BodyRef(1).Flags |= BodyFlags.ReportContacts;
        try
        {
            Run(ref w, 240);
            Assert.True(w.IsSleeping(1));
            for (int i = 0; i < 30; i++)
            {
                w.Step();
                Assert.Equal(1, w.Events.Length);
                Assert.Equal(ContactKind.Stay, w.Events[0].Kind);
                Assert.InRange(w.Events[0].Impulse, 9.81f / 60f * 0.9f, 9.81f / 60f * 1.1f);
            }
            w.Wake(1);
            Assert.False(w.IsSleeping(1));
            w.Step();
            Assert.Equal(ContactKind.Stay, w.Events[0].Kind);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void SleepingIsDeterministic()
    {
        var a = Stack(4, out int box);
        var b = Stack(4, out _);
        try
        {
            for (int i = 0; i < 400; i++)
            {
                if (i == 250)
                {
                    a.AddDynamic(box, new Pose(Q.Identity, new V3(0.2f, 8f, 0.1f)), 1f, Filter.Default);
                    b.AddDynamic(box, new Pose(Q.Identity, new V3(0.2f, 8f, 0.1f)), 1f, Filter.Default);
                }
                a.Step();
                b.Step();
                Assert.Equal(a.AwakeCount, b.AwakeCount);
            }
            for (int i = 0; i < a.BodyCount; i++)
            {
                Assert.Equal(a.Bodies[i].Pose.pos, b.Bodies[i].Pose.pos);
                Assert.Equal(a.Bodies[i].Pose.rot, b.Bodies[i].Pose.rot);
                Assert.Equal(a.Bodies[i].Flags, b.Bodies[i].Flags);
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }
}
