using System;
using Py;
using Py.Vehicles;
using Xunit;

namespace Py.Vehicles.Tests;

public class RaceTests
{
    static Gate[] Square()
    {
        var gates = new Gate[4];
        for (int i = 0; i < 4; i++)
        {
            float a = i * M.HalfPi;
            var rot = M.AxisAngle(V3.Up, a);
            var pos = rot * new V3(0f, 1f, -20f);
            gates[i] = new Gate(new Pose(rot * M.AxisAngle(V3.Up, -M.HalfPi), pos), 5f, 3f);
        }
        return gates;
    }

    static V3 OnCircle(float angle) => new V3(-20f * M.Sin(angle), 0.5f, -20f * M.Cos(angle));

    [Fact]
    public void AGateCountsOnlyForwardCrossingsInsideItsFrame()
    {
        var g = new Gate(Pose.Identity, 2f, 1f);
        Assert.True(Race.Crossed(g, new V3(0f, 0f, -1f), new V3(0.5f, 0.5f, 1f)));
        Assert.False(Race.Crossed(g, new V3(0f, 0f, 1f), new V3(0f, 0f, -1f)));
        Assert.False(Race.Crossed(g, new V3(3f, 0f, -1f), new V3(3f, 0f, 1f)));
        Assert.False(Race.Crossed(g, new V3(0f, 2f, -1f), new V3(0f, 2f, 1f)));
        Assert.False(Race.Crossed(g, new V3(0f, 0f, -2f), new V3(0f, 0f, -1f)));
    }

    [Fact]
    public void LapsCountGatesInOrderAndRankingFollowsProgress()
    {
        var gates = Square();
        var progress = new RaceProgress[3];
        var positions = new V3[3];
        var order = new int[3];
        float[] speed = { 0.031f, 0.030f, -0.03f };
        float[] angle = { -0.05f, -0.06f, -0.05f };
        for (int i = 0; i < 3; i++) positions[i] = OnCircle(angle[i]);
        long tick = 0;
        while (progress[0].Lap <= 2 && tick < 5000)
        {
            tick++;
            for (int i = 0; i < 3; i++)
            {
                var from = positions[i];
                angle[i] += speed[i];
                positions[i] = OnCircle(angle[i]);
                Race.Advance(gates, ref progress[i], from, positions[i], tick);
            }
        }
        Assert.Equal(3, progress[0].Lap);
        Assert.Equal(1, progress[0].Next);
        Assert.Equal(0, progress[2].Lap);
        Assert.Equal(0, progress[2].Next);
        Assert.True(Race.Finished(progress[0], 2));
        Assert.False(Race.Finished(progress[1], 2));
        Race.Rank(gates, progress, positions, 2, order);
        Assert.Equal(new[] { 0, 1, 2 }, order);
        Assert.Equal(2 * 4 + 1, Race.Score(progress[0], 4));
        var respawn = Race.Respawn(gates, progress[0]);
        Assert.Equal(gates[0].Pose.pos, respawn.pos);
    }

    [Fact]
    public void LapLimitedAdvanceFreezesTheFinishTickAndRanks()
    {
        Gate[] gates = { new Gate(Pose.Identity, 2f, 1f) };
        var progress = new RaceProgress[2];
        var positions = new V3[2];
        var order = new int[2];
        for (int i = 0; i < 2; i++)
        {
            Assert.True(Race.Advance(gates, ref progress[i], V3.Back, V3.Forward, 5, 1));
            Assert.False(Race.Advance(gates, ref progress[i], V3.Back, V3.Forward, 5, 1));
            Assert.False(Race.Advance(gates, ref progress[i], V3.Back, V3.Forward, 4, 1));
            Assert.True(Race.Advance(gates, ref progress[i], V3.Back, V3.Forward, 10 + i, 1));
        }
        Assert.False(Race.Advance(gates, ref progress[0], V3.Back, V3.Forward, 20, 1));
        Assert.Equal(10, progress[0].LastTick);
        Assert.Equal(2, progress[0].Lap);
        Race.Rank(gates, progress, positions, 1, order);
        Assert.Equal(new[] { 0, 1 }, order);
        Assert.True(Race.Advance(gates, ref progress[0], V3.Back, V3.Forward, 20));
    }

    [Fact]
    public void RankBreaksTiesByDistanceThenFinishTickThenIndex()
    {
        var gates = Square();
        var progress = new RaceProgress[4];
        for (int i = 0; i < 4; i++) progress[i] = new RaceProgress { Lap = 1, Next = 2 };
        var positions = new[] { gates[2].Pose.pos + new V3(9f, 0f, 0f), gates[2].Pose.pos + new V3(3f, 0f, 0f), gates[2].Pose.pos + new V3(3f, 0f, 0f), gates[2].Pose.pos };
        var order = new int[4];
        Race.Rank(gates, progress, positions, 3, order);
        Assert.Equal(new[] { 3, 1, 2, 0 }, order);
        progress[0] = new RaceProgress { Lap = 4, Next = 1, LastTick = 900 };
        progress[2] = new RaceProgress { Lap = 4, Next = 1, LastTick = 800 };
        Race.Rank(gates, progress, positions, 3, order);
        Assert.Equal(new[] { 2, 0, 3, 1 }, order);
        Assert.True(Race.OutOfBounds(new Aabb(new V3(-50f), new V3(50f)), new V3(0f, -60f, 0f)));
        Assert.False(Race.OutOfBounds(new Aabb(new V3(-50f), new V3(50f)), V3.Zero));
        Assert.Equal(0f, Race.Remaining(gates, progress[3], gates[2].Pose.pos));
    }
}
