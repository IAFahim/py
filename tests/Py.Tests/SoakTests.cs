using System;
using Py;
using Py.Character;
using Py.Golden;
using Xunit;

namespace Py.Tests;

public unsafe class SoakTests
{
    const int Ticks = 1200;

    static string Explain(Soak s, int code, int which, float value, int tick) => $"tick {tick} invariant {code} at {which} value {value}";

    static void Frame(Soak s, out ulong world, out ulong parts)
    {
        s.Frame();
        s.Digests(out world, out parts);
    }

    static ulong[] Reference()
    {
        var d = new ulong[Ticks * 2];
        using var s = new Soak(1);
        for (int t = 0; t < Ticks; t++) Frame(s, out d[2 * t], out d[2 * t + 1]);
        return d;
    }

    [Fact]
    public void FullWorldStaysSaneAndOneAndFourThreadedWorkersAgreeEveryTick()
    {
        using var one = new Soak(1);
        using var four = new Soak(4, true);
        for (int t = 0; t < Ticks; t++)
        {
            Frame(one, out ulong a0, out ulong a1);
            Frame(four, out ulong b0, out ulong b1);
            Assert.True(a0 == b0, $"world digest differs at tick {t}");
            Assert.True(a1 == b1, $"subsystem digest differs at tick {t}: walls {one.Walls.Digest() == four.Walls.Digest()} shots {one.Shots.Digest() == four.Shots.Digest()} cloth {one.Cloth.Digest() == four.Cloth.Digest()} characters {one.CharacterHash() == four.CharacterHash()} vehicles {one.VehicleHash() == four.VehicleHash()}");
            int code = one.CheckInvariants(out int which, out float value);
            Assert.True(code == 0, Explain(one, code, which, value, t));
            code = four.CheckInvariants(out which, out value);
            Assert.True(code == 0, Explain(four, code, which, value, t));
        }

        ref var w = ref one.World;
        Assert.True(one.BreakTickA > 0 && one.BreakTickA < Soak.BreakTick, $"wall A broke at {one.BreakTickA}");
        Assert.Equal(Soak.BreakTick + 1, one.BreakTickB);
        Assert.True(one.DestructibleHits > 50);
        Assert.Equal(one.PyramidIds.Length, one.SleepingBeforeBlast);
        Assert.Equal(one.PyramidIds.Length, one.AwakeAfterBlast);
        Assert.True(one.MaxSleeping > 40);
        foreach (var m in new[] { PlatformerMode.Ground, PlatformerMode.Air, PlatformerMode.Dash, PlatformerMode.Swim, PlatformerMode.Rope, PlatformerMode.Glide })
            Assert.True(one.ModesSeen[(int)m] > 0, $"mode {m} never used");
        Assert.True(one.MaxProjectiles > 300 && one.ProjectileHitCount > 3000, $"{one.MaxProjectiles} alive, {one.ProjectileHitCount} hits");
        Assert.True(one.MaxJointError < 0.1f, $"joint error {one.MaxJointError}");
        Assert.True(one.MaxSpeed < 60f, $"max speed {one.MaxSpeed}");
        Assert.True(one.MaxBulletEnergy <= one.LaunchEnergy * 1.01f);
        Assert.Equal(0, one.BulletsThrough);
        Assert.Equal(0, one.NetMismatch);
        Assert.True(one.DeltaChecks == Ticks / 60 && one.DeltaBytes < one.DeltaRaw / 2, $"{one.DeltaChecks} deltas, {one.DeltaBytes} of {one.DeltaRaw} B");
        Assert.True(one.NetPackets == Ticks / 2 && one.LagHitCount > 1000);
        for (int i = 0; i < one.PlanetProps.Length; i++)
        {
            float r = M.Distance(w.Bodies[one.PlanetProps.Ptr[i]].Pose.pos, Soak.PlanetCenter);
            Assert.True(r > Soak.PlanetRadius && r < Soak.PlanetRadius + 1f, $"planet prop {i} at r {r}");
        }
        var boat = w.Bodies[one.Boat].Pose;
        Assert.True(boat.pos.y > -1f && boat.pos.y < 0.5f && (boat.rot * V3.Up).y > 0.9f, $"boat y {boat.pos.y}");
        for (int c = 0; c < Soak.Cars; c++)
        {
            var p = w.Bodies[one.CarIds.Ptr[c]].Pose;
            Assert.True((p.rot * V3.Up).y > 0.8f, $"car {c} rolled over");
        }
        float crate = w.Bodies[one.HangingCrate].Pose.pos.y;
        Assert.True(crate > 7f && crate < 7.6f, $"hanging crate at {crate}");
        for (int i = 0; i < one.Rocks.Length; i++) Assert.True(w.Bodies[one.Rocks.Ptr[i]].Pose.pos.y < 1f);
    }

    [Fact]
    public void EverySubsystemCapturedAtTwoTicksResimulatesIdenticallyIntoTheSameAndFreshObjects()
    {
        var reference = Reference();
        using var s = new Soak(1);
        Soak.Snapshot? at300 = null, at800 = null;
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                Frame(s, out _, out _);
                if (s.World.Tick == 300) at300 = s.Capture();
                if (s.World.Tick == 800) at800 = s.Capture();
            }
            Assert.NotNull(at300);
            Assert.NotNull(at800);
            Replay(s, at300!, reference);
            Replay(s, at800!, reference);
            using (var fresh = new Soak(1)) Replay(fresh, at300!, reference);
            using (var fresh = new Soak(4)) Replay(fresh, at800!, reference);
            using (var fresh = new Soak(4, true)) Replay(fresh, at300!, reference);
        }
        finally
        {
            at300?.Dispose();
            at800?.Dispose();
        }
    }

    static void Replay(Soak s, Soak.Snapshot snap, ulong[] reference)
    {
        s.Restore(snap);
        Assert.Equal(snap.Tick, s.World.Tick);
        for (long t = snap.Tick; t < Ticks; t++)
        {
            Frame(s, out ulong a, out ulong b);
            Assert.True(a == reference[2 * t], $"world digest differs at tick {t} after restoring tick {snap.Tick}");
            Assert.True(b == reference[2 * t + 1], $"subsystem digest differs at tick {t} after restoring tick {snap.Tick}");
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void WarmFullFrameAllocatesNothing(int workers)
    {
        using var s = new Soak(workers);
        for (int t = 0; t < 560; t++) Frame(s, out _, out _);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int t = 0; t < 100; t++) Frame(s, out _, out _);
        long after = GC.GetAllocatedBytesForCurrentThread();
        Assert.Equal(Soak.BreakTick + 1, s.BreakTickB);
        Assert.Equal(0L, after - before);
    }
}
