using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class RewindTests
{
    static World Lane(out int target, out int driver)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        target = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
        driver = w.AddDynamic(box, new Pose(Q.Identity, new V3(-6f, 0.5f, 0f)), 1f, Filter.Default);
        w.AddDynamic(box, new Pose(Q.Identity, new V3(20f, 0.5f, 20f)), 1f, Filter.Default);
        return w;
    }

    static void Drive(ref World w, int driver, int tick, int start)
    {
        if (tick == start) w.AddPush(new Push { Body = driver, VelocityChange = new V3(9f, 0f, 0f) });
    }

    [Fact]
    public void ReplayAfterASleepingBodyMovedAndSleptElsewhereWakesItAgain()
    {
        const int settle = 120, first = 30, second = 200, length = 420;
        var w = Lane(out int target, out int driver);
        var other = Lane(out _, out _);
        byte* snap = null;
        try
        {
            for (int i = 0; i < settle; i++) w.Step();
            Assert.True(w.IsSleeping(target));
            Assert.True(w.IsSleeping(driver));
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            var at = w.BodyRef(target).Pose.pos;
            var digests = new ulong[length];
            for (int i = 0; i < length; i++)
            {
                Drive(ref w, driver, i, first);
                if (i == second) w.AddPush(new Push { Body = target, VelocityChange = new V3(0f, 0f, 6f) });
                w.Step();
                digests[i] = w.Digest();
            }
            Assert.True(w.IsSleeping(target));
            Assert.True(M.Length(w.BodyRef(target).Pose.pos - at) > 2f, w.BodyRef(target).Pose.pos.ToString());
            w.Restore(snap);
            for (int i = 0; i < length; i++)
            {
                Drive(ref w, driver, i, first);
                if (i == second) w.AddPush(new Push { Body = target, VelocityChange = new V3(0f, 0f, 6f) });
                w.Step();
                Assert.Equal(digests[i], w.Digest());
            }
            other.Restore(snap);
            for (int i = 0; i < length; i++)
            {
                Drive(ref other, driver, i, first);
                if (i == second) other.AddPush(new Push { Body = target, VelocityChange = new V3(0f, 0f, 6f) });
                other.Step();
                Assert.Equal(digests[i], other.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }

    static World Scatter(int count)
    {
        var w = World.Create(count + 16);
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(80f, 0.5f, 80f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x2545F4914F6CDD1Dul;
        for (int i = 0; i < count; i++)
        {
            float x = (Next(ref s) - 0.5f) * 40f, z = (Next(ref s) - 0.5f) * 40f, y = 0.5f + Next(ref s) * 30f;
            w.AddDynamic(box, new Pose(Q.Identity, new V3(x, y, z)), 1f, Filter.Default);
        }
        return w;
    }

    static float Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return (s >> 40) * (1f / (1 << 24));
    }

    [Fact]
    public void RemovingBodiesAfterARewindWakesTheSameNeighboursWhateverTheTreeShape()
    {
        const int count = 400, settle = 300, length = 60;
        var w = Scatter(count);
        var other = Scatter(count);
        byte* snap = null;
        try
        {
            for (int i = 0; i < settle; i++) w.Step();
            Assert.True(w.AwakeCount < count / 4, w.AwakeCount.ToString());
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            var digests = new ulong[length];
            for (int i = 0; i < length; i++)
            {
                if (i % 6 == 2) w.Remove(1 + i * 5);
                w.Step();
                digests[i] = w.Digest();
            }
            other.Restore(snap);
            for (int i = 0; i < length; i++)
            {
                if (i % 6 == 2) other.Remove(1 + i * 5);
                other.Step();
                Assert.Equal(digests[i], other.Digest());
            }
            w.Restore(snap);
            for (int i = 0; i < length; i++)
            {
                if (i % 6 == 2) w.Remove(1 + i * 5);
                w.Step(3);
                Assert.Equal(digests[i], w.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }

    struct Ids : IBodyCollector
    {
        public List<int> List;

        public bool Add(int body)
        {
            List.Add(body);
            return true;
        }
    }

    [Fact]
    public void OverlapAabbReturnsOnlyBodiesWhoseBoundsOverlap()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            for (int i = 0; i < 3; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(i * 10f, 5f, 0f)), 1f, Filter.Default);
            w.UpdateBroadphase();
            var c = new Ids { List = new List<int>() };
            w.OverlapAabb(new Aabb(new V3(-1f, 4f, -1f), new V3(1f, 6f, 1f)), Filter.Default, ref c);
            Assert.Equal(new[] { 0 }, c.List.ToArray());
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void TransitionsIndexEveryEnterAndLeaveEventInOrder()
    {
        var w = Scatter(120);
        try
        {
            for (int i = 0; i < w.Bodies.Length; i++) w.BodyRef(i).Flags |= BodyFlags.ReportContacts;
            int enters = 0, leaves = 0, stays = 0;
            for (int t = 0; t < 240; t++)
            {
                if (t == 150) w.AddPush(new Push { Body = 7, VelocityChange = new V3(0f, 12f, 0f) });
                w.Step();
                int k = 0;
                for (int e = 0; e < w.Events.Length; e++)
                {
                    byte kind = w.Events[e].Kind;
                    if (kind == ContactKind.Stay)
                    {
                        stays++;
                        continue;
                    }
                    if (kind == ContactKind.Enter) enters++;
                    else leaves++;
                    Assert.True(k < w.Transitions.Length);
                    Assert.Equal(e, w.Transitions[k++]);
                }
                Assert.Equal(k, w.Transitions.Length);
            }
            Assert.True(enters > 100 && leaves > 0 && stays > 1000, $"{enters} {leaves} {stays}");
            byte* snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            w.Restore(snap);
            NativeMemory.Free(snap);
            Assert.Equal(0, w.Events.Length);
            Assert.Equal(0, w.Transitions.Length);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void RestoreRefitsTheDynamicTreeWhenTheSameBodiesAreAliveAndRebuildsItOtherwise()
    {
        var w = SnapshotTests.Pile(60, 0);
        var other = SnapshotTests.Pile(60, 0);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            ulong d = w.Digest();
            var probe = w.BodyRef(30).Pose.pos;
            var ray = new RayInput(probe + new V3(0f, 0f, -30f), probe + new V3(0f, 0f, 30f), Filter.Default);
            Assert.True(w.CastRay(ray, out var before));
            for (int i = 0; i < 3; i++) w.Step();
            w.DynamicTree.Nodes.Ptr[0].First = 777;
            float built = w.DynamicTree.BuiltCost;
            w.Restore(snap);
            Assert.Equal(d, w.Digest());
            if (w.DynamicTree.BuiltCost == built) Assert.Equal(777, w.DynamicTree.Nodes.Ptr[0].First);
            Assert.True(w.CastRay(ray, out var after));
            Assert.Equal(before.Body, after.Body);
            Assert.Equal(before.Fraction, after.Fraction);

            w.Remove(30);
            w.Step();
            w.DynamicTree.Nodes.Ptr[0].First = 777;
            w.Restore(snap);
            Assert.NotEqual(777, w.DynamicTree.Nodes.Ptr[0].First);
            Assert.True(w.CastRay(ray, out after));
            Assert.Equal(before.Body, after.Body);

            other.Restore(snap);
            Assert.True(other.CastRay(ray, out after));
            Assert.Equal(before.Body, after.Body);
            for (int i = 0; i < 30; i++)
            {
                w.Step();
                other.Step();
                Assert.Equal(w.Digest(), other.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ParallelRestoreMatchesSerialRestoreIntoAnyWorld()
    {
        var w = SnapshotTests.Pile(100, 3);
        var reference = SnapshotTests.Pile(100, 3);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 30; i++) w.Step();
            w.AddPush(new Push { Body = 40, VelocityChange = new V3(1f, 2f, 0f) });
            w.ForceX[41] = 3f;
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            ulong d = w.Digest();
            reference.Restore(snap);
            var digests = new ulong[20];
            for (int i = 0; i < digests.Length; i++)
            {
                reference.Step();
                digests[i] = reference.Digest();
            }
            for (int workers = 1; workers <= 5; workers++)
            {
                for (int shape = 0; shape < 3; shape++)
                {
                    var target = shape == 0 ? SnapshotTests.Pile(140, 5) : shape == 1 ? SnapshotTests.Pile(20, 0) : SnapshotTests.Pile(100, 3);
                    try
                    {
                        if (shape == 2)
                            for (int i = 0; i < 50; i++) target.Step();
                        target.Restore(snap, workers);
                        Assert.Equal(d, target.Digest());
                        for (int i = 0; i < digests.Length; i++)
                        {
                            target.Step(workers);
                            Assert.Equal(digests[i], target.Digest());
                        }
                    }
                    finally
                    {
                        target.Dispose();
                    }
                }
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            reference.Dispose();
            w.Dispose();
        }
    }
}
