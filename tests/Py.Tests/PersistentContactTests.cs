using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class PersistentContactTests
{
    static World Boxes(int count, bool persist)
    {
        int layers = 4;
        int side = (int)MathF.Ceiling(MathF.Sqrt(count / (float)layers));
        var w = World.Create(count + 16);
        w.Solver.PersistentContacts = persist;
        float extent = side * 0.6f + 10f;
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(extent, 0.5f, extent), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x9E3779B97F4A7C15ul;
        for (int i = 0; i < count; i++)
        {
            int layer = i / (side * side);
            int cell = i % (side * side);
            int x = cell % side, z = cell / side;
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float j0 = ((s >> 40) * (1f / 16777216f) - 0.5f) * 0.2f;
            float j1 = (((s >> 16) & 0xffffff) * (1f / 16777216f) - 0.5f) * 0.2f;
            var pos = new V3((x - side * 0.5f) * 1.2f + j0, 0.6f + layer * 1.3f, (z - side * 0.5f) * 1.2f + j1);
            var rot = M.Normalize(M.EulerXyz(new V3(j0 * 0.5f, j1 * 3f, j1 * 0.5f)));
            w.AddDynamic(box, new Pose(rot, pos), 1f, Filter.Default);
        }
        return w;
    }

    static World Mixed(int count, ulong seed)
    {
        var w = SolverSimdTests.MixedPile(count, seed);
        w.Solver.PersistentContacts = true;
        return w;
    }

    static int Reused(in World w)
    {
        int n = 0;
        for (int i = 0; i < w.ContactCache.Length; i++) if (w.ContactCache[i].Age > 0) n++;
        for (int i = 0; i < w.GapCache.Length; i++) if (w.GapCache[i].Age > 0) n++;
        return n;
    }

    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    [Fact]
    public void PersistentContactsAreOnByDefaultAndCanBeTurnedOff()
    {
        Assert.True(new SolverSettings().PersistentContacts);
        Assert.Equal(0.001f, new SolverSettings().PersistentDistanceOr);
        Assert.Equal(0.001f, new SolverSettings().PersistentAngleOr);
        var settings = new SolverSettings { DisablePersistentContacts = true };
        Assert.False(settings.PersistentContacts);
        settings.PersistentContacts = true;
        Assert.False(settings.DisablePersistentContacts);
        var created = World.Create(64);
        Assert.True(created.Solver.PersistentContacts);
        created.Dispose();
        var on = Boxes(200, true);
        var byDefault = Boxes(200, true);
        var off = Boxes(200, false);
        byDefault.Solver = default;
        try
        {
            Assert.Equal(on.SnapshotSize, byDefault.SnapshotSize);
            Assert.Equal(off.SnapshotSize, on.SnapshotSize - 64);
            for (int t = 0; t < 90; t++)
            {
                on.Step(1);
                byDefault.Step(4);
                off.Step(4);
                Assert.Equal(on.Digest(), byDefault.Digest());
            }
            Assert.True(Reused(byDefault) > 0);
            Assert.Equal(0, off.ContactCache.Length);
            Assert.Equal(0, off.GapCache.Length);
        }
        finally
        {
            on.Dispose();
            byDefault.Dispose();
            off.Dispose();
        }
    }

    [Fact]
    public void OffKeepsTheCachesEmptyAndTheSnapshotLayoutOfMain()
    {
        var w = Boxes(200, false);
        var on = Boxes(200, true);
        try
        {
            int sizeBefore = w.SnapshotSize;
            Assert.Equal(sizeBefore, on.SnapshotSize - 64);
            for (int t = 0; t < 90; t++)
            {
                w.Step();
                on.Step();
            }
            Assert.Equal(0, w.ContactCache.Length);
            Assert.Equal(0, w.GapCache.Length);
            Assert.True(on.ContactCache.Length > 0);
            Assert.True(on.GapCache.Length > 0);
            Assert.True(Reused(on) > 0);
            on.Solver.PersistentContacts = false;
            Assert.True(on.SnapshotSize > w.SnapshotSize);
            on.Step();
            Assert.Equal(0, on.ContactCache.Length);
            Assert.Equal(0, on.GapCache.Length);
        }
        finally
        {
            w.Dispose();
            on.Dispose();
        }
    }

    [Fact]
    public void FourWorkersGiveTheSameBitsAsOne()
    {
        var one = Mixed(300, 0x9e3779b97f4a7c15ul);
        var four = Mixed(300, 0x9e3779b97f4a7c15ul);
        var b1 = Boxes(400, true);
        var b4 = Boxes(400, true);
        try
        {
            int reused = 0;
            for (int t = 0; t < 300; t++)
            {
                one.Step(1);
                four.Step(t % 3 == 2 ? 3 : 4);
                b1.Step(1);
                b4.Step(4);
                Assert.Equal(one.Digest(), four.Digest(4));
                Assert.Equal(b1.Digest(), b4.Digest(4));
                reused += Reused(one) + Reused(b1);
            }
            Assert.True(reused > 10000, reused.ToString());
            SolverSimdTests.AssertSameBits(ref one, ref four);
        }
        finally
        {
            one.Dispose();
            four.Dispose();
            b1.Dispose();
            b4.Dispose();
        }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void RewindReplaysBitForBitInTheSameAndAnotherWorld(int workers)
    {
        const int settle = 70, length = 150;
        var w = Mixed(250, 777ul);
        var other = Mixed(250, 778ul);
        byte* snap = null;
        try
        {
            w.Solver.PersistentDistance = 0.008f;
            w.Solver.PersistentFrames = 12;
            for (int t = 0; t < settle; t++) w.Step(workers);
            Assert.True(Reused(w) > 0);
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            var digests = new ulong[length];
            for (int t = 0; t < length; t++)
            {
                if (t % 17 == 3) w.AddPush(new Push { Body = 1 + t % 200, VelocityChange = new V3(0.5f, 2f, -0.3f) });
                w.Step(workers);
                digests[t] = w.Digest();
            }
            w.Restore(snap, workers);
            Assert.Equal(0.008f, w.Solver.PersistentDistance);
            Assert.Equal(12, w.Solver.PersistentFrames);
            for (int t = 0; t < length; t++)
            {
                if (t % 17 == 3) w.AddPush(new Push { Body = 1 + t % 200, VelocityChange = new V3(0.5f, 2f, -0.3f) });
                w.Step(workers);
                Assert.Equal(digests[t], w.Digest());
            }
            other.Solver.PersistentContacts = false;
            for (int t = 0; t < 5; t++) other.Step();
            other.Restore(snap, 5 - workers);
            Assert.True(other.Solver.PersistentContacts);
            for (int t = 0; t < length; t++)
            {
                if (t % 17 == 3) other.AddPush(new Push { Body = 1 + t % 200, VelocityChange = new V3(0.5f, 2f, -0.3f) });
                other.Step(5 - workers);
                Assert.Equal(digests[t], other.Digest(workers));
            }
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            w.Dispose();
            other.Dispose();
        }
    }

    [Fact]
    public void RestoringASnapshotWithoutTheOptionTurnsItOff()
    {
        var off = Boxes(100, false);
        var on = Boxes(100, true);
        byte* snap = null;
        try
        {
            for (int t = 0; t < 40; t++)
            {
                off.Step();
                on.Step();
            }
            snap = (byte*)NativeMemory.Alloc((nuint)off.SnapshotSize);
            off.Capture(snap);
            ulong digest = off.Digest();
            on.Restore(snap);
            Assert.False(on.Solver.PersistentContacts);
            Assert.Equal(0, on.ContactCache.Length);
            Assert.Equal(0, on.GapCache.Length);
            Assert.Equal(off.SnapshotSize, on.SnapshotSize);
            Assert.Equal(digest, on.Digest());
            for (int t = 0; t < 30; t++)
            {
                off.Step();
                on.Step();
                Assert.Equal(off.Digest(), on.Digest());
            }
        }
        finally
        {
            if (snap != null) NativeMemory.Free(snap);
            off.Dispose();
            on.Dispose();
        }
    }

    [Fact]
    public void TowerOfTenStandsFor600Ticks()
    {
        var w = World.Create();
        try
        {
            w.Solver.PersistentContacts = true;
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            var ids = new int[10];
            for (int i = 0; i < 10; i++) ids[i] = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f + i, 0f)), 1f, Filter.Default);
            int reused = 0;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                reused += Reused(w);
            }
            Assert.True(reused > 100, reused.ToString());
            for (int i = 0; i < 10; i++)
            {
                var p = w.Bodies[ids[i]].Pose;
                Assert.InRange(MathF.Sqrt(p.pos.x * p.pos.x + p.pos.z * p.pos.z), 0f, 0.02f);
                Assert.InRange(p.pos.y, 0.5f + i - 0.03f, 0.5f + i + 0.01f);
                Assert.InRange(Angle(p.rot, Q.Identity), 0f, 0.01f);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void PileSettlesAndSleeps()
    {
        var w = Boxes(400, true);
        try
        {
            for (int t = 0; t < 600; t++) w.Step(2);
            Assert.Equal(0, w.AwakeCount);
            for (int i = 1; i < w.BodyCount; i++)
            {
                var p = w.Bodies[i].Pose.pos;
                Assert.True(float.IsFinite(p.y) && p.y > 0.45f && p.y < 4f, $"{i} {p}");
                Assert.True(M.Length(w.Motions[i].Linear) < 0.05f);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void FastBodyStillStopsAtAThinWall(int which)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Solver.PersistentContacts = true;
            int wall = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 3f, 3f), Q.Identity);
            w.AddStatic(wall, new Pose(Q.Identity, new V3(5f, 0f, 0f)), Filter.Default);
            int shape = which == 0 ? w.Shapes.AddSphere(V3.Zero, 0.2f) : w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int b = w.AddDynamic(shape, new Pose(Q.Identity, new V3(0f, 0.3f, 0.1f)), 1f, Filter.Default);
            w.MotionRef(b).Linear = new V3(150f, 0f, 0f);
            for (int i = 0; i < 30; i++)
            {
                w.Step();
                Assert.True(w.Bodies[b].Pose.pos.x < 4.76f);
            }
            Assert.True(w.Motions[b].Linear.x <= 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void FastBoxHitsAStackResting()
    {
        var w = World.Create();
        try
        {
            w.Solver.PersistentContacts = true;
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int small = w.Shapes.AddBox(V3.Zero, new V3(0.15f), Q.Identity);
            var ids = new int[3];
            for (int i = 0; i < 3; i++) ids[i] = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f + i, 0f)), 1f, Filter.Default);
            int reused = 0;
            for (int t = 0; t < 60; t++)
            {
                w.Step();
                reused += Reused(w);
            }
            Assert.True(reused > 0);
            int shot = w.AddDynamic(small, new Pose(Q.Identity, new V3(-8f, 2.5f, 0f)), 0.5f, Filter.Default);
            w.MotionRef(shot).Linear = new V3(90f, 0f, 0f);
            w.MotionRef(shot).LinearDamping = 0f;
            for (int t = 0; t < 30; t++)
            {
                w.Step();
                var p = w.Bodies[shot].Pose.pos;
                var top = w.Bodies[ids[2]].Pose.pos;
                if (M.Length(p - top) < 1.5f) Assert.True(p.x < top.x - 0.5f + 0.02f, $"{t} {p} {top}");
            }
            Assert.True(w.Bodies[ids[2]].Pose.pos.x > 0.3f, w.Bodies[ids[2]].Pose.pos.ToString());
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void ChangingABodysShapeDropsItsCachedManifold()
    {
        var w = World.Create();
        try
        {
            w.Solver.PersistentContacts = true;
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int tall = w.Shapes.AddBox(new V3(0f, 0.3f, 0f), new V3(0.5f, 0.8f, 0.5f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), 1f, Filter.Default);
            w.Solver.SleepVelocity = -1f;
            for (int t = 0; t < 30; t++) w.Step();
            Assert.Equal((1, 0), (w.ContactCache.Length, w.GapCache.Length));
            Assert.True(w.ContactCache[0].Age > 0, w.ContactCache[0].Age.ToString());
            w.BodyRef(b).Shape = tall;
            w.Step();
            Assert.Equal(0, w.ContactCache[0].Age);
            Assert.Equal(tall, w.ContactCache[0].ShapeB);
            for (int t = 0; t < 60; t++) w.Step();
            Assert.InRange(w.Bodies[b].Pose.pos.y, 0.49f, 0.51f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static float Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return (s >> 40) * (1f / 16777216f);
    }

    static Q SmallTurn(ref ulong s, float angle) => M.AxisAngle(M.Normalize(new V3(Next(ref s) - 0.5f, Next(ref s) - 0.5f, Next(ref s) - 0.5f) + new V3(0f, 0.01f, 0f)), angle);

    [Fact]
    public void RefreshedDepthsFollowTheFullNarrowphase()
    {
        var store = ShapeStore.Create();
        try
        {
            int box = store.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int flat = store.AddBox(new V3(0f, -0.5f, 0f), new V3(5f, 0.5f, 5f), Q.Identity);
            ulong s = 0x1234567ul;
            int checkedPoints = 0;
            var manifolds = new Buf<Manifold>(4);
            var cache = new Buf<CachedManifold>(4);
            var reused = new Buf<CachedManifold>(4);
            var gaps = new Buf<CachedGap>(4);
            for (int c = 0; c < 2000; c++)
            {
                int shapeB = c % 2 == 0 ? flat : box;
                var pb = new Pose(M.Normalize(SmallTurn(ref s, Next(ref s) * 0.3f)), new V3(Next(ref s) - 0.5f, Next(ref s) - 0.5f, Next(ref s) - 0.5f));
                float lift = shapeB == flat ? 0.5f : 1f;
                var local = new Pose(SmallTurn(ref s, (Next(ref s) - 0.5f) * 0.1f), new V3((Next(ref s) - 0.5f) * 0.6f, lift - 0.01f + Next(ref s) * 0.02f, (Next(ref s) - 0.5f) * 0.6f));
                var pa = pb * local;
                manifolds.Clear();
                cache.Clear();
                gaps.Clear();
                Contacts.Persist(store, 1, 2, box, pa, shapeB, pb, 0.1f, ref manifolds, ref cache, ref gaps);
                if (cache.Length == 0) continue;
                var moved = new Pose(SmallTurn(ref s, 0.004f) * pa.rot, pa.pos + new V3(Next(ref s) - 0.5f, Next(ref s) - 0.5f, Next(ref s) - 0.5f) * 0.004f);
                manifolds.Clear();
                reused.Clear();
                Assert.True(Contacts.Refresh(cache.Ptr, box, moved, shapeB, pb, 0.005f * 0.005f, 0.005f * 0.005f, 8, ref manifolds, ref reused));
                Assert.Equal(1, reused[0].Age);
                var got = manifolds[0];
                Assert.True(Contacts.ConvexPair(store, store.Shapes[box], moved, store.Shapes[shapeB], pb, 0.1f, out var full));
                if (M.Dot(got.Normal, full.Normal) < 0.9999f)
                {
                    Assert.NotEqual(flat, shapeB);
                    continue;
                }
                for (int k = 0; k < got.Count; k++)
                {
                    var p = Contacts.Get(got, k);
                    for (int j = 0; j < full.Count; j++)
                    {
                        var q = Contacts.Get(full, j);
                        if (q.Feature != p.Feature) continue;
                        float tolerance = shapeB == flat ? 1e-4f : 4e-3f;
                        Assert.InRange(p.Distance - q.Distance, -tolerance, tolerance);
                        Assert.InRange(M.Length(p.Position - q.Position), 0f, 0.02f);
                        checkedPoints++;
                    }
                }
                var far = new Pose(moved.rot, moved.pos + new V3(0.01f, 0f, 0f));
                Assert.False(Contacts.Refresh(cache.Ptr, box, far, shapeB, pb, 0.005f * 0.005f, 0.005f * 0.005f, 8, ref manifolds, ref reused));
                Assert.False(Contacts.Refresh(cache.Ptr, box, moved, shapeB, pb, 0.005f * 0.005f, 0.005f * 0.005f, 0, ref manifolds, ref reused));
            }
            Assert.True(checkedPoints > 3000, checkedPoints.ToString());
            manifolds.Dispose();
            cache.Dispose();
            reused.Dispose();
            gaps.Dispose();
        }
        finally
        {
            store.Dispose();
        }
    }

    [Fact]
    public void AKeptGapNeverHidesAContactWithinTheMargin()
    {
        var store = ShapeStore.Create();
        try
        {
            int a = store.AddBox(new V3(0.1f, 0f, 0f), new V3(0.5f, 0.3f, 0.4f), Q.Identity);
            int b = store.AddBox(V3.Zero, new V3(0.4f, 0.6f, 0.3f), Q.Identity);
            ulong s = 0xBADC0DEul;
            int kept = 0, stored = 0;
            var manifolds = new Buf<Manifold>(4);
            var cache = new Buf<CachedManifold>(4);
            var gaps = new Buf<CachedGap>(4);
            var next = new Buf<CachedGap>(4);
            for (int c = 0; c < 20000; c++)
            {
                var pb = new Pose(M.Normalize(SmallTurn(ref s, Next(ref s) * 3f)), new V3(Next(ref s), Next(ref s), Next(ref s)));
                var dir = M.Normalize(new V3(Next(ref s) - 0.5f, Next(ref s) - 0.5f, Next(ref s) - 0.5f) + new V3(0f, 0.001f, 0f));
                var pa = new Pose(M.Normalize(SmallTurn(ref s, Next(ref s) * 3f)), pb.pos + dir * (0.9f + Next(ref s) * 0.6f));
                float margin = 0.05f + Next(ref s) * 0.1f;
                manifolds.Clear();
                cache.Clear();
                gaps.Clear();
                Contacts.Persist(store, 1, 2, a, pa, b, pb, margin, ref manifolds, ref cache, ref gaps);
                if (gaps.Length == 0) continue;
                stored++;
                var moved = new Pose(M.Normalize(SmallTurn(ref s, Next(ref s) * 0.2f) * pa.rot), pa.pos + new V3(Next(ref s) - 0.5f, Next(ref s) - 0.5f, Next(ref s) - 0.5f) * 0.2f);
                float now = margin * (0.5f + Next(ref s));
                next.Clear();
                if (!Contacts.KeepGap(gaps.Ptr, a, moved, b, pb, now, 8, ref next)) continue;
                kept++;
                var d = Gjk.Distance(Convex.FromShape(store, store.Shapes[a], moved), Convex.FromShape(store, store.Shapes[b], pb));
                Assert.True(d.Distance > now, $"{c}: distance {d.Distance} margin {now}");
                Assert.False(Contacts.ConvexPair(store, store.Shapes[a], moved, store.Shapes[b], pb, now, out _));
            }
            Assert.True(stored > 5000 && kept > 1000, $"{stored} {kept}");
            manifolds.Dispose();
            cache.Dispose();
            gaps.Dispose();
            next.Dispose();
        }
        finally
        {
            store.Dispose();
        }
    }

    [Fact]
    public void WarmPersistentStepsAllocateNothing()
    {
        var w = Mixed(150, 99ul);
        try
        {
            for (int t = 0; t < 120; t++) w.Step(t % 2 == 0 ? 1 : 3);
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 60; t++) w.Step(1);
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            w.Dispose();
        }
    }
}
