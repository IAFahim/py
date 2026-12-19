using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class LagCompTests
{
    const uint GroundBit = 1u;
    const uint PlayerBit = 2u;
    const int Players = 12;
    const int Ticks = 100;

    static World Arena(out int[] players)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(80f, 0.5f, 80f), Q.Identity);
        w.AddStatic(g, Pose.Identity, new Filter(GroundBit, 0xffffffffu));
        int capsule = w.Shapes.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.4f);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.6f, 0.2f), Q.Identity);
        int sphere = w.Shapes.AddSphere(V3.Zero, 0.35f);
        players = new int[Players];
        for (int i = 0; i < Players; i++)
        {
            int shape = i % 3 == 0 ? box : i % 3 == 1 ? capsule : sphere;
            float a = i * (2f * M.Pi / Players);
            var pos = new V3(6f * M.Cos(a), 1f + 0.1f * i, 6f * M.Sin(a));
            players[i] = w.AddKinematic(shape, new Pose(M.AxisAngle(V3.Up, a), pos), new Filter(PlayerBit, 0xffffffffu, 0));
        }
        return w;
    }

    static void Drive(ref World w, int[] players)
    {
        long t = w.Tick;
        for (int i = 0; i < players.Length; i++)
        {
            float ph = 0.02f * t + i;
            ref var m = ref w.MotionRef(players[i]);
            m.Linear = new V3(4f * M.Cos(ph), 0.3f * M.Sin(2f * ph), 4f * M.Sin(ph));
            m.Angular = new V3(0.4f * M.Sin(ph), 2f, 0.2f);
        }
    }

    sealed class Recording : IDisposable
    {
        public World World;
        public World Probe;
        public PoseHistory History;
        public int[] Players = Array.Empty<int>();
        public byte*[] Snaps = new byte*[Ticks + 1];

        public void Dispose()
        {
            foreach (var p in Snaps) if (p != null) NativeMemory.Free(p);
            World.Dispose();
            Probe.Dispose();
            History.Dispose();
        }
    }

    static Recording Record(int capacity = 128)
    {
        var r = new Recording();
        r.World = Arena(out r.Players);
        r.Probe = Arena(out _);
        r.History = PoseHistory.Create(capacity, 32);
        foreach (int p in r.Players) Assert.True(r.History.Track(p));
        r.World.UpdateBroadphase();
        for (int t = 0; t <= Ticks; t++)
        {
            if (t > 0)
            {
                Drive(ref r.World, r.Players);
                r.World.Step();
            }
            Assert.Equal(t, r.World.Tick);
            r.History.Record(r.World);
            r.Snaps[t] = (byte*)NativeMemory.Alloc((nuint)r.World.SnapshotSize);
            r.World.Capture(r.Snaps[t]);
        }
        return r;
    }

    static RayInput Aim(V3 target, int k, uint collides = 0xffffffffu)
    {
        float a = k * 0.7f;
        var dir = new V3(M.Cos(a), 0.15f * M.Sin(3f * a), M.Sin(a));
        var start = target - dir * 15f;
        return new RayInput(start, target + dir * 15f, new Filter(0xffffffffu, collides));
    }

    static List<RayHit> Sorted(Buf<RayHit> hits)
    {
        var l = new List<RayHit>();
        for (int i = 0; i < hits.Length; i++) l.Add(hits[i]);
        l.Sort((a, b) => a.Fraction != b.Fraction ? a.Fraction.CompareTo(b.Fraction) : a.Body.CompareTo(b.Body));
        return l;
    }

    static void Same(in RayHit a, in RayHit b)
    {
        Assert.Equal(a.Body, b.Body);
        Assert.Equal(BitConverter.SingleToInt32Bits(a.Fraction), BitConverter.SingleToInt32Bits(b.Fraction));
        Assert.Equal(a.Position, b.Position);
        Assert.Equal(a.Normal, b.Normal);
        Assert.Equal(a.SubKey, b.SubKey);
        Assert.Equal(a.Material, b.Material);
    }

    [Fact]
    public void PastPosesMatchTheSnapshotOfThatTick()
    {
        using var r = Record();
        for (int t = 0; t <= Ticks; t += 7)
        {
            r.Probe.Restore(r.Snaps[t]);
            foreach (int p in r.Players)
            {
                Assert.True(r.History.TryGetPose(t, p, out var pose));
                Assert.Equal(r.Probe.BodyRef(p).Pose, pose);
            }
        }
        Assert.False(r.History.TryGetPose(10, 0, out _));
    }

    [Fact]
    public void ShotAtAPastTickHitsWhereTheTargetWasAndMissesItsCurrentPose()
    {
        using var r = Record();
        const long T = 40;
        int target = r.Players[4];
        Assert.True(r.History.TryGetPose(T, target, out var then));
        var now = r.World.BodyRef(target).Pose;
        Assert.True(M.Length(now.pos - then.pos) > 2f);
        var ray = Aim(then.pos, 1, PlayerBit);
        Assert.True(r.History.CastRay(r.World, T, 0f, ray, out var hit));
        Assert.Equal(target, hit.Body);
        Assert.True(M.Length(hit.Position - then.pos) < 0.8f);
        r.World.UpdateBroadphase();
        var c = new AllCollector<RayHit>(1f, new Buf<RayHit>(8));
        r.World.CastRay(ray, ref c);
        for (int i = 0; i < c.Hits.Length; i++) Assert.NotEqual(target, c.Hits[i].Body);
        Assert.True(r.History.CastRay(r.World, r.World.Tick, 0f, ray, out var current) == (c.Hits.Length > 0));
        if (c.Hits.Length > 0) Assert.NotEqual(target, current.Body);
        c.Hits.Dispose();
    }

    [Fact]
    public void QueriesEqualRestoringTheWholeSnapshotAndCastingAgainstTheWorld()
    {
        using var r = Record();
        var mine = new Buf<RayHit>(32);
        var theirs = new Buf<RayHit>(32);
        var inputs = new RayInput[24];
        var batch = new RayHit[24];
        try
        {
            int compared = 0, hits = 0;
            for (long t = Ticks - 90; t <= Ticks; t += 9)
            {
                r.Probe.Restore(r.Snaps[t]);
                for (int k = 0; k < inputs.Length; k++)
                {
                    int p = r.Players[k % Players];
                    var aim = r.Probe.BodyRef(p).Pose.pos + new V3(0.1f * (k % 5) - 0.2f, 0.07f * (k % 3), 0f);
                    inputs[k] = Aim(aim, k, PlayerBit);
                    var a = new AllCollector<RayHit>(1f, mine);
                    Assert.Equal(r.History.CastRay(r.World, t, 0f, inputs[k], ref a), a.Hits.Length > 0);
                    mine = a.Hits;
                    var b = new AllCollector<RayHit>(1f, theirs);
                    r.Probe.CastRay(inputs[k], ref b);
                    theirs = b.Hits;
                    var sorted = Sorted(theirs);
                    Assert.Equal(sorted.Count, mine.Length);
                    for (int i = 0; i < mine.Length; i++) Same(sorted[i], mine[i]);
                    for (int i = 1; i < mine.Length; i++) Assert.True(mine[i - 1].Fraction <= mine[i].Fraction);
                    bool any = r.History.CastRay(r.World, t, 0f, inputs[k], out var closest);
                    Assert.Equal(r.Probe.CastRay(inputs[k], out var wc), any);
                    if (any) Same(wc, closest);
                    compared++;
                    hits += mine.Length;
                }
                fixed (RayInput* ip = inputs)
                fixed (RayHit* hp = batch)
                {
                    int n = r.History.CastRays(r.World, t, 0f, ip, hp, inputs.Length);
                    int expect = 0;
                    for (int k = 0; k < inputs.Length; k++)
                    {
                        bool any = r.Probe.CastRay(inputs[k], out var wc);
                        Assert.Equal(any, batch[k].Body >= 0);
                        if (any)
                        {
                            Same(wc, batch[k]);
                            expect++;
                        }
                    }
                    Assert.Equal(expect, n);
                }
            }
            Assert.True(compared > 200);
            Assert.True(hits > compared);
        }
        finally
        {
            mine.Dispose();
            theirs.Dispose();
        }
    }

    [Fact]
    public void ShapeCastsEqualTheWorldAtThatTick()
    {
        using var r = Record();
        int sphere = r.World.Shapes.AddSphere(V3.Zero, 0.1f);
        int probeSphere = r.Probe.Shapes.AddSphere(V3.Zero, 0.1f);
        Assert.Equal(sphere, probeSphere);
        var mine = new Buf<CastHit>(16);
        var theirs = new Buf<CastHit>(16);
        try
        {
            int hits = 0;
            for (long t = 20; t <= Ticks; t += 10)
            {
                r.Probe.Restore(r.Snaps[t]);
                for (int k = 0; k < Players; k++)
                {
                    var ray = Aim(r.Probe.BodyRef(r.Players[k]).Pose.pos, k, PlayerBit);
                    var input = new CastInput(sphere, new Pose(Q.Identity, ray.Start), ray.End - ray.Start, ray.Filter);
                    var a = new AllCollector<CastHit>(1f, mine);
                    r.History.CastShape(r.World, t, 0f, input, ref a);
                    mine = a.Hits;
                    var b = new AllCollector<CastHit>(1f, theirs);
                    r.Probe.CastShape(input, ref b);
                    theirs = b.Hits;
                    var l = new List<CastHit>();
                    for (int i = 0; i < theirs.Length; i++) l.Add(theirs[i]);
                    l.Sort((x, y) => x.Fraction != y.Fraction ? x.Fraction.CompareTo(y.Fraction) : x.Body.CompareTo(y.Body));
                    Assert.Equal(l.Count, mine.Length);
                    for (int i = 0; i < mine.Length; i++)
                    {
                        Assert.Equal(l[i].Body, mine[i].Body);
                        Assert.Equal(BitConverter.SingleToInt32Bits(l[i].Fraction), BitConverter.SingleToInt32Bits(mine[i].Fraction));
                        Assert.Equal(l[i].Position, mine[i].Position);
                        Assert.Equal(l[i].Normal, mine[i].Normal);
                    }
                    Assert.Contains(r.Players[k], l.ConvertAll(h => h.Body));
                    hits += mine.Length;
                }
            }
            Assert.True(hits > 50);
        }
        finally
        {
            mine.Dispose();
            theirs.Dispose();
        }
    }

    [Fact]
    public void InterpolatedTimeBlendsNeighbouringTicks()
    {
        using var r = Record();
        const long T = 60;
        int target = r.Players[2];
        Assert.True(r.History.TryGetPose(T, target, out var a));
        Assert.True(r.History.TryGetPose(T + 1, target, out var b));
        Assert.True(r.History.TryGetPose(T, 0f, target, out var p0));
        Assert.Equal(a, p0);
        Assert.True(r.History.TryGetPose(T, 1f, target, out var p1));
        Assert.Equal(b, p1);
        Assert.True(r.History.TryGetPose(T, 0.5f, target, out var mid));
        Assert.Equal(PoseInterp.Lerp(a, b, 0.5f), mid);
        Assert.True(M.Length(mid.pos - (a.pos + b.pos) * 0.5f) < 1e-5f);
        var ray = Aim(mid.pos, 3, PlayerBit);
        Assert.True(r.History.CastRay(r.World, T, 0.5f, ray, out var hit));
        Assert.Equal(target, hit.Body);
        var delta = ray.End - ray.Start;
        Assert.True(Narrow.RayShape(r.World.Shapes, r.World.BodyRef(target).Shape, mid, ray.Start, delta, 1f, out float f, out var n, out _));
        Assert.Equal(f, hit.Fraction);
        Assert.Equal(n, hit.Normal);
        var bh = new RayHit[1];
        var bi = new[] { ray };
        fixed (RayInput* ip = bi)
        fixed (RayHit* hp = bh)
            Assert.Equal(1, r.History.CastRays(r.World, T, 0.5f, ip, hp, 1));
        Same(hit, bh[0]);
        Assert.False(r.History.CanQuery(Ticks, 0.5f));
        Assert.True(r.History.CanQuery(Ticks, 0f));
        Assert.False(r.History.TryGetPose(Ticks, 0.5f, target, out _));
    }

    [Fact]
    public void RingWrapsAndForgetsTicksOlderThanItsCapacity()
    {
        using var r = Record(64);
        for (long t = 0; t <= Ticks; t++)
        {
            bool kept = t > Ticks - 64;
            Assert.Equal(kept, r.History.HasTick(t));
            Assert.Equal(kept, r.History.TryGetPose(t, r.Players[0], out _));
        }
        Assert.False(r.History.HasTick(Ticks + 1));
        Assert.False(r.History.HasTick(-1));
        r.Probe.Restore(r.Snaps[20]);
        var ray = Aim(r.Probe.BodyRef(r.Players[1]).Pose.pos, 0, PlayerBit);
        var c = new ClosestCollector<RayHit>(1f);
        Assert.False(r.History.CastRay(r.World, 20, 0f, ray, ref c));
        Assert.Equal(0, c.Count);
        var hits = new RayHit[1];
        var ins = new[] { ray };
        fixed (RayInput* ip = ins)
        fixed (RayHit* hp = hits)
            Assert.Equal(0, r.History.CastRays(r.World, 20, 0f, ip, hp, 1));
        Assert.Equal(-1, hits[0].Body);
        Assert.Equal(Ticks, r.History.Newest);
    }

    [Fact]
    public void RecordingAnEarlierTickAfterARollbackDropsTheNewerTicks()
    {
        using var r = Record();
        r.World.Restore(r.Snaps[90]);
        r.History.Record(r.World);
        Assert.Equal(90, r.History.Newest);
        for (long t = 91; t <= Ticks; t++) Assert.False(r.History.HasTick(t));
        Assert.True(r.History.HasTick(89));
        Drive(ref r.World, r.Players);
        r.World.Step();
        r.History.Record(r.World);
        r.Probe.Restore(r.Snaps[91]);
        Assert.True(r.History.TryGetPose(91, r.Players[3], out var p));
        Assert.Equal(r.Probe.BodyRef(r.Players[3]).Pose, p);
    }

    [Fact]
    public void FiltersIgnoreAndUntrackedBodiesAreHonoured()
    {
        var w = World.Create();
        var h = PoseHistory.Create(8, 4);
        try
        {
            int sphere = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int near = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(2f, 0f, 0f)), new Filter(PlayerBit, 0xffffffffu));
            int far = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(5f, 0f, 0f)), new Filter(4u, 0xffffffffu));
            int hidden = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(8f, 0f, 0f)), new Filter(PlayerBit, 0xffffffffu));
            Assert.True(h.Track(far));
            Assert.True(h.Track(near));
            Assert.False(h.Track(near));
            Assert.Equal(2, h.TrackedCount);
            h.Record(w);
            var all = new RayInput(new V3(-5f, 0f, 0f), new V3(15f, 0f, 0f), Filter.Default);
            var buf = new Buf<RayHit>(8);
            var c = new AllCollector<RayHit>(1f, buf);
            Assert.True(h.CastRay(w, 0, 0f, all, ref c));
            Assert.Equal(2, c.Hits.Length);
            Assert.Equal(near, c.Hits[0].Body);
            Assert.Equal(far, c.Hits[1].Body);
            Assert.True(h.CastRay(w, 0, 0f, new RayInput(all.Start, all.End, new Filter(0xffffffffu, 4u)), out var only));
            Assert.Equal(far, only.Body);
            Assert.True(h.CastRay(w, 0, 0f, new RayInput(all.Start, all.End, Filter.Default, near), out var skip));
            Assert.Equal(far, skip.Body);
            Assert.False(h.CastRay(w, 0, 0f, new RayInput(all.Start, all.End, new Filter(0xffffffffu, 8u)), out _));
            var any = new AnyCollector<RayHit>(1f);
            Assert.True(h.CastRay(w, 0, 0f, all, ref any));
            Assert.Equal(near, any.Hit.Body);
            w.BodyRef(near).Mode |= Modes.NoQuery;
            w.BodyRef(near).BaseMode |= Modes.NoQuery;
            w.Step();
            h.Record(w);
            Assert.True(h.CastRay(w, 1, 0f, all, out var noQuery));
            Assert.Equal(far, noQuery.Body);
            Assert.True(h.CastRay(w, 0, 0f, all, out var before));
            Assert.Equal(near, before.Body);
            Assert.True(h.Untrack(far));
            Assert.False(h.Untrack(far));
            Assert.False(h.IsTracked(far));
            Assert.True(h.Track(hidden));
            w.Step();
            h.Record(w);
            Assert.False(h.TryGetPose(2, far, out _));
            Assert.True(h.TryGetPose(1, far, out _));
            Assert.True(h.TryGetPose(2, hidden, out _));
            Assert.False(h.TryGetPose(1, hidden, out _));
            Assert.True(h.CastRay(w, 2, 0f, all, out var late));
            Assert.Equal(hidden, late.Body);
            w.Remove(hidden);
            w.Step();
            h.Record(w);
            Assert.False(h.TryGetPose(3, hidden, out _));
            Assert.True(h.TryGetPose(2, 0.5f, hidden, out var held));
            Assert.Equal(new V3(8f, 0f, 0f), held.pos);
            c.Hits.Dispose();
        }
        finally
        {
            h.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ReRecordingATickRefreshesTheInterpolatedFrame()
    {
        var w = World.Create();
        var h = PoseHistory.Create(4, 2);
        try
        {
            int sphere = w.Shapes.AddSphere(V3.Zero, 0.25f);
            int b = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(0f, 0f, 0f)), Filter.Default);
            h.Track(b);
            h.Record(w);
            w.Tick = 1;
            w.BodyRef(b).Pose.pos = new V3(0f, 0f, 2f);
            h.Record(w);
            var ray = new RayInput(new V3(-5f, 0f, 1f), new V3(5f, 0f, 1f), Filter.Default);
            Assert.True(h.CastRay(w, 0, 0.5f, ray, out var first));
            Assert.Equal(b, first.Body);
            Assert.True(h.CastRay(w, 0, 0.5f, ray, out var again));
            Same(first, again);
            w.BodyRef(b).Pose.pos = new V3(0f, 0f, 6f);
            h.Record(w);
            Assert.False(h.CastRay(w, 0, 0.5f, ray, out _));
            Assert.True(h.CastRay(w, 0, 0.5f, new RayInput(new V3(-5f, 0f, 3f), new V3(5f, 0f, 3f), Filter.Default), out var moved));
            Assert.Equal(b, moved.Body);
            Assert.True(h.CastRay(w, 0, 0.25f, new RayInput(new V3(-5f, 0f, 1.5f), new V3(5f, 0f, 1.5f), Filter.Default), out var quarter));
            Assert.Equal(b, quarter.Body);
            h.Clear();
            Assert.False(h.CastRay(w, 0, 0.25f, new RayInput(new V3(-5f, 0f, 1.5f), new V3(5f, 0f, 1.5f), Filter.Default), out _));
        }
        finally
        {
            h.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void EqualTiesGoToTheLowestBody()
    {
        var w = World.Create();
        var h = PoseHistory.Create(4, 4);
        try
        {
            int sphere = w.Shapes.AddSphere(V3.Zero, 0.5f);
            int a = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(3f, 0f, 0f)), Filter.Default);
            int b = w.AddKinematic(sphere, new Pose(Q.Identity, new V3(3f, 0f, 0f)), Filter.Default);
            h.Track(b);
            h.Track(a);
            h.Record(w);
            var ray = new RayInput(V3.Zero, new V3(10f, 0f, 0f), Filter.Default);
            Assert.True(h.CastRay(w, 0, 0f, ray, out var hit));
            Assert.Equal(a, hit.Body);
            var buf = new Buf<RayHit>(4);
            var c = new AllCollector<RayHit>(1f, buf);
            h.CastRay(w, 0, 0f, ray, ref c);
            Assert.Equal(a, c.Hits[0].Body);
            Assert.Equal(b, c.Hits[1].Body);
            c.Hits.Dispose();
        }
        finally
        {
            h.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void RecordingTwiceGivesIdenticalBits()
    {
        using var a = Record();
        using var b = Record();
        long bytes = (long)a.History.Capacity * a.History.Width;
        Assert.True(new ReadOnlySpan<byte>(a.History.Poses.Ptr, (int)(bytes * sizeof(HitboxPose))).SequenceEqual(new ReadOnlySpan<byte>(b.History.Poses.Ptr, (int)(bytes * sizeof(HitboxPose)))));
        int floats = a.History.Capacity * 6 * a.History.Stride;
        Assert.True(new ReadOnlySpan<float>(a.History.Bounds.Ptr, floats).SequenceEqual(new ReadOnlySpan<float>(b.History.Bounds.Ptr, floats)));
    }

    [Fact]
    public void SimdCullingGivesTheScalarBits()
    {
        const int width = 133;
        int stride = Hitboxes.Stride(width);
        Assert.Equal(136, stride);
        var bounds = new float[6 * stride];
        uint s = 0xC0FFEEu;
        float Next()
        {
            s ^= s << 13;
            s ^= s >> 17;
            s ^= s << 5;
            return (s >> 8) * (1f / 16777216f) * 2f - 1f;
        }
        for (int i = 0; i < width; i++)
        {
            var c = new V3(Next() * 20f, Next() * 5f, Next() * 20f);
            var e = new V3(0.5f + 3f * Math.Abs(Next()), 0.5f + 3f * Math.Abs(Next()), 0.5f + 3f * Math.Abs(Next()));
            if (i % 17 == 0) c.x = 0f;
            bounds[i] = c.x - e.x;
            bounds[stride + i] = c.y - e.y;
            bounds[2 * stride + i] = c.z - e.z;
            bounds[3 * stride + i] = c.x + e.x;
            bounds[4 * stride + i] = c.y + e.y;
            bounds[5 * stride + i] = c.z + e.z;
        }
        int set = 0;
        fixed (float* b = bounds)
        {
            for (int r = 0; r < 400; r++)
            {
                var start = new V3(Next() * 30f, Next() * 6f, Next() * 30f);
                var delta = (new V3(Next() * 20f, Next() * 3f, Next() * 20f) - start) * 2f;
                if (r % 5 == 0) delta.x = 0f;
                if (r % 7 == 0) delta.y = 0f;
                if (r % 11 == 0) start.x = 0f;
                var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
                var above = Aabb.RayAbove(start, inv);
                var below = Aabb.RayBelow(start, inv);
                var inflate = r % 3 == 0 ? new V3(0.2f, 0.3f, 0.1f) : default;
                float max = r % 4 == 0 ? 0.3f : 1f;
                for (int first = 0; first < width; first += 64)
                {
                    ulong fast = Hitboxes.RayMask(b, stride, first, width, inflate, above, below, inv, max);
                    ulong slow = Hitboxes.RayMaskScalar(b, stride, first, width, inflate, above, below, inv, max);
                    Assert.Equal(slow, fast);
                    for (int k = 0; k < 64 && first + k < width; k++)
                    {
                        int i = first + k;
                        var box = new Aabb(new V3(b[i], b[stride + i], b[2 * stride + i]) - inflate, new V3(b[3 * stride + i], b[4 * stride + i], b[5 * stride + i]) + inflate);
                        Assert.Equal(box.RayHit(above, below, inv, max, out _), (slow >> k & 1ul) != 0);
                    }
                    set += System.Numerics.BitOperations.PopCount(slow);
                }
            }
        }
        Assert.True(set > 400, set.ToString());
    }

    [Fact]
    public void WarmQueriesAllocateNothing()
    {
        using var r = Record();
        int sphere = r.World.Shapes.AddSphere(V3.Zero, 0.1f);
        var buf = new Buf<RayHit>(64);
        var cbuf = new Buf<CastHit>(64);
        var inputs = (RayInput*)NativeMemory.Alloc((nuint)(64 * sizeof(RayInput)));
        var hits = (RayHit*)NativeMemory.Alloc((nuint)(64 * sizeof(RayHit)));
        try
        {
            for (int k = 0; k < 64; k++)
            {
                r.History.TryGetPose(Ticks - 10, r.Players[k % Players], out var p);
                inputs[k] = Aim(p.pos, k, PlayerBit);
            }
            float sum = 0f;
            for (int pass = 0; pass < 2; pass++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int i = 0; i < 20; i++)
                {
                    r.History.Record(r.World);
                    sum += r.History.Untrack(r.Players[5]) && r.History.Track(r.Players[5]) && r.History.IsTracked(r.Players[5]) ? 1f : 0f;
                    sum += r.History.CanQuery(Ticks - 10, 0.5f) ? 1f : 0f;
                    r.History.TryGetPose(Ticks - 10, r.Players[1], out var p);
                    r.History.TryGetPose(Ticks - 10, 0.25f, r.Players[1], out var q);
                    sum += p.pos.x + q.pos.x;
                    var a = new AllCollector<RayHit>(1f, buf);
                    r.History.CastRay(r.World, Ticks - 10, 0.5f, inputs[i], ref a);
                    buf = a.Hits;
                    r.History.CastRay(r.World, Ticks - 10, 0f, inputs[i], out var c);
                    var s = new AllCollector<CastHit>(1f, cbuf);
                    r.History.CastShape(r.World, Ticks - 10, 0.5f, new CastInput(sphere, new Pose(Q.Identity, inputs[i].Start), inputs[i].End - inputs[i].Start, inputs[i].Filter), ref s);
                    cbuf = s.Hits;
                    sum += r.History.CastRays(r.World, Ticks - 10, 0.5f, inputs, hits, 64) + c.Fraction;
                }
                if (pass == 1) Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            Assert.True(sum != 0f);
        }
        finally
        {
            buf.Dispose();
            cbuf.Dispose();
            NativeMemory.Free(inputs);
            NativeMemory.Free(hits);
        }
    }
}
