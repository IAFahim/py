using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class LayeredTreeTests
{
    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    static Filter RandomFilter(ref FuzzRng r)
    {
        int kind = r.I(10);
        if (kind == 0) return Filter.Zero;
        if (kind == 1) return Filter.Default;
        uint belongs = 1u << r.I(6);
        uint collides = (uint)r.Next() & 0x3fu;
        int group = kind == 2 ? 3 : kind == 3 ? -2 : kind == 4 ? 1 + r.I(3) : 0;
        return new Filter(belongs, collides, group);
    }

    static void Compare(ref World w, RayCastInput* inputs, RayCastHit* a, RayCastHit* b, int count, string stage, bool refresh = true)
    {
        w.DynamicTree.Layered = true;
        if (refresh) w.RefreshLayers();
        Assert.Equal(refresh, w.LayeredRaysReady);
        for (int s = 0; s < count; s += 37) w.CastRays(inputs, a, s, Math.Min(37, count - s));
        w.DynamicTree.Layered = false;
        for (int s = 0; s < count; s += 37) w.CastRays(inputs, b, s, Math.Min(37, count - s));
        w.DynamicTree.Layered = true;
        int dynamicHits = 0;
        for (int i = 0; i < count; i++)
        {
            Assert.True(a[i].Body == b[i].Body, $"{stage} ray {i}: layered {a[i].Body} plain {b[i].Body}");
            Assert.Equal(Bits(a[i].Distance), Bits(b[i].Distance));
            Assert.Equal(Bits(a[i].Point.x), Bits(b[i].Point.x));
            Assert.Equal(Bits(a[i].Point.y), Bits(b[i].Point.y));
            Assert.Equal(Bits(a[i].Point.z), Bits(b[i].Point.z));
            Assert.Equal(Bits(a[i].Normal.x), Bits(b[i].Normal.x));
            Assert.Equal(Bits(a[i].Normal.y), Bits(b[i].Normal.y));
            Assert.Equal(Bits(a[i].Normal.z), Bits(b[i].Normal.z));
            Assert.Equal(Bits(a[i].PointVelocity.x), Bits(b[i].PointVelocity.x));
            Assert.Equal(a[i].SubKey, b[i].SubKey);
            if (a[i].Body > 0) dynamicHits++;
        }
        Assert.True(dynamicHits > count / 20, $"{stage}: {dynamicHits} dynamic hits");
    }

    [Theory]
    [InlineData(0x1A7E4EDul)]
    [InlineData(0x5EEDF00Dul)]
    [InlineData(0xC0FFEE11ul)]
    public void LayeredTreeRaysGiveTheBitsOfPlainTreeRays(ulong seed)
    {
        var w = World.Create(1024);
        var r = new FuzzRng(seed);
        int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
        w.AddStatic(ground, Pose.Identity, new Filter(1u, 0xffffffffu));
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.6f, 0.4f, 0.9f), Q.Identity);
        for (int i = 0; i < 900; i++)
        {
            var f = RandomFilter(ref r);
            int id = w.AddDynamic(i % 2 == 0 ? ball : box, new Pose(r.Rot(), new V3(r.R(-30f, 30f), r.R(0.5f, 6f), r.R(-30f, 30f))), 1f, f);
            w.BodyRef(id).BaseFilter = f;
        }
        w.UpdateBroadphase();
        const int count = 6000;
        var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastInput)));
        var a = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        var b = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        try
        {
            for (int i = 0; i < count; i++)
            {
                var o = new V3(r.R(-32f, 32f), r.R(0f, 9f), r.R(-32f, 32f));
                var d = i % 3 == 0 ? r.Dir() : M.Normalize(new V3(r.R(-0.3f, 0.3f), -1f, r.R(-0.3f, 0.3f)));
                inputs[i] = new RayCastInput { Origin = o, Direction = d, MaxDistance = r.R(0.5f, 14f), Filter = RandomFilter(ref r), IgnoreBody = i % 7 == 0 ? 1 + r.I(900) : -1 };
            }
            Compare(ref w, inputs, a, b, count, "built");
            for (int s = 0; s < 30; s++) w.Step();
            Compare(ref w, inputs, a, b, count, "stepped");
            for (int i = 1; i < w.BodyCount; i += 3)
            {
                var f = RandomFilter(ref r);
                w.BodyRef(i).Filter = f;
                w.BodyRef(i).BaseFilter = f;
            }
            w.UpdateBroadphase();
            Compare(ref w, inputs, a, b, count, "refiltered");
            for (int i = 2; i < w.BodyCount; i += 2)
            {
                var f = RandomFilter(ref r);
                w.BodyRef(i).Filter = f;
                w.BodyRef(i).BaseFilter = f;
            }
            Compare(ref w, inputs, a, b, count, "hand edited", false);
            w.Step();
            Assert.True(w.LayeredRaysReady);
            Compare(ref w, inputs, a, b, count, "stepped after edit");
            w.RebuildBroadphase();
            Compare(ref w, inputs, a, b, count, "rebuilt");
        }
        finally
        {
            NativeMemory.Free(inputs);
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            w.Dispose();
        }
    }

    [Fact]
    public void LayersFollowFilterSpansWhenNothingMoves()
    {
        var w = World.Create(64);
        w.Gravity = V3.Zero;
        w.DynamicTree.Layered = true;
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        for (int i = 0; i < 40; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, new Filter(2u, 0xffffffffu));
        var ray = new RayCastInput { Origin = new V3(10f, 5f, 0f), Direction = V3.Down, MaxDistance = 10f, Filter = new Filter(4u, 4u), IgnoreBody = -1 };
        RayCastHit hit;
        w.Step();
        w.Step();
        Assert.True(w.LayeredRaysReady);
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(-1, hit.Body);
        w.AddSpan(new ModeSpan { Body = 5, StartTick = w.Tick, EndTick = long.MaxValue, Filter = new Filter(4u, 4u), ReplaceFilter = 1 });
        w.Step();
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(5, hit.Body);
        w.Dispose();
    }

    [Fact]
    public void PositiveGroupQueryFindsItsGroupInAMixedNode()
    {
        var w = World.Create(64);
        w.Gravity = V3.Zero;
        w.DynamicTree.Layered = true;
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        for (int i = 0; i < 40; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, new Filter(2u, 2u, i == 5 ? 7 : 0));
        w.UpdateBroadphase();
        Assert.True(w.LayeredRaysReady);
        var ray = new RayCastInput { Origin = new V3(10f, 5f, 0f), Direction = V3.Down, MaxDistance = 10f, Filter = new Filter(0u, 0u, 7), IgnoreBody = -1 };
        RayCastHit hit;
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(5, hit.Body);
        ray.Filter = new Filter(0u, 0u, 6);
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(-1, hit.Body);
        w.Dispose();
    }

    [Fact]
    public void HandEditedFilterIsSeenBeforeTheNextStep()
    {
        var w = World.Create(64);
        w.Gravity = V3.Zero;
        w.DynamicTree.Layered = true;
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        for (int i = 0; i < 40; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, new Filter(2u, 0xffffffffu));
        var ray = new RayCastInput { Origin = new V3(10f, 5f, 0f), Direction = V3.Down, MaxDistance = 10f, Filter = new Filter(4u, 4u), IgnoreBody = -1 };
        RayCastHit hit;
        w.Step();
        w.Step();
        Assert.True(w.LayeredRaysReady);
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(-1, hit.Body);
        w.BodyRef(5).Filter = new Filter(4u, 4u);
        w.BodyRef(5).BaseFilter = new Filter(4u, 4u);
        Assert.False(w.LayeredRaysReady);
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(5, hit.Body);
        w.Step();
        Assert.True(w.LayeredRaysReady);
        w.CastRays(&ray, &hit, 0, 1);
        Assert.Equal(5, hit.Body);
        w.Dispose();
    }

    static World Row(out RayCastInput ray)
    {
        var w = World.Create(64);
        w.Gravity = V3.Zero;
        w.DynamicTree.Layered = true;
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        for (int i = 0; i < 40; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 2f, 0f, 0f)), 1f, new Filter(2u, 0xffffffffu));
        ray = new RayCastInput { Origin = new V3(10f, 5f, 0f), Direction = V3.Down, MaxDistance = 10f, Filter = new Filter(4u, 4u), IgnoreBody = -1 };
        w.Step();
        w.Step();
        Assert.True(w.LayeredRaysReady);
        return w;
    }

    static int Cast(in World w, RayCastInput ray)
    {
        RayCastHit hit;
        w.CastRays(&ray, &hit, 0, 1);
        return hit.Body;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void ReadCopySeesFilterSnapshotFromOwnerRefit(int count)
    {
        var w = World.Create();
        try
        {
            w.DynamicTree.Layered = true;
            var filter = new Filter(2, 2);
            int floor = w.Shapes.AddBox(new V3(0, -2, 0), new V3(60, 0.5f, 60), Q.Identity);
            w.AddStatic(floor, Pose.Identity, filter);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int i = 0; i < 40; i++)
                w.AddDynamic(ball, new Pose(Q.Identity, new V3(i * 2, 0, 0)), 1, i == 5 ? filter : new Filter(8, 8));
            ref var body = ref w.BodyRef(6);
            w.UpdateBroadphase();
            var copy = w;
            body.Filter = body.BaseFilter = new Filter(4, 4);
            w.UpdateBroadphase();
            Assert.Equal(copy.DynamicTree.Builds, w.DynamicTree.Builds);
            body.Filter = body.BaseFilter = filter;
            var inputs = stackalloc RayCastInput[count];
            var hits = stackalloc RayCastHit[count];
            for (int i = 0; i < count; i++)
                inputs[i] = new RayCastInput { Origin = new V3(10, 5, 0), Direction = V3.Down, MaxDistance = 10, Filter = filter, IgnoreBody = -1 };
            copy.CastRays(inputs, hits, 0, count);
            for (int i = 0; i < count; i++) Assert.Equal(6, hits[i].Body);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1, true)]
    [InlineData(4, true)]
    [InlineData(1, false)]
    [InlineData(4, false)]
    public void RetainedFilterAfterRestoreAndOwnerEditWithLayersOffMatchPlain(int count, bool restore)
    {
        var w = Row(out var ray);
        try
        {
            int floor = w.Shapes.AddBox(new V3(0, -2, 0), new V3(60, 0.5f, 60), Q.Identity);
            int ground = w.AddStatic(floor, Pose.Identity, ray.Filter);
            w.UpdateBroadphase();
            Assert.Equal(ground, Cast(w, ray));
            var reader = w;
            if (restore)
            {
                byte* snapshot = stackalloc byte[w.SnapshotSize];
                w.Capture(snapshot);
                ref var retained = ref w.BodyRef(5);
                w.Restore(snapshot);
                Assert.True(w.Bodies.Ptr == reader.Bodies.Ptr);
                reader = w;
                retained.Filter = retained.BaseFilter = ray.Filter;
            }
            else
            {
                w.DynamicTree.Layered = false;
                var body = w.Bodies[5];
                Assert.True(w.TrySetCollider(5, body.Shape, body.Material, ray.Filter));
            }
            var inputs = stackalloc RayCastInput[count];
            var hits = stackalloc RayCastHit[count];
            for (int i = 0; i < count; i++) inputs[i] = ray;
            reader.CastRays(inputs, hits, 0, count);
            reader.DynamicTree.Layered = false;
            Assert.Equal(5, Cast(reader, ray));
            for (int i = 0; i < count; i++) Assert.Equal(5, hits[i].Body);
            w.DynamicTree.Layered = true;
            w.UpdateBroadphase();
            Assert.True(w.LayeredRaysReady);
            Assert.Equal(5, Cast(w, ray));
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void ChangedDynamicFlagCannotReadBeyondPreparedFilters()
    {
        var w = World.Create();
        try
        {
            w.DynamicTree.Layered = true;
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            w.AddStatic(ball, Pose.Identity, Filter.Default);
            w.UpdateBroadphase();
            w.BodyRef(0).Flags |= BodyFlags.Dynamic;
            w.RefreshLayers();
            Assert.False(w.UseRayLayers);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void RestoreDropsExposuresEvenWithStableCapacity()
    {
        var w = Row(out var ray);
        try
        {
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.AddDynamic(w.Bodies[5].Shape, new Pose(Q.Identity, new V3(80, 0, 0)), 1, ray.Filter);
            w.BodyRef(40);
            w.Restore(snapshot);
            Assert.Equal(0, w.WatchedDynamics);
            Assert.True(w.LayeredRaysReady);
            for (int i = 0; i < w.BodyCount; i++) w.BodyRef(i);
            w.Restore(snapshot);
            Assert.True(w.DynamicTree.Excludes(ray.Filter));
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(512, true)]
    [InlineData(513, true)]
    [InlineData(1024, false)]
    public void RetainedEditsAcrossCheckLimitAndDenseFallback(int count, bool prune)
    {
        var w = World.Create(1100);
        try
        {
            w.DynamicTree.Layered = true;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            w.AddStatic(shape, new Pose(Q.Identity, new V3(-10, 0, 0)), Filter.Default);
            for (int i = 1; i <= 1030; i++)
                w.AddDynamic(shape, new Pose(Q.Identity, new V3(2 * i, 0, 0)), 1, new Filter(2, 2));
            for (int i = 0; i < count; i++) w.BodyRef(i);
            ref var target = ref w.BodyRef(count);
            w.UpdateBroadphase();
            Assert.Equal(count, w.WatchedDynamics);
            Assert.Equal(prune, w.UseRayLayers);
            var ray = new RayCastInput { Origin = new V3(2 * count, 5, 0), Direction = V3.Down, MaxDistance = 10, Filter = new Filter(0, 0, 13), IgnoreBody = -1 };
            Assert.Equal(-1, Cast(w, ray));
            target.Filter = ray.Filter;
            Assert.Equal(count, Cast(w, ray));
            w.DynamicTree.Layered = false;
            Assert.Equal(count, Cast(w, ray));
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(8, 0, 1)]
    [InlineData(9, 0, 1)]
    [InlineData(16, 0, 2)]
    [InlineData(17, 0, 2)]
    [InlineData(24, 0, 3)]
    [InlineData(25, 0, 3)]
    [InlineData(32, 7, 3)]
    [InlineData(33, 0, 3)]
    [InlineData(512, 0, 32)]
    [InlineData(513, -1, 32)]
    [InlineData(513, 7, 32)]
    public void FloorBatchReadsLastRetainedFilterAfterRestore(int count, int group, int rays)
    {
        var w = World.Create(600);
        try
        {
            w.DynamicTree.Layered = true;
            var filter = new Filter(1, 1, group);
            int shape = w.Shapes.AddSphere(V3.Zero, 0.5f);
            w.AddStatic(shape, new Pose(Q.Identity, new V3(0, -2, 0)), new Filter(1, 1));
            for (int i = 1; i <= count; i++)
            {
                w.AddDynamic(shape, new Pose(Q.Identity, new V3(2 * (count - i), 0, 0)), 1, new Filter(2, 2));
                w.BodyRef(i);
            }
            w.UpdateBroadphase();
            ref var last = ref w.BodyRef(count);
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.Restore(snapshot);
            w.UpdateBroadphase();
            var reader = w;
            var inputs = stackalloc RayCastInput[rays];
            var hits = stackalloc RayCastHit[rays];
            for (int i = 0; i < rays; i++)
                inputs[i] = new RayCastInput { Origin = new V3(0, 5, 0), Direction = V3.Down, MaxDistance = 10, Filter = filter, IgnoreBody = -1 };
            reader.CastRays(inputs, hits, 0, rays);
            Assert.Equal(0, hits[0].Body);
            long start = GC.GetAllocatedBytesForCurrentThread();
            reader.CastRays(inputs, hits, 0, rays);
            long bytes = GC.GetAllocatedBytesForCurrentThread() - start;
            Assert.Equal(0, bytes);
            last.Filter = group > 0 ? new Filter(0, 0, group) : new Filter(1, 1);
            reader.CastRays(inputs, hits, 0, rays);
            for (int i = 0; i < rays; i++) Assert.Equal(count, hits[i].Body);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void TwoDynamicRefsKeepRootExclusionUntilAnEdit()
    {
        var w = Row(out var ray);
        try
        {
            ref var target = ref w.BodyRef(5);
            w.BodyRef(6);
            w.UpdateBroadphase();
            Assert.True(w.DynamicTree.Excludes(ray.Filter));
            target.Filter = ray.Filter;
            Assert.Equal(5, Cast(w, ray));
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void ColliderFilterEditInvalidatesLayersWithoutExposingARef()
    {
        var w = Row(out var ray);
        try
        {
            var body = w.Bodies[5];
            Assert.Equal(-1, Cast(w, ray));
            Assert.True(w.TrySetCollider(5, body.Shape, body.Material, ray.Filter));
            Assert.False(w.LayeredRaysReady);
            Assert.Equal(5, Cast(w, ray));
            w.Step();
            Assert.True(w.LayeredRaysReady);
            Assert.Equal(5, Cast(w, ray));
            long start = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 100; i++)
            {
                w.TrySetCollider(5, body.Shape, body.Material, (i & 1) == 0 ? body.Filter : ray.Filter);
                Cast(w, ray);
                w.UpdateBroadphase();
                Cast(w, ray);
            }
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - start);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void NetworkCorrectionDoesNotExposeAFilter()
    {
        var w = Row(out _);
        try
        {
            var q = BodyQuant.Default(w.FixedDelta);
            var state = BodyStates.Quantise(Pose.Identity, default, default, in q, 7);
            Assert.Equal(1, BodyStates.Apply(ref w, [5], [state], 7, in q));
            Assert.Equal(V3.Zero, w.Bodies[5].Pose.pos);
            Assert.True(w.LayeredRaysReady);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(32)]
    public void ManyRetainedRefsKeepPruningSafeAfterRefresh(int others)
    {
        var w = Row(out var ray);
        try
        {
            ref var body = ref w.BodyRef(35);
            for (int i = 0; i < others; i++) w.BodyRef(i);
            w.UpdateBroadphase();
            ray.Origin.x = 70f;
            Assert.Equal(-1, Cast(w, ray));
            body.Filter = body.BaseFilter = ray.Filter;
            Assert.Equal(35, Cast(w, ray));
            Assert.True(w.LayeredRaysReady);
            ray.Filter = new Filter(0, 0, 13);
            body.Filter = body.BaseFilter = ray.Filter;
            Assert.Equal(35, Cast(w, ray));
            long start = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 100; i++)
            {
                w.UpdateBroadphase();
                body.Filter = (i & 1) == 0 ? Filter.Zero : ray.Filter;
                Cast(w, ray);
            }
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - start);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void RetainedBodyRefEditMatchesPlainWalk(bool layeredAtAcquisition)
    {
        var w = Row(out var ray);
        try
        {
            w.DynamicTree.Layered = layeredAtAcquisition;
            ref var body = ref w.BodyRef(5);
            w.DynamicTree.Layered = true;
            w.Step();
            Assert.True(w.LayeredRaysReady);
            Assert.Equal(-1, Cast(w, ray));
            body.Filter = body.BaseFilter = ray.Filter;
            int layered = Cast(w, ray);
            Assert.False(w.LayeredRaysReady);
            w.UpdateBroadphase();
            Assert.True(w.LayeredRaysReady);
            Assert.Equal(5, Cast(w, ray));
            ray.Filter = new Filter(0, 0, 9);
            body.Filter = body.BaseFilter = ray.Filter;
            Assert.Equal(5, Cast(w, ray));
            w.Step();
            Assert.True(w.LayeredRaysReady);
            Assert.Equal(5, Cast(w, ray));
            w.DynamicTree.Layered = false;
            Assert.Equal(5, Cast(w, ray));
            Assert.Equal(5, layered);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void FilterEditedWhileLayersWereOffIsSeen(bool step)
    {
        var w = Row(out var ray);
        w.DynamicTree.Layered = false;
        w.BodyRef(5).Filter = new Filter(4u, 4u);
        w.BodyRef(5).BaseFilter = new Filter(4u, 4u);
        if (step) w.Step();
        Assert.Equal(5, Cast(w, ray));
        w.DynamicTree.Layered = true;
        Assert.Equal(5, Cast(w, ray));
        w.Step();
        Assert.True(w.LayeredRaysReady);
        Assert.Equal(5, Cast(w, ray));
        w.Dispose();
    }

    [Fact]
    public void SpanAppliedByHandIsSeenBeforeTheNextStep()
    {
        var w = Row(out var ray);
        w.AddSpan(new ModeSpan { Body = 5, StartTick = w.Tick, EndTick = long.MaxValue, Filter = new Filter(4u, 4u), ReplaceFilter = 1 });
        w.ApplySpans(w.Tick);
        Assert.Equal(5, Cast(w, ray));
        w.Step();
        Assert.True(w.LayeredRaysReady);
        Assert.Equal(5, Cast(w, ray));
        w.Dispose();
    }

    [Fact]
    public void BodyInAReusedSlotIsSeenLikeThePlainWalk()
    {
        var w = Row(out var ray);
        int shape = w.Bodies[5].Shape;
        var pose = w.Bodies[5].Pose;
        w.Remove(5);
        Assert.Equal(5, w.AddDynamic(shape, pose, 1f, new Filter(4u, 4u)));
        Assert.Equal(5, Cast(w, ray));
        w.Step();
        Assert.True(w.LayeredRaysReady);
        Assert.Equal(5, Cast(w, ray));
        w.Dispose();
    }
}
