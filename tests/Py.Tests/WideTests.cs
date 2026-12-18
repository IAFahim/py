using System;
using System.Collections.Generic;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class WideTests
{
    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    static Bvh RandomTree(int n, ulong seed, bool indexed, out Aabb* bounds)
    {
        var r = new FuzzRng(seed);
        bounds = (Aabb*)NativeMemory.Alloc((nuint)(n * 4 * sizeof(Aabb)));
        var ids = (int*)NativeMemory.Alloc((nuint)(n * sizeof(int)));
        for (int i = 0; i < n; i++)
        {
            var c = new V3(r.R(-50f, 50f), r.R(-5f, 5f), r.R(-50f, 50f));
            var h = new V3(r.R(0.1f, 2f), r.R(0.1f, 2f), r.R(0.1f, 2f));
            if (i % 17 == 0) h = new V3(r.R(10f, 60f), 0.5f, r.R(0.2f, 1f));
            int id = indexed ? i * 4 + 3 : i;
            bounds[id] = new Aabb(c - h, c + h);
            ids[i] = id;
        }
        var t = Bvh.Create(n);
        if (indexed) t.BuildIndexed(bounds, ids, n);
        else t.Build(bounds, ids, n);
        NativeMemory.Free(ids);
        return t;
    }

    struct Recorder : ISweepVisitor, IBodyCollector
    {
        public List<int> Seen;
        public int Stop;

        public bool Visit(int item, ref float maxFraction)
        {
            Seen.Add(item);
            if (item % 5 == 0) maxFraction *= 0.75f;
            return Seen.Count != Stop;
        }

        public bool Add(int body)
        {
            Seen.Add(body);
            return Seen.Count != Stop;
        }
    }

    static void BinarySweep(in Bvh t, V3 origin, V3 delta, V3 inflate, float max, ref Recorder v)
    {
        if (t.Nodes.Length == 0) return;
        var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
        var st = new Stack<int>();
        st.Push(0);
        while (st.Count > 0)
        {
            ref var n = ref t.Nodes.Ptr[st.Pop()];
            if (!new Aabb(n.Bounds.min - inflate, n.Bounds.max + inflate).RayHit(origin, inv, max, out _)) continue;
            if (n.IsLeaf)
            {
                for (int i = 0; i < n.Count; i++)
                    if (!v.Visit(t.Items.Ptr[n.First + i], ref max)) return;
            }
            else
            {
                st.Push(n.Right);
                st.Push(n.Left);
            }
        }
    }

    static void BinaryOverlap(in Bvh t, in Aabb box, ref Recorder v)
    {
        if (t.Nodes.Length == 0) return;
        var st = new Stack<int>();
        st.Push(0);
        while (st.Count > 0)
        {
            ref var n = ref t.Nodes.Ptr[st.Pop()];
            if (!n.Bounds.Overlaps(box)) continue;
            if (n.IsLeaf)
            {
                for (int i = 0; i < n.Count; i++)
                    if (!v.Add(t.Items.Ptr[n.First + i])) return;
            }
            else
            {
                st.Push(n.Right);
                st.Push(n.Left);
            }
        }
    }

    [Theory]
    [InlineData(1, false)]
    [InlineData(3, false)]
    [InlineData(5, true)]
    [InlineData(64, false)]
    [InlineData(700, true)]
    [InlineData(3000, false)]
    public void WideTreeVisitsTheSameItemsInTheSameOrderAsTheBinaryTree(int n, bool indexed)
    {
        var t = RandomTree(n, (ulong)(n * 31 + 7), indexed, out var bounds);
        try
        {
            var r = new FuzzRng((ulong)n);
            for (int q = 0; q < 400; q++)
            {
                var o = new V3(r.R(-60f, 60f), r.R(-8f, 8f), r.R(-60f, 60f));
                var d = new V3(r.R(-80f, 80f), r.R(-6f, 6f), r.R(-80f, 80f));
                if (q % 7 == 0) d = new V3(0f, -12f, 0f);
                if (q % 11 == 0) d = new V3(r.R(-5f, 5f), 0f, 0f);
                var inflate = q % 3 == 0 ? default : new V3(r.R(0f, 1f), r.R(0f, 1f), r.R(0f, 1f));
                int stop = q % 4 == 0 ? 3 : -1;
                var a = new Recorder { Seen = new List<int>(), Stop = stop };
                var b = new Recorder { Seen = new List<int>(), Stop = stop };
                t.Sweep(o, d, inflate, 1f, ref a);
                BinarySweep(t, o, d, inflate, 1f, ref b);
                Assert.Equal(b.Seen, a.Seen);
                var c = new V3(r.R(-60f, 60f), r.R(-8f, 8f), r.R(-60f, 60f));
                var box = new Aabb(c, c + new V3(r.R(0f, 20f), r.R(0f, 4f), r.R(0f, 20f)));
                a.Seen.Clear();
                b.Seen.Clear();
                t.Overlap(box, ref a);
                BinaryOverlap(t, box, ref b);
                Assert.Equal(b.Seen, a.Seen);
            }
        }
        finally
        {
            t.Dispose();
            NativeMemory.Free(bounds);
        }
    }

    [Fact]
    public void RefitKeepsTheWideNodesInStepWithTheBinaryTree()
    {
        var t = RandomTree(500, 99, true, out var bounds);
        try
        {
            var r = new FuzzRng(3);
            for (int frame = 0; frame < 5; frame++)
            {
                for (int i = 0; i < 500; i++)
                {
                    var s = new V3(r.R(-3f, 3f), r.R(-1f, 1f), r.R(-3f, 3f));
                    ref var b = ref bounds[i * 4 + 3];
                    b = new Aabb(b.min + s, b.max + s);
                }
                t.Refit(bounds);
                for (int q = 0; q < 100; q++)
                {
                    var c = new V3(r.R(-60f, 60f), r.R(-8f, 8f), r.R(-60f, 60f));
                    var box = new Aabb(c, c + new V3(r.R(0f, 20f), r.R(0f, 4f), r.R(0f, 20f)));
                    var a = new Recorder { Seen = new List<int>(), Stop = -1 };
                    var e = new Recorder { Seen = new List<int>(), Stop = -1 };
                    t.Overlap(box, ref a);
                    BinaryOverlap(t, box, ref e);
                    for (int i = 0; i < 500; i++)
                        if (bounds[i * 4 + 3].Overlaps(box)) Assert.Contains(i * 4 + 3, a.Seen);
                    Assert.Equal(e.Seen, a.Seen);
                }
            }
        }
        finally
        {
            t.Dispose();
            NativeMemory.Free(bounds);
        }
    }

    [Fact]
    public void LaneTestsMatchTheScalarBoxTestsBitForBit()
    {
        var t = RandomTree(2000, 11, false, out var bounds);
        float* enter = stackalloc float[4];
        float* gap = stackalloc float[4];
        try
        {
            var r = new FuzzRng(17);
            for (int q = 0; q < 300; q++)
            {
                var o = new V3(r.R(-60f, 60f), r.R(-8f, 8f), r.R(-60f, 60f));
                var d = new V3(r.R(-80f, 80f), r.R(-6f, 6f), r.R(-80f, 80f));
                if (q % 5 == 0) d = new V3(0f, -9f, 0f);
                var inv = new V3(1f / d.x, 1f / d.y, 1f / d.z);
                var inflate = q % 2 == 0 ? default : new V3(r.R(0f, 1f), r.R(0f, 1f), r.R(0f, 1f));
                float max = r.R(0f, 1.2f);
                var c = new V3(r.R(-60f, 60f), r.R(-8f, 8f), r.R(-60f, 60f));
                var box = new Aabb(c, c + new V3(r.R(0f, 20f), r.R(0f, 4f), r.R(0f, 20f)));
                float lim = r.R(0f, 30f);
                for (int i = 0; i < t.Wide.Length; i++)
                {
                    var n = t.Wide.Ptr + i;
                    int rays = Wide.RayMask(n, o, inv, inflate, max, enter);
                    int over = Wide.OverlapMask(n, box);
                    int near = Wide.GapMask(n, box, lim * lim, gap);
                    for (int k = 0; k < 4; k++)
                    {
                        if (n->Count[k] < 0)
                        {
                            Assert.Equal(0, (rays | over | near) & (1 << k));
                            continue;
                        }
                        var b = new Aabb(new V3(n->MinX[k], n->MinY[k], n->MinZ[k]), new V3(n->MaxX[k], n->MaxY[k], n->MaxZ[k]));
                        bool hit = new Aabb(b.min - inflate, b.max + inflate).RayHit(o, inv, max, out float te);
                        Assert.Equal(hit, (rays & (1 << k)) != 0);
                        Assert.Equal(Bits(te), Bits(enter[k]));
                        Assert.Equal(b.Overlaps(box), (over & (1 << k)) != 0);
                        float gx = M.Max(M.Max(b.min.x - box.max.x, box.min.x - b.max.x), 0f);
                        float gy = M.Max(M.Max(b.min.y - box.max.y, box.min.y - b.max.y), 0f);
                        float gz = M.Max(M.Max(b.min.z - box.max.z, box.min.z - b.max.z), 0f);
                        float g = gx * gx + gy * gy + gz * gz;
                        Assert.Equal(Bits(g), Bits(gap[k]));
                        Assert.Equal(g <= lim * lim, (near & (1 << k)) != 0);
                    }
                }
            }
        }
        finally
        {
            t.Dispose();
            NativeMemory.Free(bounds);
        }
    }
}

public unsafe class RayBatchTests
{
    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    static int Terrain(ref World w, int side, float radius, float phase)
    {
        var verts = new V3[side * side];
        for (int z = 0; z < side; z++)
            for (int x = 0; x < side; x++) verts[z * side + x] = new V3(x * 0.7f, M.Sin(x * 0.4f + phase) * 0.6f + M.Cos(z * 0.3f) * 0.4f, z * 0.7f);
        var idx = new List<int>();
        for (int z = 0; z < side - 1; z++)
            for (int x = 0; x < side - 1; x++)
            {
                int i0 = z * side + x;
                idx.AddRange(new[] { i0, i0 + side, i0 + side + 1, i0, i0 + side + 1, i0 + 1 });
            }
        return w.Shapes.AddMesh(verts, idx.ToArray(), radius);
    }

    [Fact]
    public void BatchedRaysGiveTheBitsOfSingleRayQueries()
    {
        var w = World.Create(256);
        var r = new FuzzRng(41);
        int flat = Terrain(ref w, 40, 0f, 0f);
        int round = Terrain(ref w, 12, 0.05f, 1f);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.4f, 0.6f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
        var h = new float[17 * 17];
        for (int i = 0; i < h.Length; i++) h[i] = r.R(-0.5f, 0.5f);
        int field = w.Shapes.AddHeightfield(h, 17, 17, new V3(1.5f, 1f, 1.5f));
        var other = new Filter { BelongsTo = 2u, CollidesWith = ~0u };
        for (int i = 0; i < 90; i++)
        {
            var rot = M.Normalize(M.EulerXyz(new V3(r.R(-0.3f, 0.3f), r.R(-3f, 3f), r.R(-0.3f, 0.3f))));
            var pos = new V3(r.R(-10f, 10f), r.R(-2f, 2f), r.R(-10f, 10f));
            int shape = i % 9 == 0 ? round : i % 3 == 0 ? flat : i % 3 == 1 ? field : box;
            w.AddStatic(shape, new Pose(rot, pos), i % 7 == 0 ? other : Filter.Default);
        }
        for (int i = 0; i < 40; i++) w.AddDynamic(i % 2 == 0 ? box : ball, new Pose(Q.Identity, new V3(r.R(-10f, 10f), r.R(0f, 4f), r.R(-10f, 10f))), 1f, Filter.Default);
        w.UpdateBroadphase();
        const int count = 700;
        var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastInput)));
        var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        var only = new Filter { BelongsTo = ~0u, CollidesWith = 1u };
        try
        {
            for (int i = 0; i < count; i++)
            {
                var o = new V3(r.R(-12f, 12f), r.R(-3f, 8f), r.R(-12f, 12f));
                var d = M.Normalize(new V3(r.R(-1f, 1f), r.R(-1f, 0.3f), r.R(-1f, 1f)));
                if (i % 5 == 0) d = V3.Down;
                inputs[i] = new RayCastInput { Origin = o, Direction = d, MaxDistance = r.R(2f, 40f), Filter = i % 6 == 0 ? only : Filter.Default, IgnoreBody = i % 4 == 0 ? (int)(r.Next() % 130) : -1 };
            }
            for (int start = 0; start < count; start += 233) w.CastRays(inputs, hits, start, Math.Min(233, count - start));
            int meshHits = 0;
            for (int i = 0; i < count; i++)
            {
                ref var input = ref inputs[i];
                var delta = input.Direction * input.MaxDistance;
                int best = -1;
                float bf = 0f;
                V3 bn = default;
                int bk = 0;
                for (int body = 0; body < w.BodyCount; body++)
                {
                    ref var b = ref w.BodyRef(body);
                    if (body == input.IgnoreBody || !b.IsAlive || !Filter.IsEnabled(input.Filter, b.Filter)) continue;
                    if (!Narrow.RayShape(w.Shapes, b.Shape, b.Pose, input.Origin, delta, 1f, out float f, out var n, out int sk)) continue;
                    if (best >= 0 && !(f < bf)) continue;
                    best = body;
                    bf = f;
                    bn = n;
                    bk = sk;
                }
                var bh = new RayHit { Fraction = bf, Normal = bn, SubKey = bk };
                Assert.Equal(best, hits[i].Body);
                if (best < 0) continue;
                if (w.Shapes[w.BodyRef(best).Shape].Type == ShapeType.Mesh) meshHits++;
                Assert.Equal(Bits(bh.Fraction * input.MaxDistance), Bits(hits[i].Distance));
                Assert.Equal(Bits(bh.Normal.x), Bits(hits[i].Normal.x));
                Assert.Equal(Bits(bh.Normal.y), Bits(hits[i].Normal.y));
                Assert.Equal(Bits(bh.Normal.z), Bits(hits[i].Normal.z));
                Assert.Equal(bh.SubKey, hits[i].SubKey);
            }
            Assert.True(meshHits > 100, $"{meshHits} mesh hits");
        }
        finally
        {
            NativeMemory.Free(inputs);
            NativeMemory.Free(hits);
            w.Dispose();
        }
    }
}
