using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class PrunedQueryTests
{
    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    struct SweepRecorder : ISweepVisitor
    {
        public Aabb* Boxes;
        public V3 Origin;
        public V3 Inv;
        public V3 Inflate;
        public List<int> Seen;
        public int Shrink;
        public int StopAt;

        public bool Visit(int id, ref float max)
        {
            var b = Boxes[id];
            if (!new Aabb(b.min - Inflate, b.max + Inflate).RayHit(Origin, Inv, max, out float t)) return true;
            Seen.Add(id);
            if (Shrink > 0 && Seen.Count % Shrink == 0) max = M.Min(max, M.Max(t, 0f) + 0.05f);
            return Seen.Count != StopAt;
        }
    }

    struct OverlapRecorder : IBodyCollector
    {
        public Aabb* Boxes;
        public Aabb Box;
        public List<int> Seen;
        public int StopAt;

        public bool Add(int id)
        {
            if (!Boxes[id].Overlaps(Box)) return true;
            Seen.Add(id);
            return Seen.Count != StopAt;
        }
    }

    static Aabb Box(V3 c, V3 h) => new Aabb(c - h, c + h);

    static int Scene(ref FuzzRng r, int kind, Aabb* boxes, int cap)
    {
        int n = 0;
        switch (kind)
        {
            case 0:
                boxes[n++] = Box(new V3(0f, -1f, 0f), new V3(60f, 1f, 60f));
                boxes[n++] = Box(new V3(60f, 3f, 0f), new V3(0.5f, 4f, 60f));
                boxes[n++] = Box(new V3(-60f, 3f, 0f), new V3(0.5f, 4f, 60f));
                boxes[n++] = Box(new V3(0f, 3f, 60f), new V3(60f, 4f, 0.5f));
                boxes[n++] = Box(new V3(0f, 3f, -60f), new V3(60f, 4f, 0.5f));
                while (n < 700) boxes[n++] = Box(new V3(r.R(-58f, 58f), r.R(0f, 3f), r.R(-58f, 58f)), new V3(r.R(0.1f, 1f), r.R(0.1f, 2f), r.R(0.1f, 1f)));
                break;
            case 1:
                while (n < 500)
                {
                    float s = r.F() < 0.05f ? r.R(5f, 40f) : r.R(0.05f, 2f);
                    boxes[n++] = Box(r.InBox(50f), new V3(s * r.R(0.2f, 1f), s * r.R(0.2f, 1f), s * r.R(0.2f, 1f)));
                }
                break;
            case 2:
                while (n < 40) boxes[n++] = Box(new V3(1f, 2f, 3f), new V3(2f, 1f, 2f));
                break;
            case 3:
                while (n < 12) boxes[n++] = Box(r.InBox(10f), new V3(1f, 1f, 1f));
                break;
            case 4:
                while (n < 30) boxes[n++] = Box(r.InBox(1f), new V3(r.R(20f, 30f), r.R(20f, 30f), 0.5f));
                break;
            case 5:
                boxes[n++] = Box(V3.Zero, new V3(1e6f, 1f, 1e6f));
                while (n < 300) boxes[n++] = Box(new V3(r.R(-50f, 50f), 0f, r.R(-50f, 50f)), new V3(0.5f, 0.5f, 0.5f));
                break;
            default:
                while (n < 400) boxes[n++] = Box(new V3(r.R(-30f, 30f), r.R(-0.01f, 0.01f), r.R(-30f, 30f)), new V3(r.R(0.1f, 3f), 0f, r.R(0.1f, 3f)));
                break;
        }
        Assert.True(n <= cap);
        return n;
    }

    static V3 Query(ref FuzzRng r, float reach)
    {
        var v = r.InBox(reach);
        int z = r.I(8);
        if (z == 0) v.x = 0f;
        if (z == 1) v.z = 0f;
        if (z == 2) v = new V3(0f, v.y, 0f);
        return v;
    }

    static void Compare(ref Bvh tree, Aabb* boxes, ref FuzzRng r, int queries)
    {
        var a = new List<int>();
        var b = new List<int>();
        for (int q = 0; q < queries; q++)
        {
            var origin = r.InBox(80f);
            if (q % 7 == 0) origin = new V3(origin.x, origin.y * 0.05f, origin.z);
            var delta = Query(ref r, q % 3 == 0 ? 4f : 90f);
            var inflate = q % 4 == 0 ? V3.Zero : new V3(r.R(0f, 1.5f), r.R(0f, 1.5f), r.R(0f, 1.5f));
            float max = q % 5 == 0 ? r.F() : 1f;
            if (q % 97 == 0) origin = new V3(float.NaN, 0f, 0f);
            if (q % 89 == 0) delta = new V3(float.PositiveInfinity, -1f, 0f);
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            int shrink = q % 2 == 0 ? 0 : 1 + r.I(3);
            int stop = q % 11 == 0 ? 1 + r.I(4) : -1;
            a.Clear();
            b.Clear();
            var va = new SweepRecorder { Boxes = boxes, Origin = origin, Inv = inv, Inflate = inflate, Seen = a, Shrink = shrink, StopAt = stop };
            var vb = new SweepRecorder { Boxes = boxes, Origin = origin, Inv = inv, Inflate = inflate, Seen = b, Shrink = shrink, StopAt = stop };
            tree.Sweep(origin, delta, inflate, max, ref va);
            tree.SweepPruned(origin, delta, inflate, max, ref vb);
            Assert.Equal(a, b);

            var box = Box(r.InBox(80f), new V3(r.R(0f, 3f), r.R(0f, 3f), r.R(0f, 3f)));
            if (q % 13 == 0) box = Box(V3.Zero, new V3(200f, 200f, 200f));
            if (q % 101 == 0) box = new Aabb(new V3(float.NegativeInfinity, 0f, 0f), new V3(0f, 1f, 1f));
            stop = q % 9 == 0 ? 1 + r.I(4) : -1;
            a.Clear();
            b.Clear();
            var ca = new OverlapRecorder { Boxes = boxes, Box = box, Seen = a, StopAt = stop };
            var cb = new OverlapRecorder { Boxes = boxes, Box = box, Seen = b, StopAt = stop };
            tree.Overlap(box, ref ca);
            tree.OverlapPruned(box, ref cb);
            Assert.Equal(a, b);
        }
    }

    [Fact]
    public void PrunedTraversalsVisitWhatTheTreeWouldInTheSameOrder()
    {
        const int cap = 1024;
        var boxes = (Aabb*)NativeMemory.Alloc((nuint)(cap * sizeof(Aabb)));
        var ids = (int*)NativeMemory.Alloc(cap * sizeof(int));
        int indexed = 0, gridded = 0;
        try
        {
            for (int kind = 0; kind < 7; kind++)
            {
                var r = new FuzzRng((ulong)(kind + 1) * 7919ul);
                int n = Scene(ref r, kind, boxes, cap);
                for (int i = 0; i < n; i++) ids[i] = i;
                var tree = Bvh.Create(n);
                tree.Indexed = true;
                tree.BuildIndexed(boxes, ids, n);
                if (tree.HugeItems > 0) indexed++;
                if (tree.GridCells > 0) gridded++;
                Compare(ref tree, boxes, ref r, 3000);
                for (int i = 0; i < n; i++)
                {
                    var c = boxes[i].Center + r.InBox(2f);
                    boxes[i] = Box(c, boxes[i].Extents * 0.5f);
                }
                tree.Refit(boxes);
                Compare(ref tree, boxes, ref r, 1500);
                tree.Dispose();
            }
            Assert.True(indexed >= 3, $"{indexed} trees with huge items");
            Assert.True(gridded >= 4, $"{gridded} trees with a grid");
        }
        finally
        {
            NativeMemory.Free(boxes);
            NativeMemory.Free(ids);
        }
    }

    [Fact]
    public void ClearHeightfieldCastsMissOnTheFullPath()
    {
        var store = ShapeStore.Create();
        var r = new FuzzRng(0x5EEDul);
        int side = 24;
        var h = new float[side * side];
        for (int i = 0; i < h.Length; i++) h[i] = r.R(-1.5f, 1.5f);
        int field = store.AddHeightfield(h, side, side, new V3(0.5f, 1f, 0.75f));
        int fat = store.AddHeightfield(h, side, side, new V3(0.5f, 1f, 0.75f), 0.2f);
        int ball = store.AddSphere(new V3(0.05f, 0.35f, 0f), 0.3f);
        int box = store.AddBox(V3.Zero, new V3(0.3f, 0.2f, 0.4f), Q.Identity);
        int pill = store.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.2f);
        int clear = 0, hits = 0;
        for (int i = 0; i < 20000; i++)
        {
            int target = i % 3 == 0 ? fat : field;
            int cast = i % 3 == 0 ? ball : i % 3 == 1 ? box : pill;
            var tp = new Pose(Q.Identity, new V3(r.R(-3f, 3f), r.R(-1f, 1f), r.R(-3f, 3f)));
            var start = new Pose(i % 17 == 0 ? r.Rot() : Q.Identity, tp.pos + new V3(r.R(-2f, 14f), r.R(-2.5f, 2.5f), r.R(-2f, 20f)));
            var translation = i % 4 == 0 ? new V3(0f, r.R(-3f, 0f), 0f) : r.InBox(i % 5 == 0 ? 6f : 0.6f);
            float max = i % 6 == 0 ? r.F() : 1f;
            ref var cs = ref store.Shapes.Ptr[cast];
            ref var ts = ref store.Shapes.Ptr[target];
            bool exact = Narrow.CastShapeTraverse(store, cs, start, translation, ts, tp, max, out float f, out var p, out var n, out int sk);
            if (exact) hits++;
            if (!ShapeTraverse.HeightfieldClear(store, ts, cs, start, translation, tp, max)) continue;
            clear++;
            Assert.False(exact, $"case {i}: pre-reject dropped a hit at {f}");
            bool fast = Narrow.CastShape(store, cast, start, translation, target, tp, max, out float f2, out var p2, out var n2, out int sk2);
            Assert.False(fast);
            Assert.Equal(Bits(f), Bits(f2));
            Assert.Equal(Bits(p.x), Bits(p2.x));
            Assert.Equal(Bits(p.y), Bits(p2.y));
            Assert.Equal(Bits(p.z), Bits(p2.z));
            Assert.Equal(Bits(n.x), Bits(n2.x));
            Assert.Equal(Bits(n.y), Bits(n2.y));
            Assert.Equal(Bits(n.z), Bits(n2.z));
            Assert.Equal(sk, sk2);
        }
        Assert.True(clear > 3000, $"{clear} cleared");
        Assert.True(hits > 3000, $"{hits} hits");
        store.Dispose();
    }

    [Fact]
    public void BatchedFieldRaysGiveTheBitsOfSingleRayQueries()
    {
        var w = World.Create(256);
        var r = new FuzzRng(0xF1E1Dul);
        var hs = new float[33 * 33];
        for (int i = 0; i < hs.Length; i++) hs[i] = r.R(-0.8f, 0.8f);
        int a = w.Shapes.AddHeightfield(hs, 33, 33, new V3(0.5f, 1f, 0.5f));
        int b = w.Shapes.AddHeightfield(hs, 33, 33, new V3(0.75f, 0.5f, 0.3f));
        int c = w.Shapes.AddHeightfield(hs, 33, 33, new V3(1f, 2f, 1f), 0.1f);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
        var poses = new List<Pose>();
        for (int i = 0; i < 24; i++)
        {
            float yaw = (i % 4) * 0.5f * MathF.PI;
            var rot = i % 3 == 0 ? Q.Identity : i % 3 == 1 ? new Q(0f, M.Sin(yaw * 0.5f), 0f, M.Cos(yaw * 0.5f)) : M.Normalize(M.EulerXyz(new V3(r.R(-0.2f, 0.2f), r.R(-3f, 3f), 0f)));
            var pos = new V3(r.R(-30f, 30f), r.R(-2f, 2f), r.R(-30f, 30f));
            poses.Add(new Pose(rot, pos));
            w.AddStatic(i % 3 == 0 ? a : i % 3 == 1 ? b : c, poses[i], Filter.Default);
        }
        for (int i = 0; i < 20; i++) w.AddDynamic(ball, new Pose(Q.Identity, new V3(r.R(-20f, 20f), r.R(0f, 3f), r.R(-20f, 20f))), 1f, Filter.Default);
        w.UpdateBroadphase();
        const int count = 4000;
        var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastInput)));
        var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        try
        {
            for (int i = 0; i < count; i++)
            {
                var pose = poses[r.I(poses.Count)];
                var o = new V3(pose.pos.x + r.R(-2f, 30f), r.R(-1f, 6f), pose.pos.z + r.R(-2f, 30f));
                if (i % 5 == 0) o = new V3(pose.pos.x + (1 + r.I(31)) * 0.5f, o.y, pose.pos.z + (1 + r.I(31)) * 0.5f);
                if (i % 7 == 0) o = new V3(pose.pos.x + (1 + r.I(60)) * 0.25f, o.y, pose.pos.z + (1 + r.I(30)) * 0.25f);
                var d = i % 9 == 0 ? M.Normalize(new V3(r.R(-1f, 1f), -1f, r.R(-1f, 1f))) : V3.Down;
                inputs[i] = new RayCastInput { Origin = o, Direction = d, MaxDistance = i % 11 == 0 ? r.R(0f, 1f) : r.R(2f, 12f), Filter = Filter.Default, IgnoreBody = i % 13 == 0 ? r.I(24) : -1 };
            }
            for (int start = 0; start < count; start += 61) w.CastRays(inputs, hits, start, Math.Min(61, count - start));
            int fieldHits = 0;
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
                    ref var bd = ref w.BodyRef(body);
                    if (body == input.IgnoreBody || !bd.IsAlive) continue;
                    if (!Narrow.RayShape(w.Shapes, bd.Shape, bd.Pose, input.Origin, delta, 1f, out float f, out var n, out int sk)) continue;
                    if (best >= 0 && !(f < bf)) continue;
                    best = body;
                    bf = f;
                    bn = n;
                    bk = sk;
                }
                Assert.True(best == hits[i].Body, $"ray {i} o={input.Origin.x:R},{input.Origin.y:R},{input.Origin.z:R} d={input.Direction.x:R},{input.Direction.y:R},{input.Direction.z:R} len={input.MaxDistance:R} best={best} f={bf:R} got={hits[i].Body} single={(w.CastRay(new RayInput(input.Origin, input.Origin + delta, Filter.Default), out var sh) ? sh.Body : -1)}");
                if (best < 0) continue;
                if (best < 24) fieldHits++;
                Assert.Equal(Bits(bf * input.MaxDistance), Bits(hits[i].Distance));
                Assert.Equal(Bits(bn.x), Bits(hits[i].Normal.x));
                Assert.Equal(Bits(bn.y), Bits(hits[i].Normal.y));
                Assert.Equal(Bits(bn.z), Bits(hits[i].Normal.z));
                Assert.Equal(bk, hits[i].SubKey);
            }
            Assert.True(fieldHits > 1500, $"{fieldHits} field hits");
        }
        finally
        {
            NativeMemory.Free(inputs);
            NativeMemory.Free(hits);
            w.Dispose();
        }
    }
}
