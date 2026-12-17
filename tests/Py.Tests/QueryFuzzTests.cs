using Py;
using Xunit;

namespace Py.Tests;

public struct FuzzRng
{
    ulong s;

    public FuzzRng(ulong seed) => s = seed == 0 ? 0x9E3779B97F4A7C15ul : seed;

    public ulong Next()
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    public float F() => (Next() >> 40) * (1f / 16777216f);

    public float R(float lo, float hi) => lo + (hi - lo) * F();

    public int I(int n) => (int)(Next() % (ulong)n);

    public V3 InBox(float h) => new V3(R(-h, h), R(-h, h), R(-h, h));

    public V3 Dir()
    {
        for (int i = 0; i < 64; i++)
        {
            var v = InBox(1f);
            float l2 = M.LengthSq(v);
            if (l2 > 0.01f && l2 <= 1f) return v * (1f / MathF.Sqrt(l2));
        }
        return V3.Up;
    }

    public Q Rot() => M.Normalize(new Q(R(-1f, 1f), R(-1f, 1f), R(-1f, 1f), R(-1f, 1f)));
}

public class QueryFuzzTests
{
    const int Kinds = 7;

    static int MakeShape(ref ShapeStore store, ref FuzzRng r, int kind)
    {
        switch (kind)
        {
            case 0:
                return store.AddSphere(r.InBox(0.2f), r.R(0.2f, 1f));
            case 1:
            {
                var d = r.Dir() * r.R(0f, 1f);
                var c = r.InBox(0.2f);
                return store.AddCapsule(c - d, c + d, r.R(0.2f, 0.8f));
            }
            case 2:
                return store.AddBox(r.InBox(0.2f), new V3(r.R(0.2f, 1.5f), r.R(0.2f, 1.5f), r.R(0.2f, 1.5f)), r.Rot(), r.F() < 0.5f ? 0f : r.R(0f, 0.15f));
            case 3:
                return store.AddCylinder(r.InBox(0.2f), r.Rot(), r.R(0.3f, 1f), r.R(0.3f, 1f));
            case 4:
            {
                var pts = new V3[8 + r.I(24)];
                var e = new V3(r.R(0.4f, 1.2f), r.R(0.4f, 1.2f), r.R(0.4f, 1.2f));
                for (int i = 0; i < pts.Length; i++) pts[i] = r.InBox(1f) * e;
                return store.AddConvexHull(pts, r.F() < 0.5f ? 0f : 0.05f);
            }
            case 5:
            {
                int n = 5;
                var v = new V3[n * n];
                for (int z = 0; z < n; z++)
                    for (int x = 0; x < n; x++)
                        v[z * n + x] = new V3(x - 2f, r.R(-0.5f, 0.5f), z - 2f);
                var idx = new List<int>();
                for (int z = 0; z < n - 1; z++)
                {
                    for (int x = 0; x < n - 1; x++)
                    {
                        int i0 = z * n + x;
                        idx.AddRange(new[] { i0, i0 + n, i0 + n + 1, i0, i0 + n + 1, i0 + 1 });
                    }
                }
                return store.AddMesh(v, idx.ToArray());
            }
            default:
            {
                int n = 8;
                var h = new float[n * n];
                for (int i = 0; i < h.Length; i++) h[i] = r.R(-0.6f, 0.6f);
                return store.AddHeightfield(h, n, n, new V3(0.75f, 1f, 0.75f));
            }
        }
    }

    static V3 Center(in ShapeStore store, int shape, in Pose pose) => pose.Apply(store[shape].LocalBounds.Center);

    static float Reach(in ShapeStore store, int shape) => M.Length(store[shape].LocalBounds.Extents) * 0.5f;

    [Fact]
    public void WorldRaysMatchBruteForce()
    {
        var r = new FuzzRng(0xC0FFEEul);
        var w = World.Create();
        var bodies = new List<int>();
        for (int i = 0; i < 70; i++)
        {
            int kind = i % Kinds;
            int shape = MakeShape(ref w.Shapes, ref r, kind);
            var pose = new Pose(r.Rot(), r.InBox(14f));
            bodies.Add(kind >= 5 || i % 3 == 0 ? w.AddStatic(shape, pose, Filter.Default) : w.AddDynamic(shape, pose, 1f, Filter.Default));
        }
        w.UpdateBroadphase();
        var all = new Buf<RayHit>(16);
        int hits = 0;
        for (int i = 0; i < 8000; i++)
        {
            var a = r.InBox(20f);
            int aimed = bodies[r.I(bodies.Count)];
            var b = i % 4 == 0 ? Center(w.Shapes, w.BodyRef(aimed).Shape, w.BodyRef(aimed).Pose) : r.InBox(20f);
            var input = new RayInput(a, b, Filter.Default);
            bool hit = w.CastRay(input, out var h);
            int bestBody = -1;
            float best = float.MaxValue;
            int count = 0;
            foreach (int body in bodies)
            {
                ref var bd = ref w.BodyRef(body);
                if (!Narrow.RayShape(w.Shapes, bd.Shape, bd.Pose, a, b - a, 1f, out float f, out _, out _)) continue;
                count++;
                if (f < best || (f == best && body < bestBody))
                {
                    best = f;
                    bestBody = body;
                }
            }
            Assert.Equal(bestBody >= 0, hit);
            if (hit)
            {
                hits++;
                Assert.Equal(bestBody, h.Body);
                Assert.Equal(best, h.Fraction);
            }
            var any = new AnyCollector<RayHit>(1f);
            Assert.Equal(hit, w.CastRay(input, ref any));
            var collect = new AllCollector<RayHit>(1f, all);
            w.CastRay(input, ref collect);
            all = collect.Hits;
            Assert.Equal(count, collect.Count);
        }
        Assert.True(hits > 1600);
        all.Dispose();
        w.Dispose();
    }

    static Convex RandomClosedFormConvex(ref ShapeStore store, ref FuzzRng r, int kind, V3 at)
    {
        switch (kind)
        {
            case 0:
                return Convex.Point(at, r.R(0f, 0.8f));
            case 1:
            {
                var d = r.Dir() * r.R(0f, 1.2f);
                var c = default(Convex);
                c.Type = ShapeType.Capsule;
                c.P0 = at - d;
                c.P1 = at + d;
                c.Radius = r.R(0f, 0.6f);
                return c;
            }
            case 2:
            {
                int b = store.AddBox(default, new V3(r.R(0.1f, 1.5f), r.R(0.1f, 1.5f), r.R(0.1f, 1.5f)), Q.Identity, r.F() < 0.5f ? 0f : r.R(0f, 0.1f));
                return Convex.FromShape(store, store[b], new Pose(r.Rot(), at));
            }
            default:
            {
                var c0 = at + r.InBox(1.5f);
                var c1 = at + r.InBox(1.5f);
                var c2 = at + r.InBox(1.5f);
                return Convex.Triangle(c0, c1, c2, r.F() < 0.7f ? 0f : r.R(0f, 0.2f));
            }
        }
    }

    static Convex Shift(Convex c, V3 d)
    {
        c.P0 += d;
        c.P1 += d;
        c.P2 += d;
        c.P3 += d;
        return c;
    }

    [Fact]
    public void ClosedFormMatchesGjkAndEpa()
    {
        var r = new FuzzRng(0xBADC0DEul);
        var store = ShapeStore.Create();
        int compared = 0, penetrations = 0;
        int[] pairs = { 0, 0, 0, 1, 1, 1, 0, 2, 1, 2, 0, 3, 1, 3 };
        for (int i = 0; i < 70000; i++)
        {
            int p = i % 7;
            int ka = pairs[p * 2], kb = pairs[p * 2 + 1];
            var b = RandomClosedFormConvex(ref store, ref r, kb, r.InBox(2f));
            var a = RandomClosedFormConvex(ref store, ref r, ka, b.Center + r.Dir() * r.R(0f, 3.5f));
            if ((i & 1) != 0) (a, b) = (b, a);
            Assert.True(Gjk.ClosedForm(a, b, out var c) || b.Type == ShapeType.Triangle || a.Type == ShapeType.Triangle);
            if (!Gjk.ClosedForm(a, b, out c)) continue;
            var g = Gjk.GjkDistance(a, b);
            Assert.InRange(M.Length(c.Normal), 0.9999f, 1.0001f);
            Assert.InRange(M.Dot(c.PointA - c.PointB, c.Normal) - c.Distance, -2e-4f, 2e-4f);
            float radii = a.Radius + b.Radius;
            float core = g.Distance + radii;
            if (core > 1e-3f)
            {
                compared++;
                Assert.InRange(c.Distance - g.Distance, -2e-4f, 2e-4f);
                if (core > 5e-2f) Assert.True(M.Dot(c.Normal, g.Normal) > 0.995f);
                continue;
            }
            penetrations++;
            Assert.True(c.Distance <= 2e-3f);
            Assert.True(Gjk.GjkDistance(Shift(a, c.Normal * (2e-3f - c.Distance)), b).Distance > 0f);
            if (c.Distance < -4e-3f) Assert.True(Gjk.GjkDistance(Shift(a, c.Normal * (-2e-3f - c.Distance)), b).Distance <= 1e-4f);
            if (g.Distance > c.Distance + 3e-3f && g.Distance < 0f)
            {
                bool epaSeparates = Gjk.GjkDistance(Shift(a, g.Normal * (2e-3f - g.Distance)), b).Distance > 0f;
                Assert.False(epaSeparates, $"case {i}: a shallower exit of {g.Distance} along {g.Normal} than the closed form {c.Distance}");
            }
        }
        Assert.True(compared > 30000);
        Assert.True(penetrations > 5000);
        store.Dispose();
    }

    static float Probe(in ShapeStore store, int moving, Q rot, V3 at, int target, in Pose targetPose, float within)
    {
        return Narrow.DistanceShape(store, moving, new Pose(rot, at), target, targetPose, within, out float d, out _, out _, out _) ? d : float.MaxValue;
    }

    [Fact]
    public void ShapeCastsMatchSteppedBruteForce()
    {
        var r = new FuzzRng(0xFEEDFACEul);
        var store = ShapeStore.Create();
        var pool = new List<int>[Kinds];
        for (int k = 0; k < Kinds; k++)
        {
            pool[k] = new List<int>();
            for (int i = 0; i < 6; i++) pool[k].Add(MakeShape(ref store, ref r, k));
        }
        const float tol = 2e-3f;
        const int steps = 160;
        int hits = 0, cases = 0;
        for (int i = 0; i < 4000; i++)
        {
            int moving = pool[r.I(5)][r.I(6)];
            int target = pool[r.I(Kinds)][r.I(6)];
            var tp = new Pose(r.Rot(), r.InBox(3f));
            var rot = r.Rot();
            var aim = Center(store, target, tp);
            float reach = Reach(store, target) + Reach(store, moving);
            var start = aim + r.Dir() * (reach + r.R(0.1f, 3f));
            var localCenter = store[moving].LocalBounds.Center;
            start -= rot * localCenter;
            if (Probe(store, moving, rot, start, target, tp, 0.05f) <= 0.05f) continue;
            var goal = aim + r.InBox(reach * 0.7f) - rot * localCenter;
            var translation = (goal - start) * r.R(0.3f, 1.6f);
            cases++;
            bool hit = Narrow.CastShape(store, moving, new Pose(rot, start), translation, target, tp, 1f, out float f, out _, out var n, out _);
            float minD = float.MaxValue;
            int first = -1;
            for (int k = 0; k <= steps; k++)
            {
                float d = Probe(store, moving, rot, start + translation * (k / (float)steps), target, tp, 0.05f);
                minD = M.Min(minD, d);
                if (d <= 0f)
                {
                    first = k;
                    break;
                }
            }
            float fb = float.MaxValue;
            if (first > 0)
            {
                float lo = (first - 1) / (float)steps, hi = first / (float)steps;
                for (int it = 0; it < 30; it++)
                {
                    float mid = (lo + hi) * 0.5f;
                    if (Probe(store, moving, rot, start + translation * mid, target, tp, 0.05f) <= 0f) hi = mid;
                    else lo = mid;
                }
                fb = hi;
            }
            if (hit)
            {
                hits++;
                float at = Probe(store, moving, rot, start + translation * f, target, tp, 2f * tol);
                Assert.InRange(at, -tol, 2f * tol);
                Assert.InRange(M.Length(n), 0.999f, 1.001f);
                if (fb != float.MaxValue) Assert.True(f <= fb + tol, $"case {i}: cast {f} after first contact {fb}");
            }
            else
            {
                Assert.True(minD > -tol, $"case {i}: cast missed a contact of depth {minD} at {fb}");
            }
        }
        Assert.True(cases > 3500);
        Assert.True(hits > 1300);
        store.Dispose();
    }

    [Fact]
    public void WorldShapeCastsMatchPerBodyCasts()
    {
        var r = new FuzzRng(0xABCDEFul);
        var w = World.Create();
        var bodies = new List<int>();
        for (int i = 0; i < 50; i++)
        {
            int kind = i % Kinds;
            int shape = MakeShape(ref w.Shapes, ref r, kind);
            bodies.Add(w.AddStatic(shape, new Pose(r.Rot(), r.InBox(12f)), Filter.Default));
        }
        var casters = new List<int>();
        for (int i = 0; i < 10; i++) casters.Add(MakeShape(ref w.Shapes, ref r, i % 5));
        w.UpdateBroadphase();
        int hits = 0;
        for (int i = 0; i < 1200; i++)
        {
            int shape = casters[r.I(casters.Count)];
            var start = new Pose(r.Rot(), r.InBox(16f));
            var translation = r.InBox(16f);
            bool hit = w.CastShape(new CastInput(shape, start, translation, Filter.Default), out var h);
            int bestBody = -1;
            float best = float.MaxValue;
            foreach (int body in bodies)
            {
                ref var bd = ref w.BodyRef(body);
                if (!Narrow.CastShape(w.Shapes, shape, start, translation, bd.Shape, bd.Pose, 1f, out float f, out _, out _, out _)) continue;
                if (f < best || (f == best && body < bestBody))
                {
                    best = f;
                    bestBody = body;
                }
            }
            Assert.Equal(bestBody >= 0, hit);
            if (!hit) continue;
            hits++;
            Assert.Equal(best, h.Fraction);
            Assert.Equal(bestBody, h.Body);
        }
        Assert.True(hits > 200);
        w.Dispose();
    }
}
