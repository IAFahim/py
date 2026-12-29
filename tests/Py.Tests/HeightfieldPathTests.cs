using System;
using Py;
using Xunit;

namespace Py.Tests;

public class HeightfieldPathTests
{
    struct RefRay : ILeafVisitor
    {
        public V3 Start;
        public V3 Delta;
        public float Best;
        public V3 Normal;
        public int SubKey;
        public bool Hit;

        public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
        {
            if (Narrow.RayConvex(Start, Delta, leaf, maxFraction, out float f, out var n) && (!Hit || f < Best || (f == Best && subKey < SubKey)))
            {
                Best = f;
                Normal = n;
                SubKey = subKey;
                Hit = true;
                maxFraction = f;
            }
            return true;
        }

        public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction) => true;
    }

    struct RefCast : ILeafVisitor
    {
        public Convex Moving;
        public V3 Translation;
        public float Best;
        public V3 Position;
        public V3 Normal;
        public int SubKey;
        public bool Hit;

        public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
        {
            if (Narrow.CastConvex(Moving, Translation, leaf, maxFraction, out float f, out var p, out var n) && (!Hit || f < Best || (f == Best && subKey < SubKey)))
            {
                Best = f;
                Position = p;
                Normal = n;
                SubKey = subKey;
                Hit = true;
                maxFraction = f;
            }
            return true;
        }

        public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction) => true;
    }

    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    static bool Same(V3 a, V3 b) => Bits(a.x) == Bits(b.x) && Bits(a.y) == Bits(b.y) && Bits(a.z) == Bits(b.z);

    static int Field(ref ShapeStore store, ref FuzzRng r, int n, out V3 scale, float radius)
    {
        var h = new float[n * n];
        for (int i = 0; i < h.Length; i++) h[i] = r.F() < 0.1f ? 0f : r.R(-2f, 2f);
        scale = new V3(r.R(0.4f, 2f), r.R(0.3f, 3f), r.R(0.4f, 2f));
        return store.AddHeightfield(h, n, n, scale, radius);
    }

    static float Coord(ref FuzzRng r, float cell, int cells)
    {
        float u = r.F();
        if (u < 0.25f) return r.I(cells + 3) * cell - cell;
        if (u < 0.3f) return r.I(cells + 1) * cell + (r.F() < 0.5f ? -1e-6f : 1e-6f);
        return r.R(-cell, (cells + 1) * cell);
    }

    [Theory]
    [InlineData(3f, 0.75f, true)]
    [InlineData(0.75f, 1.5f, true)]
    [InlineData(3f, 1.5f, true)]
    [InlineData(0f, 0.75f, true)]
    [InlineData(0.75f, 0f, true)]
    [InlineData(0.75f, 0.75f, true)]
    [InlineData(2.875f, 0.75f, true)]
    [InlineData(0.75f, 1.375f, true)]
    [InlineData(3.125f, 0.75f, false)]
    [InlineData(0.75f, 1.625f, false)]
    public void ClosedHeightfieldBoundaryMatchesTheEquivalentMesh(float x, float z, bool expected)
    {
        foreach (var pose in new[] { Pose.Identity, new Pose(new Q(0f, 1f, 0f, 0f), new V3(8f, 2f, -3f)) })
        {
            var w = World.Create(4);
            try
            {
                // Same rectangle, represented once as a 3 x 4 grid with non-uniform
                // spacing and once as two explicit triangles. The mesh does not
                // use the heightfield cell-span pruning code.
                int terrain = w.Shapes.AddHeightfield(new float[12], 3, 4, new V3(1.5f, 1f, 0.5f));
                int mesh = w.Shapes.AddMesh(
                    new[] { V3.Zero, new V3(3f, 0f, 0f), new V3(0f, 0f, 1.5f), new V3(3f, 0f, 1.5f) },
                    new[] { 0, 2, 3, 0, 3, 1 });
                int a = w.AddStatic(terrain, pose, new Filter(1, 4));
                int b = w.AddStatic(mesh, pose, new Filter(2, 4));
                w.UpdateBroadphase();
                var fieldFilter = new Filter(4, 1);
                var meshFilter = new Filter(4, 2);

                var point = new V3(x, 0f, z);
                V3 side = x >= 3f || x <= 0f ? new V3(0f, 0f, 0.25f) : new V3(0.25f, 0f, 0f);
                // The two rays exercise both the vertical fast path and general sweep.
                foreach (var lateral in new[] { V3.Zero, side })
                {
                    var start = pose.Apply(point + new V3(0f, 2f, 0f) - lateral * 0.5f);
                    var end = pose.Apply(point - new V3(0f, 2f, 0f) + lateral * 0.5f);
                    var delta = end - start;
                    Assert.Equal(expected, Narrow.RayShape(w.Shapes, mesh, pose, start, delta, 1f, out float meshFraction, out var meshNormal, out _));
                    Assert.Equal(expected, Narrow.RayShape(w.Shapes, terrain, pose, start, delta, 1f, out float terrainFraction, out var terrainNormal, out _));
                    Assert.Equal(expected, w.CastRay(new RayInput(start, end, meshFilter), out var meshHit));
                    Assert.Equal(expected, w.CastRay(new RayInput(start, end, fieldFilter), out var terrainHit));
                    if (!expected) continue;
                    Assert.Equal(0.5f, meshFraction);
                    Assert.Equal(meshFraction, terrainFraction);
                    Assert.InRange(M.Length(meshNormal - V3.Up), 0f, 1e-6f);
                    Assert.InRange(M.Length(meshNormal - terrainNormal), 0f, 1e-6f);
                    Assert.Equal(b, meshHit.Body);
                    Assert.Equal(a, terrainHit.Body);
                    Assert.Equal(meshHit.Fraction, terrainHit.Fraction);
                    Assert.Equal(meshHit.Position, terrainHit.Position);
                    Assert.InRange(M.Length(meshHit.Normal - terrainHit.Normal), 0f, 1e-6f);
                }

                // A zero-range surface query tests the same closed grid extent
                // through the nearest/overlap path instead of either ray path.
                var surfacePoint = pose.Apply(point);
                Assert.Equal(expected, w.PointDistance(new PointInput(surfacePoint, 0f, meshFilter), out var meshPoint));
                Assert.Equal(expected, w.PointDistance(new PointInput(surfacePoint, 0f, fieldFilter), out var terrainPoint));
                if (expected)
                {
                    Assert.Equal(b, meshPoint.Body);
                    Assert.Equal(a, terrainPoint.Body);
                    Assert.Equal(0f, meshPoint.Distance);
                    Assert.Equal(meshPoint.Distance, terrainPoint.Distance);
                    Assert.InRange(M.Length(meshPoint.Position - terrainPoint.Position), 0f, 1e-5f);
                }
            }
            finally { w.Dispose(); }
        }
    }

    [Theory]
    [InlineData(1ul, 0f)]
    [InlineData(2ul, 0f)]
    [InlineData(3ul, 0.04f)]
    public void RaysMatchTrianglePathBitForBit(ulong seed, float radius)
    {
        var r = new FuzzRng(seed);
        var store = ShapeStore.Create();
        int n = 17;
        int hf = Field(ref store, ref r, n, out var scale, radius);
        int hits = 0, down = 0;
        for (int i = 0; i < 40000; i++)
        {
            var pose = r.F() < 0.7f ? Pose.Identity : r.F() < 0.5f ? new Pose(Q.Identity, r.InBox(3f)) : new Pose(r.Rot(), r.InBox(3f));
            var o = new V3(Coord(ref r, scale.x, n - 1), r.R(-8f, 8f), Coord(ref r, scale.z, n - 1));
            float u = r.F();
            V3 d = u < 0.6f ? new V3(0f, r.R(-12f, 12f), 0f) : u < 0.65f ? new V3(-0f, -r.R(0f, 12f), -0f) : u < 0.7f ? new V3(r.R(-1e-6f, 1e-6f), -6f, 0f) : r.Dir() * r.R(0.1f, 20f);
            var start = pose.Apply(o);
            var delta = pose.Rotate(d);
            float max = r.F() < 0.8f ? 1f : r.R(0f, 1.5f);
            bool hit = Narrow.RayShape(store, hf, pose, start, delta, max, out float f, out var nrm, out int sk);
            var v = new RefRay { Start = pose.InverseApply(start), Delta = pose.InverseRotate(delta), Best = max };
            ShapeTraverse.Sweep(store, store[hf], v.Start, v.Delta, default, max, ref v);
            Assert.Equal(v.Hit, hit);
            Assert.Equal(Bits(v.Best), Bits(f));
            Assert.True(Same(pose.Rotate(v.Normal), nrm), $"case {i}");
            Assert.Equal(v.SubKey, sk);
            if (hit) hits++;
            if (v.Delta.x == 0f && v.Delta.z == 0f) down++;
        }
        Assert.True(hits > 4000, $"{hits} hits");
        Assert.True(down > 4000, $"{down} vertical rays");
        store.Dispose();
    }

    [Theory]
    [InlineData(4ul, 0f)]
    [InlineData(5ul, 0.05f)]
    public void SphereCastsMatchTrianglePathBitForBit(ulong seed, float radius)
    {
        var r = new FuzzRng(seed);
        var store = ShapeStore.Create();
        int n = 13;
        int hf = Field(ref store, ref r, n, out var scale, radius);
        int sphere = store.AddSphere(r.InBox(0.1f), 0.3f);
        int hits = 0;
        for (int i = 0; i < 12000; i++)
        {
            var pose = r.F() < 0.7f ? Pose.Identity : new Pose(r.Rot(), r.InBox(3f));
            var start = new Pose(r.Rot(), pose.Apply(new V3(Coord(ref r, scale.x, n - 1), r.R(-7f, 7f), Coord(ref r, scale.z, n - 1))));
            float u = r.F();
            V3 t = u < 0.4f ? new V3(r.R(-3f, 3f), 0f, r.R(-3f, 3f)) : u < 0.5f ? new V3(0f, -r.R(0f, 9f), 0f) : r.Dir() * r.R(0f, 9f);
            float max = r.F() < 0.8f ? 1f : r.R(0f, 1.5f);
            bool hit = Narrow.CastShape(store, sphere, start, t, hf, pose, max, out float f, out var p, out var nrm, out int sk);
            var rel = pose.Inverse() * start;
            var bounds = Aabb.Transform(rel, store[sphere].LocalBounds);
            var v = new RefCast { Moving = Convex.FromShape(store, store[sphere], rel), Translation = pose.InverseRotate(t), Best = max };
            ShapeTraverse.Sweep(store, store[hf], bounds.Center, v.Translation, bounds.Extents * 0.5f, max, ref v);
            Assert.Equal(v.Hit, hit);
            Assert.Equal(Bits(v.Best), Bits(f));
            Assert.True(Same(pose.Apply(v.Position), p), $"case {i}");
            Assert.True(Same(pose.Rotate(v.Normal), nrm), $"case {i}");
            Assert.Equal(v.SubKey, sk);
            if (hit) hits++;
        }
        Assert.True(hits > 1500, $"{hits} hits");
        store.Dispose();
    }

    [Fact]
    public void SphereTriangleCastMatchesConvexCast()
    {
        var r = new FuzzRng(6ul);
        int hits = 0;
        for (int i = 0; i < 60000; i++)
        {
            var a = r.InBox(2f);
            var b = r.F() < 0.05f ? a : r.InBox(2f);
            var c = r.F() < 0.05f ? a + (b - a) * 0.5f : r.InBox(2f);
            float tr = r.F() < 0.5f ? 0f : r.R(0f, 0.2f);
            var center = r.InBox(4f);
            float rs = r.R(0.05f, 1f);
            var t = r.Dir() * r.R(0f, 10f);
            float max = r.R(0f, 1.2f);
            bool hit = Narrow.CastSphereTriangle(center, rs, t, a, b, c, tr, max, out float f, out var p, out var n);
            bool want = Narrow.CastConvex(Convex.Point(center, rs), t, Convex.Triangle(a, b, c, tr), max, out float wf, out var wp, out var wn);
            Assert.Equal(want, hit);
            Assert.Equal(Bits(wf), Bits(f));
            Assert.True(Same(wp, p) && Same(wn, n), $"case {i}");
            if (hit) hits++;
        }
        Assert.True(hits > 1500, $"{hits} hits");
    }
}
