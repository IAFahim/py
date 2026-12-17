using Py;
using Xunit;

namespace Py.Tests;

public class ClosedFormTests
{
    static ShapeStore store = ShapeStore.Create();

    static Convex C(int shape, V3 pos) => Convex.FromShape(store, store[shape], new Pose(Q.Identity, pos));

    static Convex C(int shape, V3 pos, Q rot) => Convex.FromShape(store, store[shape], new Pose(rot, pos));

    static void Near(float expected, float actual, float tol) => Assert.InRange(actual, expected - tol, expected + tol);

    static void Consistent(in ConvexDistance d)
    {
        Near(1f, M.Length(d.Normal), 1e-4f);
        Near(d.Distance, M.Dot(d.PointA - d.PointB, d.Normal), 1e-4f);
    }

    static void Flipped(in Convex a, in Convex b)
    {
        var ab = Gjk.Distance(a, b);
        var ba = Gjk.Distance(b, a);
        Assert.Equal(ab.Distance, ba.Distance);
        Assert.Equal(ab.Normal, -ba.Normal);
        Assert.Equal(ab.PointA, ba.PointB);
        Assert.Equal(ab.PointB, ba.PointA);
    }

    [Fact]
    public void SphereSphereSeparatedAndPenetrating()
    {
        int s = store.AddSphere(default, 1f);
        int t = store.AddSphere(default, 0.5f);
        var a = C(s, new V3(0f, 3f, 0f));
        var b = C(t, default);
        Assert.True(Gjk.ClosedForm(a, b, out var d));
        Near(1.5f, d.Distance, 1e-6f);
        Near(1f, d.Normal.y, 1e-6f);
        Near(2f, d.PointA.y, 1e-6f);
        Near(0.5f, d.PointB.y, 1e-6f);
        var p = Gjk.Distance(C(s, new V3(0.5f, 0f, 0f)), b);
        Near(-1f, p.Distance, 1e-6f);
        Near(1f, p.Normal.x, 1e-6f);
        Consistent(p);
        var same = Gjk.Distance(C(s, default), b);
        Near(-1.5f, same.Distance, 1e-6f);
        Consistent(same);
        Flipped(a, b);
    }

    [Fact]
    public void SphereCapsuleSideAndCap()
    {
        int s = store.AddSphere(default, 0.25f);
        int c = store.AddCapsule(new V3(0f, -1f, 0f), new V3(0f, 1f, 0f), 0.5f);
        var side = Gjk.Distance(C(s, new V3(2f, 0.3f, 0f)), C(c, default));
        Near(1.25f, side.Distance, 1e-6f);
        Near(1f, side.Normal.x, 1e-6f);
        Near(0.3f, side.PointB.y, 1e-6f);
        var cap = Gjk.Distance(C(s, new V3(0f, 2f, 0f)), C(c, default));
        Near(0.25f, cap.Distance, 1e-6f);
        Near(1f, cap.Normal.y, 1e-6f);
        var core = Gjk.Distance(C(s, new V3(0f, 0.2f, 0f)), C(c, default));
        Near(-0.75f, core.Distance, 1e-6f);
        Near(0f, core.Normal.y, 1e-6f);
        Consistent(core);
        Flipped(C(s, new V3(2f, 0.3f, 0f)), C(c, default));
    }

    [Fact]
    public void CapsuleCapsuleCrossedSkewAndParallel()
    {
        int a = store.AddCapsule(new V3(-1f, 0f, 0f), new V3(1f, 0f, 0f), 0.25f);
        int b = store.AddCapsule(new V3(0f, 0f, -1f), new V3(0f, 0f, 1f), 0.25f);
        var skew = Gjk.Distance(C(a, new V3(0.3f, 2f, 0.1f)), C(b, default));
        Near(1.5f, skew.Distance, 1e-6f);
        Near(1f, skew.Normal.y, 1e-6f);
        Near(0f, skew.PointA.x, 1e-6f);
        Near(0.1f, skew.PointB.z, 1e-6f);
        var crossed = Gjk.Distance(C(a, new V3(0f, 0f, 0f)), C(b, default));
        Near(-0.5f, crossed.Distance, 1e-6f);
        Near(1f, MathF.Abs(crossed.Normal.y), 1e-6f);
        Consistent(crossed);
        var parallel = Gjk.Distance(C(a, new V3(0.5f, 0.3f, 0f)), C(a, default));
        Near(-0.2f, parallel.Distance, 1e-6f);
        Near(1f, parallel.Normal.y, 1e-6f);
        var collinear = Gjk.Distance(C(a, new V3(0.5f, 0f, 0f)), C(a, default));
        Near(-0.5f, collinear.Distance, 1e-6f);
        Near(0f, collinear.Normal.x, 1e-6f);
        Consistent(collinear);
    }

    [Fact]
    public void SphereTriangleFaceEdgeAndInPlane()
    {
        var tri = Convex.Triangle(new V3(-1f, 0f, -1f), new V3(0f, 0f, 2f), new V3(2f, 0f, -1f), 0f);
        var face = Gjk.Distance(Convex.Point(new V3(0.2f, 1f, 0f), 0.5f), tri);
        Near(0.5f, face.Distance, 1e-6f);
        Near(1f, face.Normal.y, 1e-6f);
        Near(0f, face.PointB.y, 1e-6f);
        var below = Gjk.Distance(Convex.Point(new V3(0.2f, -0.3f, 0f), 0.5f), tri);
        Near(-0.2f, below.Distance, 1e-6f);
        Near(-1f, below.Normal.y, 1e-6f);
        var inPlane = Gjk.Distance(Convex.Point(new V3(0.2f, 0f, 0f), 0.5f), tri);
        Near(-0.5f, inPlane.Distance, 1e-6f);
        Near(1f, inPlane.Normal.y, 1e-6f);
        Consistent(inPlane);
        var edge = Gjk.Distance(Convex.Point(new V3(0.5f, 0f, -2f), 0.25f), tri);
        Near(0.75f, edge.Distance, 1e-6f);
        Near(-1f, edge.Normal.z, 1e-6f);
        var rounded = Gjk.Distance(Convex.Point(new V3(0.2f, 1f, 0f), 0.5f), Convex.Triangle(new V3(-1f, 0f, -1f), new V3(0f, 0f, 2f), new V3(2f, 0f, -1f), 0.1f));
        Near(0.4f, rounded.Distance, 1e-6f);
    }

    [Fact]
    public void CapsuleTriangleParallelPiercingAndAbove()
    {
        var tri = Convex.Triangle(new V3(-5f, 0f, -5f), new V3(0f, 0f, 5f), new V3(5f, 0f, -5f), 0f);
        int flat = store.AddCapsule(new V3(-1f, 0f, 0f), new V3(1f, 0f, 0f), 0.3f);
        var inPlane = Gjk.Distance(C(flat, default), tri);
        Near(-0.3f, inPlane.Distance, 1e-6f);
        Near(1f, inPlane.Normal.y, 1e-6f);
        Consistent(inPlane);
        var sunk = Gjk.Distance(C(flat, new V3(0f, 0.1f, 0f)), tri);
        Near(-0.2f, sunk.Distance, 1e-6f);
        Near(1f, sunk.Normal.y, 1e-6f);
        var under = Gjk.Distance(C(flat, new V3(0f, -0.1f, 0f)), tri);
        Near(-0.2f, under.Distance, 1e-6f);
        Near(-1f, under.Normal.y, 1e-6f);
        int stand = store.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        var pierce = Gjk.Distance(C(stand, new V3(0f, -1f, 0f)), tri);
        Near(-1f, pierce.Distance, 1e-5f);
        Near(1f, pierce.Normal.y, 1e-5f);
        Consistent(pierce);
        var above = Gjk.Distance(C(stand, new V3(0.5f, 0.25f, 0.5f)), tri);
        Near(0.25f, above.Distance, 1e-6f);
        Near(1f, above.Normal.y, 1e-6f);
        var tilted = Gjk.Distance(C(stand, new V3(0.5f, -0.2f, 0.5f), M.AxisAngle(V3.Forward, 0.4f)), tri);
        var generic = Gjk.GjkDistance(C(stand, new V3(0.5f, -0.2f, 0.5f), M.AxisAngle(V3.Forward, 0.4f)), tri);
        Near(generic.Distance, tilted.Distance, 1e-4f);
        Assert.True(M.Dot(generic.Normal, tilted.Normal) > 0.999f);
    }

    [Fact]
    public void SphereBoxOutsideEdgeAndInside()
    {
        int box = store.AddBox(new V3(0f, 0f, 0f), new V3(1f, 2f, 3f), Q.Identity);
        var rot = M.AxisAngle(V3.Up, 0.7f);
        var face = Gjk.Distance(Convex.Point(rot * new V3(0.2f, 3f, 0.5f), 0.5f), C(box, default, rot));
        Near(0.5f, face.Distance, 1e-5f);
        Near(1f, face.Normal.y, 1e-5f);
        var corner = Gjk.Distance(Convex.Point(new V3(2f, 3f, 4f), 0.1f), C(box, default));
        Near(MathF.Sqrt(3f) - 0.1f, corner.Distance, 1e-5f);
        var inside = Gjk.Distance(Convex.Point(new V3(0.7f, 0.5f, -0.1f), 0.2f), C(box, default));
        Near(-0.5f, inside.Distance, 1e-6f);
        Near(1f, inside.Normal.x, 1e-6f);
        Consistent(inside);
        int bevel = store.AddBox(default, new V3(1f), Q.Identity, 0.2f);
        var bev = Gjk.Distance(Convex.Point(new V3(0f, 2f, 0f), 0.5f), C(bevel, default));
        Near(0.5f, bev.Distance, 1e-6f);
        var bevCorner = Gjk.Distance(Convex.Point(new V3(2f, 2f, 2f), 0f), C(bevel, default));
        Near(MathF.Sqrt(3f) * 1.2f - 0.2f, bevCorner.Distance, 1e-5f);
    }

    [Fact]
    public void CapsuleBoxStandingLyingAndEdges()
    {
        int box = store.AddBox(default, new V3(5f, 0.5f, 5f), Q.Identity);
        int cap = store.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        var stand = Gjk.Distance(C(cap, new V3(1f, 0.75f, 0f)), C(box, default));
        Near(0.25f, stand.Distance, 1e-6f);
        Near(1f, stand.Normal.y, 1e-6f);
        var sunk = Gjk.Distance(C(cap, new V3(1f, -0.25f, 0f)), C(box, default));
        Near(-0.75f, sunk.Distance, 1e-6f);
        Near(1f, sunk.Normal.y, 1e-6f);
        Consistent(sunk);
        int lying = store.AddCapsule(new V3(-1f, 0f, 0f), new V3(1f, 0f, 0f), 0.25f);
        var inside = Gjk.Distance(C(lying, new V3(0f, 0.3f, 0f)), C(box, default));
        Near(-0.45f, inside.Distance, 1e-6f);
        Near(1f, inside.Normal.y, 1e-6f);
        int small = store.AddBox(default, new V3(0.5f), Q.Identity);
        var over = Gjk.Distance(C(lying, new V3(0f, 1f, 0.2f)), C(small, default));
        Near(0.25f, over.Distance, 1e-6f);
        Near(1f, over.Normal.y, 1e-6f);
        var rot = M.Normalize(M.EulerXyz(new V3(0.3f, 0.9f, -0.4f)));
        var tilted = C(cap, new V3(0.4f, 0.2f, 0.3f), rot);
        var closed = Gjk.Distance(tilted, C(small, default));
        var generic = Gjk.GjkDistance(tilted, C(small, default));
        Near(generic.Distance, closed.Distance, 1e-4f);
        Assert.True(M.Dot(generic.Normal, closed.Normal) > 0.999f);
        Consistent(closed);
        Flipped(tilted, C(small, default));
    }

    [Fact]
    public void GjkKeepsItsBestSimplexWhenAStepStalls()
    {
        var tri = Convex.Triangle(new V3(0.86217415f, -1.1187291f, -2.0394776f), new V3(-0.3590834f, -1.5870543f, -0.7560239f), new V3(0.2682376f, -0.65233135f, -0.80414724f), 0f);
        var seg = default(Convex);
        seg.Type = ShapeType.Capsule;
        seg.P0 = new V3(1.7341323f, -2.6499817f, -1.6901264f);
        seg.P1 = new V3(-0.077973366f, -1.3579891f, -1.469779f);
        var g = Gjk.GjkDistance(tri, seg);
        Assert.True(Gjk.ClosedForm(tri, seg, out var c));
        Near(c.Distance, g.Distance, 1e-4f);
        Assert.InRange(g.Lower, g.Distance - 1e-4f, g.Distance + 1e-6f);
    }

    [Fact]
    public void GjkTreatsAFlatTetrahedronAsOutside()
    {
        var a = default(Convex);
        a.Type = ShapeType.Capsule;
        a.P0 = new V3(-1.307824f, 0.77038205f, 0.61107886f);
        a.P1 = new V3(-1.2132865f, 0.8423985f, -0.16617623f);
        var b = default(Convex);
        b.Type = ShapeType.Capsule;
        b.P0 = new V3(-1.6353241f, 0.45831442f, 0.41493836f);
        b.P1 = new V3(-1.1972727f, 1.0870771f, 0.031003565f);
        var g = Gjk.GjkDistance(a, b);
        var c = Gjk.Distance(a, b);
        Assert.True(c.Distance > 0.1f);
        Near(c.Distance, g.Distance, 1e-4f);
    }

    [Fact]
    public void ResultsAreBitIdenticalAcrossCalls()
    {
        int cap = store.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        var tri = Convex.Triangle(new V3(-1f, 0.1f, -1f), new V3(0f, -0.2f, 2f), new V3(2f, 0.05f, -1f), 0f);
        var a = Gjk.Distance(C(cap, new V3(0.1f, -0.7f, 0.2f), M.AxisAngle(V3.Right, 0.3f)), tri);
        var b = Gjk.Distance(C(cap, new V3(0.1f, -0.7f, 0.2f), M.AxisAngle(V3.Right, 0.3f)), tri);
        Assert.Equal(BitConverter.SingleToInt32Bits(a.Distance), BitConverter.SingleToInt32Bits(b.Distance));
        Assert.Equal(a.Normal, b.Normal);
        Assert.Equal(a.PointA, b.PointA);
    }
}

public class HullTests
{
    static V3[] Cube(float h)
    {
        var p = new List<V3>();
        for (int i = 0; i < 8; i++) p.Add(new V3((i & 1) != 0 ? h : -h, (i & 2) != 0 ? h : -h, (i & 4) != 0 ? h : -h));
        return p.ToArray();
    }

    [Fact]
    public void CubeHullHasSixQuadsAndExactMass()
    {
        var store = ShapeStore.Create();
        var pts = new List<V3>(Cube(1f));
        pts.Add(default);
        pts.Add(new V3(0.5f, -0.2f, 0.3f));
        pts.Add(new V3(1f, 1f, 1f + 1e-7f));
        pts.Add(new V3(0f, 1f, 0f));
        pts.Add(new V3(1f, 0f, 1f));
        int id = store.AddConvexHull(pts.ToArray());
        var s = store[id];
        Assert.Equal(ShapeType.ConvexHull, s.Type);
        Assert.Equal(8, s.Count);
        Assert.Equal(6, s.Count2);
        for (int f = 0; f < 6; f++)
        {
            var face = store.Faces[s.Data2 + f];
            Assert.Equal(4, face.Count);
            Assert.InRange(face.Distance, 0.9999f, 1.0001f);
            Assert.InRange(M.CMax(M.Abs(face.Normal)), 0.9999f, 1.0001f);
            for (int k = 0; k < face.Count; k++)
            {
                var v = store.Vertices[s.Data + store.FaceIndices[face.FirstIndex + k]];
                Assert.InRange(M.Dot(face.Normal, v) - face.Distance, -1e-5f, 1e-5f);
            }
        }
        Assert.InRange(s.Mass.Volume, 7.9999f, 8.0001f);
        Assert.InRange(M.Length(s.Mass.InertiaFrame.pos), 0f, 1e-5f);
        Assert.InRange(s.Mass.InertiaTensor.x, 0.6666f, 0.6667f);
        Assert.InRange(s.Mass.InertiaTensor.y, 0.6666f, 0.6667f);
        Assert.InRange(s.Mass.InertiaTensor.z, 0.6666f, 0.6667f);
        store.Dispose();
    }

    [Fact]
    public void RotatedBoxHullRecoversPrincipalAxes()
    {
        var store = ShapeStore.Create();
        var rot = M.Normalize(M.EulerXyz(new V3(0.4f, -0.9f, 1.3f)));
        var off = new V3(3f, -2f, 1f);
        var pts = new V3[8];
        for (int i = 0; i < 8; i++) pts[i] = off + rot * new V3((i & 1) != 0 ? 1f : -1f, (i & 2) != 0 ? 2f : -2f, (i & 4) != 0 ? 3f : -3f);
        int id = store.AddConvexHull(pts);
        var s = store[id];
        Assert.Equal(6, s.Count2);
        Assert.InRange(s.Mass.Volume, 47.99f, 48.01f);
        Assert.InRange(M.Length(s.Mass.InertiaFrame.pos - off), 0f, 1e-4f);
        var expected = new[] { (16f + 36f) / 12f, (4f + 36f) / 12f, (4f + 16f) / 12f };
        var axes = new[] { V3.Right, V3.Up, V3.Forward };
        var frame = s.Mass.InertiaFrame.rot;
        for (int i = 0; i < 3; i++)
        {
            float value = s.Mass.InertiaTensor[i];
            var principal = frame * axes[i];
            int match = -1;
            for (int k = 0; k < 3; k++)
                if (MathF.Abs(value - expected[k]) < 1e-3f) match = k;
            Assert.True(match >= 0);
            Assert.InRange(MathF.Abs(M.Dot(principal, rot * axes[match])), 0.999f, 1.001f);
        }
        store.Dispose();
    }

    [Fact]
    public void SphereCloudHullIsConvexAndSupportsLikeThePoints()
    {
        var store = ShapeStore.Create();
        var pts = new V3[400];
        float golden = M.Pi * (3f - MathF.Sqrt(5f));
        for (int i = 0; i < pts.Length; i++)
        {
            float y = 1f - (i + 0.5f) * 2f / pts.Length;
            float r = MathF.Sqrt(1f - y * y);
            M.SinCos(golden * i, out float sn, out float cs);
            pts[i] = new V3(cs * r, y, sn * r) * 2f;
        }
        int id = store.AddConvexHull(pts, 0.05f);
        var s = store[id];
        Assert.Equal(pts.Length, s.Count);
        float sphere = 4f / 3f * M.Pi * 8f;
        Assert.InRange(s.Mass.Volume, sphere * 0.97f, sphere);
        Assert.InRange(M.Length(s.Mass.InertiaFrame.pos), 0f, 1e-3f);
        for (int f = 0; f < s.Count2; f++)
        {
            var face = store.Faces[s.Data2 + f];
            for (int v = 0; v < s.Count; v++)
                Assert.True(M.Dot(face.Normal, store.Vertices[s.Data + v]) - face.Distance < 1e-4f);
        }
        var c = Convex.FromShape(store, s, Pose.Identity);
        for (int i = 0; i < 200; i++)
        {
            M.SinCos(i * 0.37f, out float a, out float b);
            var dir = M.Normalize(new V3(a, b * 0.3f + 0.1f, MathF.Sqrt(MathF.Abs(a * b)) - 0.2f));
            float best = -float.MaxValue;
            for (int k = 0; k < pts.Length; k++) best = M.Max(best, M.Dot(pts[k], dir));
            Assert.InRange(M.Dot(c.Support(dir), dir), best - 1e-5f, best + 1e-5f);
        }
        store.Dispose();
    }

    [Fact]
    public void FlatAndLinearInputsDegradeGracefully()
    {
        var store = ShapeStore.Create();
        var square = new[] { new V3(0f, 0f, 0f), new V3(1f, 0f, 0f), new V3(1f, 0f, 1f), new V3(0f, 0f, 1f), new V3(0.5f, 0f, 0.5f), new V3(0.5f, 0f, 0f) };
        var s = store[store.AddConvexHull(square)];
        Assert.Equal(4, s.Count);
        Assert.Equal(2, s.Count2);
        Assert.Equal(0f, s.Mass.Volume);
        Assert.InRange(store.Faces[s.Data2].Normal.y + store.Faces[s.Data2 + 1].Normal.y, -1e-6f, 1e-6f);
        var line = new[] { new V3(0f, 0f, 0f), new V3(1f, 1f, 1f), new V3(0.5f, 0.5f, 0.5f), new V3(2f, 2f, 2f) };
        var l = store[store.AddConvexHull(line)];
        Assert.Equal(2, l.Count);
        Assert.Equal(0, l.Count2);
        var one = store[store.AddConvexHull(new[] { new V3(1f, 2f, 3f), new V3(1f, 2f, 3f) })];
        Assert.Equal(1, one.Count);
        store.Dispose();
    }

    [Fact]
    public void HullBuildIsDeterministic()
    {
        var pts = new V3[300];
        ulong x = 88172645463325252ul;
        for (int i = 0; i < pts.Length; i++)
        {
            var c = new float[3];
            for (int k = 0; k < 3; k++)
            {
                x ^= x << 13;
                x ^= x >> 7;
                x ^= x << 17;
                c[k] = (x >> 40) * (1f / 16777216f) * 2f - 1f;
            }
            pts[i] = new V3(c[0], c[1] * 0.5f, c[2] * 2f);
        }
        var a = ShapeStore.Create();
        var b = ShapeStore.Create();
        var sa = a[a.AddConvexHull(pts)];
        var sb = b[b.AddConvexHull(pts)];
        Assert.Equal(sa.Count, sb.Count);
        Assert.Equal(sa.Count2, sb.Count2);
        Assert.Equal(sa.Mass.InertiaTensor, sb.Mass.InertiaTensor);
        Assert.Equal(sa.Mass.InertiaFrame, sb.Mass.InertiaFrame);
        for (int i = 0; i < a.FaceIndices.Length; i++) Assert.Equal(a.FaceIndices[i], b.FaceIndices[i]);
        Assert.InRange(sa.Mass.Volume, 0.5f, 8f);
        a.Dispose();
        b.Dispose();
    }

    [Fact]
    public void HullDistanceMatchesBox()
    {
        var store = ShapeStore.Create();
        int hull = store.AddConvexHull(Cube(0.5f));
        int box = store.AddBox(default, new V3(0.5f), Q.Identity);
        int sphere = store.AddSphere(default, 0.3f);
        var rot = M.Normalize(M.EulerXyz(new V3(0.2f, 0.5f, 0.1f)));
        var probe = Convex.FromShape(store, store[sphere], new Pose(Q.Identity, new V3(0.9f, 0.4f, -0.2f)));
        var dh = Gjk.Distance(probe, Convex.FromShape(store, store[hull], new Pose(rot, default)));
        var db = Gjk.Distance(probe, Convex.FromShape(store, store[box], new Pose(rot, default)));
        Assert.InRange(dh.Distance - db.Distance, -1e-4f, 1e-4f);
        store.Dispose();
    }
}

public class HeightfieldTests
{
    struct Counter : ILeafVisitor
    {
        public int Leaves;

        public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
        {
            Leaves++;
            return true;
        }

        public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction) => true;
    }

    static float[] Heights(int n)
    {
        var h = new float[n * n];
        for (int z = 0; z < n; z++)
            for (int x = 0; x < n; x++)
                h[z * n + x] = M.Sin(x * 0.21f) * M.Cos(z * 0.17f) * 2f + (x * 7 + z * 13) % 5 * 0.1f;
        return h;
    }

    [Fact]
    public void LongRayVisitsOnlyCrossedCells()
    {
        var store = ShapeStore.Create();
        int n = 512;
        int hf = store.AddHeightfield(Heights(n), n, n, new V3(1f, 1f, 1f));
        var v = new Counter();
        ShapeTraverse.Sweep(store, store[hf], new V3(0.5f, 5f, 3.5f), new V3(510f, -6f, 400f), default, 1f, ref v);
        Assert.InRange(v.Leaves, 1, 2 * 4 * 512);
        var vert = new Counter();
        ShapeTraverse.Sweep(store, store[hf], new V3(100.5f, 50f, 200.5f), new V3(0f, -100f, 0f), default, 1f, ref vert);
        Assert.Equal(2, vert.Leaves);
        store.Dispose();
    }

    [Fact]
    public void RaysMatchBruteForceOverEveryTriangle()
    {
        var store = ShapeStore.Create();
        int n = 48;
        var scale = new V3(0.7f, 1.3f, 1.1f);
        var heights = Heights(n);
        int hf = store.AddHeightfield(heights, n, n, scale);
        var pose = new Pose(M.AxisAngle(V3.Up, 0.3f), new V3(-5f, 1f, 2f));
        ulong seed = 0x9E3779B97F4A7C15ul;
        float Next()
        {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            return (seed >> 40) * (1f / 16777216f);
        }
        int hits = 0;
        for (int i = 0; i < 3000; i++)
        {
            var a = pose.Apply(new V3(Next() * 40f - 3f, Next() * 12f - 3f, Next() * 60f - 3f));
            var b = pose.Apply(new V3(Next() * 40f - 3f, Next() * 12f - 3f, Next() * 60f - 3f));
            var d = b - a;
            bool hit = Narrow.RayShape(store, hf, pose, a, d, 1f, out float f, out _, out int key);
            var la = pose.InverseApply(a);
            var ld = pose.InverseRotate(d);
            float best = float.MaxValue;
            for (int z = 0; z < n - 1; z++)
            {
                for (int x = 0; x < n - 1; x++)
                {
                    var p00 = new V3(x * scale.x, heights[z * n + x] * scale.y, z * scale.z);
                    var p10 = new V3((x + 1) * scale.x, heights[z * n + x + 1] * scale.y, z * scale.z);
                    var p01 = new V3(x * scale.x, heights[(z + 1) * n + x] * scale.y, (z + 1) * scale.z);
                    var p11 = new V3((x + 1) * scale.x, heights[(z + 1) * n + x + 1] * scale.y, (z + 1) * scale.z);
                    if (Narrow.RayTriangle(la, ld, p00, p01, p11, 1f, out float t0, out _) && t0 < best) best = t0;
                    if (Narrow.RayTriangle(la, ld, p00, p11, p10, 1f, out float t1, out _) && t1 < best) best = t1;
                }
            }
            Assert.Equal(best != float.MaxValue, hit);
            if (hit)
            {
                hits++;
                Assert.Equal(best, f);
            }
        }
        Assert.True(hits > 300);
        store.Dispose();
    }

    [Fact]
    public void SphereCastAlongLongPathMatchesBruteForce()
    {
        var store = ShapeStore.Create();
        int n = 64;
        var heights = Heights(n);
        int hf = store.AddHeightfield(heights, n, n, V3.One);
        int sph = store.AddSphere(default, 0.4f);
        ulong seed = 12345ul;
        float Next()
        {
            seed ^= seed << 13;
            seed ^= seed >> 7;
            seed ^= seed << 17;
            return (seed >> 40) * (1f / 16777216f);
        }
        for (int i = 0; i < 200; i++)
        {
            var start = new V3(Next() * 63f, 4f + Next() * 3f, Next() * 63f);
            var end = new V3(Next() * 63f, -3f + Next() * 3f, Next() * 63f);
            bool hit = Narrow.CastShape(store, sph, new Pose(Q.Identity, start), end - start, hf, Pose.Identity, 1f, out float f, out _, out _, out _);
            float best = float.MaxValue;
            var moving = Convex.Point(start, 0.4f);
            for (int z = 0; z < n - 1; z++)
            {
                for (int x = 0; x < n - 1; x++)
                {
                    var p00 = new V3(x, heights[z * n + x], z);
                    var p10 = new V3(x + 1, heights[z * n + x + 1], z);
                    var p01 = new V3(x, heights[(z + 1) * n + x], z + 1);
                    var p11 = new V3(x + 1, heights[(z + 1) * n + x + 1], z + 1);
                    if (Narrow.CastConvex(moving, end - start, Convex.Triangle(p00, p01, p11, 0f), 1f, out float t0, out _, out _) && t0 < best) best = t0;
                    if (Narrow.CastConvex(moving, end - start, Convex.Triangle(p00, p11, p10, 0f), 1f, out float t1, out _, out _) && t1 < best) best = t1;
                }
            }
            Assert.Equal(best != float.MaxValue, hit);
            if (hit) Assert.InRange(f, best - 1e-6f, best + 1e-6f);
        }
        store.Dispose();
    }
}
