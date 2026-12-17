using Py;
using Xunit;

namespace Py.Tests;

public class MathTests
{
    [Fact]
    public void TrigMatchesSystemMathWithinOneMillionth()
    {
        for (int i = -20000; i <= 20000; i++)
        {
            float x = i * 0.001f;
            M.SinCos(x, out float s, out float c);
            Assert.InRange(s - (float)Math.Sin(x), -2e-6f, 2e-6f);
            Assert.InRange(c - (float)Math.Cos(x), -2e-6f, 2e-6f);
        }
    }

    [Fact]
    public void AtanFamilyMatchesSystemMath()
    {
        for (int i = -5000; i <= 5000; i++)
        {
            float y = i * 0.013f, x = (i % 97 - 48) * 0.07f;
            Assert.InRange(M.Atan2(y, x) - (float)Math.Atan2(y, x), -3e-6f, 3e-6f);
        }
        for (int i = -1000; i <= 1000; i++)
        {
            float v = i * 0.001f;
            Assert.InRange(M.Acos(v) - (float)Math.Acos(v), -1e-5f, 1e-5f);
            Assert.InRange(M.Asin(v) - (float)Math.Asin(v), -1e-5f, 1e-5f);
        }
    }

    [Fact]
    public void QuaternionRotatesLikeMatrix()
    {
        var q = M.Normalize(M.EulerXyz(new V3(0.3f, -1.1f, 2.0f)));
        var v = new V3(1f, 2f, 3f);
        var a = q * v;
        var b = M3.FromQ(q) * v;
        Assert.InRange(M.Length(a - b), 0f, 1e-5f);
        var back = M.Conjugate(q) * a;
        Assert.InRange(M.Length(back - v), 0f, 1e-5f);
    }
}

public class GjkTests
{
    static ShapeStore store = ShapeStore.Create();

    static Convex C(int shape, V3 pos) => Convex.FromShape(store, store[shape], new Pose(Q.Identity, pos));

    [Fact]
    public void SpheresReportGapAndNormal()
    {
        int s = store.AddSphere(default, 1f);
        var d = Gjk.Distance(C(s, new V3(3f, 0f, 0f)), C(s, default));
        Assert.InRange(d.Distance, 0.9999f, 1.0001f);
        Assert.InRange(d.Normal.x, 0.9999f, 1.0001f);
        Assert.InRange(d.PointB.x, 0.9999f, 1.0001f);
    }

    [Fact]
    public void BoxesPenetrateWithEpaDepth()
    {
        int b = store.AddBox(default, new V3(0.5f), Q.Identity);
        var d = Gjk.Distance(C(b, new V3(0.9f, 0.05f, 0.02f)), C(b, default));
        Assert.InRange(d.Distance, -0.1001f, -0.0999f);
        Assert.InRange(d.Normal.x, 0.999f, 1.001f);
    }

    [Fact]
    public void CapsuleOverBoxSeparation()
    {
        int box = store.AddBox(default, new V3(5f, 0.5f, 5f), Q.Identity);
        int cap = store.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        var d = Gjk.Distance(C(cap, new V3(1f, 0.75f, 0f)), C(box, default));
        Assert.InRange(d.Distance, 0.2499f, 0.2501f);
        Assert.InRange(d.Normal.y, 0.999f, 1.001f);
        var p = Gjk.Distance(C(cap, new V3(1f, -0.25f, 0f)), C(box, default));
        Assert.InRange(p.Distance, -0.7501f, -0.7499f);
        Assert.InRange(p.Normal.y, 0.999f, 1.001f);
    }

    [Fact]
    public void SphereCastHitsBoxTop()
    {
        int box = store.AddBox(default, new V3(5f, 0.5f, 5f), Q.Identity);
        int sph = store.AddSphere(default, 0.5f);
        bool hit = Narrow.CastConvex(C(sph, new V3(0f, 3f, 0f)), new V3(0f, -4f, 0f), C(box, default), 1f, out float f, out var p, out var n);
        Assert.True(hit);
        Assert.InRange(f, 0.4999f, 0.5002f);
        Assert.InRange(n.y, 0.999f, 1.001f);
        Assert.InRange(p.y, 0.499f, 0.501f);
    }

    [Fact]
    public void RotatedBoxRayHitsFace()
    {
        int box = store.AddBox(default, new V3(1f), M.AxisAngle(V3.Up, M.Pi * 0.25f));
        var c = C(box, default);
        bool hit = Narrow.RayConvex(new V3(-5f, 0f, 0f), new V3(10f, 0f, 0f), c, 1f, out float f, out var n);
        Assert.True(hit);
        Assert.InRange(f * 10f, 5f - 1.41422f, 5f - 1.41420f);
        Assert.True(n.x < 0f);
    }
}

public class WorldQueryTests
{
    static World Ground(out int plane)
    {
        var w = World.Create();
        plane = w.Shapes.AddBox(default, new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(plane, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        w.UpdateBroadphase();
        return w;
    }

    [Fact]
    public void RaycastFindsGround()
    {
        var w = Ground(out _);
        Assert.True(w.CastRay(new RayInput(new V3(1f, 10f, 2f), new V3(1f, -10f, 2f), Filter.Default), out var hit));
        Assert.InRange(hit.Fraction, 0.4999f, 0.5001f);
        Assert.InRange(hit.Position.y, -0.001f, 0.001f);
        Assert.InRange(hit.Normal.y, 0.999f, 1.001f);
        w.Dispose();
    }

    [Fact]
    public void FilterHidesBodies()
    {
        var w = World.Create();
        int s = w.Shapes.AddSphere(default, 1f);
        w.AddStatic(s, new Pose(Q.Identity, default), new Filter(2u, 0xffffffffu));
        w.UpdateBroadphase();
        Assert.False(w.CastRay(new RayInput(new V3(-5f, 0f, 0f), new V3(5f, 0f, 0f), new Filter(1u, 1u)), out _));
        Assert.True(w.CastRay(new RayInput(new V3(-5f, 0f, 0f), new V3(5f, 0f, 0f), new Filter(1u, 2u)), out var h));
        Assert.InRange(h.Fraction, 0.3999f, 0.4001f);
        w.Dispose();
    }

    [Fact]
    public void SpanSwitchesLayerForItsTicksOnly()
    {
        var w = World.Create();
        int s = w.Shapes.AddSphere(default, 1f);
        int body = w.AddStatic(s, Pose.Identity, new Filter(1u, 0xffffffffu));
        w.AddSpan(new ModeSpan { Body = body, StartTick = 10, EndTick = 20, Filter = new Filter(4u, 0xffffffffu), ReplaceFilter = 1, SetMode = Modes.NoGravity });
        w.UpdateBroadphase();
        var q = new Filter(1u, 4u);
        w.ApplySpans(9);
        Assert.False(w.CastRay(new RayInput(new V3(-5f, 0f, 0f), new V3(5f, 0f, 0f), q), out _));
        w.ApplySpans(10);
        Assert.True(w.CastRay(new RayInput(new V3(-5f, 0f, 0f), new V3(5f, 0f, 0f), q), out _));
        Assert.Equal(Modes.NoGravity, w.BodyRef(body).Mode);
        w.ApplySpans(20);
        Assert.False(w.CastRay(new RayInput(new V3(-5f, 0f, 0f), new V3(5f, 0f, 0f), q), out _));
        w.Dispose();
    }

    [Fact]
    public void CapsuleCastAndDistanceOnMeshAndHeightfield()
    {
        var w = World.Create();
        var verts = new[] { new V3(-10f, 0f, -10f), new V3(10f, 0f, -10f), new V3(10f, 0f, 10f), new V3(-10f, 0f, 10f) };
        var idx = new[] { 0, 2, 1, 0, 3, 2 };
        int mesh = w.Shapes.AddMesh(verts, idx);
        w.AddStatic(mesh, Pose.Identity, Filter.Default);
        var heights = new float[16 * 16];
        int hf = w.Shapes.AddHeightfield(heights, 16, 16, new V3(1f, 1f, 1f));
        w.AddStatic(hf, new Pose(Q.Identity, new V3(30f, 1f, 0f)), Filter.Default);
        int cap = w.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        w.UpdateBroadphase();
        Assert.True(w.CastShape(new CastInput(cap, new Pose(Q.Identity, new V3(1f, 2f, 1f)), new V3(0f, -4f, 0f), Filter.Default), out var ch));
        Assert.InRange(ch.Fraction, 0.4999f, 0.5003f);
        Assert.InRange(ch.Normal.y, 0.999f, 1.001f);
        Assert.True(w.Distance(new DistanceInput(cap, new Pose(Q.Identity, new V3(35f, 1.25f, 5f)), 1f, Filter.Default), out var dh));
        Assert.InRange(dh.Distance, 0.2499f, 0.2502f);
        Assert.InRange(dh.Normal.y, 0.999f, 1.001f);
        Assert.True(w.CastRay(new RayInput(new V3(35f, 5f, 5f), new V3(35f, -5f, 5f), Filter.Default), out var rh));
        Assert.InRange(rh.Position.y, 0.999f, 1.001f);
        w.Dispose();
    }
}
