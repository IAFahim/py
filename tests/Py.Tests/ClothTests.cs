using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ClothTests
{
    const float Dt = 1f / 60f;

    static World Empty()
    {
        var w = World.Create();
        w.UpdateBroadphase();
        return w;
    }

    static World Ground()
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        w.UpdateBroadphase();
        return w;
    }

    static bool Finite(in Cloth c)
    {
        for (int i = 0; i < c.Length; i++)
        {
            var p = c.Position(i);
            if (!float.IsFinite(p.x) || !float.IsFinite(p.y) || !float.IsFinite(p.z)) return false;
        }
        return true;
    }

    static float Length(in Cloth c, in ClothRange r)
    {
        float s = 0f;
        for (int k = r.First; k < r.Last; k++) s += M.Distance(c.Position(k), c.Position(k + 1));
        return s;
    }

    [Fact]
    public void RopeHangsStraightAtRestLength()
    {
        var w = Empty();
        var c = Cloth.Create();
        c.Damping = 2f;
        var r = c.Rope(new V3(0f, 10f, 0f), new V3(5f, 10f, 0f), 16, 1f, 0f);
        c.Pin(r.First, new V3(0f, 10f, 0f));
        for (int t = 0; t < 600; t++) Cloth.Step(ref c, w, Dt, 8);
        Assert.True(Finite(c));
        float len = Length(c, r);
        Assert.True(MathF.Abs(len - 5f) < 0.05f, $"length {len}");
        for (int k = r.First; k <= r.Last; k++)
        {
            var p = c.Position(k);
            Assert.True(MathF.Abs(p.x) < 0.02f && MathF.Abs(p.z) < 0.02f, $"particle {k} at {p.x} {p.y}");
        }
        var end = c.Position(r.Last);
        Assert.True(MathF.Abs(end.y - 5f) < 0.05f, $"end {end.y}");
        Assert.True(M.Length(c.Velocity(r.Last)) < 0.01f);
        Assert.Equal(new V3(0f, 10f, 0f), c.Position(r.First));
        c.Dispose();
        w.Dispose();
    }

    static World Hanging(out int box, out Cloth c, out ClothRange r, float boxMass)
    {
        var w = World.Create();
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        box = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 7.75f, 0f)), boxMass, Filter.Default);
        w.UpdateBroadphase();
        c = Cloth.Create();
        r = c.Rope(new V3(0f, 10f, 0f), new V3(0f, 8f, 0f), 8, 0.4f, 0f);
        c.Pin(r.First, new V3(0f, 10f, 0f));
        c.Attach(r.Last, box, new V3(0f, 0.25f, 0f));
        return w;
    }

    [Fact]
    public void RopeHoldsADynamicBoxAtRopeLength()
    {
        var w = Hanging(out int box, out var c, out var r, 2f);
        for (int t = 0; t < 600; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 8);
            c.ApplyPushes(ref w);
            w.Step();
        }
        Assert.True(Finite(c));
        var p = w.BodyRef(box).Pose.pos;
        Assert.True(p.y > 7.75f - 0.1f && p.y < 7.75f + 0.05f, $"box at {p.y}");
        Assert.True(MathF.Abs(p.x) < 0.02f && MathF.Abs(p.z) < 0.02f);
        for (int t = 0; t < 60; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 8);
            c.ApplyPushes(ref w);
            w.Step();
        }
        Assert.True(MathF.Abs(w.BodyRef(box).Pose.pos.y - p.y) < 1e-3f, $"box drifted to {w.BodyRef(box).Pose.pos.y}");
        p = w.BodyRef(box).Pose.pos;
        Assert.True(M.Distance(c.Position(r.Last), new V3(p.x, p.y + 0.25f, p.z)) < 0.01f);
        Assert.Equal(1, c.Pushes.Length);
        Assert.True(c.Pushes[0].Impulse.y > 0f);
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void AnUnreactingAttachmentLetsTheBoxFall()
    {
        var w = Hanging(out int box, out var c, out _, 2f);
        c.Pins.Ptr[1].React = 0;
        for (int t = 0; t < 60; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 8);
            c.ApplyPushes(ref w);
            w.Step();
        }
        Assert.Equal(0, c.Pushes.Length);
        Assert.True(w.BodyRef(box).Pose.pos.y < 4f);
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void RopePullsABoxAlongTheGround()
    {
        var w = Ground();
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        int box = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 0.25f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        var c = Cloth.Create();
        var r = c.Rope(new V3(0.25f, 0.25f, 0f), new V3(2.25f, 0.25f, 0f), 8, 0.2f, 0f, 0.02f);
        c.Attach(r.First, box, new V3(0.25f, 0f, 0f));
        int pin = c.Pin(r.Last, new V3(2.25f, 0.25f, 0f));
        for (int t = 0; t < 240; t++)
        {
            c.Pins.Ptr[pin].Local = new V3(2.25f + t * 0.02f, 0.25f, 0f);
            Cloth.Step(ref c, w, w.FixedDelta, 8);
            c.ApplyPushes(ref w);
            w.Step();
        }
        Assert.True(Finite(c));
        float x = w.BodyRef(box).Pose.pos.x;
        Assert.True(x > 2.5f, $"box at {x}");
        Assert.True(MathF.Abs(Length(c, r) - 2f) < 0.1f);
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void PendulumRopeSwings()
    {
        var w = Empty();
        var c = Cloth.Create();
        c.Drag = 0f;
        var r = c.Rope(new V3(0f, 10f, 0f), new V3(3f, 10f, 0f), 12, 1f, 0f);
        c.Pin(r.First, new V3(0f, 10f, 0f));
        float minX = float.MaxValue, minY = float.MaxValue;
        for (int t = 0; t < 180; t++)
        {
            Cloth.Step(ref c, w, Dt, 8);
            var e = c.Position(r.Last);
            minX = MathF.Min(minX, e.x);
            minY = MathF.Min(minY, e.y);
            Assert.True(M.Distance(e, new V3(0f, 10f, 0f)) < 3.05f);
        }
        Assert.True(minX < -1.5f, $"min x {minX}");
        Assert.True(minY < 7.2f && minY > 6.9f, $"min y {minY}");
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ClothPinnedAtTwoCornersDrapes()
    {
        var w = Empty();
        var c = Cloth.Create();
        c.Damping = 1f;
        var r = c.Sheet(new V3(0f, 5f, 0f), V3.Right, V3.Forward, 2f, 2f, 16, 16, 1f, 0f, 0.001f);
        c.Pin(r.At(0, 0), c.Position(r.At(0, 0)));
        c.Pin(r.At(15, 0), c.Position(r.At(15, 0)));
        for (int t = 0; t < 300; t++)
        {
            Cloth.Step(ref c, w, Dt, 8);
            Assert.True(Finite(c));
        }
        float worst = 0f;
        for (int k = r.FirstLink; k < r.FirstLink + r.LinkCount; k++)
        {
            var l = c.Links[k];
            float s = M.Distance(c.Position(l.A), c.Position(l.B)) / l.Rest;
            worst = MathF.Max(worst, s);
        }
        Assert.True(worst < 1.15f, $"stretch {worst}");
        for (int i = 0; i < c.Length; i++) Assert.True(c.Position(i).y <= 5.001f && c.Position(i).y > 2.5f);
        Assert.True(c.Position(r.At(7, 15)).y < 3.5f);
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ClothLandsOnABoxWithoutPassingThrough()
    {
        var w = Ground();
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        w.AddStatic(s, new Pose(Q.Identity, new V3(0f, 0.5f, 0f)), Filter.Default);
        w.UpdateBroadphase();
        var c = Cloth.Create();
        var r = c.Sheet(new V3(-1f, 2f, -1f), V3.Right, V3.Forward, 2f, 2f, 20, 20, 1f, 0f, 0.01f, 0.03f);
        for (int t = 0; t < 240; t++) Cloth.Step(ref c, w, Dt, 4);
        Assert.True(Finite(c));
        int onTop = 0;
        for (int i = 0; i < c.Length; i++)
        {
            var p = c.Position(i);
            bool inside = MathF.Abs(p.x) < 0.49f && MathF.Abs(p.z) < 0.49f && p.y < 0.99f && p.y > 0.01f;
            Assert.False(inside, $"particle {i} inside at {p.x} {p.y} {p.z}");
            Assert.True(p.y > 0.02f, $"particle {i} under ground at {p.y}");
            if (MathF.Abs(p.x) < 0.4f && MathF.Abs(p.z) < 0.4f && p.y > 1.02f && p.y < 1.1f) onTop++;
        }
        Assert.True(onTop > 40, $"on top {onTop}");
        Assert.True(c.Position(r.At(0, 0)).y < 0.7f);
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ClothLandsOnASphereWithoutPassingThrough()
    {
        var w = Ground();
        int s = w.Shapes.AddSphere(V3.Zero, 0.6f);
        w.AddStatic(s, new Pose(Q.Identity, new V3(0f, 0.6f, 0f)), Filter.Default);
        w.UpdateBroadphase();
        var c = Cloth.Create();
        c.Sheet(new V3(-1f, 2f, -1f), V3.Right, V3.Forward, 2f, 2f, 20, 20, 1f, 0f, 0.01f, 0.03f);
        for (int t = 0; t < 240; t++) Cloth.Step(ref c, w, Dt, 4);
        Assert.True(Finite(c));
        float top = 0f;
        for (int i = 0; i < c.Length; i++)
        {
            var p = c.Position(i);
            float d = M.Distance(p, new V3(0f, 0.6f, 0f));
            Assert.True(d > 0.6f, $"particle {i} inside at {d}");
            top = MathF.Max(top, p.y);
        }
        Assert.True(top > 1.2f && top < 1.26f, $"top {top}");
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ClothRestsOnAHeightfieldAndAMesh()
    {
        var w = World.Create();
        var h = new float[9 * 9];
        int field = w.Shapes.AddHeightfield(h, 9, 9, new V3(1f, 1f, 1f));
        w.AddStatic(field, new Pose(Q.Identity, new V3(-4f, 0f, -4f)), Filter.Default);
        V3[] verts = { new V3(-1f, 1f, -1f), new V3(1f, 1f, -1f), new V3(1f, 1f, 1f), new V3(-1f, 1f, 1f) };
        int[] idx = { 0, 2, 1, 0, 3, 2 };
        int mesh = w.Shapes.AddMesh(verts, idx);
        w.AddStatic(mesh, new Pose(Q.Identity, new V3(3f, 0f, 0f)), Filter.Default);
        w.UpdateBroadphase();
        var c = Cloth.Create();
        var a = c.Sheet(new V3(-0.5f, 1f, -0.5f), V3.Right, V3.Forward, 1f, 1f, 8, 8, 1f, 0f, 0.01f, 0.05f);
        var b = c.Sheet(new V3(2.5f, 2f, -0.5f), V3.Right, V3.Forward, 1f, 1f, 8, 8, 1f, 0f, 0.01f, 0.05f);
        for (int t = 0; t < 180; t++) Cloth.Step(ref c, w, Dt, 4);
        Assert.True(Finite(c));
        for (int i = a.First; i <= a.Last; i++) Assert.True(MathF.Abs(c.Position(i).y - 0.05f) < 0.02f, $"field {c.Position(i).y}");
        for (int i = b.First; i <= b.Last; i++) Assert.True(MathF.Abs(c.Position(i).y - 1.05f) < 0.02f, $"mesh {c.Position(i).y}");
        c.Dispose();
        w.Dispose();
    }

    static float MeanX(in Cloth c)
    {
        float s = 0f;
        for (int i = 0; i < c.Length; i++) s += c.Position(i).x;
        return s / c.Length;
    }

    [Fact]
    public void WindMovesCloth()
    {
        var w = Empty();
        var calm = Cloth.Create();
        var windy = Cloth.Create();
        for (int k = 0; k < 2; k++)
        {
            ref var c = ref k == 0 ? ref calm : ref windy;
            c.Drag = 1f;
            var r = c.Sheet(new V3(0f, 5f, 0f), V3.Forward, V3.Down, 1f, 1f, 10, 10, 0.5f, 0f, 0.01f);
            c.Pin(r.At(0, 0), c.Position(r.At(0, 0)));
            c.Pin(r.At(9, 0), c.Position(r.At(9, 0)));
        }
        float x0 = MeanX(calm);
        for (int t = 0; t < 180; t++)
        {
            Cloth.Step(ref calm, w, Dt, 4);
            Cloth.Step(ref windy, w, Dt, 4, new V3(8f, 0f, 0f));
        }
        Assert.True(MathF.Abs(MeanX(calm) - x0) < 1e-3f);
        Assert.True(MeanX(windy) - x0 > 0.15f, $"moved {MeanX(windy) - x0}");
        Assert.True(Finite(windy));
        calm.Dispose();
        windy.Dispose();
    }

    static World Scene(out Cloth c)
    {
        var w = Ground();
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        w.AddStatic(s, new Pose(M.AxisAngle(V3.Up, 0.4f), new V3(0f, 0.5f, 0f)), Filter.Default);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
        w.AddStatic(ball, new Pose(Q.Identity, new V3(3f, 0.4f, 0f)), Filter.Default);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        int box = w.AddDynamic(crate, new Pose(Q.Identity, new V3(-3f, 2.5f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        c = Cloth.Create();
        for (int k = 0; k < 6; k++)
        {
            var r = c.Rope(new V3(-2f + k * 0.7f, 4f, 1.5f), new V3(-1f + k * 0.7f, 4f, 2.5f), 20, 0.5f, 1e-6f);
            c.Pin(r.First, c.Position(r.First));
        }
        var hang = c.Rope(new V3(-3f, 4.5f, 0f), new V3(-3f, 2.75f, 0f), 10, 0.3f, 0f);
        c.Pin(hang.First, c.Position(hang.First));
        c.Attach(hang.Last, box, new V3(0.1f, 0.25f, 0f));
        c.Sheet(new V3(-1.2f, 2f, -1.2f), V3.Right, V3.Forward, 2.4f, 2.4f, 18, 18, 1f, 0f, 0.01f, 0.03f);
        var flag = c.Sheet(new V3(3f, 3.5f, -0.5f), V3.Forward, V3.Down, 1f, 1f, 9, 9, 0.3f, 0f, 0.01f, 0.03f);
        c.Pin(flag.At(0, 0), c.Position(flag.At(0, 0)));
        c.Pin(flag.At(8, 0), c.Position(flag.At(8, 0)), 1e-4f);
        return w;
    }

    static void Tick(ref Cloth c, ref World w, int ranges)
    {
        Cloth.Step(ref c, w, w.FixedDelta, 4, new V3(2f, 0f, 1f), ranges);
        c.ApplyPushes(ref w);
        w.Step();
    }

    [Fact]
    public void RangeSplitsGiveIdenticalBits()
    {
        var w1 = Scene(out var c1);
        var w4 = Scene(out var c4);
        var w3 = Scene(out var c3);
        Assert.Equal(c1.Digest(), c4.Digest());
        for (int t = 0; t < 120; t++)
        {
            Tick(ref c1, ref w1, 1);
            Tick(ref c4, ref w4, 4);
            Tick(ref c3, ref w3, 3);
            Assert.Equal(c1.Digest(), c4.Digest());
            Assert.Equal(c1.Digest(), c3.Digest());
            Assert.Equal(w1.Digest(), w4.Digest());
        }
        Assert.True(Finite(c1));
        c1.Dispose();
        c4.Dispose();
        c3.Dispose();
        w1.Dispose();
        w4.Dispose();
        w3.Dispose();
    }

    [Fact]
    public void CaptureRestoreResimulatesBitForBit()
    {
        var w = Scene(out var c);
        for (int t = 0; t < 30; t++) Tick(ref c, ref w, 1);
        var cs = (byte*)NativeMemory.AlignedAlloc((nuint)c.SnapshotSize, 64);
        var ws = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
        c.Capture(cs);
        w.Capture(ws);
        ulong d0 = c.Digest();
        var digests = new ulong[40];
        for (int t = 0; t < 40; t++)
        {
            Tick(ref c, ref w, 1);
            digests[t] = c.Digest();
        }
        c.Restore(cs);
        w.Restore(ws);
        Assert.Equal(d0, c.Digest());
        for (int t = 0; t < 40; t++)
        {
            Tick(ref c, ref w, 2);
            Assert.Equal(digests[t], c.Digest());
        }
        var fresh = Cloth.Create(64, 16);
        fresh.Restore(cs);
        Assert.Equal(d0, fresh.Digest());
        Assert.Equal(c.Friction, fresh.Friction);
        NativeMemory.AlignedFree(cs);
        NativeMemory.AlignedFree(ws);
        fresh.Dispose();
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void SimdIntegrateMatchesScalarBits()
    {
        foreach (int n in new[] { 1, 7, 8, 13, 64, 203 })
        {
            var a = new float[10][];
            var b = new float[10][];
            ulong s = 0x9E3779B97F4A7C15ul + (ulong)n;
            for (int k = 0; k < 10; k++)
            {
                a[k] = new float[n];
                b[k] = new float[n];
                for (int i = 0; i < n; i++)
                {
                    s ^= s << 13;
                    s ^= s >> 7;
                    s ^= s << 17;
                    float v = ((s >> 40) * (2f / 16777216f) - 1f) * 20f;
                    if (k == 9) v = i % 5 == 0 ? 0f : i % 7 == 0 ? -3f : MathF.Abs(v) * 0.1f;
                    a[k][i] = v;
                    b[k][i] = v;
                }
            }
            fixed (float* a0 = a[0], a1 = a[1], a2 = a[2], a3 = a[3], a4 = a[4], a5 = a[5], a6 = a[6], a7 = a[7], a8 = a[8], a9 = a[9])
            fixed (float* b0 = b[0], b1 = b[1], b2 = b[2], b3 = b[3], b4 = b[4], b5 = b[5], b6 = b[6], b7 = b[7], b8 = b[8], b9 = b[9])
            {
                var g = new V3(0.3f, -9.81f, 0.1f);
                var wind = new V3(4f, 0.5f, -2f);
                ClothKernels.Integrate(a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, g, wind, 0.7f, 0.99f, 1f / 240f, n);
                ClothKernels.IntegrateScalar(b0, b1, b2, b3, b4, b5, b6, b7, b8, b9, g, wind, 0.7f, 0.99f, 1f / 240f, n);
            }
            for (int k = 0; k < 10; k++)
                for (int i = 0; i < n; i++)
                    Assert.Equal(BitConverter.SingleToInt32Bits(b[k][i]), BitConverter.SingleToInt32Bits(a[k][i]));
        }
    }

    [Fact]
    public void BuildersAreDeterministicAndShaped()
    {
        var c = Cloth.Create();
        var rope = c.Rope(new V3(0f, 1f, 0f), new V3(4f, 1f, 0f), 4, 1f, 0f);
        Assert.Equal(5, rope.Count);
        Assert.Equal(4, rope.LinkCount);
        Assert.Equal(1f, c.Links[0].Rest);
        Assert.Equal(1f / 0.2f, c.InvMass[0]);
        var sheet = c.Sheet(V3.Zero, V3.Right, V3.Forward, 3f, 2f, 4, 3, 1.2f, 0f, 0.1f);
        Assert.Equal(12, sheet.Count);
        Assert.Equal(5, sheet.First);
        Assert.Equal(3 * 3 + 2 * 4 + 2 * 3 * 2 + 3 * 2 + 1 * 4, sheet.LinkCount);
        Assert.Equal(new V3(3f, 0f, 2f), c.Position(sheet.At(3, 2)));
        var d = Cloth.Create();
        d.Rope(new V3(0f, 1f, 0f), new V3(4f, 1f, 0f), 4, 1f, 0f);
        d.Sheet(V3.Zero, V3.Right, V3.Forward, 3f, 2f, 4, 3, 1.2f, 0f, 0.1f);
        Assert.Equal(c.Digest(), d.Digest());
        int p = c.Pin(0, V3.Zero);
        c.Attach(1, 0, V3.Zero);
        c.Unpin(p);
        Assert.Equal(1, c.Pins.Length);
        Assert.Equal(1, c.Pins[0].Particle);
        c.Clear();
        Assert.Equal(0, c.Length);
        c.Dispose();
        d.Dispose();
    }

    [Fact]
    public void WarmStepAllocatesNothing()
    {
        var w = Scene(out var c);
        var snap = (byte*)NativeMemory.AlignedAlloc((nuint)c.SnapshotSize, 64);
        for (int t = 0; t < 5; t++) Tick(ref c, ref w, 1);
        c.Capture(snap);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int t = 0; t < 20; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 4, new V3(1f, 0f, 0f), 1);
            Cloth.Step(ref c, w, w.FixedDelta, 4, new V3(1f, 0f, 0f), 4);
            c.ApplyPushes(ref w);
            w.Pushes.Clear();
            c.Digest();
        }
        c.Restore(snap);
        c.Capture(snap);
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        NativeMemory.AlignedFree(snap);
        c.Dispose();
        w.Dispose();
    }
}
