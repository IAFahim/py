using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class PoseInterpTests
{
    static Pose Random(ref uint s)
    {
        float Next(ref uint x)
        {
            x ^= x << 13;
            x ^= x >> 17;
            x ^= x << 5;
            return (x >> 8) * (1f / 16777216f) * 2f - 1f;
        }
        var q = M.Normalize(new Q(Next(ref s), Next(ref s), Next(ref s), Next(ref s)));
        return new Pose(q, new V3(Next(ref s) * 10f, Next(ref s) * 10f, Next(ref s) * 10f));
    }

    static float Angle(Q a, Q b)
    {
        float d = MathF.Abs(M.Dot(a, b));
        return 2f * M.Acos(M.Min(d, 1f));
    }

    [Fact]
    public void EndpointsAreExactAndRotationsStayUnit()
    {
        uint s = 12345;
        for (int i = 0; i < 500; i++)
        {
            var a = Random(ref s);
            var b = Random(ref s);
            Assert.Equal(a, PoseInterp.Lerp(a, b, 0f));
            Assert.Equal(b, PoseInterp.Lerp(a, b, 1f));
            Assert.Equal(a, PoseInterp.Slerp(a, b, 0f));
            Assert.Equal(b, PoseInterp.Slerp(a, b, 1f));
            for (float t = 0.1f; t < 1f; t += 0.2f)
            {
                var l = PoseInterp.Lerp(a, b, t);
                var r = PoseInterp.Slerp(a, b, t);
                Assert.InRange(M.Dot(l.rot, l.rot), 1f - 1e-5f, 1f + 1e-5f);
                Assert.InRange(M.Dot(r.rot, r.rot), 1f - 1e-4f, 1f + 1e-4f);
                Assert.True(M.Length(l.pos - (a.pos + (b.pos - a.pos) * t)) < 1e-5f);
                Assert.True(Angle(l.rot, r.rot) < 0.2f);
            }
        }
    }

    [Fact]
    public void InterpolationTakesTheShortestArc()
    {
        var a = new Pose(M.AxisAngle(V3.Up, 0.1f), V3.Zero);
        var b = new Pose(M.AxisAngle(V3.Up, 0.5f), V3.Zero);
        var flipped = new Pose(new Q(-b.rot.x, -b.rot.y, -b.rot.z, -b.rot.w), V3.Zero);
        var m1 = PoseInterp.Lerp(a, b, 0.5f);
        var m2 = PoseInterp.Lerp(a, flipped, 0.5f);
        var m3 = PoseInterp.Slerp(a, flipped, 0.5f);
        Assert.True(Angle(m1.rot, M.AxisAngle(V3.Up, 0.3f)) < 1e-3f);
        Assert.True(Angle(m2.rot, M.AxisAngle(V3.Up, 0.3f)) < 1e-3f);
        Assert.True(Angle(m3.rot, M.AxisAngle(V3.Up, 0.3f)) < 1e-3f);
        var c = new Pose(M.AxisAngle(V3.Up, 3f), V3.Zero);
        var d = new Pose(M.AxisAngle(V3.Up, -3f), V3.Zero);
        var mid = PoseInterp.Lerp(c, d, 0.5f);
        Assert.True(Angle(mid.rot, M.AxisAngle(V3.Up, M.Pi)) < 1e-3f);
        float prev = 0f;
        for (int k = 1; k <= 10; k++)
        {
            float ang = Angle(c.rot, PoseInterp.Lerp(c, d, k * 0.1f).rot);
            Assert.True(ang >= prev - 1e-5f);
            Assert.True(ang <= M.TwoPi - 6f + 1e-3f);
            prev = ang;
        }
    }

    [Fact]
    public void BatchedLerpMatchesSingleLerp()
    {
        uint s = 7;
        const int n = 37;
        var a = new Pose[n];
        var b = new Pose[n];
        var dst = new Pose[n];
        for (int i = 0; i < n; i++)
        {
            a[i] = Random(ref s);
            b[i] = Random(ref s);
        }
        fixed (Pose* ap = a)
        fixed (Pose* bp = b)
        fixed (Pose* dp = dst)
            PoseInterp.LerpAll(ap, bp, 0.37f, dp, n);
        for (int i = 0; i < n; i++) Assert.Equal(PoseInterp.Lerp(a[i], b[i], 0.37f), dst[i]);
    }

    [Fact]
    public void CorrectionKeepsTheRenderedPoseContinuous()
    {
        uint s = 99;
        for (int i = 0; i < 300; i++)
        {
            var rendered = Random(ref s);
            var corrected = Random(ref s);
            if (i % 3 == 0) corrected = new Pose(M.Normalize(rendered.rot * M.AxisAngle(V3.Right, 0.05f)), rendered.pos + new V3(0.3f, 0f, -0.1f));
            var o = PoseInterp.Correct(rendered, corrected);
            var shown = PoseInterp.Apply(corrected, o);
            Assert.True(M.Length(shown.pos - rendered.pos) < 1e-5f);
            Assert.True(Angle(shown.rot, rendered.rot) < 2e-3f);
            Assert.InRange(M.Dot(shown.rot, shown.rot), 1f - 1e-5f, 1f + 1e-5f);
        }
        var same = new Pose(M.AxisAngle(V3.Up, 0.4f), new V3(1f, 2f, 3f));
        var none = PoseInterp.Correct(same, same);
        Assert.True(none.IsZero);
        Assert.Equal(same, PoseInterp.Apply(same, none));
        Assert.Equal(same, PoseInterp.Apply(same, default));
    }

    [Fact]
    public void OffsetsDecayMonotonicallyToExactlyZero()
    {
        var rendered = new Pose(M.AxisAngle(M.Normalize(new V3(1f, 2f, 0.5f)), 1.2f), new V3(2f, -1f, 0.5f));
        var corrected = new Pose(Q.Identity, new V3(0f, 0f, 0f));
        var offsets = new PoseOffset[3];
        offsets[0] = PoseInterp.Correct(rendered, corrected);
        offsets[1] = PoseInterp.Correct(corrected, rendered);
        offsets[2] = default;
        float pos = M.Length(offsets[0].Position), rot = M.Length(offsets[0].Rotation);
        var last = PoseInterp.Apply(corrected, offsets[0]);
        int ticks = 0;
        fixed (PoseOffset* p = offsets)
        {
            while (!(offsets[0].IsZero && offsets[1].IsZero))
            {
                PoseInterp.Decay(p, 3, 0.15f);
                ticks++;
                float np = M.Length(offsets[0].Position), nr = M.Length(offsets[0].Rotation);
                Assert.True(np < pos || np == 0f);
                Assert.True(nr < rot || nr == 0f);
                var shown = PoseInterp.Apply(corrected, offsets[0]);
                Assert.True(M.Length(shown.pos - last.pos) <= 0.15f * 2.5f + 1e-5f);
                Assert.True(Angle(shown.rot, last.rot) <= 0.25f);
                last = shown;
                pos = np;
                rot = nr;
                Assert.True(ticks < 200);
                Assert.True(offsets[2].IsZero);
            }
        }
        Assert.True(ticks > 20);
        Assert.Equal(corrected, PoseInterp.Apply(corrected, offsets[0]));
        fixed (PoseOffset* p = offsets) PoseInterp.Decay(p, 3, 1f);
        Assert.True(offsets[1].IsZero);
    }

    [Fact]
    public void FullRateClearsAndZeroRateKeeps()
    {
        var o = new[] { PoseInterp.Correct(new Pose(M.AxisAngle(V3.Up, 0.5f), new V3(1f, 0f, 0f)), Pose.Identity) };
        var copy = o[0];
        fixed (PoseOffset* p = o)
        {
            PoseInterp.Decay(p, 1, 0f);
            Assert.Equal(copy.Position, o[0].Position);
            Assert.Equal(copy.Rotation, o[0].Rotation);
            PoseInterp.Decay(p, 1, 1f);
        }
        Assert.True(o[0].IsZero);
    }

    [Fact]
    public void BatchedApplyMatchesSingleApply()
    {
        uint s = 3;
        const int n = 21;
        var poses = new Pose[n];
        var offs = new PoseOffset[n];
        var dst = new Pose[n];
        for (int i = 0; i < n; i++)
        {
            poses[i] = Random(ref s);
            offs[i] = i % 4 == 0 ? default : PoseInterp.Correct(Random(ref s), poses[i]);
        }
        fixed (Pose* pp = poses)
        fixed (PoseOffset* op = offs)
        fixed (Pose* dp = dst)
            PoseInterp.ApplyAll(pp, op, dp, n);
        for (int i = 0; i < n; i++) Assert.Equal(PoseInterp.Apply(poses[i], offs[i]), dst[i]);
    }

    [Fact]
    public void SmoothingAllocatesNothing()
    {
        const int n = 64;
        var a = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var b = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var d = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var o = (PoseOffset*)NativeMemory.Alloc((nuint)(n * sizeof(PoseOffset)));
        try
        {
            uint s = 5;
            for (int i = 0; i < n; i++)
            {
                a[i] = Random(ref s);
                b[i] = Random(ref s);
            }
            float sum = 0f;
            for (int pass = 0; pass < 2; pass++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                for (int k = 0; k < 10; k++)
                {
                    for (int i = 0; i < n; i++) o[i] = PoseInterp.Correct(a[i], b[i]);
                    PoseInterp.LerpAll(a, b, 0.3f, d, n);
                    PoseInterp.Decay(o, n, 0.1f);
                    PoseInterp.ApplyAll(b, o, d, n);
                    sum += PoseInterp.Slerp(a[k], b[k], 0.5f).pos.x + PoseInterp.Nlerp(a[k].rot, b[k].rot, 0.5f).w + PoseInterp.Apply(a[k], o[k]).pos.y;
                }
                if (pass == 1) Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            }
            Assert.True(sum != 0f);
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(d);
            NativeMemory.Free(o);
        }
    }
}
