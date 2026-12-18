using System;
using Py;
using Xunit;

namespace Py.Tests;

public class SegmentBoxTests
{
    static float Reference(V3 p0, V3 p1, V3 h, out V3 sp, out V3 bp)
    {
        sp = p0;
        bp = Clamp(p0, h);
        float best = M.LengthSq(sp - bp);
        var q1 = Clamp(p1, h);
        float d1 = M.LengthSq(p1 - q1);
        if (d1 < best)
        {
            best = d1;
            sp = p1;
            bp = q1;
        }
        for (int axis = 0; axis < 3; axis++)
        {
            int u = axis == 0 ? 1 : 0;
            int v = axis == 2 ? 1 : 2;
            for (int k = 0; k < 4; k++)
            {
                var e0 = default(V3);
                e0[u] = (k & 1) != 0 ? h[u] : -h[u];
                e0[v] = (k & 2) != 0 ? h[v] : -h[v];
                var e1 = e0;
                e0[axis] = -h[axis];
                e1[axis] = h[axis];
                Gjk.SegmentSegment(p0, p1, e0, e1, out _, out _, out var c0, out var c1);
                float dd = M.LengthSq(c0 - c1);
                if (dd < best)
                {
                    best = dd;
                    sp = c0;
                    bp = c1;
                }
            }
        }
        return best;
    }

    static V3 Clamp(V3 p, V3 h) => new V3(M.Clamp(p.x, -h.x, h.x), M.Clamp(p.y, -h.y, h.y), M.Clamp(p.z, -h.z, h.z));

    static uint state = 0x9e3779b9u;

    static float Rand()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static float Sym(float s) => (Rand() * 2f - 1f) * s;

    static void Same(V3 a, V3 b)
    {
        Assert.Equal(BitConverter.SingleToUInt32Bits(a.x), BitConverter.SingleToUInt32Bits(b.x));
        Assert.Equal(BitConverter.SingleToUInt32Bits(a.y), BitConverter.SingleToUInt32Bits(b.y));
        Assert.Equal(BitConverter.SingleToUInt32Bits(a.z), BitConverter.SingleToUInt32Bits(b.z));
    }

    [Fact]
    public void EdgePruningGivesTheSameBitsAsTheFullSearch()
    {
        int edgeWins = 0;
        for (int i = 0; i < 400_000; i++)
        {
            int kind = i % 5;
            float size = kind == 0 ? 300f : kind == 1 ? 0.01f : 1f + Rand() * 4f;
            var h = new V3(size * (0.1f + Rand()), size * (0.1f + Rand()), size * (0.1f + Rand()));
            float spread = kind == 2 ? 1.02f : 2.5f;
            var c = new V3(Sym(h.x * spread), Sym(h.y * spread), Sym(h.z * spread));
            var d = kind == 3 ? new V3(Sym(1e-4f), Sym(2f), Sym(1e-4f)) : new V3(Sym(2f), Sym(2f), Sym(2f));
            if (kind == 4) c = new V3(c.x, h.y + Rand() * 0.02f, c.z);
            var p0 = c - d;
            var p1 = c + d;
            float a = Gjk.SegmentBoxClosest(p0, p1, h, out var sa, out var ba);
            float b = Reference(p0, p1, h, out var sb, out var bb);
            Assert.Equal(BitConverter.SingleToUInt32Bits(b), BitConverter.SingleToUInt32Bits(a));
            Same(sb, sa);
            Same(bb, ba);
            var ends = M.Min(M.LengthSq(p0 - Clamp(p0, h)), M.LengthSq(p1 - Clamp(p1, h)));
            if (b < ends) edgeWins++;
        }
        Assert.True(edgeWins > 20_000, $"only {edgeWins} cases were decided by an edge");
    }
}
