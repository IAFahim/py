using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class BoxPairCorpusTests
{
    static uint state = 0x9E3779B9u;

    static float Next()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static Q Rotation(int kind)
    {
        if (kind == 0) return Q.Identity;
        if (kind == 1) return M.AxisAngle(V3.Up, M.Pi * 0.5f * (int)(Next() * 4f));
        if (kind == 2) return M.AxisAngle(V3.Up, (Next() - 0.5f) * 1e-3f);
        var axis = new V3(Next() - 0.5f, Next() - 0.5f, Next() - 0.5f);
        if (M.LengthSq(axis) < 1e-4f) axis = V3.Up;
        return M.AxisAngle(M.Normalize(axis), Next() * M.TwoPi);
    }

    static ulong Mix(ulong h, uint v)
    {
        h ^= v;
        h *= 0x100000001B3ul;
        return h;
    }

    static ulong Bits(ulong h, float f) => Mix(h, BitConverter.SingleToUInt32Bits(f));

    public static ulong CorpusDigest(int count)
    {
        state = 0x9E3779B9u;
        var w = World.Create();
        try
        {
            ulong h = 0xCBF29CE484222325ul;
            int hits = 0;
            for (int n = 0; n < count; n++)
            {
                var halfA = new V3(0.05f + Next() * 2f, 0.05f + Next() * 2f, 0.05f + Next() * 2f);
                var halfB = Next() < 0.3f ? halfA : new V3(0.05f + Next() * 2f, 0.05f + Next() * 2f, 0.05f + Next() * 2f);
                float bevelA = Next() < 0.3f ? 0.01f + Next() * 0.04f : 0f;
                float bevelB = Next() < 0.3f ? 0.01f + Next() * 0.04f : 0f;
                int sa = w.Shapes.AddBox(V3.Zero, halfA, Q.Identity, bevelA);
                int sb = w.Shapes.AddBox(V3.Zero, halfB, Q.Identity, bevelB);
                var rotA = Rotation((int)(Next() * 4f));
                var rotB = Rotation((int)(Next() * 4f));
                var dir = new V3(Next() - 0.5f, Next() - 0.5f, Next() - 0.5f);
                if (M.LengthSq(dir) < 1e-4f) dir = V3.Up;
                float reach = M.Length(halfA) + M.Length(halfB);
                var pa = new Pose(rotA, M.Normalize(dir) * (reach * (0.2f + Next() * 0.9f)));
                var pb = new Pose(rotB, V3.Zero);
                float margin = 0.01f + Next() * 0.1f;
                var ca = Convex.FromShape(w.Shapes, w.Shapes[sa], pa);
                var cb = Convex.FromShape(w.Shapes, w.Shapes[sb], pb);
                bool hit = Contacts.BoxPair(ca, cb, margin, out var m);
                h = Mix(h, hit ? 1u : 0u);
                if (!hit) continue;
                hits++;
                h = Mix(h, (uint)m.Count);
                h = Bits(Bits(Bits(h, m.Normal.x), m.Normal.y), m.Normal.z);
                for (int i = 0; i < m.Count; i++)
                {
                    var p = Contacts.Get(m, i);
                    h = Bits(Bits(Bits(Bits(h, p.Position.x), p.Position.y), p.Position.z), p.Distance);
                    h = Mix(h, (uint)p.Feature);
                }
            }
            Assert.InRange(hits, count / 10, count - count / 10);
            return h;
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BoxPairCorpusKeepsItsBits()
    {
        Assert.Equal(0x30527B6F75BC7B54ul, CorpusDigest(200000));
    }
}
