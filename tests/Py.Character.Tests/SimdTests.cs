using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class SimdTests
{
    static uint state = 0x9e3779b9u;

    static float Next()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static float Pick(float span)
    {
        uint k = (state >> 3) & 15u;
        float v = (Next() * 2f - 1f) * span;
        if (k == 0) return 0f;
        if (k == 1) return -0f;
        if (k == 2) return 1f;
        if (k == 3) return -1f;
        return v;
    }

    static void FillBlock(float* q)
    {
        for (int l = 0; l < CandidateBlocks.Lanes; l++)
        {
            float x = Pick(4f), y = Pick(4f), z = Pick(4f);
            float ex = Next() < 0.1f ? 0f : Next() * 2f, ey = Next() < 0.1f ? 0f : Next() * 2f, ez = Next() < 0.1f ? 0f : Next() * 2f;
            q[l] = x;
            q[4 + l] = y;
            q[8 + l] = z;
            q[12 + l] = x + ex;
            q[16 + l] = y + ey;
            q[20 + l] = z + ez;
        }
    }

    [Fact]
    public void RayMaskMatchesScalarBitForBit()
    {
        float* q = stackalloc float[CandidateBlocks.Stride];
        int hits = 0, misses = 0;
        for (int i = 0; i < 200_000; i++)
        {
            FillBlock(q);
            var origin = new V3(Pick(5f), Pick(5f), Pick(5f));
            var delta = new V3(Pick(6f), Pick(6f), Pick(6f));
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var inflate = Next() < 0.3f ? default : new V3(Next(), Next(), Next());
            float max = Next() < 0.5f ? 1f : Next();
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            int simd = CandidateBlocks.RayMask(q, inflate, above, below, inv, max);
            int scalar = CandidateBlocks.RayMaskScalar(q, inflate, above, below, inv, max);
            Assert.Equal(scalar, simd);
            Assert.Equal(scalar, CandidateBlocks.RayMask(q, inflate, origin, inv, max));
            hits += System.Numerics.BitOperations.PopCount((uint)scalar);
            misses += 4 - System.Numerics.BitOperations.PopCount((uint)scalar);
        }
        Assert.True(hits > 10_000 && misses > 10_000);
    }

    [Fact]
    public void OverlapMaskMatchesScalarBitForBit()
    {
        float* q = stackalloc float[CandidateBlocks.Stride];
        int hits = 0;
        for (int i = 0; i < 200_000; i++)
        {
            FillBlock(q);
            var c = new V3(Pick(5f), Pick(5f), Pick(5f));
            var box = new Aabb(c, c + new V3(Next() * 2f, Next() * 2f, Next() * 2f));
            int scalar = CandidateBlocks.OverlapMaskScalar(q, box);
            Assert.Equal(scalar, CandidateBlocks.OverlapMask(q, box));
            hits += System.Numerics.BitOperations.PopCount((uint)scalar);
        }
        Assert.True(hits > 2_000);
    }

    [Fact]
    public void RayLaneMatchesAabbRayHit()
    {
        float* q = stackalloc float[CandidateBlocks.Stride];
        for (int i = 0; i < 100_000; i++)
        {
            FillBlock(q);
            var origin = new V3(Pick(5f), Pick(5f), Pick(5f));
            var delta = new V3(Pick(6f), Pick(6f), Pick(6f));
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            for (int l = 0; l < CandidateBlocks.Lanes; l++)
            {
                var box = new Aabb(new V3(q[l], q[4 + l], q[8 + l]), new V3(q[12 + l], q[16 + l], q[20 + l]));
                bool expected = box.RayHit(above, below, inv, 1f, out _);
                Assert.Equal(expected, CandidateBlocks.RayLane(q + l, default, above, below, inv, 1f));
                Assert.Equal(expected, CandidateBlocks.RayLane(q + l, default, origin, inv, 1f));
            }
        }
    }

    [Fact]
    public void AxisRaysStartingOnAFaceHit()
    {
        float* q = stackalloc float[CandidateBlocks.Stride];
        for (int l = 0; l < CandidateBlocks.Lanes; l++)
        {
            q[l] = -1f - l;
            q[4 + l] = 0f;
            q[8 + l] = -2f;
            q[12 + l] = 1f + l;
            q[16 + l] = 3f;
            q[20 + l] = 2f;
        }
        int hits = 0;
        for (int face = 0; face < 6; face++)
        {
            var origin = face switch
            {
                0 => new V3(-1f, 1f, 0f),
                1 => new V3(1f, 1f, 0f),
                2 => new V3(0f, 0f, 0f),
                3 => new V3(0f, 3f, 0f),
                4 => new V3(0f, 1f, -2f),
                _ => new V3(0f, 1f, 2f)
            };
            var delta = face < 2 ? new V3(0f, -2f, 0f) : face < 4 ? new V3(0f, 0f, 1.5f) : new V3(0.5f, 0f, 0f);
            var inv = new V3(1f / delta.x, 1f / delta.y, 1f / delta.z);
            var above = Aabb.RayAbove(origin, inv);
            var below = Aabb.RayBelow(origin, inv);
            int simd = CandidateBlocks.RayMask(q, default, above, below, inv, 1f);
            Assert.Equal(CandidateBlocks.RayMaskScalar(q, default, above, below, inv, 1f), simd);
            Assert.Equal(simd, CandidateBlocks.RayMask(q, default, origin, inv, 1f));
            for (int l = 0; l < CandidateBlocks.Lanes; l++)
            {
                var box = new Aabb(new V3(q[l], q[4 + l], q[8 + l]), new V3(q[12 + l], q[16 + l], q[20 + l]));
                Assert.Equal(box.RayHit(above, below, inv, 1f, out _), (simd >> l & 1) != 0);
            }
            hits += System.Numerics.BitOperations.PopCount((uint)simd);
        }
        Assert.True(hits >= 6);
    }

    [Fact]
    public void PackSortsCandidatesAndDropsSelf()
    {
        const int count = 37;
        var bounds = new Aabb[64];
        for (int i = 0; i < bounds.Length; i++) bounds[i] = new Aabb(new V3(i, 2f * i, 3f * i), new V3(i + 1f, 2f * i + 1f, 3f * i + 1f));
        var ids = new Buf<int>(4);
        var packed = new Buf<float>(4);
        uint x = 0x1234567u;
        for (int i = 0; i < count; i++)
        {
            x = x * 1664525u + 1013904223u;
            ids.Add((int)(x >> 26));
        }
        ids.Add(7);
        fixed (Aabb* wb = bounds) CandidateBlocks.Pack(ref ids, ref packed, wb, 7);
        for (int i = 0; i < ids.Length; i++)
        {
            int b = ids.Ptr[i];
            Assert.NotEqual(7, b);
            if (i > 0) Assert.True(ids.Ptr[i - 1] <= b);
            float* q = packed.Ptr + (i >> 2) * CandidateBlocks.Stride + (i & 3);
            Assert.Equal(bounds[b].min.x, q[0]);
            Assert.Equal(bounds[b].min.y, q[4]);
            Assert.Equal(bounds[b].min.z, q[8]);
            Assert.Equal(bounds[b].max.x, q[12]);
            Assert.Equal(bounds[b].max.y, q[16]);
            Assert.Equal(bounds[b].max.z, q[20]);
        }
        ids.Dispose();
        packed.Dispose();
    }
}
