using System;
using Py;
using Xunit;

namespace Py.Tests;

public class TreePairTests
{
    static World Scene(int count, ulong seed, int statics)
    {
        var w = World.Create(count + statics + 16);
        int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity);
        w.AddStatic(ground, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
        int cap = w.Shapes.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.25f);
        int post = w.Shapes.AddBox(V3.Zero, new V3(0.2f, 1.5f, 0.2f), Q.Identity);
        Span<int> shapes = stackalloc int[] { box, ball, cap };
        var trigger = w.AddMaterial(new Material { Friction = 0.5f, Response = CollisionResponse.RaiseTriggerEvents });
        var none = w.AddMaterial(new Material { Friction = 0.5f, Response = CollisionResponse.None });
        ulong s = seed;
        for (int i = 0; i < statics; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float fx = (s >> 40) * (1f / 16777216f), fz = ((s >> 16) & 0xffffff) * (1f / 16777216f);
            w.AddStatic(post, new Pose(Q.Identity, new V3((fx - 0.5f) * 12f, 1.5f, (fz - 0.5f) * 12f)), Filter.Default, i % 9 == 0 ? trigger : (ushort)0);
        }
        for (int i = 0; i < count; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float fx = (s >> 40) * (1f / 16777216f), fz = ((s >> 16) & 0xffffff) * (1f / 16777216f);
            var pos = new V3((fx - 0.5f) * 8f, 0.5f + (i % 40) * 0.25f, (fz - 0.5f) * 8f);
            var rot = M.Normalize(M.EulerXyz(new V3(fx * 6f, fz * 6f, (fx + fz) * 3f)));
            int kind = (int)(s % 23);
            ushort mat = kind == 3 ? trigger : kind == 4 ? none : (ushort)0;
            var filter = kind == 5 ? new Filter { BelongsTo = 2u, CollidesWith = 2u } : Filter.Default;
            int id;
            if (kind == 6 || kind == 7)
            {
                id = w.AddKinematic(shapes[(int)(s % 3)], new Pose(rot, pos), filter, mat);
                w.MotionRef(id).Linear = new V3(fx - 0.5f, 0f, fz - 0.5f) * (kind == 6 ? 2f : 0f);
                if (kind == 7 || (s & 64) != 0) w.BodyRef(id).Flags |= BodyFlags.ReportTriggers;
            }
            else id = w.AddDynamic(shapes[(int)(s % 3)], new Pose(rot, pos), 0.5f + fx, filter, mat);
            if (kind == 8) w.AddSpan(new ModeSpan { Body = id, StartTick = 0, EndTick = 1000, SetMode = Modes.Frozen });
            if (kind == 9) w.AddSpan(new ModeSpan { Body = id, StartTick = 20, EndTick = 1000, SetMode = Modes.NoCollide });
            if (kind == 10) w.BodyRef(id).Flags |= BodyFlags.ReportTriggers;
        }
        return w;
    }

    [Theory]
    [InlineData(300, 1ul, 1, 0)]
    [InlineData(300, 2ul, 40, 512)]
    [InlineData(900, 3ul, 200, 64)]
    [InlineData(5, 4ul, 0, 0)]
    [InlineData(2, 5ul, 3, 512)]
    public void TreeTraversalFindsTheSameKeysAndWakesAsOneQueryPerBody(int count, ulong seed, int statics, int target)
    {
        var w = Scene(count, seed, statics);
        try
        {
            int minAwake = int.MaxValue;
            for (int t = 0; t < 240; t++)
            {
                minAwake = Math.Min(minAwake, w.AwakeCount);
                if (t % 4 == 0) Assert.Equal(0, w.PairPathMismatches(target));
                if (t % 4 == 0) Assert.Equal(0, w.PairPathMismatches(target == 0 ? 512 : 0));
                w.Step(1 + t % 3);
            }
            Assert.True(minAwake < count, $"some bodies should sleep so wake marks are checked, awake {minAwake} of {count}");
        }
        finally
        {
            w.Dispose();
        }
    }
}

public class SortKeyTests
{
    [Theory]
    [InlineData(0, 1)]
    [InlineData(31, 2)]
    [InlineData(5000, 3)]
    [InlineData(70000, 4)]
    public unsafe void RadixSortMatchesArraySort(int count, int seed)
    {
        var rng = new Random(seed);
        var keys = new Buf<ulong>(count + 1);
        var scratch = new Buf<ulong>(16);
        var expected = new ulong[count];
        for (int i = 0; i < count; i++)
        {
            int span = seed == 4 ? int.MaxValue : 1 << (8 + seed * 4);
            uint a = (uint)rng.Next(span), b = (uint)rng.Next(span);
            if (seed == 4 && i % 3 == 0) a = 0xffffffffu - (uint)rng.Next(5);
            ulong k = ((ulong)a << 32) | b;
            keys.Add(k);
            expected[i] = k;
        }
        Array.Sort(expected);
        StepKernels.SortKeys(ref keys, ref scratch);
        Assert.Equal(count, keys.Length);
        for (int i = 0; i < count; i++) Assert.Equal(expected[i], keys.Ptr[i]);
        keys.Dispose();
        scratch.Dispose();
    }
}
