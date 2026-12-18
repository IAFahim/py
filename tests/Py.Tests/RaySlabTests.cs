using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class RaySlabTests
{
    static int Bits(float f) => BitConverter.SingleToInt32Bits(f);

    static V3 Axis(int axis, float v)
    {
        var r = new V3(0f, 0f, 0f);
        r[axis] = v;
        return r;
    }

    static V3 SignedZeros(V3 d, int mask)
    {
        for (int k = 0; k < 3; k++)
            if (d[k] == 0f && (mask & (1 << k)) != 0) d[k] = -0f;
        return d;
    }

    [Fact]
    public void AxisParallelRaysStartingOnABoundsFaceHitWhereTheNarrowphaseHits()
    {
        var shapes = new[] { 0, 1, 2 };
        int checkedRays = 0, hitRays = 0;
        foreach (int kind in shapes)
        {
            var w = World.Create(8);
            int shape = kind == 0 ? w.Shapes.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), Q.Identity) : kind == 1 ? w.Shapes.AddBox(V3.Zero, new V3(0.25f, 1f, 0.5f), Q.Identity) : w.Shapes.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.5f);
            var pose = new Pose(Q.Identity, new V3(3f, 1f, -2f));
            int body = kind == 1 ? w.AddDynamic(shape, pose, 1f, Filter.Default) : w.AddStatic(shape, pose, Filter.Default);
            w.UpdateBroadphase();
            var bb = w.Bounds.Ptr[body];
            const int max = 4 * 6 * 2 * 3 * 8;
            var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(max * sizeof(RayCastInput)));
            var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(max * sizeof(RayCastHit)));
            var expected = new (bool hit, float fraction)[max];
            int count = 0;
            try
            {
                for (int face = 0; face < 6; face++)
                {
                    int fa = face >> 1;
                    float plane = (face & 1) == 0 ? bb.min[fa] : bb.max[fa];
                    for (int along = 0; along < 3; along++)
                    {
                        if (along == fa) continue;
                        int other = 3 - fa - along;
                        for (int side = 0; side < 2; side++)
                            for (int spot = 0; spot < 3; spot++)
                            {
                                var o = default(V3);
                                o[fa] = plane;
                                o[other] = spot == 0 ? bb.min[other] : spot == 1 ? bb.max[other] : 0.5f * (bb.min[other] + bb.max[other]);
                                o[along] = side == 0 ? bb.min[along] - 3f : bb.max[along] + 3f;
                                float len = (bb.max[along] - bb.min[along]) + 8f;
                                var d = Axis(along, side == 0 ? len : -len);
                                for (int zeros = 0; zeros < 8; zeros += 3)
                                {
                                    var dz = SignedZeros(d, zeros == 0 ? 0 : zeros == 3 ? (1 << fa) : (1 << other));
                                    var len3 = M.Length(dz);
                                    var dir = dz * (1f / len3);
                                    var batched = dir * len3;
                                    expected[count] = (Narrow.RayShape(w.Shapes, shape, pose, o, batched, 1f, out _, out _, out _), 0f);
                                    inputs[count++] = new RayCastInput { Origin = o, Direction = dir, MaxDistance = len3, Filter = Filter.Default, IgnoreBody = -1 };
                                    var end = o + dz;
                                    bool hit = Narrow.RayShape(w.Shapes, shape, pose, o, end - o, 1f, out float f, out _, out _);
                                    bool single = w.CastRay(new RayInput(o, end, Filter.Default), out var sh);
                                    checkedRays++;
                                    if (!hit) continue;
                                    hitRays++;
                                    Assert.True(single, $"kind {kind} face {face} along {along} side {side} spot {spot} zeros {zeros}: CastRay missed a ray the narrowphase hits at {f}");
                                    Assert.Equal(body, sh.Body);
                                    Assert.Equal(Bits(f), Bits(sh.Fraction));
                                }
                            }
                    }
                }
                w.CastRays(inputs, hits, 0, count);
                for (int i = 0; i < count; i++)
                {
                    if (!expected[i].hit) continue;
                    Assert.True(body == hits[i].Body, $"CastRays missed ray {i} from {inputs[i].Origin} along {inputs[i].Direction}");
                }
            }
            finally
            {
                NativeMemory.Free(inputs);
                NativeMemory.Free(hits);
                w.Dispose();
            }
        }
        Assert.True(hitRays > 100, $"{hitRays} of {checkedRays} rays hit");
    }

    [Fact]
    public void TheSlabTestNeverRejectsARayInsideTheClosedBox()
    {
        var r = new FuzzRng(29);
        var node = (WideNode*)NativeMemory.AlignedAlloc((nuint)sizeof(WideNode), 64);
        float* enter = stackalloc float[8];
        int parallel = 0;
        try
        {
            for (int q = 0; q < 20000; q++)
            {
                var boxes = new Aabb[4];
                for (int k = 0; k < 4; k++)
                {
                    var c = new V3(MathF.Round(r.R(-8f, 8f)), MathF.Round(r.R(-8f, 8f)), MathF.Round(r.R(-8f, 8f)));
                    var h = new V3(MathF.Round(r.R(0f, 3f)), MathF.Round(r.R(0f, 3f)), MathF.Round(r.R(0f, 3f)));
                    boxes[k] = new Aabb(c - h, c + h);
                    node->MinX[k] = boxes[k].min.x;
                    node->MinY[k] = boxes[k].min.y;
                    node->MinZ[k] = boxes[k].min.z;
                    node->MaxX[k] = boxes[k].max.x;
                    node->MaxY[k] = boxes[k].max.y;
                    node->MaxZ[k] = boxes[k].max.z;
                    node->Child[k] = k;
                    node->Count[k] = 1;
                }
                var b0 = boxes[(int)(r.Next() % 4)];
                var o = new V3(MathF.Round(r.R(-12f, 12f)), MathF.Round(r.R(-12f, 12f)), MathF.Round(r.R(-12f, 12f)));
                int onFace = (int)(r.Next() % 3);
                o[onFace] = r.Next() % 2 == 0 ? b0.min[onFace] : b0.max[onFace];
                var d = new V3(Step(ref r), Step(ref r), Step(ref r));
                d[onFace] = 0f;
                int zeroAxis = (int)(r.Next() % 3);
                d[zeroAxis] = r.Next() % 2 == 0 ? 0f : -0f;
                var inv = new V3(1f / d.x, 1f / d.y, 1f / d.z);
                float max = r.Next() % 3 == 0 ? 0.5f : 1f;
                var above = Aabb.RayAbove(o, inv);
                var below = Aabb.RayBelow(o, inv);
                int mask = Wide.RayMask(node, above, below, inv, default, max, enter);
                Assert.Equal(mask, Wide.RayMask(node, o, inv, default, max, enter + 4));
                for (int k = 0; k < 4; k++)
                {
                    bool scalar = boxes[k].RayHit(above, below, inv, max, out float te);
                    Assert.Equal(Bits(enter[k]), Bits(enter[4 + k]));
                    Assert.Equal(scalar, (mask & (1 << k)) != 0);
                    Assert.Equal(Bits(te), Bits(enter[k]));
                    if (!Touches(boxes[k], o, d, max)) continue;
                    if (d.x == 0f || d.y == 0f || d.z == 0f) parallel++;
                    Assert.True(scalar, $"ray {o} {d} max {max} touches {boxes[k].min} {boxes[k].max}");
                }
            }
        }
        finally
        {
            NativeMemory.AlignedFree(node);
        }
        Assert.True(parallel > 1000, $"{parallel} parallel rays touched a box");
    }

    static float Step(ref FuzzRng r)
    {
        uint k = (uint)(r.Next() % 7);
        return k == 0 ? 0f : (k & 1) == 0 ? -(1 << (int)(k >> 1)) : (1 << (int)(k >> 1));
    }

    static bool Touches(Aabb b, V3 o, V3 d, float max)
    {
        double lo = 0.0, hi = max;
        for (int k = 0; k < 3; k++)
        {
            double ok = o[k], dk = d[k], mn = b.min[k], mx = b.max[k];
            if (dk == 0.0)
            {
                if (ok < mn || ok > mx) return false;
                continue;
            }
            double t1 = (mn - ok) / dk, t2 = (mx - ok) / dk;
            if (t1 > t2) (t1, t2) = (t2, t1);
            if (t1 > lo) lo = t1;
            if (t2 < hi) hi = t2;
        }
        return lo <= hi;
    }
}
