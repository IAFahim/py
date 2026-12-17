using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class BroadphaseTests
{
    [Fact]
    public void RefitTreeAnswersLikeBruteForceWhileBodiesMove()
    {
        var w = World.Create(256);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
        var r = new FuzzRng(77);
        for (int i = 0; i < 200; i++)
        {
            var p = new V3(r.R(-20f, 20f), r.R(0f, 5f), r.R(-20f, 20f));
            if (i % 3 == 0) w.AddStatic(box, new Pose(Q.Identity, p), Filter.Default);
            else w.AddDynamic(i % 2 == 0 ? box : ball, new Pose(Q.Identity, p), 1f, Filter.Default);
        }
        w.UpdateBroadphase();
        var found = new Buf<int>(64);
        int rebuilds = 0;
        float built = w.DynamicTree.BuiltCost;
        for (int frame = 0; frame < 120; frame++)
        {
            for (int i = 0; i < w.BodyCount; i++)
            {
                ref var b = ref w.BodyRef(i);
                if (!b.IsDynamic) continue;
                b.Pose.pos += new V3(M.Sin(frame * 0.1f + i) * 0.3f, 0f, (i % 5 - 2) * 0.15f);
                b.Pose.rot = M.Normalize(M.EulerXyz(new V3(frame * 0.01f * i, 0.2f, 0f)));
            }
            w.UpdateBroadphase();
            if (w.DynamicTree.BuiltCost != built)
            {
                rebuilds++;
                built = w.DynamicTree.BuiltCost;
            }
            for (int q = 0; q < 8; q++)
            {
                var c = new V3(r.R(-30f, 30f), r.R(-1f, 6f), r.R(-30f, 30f));
                var query = new Aabb(c - new V3(r.R(0.5f, 6f)), c + new V3(r.R(0.5f, 6f)));
                var col = new BodyListCollector(found);
                col.Bodies.Clear();
                w.OverlapAabb(query, Filter.Default, ref col);
                found = col.Bodies;
                for (int i = 0; i < w.BodyCount; i++)
                {
                    ref var b = ref w.BodyRef(i);
                    var bb = Aabb.Transform(b.Pose, w.Shapes[b.Shape].LocalBounds);
                    if (!bb.Overlaps(query)) continue;
                    bool hit = false;
                    for (int k = 0; k < found.Length; k++) hit |= found.Ptr[k] == i;
                    Assert.True(hit, $"frame {frame} body {i} missing");
                }
                Assert.True(found.Length <= w.BodyCount);
            }
        }
        Assert.InRange(rebuilds, 1, 60);
        found.Dispose();
        w.Dispose();
    }

    [Fact]
    public void AddingAndRemovingBodiesRebuildsTheTree()
    {
        var w = World.Create(16);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
        int a = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        int b = w.AddDynamic(ball, new Pose(Q.Identity, new V3(5f, 0f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        Assert.Equal(2, w.DynamicTree.Items.Length);
        w.Remove(a);
        w.UpdateBroadphase();
        Assert.Equal(1, w.DynamicTree.Items.Length);
        Assert.Equal(b, w.DynamicTree.Items.Ptr[0]);
        w.Dispose();
    }
}
