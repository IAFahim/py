using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ParallelBuildTests
{
    static World Make(int count, int seed)
    {
        var w = World.Create(count + 8);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
        var r = new FuzzRng((ulong)seed);
        for (int i = 0; i < count; i++)
        {
            var p = new V3(r.R(-80f, 80f), r.R(0f, 5f), r.R(-80f, 80f));
            if (i % 9 == 0) w.AddStatic(box, new Pose(Q.Identity, p), Filter.Default);
            else w.AddDynamic(i % 2 == 0 ? box : ball, new Pose(Q.Identity, p), 1f, Filter.Default);
        }
        w.UpdateBroadphase();
        return w;
    }

    static void Move(ref World w, int frame)
    {
        for (int i = 0; i < w.BodyCount; i++)
        {
            ref var b = ref w.BodyRef(i);
            if (!b.IsDynamic) continue;
            b.Pose.pos += new V3(M.Sin(frame * 0.1f + i) * 0.9f, 0f, (i % 5 - 2) * 0.6f);
        }
    }

    static void Same(in World a, in World b)
    {
        Assert.Equal(a.BroadphaseStamp, b.BroadphaseStamp);
        Assert.Equal(a.DynamicTree.Builds, b.DynamicTree.Builds);
        Assert.Equal(BitConverter.SingleToInt32Bits(a.DynamicTree.Cost), BitConverter.SingleToInt32Bits(b.DynamicTree.Cost));
        Assert.Equal(BitConverter.SingleToInt32Bits(a.DynamicTree.BuiltCost), BitConverter.SingleToInt32Bits(b.DynamicTree.BuiltCost));
        Assert.Equal(a.DynamicTree.Nodes.Length, b.DynamicTree.Nodes.Length);
        Assert.True(new ReadOnlySpan<byte>(a.DynamicTree.Nodes.Ptr, a.DynamicTree.Nodes.Length * sizeof(TreeNode)).SequenceEqual(new ReadOnlySpan<byte>(b.DynamicTree.Nodes.Ptr, b.DynamicTree.Nodes.Length * sizeof(TreeNode))));
        Assert.True(new ReadOnlySpan<int>(a.DynamicTree.Items.Ptr, a.DynamicTree.Items.Length).SequenceEqual(new ReadOnlySpan<int>(b.DynamicTree.Items.Ptr, b.DynamicTree.Items.Length)));
        Assert.Equal(a.DynamicTree.Wide.Length, b.DynamicTree.Wide.Length);
        Assert.True(new ReadOnlySpan<byte>(a.DynamicTree.Wide.Ptr, a.DynamicTree.Wide.Length * sizeof(WideNode)).SequenceEqual(new ReadOnlySpan<byte>(b.DynamicTree.Wide.Ptr, b.DynamicTree.Wide.Length * sizeof(WideNode))));
    }

    [Theory]
    [InlineData(2, false)]
    [InlineData(3, true)]
    [InlineData(16, false)]
    [InlineData(64, true)]
    public void PieceBuildMatchesSerialBuildBitForBit(int target, bool reverse)
    {
        var serial = Make(14000, 7);
        var pieces = Make(14000, 7);
        Same(serial, pieces);
        int built = 0;
        for (int frame = 0; frame < 60; frame++)
        {
            Move(ref serial, frame);
            Move(ref pieces, frame);
            serial.UpdateBroadphase();
            pieces.UpdateStaticBroadphase();
            pieces.UpdateBounds(0, pieces.BodyCount);
            if (pieces.RefitBroadphase(0))
            {
                int n = pieces.PlanRebuild(target);
                built += n > 0 ? 1 : 0;
                for (; n > 0; n = pieces.ContinueRebuild())
                {
                    if (reverse) for (int k = n - 1; k >= 0; k--) pieces.RebuildPiece(k);
                    else for (int k = 0; k < n; k++) pieces.RebuildPiece(k);
                }
                pieces.FinishRebuild();
            }
            Same(serial, pieces);
        }
        Assert.True(built > 1);
        serial.Dispose();
        pieces.Dispose();
    }

    [Fact]
    public void SmallTreeBuildsSerially()
    {
        var w = Make(300, 9);
        Assert.Equal(0, w.PlanRebuild(16));
        int before = w.DynamicTree.Builds;
        w.FinishRebuild();
        Assert.Equal(before + 1, w.DynamicTree.Builds);
        w.Dispose();
    }

    [Fact]
    public void ParallelStepsMatchSerialStepsAcrossRebuilds()
    {
        var serial = Make(12000, 3);
        var wide = Make(12000, 3);
        int builds = serial.DynamicTree.Builds;
        for (int i = 0; i < 40; i++)
        {
            Move(ref serial, i);
            Move(ref wide, i);
            serial.Step(1);
            wide.Step(4);
            Same(serial, wide);
        }
        Assert.True(serial.DynamicTree.Builds > builds);
        serial.Dispose();
        wide.Dispose();
    }
}
