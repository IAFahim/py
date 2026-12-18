using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ParallelRefitTests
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
            b.Pose.pos += new V3(M.Sin(frame * 0.1f + i) * 0.4f, 0f, (i % 5 - 2) * 0.2f);
        }
    }

    static void Same(in World a, in World b)
    {
        Assert.Equal(a.BroadphaseStamp, b.BroadphaseStamp);
        Assert.Equal(a.DynamicTree.Builds, b.DynamicTree.Builds);
        Assert.Equal(BitConverter.SingleToInt32Bits(a.DynamicTree.Cost), BitConverter.SingleToInt32Bits(b.DynamicTree.Cost));
        Assert.Equal(a.DynamicTree.Nodes.Length, b.DynamicTree.Nodes.Length);
        Assert.True(new ReadOnlySpan<byte>(a.DynamicTree.Nodes.Ptr, a.DynamicTree.Nodes.Length * sizeof(TreeNode)).SequenceEqual(new ReadOnlySpan<byte>(b.DynamicTree.Nodes.Ptr, b.DynamicTree.Nodes.Length * sizeof(TreeNode))));
        Assert.Equal(a.DynamicTree.Wide.Length, b.DynamicTree.Wide.Length);
        Assert.True(new ReadOnlySpan<byte>(a.DynamicTree.Wide.Ptr, a.DynamicTree.Wide.Length * sizeof(WideNode)).SequenceEqual(new ReadOnlySpan<byte>(b.DynamicTree.Wide.Ptr, b.DynamicTree.Wide.Length * sizeof(WideNode))));
    }

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(8)]
    [InlineData(64)]
    public void PieceRefitMatchesSerialRefitBitForBit(int target)
    {
        var serial = Make(12000, 5);
        var pieces = Make(12000, 5);
        int planned = 0;
        for (int frame = 0; frame < 90; frame++)
        {
            Move(ref serial, frame);
            Move(ref pieces, frame);
            serial.UpdateBroadphase();
            pieces.UpdateStaticBroadphase();
            pieces.UpdateBounds(0, pieces.BodyCount);
            int n = pieces.PlanRefit(target);
            planned += n > 0 ? 1 : 0;
            for (int k = n - 1; k >= 0; k--) pieces.RefitPiece(k);
            pieces.FinishBroadphase(n);
            Same(serial, pieces);
        }
        Assert.True(planned > 0);
        serial.Dispose();
        pieces.Dispose();
    }

    [Fact]
    public void SmallTreeUsesSerialRefit()
    {
        var w = Make(300, 9);
        Assert.Equal(0, w.PlanRefit(16));
        w.Dispose();
    }

    [Fact]
    public void FinishWithStalePieceCountFallsBackToSerialRefit()
    {
        var a = Make(12000, 11);
        var b = Make(12000, 11);
        Move(ref a, 1);
        Move(ref b, 1);
        a.UpdateBroadphase();
        b.UpdateStaticBroadphase();
        b.UpdateBounds(0, b.BodyCount);
        b.FinishBroadphase(b.PlanRefit(8) + 1);
        Same(a, b);
        a.Dispose();
        b.Dispose();
    }

    [Fact]
    public void ParallelStepMatchesSerialStepOnLargeWorld()
    {
        var one = Make(12000, 21);
        var four = Make(12000, 21);
        for (int t = 0; t < 30; t++)
        {
            one.Step(1);
            four.Step(4);
        }
        Same(one, four);
        Assert.Equal(one.Digest(), four.Digest());
        one.Dispose();
        four.Dispose();
    }
}
