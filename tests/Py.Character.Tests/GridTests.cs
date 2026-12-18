using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class GridTests
{
    static uint state = 0x9e3779b9u;

    static float Next()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static float Signed(float span) => (Next() * 2f - 1f) * span;

    static void Populate(Rig r, int count)
    {
        var filters = new[] { Filter.Default, new Filter(2u, ~0u), new Filter(1u, 1u), new Filter(4u, ~0u, -3) };
        for (int i = 0; i < count; i++)
        {
            float size = i % 37 == 0 ? 20f + Next() * 40f : 0.2f + Next() * 1.5f;
            int shape = i % 3 == 0 ? r.World.Shapes.AddSphere(default, size * 0.5f) : r.World.Shapes.AddBox(default, new V3(size, size * 0.7f, size * 0.4f) * 0.5f, Q.Identity);
            var pose = new Pose(Rig.Euler(0f, Next() * 360f, 0f), new V3(Signed(60f), Signed(5f), Signed(60f)));
            var f = filters[i & 3];
            if (i % 4 == 1) r.World.AddKinematic(shape, pose, f);
            else r.World.AddDynamic(shape, pose, 1f, f);
            if (i % 5 == 0) r.World.AddStatic(shape, new Pose(Q.Identity, pose.pos + new V3(0f, -8f, 0f)), f);
        }
        r.World.UpdateBroadphase();
    }

    static void Reference(ref World w, in Aabb box, in Filter filter, ref Buf<int> list)
    {
        var c = new BodyListCollector(list);
        w.DynamicTree.Overlap(box, ref c);
        list = c.Bodies;
        int kept = 0;
        for (int k = 0; k < list.Length; k++)
        {
            int b = list[k];
            ref var body = ref w.Bodies.Ptr[b];
            if (!w.Bounds[b].Overlaps(box) || !body.IsAlive || (body.Mode & Modes.NoQuery) != 0 || !Filter.IsEnabled(filter, body.Filter)) continue;
            list[kept++] = b;
        }
        list.Length = kept;
    }

    static void Sort(ref Buf<int> list)
    {
        for (int i = 1; i < list.Length; i++)
        {
            int v = list[i], j = i - 1;
            while (j >= 0 && list[j] > v) { list[j + 1] = list[j]; j--; }
            list[j + 1] = v;
        }
    }

    [Fact]
    public void GatherFindsExactlyTheMovingBodiesTheTreeFinds()
    {
        using var r = new Rig();
        Populate(r, 900);
        var grid = DynamicGrid.Create(16);
        grid.Build(r.World);
        Assert.True(grid.IsCurrent(r.World));
        Assert.True(grid.Large.Length > 0);
        var filters = new[] { Filter.Default, new Filter(1u, 2u), new Filter(8u, 4u), new Filter(4u, ~0u, -3) };
        var mine = new Buf<int>(64);
        var expected = new Buf<int>(64);
        for (int q = 0; q < 2000; q++)
        {
            var c = new V3(Signed(70f), Signed(8f), Signed(70f));
            var e = new V3(0.1f + Next() * 4f, 0.1f + Next() * 4f, 0.1f + Next() * 4f);
            var box = new Aabb(c - e, c + e);
            var f = filters[q & 3];
            mine.Clear();
            Assert.True(grid.Gather(r.World, box, f, ref mine));
            Reference(ref r.World, box, f, ref expected);
            Sort(ref mine);
            Sort(ref expected);
            Assert.Equal(expected.Length, mine.Length);
            for (int k = 0; k < mine.Length; k++) Assert.Equal(expected[k], mine[k]);
        }
        mine.Dispose();
        expected.Dispose();
        grid.Dispose();
    }

    [Fact]
    public void GatherSkipsHiddenAndRemovedBodiesAndUsesFiltersSetBeforeTheBuild()
    {
        using var r = new Rig();
        Populate(r, 900);
        int n = r.World.Bodies.Length;
        for (int b = 0; b < n; b++)
        {
            ref var body = ref r.World.Bodies.Ptr[b];
            if (!body.IsDynamic) continue;
            if (b % 7 == 0) body.Mode |= Modes.NoQuery;
            else if (b % 11 == 0) body.Filter = new Filter(16u, 16u);
            else if (b % 13 == 0) r.World.Remove(b);
        }
        r.World.UpdateBroadphase();
        var grid = DynamicGrid.Create(16);
        grid.Build(r.World);
        var filters = new[] { Filter.Default, new Filter(16u, 16u), new Filter(1u, 2u), new Filter(4u, ~0u, -3) };
        var mine = new Buf<int>(64);
        var expected = new Buf<int>(64);
        for (int q = 0; q < 2000; q++)
        {
            var c = new V3(Signed(70f), Signed(8f), Signed(70f));
            var e = new V3(0.1f + Next() * 4f, 0.1f + Next() * 4f, 0.1f + Next() * 4f);
            var box = new Aabb(c - e, c + e);
            var f = filters[q & 3];
            mine.Clear();
            Assert.True(grid.Gather(r.World, box, f, ref mine));
            Reference(ref r.World, box, f, ref expected);
            Sort(ref mine);
            Sort(ref expected);
            Assert.Equal(expected.Length, mine.Length);
            for (int k = 0; k < mine.Length; k++) Assert.Equal(expected[k], mine[k]);
        }
        mine.Dispose();
        expected.Dispose();
        grid.Dispose();
    }

    static void SameBytes<T>(in Buf<T> a, in Buf<T> b) where T : unmanaged
    {
        Assert.Equal(a.Length, b.Length);
        Assert.True(new ReadOnlySpan<byte>(a.Ptr, a.Length * sizeof(T)).SequenceEqual(new ReadOnlySpan<byte>(b.Ptr, b.Length * sizeof(T))));
    }

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    [InlineData(7)]
    public void PhasedBuildMatchesBuild(int parts)
    {
        using var r = new Rig();
        Populate(r, 12000);
        var whole = DynamicGrid.Create(16);
        var phased = DynamicGrid.Create(16);
        for (int frame = 0; frame < 3; frame++)
        {
            whole.Build(r.World);
            int chunks = phased.BeginBuild(r.World);
            Assert.True(chunks > 2);
            for (int p = parts - 1; p >= 0; p--) for (int k = chunks * p / parts; k < chunks * (p + 1) / parts; k++) phased.MeasureChunk(r.World, k);
            phased.FinishMeasure();
            for (int p = parts - 1; p >= 0; p--) for (int k = chunks * p / parts; k < chunks * (p + 1) / parts; k++) phased.BoundChunk(r.World, k);
            int cells = phased.FinishBounds(r.World);
            for (int p = parts - 1; p >= 0; p--) for (int k = chunks * p / parts; k < chunks * (p + 1) / parts; k++) phased.BuildChunk(r.World, k);
            for (int p = parts - 1; p >= 0; p--) phased.CountCells(r.World, (int)((long)cells * p / parts), (int)((long)cells * (p + 1) / parts));
            phased.FinishCount(r.World);
            for (int p = parts - 1; p >= 0; p--) phased.ScatterCells(r.World, (int)((long)cells * p / parts), (int)((long)cells * (p + 1) / parts));
            Assert.True(phased.IsCurrent(r.World));
            SameBytes(whole.Start, phased.Start);
            SameBytes(whole.Ids, phased.Ids);
            SameBytes(whole.Boxes, phased.Boxes);
            SameBytes(whole.Large, phased.Large);
            SameBytes(whole.Cells, phased.Cells);
            Assert.Equal(whole.Width, phased.Width);
            Assert.Equal(whole.Height, phased.Height);
            Assert.Equal(BitConverter.SingleToInt32Bits(whole.Reach), BitConverter.SingleToInt32Bits(phased.Reach));
            Assert.Equal(BitConverter.SingleToInt32Bits(whole.CellSize), BitConverter.SingleToInt32Bits(phased.CellSize));
            Assert.Equal(BitConverter.SingleToInt32Bits(whole.OriginX), BitConverter.SingleToInt32Bits(phased.OriginX));
            Assert.Equal(BitConverter.SingleToInt32Bits(whole.OriginZ), BitConverter.SingleToInt32Bits(phased.OriginZ));
            for (int b = 0; b < r.World.Bodies.Length; b += 3) r.World.Bodies.Ptr[b].Pose.pos += new V3(Signed(3f), 0f, Signed(3f));
            r.World.UpdateBroadphase();
        }
        whole.Dispose();
        phased.Dispose();
    }

    [Fact]
    public void GridGoesStaleWhenTheBroadphaseRuns()
    {
        using var r = new Rig();
        Populate(r, 50);
        var grid = DynamicGrid.Create(16);
        Assert.False(grid.IsCurrent(r.World));
        grid.Build(r.World);
        Assert.True(grid.IsCurrent(r.World));
        r.World.UpdateBroadphase();
        Assert.False(grid.IsCurrent(r.World));
        grid.Dispose();
    }

    [Fact]
    public void FarQueriesFallBackToTheWorld()
    {
        using var r = new Rig();
        Populate(r, 50);
        var grid = DynamicGrid.Create(16);
        grid.Build(r.World);
        var list = new Buf<int>(8);
        Assert.False(grid.Gather(r.World, new Aabb(new V3(-1e30f, 0f, 0f), new V3(1f, 1f, 1f)), Filter.Default, ref list));
        Assert.True(grid.Gather(r.World, new Aabb(new V3(5000f, 0f, 5000f), new V3(5001f, 1f, 5001f)), Filter.Default, ref list));
        Assert.Equal(0, list.Length);
        list.Dispose();
        grid.Dispose();
    }
}
