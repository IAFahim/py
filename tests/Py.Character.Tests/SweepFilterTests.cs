using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class SweepFilterTests
{
    static uint state = 0x2545f491u;

    static float Next()
    {
        state ^= state << 13;
        state ^= state >> 17;
        state ^= state << 5;
        return (state >> 8) * (1f / 16777216f);
    }

    static float Signed(float span) => (Next() * 2f - 1f) * span;

    static V3 Vec(float span) => new V3(Signed(span), Signed(span), Signed(span));

    static Q Rotation()
    {
        if (Next() < 0.4f) return Q.Identity;
        var axis = M.NormalizeSafe(Vec(1f));
        if (M.LengthSq(axis) == 0f) return Q.Identity;
        return M.AxisAngle(axis, Signed(3.2f));
    }

    static int Shape(ref ShapeStore store)
    {
        float r = 0.05f + Next() * 0.6f;
        if (Next() < 0.25f) return store.AddSphere(Next() < 0.5f ? default : Vec(0.3f), r);
        float h = Next() * 1.2f;
        return store.AddCapsule(new V3(0f, -h, 0f), new V3(0f, h, 0f), r);
    }

    [Fact]
    public void FilterNeverRejectsANarrowHit()
    {
        var store = ShapeStore.Create();
        int hits = 0, rejected = 0;
        for (int i = 0; i < 200000; i++)
        {
            int a = Shape(ref store), b = Shape(ref store);
            var offset = Next() < 0.2f ? Vec(2000f) : default;
            var pa = new Pose(Rotation(), offset + Vec(1.5f));
            var pb = new Pose(Rotation(), offset + Vec(1.5f));
            var t = Next() < 0.1f ? default : Vec(Next() < 0.5f ? 0.3f : 3f);
            bool narrow = Narrow.CastShape(store, a, pa, t, b, pb, 1f, out _, out _, out _, out _);
            bool may = SweepFilter.MayHit(SweepFilter.From(store[a], pa), t, SweepFilter.From(store[b], pb));
            if (narrow) hits++;
            if (!may) rejected++;
            Assert.False(narrow && !may, $"case {i}");
            if ((i & 255) == 255) store.Dispose();
            if ((i & 255) == 255) store = ShapeStore.Create();
        }
        store.Dispose();
        Assert.True(hits > 20000);
        Assert.True(rejected > 20000);
    }

    [Fact]
    public void GrazingUprightCapsulesStayCandidates()
    {
        var store = ShapeStore.Create();
        int a = store.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.5f);
        int b = store.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.5f);
        var pa = new Pose(Q.Identity, new V3(0f, 1f, 0f));
        for (int k = 0; k < 64; k++)
        {
            float gap = k * 1e-5f;
            var pb = new Pose(Q.Identity, new V3(1f + gap, 1f, 2f));
            var t = new V3(0f, 0f, 4f);
            bool narrow = Narrow.CastShape(store, a, pa, t, b, pb, 1f, out _, out _, out _, out _);
            bool may = SweepFilter.MayHit(SweepFilter.From(store[a], pa), t, SweepFilter.From(store[b], pb));
            Assert.False(narrow && !may, $"gap {gap}");
        }
        var far = new Pose(Q.Identity, new V3(1.01f, 1f, 2f));
        Assert.False(SweepFilter.MayHit(SweepFilter.From(store[a], pa), new V3(0f, 0f, 4f), SweepFilter.From(store[b], far)));
        store.Dispose();
    }
}
