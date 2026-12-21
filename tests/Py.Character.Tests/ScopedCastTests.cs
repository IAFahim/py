using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class ScopedCastTests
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

    static V3 Vec(float span) => new V3(Signed(span), Signed(span), Signed(span));

    static Q Rotation() => Next() < 0.3f ? Q.Identity : M.AxisAngle(M.NormalizeSafe(new V3(Signed(1f), Signed(1f) + 2f, Signed(1f))), Signed(3.2f));

    static int[] Shapes(ref ShapeStore store)
    {
        var tri = new[] { new V3(-1f, 0f, -1f), new V3(1f, 0f, -1f), new V3(0f, 0.4f, 1f), new V3(-1f, 0.2f, 1.2f) };
        var hull = new[] { new V3(-0.5f, 0f, -0.4f), new V3(0.6f, 0f, -0.5f), new V3(0f, 0f, 0.7f), new V3(0.1f, 0.9f, 0f), new V3(-0.2f, 0.4f, 0.3f) };
        var heights = new float[25];
        for (int i = 0; i < heights.Length; i++) heights[i] = (i * 7 % 5) * 0.12f;
        int sphere = store.AddSphere(new V3(0f, 0.2f, 0f), 0.45f);
        int capsule = store.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0.2f, 0.6f, 0f), 0.3f);
        int box = store.AddBox(default, new V3(0.6f, 0.4f, 0.5f), Q.Identity);
        int bevel = store.AddBox(default, new V3(0.5f, 0.5f, 0.3f), M.AxisAngle(V3.Up, 0.4f), 0.1f);
        int cylinder = store.AddCylinder(default, Q.Identity, 0.4f, 0.5f);
        int triangle = store.AddTriangle(tri[0], tri[1], tri[2]);
        int convex = store.AddConvexHull(hull);
        int mesh = store.AddMesh(tri, new[] { 0, 1, 2, 0, 2, 3 });
        int field = store.AddHeightfield(heights, 5, 5, new V3(0.5f, 1f, 0.5f));
        int compound = store.AddCompound(new[] { new ChildShape { Local = new Pose(Q.Identity, new V3(-0.5f, 0f, 0f)), Shape = box }, new ChildShape { Local = new Pose(Q.Identity, new V3(0.6f, 0.3f, 0f)), Shape = sphere } });
        return new[] { sphere, capsule, box, bevel, cylinder, triangle, convex, mesh, field, compound };
    }

    [Theory]
    [InlineData(0f)]
    [InlineData(0.1f)]
    [InlineData(0.75f)]
    public void ScopedCastsMatchWorldCastsOnEveryShapeKind(float margin)
    {
        using var r = new Rig();
        r.Context.QueryMargin = margin;
        ref var w = ref r.World;
        var shapes = Shapes(ref w.Shapes);
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(60f, 1f, 60f), Motion3.Static);
        for (int k = 0; k < 160; k++)
        {
            int shape = shapes[k % shapes.Length];
            var pose = new Pose(Rotation(), new V3(Signed(9f), Next() * 2f, Signed(9f)));
            bool convex = w.Shapes[shape].IsConvex;
            if (convex && (k & 1) == 0) w.AddDynamic(shape, pose, 1f, Filter.Default);
            else w.AddStatic(shape, pose, Filter.Default);
        }
        for (int k = 0; k < 24; k++) r.Character(new V3(Signed(8f), Next() * 1.5f, Signed(8f)), Rotation());
        r.Sync();
        r.BeginFrame();
        Assert.True(r.System.Neighbors.IsCurrent(w));
        var kinds = new int[16];
        int hits = 0;
        var scoped = new Buf<CastHit>(64);
        for (int i = 0; i < 6000; i++)
        {
            int c = (int)(Next() * 24f) % 24;
            var s = r.Step(c);
            ref var ctx = ref *s.Context;
            var from = new Pose(Next() < 0.5f ? s.State->Pose.rot : Rotation(), s.State->Pose.pos + Vec(0.6f));
            var dir = M.NormalizeSafe(Vec(1f));
            if (M.LengthSq(dir) == 0f) continue;
            float len = Next() < 0.2f ? 0f : Next() * 3f;
            ctx.HasRegion = false;
            ctx.UseWorldQueries = false;
            CharacterQueries.CastAll(ref r.Env, ref s, from, dir, len);
            scoped.Clear();
            for (int h = 0; h < ctx.CastHits.Length; h++) scoped.Add(ctx.CastHits.Ptr[h]);
            ctx.UseWorldQueries = true;
            CharacterQueries.CastAll(ref r.Env, ref s, from, dir, len);
            ctx.UseWorldQueries = false;
            CharacterQueries.SortCastHits(ref scoped);
            CharacterQueries.SortCastHits(ref ctx.CastHits);
            Assert.Equal(ctx.CastHits.Length, scoped.Length);
            for (int h = 0; h < scoped.Length; h++)
            {
                var a = scoped.Ptr[h];
                var b = ctx.CastHits.Ptr[h];
                Assert.Equal(Bits(b.Fraction), Bits(a.Fraction));
                Assert.Equal(Bits(b.Position), Bits(a.Position));
                Assert.Equal(Bits(b.Normal), Bits(a.Normal));
                Assert.Equal(b.Body, a.Body);
                Assert.Equal(b.SubKey, a.SubKey);
                Assert.Equal(b.Material, a.Material);
                kinds[(int)w.Shapes[w.Bodies.Ptr[a.Body].Shape].Type]++;
                hits++;
            }
        }
        scoped.Dispose();
        Assert.True(hits > 3000, $"hits {hits}");
        foreach (int shape in shapes) Assert.True(kinds[(int)w.Shapes[shape].Type] > 20, $"{w.Shapes[shape].Type} hits {kinds[(int)w.Shapes[shape].Type]}");
    }

    static uint Bits(float f) => BitConverter.SingleToUInt32Bits(f);

    static (uint, uint, uint) Bits(V3 v) => (Bits(v.x), Bits(v.y), Bits(v.z));
}
