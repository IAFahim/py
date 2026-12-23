using System.Runtime.InteropServices;
using Py;
using Py.Character;
using Xunit;

namespace Py.Character.Tests;

public unsafe class PlanarGroundTests
{
    const int Characters = 100;
    const int Ticks = 300;

    static ulong Next(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    }

    static float F(ref ulong s, float lo, float hi) => lo + (hi - lo) * ((Next(ref s) >> 40) * (1f / 16777216f));

    static V3 Unit(ref ulong s)
    {
        while (true)
        {
            var v = new V3(F(ref s, -1f, 1f), F(ref s, -1f, 1f), F(ref s, -1f, 1f));
            float l = M.Length(v);
            if (l > 0.1f && l <= 1f) return v * (1f / l);
        }
    }

    static Q Rotation(ref ulong s) => M.Normalize(new Q(F(ref s, -1f, 1f), F(ref s, -1f, 1f), F(ref s, -1f, 1f), F(ref s, -1f, 1f)));

    [Fact]
    public void PlanarGroundIsOffByDefault()
    {
        var sys = CharacterSystem.Create(4);
        Assert.False(sys.PlanarGround);
        sys.Dispose();
        var ctx = CharacterContext.Create();
        Assert.False(ctx.PlanarCast);
        ctx.Dispose();
    }

    [Fact]
    public void ClosedFormCastStaysWithinBoundsOfTheFullCast()
    {
        var w = World.Create(16);
        try
        {
            ulong seed = 0x9E3779B97F4A7C15ul;
            int decided = 0, hits = 0, misses = 0;
            float worstDistance = 0f, worstNormal = 0f, worstPosition = 0f;
            for (int n = 0; n < 20000; n++)
            {
                var half = new V3(F(ref seed, 0.2f, 30f), F(ref seed, 0.1f, 5f), F(ref seed, 0.2f, 30f));
                float bevel = (n & 3) == 0 ? F(ref seed, 0f, 0.09f) : 0f;
                var orient = (n & 1) == 0 ? Q.Identity : Rotation(ref seed);
                var center = new V3(F(ref seed, -200f, 200f), F(ref seed, -5f, 5f), F(ref seed, -200f, 200f));
                int box = w.Shapes.AddBox(new V3(F(ref seed, -1f, 1f), 0f, 0f), half, orient, bevel);
                var bodyPose = new Pose((n & 2) == 0 ? Q.Identity : Rotation(ref seed), center);
                bool sphere = n % 5 == 0;
                float radius = F(ref seed, 0.1f, 0.6f);
                int moving = sphere ? w.Shapes.AddSphere(default, radius) : w.Shapes.AddCapsule(new V3(0f, radius, 0f), new V3(0f, radius + F(ref seed, 0.2f, 1.5f), 0f), radius);
                ref var shape = ref w.Shapes.Shapes.Ptr[box];
                var rot = bodyPose.rot * shape.Orientation;
                var boxCenter = bodyPose.Apply(shape.A);
                int k = (int)(Next(ref seed) % 3);
                float sign = (Next(ref seed) & 1) == 0 ? 1f : -1f;
                var local = new V3(F(ref seed, -1.1f, 1.1f) * half.x, F(ref seed, -1.1f, 1.1f) * half.y, F(ref seed, -1.1f, 1.1f) * half.z);
                local[k] = sign * (half[k] + F(ref seed, 0.005f, 1.2f));
                var axis = default(V3);
                axis[k] = sign;
                var outward = rot * axis;
                var tilt = M.Normalize(outward + Unit(ref seed) * F(ref seed, 0f, 0.8f));
                var lowest = boxCenter + rot * local;
                var startRot = M.FromTo(V3.Up, tilt);
                var start = new Pose(startRot, lowest - tilt * radius + outward * radius);
                var dir = M.Normalize(-outward + Unit(ref seed) * F(ref seed, 0f, 1.2f));
                var translation = dir * F(ref seed, 0.01f, 2f);

                ref var ms = ref w.Shapes.Shapes.Ptr[moving];
                var a = start.Apply(ms.A);
                var b = ms.Type == ShapeType.Capsule ? start.Apply(ms.B) : a;
                int r = PlanarBoxCast.Cast(a, b, ms.Type == ShapeType.Capsule, ms.Radius, translation, shape, bodyPose, 1f, out float pf, out var pp, out var pn);
                bool full = Narrow.CastShape(w.Shapes, moving, start, translation, box, bodyPose, 1f, out float ff, out var fp, out var fn, out _);
                if (r < 0) continue;
                decided++;
                float len = M.Length(translation);
                if (r == 0)
                {
                    misses++;
                    if (full) Assert.True((1f - ff) * len < 2e-4f, $"case {n}: closed form missed, full cast hit at {ff}");
                    continue;
                }
                hits++;
                Assert.True(full, $"case {n}: closed form hit at {pf}, full cast missed");
                worstDistance = MathF.Max(worstDistance, MathF.Abs(pf - ff) * len);
                worstNormal = MathF.Max(worstNormal, 1f - M.Dot(pn, fn));
                worstPosition = MathF.Max(worstPosition, M.Length(pp - fp));
            }
            Assert.True(decided > 8000, $"decided {decided}");
            Assert.True(hits > 3000 && misses > 1000, $"hits {hits}, misses {misses}");
            Assert.True(worstDistance < 2e-4f, $"distance {worstDistance}");
            Assert.True(worstNormal < 1e-5f, $"normal {worstNormal}");
            Assert.True(worstPosition < 1e-3f, $"position {worstPosition}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void AFarFaceFallsBackToTheFullCast()
    {
        var w = World.Create(4);
        try
        {
            int box = w.Shapes.AddBox(default, new V3(2f, 1000000f, 2f), Q.Identity);
            var bodyPose = new Pose(Q.Identity, new V3(0f, -1000000f, 0f));
            int moving = w.Shapes.AddCapsule(V3.Zero, new V3(0.5f, 0.795f, 0f), 0.35f);
            var start = new Pose(Q.Identity, new V3(0f, 0.405f, 0f));
            var translation = new V3(0f, -0.03f, 0f);
            ref var ms = ref w.Shapes.Shapes.Ptr[moving];
            ref var shape = ref w.Shapes.Shapes.Ptr[box];
            int r = PlanarBoxCast.Cast(start.Apply(ms.A), start.Apply(ms.B), true, ms.Radius, translation, shape, bodyPose, 1f, out _, out _, out _);
            bool full = Narrow.CastShape(w.Shapes, moving, start, translation, box, bodyPose, 1f, out _, out _, out _, out _);
            Assert.False(full);
            Assert.True(r < 0, $"closed form answered {r}");
        }
        finally
        {
            w.Dispose();
        }
    }

    static Town Planar(int contexts)
    {
        var t = new Town(Characters, contexts);
        t.R.System.PlanarGround = true;
        return t;
    }

    static ulong Run(Town t, int batchSize, int[]? order, int[]? assign)
    {
        for (int i = 0; i < Ticks; i++) t.Step(batchSize, order, assign);
        return t.Digest();
    }

    [Fact]
    public void PlanarGroundIsDeterministicAcrossBatchesAndContexts()
    {
        using var one = Planar(1);
        using var four = Planar(4);
        ulong a = Run(one, 0, null, null);
        ulong b = Run(four, 7, new[] { 14, 3, 9, 0, 11, 7, 1, 12, 5, 8, 2, 13, 10, 6, 4 }, new[] { 2, 0, 3, 1, 1, 2, 0, 3, 3, 1, 2, 0, 0, 2, 1 });
        Assert.Equal(a, b);
        using var off = new Town(Characters, 1);
        Assert.NotEqual(a, Run(off, 0, null, null));
    }

    [Fact]
    public void PlanarGroundMatchesThreadedUpdates()
    {
        using var one = Planar(1);
        ulong a = Run(one, 0, null, null);
        using var t = Planar(4);
        for (int k = 0; k < Ticks; k++)
        {
            t.SetInputs();
            t.R.PhysicsStep();
            t.R.System.BeginTick(t.R.World);
            var tt = t;
            Parallel.For(0, 4, c =>
            {
                for (int i = c * 25; i < Math.Min(tt.Count, (c + 1) * 25); i++)
                {
                    var s = tt.R.System.StepFor(tt.R.W, tt.R.Sys, tt.Contexts + c, i, Rig.Dt);
                    var env = new PyCharacterWorld(tt.R.W, tt.R.Sys);
                    CharacterUpdate.UpdateCharacter(ref tt.Rules, ref env, ref s);
                }
            });
            t.R.System.ApplyDeferredOrdered(ref t.R.World, t.Contexts, 4);
            t.R.System.WriteBack(ref t.R.World);
            t.R.World.UpdateBroadphase();
            t.TickIndex++;
        }
        Assert.Equal(a, t.Digest());
    }

    [Fact]
    public void OneTickStaysWithinBoundsOfTheFullPath()
    {
        using var t = new Town(Characters, 1);
        for (int i = 0; i < 120; i++) t.Step();
        int checkedTicks = 0, compared = 0;
        float worst = 0f;
        var snap = new CharacterSnapshot();
        var bodies = new Buf<Body>(t.R.World.Bodies.Length);
        var motions = new Buf<Py.Motion>(t.R.World.Motions.Length);
        var full = new V3[t.Count];
        var grounded = new bool[t.Count];
        try
        {
            for (int round = 0; round < 20; round++)
            {
                t.R.System.Save(ref snap);
                bodies.CopyFrom(t.R.World.Bodies);
                motions.CopyFrom(t.R.World.Motions);
                long tick = t.TickIndex;
                t.Step();
                for (int i = 0; i < t.Count; i++)
                {
                    full[i] = t.R.S(i).Pose.pos;
                    grounded[i] = t.R.S(i).IsGrounded;
                }
                t.R.System.Restore(snap);
                t.R.World.Bodies.CopyFrom(bodies);
                t.R.World.Motions.CopyFrom(motions);
                t.R.World.UpdateBroadphase();
                t.TickIndex = tick;
                t.R.System.PlanarGround = true;
                t.Step();
                t.R.System.PlanarGround = false;
                int mismatched = 0;
                for (int i = 0; i < t.Count; i++)
                {
                    if (grounded[i] != t.R.S(i).IsGrounded)
                    {
                        mismatched++;
                        continue;
                    }
                    worst = MathF.Max(worst, M.Length(full[i] - t.R.S(i).Pose.pos));
                    compared++;
                }
                Assert.True(mismatched <= 1, $"round {round}: {mismatched} characters changed grounding");
                checkedTicks++;
            }
        }
        finally
        {
            snap.Dispose();
            bodies.Dispose();
            motions.Dispose();
        }
        Assert.Equal(20, checkedTicks);
        Assert.True(compared > 19 * Characters, $"compared {compared}");
        Assert.True(worst < 1e-3f, $"worst {worst}");
    }

    [Fact]
    public void PlanarGroundKeepsTheSceneGrounded()
    {
        using var on = Planar(1);
        using var off = new Town(Characters, 1);
        Run(on, 0, null, null);
        Run(off, 0, null, null);
        int a = 0, b = 0;
        for (int i = 0; i < Characters; i++)
        {
            if (on.R.S(i).IsGrounded) a++;
            if (off.R.S(i).IsGrounded) b++;
            var p = on.R.S(i).Pose.pos;
            Assert.False(float.IsNaN(p.x + p.y + p.z));
            Assert.True(p.y > -0.05f && p.y < 8f, $"character {i} at {p.y}");
        }
        Assert.True(Math.Abs(a - b) <= Characters / 20, $"grounded {a} against {b}");
    }

    [Fact]
    public void PlanarGroundRollbackIsBitIdentical()
    {
        using var t = Planar(1);
        for (int i = 0; i < 100; i++) t.Step();
        var snap = new CharacterSnapshot();
        var bodies = new Buf<Body>(t.R.World.Bodies.Length);
        var motions = new Buf<Py.Motion>(t.R.World.Motions.Length);
        t.R.System.Save(ref snap);
        bodies.CopyFrom(t.R.World.Bodies);
        motions.CopyFrom(t.R.World.Motions);
        long saved = t.TickIndex;
        for (int i = 0; i < 60; i++) t.Step();
        ulong straight = t.Digest();
        t.R.System.Restore(snap);
        t.R.World.Bodies.CopyFrom(bodies);
        t.R.World.Motions.CopyFrom(motions);
        t.R.World.UpdateBroadphase();
        t.TickIndex = saved;
        for (int i = 0; i < 60; i++) t.Step();
        Assert.Equal(straight, t.Digest());
        snap.Dispose();
        bodies.Dispose();
        motions.Dispose();
    }

    [Fact]
    public void PlanarGroundWarmTicksAllocateNothing()
    {
        using var r = new Rig();
        r.System.PlanarGround = true;
        var inputs = new Buf<BasicInput>(8);
        var rules = BasicRules.Create(inputs);
        r.Box(new V3(0f, -0.5f, 0f), Q.Identity, new V3(200f, 1f, 200f), Motion3.Static);
        for (int i = 0; i < 6; i++)
        {
            r.Character(new V3(i * 3f, 0.2f, 0f), Q.Identity);
            inputs.Add(new BasicInput { Move = V3.Forward });
        }
        rules.Inputs = inputs;
        for (int i = 0; i < 30; i++) r.Tick(ref rules);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 60; i++) r.Tick(ref rules);
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        for (int i = 0; i < 6; i++) Assert.True(r.S(i).IsGrounded);
        inputs.Dispose();
    }
}
