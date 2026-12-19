using System;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ClothCouplingTests
{
    const float Dt = 1f / 60f;

    static bool Finite(in Cloth c)
    {
        for (int i = 0; i < c.Length; i++)
        {
            var p = c.Position(i);
            if (!float.IsFinite(p.x) || !float.IsFinite(p.y) || !float.IsFinite(p.z)) return false;
        }
        return true;
    }

    static float Stretch(in Cloth c, in ClothRange r)
    {
        float worst = 0f;
        for (int k = r.FirstLink; k < r.FirstLink + r.LinkCount; k++)
        {
            var l = c.Links[k];
            float s = M.Distance(c.Position(l.A), c.Position(l.B)) / l.Rest;
            if (s > worst) worst = s;
        }
        return worst;
    }

    static World Net(bool couple, out Cloth c, out ClothRange r, out int box)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        box = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 4.5f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        c = Cloth.Create(1024, 4096);
        c.Drag = 0f;
        c.Damping = 1f;
        if (couple) c.Flags = ClothFlags.Couple;
        r = c.Sheet(new V3(-1.5f, 3f, -1.5f), V3.Right, V3.Forward, 3f, 3f, 24, 24, 3f, 0f, 1e-4f, 0.04f);
        c.Pin(r.At(0, 0), c.Position(r.At(0, 0)));
        c.Pin(r.At(23, 0), c.Position(r.At(23, 0)));
        c.Pin(r.At(0, 23), c.Position(r.At(0, 23)));
        c.Pin(r.At(23, 23), c.Position(r.At(23, 23)));
        return w;
    }

    static void Tick(ref Cloth c, ref World w, int substeps, int ranges)
    {
        Cloth.Step(ref c, w, w.FixedDelta, substeps, default, ranges);
        c.ApplyPushes(ref w);
        w.Step();
    }

    [Fact]
    public void NetCatchesAFallingBox()
    {
        var w = Net(true, out var c, out var r, out int box);
        float fastest = 0f, worst = 0f, lowest = float.MaxValue, late = 0f;
        for (int t = 0; t < 240; t++)
        {
            Tick(ref c, ref w, 8, 1);
            fastest = MathF.Max(fastest, -w.MotionRef(box).Linear.y);
            worst = MathF.Max(worst, Stretch(c, r));
            lowest = MathF.Min(lowest, w.BodyRef(box).Pose.pos.y);
            if (t >= 180) late = MathF.Max(late, MathF.Abs(w.MotionRef(box).Linear.y));
        }
        Assert.True(Finite(c));
        var p = w.BodyRef(box).Pose.pos;
        Assert.True(fastest > 3f, $"fastest {fastest}");
        Assert.True(lowest > 2.5f && p.y > 2.7f && p.y < 3.2f, $"box at {p.y}, lowest {lowest}");
        Assert.True(late < fastest * 0.15f, $"box still moving {late}");
        Assert.True(MathF.Abs(p.x) < 0.05f && MathF.Abs(p.z) < 0.05f, $"box drifted to {p.x} {p.z}");
        Assert.True(worst < 1.6f, $"stretch {worst}");
        Assert.True(c.Pushes.Length == 1 && c.Pushes[0].Body == box && c.Pushes[0].Impulse.y > 0f);
        c.Dispose();
        w.Dispose();

        var u = Net(false, out var d, out _, out int free);
        for (int t = 0; t < 240; t++) Tick(ref d, ref u, 8, 1);
        Assert.True(u.BodyRef(free).Pose.pos.y < 0.3f, $"uncoupled box at {u.BodyRef(free).Pose.pos.y}");
        Assert.Equal(0, d.Pushes.Length);
        d.Dispose();
        u.Dispose();
    }

    [Fact]
    public void ContactImpulsesAreEqualAndOpposite()
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
        int box = w.AddDynamic(s, new Pose(Q.Identity, new V3(0.05f, 1f, -0.03f)), 2f, Filter.Default);
        w.MotionRef(box).Linear = new V3(0f, -3f, 0f);
        w.MotionRef(box).LinearDamping = 0f;
        w.UpdateBroadphase();
        var c = Cloth.Create();
        c.Drag = 0f;
        c.Friction = 0.3f;
        c.Flags = ClothFlags.Couple;
        c.Sheet(new V3(-1f, 0f, -1f), V3.Right, V3.Forward, 2f, 2f, 16, 16, 1f, 0f, 1e-3f, 0.04f);
        var p0 = w.MotionRef(box).Linear * 2f;
        var pushed = V3.Zero;
        for (int t = 0; t < 40; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 4);
            for (int k = 0; k < c.Pushes.Length; k++) pushed += c.Pushes[k].Impulse;
            c.ApplyPushes(ref w);
            w.Step();
        }
        var cloth = V3.Zero;
        for (int i = 0; i < c.Length; i++) cloth += c.Velocity(i) * (1f / c.InvMass[i]);
        var body = w.MotionRef(box).Linear * 2f;
        Assert.True(Finite(c));
        Assert.True(body.y > -5.5f && body.y < -1f, $"box momentum {body.y}");
        Assert.True(cloth.y < -0.5f, $"cloth momentum {cloth.y}");
        Assert.True(M.Length(cloth + pushed) < 2e-3f * M.Length(p0), $"cloth {cloth.y} pushes {pushed.y}");
        Assert.True(M.Length(body + cloth - p0) < 2e-3f * M.Length(p0), $"total {body.y + cloth.y} from {p0.y}");
        c.Dispose();
        w.Dispose();
    }

    static World Crates(bool couple, out Cloth c, out int a, out int b)
    {
        var w = World.Create();
        int s = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        b = w.AddDynamic(s, new Pose(Q.Identity, new V3(3f, 1f, 0f)), 4f, Filter.Default);
        a = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 4f, Filter.Default);
        for (int k = 0; k < 2; k++)
        {
            ref var body = ref w.BodyRef(k == 0 ? a : b);
            body.Mode |= Modes.NoGravity;
            body.BaseMode |= Modes.NoGravity;
        }
        w.UpdateBroadphase();
        c = Cloth.Create();
        c.Flags = couple ? ClothFlags.Couple : ClothFlags.None;
        c.Sheet(new V3(2.2f, 1.7f, -0.8f), V3.Right, V3.Forward, 1.6f, 1.6f, 12, 12, 1f, 0f, 1e-3f, 0.04f);
        c.Sheet(new V3(-0.8f, 1.7f, -0.8f), V3.Right, V3.Forward, 1.6f, 1.6f, 12, 12, 2f, 0f, 1e-3f, 0.04f);
        return w;
    }

    [Fact]
    public void AFlagOnACrateWeighsItDown()
    {
        var w = Crates(true, out var c, out int a, out int b);
        bool both = false;
        for (int t = 0; t < 120; t++)
        {
            Cloth.Step(ref c, w, w.FixedDelta, 4);
            if (c.Pushes.Length == 2)
            {
                both = true;
                Assert.True(c.Pushes[0].Body < c.Pushes[1].Body);
            }
            c.ApplyPushes(ref w);
            w.Step();
        }
        Assert.True(both);
        Assert.True(Finite(c));
        float ya = w.BodyRef(a).Pose.pos.y, yb = w.BodyRef(b).Pose.pos.y;
        Assert.True(ya < 0.9f && yb < 0.95f, $"crates at {ya} {yb}");
        Assert.True(w.MotionRef(a).Linear.y < w.MotionRef(b).Linear.y && w.MotionRef(b).Linear.y < -0.05f, $"speeds {w.MotionRef(a).Linear.y} {w.MotionRef(b).Linear.y}");
        c.Dispose();
        w.Dispose();

        var u = Crates(false, out var d, out int ua, out int ub);
        for (int t = 0; t < 120; t++)
        {
            Cloth.Step(ref d, u, u.FixedDelta, 4);
            d.ApplyPushes(ref u);
            u.Step();
        }
        Assert.Equal(1f, u.BodyRef(ua).Pose.pos.y);
        Assert.Equal(1f, u.BodyRef(ub).Pose.pos.y);
        int top = 0;
        for (int i = 0; i < d.Length; i++)
            if (d.Position(i).y > 1.5f) top++;
        Assert.True(top > 20);
        d.Dispose();
        u.Dispose();
    }

    static float Shoot(ClothFlags flags, float speed, float height, float radius, out float lowest)
    {
        var w = World.Create();
        int s = w.Shapes.AddBox(V3.Zero, new V3(1f, 0.005f, 1f), Q.Identity);
        w.AddStatic(s, new Pose(Q.Identity, new V3(0f, 1f, 0f)), Filter.Default);
        w.UpdateBroadphase();
        var c = Cloth.Create();
        c.Flags = flags;
        c.Drag = 0f;
        int i = c.AddParticle(new V3(0.1f, height, 0.2f), 0.1f, radius);
        c.VelY.Ptr[i] = -speed;
        lowest = float.MaxValue;
        for (int t = 0; t < 60; t++)
        {
            Cloth.Step(ref c, w, Dt, 4);
            lowest = MathF.Min(lowest, c.Position(i).y);
        }
        float y = c.Position(i).y;
        c.Dispose();
        w.Dispose();
        return y;
    }

    [Fact]
    public void SweptParticlesDoNotTunnel()
    {
        float off = Shoot(ClothFlags.None, 60f, 3f, 0.01f, out float lowOff);
        float on = Shoot(ClothFlags.Swept, 60f, 3f, 0.01f, out float lowOn);
        Assert.True(off < 0.9f, $"discrete particle stayed at {off}");
        Assert.True(lowOn > 1.005f + 0.01f - 2e-3f, $"swept particle reached {lowOn}");
        Assert.True(MathF.Abs(on - 1.015f) < 2e-3f, $"swept particle rests at {on}");
        float slowOff = Shoot(ClothFlags.None, 0f, 1.2f, 0.05f, out _);
        float slowOn = Shoot(ClothFlags.Swept, 0f, 1.2f, 0.05f, out _);
        Assert.Equal(slowOff, slowOn);
        Assert.True(MathF.Abs(slowOn - 1.055f) < 2e-3f, $"slow particle rests at {slowOn}");
        Assert.True(lowOff < 0.9f);
    }

    static World Shelves(out int mesh)
    {
        var w = World.Create();
        V3[] verts = { new V3(-1f, 1f, -1f), new V3(1f, 1f, -1f), new V3(1f, 1f, 1f), new V3(-1f, 1f, 1f) };
        int[] idx = { 0, 2, 1, 0, 3, 2 };
        mesh = w.Shapes.AddMesh(verts, idx);
        w.AddStatic(mesh, Pose.Identity, Filter.Default);
        var h = new float[9 * 9];
        int field = w.Shapes.AddHeightfield(h, 9, 9, new V3(1f, 1f, 1f));
        w.AddStatic(field, new Pose(Q.Identity, new V3(6f, 0f, -4f)), Filter.Default);
        w.UpdateBroadphase();
        return w;
    }

    static void Rise(ClothFlags flags, out float meshY, out float fieldY, out float restY)
    {
        var w = Shelves(out _);
        var c = Cloth.Create();
        c.Flags = flags;
        c.Drag = 0f;
        int a = c.AddParticle(new V3(0.1f, 0.6f, 0.1f), 0.1f, 0.03f);
        int b = c.AddParticle(new V3(10.1f, -0.4f, 0.1f), 0.1f, 0.03f);
        var sheet = c.Sheet(new V3(-0.5f, 1.5f, -0.5f), V3.Right, V3.Forward, 1f, 1f, 6, 6, 0.5f, 0f, 1e-3f, 0.03f);
        c.VelY.Ptr[a] = 6f;
        c.VelY.Ptr[b] = 6f;
        for (int t = 0; t < 120; t++)
        {
            for (int i = 0; i < 2; i++) c.InvMass.Ptr[i] = t < 12 ? 10f : 0f;
            Cloth.Step(ref c, w, Dt, 4);
        }
        Assert.True(Finite(c));
        meshY = c.Position(a).y;
        fieldY = c.Position(b).y;
        restY = c.Position(sheet.At(2, 2)).y;
        c.Dispose();
        w.Dispose();
    }

    [Fact]
    public void OneSidedTrianglesLetParticlesUpThroughTheBack()
    {
        Rise(ClothFlags.None, out float meshTwo, out float fieldTwo, out float restTwo);
        Rise(ClothFlags.OneSided, out float meshOne, out float fieldOne, out float restOne);
        Rise(ClothFlags.OneSided | ClothFlags.Swept, out float meshSwept, out float fieldSwept, out float restSwept);
        Assert.True(meshTwo < 1f && fieldTwo < 0f, $"two-sided {meshTwo} {fieldTwo}");
        Assert.True(meshOne > 1.03f && fieldOne > 0.03f, $"one-sided {meshOne} {fieldOne}");
        Assert.True(meshSwept > 1.03f && fieldSwept > 0.03f, $"one-sided swept {meshSwept} {fieldSwept}");
        Assert.True(MathF.Abs(restTwo - 1.03f) < 0.01f && MathF.Abs(restOne - 1.03f) < 0.01f && MathF.Abs(restSwept - 1.03f) < 0.01f, $"rest {restTwo} {restOne} {restSwept}");
    }

    [Fact]
    public void ColoredBatchesAreIndependentAndCoverEveryLink()
    {
        var c = Cloth.Create(4096, 32768);
        var rope = c.Rope(new V3(0f, 5f, 0f), new V3(3f, 5f, 0f), 31, 1f, 0f);
        c.Sheet(V3.Zero, V3.Right, V3.Forward, 6f, 6f, 64, 64, 4f, 0f, 1e-3f);
        c.AddLink(rope.First, rope.Last, 0f);
        Assert.Equal(0, c.BatchCount);
        int n = c.Color();
        Assert.Equal(n, c.BatchCount);
        Assert.True(n > 10 && n < 32, $"batches {n}");
        int next = 0;
        var seen = new int[c.Length];
        for (int k = 0; k < n; k++)
        {
            var b = c.Batch(k);
            Assert.Equal(next, b.Start);
            Assert.True(b.Count > 0);
            next += b.Count;
            for (int l = b.Start; l < b.Start + b.Count; l++)
            {
                Assert.NotEqual(k + 1, seen[c.Links[l].A]);
                seen[c.Links[l].A] = k + 1;
                Assert.NotEqual(k + 1, seen[c.Links[l].B]);
                seen[c.Links[l].B] = k + 1;
            }
        }
        Assert.Equal(c.Links.Length, next);
        c.AddParticle(V3.Zero, 1f, 0.1f);
        Assert.Equal(0, c.BatchCount);
        Assert.Equal(n, c.Color());
        Assert.Equal(n, c.Recolor());
        c.Dispose();
    }

    static World Scene(out Cloth c, out VolumeSet v)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        V3[] verts = { new V3(-1f, 0f, -1f), new V3(1f, 0f, -1f), new V3(1f, 0f, 1f), new V3(-1f, 0f, 1f) };
        int[] idx = { 0, 2, 1, 0, 3, 2 };
        int mesh = w.Shapes.AddMesh(verts, idx);
        w.AddStatic(mesh, new Pose(Q.Identity, new V3(4f, 1f, 0f)), Filter.Default);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
        for (int k = 0; k < 3; k++) w.AddDynamic(crate, new Pose(M.AxisAngle(V3.Up, k * 0.5f), new V3(-2f + k * 2f, 0.4f, 0f)), 2f, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        int hang = w.AddDynamic(box, new Pose(Q.Identity, new V3(-3f, 2.5f, 3f)), 1f, Filter.Default);
        w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 4f, 3f)), 1.5f, Filter.Default);
        w.UpdateBroadphase();
        c = Cloth.Create();
        c.Flags = ClothFlags.Couple | ClothFlags.Swept | ClothFlags.OneSided;
        c.Sheet(new V3(-3f, 1.6f, -1f), V3.Right, V3.Forward, 6f, 2f, 30, 10, 2f, 0f, 1e-3f, 0.04f);
        c.Sheet(new V3(3.4f, 1.8f, -0.6f), V3.Right, V3.Forward, 1.2f, 1.2f, 8, 8, 0.5f, 0f, 1e-3f, 0.03f);
        var net = c.Sheet(new V3(-1f, 2.5f, 2f), V3.Right, V3.Forward, 2f, 2f, 14, 14, 1f, 0f, 1e-4f, 0.04f);
        c.Pin(net.At(0, 0), c.Position(net.At(0, 0)));
        c.Pin(net.At(13, 0), c.Position(net.At(13, 0)));
        c.Pin(net.At(0, 13), c.Position(net.At(0, 13)));
        c.Pin(net.At(13, 13), c.Position(net.At(13, 13)));
        var rope = c.Rope(new V3(-3f, 4.5f, 3f), new V3(-3f, 2.75f, 3f), 10, 0.3f, 0f);
        c.Pin(rope.First, c.Position(rope.First));
        c.Attach(rope.Last, hang, new V3(0.1f, 0.25f, 0f));
        v = VolumeSet.Create();
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-10f, 0f, 1.5f), new V3(10f, 10f, 10f)), Velocity = new V3(3f, 0f, -1f), Drag = 1f, Filter = Filter.Default });
        return w;
    }

    static void SceneTick(ref Cloth c, ref World w, in VolumeSet v, int ranges)
    {
        Cloth.Step(ref c, w, v, w.FixedDelta, 4, new V3(0.5f, 0f, 0f), ranges);
        c.ApplyPushes(ref w);
        w.Step();
    }

    static void ColoredTick(ref Cloth c, ref World w, in VolumeSet v, int ranges)
    {
        c.Color();
        var job = c.Begin(w, w.FixedDelta, 4, new V3(0.5f, 0f, 0f), v);
        int n = job.Length, chunks = job.Chunks;
        for (int r = 0; r < ranges; r++) ClothKernels.Gather(job, w, chunks * r / ranges, chunks * (r + 1) / ranges);
        c.Couple(ref job, w);
        for (int s = 0; s < job.Substeps; s++)
        {
            job.Fraction = s + 1 == job.Substeps ? 1f : (float)(s + 1) / job.Substeps;
            for (int r = 0; r < ranges; r++) ClothKernels.Integrate(job, n * r / ranges, n * (r + 1) / ranges);
            ClothKernels.Drive(job);
            ClothKernels.SolveColored(job, ranges);
            for (int r = 0; r < ranges; r++) ClothKernels.Collide(job, w, n * r / ranges, n * (r + 1) / ranges);
            ClothKernels.CollideCoupled(job, w);
            for (int r = 0; r < ranges; r++) ClothKernels.Velocities(job, n * r / ranges, n * (r + 1) / ranges);
            ClothKernels.Settle(job);
        }
        c.End(job);
        c.ApplyPushes(ref w);
        w.Step();
    }

    [Fact]
    public void ColoredRangesMatchSerialBits()
    {
        var w1 = Scene(out var c1, out var v1);
        var w4 = Scene(out var c4, out var v4);
        var w3 = Scene(out var c3, out var v3);
        var w5 = Scene(out var c5, out var v5);
        Assert.True(c5.Color() > 0);
        for (int t = 0; t < 150; t++)
        {
            SceneTick(ref c1, ref w1, v1, 1);
            ColoredTick(ref c4, ref w4, v4, 4);
            if (t % 2 == 0) SceneTick(ref c3, ref w3, v3, 3);
            else ColoredTick(ref c3, ref w3, v3, 3);
            SceneTick(ref c5, ref w5, v5, 4);
            Assert.Equal(c1.Digest(), c4.Digest());
            Assert.Equal(c1.Digest(), c3.Digest());
            Assert.Equal(c1.Digest(), c5.Digest());
            Assert.Equal(w1.Digest(), w4.Digest());
            Assert.Equal(w1.Digest(), w3.Digest());
            Assert.Equal(w1.Digest(), w5.Digest());
        }
        Assert.True(c4.BatchCount > 0);
        Assert.True(c5.BatchCount > 0);
        c5.Dispose();
        v5.Dispose();
        w5.Dispose();
        Assert.True(Finite(c1));
        c1.Dispose();
        c4.Dispose();
        c3.Dispose();
        v1.Dispose();
        v4.Dispose();
        v3.Dispose();
        w1.Dispose();
        w4.Dispose();
        w3.Dispose();
    }

    [Fact]
    public void ThreadedColoredSolveMatchesSerialBits()
    {
        var w = Scene(out var a, out var v);
        var b = Cloth.Create();
        for (int t = 0; t < 40; t++) SceneTick(ref a, ref w, v, 1);
        var snap = (byte*)NativeMemory.AlignedAlloc((nuint)a.SnapshotSize, 64);
        a.Capture(snap);
        b.Restore(snap);
        Assert.True(b.Color() > 0);
        var ja = a.Begin(w, Dt, 4, default);
        var jb = b.Begin(w, Dt, 4, default);
        Assert.Equal(1, jb.WeldCount);
        ClothKernels.Integrate(ja, 0, ja.Length);
        ClothKernels.Integrate(jb, 0, jb.Length);
        ClothKernels.Drive(ja);
        ClothKernels.Drive(jb);
        ClothKernels.Solve(ja);
        var job = jb;
        using (var barrier = new Barrier(4))
        {
            var threads = new Thread[4];
            for (int k = 0; k < 4; k++)
            {
                int me = k;
                threads[k] = new Thread(() =>
                {
                    for (int q = 0; q < job.BatchCount; q++)
                    {
                        int s = job.Batches[q].Start, n = job.Batches[q].Count;
                        ClothKernels.SolveLinks(job, s + n * me / 4, s + n * (me + 1) / 4);
                        barrier.SignalAndWait();
                        if (me == 0) ClothKernels.SolveWeldLinks(job, s, s + n);
                        barrier.SignalAndWait();
                    }
                });
                threads[k].Start();
            }
            foreach (var th in threads) th.Join();
        }
        ClothKernels.SolveRest(jb);
        for (int i = 0; i < a.Length; i++)
        {
            Assert.Equal(BitConverter.SingleToInt32Bits(a.PosX[i]), BitConverter.SingleToInt32Bits(b.PosX[i]));
            Assert.Equal(BitConverter.SingleToInt32Bits(a.PosY[i]), BitConverter.SingleToInt32Bits(b.PosY[i]));
            Assert.Equal(BitConverter.SingleToInt32Bits(a.PosZ[i]), BitConverter.SingleToInt32Bits(b.PosZ[i]));
        }
        NativeMemory.AlignedFree(snap);
        a.Dispose();
        b.Dispose();
        v.Dispose();
        w.Dispose();
    }

    static float MeanX(in Cloth c, in ClothRange r)
    {
        float s = 0f;
        for (int i = r.First; i <= r.Last; i++) s += c.Position(i).x;
        return s / r.Count;
    }

    [Fact]
    public void WindVolumesBlowOnlyInside()
    {
        var w = World.Create();
        w.UpdateBroadphase();
        var v = VolumeSet.Create();
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-5f, 0f, -5f), new V3(5f, 10f, 5f)), Velocity = new V3(8f, 0f, 0f), Drag = 1f, Filter = Filter.Default });
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-5f, 0f, -5f), new V3(5f, 10f, 5f)), Velocity = new V3(-80f, 0f, 0f), Drag = 1f, Filter = Filter.Zero });
        var c = Cloth.Create();
        var plain = Cloth.Create();
        var empty = VolumeSet.Create();
        ClothRange inside = default, outside = default;
        for (int k = 0; k < 2; k++)
        {
            ref var cl = ref k == 0 ? ref c : ref plain;
            cl.Drag = 1f;
            inside = cl.Sheet(new V3(0f, 5f, 0f), V3.Forward, V3.Down, 1f, 1f, 8, 8, 0.5f, 0f, 0.01f);
            cl.Pin(inside.At(0, 0), cl.Position(inside.At(0, 0)));
            cl.Pin(inside.At(7, 0), cl.Position(inside.At(7, 0)));
            outside = cl.Sheet(new V3(20f, 5f, 0f), V3.Forward, V3.Down, 1f, 1f, 8, 8, 0.5f, 0f, 0.01f);
            cl.Pin(outside.At(0, 0), cl.Position(outside.At(0, 0)));
            cl.Pin(outside.At(7, 0), cl.Position(outside.At(7, 0)));
        }
        float xi = MeanX(c, inside), xo = MeanX(c, outside);
        for (int t = 0; t < 180; t++)
        {
            Cloth.Step(ref c, w, v, Dt, 4, default, 1);
            Cloth.Step(ref plain, w, empty, Dt, 4, default, 2);
        }
        Assert.True(MeanX(c, inside) - xi > 0.15f, $"inside moved {MeanX(c, inside) - xi}");
        Assert.True(MathF.Abs(MeanX(c, outside) - xo) < 1e-3f, $"outside moved {MeanX(c, outside) - xo}");
        var reference = Cloth.Create();
        reference.Drag = 1f;
        for (int k = 0; k < 2; k++)
        {
            var r = reference.Sheet(new V3(k * 20f, 5f, 0f), V3.Forward, V3.Down, 1f, 1f, 8, 8, 0.5f, 0f, 0.01f);
            reference.Pin(r.At(0, 0), reference.Position(r.At(0, 0)));
            reference.Pin(r.At(7, 0), reference.Position(r.At(7, 0)));
        }
        for (int t = 0; t < 180; t++) Cloth.Step(ref reference, w, Dt, 4, default, 1);
        Assert.Equal(reference.Digest(), plain.Digest());
        var f = Filter.Default;
        Assert.Equal(new V3(9f, 0f, 1f), ClothKernels.SampleWind(v.Wind.Ptr, v.Wind.Length, f, new V3(0f, 1f, 0f), new V3(1f, 0f, 1f)));
        Assert.Equal(new V3(1f, 0f, 1f), ClothKernels.SampleWind(v.Wind.Ptr, v.Wind.Length, f, new V3(9f, 1f, 0f), new V3(1f, 0f, 1f)));
        c.Dispose();
        plain.Dispose();
        reference.Dispose();
        v.Dispose();
        empty.Dispose();
        w.Dispose();
    }

    [Fact]
    public void FlagsAreCapturedAndResimulateBitForBit()
    {
        var w = Scene(out var c, out var v);
        for (int t = 0; t < 30; t++) SceneTick(ref c, ref w, v, 1);
        int size = c.SnapshotSize;
        var cs = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
        var ws = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
        c.Capture(cs);
        w.Capture(ws);
        ulong d0 = c.Digest();
        var digests = new ulong[40];
        for (int t = 0; t < 40; t++)
        {
            SceneTick(ref c, ref w, v, 1);
            digests[t] = c.Digest();
        }
        c.Flags = ClothFlags.None;
        Assert.Equal(size - 64, c.SnapshotSize);
        c.Restore(cs);
        w.Restore(ws);
        Assert.Equal(ClothFlags.Couple | ClothFlags.Swept | ClothFlags.OneSided, c.Flags);
        Assert.Equal(d0, c.Digest());
        for (int t = 0; t < 40; t++)
        {
            SceneTick(ref c, ref w, v, 4);
            Assert.Equal(digests[t], c.Digest());
        }
        var fresh = Cloth.Create(64, 16);
        fresh.Restore(cs);
        Assert.Equal(d0, fresh.Digest());
        Assert.Equal(c.Flags, fresh.Flags);
        fresh.Flags = ClothFlags.None;
        fresh.Capture(cs);
        var plain = Cloth.Create(64, 16);
        plain.Flags = ClothFlags.Swept;
        plain.Restore(cs);
        Assert.Equal(ClothFlags.None, plain.Flags);
        NativeMemory.AlignedFree(cs);
        NativeMemory.AlignedFree(ws);
        fresh.Dispose();
        plain.Dispose();
        c.Dispose();
        v.Dispose();
        w.Dispose();
    }

    [Fact]
    public void WarmCoupledStepAllocatesNothing()
    {
        var w = Scene(out var c, out var v);
        var snap = (byte*)NativeMemory.AlignedAlloc((nuint)c.SnapshotSize, 64);
        for (int t = 0; t < 5; t++)
        {
            SceneTick(ref c, ref w, v, 1);
            SceneTick(ref c, ref w, v, 4);
        }
        c.Capture(snap);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int t = 0; t < 20; t++)
        {
            Cloth.Step(ref c, w, v, w.FixedDelta, 4, new V3(1f, 0f, 0f), 1);
            Cloth.Step(ref c, w, v, w.FixedDelta, 4, new V3(1f, 0f, 0f), 4);
            c.ApplyPushes(ref w);
            w.Pushes.Clear();
            c.Digest();
            c.Recolor();
        }
        c.Restore(snap);
        c.Capture(snap);
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        NativeMemory.AlignedFree(snap);
        c.Dispose();
        v.Dispose();
        w.Dispose();
    }
}
