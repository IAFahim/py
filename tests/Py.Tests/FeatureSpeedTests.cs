using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class FeatureSpeedTests
{
    const ulong VolumeGolden = 0x14FB5C32D8EC017Dul;
    const ulong VolumeKernelGolden = 0x3299E34EC56175BEul;
    const ulong PileGolden = 0x19D516A672E3CDA2ul;
    const ulong PoseGolden = 0x8FBB860BA1ABB208ul;
    const ulong ProjectileGolden = 0x23526980851BFF3Bul;
    const ulong BurstGolden = 0xCCA9235C0F8D6A74ul;

    static float Rand(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return (s >> 40) * (2f / 16777216f) - 1f;
    }

    static ulong Mix(ulong h, ulong v) => (h ^ v) * 0x100000001B3ul + (h >> 29);

    static World Scene(int count, ref VolumeSet v)
    {
        var w = World.Create(count + 16);
        w.Solver.DisablePersistentContacts = true;
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.6f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.45f);
        int cap = w.Shapes.AddCapsule(new V3(-0.4f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.3f);
        int cyl = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.4f, 0.5f);
        var kids = new ChildShape[] { new ChildShape { Shape = box, Local = new Pose(Q.Identity, new V3(-0.5f, 0f, 0f)) }, new ChildShape { Shape = ball, Local = new Pose(Q.Identity, new V3(0.6f, 0.1f, 0f)) } };
        int comp = w.Shapes.AddCompound(kids);
        ulong s = 0x9E3779B97F4A7C15ul;
        for (int i = 0; i < count; i++)
        {
            float a = Rand(ref s) * 0.5f + 0.5f;
            int k = i % 5;
            int shape = k == 0 ? box : k == 1 ? ball : k == 2 ? cap : k == 3 ? cyl : comp;
            var pos = new V3((i % 24) * 2.2f - 26f, 0.4f + (i / 576) * 1.9f + a, ((i / 24) % 24) * 2.2f - 26f);
            var f = i % 11 == 0 ? new Filter(8u, 0xfffffff7u) : i % 13 == 0 ? new Filter(1u, 0xffffffffu, 3) : Filter.Default;
            int id = w.AddDynamic(shape, new Pose(M.Normalize(M.EulerXyz(new V3(a, a * 2f, -a))), pos), 1f + a, f);
            w.MotionRef(id).Linear = new V3(a - 0.5f, 0.2f - a, 0.5f - a);
            w.MotionRef(id).Angular = new V3(a, -a, a * 0.5f);
            if (i % 17 == 0) w.BodyRef(id).Mode |= Modes.NoGravity;
            if (i % 29 == 0) w.MotionRef(id).GravityFactor = 0.5f;
        }
        v.Water.Add(new WaterVolume { Region = new Aabb(new V3(-27f, -5f, -27f), new V3(2f, 2.5f, 2f)), Up = V3.Up, Surface = 1.6f, Density = 900f, LinearDrag = 0.5f, AngularDrag = 0.5f, Current = new V3(0.3f, 0f, 0f), Filter = Filter.Default });
        v.Water.Add(new WaterVolume { Region = new Aabb(new V3(-10f, -5f, -27f), new V3(27f, 3f, 27f)), Up = M.Normalize(new V3(0.1f, 1f, -0.05f)), Surface = 2.2f, Density = 1100f, LinearDrag = 2f, AngularDrag = 30f, Current = new V3(0f, 0f, -1f), Filter = new Filter(0xffffffffu, 0xfffffff7u) });
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-5f, -5f, -27f), new V3(27f, 6f, 0f)), Velocity = new V3(0f, 0f, 6f), Drag = 0.3f, Filter = Filter.Default });
        v.Wind.Add(new WindVolume { Region = new Aabb(new V3(-27f, 1f, -27f), new V3(27f, 6f, 27f)), Velocity = new V3(-3f, 1f, 0f), Drag = 50f, Filter = new Filter(0xffffffffu, 0xffffffffu, 3) });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Directional, Region = new Aabb(new V3(-27f, -5f, 5f), new V3(0f, 5f, 27f)), Gravity = new V3(0f, -3f, 0f), Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(12f, 0f, 12f), Radius = 9f, Strength = 4f, InnerRadius = 2f, Falloff = Falloff.Linear, Additive = 1, Filter = Filter.Default });
        v.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(-12f, 0f, -14f), Radius = 7f, Strength = 6f, InnerRadius = 1f, Falloff = Falloff.InverseSquare, Filter = Filter.Default });
        return w;
    }

    static ulong Forces(in World w)
    {
        long bytes = (long)w.Bodies.Length * sizeof(float);
        ulong h = PyHash.Of((byte*)w.ForceX.Ptr, bytes);
        h = Mix(h, PyHash.Of((byte*)w.ForceY.Ptr, bytes));
        h = Mix(h, PyHash.Of((byte*)w.ForceZ.Ptr, bytes));
        h = Mix(h, PyHash.Of((byte*)w.TorqueX.Ptr, bytes));
        h = Mix(h, PyHash.Of((byte*)w.TorqueY.Ptr, bytes));
        return Mix(h, PyHash.Of((byte*)w.TorqueZ.Ptr, bytes));
    }

    static void Zero(ref World w)
    {
        int n = w.Bodies.Length;
        new Span<float>(w.ForceX.Ptr, n).Clear();
        new Span<float>(w.ForceY.Ptr, n).Clear();
        new Span<float>(w.ForceZ.Ptr, n).Clear();
        new Span<float>(w.TorqueX.Ptr, n).Clear();
        new Span<float>(w.TorqueY.Ptr, n).Clear();
        new Span<float>(w.TorqueZ.Ptr, n).Clear();
    }

    [Fact]
    public void VolumesKeepTheirBitsOverAMixedScene()
    {
        var v = VolumeSet.Create();
        var w = Scene(1500, ref v);
        try
        {
            ulong h = 0;
            for (int t = 0; t < 90; t++)
            {
                v.WakeSleeping = (byte)(t / 30 == 1 ? 1 : 0);
                v.Apply(ref w);
                h = Mix(h, Forces(w));
                w.Step();
                h = Mix(h, w.Digest());
            }
            Assert.Equal(VolumeGolden, h);
        }
        finally
        {
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void VolumeKernelsKeepTheirBits()
    {
        var v = VolumeSet.Create();
        var w = Scene(1500, ref v);
        int n = w.Bodies.Length;
        int words = (n + 63) >> 6;
        var marks = (ulong*)NativeMemory.Alloc((nuint)(words * 8));
        try
        {
            ulong h = 0;
            for (int t = 0; t < 40; t++)
            {
                v.Apply(ref w);
                w.Step();
                var job = v.Job(w);
                Zero(ref w);
                VolumeKernels.ApplyRange(job, 0, n);
                h = Mix(h, Forces(w));
                Zero(ref w);
                VolumeKernels.ApplyRange(job, n / 3, n);
                VolumeKernels.ApplyRange(job, 7, n / 3);
                VolumeKernels.ApplyRange(job, 0, 7);
                h = Mix(h, Forces(w));
                ulong s = (ulong)(t + 1) * 0x9E3779B97F4A7C15ul;
                for (int i = 0; i < words; i++)
                {
                    s ^= s << 13;
                    s ^= s >> 7;
                    s ^= s << 17;
                    marks[i] = s;
                }
                Zero(ref w);
                VolumeKernels.ApplyMarked(job, marks, words, n);
                h = Mix(h, Forces(w));
            }
            Assert.Equal(VolumeKernelGolden, h);
        }
        finally
        {
            NativeMemory.Free(marks);
            v.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PileWaterWindAndPlanetKeepTheirBits()
    {
        var w = World.Create(2100);
        w.Solver.DisablePersistentContacts = true;
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
        w.AddStatic(g, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x2545F4914F6CDD1Dul;
        for (int i = 0; i < 2000; i++)
        {
            int layer = i / 484, cell = i % 484;
            float j = Rand(ref s) * 0.1f;
            var pos = new V3((cell % 22 - 11f) * 1.2f + j, 0.6f + layer * 1.3f, (cell / 22 - 11f) * 1.2f - j);
            w.AddDynamic(box, new Pose(M.Normalize(M.EulerXyz(new V3(j, j * 3f, -j))), pos), 1f, Filter.Default);
        }
        w.Step();
        var all = new Aabb(new V3(-1e4f), new V3(1e4f));
        var water = VolumeSet.Create();
        water.Water.Add(new WaterVolume { Region = all, Up = V3.Up, Surface = 2.5f, Density = 1000f, LinearDrag = 1f, AngularDrag = 1f, Current = new V3(0.5f, 0f, 0f), Filter = Filter.Default });
        var wind = VolumeSet.Create();
        wind.Wind.Add(new WindVolume { Region = all, Velocity = new V3(8f, 0f, 2f), Drag = 0.4f, Filter = Filter.Default });
        var planet = VolumeSet.Create();
        planet.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(0f, -50f, 0f), Radius = 1000f, InnerRadius = 50f, Strength = 9.81f, Falloff = Falloff.InverseSquare, Filter = Filter.Default });
        try
        {
            ulong h = 0;
            for (int t = 0; t < 30; t++)
            {
                Zero(ref w);
                water.Apply(ref w);
                h = Mix(h, Forces(w));
                Zero(ref w);
                wind.Apply(ref w);
                h = Mix(h, Forces(w));
                Zero(ref w);
                planet.Apply(ref w);
                h = Mix(h, Forces(w));
                water.Apply(ref w);
                wind.Apply(ref w);
                w.Step();
                h = Mix(h, w.Digest());
            }
            Assert.Equal(PileGolden, h);
        }
        finally
        {
            water.Dispose();
            wind.Dispose();
            planet.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void WideAndScalarVolumeKernelsGiveTheSameBits()
    {
        var v = VolumeSet.Create();
        var w = Scene(1500, ref v);
        int n = w.Bodies.Length;
        int words = (n + 63) >> 6;
        var marks = (ulong*)NativeMemory.Alloc((nuint)(words * 8));
        var modes = new uint[n];
        try
        {
            for (int t = 0; t < 30; t++)
            {
                v.WakeSleeping = (byte)(t & 1);
                v.Apply(ref w);
                w.Step();
                var job = v.Job(w);
                for (int i = 0; i < n; i++) modes[i] = w.Bodies[i].Mode;
                Zero(ref w);
                VolumeKernels.Range(job, 0, n, false);
                ulong slow = Forces(w);
                ulong slowModes = ModeHash(w);
                for (int i = 0; i < n; i++) w.BodyRef(i).Mode = modes[i];
                Zero(ref w);
                VolumeKernels.Range(job, 0, n, VolumeKernels.Wide);
                Assert.Equal(slow, Forces(w));
                Assert.Equal(slowModes, ModeHash(w));
                ulong s = (ulong)(t + 5) * 0x9E3779B97F4A7C15ul;
                for (int i = 0; i < words; i++)
                {
                    s ^= s << 13;
                    s ^= s >> 7;
                    s ^= s << 17;
                    marks[i] = s;
                }
                for (int i = 0; i < n; i++) w.BodyRef(i).Mode = modes[i];
                Zero(ref w);
                VolumeKernels.Marked(job, marks, words, n - 3, false);
                slow = Forces(w);
                for (int i = 0; i < n; i++) w.BodyRef(i).Mode = modes[i];
                Zero(ref w);
                VolumeKernels.Marked(job, marks, words, n - 3, VolumeKernels.Wide);
                Assert.Equal(slow, Forces(w));
                for (int i = 0; i < n; i++) w.BodyRef(i).Mode = modes[i];
            }
        }
        finally
        {
            NativeMemory.Free(marks);
            v.Dispose();
            w.Dispose();
        }
    }

    static ulong ModeHash(in World w)
    {
        ulong h = 0;
        for (int i = 0; i < w.Bodies.Length; i++) h = Mix(h, w.Bodies[i].Mode);
        return h;
    }

    internal static void Poses(Pose* a, Pose* b, PoseOffset* o, int n, ulong seed)
    {
        ulong s = seed;
        for (int i = 0; i < n; i++)
        {
            var qa = new Q(Rand(ref s), Rand(ref s), Rand(ref s), Rand(ref s));
            var qb = new Q(Rand(ref s), Rand(ref s), Rand(ref s), Rand(ref s));
            int k = i % 13;
            if (k == 3) qb = new Q(-qa.x, -qa.y, -qa.z, -qa.w);
            if (k == 5) qb = qa;
            if (k == 7) qa = default;
            if (k != 9)
            {
                qa = M.Normalize(qa);
                qb = M.Normalize(qb);
            }
            a[i] = new Pose(qa, new V3(Rand(ref s) * 50f, Rand(ref s) * 50f, Rand(ref s) * 50f));
            b[i] = new Pose(qb, new V3(Rand(ref s) * 50f, Rand(ref s) * 50f, Rand(ref s) * 50f));
            var off = new PoseOffset { Position = new V3(Rand(ref s), Rand(ref s), Rand(ref s)) * 0.3f, Rotation = new V3(Rand(ref s), Rand(ref s), Rand(ref s)) * 0.4f };
            if (k == 1) off.Position = default;
            if (k == 2) off.Rotation = default;
            if (k == 4) off = default;
            if (k == 6) off.Position = new V3(1e-7f, 0f, -1e-7f);
            if (k == 8) off.Rotation = new V3(0f, 1e-8f, 0f);
            if (k == 10) off.Rotation = new V3(0.9f, 0.6f, 0.5f);
            if (k == 11) off.Position = new V3(-0f, 0f, -0f);
            o[i] = off;
        }
    }

    internal static ulong PoseRun(int n, ulong seed)
    {
        var a = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var b = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var d = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var o = (PoseOffset*)NativeMemory.Alloc((nuint)(n * sizeof(PoseOffset)));
        try
        {
            Poses(a, b, o, n, seed);
            ulong h = 0;
            float[] ts = { -1f, 0f, 1e-9f, 0.3f, 0.5f, 0.999f, 1f, 2f, float.NaN };
            foreach (float t in ts)
            {
                PoseInterp.LerpAll(a, b, t, d, n);
                h = Mix(h, PyHash.Of((byte*)d, (long)n * sizeof(Pose)));
            }
            PoseInterp.ApplyAll(a, o, d, n);
            h = Mix(h, PyHash.Of((byte*)d, (long)n * sizeof(Pose)));
            float[] rates = { 0f, 0.1f, 0.25f, 0.9f, 1f };
            foreach (float r in rates)
            {
                for (int rep = 0; rep < 6; rep++) PoseInterp.Decay(o, n, r);
                h = Mix(h, PyHash.Of((byte*)o, (long)n * sizeof(PoseOffset)));
                PoseInterp.ApplyAll(b, o, d, n);
                h = Mix(h, PyHash.Of((byte*)d, (long)n * sizeof(Pose)));
                Poses(a, b, o, n, seed + (ulong)(r * 1000f));
            }
            return h;
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(d);
            NativeMemory.Free(o);
        }
    }

    [Fact]
    public void WideAndScalarPoseInterpGiveTheSameBits()
    {
        const int n = 203;
        var a = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var b = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var d0 = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var d1 = (Pose*)NativeMemory.Alloc((nuint)(n * sizeof(Pose)));
        var o0 = (PoseOffset*)NativeMemory.Alloc((nuint)(n * sizeof(PoseOffset)));
        var o1 = (PoseOffset*)NativeMemory.Alloc((nuint)(n * sizeof(PoseOffset)));
        try
        {
            for (ulong seed = 1; seed < 40; seed++)
            {
                Poses(a, b, o0, n, seed);
                float t = seed % 3 == 0 ? 0.5f : Rand(ref seed) * 0.5f + 0.5f;
                PoseInterp.LerpAll(a, b, t, d0, n);
                PoseInterp.LerpAllScalar(a, b, t, d1, 0, n);
                Same((byte*)d0, (byte*)d1, n * sizeof(Pose));
                PoseInterp.ApplyAll(a, o0, d0, n);
                PoseInterp.ApplyAllScalar(a, o0, d1, 0, n);
                Same((byte*)d0, (byte*)d1, n * sizeof(Pose));
                Buffer.MemoryCopy(o0, o1, n * sizeof(PoseOffset), n * sizeof(PoseOffset));
                float keep = 1f - M.Saturate(0.05f * (seed % 7) + 0.1f);
                for (int rep = 0; rep < 30; rep++)
                {
                    PoseInterp.Decay(o0, n, 1f - keep);
                    PoseInterp.DecayScalar(o1, 0, n, keep);
                }
                Same((byte*)o0, (byte*)o1, n * sizeof(PoseOffset));
                int zeros = 0;
                for (int i = 0; i < n; i++) if (o0[i].IsZero) zeros++;
                Assert.True(zeros > 0);
                Buffer.MemoryCopy(a, d0, n * sizeof(Pose), n * sizeof(Pose));
                PoseInterp.LerpAll(d0, b, t, d0, n);
                PoseInterp.LerpAllScalar(a, b, t, d1, 0, n);
                Same((byte*)d0, (byte*)d1, n * sizeof(Pose));
            }
        }
        finally
        {
            NativeMemory.Free(a);
            NativeMemory.Free(b);
            NativeMemory.Free(d0);
            NativeMemory.Free(d1);
            NativeMemory.Free(o0);
            NativeMemory.Free(o1);
        }
    }

    static void Same(byte* x, byte* y, int bytes)
    {
        for (int i = 0; i < bytes; i += 4) Assert.Equal(*(int*)(y + i), *(int*)(x + i));
    }

    [Fact]
    public void PoseInterpKeepsItsBits()
    {
        ulong h = 0;
        foreach (int n in new[] { 1, 3, 4, 7, 8, 9, 15, 16, 17, 1001 })
            h = Mix(h, PoseRun(n, (ulong)n * 77 + 5));
        Assert.Equal(PoseGolden, h);
    }

    internal static void Bursts(ref Projectiles p, int guns, int pellets, ulong seed)
    {
        ulong s = seed;
        for (int g = 0; g < guns; g++)
        {
            var muzzle = new V3(Rand(ref s) * 60f, 1.5f + 2f * (Rand(ref s) + 1f), Rand(ref s) * 60f);
            var aim = M.Normalize(new V3(Rand(ref s), Rand(ref s) * 0.3f, Rand(ref s)));
            for (int k = 0; k < pellets; k++)
            {
                var dir = M.Normalize(aim + new V3(Rand(ref s), Rand(ref s), Rand(ref s)) * 0.08f);
                var d = new ProjectileDesc(muzzle, dir * (60f + 10f * Rand(ref s)), new Filter(4u, 0xffffffffu), -1, 50 + (k % 30));
                d.Radius = k % 9 == 0 ? 0f : 0.03f + 0.02f * (k % 3);
                d.Restitution = k % 4 == 0 ? 0.5f : 0f;
                d.Bounces = k % 4 == 0 ? 2 : 0;
                d.Mass = 0.005f;
                d.User = (ulong)(g * pellets + k);
                p.Spawn(d);
            }
        }
    }

    [Fact]
    public void BatchedSphereCastsGiveTheStrictBits()
    {
        var w = ProjectileTests.Battlefield(1000);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x77ul;
        for (int i = 0; i < 200; i++) w.AddDynamic(crate, new Pose(Q.Identity, new V3(Rand(ref s) * 50f, 4f + Rand(ref s), Rand(ref s) * 50f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        var a = Projectiles.Create(8000);
        var b = Projectiles.Create(8000);
        Bursts(ref a, 300, 24, 3);
        Bursts(ref b, 300, 24, 3);
        var hits = new Buf<ProjectileHit>(1024);
        var other = (ProjectileHit*)NativeMemory.Alloc((nuint)(16000 * Projectiles.MaxHitsPerTick * sizeof(ProjectileHit)));
        try
        {
            int total = 0;
            for (int t = 0; t < 120; t++)
            {
                if (t % 20 == 19)
                {
                    Bursts(ref a, 40, 24, (ulong)t);
                    Bursts(ref b, 40, 24, (ulong)t);
                }
                a.Step(w, 1f / 60f, ref hits);
                int n = ProjectileKernels.StepRange(b.Job(w.Gravity, 1f / 60f), w, 0, b.Length, other, out int killed, false);
                b.Finish(killed);
                Assert.Equal(n, hits.Length);
                Same((byte*)hits.Ptr, (byte*)other, n * sizeof(ProjectileHit));
                Assert.Equal(b.Digest(), a.Digest());
                total += n;
                if (t % 15 == 14) w.Step();
            }
            Assert.True(total > 2000, $"hits {total}");
        }
        finally
        {
            NativeMemory.Free(other);
            a.Dispose();
            b.Dispose();
            hits.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void ProjectilesKeepTheirBitsOver120Ticks()
    {
        var w = ProjectileTests.Battlefield(1000);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x51ul;
        for (int i = 0; i < 64; i++) w.AddDynamic(crate, new Pose(Q.Identity, new V3(Rand(ref s) * 50f, 4f, Rand(ref s) * 50f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        var p = Projectiles.Create(10000);
        ProjectileTests.Volley(ref p, 10000, 11);
        var hits = new Buf<ProjectileHit>(1024);
        try
        {
            ulong h = 0;
            int total = 0;
            for (int t = 0; t < 120; t++)
            {
                if (t % 30 == 29) ProjectileTests.Volley(ref p, 500, (ulong)(t + 3));
                p.Step(w, 1f / 60f, ref hits);
                total += hits.Length;
                h = Mix(h, p.Digest());
                h = Mix(h, PyHash.Of((byte*)hits.Ptr, (long)hits.Length * sizeof(ProjectileHit)));
                if (t % 40 == 39) w.Step();
            }
            Assert.True(total > 5000, $"hits {total}");
            Assert.Equal(ProjectileGolden, h);
        }
        finally
        {
            p.Dispose();
            hits.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void BurstsKeepTheirBitsOver120Ticks()
    {
        var w = ProjectileTests.Battlefield(1000);
        int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        ulong s = 0x93ul;
        for (int i = 0; i < 128; i++) w.AddDynamic(crate, new Pose(Q.Identity, new V3(Rand(ref s) * 50f, 4f + Rand(ref s), Rand(ref s) * 50f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        var p = Projectiles.Create(10000);
        Bursts(ref p, 400, 25, 17);
        var hits = new Buf<ProjectileHit>(1024);
        try
        {
            ulong h = 0;
            int total = 0;
            for (int t = 0; t < 120; t++)
            {
                if (t % 10 == 9) Bursts(ref p, 30, 25, (ulong)(t + 101));
                p.Step(w, 1f / 60f, ref hits);
                total += hits.Length;
                h = Mix(h, p.Digest());
                h = Mix(h, PyHash.Of((byte*)hits.Ptr, (long)hits.Length * sizeof(ProjectileHit)));
                if (t % 30 == 29) w.Step();
            }
            Assert.True(total > 5000, $"hits {total}");
            Assert.Equal(BurstGolden, h);
        }
        finally
        {
            p.Dispose();
            hits.Dispose();
            w.Dispose();
        }
    }
}
