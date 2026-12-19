using System;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ProjectileTests
{
    const float Dt = 1f / 60f;
    const uint WallBit = 1u;
    const uint GroundBit = 2u;
    const uint ShotBit = 4u;

    static World Range(out int wall, out int ground)
    {
        var w = World.Create();
        int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
        ground = w.AddStatic(g, Pose.Identity, new Filter(GroundBit, 0xffffffffu));
        int b = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 2f, 3f), Q.Identity);
        wall = w.AddStatic(b, new Pose(M.AxisAngle(V3.Up, 0.3f), new V3(20f, 2f, 0.2f)), new Filter(WallBit, 0xffffffffu));
        w.UpdateBroadphase();
        return w;
    }

    static float Rand(ref ulong s)
    {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return (s >> 40) * (2f / 16777216f) - 1f;
    }

    internal static World Battlefield(int boxes)
    {
        var w = World.Create(boxes + 64);
        const int n = 65;
        var h = new float[n * n];
        for (int z = 0; z < n; z++)
            for (int x = 0; x < n; x++)
                h[z * n + x] = 1.5f * M.Sin(x * 0.21f) * M.Cos(z * 0.17f);
        int field = w.Shapes.AddHeightfield(h, n, n, new V3(2f, 1f, 2f));
        w.AddStatic(field, new Pose(Q.Identity, new V3(-64f, 0f, -64f)), new Filter(GroundBit, 0xffffffffu));
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.8f, 1.5f, 0.8f), Q.Identity);
        ulong s = 0xD1B54A32D192ED03ul;
        for (int i = 0; i < boxes; i++)
        {
            var p = new V3(Rand(ref s) * 60f, 2f + Rand(ref s), Rand(ref s) * 60f);
            w.AddStatic(box, new Pose(M.AxisAngle(V3.Up, Rand(ref s) * 3f), p), new Filter(WallBit, 0xffffffffu));
        }
        w.UpdateBroadphase();
        return w;
    }

    internal static void Volley(ref Projectiles p, int count, ulong seed)
    {
        ulong s = seed;
        for (int i = 0; i < count; i++)
        {
            var pos = new V3(Rand(ref s) * 60f, 4f + 3f * Rand(ref s), Rand(ref s) * 60f);
            var vel = new V3(Rand(ref s) * 120f, Rand(ref s) * 30f, Rand(ref s) * 120f);
            var d = new ProjectileDesc(pos, vel, new Filter(ShotBit, 0xffffffffu), -1, 30 + (i % 90));
            d.Radius = i % 5 == 0 ? 0.05f + 0.1f * (i % 3) : 0f;
            d.LinearDrag = (i % 4) * 0.05f;
            d.QuadraticDrag = (i % 3) * 0.002f;
            d.Restitution = i % 7 == 0 ? 0.6f : 0f;
            d.Bounces = i % 7 == 0 ? 3 : 0;
            d.Mass = 0.01f;
            d.User = (ulong)i;
            p.Spawn(d);
        }
    }

    [Fact]
    public void FollowsTheSemiImplicitArc()
    {
        var w = World.Create();
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var p0 = new V3(1f, 50f, -2f);
        var v0 = new V3(30f, 20f, 5f);
        int id = p.Spawn(new ProjectileDesc(p0, v0, Filter.Default));
        var g = w.Gravity;
        for (int n = 1; n <= 240; n++)
        {
            p.Step(w, Dt, ref hits);
            Assert.Equal(0, hits.Length);
            var at = p.Position(id);
            float k = n * (n + 1) * 0.5f * Dt * Dt;
            var discrete = p0 + v0 * (n * Dt) + g * k;
            Assert.True(M.Length(at - discrete) < 2e-3f, $"tick {n}: {at.x} {at.y} {at.z} vs {discrete.x} {discrete.y} {discrete.z}");
            float t = n * Dt;
            var analytic = p0 + v0 * t + g * (0.5f * t * t);
            Assert.True(M.Length(at - analytic) <= 0.5f * 9.81f * Dt * t + 2e-3f);
            var vel = p.Velocity(id);
            Assert.True(MathF.Abs(vel.y - (v0.y + g.y * t)) < 1e-3f);
            Assert.Equal(v0.x, vel.x);
        }
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void DragSlowsIt()
    {
        var w = World.Create();
        w.Gravity = default;
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var v0 = new V3(100f, 0f, 0f);
        int free = p.Spawn(new ProjectileDesc(new V3(0f, 10f, 0f), v0, Filter.Default));
        var dl = new ProjectileDesc(new V3(0f, 10f, 1f), v0, Filter.Default) { LinearDrag = 0.5f };
        int linear = p.Spawn(dl);
        var dq = new ProjectileDesc(new V3(0f, 10f, 2f), v0, Filter.Default) { QuadraticDrag = 0.01f };
        int quad = p.Spawn(dq);
        float expect = 100f;
        for (int n = 0; n < 120; n++)
        {
            float before = p.Velocity(quad).x;
            p.Step(w, Dt, ref hits);
            expect /= 1f + Dt * 0.5f;
            Assert.True(MathF.Abs(p.Velocity(linear).x - expect) < 1e-3f * expect);
            float after = p.Velocity(quad).x;
            Assert.True(after < before);
            Assert.True(after > 0f);
        }
        Assert.Equal(100f, p.Velocity(free).x);
        Assert.True(p.Position(linear).x < p.Position(free).x);
        Assert.True(p.Position(quad).x < p.Position(free).x);
        float vq = p.Velocity(quad).x;
        Assert.True(MathF.Abs(1f / vq - (1f / 100f + 0.01f * 2f)) < 1e-5f);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void HitsTheBoxWhereCastRayDoes()
    {
        var w = Range(out int wall, out _);
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var start = new V3(18f, 2.3f, 0.4f);
        var vel = new V3(240f, 6f, -12f);
        var d = new ProjectileDesc(start, vel, new Filter(ShotBit, 0xffffffffu)) { GravityFactor = 0f, Mass = 0.02f, User = 77 };
        int id = p.Spawn(d);
        p.Step(w, Dt, ref hits);
        Assert.Equal(1, hits.Length);
        var h = hits[0];
        Assert.True(w.CastRay(new RayInput(start, start + vel * Dt, new Filter(ShotBit, 0xffffffffu)), out var r));
        Assert.Equal(wall, h.Body);
        Assert.Equal(r.Body, h.Body);
        Assert.Equal(r.Fraction, h.Fraction);
        Assert.Equal(r.Position, h.Position);
        Assert.Equal(r.Normal, h.Normal);
        Assert.Equal(r.SubKey, h.SubKey);
        Assert.Equal(id, h.Projectile);
        Assert.Equal(77ul, h.User);
        Assert.Equal(0.02f, h.Mass);
        Assert.Equal(vel, h.Velocity);
        Assert.Equal(1, h.Killed);
        Assert.True(h.Fraction > 0f && h.Fraction < 1f);
        Assert.False(p.IsAlive(id));
        Assert.Equal(0, p.Count);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void SphereHitsWhereCastShapeDoes()
    {
        var w = Range(out int wall, out _);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.25f);
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var start = new V3(17.5f, 1.1f, -1.3f);
        var vel = new V3(200f, 3f, 20f);
        var d = new ProjectileDesc(start, vel, new Filter(ShotBit, 0xffffffffu)) { GravityFactor = 0f, Radius = 0.25f };
        p.Spawn(d);
        p.Step(w, Dt, ref hits);
        Assert.Equal(1, hits.Length);
        Assert.True(w.CastShape(new CastInput(ball, new Pose(Q.Identity, start), start + vel * Dt - start, new Filter(ShotBit, 0xffffffffu)), out var c));
        var h = hits[0];
        Assert.Equal(wall, h.Body);
        Assert.Equal(c.Body, h.Body);
        Assert.Equal(c.Fraction, h.Fraction);
        Assert.Equal(c.Position, h.Position);
        Assert.Equal(c.Normal, h.Normal);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void IgnoresTheShooterAndHonoursFilters()
    {
        var w = Range(out int wall, out _);
        int capsule = w.Shapes.AddCapsule(new V3(0f, -0.6f, 0f), new V3(0f, 0.6f, 0f), 0.4f);
        int shooter = w.AddKinematic(capsule, new Pose(Q.Identity, new V3(17.9f, 2f, 0f)), new Filter(8u, 0xffffffffu));
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var start = new V3(17f, 2f, 0f);
        var vel = new V3(300f, 0f, 0f);
        p.Spawn(new ProjectileDesc(start, vel, new Filter(ShotBit, 0xffffffffu), shooter) { GravityFactor = 0f });
        p.Spawn(new ProjectileDesc(start, vel, new Filter(ShotBit, 0xffffffffu)) { GravityFactor = 0f });
        p.Spawn(new ProjectileDesc(start, vel, new Filter(ShotBit, ~(WallBit | 8u))) { GravityFactor = 0f });
        p.Spawn(new ProjectileDesc(start, vel, new Filter(ShotBit, ~WallBit), shooter) { GravityFactor = 0f, Radius = 0.1f });
        p.Step(w, Dt, ref hits);
        Assert.Equal(2, hits.Length);
        Assert.Equal(0, hits[0].Projectile);
        Assert.Equal(wall, hits[0].Body);
        Assert.Equal(1, hits[1].Projectile);
        Assert.Equal(shooter, hits[1].Body);
        Assert.True(p.IsAlive(2));
        Assert.True(p.IsAlive(3));
        Assert.True(p.Position(2).x > 21.5f);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void RicochetsOffTheGround()
    {
        var w = Range(out _, out int ground);
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        var d = new ProjectileDesc(new V3(-40f, 1f, 5f), new V3(20f, -30f, 0f), new Filter(ShotBit, ~WallBit)) { Restitution = 0.5f, Bounces = 2 };
        int id = p.Spawn(d);
        int bounces = 0;
        for (int t = 0; t < 600 && p.IsAlive(id); t++)
        {
            p.Step(w, Dt, ref hits);
            for (int i = 0; i < hits.Length; i++)
            {
                var h = hits[i];
                Assert.Equal(ground, h.Body);
                Assert.True(h.Normal.y > 0.99f);
                Assert.True(MathF.Abs(h.Position.y) < 1e-3f);
                if (h.Killed != 0) continue;
                bounces++;
                var v = p.Velocity(id);
                Assert.True(v.y > 0f);
                Assert.True(MathF.Abs(v.y + 0.5f * h.Velocity.y) < 1e-3f * MathF.Abs(h.Velocity.y) + 1e-4f);
                Assert.Equal(h.Velocity.x, v.x);
                Assert.True(p.Position(id).y > 0f);
            }
        }
        Assert.Equal(2, bounces);
        Assert.False(p.IsAlive(id));
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ExpiresAndReusesTheLowestSlot()
    {
        var w = World.Create();
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        for (int i = 0; i < 4; i++) p.Spawn(new ProjectileDesc(new V3(i, 100f, 0f), new V3(1f, 0f, 0f), Filter.Default, -1, i == 1 ? 3 : 0));
        p.Kill(2);
        p.Kill(0);
        Assert.Equal(2, p.Count);
        Assert.Equal(0, p.Spawn(new ProjectileDesc(V3.Zero, V3.Zero, Filter.Default, -1, 0)));
        Assert.Equal(2, p.Spawn(new ProjectileDesc(V3.Zero, V3.Zero, Filter.Default, -1, 0)));
        p.Step(w, Dt, ref hits);
        p.Step(w, Dt, ref hits);
        Assert.True(p.IsAlive(1));
        p.Step(w, Dt, ref hits);
        Assert.False(p.IsAlive(1));
        Assert.Equal(3, p.Count);
        p.Kill(3);
        p.Step(w, Dt, ref hits);
        Assert.Equal(4, p.Length);
        Assert.Equal(1, p.Spawn(new ProjectileDesc(V3.Zero, V3.Zero, Filter.Default)));
        p.Kill(0);
        p.Kill(1);
        p.Kill(2);
        p.Spawn(new ProjectileDesc(V3.Zero, V3.Zero, Filter.Default, -1, 1));
        p.Step(w, Dt, ref hits);
        Assert.Equal(0, p.Length);
        Assert.Equal(0, p.Count);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void ImpactsPushDynamicBodies()
    {
        var w = World.Create();
        w.Gravity = default;
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        int target = w.AddDynamic(box, new Pose(Q.Identity, new V3(5f, 0.3f, 0f)), 2f, Filter.Default);
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        p.Spawn(new ProjectileDesc(new V3(4f, 0.3f, 0f), new V3(400f, 0f, 0f), Filter.Default) { GravityFactor = 0f, Mass = 0.05f });
        p.Step(w, Dt, ref hits);
        Assert.Equal(1, hits.Length);
        Projectiles.ApplyImpacts(ref w, hits, 1f);
        Assert.Equal(1, w.Pushes.Length);
        w.Step();
        var v = w.MotionRef(target).Linear;
        Assert.True(MathF.Abs(v.x - 400f / (1f / 0.05f + 1f / 2f) / 2f) < 1e-2f);
        Assert.True(v.x < 400f * 0.05f / 2f);
        Assert.True(MathF.Abs(v.y) < 1e-4f);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void HeavyShotIntoLightBodyCreatesNoEnergy()
    {
        var w = World.Create();
        w.Gravity = default;
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.02f, 0.02f, 0.06f), Q.Identity);
        int target = w.AddDynamic(box, new Pose(Q.Identity, new V3(5f, 0.31f, 0f)), 0.05f, Filter.Default);
        int slab = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        int heavy = w.AddDynamic(slab, new Pose(Q.Identity, new V3(5f, 3.3f, 0f)), 200f, Filter.Default);
        w.UpdateBroadphase();
        var p = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        p.Spawn(new ProjectileDesc(new V3(4f, 0.3f, 0f), new V3(60f, 0f, 0f), Filter.Default) { GravityFactor = 0f, Mass = 0.2f });
        p.Spawn(new ProjectileDesc(new V3(4f, 3.3f, 0f), new V3(60f, 0f, 0f), Filter.Default) { GravityFactor = 0f, Mass = 0.2f });
        p.Step(w, Dt, ref hits);
        Assert.Equal(2, hits.Length);
        Projectiles.ApplyImpacts(ref w, hits, 1f);
        w.Step();
        ref var m = ref w.MotionRef(target);
        float shot = 0.5f * 0.2f * 60f * 60f;
        float lin = 0.5f * 0.05f * M.Dot(m.Linear, m.Linear);
        float rot = 0.5f * (m.Angular.x * m.Angular.x / m.InvInertia.x + m.Angular.y * m.Angular.y / m.InvInertia.y + m.Angular.z * m.Angular.z / m.InvInertia.z);
        Assert.True(lin + rot <= shot, $"target energy {lin + rot} J from a {shot} J shot");
        Assert.True(m.Linear.x <= 60f && m.Linear.x > 30f, $"target speed {m.Linear.x}");
        var vh = w.MotionRef(heavy).Linear;
        Assert.True(MathF.Abs(vh.x - 0.2f * 60f / 200f) < 1e-4f, $"heavy {vh.x}");
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    static void Compare(in Buf<ProjectileHit> a, ProjectileHit* b, int count)
    {
        Assert.Equal(a.Length, count);
        Assert.True(new ReadOnlySpan<byte>(a.Ptr, count * sizeof(ProjectileHit)).SequenceEqual(new ReadOnlySpan<byte>(b, count * sizeof(ProjectileHit))));
    }

    [Fact]
    public void RangeSplitGivesIdenticalBits()
    {
        var w = Battlefield(1000);
        var a = Projectiles.Create(10000);
        var b = Projectiles.Create(10000);
        Volley(ref a, 10000, 11);
        Volley(ref b, 10000, 11);
        var hits = new Buf<ProjectileHit>(1024);
        var parts = new ProjectileHit*[4];
        for (int k = 0; k < 4; k++) parts[k] = (ProjectileHit*)NativeMemory.Alloc((nuint)(10000 * Projectiles.MaxHitsPerTick * sizeof(ProjectileHit)));
        var all = (ProjectileHit*)NativeMemory.Alloc((nuint)(10000 * Projectiles.MaxHitsPerTick * sizeof(ProjectileHit)));
        var counts = new int[4];
        var kills = new int[4];
        int total = 0, bounced = 0;
        for (int t = 0; t < 120; t++)
        {
            if (t % 30 == 29)
            {
                Volley(ref a, 500, (ulong)(t + 3));
                Volley(ref b, 500, (ulong)(t + 3));
            }
            a.Step(w, Dt, ref hits);
            var job = b.Job(w.Gravity, Dt);
            int len = b.Length;
            var threads = new Thread[4];
            for (int k = 0; k < 4; k++)
            {
                int kk = k;
                threads[k] = new Thread(() =>
                {
                    int s0 = len * kk / 4, s1 = len * (kk + 1) / 4;
                    counts[kk] = ProjectileKernels.StepRange(job, w, s0, s1, parts[kk], out kills[kk]);
                });
                threads[k].Start();
            }
            foreach (var th in threads) th.Join();
            int n = 0, killed = 0;
            for (int k = 0; k < 4; k++)
            {
                Buffer.MemoryCopy(parts[k], all + n, (long)counts[k] * sizeof(ProjectileHit), (long)counts[k] * sizeof(ProjectileHit));
                n += counts[k];
                killed += kills[k];
            }
            b.Finish(killed);
            Compare(hits, all, n);
            Assert.Equal(a.Digest(), b.Digest());
            Assert.Equal(a.Count, b.Count);
            for (int i = 1; i < hits.Length; i++) Assert.True(hits[i - 1].Projectile <= hits[i].Projectile);
            total += hits.Length;
            for (int i = 0; i < hits.Length; i++)
                if (hits[i].Killed == 0) bounced++;
        }
        Assert.True(total > 5000, $"hits {total}");
        Assert.True(bounced > 50, $"bounces {bounced}");
        Assert.True(a.Count < 11000);
        for (int k = 0; k < 4; k++) NativeMemory.Free(parts[k]);
        NativeMemory.Free(all);
        a.Dispose();
        b.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void SimdIntegrateMatchesScalarBits()
    {
        const int n = 1003;
        var f = new float[12][];
        var g = new float[12][];
        ulong s = 99;
        for (int k = 0; k < 12; k++)
        {
            f[k] = new float[n];
            g[k] = new float[n];
            for (int i = 0; i < n; i++) f[k][i] = g[k][i] = k switch
            {
                < 3 => Rand(ref s) * 500f,
                < 6 => Rand(ref s) * 900f,
                6 => i % 11 == 0 ? 0f : 1f + Rand(ref s),
                7 => i % 3 == 0 ? 0f : MathF.Abs(Rand(ref s)),
                8 => i % 2 == 0 ? 0f : MathF.Abs(Rand(ref s)) * 0.01f,
                _ => 0f
            };
        }
        fixed (float* a0 = f[0], a1 = f[1], a2 = f[2], a3 = f[3], a4 = f[4], a5 = f[5], a6 = f[6], a7 = f[7], a8 = f[8], a9 = f[9], a10 = f[10], a11 = f[11])
        fixed (float* b0 = g[0], b1 = g[1], b2 = g[2], b3 = g[3], b4 = g[4], b5 = g[5], b6 = g[6], b7 = g[7], b8 = g[8], b9 = g[9], b10 = g[10], b11 = g[11])
        {
            var gv = new V3(0.3f, -9.81f, 0.1f);
            for (int rep = 0; rep < 5; rep++)
            {
                ProjectileKernels.Integrate(a0, a1, a2, a3, a4, a5, a6, a7, a8, a9, a10, a11, gv, Dt, n);
                ProjectileKernels.IntegrateScalar(b0, b1, b2, b3, b4, b5, b6, b7, b8, b9, b10, b11, gv, Dt, n);
                for (int i = 0; i < n; i++)
                {
                    a0[i] = a9[i];
                    a1[i] = a10[i];
                    a2[i] = a11[i];
                    b0[i] = b9[i];
                    b1[i] = b10[i];
                    b2[i] = b11[i];
                }
            }
        }
        for (int k = 0; k < 12; k++)
            for (int i = 0; i < n; i++) Assert.Equal(BitConverter.SingleToInt32Bits(g[k][i]), BitConverter.SingleToInt32Bits(f[k][i]));
    }

    [Fact]
    public void CaptureRestoreResimulatesIdentically()
    {
        var w = Battlefield(300);
        var p = Projectiles.Create();
        Volley(ref p, 3000, 5);
        var hits = new Buf<ProjectileHit>(1024);
        for (int t = 0; t < 20; t++) p.Step(w, Dt, ref hits);
        int size = p.SnapshotSize;
        var snap = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
        p.Capture(snap);
        ulong at = p.Digest();
        var digests = new ulong[40];
        var hitDigests = new ulong[40];
        for (int t = 0; t < 40; t++)
        {
            if (t == 10) Volley(ref p, 200, 9);
            p.Step(w, Dt, ref hits);
            digests[t] = p.Digest();
            hitDigests[t] = PyHash.Of((byte*)hits.Ptr, (long)hits.Length * sizeof(ProjectileHit));
        }
        Assert.NotEqual(at, digests[39]);
        p.Restore(snap);
        Assert.Equal(at, p.Digest());
        var q = Projectiles.Create(64);
        q.Restore(snap);
        Assert.Equal(at, q.Digest());
        var snap2 = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
        q.Capture(snap2);
        Assert.True(new ReadOnlySpan<byte>(snap, size).SequenceEqual(new ReadOnlySpan<byte>(snap2, size)));
        for (int t = 0; t < 40; t++)
        {
            if (t == 10)
            {
                Volley(ref p, 200, 9);
                Volley(ref q, 200, 9);
            }
            p.Step(w, Dt, ref hits);
            Assert.Equal(digests[t], p.Digest());
            Assert.Equal(hitDigests[t], PyHash.Of((byte*)hits.Ptr, (long)hits.Length * sizeof(ProjectileHit)));
            q.Step(w, Dt, ref hits);
            Assert.Equal(digests[t], q.Digest());
            Assert.Equal(hitDigests[t], PyHash.Of((byte*)hits.Ptr, (long)hits.Length * sizeof(ProjectileHit)));
        }
        NativeMemory.AlignedFree(snap);
        NativeMemory.AlignedFree(snap2);
        p.Dispose();
        q.Dispose();
        hits.Dispose();
        w.Dispose();
    }

    [Fact]
    public void WarmStepAllocatesNothing()
    {
        var w = Battlefield(200);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        for (int i = 0; i < 20; i++) w.AddDynamic(box, new Pose(Q.Identity, new V3(i * 3f - 30f, 6f, 0f)), 1f, Filter.Default);
        w.UpdateBroadphase();
        var p = Projectiles.Create(4096);
        var hits = new Buf<ProjectileHit>(4096 * Projectiles.MaxHitsPerTick);
        Volley(ref p, 2000, 3);
        var snap = (byte*)NativeMemory.AlignedAlloc((nuint)(p.SnapshotSize + 4096 * 128), 64);
        for (int t = 0; t < 5; t++)
        {
            p.Step(w, Dt, ref hits);
            Projectiles.ApplyImpacts(ref w, hits, 1f);
            w.Step();
        }
        p.Capture(snap);
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int t = 0; t < 20; t++)
        {
            p.Step(w, Dt, ref hits);
            Projectiles.ApplyImpacts(ref w, hits, 1f);
            w.Pushes.Clear();
            p.Digest();
        }
        p.Restore(snap);
        p.Capture(snap);
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        NativeMemory.AlignedFree(snap);
        p.Dispose();
        hits.Dispose();
        w.Dispose();
    }
}
