using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    static class Battlefield
    {
        public static World Create(int boxes, int dynamics)
        {
            var w = World.Create(boxes + dynamics + 64);
            const int n = 65;
            var h = new float[n * n];
            for (int z = 0; z < n; z++)
                for (int x = 0; x < n; x++)
                    h[z * n + x] = 1.5f * M.Sin(x * 0.21f) * M.Cos(z * 0.17f);
            int field = w.Shapes.AddHeightfield(h, n, n, new V3(2f, 1f, 2f));
            w.AddStatic(field, new Pose(Q.Identity, new V3(-64f, 0f, -64f)), new Filter(2u, 0xffffffffu));
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.8f, 1.5f, 0.8f), Q.Identity);
            ulong s = 0xD1B54A32D192ED03ul;
            for (int i = 0; i < boxes; i++)
            {
                var p = new V3(Data.Next(ref s) * 60f, 2f + Data.Next(ref s), Data.Next(ref s) * 60f);
                w.AddStatic(box, new Pose(M.AxisAngle(V3.Up, Data.Next(ref s) * 3f), p), new Filter(1u, 0xffffffffu));
            }
            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            for (int i = 0; i < dynamics; i++)
                w.AddDynamic(crate, new Pose(Q.Identity, new V3(Data.Next(ref s) * 50f, 4f, Data.Next(ref s) * 50f)), 1f, Filter.Default);
            w.UpdateBroadphase();
            return w;
        }

        public static void Bursts(ref Projectiles p, int guns, int pellets, ulong seed)
        {
            ulong s = seed;
            for (int g = 0; g < guns; g++)
            {
                var muzzle = new V3(Data.Next(ref s) * 60f, 1.5f + 2f * (Data.Next(ref s) + 1f), Data.Next(ref s) * 60f);
                var aim = M.Normalize(new V3(Data.Next(ref s), Data.Next(ref s) * 0.2f, Data.Next(ref s)));
                for (int k = 0; k < pellets; k++)
                {
                    var dir = M.Normalize(aim + new V3(Data.Next(ref s), Data.Next(ref s), Data.Next(ref s)) * 0.08f);
                    var d = new ProjectileDesc(muzzle, dir * (80f + 10f * Data.Next(ref s)), new Filter(4u, 0xffffffffu), -1, 60);
                    d.Radius = 0.04f;
                    d.Mass = 0.005f;
                    d.User = (ulong)(g * pellets + k);
                    p.Spawn(d);
                }
            }
        }

        public static void Volley(ref Projectiles p, int count, ulong seed)
        {
            ulong s = seed;
            for (int i = 0; i < count; i++)
            {
                var pos = new V3(Data.Next(ref s) * 60f, 4f + 3f * Data.Next(ref s), Data.Next(ref s) * 60f);
                var vel = new V3(Data.Next(ref s) * 120f, Data.Next(ref s) * 30f, Data.Next(ref s) * 120f);
                var d = new ProjectileDesc(pos, vel, new Filter(4u, 0xffffffffu), -1, 30 + (i % 90));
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
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ProjectileBench
    {
        [Params(10000, 100000)]
        public int N;

        const float Dt = 1f / 60f;

        World w;
        Projectiles p;
        Buf<ProjectileHit> hits;
        Buf<ProjectileHit> impacts;
        byte* snap;
        Projectiles shot;
        byte* shotSnap;
        ProjectileHit* part;
        V3* origins;
        V3* deltas;

        [GlobalSetup]
        public void Setup()
        {
            w = Battlefield.Create(1000, 64);
            p = Projectiles.Create(N);
            Battlefield.Volley(ref p, N, 11);
            hits = new Buf<ProjectileHit>(N * Projectiles.MaxHitsPerTick);
            snap = Data.Alloc<byte>(p.SnapshotSize);
            p.Capture(snap);
            shot = Projectiles.Create(N);
            Battlefield.Bursts(ref shot, N / 25, 25, 5);
            shotSnap = Data.Alloc<byte>(shot.SnapshotSize);
            shot.Capture(shotSnap);
            part = Data.Alloc<ProjectileHit>(N * Projectiles.MaxHitsPerTick);
            impacts = new Buf<ProjectileHit>(1024);
            var q = Projectiles.Create(N);
            Battlefield.Volley(ref q, N, 11);
            for (int t = 0; t < 40; t++)
            {
                q.Step(w, Dt, ref hits);
                for (int i = 0; i < hits.Length && impacts.Length < 1024; i++)
                {
                    var h = hits[i];
                    h.Body = 1001 + (impacts.Length & 63);
                    impacts.Add(h);
                }
            }
            q.Dispose();
            origins = Data.Alloc<V3>(1024);
            deltas = Data.Alloc<V3>(1024);
            ulong s = 7;
            for (int i = 0; i < 1024; i++)
            {
                origins[i] = new V3(Data.Next(ref s) * 60f, 5f + 2f * Data.Next(ref s), Data.Next(ref s) * 60f);
                deltas[i] = new V3(Data.Next(ref s) * 3f, Data.Next(ref s) - 0.5f, Data.Next(ref s) * 3f);
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            p.Dispose();
            shot.Dispose();
            Data.Free(shotSnap);
            hits.Dispose();
            impacts.Dispose();
            Data.Free(snap);
            Data.Free(part);
            Data.Free(origins);
            Data.Free(deltas);
            w.Dispose();
        }

        [Benchmark]
        public void Restore() => p.Restore(snap);

        [Benchmark]
        public int RestoreStep()
        {
            p.Restore(snap);
            p.Step(w, Dt, ref hits);
            return hits.Length;
        }

        [Benchmark]
        public int RestoreStepBursts()
        {
            shot.Restore(shotSnap);
            shot.Step(w, Dt, ref hits);
            return hits.Length;
        }

        [Benchmark]
        public int RestoreStepRanges()
        {
            p.Restore(snap);
            var job = p.Job(w.Gravity, Dt);
            int len = p.Length, n = 0, killed = 0;
            for (int k = 0; k < 4; k++)
            {
                n += ProjectileKernels.StepRange(job, w, len * k / 4, len * (k + 1) / 4, part + n, out int dead);
                killed += dead;
            }
            p.Finish(killed);
            return n;
        }

        [Benchmark]
        public void Capture() => p.Capture(snap);

        [Benchmark]
        public ulong Digest() => p.Digest();

        [Benchmark]
        public int SnapshotSize() => p.SnapshotSize;

        [Benchmark]
        public int ApplyImpacts()
        {
            Projectiles.ApplyImpacts(ref w, impacts, 1f);
            int n = w.Pushes.Length;
            w.Pushes.Clear();
            return n;
        }

        [Benchmark]
        public int Impact()
        {
            int n = 0;
            for (int i = 0; i < impacts.Length; i++)
                if (ProjectileKernels.Impact(w, impacts[i], 1f, out _)) n++;
            return n;
        }

        [Benchmark]
        public int SphereCast()
        {
            int n = 0;
            var f = new Filter(4u, 0xffffffffu);
            for (int i = 0; i < 1024; i++)
                if (ProjectileKernels.SphereCast(w, origins[i], 0.1f, deltas[i], f, -1, out _, out _, out _, out _, out _, out _)) n++;
            return n;
        }

        [Benchmark]
        public float Read()
        {
            float s = 0f;
            int len = p.Length;
            for (int i = 0; i < len; i++)
                if (p.IsAlive(i)) s += p.Position(i).y + p.Velocity(i).x;
            return s + p.Count;
        }

        [Benchmark]
        public ProjectileJob Job() => p.Job(w.Gravity, Dt);
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ProjectileStoreBench
    {
        const int N = 1024;
        Projectiles p;

        [GlobalSetup]
        public void Setup() => p = Projectiles.Create(N);

        [GlobalCleanup]
        public void Cleanup() => p.Dispose();

        [Benchmark]
        public int SpawnKill()
        {
            var v = new V3(100f, 1f, 0f);
            for (int i = 0; i < N; i++) p.Spawn(new ProjectileDesc(new V3(i, 1f, 0f), v, Filter.Default, -1, 60));
            for (int i = N - 1; i >= 0; i--) p.Kill(i);
            return p.Count;
        }

        [Benchmark]
        public int SpawnClear()
        {
            var v = new V3(100f, 1f, 0f);
            for (int i = 0; i < N; i++) p.Spawn(new ProjectileDesc(new V3(i, 1f, 0f), v, Filter.Default, -1, 60));
            p.Clear();
            return p.Length;
        }

        [Benchmark]
        public void CreateDispose()
        {
            var q = Projectiles.Create(N);
            q.Dispose();
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ProjectileIntegrateBench
    {
        [Params(10000, 100000)]
        public int N;

        float* px, py, pz, vx, vy, vz, gf, kl, kq, nx, ny, nz;

        [GlobalSetup]
        public void Setup()
        {
            ulong s = 3;
            px = Fill(ref s, 50f);
            py = Fill(ref s, 50f);
            pz = Fill(ref s, 50f);
            vx = Fill(ref s, 300f);
            vy = Fill(ref s, 300f);
            vz = Fill(ref s, 300f);
            gf = Fill(ref s, 0.5f, 1f);
            kl = Fill(ref s, 0.05f, 0.05f);
            kq = Fill(ref s, 0.001f, 0.001f);
            nx = Fill(ref s, 0f);
            ny = Fill(ref s, 0f);
            nz = Fill(ref s, 0f);
        }

        float* Fill(ref ulong s, float scale, float bias = 0f)
        {
            var f = Data.Alloc<float>(N);
            for (int i = 0; i < N; i++) f[i] = bias + Data.Next(ref s) * scale;
            return f;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(px);
            Data.Free(py);
            Data.Free(pz);
            Data.Free(vx);
            Data.Free(vy);
            Data.Free(vz);
            Data.Free(gf);
            Data.Free(kl);
            Data.Free(kq);
            Data.Free(nx);
            Data.Free(ny);
            Data.Free(nz);
        }

        [Benchmark(Baseline = true)]
        public void Scalar() => ProjectileKernels.IntegrateScalar(px, py, pz, vx, vy, vz, gf, kl, kq, nx, ny, nz, new V3(1f, -9.81f, 0.5f), 1f / 60f, N);

        [Benchmark]
        public void Simd() => ProjectileKernels.Integrate(px, py, pz, vx, vy, vz, gf, kl, kq, nx, ny, nz, new V3(1f, -9.81f, 0.5f), 1f / 60f, N);
    }
}
