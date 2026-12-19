using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class LagCompBench
    {
        const int Players = 64;
        const int Rays = 1000;
        const int Casts = 256;
        const int History = 64;

        World w;
        PoseHistory h;
        PoseHistory scratch;
        RayInput* rays;
        RayHit* hits;
        CastInput* casts;
        RayHit* rayScratch;
        CastHit* castScratch;
        float* frameBounds;
        HitboxPose* framePoses;
        int[] ids = new int[Players];
        byte* pastSnap;
        byte* nowSnap;
        long past;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(Players + 16);
            w.Gravity = default;
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
            w.AddStatic(g, Pose.Identity, new Filter(1u, 0xffffffffu));
            int capsule = w.Shapes.AddCapsule(new V3(0f, -0.6f, 0f), new V3(0f, 0.6f, 0f), 0.4f);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.1f);
            h = PoseHistory.Create(History, Players);
            scratch = PoseHistory.Create(History, Players);
            for (int i = 0; i < Players; i++)
            {
                var pos = new V3((i % 8 - 3.5f) * 4f, 1f, (i / 8 - 3.5f) * 4f);
                ids[i] = w.AddKinematic(capsule, new Pose(Q.Identity, pos), new Filter(2u, 0xffffffffu));
                h.Track(ids[i]);
            }
            w.UpdateBroadphase();
            h.Record(w);
            for (int t = 1; t <= History; t++)
            {
                for (int i = 0; i < Players; i++)
                {
                    ref var m = ref w.MotionRef(ids[i]);
                    float ph = 0.03f * t + i;
                    m.Linear = new V3(3f * M.Cos(ph), 0f, 3f * M.Sin(ph));
                    m.Angular = new V3(0f, 1.5f, 0f);
                }
                w.Step();
                h.Record(w);
                if (t == History / 2)
                {
                    pastSnap = Data.Alloc<byte>(w.SnapshotSize + 64);
                    w.Capture(pastSnap);
                }
            }
            past = w.Tick - History / 2;
            nowSnap = Data.Alloc<byte>(w.SnapshotSize + 64);
            w.Capture(nowSnap);
            rays = Data.Alloc<RayInput>(Rays);
            hits = Data.Alloc<RayHit>(Rays);
            casts = Data.Alloc<CastInput>(Casts);
            rayScratch = Data.Alloc<RayHit>(Players);
            castScratch = Data.Alloc<CastHit>(Players);
            frameBounds = Data.Alloc<float>(6 * Players);
            framePoses = Data.Alloc<HitboxPose>(Players);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < Rays; i++)
            {
                h.TryGetPose(past, ids[i % Players], out var p);
                var dir = M.Normalize(Data.Vector(ref s, 1f) + new V3(0f, 0f, 0.01f));
                var aim = p.pos + Data.Vector(ref s, 0.6f);
                rays[i] = new RayInput(aim - dir * 30f, aim + dir * 30f, new Filter(0xffffffffu, 2u));
                if (i < Casts) casts[i] = new CastInput(ball, new Pose(Q.Identity, rays[i].Start), rays[i].End - rays[i].Start, rays[i].Filter);
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            h.Dispose();
            scratch.Dispose();
            w.Dispose();
            Data.Free(rays);
            Data.Free(hits);
            Data.Free(casts);
            Data.Free(rayScratch);
            Data.Free(castScratch);
            Data.Free(frameBounds);
            Data.Free(framePoses);
            Data.Free(pastSnap);
            Data.Free(nowSnap);
        }

        [Benchmark]
        public void Record() => h.Record(w);

        [Benchmark]
        public int Gather()
        {
            return Hitboxes.Gather(w.Bodies.Ptr, w.Bodies.Length, w.Shapes.Shapes.Ptr, h.Tracked.Ptr, h.Tracked.Length, frameBounds, h.Stride, framePoses);
        }

        [Benchmark]
        public int Blend()
        {
            long a = (past % History) * Players, b = ((past + 1) % History) * Players;
            return Hitboxes.Blend(w.Shapes.Shapes.Ptr, h.Stride, h.Bounds.Ptr + a * 6, h.Poses.Ptr + a, Players, h.Poses.Ptr + b, Players, 0.5f, frameBounds, framePoses);
        }

        [Benchmark]
        public float TryGetPose()
        {
            float sum = 0f;
            for (int i = 0; i < Players; i++)
                if (h.TryGetPose(past, ids[i], out var p)) sum += p.pos.x;
            return sum;
        }

        [Benchmark]
        public float TryGetPoseInterpolated()
        {
            float sum = 0f;
            for (int i = 0; i < Players; i++)
                if (h.TryGetPose(past, 0.5f, ids[i], out var p)) sum += p.pos.x;
            return sum;
        }

        [Benchmark]
        public int HasTick()
        {
            int n = 0;
            for (long t = past - 40; t < past + 40; t++) n += (h.HasTick(t) ? 1 : 0) + (h.CanQuery(t, 0.5f) ? 1 : 0);
            return n + h.TrackedCount + (h.IsCreated ? 1 : 0);
        }

        [Benchmark]
        public bool Track()
        {
            bool r = h.Untrack(ids[17]);
            r &= h.Track(ids[17]);
            return r & h.IsTracked(ids[40]);
        }

        [Benchmark]
        public void CreateClearDispose()
        {
            var x = PoseHistory.Create(History, Players);
            x.Clear();
            x.Dispose();
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int CastRayClosest()
        {
            int n = 0;
            for (int i = 0; i < Rays; i++)
                if (h.CastRay(w, past, 0f, rays[i], out _)) n++;
            return n;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int CastRayClosestInterpolated()
        {
            int n = 0;
            for (int i = 0; i < Rays; i++)
                if (h.CastRay(w, past, 0.5f, rays[i], out _)) n++;
            return n;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int CastRayAny()
        {
            int n = 0;
            for (int i = 0; i < Rays; i++)
            {
                var c = new AnyCollector<RayHit>(1f);
                if (h.CastRay(w, past, 0f, rays[i], ref c)) n++;
            }
            return n;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int CastRays() => h.CastRays(w, past, 0f, rays, hits, Rays);

        [Benchmark(OperationsPerInvoke = Rays)]
        public int CastRaysInterpolated() => h.CastRays(w, past, 0.5f, rays, hits, Rays);

        [Benchmark(OperationsPerInvoke = Rays)]
        public int KernelCastRays()
        {
            long a = (past % History) * Players;
            return Hitboxes.CastRays(w.Shapes, h.Bounds.Ptr + a * 6, h.Stride, h.Poses.Ptr + a, Players, rays, hits, Rays);
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int KernelCastRay()
        {
            long a = (past % History) * Players;
            int n = 0;
            for (int i = 0; i < Rays; i++)
            {
                var c = new ClosestCollector<RayHit>(1f);
                if (Hitboxes.CastRay(w.Shapes, h.Bounds.Ptr + a * 6, h.Stride, h.Poses.Ptr + a, Players, rays[i], rayScratch, ref c)) n++;
            }
            return n;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public ulong RayMask()
        {
            long a = (past % History) * Players * 6;
            ulong m = 0;
            for (int i = 0; i < Rays; i++)
            {
                var d = rays[i].End - rays[i].Start;
                var inv = new V3(1f / d.x, 1f / d.y, 1f / d.z);
                m ^= Hitboxes.RayMask(h.Bounds.Ptr + a, h.Stride, 0, Players, default, rays[i].Start, rays[i].Start, inv, 1f);
            }
            return m;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public ulong RayMaskScalar()
        {
            long a = (past % History) * Players * 6;
            ulong m = 0;
            for (int i = 0; i < Rays; i++)
            {
                var d = rays[i].End - rays[i].Start;
                var inv = new V3(1f / d.x, 1f / d.y, 1f / d.z);
                m ^= Hitboxes.RayMaskScalar(h.Bounds.Ptr + a, h.Stride, 0, Players, default, rays[i].Start, rays[i].Start, inv, 1f);
            }
            return m + (ulong)Hitboxes.Stride(Players);
        }

        [Benchmark(OperationsPerInvoke = Casts)]
        public int CastShape()
        {
            int n = 0;
            for (int i = 0; i < Casts; i++)
            {
                var c = new ClosestCollector<CastHit>(1f);
                if (h.CastShape(w, past, 0f, casts[i], ref c)) n++;
            }
            return n;
        }

        [Benchmark(OperationsPerInvoke = Casts)]
        public int KernelCastShape()
        {
            long a = (past % History) * Players;
            int n = 0;
            for (int i = 0; i < Casts; i++)
            {
                var c = new ClosestCollector<CastHit>(1f);
                if (Hitboxes.CastShape(w.Shapes, h.Bounds.Ptr + a * 6, h.Stride, h.Poses.Ptr + a, Players, casts[i], castScratch, ref c)) n++;
            }
            return n;
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public int RestoreSnapshotAndCastBaseline()
        {
            w.Restore(pastSnap);
            int n = 0;
            for (int i = 0; i < Rays; i++)
                if (w.CastRay(rays[i], out _)) n++;
            w.Restore(nowSnap);
            return n;
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class PoseInterpBench
    {
        const int N = Data.N;
        Pose* a, b, dst;
        PoseOffset* offsets;

        [GlobalSetup]
        public void Setup()
        {
            a = Data.Poses(0x9E3779B97F4A7C15ul, 10f);
            b = Data.Poses(0x2545F4914F6CDD1Dul, 10f);
            dst = Data.Alloc<Pose>(N);
            offsets = Data.Alloc<PoseOffset>(N);
            for (int i = 0; i < N; i++) offsets[i] = PoseInterp.Correct(a[i], b[i]);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(a);
            Data.Free(b);
            Data.Free(dst);
            Data.Free(offsets);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Nlerp()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += PoseInterp.Nlerp(a[i].rot, b[i].rot, 0.3f).w;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Lerp()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += PoseInterp.Lerp(a[i], b[i], 0.3f).rot.w;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Slerp()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += PoseInterp.Slerp(a[i], b[i], 0.3f).rot.w;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public void LerpAll() => PoseInterp.LerpAll(a, b, 0.3f, dst, N);

        [Benchmark(OperationsPerInvoke = N)]
        public float Correct()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += PoseInterp.Correct(a[i], b[i]).Rotation.x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public void Decay()
        {
            PoseInterp.Decay(offsets, N, 0f);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Apply()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += PoseInterp.Apply(a[i], offsets[i]).rot.w;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public void ApplyAll() => PoseInterp.ApplyAll(a, offsets, dst, N);

        [Benchmark(OperationsPerInvoke = N)]
        public float Offset()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += (offsets[i].IsZero ? 1f : 0f) + offsets[i].Quaternion.w;
            return s;
        }
    }

    [MemoryDiagnoser]
    public unsafe class LagCompTickBench
    {
        const int Players = 64;
        const int Rays = 1000;
        const int History = 64;

        [Params(0, 4096)]
        public int Props;

        World w;
        PoseHistory h;
        RayInput* rays;
        RayHit* hits;
        byte* pastSnap;
        byte* nowSnap;
        long past;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(Players + Props + 16);
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(400f, 0.5f, 400f), Q.Identity);
            w.AddStatic(g, Pose.Identity, new Filter(1u, 0xffffffffu));
            int capsule = w.Shapes.AddCapsule(new V3(0f, -0.6f, 0f), new V3(0f, 0.6f, 0f), 0.4f);
            int crate = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            h = PoseHistory.Create(History, Players);
            var ids = new int[Players];
            for (int i = 0; i < Players; i++)
            {
                ids[i] = w.AddKinematic(capsule, new Pose(Q.Identity, new V3((i % 8 - 3.5f) * 4f, 1f, (i / 8 - 3.5f) * 4f)), new Filter(2u, 0xffffffffu));
                h.Track(ids[i]);
            }
            int side = 64;
            for (int i = 0; i < Props; i++)
                w.AddDynamic(crate, new Pose(Q.Identity, new V3((i % side - side * 0.5f) * 3f + 1.5f, 0.5f, (i / side - side * 0.5f) * 3f + 60f)), 1f, new Filter(4u, 0xffffffffu));
            w.UpdateBroadphase();
            h.Record(w);
            for (int t = 1; t <= History; t++)
            {
                for (int i = 0; i < Players; i++)
                {
                    ref var m = ref w.MotionRef(ids[i]);
                    float ph = 0.03f * t + i;
                    m.Linear = new V3(3f * M.Cos(ph), 0f, 3f * M.Sin(ph));
                }
                w.Step();
                h.Record(w);
                if (t == History / 2)
                {
                    pastSnap = Data.Alloc<byte>(w.SnapshotSize + 64);
                    w.Capture(pastSnap);
                }
            }
            past = w.Tick - History / 2;
            nowSnap = Data.Alloc<byte>(w.SnapshotSize + 64);
            w.Capture(nowSnap);
            rays = Data.Alloc<RayInput>(Rays);
            hits = Data.Alloc<RayHit>(Rays);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < Rays; i++)
            {
                h.TryGetPose(past, ids[i % Players], out var p);
                var dir = M.Normalize(Data.Vector(ref s, 1f) + new V3(0f, 0f, 0.01f));
                var aim = p.pos + Data.Vector(ref s, 0.6f);
                rays[i] = new RayInput(aim - dir * 30f, aim + dir * 30f, new Filter(0xffffffffu, 2u));
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            h.Dispose();
            w.Dispose();
            Data.Free(rays);
            Data.Free(hits);
            Data.Free(pastSnap);
            Data.Free(nowSnap);
        }

        [Benchmark]
        public int HistoryTick() => h.CastRays(w, past, 0f, rays, hits, Rays);

        [Benchmark]
        public int RestoreTick()
        {
            w.Restore(pastSnap);
            int n = 0;
            for (int i = 0; i < Rays; i++)
                if (w.CastRay(rays[i], out _)) n++;
            w.Restore(nowSnap);
            return n;
        }
    }
}
