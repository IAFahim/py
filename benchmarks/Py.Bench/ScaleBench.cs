using System;
using System.Diagnostics;
using System.Runtime.InteropServices;
using System.Threading;
using Py;
using Py.Golden;

namespace Py.Bench
{
    static unsafe class Gang
    {
        const int JobCrowd = 0;
        const int JobRays = 1;
        static Thread[] threads = new Thread[0];
        static int workers = 1;
        static int generation;
        static int remaining;
        static volatile bool stop;
        static int job;
        static int count;
        static World* world;
        static Crowd* crowd;
        static RayCastInput* rayIn;
        static RayCastHit* rayOut;
        static float delta;

        public static int Workers => workers;

        public static void Start(int n)
        {
            Stop();
            stop = false;
            workers = n;
            threads = new Thread[n - 1];
            int first = Volatile.Read(ref generation);
            for (int i = 0; i < n - 1; i++)
            {
                int id = i + 1;
                threads[i] = new Thread(() => Loop(id, first)) { IsBackground = true, Name = "bench " + id };
                threads[i].Start();
            }
        }

        public static void Stop()
        {
            stop = true;
            Interlocked.Increment(ref generation);
            for (int i = 0; i < threads.Length; i++) threads[i].Join();
            threads = new Thread[0];
            workers = 1;
        }

        public static void Crowd(World* w, Crowd* c, float dt)
        {
            world = w;
            crowd = c;
            count = c->Count;
            delta = dt;
            Go(JobCrowd);
        }

        public static void Rays(World* w, RayCastInput* input, RayCastHit* hits, int n)
        {
            world = w;
            rayIn = input;
            rayOut = hits;
            count = n;
            Go(JobRays);
        }

        static void Go(int kind)
        {
            job = kind;
            Volatile.Write(ref remaining, workers - 1);
            Interlocked.Increment(ref generation);
            Run(0);
            var spin = new SpinWait();
            while (Volatile.Read(ref remaining) != 0) spin.SpinOnce(-1);
        }

        static void Run(int id)
        {
            int lo = (int)((long)count * id / workers), hi = (int)((long)count * (id + 1) / workers);
            if (job == JobCrowd) Py.Golden.Crowd.Step(world, crowd, lo, hi, delta);
            else world->CastRays(rayIn, rayOut, lo, hi - lo);
        }

        static void Loop(int id, int seen)
        {
            while (true)
            {
                var spin = new SpinWait();
                int g;
                while ((g = Volatile.Read(ref generation)) == seen) spin.SpinOnce(-1);
                seen = g;
                if (stop) return;
                Run(id);
                Interlocked.Decrement(ref remaining);
            }
        }
    }

    public static unsafe class ScaleBench
    {
        static int failures;

        static void Check(bool ok, string what)
        {
            if (ok) return;
            failures++;
            Console.WriteLine($"FAIL: {what}");
        }

        static double Median(double[] v)
        {
            var c = (double[])v.Clone();
            Array.Sort(c);
            return c[c.Length / 2];
        }

        static float Ground(float x, float z) => M.Sin(x * 0.05f) * 2f + M.Cos(z * 0.07f) * 1.5f + M.Sin((x + z) * 0.31f) * 0.25f;

        static int Arg(string[] args, string key, int fallback)
        {
            for (int i = 1; i < args.Length; i++)
                if (args[i].StartsWith(key + "=", StringComparison.Ordinal)) return int.Parse(args[i].Substring(key.Length + 1));
            return fallback;
        }

        public static int Run(string[] args)
        {
            Console.WriteLine($"{Environment.ProcessorCount} logical cores, {(Vector512Supported() ? "AVX-512" : "no AVX-512")}");
            if (args[0] == "rays") Rays(Arg(args, "w", 4));
            else if (args[0] == "agents") Agents(Arg(args, "n", 1000000), Arg(args, "w", 4), Arg(args, "frames", 5));
            else if (args[0] == "snapshot") Snapshots(Arg(args, "w", 4));
            else if (args[0] == "rewind") Rewind(Arg(args, "n", 4096), Arg(args, "w", 4), Arg(args, "reps", 40));
            Console.WriteLine(failures == 0 ? "all outputs verified" : $"{failures} verification failures");
            return failures == 0 ? 0 : 1;
        }

        static bool Vector512Supported() => System.Runtime.Intrinsics.Vector512.IsHardwareAccelerated;

        static void Rays(int threads)
        {
            int side = 708;
            var verts = new V3[side * side];
            for (int z = 0; z < side; z++)
                for (int x = 0; x < side; x++) verts[z * side + x] = new V3(x, Ground(x, z), z);
            var idx = new int[(side - 1) * (side - 1) * 6];
            int k = 0;
            for (int z = 0; z < side - 1; z++)
                for (int x = 0; x < side - 1; x++)
                {
                    int i0 = z * side + x;
                    idx[k++] = i0;
                    idx[k++] = i0 + side;
                    idx[k++] = i0 + side + 1;
                    idx[k++] = i0;
                    idx[k++] = i0 + side + 1;
                    idx[k++] = i0 + 1;
                }
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            *w = World.Create();
            int mesh = w->Shapes.AddMesh(verts, idx);
            w->AddStatic(mesh, Pose.Identity, Filter.Default);
            w->UpdateBroadphase();
            const int n = 1 << 18;
            var input = (RayCastInput*)NativeMemory.AlignedAlloc((nuint)(n * sizeof(RayCastInput)), 64);
            var hits = (RayCastHit*)NativeMemory.AlignedAlloc((nuint)(n * sizeof(RayCastHit)), 64);
            ulong s = 0x2545F4914F6CDD1Dul;
            for (int i = 0; i < n; i++)
            {
                float x = 5f + Next(ref s) * (side - 11f), z = 5f + Next(ref s) * (side - 11f);
                var end = new V3(x + Next(ref s) * 6f - 3f, -20f, z + Next(ref s) * 6f - 3f);
                var o = new V3(x, 20f, z);
                var d = end - o;
                float len = M.Length(d);
                input[i] = new RayCastInput { Origin = o, Direction = d * (1f / len), MaxDistance = len, Filter = Filter.Default, IgnoreBody = -1 };
            }
            Console.WriteLine($"rays: {idx.Length / 3} triangles, {n} random downward rays per batch, World.CastRays over index ranges");
            w->CastRays(input, hits, 0, n);
            int bad = 0;
            for (int i = 0; i < n; i += 61)
            {
                ref var r = ref input[i];
                bool hit = w->CastRay(new RayInput(r.Origin, r.Origin + r.Direction * r.MaxDistance, Filter.Default), out var h);
                if (!hit || hits[i].Body != 0 || MathF.Abs(hits[i].Point.y - h.Position.y) > 1e-4f || hits[i].SubKey != h.SubKey) bad++;
                if (MathF.Abs(hits[i].Point.y - Ground(hits[i].Point.x, hits[i].Point.z)) > 0.05f) bad++;
            }
            Check(bad == 0, $"batched rays match CastRay and the terrain ({bad} bad)");
            for (int t = 1; t <= threads; t = t == 1 && threads > 1 ? threads : t + 1)
            {
                if (t > 1) Gang.Start(t);
                var samples = new double[7];
                long alloc = long.MaxValue;
                for (int r = 0; r < 8; r++)
                {
                    long a0 = GC.GetTotalAllocatedBytes(true);
                    long t0 = Stopwatch.GetTimestamp();
                    if (t == 1) w->CastRays(input, hits, 0, n);
                    else Gang.Rays(w, input, hits, n);
                    long e = Stopwatch.GetTimestamp() - t0;
                    alloc = Math.Min(alloc, GC.GetTotalAllocatedBytes(true) - a0);
                    if (r > 0) samples[r - 1] = e * 1e9 / Stopwatch.Frequency / n;
                }
                double ns = Median(samples);
                Console.WriteLine($"  {t} thread(s): {ns:F0} ns per ray, {1e9 / ns / 1e6:F2} M rays/s total, {1e9 / ns / 1e6 / t:F2} M rays/s per thread, {alloc} B");
                Check(alloc == 0, "rays allocate nothing");
                if (t > 1) Gang.Stop();
            }
            NativeMemory.AlignedFree(input);
            NativeMemory.AlignedFree(hits);
            w->Dispose();
            NativeMemory.Free(w);
        }

        static float Next(ref ulong s)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            return (s >> 40) * (1f / 16777216f);
        }

        static World* Field(int size, int posts, out float span)
        {
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            *w = World.Create(posts + 16);
            var h = new float[size * size];
            for (int z = 0; z < size; z++)
                for (int x = 0; x < size; x++) h[z * size + x] = Ground(x, z);
            int field = w->Shapes.AddHeightfield(h, size, size, new V3(1f, 1f, 1f));
            w->AddStatic(field, Pose.Identity, Filter.Default);
            span = size - 1;
            int wallX = w->Shapes.AddBox(V3.Zero, new V3(0.5f, 6f, span * 0.5f + 1f), Q.Identity);
            int wallZ = w->Shapes.AddBox(V3.Zero, new V3(span * 0.5f + 1f, 6f, 0.5f), Q.Identity);
            w->AddStatic(wallX, new Pose(Q.Identity, new V3(-0.5f, 0f, span * 0.5f)), Filter.Default);
            w->AddStatic(wallX, new Pose(Q.Identity, new V3(span + 0.5f, 0f, span * 0.5f)), Filter.Default);
            w->AddStatic(wallZ, new Pose(Q.Identity, new V3(span * 0.5f, 0f, -0.5f)), Filter.Default);
            w->AddStatic(wallZ, new Pose(Q.Identity, new V3(span * 0.5f, 0f, span + 0.5f)), Filter.Default);
            int post = w->Shapes.AddCylinder(V3.Zero, Q.Identity, 0.25f, 1.5f, 8);
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < posts; i++)
            {
                int x = 1 + (int)(Next(ref s) * (span - 2f)), z = 1 + (int)(Next(ref s) * (span - 2f));
                w->AddStatic(post, new Pose(Q.Identity, new V3(x, Ground(x, z) + 1f, z)), Filter.Default);
            }
            w->UpdateBroadphase();
            return w;
        }

        static Crowd* People(World* w, int count, float span)
        {
            int sphere = w->Shapes.AddSphere(V3.Zero, 0.3f);
            var c = (Crowd*)NativeMemory.AllocZeroed((nuint)sizeof(Crowd));
            *c = Crowd.Create(count, sphere, 0.3f, Filter.Default);
            int row = (int)span - 2;
            for (int i = 0; i < count; i++)
            {
                float x = 1.5f + i % row, z = 1.5f + (i / row) % row;
                c->Place(i, new V3(x, Ground(x, z) + 0.3f, z), (i * 2.399963f) % (2f * M.Pi), 1f + (i % 7) * 0.25f);
            }
            return c;
        }

        static int Bounced(Crowd* c, V3* before)
        {
            int n = 0;
            for (int i = 0; i < c->Count; i++)
                if (c->Velocity[i].x != before[i].x || c->Velocity[i].z != before[i].z) n++;
            return n;
        }

        static void VerifyCrowd(World* w, Crowd* c, float span, string what)
        {
            int outside = 0, floating = 0;
            for (int i = 0; i < c->Count; i++)
            {
                var p = c->Position[i];
                if (!float.IsFinite(p.x) || !float.IsFinite(p.y) || !float.IsFinite(p.z) || p.x < 0f || p.z < 0f || p.x > span || p.z > span) outside++;
                else if (i % 97 == 0)
                {
                    bool hit = w->CastRay(new RayInput(p + new V3(0f, 0.5f, 0f), p - new V3(0f, 2f, 0f), Filter.Default), out var h);
                    if (!hit || MathF.Abs(h.Position.y + c->Radius - p.y) > 1e-3f) floating++;
                }
            }
            Check(outside == 0, $"{what}: every agent stays inside the field ({outside} outside)");
            Check(floating == 0, $"{what}: sampled agents stand on the ground ({floating} off)");
        }

        static void Agents(int count, int threads, int frames)
        {
            int size = 1 + (int)MathF.Ceiling(MathF.Sqrt(count)) + 4;
            if (size < 65) size = 65;
            int posts = count / 50;
            var w = Field(size, posts, out float span);
            var c = People(w, count, span);
            var start = (V3*)NativeMemory.AlignedAlloc((nuint)((long)count * 2 * sizeof(V3)), 64);
            var v0 = start + count;
            Buffer.MemoryCopy(c->Position, start, (long)count * sizeof(V3), (long)count * sizeof(V3));
            Buffer.MemoryCopy(c->Velocity, v0, (long)count * sizeof(V3), (long)count * sizeof(V3));
            const float dt = 1f / 60f;
            Console.WriteLine($"agents: {count} spheres (r 0.3) on a {size - 1} x {size - 1} m heightfield with {posts} posts and 4 walls; per agent and tick one World.CastShape and one batched ground ray");
            for (int f = 0; f < 12; f++) Crowd.Step(w, c, 0, count, dt);
            ulong serial = c->Digest();
            VerifyCrowd(w, c, span, "1 thread");
            int bounced = Bounced(c, v0);
            Check(bounced > 0, "some agents hit posts or walls");
            Buffer.MemoryCopy(start, c->Position, (long)count * sizeof(V3), (long)count * sizeof(V3));
            Buffer.MemoryCopy(v0, c->Velocity, (long)count * sizeof(V3), (long)count * sizeof(V3));
            if (threads > 1)
            {
                Gang.Start(threads);
                for (int f = 0; f < 12; f++) Gang.Crowd(w, c, dt);
                Gang.Stop();
                Check(c->Digest() == serial, $"{threads} threads give the same bits as 1");
            }
            Console.WriteLine($"  verified: 12 ticks, {bounced} agents bounced, digest {serial:X16} on 1 and {threads} threads");
            for (int t = 1; t <= threads; t = t == 1 && threads > 1 ? threads : t + 1)
            {
                if (t > 1) Gang.Start(t);
                var samples = new double[frames];
                long alloc = long.MaxValue;
                for (int r = 0; r < frames + 1; r++)
                {
                    long a0 = GC.GetTotalAllocatedBytes(true);
                    long t0 = Stopwatch.GetTimestamp();
                    if (t == 1) Crowd.Step(w, c, 0, count, dt);
                    else Gang.Crowd(w, c, dt);
                    long e = Stopwatch.GetTimestamp() - t0;
                    alloc = Math.Min(alloc, GC.GetTotalAllocatedBytes(true) - a0);
                    if (r > 0) samples[r - 1] = e * 1e3 / Stopwatch.Frequency;
                }
                double ms = Median(samples);
                Console.WriteLine($"  {t} thread(s): {ms:F1} ms per tick, {ms * 1e6 / count:F0} ns per agent, {16.6 / ms * count / 1e6:F2} M agents per 16.6 ms frame, {alloc} B");
                Check(alloc == 0, "agent ticks allocate nothing");
                if (t > 1) Gang.Stop();
            }
            VerifyCrowd(w, c, span, "after timing");
            NativeMemory.AlignedFree(start);
            c->Dispose();
            NativeMemory.Free(c);
            w->Dispose();
            NativeMemory.Free(w);
        }

        static World Pile(int count)
        {
            var w = World.Create(count + 16);
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int side = (int)MathF.Ceiling(MathF.Sqrt(count / 4f));
            ulong s = 0x9E3779B97F4A7C15ul;
            for (int i = 0; i < count; i++)
            {
                int layer = i / (side * side), cell = i % (side * side);
                float j = (Next(ref s) - 0.5f) * 0.2f;
                var pos = new V3((cell % side - side * 0.5f) * 1.2f + j, 0.6f + layer * 1.3f, (cell / side - side * 0.5f) * 1.2f - j);
                int id = w.AddDynamic(box, new Pose(M.Normalize(M.EulerXyz(new V3(j, j * 3f, -j))), pos), 1f, Filter.Default);
                if (i % 4 == 1) w.AddJoint(Joint.Ball(id - 1, new V3(0.6f, 0f, 0f), id, new V3(-0.6f, 0f, 0f)));
            }
            return w;
        }

        static double Time(int reps, ref long alloc, delegate*<World*, byte*, int, void> op, World* w, byte* buf, int workers)
        {
            var samples = new double[reps];
            var warm = Stopwatch.StartNew();
            while (warm.ElapsedMilliseconds < 600) op(w, buf, workers);
            long least = long.MaxValue;
            for (int r = 0; r < reps; r++)
            {
                long a0 = GC.GetTotalAllocatedBytes(true);
                long t0 = Stopwatch.GetTimestamp();
                op(w, buf, workers);
                long e = Stopwatch.GetTimestamp() - t0;
                least = Math.Min(least, GC.GetTotalAllocatedBytes(true) - a0);
                samples[r] = e * 1e6 / Stopwatch.Frequency;
            }
            alloc = Math.Max(alloc, least);
            return Median(samples);
        }

        static void CaptureOp(World* w, byte* buf, int workers) => w->Capture(buf, workers);

        static void DigestOp(World* w, byte* buf, int workers) => w->Digest(workers);

        static void RestoreOp(World* w, byte* buf, int workers) => w->Restore(buf);

        static void Snapshots(int threads)
        {
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            *w = Pile(4096);
            for (int t = 0; t < 120; t++) w->Step(threads);
            int size = w->SnapshotSize;
            var a = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
            var b = (byte*)NativeMemory.AlignedAlloc((nuint)size, 64);
            w->Capture(a);
            int diff = 0;
            for (int k = 2; k <= threads; k++)
            {
                w->Capture(b, k);
                if (new ReadOnlySpan<byte>(a, size).SequenceCompareTo(new ReadOnlySpan<byte>(b, size)) != 0) diff++;
                if (w->Digest(k) != w->Digest()) diff++;
            }
            Check(diff == 0, "parallel capture and digest equal serial");
            ulong d0 = w->Digest();
            var other = Pile(4096);
            other.Restore(a);
            Check(other.Digest() == d0, "restore into another world gives the same digest");
            for (int t = 0; t < 30; t++)
            {
                w->Step(1);
                other.Step(1);
            }
            Check(other.Digest() == w->Digest(), "restored world resimulates 30 ticks bit for bit");
            other.Dispose();
            w->Restore(a);
            Console.WriteLine($"snapshot: settled 4,096-box pile with 1,024 ball joints after 120 ticks, {w->WarmContacts.Length} warm contacts, {size:N0} bytes; median of 400 after warm-up");
            long alloc = 0;
            for (int k = 1; k <= threads; k++)
            {
                double cap = Time(400, ref alloc, &CaptureOp, w, b, k);
                double dig = Time(400, ref alloc, &DigestOp, w, b, k);
                Console.WriteLine($"  {k} worker(s): capture {cap:F1} us ({size / cap / 1e3:F1} GB/s), digest {dig:F1} us");
            }
            w->Capture(a);
            double res = Time(200, ref alloc, &RestoreOp, w, a, 1);
            Console.WriteLine($"  restore {res:F1} us");
            Check(alloc == 0, $"snapshots allocate nothing ({alloc} B)");
            Check(w->Digest() == d0, "restore leaves the captured state");
            NativeMemory.AlignedFree(a);
            NativeMemory.AlignedFree(b);
            w->Dispose();
            NativeMemory.Free(w);
            Resimulate(threads);
        }

        static void Rewind(int count, int threads, int reps)
        {
            var w = (World*)NativeMemory.AllocZeroed((nuint)sizeof(World));
            *w = Pile(count);
            for (int t = 0; t < 60; t++) w->Step(threads);
            int sizeA = w->SnapshotSize;
            var a = (byte*)NativeMemory.AlignedAlloc((nuint)sizeA, 64);
            w->Capture(a);
            ulong da = w->Digest();
            for (int t = 0; t < 10; t++) w->Step(threads);
            int sizeB = w->SnapshotSize;
            var b = (byte*)NativeMemory.AlignedAlloc((nuint)sizeB, 64);
            w->Capture(b);
            ulong db = w->Digest();
            w->Restore(a);
            Check(w->Digest() == da, "restore to the older tick gives its digest");
            for (int t = 0; t < 10; t++) w->Step(threads);
            Check(w->Digest() == db, "rewound world resimulates 10 ticks bit for bit");
            var capture = new double[reps];
            var older = new double[reps];
            var newer = new double[reps];
            var parallel = new double[reps];
            long alloc = 0;
            for (int r = 0; r < reps; r++)
            {
                long a0 = GC.GetTotalAllocatedBytes(true);
                long t0 = Stopwatch.GetTimestamp();
                w->Capture(b);
                long t1 = Stopwatch.GetTimestamp();
                w->Restore(a);
                long t2 = Stopwatch.GetTimestamp();
                Check(w->Digest() == da, "restore to the older tick");
                long t3 = Stopwatch.GetTimestamp();
                w->Restore(b);
                long t4 = Stopwatch.GetTimestamp();
                Check(w->Digest() == db, "restore to the newer tick");
                long t5 = Stopwatch.GetTimestamp();
                w->Restore(a, threads);
                long t6 = Stopwatch.GetTimestamp();
                Check(w->Digest() == da, "parallel restore to the older tick");
                w->Restore(b, threads);
                Check(w->Digest() == db, "parallel restore to the newer tick");
                alloc = Math.Max(alloc, GC.GetTotalAllocatedBytes(true) - a0);
                capture[r] = (t1 - t0) * 1e3 / Stopwatch.Frequency;
                older[r] = (t2 - t1) * 1e3 / Stopwatch.Frequency;
                newer[r] = (t4 - t3) * 1e3 / Stopwatch.Frequency;
                parallel[r] = (t6 - t5) * 1e3 / Stopwatch.Frequency;
            }
            Console.WriteLine($"rewind: {count:N0}-box pile with joints, {w->BodyCount:N0} bodies, {sizeB:N0} bytes, capture {Median(capture):F3} ms, restore 10 ticks back {Median(older):F3} ms, restore 10 ticks forward {Median(newer):F3} ms, restore back on {threads} workers {Median(parallel):F3} ms (median of {reps})");
            Check(alloc == 0, $"rewind allocates nothing ({alloc} B)");
            NativeMemory.AlignedFree(a);
            NativeMemory.AlignedFree(b);
            w->Dispose();
            NativeMemory.Free(w);
        }

        static void Resimulate(int threads)
        {
            const int count = 4096;
            const int frames = 30;
            const float dt = 1f / 60f;
            var w = Field(129, 400, out float span);
            var c = People(w, count, span);
            for (int f = 0; f < 10; f++) Crowd.Step(w, c, 0, count, dt);
            int size = w->SnapshotSize;
            long bytes = (long)count * sizeof(V3);
            var snap = (byte*)NativeMemory.AlignedAlloc((nuint)(size + 2 * bytes), 64);
            var pos = (V3*)(snap + ((size + 63) & ~63));
            var vel = pos + count;
            w->Capture(snap);
            Buffer.MemoryCopy(c->Position, pos, bytes, bytes);
            Buffer.MemoryCopy(c->Velocity, vel, bytes, bytes);
            var expected = new ulong[frames];
            for (int f = 0; f < frames; f++)
            {
                Crowd.Step(w, c, 0, count, dt);
                expected[f] = c->Digest();
            }
            VerifyCrowd(w, c, span, "resimulation");
            Console.WriteLine($"resimulate: {count} kinematic agents on a 128 m heightfield with 400 posts, restore world and agents then {frames} ticks of cast and probe");
            for (int t = 1; t <= threads; t = t == 1 && threads > 1 ? threads : t + 1)
            {
                if (t > 1) Gang.Start(t);
                int wrong = 0;
                var samples = new double[41];
                long alloc = long.MaxValue;
                var warm = Stopwatch.StartNew();
                for (int r = 0; r < samples.Length + 5 || warm.ElapsedMilliseconds < 600; r++)
                {
                    long a0 = GC.GetTotalAllocatedBytes(true);
                    long t0 = Stopwatch.GetTimestamp();
                    w->Restore(snap);
                    Buffer.MemoryCopy(pos, c->Position, bytes, bytes);
                    Buffer.MemoryCopy(vel, c->Velocity, bytes, bytes);
                    for (int f = 0; f < frames; f++)
                    {
                        if (t == 1) Crowd.Step(w, c, 0, count, dt);
                        else Gang.Crowd(w, c, dt);
                    }
                    long e = Stopwatch.GetTimestamp() - t0;
                    alloc = Math.Min(alloc, GC.GetTotalAllocatedBytes(true) - a0);
                    if (c->Digest() != expected[frames - 1]) wrong++;
                    samples[r % samples.Length] = e * 1e3 / Stopwatch.Frequency;
                }
                Check(wrong == 0, $"resimulation on {t} thread(s) matches the first run");
                Console.WriteLine($"  {t} thread(s): {Median(samples):F2} ms for restore + {frames} ticks, {alloc} B");
                Check(alloc == 0, "resimulation allocates nothing");
                if (t > 1) Gang.Stop();
            }
            NativeMemory.AlignedFree(snap);
            c->Dispose();
            NativeMemory.Free(c);
            w->Dispose();
            NativeMemory.Free(w);
        }
    }
}
