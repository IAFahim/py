using System;
using System.Diagnostics;
using Py;

namespace Py.Bench
{
    public static unsafe class Program
    {
        const int Rounds = 7;
        static float sink;
        static int failures;

        struct LeafCounter : ILeafVisitor
        {
            public int Leaves;

            public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
            {
                Leaves++;
                return true;
            }

            public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction) => true;
        }

        struct Rng
        {
            ulong s;

            public Rng(ulong seed) => s = seed;

            public float F()
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                return (s >> 40) * (1f / 16777216f);
            }

            public float R(float lo, float hi) => lo + (hi - lo) * F();
        }

        static float Height(float x, float z) => M.Sin(x * 0.05f) * 2f + M.Cos(z * 0.07f) * 1.5f + M.Sin((x + z) * 0.31f) * 0.25f;

        public static int Main(string[] args)
        {
            if (args.Length > 0 && args[0] == "hitbox-ids") return HitboxIds.Run();
            if (args.Length > 0 && args[0] == "memory") return WorldMemoryBench.Run(args);
            if (args.Length > 0 && args[0] == "soak") return SoakBench.Run(args);
            if (args.Length > 0 && args[0] == "solver") return SolverBench.Run(args);
            if (args.Length > 0 && args[0] == "chains") return ChainBench.Run(args);
            if (args.Length > 0 && args[0] == "stages") return SolverBench.Stages(args);
            if (args.Length > 0 && args[0] == "solve-corpus") return SolveCorpus.Run(args);
            if (args.Length > 0 && (args[0] == "rays" || args[0] == "agents" || args[0] == "snapshot" || args[0] == "rewind")) return ScaleBench.Run(args);
            int side = 708;
            var verts = new V3[side * side];
            for (int z = 0; z < side; z++)
                for (int x = 0; x < side; x++)
                    verts[z * side + x] = new V3(x, Height(x, z), z);
            var idx = new int[(side - 1) * (side - 1) * 6];
            int k = 0;
            for (int z = 0; z < side - 1; z++)
            {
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
            }
            var build = Stopwatch.StartNew();
            var world = World.Create();
            int mesh = world.Shapes.AddMesh(verts, idx);
            world.AddStatic(mesh, Pose.Identity, Filter.Default);
            world.UpdateBroadphase();
            build.Stop();
            int triangles = idx.Length / 3;
            Console.WriteLine($"terrain: {triangles} triangles, BVH {world.Shapes[mesh].Count} nodes, built in {build.Elapsed.TotalMilliseconds:F0} ms");
            Console.WriteLine($"{"benchmark",-40} {"ns/op",10} {"ops/s",14} {"alloc B",8}");

            const int count = 4096;
            var rays = new RayInput[count];
            var poses = new Pose[count];
            var r = new Rng(0x2545F4914F6CDD1Dul);
            for (int i = 0; i < count; i++)
            {
                float x = r.R(5f, side - 6f), z = r.R(5f, side - 6f);
                rays[i] = new RayInput(new V3(x, 20f, z), new V3(x + r.R(-3f, 3f), -20f, z + r.R(-3f, 3f)), Filter.Default);
                poses[i] = new Pose(Q.Identity, new V3(x, Height(x, z) + r.R(0.05f, 0.3f), z));
            }

            RayMesh(ref world, mesh, rays, side);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            CapsuleDistance(ref world, mesh, capsule, poses);
            CapsuleCast(ref world, mesh, capsule, poses);
            SphereSphere();
            HeightfieldLongRay();
            world.Dispose();
            Console.WriteLine(failures == 0 ? "all outputs verified" : $"{failures} verification failures");
            return failures == 0 ? 0 : 1;
        }

        static void Check(bool ok, string what)
        {
            if (ok) return;
            failures++;
            Console.WriteLine($"FAIL: {what}");
        }

        static void Report(string name, double ns, long alloc)
        {
            Console.WriteLine($"{name,-40} {ns,10:F1} {1e9 / ns,14:N0} {alloc,8}");
        }

        static double Median(double[] v)
        {
            Array.Sort(v);
            return v[v.Length / 2];
        }

        static void RayMesh(ref World world, int mesh, RayInput[] rays, int side)
        {
            for (int i = 0; i < rays.Length; i++)
            {
                bool hit = world.CastRay(rays[i], out var h);
                Check(hit, "ray hits terrain");
                if (!hit) continue;
                Check(MathF.Abs(h.Position.y - Height(h.Position.x, h.Position.z)) < 0.05f, "ray hit height");
                Check(h.Normal.y > 0.5f, "ray hit normal");
                int cx = (int)MathF.Floor(h.Position.x), cz = (int)MathF.Floor(h.Position.z);
                int t0 = (cz * (side - 1) + cx) * 2;
                Check(h.SubKey == t0 || h.SubKey == t0 + 1 || MathF.Abs(h.Position.x - MathF.Round(h.Position.x)) < 1e-3f || MathF.Abs(h.Position.z - MathF.Round(h.Position.z)) < 1e-3f, "ray hit triangle");
            }
            var samples = new double[Rounds];
            long alloc = 0;
            int iterations = 50;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < rays.Length; i++)
                        if (world.CastRay(rays[i], out var h)) acc += h.Fraction;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * rays.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("World.CastRay vs 1M-triangle mesh", Median(samples), alloc);
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                {
                    for (int i = 0; i < rays.Length; i++)
                    {
                        var start = rays[i].Start;
                        if (Narrow.RayShape(world.Shapes, mesh, Pose.Identity, start, rays[i].End - start, 1f, out float f, out _, out _)) acc += f;
                    }
                }
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * rays.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("Narrow.RayShape vs 1M-triangle mesh", Median(samples), alloc);
            var coherent = new RayInput[rays.Length];
            for (int i = 0; i < coherent.Length; i++)
            {
                float x = 300f + (i & 63) * 0.25f, z = 300f + (i >> 6) * 0.25f;
                coherent[i] = new RayInput(new V3(x, 20f, z), new V3(x + 1f, -20f, z + 0.5f), Filter.Default);
                Check(world.CastRay(coherent[i], out _), "coherent ray hits terrain");
            }
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < coherent.Length; i++)
                        if (world.CastRay(coherent[i], out var h)) acc += h.Fraction;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * coherent.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("World.CastRay, coherent 16 m patch", Median(samples), alloc);
        }

        static void CapsuleDistance(ref World world, int mesh, int capsule, Pose[] poses)
        {
            long leaves = 0;
            for (int i = 0; i < poses.Length; i++)
            {
                bool hit = Narrow.DistanceShape(world.Shapes, capsule, poses[i], mesh, Pose.Identity, 0.5f, out float d, out var p, out var n, out _);
                Check(hit, "capsule distance hit");
                Check(d > -0.6f && d < 0.5f, "capsule distance range");
                Check(n.y > 0.3f, "capsule distance normal");
                var box = Aabb.Transform(poses[i], world.Shapes[capsule].LocalBounds).Expanded(0.5f);
                var counter = new LeafCounter();
                ShapeTraverse.Overlap(world.Shapes, world.Shapes[mesh], box, ref counter);
                leaves += counter.Leaves;
            }
            double perQuery = leaves / (double)poses.Length;
            var samples = new double[Rounds];
            long alloc = 0;
            int iterations = 20;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < poses.Length; i++)
                        if (Narrow.DistanceShape(world.Shapes, capsule, poses[i], mesh, Pose.Identity, 0.5f, out float d, out _, out _, out _)) acc += d;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * poses.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            double ns = Median(samples);
            Report("capsule distance vs mesh", ns, alloc);
            Console.WriteLine($"{"  triangles in reach / ns per triangle",-40} {perQuery,10:F1} {ns / perQuery,14:F1}");
            var pairs = new Convex[poses.Length * 2];
            for (int i = 0; i < poses.Length; i++)
            {
                pairs[i * 2] = Convex.FromShape(world.Shapes, world.Shapes[capsule], poses[i]);
                var below = poses[i].pos;
                pairs[i * 2 + 1] = Convex.Triangle(new V3(below.x - 0.7f, Height(below.x - 0.7f, below.z - 0.4f), below.z - 0.4f), new V3(below.x + 0.1f, Height(below.x + 0.1f, below.z + 0.8f), below.z + 0.8f), new V3(below.x + 0.6f, Height(below.x + 0.6f, below.z - 0.3f), below.z - 0.3f), 0f);
                var c = Gjk.Distance(pairs[i * 2], pairs[i * 2 + 1]);
                var g = Gjk.GjkDistance(pairs[i * 2], pairs[i * 2 + 1]);
                Check(MathF.Abs(c.Distance - g.Distance) < 1e-3f, "capsule-triangle closed form matches GJK");
            }
            iterations = 200;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < poses.Length; i++)
                        acc += Gjk.Distance(pairs[i * 2], pairs[i * 2 + 1]).Distance;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * poses.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("capsule-triangle closed form", Median(samples), alloc);
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < poses.Length; i++)
                        acc += Gjk.GjkDistance(pairs[i * 2], pairs[i * 2 + 1]).Distance;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * poses.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("capsule-triangle generic GJK", Median(samples), alloc);
        }

        static void CapsuleCast(ref World world, int mesh, int capsule, Pose[] poses)
        {
            var down = new V3(0f, -6f, 0f);
            for (int i = 0; i < poses.Length; i++)
            {
                var start = new Pose(Q.Identity, poses[i].pos + new V3(0f, 3f, 0f));
                bool hit = Narrow.CastShape(world.Shapes, capsule, start, down, mesh, Pose.Identity, 1f, out float f, out var p, out var n, out _);
                Check(hit, "capsule cast hit");
                Check(n.y > 0.3f, "capsule cast normal");
                Check(f > 0.3f && f < 0.6f, "capsule cast fraction");
            }
            var samples = new double[Rounds];
            long alloc = 0;
            int iterations = 10;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                {
                    for (int i = 0; i < poses.Length; i++)
                    {
                        var start = new Pose(Q.Identity, poses[i].pos + new V3(0f, 3f, 0f));
                        if (Narrow.CastShape(world.Shapes, capsule, start, down, mesh, Pose.Identity, 1f, out float f, out _, out _, out _)) acc += f;
                    }
                }
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * poses.Length);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("capsule cast vs mesh (6 m drop)", Median(samples), alloc);
        }

        static void SphereSphere()
        {
            const int count = 1024;
            var a = new Convex[count];
            var b = new Convex[count];
            var r = new Rng(77ul);
            for (int i = 0; i < count; i++)
            {
                a[i] = Convex.Point(new V3(r.R(-2f, 2f), r.R(-2f, 2f), r.R(-2f, 2f)), r.R(0.1f, 1f));
                b[i] = Convex.Point(new V3(r.R(-2f, 2f), r.R(-2f, 2f), r.R(-2f, 2f)), r.R(0.1f, 1f));
                var d = Gjk.Distance(a[i], b[i]);
                Check(MathF.Abs(d.Distance - (M.Distance(a[i].P0, b[i].P0) - a[i].Radius - b[i].Radius)) < 1e-5f, "sphere distance");
            }
            var samples = new double[Rounds];
            long alloc = 0;
            int iterations = 2000;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    for (int i = 0; i < count; i++)
                        acc += Gjk.Distance(a[i], b[i]).Distance;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / (iterations * count);
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report("sphere-sphere Gjk.Distance", Median(samples), alloc);
        }

        static void HeightfieldLongRay()
        {
            int n = 2048;
            var h = new float[n * n];
            for (int z = 0; z < n; z++)
                for (int x = 0; x < n; x++)
                    h[z * n + x] = Height(x, z);
            var store = ShapeStore.Create();
            int hf = store.AddHeightfield(h, n, n, V3.One);
            var start = new V3(1f, 8f, 3f);
            var delta = new V3(2040f, -11f, 1500f);
            bool hit = Narrow.RayShape(store, hf, Pose.Identity, start, delta, 1f, out float f, out _, out _);
            Check(hit, "heightfield long ray hit");
            if (hit)
            {
                var p = start + delta * f;
                Check(MathF.Abs(p.y - Height(p.x, p.z)) < 0.05f, "heightfield long ray height");
            }
            var counter = new LeafCounter();
            ShapeTraverse.Sweep(store, store[hf], start, delta, default, 1f, ref counter);
            var samples = new double[Rounds];
            long alloc = 0;
            int iterations = 200;
            for (int round = 0; round < Rounds + 1; round++)
            {
                long a0 = GC.GetAllocatedBytesForCurrentThread();
                long t = Stopwatch.GetTimestamp();
                float acc = 0f;
                for (int it = 0; it < iterations; it++)
                    if (Narrow.RayShape(store, hf, Pose.Identity, start, delta, 1f, out float ff, out _, out _)) acc += ff;
                long e = Stopwatch.GetTimestamp() - t;
                long a1 = GC.GetAllocatedBytesForCurrentThread();
                sink += acc;
                if (round == 0) continue;
                samples[round - 1] = e * 1e9 / Stopwatch.Frequency / iterations;
                alloc = Math.Max(alloc, a1 - a0);
            }
            Report($"2048^2 heightfield ray ({counter.Leaves} leaves)", Median(samples), alloc);
            store.Dispose();
        }
    }
}
