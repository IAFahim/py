using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Configs;
using BenchmarkDotNet.Running;
using Py;

namespace Py.Micro
{
    public static class Program
    {
        public static void Main(string[] args) => BenchmarkSwitcher.FromAssembly(typeof(Program).Assembly).Run(args, DefaultConfig.Instance.WithOptions(ConfigOptions.DisableOptimizationsValidator));
    }

    static unsafe class Scenes
    {
        public static World Pile(int count, bool joints)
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
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                float j = ((s >> 40) * (1f / 16777216f) - 0.5f) * 0.2f;
                var pos = new V3((cell % side - side * 0.5f) * 1.2f + j, 0.6f + layer * 1.3f, (cell / side - side * 0.5f) * 1.2f - j);
                int id = w.AddDynamic(box, new Pose(M.Normalize(M.EulerXyz(new V3(j, j * 3f, -j))), pos), 1f, Filter.Default);
                if (joints && i % 4 == 1) w.AddJoint(Joint.Ball(id - 1, new V3(0.6f, 0f, 0f), id, new V3(-0.6f, 0f, 0f)));
            }
            return w;
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class ForceBench
    {
        [Params(4096, 65536)]
        public int N;

        World w;
        float* template;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(N - 1, false);
            template = (float*)NativeMemory.AlignedAlloc((nuint)(6 * N * sizeof(float)), 64);
            for (int i = 0; i < 6 * N; i++) template[i] = (i % 7) - 3f;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(template);
        }

        void Fill()
        {
            long bytes = (long)N * sizeof(float);
            Buffer.MemoryCopy(template, w.ForceX.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + N, w.ForceY.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + 2 * N, w.ForceZ.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + 3 * N, w.TorqueX.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + 4 * N, w.TorqueY.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + 5 * N, w.TorqueZ.Ptr, bytes, bytes);
        }

        [Benchmark]
        public void FillOnly() => Fill();

        [Benchmark]
        public void AllBodiesScalar()
        {
            Fill();
            WorldKernels.ApplyForcesScalar(w.Bodies.Ptr, w.Motions.Ptr, w.ForceX.Ptr, w.ForceY.Ptr, w.ForceZ.Ptr, w.TorqueX.Ptr, w.TorqueY.Ptr, w.TorqueZ.Ptr, 0, w.Bodies.Length, 1f / 60f);
        }

        [Benchmark]
        public void AllBodiesVector()
        {
            Fill();
            w.ApplyForces(1f / 60f);
        }

        [Benchmark]
        public void LinearOnlyVector()
        {
            long bytes = (long)N * sizeof(float);
            Buffer.MemoryCopy(template, w.ForceX.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + N, w.ForceY.Ptr, bytes, bytes);
            Buffer.MemoryCopy(template + 2 * N, w.ForceZ.Ptr, bytes, bytes);
            w.ApplyForces(1f / 60f);
        }

        [Benchmark]
        public void NoForces() => w.ApplyForces(1f / 60f);
    }

    [MemoryDiagnoser]
    public unsafe class MassBench
    {
        [Params(4096, 65536)]
        public int N;

        World w;

        [GlobalSetup]
        public void Setup() => w = Scenes.Pile(N - 1, false);

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public void RefreshNoneDirty() => w.RefreshMasses();

        [Benchmark]
        public void RefreshOnePercent()
        {
            for (int i = 1; i < N; i += 100)
            {
                w.MotionRef(i).InvMass = 0.5f;
                w.SetMassDirty(i);
            }
            w.RefreshMasses();
        }

        [Benchmark]
        public void SetMassDirty() => w.SetMassDirty(N >> 1);
    }

    [MemoryDiagnoser]
    public unsafe class SpanBench
    {
        [Params(4096, 65536)]
        public int N;

        World w;
        long tick;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(N - 1, false);
            for (int i = 0; i < 64; i++)
                w.AddSpan(new ModeSpan { Body = 1 + i * 13, StartTick = 0, EndTick = long.MaxValue / 2, SetMode = Modes.NoGravity });
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public void ApplySpansUnchanged() => w.ApplySpans(++tick);

        [Benchmark]
        public void ApplySpansWalk()
        {
            w.MarkSpansDirty();
            w.ApplySpans(++tick);
        }
    }

    [MemoryDiagnoser]
    public unsafe class SnapshotBench
    {
        [Params(100, 4096)]
        public int N;

        World w;
        byte* buf;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(N, true);
            for (int i = 0; i < 60; i++) w.Step();
            buf = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
            w.Capture(buf);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(buf);
        }

        [Benchmark]
        public int SnapshotSize() => w.SnapshotSize;

        [Benchmark]
        public void Capture() => w.Capture(buf);

        [Benchmark]
        public void Restore() => w.Restore(buf);

        [Benchmark]
        public ulong Digest() => w.Digest();

        [Benchmark]
        public void CaptureWorkers4() => w.Capture(buf, 4);

        [Benchmark]
        public ulong DigestWorkers4() => w.Digest(4);

        [Benchmark]
        public long Layout()
        {
            World.SnapshotLayout l;
            w.Layout(&l);
            return l.Total;
        }

        [Benchmark]
        public void CaptureRange()
        {
            World.SnapshotLayout l;
            w.Layout(&l);
            World.CaptureRange(&l, buf, 0, l.Total);
        }

        [Benchmark]
        public ulong HashRange()
        {
            World.SnapshotLayout l;
            w.Layout(&l);
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            for (int j = 0; j < PyHash.Lanes; j++) acc[j] = 0;
            World.HashRange(&l, 0, (l.Total + 63) >> 6, acc);
            return acc[0];
        }

        [Benchmark]
        public bool RestBounds() => Broadphase.RestBounds(w.Bodies.Ptr, w.Shapes.Shapes.Ptr, w.Bounds.Ptr, 0, w.Bodies.Length, w.DynamicIds.Ptr, w.DynamicIds.Length);

        [Benchmark]
        public void RestoreWorkers4() => w.Restore(buf, 4);

        [Benchmark]
        public void RestoreRange()
        {
            World.SnapshotLayout l;
            w.Layout(&l);
            World.RestoreRange(&l, buf, 0, l.Total);
        }

        [Benchmark]
        public void Step() => w.Step();
    }

    [MemoryDiagnoser]
    public unsafe class RewindBench
    {
        [Params(4096, 65536)]
        public int N;

        World w;
        byte* older;
        byte* newer;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(N, true);
            for (int i = 0; i < 60; i++) w.Step(4);
            older = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
            w.Capture(older);
            for (int i = 0; i < 10; i++) w.Step(4);
            newer = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
            w.Capture(newer);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(older);
            NativeMemory.AlignedFree(newer);
        }

        [Benchmark]
        public void RestoreBackAndForth()
        {
            w.Restore(older);
            w.Restore(newer);
        }

        [Benchmark]
        public void RestoreBackAndForthWorkers4()
        {
            w.Restore(older, 4);
            w.Restore(newer, 4);
        }

        [Benchmark]
        public void CaptureTwice()
        {
            w.Capture(older);
            w.Capture(newer);
        }
    }

    [MemoryDiagnoser]
    public unsafe class EventsBench
    {
        World w;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(49152, false);
            for (int i = 0; i < w.Bodies.Length; i++) w.BodyRef(i).Flags |= BodyFlags.ReportContacts;
            for (int i = 0; i < 45; i++) w.Step(4);
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark]
        public float ScanEvents()
        {
            float sum = 0f;
            var e = w.Events.Ptr;
            for (int i = 0, n = w.Events.Length; i < n; i++)
                if (e[i].Kind != ContactKind.Stay) sum += e[i].Impulse + e[i].BodyA;
            return sum;
        }

        [Benchmark]
        public float ScanTransitions()
        {
            float sum = 0f;
            var e = w.Events.Ptr;
            var t = w.Transitions.Ptr;
            for (int i = 0, n = w.Transitions.Length; i < n; i++) sum += e[t[i]].Impulse + e[t[i]].BodyA;
            return sum;
        }
    }

    [MemoryDiagnoser]
    public unsafe class StaticSnapshotBench
    {
        World w;
        byte* buf;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(4096, true);
            int post = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 2f, 0.4f), Q.Identity);
            for (int i = 0; i < 20000; i++) w.AddStatic(post, new Pose(Q.Identity, new V3((i % 141) * 2.5f - 176f, 2f, (i / 141) * 2.5f - 176f)), Filter.Default);
            for (int i = 0; i < 60; i++) w.Step();
            buf = (byte*)NativeMemory.AlignedAlloc((nuint)w.SnapshotSize, 64);
            w.Capture(buf);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(buf);
        }

        [Benchmark]
        public void Restore() => w.Restore(buf);
    }

    [MemoryDiagnoser]
    public unsafe class TreeBuildBench
    {
        [Params(4096, 65536)]
        public int N;

        Bvh tree;
        Aabb* bounds;
        int* ids;

        [GlobalSetup]
        public void Setup()
        {
            tree = Bvh.Create(N);
            bounds = (Aabb*)NativeMemory.AlignedAlloc((nuint)(N * sizeof(Aabb)), 64);
            ids = (int*)NativeMemory.AlignedAlloc((nuint)(N * sizeof(int)), 64);
            ulong s = 0x9E3779B97F4A7C15ul;
            float side = MathF.Sqrt(N) * 1.3f;
            for (int i = 0; i < N; i++)
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                var c = new V3((s >> 40) * (side / 16777216f), ((s >> 20) & 0xFFFFF) * (6f / 1048576f), (s & 0xFFFFF) * (side / 1048576f));
                bounds[i] = new Aabb(c - new V3(0.7f), c + new V3(0.7f));
                ids[i] = i;
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            tree.Dispose();
            NativeMemory.AlignedFree(bounds);
            NativeMemory.AlignedFree(ids);
        }

        [Benchmark]
        public void Build() => tree.BuildIndexed(bounds, ids, N);
    }

    [MemoryDiagnoser]
    public unsafe class RayBench
    {
        const int Rays = 1024;
        World w;
        RayCastInput* inputs;
        RayCastHit* hits;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(4096, false);
            for (int i = 0; i < 60; i++) w.Step();
            inputs = (RayCastInput*)NativeMemory.AlignedAlloc((nuint)(Rays * sizeof(RayCastInput)), 64);
            hits = (RayCastHit*)NativeMemory.AlignedAlloc((nuint)(Rays * sizeof(RayCastHit)), 64);
            ulong s = 0x2545F4914F6CDD1Dul;
            for (int i = 0; i < Rays; i++)
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                float x = ((s >> 40) * (1f / 16777216f) - 0.5f) * 80f;
                float z = (((s >> 16) & 0xffffff) * (1f / 16777216f) - 0.5f) * 80f;
                inputs[i] = new RayCastInput { Origin = new V3(x, 20f, z), Direction = new V3(0f, -1f, 0f), MaxDistance = 40f, Filter = Filter.Default, IgnoreBody = -1 };
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(inputs);
            NativeMemory.AlignedFree(hits);
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public void CastRays() => w.CastRays(inputs, hits, 0, Rays);

        [Benchmark(OperationsPerInvoke = Rays)]
        public void CastRayClosest()
        {
            for (int i = 0; i < Rays; i++)
            {
                ref var r = ref inputs[i];
                w.CastRay(new RayInput(r.Origin, r.Origin + r.Direction * r.MaxDistance, r.Filter, r.IgnoreBody), out _);
            }
        }
    }

    [MemoryDiagnoser]
    public unsafe class LayeredRayBench
    {
        const int Rays = 1024;
        World w;
        RayCastInput* inputs;
        RayCastHit* hits;

        [Params(false, true)]
        public bool Layered;

        [Params(0, 1, 2, 64, 512, 4096)]
        public int Watched;

        [Params(32, 1024)]
        public int Batch;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(4096, false);
            for (int i = 1; i < w.BodyCount; i++)
            {
                var f = new Filter(i % 8 == 0 ? 4u : 2u, 0xffffffffu);
                w.Bodies[i].Filter = f;
                w.Bodies[i].BaseFilter = f;
            }
            w.DynamicTree.Layered = Layered;
            for (int i = 1; i <= Watched; i++) w.BodyRef(i);
            for (int i = 0; i < 60; i++) w.Step();
            inputs = (RayCastInput*)NativeMemory.AlignedAlloc((nuint)(Rays * sizeof(RayCastInput)), 64);
            hits = (RayCastHit*)NativeMemory.AlignedAlloc((nuint)(Rays * sizeof(RayCastHit)), 64);
            ulong s = 0x2545F4914F6CDD1Dul;
            for (int i = 0; i < Rays; i++)
            {
                s ^= s << 13;
                s ^= s >> 7;
                s ^= s << 17;
                float x = ((s >> 40) * (1f / 16777216f) - 0.5f) * 80f;
                float z = (((s >> 16) & 0xffffff) * (1f / 16777216f) - 0.5f) * 80f;
                inputs[i] = new RayCastInput { Origin = new V3(x, 20f, z), Direction = new V3(0f, -1f, 0f), MaxDistance = 40f, Filter = new Filter(1u, 5u), IgnoreBody = -1 };
            }
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            w.Dispose();
            NativeMemory.AlignedFree(inputs);
            NativeMemory.AlignedFree(hits);
        }

        [Benchmark(OperationsPerInvoke = Rays)]
        public void CastRays()
        {
            for (int start = 0; start < Rays; start += Batch) w.CastRays(inputs, hits, start, Batch);
        }

        [Benchmark]
        public void RefreshLayers() => w.RefreshLayers();
    }

    [MemoryDiagnoser]
    public unsafe class NarrowBench
    {
        ShapeStore store;
        int sphere, box, hull;
        Pose boxPose;

        [GlobalSetup]
        public void Setup()
        {
            store = ShapeStore.Create();
            sphere = store.AddSphere(V3.Zero, 0.3f);
            box = store.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), Q.Identity);
            Span<V3> pts = stackalloc V3[8];
            for (int i = 0; i < 8; i++) pts[i] = new V3((i & 1) != 0 ? 1f : -1f, (i & 2) != 0 ? 0.5f : -0.5f, (i & 4) != 0 ? 2f : -2f);
            hull = store.AddConvexHull(pts);
            boxPose = new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.7f, -0.2f))), new V3(1f, 2f, 3f));
        }

        [GlobalCleanup]
        public void Cleanup() => store.Dispose();

        [Benchmark]
        public float CastSphereBox()
        {
            var start = new Pose(Q.Identity, boxPose.Apply(new V3(0.2f, 3f, 0.4f)));
            Narrow.CastShape(store, sphere, start, boxPose.Rotate(new V3(0f, -5f, 0f)), box, boxPose, 1f, out float f, out _, out var n, out _);
            return f + n.x;
        }

        [Benchmark]
        public float DistanceSphereBox()
        {
            var p = new Pose(Q.Identity, boxPose.Apply(new V3(0.2f, 1.1f, 0.4f)));
            Narrow.DistanceShape(store, sphere, p, box, boxPose, 2f, out float d, out _, out var n, out _);
            return d + n.x;
        }

        [Benchmark]
        public float DistanceSphereHull()
        {
            var p = new Pose(Q.Identity, boxPose.Apply(new V3(0.2f, 1.1f, 0.4f)));
            Narrow.DistanceShape(store, sphere, p, hull, boxPose, 2f, out float d, out _, out var n, out _);
            return d + n.x;
        }

        [Benchmark]
        public float FromShapeBoxOnly()
        {
            var c = Convex.FromShape(store, store[box], boxPose);
            return c.InvRot.x + c.P0.y;
        }

        [Benchmark]
        public float SnapFaceNormalBox()
        {
            var c = Convex.FromShape(store, store[box], boxPose);
            var n = boxPose.Rotate(new V3(0.001f, 1f, 0f));
            Narrow.SnapFaceNormal(store, store[box], c, boxPose.Apply(new V3(0.2f, 0.5f, 0.4f)), ref n);
            return n.x;
        }

        [Benchmark]
        public float SnapFaceNormalHull()
        {
            var c = Convex.FromShape(store, store[hull], boxPose);
            var n = boxPose.Rotate(new V3(0.001f, 1f, 0f));
            Narrow.SnapFaceNormal(store, store[hull], c, boxPose.Apply(new V3(0.2f, 0.5f, 0.4f)), ref n);
            return n.x;
        }

        [Benchmark]
        public float DistanceBoxBox()
        {
            var p = new Pose(M.Normalize(M.EulerXyz(new V3(0.1f, 0.2f, 0.3f))), boxPose.Apply(new V3(0.2f, 1.6f, 0.4f)));
            Narrow.DistanceShape(store, box, p, box, boxPose, 2f, out float d, out _, out var n, out _);
            return d + n.x;
        }

        [Benchmark]
        public float CastBoxHull()
        {
            var start = new Pose(Q.Identity, boxPose.Apply(new V3(0.2f, 3f, 0.4f)));
            Narrow.CastShape(store, box, start, boxPose.Rotate(new V3(0f, -5f, 0f)), hull, boxPose, 1f, out float f, out _, out var n, out _);
            return f + n.x;
        }
    }

    [MemoryDiagnoser]
    public unsafe class HashBench
    {
        byte* data;

        [GlobalSetup]
        public void Setup()
        {
            data = (byte*)NativeMemory.AlignedAlloc(65536, 64);
            for (int i = 0; i < 65536; i++) data[i] = (byte)(i * 31);
        }

        [GlobalCleanup]
        public void Cleanup() => NativeMemory.AlignedFree(data);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong HashPerByte() => PyHash.Of(data, 65536);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong BlocksScalarPerByte() => Blocks(0);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong Blocks128PerByte() => Blocks(1);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong Blocks256PerByte() => Blocks(2);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong Blocks512PerByte() => Blocks(3);

        [Benchmark(OperationsPerInvoke = 65536)]
        public ulong BlocksNeonPerByte() => Blocks(4);

        [Benchmark]
        public ulong SmallHash()
        {
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            PyHash.Tail(acc, data, 63, 0);
            return PyHash.Finish(acc, 63) ^ PyHash.Mix(PyHash.Init(3) ^ PyHash.Secret(5));
        }

        ulong Blocks(int path)
        {
            ulong* acc = stackalloc ulong[PyHash.Lanes];
            PyHash.Start(acc);
            if (path == 0) PyHash.BlocksScalar(acc, data, 1024, 0);
            else if (path == 1 && System.Runtime.Intrinsics.X86.Sse2.IsSupported) PyHash.Blocks128(acc, data, 1024, 0);
            else if (path == 2 && System.Runtime.Intrinsics.X86.Avx2.IsSupported) PyHash.Blocks256(acc, data, 1024, 0);
            else if (path == 3 && System.Runtime.Intrinsics.X86.Avx512F.IsSupported) PyHash.Blocks512(acc, data, 1024, 0);
            else if (path == 4 && System.Runtime.Intrinsics.Arm.AdvSimd.IsSupported) PyHash.BlocksNeon(acc, data, 1024, 0);
            else PyHash.Blocks(acc, data, 1024, 0);
            return acc[0];
        }

        [Benchmark(OperationsPerInvoke = 1024)]
        public int TrailingZeros()
        {
            int s = 0;
            for (ulong i = 1; i <= 1024; i++) s += WorldKernels.TrailingZeros(i << 7);
            return s;
        }
    }
}
