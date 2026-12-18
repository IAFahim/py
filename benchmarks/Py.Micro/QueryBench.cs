using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    struct LeafCounter : ILeafVisitor
    {
        public int Leaves;

        public bool Visit(in Convex leaf, int subKey, ref float maxFraction)
        {
            Leaves++;
            return true;
        }

        public bool VisitChild(int childShape, in Pose childPose, int subKey, ref float maxFraction)
        {
            Leaves++;
            return true;
        }
    }

    struct ItemCounter : IBodyCollector, ISweepVisitor
    {
        public int Items;

        public bool Add(int body)
        {
            Items++;
            return true;
        }

        public bool Visit(int item, ref float maxFraction)
        {
            Items++;
            return true;
        }
    }

    static unsafe class Grid
    {
        public const int Side = 16;

        public static int Mesh(ref ShapeStore store, float cell)
        {
            Span<V3> verts = stackalloc V3[(Side + 1) * (Side + 1)];
            Span<int> idx = stackalloc int[Side * Side * 6];
            for (int z = 0; z <= Side; z++)
                for (int x = 0; x <= Side; x++)
                    verts[z * (Side + 1) + x] = new V3((x - Side * 0.5f) * cell, 0.3f * M.Sin(x * 0.7f) * M.Cos(z * 0.5f), (z - Side * 0.5f) * cell);
            int k = 0;
            for (int z = 0; z < Side; z++)
                for (int x = 0; x < Side; x++)
                {
                    int v = z * (Side + 1) + x;
                    idx[k++] = v;
                    idx[k++] = v + Side + 1;
                    idx[k++] = v + 1;
                    idx[k++] = v + 1;
                    idx[k++] = v + Side + 1;
                    idx[k++] = v + Side + 2;
                }
            return store.AddMesh(verts, idx);
        }

        public static void Heights(Span<float> h)
        {
            for (int z = 0; z <= Side; z++)
                for (int x = 0; x <= Side; x++)
                    h[z * (Side + 1) + x] = 0.3f * M.Sin(x * 0.7f) * M.Cos(z * 0.5f);
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class QueryBench
    {
        const int N = 256;
        V3* origins, deltas, points, a0, a1, b0, b1, t0, t1, t2;
        Pose* poses;
        ShapeStore store;
        int sphere, capsule, box, hull, mesh, field;
        Convex boxConvex, hullConvex, sphereConvex, capsuleConvex, otherBox;
        Pose boxPose, meshPose;
        Buf<Manifold> manifolds;
        Buf<V3> scratch;
        V3* faceVerts;

        [GlobalSetup]
        public void Setup()
        {
            ulong s = 0x9E3779B97F4A7C15ul;
            origins = Data.Alloc<V3>(N);
            deltas = Data.Alloc<V3>(N);
            points = Data.Alloc<V3>(N);
            a0 = Data.Alloc<V3>(N);
            a1 = Data.Alloc<V3>(N);
            b0 = Data.Alloc<V3>(N);
            b1 = Data.Alloc<V3>(N);
            t0 = Data.Alloc<V3>(N);
            t1 = Data.Alloc<V3>(N);
            t2 = Data.Alloc<V3>(N);
            poses = Data.Alloc<Pose>(N);
            for (int i = 0; i < N; i++)
            {
                var o = Data.Vector(ref s, 0.8f) + new V3(0f, 4f, 0f);
                origins[i] = o;
                deltas[i] = new V3(0f, -8f, 0f) + Data.Vector(ref s, 0.5f);
                points[i] = Data.Vector(ref s, 2f);
                a0[i] = Data.Vector(ref s, 1f);
                a1[i] = a0[i] + Data.Vector(ref s, 1f);
                b0[i] = Data.Vector(ref s, 1f) + new V3(1.5f, 0f, 0f);
                b1[i] = b0[i] + Data.Vector(ref s, 1f);
                t0[i] = Data.Vector(ref s, 1.5f);
                t1[i] = t0[i] + Data.Vector(ref s, 1f) + new V3(1f, 0f, 0f);
                t2[i] = t0[i] + Data.Vector(ref s, 1f) + new V3(0f, 0f, 1f);
                poses[i] = new Pose(Data.Rotation(ref s), Data.Vector(ref s, 0.4f) + new V3(0f, 1.2f, 0f));
            }
            store = ShapeStore.Create();
            sphere = store.AddSphere(V3.Zero, 0.4f);
            capsule = store.AddCapsule(new V3(0f, -0.4f, 0f), new V3(0f, 0.4f, 0f), 0.3f);
            box = store.AddBox(V3.Zero, new V3(1f, 0.5f, 0.8f), Q.Identity);
            Span<V3> pts = stackalloc V3[24];
            for (int i = 0; i < pts.Length; i++) pts[i] = Data.Vector(ref s, 1f);
            hull = store.AddConvexHull(pts);
            mesh = Grid.Mesh(ref store, 0.5f);
            Span<float> heights = stackalloc float[(Grid.Side + 1) * (Grid.Side + 1)];
            Grid.Heights(heights);
            field = store.AddHeightfield(heights, Grid.Side + 1, Grid.Side + 1, new V3(0.5f, 1f, 0.5f));
            boxPose = new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.7f, -0.2f))), V3.Zero);
            meshPose = Pose.Identity;
            boxConvex = Convex.FromShape(store, store[box], boxPose);
            otherBox = Convex.FromShape(store, store[box], new Pose(M.Normalize(M.EulerXyz(new V3(0.1f, -0.4f, 0.2f))), new V3(0.3f, 1.1f, 0.2f)));
            hullConvex = Convex.FromShape(store, store[hull], boxPose);
            sphereConvex = Convex.FromShape(store, store[sphere], new Pose(Q.Identity, new V3(0.2f, 1.5f, 0.1f)));
            capsuleConvex = Convex.FromShape(store, store[capsule], new Pose(Q.Identity, new V3(-0.3f, 1.6f, 0.2f)));
            manifolds = new Buf<Manifold>(64);
            scratch = new Buf<V3>(256);
            faceVerts = Data.Alloc<V3>(Contacts.MaxPolygon);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(origins);
            Data.Free(deltas);
            Data.Free(points);
            Data.Free(a0);
            Data.Free(a1);
            Data.Free(b0);
            Data.Free(b1);
            Data.Free(t0);
            Data.Free(t1);
            Data.Free(t2);
            Data.Free(poses);
            Data.Free(faceVerts);
            manifolds.Dispose();
            scratch.Dispose();
            store.Dispose();
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float RaySphere()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Narrow.RaySphere(origins[i], deltas[i], V3.Zero, 1f, 1f, out float f, out var n)) s += f + n.y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float RayCapsule()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Narrow.RayCapsule(origins[i], deltas[i], new V3(-0.5f, 0f, 0f), new V3(0.5f, 0f, 0f), 0.5f, 1f, out float f, out var n)) s += f + n.y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float RayTriangle()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Narrow.RayTriangle(origins[i], deltas[i], new V3(-1f, 0f, -1f), new V3(-1f, 0f, 1f), new V3(1f, 0f, 0f), 1f, out float f, out var n)) s += f + n.y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float RayConvexBox()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Narrow.RayConvex(origins[i], deltas[i], boxConvex, 1f, out float f, out var n)) s += f + n.y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float RayConvexHull()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Narrow.RayConvex(origins[i], deltas[i], hullConvex, 1f, out float f, out var n)) s += f + n.y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CastConvexSphereBox()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
            {
                var moving = Convex.Point(origins[i], 0.3f);
                if (Narrow.CastConvex(moving, deltas[i], boxConvex, 1f, out float f, out _, out var n)) s += f + n.y;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CastConvexCapsuleBox()
        {
            float s = 0f;
            var moving = capsuleConvex;
            for (int i = 0; i < N; i++)
            {
                moving.P0 = origins[i] + a0[i] * 0.2f;
                moving.P1 = moving.P0 + new V3(0f, 0.9f, 0f);
                if (Narrow.CastConvex(moving, deltas[i], boxConvex, 1f, out float f, out _, out var n)) s += f + n.y;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CastConvexCapsuleCapsule()
        {
            float s = 0f;
            var moving = capsuleConvex;
            var target = capsuleConvex;
            for (int i = 0; i < N; i++)
            {
                moving.P0 = a0[i] + new V3(0f, 3f, 0f);
                moving.P1 = a1[i] + new V3(0f, 3f, 0f);
                target.P0 = b0[i];
                target.P1 = b1[i];
                if (Narrow.CastConvex(moving, deltas[i] * 0.5f, target, 1f, out float f, out _, out var n)) s += f + n.y;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float SphereSphere()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.SphereSphere(a0[i], 0.3f, b0[i], 0.4f).Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float SphereCapsule()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.SphereCapsule(a0[i], 0.3f, b0[i], b1[i], 0.2f).Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CapsuleCapsule()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.CapsuleCapsule(a0[i], a1[i], 0.3f, b0[i], b1[i], 0.2f).Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float SphereTriangle()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Gjk.SphereTriangle(points[i], 0.3f, t0[i], t1[i], t2[i], 0f, out var d)) s += d.Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CapsuleTriangle()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (Gjk.CapsuleTriangle(a0[i], a1[i], 0.3f, t0[i], t1[i], t2[i], 0f, out var d)) s += d.Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float SphereBox()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.SphereBox(points[i], 0.3f, boxConvex).Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CapsuleBox()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.CapsuleBox(a0[i] * 2f, a1[i] * 2f, 0.3f, boxConvex).Distance;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ClosestOnSegment()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += Gjk.ClosestOnSegment(points[i], a0[i], a1[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float SegmentSegment()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Gjk.SegmentSegment(a0[i], a1[i], b0[i], b1[i], out float u, out float v, out _, out _) + u + v;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ClosestOnTriangle()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += Gjk.ClosestOnTriangle(points[i], t0[i], t1[i], t2[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = 8)]
        public int HasClosedForm()
        {
            int s = 0;
            for (int i = 0; i < 8; i++) s += Gjk.HasClosedForm((ShapeType)(i % 6), (ShapeType)((i * 3) % 6)) ? 1 : 0;
            return s;
        }

        [Benchmark]
        public float ClosedFormSphereCapsule() => Gjk.ClosedForm(sphereConvex, capsuleConvex, out var d) ? d.Distance : -1f;

        [Benchmark]
        public float ClosedFormCapsuleBox() => Gjk.ClosedForm(capsuleConvex, boxConvex, out var d) ? d.Distance : -1f;

        [Benchmark]
        public float CoreDistanceBoxHull() => Gjk.CoreDistance(otherBox, hullConvex).Distance;

        [Benchmark]
        public float CoreDistanceSphereHull() => Gjk.CoreDistance(sphereConvex, hullConvex).Distance;

        [Benchmark]
        public int BoxPair() => Contacts.BoxPair(otherBox, boxConvex, 0.05f, out var m) ? m.Count : -1;

        [Benchmark]
        public int ConvexPairPoses() => Contacts.ConvexPair(store, store[capsule], new Pose(Q.Identity, new V3(-0.3f, 1.2f, 0.2f)), store[hull], boxPose, 0.05f, out var m) ? m.Count : -1;

        [Benchmark]
        public int ConvexPairConvex() => Contacts.ConvexPair(store, store[box], otherBox, store[hull], hullConvex, 0.05f, out var m) ? m.Count : -1;

        [Benchmark]
        public int FaceBox() => Contacts.Face(store, store[box], boxConvex, new V3(0.1f, 1f, 0.2f), faceVerts, out _, out _);

        [Benchmark]
        public int FaceHull() => Contacts.Face(store, store[hull], hullConvex, new V3(0.1f, 1f, 0.2f), faceVerts, out _, out _);

        [Benchmark]
        public int CollideBoxBox()
        {
            manifolds.Clear();
            Contacts.Collide(store, box, new Pose(M.Normalize(M.EulerXyz(new V3(0.1f, -0.4f, 0.2f))), new V3(0.3f, 1.1f, 0.2f)), box, boxPose, 0.05f, ref manifolds, ref scratch);
            return manifolds.Length;
        }

        [Benchmark]
        public int CollideBoxMesh()
        {
            manifolds.Clear();
            Contacts.Collide(store, box, new Pose(boxPose.rot, new V3(0.2f, 0.6f, 0.1f)), mesh, meshPose, 0.05f, ref manifolds, ref scratch);
            return manifolds.Length;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int SweepMesh()
        {
            int s = 0;
            for (int i = 0; i < N; i++)
            {
                var v = new LeafCounter();
                ShapeTraverse.Sweep(store, store[mesh], origins[i], deltas[i], new V3(0.2f), 1f, ref v);
                s += v.Leaves;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int SweepHeightfield()
        {
            int s = 0;
            for (int i = 0; i < N; i++)
            {
                var v = new LeafCounter();
                ShapeTraverse.Sweep(store, store[field], origins[i], deltas[i], new V3(0.2f), 1f, ref v);
                s += v.Leaves;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int OverlapMesh()
        {
            int s = 0;
            for (int i = 0; i < N; i++)
            {
                var v = new LeafCounter();
                var c = points[i] * 1.5f;
                ShapeTraverse.Overlap(store, store[mesh], new Aabb(c - new V3(0.6f), c + new V3(0.6f)), ref v);
                s += v.Leaves;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int NearestMesh()
        {
            int s = 0;
            for (int i = 0; i < N; i++)
            {
                var v = new LeafCounter();
                var c = points[i] * 1.5f + new V3(0f, 0.8f, 0f);
                ShapeTraverse.Nearest(store, store[mesh], new Aabb(c - new V3(0.3f), c + new V3(0.3f)), 1f, ref v);
                s += v.Leaves;
            }
            return s;
        }
    }

    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class BvhBench
    {
        [Params(256, 4096)]
        public int Count;

        Aabb* bounds;
        int* ids;
        Bvh tree;
        Bvh indexed;
        Aabb* ground;
        int* groundIds;
        V3* origins;

        [GlobalSetup]
        public void Setup()
        {
            bounds = Data.Alloc<Aabb>(Count);
            ids = Data.Alloc<int>(Count);
            ulong s = 0x9E3779B97F4A7C15ul;
            float spread = MathF.Sqrt(Count) * 1.5f;
            for (int i = 0; i < Count; i++)
            {
                var c = Data.Vector(ref s, spread);
                var e = M.Abs(Data.Vector(ref s, 0.5f)) + new V3(0.25f);
                bounds[i] = new Aabb(c - e, c + e);
                ids[i] = i;
            }
            origins = Data.Vectors(0x2545F4914F6CDD1Dul, spread);
            tree = Bvh.Create(Count);
            tree.BuildIndexed(bounds, ids, Count);
            ground = Data.Alloc<Aabb>(Count + 1);
            groundIds = Data.Alloc<int>(Count + 1);
            for (int i = 0; i < Count; i++)
            {
                ground[i] = bounds[i];
                groundIds[i] = i;
            }
            ground[Count] = new Aabb(new V3(-spread, -spread - 1f, -spread), new V3(spread, -spread, spread));
            groundIds[Count] = Count;
            indexed = Bvh.Create(Count + 1);
            indexed.Indexed = true;
            indexed.BuildIndexed(ground, groundIds, Count + 1);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            tree.Dispose();
            indexed.Dispose();
            Data.Free(ground);
            Data.Free(groundIds);
            Data.Free(bounds);
            Data.Free(ids);
            Data.Free(origins);
        }

        [Benchmark]
        public int CreateBuildDispose()
        {
            var t = Bvh.Create(Count);
            t.Build(bounds, ids, Count);
            int n = t.NodeCount;
            t.Dispose();
            return n;
        }

        [Benchmark]
        public int BuildIndexed()
        {
            tree.BuildIndexed(bounds, ids, Count);
            return tree.NodeCount;
        }

        [Benchmark]
        public float Refit()
        {
            tree.Refit(bounds);
            return tree.Cost;
        }

        [Benchmark]
        public float RefitKernel() => Bvh.Refit(tree.Nodes.Ptr, tree.Nodes.Length, tree.Items.Ptr, bounds);

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int Overlap()
        {
            int s = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var c = new ItemCounter();
                tree.Overlap(new Aabb(origins[i] - new V3(1f), origins[i] + new V3(1f)), ref c);
                s += c.Items;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int Sweep()
        {
            int s = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var c = new ItemCounter();
                tree.Sweep(origins[i], origins[(i * 7) & (Data.N - 1)] - origins[i], new V3(0.2f), 1f, ref c);
                s += c.Items;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int OverlapPruned()
        {
            int s = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var c = new ItemCounter();
                indexed.OverlapPruned(new Aabb(origins[i] - new V3(1f), origins[i] + new V3(1f)), ref c);
                s += c.Items;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = Data.N)]
        public int SweepPruned()
        {
            int s = 0;
            for (int i = 0; i < Data.N; i++)
            {
                var c = new ItemCounter();
                indexed.SweepPruned(origins[i], new V3(0f, -2f, 0f), new V3(0.2f), 1f, ref c);
                s += c.Items;
            }
            return s;
        }
    }
}
