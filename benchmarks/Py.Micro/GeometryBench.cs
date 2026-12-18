using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class GeometryBench
    {
        const int N = Data.N;
        V3* a, b, inv;
        Aabb* boxes;
        Pose* poses, others;
        Filter* filters;
        Material* materials;
        ShapeStore store;
        Convex box, hull;

        [GlobalSetup]
        public void Setup()
        {
            a = Data.Vectors(0x9E3779B97F4A7C15ul, 4f);
            b = Data.Vectors(0x2545F4914F6CDD1Dul, 4f);
            inv = Data.Alloc<V3>(N);
            var u = Data.Units(0x1234567887654321ul);
            for (int i = 0; i < N; i++) inv[i] = new V3(1f / u[i].x, 1f / u[i].y, 1f / u[i].z);
            Data.Free(u);
            boxes = Data.Boxes(0x5851F42D4C957F2Dul, 3f);
            poses = Data.Poses(0x3C6EF372FE94F82Aul, 5f);
            others = Data.Poses(0xA54FF53A5F1D36F1ul, 5f);
            filters = Data.Alloc<Filter>(N);
            materials = Data.Alloc<Material>(N);
            ulong s = 0x6A09E667F3BCC908ul;
            for (int i = 0; i < N; i++)
            {
                Data.Next(ref s);
                filters[i] = new Filter((uint)s, (uint)(s >> 32), (int)(s >> 61) - 3);
                materials[i] = new Material { Friction = 0.2f + (i & 7) * 0.1f, Restitution = (i & 3) * 0.2f, FrictionCombine = (CombinePolicy)(i & 3), RestitutionCombine = (CombinePolicy)((i >> 2) & 3) };
            }
            store = ShapeStore.Create();
            int boxId = store.AddBox(V3.Zero, new V3(1f, 0.5f, 2f), Q.Identity);
            var pts = stackalloc V3[12];
            ulong h = 0xBB67AE8584CAA73Bul;
            for (int i = 0; i < 12; i++) pts[i] = Data.Vector(ref h, 1.5f);
            int hullId = store.AddConvexHull(new System.ReadOnlySpan<V3>(pts, 12));
            box = Convex.FromShape(store, store[boxId], poses[0]);
            hull = Convex.FromShape(store, store[hullId], poses[1]);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(a);
            Data.Free(b);
            Data.Free(inv);
            Data.Free(boxes);
            Data.Free(poses);
            Data.Free(others);
            Data.Free(filters);
            Data.Free(materials);
            store.Dispose();
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbUnion()
        {
            var acc = boxes[0];
            for (int i = 1; i < N; i++) acc = Aabb.Union(acc, boxes[i]);
            return Data.Sum(acc.max - acc.min);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbInclude()
        {
            var acc = Aabb.Empty;
            for (int i = 0; i < N; i++) acc.Include(a[i]);
            return Data.Sum(acc.max - acc.min);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbExpanded()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += boxes[i].Expanded(0.25f).max;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int AabbOverlaps()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += boxes[i].Overlaps(boxes[(i * 13) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int AabbContains()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += boxes[i].Contains(a[i]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbTransform()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += Aabb.Transform(poses[i], boxes[i]).max;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbRayHit()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
                if (boxes[i].RayHit(a[(i * 5) & (N - 1)] * 3f, inv[i], 10f, out float tEnter)) s += tEnter;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbRayHitAboveBelow()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
            {
                var o = a[(i * 5) & (N - 1)] * 3f;
                if (boxes[i].RayHit(o, o, inv[i], 10f, out float tEnter)) s += tEnter;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float AabbRayAboveBelow()
        {
            V3 s = default;
            for (int i = 0; i < N; i++)
            {
                var d = new V3(a[i].x, 0f, a[i].z);
                var invDir = new V3(1f / d.x, 1f / d.y, 1f / d.z);
                s += Aabb.RayAbove(b[i], invDir) - Aabb.RayBelow(b[i], invDir);
            }
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int FilterIsEnabled()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += Filter.IsEnabled(filters[i], filters[(i * 7) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public uint FilterUnion()
        {
            var acc = Filter.Zero;
            for (int i = 0; i < N; i++) acc = Filter.Union(acc, filters[i]);
            return acc.BelongsTo ^ acc.CollidesWith;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int FilterEquals()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += filters[i].Equals(filters[(i * 7) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MaterialCombine()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
            {
                ref var m = ref materials[i];
                ref var o = ref materials[(i * 7) & (N - 1)];
                s += Material.Combine(m.Friction, o.Friction, m.FrictionCombine, o.FrictionCombine);
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int MaterialEquals()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += materials[i].Equals(materials[(i * 8) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float PoseInverseApply()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += poses[i].InverseApply(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float PoseInverseRotate()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += poses[i].InverseRotate(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float PoseInverse()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += poses[i].Inverse().pos;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float PoseTimesPose()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += (poses[i] * others[i]).pos;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int PoseEquals()
        {
            int s = 0;
            for (int i = 0; i < N; i++) s += poses[i].Equals(poses[(i * 7) & (N - 1)]) ? 1 : 0;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ConvexPoint()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += Convex.Point(a[i], 0.5f).P0;
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ConvexSupportBox()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += box.Support(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ConvexSupportHull()
        {
            V3 s = default;
            for (int i = 0; i < N; i++) s += hull.Support(a[i]);
            return Data.Sum(s);
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointBall()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Ball(i, a[i], i + 1, b[i]).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointDistance()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Distance(i, a[i], i + 1, b[i], 0.5f, 2f).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointRope()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Rope(i, a[i], i + 1, b[i], 2f).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointHinge()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Hinge(i, poses[i], i + 1, others[i]).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointHingeLimited()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Hinge(i, poses[i], i + 1, others[i], -0.5f, 0.5f).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointFixed()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Fixed(i, poses[i], i + 1, others[i]).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointPrismatic()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Prismatic(i, poses[i], i + 1, others[i]).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float JointPrismaticLimited()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Joint.Prismatic(i, poses[i], i + 1, others[i], -0.5f, 0.5f).BodyB;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float CapsuleMass()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += ShapeStore.CapsuleMass(a[i], b[i], 0.3f).Volume;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float MotionFromMass()
        {
            var mp = ShapeStore.CapsuleMass(V3.Zero, V3.Up, 0.3f);
            float s = 0f;
            for (int i = 0; i < N; i++) s += Motion.FromMass(mp, 1f + (i & 15)).InvMass;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float ContactsGetSet()
        {
            Manifold m = default;
            float s = 0f;
            for (int i = 0; i < N; i++)
            {
                Contacts.Set(ref m, i & 3, new ContactPoint { Position = a[i], Distance = -0.01f * (i & 7), Feature = i });
                s += Contacts.Get(m, (i + 1) & 3).Distance;
            }
            return s;
        }
    }
}
