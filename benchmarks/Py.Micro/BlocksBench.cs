using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class BlocksBench
    {
        const int N = Data.N;
        const int Swords = 256;
        Pose* bones, locals, worlds;
        V3* points;
        World w;
        Cloth rope;
        ClothJob job;
        byte counter;

        [GlobalSetup]
        public void Setup()
        {
            bones = Data.Alloc<Pose>(N);
            locals = Data.Alloc<Pose>(N);
            worlds = Data.Alloc<Pose>(N);
            var q = Data.Rotations(0x3C6EF372FE94F82Aul);
            var r = Data.Rotations(0xA54FF53A5F1D36F1ul);
            var a = Data.Vectors(0x9E3779B97F4A7C15ul, 4f);
            var b = Data.Vectors(0x2545F4914F6CDD1Dul, 1f);
            points = Data.Vectors(0x14057B7EF767814Ful, 4f);
            for (int i = 0; i < N; i++)
            {
                bones[i] = new Pose(q[i], a[i]);
                locals[i] = new Pose(r[i], b[i]);
                worlds[i] = bones[i] * locals[i];
            }
            Data.Free(q);
            Data.Free(r);
            Data.Free(a);
            Data.Free(b);
            w = World.Create(Swords + 4);
            int blade = w.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 0.05f, 0.05f), Q.Identity);
            for (int i = 0; i < Swords; i++) w.AddKinematic(blade, new Pose(Q.Identity, new V3(i * 2f, 1f, 0f)), Filter.Default);
            w.UpdateBroadphase();
            rope = Cloth.Create(4096, 8192);
            for (int k = 0; k < 64; k++)
            {
                var range = rope.Rope(new V3(k, 5f, 0f), new V3(k, 5f, 6f), 60, 1f, 0f, 0.02f);
                rope.Bend(range, 1e-4f);
                rope.Pin(range.First, new V3(k, 5f, 0f));
            }
            job = rope.Begin(w, 1f / 60f, 8, default);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(bones);
            Data.Free(locals);
            Data.Free(worlds);
            Data.Free(points);
            rope.Dispose();
            w.Dispose();
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float At()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Attach.At(bones[i], locals[i]).pos.x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Offset()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Attach.Offset(bones[i], worlds[i]).pos.x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Velocity()
        {
            float s = 0f;
            for (int i = 0; i < N; i++)
            {
                Attach.Velocity(bones[i], worlds[i], points[i], 1f / 60f, out var lin, out var ang);
                s += lin.x + ang.y;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float PointVelocity()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Attach.PointVelocity(points[i], bones[i].pos, locals[i].pos, worlds[i].pos).x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public float Reach()
        {
            float s = 0f;
            for (int i = 0; i < N; i++) s += Attach.Reach(new Aabb(-points[i], points[i] + locals[i].pos), bones[i].pos);
            return s;
        }

        [Benchmark(OperationsPerInvoke = Swords)]
        public void Follow()
        {
            for (int i = 0; i < Swords; i++) w.Follow(i, bones[i], 1f / 60f);
        }

        [Benchmark(OperationsPerInvoke = Swords)]
        public float VelocityAt()
        {
            float s = 0f;
            for (int i = 0; i < Swords; i++) s += w.VelocityAt(i, points[i]).x;
            return s;
        }

        [Benchmark(OperationsPerInvoke = 64 * 59)]
        public void Bends() => ClothKernels.Bends(job, job.Bends, job.BendCount, job.InvH2);

        [Benchmark]
        public int BendRope()
        {
            var c = Cloth.Create(64, 64);
            var range = c.Rope(V3.Zero, new V3(0f, 0f, 6f), 60, 1f, 0f);
            int n = c.Bend(range, 0f) + c.AddBend(0, 1, 2, 0f);
            c.Dispose();
            return n;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public int InputEvents()
        {
            int s = 0;
            byte seen = counter;
            for (int i = 0; i < N; i++)
            {
                counter = InputEvent.Press(counter);
                s += InputEvent.Presses(counter, seen);
                s += InputEvent.Consume(counter, ref seen) ? 1 : 0;
            }
            return s;
        }

        [Benchmark(OperationsPerInvoke = N)]
        public byte Builders()
        {
            byte s = 0;
            for (int i = 0; i < N; i++)
            {
                s += Joint.Servo(i, bones[i], i + 1, locals[i], 0.1f, 10f, 1f, 5f).EnableDrive;
                s += Joint.Dof(i, bones[i], i + 1, locals[i], JointLocks.Planar).Locks;
            }
            return s;
        }
    }
}
