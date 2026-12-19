using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class BulletMovingBench
    {
        const int Count = 1000;

        World w;
        World plain;
        BulletPath* paths;
        BulletHit* hits;
        SolverBody* solver;
        BulletJob job;
        byte* snap;
        byte* plainSnap;
        int first;

        static World Build(bool bullets, out int first)
        {
            var w = World.Create(2 * Count + 16);
            w.Gravity = default;
            int plate = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 0.6f, 0.6f), Q.Identity);
            int round = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.01f, 0.01f), Q.Identity);
            for (int i = 0; i < Count; i++)
            {
                float y = (i / 40) * 1.5f, z = (i % 40) * 1.5f;
                w.AddDynamic(plate, new Pose(Q.Identity, new V3(3f + (i % 9) * 0.25f, y, z)), 20f, Filter.Default);
            }
            first = w.BodyCount;
            for (int i = 0; i < Count; i++)
            {
                float y = (i / 40) * 1.5f, z = (i % 40) * 1.5f;
                int b = w.AddDynamic(round, new Pose(M.Normalize(M.EulerXyz(new V3(i * 0.1f, i * 0.2f, i * 0.3f))), new V3(0f, y, z)), 0.01f, Filter.Default);
                w.MotionRef(b).Linear = new V3(300f + i % 17, 0f, 0f);
                w.MotionRef(b).Angular = new V3(i % 13, 50f, i % 5);
                if (bullets) w.SetBullet(b, true);
            }
            w.UpdateBroadphase();
            return w;
        }

        [GlobalSetup]
        public void Setup()
        {
            w = Build(true, out first);
            plain = Build(false, out _);
            paths = Data.Alloc<BulletPath>(Count);
            hits = Data.Alloc<BulletHit>(Count);
            solver = Data.Alloc<SolverBody>(2 * Count + 1);
            float dt = w.FixedDelta;
            for (int i = 0; i < Count; i++)
            {
                int b = first + i;
                var p = w.Bodies[b].Pose;
                var m = w.Motions[b];
                paths[i] = new BulletPath { Body = b, Com0 = p.pos, Com1 = p.pos + m.Linear * dt, Rot0 = p.rot, Turn = m.Angular * dt };
            }
            for (int i = 0; i < 2 * Count; i++) solver[i + 1] = new SolverBody { Body = i, Moves = 1 };
            job = new BulletJob { Scene = w.BulletScene, Paths = paths, Hits = hits, Count = Count };
            Bullets.Sweep(w.BulletScene, paths, 0, Count, hits);
            snap = Data.Alloc<byte>(w.SnapshotSize);
            w.Capture(snap);
            plainSnap = Data.Alloc<byte>(plain.SnapshotSize);
            plain.Capture(plainSnap);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            Data.Free(paths);
            Data.Free(hits);
            Data.Free(solver);
            Data.Free(snap);
            Data.Free(plainSnap);
            w.Dispose();
            plain.Dispose();
        }

        [Benchmark]
        public int SweepThousandVsDynamicPlates() => Bullets.Sweep(w.BulletScene, paths, 0, Count, hits);

        [Benchmark]
        public int SweepOneChunk() => Bullets.SweepChunk(job, 3);

        [Benchmark]
        public int ChunksOfThousand() => Bullets.Chunks(Count);

        [Benchmark]
        public V3 GrowTwoThousand() => Bullets.Grow(w.Bodies.Ptr, w.Shapes.Shapes.Ptr, w.Bounds.Ptr, solver, 1, 2 * Count + 1);

        [Benchmark]
        public void RestoreStepSerial()
        {
            w.Restore(snap);
            w.Step(1);
        }

        [Benchmark]
        public void RestoreStepFourWorkers()
        {
            w.Restore(snap);
            w.Step(4);
        }

        [Benchmark(Baseline = true)]
        public void RestoreStepNoBulletsSerial()
        {
            plain.Restore(plainSnap);
            plain.Step(1);
        }

        [Benchmark]
        public void RestoreStepNoBulletsFourWorkers()
        {
            plain.Restore(plainSnap);
            plain.Step(4);
        }
    }
}
