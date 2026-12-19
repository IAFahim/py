using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class BulletBench
    {
        const int Count = 1000;

        World w;
        World plain;
        BulletPath* paths;
        BulletHit* hits;
        SolverBody* solver;
        BodyState* states;
        Buf<BulletPath> gathered;
        byte* snap;
        byte* plainSnap;
        int first;
        int plate;
        int round;

        static World Build(bool bullets, out int first)
        {
            var w = World.Create(2 * Count + 16);
            w.Gravity = default;
            int plate = w.Shapes.AddBox(V3.Zero, new V3(0.005f, 0.6f, 0.6f), Q.Identity);
            int round = w.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.01f, 0.01f), Q.Identity);
            for (int i = 0; i < Count; i++)
            {
                float y = (i / 40) * 1.5f, z = (i % 40) * 1.5f;
                w.AddStatic(plate, new Pose(Q.Identity, new V3(3f + (i % 9) * 0.25f, y, z)), Filter.Default);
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
            plate = w.Bodies[0].Shape;
            round = w.Bodies[first].Shape;
            paths = Data.Alloc<BulletPath>(Count);
            hits = Data.Alloc<BulletHit>(Count);
            solver = Data.Alloc<SolverBody>(Count + 1);
            states = Data.Alloc<BodyState>(Count + 1);
            float dt = w.FixedDelta;
            for (int i = 0; i < Count; i++)
            {
                int b = first + i;
                var p = w.Bodies[b].Pose;
                var m = w.Motions[b];
                paths[i] = new BulletPath { Body = b, Com0 = p.pos, Com1 = p.pos + m.Linear * dt, Rot0 = p.rot, Turn = m.Angular * dt };
                solver[i + 1] = new SolverBody { Body = b, Com = paths[i].Com1, Rot = p.rot, Rot0 = p.rot, Moves = 1 };
                states[i + 1] = new BodyState { Dp = m.Linear * dt, Th = paths[i].Turn };
            }
            gathered = new Buf<BulletPath>(Count);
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
            Data.Free(states);
            Data.Free(snap);
            Data.Free(plainSnap);
            gathered.Dispose();
            w.Dispose();
            plain.Dispose();
        }

        [Benchmark]
        public int SweepThousandBullets() => Bullets.Sweep(w.BulletScene, paths, 0, Count, hits);

        [Benchmark]
        public bool SweepOneBullet() => Bullets.SweepOne(w.BulletScene, paths[7], out hits[7]);

        [Benchmark]
        public bool CastAgainstPlate()
        {
            ref var s = ref w.Shapes.Shapes.Ptr[round];
            ref var t = ref w.Shapes.Shapes.Ptr[plate];
            return Bullets.Cast(w.Shapes, s, new Pose(Q.Identity, new V3(0f, 0f, 0f)), new V3(5f, 0f, 0f), new V3(5f, 0f, 0f), t, w.Bodies[0].Pose, true, Bullets.DefaultSlop, 1f, out _);
        }

        [Benchmark]
        public int GatherThousand()
        {
            gathered.Clear();
            return Bullets.Gather(w.Bodies.Ptr, solver, states, 1, Count + 1, ref gathered);
        }

        [Benchmark]
        public void ApplyThousand() => Bullets.Apply(plain.Bodies.Ptr, hits, Count);

        [Benchmark]
        public int CountBullets() => Bullets.Count(w.Bodies.Ptr, w.BodyCount);

        [Benchmark]
        public int RecountBullets() => w.RecountBullets();

        [Benchmark]
        public int ToggleBullet()
        {
            w.SetBullet(first, false);
            w.SetBullet(first, true);
            return w.BulletCount + (w.IsBullet(first) ? 1 : 0);
        }

        [Benchmark]
        public float SceneOf() => w.BulletScene.Slop;

        [Benchmark]
        public void RestoreStepThousandBullets()
        {
            w.Restore(snap);
            w.Step();
        }

        [Benchmark(Baseline = true)]
        public void RestoreStepNoBullets()
        {
            plain.Restore(plainSnap);
            plain.Step();
        }
    }
}
