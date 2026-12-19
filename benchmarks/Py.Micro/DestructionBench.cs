using System;
using System.Runtime.InteropServices;
using BenchmarkDotNet.Attributes;
using Py;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class FractureBench
    {
        ShapeStore shapes;

        [GlobalSetup]
        public void Setup() => shapes = ShapeStore.Create();

        [GlobalCleanup]
        public void Cleanup() => shapes.Dispose();

        [Benchmark]
        public int Bricks32()
        {
            var f = Fracture.Bricks(ref shapes, new V3(2f, 1.5f, 0.25f), 8, 4, 1, 600f);
            int n = f.Pieces.Length;
            f.Dispose();
            return n;
        }

        [Benchmark]
        public int Voronoi32()
        {
            var f = Fracture.Voronoi(ref shapes, new V3(2f, 1.5f, 0.25f), 32, 1234u, 600f);
            int n = f.Pieces.Length;
            f.Dispose();
            return n;
        }
    }

    [MemoryDiagnoser]
    public unsafe class DestructiblesBench
    {
        const int Count = 1000;

        World crowd;
        Destructibles store;
        World wall;
        Destructibles walls;
        byte* snap;
        int wallBody;
        ulong sink;

        [GlobalSetup]
        public void Setup()
        {
            crowd = World.Create(Count + 64);
            int g = crowd.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
            crowd.AddStatic(g, Pose.Identity, Filter.Default);
            store = Destructibles.Create(Count, Count * 8);
            store.Reserve(Count, Count * 8, 64);
            var crate = DestructibleDesc.Default(500f);
            crate.Dynamic = 1;
            var f = Fracture.Bricks(ref crowd.Shapes, new V3(0.5f), 2, 2, 2, 20f);
            for (int i = 0; i < Count; i++) store.Add(ref crowd, f, new Pose(Q.Identity, new V3((i % 32) * 1.5f, 0.5f, (i / 32) * 1.5f)), crate);
            f.Dispose();
            for (int i = 0; i < 120; i++)
            {
                crowd.Step();
                store.Update(ref crowd);
            }
            snap = (byte*)NativeMemory.Alloc((nuint)store.SnapshotSize);
            store.Capture(snap);

            wall = World.Create(256);
            int wg = wall.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
            wall.AddStatic(wg, Pose.Identity, Filter.Default);
            walls = Destructibles.Create(4, 64);
            var wf = Fracture.Voronoi(ref wall.Shapes, new V3(2f, 1.5f, 0.25f), 32, 77u, 600f);
            walls.Add(ref wall, wf, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), DestructibleDesc.Default(300f));
            wf.Dispose();
            wallBody = walls[0].Body;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            NativeMemory.Free(snap);
            store.Dispose();
            crowd.Dispose();
            walls.Dispose();
            wall.Dispose();
        }

        [Benchmark]
        public int UpdateNoBreak()
        {
            store.Update(ref crowd);
            return crowd.Events.Length;
        }

        [Benchmark]
        public int Explode()
        {
            store.Explode(crowd, new Explosion { Center = new V3(24f, 0.5f, 24f), Radius = 4f, InnerRadius = 1f, Impulse = 10f, Falloff = Falloff.Linear, Filter = Filter.Default });
            int n = store.Hits.Length;
            store.Update(ref crowd);
            return n;
        }

        [Benchmark]
        public int Find()
        {
            int n = 0;
            for (int i = 0; i < Count; i++) n += store.Find(store[i].Body) >= 0 && store[i].IsIntact ? 1 : 0;
            return n + store.Count;
        }

        [Benchmark]
        public void Capture() => store.Capture(snap);

        [Benchmark]
        public void Restore() => store.Restore(snap);

        [Benchmark]
        public ulong Digest() => sink = store.Digest() ^ (ulong)store.SnapshotSize;

        [Benchmark]
        public int BreakAndRepair32()
        {
            walls.Hit(new DestructionHit { Body = wallBody, Point = new V3(0f, 1.5f, -0.25f), Impulse = 1000f });
            walls.Update(ref wall);
            int n = walls.Breaks.Length;
            walls.Repair(ref wall, 0, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)));
            wallBody = walls[0].Body;
            return n;
        }

        [Benchmark]
        public int RemovePiecesAfterBreak()
        {
            walls.Hit(new DestructionHit { Body = wallBody, Point = new V3(0f, 1.5f, -0.25f), Impulse = 1000f });
            walls.Update(ref wall);
            walls.RemovePieces(ref wall, 0);
            walls.Repair(ref wall, 0, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)));
            wallBody = walls[0].Body;
            return walls.Count;
        }

        [Benchmark]
        public float Kernels()
        {
            int* a = stackalloc int[8];
            for (int i = 0; i < 8; i++) a[i] = 7 - i;
            DestructionKernels.SortInts(a, 8);
            var e = new Explosion { Radius = 4f, InnerRadius = 1f, Falloff = Falloff.InverseSquare };
            return DestructionKernels.Load(100f, 0.5f, a[3]) + DestructionKernels.Falloff(e, 4f);
        }

        [Benchmark]
        public int CreateAddDispose()
        {
            var w = World.Create(64);
            var s = Destructibles.Create(4, 64);
            s.Reserve(4, 64, 4);
            var f = Fracture.Bricks(ref w.Shapes, new V3(1f), 2, 2, 2, 10f);
            int id = s.Add(ref w, f, Pose.Identity, DestructibleDesc.Default(10f));
            f.Dispose();
            s.Dispose();
            w.Dispose();
            return id;
        }
    }
}
