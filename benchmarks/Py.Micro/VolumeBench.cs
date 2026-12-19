using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public unsafe class VolumeBench
    {
        const int N = 10000;

        World w;
        VolumeSet water;
        VolumeSet pool;
        VolumeSet wind;
        VolumeSet planet;
        VolumeSet blast;
        VolumeJob waterJob;
        Push* pushes;
        ulong* marks;
        Explosion big;
        Explosion small;

        [GlobalSetup]
        public void Setup()
        {
            w = Scenes.Pile(N, false);
            w.Step();
            var all = new Aabb(new V3(-1e4f), new V3(1e4f));
            water = VolumeSet.Create();
            water.Water.Add(new WaterVolume { Region = all, Up = V3.Up, Surface = 2.5f, Density = 1000f, LinearDrag = 1f, AngularDrag = 1f, Current = new V3(0.5f, 0f, 0f), Filter = Filter.Default });
            pool = VolumeSet.Create();
            pool.Water.Add(new WaterVolume { Region = new Aabb(new V3(-3f, -1f, -3f), new V3(3f, 2.5f, 3f)), Up = V3.Up, Surface = 2.5f, Density = 1000f, LinearDrag = 1f, AngularDrag = 1f, Filter = Filter.Default });
            wind = VolumeSet.Create();
            wind.Wind.Add(new WindVolume { Region = all, Velocity = new V3(8f, 0f, 2f), Drag = 0.4f, Filter = Filter.Default });
            planet = VolumeSet.Create();
            planet.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(0f, -50f, 0f), Radius = 1000f, InnerRadius = 50f, Strength = 9.81f, Falloff = Falloff.InverseSquare, Filter = Filter.Default });
            blast = VolumeSet.Create();
            big = new Explosion { Center = new V3(0f, 1f, 0f), Radius = 100f, Impulse = 5f, Up = V3.Up, UpwardBias = 0.3f, Falloff = Falloff.Linear, Filter = Filter.Default };
            small = new Explosion { Center = new V3(0f, 1f, 0f), Radius = 3f, Impulse = 5f, Up = V3.Up, Falloff = Falloff.InverseSquare, InnerRadius = 0.5f, Filter = Filter.Default };
            waterJob = water.Job(w);
            pushes = Data.Alloc<Push>(N + 64);
            marks = Data.Alloc<ulong>((N + 127) >> 6);
            for (int i = 0; i < (N + 127) >> 6; i++) marks[i] = 0x5555555555555555ul;
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            water.Dispose();
            pool.Dispose();
            wind.Dispose();
            planet.Dispose();
            blast.Dispose();
            Data.Free(pushes);
            Data.Free(marks);
            w.Dispose();
        }

        [Benchmark]
        public void WaterAll() => water.Apply(ref w);

        [Benchmark]
        public void WaterRangeKernel() => VolumeKernels.ApplyRange(waterJob, 0, w.Bodies.Length);

        [Benchmark]
        public void WaterHalfMarked() => VolumeKernels.ApplyMarked(waterJob, marks, (w.Bodies.Length + 63) >> 6, w.Bodies.Length);

        [Benchmark]
        public void WaterSmallPool() => pool.Apply(ref w);

        [Benchmark]
        public void WindAll() => wind.Apply(ref w);

        [Benchmark]
        public void PlanetZoneAll() => planet.Apply(ref w);

        [Benchmark]
        public int ExplosionAll()
        {
            blast.Explode(ref w, big);
            int c = w.Pushes.Length;
            w.Pushes.Clear();
            return c;
        }

        [Benchmark]
        public int ExplosionSmall()
        {
            blast.Explode(ref w, small);
            int c = w.Pushes.Length;
            w.Pushes.Clear();
            return c;
        }

        [Benchmark]
        public int ExplosionRangeKernel() => VolumeKernels.Explode(w, big, 0, w.Bodies.Length, pushes);

        [Benchmark]
        public VolumeJob Job() => water.Job(w);

        [Benchmark]
        public int CreateDispose()
        {
            var s = VolumeSet.Create();
            int c = s.Water.Capacity;
            s.Dispose();
            return c;
        }
    }
}
