using System;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using System.Threading;

namespace Py.Bench
{
    static unsafe class WorldMemoryBench
    {
        static long live;
        static long peak;
        static long allocations;

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void* Allocate(nuint bytes, nuint alignment)
        {
            var p = (byte*)NativeMemory.AlignedAlloc(bytes + alignment, alignment) + alignment;
            ((nuint*)p)[-1] = bytes;
            ((nuint*)p)[-2] = alignment;
            Interlocked.Increment(ref allocations);
            long size = Interlocked.Add(ref live, (long)bytes);
            long old = Interlocked.Read(ref peak);
            while (size > old && Interlocked.CompareExchange(ref peak, size, old) != old)
                old = Interlocked.Read(ref peak);
            return p;
        }

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void Free(void* p)
        {
            Interlocked.Add(ref live, -(long)((nuint*)p)[-1]);
            NativeMemory.AlignedFree((byte*)p - ((nuint*)p)[-2]);
        }

        static void Populate(ref World w, int moving, int fixedBodies)
        {
            if (moving == 0) return;
            w.Solver.SleepVelocity = -1f;
            int floor = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.5f);
            for (int i = 1; i < fixedBodies; i++)
                w.AddStatic(ball, new Pose(Q.Identity, new V3((i % 64) * 2, 0.5f, (i / 64) * 2 + 40)), Filter.Default);
            for (int i = 0; i < moving; i++)
                w.AddDynamic(ball, new Pose(Q.Identity, new V3((i % 32) * 2, 0.5f, (i / 32) * 2)), 1f, Filter.Default);
        }

        static void Step(World[] worlds, int workers)
        {
            for (int i = 0; i < worlds.Length; i++) worlds[i].Step(workers);
        }

        public static int Run(string[] args)
        {
            string name = args.Length > 1 ? args[1] : "small";
            var (capacity, moving, fixedBodies) = name switch
            {
                "empty" => (1024, 0, 0),
                "small" => (16, 8, 1),
                "default" => (1024, 8, 1),
                "sparse" => (4096, 8, 4088),
                "busy" => (512, 511, 1),
                _ => throw new ArgumentException("Use empty, small, default, sparse or busy")
            };
            int count = args.Length > 2 ? int.Parse(args[2]) : name is "busy" or "sparse" ? 8 : 128;
            int ticks = args.Length > 3 ? int.Parse(args[3]) : 256;
            int workers = args.Length > 4 ? int.Parse(args[4]) : 1;
            if (count < 1 || ticks < 1 || workers < 1 || workers > World.MaxWorkers) return 1;
            var worlds = new World[count];
            var samples = new long[ticks];
            int failures = 0;
            live = peak = allocations = 0;
            PyMemory.SetAllocator(&Allocate, &Free);
            try
            {
                for (int i = 0; i < count; i++) worlds[i] = World.Create(capacity);
                long created = live;
                for (int i = 0; i < count; i++) Populate(ref worlds[i], moving, fixedBodies);
                for (int t = 0; t < 32; t++) Step(worlds, workers);
                long warmed = live, initialPeak = peak, calls = allocations;
                peak = live;
                long managed = GC.GetAllocatedBytesForCurrentThread();
                for (int t = 0; t < ticks; t++)
                {
                    long start = Stopwatch.GetTimestamp();
                    Step(worlds, workers);
                    samples[t] = Stopwatch.GetTimestamp() - start;
                }
                managed = GC.GetAllocatedBytesForCurrentThread() - managed;
                long warmAllocations = allocations - calls, extra = peak - warmed;
                Array.Sort(samples);
                ulong digest = worlds[0].Digest();
                for (int i = 0; i < count; i++)
                    if (worlds[i].Digest() != digest || worlds[i].ContactPointCount != moving || worlds[i].Tick != ticks + 32) failures++;
                double ns = 1e9 / Stopwatch.Frequency / count;
                Console.WriteLine($"{name} worlds={count} workers={workers} ticks={ticks} digest={digest:X16}");
                Console.WriteLine($"created_B={created} retained_B={warmed} peak_B={initialPeak} warm_extra_B={extra} warm_allocs={warmAllocations} managed_B={managed}");
                Console.WriteLine($"ns_per_step={samples[ticks / 2] * ns:F2} p99_ns={samples[(int)(ticks * 0.99)] * ns:F2} worst_ns={samples[ticks - 1] * ns:F2}");
            }
            finally
            {
                for (int i = 0; i < count; i++) worlds[i].Dispose();
                PyMemory.ResetAllocator();
            }
            if (live != 0 || PyMemory.Live != 0) failures++;
            return failures == 0 ? 0 : 1;
        }
    }
}
