using System;
using System.Diagnostics;
using System.Runtime.InteropServices;

namespace Py.Tour;

public static unsafe class Scale
{
    public static void Boxes(Stop stop, bool quick)
    {
        int count = quick ? 300 : 1000;
        int active = quick ? 120 : 240;
        var world = Scenes.Pile(count, 10);
        try
        {
            Scenes.Sleepy(ref world);
            var times = new double[active];
            long allocated = 0;
            int pairs = 0, points = 0;
            for (int t = 0; t < active; t++)
            {
                long before = GC.GetAllocatedBytesForCurrentThread();
                long t0 = Stopwatch.GetTimestamp();
                world.Step();
                times[t] = Tour.ElapsedMs(t0);
                pairs = Math.Max(pairs, world.ManifoldCount);
                points = Math.Max(points, world.ContactPointCount);
                if (t >= active / 2) allocated += GC.GetAllocatedBytesForCurrentThread() - before;
            }

            int warm = active - 30;
            var warmTimes = new double[warm];
            Array.Copy(times, 30, warmTimes, 0, warm);
            stop.Line($"{count:N0} tumbling crates landing in a heap: {Tour.Ms(Tour.Median(warmTimes, warm))} per step (median of ticks 30 to {active}), up to {pairs:N0} touching pairs and {points:N0} contact points");
            stop.Check(allocated == 0, $"no managed memory allocated by warm steps ({allocated} bytes over {active - active / 2} steps)");

            int settle = 0;
            while (world.AwakeCount > 0 && settle < 3600)
            {
                world.Step();
                settle++;
            }

            var sleeping = new double[60];
            for (int t = 0; t < sleeping.Length; t++)
            {
                long t0 = Stopwatch.GetTimestamp();
                world.Step();
                sleeping[t] = Tour.ElapsedMs(t0);
            }

            stop.Line($"the heap fell asleep {(active + settle) / 60.0:0.0} s in; a sleeping step then costs {Tour.Ms(Tour.Median(sleeping, sleeping.Length))}");
            stop.Check(world.AwakeCount == 0, "every crate in the settled heap is asleep");
            Rays(stop, ref world, quick ? 20_000 : 100_000);
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Rays(Stop stop, ref World world, int count)
    {
        world.UpdateBroadphase();
        var inputs = (RayCastInput*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastInput)));
        var hits = (RayCastHit*)NativeMemory.Alloc((nuint)(count * sizeof(RayCastHit)));
        try
        {
            int side = (int)MathF.Sqrt(count);
            for (int i = 0; i < count; i++)
            {
                float x = -7f + 14f * (i % side) / side;
                float z = -7f + 14f * (i / side % side) / side;
                inputs[i] = new RayCastInput { Origin = new V3(x, 30f, z), Direction = new V3(0.05f, -1f, 0.03f), MaxDistance = 40f, Filter = Filter.Default, IgnoreBody = -1 };
            }

            world.CastRays(inputs, hits, 0, count);
            long before = GC.GetAllocatedBytesForCurrentThread();
            long t0 = Stopwatch.GetTimestamp();
            world.CastRays(inputs, hits, 0, count);
            double batchMs = Tour.ElapsedMs(t0);
            long allocated = GC.GetAllocatedBytesForCurrentThread() - before;
            int onCrates = 0;
            for (int i = 0; i < count; i++) if (hits[i].Body > 0) onCrates++;
            t0 = Stopwatch.GetTimestamp();
            int single = 0;
            for (int i = 0; i < count; i++)
            {
                var ray = new RayInput(inputs[i].Origin, inputs[i].Origin + inputs[i].Direction * inputs[i].MaxDistance, Filter.Default);
                if (world.CastRay(ray, out RayHit hit) && hit.Body > 0) single++;
            }

            double singleMs = Tour.ElapsedMs(t0);
            stop.Line($"{count:N0} rays into the heap: {Tour.Ms(batchMs)} as one batch ({count / batchMs / 1000.0:0.0} million rays per second), {Tour.Ms(singleMs)} one at a time");
            stop.Line($"{onCrates:N0} rays hit a crate, the rest hit the ground");
            stop.Check(onCrates == single && onCrates > count / 4, "the batch and the one-at-a-time rays agree on what they hit");
            stop.Check(allocated == 0, "the ray batch allocates no managed memory");
        }
        finally
        {
            NativeMemory.Free(inputs);
            NativeMemory.Free(hits);
        }
    }
}
