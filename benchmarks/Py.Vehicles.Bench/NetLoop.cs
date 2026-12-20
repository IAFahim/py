using System;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    static unsafe class NetLoop
    {
        static long live, peak, calls;

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void* Allocate(nuint bytes, nuint alignment)
        {
            byte* p = (byte*)NativeMemory.AlignedAlloc(bytes + alignment, alignment) + alignment;
            ((nuint*)p)[-1] = bytes;
            ((nuint*)p)[-2] = alignment;
            live += (long)bytes;
            peak = Math.Max(peak, live);
            calls++;
            return p;
        }

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void Free(void* p)
        {
            live -= (long)((nuint*)p)[-1];
            NativeMemory.AlignedFree((byte*)p - ((nuint*)p)[-2]);
        }

        public static int Run(int kib, bool steady, bool grow)
        {
            if (PyMemory.Custom || !PyMemory.SetAllocator(&Allocate, &Free)) return 1;
            try
            {
                foreach (int clients in new[] { 1, 4, 8 })
                {
                    if (!Measure(clients, kib, steady, grow) || live != 0) return 1;
                }
            }
            finally { PyMemory.ResetAllocator(); }
            return 0;
        }

        static long PredictionBytes(NetHarness harness)
        {
            long total = 0;
            foreach (ref var client in harness.Clients.AsSpan()) total += client.Predicted.Data.Capacity;
            return total;
        }

        static void Tick(NetHarness harness, bool steady)
        {
            if (!steady)
            {
                harness.TickAdaptive();
                return;
            }
            harness.ReceiveAtServer();
            harness.Server.Step();
            harness.SendSnapshots();
            for (int i = 0; i < harness.Clients.Length; i++)
            {
                harness.ReceiveAtClient(i);
                harness.Clients[i].Step(default);
                harness.SendInput(i);
            }
            harness.Time++;
        }

        static bool Measure(int clients, int kib, bool steady, bool grow)
        {
            const int warm = 160, ticks = 512;
            var settings = VehicleNetSettings.Production(kib * 1024, NetScene.Dt, 50, 600);
            settings.GrowPredictionHistory = grow;
            var link = NetLinkSettings.Lossless(3, 1200, 96);
            if (!steady)
            {
                link.Jitter = 2;
                link.Loss = 0.05f;
            }
            peak = 0;
            var times = new long[ticks];
            using var harness = new NetHarness(8, clients, link, link, settings);
            for (int i = 0; i < warm; i++) Tick(harness, steady);
            long reserved = PredictionBytes(harness);
            long before = calls;
            long managed = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < ticks; i++)
            {
                long start = Stopwatch.GetTimestamp();
                Tick(harness, steady);
                times[i] = Stopwatch.GetTimestamp() - start;
            }
            managed = GC.GetAllocatedBytesForCurrentThread() - managed;
            long allocations = calls - before;
            Array.Sort(times);
            double us = 1e6 / Stopwatch.Frequency;
            ulong digest = harness.Server.Sim.Digest();
            long resim = 0;
            foreach (ref var client in harness.Clients.AsSpan())
            {
                if (!client.Synced || client.CaptureFailures != 0)
                {
                    Console.Error.WriteLine($"Client {client.Car} synced={client.Synced} capture_failures={client.CaptureFailures} budget_KiB={kib}");
                    return false;
                }
                digest = (digest * 31) ^ client.Sim.Digest();
                resim += client.ResimTicks;
            }
            long prediction = PredictionBytes(harness);
            Console.WriteLine($"clients={clients} budget_KiB={kib} median_us={times[ticks / 2] * us:F2} p99_us={times[(int)(ticks * 0.99)] * us:F2} live_B={live} managed_B={managed} warm_allocs={allocations} resim={resim} entity_B={harness.Server.EntityBytes} digest={digest:X16} peak_B={peak} prediction_B={prediction} warm_prediction_growth_B={prediction - reserved} steady={steady} grow={grow}");
            return managed == 0 && (!steady || allocations == 0) && resim > 0 && harness.ServerTick == warm + ticks;
        }
    }
}
