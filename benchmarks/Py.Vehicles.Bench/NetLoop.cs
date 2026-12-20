using System;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    static unsafe class NetLoop
    {
        static long live, calls;

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void* Allocate(nuint bytes, nuint alignment)
        {
            byte* p = (byte*)NativeMemory.AlignedAlloc(bytes + alignment, alignment) + alignment;
            ((nuint*)p)[-1] = bytes;
            ((nuint*)p)[-2] = alignment;
            live += (long)bytes;
            calls++;
            return p;
        }

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void Free(void* p)
        {
            live -= (long)((nuint*)p)[-1];
            NativeMemory.AlignedFree((byte*)p - ((nuint*)p)[-2]);
        }

        public static int Run(int kib)
        {
            if (PyMemory.Custom || !PyMemory.SetAllocator(&Allocate, &Free)) return 1;
            try
            {
                foreach (int clients in new[] { 1, 4, 8 })
                {
                    if (!Measure(clients, kib) || live != 0) return 1;
                }
            }
            finally { PyMemory.ResetAllocator(); }
            return 0;
        }

        static bool Measure(int clients, int kib)
        {
            const int warm = 160, ticks = 512;
            var settings = VehicleNetSettings.Production(kib * 1024, NetScene.Dt, 50, 600);
            var link = NetLinkSettings.Lossless(3, 1200, 96);
            link.Jitter = 2;
            link.Loss = 0.05f;
            var times = new long[ticks];
            using var harness = new NetHarness(8, clients, link, link, settings);
            for (int i = 0; i < warm; i++) harness.TickAdaptive();
            long before = calls;
            long managed = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < ticks; i++)
            {
                long start = Stopwatch.GetTimestamp();
                harness.TickAdaptive();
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
            Console.WriteLine($"clients={clients} budget_KiB={kib} median_us={times[ticks / 2] * us:F2} p99_us={times[(int)(ticks * 0.99)] * us:F2} live_B={live} managed_B={managed} warm_allocs={allocations} resim={resim} entity_B={harness.Server.EntityBytes} digest={digest:X16}");
            return managed == 0 && resim > 0 && harness.ServerTick == warm + ticks;
        }
    }
}
