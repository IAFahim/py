using System;
using System.Diagnostics;
using System.Runtime.CompilerServices;
using System.Runtime.InteropServices;
using Py.Vehicles.Testing;

namespace Py.Vehicles.Bench
{
    static unsafe class NetMemory
    {
        static ulong allocated;
        static int calls;

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void* Allocate(nuint bytes, nuint alignment)
        {
            allocated += bytes;
            calls++;
            return NativeMemory.AlignedAlloc(bytes, alignment);
        }

        [UnmanagedCallersOnly(CallConvs = new[] { typeof(CallConvCdecl) })]
        static void Free(void* p) => NativeMemory.AlignedFree(p);

        public static int Run()
        {
            if (PyMemory.Custom || !PyMemory.SetAllocator(&Allocate, &Free)) return 1;
            long live = PyMemory.Live;
            try
            {
                foreach (int count in new[] { 1, 8, 32 })
                {
                    var settings = VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 50f, 600);
                    var map = new int[Math.Min(count, 8)];
                    for (int i = 0; i < map.Length; i++) map[i] = i;
                    for (int role = 0; role < 2; role++) Measure(count, map, settings, role == 0);
                }
            }
            finally { PyMemory.ResetAllocator(); }
            return live == PyMemory.Live ? 0 : 1;
        }

        static void Measure(int count, int[] map, VehicleNetSettings settings, bool server)
        {
            var times = new double[11];
            long live = PyMemory.Live;
            int packet = 0;
            for (int round = -3; round < times.Length; round++)
            {
                var sim = NetScene.Build(count);
                allocated = 0;
                calls = 0;
                long start = Stopwatch.GetTimestamp();
                if (server)
                {
                    var s = VehicleNetServer.Create(sim, settings, map);
                    if (round >= 0) times[round] = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
                    packet = s.MaxSnapshotPacket;
                    s.Dispose();
                }
                else
                {
                    var c = VehicleNetClient.Create(sim, settings, 0);
                    if (round >= 0) times[round] = Stopwatch.GetElapsedTime(start).TotalMicroseconds;
                    packet = c.MaxInputPacket;
                    c.Dispose();
                }
                if (PyMemory.Live != live) throw new InvalidOperationException("Native allocation left behind");
            }
            Array.Sort(times);
            Console.WriteLine($"{(server ? "server" : "client")} cars={count} clients={(server ? map.Length : 1)} bytes={allocated} calls={calls} packet={packet} init_us={times[times.Length / 2]:F1}");
        }
    }
}
