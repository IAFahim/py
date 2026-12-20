using BenchmarkDotNet.Attributes;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser]
public unsafe class NetLinkBench
{
    public enum Traffic { Single, Burst, Saturated, Sparse, Idle }

    [ParamsAllValues]
    public Traffic Load;

    const int Ticks = 32;
    NetLink[] links = [];
    int interval, burst, regular, payload;
    long tick;

    [GlobalSetup]
    public void Setup()
    {
        (int clients, int slots, int latency, int jitter, float loss, int period, int packets, int baseline, int size) = Load switch
        {
            Traffic.Single => (1, 32, 3, 2, 0.1f, 1, 1, 1, 1200),
            Traffic.Burst => (64, 96, 6, 5, 0.08f, 8, 6, 1, 1200),
            Traffic.Saturated => (32, 128, 18, 24, 0.15f, 4, 24, 1, 1200),
            Traffic.Sparse => (64, 4096, 4, 2, 0.05f, 16, 1, 0, 96),
            _ => (64, 4096, 4, 2, 0.05f, 1, 0, 0, 96)
        };
        interval = period;
        burst = packets;
        regular = baseline;
        payload = size;
        links = new NetLink[clients];
        for (int c = 0; c < clients; c++)
            links[c] = NetLink.Create(new NetLinkSettings
            {
                Latency = latency, Jitter = jitter, Loss = loss, Seed = 17u + (uint)c,
                MaxPacket = size, MaxInFlight = slots
            });
        tick = 0;
        Run();
        Run();
    }

    [GlobalCleanup]
    public void Cleanup()
    {
        for (int c = 0; c < links.Length; c++) links[c].Dispose();
    }

    [Benchmark(OperationsPerInvoke = Ticks)]
    public int Run()
    {
        byte* packet = stackalloc byte[1200];
        int bytes = 0;
        for (int i = 0; i < Ticks; i++, tick++)
        {
            for (int c = 0; c < links.Length; c++)
            {
                ref var link = ref links[c];
                int count = ((tick + c) & (interval - 1)) == 0 ? burst : regular;
                for (int n = 0; n < count; n++) link.Send(tick, packet, n == 0 ? payload : 64);
                int length;
                while ((length = link.Receive(tick, packet, 1200)) >= 0) bytes += length;
            }
        }
        return bytes;
    }
}
