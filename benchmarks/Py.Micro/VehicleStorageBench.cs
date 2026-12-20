using BenchmarkDotNet.Attributes;
using Py.Vehicles;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class VehicleStorageBench
{
    [Params(1, 8, 19, 256)]
    public int Cars;

    [Benchmark(Baseline = true)]
    public int Rounded()
    {
        var bodies = new Buf<VehicleBody>(Cars);
        int capacity = bodies.Capacity;
        bodies.Dispose();
        return capacity;
    }

    [Benchmark]
    public int Exact()
    {
        var bodies = Buf<VehicleBody>.Exact(Cars);
        int capacity = bodies.Capacity;
        bodies.Dispose();
        return capacity;
    }

    [Benchmark]
    public int CreateFleet()
    {
        var sim = VehicleSim.Create(default, Cars, 1f / 60f);
        int capacity = sim.Chassis.Capacity;
        sim.Dispose();
        return capacity;
    }
}
