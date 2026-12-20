using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Running;
using Py.Unity;

BenchmarkSwitcher.FromAssembly(typeof(VehicleBufferBench).Assembly).Run(args);

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public unsafe class VehicleBufferBench
{
    const int Cars = 48;
    PyVehicleDefinition vehicle;
    PyVehicleHost host;
    Py.Buf<PyWheel> wheels;
    Py.Buf<float> table;
    PyVehicleState state;

    [GlobalSetup]
    public void Setup()
    {
        var asset = UnityEngine.ScriptableObject.CreateInstance<PyVehicleAsset>();
        vehicle = asset.ToDefinition();
        host = PyVehicleHost.Create();
        for (int i = 0; i < asset.Wheels.Length; i++) wheels.Add(new PyWheel { Spec = asset.ToWheel(i) });
        for (int i = 0; i < asset.TableLength; i++) table.Add(asset.TableValue(i));
        Gather();
    }

    [Benchmark(OperationsPerInvoke = Cars)]
    public int Gather()
    {
        host.Clear();
        for (int i = 0; i < Cars; i++)
            host.Gather(i, vehicle.Spec, state, default, wheels.Ptr, wheels.Length, table.Ptr, table.Length);
        return host.Table.Length;
    }

    [Benchmark(OperationsPerInvoke = Cars)]
    public float Scatter()
    {
        for (int i = 0; i < Cars; i++) host.Scatter(i, ref state, wheels.Ptr);
        return wheels[0].State.AngularVelocity;
    }

    [GlobalCleanup]
    public void Cleanup()
    {
        host.Dispose();
        wheels.Dispose();
        table.Dispose();
    }
}
