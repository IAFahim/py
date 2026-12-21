using BenchmarkDotNet.Attributes;
using BenchmarkDotNet.Running;
using Py.Unity;

BenchmarkSwitcher.FromAssembly(typeof(VehicleBufferBench).Assembly).Run(args);

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class JointOrderBench
{
    const int Joints = 128;
    readonly PyJoint[] definitions = new PyJoint[Joints];
    readonly PyJointOrder[] keys = new PyJointOrder[Joints];
    readonly int[] actors = new int[Joints];

    [GlobalSetup]
    public void Setup()
    {
        for (int i = 0; i < Joints; i++)
        {
            definitions[i] = new PyJoint { StableId = (ulong)i + 1 };
            actors[i] = (37 * i) % Joints;
        }
        Gather();
    }

    [Benchmark(OperationsPerInvoke = Joints)]
    public int Gather()
    {
        for (int i = 0; i < Joints; i++)
        {
            int first = actors[i] / 2;
            keys[i] = new PyJointOrder(definitions[i], first, first + 1);
        }
        return keys[Joints - 1].BodyB;
    }

    [Benchmark(OperationsPerInvoke = Joints)]
    public int Compare()
    {
        int score = 0;
        for (int i = 0; i < Joints; i++)
            score += keys[i].CompareTo(keys[(i + 45) % Joints]);
        return score;
    }
}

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
