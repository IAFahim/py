using BenchmarkDotNet.Attributes;
using Py.Vehicles;
using Py.Vehicles.Testing;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser]
public unsafe class LagGenerationBench
{
    VehicleNetServer server;
    ShotCommand command;

    [GlobalSetup]
    public void Setup()
    {
        server = VehicleNetServer.Create(NetScene.Build(64),
            VehicleNetSettings.Production(128 * 1024, NetScene.Dt, 1000f, 0), [0]);
        for (int i = 0; i < 3; i++) server.Step();
        V3 target = server.Sim.CarPose(35).pos;
        command = new ShotCommand
        {
            Tick = server.Tick - 2, Fraction = 0.5f,
            From = target - V3.Forward * 5f, To = target + V3.Forward * 5f, Filter = Filter.Default
        };
    }

    [GlobalCleanup]
    public void Cleanup() => server.Dispose();

    [Benchmark]
    public void Create()
    {
        var history = PoseHistory.Create(64, 64, true);
        history.Dispose();
    }

    [Benchmark]
    public bool SetGeneration() => server.Lag.SetGeneration(server.Sim.BodyIds[35], 1);

    [Benchmark]
    public bool TryGetCurrentGeneration() => server.Lag.TryGetCurrentGeneration(command.Tick, server.Sim.BodyIds[35], out _);

    [Benchmark]
    public void Record() => server.Lag.Record(server.Sim.World);

    [Benchmark]
    public bool CachedShot()
    {
        server.Shots.Clear();
        return server.Shoot(0, command);
    }

    [Benchmark]
    public bool FreshShot()
    {
        command.Fraction = command.Fraction == 0.25f ? 0.75f : 0.25f;
        return CachedShot();
    }
}
