using BenchmarkDotNet.Attributes;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public class SmallWorldBench
{
    [Params(8, 256)]
    public int Count;

    [Params(false, true)]
    public bool Contacts;

    World world;

    World Create()
    {
        var w = World.Create(Count + 1);
        w.Solver.SleepVelocity = -1f;
        int floor = w.Shapes.AddBox(new V3(0, -0.5f, 0), new V3(64, 0.5f, 64), Q.Identity);
        int sphere = w.Shapes.AddSphere(default, 0.5f);
        w.AddStatic(floor, Pose.Identity, Filter.Default);
        if (!Contacts) w.Gravity = default;
        for (int i = 0; i < Count; i++)
        {
            var position = new V3(i % 16 * 2, Contacts ? 0.5f : 3f, i / 16 * 2);
            w.AddDynamic(sphere, new Pose(Q.Identity, position), 1f, Filter.Default);
        }
        return w;
    }

    [GlobalSetup]
    public void Setup()
    {
        world = Create();
        for (int i = 0; i < 16; i++) world.Step();
    }

    [GlobalCleanup]
    public void Cleanup() => world.Dispose();

    [Benchmark]
    public int CreateAndStep()
    {
        var w = Create();
        w.Step();
        int result = w.ContactPointCount;
        w.Dispose();
        return result;
    }

    [Benchmark]
    public int Step()
    {
        world.Step();
        return world.ContactPointCount;
    }
}
