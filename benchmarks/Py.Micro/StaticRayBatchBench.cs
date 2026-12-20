using BenchmarkDotNet.Attributes;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public unsafe class StaticRayBatchBench
{
    public enum Scene { Static, Filtered, Dynamic, Mixed, ManyStatic }

    [ParamsAllValues]
    public Scene Layout;

    const int Rays = 32;
    World world;
    RayCastInput* inputs;
    RayCastHit* hits;

    [GlobalSetup]
    public void Setup()
    {
        world = World.Create(96);
        world.DynamicTree.Layered = true;
        var ground = new Filter(1, uint.MaxValue);
        var chassis = new Filter(2, uint.MaxValue);
        int plane = world.Shapes.AddBox(default, new V3(100, 0.5f, 100), Q.Identity);
        world.AddStatic(plane, new Pose(Q.Identity, new V3(0, -0.5f, 0)), ground);
        int box = world.Shapes.AddBox(default, new V3(0.4f), Q.Identity);
        if (Layout != Scene.Static)
        {
            for (int i = 0; i < 64; i++)
            {
                var pose = new Pose(Q.Identity, new V3(i % 8, 1, i / 8));
                if (Layout == Scene.ManyStatic) world.AddStatic(box, pose, ground);
                else world.AddDynamic(box, pose, 1f, chassis);
            }
        }
        world.UpdateBroadphase();
        inputs = Data.Alloc<RayCastInput>(Rays);
        hits = Data.Alloc<RayCastHit>(Rays);
        for (int i = 0; i < Rays; i++)
            inputs[i] = new RayCastInput
            {
                Origin = new V3(i % 8, 2, i / 8),
                Direction = V3.Down,
                MaxDistance = 3,
                Filter = Layout == Scene.Dynamic || (Layout == Scene.Mixed && i == Rays - 1) ? Filter.Default : new Filter(1, 1),
                IgnoreBody = -1
            };
    }

    [Benchmark(OperationsPerInvoke = Rays)]
    public int CastRays()
    {
        world.CastRays(inputs, hits, 0, Rays);
        return hits[Rays - 1].Body;
    }

    [GlobalCleanup]
    public void Cleanup()
    {
        world.Dispose();
        Data.Free(inputs);
        Data.Free(hits);
    }
}
