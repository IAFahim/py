using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class ColliderEditBench
    {
        World world;
        int sphere;
        int box;
        int frame;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(16);
            sphere = world.Shapes.AddSphere(default, 0.5f);
            box = world.Shapes.AddBox(default, new V3(0.5f), Q.Identity);
            world.AddStatic(sphere, new Pose(Q.Identity, V3.Up * -1f), Filter.Default);
            world.AddDynamic(sphere, Pose.Identity, 1f, Filter.Default);
            world.AddKinematic(sphere, new Pose(Q.Identity, V3.Right * 4f), Filter.Default);
            world.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => world.Dispose();

        [Benchmark]
        public bool Unchanged() => world.TrySetCollider(1, sphere, 0, Filter.Default);

        [Benchmark]
        public bool Static() => world.TrySetCollider(0, (frame++ & 1) != 0 ? sphere : box, 0, Filter.Default);

        [Benchmark]
        public bool Dynamic() => world.TrySetCollider(1, (frame++ & 1) != 0 ? sphere : box, 0, Filter.Default);

        [Benchmark]
        public bool Kinematic() => world.TrySetCollider(2, (frame++ & 1) != 0 ? sphere : box, 0, Filter.Default);

        [Benchmark]
        public void Step() => world.Step();

        [Benchmark]
        public void EditAndStep()
        {
            Dynamic();
            world.Step();
        }
    }
}
