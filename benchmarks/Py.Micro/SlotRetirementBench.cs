using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class SlotRetirementBench
    {
        [Params(0, 8, 512)]
        public int Contacts;

        World world;
        int spare;
        Body spareBody;
        Body actorBody;
        Motion motion;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(Contacts + 2);
            world.Solver.SleepVelocity = -1f;
            int ground = world.Shapes.AddBox(V3.Up * -1f, new V3(Contacts * 2f + 1f, 0.5f, 2f), Q.Identity);
            int sphere = world.Shapes.AddSphere(default, 0.5f);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            world.BodyRef(0).Flags |= BodyFlags.ReportContacts;
            for (int i = 0; i < Contacts; i++) world.AddDynamic(sphere, new Pose(Q.Identity, V3.Right * (2 * i)), 1f, Filter.Default);
            spare = world.AddDynamic(sphere, new Pose(Q.Identity, V3.Up * 10f), 1f, Filter.Zero);
            spareBody = world.Bodies[spare];
            actorBody = world.Bodies[1];
            motion = world.Motions[1];
            world.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => world.Dispose();

        [Benchmark]
        public void Step() => world.Step();

        [Benchmark]
        public bool RemoveUnbound()
        {
            world.Remove(spare);
            return world.Revive(spare, spareBody, motion);
        }

        [Benchmark]
        public void RemoveAndStep()
        {
            world.Remove(1);
            world.Revive(1, actorBody, motion);
            world.Step();
        }
    }
}
