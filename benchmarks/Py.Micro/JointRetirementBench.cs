using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class JointRetirementBench
    {
        [Params(0, 8, 512)]
        public int Joints;

        World world;
        Body body;
        Motion motion;
        Joint linked;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(Joints + 1);
            world.Gravity = default;
            int shape = world.Shapes.AddSphere(default, 0.25f);
            world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
            for (int i = 0; i < Joints; i++)
            {
                var pose = new Pose(Q.Identity, V3.Right * (i + 1));
                int id = world.AddDynamic(shape, pose, 1f, Filter.Zero);
                world.AddJoint(Joint.Fixed(Joint.World, pose, id, Pose.Identity));
            }
            world.Step();
            body = world.Bodies[0];
            motion = world.Motions[0];
            linked = Joint.Fixed(Joint.World, Pose.Identity, 0, Pose.Identity);
        }

        [GlobalCleanup]
        public void Cleanup() => world.Dispose();

        [Benchmark]
        public void IdleStep() => world.Step();

        [Benchmark]
        public bool RemoveUnbound()
        {
            world.Remove(0);
            return world.Revive(0, body, motion);
        }

        [Benchmark]
        public bool RemoveLinked()
        {
            if (Joints != 0) world.Joints[Joints - 1] = linked;
            return RemoveUnbound();
        }
    }
}
