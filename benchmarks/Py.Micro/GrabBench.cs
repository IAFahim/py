using BenchmarkDotNet.Attributes;

namespace Py.Micro
{
    [MemoryDiagnoser]
    [DisassemblyDiagnoser(maxDepth: 2)]
    public class GrabBench
    {
        World world;
        Joint joint;
        V3 target;
        JointDrive angular;

        [GlobalSetup]
        public void Setup()
        {
            world = World.Create(2);
            world.Solver.SleepVelocity = -1f;
            int shape = world.Shapes.AddBox(default, new V3(0.25f), Q.Identity);
            world.AddDynamic(shape, Pose.Identity, 1f, Filter.Zero);
            target = new V3(0.25f, 1f, 0f);
            angular = new JointDrive { Target = Q.Identity, Stiffness = 90f, Damping = 9f, MaxTorque = 30f };
            joint = Create();
            world.AddJoint(joint);
            for (int i = 0; i < 60; i++) world.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => world.Dispose();

        [Benchmark]
        public Joint Create() => Joint.Grab(0, new V3(0.15f), Joint.World, target, 400f, 35f, 80f, angular);

        [Benchmark]
        public bool MoveTarget()
        {
            target.x = -target.x;
            return world.SetGrabTarget(0, target);
        }

        [Benchmark]
        public bool Release()
        {
            world.Joints[0] = joint;
            return world.RemoveGrab(0);
        }

        [Benchmark]
        public int Add()
        {
            world.Joints.Length = 1;
            return world.AddJoint(joint);
        }

        [Benchmark]
        public void MoveAndStep()
        {
            MoveTarget();
            world.Step();
        }
    }
}
