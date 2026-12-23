using System;
using BenchmarkDotNet.Attributes;

namespace Py.Micro;

[MemoryDiagnoser]
[DisassemblyDiagnoser(maxDepth: 2)]
public unsafe class PoweredRagdollBench
{
    const int Bones = Ragdoll.HumanoidBones;
    const int Rigs = 100;
    const int Arm = Ragdoll.UpperArmR;
    World world;
    Joint joint;
    Pose parent;
    Pose child;
    int arm;
    int root;
    int frame;
    bool alternate;
    readonly int[] joints = new int[Rigs * Bones];
    readonly BoneGains[] gains = new BoneGains[Bones];
    readonly Q[] first = new Q[Bones];
    readonly Q[] second = new Q[Bones];
    readonly float[] thresholds = new float[Bones];

    [GlobalSetup]
    public void Setup()
    {
        Span<RagdollBone> bones = stackalloc RagdollBone[Bones];
        Span<Pose> poses = stackalloc Pose[Bones];
        Span<int> shapes = stackalloc int[Bones];
        Span<int> bodies = stackalloc int[Bones];
        Ragdoll.Humanoid(1.8f, 70f, bones);
        world = World.Create(Rigs * Bones + 16);
        world.Solver.SleepVelocity = -1f;
        Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
        for (int r = 0; r < Rigs; r++)
        {
            var origin = new Pose(Q.Identity, new V3((r % 10) * 2.5f, 1.5f, (r / 10) * 2.5f));
            Ragdoll.BindPose(bones, origin, poses);
            var ids = joints.AsSpan(r * Bones, Bones);
            Ragdoll.Create(ref world, bones, shapes, poses, new Filter(~0u, ~0u, -r - 1), bodies, ids);
            if (r == 0)
            {
                joint = world.Joints[ids[Arm]];
                arm = bodies[Arm];
                root = bodies[0];
                parent = poses[bones[Arm].Parent];
                child = poses[Arm];
            }
            world.BodyRef(bodies[0]).Flags |= BodyFlags.Kinematic;
            world.MotionRef(bodies[0]) = Motion.Kinematic;
        }

        for (int i = 0; i < Bones; i++)
        {
            float mass = bones[i].Mass;
            gains[i] = new BoneGains { Stiffness = 140f * mass, Damping = 15f * mass, MaxTorque = 60f * mass };
            first[i] = bones[i].Local.rot * bones[i].Cone * M.AxisAngle(V3.Up, 0.2f);
            second[i] = bones[i].Local.rot * bones[i].Cone * M.AxisAngle(V3.Up, -0.2f);
        }
        thresholds[Arm] = 0.1f;
        for (int i = 0; i < 30; i++)
        {
            Drive100();
            world.Step();
        }
    }

    [GlobalCleanup]
    public void Cleanup() => world.Dispose();

    [Benchmark]
    public bool DriveJoint()
    {
        alternate = !alternate;
        return Ragdoll.DriveJoint(ref joint, alternate ? first[Arm] : second[Arm], gains[Arm], 0.8f);
    }

    [Benchmark]
    public void Drive100()
    {
        alternate = !alternate;
        var targets = alternate ? first : second;
        for (int r = 0; r < Rigs; r++)
            Ragdoll.Drive(ref world, joints.AsSpan(r * Bones, Bones), targets, gains, 0.8f);
    }

    [Benchmark]
    public void StepPowered100()
    {
        var targets = frame++ % 60 < 30 ? first : second;
        for (int r = 0; r < Rigs; r++)
            Ragdoll.Drive(ref world, joints.AsSpan(r * Bones, Bones), targets, gains, 0.8f);
        world.Step();
    }

    [Benchmark]
    public V3 RootPullDelta() => Ragdoll.RootPullDelta(V3.Zero, V3.Up, new V3(1f, 1f, 0f), 0.2f, world.FixedDelta, 60f, 25f, 16f);

    [Benchmark]
    public void PullRoot()
    {
        world.BodyRef(root).Flags = BodyFlags.Alive | BodyFlags.Dynamic;
        ref var motion = ref world.MotionRef(root);
        motion.InvMass = 0.2f;
        motion.Linear = V3.Up;
        Ragdoll.PullRoot(ref world, root, new Pose(Q.Identity, new V3(1f, 1f, 0f)), world.FixedDelta, 60f, 25f, 16f);
    }

    [Benchmark]
    public bool RecoveryPose() => Ragdoll.RecoveryPose(joint, parent, child, first[Arm], 0.1f, out _);

    [Benchmark]
    public int Snap()
    {
        world.BodyRef(joint.BodyA).Pose = parent;
        world.BodyRef(arm).Pose = child;
        return Ragdoll.Snap(ref world, joints.AsSpan(0, Bones), first, thresholds, 1);
    }
}
