using System;
using BenchmarkDotNet.Attributes;
using Py;

namespace Py.Micro
{
    [MemoryDiagnoser]
    public unsafe class ConeTwistStepBench
    {
        const int Rigs = 256;

        [Params(false, true)]
        public bool Elliptic;

        World w;

        [GlobalSetup]
        public void Setup()
        {
            w = World.Create(2 * Rigs + 4);
            w.Solver.SleepVelocity = -1f;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            var none = new Filter(1u, 0u, 0);
            for (int i = 0; i < Rigs; i++)
            {
                var origin = new V3((i % 16) * 2f, 5f, (i / 16) * 2f);
                var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f + 0.01f * i), origin);
                int a = w.AddDynamic(box, new Pose(Q.Identity, origin), 1f, none);
                int b = w.AddDynamic(box, new Pose(Q.Identity, origin + new V3(0f, -0.5f, 0f)), 1f, none);
                w.AddJoint(Joint.Ball(Joint.World, origin + new V3(0f, 0.3f, 0f), a, new V3(0f, 0.3f, 0f)));
                var fa = new Pose(frame.rot, new V3(0f, -0.25f, 0f));
                var fb = new Pose(frame.rot, new V3(0f, 0.25f, 0f));
                var j = Elliptic ? Joint.ConeTwist(a, fa, b, fb, 0.2f, 0.4f, -0.3f, 0.3f) : Joint.ConeTwist(a, fa, b, fb, 0.3f, -0.3f, 0.3f);
                w.AddJoint(j);
                w.AddPush(new Push { Body = b, AngularImpulse = new V3(0.3f, 0.1f * (i % 5), 0.2f) });
            }
            for (int i = 0; i < 30; i++) w.Step();
        }

        [GlobalCleanup]
        public void Cleanup() => w.Dispose();

        [Benchmark(OperationsPerInvoke = Rigs)]
        public void Step() => w.Step();
    }

    [MemoryDiagnoser]
    public unsafe class RagdollBench
    {
        const int Count = 100;

        World crowd;
        World scratch;
        readonly RagdollBone[] bones = new RagdollBone[Ragdoll.HumanoidBones];
        readonly int[] shapes = new int[Ragdoll.HumanoidBones];
        readonly int[] bodies = new int[Ragdoll.HumanoidBones];
        readonly int[] joints = new int[Ragdoll.HumanoidBones];
        readonly Pose[] a = new Pose[Ragdoll.HumanoidBones];
        readonly Pose[] b = new Pose[Ragdoll.HumanoidBones];
        readonly Q[] qa = new Q[256];
        readonly Q[] qb = new Q[256];

        [GlobalSetup]
        public void Setup()
        {
            for (int i = 0; i < qa.Length; i++)
            {
                qa[i] = M.AxisAngle(M.Normalize(new V3(0.3f, 1f, 0.1f * (i % 7))), 0.01f * i);
                qb[i] = qa[i] * M.AxisAngle(M.Normalize(new V3(0.2f * (i % 3), 1f, 0.5f)), 0.02f * i);
            }
            Ragdoll.Humanoid(1.8f, 70f, bones);
            crowd = World.Create(Count * Ragdoll.HumanoidBones + 16);
            int g = crowd.Shapes.AddBox(V3.Zero, new V3(100f, 0.5f, 100f), Q.Identity);
            crowd.AddStatic(g, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
            crowd.Solver.SleepVelocity = -1f;
            Ragdoll.AddShapes(ref crowd.Shapes, bones, shapes);
            for (int r = 0; r < Count; r++)
            {
                var root = new Pose(M.AxisAngle(M.Normalize(new V3(1f, 0.1f * (r % 5), 0.3f)), 0.3f * (r % 9)), new V3((r % 10) * 2f - 10f, 1.2f + 0.3f * (r % 3), (r / 10) * 2f - 10f));
                Ragdoll.BindPose(bones, root, a);
                Ragdoll.Create(ref crowd, bones, shapes, a, new Filter(~0u, ~0u, -(r + 1)), bodies, joints);
            }
            for (int i = 0; i < 60; i++) crowd.Step();
            scratch = World.Create(Ragdoll.HumanoidBones + 16);
            Ragdoll.AddShapes(ref scratch.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, Pose.Identity, a);
            Ragdoll.Create(ref scratch, bones, shapes, a, new Filter(~0u, ~0u, -1), bodies, joints);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0.05f, 0.01f, 0f)), b);
        }

        [GlobalCleanup]
        public void Cleanup()
        {
            crowd.Dispose();
            scratch.Dispose();
        }

        [Benchmark]
        public void Step100Ragdolls() => crowd.Step();

        [Benchmark]
        public void Step100RagdollsWorkers4() => crowd.Step(4);

        [Benchmark]
        public int CreateHumanoid()
        {
            var w = World.Create(Ragdoll.HumanoidBones + 16);
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref w.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, Pose.Identity, a);
            Ragdoll.Create(ref w, bones, shapes, a, new Filter(~0u, ~0u, -1), bodies, joints);
            int n = w.Joints.Length;
            w.Dispose();
            return n;
        }

        [Benchmark]
        public float Humanoid()
        {
            Ragdoll.Humanoid(1.7f, 65f, bones);
            return bones[Ragdoll.Head].Mass;
        }

        [Benchmark]
        public void BindPose() => Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 1f, 0f)), b);

        [Benchmark]
        public void SetPoses() => Ragdoll.SetPoses(ref scratch, bodies, a, b, 1f / 60f);

        [Benchmark]
        public void GetPoses() => Ragdoll.GetPoses(scratch, bodies, a);

        [Benchmark(OperationsPerInvoke = 256)]
        public float SwingTwist()
        {
            float s = 0f;
            for (int i = 0; i < qa.Length; i++) s += Joint.SwingTwist(qa[i], qb[i]).y;
            return s;
        }

        [Benchmark(OperationsPerInvoke = 256)]
        public float ConeTwistFactory()
        {
            float s = 0f;
            var f = new Pose(Q.Identity, V3.Up);
            for (int i = 0; i < 256; i++)
            {
                s += Joint.ConeTwist(i, f, i + 1, Pose.Identity, 0.5f, -0.2f, 0.2f).MaxDistance;
                s += Joint.ConeTwist(i, f, i + 1, Pose.Identity, 0.3f, 0.6f, -0.2f, 0.2f).MinDistance;
            }
            return s;
        }
    }
}
