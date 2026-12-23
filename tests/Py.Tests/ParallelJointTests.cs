using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class ParallelJointTests
{
    const int Chains = 24;
    const int Links = 6;
    const int RopeLinks = 60;
    const float Gap = 0.4f;
    const int Ticks = 240;

    static Joint Link(int kind, int a, V3 pa, int b, V3 pb)
    {
        var fa = new Pose(Q.Identity, pa);
        var fb = new Pose(Q.Identity, pb);
        Joint j;
        switch (kind)
        {
            case 0:
                return Joint.Ball(a, pa, b, pb);
            case 1:
                j = Joint.Ball(a, pa, b, pb);
                j.EnableDrive = 1;
                j.Drive.Target = M.Normalize(M.EulerXyz(new V3(0.2f, 0f, 0.4f)));
                j.Drive.Stiffness = 40f;
                j.Drive.Damping = 2f;
                j.Drive.MaxTorque = 30f;
                return j;
            case 2:
                return Joint.ConeTwist(a, fa, b, fb, 0.4f, -0.3f, 0.3f);
            case 3:
                return Joint.Hinge(a, fa, b, fb, -0.5f, 0.5f);
            case 4:
                j = Joint.Hinge(a, fa, b, fb);
                j.EnableMotor = 1;
                j.MotorSpeed = 2f;
                j.MaxMotorTorque = 5f;
                return j;
            case 5:
                return Joint.Servo(a, fa, b, fb, 0.6f, 60f, 4f, 20f);
            case 6:
                return Joint.Fixed(a, fa, b, fb);
            case 7:
                j = Joint.Prismatic(a, fa, b, fb, -0.1f, 0.2f);
                j.BreakImpulse = 0.4f;
                return j;
            case 8:
                j = Joint.Prismatic(a, fa, b, fb);
                j.EnableMotor = 1;
                j.MotorSpeed = 0.3f;
                j.MaxMotorTorque = 10f;
                j.EnableDrive = 1;
                j.Drive.TargetPosition = 0.1f;
                j.Drive.Stiffness = 50f;
                j.Drive.Damping = 3f;
                j.Drive.MaxForce = 40f;
                return j;
            case 9:
                return Joint.Distance(a, pa, b, pb, 0.05f, 0.25f);
            case 10:
                return Joint.Rope(a, pa, b, pb, 0.3f);
            default:
                return Joint.Dof(a, fa, b, fb, (byte)(JointLocks.Linear | JointLocks.AngularX | JointLocks.AngularZ));
        }
    }

    static World Rigs(bool sleep)
    {
        var w = World.Create(512);
        if (!sleep) w.Solver.SleepVelocity = -1f;
        int slab = w.Shapes.AddBox(V3.Zero, new V3(40f, 0.5f, 40f), Q.Identity);
        w.AddStatic(slab, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.15f), Q.Identity);
        int post = w.Shapes.AddBox(V3.Zero, new V3(0.1f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.08f);
        int kin = w.AddKinematic(post, new Pose(Q.Identity, new V3(-16f, 2.8f, -4f)), Filter.Default);
        w.MotionRef(kin).Linear = new V3(0.5f, 0f, 0f);
        w.MotionRef(kin).Angular = new V3(0f, 0.3f, 0f);
        var left = new V3(-Gap * 0.5f, 0f, 0f);
        var right = new V3(Gap * 0.5f, 0f, 0f);
        for (int c = 0; c < Chains; c++)
        {
            int kind = c % 12;
            var top = new V3(c * 1.2f - 14f, 2.8f, c % 2 == 0 ? 0f : 3f);
            int root;
            V3 rootAnchor;
            if (c % 3 == 0)
            {
                root = Joint.World;
                rootAnchor = top;
            }
            else if (c % 3 == 1)
            {
                root = w.AddStatic(post, new Pose(Q.Identity, top), Filter.Default);
                rootAnchor = V3.Zero;
            }
            else
            {
                root = kin;
                rootAnchor = top - new V3(-16f, 2.8f, -4f);
            }
            int previous = root;
            var previousAnchor = rootAnchor;
            for (int l = 0; l < Links; l++)
            {
                var at = new V3(top.x + (l + 0.5f) * Gap, top.y - 0.05f * l, top.z);
                int body = w.AddDynamic(box, new Pose(Q.Identity, at), 1f + 0.25f * l, Filter.Default);
                w.AddJoint(Link(kind, body, left, previous, previousAnchor));
                previous = body;
                previousAnchor = right;
            }
        }
        var ropeTop = new V3(0f, 9f, 14f);
        int last = Joint.World;
        for (int l = 0; l < RopeLinks; l++)
        {
            int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3(ropeTop.x + (l + 0.5f) * 0.3f, ropeTop.y, ropeTop.z)), 0.5f, new Filter(1u, 0u, 0));
            w.AddJoint(l == 0 ? Joint.Ball(body, new V3(-0.15f, 0f, 0f), Joint.World, ropeTop) : Joint.Ball(body, new V3(-0.15f, 0f, 0f), last, new V3(0.15f, 0f, 0f)));
            last = body;
        }
        return w;
    }

    static void Edit(ref World w, int tick)
    {
        if (tick == 60) w.Remove(4);
        if (tick == 90) w.AddJoint(Joint.Ball(10, new V3(0f, 0.15f, 0f), 16, new V3(0f, 0.15f, 0f)));
        if (tick == 120) w.Joints[30].Enabled = 0;
    }

    static ulong[] Run(bool sleep, Func<int, int> workers, bool scalar = false)
    {
        var w = Rigs(sleep);
        try
        {
            w.ScalarJoints = scalar;
            var digests = new ulong[Ticks];
            for (int t = 0; t < Ticks; t++)
            {
                Edit(ref w, t);
                w.Step(workers(t));
                digests[t] = w.Digest();
            }
            return digests;
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void AnyWorkerCountGivesTheBitsOfOne(bool sleep)
    {
        var one = Run(sleep, _ => 1);
        var two = Run(sleep, _ => 2);
        var three = Run(sleep, _ => 3);
        var four = Run(sleep, _ => 4);
        var changing = Run(sleep, t => 1 + t * 7 % 5);
        for (int t = 0; t < Ticks; t++)
        {
            Assert.Equal(one[t], two[t]);
            Assert.Equal(one[t], three[t]);
            Assert.Equal(one[t], four[t]);
            Assert.Equal(one[t], changing[t]);
        }
    }

    [Theory]
    [InlineData(false, 0xCFD09BCE1EA8956Eul)]
    [InlineData(true, 0x4C6C9EF2F2EF3936ul)]
    public void KeepsTheSerialSolveOrder(bool sleep, ulong last)
    {
        Assert.Equal(last, Run(sleep, _ => 4)[Ticks - 1]);
        Assert.Equal(last, Run(sleep, _ => 1)[Ticks - 1]);
        Assert.Equal(last, Run(sleep, _ => 1, true)[Ticks - 1]);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(4)]
    public void BallLanesGiveTheScalarBits(int workers)
    {
        var lanes = BallChains(workers, false);
        var scalar = BallChains(workers, true);
        Assert.Equal(scalar.Length, lanes.Length);
        for (int t = 0; t < lanes.Length; t++) Assert.Equal(scalar[t], lanes[t]);
        var rigs = Run(false, _ => workers);
        var plain = Run(false, _ => workers, true);
        for (int t = 0; t < Ticks; t++) Assert.Equal(plain[t], rigs[t]);
    }

    static ulong[] BallChains(int workers, bool scalar)
    {
        var w = World.Create(1024);
        try
        {
            w.ScalarJoints = scalar;
            w.Solver.SleepVelocity = -1f;
            int ball = w.Shapes.AddSphere(V3.Zero, 0.1f);
            int kin = w.AddKinematic(ball, new Pose(Q.Identity, new V3(0f, 8f, 20f)), Filter.Default);
            w.MotionRef(kin).Linear = new V3(1f, 0f, 0f);
            for (int c = 0; c < 23; c++)
            {
                var top = new V3(0f, 8f, c * 1f);
                int previous = c == 22 ? kin : Joint.World;
                int links = 3 + c * 7 % 19;
                for (int l = 0; l < links; l++)
                {
                    int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3((l + 0.5f) * 0.3f, 8f, c * 1f)), 1f + 0.1f * l, new Filter(1u, 0u, 0));
                    w.MotionRef(body).Linear = new V3(0.1f * (l % 3), 0f, 0.4f * (c % 3 - 1));
                    w.MotionRef(body).Angular = new V3(0.3f * (l % 2), 0.2f * (c % 2), -0.1f);
                    var anchor = previous == Joint.World ? top : previous == kin ? new V3(0f, 0f, c * 1f - 20f) : new V3(0.15f, 0f, 0f);
                    w.AddJoint(Joint.Ball(body, new V3(-0.15f, 0.02f * (c % 3), 0.03f), previous, anchor));
                    previous = body;
                }
            }
            var digests = new ulong[120];
            for (int t = 0; t < digests.Length; t++)
            {
                w.Step(workers);
                digests[t] = w.Digest();
            }
            return digests;
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void RigsStayFiniteAndJointsHold()
    {
        var w = Rigs(false);
        try
        {
            for (int t = 0; t < Ticks; t++)
            {
                Edit(ref w, t);
                w.Step(4);
            }
            for (int i = 0; i < w.BodyCount; i++)
            {
                var p = w.Bodies[i].Pose.pos;
                Assert.True(float.IsFinite(p.x) && float.IsFinite(p.y) && float.IsFinite(p.z));
            }
            int broken = 0;
            for (int i = 0; i < w.Joints.Length; i++) broken += w.Joints[i].Broken;
            Assert.InRange(broken, 1, 2 * Links);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void JointsSplitAcrossWorkersByComponent()
    {
        var w = Rigs(false);
        try
        {
            w.Step(4);
            Assert.Equal(4, w.JointParts);
            w.Step();
            Assert.Equal(JointLanes.Supported ? 1 : 0, w.JointParts);
            w.ScalarJoints = true;
            w.Step();
            Assert.Equal(0, w.JointParts);
            w.Step(3);
            Assert.Equal(3, w.JointParts);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void FewJointsStayOnTheCallingThread()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int previous = Joint.World;
            for (int i = 0; i < 8; i++)
            {
                int body = w.AddDynamic(box, new Pose(Q.Identity, new V3(i * 3f, 2f, 0f)), 1f, Filter.Default);
                w.AddJoint(Joint.Ball(body, V3.Zero, previous, previous == Joint.World ? new V3(i * 3f, 3f, 0f) : V3.Zero));
            }
            w.Step(4);
            Assert.Equal(0, w.JointParts);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void OneLongRopeStaysInOnePart()
    {
        var w = World.Create(256);
        try
        {
            int ball = w.Shapes.AddSphere(V3.Zero, 0.05f);
            int last = Joint.World;
            for (int l = 0; l < 120; l++)
            {
                int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3((l + 0.5f) * 0.2f, 5f, 0f)), 1f, new Filter(1u, 0u, 0));
                w.AddJoint(l == 0 ? Joint.Ball(body, new V3(-0.1f, 0f, 0f), Joint.World, new V3(0f, 5f, 0f)) : Joint.Ball(body, new V3(-0.1f, 0f, 0f), last, new V3(0.1f, 0f, 0f)));
                last = body;
            }
            var other = World.Create(256);
            try
            {
                int b2 = other.Shapes.AddSphere(V3.Zero, 0.05f);
                int l2 = Joint.World;
                for (int l = 0; l < 120; l++)
                {
                    int body = other.AddDynamic(b2, new Pose(Q.Identity, new V3((l + 0.5f) * 0.2f, 5f, 0f)), 1f, new Filter(1u, 0u, 0));
                    other.AddJoint(l == 0 ? Joint.Ball(body, new V3(-0.1f, 0f, 0f), Joint.World, new V3(0f, 5f, 0f)) : Joint.Ball(body, new V3(-0.1f, 0f, 0f), l2, new V3(0.1f, 0f, 0f)));
                    l2 = body;
                }
                for (int t = 0; t < 60; t++)
                {
                    w.Step();
                    other.Step(4);
                    Assert.Equal(0, other.JointParts);
                    Assert.Equal(w.Digest(), other.Digest());
                }
            }
            finally
            {
                other.Dispose();
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Ropes(bool scalar)
    {
        var w = World.Create(1024);
        w.ScalarJoints = scalar;
        w.Solver.SleepVelocity = -1f;
        int ball = w.Shapes.AddSphere(V3.Zero, 0.05f);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.1f), Q.Identity);
        int last = Joint.World;
        for (int l = 0; l < 300; l++)
        {
            var at = new V3(0.02f * (l % 5), 40f - (l + 0.5f) * 0.12f, 0.01f * (l % 3));
            int body = w.AddDynamic(ball, new Pose(Q.Identity, at), 0.2f + 0.01f * (l % 7), new Filter(1u, 0u, 0));
            w.MotionRef(body).Linear = new V3(0.05f * (l % 4), 0f, -0.03f * (l % 2));
            w.AddJoint(l == 0 ? Joint.Ball(body, new V3(0f, 0.06f, 0f), Joint.World, new V3(0f, 40f, 0f)) : Joint.Ball(body, new V3(0f, 0.06f, 0f), last, new V3(0f, -0.06f, 0f)));
            last = body;
        }
        int heavy = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 40f - 300 * 0.12f - 0.15f, 0f)), 5f, new Filter(1u, 0u, 0));
        w.AddJoint(Joint.Hinge(heavy, new Pose(Q.Identity, new V3(0f, 0.1f, 0f)), last, new Pose(Q.Identity, new V3(0f, -0.06f, 0f))));
        for (int c = 0; c < 6; c++)
        {
            int previous = Joint.World;
            for (int l = 0; l < 5; l++)
            {
                int body = w.AddDynamic(box, new Pose(Q.Identity, new V3(5f + c, 4f - 0.3f * l, 0f)), 1f, new Filter(1u, 0u, 0));
                w.AddJoint(previous == Joint.World ? Joint.Ball(body, new V3(0f, 0.15f, 0f), Joint.World, new V3(5f + c, 4.15f, 0f)) : Joint.Fixed(body, new Pose(Q.Identity, new V3(0f, 0.15f, 0f)), previous, new Pose(Q.Identity, new V3(0f, -0.15f, 0f))));
                previous = body;
            }
        }
        return w;
    }

    static ulong[] RunRopes(bool scalar, Func<int, int> workers)
    {
        var w = Ropes(scalar);
        try
        {
            var digests = new ulong[150];
            for (int t = 0; t < digests.Length; t++)
            {
                w.Step(workers(t));
                digests[t] = w.Digest();
            }
            return digests;
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void LongRopesSplitIntoBlocksWithTheSameBitsOnAnyWorkerCount()
    {
        var one = RunRopes(false, _ => 1);
        var scalar = RunRopes(true, _ => 1);
        var two = RunRopes(false, _ => 2);
        var four = RunRopes(true, _ => 4);
        var changing = RunRopes(false, t => 1 + t * 3 % 4);
        for (int t = 0; t < one.Length; t++)
        {
            Assert.Equal(one[t], scalar[t]);
            Assert.Equal(one[t], two[t]);
            Assert.Equal(one[t], four[t]);
            Assert.Equal(one[t], changing[t]);
        }
    }

    [Fact]
    public void ALongRopeIsColouredInBlocksOnOneWorkerToo()
    {
        var w = Ropes(true);
        try
        {
            w.Step();
            Assert.Equal(2, w.JointStages);
            w.Step(4);
            Assert.Equal(2, w.JointStages);
            Assert.Equal(4, w.JointParts);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void AHangingRopeOfAThousandLinksHolds()
    {
        var w = World.Create(1100);
        try
        {
            w.Solver.SleepVelocity = -1f;
            int ball = w.Shapes.AddSphere(V3.Zero, 0.1f);
            int last = Joint.World;
            for (int l = 0; l < 1000; l++)
            {
                int body = w.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 302f - (l + 0.5f) * 0.3f, 0f)), 1f, new Filter(1u, 0u, 0));
                w.AddJoint(l == 0 ? Joint.Ball(body, new V3(0f, 0.15f, 0f), Joint.World, new V3(0f, 302f, 0f)) : Joint.Ball(body, new V3(0f, 0.15f, 0f), last, new V3(0f, -0.15f, 0f)));
                last = body;
            }
            for (int t = 0; t < 600; t++) w.Step(4);
            float worst = 0f, total = 0f;
            for (int i = 0; i < w.Joints.Length; i++)
            {
                var j = w.Joints[i];
                var a = w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos);
                var b = j.BodyB < 0 ? j.FrameB.pos : w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos);
                float gap = M.Distance(a, b);
                Assert.True(float.IsFinite(gap));
                worst = MathF.Max(worst, gap);
                total += gap;
            }
            Assert.InRange(worst, 0f, 0.3f);
            Assert.InRange(total / w.Joints.Length, 0f, 0.12f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WarmStepsAllocateNothing()
    {
        var w = Rigs(false);
        try
        {
            for (int i = 0; i < 10; i++)
            {
                w.Step();
                w.Step(4);
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++)
            {
                w.Step();
                w.Step(4);
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            w.Dispose();
        }
    }
}
