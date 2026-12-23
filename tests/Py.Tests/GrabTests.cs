using Py;
using Xunit;

namespace Py.Tests;

public unsafe class GrabTests
{
    static int Crate(ref World world, float mass = 1f, V3 center = default, Q? rotation = null)
    {
        int shape = world.Shapes.AddBox(default, new V3(0.25f), Q.Identity);
        return world.AddDynamic(shape, new Pose(rotation ?? Q.Identity, center), mass, Filter.Default);
    }

    static Joint Grab(int crate, V3 target, float maxForce = 80f) =>
        Joint.Grab(crate, default, Joint.World, target, 400f, 35f, maxForce);

    static void Step(ref World world, int ticks)
    {
        for (int i = 0; i < ticks; i++) world.Step();
    }

    [Fact]
    public void LiftsHoldsAndReleasesASleepingCrate()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w);
            int grab = w.AddJoint(Grab(crate, V3.Up * 2f));
            Step(ref w, 180);
            Assert.InRange(w.Bodies[crate].Pose.pos.y, 1.96f, 2f);
            Assert.True(w.IsSleeping(crate));
            Assert.True(w.SetGrabTarget(grab, V3.Up * 2f));
            Assert.True(w.IsSleeping(crate));
            Assert.True(w.SetGrabTarget(grab, V3.Up * 3f));
            Assert.False(w.IsSleeping(crate));
            Step(ref w, 180);
            Assert.InRange(w.Bodies[crate].Pose.pos.y, 2.96f, 3f);
            Assert.True(w.IsSleeping(crate));
            Assert.True(w.RemoveGrab(grab));
            Assert.False(w.RemoveGrab(grab));
            Assert.False(w.SetGrabTarget(grab, V3.Up * 4f));
            Assert.False(w.IsSleeping(crate));
            Step(ref w, 30);
            Assert.True(w.Bodies[crate].Pose.pos.y < 2f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void ForceCapIsAVectorAndCannotLiftAnOverweightCrate()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w, 4f);
            int grab = w.AddJoint(Grab(crate, new V3(4f, 5f, 6f), 20f));
            float limit = 20f * w.FixedDelta / (w.Substeps * w.SolverIterations);
            for (int tick = 0; tick < 30; tick++)
            {
                w.Step();
                Assert.InRange(M.Length(w.Joints[grab].LinearImpulse), limit * 0.99999f, limit * 1.00001f);
                Assert.True(w.MotionRef(crate).Linear.y < 0f);
            }
            Assert.True(w.Bodies[crate].Pose.pos.y < -0.5f);
        }
        finally { w.Dispose(); }
    }

    static V3 Circle(int tick)
    {
        float angle = tick * 0.025f;
        return new V3(M.Cos(angle), 1f, M.Sin(angle));
    }

    [Fact]
    public void FollowsACircleWithBoundedLag()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w, center: Circle(0));
            int grab = w.AddJoint(Grab(crate, Circle(0)));
            for (int tick = 1; tick <= 240; tick++)
            {
                var target = Circle(tick);
                Assert.True(w.SetGrabTarget(grab, target));
                w.Step();
                Assert.InRange(M.Length(w.Bodies[crate].Pose.pos - target), 0f, 0.16f);
            }
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AWallStillStopsTheGrabbedCrate()
    {
        var w = World.Create();
        try
        {
            w.Gravity = default;
            w.Solver.SleepVelocity = -1f;
            int wall = w.Shapes.AddBox(default, new V3(0.1f, 2f, 2f), Q.Identity);
            w.AddStatic(wall, new Pose(Q.Identity, V3.Right), Filter.Default);
            int crate = Crate(ref w);
            w.AddJoint(Grab(crate, V3.Right * 2f));
            Step(ref w, 180);
            Assert.InRange(w.Bodies[crate].Pose.pos.x, 0.61f, 0.67f);
            Assert.True(w.ContactPointCount > 0);
        }
        finally { w.Dispose(); }
    }

    static JointDrive Hold => new JointDrive { Target = Q.Identity, Stiffness = 90f, Damping = 9f, MaxTorque = 30f };

    [Fact]
    public void AngularHoldLevelsAnOffCenterGrab()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w, rotation: M.EulerXyz(new V3(0.4f, 0.3f, -0.6f)));
            V3 anchor = new V3(0.18f, 0.12f, 0.05f);
            V3 target = V3.Up * 2f;
            int grab = w.AddJoint(Joint.Grab(crate, anchor, Joint.World, target, 400f, 35f, 80f, Hold));
            float limit = Hold.MaxTorque * w.FixedDelta / (w.Substeps * w.SolverIterations);
            for (int i = 0; i < 180; i++)
            {
                w.Step();
                Assert.InRange(M.Length(w.Joints[grab].AngularImpulse), 0f, limit * 1.00001f);
            }
            var pose = w.Bodies[crate].Pose;
            Assert.InRange(M.Length(M.AngularDelta(Q.Identity, pose.rot)), 0f, 0.025f);
            Assert.InRange(M.Length(pose.Apply(anchor) - target), 0f, 0.04f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void TargetsABodyLocalPointAndPullsBackOnADynamicBody(bool kinematic)
    {
        var w = World.Create();
        try
        {
            w.Gravity = default;
            int crate = Crate(ref w);
            var rotation = M.EulerXyz(V3.Forward * (M.Pi * 0.5f));
            var pose = new Pose(rotation, V3.Right * 2f);
            int other = kinematic
                ? w.AddKinematic(w.Bodies[crate].Shape, pose, Filter.Default)
                : Crate(ref w, 4f, pose.pos, rotation);
            int grab = w.AddJoint(Joint.Grab(crate, default, other, V3.Right, 300f, 40f, 80f));
            var local = V3.Right * 0.9f;
            for (int tick = 0; tick < 150; tick++)
            {
                if (kinematic)
                    w.Follow(other, new Pose(rotation, pose.pos + V3.Forward * (tick * 0.005f)), w.FixedDelta);
                Assert.True(w.SetGrabTarget(grab, local));
                w.Step();
            }

            Assert.InRange(M.Length(w.Bodies[other].Pose.Apply(local) - w.Bodies[crate].Pose.pos), 0f, 0.07f);
            if (!kinematic)
            {
                var center = (w.Bodies[crate].Pose.pos + w.Bodies[other].Pose.pos * 4f) / 5f;
                Assert.InRange(M.Length(center - pose.pos * 0.8f), 0f, 0.005f);
                Assert.True(M.Length(w.Bodies[other].Pose.pos - pose.pos) > 0.2f);
            }
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void CapturesTheTargetAndBothWarmImpulses()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w);
            int grab = w.AddJoint(Joint.Grab(crate, new V3(0.15f), Joint.World, Circle(0), 400f, 35f, 80f, Hold));
            Step(ref w, 10);
            int size = w.SnapshotSize;
            byte* snapshot = stackalloc byte[size];
            w.Capture(snapshot);
            ulong captured = w.Digest();
            Assert.True(M.Length(w.Joints[grab].LinearImpulse) > 0f);
            Assert.True(M.Length(w.Joints[grab].AngularImpulse) > 0f);
            var expected = new ulong[60];
            for (int i = 0; i < expected.Length; i++)
            {
                w.SetGrabTarget(grab, Circle(i));
                w.Step();
                expected[i] = w.Digest();
            }

            w.Restore(snapshot);
            Assert.Equal(captured, w.Digest());
            for (int i = 0; i < expected.Length; i++)
            {
                w.SetGrabTarget(grab, Circle(i));
                w.Step(4);
                Assert.Equal(expected[i], w.Digest());
            }
        }
        finally { w.Dispose(); }
    }

    const int RigCount = 272;

    static V3 RigOrigin(int rig) => new V3(rig * 2f, 1.2f, 0f);

    static World MixedRigs()
    {
        var w = World.Create(RigCount * 3 + 1);
        w.Solver.SleepVelocity = -1f;
        var floorCenter = new V3(RigCount, -0.5f, 0f);
        int floor = w.Shapes.AddBox(floorCenter, new V3(RigCount + 1f, 0.5f, 2f), Q.Identity);
        w.AddStatic(floor, Pose.Identity, Filter.Default);
        int shape = w.Shapes.AddSphere(default, 0.2f);
        for (int i = 0; i < RigCount; i++)
        {
            var origin = RigOrigin(i);
            int a = w.AddDynamic(shape, new Pose(Q.Identity, origin), 1f, Filter.Zero);
            int b = w.AddDynamic(shape, new Pose(Q.Identity, origin - V3.Up), 1f, Filter.Default);
            w.AddJoint(Joint.Grab(a, default, Joint.World, origin, 400f, 35f, 80f, Hold));
            w.AddJoint(Joint.Ball(a, V3.Down * 0.5f, b, V3.Up * 0.5f));
            int c = w.AddDynamic(shape, new Pose(Q.Identity, origin + V3.Forward), 1f, Filter.Zero);
            w.AddJoint(Joint.Ball(c, default, Joint.World, origin + V3.Forward));
        }
        return w;
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void WorkerGroupsMatchOneWorkerBitForBit(bool scalar)
    {
        var serial = MixedRigs();
        var parallel = MixedRigs();
        try
        {
            serial.ScalarJoints = parallel.ScalarJoints = scalar;
            for (int tick = 0; tick < 90; tick++)
            {
                for (int i = 0; i < RigCount; i++)
                {
                    var target = RigOrigin(i) + Circle(tick) * 0.15f;
                    serial.SetGrabTarget(i * 3, target);
                    parallel.SetGrabTarget(i * 3, target);
                }
                serial.Step();
                parallel.Step(4);
                Assert.Equal(4, parallel.JointParts);
                if (tick == 0) Assert.Equal(RigCount, parallel.ColorLaneCount(0));
                Assert.Equal(serial.Digest(), parallel.Digest());
            }
        }
        finally
        {
            serial.Dispose();
            parallel.Dispose();
        }
    }

    [Fact]
    public void WarmTargetUpdatesAndStepsAllocateZeroBytes()
    {
        var w = World.Create();
        try
        {
            int crate = Crate(ref w);
            int grab = w.AddJoint(Grab(crate, Circle(0)));
            for (int i = 0; i < 120; i++)
            {
                w.SetGrabTarget(grab, Circle(i));
                w.Step();
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 120; i < 240; i++)
            {
                w.SetGrabTarget(grab, Circle(i));
                w.Step();
            }
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally { w.Dispose(); }
    }
}
