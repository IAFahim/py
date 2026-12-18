using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class PrismaticJointTests
{
    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    static Pose Frame(V3 axis, V3 pos)
    {
        var x = M.Normalize(axis);
        var c = M.Cross(new V3(1f, 0f, 0f), x);
        float s = M.Length(c);
        var rot = s < 1e-6f ? Q.Identity : M.AxisAngle(c / s, M.Atan2(s, x.x));
        return new Pose(rot, pos);
    }

    [Fact]
    public void SlidesOnlyAlongTheAxis()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.2f, 0.25f), Q.Identity);
            var origin = new V3(0f, 5f, 0f);
            int b = w.AddDynamic(box, new Pose(Q.Identity, origin), 3f, Filter.Default);
            var axis = M.Normalize(new V3(1f, -0.6f, 0.4f));
            var frame = Frame(axis, origin);
            w.AddJoint(Joint.Prismatic(Joint.World, frame, b, new Pose(frame.rot, V3.Zero)));
            uint seed = 12345u;
            float worstPerp = 0f, worstAngle = 0f;
            for (int i = 0; i < 240; i++)
            {
                if (i % 7 == 0)
                {
                    seed ^= seed << 13; seed ^= seed >> 17; seed ^= seed << 5;
                    var dir = new V3((seed & 255) / 128f - 1f, ((seed >> 8) & 255) / 128f - 1f, ((seed >> 16) & 255) / 128f - 1f);
                    w.AddPush(new Push { Body = b, Impulse = dir * 4f, AngularImpulse = new V3(dir.z, dir.x, dir.y) * 2f });
                }
                w.Step();
                var p = w.Bodies[b].Pose;
                var off = p.pos - origin;
                var perp = off - axis * M.Dot(off, axis);
                worstPerp = MathF.Max(worstPerp, M.Length(perp));
                worstAngle = MathF.Max(worstAngle, Angle(p.rot, Q.Identity));
            }
            var end = w.Bodies[b].Pose.pos - origin;
            Assert.True(M.Dot(end, axis) > 1f, M.Dot(end, axis).ToString());
            Assert.InRange(worstPerp, 0f, 0.01f);
            Assert.InRange(worstAngle, 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void StopsAtItsLimits()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            var origin = new V3(0f, 4f, 0f);
            int b = w.AddDynamic(box, new Pose(Q.Identity, origin), 2f, Filter.Default);
            var frame = Frame(V3.Up, origin);
            int ji = w.AddJoint(Joint.Prismatic(Joint.World, frame, b, new Pose(frame.rot, V3.Zero), -0.5f, 0.25f));
            for (int i = 0; i < 120; i++) w.Step();
            Assert.InRange(w.Bodies[b].Pose.pos.y - origin.y, -0.51f, -0.49f);
            Assert.True(w.Joints[ji].LowerImpulse > 0f);
            float top = float.MinValue;
            w.AddPush(new Push { Body = b, VelocityChange = new V3(0f, 12f, 0f) });
            for (int i = 0; i < 120; i++)
            {
                w.Step();
                top = MathF.Max(top, w.Bodies[b].Pose.pos.y - origin.y);
            }
            Assert.InRange(top, 0.2f, 0.26f);
            Assert.InRange(w.Bodies[b].Pose.pos.y - origin.y, -0.51f, -0.49f);
            Assert.InRange(MathF.Abs(w.Bodies[b].Pose.pos.x) + MathF.Abs(w.Bodies[b].Pose.pos.z), 0f, 1e-3f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void MotorReachesTargetSpeed()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            var origin = new V3(0f, 2f, 0f);
            int b = w.AddDynamic(box, new Pose(Q.Identity, origin), 5f, Filter.Default);
            w.MotionRef(b).LinearDamping = 0f;
            var axis = M.Normalize(new V3(0f, 0.3f, 1f));
            var frame = Frame(axis, origin);
            var joint = Joint.Prismatic(Joint.World, frame, b, new Pose(frame.rot, V3.Zero));
            joint.EnableMotor = 1;
            joint.MotorSpeed = 2f;
            joint.MaxMotorTorque = 50f;
            w.AddJoint(joint);
            for (int i = 0; i < 30; i++) w.Step();
            var before = w.Bodies[b].Pose.pos;
            for (int i = 0; i < 6; i++) w.Step();
            var delta = w.Bodies[b].Pose.pos - before;
            float speed = M.Dot(delta, axis) / (6f * w.FixedDelta);
            Assert.InRange(speed, 1.98f, 2.02f);
            Assert.InRange(M.Length(delta - axis * M.Dot(delta, axis)), 0f, 1e-3f);
            Assert.InRange(M.Dot(w.MotionRef(b).Linear, axis), 1.98f, 2.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WeakMotorAcceleratesAtItsForceLimit()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, V3.Zero), 10f, Filter.Default);
            w.MotionRef(b).LinearDamping = 0f;
            var joint = Joint.Prismatic(Joint.World, Pose.Identity, b, Pose.Identity);
            joint.EnableMotor = 1;
            joint.MotorSpeed = 100f;
            joint.MaxMotorTorque = 20f;
            w.AddJoint(joint);
            for (int i = 0; i < 60; i++) w.Step();
            Assert.InRange(w.MotionRef(b).Linear.x, 2f * 0.98f, 2f * 1.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void SpringDriveSettlesAtTargetPosition()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            var origin = new V3(0f, 3f, 0f);
            int b = w.AddDynamic(box, new Pose(Q.Identity, origin), 1f, Filter.Default);
            var frame = Frame(new V3(1f, 0f, 0f), origin);
            var joint = Joint.Prismatic(Joint.World, frame, b, new Pose(frame.rot, V3.Zero));
            joint.EnableDrive = 1;
            joint.Drive = new JointDrive { TargetPosition = 0.75f, Stiffness = 200f, Damping = 20f };
            w.AddJoint(joint);
            for (int i = 0; i < 300; i++) w.Step();
            var p = w.Bodies[b].Pose.pos;
            Assert.InRange(p.x, 0.74f, 0.76f);
            Assert.InRange(p.y, origin.y - 0.005f, origin.y + 0.005f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void SlidesAlongARotatingBody()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int arm = w.Shapes.AddBox(V3.Zero, new V3(1.5f, 0.1f, 0.1f), Q.Identity);
            int bead = w.Shapes.AddSphere(V3.Zero, 0.1f);
            var pivot = new V3(0f, 3f, 0f);
            int a = w.AddDynamic(arm, new Pose(Q.Identity, pivot), 4f, new Filter(1u, 0u, 0));
            int c = w.AddDynamic(bead, new Pose(Q.Identity, pivot + new V3(0.3f, 0f, 0f)), 0.5f, new Filter(1u, 0u, 0));
            w.MotionRef(a).AngularDamping = 0f;
            w.MotionRef(c).LinearDamping = 0f;
            var axisUp = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
            var hinge = Joint.Hinge(a, axisUp, Joint.World, new Pose(axisUp.rot, pivot));
            hinge.EnableMotor = 1;
            hinge.MotorSpeed = 2f;
            hinge.MaxMotorTorque = 200f;
            w.AddJoint(hinge);
            w.AddJoint(Joint.Prismatic(a, Pose.Identity, c, Pose.Identity, -1.4f, 1.4f));
            float worst = 0f;
            for (int i = 0; i < 180; i++)
            {
                w.Step();
                var pa = w.Bodies[a].Pose;
                var local = pa.InverseApply(w.Bodies[c].Pose.pos);
                worst = MathF.Max(worst, MathF.Abs(local.y) + MathF.Abs(local.z));
            }
            var end = w.Bodies[a].Pose.InverseApply(w.Bodies[c].Pose.pos);
            Assert.InRange(end.x, 1.35f, 1.41f);
            Assert.InRange(worst, 0f, 0.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Rig()
    {
        var w = World.Create();
        int ground = w.Shapes.AddBox(V3.Zero, new V3(20f, 0.5f, 20f), Q.Identity);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.25f);
        w.AddStatic(ground, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        for (int i = 0; i < 12; i++)
        {
            var origin = new V3(-6f + i, 3f + 0.2f * i, (i % 3) - 1f);
            int b = w.AddDynamic(box, new Pose(M.AxisAngle(V3.Up, 0.1f * i), origin), 1f + 0.25f * i, Filter.Default);
            var frame = Frame(new V3(0.2f * (i % 4), -1f, 0.1f * (i % 5)), origin);
            var j = Joint.Prismatic(Joint.World, frame, b, new Pose(M.Conjugate(M.AxisAngle(V3.Up, 0.1f * i)) * frame.rot, V3.Zero), -2.5f, 0.5f);
            if (i % 3 == 1)
            {
                j.EnableMotor = 1;
                j.MotorSpeed = 0.5f;
                j.MaxMotorTorque = 30f;
            }
            if (i % 3 == 2)
            {
                j.EnableDrive = 1;
                j.Drive = new JointDrive { TargetPosition = -1f, Stiffness = 80f, Damping = 5f, MaxForce = 60f };
            }
            w.AddJoint(j);
            int s = w.AddDynamic(ball, new Pose(Q.Identity, origin + new V3(0.1f, 1.5f, 0f)), 0.5f, Filter.Default);
            if (i % 2 == 0) w.AddJoint(Joint.Prismatic(b, new Pose(Q.Identity, new V3(0f, 0.6f, 0f)), s, Pose.Identity, -0.2f, 1.5f));
        }
        return w;
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameBits()
    {
        var a = Rig();
        var b = Rig();
        try
        {
            for (int i = 0; i < 240; i++)
            {
                a.Step();
                b.Step(4);
                Assert.Equal(a.Digest(), b.Digest());
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    [Fact]
    public void CaptureAndRestoreReplayBitForBit()
    {
        const int run = 180;
        var w = Rig();
        var other = Rig();
        byte* snap = null;
        try
        {
            for (int i = 0; i < 45; i++) w.Step();
            int size = w.SnapshotSize;
            snap = (byte*)NativeMemory.Alloc((nuint)size);
            w.Capture(snap);
            var joints = new Joint[w.Joints.Length];
            for (int i = 0; i < joints.Length; i++) joints[i] = w.Joints[i];
            var digests = new ulong[run];
            for (int i = 0; i < run; i++)
            {
                w.Step();
                digests[i] = w.Digest();
            }
            other.Restore(snap);
            for (int i = 0; i < joints.Length; i++)
            {
                Assert.Equal(JointType.Prismatic, other.Joints[i].Type);
                Assert.Equal(BitConverter.SingleToInt32Bits(joints[i].LinearImpulse.x), BitConverter.SingleToInt32Bits(other.Joints[i].LinearImpulse.x));
                Assert.Equal(BitConverter.SingleToInt32Bits(joints[i].AxialImpulse), BitConverter.SingleToInt32Bits(other.Joints[i].AxialImpulse));
                Assert.Equal(BitConverter.SingleToInt32Bits(joints[i].MotorImpulse), BitConverter.SingleToInt32Bits(other.Joints[i].MotorImpulse));
            }
            for (int i = 0; i < run; i++)
            {
                other.Step();
                Assert.Equal(digests[i], other.Digest());
            }
            w.Restore(snap);
            for (int i = 0; i < run; i++)
            {
                w.Step(4);
                Assert.Equal(digests[i], w.Digest());
            }
        }
        finally
        {
            NativeMemory.Free(snap);
            other.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void JointDriveKeepsItsLayout()
    {
        Assert.Equal(28, sizeof(JointDrive));
        var d = new JointDrive { TargetPosition = 1.5f, MaxForce = 7f };
        Assert.Equal(1.5f, d.Target.x);
        Assert.Equal(7f, d.MaxTorque);
    }

    [Fact]
    public void JointFactoriesAllocateNothing()
    {
        var frame = new Pose(M.AxisAngle(V3.Up, 0.3f), new V3(1f, 2f, 3f));
        float sum = 0f;
        long before = GC.GetAllocatedBytesForCurrentThread();
        for (int i = 0; i < 100; i++)
        {
            sum += Joint.Prismatic(i, frame, i + 1, Pose.Identity).BodyB;
            sum += Joint.Prismatic(i, frame, i + 1, Pose.Identity, -1f, 1f).MaxDistance;
            sum += Joint.Hinge(i, frame, i + 1, Pose.Identity).BodyB;
            sum += Joint.Hinge(i, frame, i + 1, Pose.Identity, -1f, 1f).UpperAngle;
            sum += Joint.Fixed(i, frame, i + 1, Pose.Identity).BodyB;
            sum += Joint.Ball(i, V3.Zero, i + 1, V3.Up).BodyB;
            sum += Joint.Distance(i, V3.Zero, i + 1, V3.Up, 0.5f, 1f).MaxDistance;
            sum += Joint.Rope(i, V3.Zero, i + 1, V3.Up, 2f).MaxDistance;
        }
        Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        Assert.True(sum > 0f);
    }

    [Fact]
    public void WarmStepsAllocateNothing()
    {
        var w = Rig();
        try
        {
            for (int i = 0; i < 10; i++) w.Step();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++) w.Step();
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            w.Dispose();
        }
    }
}
