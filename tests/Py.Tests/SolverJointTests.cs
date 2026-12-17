using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class SolverJointTests
{
    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    [Fact]
    public void FixedJointHoldsPoseUnderGravity()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.1f, 0.1f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0.5f, 3f, 0f)), 2f, Filter.Default);
            var anchor = new Pose(Q.Identity, new V3(0f, 3f, 0f));
            w.AddJoint(Joint.Fixed(b, new Pose(Q.Identity, new V3(-0.5f, 0f, 0f)), Joint.World, anchor));
            for (int i = 0; i < 300; i++) w.Step();
            var p = w.Bodies[b].Pose;
            Assert.InRange(M.Distance(p.pos, new V3(0.5f, 3f, 0f)), 0f, 0.01f);
            Assert.InRange(Angle(p.rot, Q.Identity), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void HingeMotorReachesTargetSpeed()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f, 0.1f, 0.5f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 2f, 0f)), 1f, Filter.Default);
            w.MotionRef(b).AngularDamping = 0f;
            var axisUp = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
            var joint = Joint.Hinge(b, axisUp, Joint.World, new Pose(axisUp.rot, new V3(0f, 2f, 0f)));
            joint.EnableMotor = 1;
            joint.MotorSpeed = 3f;
            joint.MaxMotorTorque = 100f;
            w.AddJoint(joint);
            for (int i = 0; i < 60; i++) w.Step();
            var before = w.Bodies[b].Pose.rot;
            for (int i = 0; i < 6; i++) w.Step();
            var after = w.Bodies[b].Pose.rot;
            float rate = Angle(before, after) / (6f * w.FixedDelta);
            Assert.InRange(rate, 2.9f, 3.1f);
            Assert.InRange(M.Distance(w.Bodies[b].Pose.pos, new V3(0f, 2f, 0f)), 0f, 0.005f);
            var axis = w.Bodies[b].Pose.Rotate(V3.Up);
            Assert.InRange(axis.y, 0.999f, 1.001f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BallChainHangsConnected()
    {
        var w = World.Create();
        try
        {
            int link = w.Shapes.AddCapsule(new V3(0f, -0.4f, 0f), new V3(0f, 0.4f, 0f), 0.1f);
            const int n = 6;
            var ids = new int[n];
            for (int i = 0; i < n; i++)
            {
                var pos = new V3(0.5f + i, 10f, 0f);
                ids[i] = w.AddDynamic(link, new Pose(M.AxisAngle(V3.Forward, M.HalfPi), pos), 1f, new Filter(1u, ~0u, -1));
            }
            w.AddJoint(Joint.Ball(Joint.World, new V3(0f, 10f, 0f), ids[0], new V3(0f, 0.5f, 0f)));
            for (int i = 1; i < n; i++) w.AddJoint(Joint.Ball(ids[i - 1], new V3(0f, -0.5f, 0f), ids[i], new V3(0f, 0.5f, 0f)));
            float worst = 0f;
            for (int s = 0; s < 400; s++)
            {
                w.Step();
                worst = MathF.Max(worst, M.Distance(w.Bodies[ids[0]].Pose.Apply(new V3(0f, 0.5f, 0f)), new V3(0f, 10f, 0f)));
                for (int i = 1; i < n; i++)
                {
                    var a = w.Bodies[ids[i - 1]].Pose.Apply(new V3(0f, -0.5f, 0f));
                    var b = w.Bodies[ids[i]].Pose.Apply(new V3(0f, 0.5f, 0f));
                    worst = MathF.Max(worst, M.Distance(a, b));
                }
            }
            Assert.InRange(worst, 0f, 0.02f);
            var tip = w.Bodies[ids[n - 1]].Pose.Apply(new V3(0f, -0.5f, 0f));
            Assert.InRange(M.Distance(tip, new V3(0f, 10f, 0f)), 0f, n + 0.02f);
            Assert.True(tip.y < 10f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void JointBreaksAboveImpulseAndHoldsBelow()
    {
        var w = World.Create();
        try
        {
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int weak = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 5f, 0f)), 10f, Filter.Default);
            int strong = w.AddDynamic(box, new Pose(Q.Identity, new V3(5f, 5f, 0f)), 10f, Filter.Default);
            var jw = Joint.Ball(Joint.World, new V3(0f, 5.2f, 0f), weak, new V3(0f, 0.2f, 0f));
            jw.BreakImpulse = 0.5f;
            var js = Joint.Ball(Joint.World, new V3(5f, 5.2f, 0f), strong, new V3(0f, 0.2f, 0f));
            js.BreakImpulse = 5f;
            int iw = w.AddJoint(jw);
            int iS = w.AddJoint(js);
            for (int i = 0; i < 60; i++) w.Step();
            Assert.Equal(1, w.Joints[iw].Broken);
            Assert.Equal(0, w.Joints[iw].Enabled);
            Assert.Equal(0, w.Joints[iS].Broken);
            Assert.True(w.Bodies[weak].Pose.pos.y < 3f);
            Assert.InRange(w.Bodies[strong].Pose.pos.y, 4.99f, 5.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BallDriveTurnsToTarget()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int b = w.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 2f, 0f)), 1f, Filter.Default);
            var joint = Joint.Ball(Joint.World, new V3(0f, 2f, 0f), b, V3.Zero);
            joint.EnableDrive = 1;
            var target = M.AxisAngle(V3.Up, 1f);
            joint.Drive = new JointDrive { Target = target, Stiffness = 50f, Damping = 10f, MaxTorque = 0f };
            w.AddJoint(joint);
            for (int i = 0; i < 240; i++) w.Step();
            Assert.InRange(Angle(w.Bodies[b].Pose.rot, target), 0f, 0.02f);
        }
        finally
        {
            w.Dispose();
        }
    }
}
