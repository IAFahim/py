using System;
using Py;
using Xunit;

namespace Py.Tests;

public class OffsetHingeTests
{
    static World LongLeverChain(int substeps, float stiffness, float ratio, float target, float limit, int chains = 1)
    {
        var w = World.Create(chains * 3 + 8);
        w.Gravity = V3.Zero;
        w.Substeps = substeps;
        w.Solver.SleepVelocity = -1f;
        var frame = new Pose(M.AxisAngle(V3.Up, -0.5f * M.Pi), V3.Zero);
        int shape = w.Shapes.AddBox(new V3(1f, 0f, 0f), new V3(0.1f, 0.05f, 0.05f), Q.Identity);
        for (int c = 0; c < chains; c++)
        {
            var root = new V3(0f, 0f, c);
            int parent = Joint.World;
            var parentFrame = new Pose(frame.rot, root);
            for (int i = 0; i < 3; i++)
            {
                int bar = w.AddDynamic(shape, new Pose(Q.Identity, root + new V3(1.1f * i, 0f, 0f)), 0.5f, new Filter(1, 0, 0));
                float damping = 2f * ratio * MathF.Sqrt(stiffness * 0.5f * 1.21f * (3 - i) * (3 - i));
                var servo = Joint.Servo(parent, parentFrame, bar, frame, target, stiffness, damping, 0f);
                if (limit > 0f)
                {
                    servo.EnableLimit = 1;
                    servo.LowerAngle = -limit;
                    servo.UpperAngle = limit;
                }
                w.AddJoint(servo);
                parent = bar;
                parentFrame = new Pose(frame.rot, new V3(1.1f, 0f, 0f));
            }
        }
        return w;
    }

    [Theory]
    [InlineData(3, 1000f, 0.2f, 2f, 1.5f)]
    [InlineData(3, 5000f, 1f, 2f, 1.5f)]
    [InlineData(4, 20000f, 1f, 2f, 1.5f)]
    [InlineData(3, 5000f, 1f, 1.4f, 1.5f)]
    [InlineData(4, 20000f, 1f, 1.5f, 1.5f)]
    [InlineData(3, 5000f, 1f, 1.5f, 0f)]
    [InlineData(4, 20000f, 1f, 1.5f, 0f)]
    public void AServoChainOnLongLeversRestsAtItsTargetOrStop(int substeps, float stiffness, float ratio, float target, float limit)
    {
        var w = LongLeverChain(substeps, stiffness, ratio, target, limit);
        try
        {
            for (int t = 0; t < 900; t++) w.Step();
            float expected = limit > 0f ? MathF.Min(target, limit) : target;
            var parent = Q.Identity;
            for (int i = 0; i < w.BodyCount; i++)
            {
                Assert.InRange(M.Length(w.Motions[i].Angular), 0f, 0.05f);
                var rotation = w.Bodies[i].Pose.rot;
                var wanted = M.AxisAngle(V3.Forward, expected);
                var turned = M.Conjugate(parent) * rotation;
                float along = MathF.Abs(turned.x * wanted.x + turned.y * wanted.y + turned.z * wanted.z + turned.w * wanted.w);
                Assert.InRange(along, 0.9999f, 1.0001f);
                parent = rotation;
            }
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void WorkerCountDoesNotChangeTheBits()
    {
        var one = LongLeverChain(3, 5000f, 1f, 2f, 1.5f, 24);
        var four = LongLeverChain(3, 5000f, 1f, 2f, 1.5f, 24);
        try
        {
            for (int t = 0; t < 120; t++)
            {
                one.Step(1);
                four.Step(4);
                Assert.Equal(one.Digest(), four.Digest());
            }
            Assert.Equal(4, four.JointParts);
        }
        finally
        {
            one.Dispose();
            four.Dispose();
        }
    }

    [Fact]
    public void WarmStepsAllocateNothing()
    {
        var w = LongLeverChain(3, 5000f, 1f, 2f, 1.5f);
        try
        {
            for (int t = 0; t < 60; t++) w.Step();
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int t = 0; t < 120; t++) w.Step();
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally { w.Dispose(); }
    }
}
