using System;
using Py;
using Xunit;

namespace Py.Tests;

public class OffsetHingeTests
{
    static World LongLeverChain(int substeps, float stiffness, float ratio, float target, float limit)
    {
        var w = World.Create();
        w.Gravity = V3.Zero;
        w.Substeps = substeps;
        w.Solver.SleepVelocity = -1f;
        var frame = new Pose(M.AxisAngle(V3.Up, -0.5f * M.Pi), V3.Zero);
        int shape = w.Shapes.AddBox(new V3(1f, 0f, 0f), new V3(0.1f, 0.05f, 0.05f), Q.Identity);
        int parent = Joint.World;
        var parentFrame = frame;
        for (int i = 0; i < 3; i++)
        {
            int bar = w.AddDynamic(shape, new Pose(Q.Identity, new V3(1.1f * i, 0f, 0f)), 0.5f, new Filter(1, 0, 0));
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
    public void AServoChainOnLongLeversComesToRest(int substeps, float stiffness, float ratio, float target, float limit)
    {
        var w = LongLeverChain(substeps, stiffness, ratio, target, limit);
        try
        {
            for (int t = 0; t < 900; t++) w.Step();
            for (int i = 0; i < w.BodyCount; i++) Assert.InRange(M.Length(w.Motions[i].Angular), 0f, 0.05f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void WorkerCountDoesNotChangeTheBits()
    {
        var one = LongLeverChain(3, 5000f, 1f, 2f, 1.5f);
        var four = LongLeverChain(3, 5000f, 1f, 2f, 1.5f);
        try
        {
            for (int t = 0; t < 120; t++)
            {
                one.Step(1);
                four.Step(4);
                Assert.Equal(one.Digest(), four.Digest());
            }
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
