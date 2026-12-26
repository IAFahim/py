using System;
using Xunit;
using Xunit.Abstractions;

namespace Py.Tests;

public class HingeChainTests
{
    readonly ITestOutputHelper _output;
    public HingeChainTests(ITestOutputHelper output) => _output = output;

    [Theory]
    [InlineData(3, 1000f, 0.2f)]
    [InlineData(3, 5000f, 1f)]
    [InlineData(4, 20000f, 1f)]
    public void AChainOnLongLeversAimedPastItsLimitsComesToRest(int substeps, float stiffness, float ratio)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = substeps;
            w.Solver.SleepVelocity = -1f;
            var filter = new Filter(1, 0, 0);
            var frame = new Pose(M.AxisAngle(V3.Up, -0.5f * M.Pi), V3.Zero);
            int shape = w.Shapes.AddBox(new V3(1f, 0f, 0f), new V3(0.1f, 0.05f, 0.05f), Q.Identity);
            var bars = new int[3];
            int parent = Joint.World;
            var parentFrame = frame;
            for (int i = 0; i < 3; i++)
            {
                bars[i] = w.AddDynamic(shape, new Pose(Q.Identity, new V3(1.1f * i, 0f, 0f)), 0.5f, filter);
                float damping = 2f * ratio * MathF.Sqrt(stiffness * 0.5f * 1.21f * (3 - i) * (3 - i));
                var servo = Joint.Servo(parent, parentFrame, bars[i], frame, 2f, stiffness, damping, 0f);
                servo.EnableLimit = 1;
                servo.LowerAngle = -1.5f;
                servo.UpperAngle = 1.5f;
                w.AddJoint(servo);
                parent = bars[i];
                parentFrame = new Pose(frame.rot, new V3(1.1f, 0f, 0f));
            }
            float peak = 0f, rest = 0f;
            for (int t = 0; t < 900; t++)
            {
                w.Step();
                for (int i = 0; i < 3; i++)
                {
                    float speed = M.Length(w.Motions[bars[i]].Angular);
                    peak = MathF.Max(peak, speed);
                    if (t >= 840) rest = MathF.Max(rest, speed);
                }
            }
            _output.WriteLine($"substeps {substeps}, stiffness {stiffness}: peak {peak} rad/s, at the end {rest} rad/s, last bar at {w.Bodies[bars[2]].Pose.pos.x}, {w.Bodies[bars[2]].Pose.pos.y}, {w.Bodies[bars[2]].Pose.pos.z}");
            Assert.InRange(rest, 0f, 0.05f);
        }
        finally { w.Dispose(); }
    }
}
