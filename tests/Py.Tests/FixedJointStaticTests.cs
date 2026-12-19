using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class FixedJointStaticTests
{
    const float Half = 0.25f;

    static float Drift(in World w, in Joint j)
    {
        var pa = j.BodyA >= 0 ? w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos) : j.FrameA.pos;
        var pb = j.BodyB >= 0 ? w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos) : j.FrameB.pos;
        return M.Distance(pa, pb);
    }

    static void Weld(ref World w, int a, V3 ca, int b, V3 cb, V3 at) =>
        w.AddJoint(Joint.Fixed(a, new Pose(Q.Identity, a == Joint.World ? at : at - ca), b, new Pose(Q.Identity, at - cb)));

    static World Wall(bool toWorld, bool collide)
    {
        var w = World.Create();
        w.Solver.SleepVelocity = -1f;
        var filter = collide ? Filter.Default : new Filter(1u, 0u, 0);
        int box = w.Shapes.AddBox(V3.Zero, new V3(Half), Q.Identity);
        int slab = w.Shapes.AddBox(V3.Zero, new V3(5f, Half, 5f), Q.Identity);
        var gc = new V3(0f, -Half, 0f);
        int ground = w.AddStatic(slab, new Pose(Q.Identity, gc), filter);
        Span<int> ids = stackalloc int[16];
        Span<V3> c = stackalloc V3[16];
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++)
            {
                int k = y * 4 + x;
                c[k] = new V3(x * 2f * Half - 3f * Half, Half + y * 2f * Half, 0f);
                ids[k] = w.AddDynamic(box, new Pose(Q.Identity, c[k]), 1f, filter);
            }
        for (int y = 0; y < 4; y++)
            for (int x = 0; x < 4; x++)
            {
                int k = y * 4 + x;
                if (x < 3) Weld(ref w, ids[k], c[k], ids[k + 1], c[k + 1], (c[k] + c[k + 1]) * 0.5f);
                if (y < 3) Weld(ref w, ids[k], c[k], ids[k + 4], c[k + 4], (c[k] + c[k + 4]) * 0.5f);
            }
        for (int x = 0; x < 4; x++)
        {
            var at = c[x] - new V3(0f, Half, 0f);
            if (toWorld) Weld(ref w, Joint.World, V3.Zero, ids[x], c[x], at);
            else Weld(ref w, ground, gc, ids[x], c[x], at);
        }
        return w;
    }

    static World Cantilever(int links, int root)
    {
        var w = World.Create();
        w.Solver.SleepVelocity = -1f;
        var none = new Filter(1u, 0u, 0);
        int box = w.Shapes.AddBox(V3.Zero, new V3(Half), Q.Identity);
        var rc = new V3(0f, 5f, 0f);
        int prev = root switch
        {
            0 => w.AddStatic(box, new Pose(Q.Identity, rc), none),
            1 => Joint.World,
            _ => w.AddKinematic(box, new Pose(Q.Identity, rc), none)
        };
        var pc = rc;
        for (int i = 0; i < links; i++)
        {
            var ci = rc + new V3(2f * Half * (i + 1), 0f, 0f);
            int b = w.AddDynamic(box, new Pose(Q.Identity, ci), 1f, none);
            Weld(ref w, prev, pc, b, ci, (pc + ci) * 0.5f);
            prev = b;
            pc = ci;
        }
        return w;
    }

    static void Measure(in World w, out float drift, out float linear, out float angular, out float step)
    {
        drift = linear = angular = step = 0f;
        for (int i = 0; i < w.Joints.Length; i++)
        {
            var j = w.Joints[i];
            if (j.Type != JointType.Fixed) continue;
            drift = MathF.Max(drift, Drift(w, j));
            linear = MathF.Max(linear, M.Length(j.LinearImpulse));
            angular = MathF.Max(angular, M.Length(j.AngularImpulse));
            step = MathF.Max(step, j.StepImpulse);
        }
    }

    [Theory]
    [InlineData(false, false)]
    [InlineData(true, false)]
    [InlineData(false, true)]
    [InlineData(true, true)]
    public void WallWeldedToGroundHoldsForAThousandTicks(bool toWorld, bool collide)
    {
        var w = Wall(toWorld, collide);
        try
        {
            float worst = 0f, peakLinear = 0f, peakAngular = 0f, peakStep = 0f;
            for (int t = 0; t < 1000; t++)
            {
                w.Step();
                Measure(w, out float d, out float l, out float a, out float s);
                if (t < 10) continue;
                worst = MathF.Max(worst, d);
                peakLinear = MathF.Max(peakLinear, l);
                peakAngular = MathF.Max(peakAngular, a);
                peakStep = MathF.Max(peakStep, s);
            }
            Assert.InRange(worst, 0f, 0.001f);
            Assert.InRange(peakLinear, 0f, 0.25f);
            Assert.InRange(peakAngular, 0f, 0.05f);
            Assert.InRange(peakStep, 0f, 1f);
            float weight = 16f * 9.81f * w.FixedDelta;
            float carried = 0f;
            for (int i = w.Joints.Length - 4; i < w.Joints.Length; i++) carried += w.Joints[i].StepImpulse;
            if (!collide) Assert.InRange(carried, 0.98f * weight, 1.02f * weight);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void SingleBoxWeldedToStaticRests(int root)
    {
        var w = Cantilever(1, root);
        try
        {
            for (int t = 0; t < 1000; t++) w.Step();
            Measure(w, out float d, out _, out float a, out float s);
            Assert.InRange(d, 0f, 0.0005f);
            float g = 9.81f * w.FixedDelta;
            Assert.InRange(s, 0.99f * g, 1.01f * g);
            Assert.InRange(a, 0.97f * g * Half / 4f, 1.03f * g * Half / 4f);
            int body = w.Joints[0].BodyB;
            Assert.InRange(M.Length(w.Motions[body].Linear), 0f, 1e-3f);
            Assert.InRange(M.Distance(w.Bodies[body].Pose.pos, new V3(2f * Half, 5f, 0f)), 0f, 0.001f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(3, 0)]
    [InlineData(5, 0)]
    [InlineData(5, 1)]
    [InlineData(5, 2)]
    [InlineData(10, 0)]
    public void CantileverChainCarriesItsBendingMoment(int links, int root)
    {
        var w = Cantilever(links, root);
        try
        {
            float worst = 0f, peakStep = 0f, mid = 0f, last = 0f;
            for (int t = 0; t < 1000; t++)
            {
                w.Step();
                Measure(w, out float d, out _, out _, out float s);
                if (t == 499) mid = d;
                last = d;
                if (t < 50 * links) continue;
                worst = MathF.Max(worst, d);
                peakStep = MathF.Max(peakStep, s);
            }
            Assert.InRange(worst, 0f, links <= 5 ? 0.0015f : 0.004f);
            if (links <= 5) Assert.InRange(MathF.Abs(last - mid), 0f, 0.0001f);
            float g = 9.81f * w.FixedDelta;
            Assert.InRange(peakStep, 0f, 2f * g * links);
            var rootJoint = w.Joints[0];
            Assert.InRange(rootJoint.StepImpulse, 0.98f * g * links, 1.02f * g * links);
            {
                float arms = 0f;
                for (int i = 0; i < links; i++) arms += Half + 2f * Half * i;
                float moment = 9.81f * arms * w.FixedDelta / 4f;
                float slack = links <= 5 ? 0.03f : 0.05f;
                Assert.InRange(M.Length(rootJoint.AngularImpulse), (1f - slack) * moment, (1f + slack) * moment);
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WeldOnAMotorisedHingeComesToRest()
    {
        var w = World.Create();
        try
        {
            w.Solver.SleepVelocity = -1f;
            int box = w.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int ball = w.Shapes.AddSphere(V3.Zero, 0.4f);
            int arm = w.AddDynamic(box, new Pose(Q.Identity, new V3(12f, 3f, 12f)), 2f, Filter.Default);
            var hinge = Joint.Hinge(Joint.World, new Pose(Q.Identity, new V3(12f, 3f, 11.5f)), arm, new Pose(Q.Identity, new V3(0f, 0f, -0.5f)), -1f, 1f);
            hinge.EnableMotor = 1;
            hinge.MotorSpeed = 2f;
            hinge.MaxMotorTorque = 30f;
            w.AddJoint(hinge);
            int welded = w.AddDynamic(ball, new Pose(Q.Identity, new V3(12f, 3f, 13.5f)), 1f, Filter.Default);
            w.AddJoint(Joint.Fixed(arm, new Pose(Q.Identity, new V3(0f, 0f, 0.75f)), welded, new Pose(Q.Identity, new V3(0f, 0f, -0.75f))));
            for (int t = 0; t < 500; t++) w.Step();
            float lo = float.MaxValue, hi = 0f, fastest = 0f;
            for (int t = 0; t < 500; t++)
            {
                w.Step();
                float l = M.Length(w.Joints[1].LinearImpulse);
                lo = MathF.Min(lo, l);
                hi = MathF.Max(hi, l);
                fastest = MathF.Max(fastest, M.Length(w.Motions[welded].Linear));
                Assert.InRange(Drift(w, w.Joints[1]), 0f, 0.001f);
            }
            Assert.InRange(hi - lo, 0f, 1e-3f);
            Assert.InRange(fastest, 0f, 1e-3f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameBits()
    {
        var a = Wall(false, true);
        var b = Wall(false, true);
        try
        {
            for (int i = 0; i < 300; i++)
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
        const int run = 200;
        var w = Wall(true, true);
        var other = Wall(true, true);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            var digests = new ulong[run];
            for (int i = 0; i < run; i++)
            {
                w.Step();
                digests[i] = w.Digest();
            }
            other.Restore(snap);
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
    public void WarmStepsAllocateNothing()
    {
        var w = Wall(false, true);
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
