using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class StiffJointChainTests
{
    const float Half = 0.25f;
    static readonly Q ToY = M.AxisAngle(new V3(0f, 0f, 1f), M.Pi * 0.5f);
    static readonly Q ToZ = M.AxisAngle(new V3(0f, 1f, 0f), -M.Pi * 0.5f);

    static Joint Link(char t, int a, V3 fa, int b, V3 fb)
    {
        switch (t)
        {
            case 'F': return Joint.Fixed(a, new Pose(Q.Identity, fa), b, new Pose(Q.Identity, fb));
            case 'X': return Joint.Hinge(a, new Pose(Q.Identity, fa), b, new Pose(Q.Identity, fb));
            case 'Y': return Joint.Hinge(a, new Pose(ToY, fa), b, new Pose(ToY, fb));
            case 'y': return Joint.Hinge(a, new Pose(ToY, fa), b, new Pose(ToY, fb), -0.01f, 0.01f);
            case 'Z': return Joint.Hinge(a, new Pose(ToZ, fa), b, new Pose(ToZ, fb), 0f, 0f);
            case 'z': return Joint.Hinge(a, new Pose(ToZ, fa), b, new Pose(ToZ, fb), -0.05f, 0.05f);
            case 'P': return Joint.Prismatic(a, new Pose(Q.Identity, fa), b, new Pose(Q.Identity, fb), 0f, 0f);
            case 'Q': return Joint.Prismatic(a, new Pose(ToY, fa), b, new Pose(ToY, fb), 0f, 0f);
            case 'C': return Joint.ConeTwist(a, new Pose(Q.Identity, fa), b, new Pose(Q.Identity, fb), 0.05f, -0.05f, 0.05f);
            case 'D': return Joint.Distance(a, V3.Zero, b, V3.Zero, 2f * Half, 2f * Half);
            case 'R': return Joint.Rope(a, V3.Zero, b, V3.Zero, 2f * Half);
            default: return Joint.Ball(a, fa, b, fb);
        }
    }

    static void AddChain(ref World w, string types, int root, V3 rc, V3 dir)
    {
        var none = new Filter(1u, 0u, 0);
        int box = w.Shapes.AddBox(V3.Zero, new V3(Half), Q.Identity);
        int prev = root switch
        {
            0 => w.AddStatic(box, new Pose(Q.Identity, rc), none),
            1 => Joint.World,
            _ => w.AddKinematic(box, new Pose(Q.Identity, rc), none)
        };
        var pc = rc;
        for (int i = 0; i < types.Length; i++)
        {
            var ci = rc + dir * (2f * Half * (i + 1));
            int b = w.AddDynamic(box, new Pose(Q.Identity, ci), 1f, none);
            var at = (pc + ci) * 0.5f;
            w.AddJoint(Link(types[i], prev, prev == Joint.World ? at : at - pc, b, at - ci));
            prev = b;
            pc = ci;
        }
    }

    static World Chain(string types, int root, bool hang)
    {
        var w = World.Create();
        w.Solver.SleepVelocity = -1f;
        AddChain(ref w, types, root, new V3(0f, 5f, 0f), hang ? new V3(0f, -1f, 0f) : new V3(1f, 0f, 0f));
        return w;
    }

    static World Mixed()
    {
        var w = World.Create();
        w.Solver.SleepVelocity = -1f;
        AddChain(ref w, "XPFXPYQ", 0, new V3(0f, 5f, 0f), new V3(1f, 0f, 0f));
        AddChain(ref w, "ZzCyPQX", 1, new V3(0f, 5f, 4f), new V3(1f, 0f, 0f));
        AddChain(ref w, "BBBBBBBBBB", 2, new V3(0f, 9f, 8f), new V3(0f, -1f, 0f));
        AddChain(ref w, "DDDRRRCCCX", 0, new V3(0f, 9f, 12f), new V3(0f, -1f, 0f));
        return w;
    }

    static float Gap(in World w, in Joint j)
    {
        var pa = j.BodyA >= 0 ? w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos) : j.FrameA.pos;
        var pb = j.BodyB >= 0 ? w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos) : j.FrameB.pos;
        float d = M.Distance(pa, pb);
        return j.Type == JointType.Distance ? MathF.Max(0f, d - j.MaxDistance) + (j.MinDistance > 0f ? MathF.Max(0f, j.MinDistance - d) : 0f) : d;
    }

    static void Measure(in World w, out float gap, out float step)
    {
        gap = step = 0f;
        for (int i = 0; i < w.Joints.Length; i++)
        {
            var j = w.Joints[i];
            gap = MathF.Max(gap, Gap(w, j));
            step = MathF.Max(step, j.StepImpulse);
        }
    }

    [Theory]
    [InlineData("XXX", 0)]
    [InlineData("YYY", 1)]
    [InlineData("ZZZ", 0)]
    [InlineData("PPP", 2)]
    [InlineData("QQQ", 0)]
    [InlineData("CCC", 1)]
    [InlineData("XXXXX", 0)]
    [InlineData("XXXXX", 1)]
    [InlineData("YYYYY", 0)]
    [InlineData("yyyyy", 2)]
    [InlineData("ZZZZZ", 0)]
    [InlineData("zzzzz", 1)]
    [InlineData("PPPPP", 0)]
    [InlineData("QQQQQ", 1)]
    [InlineData("CCCCC", 0)]
    [InlineData("XPFXP", 2)]
    [InlineData("ZPYFQ", 0)]
    [InlineData("XXXXXXXXXX", 0)]
    [InlineData("ZZZZZZZZZZ", 1)]
    [InlineData("zzzzzzzzzz", 0)]
    [InlineData("PPPPPPPPPP", 0)]
    [InlineData("QQQQQQQQQQ", 2)]
    [InlineData("CCCCCCCCCC", 0)]
    [InlineData("PXPXPXPXPX", 1)]
    public void CantileverChainCarriesItsLoadAndHoldsStill(string types, int root)
    {
        int links = types.Length;
        var w = Chain(types, root, false);
        try
        {
            float worst = 0f, peak = 0f, mid = 0f, last = 0f;
            int ticks = links <= 5 ? 2000 : 6000;
            for (int t = 0; t < ticks; t++)
            {
                w.Step();
                Measure(w, out float d, out float s);
                if (t == ticks / 2 - 1) mid = d;
                last = d;
                if (t < 50 * links) continue;
                worst = MathF.Max(worst, d);
                peak = MathF.Max(peak, s);
            }
            float g = 9.81f * w.FixedDelta;
            Assert.InRange(worst, 0f, links <= 5 ? 0.0015f : 0.005f);
            Assert.InRange(MathF.Abs(last - mid), 0f, links <= 5 ? 0.00005f : 0.0002f);
            Assert.InRange(peak, 0f, (links <= 5 ? 1.02f : 1.6f) * g * links);
            Assert.InRange(w.Joints[0].StepImpulse, 0.99f * g * links, 1.01f * g * links);
            int tip = w.Joints[links - 1].BodyB;
            Assert.InRange(M.Length(w.Motions[tip].Linear), 0f, 1e-3f);
            Assert.InRange(w.Bodies[tip].Pose.pos.y, links <= 5 ? 4.6f : 2.9f, 5.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData("XXXXX")]
    [InlineData("YYYYY")]
    [InlineData("PPPPP")]
    [InlineData("ZZZZZ")]
    [InlineData("QQQQQ")]
    public void RootJointCarriesTheBendingMoment(string types)
    {
        int links = types.Length;
        var w = Chain(types, 0, false);
        try
        {
            for (int t = 0; t < 1500; t++) w.Step();
            var j = w.Joints[0];
            float arms = 0f;
            for (int i = 0; i < links; i++) arms += Half + 2f * Half * i;
            float moment = 9.81f * arms * w.FixedDelta / 4f;
            float carried = types[0] switch
            {
                'X' => M.Length(j.AngularImpulse),
                'Y' => M.Length(j.AngularImpulse),
                'Z' => MathF.Abs(j.LowerImpulse - j.UpperImpulse),
                _ => M.Length(j.AngularImpulse)
            };
            Assert.InRange(carried, 0.97f * moment, 1.03f * moment);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData("BBBBBBBBBB")]
    [InlineData("BBBBBBBBBBBBBBBBBBBB")]
    [InlineData("CCCCCCCCCC")]
    [InlineData("XXXXXXXXXX")]
    [InlineData("DDDDDDDDDD")]
    [InlineData("RRRRRRRRRR")]
    public void HangingChainStaysTautAndStill(string types)
    {
        int links = types.Length;
        var w = Chain(types, 0, true);
        try
        {
            float worst = 0f, peak = 0f;
            for (int t = 0; t < 2000; t++)
            {
                w.Step();
                Measure(w, out float d, out float s);
                if (float.IsNaN(d)) Assert.Fail("NaN at tick " + t);
                if (t < 300) continue;
                worst = MathF.Max(worst, d);
                peak = MathF.Max(peak, s);
            }
            float g = 9.81f * w.FixedDelta;
            Assert.InRange(worst, 0f, links <= 10 ? 0.0015f : 0.003f);
            Assert.InRange(peak, 0.99f * g * links, 1.01f * g * links);
            int tip = w.Joints[links - 1].BodyB;
            Assert.InRange(M.Length(w.Motions[tip].Linear), 0f, 1e-3f);
            Assert.InRange(w.Bodies[tip].Pose.pos.y, 5f - 2f * Half * links - 0.0015f * links, 5f - 2f * Half * links + 0.001f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Arm(float cone, int links)
    {
        var w = World.Create();
        w.Solver.SleepVelocity = -1f;
        var none = new Filter(1u, 0u, 0);
        int torso = w.Shapes.AddBox(V3.Zero, new V3(0.2f, 0.3f, 0.1f), Q.Identity);
        int seg = w.Shapes.AddCapsule(new V3(0.03f, 0f, 0f), new V3(0.27f, 0f, 0f), 0.04f);
        int prev = w.AddStatic(torso, new Pose(Q.Identity, new V3(0f, 3f, 0f)), none);
        var pa = new V3(0.2f, 0.2f, 0f);
        Span<float> mass = stackalloc float[] { 2f, 1.5f, 0.5f, 0.4f, 0.3f, 0.2f };
        for (int i = 0; i < links; i++)
        {
            int b = w.AddDynamic(seg, new Pose(Q.Identity, new V3(0.2f + 0.3f * i, 3.2f, 0f)), mass[i], none);
            w.AddJoint(Joint.ConeTwist(prev, new Pose(Q.Identity, pa), b, Pose.Identity, cone, -0.2f, 0.2f));
            prev = b;
            pa = new V3(0.3f, 0f, 0f);
        }
        return w;
    }

    [Theory]
    [InlineData(0.05f, 2)]
    [InlineData(0.05f, 3)]
    [InlineData(0.05f, 4)]
    [InlineData(0.05f, 6)]
    [InlineData(0.2f, 3)]
    [InlineData(0.2f, 6)]
    [InlineData(0.5f, 3)]
    public void RagdollArmHeldOutOnItsConeLimitsComesToRest(float cone, int links)
    {
        var w = Arm(cone, links);
        try
        {
            float total = 0f;
            for (int i = 0; i < links; i++) total += w.Motions[w.Joints[i].BodyB].InvMass > 0f ? 1f / w.Motions[w.Joints[i].BodyB].InvMass : 0f;
            float g = 9.81f * w.FixedDelta;
            float peak = 0f, fastest = 0f, gap = 0f;
            var tip0 = V3.Zero;
            for (int t = 0; t < 3000; t++)
            {
                w.Step();
                if (t == 1499) tip0 = w.Bodies[w.Joints[links - 1].BodyB].Pose.pos;
                if (t < 1500) continue;
                Measure(w, out float d, out float s);
                gap = MathF.Max(gap, d);
                peak = MathF.Max(peak, s);
                for (int i = 0; i < links; i++)
                {
                    ref readonly var m = ref w.Motions[w.Joints[i].BodyB];
                    fastest = MathF.Max(fastest, M.Length(m.Linear) + M.Length(m.Angular));
                }
            }
            Assert.InRange(fastest, 0f, 1e-3f);
            Assert.InRange(peak, 0.99f * g * total, 1.01f * g * total);
            Assert.InRange(w.Joints[0].StepImpulse, 0.99f * g * total, 1.01f * g * total);
            Assert.InRange(gap, 0f, 0.0015f);
            Assert.InRange(M.Distance(w.Bodies[w.Joints[links - 1].BodyB].Pose.pos, tip0), 0f, 1e-4f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void EightSubstepsStayStableAtTheFullJointRate()
    {
        var w = Chain("ZPYFQXCCXX", 0, false);
        try
        {
            w.Substeps = 8;
            float worst = 0f;
            for (int t = 0; t < 1000; t++)
            {
                w.Step();
                Measure(w, out float d, out _);
                if (t >= 500) worst = MathF.Max(worst, d);
            }
            Assert.InRange(worst, 0f, 0.0015f);
            float g = 9.81f * w.FixedDelta;
            Assert.InRange(w.Joints[0].StepImpulse, 0.99f * g * 10f, 1.01f * g * 10f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameBits()
    {
        var a = Mixed();
        var b = Mixed();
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
        var w = Mixed();
        var other = Mixed();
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
        var w = Mixed();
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
