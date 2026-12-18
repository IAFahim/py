using System;
using Py;
using Xunit;

namespace Py.Tests;

public class SolverSimdTests
{
    internal static World MixedPile(int count, ulong seed)
    {
        var w = World.Create(count + 16);
        int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
        w.AddStatic(ground, Pose.Identity, Filter.Default);
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.4f, 0.3f, 0.5f), Q.Identity);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.35f);
        int cap = w.Shapes.AddCapsule(new V3(0f, -0.3f, 0f), new V3(0f, 0.3f, 0f), 0.25f);
        int cyl = w.Shapes.AddCylinder(V3.Zero, Q.Identity, 0.35f, 0.3f, 12);
        Span<int> shapes = stackalloc int[] { box, ball, cap, cyl };
        var bouncy = w.AddMaterial(new Material { Friction = 0.4f, Restitution = 0.6f, RestitutionCombine = CombinePolicy.Maximum, Response = CollisionResponse.Collide });
        ulong s = seed;
        for (int i = 0; i < count; i++)
        {
            s ^= s << 13;
            s ^= s >> 7;
            s ^= s << 17;
            float fx = (s >> 40) * (1f / 16777216f);
            float fz = ((s >> 16) & 0xffffff) * (1f / 16777216f);
            var pos = new V3((fx - 0.5f) * 5f, 0.5f + i * 0.3f, (fz - 0.5f) * 5f);
            var rot = M.Normalize(M.EulerXyz(new V3(fx * 6f, fz * 6f, (fx + fz) * 3f)));
            w.AddDynamic(shapes[(int)(s % 4)], new Pose(rot, pos), 0.5f + fx, Filter.Default, i % 7 == 0 ? bouncy : (ushort)0);
        }
        int plat = w.AddKinematic(box, new Pose(Q.Identity, new V3(3f, 0.3f, 3f)), Filter.Default);
        w.MotionRef(plat).Linear = new V3(-0.5f, 0f, -0.2f);
        int a = w.AddDynamic(ball, new Pose(Q.Identity, new V3(-6f, 4f, 0f)), 1f, Filter.Default);
        w.AddJoint(Joint.Rope(a, V3.Zero, Joint.World, new V3(-6f, 6f, 0f), 2f));
        return w;
    }

    internal static World Plank(int balls)
    {
        var w = World.Create(balls + 8);
        w.Solver.SleepVelocity = -1f;
        int ground = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
        w.AddStatic(ground, Pose.Identity, Filter.Default);
        int plank = w.Shapes.AddBox(V3.Zero, new V3(6f, 0.2f, 6f), Q.Identity);
        w.AddDynamic(plank, new Pose(Q.Identity, new V3(0f, 0.2f, 0f)), 50f, Filter.Default);
        int ball = w.Shapes.AddSphere(V3.Zero, 0.3f);
        int side = (int)MathF.Ceiling(MathF.Sqrt(balls));
        for (int i = 0; i < balls; i++)
            w.AddDynamic(ball, new Pose(Q.Identity, new V3((i % side - side * 0.5f) * 0.65f, 0.75f, (i / side - side * 0.5f) * 0.65f)), 0.2f, Filter.Default);
        return w;
    }

    internal static void AssertSameBits(ref World a, ref World b)
    {
        Assert.Equal(a.BodyCount, b.BodyCount);
        Span<float> x = stackalloc float[13];
        Span<float> y = stackalloc float[13];
        for (int i = 0; i < a.BodyCount; i++)
        {
            var pa = a.Bodies[i].Pose;
            var pb = b.Bodies[i].Pose;
            var ma = a.Motions[i];
            var mb = b.Motions[i];
            Fill(x, pa, ma);
            Fill(y, pb, mb);
            for (int k = 0; k < x.Length; k++) Assert.True(BitConverter.SingleToInt32Bits(x[k]) == BitConverter.SingleToInt32Bits(y[k]), $"body {i} component {k}: {x[k]} vs {y[k]}");
        }
        Assert.Equal(a.WarmContacts.Length, b.WarmContacts.Length);
        for (int i = 0; i < a.WarmContacts.Length; i++)
        {
            Assert.Equal(BitConverter.SingleToInt32Bits(a.WarmContacts[i].Normal), BitConverter.SingleToInt32Bits(b.WarmContacts[i].Normal));
            Assert.Equal(BitConverter.SingleToInt32Bits(a.WarmContacts[i].Friction.x), BitConverter.SingleToInt32Bits(b.WarmContacts[i].Friction.x));
        }
    }

    static void Fill(Span<float> v, Pose p, Motion m)
    {
        v[0] = p.pos.x;
        v[1] = p.pos.y;
        v[2] = p.pos.z;
        v[3] = p.rot.x;
        v[4] = p.rot.y;
        v[5] = p.rot.z;
        v[6] = p.rot.w;
        v[7] = m.Linear.x;
        v[8] = m.Linear.y;
        v[9] = m.Linear.z;
        v[10] = m.Angular.x;
        v[11] = m.Angular.y;
        v[12] = m.Angular.z;
    }

    [Fact]
    public void SimdAndScalarContactSolversGiveTheSameBits()
    {
        var simd = MixedPile(300, 0x9e3779b97f4a7c15ul);
        var scalar = MixedPile(300, 0x9e3779b97f4a7c15ul);
        scalar.ScalarSolver = true;
        try
        {
            for (int t = 0; t < 400; t++)
            {
                simd.Step();
                scalar.Step();
                if (t % 50 == 49) AssertSameBits(ref simd, ref scalar);
            }
            Assert.True(simd.ColorCount > 2);
            Assert.Equal(0, simd.ColoringConflicts());
            AssertSameBits(ref simd, ref scalar);
        }
        finally
        {
            simd.Dispose();
            scalar.Dispose();
        }
    }

    [Fact]
    public void EightWideFourWideAndScalarContactSolversGiveTheSameBits()
    {
        var wide = MixedPile(300, 0x2545f4914f6cdd1dul);
        var narrow = MixedPile(300, 0x2545f4914f6cdd1dul);
        var scalar = MixedPile(300, 0x2545f4914f6cdd1dul);
        narrow.NarrowSolver = true;
        scalar.ScalarSolver = true;
        try
        {
            for (int t = 0; t < 300; t++)
            {
                wide.Step();
                narrow.Step(t % 3 + 1);
                scalar.Step();
                if (t % 60 == 59)
                {
                    AssertSameBits(ref wide, ref narrow);
                    AssertSameBits(ref wide, ref scalar);
                }
            }
            Assert.Equal(wide.Digest(), narrow.Digest());
            Assert.Equal(wide.Digest(), scalar.Digest());
        }
        finally
        {
            wide.Dispose();
            narrow.Dispose();
            scalar.Dispose();
        }
    }

    [Fact]
    public void OverflowConstraintsBeyondTheColorLimitStillSolveAndMatch()
    {
        var simd = Plank(100);
        var scalar = Plank(100);
        scalar.ScalarSolver = true;
        try
        {
            for (int t = 0; t < 180; t++)
            {
                simd.Step();
                scalar.Step();
            }
            Assert.Equal(World.MaxColors, simd.ColorCount);
            Assert.True(simd.ColorLaneCount(World.MaxColors) > 0);
            Assert.Equal(0, simd.ColoringConflicts());
            AssertSameBits(ref simd, ref scalar);
            for (int i = 2; i < simd.BodyCount; i++) Assert.InRange(simd.Bodies[i].Pose.pos.y, 0.65f, 0.75f);
            Assert.InRange(simd.Bodies[1].Pose.pos.y, 0.15f, 0.21f);
        }
        finally
        {
            simd.Dispose();
            scalar.Dispose();
        }
    }
}
