using System;
using System.Runtime.InteropServices;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class RagdollTests
{
    static V3 State(in World w, in Joint j)
    {
        var qa = (j.BodyA >= 0 ? w.Bodies[j.BodyA].Pose.rot : Q.Identity) * j.FrameA.rot;
        var qb = (j.BodyB >= 0 ? w.Bodies[j.BodyB].Pose.rot : Q.Identity) * j.FrameB.rot;
        return Joint.SwingTwist(qa, qb);
    }

    static float ConeExcess(in World w, in Joint j)
    {
        var s = State(w, j);
        float a = MathF.Sqrt(s.y * s.y + s.z * s.z);
        if (a < 1e-6f) return 0f;
        float ey = s.y / j.MinDistance, ez = s.z / j.MaxDistance;
        float limit = a / MathF.Sqrt(ey * ey + ez * ez);
        if (j.MinDistance == j.MaxDistance) limit = j.MinDistance;
        return a - limit;
    }

    static float TwistExcess(in World w, in Joint j)
    {
        float t = State(w, j).x;
        return MathF.Max(j.LowerAngle - t, t - j.UpperAngle);
    }

    static float AnchorGap(in World w, in Joint j)
    {
        var pa = j.BodyA >= 0 ? w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos) : j.FrameA.pos;
        var pb = j.BodyB >= 0 ? w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos) : j.FrameB.pos;
        return M.Length(pb - pa);
    }

    static uint Next(ref uint s)
    {
        s ^= s << 13;
        s ^= s >> 17;
        s ^= s << 5;
        return s;
    }

    static V3 RandomDir(ref uint s) => new V3((Next(ref s) & 1023) / 512f - 1f, (Next(ref s) & 1023) / 512f - 1f, (Next(ref s) & 1023) / 512f - 1f);

    static World Pendulum(float swingY, float swingZ, float lower, float upper, out int body)
    {
        var w = World.Create();
        int cap = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.9f, 0f, 0f), 0.1f);
        var anchor = new V3(0f, 5f, 0f);
        body = w.AddDynamic(cap, new Pose(Q.Identity, anchor), 2f, Filter.Default);
        w.AddJoint(Joint.ConeTwist(Joint.World, new Pose(Q.Identity, anchor), body, Pose.Identity, swingY, swingZ, lower, upper));
        return w;
    }

    [Fact]
    public void ConeLimitHoldsUnderGravityAndRandomImpulses()
    {
        var w = Pendulum(0.5f, 0.5f, -3.2f, 3.2f, out int b);
        try
        {
            uint seed = 2463534242u;
            float worst = 0f, worstGap = 0f, peak = 0f;
            for (int i = 0; i < 600; i++)
            {
                if (i % 11 == 0) w.AddPush(new Push { Body = b, Impulse = RandomDir(ref seed) * 6f, AngularImpulse = RandomDir(ref seed) * 1.5f });
                w.Step();
                var s = State(w, w.Joints[0]);
                peak = MathF.Max(peak, MathF.Sqrt(s.y * s.y + s.z * s.z));
                if (i < 30) continue;
                worst = MathF.Max(worst, ConeExcess(w, w.Joints[0]));
                worstGap = MathF.Max(worstGap, AnchorGap(w, w.Joints[0]));
            }
            Assert.InRange(worst, -1f, 0.1f);
            Assert.InRange(peak, 0.4f, 0.6f);
            Assert.InRange(worstGap, 0f, 0.05f);
            w.MotionRef(b).AngularDamping = 1f;
            for (int i = 0; i < 600; i++) w.Step();
            Assert.InRange(ConeExcess(w, w.Joints[0]), -0.01f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void EllipticalConeHoldsBothAxes()
    {
        var w = Pendulum(0.3f, 0.9f, -0.2f, 0.2f, out int b);
        try
        {
            uint seed = 99u;
            float worst = 0f, maxY = 0f, maxZ = 0f;
            for (int i = 0; i < 900; i++)
            {
                if (i % 7 == 0) w.AddPush(new Push { Body = b, AngularImpulse = RandomDir(ref seed) * 1.2f });
                w.Step();
                var s = State(w, w.Joints[0]);
                maxY = MathF.Max(maxY, MathF.Abs(s.y));
                maxZ = MathF.Max(maxZ, MathF.Abs(s.z));
                if (i >= 30) worst = MathF.Max(worst, ConeExcess(w, w.Joints[0]));
            }
            Assert.InRange(worst, -1f, 0.05f);
            Assert.InRange(maxY, 0.2f, 0.35f);
            Assert.InRange(maxZ, 0.6f, 0.95f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void TwistLimitHolds()
    {
        var w = Pendulum(0.4f, 0.4f, -0.3f, 0.6f, out int b);
        w.Gravity = V3.Zero;
        try
        {
            uint seed = 7u;
            float worst = 0f, lo = 0f, hi = 0f;
            for (int i = 0; i < 600; i++)
            {
                if (i % 9 == 0) w.AddPush(new Push { Body = b, AngularImpulse = new V3(((Next(ref seed) & 1023) / 512f - 1f) * 2f, 0f, 0f) });
                w.Step();
                float t = State(w, w.Joints[0]).x;
                lo = MathF.Min(lo, t);
                hi = MathF.Max(hi, t);
                worst = MathF.Max(worst, TwistExcess(w, w.Joints[0]));
            }
            Assert.InRange(worst, -1f, 0.05f);
            Assert.InRange(lo, -0.35f, -0.2f);
            Assert.InRange(hi, 0.5f, 0.65f);
            for (int i = 0; i < 6; i++) w.AddPush(new Push { Body = b, AngularImpulse = new V3(-3f, 0f, 0f) });
            for (int i = 0; i < 120; i++) w.Step();
            Assert.InRange(State(w, w.Joints[0]).x, -0.32f, -0.28f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void DriveWorksInsideAndStopsAtTheCone()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int cap = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.9f, 0f, 0f), 0.1f);
            int inside = w.AddDynamic(cap, new Pose(Q.Identity, new V3(0f, 5f, 0f)), 2f, Filter.Default);
            int outside = w.AddDynamic(cap, new Pose(Q.Identity, new V3(3f, 5f, 0f)), 2f, Filter.Default);
            var a = Joint.ConeTwist(Joint.World, new Pose(Q.Identity, new V3(0f, 5f, 0f)), inside, Pose.Identity, 0.6f, -0.5f, 0.5f);
            a.EnableDrive = 1;
            a.Drive = new JointDrive { Target = M.AxisAngle(V3.Forward, 0.4f), Stiffness = 200f, Damping = 20f };
            w.AddJoint(a);
            var c = Joint.ConeTwist(Joint.World, new Pose(Q.Identity, new V3(3f, 5f, 0f)), outside, Pose.Identity, 0.6f, -0.5f, 0.5f);
            c.EnableDrive = 1;
            c.Drive = new JointDrive { Target = M.AxisAngle(V3.Forward, 1.2f), Stiffness = 200f, Damping = 20f };
            w.AddJoint(c);
            for (int i = 0; i < 300; i++) w.Step();
            var si = State(w, w.Joints[0]);
            var so = State(w, w.Joints[1]);
            Assert.InRange(si.z, 0.38f, 0.42f);
            Assert.InRange(MathF.Abs(si.y), 0f, 0.01f);
            Assert.InRange(so.z, 0.58f, 0.62f);
            Assert.True(w.Joints[1].AxialImpulse > 0f);
            Assert.Equal(0f, w.Joints[0].AxialImpulse);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void BallJointsIgnoreLimitFieldsWhenTheLimitIsOff()
    {
        var a = Chain(false);
        var b = Chain(true);
        try
        {
            for (int i = 0; i < 240; i++)
            {
                a.Step();
                b.Step();
                for (int k = 0; k < a.Bodies.Length; k++)
                {
                    var pa = a.Bodies[k].Pose;
                    var pb = b.Bodies[k].Pose;
                    Assert.Equal(Bits(pa), Bits(pb));
                    Assert.Equal(BitConverter.SingleToInt32Bits(a.Motions[k].Angular.y), BitConverter.SingleToInt32Bits(b.Motions[k].Angular.y));
                }
                for (int k = 0; k < a.Joints.Length; k++) Assert.Equal(BitConverter.SingleToInt32Bits(a.Joints[k].LinearImpulse.x), BitConverter.SingleToInt32Bits(b.Joints[k].LinearImpulse.x));
            }
        }
        finally
        {
            a.Dispose();
            b.Dispose();
        }
    }

    static long Bits(Pose p) =>
        BitConverter.SingleToInt32Bits(p.pos.x) ^ (long)BitConverter.SingleToInt32Bits(p.pos.y) << 8 ^ (long)BitConverter.SingleToInt32Bits(p.pos.z) << 16
        ^ (long)BitConverter.SingleToInt32Bits(p.rot.x) << 24 ^ (long)BitConverter.SingleToInt32Bits(p.rot.y) << 28 ^ (long)BitConverter.SingleToInt32Bits(p.rot.z) << 31 ^ (long)BitConverter.SingleToInt32Bits(p.rot.w) << 32;

    static World Chain(bool junk)
    {
        var w = World.Create();
        int box = w.Shapes.AddBox(V3.Zero, new V3(0.2f, 0.4f, 0.2f), Q.Identity);
        int prev = Joint.World;
        for (int i = 0; i < 6; i++)
        {
            int id = w.AddDynamic(box, new Pose(M.AxisAngle(V3.Forward, 0.3f * i), new V3(0.5f * i, 5f - 0.9f * i, 0f)), 1f, new Filter(1u, 0u));
            var j = Joint.Ball(prev, prev < 0 ? new V3(0f, 5.4f, 0f) : new V3(0f, -0.45f, 0f), id, new V3(0f, 0.45f, 0f));
            if (junk)
            {
                j.MinDistance = 0.1f;
                j.MaxDistance = 0.2f;
                j.LowerAngle = -0.1f;
                j.UpperAngle = 0.1f;
            }
            w.AddJoint(j);
            prev = id;
        }
        return w;
    }

    [Fact]
    public void SwingTwistSplitsKnownRotations()
    {
        var x = new V3(1f, 0f, 0f);
        var y = new V3(0f, 1f, 0f);
        var z = new V3(0f, 0f, 1f);
        var t = Joint.SwingTwist(Q.Identity, M.AxisAngle(x, 0.7f));
        Assert.InRange(t.x, 0.699f, 0.701f);
        Assert.InRange(MathF.Abs(t.y) + MathF.Abs(t.z), 0f, 1e-5f);
        var s = Joint.SwingTwist(Q.Identity, M.AxisAngle(y, 0.5f));
        Assert.InRange(s.y, 0.499f, 0.501f);
        Assert.InRange(MathF.Abs(s.x) + MathF.Abs(s.z), 0f, 1e-5f);
        var both = Joint.SwingTwist(Q.Identity, M.AxisAngle(z, -0.4f) * M.AxisAngle(x, 0.3f));
        Assert.InRange(both.x, 0.299f, 0.301f);
        Assert.InRange(both.z, -0.401f, -0.399f);
        var frame = M.AxisAngle(M.Normalize(new V3(0.3f, 1f, -0.2f)), 1.1f);
        var rel = Joint.SwingTwist(frame, frame * M.AxisAngle(y, 0.5f));
        Assert.InRange(rel.y, 0.499f, 0.501f);
    }

    static float Energy(in World w, ReadOnlySpan<int> bodies)
    {
        float e = 0f;
        for (int i = 0; i < bodies.Length; i++)
        {
            ref readonly var m = ref w.Motions[bodies[i]];
            var b = w.Bodies[bodies[i]];
            float mass = 1f / m.InvMass;
            var com = b.Pose.Apply(m.CenterOfMass.pos);
            e += 0.5f * mass * M.Dot(m.Linear, m.Linear) + mass * 9.81f * com.y;
            var wv = m.Angular;
            var inv = m.InvInertia;
            e += 0.5f * (wv.x * wv.x / inv.x + wv.y * wv.y / inv.y + wv.z * wv.z / inv.z);
        }
        return e;
    }

    static World Ground(int capacity = 1024)
    {
        var w = World.Create(capacity);
        int g = w.Shapes.AddBox(V3.Zero, new V3(30f, 0.5f, 30f), Q.Identity);
        w.AddStatic(g, new Pose(Q.Identity, new V3(0f, -0.5f, 0f)), Filter.Default);
        return w;
    }

    [Fact]
    public void HumanoidDescriptionIsConsistent()
    {
        Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
        Ragdoll.Humanoid(1.8f, 70f, bones);
        float mass = 0f;
        for (int i = 0; i < bones.Length; i++)
        {
            mass += bones[i].Mass;
            Assert.True(bones[i].Parent < i);
        }
        Assert.InRange(mass, 69.99f, 70.01f);
        Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
        Ragdoll.BindPose(bones, Pose.Identity, pose);
        Assert.InRange(pose[Ragdoll.Head].Apply(new V3(bones[Ragdoll.Head].Length, 0f, 0f)).y, 1.72f, 1.73f);
        Assert.InRange(pose[Ragdoll.LowerLegL].Apply(new V3(bones[Ragdoll.LowerLegL].Length, 0f, 0f)).y, 0.017f, 0.019f);
        Assert.InRange(pose[Ragdoll.LowerArmR].pos.x, 0.467f, 0.469f);
        var w = World.Create();
        try
        {
            Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
            Ragdoll.AddShapes(ref w.Shapes, bones, shapes);
            Ragdoll.Create(ref w, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
            Assert.Equal(-1, joints[Ragdoll.Pelvis]);
            Assert.Equal(11, w.Joints.Length);
            for (int i = 1; i < bones.Length; i++)
            {
                var j = w.Joints[joints[i]];
                Assert.Equal(bodies[bones[i].Parent], j.BodyA);
                Assert.Equal(bodies[i], j.BodyB);
                Assert.InRange(AnchorGap(w, j), 0f, 1e-5f);
                Assert.InRange(ConeExcess(w, j), -10f, 0f);
                Assert.InRange(TwistExcess(w, j), -10f, 0f);
            }
            Span<Pose> back = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.GetPoses(w, bodies, back);
            for (int i = 0; i < bones.Length; i++) Assert.Equal(pose[i], back[i]);
        }
        finally
        {
            w.Dispose();
        }
    }

    static void AddHumanoid(ref World w, Pose root, int group, Span<int> bodies)
    {
        Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
        Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
        Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
        Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
        Ragdoll.Humanoid(1.8f, 70f, bones);
        Ragdoll.AddShapes(ref w.Shapes, bones, shapes);
        Ragdoll.BindPose(bones, root, pose);
        Ragdoll.Create(ref w, bones, shapes, pose, new Filter(~0u, ~0u, group), bodies, joints);
    }

    [Fact]
    public void HumanoidDroppedOnTheGroundSettlesWithinLimits()
    {
        var w = Ground();
        try
        {
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            var root = new Pose(M.AxisAngle(M.Normalize(new V3(1f, 0f, 0.3f)), 1.2f), new V3(0f, 1.6f, 0f));
            AddHumanoid(ref w, root, -1, bodies);
            for (int i = 0; i < bodies.Length; i++) w.AddPush(new Push { Body = bodies[i], VelocityChange = new V3(0.5f, 0f, -0.3f) });
            w.Step();
            float start = Energy(w, bodies);
            float worstCone = 0f, worstTwist = 0f, worstGap = 0f, highest = start, restCone = 0f, restTwist = 0f;
            int asleep = -1;
            for (int t = 1; t < 900; t++)
            {
                w.Step();
                for (int i = 0; i < bodies.Length; i++)
                {
                    var p = w.Bodies[bodies[i]].Pose;
                    Assert.False(float.IsNaN(p.pos.x + p.pos.y + p.pos.z + p.rot.x + p.rot.y + p.rot.z + p.rot.w));
                    Assert.True(p.pos.y > -0.05f);
                }
                for (int k = 0; k < w.Joints.Length; k++)
                {
                    worstGap = MathF.Max(worstGap, AnchorGap(w, w.Joints[k]));
                    if (t < 5) continue;
                    worstCone = MathF.Max(worstCone, ConeExcess(w, w.Joints[k]));
                    worstTwist = MathF.Max(worstTwist, TwistExcess(w, w.Joints[k]));
                    if (t < 120) continue;
                    restCone = MathF.Max(restCone, ConeExcess(w, w.Joints[k]));
                    restTwist = MathF.Max(restTwist, TwistExcess(w, w.Joints[k]));
                }
                highest = MathF.Max(highest, Energy(w, bodies));
                if (asleep < 0 && w.IsSleeping(bodies[0])) asleep = t;
            }
            Assert.InRange(worstCone, -10f, 0.6f);
            Assert.InRange(worstTwist, -10f, 0.2f);
            Assert.InRange(restCone, -10f, 0.02f);
            Assert.InRange(restTwist, -10f, 0.02f);
            Assert.InRange(worstGap, 0f, 0.03f);
            Assert.InRange(highest, start, start + 0.5f);
            Assert.True(Energy(w, bodies) < start - 300f);
            Assert.InRange(asleep, 1, 899);
            for (int i = 0; i < bodies.Length; i++) Assert.True(w.IsSleeping(bodies[i]));
        }
        finally
        {
            w.Dispose();
        }
    }

    static World Crowd(out int count)
    {
        var w = Ground();
        Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
        count = 8;
        for (int r = 0; r < count; r++)
        {
            var root = new Pose(M.AxisAngle(M.Normalize(new V3(1f, 0.2f * r, 0.3f)), 0.4f * r), new V3((r % 4) * 0.8f - 1.2f, 1.2f + 0.9f * (r / 4), (r / 4) * 0.5f));
            AddHumanoid(ref w, root, -(r + 1), bodies);
        }
        return w;
    }

    [Fact]
    public void OneAndFourWorkersGiveTheSameBits()
    {
        var a = Crowd(out _);
        var b = Crowd(out _);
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
        var w = Crowd(out _);
        var other = Crowd(out _);
        byte* snap = null;
        try
        {
            for (int i = 0; i < 40; i++) w.Step();
            snap = (byte*)NativeMemory.Alloc((nuint)w.SnapshotSize);
            w.Capture(snap);
            bool loaded = false;
            for (int i = 0; i < w.Joints.Length; i++) loaded |= w.Joints[i].AxialImpulse != 0f || w.Joints[i].LowerImpulse != 0f || w.Joints[i].UpperImpulse != 0f;
            Assert.True(loaded);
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
    public void AnimationHandoffSetsPosesAndVelocities()
    {
        var w = Ground();
        try
        {
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
            Span<Pose> prev = stackalloc Pose[Ragdoll.HumanoidBones];
            Span<Pose> cur = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            AddHumanoid(ref w, Pose.Identity, -1, bodies);
            float dt = 1f / 30f;
            var v = new V3(1.5f, 0.5f, -2f);
            var spin = new V3(0f, 3f, 0f);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 0.2f, 0f)), prev);
            Ragdoll.BindPose(bones, new Pose(M.AxisAngle(V3.Up, spin.y * dt), new V3(0f, 0.2f, 0f) + v * dt), cur);
            Ragdoll.SetPoses(ref w, bodies, prev, cur, dt);
            for (int i = 0; i < bodies.Length; i++)
            {
                Assert.Equal(cur[i], w.Bodies[bodies[i]].Pose);
                ref readonly var m = ref w.Motions[bodies[i]];
                var com = cur[i].Apply(m.CenterOfMass.pos);
                var comPrev = prev[i].Apply(m.CenterOfMass.pos);
                var expected = (com - comPrev) / dt;
                Assert.InRange(M.Length(m.Linear - expected), 0f, 1e-3f);
                var worldW = (cur[i].rot * m.CenterOfMass.rot) * m.Angular;
                Assert.InRange(M.Length(worldW - spin), 0f, 1e-3f);
            }
            Span<Pose> back = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.GetPoses(w, bodies, back);
            for (int i = 0; i < bodies.Length; i++) Assert.Equal(cur[i], back[i]);
            w.Step();
            Assert.True(w.Bodies[bodies[0]].Pose.pos.x > cur[0].pos.x + 0.02f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WarmPathsAllocateNothing()
    {
        var w = Crowd(out _);
        try
        {
            Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
            Span<Pose> a = stackalloc Pose[Ragdoll.HumanoidBones];
            Span<Pose> b = stackalloc Pose[Ragdoll.HumanoidBones];
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            for (int i = 0; i < bodies.Length; i++) bodies[i] = 1 + i;
            float sum = 0f;
            for (int i = 0; i < 10; i++)
            {
                w.Step();
                w.Step(4);
            }
            long before = GC.GetAllocatedBytesForCurrentThread();
            for (int i = 0; i < 20; i++)
            {
                Ragdoll.Humanoid(1.7f, 60f, bones);
                Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 1f + 0.01f * i, 0f)), b);
                Ragdoll.GetPoses(w, bodies, a);
                Ragdoll.SetPoses(ref w, bodies, a, b, 1f / 60f);
                w.Step();
                w.Step(4);
                sum += Joint.ConeTwist(1, Pose.Identity, 2, Pose.Identity, 0.5f, -0.2f, 0.2f).MaxDistance;
                sum += Joint.SwingTwist(Q.Identity, b[3].rot).x;
            }
            Assert.Equal(0L, GC.GetAllocatedBytesForCurrentThread() - before);
            Assert.False(float.IsNaN(sum));
        }
        finally
        {
            w.Dispose();
        }
    }
}
