using System;
using Py;
using Xunit;

namespace Py.Tests;

public unsafe class BlockTests
{
    const float Dt = 1f / 60f;

    static float Angle(Q a, Q b) => 2f * M.Acos(MathF.Min(1f, MathF.Abs(M.Dot(a, b))));

    static Pose Handle(int tick, float rate, V3 pivot) => new Pose(M.AxisAngle(V3.Up, rate * tick * Dt), pivot);

    [Fact]
    public void AttachComposesAndInverts()
    {
        var bone = new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, -1.1f, 0.7f))), new V3(1f, 2f, 3f));
        var local = new Pose(M.AxisAngle(V3.Forward, 0.5f), new V3(0f, 0.4f, 0.1f));
        var world = Attach.At(bone, local);
        Assert.InRange(M.Distance(world.pos, bone.Apply(local.pos)), 0f, 1e-6f);
        var back = Attach.Offset(bone, world);
        Assert.InRange(M.Distance(back.pos, local.pos), 0f, 1e-5f);
        Assert.InRange(Angle(back.rot, local.rot), 0f, 1e-3f);
    }

    [Fact]
    public void FollowMovesAKinematicBodyOntoAMovingBone()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int s = w.Shapes.AddBox(new V3(0.4f, 0f, 0f), new V3(0.5f, 0.05f, 0.05f), Q.Identity);
            var pivot = new V3(0f, 2f, 0f);
            var socket = new Pose(M.AxisAngle(V3.Right, 0.3f), new V3(0.2f, 0f, 0f));
            int sword = w.AddKinematic(s, Attach.At(Handle(0, 0f, pivot), socket), Filter.Default);
            float worstPos = 0f, worstRot = 0f, worstTip = 0f;
            for (int t = 1; t <= 240; t++)
            {
                var target = Attach.At(Handle(t, 20f, pivot), socket);
                w.Follow(sword, target, w.FixedDelta);
                var tip = w.Bodies[sword].Pose.Apply(new V3(0.9f, 0f, 0f));
                var v = w.VelocityAt(sword, tip);
                w.Step();
                var moved = (w.Bodies[sword].Pose.Apply(new V3(0.9f, 0f, 0f)) - tip) * (1f / w.FixedDelta);
                float r = M.Length(tip - pivot);
                worstTip = MathF.Max(worstTip, MathF.Max(MathF.Abs(M.Length(v) - M.Length(moved)) / M.Length(moved), MathF.Abs(M.Dot(v, tip - pivot)) / (M.Length(v) * r)));
                var p = w.Bodies[sword].Pose;
                worstPos = MathF.Max(worstPos, M.Distance(p.pos, target.pos));
                worstRot = MathF.Max(worstRot, Angle(p.rot, target.rot));
            }
            Assert.True(worstPos < 1e-3f && worstRot < 1e-3f, $"pos {worstPos} rot {worstRot}");
            Assert.True(worstTip < 0.05f, $"tip velocity off by {worstTip}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void AKinematicSwordFollowingABoneKnocksABoxAway()
    {
        var w = World.Create();
        try
        {
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int blade = w.Shapes.AddBox(new V3(0.6f, 0f, 0f), new V3(0.6f, 0.05f, 0.05f), Q.Identity);
            int cube = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            var pivot = new V3(0f, 0.25f, 0f);
            int sword = w.AddKinematic(blade, Handle(0, 0f, pivot), Filter.Default);
            int box = w.AddDynamic(cube, new Pose(Q.Identity, new V3(-0.8f, 0.2f, 0.4f)), 1f, Filter.Default);
            for (int t = 1; t <= 90; t++)
            {
                w.Follow(sword, Handle(t, 4f, pivot), w.FixedDelta);
                w.Step();
            }
            var p = w.Bodies[box].Pose.pos;
            Assert.True(M.Length(new V3(p.x, 0f, p.z)) > 1.3f, $"box at {p.x} {p.z}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void AConveyorIsAKinematicBodyWithVelocityThatStaysPut()
    {
        var w = World.Create();
        try
        {
            int belt = w.Shapes.AddBox(V3.Zero, new V3(10f, 0.25f, 1f), Q.Identity);
            int cube = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            var rest = new Pose(Q.Identity, new V3(0f, -0.25f, 0f));
            int conveyor = w.AddKinematic(belt, rest, Filter.Default);
            int box = w.AddDynamic(cube, new Pose(Q.Identity, new V3(-5f, 0.26f, 0f)), 1f, Filter.Default);
            for (int t = 0; t < 120; t++)
            {
                w.MotionRef(conveyor).Linear = new V3(2f, 0f, 0f);
                w.Step();
                w.BodyRef(conveyor).Pose = rest;
            }
            Assert.Equal(rest.pos, w.Bodies[conveyor].Pose.pos);
            float vx = w.Motions[box].Linear.x;
            Assert.InRange(vx, 1.8f, 2.05f);
            Assert.InRange(w.Bodies[box].Pose.pos.x, -2f, 0f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void HingeServoTurnsToItsTargetAngleAndHolds()
    {
        var w = World.Create();
        try
        {
            int s = w.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 0.05f, 0.05f), Q.Identity);
            int arm = w.AddDynamic(s, Pose.Identity, 1f, Filter.Default);
            var up = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
            var j = Joint.Servo(Joint.World, up, arm, up, 1.2f, 400f, 40f, 0f);
            w.AddJoint(j);
            for (int t = 0; t < 240; t++) w.Step();
            var dir = w.Bodies[arm].Pose.Rotate(V3.Right);
            float angle = M.Atan2(-dir.z, dir.x);
            Assert.InRange(angle, 1.15f, 1.25f);
            w.Joints.Ptr[0].Drive.TargetPosition = -2.5f;
            w.Wake(arm);
            for (int t = 0; t < 240; t++) w.Step();
            dir = w.Bodies[arm].Pose.Rotate(V3.Right);
            angle = M.Atan2(-dir.z, dir.x);
            Assert.True(angle > -2.55f && angle < -2.45f, $"angle {angle} pos {M.Length(w.Bodies[arm].Pose.pos)}");
            Assert.InRange(M.Length(w.Bodies[arm].Pose.pos), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void HingeServoTorqueLimitHoldsBackAHeavyArm()
    {
        var w = World.Create();
        try
        {
            int s = w.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 0.05f, 0.05f), Q.Identity);
            int arm = w.AddDynamic(s, Pose.Identity, 10f, Filter.Default);
            var z = new Pose(M.AxisAngle(V3.Up, M.HalfPi), V3.Zero);
            var j = Joint.Servo(Joint.World, z, arm, z, 0f, 1e5f, 1e3f, 20f);
            w.AddJoint(j);
            float low = 1f;
            for (int t = 0; t < 240; t++)
            {
                w.Step();
                low = MathF.Min(low, w.Bodies[arm].Pose.Rotate(V3.Right).y);
            }
            Assert.True(low < -0.9f, $"lowest {low}");
            w.Joints.Ptr[0].Drive.MaxTorque = 0f;
            for (int t = 0; t < 240; t++) w.Step();
            float worst = 0f;
            for (int t = 0; t < 60; t++)
            {
                w.Step();
                worst = MathF.Max(worst, MathF.Abs(w.Bodies[arm].Pose.Rotate(V3.Right).y));
            }
            Assert.True(worst < 0.01f, $"arm off level by {worst}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void PlanarLockKeepsABodyInItsPlaneUnderRandomPushes()
    {
        var w = World.Create();
        try
        {
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int s = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.2f, 0.25f), Q.Identity);
            int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 2f, 0f)), 1f, Filter.Default);
            w.AddJoint(Joint.Dof(Joint.World, Pose.Identity, b, Pose.Identity, JointLocks.Planar));
            ulong r = 0x9E3779B97F4A7C15ul;
            float worstZ = 0f, worstTilt = 0f, maxSpin = 0f;
            for (int t = 0; t < 600; t++)
            {
                r ^= r << 13;
                r ^= r >> 7;
                r ^= r << 17;
                if (t % 20 == 0)
                {
                    float a = (r >> 40) * (1f / 16777216f) - 0.5f;
                    float c = ((r >> 16) & 0xFFFFFF) * (1f / 16777216f) - 0.5f;
                    w.AddPush(new Push { Body = b, Impulse = new V3(a * 6f, 4f, c * 6f), AngularImpulse = new V3(c, a, c * 2f) });
                }
                w.Step();
                var p = w.Bodies[b].Pose;
                worstZ = MathF.Max(worstZ, MathF.Abs(p.pos.z));
                var zAxis = p.Rotate(V3.Forward);
                worstTilt = MathF.Max(worstTilt, M.Acos(M.Clamp(zAxis.z, -1f, 1f)));
                maxSpin = MathF.Max(maxSpin, MathF.Abs(M.Atan2(p.Rotate(V3.Right).y, p.Rotate(V3.Right).x)));
            }
            Assert.True(worstZ < 0.01f && worstTilt < 0.01f, $"z {worstZ} tilt {worstTilt}");
            Assert.True(maxSpin > 0.3f, $"spin {maxSpin}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void LockingOneAngleKeepsABodyUprightWhileItTurnsFreely()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int s = w.Shapes.AddCapsule(new V3(0f, -0.5f, 0f), new V3(0f, 0.5f, 0f), 0.3f);
            int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 70f, Filter.Default);
            w.AddJoint(Joint.Dof(Joint.World, Pose.Identity, b, Pose.Identity, JointLocks.AngularX | JointLocks.AngularZ));
            w.AddPush(new Push { Body = b, AngularImpulse = new V3(30f, 20f, -25f), Impulse = new V3(50f, 10f, 0f) });
            float worst = 0f;
            for (int t = 0; t < 300; t++)
            {
                w.Step();
                worst = MathF.Max(worst, M.Acos(M.Clamp(w.Bodies[b].Pose.Rotate(V3.Up).y, -1f, 1f)));
            }
            Assert.True(worst < 0.02f, $"tilt {worst}");
            Assert.True(MathF.Abs(w.Motions[b].Angular.y) > 0.1f, $"spin {w.Motions[b].Angular.y}");
            Assert.True(w.Bodies[b].Pose.pos.x > 2f, $"x {w.Bodies[b].Pose.pos.x}");

            var w2 = World.Create();
            try
            {
                w2.Gravity = V3.Zero;
                int s2 = w2.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
                int c = w2.AddDynamic(s2, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 1f, Filter.Default);
                w2.AddJoint(Joint.Dof(Joint.World, Pose.Identity, c, Pose.Identity, JointLocks.AngularY));
                w2.AddPush(new Push { Body = c, AngularImpulse = new V3(0.3f, 0.2f, 0.1f) });
                float yaw = 0f, tumble = 0f;
                for (int t = 0; t < 300; t++)
                {
                    w2.Step();
                    var r = w2.Bodies[c].Pose.rot;
                    if (r.w < 0f) r = new Q(-r.x, -r.y, -r.z, -r.w);
                    yaw = MathF.Max(yaw, MathF.Abs(2f * M.Atan2(r.y, r.w)));
                    tumble = MathF.Max(tumble, Angle(r, Q.Identity));
                }
                Assert.True(yaw < 0.02f, $"yaw {yaw}");
                Assert.True(tumble > 1f, $"tumble {tumble}");
            }
            finally
            {
                w2.Dispose();
            }
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void LinearLocksMakeASliderAndAllLocksMakeAWeld()
    {
        var w = World.Create();
        try
        {
            int s = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int slider = w.AddDynamic(s, new Pose(Q.Identity, new V3(0f, 5f, 0f)), 1f, Filter.Default);
            int weld = w.AddDynamic(s, new Pose(Q.Identity, new V3(3f, 5f, 0f)), 1f, Filter.Default);
            var tilt = new Pose(M.AxisAngle(V3.Forward, -0.5f), new V3(0f, 5f, 0f));
            w.AddJoint(Joint.Dof(Joint.World, tilt, slider, new Pose(tilt.rot, V3.Zero), (byte)(JointLocks.LinearY | JointLocks.LinearZ | JointLocks.Angular)));
            w.AddJoint(Joint.Dof(Joint.World, new Pose(Q.Identity, new V3(3f, 5f, 0f)), weld, Pose.Identity, JointLocks.All));
            for (int t = 0; t < 120; t++) w.Step();
            var p = w.Bodies[slider].Pose.pos - new V3(0f, 5f, 0f);
            var axis = M.AxisAngle(V3.Forward, -0.5f) * V3.Right;
            float along = M.Dot(p, axis);
            var off = p - axis * along;
            Assert.True(along > 1f, $"along {along}");
            Assert.True(M.Length(off) < 0.01f, $"off {M.Length(off)}");
            Assert.InRange(Angle(w.Bodies[slider].Pose.rot, Q.Identity), 0f, 0.01f);
            Assert.InRange(M.Distance(w.Bodies[weld].Pose.pos, new V3(3f, 5f, 0f)), 0f, 0.01f);
            Assert.InRange(Angle(w.Bodies[weld].Pose.rot, Q.Identity), 0f, 0.01f);
        }
        finally
        {
            w.Dispose();
        }
    }

    static ulong DofRun(int workers, bool rewind)
    {
        var w = World.Create();
        var snap = IntPtr.Zero;
        try
        {
            int g = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            w.AddStatic(g, Pose.Identity, Filter.Default);
            int s = w.Shapes.AddBox(V3.Zero, new V3(0.3f, 0.2f, 0.25f), Q.Identity);
            int prev = Joint.World;
            for (int i = 0; i < 6; i++)
            {
                int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(i * 0.7f, 2f + i * 0.5f, 0f)), 1f, Filter.Default);
                w.AddJoint(Joint.Dof(Joint.World, Pose.Identity, b, Pose.Identity, JointLocks.Planar));
                var j = Joint.Servo(prev, new Pose(Q.Identity, new V3(0.35f, 0f, 0f)), b, new Pose(Q.Identity, new V3(-0.35f, 0f, 0f)), 0.3f * i, 50f, 5f, 30f);
                if (i > 0) w.AddJoint(j);
                prev = b;
            }
            ulong h = 0;
            for (int t = 0; t < 240; t++)
            {
                if (rewind && t == 100)
                {
                    snap = System.Runtime.InteropServices.Marshal.AllocHGlobal(w.SnapshotSize);
                    w.Capture((byte*)snap);
                }
                w.Step(workers);
                h = h * 31 + w.Digest();
            }
            if (!rewind) return h;
            w.Restore((byte*)snap);
            ulong h2 = 0;
            for (int t = 100; t < 240; t++)
            {
                w.Step(workers);
                h2 = h2 * 31 + w.Digest();
            }
            return h2;
        }
        finally
        {
            if (snap != IntPtr.Zero) System.Runtime.InteropServices.Marshal.FreeHGlobal(snap);
            w.Dispose();
        }
    }

    [Fact]
    public void ServoAndLockJointsReplayOnAnyWorkerCountAndAfterARewind()
    {
        ulong one = DofRun(1, false);
        Assert.Equal(one, DofRun(4, false));
        Assert.Equal(DofRun(1, true), DofRun(4, true));
    }

    static World ChainOnHandle(int links, out int handle, out int[] ids, V3 pivot)
    {
        var w = World.Create();
        int grip = w.Shapes.AddBox(new V3(0.15f, 0f, 0f), new V3(0.15f, 0.03f, 0.03f), Q.Identity);
        handle = w.AddKinematic(grip, Handle(0, 0f, pivot), new Filter(2u, ~3u, 0));
        int link = w.Shapes.AddCapsule(new V3(-0.08f, 0f, 0f), new V3(0.08f, 0f, 0f), 0.03f);
        ids = new int[links];
        for (int i = 0; i < links; i++)
        {
            ids[i] = w.AddDynamic(link, new Pose(Q.Identity, pivot + new V3(0.3f + 0.11f + i * 0.22f, 0f, 0f)), 0.2f, new Filter(2u, ~3u, 0));
            if (i == 0) w.AddJoint(Joint.Ball(handle, new V3(0.3f, 0f, 0f), ids[0], new V3(-0.11f, 0f, 0f)));
            else w.AddJoint(Joint.Ball(ids[i - 1], new V3(0.11f, 0f, 0f), ids[i], new V3(-0.11f, 0f, 0f)));
        }
        return w;
    }

    static float Gap(in World w, in Joint j)
    {
        var a = j.BodyA < 0 ? j.FrameA.pos : w.Bodies[j.BodyA].Pose.Apply(j.FrameA.pos);
        var b = j.BodyB < 0 ? j.FrameB.pos : w.Bodies[j.BodyB].Pose.Apply(j.FrameB.pos);
        return M.Distance(a, b);
    }

    [Fact]
    public void AChainOnAFastSwingingHandleStaysConnected()
    {
        var pivot = new V3(0f, 3f, 0f);
        var w = ChainOnHandle(10, out int handle, out var ids, pivot);
        try
        {
            float worst = 0f, reach = 0f;
            for (int t = 1; t <= 300; t++)
            {
                var target = new Pose(M.AxisAngle(V3.Up, 0.25f * MathF.Min(t, 30) * t * Dt), pivot);
                w.Follow(handle, target, w.FixedDelta);
                w.Step();
                for (int k = 0; k < w.Joints.Length; k++) worst = MathF.Max(worst, Gap(w, w.Joints[k]));
                if (t > 200) reach = MathF.Max(reach, w.Bodies[ids[^1]].Pose.pos.y);
            }
            for (int k = 0; k < ids.Length; k++)
            {
                var p = w.Bodies[ids[k]].Pose.pos;
                Assert.True(float.IsFinite(p.x) && float.IsFinite(p.y) && float.IsFinite(p.z));
            }
            Assert.True(worst < 0.03f, $"worst joint gap {worst}");
            Assert.True(reach > 2.5f, $"tip height {reach}");
        }
        finally
        {
            w.Dispose();
        }
    }

    static float Droop(float bend)
    {
        var w = World.Create();
        var c = Cloth.Create();
        try
        {
            w.UpdateBroadphase();
            c.Damping = 2f;
            var r = c.Rope(new V3(0f, 5f, 0f), new V3(2f, 5f, 0f), 20, 0.5f, 0f, 0.02f);
            if (bend >= 0f) c.Bend(r, bend);
            c.Pin(r.First, new V3(0f, 5f, 0f));
            c.Pin(r.First + 1, new V3(0.1f, 5f, 0f));
            for (int t = 0; t < 300; t++) Cloth.Step(ref c, w, Dt, 16);
            return 5f - c.Position(r.Last).y;
        }
        finally
        {
            c.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void RopeBendStiffnessHoldsAWhipOut()
    {
        float limp = Droop(-1f);
        float stiff = Droop(0f);
        float soft = Droop(1e-3f);
        Assert.True(limp > 1.8f, $"limp {limp}");
        Assert.True(stiff < 0.6f * limp, $"stiff {stiff} limp {limp}");
        Assert.True(soft > stiff && soft < limp, $"soft {soft} stiff {stiff} limp {limp}");
    }

    [Fact]
    public void AWhipSwordOnAFastSwingingHandleStaysWholeAndStraightens()
    {
        var pivot = new V3(0f, 3f, 0f);
        var w = World.Create();
        var c = Cloth.Create();
        try
        {
            int grip = w.Shapes.AddBox(new V3(0.15f, 0f, 0f), new V3(0.15f, 0.03f, 0.03f), Q.Identity);
            int handle = w.AddKinematic(grip, Handle(0, 0f, pivot), Filter.Default);
            w.UpdateBroadphase();
            var r = c.Rope(pivot + new V3(0.2f, 0f, 0f), pivot + new V3(2.2f, 0f, 0f), 20, 0.6f, 0f, 0.02f);
            c.Bend(r, 1e-4f);
            c.Attach(r.First, handle, new V3(0.2f, 0f, 0f), 0f, false);
            c.Attach(r.First + 1, handle, new V3(0.3f, 0f, 0f), 0f, false);
            float worstStretch = 0f, straight = 0f;
            for (int t = 1; t <= 240; t++)
            {
                var target = new Pose(M.AxisAngle(V3.Up, 0.25f * MathF.Min(t, 40) * t * Dt), pivot);
                w.Follow(handle, target, w.FixedDelta);
                w.Step();
                Cloth.Step(ref c, w, w.FixedDelta, 32);
                for (int k = r.First; k < r.Last; k++) worstStretch = MathF.Max(worstStretch, M.Distance(c.Position(k), c.Position(k + 1)) / 0.1f - 1f);
                if (t > 180) straight = MathF.Max(straight, M.Distance(c.Position(r.Last), pivot));
            }
            for (int k = 0; k < c.Length; k++) Assert.True(float.IsFinite(c.Position(k).x));
            Assert.True(worstStretch < 0.1f, $"stretch {worstStretch}");
            Assert.True(straight > 2f, $"tip reach {straight}");
            var tip = w.Bodies[handle].Pose.Apply(new V3(0.2f, 0f, 0f));
            Assert.InRange(M.Distance(c.Position(r.First), tip), 0f, 0.02f);
        }
        finally
        {
            c.Dispose();
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(7)]
    [InlineData(12)]
    [InlineData(30)]
    public void ALongChainHangingPerfectlyStillStaysStill(int links)
    {
        var w = World.Create();
        try
        {
            w.Solver.SleepVelocity = -1f;
            int link = w.Shapes.AddCapsule(new V3(0f, -0.15f, 0f), new V3(0f, 0.15f, 0f), 0.1f);
            var noSelf = new Filter(~0u, ~0u, -7);
            var top = new V3(0f, 20f, 0f);
            int above = Joint.World;
            var hook = top;
            int last = 0;
            for (int i = 0; i < links; i++)
            {
                last = w.AddDynamic(link, new Pose(Q.Identity, top - new V3(0f, 0.25f + i * 0.5f, 0f)), 0.5f, noSelf);
                w.AddJoint(Joint.Ball(above, hook, last, new V3(0f, 0.25f, 0f)));
                above = last;
                hook = new V3(0f, -0.25f, 0f);
            }
            float rest = top.y - (0.25f + (links - 1) * 0.5f);
            float worst = 0f;
            for (int t = 0; t < 1200; t++)
            {
                w.Step();
                worst = MathF.Max(worst, MathF.Abs(w.Bodies[last].Pose.pos.y - rest) + MathF.Abs(w.Bodies[last].Pose.pos.x));
            }
            Assert.True(worst < 0.01f * links, $"end strayed {worst} m");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Theory]
    [InlineData(0)]
    [InlineData(1)]
    public void ACantileverOfHingesOrSlidersCarriesItsBendingMoment(int kind)
    {
        var w = World.Create();
        try
        {
            w.Solver.SleepVelocity = -1f;
            int brick = w.Shapes.AddBox(V3.Zero, new V3(0.25f, 0.05f, 0.05f), Q.Identity);
            int wall = w.AddStatic(brick, new Pose(Q.Identity, new V3(0f, 5f, 0f)), new Filter(1u, 0u, 0));
            int prev = wall, last = wall;
            for (int i = 1; i <= 5; i++)
            {
                last = w.AddDynamic(brick, new Pose(Q.Identity, new V3(i * 0.5f, 5f, 0f)), 1f, new Filter(1u, 0u, 0));
                var fa = new Pose(Q.Identity, new V3(0.25f, 0f, 0f));
                var fb = new Pose(Q.Identity, new V3(-0.25f, 0f, 0f));
                w.AddJoint(kind == 0 ? Joint.Hinge(prev, fa, last, fb) : Joint.Prismatic(prev, fa, last, fb, 0f, 0f));
                prev = last;
            }
            float worst = 0f, settled = 0f;
            for (int t = 0; t < 1200; t++)
            {
                w.Step();
                var p = w.Bodies[last].Pose.pos;
                worst = MathF.Max(worst, MathF.Abs(p.y - 5f) + MathF.Abs(p.z));
                if (t == 899) settled = p.y;
            }
            var end = w.Bodies[last].Pose.pos;
            Assert.True(worst < 0.3f && MathF.Abs(end.z) < 1e-3f, $"tip strayed {worst} m");
            Assert.True(MathF.Abs(end.y - settled) < 1e-3f, $"tip still moving: {settled} then {end.y}");
        }
        finally
        {
            w.Dispose();
        }
    }

    [Fact]
    public void WarmBlocksAllocateNothing()
    {
        var pivot = new V3(0f, 3f, 0f);
        var w = ChainOnHandle(8, out int handle, out var ids, pivot);
        var c = Cloth.Create();
        try
        {
            int s = w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity);
            int a = w.AddDynamic(s, new Pose(Q.Identity, new V3(5f, 2f, 0f)), 1f, Filter.Default);
            int b = w.AddDynamic(s, new Pose(Q.Identity, new V3(5f, 1.5f, 0f)), 1f, Filter.Default);
            w.AddJoint(Joint.Dof(Joint.World, new Pose(Q.Identity, new V3(5f, 2f, 0f)), a, Pose.Identity, JointLocks.Planar));
            w.AddJoint(Joint.Servo(a, new Pose(Q.Identity, new V3(0f, -0.25f, 0f)), b, new Pose(Q.Identity, new V3(0f, 0.25f, 0f)), 0.4f, 50f, 5f, 10f));
            w.UpdateBroadphase();
            var r = c.Rope(pivot, pivot + new V3(2f, 0f, 0f), 20, 0.5f, 0f, 0.02f);
            c.Bend(r, 1e-4f);
            c.Attach(r.First, handle, V3.Zero, 0f, false);
            long before = 0;
            for (int t = 1; t <= 120; t++)
            {
                if (t == 60) before = GC.GetAllocatedBytesForCurrentThread();
                w.Follow(handle, Handle(t, 6f, pivot), w.FixedDelta);
                _ = w.VelocityAt(handle, pivot);
                w.Step();
                Cloth.Step(ref c, w, w.FixedDelta, 8);
            }
            Assert.Equal(0, GC.GetAllocatedBytesForCurrentThread() - before);
        }
        finally
        {
            c.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void BendsSurviveARewindOfTheCloth()
    {
        var w = World.Create();
        var c = Cloth.Create();
        var snap = IntPtr.Zero;
        try
        {
            w.UpdateBroadphase();
            var r = c.Rope(new V3(0f, 5f, 0f), new V3(2f, 5f, 0f), 20, 0.5f, 0f, 0.02f);
            c.Bend(r, 1e-4f);
            c.Pin(r.First, new V3(0f, 5f, 0f));
            for (int t = 0; t < 30; t++) Cloth.Step(ref c, w, Dt, 8);
            snap = System.Runtime.InteropServices.Marshal.AllocHGlobal(c.SnapshotSize);
            c.Capture((byte*)snap);
            for (int t = 0; t < 30; t++) Cloth.Step(ref c, w, Dt, 8);
            ulong first = c.Digest();
            var other = Cloth.Create();
            try
            {
                other.Restore((byte*)snap);
                Assert.Equal(c.Bends.Length, other.Bends.Length);
                for (int t = 0; t < 30; t++) Cloth.Step(ref other, w, Dt, 8);
                Assert.Equal(first, other.Digest());
            }
            finally
            {
                other.Dispose();
            }
        }
        finally
        {
            if (snap != IntPtr.Zero) System.Runtime.InteropServices.Marshal.FreeHGlobal(snap);
            c.Dispose();
            w.Dispose();
        }
    }

    [Fact]
    public void PressCountersNeverLoseOrDoubleAPress()
    {
        byte counter = 250, seen = 250;
        int presses = 0;
        for (int tick = 0; tick < 40; tick++)
        {
            if (tick % 3 == 0) counter = InputEvent.Press(counter);
            if (tick % 7 == 0) counter = InputEvent.Press(InputEvent.Press(counter));
            presses += InputEvent.Presses(counter, seen);
            byte replay = seen;
            Assert.Equal(InputEvent.Consume(counter, ref replay), InputEvent.Presses(counter, seen) > 0);
            seen = replay;
            Assert.False(InputEvent.Consume(counter, ref replay));
        }
        Assert.Equal(14 + 2 * 6, presses);
    }
}
