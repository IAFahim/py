using System;
using System.Runtime.InteropServices;
using Xunit;

namespace Py.Tests;

public unsafe class PoweredRagdollTests
{
    const int Count = Ragdoll.HumanoidBones;
    const int Arm = Ragdoll.UpperArmR;
    const int Elbow = Ragdoll.LowerArmR;

    sealed class Rig
    {
        public readonly RagdollBone[] Bones = new RagdollBone[Count];
        public readonly int[] Bodies = new int[Count];
        public readonly int[] Joints = new int[Count];
        public readonly Q[] Targets = new Q[Count];
        public readonly BoneGains[] Gains = new BoneGains[Count];
        public readonly float[] SnapAngles = new float[Count];
        public readonly Pose Pelvis;

        public Rig(ref World w, Pose origin, int group = -1, bool support = true)
        {
            Span<int> shapes = stackalloc int[Count];
            Span<Pose> pose = stackalloc Pose[Count];
            Ragdoll.Humanoid(1.8f, 70f, Bones);
            Ragdoll.AddShapes(ref w.Shapes, Bones, shapes);
            Ragdoll.BindPose(Bones, origin, pose);
            Ragdoll.Create(ref w, Bones, shapes, pose, new Filter(~0u, ~0u, group), Bodies, Joints);
            Pelvis = pose[Ragdoll.Pelvis];
            if (support)
            {
                w.BodyRef(Bodies[0]).Flags |= BodyFlags.Kinematic;
                w.MotionRef(Bodies[0]) = Motion.Kinematic;
            }
            for (int i = 0; i < Count; i++)
            {
                Targets[i] = Bones[i].Local.rot;
                float mass = Bones[i].Mass;
                Gains[i] = new BoneGains { Stiffness = 140f * mass, Damping = 15f * mass, MaxTorque = 60f * mass };
            }
        }

        public void Drive(ref World w, float strength = 1f) => Ragdoll.Drive(ref w, Joints, Targets, Gains, strength);

        public Q LimitPose(int bone, V3 axis, float angle) =>
            Bones[bone].Local.rot * Bones[bone].Cone * M.AxisAngle(axis, angle);

        public float Error(in World w, int bone)
        {
            var parent = w.Bodies[Bodies[Bones[bone].Parent]].Pose;
            return M.Length(M.AngularDelta(parent.rot * Targets[bone], w.Bodies[Bodies[bone]].Pose.rot));
        }

        public void Animate(long tick)
        {
            float phase = tick * (M.Pi / 30f);
            float swing = M.Sin(phase);
            Targets[Ragdoll.UpperLegL] = LimitPose(Ragdoll.UpperLegL, V3.Up, 0.3f * swing);
            Targets[Ragdoll.UpperLegR] = LimitPose(Ragdoll.UpperLegR, V3.Up, -0.3f * swing);
            Targets[Ragdoll.LowerLegL] = LimitPose(Ragdoll.LowerLegL, V3.Up, -0.4f - 0.35f * swing);
            Targets[Ragdoll.LowerLegR] = LimitPose(Ragdoll.LowerLegR, V3.Up, -0.4f + 0.35f * swing);
            Targets[Arm] = LimitPose(Arm, V3.Up, -0.45f * swing);
            Targets[Ragdoll.UpperArmL] = LimitPose(Ragdoll.UpperArmL, V3.Up, 0.45f * swing);
            Targets[Elbow] = LimitPose(Elbow, V3.Up, 0.3f * swing);
        }
    }

    [Fact]
    public void SupportedHumanoidHoldsAnAnimatedArmPoseAndRecoversFromAHit()
    {
        var w = World.Create();
        try
        {
            var rig = new Rig(ref w, new Pose(M.AxisAngle(V3.Up, 0.7f), V3.Up));
            rig.Targets[Arm] = rig.LimitPose(Arm, V3.Forward, -0.45f);
            rig.Targets[Elbow] = rig.LimitPose(Elbow, V3.Up, -0.3f);
            for (int tick = 0; tick < 180; tick++)
            {
                rig.Drive(ref w);
                w.Step();
            }
            Assert.InRange(rig.Error(w, Arm), 0f, 0.08f);
            Assert.InRange(rig.Error(w, Elbow), 0f, 0.08f);

            w.AddPush(new Push { Body = rig.Bodies[Elbow], Impulse = new V3(0f, -12f, 4f) });
            float peak = 0f;
            for (int tick = 0; tick < 180; tick++)
            {
                rig.Drive(ref w);
                w.Step();
                peak = M.Max(peak, rig.Error(w, Arm));
            }
            Assert.InRange(peak, 0.1f, 0.9f);
            Assert.InRange(rig.Error(w, Arm), 0f, 0.08f);
            Assert.InRange(rig.Error(w, Elbow), 0f, 0.08f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void LimpMatchesTheLegacyFallBitForBit()
    {
        var a = Ground();
        var b = Ground();
        try
        {
            var start = new Pose(M.AxisAngle(V3.Right, 0.55f), V3.Up);
            var passive = new Rig(ref a, start, support: false);
            var limp = new Rig(ref b, start, support: false);
            for (int tick = 0; tick < 240; tick++)
            {
                limp.Animate(tick);
                limp.Drive(ref b, 0f);
                a.Step();
                b.Step();
                Assert.Equal(a.Digest(), b.Digest());
            }
            Assert.True(a.Bodies[passive.Bodies[0]].Pose.pos.y < 0.5f);
        }
        finally { a.Dispose(); b.Dispose(); }
    }

    static World Ground()
    {
        var w = World.Create();
        int floor = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(35f, 0.5f, 35f), Q.Identity);
        w.AddStatic(floor, Pose.Identity, Filter.Default);
        return w;
    }

    [Fact]
    public void WalkCycleStaysConnectedAndWithinLimitsFor600Ticks()
    {
        var w = Ground();
        try
        {
            var rig = new Rig(ref w, new Pose(Q.Identity, new V3(0f, 0.12f, 0f)));
            float peakError = 0f;
            for (int tick = 0; tick < 600; tick++)
            {
                rig.Animate(tick);
                rig.Drive(ref w);
                var target = new Pose(rig.Pelvis.rot, rig.Pelvis.pos + new V3(0f, 0.02f * M.Sin(tick * 0.2f), 0.016f * tick));
                w.Follow(rig.Bodies[0], target, w.FixedDelta);
                w.Step();
                peakError = M.Max(peakError, rig.Error(w, Arm));
                for (int i = 1; i < Count; i++)
                {
                    var j = w.Joints[rig.Joints[i]];
                    var a = w.Bodies[j.BodyA].Pose * j.FrameA;
                    var b = w.Bodies[j.BodyB].Pose * j.FrameB;
                    var s = Joint.SwingTwist(a.rot, b.rot);
                    float y = s.y / j.MinDistance, z = s.z / j.MaxDistance;
                    Assert.InRange(M.Length(a.pos - b.pos), 0f, 0.01f);
                    Assert.InRange(s.x, j.LowerAngle - 0.05f, j.UpperAngle + 0.05f);
                    Assert.InRange(y * y + z * z, 0f, 1.1f);
                    Assert.InRange(M.Length(w.Motions[j.BodyB].Linear), 0f, 12f);
                }
            }
            Assert.InRange(peakError, 0f, 0.3f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void PoweredRigsReplayAndUseTheSameBitsWithFourWorkers()
    {
        var a = Ground();
        var b = Ground();
        byte* snapshot = null;
        try
        {
            const int rigs = 24, ticks = 120, checkpoint = 63;
            var ar = new Rig[rigs];
            var br = new Rig[rigs];
            var expected = new ulong[ticks];
            for (int i = 0; i < rigs; i++)
            {
                var origin = new Pose(Q.Identity, new V3((i % 6) * 2.5f, 0.22f, (i / 6) * 2.5f));
                ar[i] = new Rig(ref a, origin, -i - 1);
                br[i] = new Rig(ref b, origin, -i - 1);
            }

            for (int i = 0; i < ticks; i++)
            {
                if (i == checkpoint)
                {
                    Assert.True(M.LengthSq(a.Joints[ar[0].Joints[Arm]].AngularImpulse) > 0f);
                    snapshot = (byte*)NativeMemory.Alloc((nuint)a.SnapshotSize);
                    a.Capture(snapshot);
                }
                Tick(ref a, ar, 1);
                Tick(ref b, br, 4);
                expected[i] = a.Digest();
                Assert.Equal(expected[i], b.Digest());
            }
            Assert.Equal(4, b.JointParts);
            b.Restore(snapshot, 4);
            for (int i = checkpoint; i < ticks; i++)
            {
                Tick(ref b, br, 4);
                Assert.Equal(expected[i], b.Digest());
            }
        }
        finally { NativeMemory.Free(snapshot); a.Dispose(); b.Dispose(); }
    }

    static void Tick(ref World w, Rig[] rigs, int workers)
    {
        long tick = w.Tick;
        for (int i = 0; i < rigs.Length; i++)
        {
            var rig = rigs[i];
            rig.Animate(tick + i);
            rig.Drive(ref w, M.Clamp((tick % 40 - 5) / 12f, 0f, 1f));
            if (tick % 40 == 0)
                w.AddPush(new Push { Body = rig.Bodies[Elbow], Impulse = new V3(0f, -3f, 1f) });
        }
        w.Step(workers);
    }

    [Fact]
    public void DriveUpdatesAndReleaseWakeSleepingBonesAndRespectTheTorqueCap()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.1f);
            int arm = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var j = Joint.ConeTwist(Joint.World, Pose.Identity, arm, Pose.Identity, 0.6f, -0.25f, 0.25f);
            int id = w.AddJoint(j);
            ReadOnlySpan<int> joints = stackalloc int[] { id };
            ReadOnlySpan<Q> targets = stackalloc Q[] { M.AxisAngle(V3.Forward, 1.3f) };
            var full = new BoneGains { Stiffness = 240f, Damping = 30f, MaxTorque = 90f };
            ReadOnlySpan<BoneGains> gains = stackalloc BoneGains[] { full };
            for (int i = 0; i < 120; i++) w.Step();
            Assert.True(w.IsSleeping(arm));
            Ragdoll.Drive(ref w, joints, targets, gains, 0.5f);
            Assert.False(w.IsSleeping(arm));
            Assert.Equal((byte)1, w.Joints[id].EnableLimit);
            Assert.Equal(full.Stiffness * 0.5f, w.Joints[id].Drive.Stiffness);
            Assert.Equal(full.Damping * 0.5f, w.Joints[id].Drive.Damping);
            Assert.Equal(full.MaxTorque * 0.5f, w.Joints[id].Drive.MaxTorque);
            for (int i = 0; i < 240; i++) w.Step();
            j = w.Joints[id];
            var q = Joint.SwingTwist(Q.Identity, w.Bodies[arm].Pose.rot);
            Assert.InRange(q.z, j.MaxDistance - 0.05f, j.MaxDistance + 0.06f);
            Assert.InRange(M.Length(j.AngularImpulse), 0f, j.Drive.MaxTorque * w.FixedDelta / w.SolverIterations + 1e-5f);
            Ragdoll.Drive(ref w, joints, targets, gains, 0f);
            Assert.False(w.IsSleeping(arm));
            Assert.Equal((byte)0, w.Joints[id].EnableDrive);
            Assert.Equal((byte)1, w.Joints[id].EnableLimit);
            Assert.Equal(V3.Zero, w.Joints[id].AngularImpulse);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void RootPullIsForceLimitedAndLeavesThePelvisDynamic()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.2f);
            int body = w.AddDynamic(shape, Pose.Identity, 4f, Filter.Default);
            int support = w.AddKinematic(shape, new Pose(Q.Identity, new V3(0f, 10f, 0f)), Filter.Default);
            var target = new Pose(Q.Identity, new V3(1f, 0.5f, -0.5f));
            for (int tick = 0; tick < 180; tick++)
            {
                var before = w.Motions[body].Linear;
                Ragdoll.PullRoot(ref w, body, target, w.FixedDelta, 60f, 25f, 16f);
                Assert.InRange(M.Length(w.Motions[body].Linear - before), 0f, 16f / 4f * w.FixedDelta + 1e-6f);
                w.Step();
            }
            Ragdoll.PullRoot(ref w, support, target, w.FixedDelta, 60f, 25f, 16f);
            Assert.Equal(V3.Zero, w.Motions[support].Linear);
            Assert.InRange(M.Length(w.Bodies[body].Pose.pos - target.pos), 0f, 0.005f);
            Assert.Equal(0.25f, w.Motions[body].InvMass);
            w.AddPush(new Push { Body = body, Impulse = V3.Up * 4f });
            w.Step();
            Assert.True(w.Motions[body].Linear.y > 0.9f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(240f, 30f, 90f)]
    [InlineData(2000f, 30f, 1e6f)]
    [InlineData(10000f, 30f, 1e6f)]
    public void DriveTargetsOutsideTheLimitsSettleOnTheConeAndTwistBounds(float stiffness, float damping, float maxTorque)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.1f);
            int arm = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            int id = w.AddJoint(Joint.ConeTwist(Joint.World, Pose.Identity, arm, Pose.Identity, 0.6f, -0.25f, 0.25f));
            ReadOnlySpan<int> joints = stackalloc int[] { id };
            ReadOnlySpan<Q> targets = stackalloc Q[] { M.AxisAngle(M.Normalize(new V3(0.3f, 0.2f, 1f)), 2.6f) };
            ReadOnlySpan<BoneGains> gains = stackalloc BoneGains[] { new BoneGains { Stiffness = stiffness, Damping = damping, MaxTorque = maxTorque } };
            for (int i = 0; i < 300; i++)
            {
                Ragdoll.Drive(ref w, joints, targets, gains);
                w.Step();
            }
            var s = Joint.SwingTwist(Q.Identity, w.Bodies[arm].Pose.rot);
            float y = s.y / 0.6f, z = s.z / 0.6f;
            Assert.InRange(MathF.Sqrt(y * y + z * z), 0.98f, 1.02f);
            Assert.InRange(s.x, 0.24f, 0.26f);
            Assert.InRange(M.Length(w.Motions[arm].Angular), 0f, 1e-3f);
            Assert.InRange(M.Length(w.Bodies[arm].Pose.pos), 0f, 1e-4f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void AStiffRawDrivePastTheConeStaysBoundedAndComesToRest(int substeps)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = substeps;
            int shape = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.1f);
            int arm = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var j = Joint.ConeTwist(Joint.World, Pose.Identity, arm, Pose.Identity, 0.6f, -0.25f, 0.25f);
            j.EnableDrive = 1;
            j.Drive.Target = M.AxisAngle(M.Normalize(new V3(0.3f, 0.2f, 1f)), 2.6f);
            j.Drive.Stiffness = 10000f;
            j.Drive.Damping = 30f;
            w.AddJoint(j);
            float peak = 0f, rest = 0f;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                float spin = M.Length(w.Motions[arm].Angular);
                peak = MathF.Max(peak, spin);
                if (t >= 500) rest = MathF.Max(rest, spin);
            }
            Assert.InRange(peak, 0f, 300f);
            Assert.InRange(rest, 0f, 1e-3f);
            Assert.InRange(M.Length(w.Bodies[arm].Pose.pos), 0f, 1e-4f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(0.5f, 800f, 120f)]
    [InlineData(2f, 800f, 300f)]
    [InlineData(1f, 40000f, 100f)]
    public void RootPullSettlesLightAndHeavilyDampedPelvises(float mass, float stiffness, float damping)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            int shape = w.Shapes.AddSphere(V3.Zero, 0.2f);
            int body = w.AddDynamic(shape, Pose.Identity, mass, Filter.Default);
            var target = new Pose(Q.Identity, new V3(1f, 0.5f, -0.5f));
            for (int tick = 0; tick < 300; tick++)
            {
                Ragdoll.PullRoot(ref w, body, target, w.FixedDelta, stiffness, damping, 1600f);
                w.Step();
            }
            Assert.InRange(M.Length(w.Bodies[body].Pose.pos - target.pos), 0f, 0.005f);
            Assert.InRange(M.Length(w.Motions[body].Linear), 0f, 0.01f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void SnapIsCappedInBoneOrderAndPreservesTheAnchorAndLimits()
    {
        var w = World.Create();
        try
        {
            var rig = new Rig(ref w, Pose.Identity);
            var original = w.Bodies[rig.Bodies[Elbow]].Pose;
            rig.Targets[Arm] = rig.LimitPose(Arm, V3.Forward, 1.7f);
            rig.Targets[Elbow] = rig.LimitPose(Elbow, V3.Up, -0.3f);
            rig.SnapAngles[Arm] = rig.SnapAngles[Elbow] = 0.2f;
            w.MotionRef(rig.Bodies[Arm]).Linear = V3.Up;
            Assert.Equal(0, Ragdoll.Snap(ref w, rig.Joints, rig.Targets, rig.SnapAngles, 0));
            Assert.Equal(1, Ragdoll.Snap(ref w, rig.Joints, rig.Targets, rig.SnapAngles, 1));
            Assert.Equal(original, w.Bodies[rig.Bodies[Elbow]].Pose);
            Assert.Equal(V3.Zero, w.Motions[rig.Bodies[Arm]].Linear);
            var arm = w.Joints[rig.Joints[Arm]];
            var a = w.Bodies[arm.BodyA].Pose * arm.FrameA;
            var b = w.Bodies[arm.BodyB].Pose * arm.FrameB;
            Assert.InRange(M.Length(a.pos - b.pos), 0f, 1e-6f);
            Assert.InRange(Joint.SwingTwist(a.rot, b.rot).z, arm.MaxDistance - 1e-5f, arm.MaxDistance + 1e-5f);
            Assert.Equal(1, Ragdoll.Snap(ref w, rig.Joints, rig.Targets, rig.SnapAngles, 1));
            Assert.InRange(rig.Error(w, Elbow), 0f, 1e-5f);
            Assert.Equal(0, Ragdoll.Snap(ref w, rig.Joints, rig.Targets, rig.SnapAngles, 2));
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void KernelsUseBothJointFramesAndBoundSwingAndTwistDuringRecovery()
    {
        var frameA = new Pose(M.AxisAngle(V3.Forward, 0.6f), new V3(0.1f, -0.2f, 0.3f));
        var frameB = new Pose(M.AxisAngle(V3.Up, 0.4f), new V3(-0.2f, 0.3f, 0.1f));
        var j = Joint.ConeTwist(0, frameA, 1, frameB, 0.3f, 0.5f, -0.25f, 0.2f);
        var relative = M.AxisAngle(M.Normalize(new V3(0f, 1f, 1f)), 1.2f) * M.AxisAngle(V3.Right, 0.9f);
        var targetLocal = frameA.rot * relative * M.Conjugate(frameB.rot);
        var gains = new BoneGains { Stiffness = 100f, Damping = 10f, MaxTorque = 50f };
        var inside = M.AxisAngle(M.Normalize(new V3(0f, 1f, 1f)), 0.2f) * M.AxisAngle(V3.Right, 0.1f);
        Assert.True(Ragdoll.DriveJoint(ref j, frameA.rot * inside * M.Conjugate(frameB.rot), gains));
        Assert.InRange(M.Length(M.AngularDelta(inside, j.Drive.Target)), 0f, 1e-5f);
        Assert.True(Ragdoll.DriveJoint(ref j, targetLocal, gains));
        var driven = Joint.SwingTwist(Q.Identity, j.Drive.Target);
        float dy = driven.y / j.MinDistance, dz = driven.z / j.MaxDistance;
        Assert.InRange(dy * dy + dz * dz, 0.9999f, 1.0001f);
        Assert.InRange(driven.x, 0.19999f, 0.20001f);
        Assert.False(Ragdoll.DriveJoint(ref j, new Q(-targetLocal.x, -targetLocal.y, -targetLocal.z, -targetLocal.w), gains));
        j.AngularImpulse = V3.Up;
        Assert.True(Ragdoll.DriveJoint(ref j, targetLocal, gains, 0.5f));
        Assert.Equal(V3.Zero, j.AngularImpulse);

        var parent = new Pose(M.AxisAngle(V3.Right, 0.3f), V3.Up);
        Assert.True(Ragdoll.RecoveryPose(j, parent, Pose.Identity, targetLocal, 0.01f, out var target));
        var a = parent * frameA;
        var b = target * frameB;
        var s = Joint.SwingTwist(a.rot, b.rot);
        float y = s.y / j.MinDistance, z = s.z / j.MaxDistance;
        Assert.InRange(y * y + z * z, 0.9999f, 1.0001f);
        Assert.InRange(s.x, 0.19999f, 0.20001f);
        Assert.InRange(M.Length(a.pos - b.pos), 0f, 1e-6f);
    }

    [Fact]
    public void PoweredTicksAllocateZeroManagedBytesAfterWarmup()
    {
        var w = World.Create();
        try
        {
            var rig = new Rig(ref w, new Pose(Q.Identity, V3.Up), support: false);
            rig.SnapAngles[Elbow] = 0.1f;
            for (int i = 0; i < 120; i++) PoweredTick(ref w, rig);
            long before = GC.GetAllocatedBytesForCurrentThread();
            int snaps = 0;
            for (int i = 0; i < 120; i++) snaps += PoweredTick(ref w, rig);
            Assert.Equal(before, GC.GetAllocatedBytesForCurrentThread());
            Assert.Equal(120, snaps);
        }
        finally { w.Dispose(); }
    }

    static int PoweredTick(ref World w, Rig rig)
    {
        rig.Animate(w.Tick);
        rig.Targets[Elbow] = rig.LimitPose(Elbow, V3.Up, (w.Tick & 1) == 0 ? 0.4f : -0.4f);
        rig.Drive(ref w);
        int snapped = Ragdoll.Snap(ref w, rig.Joints, rig.Targets, rig.SnapAngles, 1);
        Ragdoll.PullRoot(ref w, rig.Bodies[0], rig.Pelvis, w.FixedDelta, 800f, 120f, 1600f);
        w.Step();
        return snapped;
    }
}
