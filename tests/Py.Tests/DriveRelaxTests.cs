using System;
using Xunit;

namespace Py.Tests;

public class DriveRelaxTests
{
    const int Count = Ragdoll.HumanoidBones;

    static Q LimitPose(RagdollBone[] bones, int bone, V3 axis, float angle) =>
        bones[bone].Local.rot * bones[bone].Cone * M.AxisAngle(axis, angle);

    static void Walk(RagdollBone[] bones, Q[] targets, long tick)
    {
        float swing = M.Sin(tick * (M.Pi / 30f));
        targets[Ragdoll.UpperLegL] = LimitPose(bones, Ragdoll.UpperLegL, V3.Up, 0.3f * swing);
        targets[Ragdoll.UpperLegR] = LimitPose(bones, Ragdoll.UpperLegR, V3.Up, -0.3f * swing);
        targets[Ragdoll.LowerLegL] = LimitPose(bones, Ragdoll.LowerLegL, V3.Up, -0.4f - 0.35f * swing);
        targets[Ragdoll.LowerLegR] = LimitPose(bones, Ragdoll.LowerLegR, V3.Up, -0.4f + 0.35f * swing);
        targets[Ragdoll.UpperArmR] = LimitPose(bones, Ragdoll.UpperArmR, V3.Up, -0.45f * swing);
        targets[Ragdoll.UpperArmL] = LimitPose(bones, Ragdoll.UpperArmL, V3.Up, 0.45f * swing);
        targets[Ragdoll.LowerArmR] = LimitPose(bones, Ragdoll.LowerArmR, V3.Up, 0.3f * swing);
    }

    [Theory]
    [InlineData(10f)]
    [InlineData(20f)]
    public void AHumanoidAtManyTimesTheGuideGainsWalksAndSettlesAtOneSubstep(float gain)
    {
        var w = World.Create();
        try
        {
            int floor = w.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(35f, 0.5f, 35f), Q.Identity);
            w.AddStatic(floor, Pose.Identity, Filter.Default);
            w.Substeps = 1;
            var bones = new RagdollBone[Count];
            var bodies = new int[Count];
            var joints = new int[Count];
            var targets = new Q[Count];
            var gains = new BoneGains[Count];
            Span<int> shapes = stackalloc int[Count];
            Span<Pose> pose = stackalloc Pose[Count];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref w.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 0.12f, 0f)), pose);
            Ragdoll.Create(ref w, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
            var pelvis = pose[Ragdoll.Pelvis];
            w.BodyRef(bodies[0]).Flags |= BodyFlags.Kinematic;
            w.MotionRef(bodies[0]) = Motion.Kinematic;
            for (int i = 0; i < Count; i++)
            {
                targets[i] = bones[i].Local.rot;
                float mass = bones[i].Mass * gain;
                gains[i] = new BoneGains { Stiffness = 140f * mass, Damping = 15f * mass, MaxTorque = 60f * mass };
            }
            float peak = 0f, gap = 0f, rest = 0f;
            for (int tick = 0; tick < 900; tick++)
            {
                if (tick < 600) Walk(bones, targets, tick);
                Ragdoll.Drive(ref w, joints, targets, gains);
                float t = M.Min(tick, 600);
                w.Follow(bodies[0], new Pose(pelvis.rot, pelvis.pos + new V3(0f, 0.02f * M.Sin(t * 0.2f), 0.016f * t)), w.FixedDelta);
                w.Step();
                for (int i = 1; i < Count; i++)
                {
                    var j = w.Joints[joints[i]];
                    var a = w.Bodies[j.BodyA].Pose * j.FrameA;
                    var b = w.Bodies[j.BodyB].Pose * j.FrameB;
                    float spin = M.Length(w.Motions[bodies[i]].Angular);
                    peak = MathF.Max(peak, spin);
                    gap = MathF.Max(gap, M.Length(a.pos - b.pos));
                    if (tick >= 840) rest = MathF.Max(rest, spin);
                }
            }
            Assert.InRange(peak, 0f, 20f);
            Assert.InRange(gap, 0f, 0.01f);
            Assert.InRange(rest, 0f, 0.05f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(5000f, 2.6f, false)]
    [InlineData(50000f, 0.3f, false)]
    [InlineData(10000f, 2.6f, true)]
    public void StiffBallDrivesReachTheirTargetAndStopAtOneSubstep(float stiffness, float angle, bool atCenter)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = 1;
            int shape = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.1f);
            int arm = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var anchor = atCenter ? w.Motions[arm].CenterOfMass.pos : V3.Zero;
            var j = Joint.Ball(Joint.World, anchor, arm, anchor);
            j.EnableDrive = 1;
            j.Drive.Target = M.AxisAngle(M.Normalize(new V3(0.3f, 0.2f, 1f)), angle);
            j.Drive.Stiffness = stiffness;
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
            Assert.InRange(M.Length(M.AngularDelta(j.Drive.Target, w.Bodies[arm].Pose.rot)), 0f, 1e-3f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(20000f)]
    [InlineData(200000f)]
    public void StiffServosReachTheirAngleAndStopAtOneSubstep(float stiffness)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = 1;
            int shape = w.Shapes.AddBox(new V3(0.3f, 0f, 0f), new V3(0.3f, 0.05f, 0.05f), Q.Identity);
            int bar = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f * M.Pi), V3.Zero);
            w.AddJoint(Joint.Servo(Joint.World, frame, bar, frame, 1.2f, stiffness, 30f, 0f));
            float peak = 0f, rest = 0f;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                float spin = M.Length(w.Motions[bar].Angular);
                peak = MathF.Max(peak, spin);
                if (t >= 500) rest = MathF.Max(rest, spin);
            }
            Assert.InRange(peak, 0f, 100f);
            Assert.InRange(rest, 0f, 1e-3f);
            Assert.InRange(M.Length(M.AngularDelta(Q.Identity, w.Bodies[bar].Pose.rot)), 1.199f, 1.201f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1f, 0)]
    [InlineData(-1f, 0)]
    [InlineData(1f, 1)]
    [InlineData(-1f, 1)]
    [InlineData(1f, 2)]
    [InlineData(-1f, 2)]
    [InlineData(1f, 3)]
    [InlineData(-1f, 3)]
    public unsafe void ServoResumesFromTheCorrectedPose(float sign, int skip)
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.Solver.SleepVelocity = -1f;
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            var axis = new V3(1f, 0f, 0f);
            var destination = new Pose(M.AxisAngle(axis, -2.5f * sign), V3.Zero);
            int bar = w.AddDynamic(shape, destination, 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            int id = w.AddJoint(servo);
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.Step();
            float expected = w.Motions[bar].Angular.x;
            Assert.True(expected * sign > 0f);
            w.Restore(snapshot);
            w.Bodies[bar].Pose.rot = M.AxisAngle(axis, 2.5f * sign);
            w.Step();
            if (skip != 0)
            {
                if (skip == 1) w.Joints[id].Enabled = 0;
                if (skip == 2) w.Bodies[bar].Flags &= ~BodyFlags.Alive;
                if (skip == 3) w.Joints[id].Broken = 1;
                w.Step();
                w.Joints[id].Enabled = 1;
                w.Bodies[bar].Flags |= BodyFlags.Alive;
                w.Joints[id].Broken = 0;
            }
            w.Bodies[bar].Pose = destination;
            w.Motions[bar].Angular = default;
            ref var joint = ref w.Joints[id];
            joint.LinearImpulse = joint.AngularImpulse = default;
            joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            w.Capture(snapshot);
            w.Step();
            Assert.Equal(expected, w.Motions[bar].Angular.x);
            ulong digest = w.Digest();
            w.Restore(snapshot);
            w.Step();
            Assert.Equal(digest, w.Digest());
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public unsafe void ShortenedJointBufferRestoresItsExactDigest(bool keepHinge)
    {
        var w = World.Create(8);
        try
        {
            int box = w.Shapes.AddBox(default, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(box, Pose.Identity, 2f, Filter.Zero);
            var hinge = Joint.Hinge(Joint.World, Pose.Identity, bar, Pose.Identity);
            if (keepHinge) w.AddJoint(hinge);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            int slot = w.AddJoint(servo);
            for (int i = 0; i < 8; i++) w.AddJoint(default);
            w.Step();
            w.Joints.Length = slot;
            int size = w.SnapshotSize;
            byte* snapshot = stackalloc byte[size];
            w.Capture(snapshot);
            ulong digest = w.Digest();
            w.Restore(snapshot, 2);
            Assert.Equal(size, w.SnapshotSize);
            Assert.Equal(digest, w.Digest(2));
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public unsafe void ReplacingAWrappedServoAfterShorteningReplaysExactly()
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.SolverIterations = 1;
            var axis = new V3(1f, 0f, 0f);
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(axis, 3.12f), V3.Zero), 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            var anchor = new Pose(Q.Identity, new V3(0f, 5f, 0f));
            int quiet = w.AddDynamic(shape, anchor, 2f, Filter.Default);
            var kept = servo;
            kept.BodyB = quiet;
            kept.FrameA = anchor;
            w.AddJoint(kept);
            int slot = w.AddJoint(servo);
            w.Motions[bar].Angular = axis * 500f;
            w.Step();
            Assert.Equal(2, w.Joints[slot].Arc);
            w.Joints.Length = slot;
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            var hinge = Joint.Hinge(Joint.World, Pose.Identity, bar, Pose.Identity);
            w.AddJoint(hinge);
            Span<ulong> live = stackalloc ulong[5];
            live[0] = w.Digest();
            for (int i = 1; i < live.Length; i++)
            {
                w.Step();
                live[i] = w.Digest();
            }
            w.Restore(snapshot);
            w.AddJoint(hinge);
            Assert.Equal(live[0], w.Digest());
            for (int i = 1; i < live.Length; i++)
            {
                w.Step();
                Assert.Equal(live[i], w.Digest());
            }
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1f)]
    [InlineData(-1f)]
    public unsafe void ServoKeepsOnlyTheSolvedOvershootAcrossRollback(float sign)
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.SolverIterations = 1;
            var axis = new V3(1f, 0f, 0f);
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(axis, sign * 3.12f), V3.Zero), 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            int id = w.AddJoint(servo);
            w.Motions[bar].Angular = axis * (sign * 500f);
            w.Step();
            Assert.True(w.Bodies[bar].Pose.rot.w < 0f);
            w.Motions[bar].Angular = default;
            ref var joint = ref w.Joints[id];
            joint.LinearImpulse = joint.AngularImpulse = default;
            joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.Step();
            Assert.True(w.Motions[bar].Angular.x * sign < 0f);
            ulong digest = w.Digest();
            w.Joints[id] = servo;
            w.Restore(snapshot);
            w.Step();
            Assert.Equal(digest, w.Digest());
            w.Restore(snapshot);
            w.Joints[id].Enabled = 0;
            w.Step();
            w.Joints[id].Enabled = 1;
            w.Step();
            Assert.True(w.Motions[bar].Angular.x * sign > 0f);
            w.Restore(snapshot);
            w.Bodies[bar].Pose.rot = M.AxisAngle(axis, -2.5f * sign);
            w.Step();
            Assert.True(w.Motions[bar].Angular.x * sign > 0f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1f, false)]
    [InlineData(-1f, false)]
    [InlineData(1f, true)]
    [InlineData(-1f, true)]
    public unsafe void ServoTreatsSmallCorrectionsAfterOvershootLikeAFreshJoint(float sign, bool oneUlp)
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.SolverIterations = 1;
            var axis = new V3(1f, 0f, 0f);
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(axis, sign * 3.12f), V3.Zero), 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 5f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            int id = w.AddJoint(servo);
            w.Motions[bar].Angular = axis * (sign * 500f);
            w.Step();
            Assert.True(w.Bodies[bar].Pose.rot.w < 0f);
            w.Motions[bar].Angular = default;
            ref var joint = ref w.Joints[id];
            joint.LinearImpulse = joint.AngularImpulse = default;
            joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            var corrected = M.AxisAngle(axis, -3.024f * sign);
            if (oneUlp)
            {
                corrected = w.Bodies[bar].Pose.rot;
                corrected.w = MathF.BitIncrement(corrected.w);
            }
            w.Bodies[bar].Pose.rot = corrected;
            w.Capture(snapshot);
            w.Step();
            float actual = w.Motions[bar].Angular.x;
            w.Restore(snapshot);
            w.Joints[id] = servo;
            w.Step();
            Assert.True(w.Motions[bar].Angular.x * sign > 0f);
            Assert.Equal(w.Motions[bar].Angular.x, actual);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(2f, 300f, 50f, 0.2f)]
    [InlineData(-2f, -300f, 50f, 0.2f)]
    [InlineData(2.5f, 300f, 0.1f, 0.01f)]
    [InlineData(2.5f, 600f, 0.1f, 0.01f)]
    public unsafe void LegalTravelThroughZeroMatchesAFreshServo(float start, float kick, float stiffness, float damping)
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.Solver.SleepVelocity = -1f;
            w.SolverIterations = 4;
            var axis = new V3(1f, 0f, 0f);
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(axis, start), V3.Zero), 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, -start, stiffness, damping, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            int id = w.AddJoint(servo);
            w.Motions[bar].Angular = axis * -kick;
            w.Step();
            var q = w.Bodies[bar].Pose.rot;
            Assert.InRange(2f * M.Atan2(q.x, q.w) * MathF.Sign(start), -3f, -M.HalfPi);
            ref var joint = ref w.Joints[id];
            joint.LinearImpulse = joint.AngularImpulse = default;
            joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.Step();
            float actual = w.Motions[bar].Angular.x;
            w.Restore(snapshot);
            w.Joints[id] = servo;
            w.Step();
            Assert.Equal(w.Motions[bar].Angular.x, actual);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(3000f, false)]
    [InlineData(-3000f, false)]
    [InlineData(1200f, true)]
    [InlineData(-1200f, true)]
    public unsafe void ServoRecoversFromDeepOrSleepingOvershoot(float kick, bool sleep)
    {
        var w = World.Create(16);
        try
        {
            w.Gravity = V3.Zero;
            w.SolverIterations = sleep ? 4 : 1;
            var axis = new V3(1f, 0f, 0f);
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(axis, MathF.Sign(kick) * 3.12f), V3.Zero), 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, 0f, 50f, 0.2f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -3f;
            servo.UpperAngle = 3f;
            servo.MinDistance = 11f;
            servo.MaxDistance = 12f;
            int id = w.AddJoint(servo);
            w.Motions[bar].Angular = axis * kick;
            w.Step();
            var q = w.Bodies[bar].Pose.rot;
            Assert.True(q.w < 0f);
            if (!sleep) Assert.True(MathF.Abs(2f * M.Atan2(q.x, q.w)) > 3f * M.HalfPi);
            w.Motions[bar].Angular = default;
            ref var joint = ref w.Joints[id];
            joint.LinearImpulse = joint.AngularImpulse = default;
            joint.AxialImpulse = joint.LowerImpulse = joint.UpperImpulse = 0f;
            if (sleep)
            {
                w.Bodies[bar].Flags |= BodyFlags.Sleeping;
                w.Step();
                Assert.True(w.IsSleeping(bar));
                w.Wake(bar);
            }
            byte* snapshot = stackalloc byte[w.SnapshotSize];
            w.Capture(snapshot);
            w.Step();
            Assert.True(w.Motions[bar].Angular.x * kick < 0f);
            Assert.Equal(servo.MinDistance, joint.MinDistance);
            Assert.Equal(servo.MaxDistance, joint.MaxDistance);
            ulong digest = w.Digest();
            w.Restore(snapshot, 2);
            w.Step(2);
            Assert.Equal(digest, w.Digest());
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(2f, -2f, 2f)]
    [InlineData(-2f, 2f, 2f)]
    [InlineData(2.9f, -2.7f, 3f)]
    [InlineData(-2.9f, 2.7f, 3f)]
    [InlineData(1.4f, -2.7f, 3f)]
    [InlineData(-1.4f, 2.7f, 3f)]
    [InlineData(-2f, 2f, 0f)]
    [InlineData(2f, -2f, 0f)]
    [InlineData(2f, -2f, 3f, -300f, 0.2f)]
    [InlineData(-2f, 2f, 3f, 300f, 0.2f)]
    public void ServoTakesTheReachableArc(float start, float target, float limit, float kick = 0f, float damping = 5f)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Solver.SleepVelocity = -1f;
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int bar = w.AddDynamic(shape, new Pose(M.AxisAngle(new V3(1f, 0f, 0f), start), V3.Zero), 2f, Filter.Default);
            w.Motions[bar].Angular = new V3(kick, 0f, 0f);
            var servo = Joint.Servo(Joint.World, Pose.Identity, bar, Pose.Identity, target, 50f, damping, 0f);
            servo.EnableLimit = (byte)(limit > 0f ? 1 : 0);
            servo.LowerAngle = -limit;
            servo.UpperAngle = limit;
            w.AddJoint(servo);
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                float speed = w.Motions[bar].Angular.x;
                if (t == 0) Assert.True(speed * (limit > 0f ? target : start) > 0f, $"First speed {speed}");
                var q = w.Bodies[bar].Pose.rot;
                if (limit > 0f) Assert.InRange(MathF.Abs(2f * M.Atan2(q.x, q.w)), 0f, limit + 0.01f);
                if (t >= 500)
                {
                    Assert.InRange(M.Length(w.Motions[bar].Angular), 0f, 0.001f);
                    Assert.InRange(M.Length(M.AngularDelta(M.AxisAngle(new V3(1f, 0f, 0f), target), q)), 0f, 0.001f);
                }
            }
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1, 20000f, 1.2f, false, 22f)]
    [InlineData(1, 200000f, 1.2f, false, 22f)]
    [InlineData(1, 200000f, 1.2f, true, 30f)]
    [InlineData(2, 200f, 3f, false, 16.5f)]
    [InlineData(2, 200000f, 1.2f, false, 5.19f)]
    [InlineData(2, 200000f, -1.2f, true, 15f)]
    [InlineData(4, 200000f, -2.5f, true, 11f)]
    public void AServoAimedPastItsLimitStopsAtTheLimit(int substeps, float stiffness, float target, bool betweenTwoBodies, float fastest)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = substeps;
            int shape = w.Shapes.AddBox(new V3(0.3f, 0f, 0f), new V3(0.3f, 0.05f, 0.05f), Q.Identity);
            var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f * M.Pi), V3.Zero);
            int parent = Joint.World;
            if (betweenTwoBodies)
            {
                parent = w.AddDynamic(w.Shapes.AddBox(V3.Zero, new V3(0.2f), Q.Identity), Pose.Identity, 5f, new Filter(1, 0, 0));
                w.AddJoint(Joint.Fixed(Joint.World, Pose.Identity, parent, Pose.Identity));
            }
            int bar = w.AddDynamic(shape, Pose.Identity, 2f, new Filter(1, 0, 0));
            var servo = Joint.Servo(parent, frame, bar, frame, target, stiffness, 30f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -0.5f;
            servo.UpperAngle = 0.5f;
            w.AddJoint(servo);
            float peak = 0f, farthest = 0f, rest = 0f, angle = 0f;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                var from = betweenTwoBodies ? w.Bodies[parent].Pose.rot : Q.Identity;
                angle = M.Length(M.AngularDelta(from, w.Bodies[bar].Pose.rot));
                float spin = M.Length(w.Motions[bar].Angular);
                peak = MathF.Max(peak, spin);
                farthest = MathF.Max(farthest, angle);
                if (t >= 500) rest = MathF.Max(rest, spin);
            }
            Assert.InRange(peak, 0f, fastest);
            Assert.InRange(farthest, 0f, 0.52f);
            Assert.InRange(angle, 0.499f, 0.501f);
            Assert.InRange(rest, 0f, 1e-3f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1, 0.3f, 5000f, 0.6f)]
    [InlineData(1, 0.3f, 20000f, 0.6f)]
    [InlineData(2, 0.1f, 5000f, -2.5f)]
    [InlineData(2, 0.3f, 20000f, 1.2f)]
    [InlineData(4, 0.3f, 200000f, 1.2f)]
    public void AChainOfServosAimedPastTheirLimitsComesToRestAtThem(int substeps, float half, float stiffness, float target)
    {
        var w = World.Create();
        try
        {
            w.Substeps = substeps;
            w.Solver.SleepVelocity = -1f;
            int shape = w.Shapes.AddBox(new V3(half, 0f, 0f), new V3(half, 0.05f, 0.05f), Q.Identity);
            var axle = M.AxisAngle(V3.Up, -0.5f * M.Pi);
            Span<int> links = stackalloc int[3];
            int parent = Joint.World;
            for (int i = 0; i < links.Length; i++)
            {
                var end = new V3(i == 0 ? 0f : 2f * half, 0f, 0f);
                links[i] = w.AddDynamic(shape, new Pose(Q.Identity, new V3(2f * half * i, 0f, 0f)), 2f, new Filter(1, 0, 0));
                var servo = Joint.Servo(parent, new Pose(axle, end), links[i], new Pose(axle, V3.Zero), target, stiffness, 30f, 0f);
                servo.EnableLimit = 1;
                servo.LowerAngle = -0.5f;
                servo.UpperAngle = 0.5f;
                w.AddJoint(servo);
                parent = links[i];
            }
            for (int t = 0; t < 900; t++) w.Step();
            var from = Q.Identity;
            foreach (int link in links)
            {
                Assert.InRange(M.Length(w.Motions[link].Angular), 0f, 0.01f);
                Assert.InRange(M.Length(M.AngularDelta(from, w.Bodies[link].Pose.rot)), 0.48f, 0.51f);
                from = w.Bodies[link].Pose.rot;
            }
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void ASpringAimedPastItsLimitStillPressesAgainstIt()
    {
        var w = World.Create();
        try
        {
            int shape = w.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 0.05f, 0.05f), Q.Identity);
            var axle = new Pose(M.AxisAngle(V3.Up, -0.5f * M.Pi), V3.Zero);
            int bar = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var spring = Joint.Servo(Joint.World, axle, bar, axle, 1f, 20f, 2f, 0f);
            spring.EnableLimit = 1;
            spring.LowerAngle = -0.5f;
            spring.UpperAngle = 0f;
            w.AddJoint(spring);
            for (int t = 0; t < 600; t++) w.Step();
            Assert.InRange(M.Length(M.AngularDelta(Q.Identity, w.Bodies[bar].Pose.rot)), 0f, 0.01f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AServoOnABodyThatCannotTurnStaysFinite()
    {
        var w = World.Create();
        try
        {
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int box = w.AddDynamic(shape, Pose.Identity, 1f, Filter.Default);
            w.MotionRef(box).InvInertia = V3.Zero;
            var servo = Joint.Servo(Joint.World, Pose.Identity, box, Pose.Identity, 1.2f, 20000f, 30f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = -0.5f;
            servo.UpperAngle = 0.5f;
            int joint = w.AddJoint(servo);
            for (int t = 0; t < 60; t++) w.Step();
            Assert.True(float.IsFinite(w.Joints[joint].AxialImpulse));
            Assert.InRange(M.Length(w.Bodies[box].Pose.pos), 0f, 0.01f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(1, 3.1f, 2.8f, 1000f, 60f, 200f, 9.81f)]
    [InlineData(2, 3.054f, 2.754f, 5000f, 138f, 0f, 0f)]
    [InlineData(4, 3.054f, 3.004f, 20000f, 277f, 0f, 0f)]
    [InlineData(1, 2f, 2f, 20000f, 554f, 0f, 9.81f)]
    public void ALoadedArmAimedInsideWideLimitsComesToRestAtItsTarget(int substeps, float limit, float target, float stiffness, float damping, float maxTorque, float gravity)
    {
        var w = World.Create();
        try
        {
            w.Gravity = new V3(0f, -gravity, 0f);
            w.Substeps = substeps;
            w.Solver.SleepVelocity = -1f;
            var filter = new Filter(1, 0, 0);
            int shape = w.Shapes.AddBox(new V3(0.3f, 0f, 0f), new V3(0.3f, 0.05f, 0.05f), Q.Identity);
            var frame = new Pose(M.AxisAngle(V3.Up, -0.5f * M.Pi), V3.Zero);
            int bar = w.AddDynamic(shape, Pose.Identity, 2f, filter);
            var end = new Pose(Q.Identity, new V3(0.6f, 0f, 0f));
            int load = w.AddDynamic(w.Shapes.AddBox(V3.Zero, new V3(0.1f), Q.Identity), end, 10f, filter);
            w.AddJoint(Joint.Fixed(bar, end, load, Pose.Identity));
            var servo = Joint.Servo(Joint.World, frame, bar, frame, target, stiffness, damping, maxTorque);
            servo.EnableLimit = 1;
            servo.LowerAngle = -limit;
            servo.UpperAngle = limit;
            w.AddJoint(servo);
            for (int t = 0; t < 800; t++) w.Step();
            var turn = M.Conjugate(frame.rot) * (w.Bodies[bar].Pose.rot * frame.rot);
            Assert.InRange(2f * M.Atan2(turn.x, turn.w), target - 0.08f, target + 0.08f);
            Assert.InRange(M.Length(w.Motions[bar].Angular), 0f, 0.01f);
        }
        finally { w.Dispose(); }
    }

    [Theory]
    [InlineData(-1e6f, 0.5f, 1.2f)]
    [InlineData(-6f, 0.5f, 1.2f)]
    [InlineData(-0.5f, 1e6f, -1.2f)]
    public void AServoAimedPastAOneSidedLimitStopsAtIt(float lower, float upper, float target)
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = 2;
            int shape = w.Shapes.AddBox(new V3(0.3f, 0f, 0f), new V3(0.3f, 0.05f, 0.05f), Q.Identity);
            var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f * M.Pi), V3.Zero);
            int bar = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
            var servo = Joint.Servo(Joint.World, frame, bar, frame, target, 200000f, 30f, 0f);
            servo.EnableLimit = 1;
            servo.LowerAngle = lower;
            servo.UpperAngle = upper;
            w.AddJoint(servo);
            for (int t = 0; t < 600; t++) w.Step();
            Assert.InRange(M.Length(M.AngularDelta(Q.Identity, w.Bodies[bar].Pose.rot)), 0.499f, 0.501f);
            Assert.InRange(M.Length(w.Motions[bar].Angular), 0f, 1e-3f);
        }
        finally { w.Dispose(); }
    }

    [Fact]
    public void AServoAimedInsideItsLimitsMovesAsIfItHadNone()
    {
        ulong Digest(byte limited)
        {
            var w = World.Create();
            try
            {
                int shape = w.Shapes.AddBox(new V3(0.3f, 0f, 0f), new V3(0.3f, 0.05f, 0.05f), Q.Identity);
                var frame = new Pose(M.AxisAngle(V3.Forward, 0.5f * M.Pi), V3.Zero);
                int bar = w.AddDynamic(shape, Pose.Identity, 2f, Filter.Default);
                var servo = Joint.Servo(Joint.World, frame, bar, frame, 0.3f, 2000f, 30f, 0f);
                servo.EnableLimit = limited;
                servo.LowerAngle = -0.5f;
                servo.UpperAngle = 0.5f;
                w.AddJoint(servo);
                ulong digest = 0;
                for (int t = 0; t < 120; t++)
                {
                    w.Step();
                    var turn = w.Bodies[bar].Pose.rot;
                    foreach (float part in new[] { turn.x, turn.y, turn.z, turn.w })
                        digest = digest * 31 + BitConverter.SingleToUInt32Bits(part);
                }
                return digest;
            }
            finally { w.Dispose(); }
        }
        Assert.Equal(Digest(0), Digest(1));
    }

    [Fact]
    public void AStiffGrabWithAnAngularHoldReachesItsTargetAndStopsAtOneSubstep()
    {
        var w = World.Create();
        try
        {
            w.Gravity = V3.Zero;
            w.Substeps = 1;
            int shape = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int box = w.AddDynamic(shape, Pose.Identity, 1f, Filter.Default);
            var hold = new JointDrive { Target = M.AxisAngle(V3.Up, 2f), Stiffness = 100000f, Damping = 9f, MaxTorque = 1e6f };
            var grip = new V3(0.15f);
            var target = new V3(1f, 1f, 0f);
            w.AddJoint(Joint.Grab(box, grip, Joint.World, target, 400000f, 35f, 1e6f, hold));
            float peak = 0f, rest = 0f;
            for (int t = 0; t < 600; t++)
            {
                w.Step();
                float speed = M.Length(w.Motions[box].Angular) + M.Length(w.Motions[box].Linear);
                peak = MathF.Max(peak, speed);
                if (t >= 500) rest = MathF.Max(rest, speed);
            }
            Assert.InRange(peak, 0f, 300f);
            Assert.InRange(rest, 0f, 1e-3f);
            Assert.InRange(M.Length(w.Bodies[box].Pose.Apply(grip) - target), 0f, 1e-3f);
        }
        finally { w.Dispose(); }
    }

    const int ConeDrive = 0, ServoDrive = 1, SlideDrive = 2, GrabDrive = 3;

    static World LoadedStiffDrives()
    {
        var w = World.Create();
        w.Substeps = 1;
        w.Solver.SleepVelocity = -1f;
        int capsule = w.Shapes.AddCapsule(new V3(0.1f, 0f, 0f), new V3(0.4f, 0f, 0f), 0.1f);
        int bar = w.Shapes.AddBox(new V3(0f, 0f, 0.3f), new V3(0.05f, 0.05f, 0.3f), Q.Identity);
        int cube = w.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
        int arm = w.AddDynamic(capsule, Pose.Identity, 2f, Filter.Default);
        var cone = Joint.ConeTwist(Joint.World, Pose.Identity, arm, Pose.Identity, 0.6f, -0.25f, 0.25f);
        cone.EnableDrive = 1;
        cone.Drive = new JointDrive { Target = M.AxisAngle(V3.Forward, 0.5f), Stiffness = 10000f, Damping = 30f, MaxTorque = 30f };
        w.AddJoint(cone);
        var axle = new Pose(Q.Identity, new V3(3f, 0f, 0f));
        int lever = w.AddDynamic(bar, axle, 2f, Filter.Default);
        w.AddJoint(Joint.Servo(Joint.World, axle, lever, Pose.Identity, 0.8f, 20000f, 30f, 60f));
        var rail = new Pose(M.AxisAngle(V3.Forward, 0.5f * M.Pi), new V3(6f, 0f, 0f));
        int slider = w.AddDynamic(cube, new Pose(Q.Identity, rail.pos), 2f, Filter.Default);
        var slide = Joint.Prismatic(Joint.World, rail, slider, new Pose(rail.rot, V3.Zero));
        slide.EnableDrive = 1;
        slide.Drive.TargetPosition = 0.5f;
        slide.Drive.Stiffness = 100000f;
        slide.Drive.Damping = 50f;
        slide.Drive.MaxForce = 200f;
        w.AddJoint(slide);
        int crate = w.AddDynamic(cube, new Pose(Q.Identity, new V3(9f, 0f, 0f)), 1f, Filter.Default);
        var hold = new JointDrive { Target = M.AxisAngle(V3.Up, 2f), Stiffness = 100000f, Damping = 9f, MaxTorque = 80f };
        w.AddJoint(Joint.Grab(crate, new V3(0.15f), Joint.World, new V3(10f, 1f, 0f), 400000f, 35f, 200f, hold));
        return w;
    }

    static void MoveTargetsForThisTick(ref World w)
    {
        float wave = M.Sin(w.Tick * 0.1f);
        w.Joints[ConeDrive].Drive.Target = M.AxisAngle(V3.Forward, 0.5f + 0.1f * wave);
        w.Joints[ServoDrive].Drive.TargetPosition = 0.8f + 0.2f * wave;
        w.Joints[SlideDrive].Drive.TargetPosition = 0.5f + 0.1f * wave;
        w.SetGrabTarget(GrabDrive, new V3(10f, 1f + 0.1f * wave, 0f));
    }

    [Fact]
    public unsafe void LoadedStiffDrivesRollBackMidDriveAndReplayTheSameBits()
    {
        var reference = LoadedStiffDrives();
        var fresh = LoadedStiffDrives();
        try
        {
            for (int t = 0; t < 89; t++)
            {
                MoveTargetsForThisTick(ref reference);
                reference.Step();
            }
            float h = reference.FixedDelta / (reference.Substeps * reference.SolverIterations);
            var cone = reference.Joints[ConeDrive];
            var servo = reference.Joints[ServoDrive];
            var slide = reference.Joints[SlideDrive];
            var grab = reference.Joints[GrabDrive];
            Assert.InRange(M.Length(cone.AngularImpulse) / (cone.Drive.MaxTorque * h), 0.02f, 0.98f);
            Assert.InRange(MathF.Abs(servo.AxialImpulse) / (servo.Drive.MaxTorque * h), 0.02f, 0.98f);
            Assert.InRange(MathF.Abs(slide.AxialImpulse) / (slide.Drive.MaxForce * h), 0.02f, 0.98f);
            Assert.InRange(M.Length(grab.AngularImpulse) / (grab.Drive.MaxTorque * h), 0.02f, 0.98f);
            Assert.InRange(M.Length(grab.LinearImpulse) / (grab.GrabMaxForce * h), 0.02f, 0.98f);
            for (int body = 0; body < reference.Bodies.Length; body++)
                Assert.True(M.Length(reference.Motions[body].Angular) + M.Length(reference.Motions[body].Linear) > 0.01f);
            byte* snapshot = stackalloc byte[reference.SnapshotSize];
            reference.Capture(snapshot);
            ulong captured = reference.Digest();
            var digests = new ulong[120];
            for (int t = 0; t < digests.Length; t++)
            {
                MoveTargetsForThisTick(ref reference);
                reference.Step();
                digests[t] = reference.Digest();
            }
            fresh.Restore(snapshot, 4);
            Assert.Equal(captured, fresh.Digest());
            for (int t = 0; t < digests.Length; t++)
            {
                MoveTargetsForThisTick(ref fresh);
                fresh.Step(4);
                Assert.Equal(digests[t], fresh.Digest());
            }
            reference.Restore(snapshot, 4);
            Assert.Equal(captured, reference.Digest());
            for (int t = 0; t < digests.Length; t++)
            {
                MoveTargetsForThisTick(ref reference);
                reference.Step(4);
                Assert.Equal(digests[t], reference.Digest());
            }
        }
        finally
        {
            fresh.Dispose();
            reference.Dispose();
        }
    }
}
