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
