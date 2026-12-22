using System;

namespace Py.Tour;

public static class Joints
{
    public static void Run(Stop stop)
    {
        Door(stop);
        MotorAndRope(stop);
        Elevator(stop);
        Weld(stop);
        Ragdoll(stop);
    }

    static World Room()
    {
        var world = World.Create(64);
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(30f, 0.5f, 30f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, Filter.Default);
        return world;
    }

    static Pose Upright => new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);

    static void Door(Stop stop)
    {
        var world = Room();
        try
        {
            float swing = 1.2f;
            var hingeAt = new V3(0f, 1.05f, 0f);
            int panel = world.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 1f, 0.05f), Q.Identity);
            int door = world.AddDynamic(panel, new Pose(Q.Identity, hingeAt), 10f, Filter.Default);
            world.AddJoint(Joint.Hinge(door, Upright, Joint.World, new Pose(Upright.rot, hingeAt), -swing, swing));
            world.MotionRef(door).Angular = new V3(0f, 12f, 0f);
            float widest = 0f;
            float drift = 0f;
            for (int t = 0; t < 180; t++)
            {
                world.Step();
                var q = world.Bodies[door].Pose.rot;
                widest = MathF.Max(widest, MathF.Abs(2f * M.Atan2(q.y, q.w)));
                drift = MathF.Max(drift, M.Distance(world.Bodies[door].Pose.pos, hingeAt));
            }

            stop.Line($"door kicked open at 12 rad/s: swung to {widest * 180f / M.Pi:0} degrees against a {swing * 180f / M.Pi:0} degree limit, hinge moved {drift * 1000f:0.0} mm");
            stop.Check(widest < swing + 0.05f && widest > swing - 0.1f && drift < 0.01f, "the hinge limit stops the door and the hinge stays put");
        }
        finally
        {
            world.Dispose();
        }
    }

    static void MotorAndRope(Stop stop)
    {
        var world = World.Create(16);
        try
        {
            int plank = world.Shapes.AddBox(V3.Zero, new V3(1.5f, 0.1f, 0.1f), Q.Identity);
            var pivot = new V3(0f, 3f, 0f);
            int arm = world.AddDynamic(plank, new Pose(Q.Identity, pivot), 4f, Filter.Default);
            var hinge = Joint.Hinge(arm, Upright, Joint.World, new Pose(Upright.rot, pivot));
            hinge.EnableMotor = 1;
            hinge.MotorSpeed = 2f;
            hinge.MaxMotorTorque = 200f;
            world.AddJoint(hinge);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.2f);
            int bob = world.AddDynamic(ball, new Pose(Q.Identity, new V3(6.5f, 3.5f, 0f)), 1f, Filter.Default);
            var anchor = new V3(6f, 5f, 0f);
            world.AddJoint(Joint.Rope(bob, V3.Zero, Joint.World, anchor, 2f));
            float longest = 0f;
            for (int t = 0; t < 240; t++)
            {
                world.Step();
                longest = MathF.Max(longest, M.Distance(world.Bodies[bob].Pose.pos, anchor));
            }

            float spin = MathF.Abs(world.Motions[arm].Angular.y);
            stop.Line($"hinge motor set to 2 rad/s turns its arm at {spin:0.00} rad/s; a 2 m rope swinging its weight stretched to {longest:0.000} m at most");
            stop.Check(MathF.Abs(spin - 2f) < 0.05f, "the motor holds its target speed");
            stop.Check(longest < 2.02f, "the rope never stretches past its length");
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Elevator(Stop stop)
    {
        var world = Room();
        try
        {
            var at = new V3(0f, 0.2f, 0f);
            int deck = world.Shapes.AddBox(V3.Zero, new V3(1f, 0.1f, 1f), Q.Identity);
            int lift = world.AddDynamic(deck, new Pose(Q.Identity, at), 50f, Filter.Default);
            var rail = new Pose(M.AxisAngle(V3.Forward, -M.HalfPi), V3.Zero);
            var slide = Joint.Prismatic(lift, rail, Joint.World, new Pose(rail.rot, at), 0f, 3f);
            slide.EnableMotor = 1;
            slide.MotorSpeed = 1f;
            slide.MaxMotorTorque = 5000f;
            world.AddJoint(slide);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.3f), Q.Identity);
            int crate = world.AddDynamic(box, new Pose(Q.Identity, at + new V3(0f, 0.41f, 0f)), 5f, Filter.Default);
            for (int t = 0; t < 300; t++) world.Step();
            var top = world.Bodies[lift].Pose.pos;
            float riding = world.Bodies[crate].Pose.pos.y - top.y;
            stop.Line($"prismatic elevator with a motor: rose {top.y - at.y:0.00} m to its 3 m stop, sideways drift {MathF.Abs(top.x) + MathF.Abs(top.z):0.000} m, the crate on it {riding:0.00} m above the deck");
            stop.Check(MathF.Abs(top.y - at.y - 3f) < 0.05f && MathF.Abs(top.x) + MathF.Abs(top.z) < 0.01f && MathF.Abs(riding - 0.4f) < 0.05f, "the elevator rises to its limit along its rail, carrying the crate");
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Weld(Stop stop)
    {
        var world = World.Create(16);
        try
        {
            int board = world.Shapes.AddBox(V3.Zero, new V3(0.6f, 0.4f, 0.05f), Q.Identity);
            var at = new Pose(Q.Identity, new V3(0f, 3f, 0f));
            int sign = world.AddDynamic(board, at, 5f, Filter.Default);
            var weld = Joint.Fixed(sign, Pose.Identity, Joint.World, at);
            weld.BreakImpulse = 10f;
            int joint = world.AddJoint(weld);
            for (int t = 0; t < 60; t++) world.Step();
            bool held = world.Joints[joint].Broken == 0 && M.Distance(world.Bodies[sign].Pose.pos, at.pos) < 0.01f;
            world.AddPush(new Push { Body = sign, VelocityChange = new V3(0f, 0f, 8f) });
            for (int t = 0; t < 30; t++) world.Step();
            bool broke = world.Joints[joint].Broken != 0;
            stop.Line($"weld with a 10 N·s break limit: {(held ? "held a 5 kg sign for a second" : "dropped the sign")}, then {(broke ? "snapped" : "survived")} when the sign was hit");
            stop.Check(held && broke, "a breakable joint holds its load and snaps on a hard hit");
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Ragdoll(Stop stop)
    {
        var world = Room();
        try
        {
            Scenes.Sleepy(ref world);
            int tread = world.Shapes.AddBox(V3.Zero, new V3(0.2f, 0.1f, 1.5f), Q.Identity);
            for (int i = 0; i < 8; i++)
            {
                float h = 0.1f + (8 - i) * 0.2f;
                int step = world.Shapes.AddBox(V3.Zero, new V3(0.2f, h * 0.5f, 1.5f), Q.Identity);
                world.AddStatic(step, new Pose(Q.Identity, new V3(0.4f * i, h * 0.5f, 0f)), Filter.Default);
            }

            Span<RagdollBone> bones = stackalloc RagdollBone[Py.Ragdoll.HumanoidBones];
            Span<int> shapes = stackalloc int[Py.Ragdoll.HumanoidBones];
            Span<int> bodies = stackalloc int[Py.Ragdoll.HumanoidBones];
            Span<int> joints = stackalloc int[Py.Ragdoll.HumanoidBones];
            Span<Pose> pose = stackalloc Pose[Py.Ragdoll.HumanoidBones];
            Py.Ragdoll.Humanoid(1.8f, 70f, bones);
            Py.Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
            var start = new V3(0f, 2.8f, 0f);
            Py.Ragdoll.BindPose(bones, new Pose(Q.Identity, start), pose);
            Py.Ragdoll.Create(ref world, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
            world.MotionRef(bodies[Py.Ragdoll.Chest]).Linear = new V3(3f, 0f, 0f);
            float stretch = 0f;
            for (int t = 0; t < 360; t++)
            {
                world.Step();
                for (int j = 0; j < joints.Length; j++)
                {
                    if (joints[j] < 0) continue;
                    var joint = world.Joints[joints[j]];
                    var a = world.Bodies[joint.BodyA].Pose.Apply(joint.FrameA.pos);
                    var b = world.Bodies[joint.BodyB].Pose.Apply(joint.FrameB.pos);
                    stretch = MathF.Max(stretch, M.Distance(a, b));
                }
            }

            var pelvis = world.Bodies[bodies[Py.Ragdoll.Pelvis]].Pose.pos;
            stop.Line($"12-bone ragdoll pushed down 8 stairs: pelvis travelled {pelvis.x - start.x:0.0} m forward and {start.y - pelvis.y:0.0} m down, joints stretched {stretch * 1000f:0} mm at worst");
            stop.Check(pelvis.x - start.x > 1f && start.y - pelvis.y > 1f && stretch < 0.05f, "the ragdoll tumbles down the stairs and stays in one piece");
        }
        finally
        {
            world.Dispose();
        }
    }
}
