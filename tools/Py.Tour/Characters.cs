using System;
using System.Diagnostics;
using Py.Character;

namespace Py.Tour;

public static unsafe class Characters
{
    public static void Run(Stop stop, bool quick)
    {
        int count = quick ? 100 : 1000;
        int ticks = quick ? 180 : 240;
        int perRow = 50;
        var world = World.Create(count + 64);
        var characters = CharacterSystem.Create();
        var ctx = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(count);
        try
        {
            world.FixedDelta = Scenes.Dt;
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(200f, 0.5f, 200f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            int ledge = world.Shapes.AddBox(V3.Zero, new V3(60f, 0.15f, 60f), Q.Identity);
            world.AddStatic(ledge, new Pose(Q.Identity, new V3(64f, 0.15f, 72f)), Filter.Default);
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.4f), Q.Identity);
            int crate = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.4f, 3f)), 20f, Filter.Default);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.4f, 0f), new V3(0f, 1.4f, 0f), 0.4f);
            for (int i = 0; i < count; i++)
            {
                var at = new V3((i % perRow) * 2f, 0.01f, (i / perRow) * -2.5f);
                characters.Add(ref world, capsule, new Pose(Q.Identity, at), Filter.Default, CharacterProperties.Default);
                inputs.Add(default);
            }

            var rules = BasicRules.Create(inputs);
            rules.Base.StepAndSlope.StepHandling = true;
            rules.Base.StepAndSlope.MaxStepHeight = 0.35f;
            world.UpdateBroadphase();
            var times = new double[ticks];
            float peak = 0f;
            for (int t = 0; t < ticks; t++)
            {
                for (int i = 0; i < count; i++) rules.Inputs.Ptr[i] = new BasicInput { Move = V3.Forward, Jump = t == 20 && i % 2 == 1 };
                long t0 = Stopwatch.GetTimestamp();
                characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
                world.Step();
                times[t] = Tour.ElapsedMs(t0);
                peak = MathF.Max(peak, characters.States[1].Pose.pos.y);
            }

            int grounded = 0, moved = 0;
            float least = float.MaxValue;
            for (int i = 0; i < count; i++)
            {
                var s = characters.States[i];
                if (s.IsGrounded) grounded++;
                float forward = s.Pose.pos.z - (i / perRow) * -2.5f;
                least = MathF.Min(least, forward);
                if (forward > 5f) moved++;
            }

            int onLedge = 0;
            for (int i = 2; i < Math.Min(count, perRow); i++) if (characters.States[i].Pose.pos.y > 0.25f) onLedge++;
            var warm = new double[ticks - 30];
            Array.Copy(times, 30, warm, 0, warm.Length);
            stop.Line($"{count:N0} capsule characters, collide-and-slide on one thread: {Tour.Ms(Tour.Median(warm, warm.Length))} per frame for all of them");
            stop.Line($"after {ticks / 60.0:0} s: {moved:N0} walked forward (the slowest {least:0.0} m), {grounded:N0} are grounded, {onLedge} of the {Math.Min(count, perRow) - 2} front-row characters facing a 30 cm ledge stepped up onto it");
            stop.Line($"half of them jumped on tick 20 (peak {peak:0.00} m); the first one shoved a 20 kg crate {world.Bodies[crate].Pose.pos.z - 3f:0.0} m ahead of it");
            stop.Check(moved == count && grounded == count, "every character walked forward and ended on the ground");
            stop.Check(onLedge == Math.Min(count, perRow) - 2, "the front row climbed the 30 cm step");
            stop.Check(peak > 1f, "jumping characters left the ground");
            stop.Check(world.Bodies[crate].Pose.pos.z - 3f > 1f, "a character pushes a dynamic crate out of its way");
        }
        finally
        {
            inputs.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }
}
