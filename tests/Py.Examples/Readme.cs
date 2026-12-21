using Py;
using Py.Character;

namespace Py.Examples;

public static class Readme
{
    public static float DropABall()
    {
        var world = World.Create();
        try
        {
            int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            world.AddStatic(floor, Pose.Identity, Filter.Default);

            int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int ball = world.AddDynamic(sphere, new Pose(Q.Identity, new V3(0f, 3f, 0f)), 1f, Filter.Default);

            for (int tick = 0; tick < 120; tick++) world.Step();

            return world.Bodies[ball].Pose.pos.y;
        }
        finally
        {
            world.Dispose();
        }
    }

    public static (bool Hit, float Height, int Body) RayDown()
    {
        var world = World.Create();
        try
        {
            int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            int ground = world.AddStatic(floor, Pose.Identity, Filter.Default);
            world.UpdateBroadphase();

            var ray = new RayInput(new V3(2f, 10f, 2f), new V3(2f, -10f, 2f), Filter.Default);
            bool hit = world.CastRay(ray, out RayHit closest);

            return (hit && closest.Body == ground, closest.Position.y, closest.Body);
        }
        finally
        {
            world.Dispose();
        }
    }

    public static (V3 Feet, bool Grounded) WalkIntoAWall(int ticks)
    {
        var world = World.Create();
        var characters = CharacterSystem.Create();
        var scratch = CharacterContext.Create();
        var inputs = new Buf<BasicInput>(1);
        try
        {
            int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            world.AddStatic(floor, Pose.Identity, Filter.Default);
            int slab = world.Shapes.AddBox(V3.Zero, new V3(20f, 2f, 0.5f), Q.Identity);
            world.AddStatic(slab, new Pose(Q.Identity, new V3(0f, 2f, 3f)), Filter.Default);

            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            var spawn = new Pose(Q.Identity, new V3(0f, 0.01f, 0f));
            int hero = characters.Add(ref world, capsule, spawn, Filter.Default, CharacterProperties.Default);
            inputs.Add(default);
            var rules = BasicRules.Create(inputs);
            world.UpdateBroadphase();

            for (int tick = 0; tick < ticks; tick++)
            {
                inputs[hero] = new BasicInput { Move = M.Normalize(new V3(1f, 0f, 1f)), Jump = false };
                characters.Tick(ref world, ref rules, ref scratch, world.FixedDelta);
                world.Step();
            }

            var state = characters.States[hero];
            return (state.Pose.pos, state.IsGrounded);
        }
        finally
        {
            inputs.Dispose();
            scratch.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }
}
