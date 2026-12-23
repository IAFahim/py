namespace Py.Tour;

public static class Scenes
{
    public const float Dt = 1f / 60f;

    public static World Pile(int count, int side)
    {
        var world = World.Create(count + 16);
        world.FixedDelta = Dt;
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, Filter.Default);
        int crate = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
        int layer = side * side;
        for (int i = 0; i < count; i++)
        {
            int x = i % side;
            int z = i / side % side;
            int y = i / layer;
            var at = new V3((x - side * 0.5f) * 1.3f + (y & 1) * 0.6f, 0.9f + y * 1.8f, (z - side * 0.5f) * 1.3f + (y & 2) * 0.3f);
            var tilt = M.AxisAngle(M.Normalize(new V3(1f, i % 5, 2f - i % 3)), 0.35f * (i % 9));
            world.AddDynamic(crate, new Pose(tilt, at), 1f + (i % 3), Filter.Default);
        }

        world.UpdateBroadphase();
        return world;
    }

    public static void Shove(ref World world, long tick)
    {
        if (tick % 20 != 0) return;
        int bodies = world.Bodies.Length - 1;
        int body = 1 + (int)(tick * 7919 % bodies);
        world.AddPush(new Push { Body = body, VelocityChange = new V3(2f, 5f, 1f) });
    }

    public static void Sleepy(ref World world)
    {
        world.Solver.PersistentContacts = true;
        world.Solver.SleepVelocity = 0.05f;
        world.Solver.SleepTime = 0.5f;
    }
}
