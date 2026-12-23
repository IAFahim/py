using System;

namespace Py.Tour;

public static class Gameplay
{
    public static void Run(Stop stop)
    {
        BlastAndPlanet(stop);
        Water(stop);
        Projectile(stop);
        Bullets(stop);
        Wall(stop);
        Rope(stop);
    }

    static void BlastAndPlanet(Stop stop)
    {
        var world = World.Create(64);
        var volumes = VolumeSet.Create();
        try
        {
            world.Gravity = V3.Zero;
            volumes.Gravity.Add(new GravityZone { Kind = GravityKind.Point, Center = new V3(0f, 0f, -100f), Strength = 9.81f, Radius = 60f, InnerRadius = 10f, Falloff = Falloff.InverseSquare, Filter = Filter.Default });
            int ball = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int near = world.AddDynamic(ball, new Pose(Q.Identity, new V3(2f, 0f, 0f)), 1f, Filter.Default);
            int far = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, 5f)), 1f, Filter.Default);
            int moon = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, -130f)), 1f, Filter.Default);
            volumes.Explode(ref world, new Explosion { Center = V3.Zero, Radius = 7f, Impulse = 10f, Up = V3.Up, UpwardBias = 0.2f, Falloff = Falloff.Linear, Filter = Filter.Default });
            for (int t = 0; t < 60; t++)
            {
                volumes.Apply(ref world);
                world.Step();
            }

            float a = M.Length(world.Motions[near].Linear), b = M.Length(world.Motions[far].Linear);
            float fall = world.Bodies[moon].Pose.pos.z + 130f;
            stop.Line($"explosion: a crate 2 m from the blast flies off at {a:0.0} m/s, one 5 m away at {b:0.0} m/s; a rock 30 m from a planet's centre fell {fall:0.00} m toward it in a second, as a ninth of surface gravity should give");
            stop.Check(a > b && b > 0f && MathF.Abs(fall - 0.545f) < 0.1f, "the blast falls off with distance and the planet's gravity falls off with the square of distance");
        }
        finally
        {
            volumes.Dispose();
            world.Dispose();
        }
    }

    static void Water(Stop stop)
    {
        var world = World.Create(64);
        var volumes = VolumeSet.Create();
        try
        {
            volumes.Water.Add(new WaterVolume { Region = new Aabb(new V3(-50f, -20f, -50f), new V3(50f, 2f, 50f)), Up = V3.Up, Surface = 0f, Density = 1000f, LinearDrag = 8f, AngularDrag = 8f, Filter = Filter.Default });
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int raft = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 1f, 0f)), 500f, Filter.Default);
            int anvil = world.AddDynamic(box, new Pose(Q.Identity, new V3(3f, 1f, 0f)), 3000f, Filter.Default);
            for (int t = 0; t < 300; t++)
            {
                volumes.Apply(ref world);
                world.Step();
            }

            float depth = 0.5f - world.Bodies[raft].Pose.pos.y;
            stop.Line($"water: a 1 m cube at half the density of water floats with {depth:0.00} m below the surface; one at three times the density is at y = {world.Bodies[anvil].Pose.pos.y:0.0} m and sinking");
            stop.Check(MathF.Abs(depth - 0.5f) < 0.05f && world.Bodies[anvil].Pose.pos.y < -2f, "buoyancy floats the light cube half under and sinks the heavy one");
        }
        finally
        {
            volumes.Dispose();
            world.Dispose();
        }
    }

    static void Projectile(Stop stop)
    {
        var world = World.Create(16);
        var shots = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(16);
        try
        {
            int slab = world.Shapes.AddBox(V3.Zero, new V3(0.5f, 3f, 3f), Q.Identity);
            int wall = world.AddStatic(slab, new Pose(Q.Identity, new V3(20f, 2f, 0f)), Filter.Default);
            world.UpdateBroadphase();
            var desc = new ProjectileDesc(new V3(0f, 1.5f, 0f), new V3(80f, 2f, 0f), Filter.Default, -1, 120);
            desc.QuadraticDrag = 0.001f;
            desc.Mass = 0.01f;
            shots.Spawn(desc);
            int hitBody = -1, tick = -1;
            for (int t = 0; t < 60 && hitBody < 0; t++)
            {
                shots.Step(world, Scenes.Dt, ref hits);
                for (int i = 0; i < hits.Length; i++)
                {
                    hitBody = hits[i].Body;
                    tick = t;
                }

                world.Step();
            }

            stop.Line($"projectile with drag fired at 80 m/s: hit the wall 19.5 m away on tick {tick}, {(shots.Count == 0 ? "and was removed" : "and is still flying")}");
            stop.Check(hitBody == wall && shots.Count == 0, "the swept projectile reports its hit and retires");
        }
        finally
        {
            hits.Dispose();
            shots.Dispose();
            world.Dispose();
        }
    }

    static float Bullet(bool bullet)
    {
        var world = World.Create(16);
        try
        {
            world.Gravity = V3.Zero;
            int plate = world.Shapes.AddBox(V3.Zero, new V3(0.005f, 3f, 3f), Q.Identity);
            world.AddStatic(plate, new Pose(Q.Identity, new V3(2.6f, 0f, 0f)), Filter.Default);
            int thin = world.Shapes.AddBox(V3.Zero, new V3(0.15f, 0.01f, 0.06f), Q.Identity);
            var aim = new Pose(M.Normalize(M.EulerXyz(new V3(0.3f, 0.2f, 0.4f))), new V3(0f, 0.2f, 0.1f));
            int round = world.AddDynamic(thin, aim, 0.2f, Filter.Default);
            world.MotionRef(round).Linear = new V3(300f, 0f, 0f);
            world.MotionRef(round).Angular = new V3(37f, 61f, 43f);
            world.SetBullet(round, bullet);
            for (int t = 0; t < 30; t++) world.Step();
            return world.Bodies[round].Pose.pos.x;
        }
        finally
        {
            world.Dispose();
        }
    }

    static void Bullets(Stop stop)
    {
        float plain = Bullet(false), bullet = Bullet(true);
        stop.Line($"a thin 30 cm shard spinning at 300 m/s toward a 1 cm plate 2.6 m away: as a normal body it tunnels through to x = {plain:0.0} m, as a bullet body it bounces back to x = {bullet:0.0} m");
        stop.Check(bullet < 2.6f, "continuous collision stops a bullet body at a plate thinner than one step of its motion");
    }

    static void Wall(Stop stop)
    {
        var world = World.Create(256);
        var store = Destructibles.Create();
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            var half = new V3(2f, 1.5f, 0.25f);
            var fracture = Fracture.Bricks(ref world.Shapes, half, 4, 3, 1, 600f);
            int wall = store.Add(ref world, fracture, new Pose(Q.Identity, new V3(0f, half.y, 0f)), DestructibleDesc.Default(300f));
            fracture.Dispose();
            int ball = world.Shapes.AddSphere(V3.Zero, 0.4f);
            int boulder = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0.3f, 1.2f, -4f)), 150f, Filter.Default);
            world.MotionRef(boulder).Linear = new V3(0f, 0f, 15f);
            int breaks = 0;
            for (int t = 0; t < 90; t++)
            {
                world.Step();
                store.Update(ref world);
                breaks += store.Breaks.Length;
            }

            stop.Line($"breakable wall: one rigid body until a 150 kg boulder hits it at 15 m/s, then {store[wall].PieceCount} loose bricks");
            stop.Check(breaks > 0 && store[wall].PieceCount > 1, "the wall breaks into separate bricks on impact");
        }
        finally
        {
            store.Dispose();
            world.Dispose();
        }
    }

    static void Rope(Stop stop)
    {
        var world = World.Create(16);
        var cloth = Cloth.Create();
        try
        {
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int crate = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 7.75f, 0f)), 2f, Filter.Default);
            world.UpdateBroadphase();
            ClothRange rope = cloth.Rope(new V3(0f, 10f, 0f), new V3(0f, 8f, 0f), 8, 0.4f, 0f);
            cloth.Pin(rope.First, new V3(0f, 10f, 0f));
            cloth.Attach(rope.Last, crate, new V3(0f, 0.25f, 0f));
            for (int t = 0; t < 240; t++)
            {
                Cloth.Step(ref cloth, world, world.FixedDelta, 8);
                cloth.ApplyPushes(ref world);
                world.Step();
            }

            float y = world.Bodies[crate].Pose.pos.y;
            stop.Line($"particle rope (the cloth solver) pinned at 10 m holds a 2 kg crate at y = {y:0.00} m, coupled both ways");
            stop.Check(y > 7f && y < 8f, "the rope carries the crate's weight instead of letting it fall");
        }
        finally
        {
            cloth.Dispose();
            world.Dispose();
        }
    }
}
