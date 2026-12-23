using Py;
using Py.Character;

namespace Py.Examples;

public static unsafe class Platforming
{
    public const float Dt = 1f / 60f;

    public static (float Forward, float Peak, bool Grounded) Run(int ticks, bool backend = false)
    {
        var world = World.Create();
        var characters = CharacterSystem.Create();
        var ctx = CharacterContext.Create();
        var platformer = PlatformerSystem.Create();
        var volumes = VolumeSet.Create();
        var pads = new Buf<JumpPad>(1);
        var anchors = new Buf<V3>(1);
        try
        {
            int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(100f, 0.5f, 100f), Q.Identity);
            world.AddStatic(floor, Pose.Identity, Filter.Default);
            int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
            var spawn = new Pose(Q.Identity, new V3(0f, 0.01f, 0f));
            int hero = characters.Add(ref world, capsule, spawn, Filter.Default, CharacterProperties.Default);
            platformer.Add(V3.Up);
            world.UpdateBroadphase();
            var env = PlatformerEnv.From(volumes, pads, anchors);
            float peak = 0f;
            for (int t = 0; t < ticks; t++)
            {
                ref var input = ref platformer.Inputs[hero];
                input.Move = V3.Forward;
                input.Buttons = t == 30 ? PlatformerButtons.Jump : PlatformerButtons.None;
                if (backend) TickOnBackend(ref world, ref characters, ref ctx, platformer, env);
                else platformer.Tick(ref world, ref characters, ref ctx, env, Dt);
                world.Step();
                peak = MathF.Max(peak, characters.States[hero].Pose.pos.y);
            }

            ref var hero0 = ref characters.States[hero];
            return (hero0.Pose.pos.z, peak, hero0.IsGrounded);
        }
        finally
        {
            anchors.Dispose();
            pads.Dispose();
            volumes.Dispose();
            platformer.Dispose();
            ctx.Dispose();
            characters.Dispose();
            world.Dispose();
        }
    }

    public static void TickOnBackend(ref World world, ref CharacterSystem characters, ref CharacterContext ctx, in PlatformerSystem platformer, in PlatformerEnv env)
    {
        fixed (World* w = &world)
        fixed (CharacterSystem* system = &characters)
        {
            var queries = new QueriesCharacterWorld<WorldBodyQueries>(new WorldBodyQueries(w), system);
            var writer = new WorldBodyWriter(w);
            platformer.Tick(ref queries, ref writer, ref characters, ref ctx, env, world.Materials, Dt);
        }
    }
}

public static class Ragdolls
{
    public static (float PelvisStart, float PelvisEnd, float Lowest) Drop(int ticks)
    {
        var world = World.Create();
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
            Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> bodies = stackalloc int[Ragdoll.HumanoidBones];
            Span<int> joints = stackalloc int[Ragdoll.HumanoidBones];
            Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
            Ragdoll.Humanoid(1.8f, 70f, bones);
            Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
            Ragdoll.BindPose(bones, new Pose(Q.Identity, new V3(0f, 1f, 0f)), pose);
            Ragdoll.Create(ref world, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
            world.MotionRef(bodies[Ragdoll.Chest]).Linear = new V3(0f, 0f, 3f);
            float start = world.Bodies[bodies[Ragdoll.Pelvis]].Pose.pos.y;
            for (int t = 0; t < ticks; t++) world.Step();
            Ragdoll.GetPoses(world, bodies, pose);
            float lowest = float.MaxValue;
            for (int i = 0; i < pose.Length; i++) lowest = MathF.Min(lowest, pose[i].pos.y);
            return (start, pose[Ragdoll.Pelvis].pos.y, lowest);
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class Volumes
{
    public static float FloatingDepth(int ticks)
    {
        var world = World.Create(64);
        var volumes = VolumeSet.Create();
        try
        {
            volumes.Water.Add(new WaterVolume
            {
                Region = new Aabb(new V3(-50f, -20f, -50f), new V3(50f, 2f, 50f)),
                Up = V3.Up,
                Surface = 0f,
                Density = 1000f,
                LinearDrag = 8f,
                AngularDrag = 8f,
                Filter = Filter.Default,
            });
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.5f), Q.Identity);
            int raft = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 0.4f, 0f)), 500f, Filter.Default);
            for (int t = 0; t < ticks; t++)
            {
                volumes.Apply(ref world);
                world.Step();
            }

            return 0.5f - world.Bodies[raft].Pose.pos.y;
        }
        finally
        {
            volumes.Dispose();
            world.Dispose();
        }
    }

    public static (V3 Kick, float PlanetFall) BlastAndPlanet()
    {
        var world = World.Create(64);
        var volumes = VolumeSet.Create();
        try
        {
            world.Gravity = V3.Zero;
            volumes.Gravity.Add(new GravityZone
            {
                Kind = GravityKind.Point,
                Center = new V3(0f, 0f, -100f),
                Strength = 9.81f,
                Radius = 60f,
                InnerRadius = 10f,
                Falloff = Falloff.InverseSquare,
                Filter = Filter.Default,
            });
            int ball = world.Shapes.AddSphere(V3.Zero, 0.5f);
            int crate = world.AddDynamic(ball, new Pose(Q.Identity, new V3(2f, 0f, 0f)), 1f, Filter.Default);
            int moon = world.AddDynamic(ball, new Pose(Q.Identity, new V3(0f, 0f, -130f)), 1f, Filter.Default);
            var blast = new Explosion { Center = V3.Zero, Radius = 7f, Impulse = 10f, Up = V3.Up, UpwardBias = 0.2f, Falloff = Falloff.Linear, Filter = Filter.Default };
            volumes.Explode(ref world, blast);
            for (int t = 0; t < 60; t++)
            {
                volumes.Apply(ref world);
                world.Step();
            }

            return (world.Motions[crate].Linear, world.Bodies[moon].Pose.pos.z + 130f);
        }
        finally
        {
            volumes.Dispose();
            world.Dispose();
        }
    }
}

public static class Shooting
{
    public const uint WallLayer = 1u;
    public const uint ShotLayer = 4u;

    public static (int HitBody, int Wall, int Alive) Projectile()
    {
        var world = World.Create();
        var shots = Projectiles.Create();
        var hits = new Buf<ProjectileHit>(64);
        try
        {
            int slab = world.Shapes.AddBox(V3.Zero, new V3(0.5f, 3f, 3f), Q.Identity);
            int wall = world.AddStatic(slab, new Pose(Q.Identity, new V3(20f, 2f, 0f)), new Filter(WallLayer, ~0u));
            world.UpdateBroadphase();
            var desc = new ProjectileDesc(new V3(0f, 1.5f, 0f), new V3(80f, 2f, 0f), new Filter(ShotLayer, ~0u), -1, 120);
            desc.QuadraticDrag = 0.001f;
            desc.Mass = 0.01f;
            shots.Spawn(desc);
            int hitBody = -1;
            for (int t = 0; t < 60 && hitBody < 0; t++)
            {
                shots.Step(world, DeterministicLoop.Dt, ref hits);
                for (int i = 0; i < hits.Length; i++) hitBody = hits[i].Body;
                Projectiles.ApplyImpacts(ref world, hits, 1f);
                world.Step();
            }

            return (hitBody, wall, shots.Count);
        }
        finally
        {
            hits.Dispose();
            shots.Dispose();
            world.Dispose();
        }
    }

    public static float Bullet(bool bullet)
    {
        var world = World.Create();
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
}

public static class Destruction
{
    public static (int Breaks, int Pieces) BreakWall()
    {
        var world = World.Create(256);
        var store = Destructibles.Create();
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(60f, 0.5f, 60f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            var half = new V3(2f, 1.5f, 0.25f);
            var fracture = Fracture.Bricks(ref world.Shapes, half, 4, 3, 1, 600f);
            var desc = DestructibleDesc.Default(300f);
            int wall = store.Add(ref world, fracture, new Pose(Q.Identity, new V3(0f, half.y, 0f)), desc);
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

            return (breaks, store[wall].PieceCount);
        }
        finally
        {
            store.Dispose();
            world.Dispose();
        }
    }
}

public static class RopesAndCloth
{
    public static (float BoxHeight, int Pushes) HangCrate(int ticks)
    {
        var world = World.Create();
        var cloth = Cloth.Create();
        try
        {
            int box = world.Shapes.AddBox(V3.Zero, new V3(0.25f), Q.Identity);
            int crate = world.AddDynamic(box, new Pose(Q.Identity, new V3(0f, 7.75f, 0f)), 2f, Filter.Default);
            world.UpdateBroadphase();
            ClothRange rope = cloth.Rope(new V3(0f, 10f, 0f), new V3(0f, 8f, 0f), 8, 0.4f, 0f);
            cloth.Pin(rope.First, new V3(0f, 10f, 0f));
            cloth.Attach(rope.Last, crate, new V3(0f, 0.25f, 0f));
            for (int t = 0; t < ticks; t++)
            {
                Cloth.Step(ref cloth, world, world.FixedDelta, 8);
                cloth.ApplyPushes(ref world);
                world.Step();
            }

            return (world.Bodies[crate].Pose.pos.y, cloth.Pushes.Length);
        }
        finally
        {
            cloth.Dispose();
            world.Dispose();
        }
    }
}

public static class MeshBodies
{
    public static float DropCube(int ticks)
    {
        var world = World.Create();
        try
        {
            int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(20f, 0.5f, 20f), Q.Identity);
            world.AddStatic(ground, Pose.Identity, Filter.Default);
            Span<V3> corners = stackalloc V3[8];
            for (int i = 0; i < 8; i++) corners[i] = new V3((i & 1) != 0 ? 0.5f : -0.5f, (i & 2) != 0 ? 0.5f : -0.5f, (i & 4) != 0 ? 0.5f : -0.5f);
            ReadOnlySpan<int> faces = stackalloc int[] { 1, 3, 7, 1, 7, 5, 0, 6, 2, 0, 4, 6, 2, 6, 7, 2, 7, 3, 0, 1, 5, 0, 5, 4, 4, 5, 7, 4, 7, 6, 0, 2, 3, 0, 3, 1 };
            int mesh = world.Shapes.AddClosedMesh(corners, faces);
            int cube = world.AddDynamic(mesh, new Pose(Q.Identity, new V3(0f, 1.5f, 0f)), 1f, Filter.Default);
            for (int t = 0; t < ticks; t++) world.Step();
            return world.Bodies[cube].Pose.pos.y;
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class Joints
{
    public static (float Spin, float RopeLength) MotorAndRope(int ticks)
    {
        var world = World.Create();
        try
        {
            int plank = world.Shapes.AddBox(V3.Zero, new V3(1.5f, 0.1f, 0.1f), Q.Identity);
            var pivot = new V3(0f, 3f, 0f);
            int arm = world.AddDynamic(plank, new Pose(Q.Identity, pivot), 4f, Filter.Default);
            var axisUp = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
            var hinge = Joint.Hinge(arm, axisUp, Joint.World, new Pose(axisUp.rot, pivot));
            hinge.EnableMotor = 1;
            hinge.MotorSpeed = 2f;
            hinge.MaxMotorTorque = 200f;
            world.AddJoint(hinge);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.2f);
            int bob = world.AddDynamic(ball, new Pose(Q.Identity, new V3(6.5f, 3.5f, 0f)), 1f, Filter.Default);
            world.AddJoint(Joint.Rope(bob, V3.Zero, Joint.World, new V3(6f, 5f, 0f), 2f));
            for (int t = 0; t < ticks; t++) world.Step();
            return (world.Motions[arm].Angular.y, M.Distance(world.Bodies[bob].Pose.pos, new V3(6f, 5f, 0f)));
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class Triggers
{
    public const uint Player = 1u;
    public const uint Debris = 2u;
    public const uint Zone = 4u;

    public static (int Enter, int Leave, bool DebrisIgnoredPlayer) Run()
    {
        var world = World.Create();
        try
        {
            world.Gravity = V3.Zero;
            var sensor = Material.Default;
            sensor.Response = CollisionResponse.RaiseTriggerEvents;
            ushort sensorMaterial = world.AddMaterial(sensor);
            int cube = world.Shapes.AddBox(V3.Zero, new V3(1f), Q.Identity);
            int zone = world.AddStatic(cube, new Pose(Q.Identity, new V3(0f, 5f, 0f)), new Filter(Zone, Player), sensorMaterial);
            int ball = world.Shapes.AddSphere(V3.Zero, 0.25f);
            int player = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-3f, 5f, 0f)), 1f, new Filter(Player, ~Debris));
            world.BodyRef(player).Flags |= BodyFlags.ReportTriggers;
            world.MotionRef(player).Linear = new V3(3f, 0f, 0f);
            world.MotionRef(player).LinearDamping = 0f;
            int junk = world.AddDynamic(ball, new Pose(Q.Identity, new V3(-1f, 5f, 0f)), 1f, new Filter(Debris, ~Player));
            int enter = 0, leave = 0;
            for (int t = 0; t < 120; t++)
            {
                world.Step();
                for (int e = 0; e < world.Events.Length; e++)
                {
                    ContactEvent ev = world.Events[e];
                    if (ev.IsTrigger == 0 || ev.BodyA != zone) continue;
                    if (ev.Kind == ContactKind.Enter) enter++;
                    if (ev.Kind == ContactKind.Leave) leave++;
                }
            }

            return (enter, leave, world.Bodies[junk].Pose.pos.x == -1f);
        }
        finally
        {
            world.Dispose();
        }
    }
}

public static class SurfaceMaterials
{
    public static int AddTerrain(ref World world, out ushort rubberId)
    {
        var ice = Material.Default;
        ice.Friction = 0.05f;
        ushort iceId = world.AddMaterial(ice);
        rubberId = world.AddMaterial(Material.Default);

        V3[] vertices = { new V3(-8, 0, -8), new V3(-8, 0, 8), new V3(8, 0, -8), new V3(8, 0, 8) };
        int[] indices = { 0, 1, 2, 2, 1, 3 };
        ushort[] surfaces = { iceId, 0 };
        int mesh = world.Shapes.AddMesh(vertices, indices, surfaces);
        world.SetMaterialPair(rubberId, iceId, friction: 0.08f, restitution: 0.1f);
        return world.AddStatic(mesh, Pose.Identity, Filter.Default);
    }
}
