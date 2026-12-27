using System.Text.Json;
using Py.Character;
using Py.Vehicles;

namespace Py.Examples;

internal static class SmashYard
{
    internal static int AddWall(ref World world, ref Destructibles walls, V3 at)
    {
        var half = new V3(2f, 1.5f, 0.25f);
        var bricks = Fracture.Bricks(ref world.Shapes, half, 8, 6, 1, 2400f);
        var strength = DestructibleDesc.Default(300f);
        strength.Bonded = 1;
        strength.Anchored = 1;
        try
        {
            var center = at + V3.Up * half.y;
            return walls.Add(ref world, bricks, new Pose(Q.Identity, center), strength);
        }
        finally
        {
            bricks.Dispose();
        }
    }

    internal static void Bang(ref World world, ref VolumeSet volumes, ref Destructibles walls, V3 at)
    {
        var blast = new Explosion
        {
            Center = at, Radius = 4f, Impulse = 600f, Up = V3.Up, UpwardBias = 0.4f,
            Falloff = Falloff.Linear, Filter = Filter.Default,
        };
        walls.Explode(world, blast);
        walls.Update(ref world);
        volumes.Explode(ref world, blast);
    }

    internal static int Tick(ref World world, ref Destructibles walls)
    {
        world.Step();
        walls.Update(ref world);
        return walls.Breaks.Length;
    }
}

internal static class RaftRapids
{
    internal static void AddRiver(ref VolumeSet volumes, V3 current, V3 wind)
    {
        var valley = new Aabb(new V3(-20f, -10f, -10f), new V3(20f, 20f, 200f));
        volumes.Water.Add(new WaterVolume
        {
            Region = valley, Up = V3.Up, Surface = 0f, Density = 1000f,
            LinearDrag = 1f, AngularDrag = 2f, Current = current, Filter = Filter.Default,
        });
        volumes.Wind.Add(new WindVolume { Region = valley, Velocity = wind, Filter = Filter.Default });
    }

    internal static int AddRaft(ref World world, V3 at, Span<int> logs)
    {
        int log = world.Shapes.AddCylinder(V3.Zero, M.AxisAngle(V3.Right, M.HalfPi), 0.25f, 2f);
        var together = new Filter(~0u, ~0u, -1);
        for (int i = 0; i < logs.Length; i++)
        {
            var spot = at + new V3(0.5f * i, 0f, 0f);
            logs[i] = world.AddDynamic(log, new Pose(Q.Identity, spot), 300f, together);
            if (i == 0) continue;
            var edge = V3.Right * 0.25f;
            var glue = Joint.Fixed(logs[i - 1], new Pose(Q.Identity, edge), logs[i], new Pose(Q.Identity, -edge));
            glue.BreakImpulse = 4000f;
            world.AddJoint(glue);
        }

        return logs[logs.Length / 2];
    }

    internal static ClothRange AddSail(ref World world, ref Cloth cloth, int raft)
    {
        cloth.Drag = 20f;
        var deck = world.Bodies[raft].Pose;
        ClothRange sail = cloth.Sheet(deck.Apply(new V3(-1f, 1f, 0f)), V3.Right, V3.Up, 2f, 2f, 12, 12, 5f, 0f, 1e-4f);
        ReadOnlySpan<int> corners = stackalloc int[] { sail.At(0, 0), sail.At(11, 0), sail.At(0, 11), sail.At(11, 11) };
        foreach (int corner in corners) cloth.Attach(corner, raft, deck.InverseApply(cloth.Position(corner)));
        return sail;
    }

    internal static void Tick(ref World world, ref VolumeSet volumes, ref Cloth cloth)
    {
        volumes.Apply(ref world);
        Cloth.Step(ref cloth, world, volumes, world.FixedDelta, 8, V3.Zero, 1);
        cloth.ApplyPushes(ref world);
        world.Step();
    }
}

internal static class Cart
{
    internal static int AddCart(ref World world, V3 at, float wheelSpeed)
    {
        var together = new Filter(~0u, ~0u, -1);
        int plank = world.Shapes.AddBox(V3.Zero, new V3(0.8f, 0.1f, 1.5f), Q.Identity);
        int round = world.Shapes.AddCylinder(V3.Zero, M.AxisAngle(V3.Forward, M.HalfPi), 0.4f, 0.1f);
        int deck = world.AddDynamic(plank, new Pose(Q.Identity, at), 60f, together);
        for (int i = 0; i < 4; i++)
        {
            var axle = new V3(i % 2 == 0 ? -1.05f : 1.05f, -0.1f, i < 2 ? -1.1f : 1.1f);
            int wheel = world.AddDynamic(round, new Pose(Q.Identity, at + axle), 10f, together);
            var motor = Joint.Hinge(deck, new Pose(Q.Identity, axle), wheel, Pose.Identity);
            motor.EnableMotor = 1;
            motor.MotorSpeed = wheelSpeed;
            motor.MaxMotorTorque = 80f;
            world.AddJoint(motor);
        }

        return deck;
    }
}

internal static class StuntDummies
{
    internal static void Shoot(ref World world, Pose cannon, float speed, Span<int> bodies, Span<int> joints)
    {
        Span<RagdollBone> bones = stackalloc RagdollBone[Ragdoll.HumanoidBones];
        Span<int> shapes = stackalloc int[Ragdoll.HumanoidBones];
        Span<Pose> pose = stackalloc Pose[Ragdoll.HumanoidBones];
        Ragdoll.Humanoid(1.8f, 70f, bones);
        Ragdoll.AddShapes(ref world.Shapes, bones, shapes);
        Ragdoll.BindPose(bones, cannon, pose);
        Ragdoll.Create(ref world, bones, shapes, pose, new Filter(~0u, ~0u, -1), bodies, joints);
        foreach (int body in bodies) world.MotionRef(body).Linear = cannon.Rotate(V3.Up) * speed;
    }

    internal static ClothRange AddNet(ref Cloth cloth, V3 corner, float width)
    {
        cloth.Flags = ClothFlags.Couple | ClothFlags.Swept;
        ClothRange net = cloth.Sheet(corner, V3.Right, V3.Forward, width, width, 40, 40, 80f, 0f, 1e-4f, 0.1f);
        for (int i = 0; i < 40; i++)
        {
            cloth.Pin(net.At(i, 0), cloth.Position(net.At(i, 0)));
            cloth.Pin(net.At(i, 39), cloth.Position(net.At(i, 39)));
            if (i == 0 || i == 39) continue;
            cloth.Pin(net.At(0, i), cloth.Position(net.At(0, i)));
            cloth.Pin(net.At(39, i), cloth.Position(net.At(39, i)));
        }

        return net;
    }

    internal static void Tick(ref World world, ref Cloth net)
    {
        Cloth.Step(ref net, world, world.FixedDelta, 16);
        net.ApplyPushes(ref world);
        world.Step();
    }

    internal static void SpinArm(ref World world, int arm, V3 hub, float turnsPerSecond)
    {
        float angle = 2f * M.Pi * turnsPerSecond * (world.Tick + 1) * world.FixedDelta;
        world.Follow(arm, new Pose(M.AxisAngle(V3.Up, angle), hub), world.FixedDelta);
    }
}

internal static class PipsIsland
{
    internal const byte Climbable = 1;

    internal static void AddVines(ref World world, V3 center, V3 halfSize)
    {
        var vines = Material.Default;
        vines.CustomTags = Climbable;
        int wall = world.Shapes.AddBox(V3.Zero, halfSize, Q.Identity);
        world.AddStatic(wall, new Pose(Q.Identity, center), Filter.Default, world.AddMaterial(vines));
    }

    internal static int AddPip(ref World world, ref CharacterSystem characters, ref PlatformerSystem moves, V3 at)
    {
        int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
        moves.Params.ClimbTag = Climbable;
        moves.Add(V3.Up);
        return characters.Add(ref world, capsule, new Pose(Q.Identity, at), Filter.Default, CharacterProperties.Default);
    }

    internal static void Tick(ref World world, ref CharacterSystem characters, ref CharacterContext ctx,
        ref PlatformerSystem moves, in VolumeSet volumes, in Buf<JumpPad> pads, in Buf<V3> ropes)
    {
        moves.Tick(ref world, ref characters, ref ctx, PlatformerEnv.From(volumes, pads, ropes), world.FixedDelta);
        world.Step();
    }

    internal static void AddMoon(ref World world, ref VolumeSet volumes, V3 center, float radius)
    {
        int rock = world.Shapes.AddSphere(V3.Zero, radius);
        world.AddStatic(rock, new Pose(Q.Identity, center), Filter.Default);
        volumes.Gravity.Add(new GravityZone
        {
            Kind = GravityKind.Point, Center = center, Radius = radius * 2.5f,
            Strength = 30f, Falloff = Falloff.Constant, Filter = Filter.Default,
        });
    }
}

internal static class TimeLab
{
    internal static void Freeze(ref World world, int body, int ticks) =>
        world.AddSpan(new ModeSpan { Body = body, StartTick = world.Tick, EndTick = world.Tick + ticks, SetMode = Modes.Frozen });

    internal static void LetGo(ref World world, int body, V3 savedHits) =>
        world.AddPush(new Push { Body = body, Impulse = savedHits });

    internal static void Ghost(ref World world, int body, uint walls, int ticks)
    {
        var filter = world.Bodies[body].Filter;
        filter.CollidesWith &= ~walls;
        world.AddSpan(new ModeSpan { Body = body, StartTick = world.Tick, EndTick = world.Tick + ticks, Filter = filter, ReplaceFilter = 1 });
    }

    internal static bool RewindOne(ref World world, in PoseHistory history, int body, long tick)
    {
        if (!history.TryGetPose(tick, body, out Pose then)) return false;
        world.AddSpan(new ModeSpan { Body = body, StartTick = world.Tick, EndTick = world.Tick + 1, SetMode = Modes.NoGravity });
        world.Follow(body, then, world.FixedDelta);
        return true;
    }
}

internal static class ParcelFactory
{
    internal const ulong Red = 1;
    static Q Upright => M.AxisAngle(V3.Forward, -M.HalfPi);

    internal static void RunBelt(ref World world, int belt, V3 speed, Pose rest)
    {
        world.BodyRef(belt).Pose = rest;
        world.MotionRef(belt).Linear = speed;
    }

    internal static int AddFlap(ref World world, V3 post)
    {
        int board = world.Shapes.AddBox(new V3(1f, 0f, 0f), new V3(1f, 0.25f, 0.05f), Q.Identity);
        int flap = world.AddDynamic(board, new Pose(Q.Identity, post), 20f, Filter.Default);
        return world.AddJoint(Joint.Servo(Joint.World, new Pose(Upright, post), flap, new Pose(Upright, V3.Zero), 0f, 4000f, 400f, 400f));
    }

    internal static void Sort(ref World world, int eye, int servo)
    {
        for (int i = 0; i < world.Events.Length; i++)
        {
            ContactEvent seen = world.Events[i];
            if (seen.IsTrigger == 0 || seen.Kind != ContactKind.Enter) continue;
            if (seen.BodyA != eye && seen.BodyB != eye) continue;
            int parcel = seen.BodyA == eye ? seen.BodyB : seen.BodyA;
            bool red = world.Bodies[parcel].User == Red;
            ref Joint joint = ref world.Joints[servo];
            joint.Drive.TargetPosition = red ? 0.8f : 0f;
            world.Wake(joint.BodyB);
        }
    }
}

internal static class Pinball
{
    static Q AcrossTable => M.AxisAngle(V3.Up, -M.HalfPi);

    internal static int AddBall(ref World world, V3 at)
    {
        int shape = world.Shapes.AddSphere(V3.Zero, 0.12f);
        int ball = world.AddDynamic(shape, new Pose(Q.Identity, at), 1f, Filter.Default);
        world.AddJoint(Joint.Dof(Joint.World, new Pose(Q.Identity, at), ball, Pose.Identity, JointLocks.LinearZ));
        world.BodyRef(ball).Flags |= BodyFlags.ReportContacts;
        world.SetBullet(ball, true);
        return ball;
    }

    internal static int AddFlipper(ref World world, V3 pivot)
    {
        int bat = world.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 0.06f, 0.15f), Q.Identity);
        int body = world.AddDynamic(bat, new Pose(Q.Identity, pivot), 5f, Filter.Default);
        var hinge = Joint.Hinge(Joint.World, new Pose(AcrossTable, pivot), body, new Pose(AcrossTable, V3.Zero), -0.5f, 0.5f);
        hinge.EnableMotor = 1;
        hinge.MaxMotorTorque = 400f;
        return world.AddJoint(hinge);
    }

    internal static void Flip(ref World world, int flipper, bool pressed)
    {
        ref Joint hinge = ref world.Joints[flipper];
        hinge.MotorSpeed = pressed ? 25f : -10f;
        world.Wake(hinge.BodyB);
    }

    internal static int Bumpers(ref World world, int ball, int firstBumper, int bumperCount)
    {
        int points = 0;
        for (int i = 0; i < world.Events.Length; i++)
        {
            ContactEvent hit = world.Events[i];
            if (hit.BodyA != ball && hit.BodyB != ball) continue;
            int other = hit.BodyA == ball ? hit.BodyB : hit.BodyA;
            if (hit.Kind != ContactKind.Enter || other < firstBumper || other >= firstBumper + bumperCount) continue;
            V3 away = M.NormalizeSafe(world.Bodies[ball].Pose.pos - world.Bodies[other].Pose.pos);
            world.AddPush(new Push { Body = ball, VelocityChange = away * 6f });
            points += 100;
        }

        return points;
    }
}

internal static class Stampede
{
    internal static void Steer(in CharacterSystem crowd, ref Buf<BasicInput> inputs, V3 goal)
    {
        for (int i = 0; i < crowd.Count; i++)
        {
            V3 way = goal - crowd.States[i].Pose.pos;
            way.y = 0f;
            inputs[i] = new BasicInput { Move = M.NormalizeSafe(way, V3.Zero) };
        }
    }

    internal static void SetUpdateRates(ref CharacterSystem crowd, V3 camera)
    {
        for (int i = 0; i < crowd.Count; i++)
        {
            float distance = M.Distance(crowd.States[i].Pose.pos, camera);
            crowd.SetUpdateEvery(i, distance < 30f ? 1 : distance < 60f ? 2 : 4);
        }
    }
}

internal static unsafe class LaggyRace
{
    internal static void Tick(long time, ref VehicleNetServer server, ref VehicleNetClient client,
        ref NetLink toServer, ref NetLink toClient, VehicleInput wheel, byte* packet, int size)
    {
        int bytes;
        while ((bytes = toServer.Receive(time, packet, size)) >= 0) server.Receive(0, packet, bytes);
        server.Step();
        if (server.SendTick(server.Tick) && (bytes = server.WriteSnapshot(0, packet, size)) > 0) toClient.Send(time, packet, bytes);

        while ((bytes = toClient.Receive(time, packet, size)) >= 0) client.Receive(packet, bytes);
        client.Step(wheel);
        if ((bytes = client.WriteInput(packet, size)) > 0) toServer.Send(time, packet, bytes);
    }

    internal static void TrackRace(ReadOnlySpan<Gate> gates, Span<RaceProgress> progress,
        Span<V3> previous, in VehicleSim sim, int laps, Span<int> order)
    {
        Span<V3> current = stackalloc V3[progress.Length];
        for (int car = 0; car < progress.Length; car++)
        {
            current[car] = sim.CarPose(car).pos;
            Race.Advance(gates, ref progress[car], previous[car], current[car], sim.World.Tick, laps);
            previous[car] = current[car];
        }

        Race.Rank(gates, progress, current, laps, order);
    }
}

internal static class ExportedScene
{
    internal static World Load(string path)
    {
        using var doc = JsonDocument.Parse(File.ReadAllBytes(path));
        var scene = doc.RootElement;
        var options = new JsonSerializerOptions { IncludeFields = true };
        var settings = scene.GetProperty("World");
        var world = World.Create(settings.GetProperty("Capacity").GetInt32());
        try
        {
            world.Gravity = settings.GetProperty("Gravity").Deserialize<V3>(options);
            world.SolverIterations = settings.GetProperty("SolverIterations").GetInt32();
            world.Substeps = settings.GetProperty("Substeps").GetInt32();
            foreach (var entry in scene.GetProperty("Bodies").EnumerateArray())
            {
                var body = entry.GetProperty("Definition");
                int shape = world.Shapes.AddBox(
                    body.GetProperty("Center").Deserialize<V3>(options),
                    body.GetProperty("Size").Deserialize<V3>(options), Q.Identity);
                ushort material = world.AddMaterial(body.GetProperty("Material").Deserialize<Material>(options));
                world.AddStatic(shape, body.GetProperty("Pose").Deserialize<Pose>(options),
                    body.GetProperty("Filter").Deserialize<Filter>(options), material);
            }

            world.UpdateBroadphase();
            return world;
        }
        catch
        {
            world.Dispose();
            throw;
        }
    }
}

internal static class Momentum
{
    internal static int AddPlate(ref World world, V3 at)
    {
        var sensor = Material.Default;
        sensor.Response = CollisionResponse.RaiseTriggerEvents;
        int pad = world.Shapes.AddBox(V3.Zero, new V3(1f, 0.05f, 1f), Q.Identity);
        return world.AddStatic(pad, new Pose(Q.Identity, at), Filter.Default, world.AddMaterial(sensor));
    }

    internal static bool Launch(ref World world, int plate, int marble)
    {
        for (int i = 0; i < world.Events.Length; i++)
        {
            var hit = world.Events[i];
            if (hit.IsTrigger == 0 || hit.Kind != ContactKind.Enter) continue;
            if (hit.BodyA != plate && hit.BodyB != plate) continue;
            if (hit.BodyA != marble && hit.BodyB != marble) continue;
            world.SetVelocityAlong(marble, V3.Up, 8f);
            return true;
        }

        return false;
    }
}

internal static class PySurfaces
{
    public static int AddTerrain(ref World world, out ushort iceId, out ushort rubberId)
    {
        var ice = Material.Default;
        ice.Friction = 0.05f;
        iceId = world.AddMaterial(ice);
        var mud = Material.Default;
        mud.Friction = 1.5f;
        ushort mudId = world.AddMaterial(mud);
        var rubber = Material.Default;
        rubber.Friction = 0.9f;
        rubberId = world.AddMaterial(rubber);

        V3[] vertices = { new V3(-8, 0, -8), new V3(-8, 0, 8), new V3(8, 0, -8), new V3(8, 0, 8) };
        int[] indices = { 0, 1, 2, 2, 1, 3 };
        ushort[] surfaces = { iceId, mudId };
        int mesh = world.Shapes.AddMesh(vertices, indices, surfaces);
        world.SetMaterialPair(iceId, rubberId, friction: 0.9f, restitution: 0f);
        return world.AddStatic(mesh, Pose.Identity, Filter.Default);
    }
}
