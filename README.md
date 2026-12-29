# py

py is a deterministic physics library for games, written in plain C#. It has rigid bodies, joints, queries, a character controller and vehicles. The same inputs give the same bits on every machine, so you can use it for rollback and server-authoritative multiplayer. It does not depend on any engine: it runs in a .NET game server, a tool or a test, and a thin Unity package (`unity/com.iafahim.py`) runs the same source in Unity, with Burst jobs and optional Entities and Unity Physics support. It is for programmers who want physics they can step, save, restore and replay themselves.

py is at version `0.1.0-alpha.1`. Expect API changes.

To see it work before you read further, run `dotnet run -c Release --project tools/Py.Tour` from a clone. In under ten seconds the [py tour](docs/TOUR.md) shows 1,000 crates giving the same bits on 1 to 8 threads, a rewind that replays exactly, step times at scale, every shape kind, queries, events, joints, ragdolls, water, explosions, breakable walls, a crowd of characters, platformer moves, a predicted car over a lossy link and a fleet of cars, and checks each result.

- **[What you can make](#what-you-can-make)**, **[every building block](#the-building-blocks)**, [what py leaves to other libraries](#what-py-leaves-to-other-libraries-and-to-you)
- [Install](#install), [one source in .NET and Unity](#one-source-two-hosts), [with Gi in Unity](#with-gi-in-unity)
- [Quick start in plain .NET](#quick-start-in-plain-net)
- [Using py in Unity](#using-py-in-unity)
- [Characters](#characters), [vehicles](#vehicles), [multiplayer and rollback](#multiplayer-and-rollback)
- [Performance](#performance), [determinism](#determinism), [see it run](#play-and-inspect-py)
- [Hosting on .NET](#hosting-on-net-game-servers-tools), [build and test](#build-and-test), [more docs](#more-docs)

## What you can make

Pick a game mechanic, then open the code under its demo. In [Studio](https://github.com/IAFahim/studio#the-demos), open **Studio > Demos** and search for the card name. For the [five physics scenes](https://github.com/IAFahim/studio#five-physics-scenes) (Timeline scenes: Switchback, Clockwork Cascade, Momentum Relay, Slalom Lab and Puff Post), click **Build and open** (or **Open** once built), turn on **Preview** in Timeline and drag the playhead — or export them to run on a .NET server ([Run a physics scene on a server](https://github.com/IAFahim/studio#run-a-physics-scene-on-a-server)). For the other [py demos](https://github.com/IAFahim/studio#py-physics), run **Set Up All Demos** (or `./s g`), then click **Play** on the card, or click **Open** and its settings button to tune numbers. For Unity Entities scenes like Playground, see [Export a physics scene](#export-a-physics-scene) and Studio's [Export JSON guide](https://github.com/IAFahim/studio/blob/main/docs/export-guide.md).

<table>
<tr>
<td valign="top" width="50%"><a href="https://github.com/IAFahim/studio#five-physics-scenes"><img src="https://github.com/IAFahim/studio/releases/download/media/py-switchback-v1.gif" width="380" alt="A round robot in the air between a swinging platform and the finish flag, in front of orange mountains"></a><br><b>Switchback</b><br>Jump onto a moving ferry, dash and duck.</td>
<td valign="top" width="50%"><a href="https://github.com/IAFahim/studio#five-physics-scenes"><img src="https://github.com/IAFahim/studio/releases/download/media/py-clockwork-cascade-v1.gif" width="380" alt="A clockwork pendulum knocking over the first of ten dominoes"></a><br><b>Clockwork Cascade</b><br>A pendulum swings into ten dominoes.</td>
</tr>
</table>

| You want | Put these blocks together | Demo and C# | More code |
|---|---|---|---|
| A hero who jumps, dashes, climbs, glides, swims and swings on ropes | [Platformer moves](#platformer-moves), [water](#forces-water-wind-and-gravity), [gravity zones](#forces-water-wind-and-gravity) | [Pip's Island](#pips-island) | [Platformer tour](tools/Py.Tour/Platformer.cs) |
| A crowd of thousands | [Walking characters](#walking-characters), with far ones updated less often | [Stampede](#stampede) | [Crowd tour](tools/Py.Tour/Characters.cs) |
| A racing game | [Cars and races](#cars-and-races), grip per surface | [Slalom Lab](#slalom-lab), [Py Surfaces](#py-surfaces), [Laggy Race](#laggy-race) | [Fleet tour](tools/Py.Tour/Vehicles.cs), [race tests](tests/Py.Vehicles.Tests/RaceTests.cs) |
| Vehicles and machines built from loose parts, like a cart with motor wheels or a raft | [Welds and motor hinges](#joints), [water](#forces-water-wind-and-gravity), pushes | [Raft Rapids](#raft-rapids) | [Joint blocks](tests/Py.Examples/Start.cs), [motors and water](tests/Py.Examples/Gameplay.cs) |
| Doors, lifts and conveyor belts | [Hinges, sliders and ropes](#joints), [bodies you move yourself](#bodies) | [Parcel Factory](#parcel-factory) | [Joint tour](tools/Py.Tour/Joints.cs), [conveyor test](tests/Py.Tests/BlockTests.cs) |
| Picking things up, carrying, towing and throwing them | [Grab joint](#joints) | [Py Grab](#py-grab) | [Grab guide](docs/GETTING_STARTED.md#grab-carry-or-tow-a-body) |
| A sword, flail or whip in an animated hand | [Follow a bone](#bodies), [chains](#joints), [stiff ropes](#ropes-and-cloth) | [Stunt Dummies](#stunt-dummies) | [Bone recipes](docs/GETTING_STARTED.md#8-attaching-items-to-bones) |
| Explosions and walls that break | [Explosions](#forces-water-wind-and-gravity), [breaking things](#breaking-things) | [Smash Yard](#smash-yard) | [Gameplay tour](tools/Py.Tour/Gameplay.cs) |
| Boats, rivers, and things that float or sink | [Water with a current](#forces-water-wind-and-gravity) | [Raft Rapids](#raft-rapids) | [Water tests](tests/Py.Tests/VolumeTests.cs) |
| Small planets to walk around, or gravity that flips | [Gravity zones](#forces-water-wind-and-gravity), [platformer moves](#platformer-moves) | [Pip's Island](#pips-island) | [Planet test](tests/Py.Character.Tests/PlatformerTests.cs) |
| Flags, nets and hanging ropes | [Ropes and cloth](#ropes-and-cloth), wind | [Raft Rapids](#raft-rapids), [Stunt Dummies](#stunt-dummies) | [Rope recipes](docs/GETTING_STARTED.md#9-ropes-and-chains) |
| Characters who stumble, react to hits and fall | [Ragdolls](#ragdolls) | [Stunt Dummies](#stunt-dummies) | [Powered ragdoll](tests/Py.Examples/PoweredRagdoll.cs) |
| Arrows, grenades that bounce, and bullets | [Projectiles](#projectiles), [bullet bodies](#bodies) | [Smash Yard](#smash-yard) | [Shooting](tests/Py.Examples/Gameplay.cs) |
| Time powers like rewinding, freezing one object or walking through a wall | [Rewind and time](#rewind-and-time) | [Time Lab](#time-lab) | [Rewind](tests/Py.Examples/Start.cs), [freeze and ghost](tests/Py.Examples/Timeline.cs) |
| Pressure plates, see-saws, dominoes and marble runs | [Triggers and surfaces](#touching-and-surfaces), [hinges](#joints) | [Momentum Relay](#momentum-relay) | [Events tour](tools/Py.Tour/Events.cs) |
| A 2D game | [A joint that locks bodies to a plane](#joints) | [Pinball](#pinball) | [Planar test](tests/Py.Tests/BlockTests.cs) |
| Online games with rollback or a server in charge | [Multiplayer](#multiplayer-blocks) | [Laggy Race](#laggy-race) | [Netcode tour](tools/Py.Tour/Netcode.cs) |
| Cutscenes and combat moves where a timeline drives the physics | [Timelines](#timelines) | [Puff Post](#puff-post) | [Timeline blocks](tests/Py.Examples/Timeline.cs) |

[docs/MECHANICS.md](docs/MECHANICS.md) goes the other way: it starts from one player action and shows which blocks to use.

From the repository root, run `dotnet test tests/Py.Examples -c Release`. Use `System`, `Py`, `Py.Character` and `Py.Vehicles`. Keep the helpers for each example in the same class. Open the [example methods](tests/Py.Examples/Showcase.cs) and [their tests](tests/Py.Examples/ShowcaseTests.cs) for the setup, tick order and cleanup.

### Pip's Island

<a href="https://github.com/IAFahim/studio#pips-island"><img src="https://github.com/IAFahim/studio/releases/download/media/py-pips-island-v1.gif" width="380" alt="Pip approaching the rope from the rocks"></a>

Press **2** for a tour or **1** to race (**R** goes back to the last flag). Hold **D** to climb vines, hold **Space** to glide across the bay, swim, press **E** to swing on the rope, wall-jump and walk around the moon. [Play Pip's Island in Studio](https://github.com/IAFahim/studio#pips-island).

<details>
<summary>Climb a tagged wall</summary>

Give the wall and the controller the same tag. Set `moves.Inputs[pip].Move` to `V3.Forward` and walk into the wall.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L179)

</details>

<details>
<summary>Walk around a moon</summary>

Use the controller from the climbing example. A point gravity zone pulls towards the centre of the sphere. The controller uses that pull to decide which way is up.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L211)

</details>

### Stampede

<a href="https://github.com/IAFahim/studio#stampede"><img src="https://github.com/IAFahim/studio/releases/download/media/py-stampede-v1.gif" width="380" alt="Thousands of colourful Pips chasing an ice cream truck up the park steps"></a>

Drag the ice cream truck through the park, press **J** to jump and use the slider for 100 to 10,000 runners. Press **L** to update distant runners less often and watch **ms / step**. [Play Stampede in Studio](https://github.com/IAFahim/studio#stampede).

<details>
<summary>Steer a thousand runners</summary>

Give `BasicRules.Create` and `Steer` the same buffer, with one entry per runner. Set the update rates when the camera moves. Call `Steer` before `crowd.Tick`.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L247)

</details>

### Slalom Lab

<a href="https://github.com/IAFahim/studio#five-physics-scenes"><img src="https://github.com/IAFahim/studio/releases/download/media/py-slalom-lab-v1.gif" width="380" alt="A red kart weaving between cones on a track"></a>

Turn on **Preview** in Timeline and scrub the playhead, or lower **Pressure** on **Park inside the box** from `0.96` to `0.24` and scrub to frame `299` to watch the kart overshoot. [Play Slalom Lab in Studio](https://github.com/IAFahim/studio#five-physics-scenes).

<details>
<summary>Drive a car for a fixed number of ticks</summary>

Build one car with the standard wheel and chassis settings. Call `Cars.Drive(180)` to hold the throttle for three seconds and measure the distance from the start. The wheel filters let the tyres see the road under the chassis.

```csharp
public static unsafe class Cars
{
    public const float Dt = 1f / 60f;
    public const uint GroundLayer = 1u;
    public const uint CarLayer = 2u;

    public static VehicleSim Build(int cars)
    {
        var world = World.Create(cars + 16);
        int ground = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(2000f, 0.5f, 2000f), Q.Identity);
        world.AddStatic(ground, Pose.Identity, new Filter(GroundLayer, ~0u));
        int chassis = world.Shapes.AddBox(V3.Zero, VehiclePresets.CarSize * 0.5f, Q.Identity);
        var sim = VehicleSim.Create(world, cars, Dt);
        Span<float> table = stackalloc float[VehiclePresets.CarTableLength];
        VehiclePresets.WriteCarTable(table, 0);
        int tableStart = sim.AddTable(table);
        Span<WheelSpec> wheels = stackalloc WheelSpec[VehiclePresets.CarWheelCount];
        for (int car = 0; car < cars; car++)
        {
            VehiclePresets.WriteCarWheels(wheels, 0, true, false);
            for (int w = 0; w < wheels.Length; w++) wheels[w].Filter = new Filter(GroundLayer, GroundLayer);
            var pose = new Pose(Q.Identity, new V3(car * 10f, 0.75f, 0f));
            int body = sim.World.AddDynamic(chassis, pose, VehiclePresets.CarMass, new Filter(CarLayer, ~0u));
            sim.World.MotionRef(body).CenterOfMass = new Pose(Q.Identity, VehiclePresets.CarCenterOfMass);
            sim.AddCar(body, VehiclePresets.Car(0, tableStart), wheels);
        }

        sim.World.UpdateBroadphase();
        return sim;
    }

    public static float Drive(int ticks)
    {
        var sim = Build(1);
        try
        {
            V3 start = sim.CarPose(0).pos;
            for (int t = 0; t < ticks; t++)
            {
                sim.Inputs[0] = new VehicleInput { Throttle = 1f, Steering = 0.1f };
                sim.Step();
            }

            return M.Length(sim.CarPose(0).pos - start);
        }
        finally
        {
            sim.Dispose();
        }
    }
}
```

[See the test](tests/Py.Examples/ExampleTests.cs#L41)

</details>

### Py Surfaces

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-surfaces-v1.gif" width="380" alt="Cars and crates braking on blue ice, brown mud and green grass"></a>

Press **Space** to launch the crates and cars across ice, mud and grass. Stop Play, open **Surface settings** and delete the Ice and Rubber entry under **Pairs**. Play again to see the rubber crate slide farther on ice. [Play Py Surfaces in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Give two triangles different grip</summary>

The first triangle is ice and the second is mud. Give the block the rubber material. On ice the pair rule sets its friction to `0.9`. Remove the rule with `world.RemoveMaterialPair(iceId, rubberId)` and launch again. The friction drops to the geometric mean of ice and rubber, about `0.21`, so the block slides farther.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L576)

</details>

### Raft Rapids

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-raft-rapids-v1.gif" width="380" alt="A red sail on a log raft approaching a rock in a sandstone canyon"></a>

Press **Space** to raise or lower the sail and **A**/**D** to steer. Click a crate to tow it, press **G** to re-glue loose logs after hitting the rock, and hold **W** on the beach to drive the motor-wheel cart. [Play Raft Rapids in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Build a cart with four motor wheels</summary>

On the beach, hold **W** to drive the cart. Put the deck and wheels in the same negative group so they ignore each other when checking for collisions.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L108)

</details>

<details>
<summary>Float five logs on a current</summary>

Pass five slots for the log IDs. The filter keeps the logs from hitting each other, and a hard impact can break the joints. Call `volumes.Apply(ref world)` before each `world.Step()`.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L57)

</details>

<details>
<summary>Pull the raft with a cloth sail</summary>

Pass the middle log returned by `AddRaft` as the anchor for all four corners. Apply the pushes from the cloth before the bodies move.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L83)

</details>

### Parcel Factory

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-parcel-factory-v1.gif" width="380" alt="A striped flap diverts a red box from a belt beside a blue lift and truck"></a>

Click the hopper to drop another parcel and drag **Speed** to crowd the belt. Drag stray parcels with the crane, and press **E** to swap which colour the scanner diverts. [Play Parcel Factory in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Sort parcels with a sensor and a servo</summary>

Set `User` to 1 on red boxes and enable trigger reports on every box. Set the belt speed before each step and sort the parcels after it.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L372)

</details>

### Py Grab

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-grab-v2.gif" width="380" alt="The orange crate hangs above the floor beside the heavy grey crate"></a>

Hold the left mouse button to drag the light crate, then try the 150 kg crate (**E** resets). Raise **Max Force** and **Stiffness** in **Grab settings** to lift the heavy one. [Play Py Grab in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Grab, carry and release a crate</summary>

Pick a point on the crate in local coordinates. Move the target once per tick. Release the joint while the crate is moving to throw it.

```csharp
public static int BeginGrab(ref World world, int crate, V3 localGrip, V3 cursor)
{
    var hold = new JointDrive { Target = Q.Identity, Stiffness = 90f, Damping = 9f, MaxTorque = 30f };
    return world.AddJoint(Joint.Grab(crate, localGrip, Joint.World, cursor, 400f, 35f, 80f, hold));
}

public static void MoveGrab(ref World world, int grab, V3 cursor)
{
    world.SetGrabTarget(grab, cursor);
    world.Step();
}

public static void EndGrab(ref World world, int grab) => world.RemoveGrab(grab);
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L289)

</details>

### Stunt Dummies

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-stunt-dummies-v1.gif" width="380" alt="A yellow crash dummy flies over the spinning arm towards a red and gold net"></a>

Click or drag up and right to aim and fire into the net (**1**–**5** for volleys, **Left**/**Right** for arm speed). Hold **Space** for slow motion, and click the standing **ROOKIE** dummy to watch it recover. [Play Stunt Dummies in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Swing a solid arm through a crate</summary>

Give a kinematic body a shape that extends from its pivot. Feed it the next pose before stepping so the moving arm can push other bodies.

```csharp
internal static void SpinArm(ref World world, int arm, V3 hub, float turnsPerSecond)
{
    float angle = 2f * M.Pi * turnsPerSecond * (world.Tick + 1) * world.FixedDelta;
    world.Follow(arm, new Pose(M.AxisAngle(V3.Up, angle), hub), world.FixedDelta);
}
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L156)

</details>

<details>
<summary>Fire a ragdoll from a cannon</summary>

Pass two spans of `Ragdoll.HumanoidBones` integers. Every body starts with the same launch velocity along the barrel.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L126)

</details>

<details>
<summary>Catch the dummy in a net</summary>

Pin the edges and take sixteen cloth substeps per physics tick. The net pushes back on the limbs it catches.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L126)

</details>

### Smash Yard

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-smash-yard-v2.gif" width="380" alt="A boulder punches through a brick target beside a blue window and a stack of crates"></a>

Press **1** for a boulder, **2** for a bouncing grenade or **3** for an arrow through the glass window, and **Space** to blast under the pointer. Press **R** to repair every wall and **T** to replay the last throw brick for brick. [Play Smash Yard in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Blow a hole in a wall</summary>

Place the blast near the centre of the wall. Break the bonds first so the blast can push the loose bricks. Call `walls.Update(ref world)` after each physics step to process later impacts.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L10) · [Boulder tick test](tests/Py.Examples/ShowcaseTests.cs#L34)

</details>

<details>
<summary>Stop a fast round at a thin plate</summary>

At 60 ticks per second this round travels five metres per tick. Compare `Bullet(true)` and `Bullet(false)` to see whether the round crosses the plate.

```csharp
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
```

[See the test](tests/Py.Examples/ExampleTests.cs#L139)

</details>

### Time Lab

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-time-lab-v1.gif" width="380" alt="A blue boulder stores five hits on a brass ramp facing the red door"></a>

Point at the falling boulder, press **F** to freeze it and click five times to knock down the door. Roll with **WASD**, press **G** to pass through the striped wall, and hold **R** to rewind one object or **Shift + R** for the whole room. [Play Time Lab in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Freeze, release, pass through walls and rewind one body</summary>

Call `history.Track(body)` once and `history.Record(world)` before each step. Feed the recorded ticks back in descending order while the other bodies keep moving.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L312)

</details>

### Momentum Relay

<a href="https://github.com/IAFahim/studio#five-physics-scenes"><img src="https://github.com/IAFahim/studio/releases/download/media/py-momentum-relay-v1.gif" width="380" alt="A red ball flying towards a stack of purple blocks"></a>

Turn on **Preview** in Timeline and scrub to frame `86` and back, or move **Push toward the sensor** later to delay the launch and gate. [Play Momentum Relay in Studio](https://github.com/IAFahim/studio#five-physics-scenes).

<details>
<summary>Turn a pressure plate into a launcher</summary>

Enable trigger reports on the marble. Check for entry after each step so staying on the plate never adds a second kick.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L551)

</details>

### Pinball

<a href="https://github.com/IAFahim/studio#py-physics"><img src="https://github.com/IAFahim/studio/releases/download/media/py-pinball-v1.gif" width="380" alt="A silver ball between pink and gold bumpers above two flippers on a midnight blue pinball table"></a>

Hold and release **Space** to launch, flip with **Left** and **Right**, nudge with **Up** (three nudges tilt) and press **M** for three balls. [Play Pinball in Studio](https://github.com/IAFahim/studio#py-physics).

<details>
<summary>Lock a ball to the table and drive a flipper</summary>

Keep the bumpers in consecutive body slots. The ball can move along X and Y. Reverse the hinge motor when the button comes up. Read the contact events after each step to award points.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L405)

</details>

### Puff Post

<a href="https://github.com/IAFahim/studio#five-physics-scenes"><img src="https://github.com/IAFahim/studio/releases/download/media/py-post-v1.gif" width="380" alt="Finn the courier shrinks to fit through a gate over the sea"></a>

Turn on **Preview** in Timeline, drag **Fold at 76** to frame `92` and scrub to `200` to see Finn miss the slot; undo and scrub to `97` to watch him fit. [Play Puff Post in Studio](https://github.com/IAFahim/studio#five-physics-scenes).

<details>
<summary>Freeze a player for the length of a clip</summary>

Start a scope when the clip begins and call `scopes.End(clip)` when it ends. Resolve the active clips before applying the jump for this tick.

```csharp
public static void Frozen(ref Scopes scopes, ulong clip, int body)
{
    scopes.Begin(clip, body, ScopeSlots.Mode, ScopeOp.Or, Modes.Frozen, order: 10);
}
```

```csharp
public static void Jump(ref World world, int body, float speed)
{
    world.SetVelocityAlong(body, new V3(0f, 1f, 0f), speed);
}
```

```csharp
public static void Tick(ref World world, ref Scopes scopes, int body, float jump)
{
    world.ResolveScopes(ref scopes);
    if (jump > 0f) Jump(ref world, body, jump);
    world.Step();
}
```

[See the test](tests/Py.Examples/TimelineTests.cs#L17)

</details>

### Laggy Race

<a href="https://github.com/IAFahim/studio#laggy-race"><img src="https://github.com/IAFahim/studio/releases/download/media/py-laggy-race-v1.gif" width="380" alt="A gold kart pulling ahead of its cyan server ghost on a bend lined with fruit trees"></a>

Drive three laps against the pink rival with the arrow keys (or **WASD**); the cyan ghost shows where the server sees your kart. Press **L** or drag **Delay** up to 300 ms each way, drag **Loss** up to 30%, press **P** to switch prediction off and feel the delay, and press **R** to race again. [Play Laggy Race in Studio](https://github.com/IAFahim/studio#laggy-race).

<details>
<summary>Drive through a delayed connection</summary>

Declare the containing class `unsafe` for the packet pointer. Create both ends with `Cars.Build(2)` from Slalom Lab and `VehicleNetSettings.Production` (player car 0, server-driven rival car 1). `client.Rendered` draws your predicted kart, `server.Sim.CarPose(0)` is the server ghost and `client.RemotePose(1, out _)` interpolates the rival. The packet buffer holds either packet.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L453)

</details>

<details>
<summary>Track gates, laps and race order</summary>

Store the previous car positions between steps and call `TrackRace` after `sim.Step()`. It advances each car through the ordered gates, updates laps and ranks the cars in `order`.

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L499)

</details>

[Back to the game ideas](#what-you-can-make)

## The building blocks

This is everything py does today. Click an arrow to open its full list. Tests check every line, except where a label says otherwise:

- **Opt-in:** it stays off until you turn it on.
- **No test yet:** the code is there, but no test checks it.
- **Unity:** it only runs inside Unity.

py is still an alpha, so names can change. [docs/AUDIT.md](docs/AUDIT.md) lists every public method by name.

#### Shapes

<details>
<summary>Balls, boxes, terrain and your own meshes</summary>

- Sphere, capsule, box and cylinder. Boxes and cylinders can have rounded edges.
- Convex hull: give it points, and it wraps them.
- Triangle mesh for level geometry (`AddMesh`), or a closed mesh that can move (`AddClosedMesh`). Meshes collide with each other and with terrain.
- Single triangle.
- Heightfield terrain.
- Compound: several shapes joined into one solid body.
- Volume, balance point and resistance to spinning, worked out from the shape.
- A different surface for each mesh triangle, terrain cell or part of a compound.
- Swapping a body's shape while the game runs (`TrySetCollider`).

</details>

#### Bodies

<details>
<summary>The things that move, and the things that don't</summary>

- Three kinds: static (never moves), dynamic (physics moves it) and kinematic (you move it, and it pushes others).
- Mass, balance point, starting speed and spin, all changeable later.
- Slowing down over time (damping), and how strongly gravity pulls each body.
- A top spin speed per body. **Opt-in.**
- A top speed per body. **Opt-in. No test yet.**
- Switches per body: no gravity, no collisions, hidden from queries, or frozen in place.
- Sleep: bodies at rest cost almost nothing and wake when something touches them.
- Bullet bodies: fast, thin objects that can't skip through a wall (`SetBullet`). **Opt-in.**
- Follow a target: move a body onto an animated bone or a path, and it hits things on the way (`World.Follow`, `Attach`).
- Conveyor belts, made from a kinematic body that has speed but stays put.
- Add and remove bodies at any tick. Freed ids are reused in a fixed order.
- 64 bits of your own data on each body.

</details>

#### Touching and surfaces

<details>
<summary>Friction, bounce, layers, triggers and hit events</summary>

- Friction and bounce per surface, with four ways to combine two surfaces.
- Exact values for one pair of surfaces, such as rubber on ice (`SetMaterialPair`).
- 32 layers, plus groups that always or never collide.
- Triggers: zones that notice a body but don't push it.
- Events when two bodies start touching, keep touching and stop, with the point, direction and strength of the hit. **Opt-in** per body.
- Eight free tag bits per surface, for things like "climbable" or "jump pad".
- Stacks and piles that settle and stay put. Tall towers need [more solver steps](#quick-start-in-plain-net).
- Fast bodies are caught before they pass through a wall.

</details>

#### Joints

<details>
<summary>Hinges, ropes, sliders, welds, motors and springs</summary>

- **Ball:** two points stay together and turn freely. It can also push toward a rotation you choose.
- **Hinge:** with angle limits and a motor.
- **Servo:** a hinge that turns to an angle and holds it, up to a strength you set.
- **Slider:** with limits, a motor and a spring (`Prismatic`).
- **Distance and rope:** keep two points a set distance apart, or no further than a maximum.
- **Weld:** hold two bodies together (`Fixed`).
- **Cone and twist:** how far a shoulder or hip can bend and twist.
- **Lock any mix of directions:** for sliders, upright objects or a 2D game (`Dof`).
- **Grab:** pull a body toward a moving point with a strength you set, so some things are too heavy to lift.
- Any of them can break when the load gets too high. **Opt-in.**
- Joints can go between two bodies, or between a body and a fixed point in the world.

</details>

#### Forces, water, wind and gravity

<details>
<summary>Push things, float them, blow them around or bend gravity</summary>

- Forces, twists, one-time kicks and direct speed changes.
- Set the speed along one direction and leave the rest alone (`SetVelocityAlong`).
- Water: things float or sink by density, slow down, and drift with a current.
- Wind in a region, which pushes bodies and cloth.
- Gravity zones: a new direction inside a box, or a planet that pulls from every side. A zone can replace normal gravity or add to it.
- Explosions that get weaker with distance, with an optional upward kick. Walls can give shelter. **Opt-in.**
- Layers decide which bodies each zone affects.

</details>

#### Asking the world questions

<details>
<summary>What did I hit, what is near, does it fit?</summary>

- Raycast: the first hit, any hit or every hit. You can also write your own rule for which hits count.
- Many rays in one call, on one thread or several.
- Sweep a ball, box, capsule or other convex shape through the world to see what it would hit.
- The nearest surface to a point or to a shape, with the gap or the overlap.
- Every body whose bounding box touches a region.
- Skip one body, such as the shooter, or whole layers.
- Ask where things were a few ticks ago (`PoseHistory`), for fair hits in online games.

</details>

#### Walking characters

<details>
<summary>Walking, jumping, stairs, slopes and moving platforms</summary>

- Slide along walls and stop in corners.
- Walk on slopes, slide down steep ones, and stick to the ground going downhill.
- Step up and down stairs.
- Ride platforms that move and turn, and keep their speed when jumping off.
- Push loose objects. Heavy ones resist, and each character has a mass.
- Bump into other characters, not walk through them.
- Walk on a ceiling, with its own up direction and gravity.
- Events when a character starts touching, keeps touching and stops touching something.
- Your own movement rules, in a small struct (`ICharacterRules`).
- Far characters that update less often, up to every 64th tick. **Opt-in.**
- Run a crowd on several threads and get the same result.
- A camera that orbits the character and moves in when a wall is in the way (`OrbitCameras`).

</details>

#### Switching a character capsule

Call `characters.TrySetCapsule(ref world, body, shape)` after registration and before movement. Pass the body ID from `characters.Bodies[index]`. Prebuild each shape with `world.Shapes.AddCapsule(V3.Up * radius, V3.Up * (height - radius), radius)` and use a total height of at least twice the radius. Both capsules share the pose origin at the feet. Refresh the broadphase after moving obstacles and before requesting a larger shape.

On a walkable ramp, returning to a wider radius can raise a grounded character along its up axis. The controller checks clearance again at the raised pose. A low ceiling can still prevent the change. Each accepted change of geometry refits the dynamic tree before the next query, so time a burst of changes at your scene's body count.

Pass `-1` to exit. A blocked change returns `false` and keeps the current capsule. Retry on subsequent ticks as the character moves clear. An explicit capsule controls geometry until cleared. Crouch input still controls movement and the stance to restore. Run `PlatformerSystem.Tick` or `PlatformerSystem.ApplyShapes` after the controller update so the restore target follows the latest stance. A custom shape writer can use `characters.ResolveStance(index, stanceShape)` for each configured character. The raw pointer kernel lacks character selection state.

In Entities, attach `PyCharacterCapsuleRequest` before `PyCharacterSystem` and set `Shape` to a shape ID in the current world. The system processes requests after registration and before movement, including the first tick. Read `Applied` after the job completes. Keep requesting `-1` until `Applied` is `-1` before removing the component. A blocked exit automatically retries while the request remains.

Capture the world and `CharacterSnapshot` or `PlatformerSnapshot` together. Include `characters.CapsuleDigest()` alongside `world.Digest()` to distinguish explicit selections with identical physical geometry. The caller owns the desired shape and any pending retry.

#### Platformer moves

<details>
<summary>Dash, climb, glide, swim and more, each with its own switch</summary>

- Walk, run and steer in the air.
- Jump higher by holding the button, jump again in the air, and forgive a slightly early or late press.
- Crouch, and stay crouched under a low ceiling.
- Dash, on the ground or in the air.
- Run along a wall and jump off it.
- Grab a ledge, move sideways along it and climb up. Hanging and climbing up also work on a moving ledge.
- Climb walls and ladders whose surface has the climb tag.
- Float, swim and jump out of water.
- Fly.
- Swing on a rope, let go and keep your speed. The rope can hang from a moving body.
- Glide, and steer while gliding.
- Roll, and keep your speed down a slope.
- Bounce off jump pads.
- Walk all the way around a small planet.

Speeds, heights and timers are plain numbers in `PlatformerParams`.

</details>

#### Cars and races

<details>
<summary>Suspension, tyres, engines, gears, gates and laps</summary>

- One to 32 wheels per vehicle, on rays or on real wheel shapes.
- Springs, dampers and anti-roll bars.
- Tyres that grip, slide and lock, with their own grip per surface.
- An engine with a torque curve and a rev limit, which you can switch off and on.
- Manual or automatic gears, and reverse.
- Steering that turns less at speed, with the inner wheel turning further.
- Brakes, handbrake, air drag, downforce and a speed limiter.
- Cars press down on loose things they drive on, ride moving platforms and fall asleep when parked.
- Events when a wheel lands or lifts, a gear shifts or the engine starts or stops.
- A road car and a racing car, ready to use (`VehiclePresets`).
- Races: gates in order, laps, ranking, countdown, finish times, respawn points and out of bounds.

</details>

#### Ropes and cloth

<details>
<summary>Ropes, whips, flags and nets that pull on things</summary>

- Ropes and sheets made of particles, with stretch and bend stiffness you choose.
- Pin them to a point, or tie them to a body. A tied rope pulls the body, and the body pulls the rope.
- They land on shapes, meshes and terrain, and wind moves them.
- Nets that catch falling bodies, and cloth whose weight pulls on what it touches. **Opt-in.**
- Fast particles that don't slip through thin walls. **Opt-in.**
- A maximum distance between any two particles (`AddTether`). **No test yet.**

</details>

#### Ragdolls

<details>
<summary>From a full collapse to an animated body that reacts</summary>

- A ready-made human with 12 parts for any height and weight, or your own bone list.
- Limits on how far each bone bends and twists.
- Switch from animation to ragdoll without losing speed, and read the pose back.
- Powered ragdolls: the body follows your animation, reacts when it's hit and recovers. **Opt-in.**
- Strength per bone, from limp to stiff, and a limited pull that keeps the hips in place.

</details>

#### Breaking things

<details>
<summary>Walls that crack, crumble and can be repaired</summary>

- Cut a box into bricks or into random shards. The same seed always gives the same shards.
- It stays one cheap body until a hit is strong enough. Small hits can add up.
- Heavy things carry on through the hole.
- Bonded pieces: only the part near the hit breaks off, and the bottom row can stay fixed. **Opt-in.**
- Break it from a contact, an explosion or your own code.
- Clear away the pieces or repair the wall.
- A list of what broke each tick, for sound and effects.

</details>

#### Projectiles

<details>
<summary>Thousands of arrows, bullets and grenades</summary>

- Fly in an arc with gravity and air drag.
- A point or a small ball, checked along its whole path so it can't skip a target.
- Bounce, run out of time, and ignore the shooter.
- Report what they hit, where and how fast.
- Push what they hit.

</details>

#### Rewind and time

<details>
<summary>Save, go back, replay, and change things for a while</summary>

- Fixed ticks: the same inputs give the same bits on every run, machine and thread count.
- Save the whole world to bytes, load it, and carry on exactly.
- Small differences between two saves, for sending or storing.
- One number that sums up the world, to find out when two machines disagree (`Digest`).
- Change a layer or a switch between two ticks, such as a hurt box that is active from tick 10 to 20 (`AddSpan`).
- Change gravity, mass, layer, surface and more for a while, and get the old value back when it ends. Changes can overlap (`Scopes`).
- Characters, cloth, projectiles and breakable walls have their own save and load.

</details>

#### Multiplayer blocks

<details>
<summary>Rollback, prediction, small packets and fair hits</summary>

- Rollback: rewind to a late input and replay.
- A finished server and client loop for cars: prediction, correction and smooth remote cars.
- Packets that send only what changed, and only bodies near the player.
- Bodies that spawn, leave and come back under loss.
- A shared clock that adapts to delay, and inputs that are sent more than once.
- Lag compensation: check a shot against what the shooter saw.
- Smooth drawing between ticks, and corrections that fade instead of popping.
- A pretend network with delay, jitter and loss, for testing.

py makes the packets. Your game sends them.

</details>

#### Speed and hosting

<details>
<summary>Threads, memory and where it runs</summary>

- One thread or many, with the same bits.
- Your own threads and your own memory allocator, if you have them.
- No managed memory allocated once a game is warmed up.
- .NET 10 with fast vector code, or .NET Standard 2.1.
- x64 and ARM64. The last ARM64 run is from 20 December 2026 ([docs/ARM.md](docs/ARM.md)).

</details>

#### Unity parts

<details>
<summary>Burst jobs, components without code, and Unity Physics</summary>

All of these are **Unity**. The repository tests them outside the Editor, and [docs/UNITY.md](docs/UNITY.md) records the runs inside it.

- The whole step, and batches of rays, as Burst jobs.
- Components for the world, bodies, joints, characters, platformer zones, rope anchors and cars, with no code. Bodies can be boxes, spheres, capsules or cylinders. Other shapes need code.
- A button that fits a body's shape to its model.
- py's characters, cars and queries on top of Unity Physics.
- Export a scene to JSON for a .NET server.
- The Playground sample.

</details>

#### Tools

<details>
<summary>See it, check it, measure it</summary>

- A [tour](docs/TOUR.md) in the terminal with 46 checks.
- An [offline lab and arcade](docs/SHOWCASE.md) in the browser: 21 experiments and 16 small games.
- A [four-driver multiplayer replay](docs/SHOWCASE.md#multiplayer-replay).
- Benchmarks for every public method, with results in [docs/PERF.md](docs/PERF.md).

</details>

### What py leaves to other libraries and to you

py only moves things. Its sibling libraries in [Studio](https://github.com/IAFahim/studio) do the rest, and [bond](https://github.com/IAFahim/bond) connects them, so py never depends on them:

| You need | Use |
|---|---|
| Fire that spreads with the wind, heat, ice, wet things and electricity | [bond's Elements](https://github.com/IAFahim/bond/blob/main/docs/ELEMENTS.md), with grid-influence, sv and py. Fire spreads across the ground, not up walls. |
| Health, damage and stats | [sv](https://github.com/IAFahim/sv) |
| Heat maps that crowds and guards can follow | [grid-influence](https://github.com/IAFahim/grid-influence) |
| Things that happen at the right moment | [tl](https://github.com/IAFahim/tl) |
| Animated characters | [com.sa.unity](https://github.com/IAFahim/com.sa.unity) and [sa-motion](https://github.com/IAFahim/sa-motion) |
| Game rules written as sentences | [bond](https://github.com/IAFahim/bond) |
| Buttons and combos | [inp](https://github.com/IAFahim/inp) |

[docs/SYNERGY.md](docs/SYNERGY.md) shows how py shares data with sv, tl, grid-influence, the animation libraries and bond.

These are not in py, or only partly:

- **Water you can see move.** Water is a region with a flat surface. There are no waves or splashes.
- **Lift.** Wind pushes things, but wings don't fly by themselves. You add that force.
- **Gears, pulleys and belts.** No joint links the turning of two bodies.
- **Wind, currents and explosions on characters.** They move bodies, not characters. Set the push in the character's `ExternalAcceleration`.
- **Climbing on moving walls.** Ledges and ropes follow a moving body, but the climb move doesn't. It also needs a wall within 30 degrees of upright.
- **Breaking other shapes.** Only boxes can be cut into pieces for you.
- **Cloth touching itself.** It passes through itself.
- **Long beams from many welded bodies.** They sag under their own weight. Join the parts into one compound shape when they must stay stiff.
- **Freeing shapes.** A shape stays in memory until you dispose the world, so reuse shapes.
- **Drawing, sound and the network connection.**

The exact limits are in [docs/MULTIPLAYER.md](docs/MULTIPLAYER.md#6-known-limits).

## Install

### .NET

py targets `net10.0` and `netstandard2.1`. It is not on nuget.org yet. Clone the repository and add project references to the parts you use:

```xml
<PropertyGroup>
  <AllowUnsafeBlocks>true</AllowUnsafeBlocks>
</PropertyGroup>
<ItemGroup>
  <ProjectReference Include="path/to/py/src/Py/Py.csproj" />
  <ProjectReference Include="path/to/py/src/Py.Character/Py.Character.csproj" />
  <ProjectReference Include="path/to/py/src/Py.Vehicles/Py.Vehicles.csproj" />
</ItemGroup>
```

`Py` is the core (namespace `Py`). `Py.Character` (namespace `Py.Character`) and `Py.Vehicles` (namespace `Py.Vehicles`) are optional. Unsafe code is needed only if you touch py's buffers through pointers, as some examples do.

The projects already have package ids (`Py.Physics`, `Py.Character`, `Py.Vehicles`). If you prefer packages, build them into a local folder and add that folder as a NuGet source:

```sh
dotnet pack src/Py/Py.csproj -c Release -o ~/py-packages
dotnet pack src/Py.Character/Py.Character.csproj -c Release -o ~/py-packages
dotnet pack src/Py.Vehicles/Py.Vehicles.csproj -c Release -o ~/py-packages
```

`Py.Character` and `Py.Vehicles` depend on `Py.Physics`, so pack the core too. Then read [Hosting on .NET](#hosting-on-net-game-servers-tools): one runtime setting makes the first seconds of a server much faster.

### Unity

In Unity, open **Window > Package Manager**, choose **+ > Add package from git URL**, and paste:

```
https://github.com/IAFahim/py.git?path=/unity/com.iafahim.py
```

To work on a local clone, add it to `Packages/manifest.json` instead:

```json
"com.iafahim.py": "file:/path/to/py/unity/com.iafahim.py"
```

What the package needs, from its `package.json` and [docs/UNITY.md](docs/UNITY.md):

| Part | Needs |
|---|---|
| Core, characters, vehicles, Unity.Mathematics bridge, Burst step jobs | Unity 2022.3 or newer. Pulls in `com.unity.burst` 1.8.12, `com.unity.collections` 2.1.4 and `com.unity.mathematics` 1.3.1. |
| Entities glue and authoring components | `com.unity.entities` 1.0 or newer in the project. Its assemblies compile only when it is there. Entities 1.5 needs Unity 6000.0. |
| Unity Physics query backend | `com.unity.physics` 1.0 or newer in the project. Unity Physics 1.5 needs Unity 6000.0. |
| Playground sample | Entities, Entities Graphics, the Input System and a URP project. |

The Editor runs recorded in [docs/UNITY.md](docs/UNITY.md) used Unity 7000.0.0a22 and 7000.0.0a23 on Linux with Entities 7.0.0, Unity Physics 7.0.0 and Burst 2.0.0. The repository's own gate compiles the package against stubs of Unity's APIs in plain .NET. No Editor run on Unity 2022.3 or 6000.x is recorded, so treat those versions as untested.

The package adds the assemblies `Py`, `Py.Character` and `Py.Vehicles`, plus `Py.Unity`, `Py.Unity.Entities`, `Py.Unity.Authoring` and `Py.Unity.Physics`. They are auto-referenced, so scripts in `Assembly-CSharp` see them. If your code has its own assembly definition, add `Py` (and `Py.Character`, `Py.Vehicles`, `Py.Unity.Entities` as needed) to its references.

### One source, two hosts

py is both a normal .NET project and a Unity package, and the physics code is the same in both.

- **One source.** `src/Py`, `src/Py.Character` and `src/Py.Vehicles` are the only copy you edit. They target `net10.0` and `netstandard2.1` and reference nothing from Unity, so `dotnet build`, `dotnet test` and a game server use them directly.
- **The Unity package holds a synced copy.** `tools/sync-unity.sh` copies every `.cs` file from those three folders into `unity/com.iafahim.py/Runtime/`, one `.asmdef` per .NET assembly, and writes `.meta` files with fixed GUIDs so a git URL install works. Run it after any change under `src/`. `SyncTests` in the test suite fails if a copy differs from `src` by one byte.
- **Two files are written per host.** `Host/PyMemory.cs` (allocation) and `Host/StepPool.cs` (worker threads) differ: .NET uses native memory and py's own threads, Unity uses Unity's allocator and Burst job threads. Everything else is shared, and both hosts give the same bits.
- **Unity-only code lives only in the package.** `Py.Unity` (math types), `Py.Unity.Entities`, `Py.Unity.Authoring` and `Py.Unity.Physics` are not in `src/`, so a .NET user never carries them.

[docs/UNITY.md](docs/UNITY.md) explains the sync, the asmdefs and the Burst step in full.

### With Gi in Unity

[Gi](https://github.com/IAFahim/grid-influence) (influence fields) is also engine-free and ships its own Unity package, `com.gi.entities`. It works differently from py: the package holds prebuilt `Gi.dll` files that `unity/build-plugins.sh` builds from Gi's source, not a copy of the source. Its package needs Unity 7000.0.0a22 and Entities, so a project that uses both needs that Unity version. Add both to `Packages/manifest.json`:

```json
"com.iafahim.py": "https://github.com/IAFahim/py.git?path=/unity/com.iafahim.py",
"com.gi.entities": "https://github.com/IAFahim/grid-influence.git?path=/unity/com.gi.entities"
```

Neither package references the other. [docs/SYNERGY.md](docs/SYNERGY.md) shows how py and Gi pass data to each other through bond.

## Quick start in plain .NET

Every C# block in this README is copied from a file that the test suite compiles. `GuideSyncTests` fails if a block here stops matching that code. The .NET examples are in [tests/Py.Examples/Readme.cs](tests/Py.Examples/Readme.cs) and their checks are in [ReadmeTests.cs](tests/Py.Examples/ReadmeTests.cs).

Four ideas cover most of the API:

- A `World` is a struct that holds shapes, bodies and joints in native memory. Create it with `World.Create()` and free it with `Dispose()`.
- A shape (`world.Shapes.AddBox`, `AddSphere`, `AddCapsule`, ...) is geometry. A body places a shape in the world at a `Pose` (rotation `Q`, position `V3`). Both return `int` ids. Boxes take half extents.
- `world.Step()` advances one fixed tick of `world.FixedDelta` seconds (1/60 by default).
- You read results straight from the world, for example `world.Bodies[id].Pose`.

The defaults (4 solver iterations per tick, sleeping on) hold piles, pyramids and short stacks. A tall stack that must stay awake, such as a 20 box tower, wants `world.SolverIterations = 8`: contacts then get stiffer with the substep rate and the tower stands within a few millimetres, at about a third more step time while bodies are awake ([docs/PERF.md](docs/PERF.md), "Tall stacks").

### Drop a ball on a floor

```csharp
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
```

After two seconds the ball rests on the floor at `y = 0.5`. `AddDynamic` takes the mass (1 kg here). Use `AddKinematic` for bodies you move yourself. `Filter.Default` collides with everything; `new Filter(belongsTo, collidesWith, group)` sets layers.

### Cast a ray

```csharp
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
```

A ray goes from a start point to an end point. `RayHit` has `Body`, `Position`, `Normal`, `Fraction` and `Material`. `Step` keeps the broadphase up to date; call `UpdateBroadphase()` when you query before the first step. `CastShape`, `Distance`, `PointDistance` and `OverlapAabb` work the same way.

### Walk a character into a wall

The character controller moves a capsule with collide-and-slide. Here it walks diagonally into a wall and slides along it:

```csharp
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
```

After 90 ticks the capsule stands against the wall (its centre at `z = 2`, half a metre from the wall face) and has kept moving along `x`. Call `characters.Tick` before `world.Step()` every tick. `BasicRules` walks toward `Move` and jumps on `Jump`. Write your own rules struct for your own movement; see [Characters](#characters).

## Using py in Unity

There are two ways to use py in Unity. Pick one per scene.

- **A MonoBehaviour owns a `World`.** Works without Entities. You create bodies in code, step in `FixedUpdate` and copy poses to Transforms. Good for a few dozen bodies and for learning.
- **Entities authoring.** Add py components to GameObjects in a SubScene, give them assets, and the package's systems create and step everything in Burst jobs. No code is needed until you want to drive characters and cars yourself. Needs Entities.

### Option 1: a MonoBehaviour

Put some spheres in the scene, remove their Rigidbody and Collider components if they have any, add this component to an empty GameObject, and drag the spheres into `balls`:

```csharp
public sealed class PyBalls : MonoBehaviour
{
    public Transform[] balls = new Transform[0];
    World world;
    int[] bodies = new int[0];

    void Awake()
    {
        world = World.Create();
        world.FixedDelta = Time.fixedDeltaTime;
        int floor = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
        world.AddStatic(floor, Py.Pose.Identity, Filter.Default);
        int sphere = world.Shapes.AddSphere(V3.Zero, 0.5f);
        bodies = new int[balls.Length];
        for (int i = 0; i < balls.Length; i++)
        {
            Vector3 p = balls[i].position;
            bodies[i] = world.AddDynamic(sphere, new Py.Pose(Q.Identity, new V3(p.x, p.y, p.z)), 1f, Filter.Default);
        }
    }

    void FixedUpdate()
    {
        world.Step();
        for (int i = 0; i < bodies.Length; i++)
        {
            Py.Pose pose = world.Bodies[bodies[i]].Pose;
            balls[i].SetPositionAndRotation(
                new Vector3(pose.pos.x, pose.pos.y, pose.pos.z),
                new Quaternion(pose.rot.x, pose.rot.y, pose.rot.z, pose.rot.w));
        }
    }

    void OnDestroy() => world.Dispose();
}
```

The file starts with `using Py;` and `using UnityEngine;`. Both namespaces have a `Pose`, so write `Py.Pose`. py has its own floor here; Unity's colliders are not seen by py. In the repository this class ([tests/Py.Examples/ReadmeUnity.cs](tests/Py.Examples/ReadmeUnity.cs)) compiles against small stand-ins for `MonoBehaviour`, `Transform`, `Vector3`, `Quaternion` and `Time`, and a test calls `Awake` and `FixedUpdate` the way Unity does. It has not been run inside the Unity Editor. The fuller version, with blocks you can reuse on a server, is in [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md#the-same-scene-in-unity).

`world.Step()` runs the step on the calling thread. `world.Step(workers)` leads it on the main thread and borrows Unity's job threads. On IL2CPP, stepping through Burst jobs is about three times faster (see [Burst and IL2CPP](#burst-and-il2cpp)).

### Option 2: Entities authoring, no code

This needs `com.unity.entities` (and Entities Graphics to see the result).

1. Create assets from **Assets > Create > py**: **World Settings**, **Body**, **Character**, **Vehicle** (and **Platformer** for platformer abilities). Each asset's defaults are py's own defaults.
2. Make a SubScene. Add **Add Component > py > py World** to one GameObject and assign the World Settings asset to its **Settings** field. Keep exactly one py World per Entities world.
3. On each physics object add **py > py Body** and assign a Body asset: static, dynamic or kinematic; box, sphere, capsule or cylinder; mass, friction, bounce and layers. The object's scale scales the shape. The Body inspector can fit the shape to the object's renderers.
4. Add **py > py Character** (placed at the feet) with a Character asset, or **py > py Vehicle** with a Vehicle asset. **py > py Joint** connects two bodies. **py Platformer Zone** and **py Rope Anchor** add water, jump pads, gravity changes and ropes for platformer characters.
5. Press Play. Bakers turn the components into entity data. In `FixedStepSimulationSystemGroup`, `PyWorldBootstrapSystem` creates the world, `PyBodySpawnSystem` adds bodies, `PyCharacterSystem` and `PyVehicleSystem` run the controllers, and `PyStepSystem` steps the world in Burst jobs and copies poses back to `LocalTransform`.

py steps once per Entities fixed step. The bootstrap system sets `World.FixedDelta` to the group's timestep, which is 60 per second by default.

### Drive characters and cars from your own system

Characters read `PyCharacterInput` (`Move`, `Jump`) and write `PyCharacterState` (`Velocity`, `GroundNormal`, `IsGrounded`). Cars read `PyVehicleInput` (`Steering`, `Throttle`, `Brake`, `Handbrake`). A player, an AI or a test can write them. This system makes every character run forward and jump whenever it lands:

```csharp
[UpdateInGroup(typeof(FixedStepSimulationSystemGroup))]
[UpdateBefore(typeof(PyCharacterSystem))]
public partial struct RunnerInputSystem : ISystem
{
    EntityQuery runners;

    public void OnCreate(ref SystemState state)
    {
        runners = state.GetEntityQuery(ComponentType.ReadWrite<PyCharacterInput>(), ComponentType.ReadOnly<PyCharacterState>());
    }

    public void OnUpdate(ref SystemState state)
    {
        var entities = state.EntityManager;
        var list = runners.ToEntityArray(Allocator.Temp);
        for (int i = 0; i < list.Length; i++)
        {
            var landed = entities.GetComponentData<PyCharacterState>(list[i]).IsGrounded;
            var input = entities.GetComponentData<PyCharacterInput>(list[i]);
            input.Move = new float3(0f, 0f, 1f);
            input.Jump = landed;
            entities.SetComponentData(list[i], input);
        }
        list.Dispose();
    }
}
```

The file uses `Py.Unity`, `Unity.Collections`, `Unity.Entities` and `Unity.Mathematics`. `Jump` is a request: it stays set until a fixed step uses it, then `PyCharacterSystem` clears it. This file is [tests/Py.Unity.Check/Samples/ReadmeSystem.cs](tests/Py.Unity.Check/Samples/ReadmeSystem.cs). The gate compiles it against stubs of the Entities API; it has not been run in Unity. For keyboard and gamepad input, start from `PlaygroundInputSystem` in the Playground sample, which reads Input System actions and writes both input components.

For your own jobs that read or change the world, the world pointer is in the `PyWorld` singleton (`PyWorld.Value`). Register your dependency on `PyWorld` and chain `state.Dependency`, as [docs/UNITY.md](docs/UNITY.md#controller-jobs) explains.

### The Playground sample

In the Package Manager, select py, open **Samples** and import **Playground**. Then choose **py Playground > Build Scene**. It makes a scene and a SubScene with a ground, a ramp, crates, balls, a gate on a sprung hinge, a wrecking ball on a rope, a character and a car, and creates the assets in `Settings/`. Press Play: WASD moves the character, Space jumps, the arrow keys drive the car and Right Shift is the handbrake. The sample's [README](unity/com.iafahim.py/Samples~/Playground/README.md) lists which asset changes what.

If a second Play session shows only sky, set **Edit > Project Settings > Editor > Enter Play Mode Settings > When entering Play Mode** to **Reload Code and Scene**. This was seen on the Linux Vulkan Editor of Unity 7000.0.0a23.

### Unity Physics bridge

`Py.Unity` converts py's math types to Unity.Mathematics without copying: `V3` is laid out like `float3`, `Q` like `quaternion` and `Pose` like `RigidTransform`. With Unity Physics installed, `Py.Unity.Physics` adds:

- `UnityPhysicsQueries`: py's query interface (`IQueries`) on a Unity Physics `CollisionWorld`, so the same query code runs against either world.
- `UnityCharacterBodies`: py's character controller moving through a Unity Physics world.
- `UnityWheelGround` and `UnityImpulseSink`: py's vehicles driving on Unity Physics colliders.

In this mode Unity Physics steps its own bodies; py supplies the queries, the character controller and the vehicles. Details are in [docs/UNITY.md](docs/UNITY.md#unity-physics-backend-py_unity_physics).

### Burst and IL2CPP

- `PyStepSystem` and `PyJobs.ScheduleStep(world, workers, dependsOn)` run the whole step as Burst jobs. The recorded runs give the same bits as the managed .NET step at 1 to 64 workers.
- On IL2CPP, step through the jobs. In the recorded Linux players, 10,000 bodies took 19.55 ms per step with `World.Step` on one worker and 6.59 ms through the Burst jobs.
- Compile your own jobs that step or query py with `[BurstCompile(FloatPrecision.High, FloatMode.Strict)]`. `Fast` and `Deterministic` change the results.
- Job threads that help a step spin between phases. By default py leaves one job thread free (`PyWorld.Workers = 0`), and an idle helper gives its thread back after `StepHelpers.IdleSpins` spins; see [docs/UNITY.md](docs/UNITY.md#burst).
- The `CallCountingDelayMs` setting below is for .NET hosts only. It does not affect IL2CPP or Burst.

### Determinism and rollback in Unity

- The step is plain C#, so a Unity client and a .NET server can run the same simulation. The recorded CoreCLR and IL2CPP players matched the .NET golden scenarios.
- `World.Capture` and `World.Restore` save and load the whole native world (see [Multiplayer and rollback](#multiplayer-and-rollback)). Joints authored with **py Joint** live in ECS components, not in the world snapshot; save those components too.
- Entity order can differ between machines. Give replicated actors a `PySpawnOrder` with the same `Value` on every host so py assigns the same body ids.
- Compare the full `World.Digest()` each tick to find a desync. Matching visible positions is not enough.

### Export a physics scene

With Entities installed, open the authoring scene (or the SubScene itself) and make it active in Edit Mode. Give it one configured py World. Use unique GameObject names within each py component kind. Choose **Tools > py > Export scene JSON** and select a JSON file. The optional Studio authoring tool offers **Py physics scene** and stages `physics.json` with the same writer. Repeat the export after edits.

[Version 1](unity/com.iafahim.py/Py.Unity.Export.Tests/ledge.json) uses UTF-8, case-sensitive fields and numeric enums. Read `World` for capacity, gravity, solver iterations and substeps. Keep each list in hierarchy order. Treat `Id` as an ordinal, case-sensitive key within its list. Renaming changes the key. Poses use world metres and xyzw rotations. `Bodies[].Definition` holds the scaled shape, material, filter, mass and starting motion. Shape 0 uses box half extents, 1 sphere radius in x, 2 capsule radius and half segment in x/y, 3 cylinder radius and half height in x/y. Modes 0, 1 and 2 are static, dynamic and kinematic.

Resolve joint `BodyA` and `BodyB` against the body IDs. Use the converted local frames, limits, break impulse and drive values in metres, radians and seconds. Rope joints use distance limits. An anchor's `Point` is body-local when `Body` is set and world-space when empty. `Characters` contains capsule, control and optional platformer settings. `Zones` carries world regions, filters and effects. `Vehicles` contains chassis and engine settings, ordered wheels and a local table of torque samples, forward gears and reverse. The spec's offsets are zero-based within that vehicle.

The host supplies tick length, controls, rendering, runtime state and code-created content. Export one active scene at a time. Enable all py components, repair missing references and keep linked bodies in that scene. See the [portable binding test](tests/Py.Tests/AuthoringExportTests.cs) for a .NET host that reads a scaled box and checks ray hits and layer filtering with the core.

<details>
<summary>Load an exported scene in .NET</summary>

Uses `System.Text.Json`. This minimal loader reads world settings and static box bodies from a Version 1 export such as [ledge.json](unity/com.iafahim.py/Py.Unity.Export.Tests/ledge.json).

```csharp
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
```

[See the test](tests/Py.Examples/ShowcaseTests.cs#L533)

</details>

## Characters

`Py.Character` is a kinematic collide-and-slide controller after Unity's Character Controller package: grounding, steps, slopes, ground snapping, moving platforms and pushing dynamic bodies. Your movement code is a struct that implements `ICharacterRules`; most methods can forward to `CharacterDefaults`, and `CharacterControl` has ready ground, air and jump moves. [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md#7-characters-built-from-blocks) builds a double jump and a sprint step by step. `PlatformerSystem` adds wall runs, ledges, dash, gliding, swimming and ropes ([docs/MULTIPLAYER.md](docs/MULTIPLAYER.md#31-characters-and-the-platformer-layer)).

## Vehicles

`Py.Vehicles` has wheel casts, suspension, tyre friction, an engine and a gearbox, after Unity Vehicles. `VehicleSim` holds a world and its cars; set `sim.Inputs[car]` and call `sim.Step()`. [Cars.Build and Cars.Drive](tests/Py.Examples/Netcode.cs) set up and drive a car with the `VehiclePresets.Car` preset. Tuning is in [docs/vehicles.md](docs/vehicles.md).

## Timelines

Games built on timelines drive py with four blocks: one-tick impulses and jumps (`SetVelocityAlong`, `Kicks`), forces and accelerations held while a clip plays (`AddForce`, `AddAcceleration`), held velocities, and scoped overrides (`Scopes`) that change a layer, mask, mode, gravity, damping, material, mass or character setting and restore it when the clip ends, is stopped, is seeked past or is rolled back. Overlapping overrides stack in a fixed order and restore the right value in any end order. A clip holds its override every tick, so it lapses one tick after the clip stops:

```csharp
public static void Ghost(ref Scopes scopes, ulong clip, int body, long tick)
{
    scopes.Begin(clip, body, ScopeSlots.CollidesWith, ScopeOp.AndNot, Wall, until: tick + 1);
}
```

py does not reference tl; the clips and kinds that drive these blocks live in bond. [docs/TIMELINE.md](docs/TIMELINE.md) has the semantics, the slots, rollback and costs.

## Multiplayer and rollback

The whole world fits in one byte buffer. These two blocks are all a rollback needs:

```csharp
public static byte[] Save(in World world)
{
    var bytes = new byte[world.SnapshotSize];
    fixed (byte* p = bytes) world.Capture(p);
    return bytes;
}

public static void Load(ref World world, byte[] bytes)
{
    fixed (byte* p = bytes) world.Restore(p);
}
```

Save at a tick, play on, and when a late input arrives, load and replay with it: the result has the same `Digest()` as a run that had the input in time ([RewindBlocks.LateInput](tests/Py.Examples/Start.cs) checks this). Shapes are not in the snapshot, so build them in the same order on every machine. `CharacterSystem`, cloth and projectiles have their own capture and restore; save them with the world. In a real game, keep a ring of snapshots instead of a new `byte[]` per save.

[docs/MULTIPLAYER.md](docs/MULTIPLAYER.md) covers lockstep rollback, server-authoritative prediction, snapshot deltas, quantised state, lag compensation and interpolation, with compiled examples. For a shared moving platform, start with [PlatformRollback.cs](tests/Py.Examples/PlatformRollback.cs). `dotnet run -c Release --project tools/Py.Replay` records a [four-driver multiplayer replay](docs/SHOWCASE.md#multiplayer-replay) over real loopback UDP.

## Performance

Some numbers, with their conditions:

- **py against Unity Physics** in one Unity player ([benchmarks/Py.Unity.Bench](benchmarks/Py.Unity.Bench/README.md)): a 1,000 box pile steps in 1.01 ms against 2.27 ms on one thread; 100,000 raycasts take 22.4 ms against 50.7 ms. Unity Physics is faster on joint chains and scales better past four threads (10,000 boxes on 32 threads: 2.9 ms against py's 4.4 ms).
- **Sleeping**: a settled pile of 1,000 boxes costs 0.05 ms per step.
- **Warm .NET host** on a 4-core Xeon: 1,000 boxes at 2.2 ms per step, 2,000 characters at 2.1 ms per frame, 1,000 vehicles at 0.9 ms per frame.

The measured warm paths allocate no managed memory. [docs/PERF.md](docs/PERF.md) has every measurement with its method, and [docs/AUDIT.md](docs/AUDIT.md) the allocation tests. A new peak in contacts or bodies can grow native buffers.

## Determinism

The same inputs give the same bits on every host and worker count. The recorded golden scenarios in `tests/Py.Tests/Golden` match on x64 and ARM64, in .NET (with and without SIMD), in Unity CoreCLR and IL2CPP players, and under Burst, on 1 to 8 workers. [docs/ARM.md](docs/ARM.md) is the ARM64 run and how to repeat it.

To keep your game deterministic:

- Step with a fixed `FixedDelta`. Never pass a frame time.
- Change the world between steps, in a fixed order (for example players by id).
- Use `M.Sin`, `M.Cos`, `M.Atan2` and `M.Sqrt` for math that feeds the simulation, not `MathF`.
- Keep per-character state in buffers you save with the world, not in statics.

## Play and inspect py

- **In a terminal, with only .NET:** `dotnet run -c Release --project tools/Py.Tour` runs the [py tour](docs/TOUR.md), twelve stops that each print what happened and PASS or FAIL. The doc has a recorded run to compare with.
- **In a browser:** build the [offline lab and arcade](docs/SHOWCASE.md) as below.
- **In Unity:** import the Playground sample from the package's Samples tab and choose **py Playground > Build Scene** ([sample README](unity/com.iafahim.py/Samples~/Playground/README.md)).

Build the [offline lab and arcade](docs/SHOWCASE.md) with `cd tools/Py.Showcase && npm ci && npm run build`, then open `dist/Py-Showcase.html` in a browser. It holds 47 recordings across 21 experiments and 16 physics games, run by the C# simulation through WebAssembly. Its Unity tab walks through the Playground sample.

## Hosting on .NET (game servers, tools)

Add this to the project that runs py (the app, not the library):

```xml
<ItemGroup>
  <RuntimeHostConfigurationOption Include="System.Runtime.TieredCompilation.CallCountingDelayMs" Value="0" />
</ItemGroup>
```

By default .NET waits for 100 ms without any new method being compiled before it recompiles hot methods with full optimisation, and a busy app keeps compiling new methods, so py's step can run on first-pass code for seconds. Measured on a 4-core Xeon: 1,000 boxes 14.3 to 2.2 ms per step, 2,000 characters 17.4 to 2.1 ms per frame and 1,000 vehicles 7.5 to 0.9 ms per frame over the first seconds of a run; once everything is optimised the two settings run at the same speed and give the same bits. `DOTNET_TC_CallCountingDelayMs=0` in the environment does the same. NativeAOT (`-p:PyAot=true` in `tools/Py.Golden`) needs no JIT at all. Unity (IL2CPP, Burst) is not affected. py's own benchmarks, tools and tests set it in `Directory.Build.targets`.

## Build and test

```sh
dotnet build py.slnx -c Release
dotnet test py.slnx -c Release
dotnet test tests/Py.Tests -c Release -p:PyNetStandard=true
```

The README examples alone: `dotnet test tests/Py.Examples -c Release`.

## More docs

- [docs/TOUR.md](docs/TOUR.md): one command that shows and checks what py can do.
- [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md): short recipes for bodies, joints, queries, characters, items on bones, ropes and rollback.
- [docs/UNITY.md](docs/UNITY.md): how the Unity package is built, synced, tested and verified.
- [docs/MULTIPLAYER.md](docs/MULTIPLAYER.md): netcode models and gameplay physics with compiled examples.
- [docs/MECHANICS.md](docs/MECHANICS.md): pick building blocks by player action.
- [docs/TIMELINE.md](docs/TIMELINE.md): physics building blocks for timelines: impulses, forces, held velocities and scoped overrides with restore and rollback.
- [docs/PERF.md](docs/PERF.md) and [docs/ARM.md](docs/ARM.md): performance and cross-platform determinism runs.
- [PLAN.md](PLAN.md): the plan to production readiness. [docs/ref](docs/ref): write-ups of the Unity packages py follows.
