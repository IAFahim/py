# py

py is a deterministic physics library for games, written in plain C#. It has rigid bodies, joints, queries, a character controller and vehicles. The same inputs give the same bits on every machine, so you can use it for rollback and server-authoritative multiplayer. It does not depend on any engine: it runs in a .NET game server, a tool or a test, and a thin Unity package (`unity/com.iafahim.py`) runs the same source in Unity, with Burst jobs and optional Entities and Unity Physics support. It is for programmers who want physics they can step, save, restore and replay themselves.

py is at version `0.1.0-alpha.1`. Expect API changes.

To see it work before you read further, run `dotnet run -c Release --project tools/Py.Tour` from a clone. In under ten seconds the [py tour](docs/TOUR.md) shows 1,000 crates giving the same bits on 1 to 8 threads, a rewind that replays exactly, step times at scale, every shape kind, queries, events, joints, ragdolls, water, explosions, breakable walls, a crowd of characters, platformer moves, a predicted car over a lossy link and a fleet of cars, and checks each result.

- [Install](#install), [one source in .NET and Unity](#one-source-two-hosts), [with Gi in Unity](#with-gi-in-unity)
- [Quick start in plain .NET](#quick-start-in-plain-net)
- [Using py in Unity](#using-py-in-unity)
- [Characters](#characters), [vehicles](#vehicles), [multiplayer and rollback](#multiplayer-and-rollback)
- [Performance](#performance), [determinism](#determinism), [see it run](#play-and-inspect-py)
- [Hosting on .NET](#hosting-on-net-game-servers-tools), [build and test](#build-and-test), [more docs](#more-docs)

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

[Version 1](unity/com.iafahim.py/Tests/Editor/ledge.json) uses UTF-8, case-sensitive fields and numeric enums. Read `World` for capacity, gravity, solver iterations and substeps. Keep each list in hierarchy order. Treat `Id` as an ordinal, case-sensitive key within its list. Renaming changes the key. Poses use world metres and xyzw rotations. `Bodies[].Definition` holds the scaled shape, material, filter, mass and starting motion. Shape 0 uses box half extents, 1 sphere radius in x, 2 capsule radius and half segment in x/y, 3 cylinder radius and half height in x/y. Modes 0, 1 and 2 are static, dynamic and kinematic.

Resolve joint `BodyA` and `BodyB` against the body IDs. Use the converted local frames, limits, break impulse and drive values in metres, radians and seconds. Rope joints use distance limits. An anchor's `Point` is body-local when `Body` is set and world-space when empty. `Characters` contains capsule, control and optional platformer settings. `Zones` carries world regions, filters and effects. `Vehicles` contains chassis and engine settings, ordered wheels and a local table of torque samples, forward gears and reverse. The spec's offsets are zero-based within that vehicle.

The host supplies tick length, controls, rendering, runtime state and code-created content. Export one active scene at a time. Enable all py components, repair missing references and keep linked bodies in that scene. See the [portable binding test](tests/Py.Tests/AuthoringExportTests.cs) for a .NET host that reads a scaled box and checks ray hits and layer filtering with the core.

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

## What it holds

- **Core** (`src/Py`): math with deterministic trig, shapes (sphere, capsule, box, cylinder, convex hull, triangle, quad, mesh, heightfield, compound), collision filters, per-triangle mesh surfaces, material-pair overrides for friction and restitution, a BVH broadphase, and queries (raycast, shape cast, signed point and shape distances, overlap) with GJK and EPA.
- **Characters** (`src/Py.Character`): kinematic collide-and-slide, grounding, steps, slopes, ground snapping, moving platforms, and pushing other bodies.
- **Vehicles** (`src/Py.Vehicles`): wheel casts, suspension, tyre friction, engine and gearbox.
- **Rigid bodies** (`World.Step`): swept pair finding, contact manifolds, a soft-step solver with friction, restitution and warm starting, speculative contacts, joints (ball, distance and rope, hinge with limits and motor, prismatic, cone-twist, fixed, breakable, ball drives, force-limited grab drives), and contact and trigger events.
- **Time**: everything steps by tick. Layer and mode spans (for example "hurt box active from tick 10 to 20") are a pure function of the tick, so rewind and resimulation give the same bits as a straight run.
- **Gameplay**: [powered ragdolls](docs/GETTING_STARTED.md#power-a-ragdoll-from-animation) with per-bone drives and physical hit reactions, water, wind, gravity zones and explosions, projectiles and bullet bodies, destruction, ropes and cloth, dynamic triangle meshes, and a platformer layer.
- **Netcode**: snapshots and deltas, quantised body state with relevancy, lag compensation, render interpolation and error smoothing, and a tested client/server prediction loop for cars.

To pick blocks by player action, see [docs/MECHANICS.md](docs/MECHANICS.md).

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
