# Getting started with py

This guide shows how to write game code with py, one small recipe at a time. Each recipe is a few short functions ("blocks") that do one thing: add a crate, cast a ray, hang a chain. You build a game by calling the blocks you need from your own loop. Nothing in py is a hidden system that runs on its own: if you did not call it, it did not happen.

Every code block below is copied from [`tests/Py.Examples/Start.cs`](../tests/Py.Examples/Start.cs) and [`UnityScene.cs`](../tests/Py.Examples/UnityScene.cs). The gate compiles them, runs each recipe in [`StartTests.cs`](../tests/Py.Examples/StartTests.cs), and `GuideSyncTests` fails if a block here stops matching the code there. So every snippet compiles and runs against the current API.

When you have the basics, [MULTIPLAYER.md](MULTIPLAYER.md) goes deeper on netcode, vehicles, ragdolls, water, projectiles and performance, and [UNITY.md](UNITY.md) explains how the Unity package is built.

## Contents

1. [The idea in one minute](#1-the-idea-in-one-minute)
2. [Add py to a project](#2-add-py-to-a-project)
3. [A first scene](#3-a-first-scene)
4. [Bodies and shapes](#4-bodies-and-shapes)
5. [Joints](#5-joints)
6. [Queries and hit checks](#6-queries-and-hit-checks)
7. [Characters, built from blocks](#7-characters-built-from-blocks)
8. [Attaching items to bones](#8-attaching-items-to-bones)
9. [Ropes and chains](#9-ropes-and-chains)
10. [Rollback and multiplayer](#10-rollback-and-multiplayer)
11. [Rules to remember](#11-rules-to-remember)

## 1. The idea in one minute

- A **`World`** is a plain struct that holds everything: shapes, bodies, joints. Make it with `World.Create()` and free it with `world.Dispose()`.
- A **shape** is geometry (`world.Shapes.AddBox`, `AddSphere`, `AddCapsule`, ...). It returns an `int` id. One shape can be used by many bodies.
- A **body** puts a shape in the world at a `Pose` (rotation `Q` plus position `V3`). It is static (never moves), dynamic (moved by physics) or kinematic (moved by you). Adding one returns an `int` id.
- **`world.Step()`** moves time forward by one fixed tick (`world.FixedDelta`, 1/60 s by default).
- You read results straight from the buffers: `world.Bodies[id].Pose`, `world.Motions[id].Linear`.

That is the whole loop: build once, then every tick apply inputs, `Step()`, read poses.

## 2. Add py to a project

**Unity.** Open Package Manager, choose "Add package from git URL", and paste:

```
https://github.com/IAFahim/py.git?path=/unity/com.iafahim.py
```

That gives you the `Py`, `Py.Character` and `Py.Vehicles` assemblies (plus a bridge to Unity.Mathematics, and optional Entities and Unity Physics glue when those packages are installed). Reference `Py` (and `Py.Character` if you use characters) from your own assembly definition. Unity 2022.3 or newer; the Entities and Unity Physics parts need Unity 6000.0 or newer. See [UNITY.md](UNITY.md) for details.

**Plain .NET** (a game server, a tool, tests). Reference the projects in `src/` from your `.csproj`, and allow unsafe code, because py hands out pointers to its buffers:

```xml
<PropertyGroup>
  <AllowUnsafeBlocks>true</AllowUnsafeBlocks>
</PropertyGroup>
<ItemGroup>
  <ProjectReference Include="path/to/py/src/Py/Py.csproj" />
  <ProjectReference Include="path/to/py/src/Py.Character/Py.Character.csproj" />
</ItemGroup>
```

Also read "Hosting on .NET" in the [README](../README.md): one runtime setting makes the first seconds of a server much faster.

## 3. A first scene

Start with three blocks: make a world, add a ground, add a crate. They are plain C#, so they run the same in Unity, on a server and in a test.

```csharp
public static World CreateWorld(float dt)
{
    var world = World.Create();
    world.FixedDelta = dt;
    return world;
}

public static int AddGround(ref World world)
{
    int slab = world.Shapes.AddBox(new V3(0f, -0.5f, 0f), new V3(50f, 0.5f, 50f), Q.Identity);
    return world.AddStatic(slab, Pose.Identity, Filter.Default);
}

public static int AddCrate(ref World world, V3 at, float halfSize)
{
    int box = world.Shapes.AddBox(V3.Zero, new V3(halfSize), Q.Identity);
    return world.AddDynamic(box, new Pose(Q.Identity, at), 1f, Filter.Default);
}

public static Pose PoseOf(in World world, int body) => world.Bodies[body].Pose;
```

Boxes take half extents: `new V3(0.5f)` is a 1 m cube. Note `ref World`: `World` is a struct, so blocks that change it take it by `ref`, and blocks that only read it take it by `in`.

Run it:

```csharp
var world = CreateWorld(1f / 60f);
try
{
    AddGround(ref world);
    int crate = AddCrate(ref world, new V3(0f, 5f, 0f), 0.5f);
    for (int t = 0; t < ticks; t++) world.Step();
    return PoseOf(world, crate).pos.y;
}
finally
{
    world.Dispose();
}
```

After four seconds the crate rests on the ground at `y = 0.5`.

### The same scene in Unity

A `MonoBehaviour` owns the world, steps it in `FixedUpdate` and copies poses onto Transforms. Put some cubes in the scene, add this component to an empty GameObject and drag the cubes into `crates`:

```csharp
public sealed class PyScene : MonoBehaviour
{
    public Transform[] crates = new Transform[0];
    World world;
    int[] bodies = new int[0];

    void Awake()
    {
        world = FirstScene.CreateWorld(Time.fixedDeltaTime);
        FirstScene.AddGround(ref world);
        bodies = new int[crates.Length];
        for (int i = 0; i < crates.Length; i++)
        {
            Vector3 p = crates[i].position;
            bodies[i] = FirstScene.AddCrate(ref world, new V3(p.x, p.y, p.z), 0.5f);
        }
    }

    void FixedUpdate()
    {
        world.Step();
        for (int i = 0; i < bodies.Length; i++)
        {
            Py.Pose pose = FirstScene.PoseOf(world, bodies[i]);
            crates[i].SetPositionAndRotation(
                new Vector3(pose.pos.x, pose.pos.y, pose.pos.z),
                new Quaternion(pose.rot.x, pose.rot.y, pose.rot.z, pose.rot.w));
        }
    }

    void OnDestroy() => world.Dispose();
}
```

The file starts with `using Py;`, `using UnityEngine;` and `using` the namespace of your blocks (put the three blocks above in a `public static class FirstScene`). Both `Py` and `UnityEngine` have a `Pose`, which is why the loop writes `Py.Pose`. Give the cubes no Rigidbody: py moves them now. In the plain .NET gate this file compiles against small stand-ins for `MonoBehaviour`, `Transform`, `Vector3`, `Quaternion`, `Pose` and `Time` (bottom of `UnityScene.cs`, including `UnityEngine.Pose` so that a bare `Pose` fails to compile there just as it would in Unity), and the test calls `Awake` and `FixedUpdate` the way Unity does. For many bodies, the ECS path (`PyStepSystem`, see [UNITY.md](UNITY.md)) copies poses in Burst jobs instead.

## 4. Bodies and shapes

Each block adds one kind of thing and returns its body id. Shapes are made in the body's local space: a capsule from its feet to its head, a hull from its points.

```csharp
public static int AddBall(ref World world, V3 at, float radius, float mass)
{
    int shape = world.Shapes.AddSphere(V3.Zero, radius);
    return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
}

public static int AddPill(ref World world, V3 at, float radius, float height, float mass)
{
    int shape = world.Shapes.AddCapsule(new V3(0f, radius, 0f), new V3(0f, height - radius, 0f), radius);
    return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
}
```

A convex hull wraps a set of points, which is the right shape for rocks and debris:

```csharp
public static int AddRock(ref World world, V3 at, float mass)
{
    ReadOnlySpan<V3> points = stackalloc V3[]
    {
        new V3(-0.5f, 0f, -0.4f), new V3(0.6f, 0f, -0.3f), new V3(0f, 0f, 0.6f),
        new V3(-0.3f, 0.5f, 0f), new V3(0.3f, 0.6f, 0.1f), new V3(0f, 0.9f, -0.1f),
    };
    int shape = world.Shapes.AddConvexHull(points);
    return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
}
```

A compound glues shapes into one body, here a table top on four legs. Note that the leg shape is made once and used four times:

```csharp
public static int AddTable(ref World world, V3 at, float mass)
{
    int top = world.Shapes.AddBox(V3.Zero, new V3(1f, 0.05f, 0.6f), Q.Identity);
    int leg = world.Shapes.AddBox(V3.Zero, new V3(0.05f, 0.4f, 0.05f), Q.Identity);
    ReadOnlySpan<ChildShape> parts = stackalloc ChildShape[]
    {
        new ChildShape { Shape = top, Local = new Pose(Q.Identity, new V3(0f, 0.85f, 0f)) },
        new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.9f, 0.4f, -0.5f)) },
        new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.9f, 0.4f, -0.5f)) },
        new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(-0.9f, 0.4f, 0.5f)) },
        new ChildShape { Shape = leg, Local = new Pose(Q.Identity, new V3(0.9f, 0.4f, 0.5f)) },
    };
    int shape = world.Shapes.AddCompound(parts);
    return world.AddDynamic(shape, new Pose(Q.Identity, at), mass, Filter.Default);
}
```

Other shapes: `AddCylinder`, `AddTriangle`, `AddMesh` and `AddHeightfield` for level geometry, `AddClosedMesh` for a dynamic triangle mesh (see MULTIPLAYER.md 3.8).

**Materials** set friction and bounce. Add one, then give its id to a body (as the last argument of `AddDynamic`, or later through `world.BodyRef(id).Material`):

```csharp
public static ushort AddBouncy(ref World world)
{
    var bouncy = Material.Default;
    bouncy.Restitution = 0.8f;
    bouncy.Friction = 0.2f;
    return world.AddMaterial(bouncy);
}
```

**Kinematic bodies** are moved by you and push dynamic bodies out of the way. Give them a velocity and the step moves them; they make good platforms, doors and elevators:

```csharp
public static int AddMovingPlatform(ref World world, V3 at, V3 velocity)
{
    int slab = world.Shapes.AddBox(V3.Zero, new V3(2f, 0.1f, 2f), Q.Identity);
    int platform = world.AddKinematic(slab, new Pose(Q.Identity, at), Filter.Default);
    world.MotionRef(platform).Linear = velocity;
    return platform;
}
```

**Pushing things.** Don't add to velocities inside gameplay code scattered across the frame. Queue a `Push`; the next `Step` applies it once and clears it. `VelocityChange` ignores mass, `Impulse` respects it, and `Force` and `Torque` act over the step:

```csharp
public static void Kick(ref World world, int body, V3 velocityChange) =>
    world.AddPush(new Push { Body = body, VelocityChange = velocityChange });

public static void Shove(ref World world, int body, V3 impulse) =>
    world.AddPush(new Push { Body = body, Impulse = impulse });
```

Other things you can do to a body: `world.Remove(id)`, `world.SetMass(id, mass)`, `world.SetStaticPose(id, pose)` for a static body you move rarely, `world.SetBullet(id, true)` for small fast bodies, and `world.Wake(id)` if it fell asleep.

To cap a body's speed, set `world.MotionRef(id).MaxLinearSpeed` in metres per second or `world.BodyRef(id).MaxAngularSpeed` in radians per second. Each step clamps the velocity after damping and before the solver. The angular cap is off at 0, which is the default, and costs nothing while it is off. Use it on small, fast-spinning bodies that would tunnel through thin contacts or make a joint chain jitter. Snapshots and rollback keep both caps.

Removing a body retires its queued pushes, forces, torques, mode spans and cached contact impulses. The joint slots stay in place, disabled with both endpoints cleared. Removing a support wakes its sleeping partners. Reusing a slot with `AddDynamic` or `Revive` starts a new lifetime. Attach fresh joints and queue new inputs after spawning. If a replacement immediately touches the same partner, the next tick reports the previous pair's `Leave` followed by the new pair's `Enter`. Events carry numeric IDs, so keep an ownership history when routing them to game objects.

### Change a collider on a physics tick

Create both shapes and materials before the first snapshot. Choose one at a tick boundary after all earlier jobs have finished. This example switches a barrier between two existing shapes.

```csharp
public static bool SetBarrier(ref World world, int body, int open, int closed, ushort surface, bool raised) =>
    world.TrySetCollider(body, raised ? open : closed, surface, Filter.Default);
```

`TrySetCollider` returns false for a missing or dead body, an invalid shape index or an unknown material. Repeating an unchanged assignment succeeds without waking the body. A replacement preserves the body ID, pose and reporting flags. A dynamic body keeps its mass, linear velocity and world spin. Its centre of mass and inertia follow the new shape. A kinematic body keeps its driven pivot. The supplied filter becomes the base filter. An active `ModeSpan` with `ReplaceFilter` takes precedence until it ends.

`Step` refreshes the broadphase. For queries between editing and stepping, call `world.UpdateBroadphase()` once after the edits. Enable `BodyFlags.ReportContacts` or `BodyFlags.ReportTriggers` on a participant to receive events. When a touching pair switches between a solid contact and a trigger, it reports a leave for the old response followed by an enter for the new one. The world snapshot stores the selected shape index, material and filter. Replay uses the same preloaded shape collection.

For a filter-only edit, copy the current body with `var b = world.Bodies[id]` and call `world.TrySetCollider(id, b.Shape, b.Material, filter)`. This updates the base filter, respects active filter spans and invalidates layered pruning until refresh.

A writable `world.BodyRef(id)` aliases the body slot across steps while its storage and identity stay stable, including when you enable layering later. A same-storage restore keeps filter tracking for surviving slots. Reacquire after any change to storage, slot identity or roster. Take fresh read copies after restoring, growing or rebuilding the world. Release all references before disposal. Edit between jobs. The first acquisition for a slot disables pruning until refresh. Layered tree walks check up to 512 exposed dynamic filters per batch. With more exposures the tree treats the affected branches conservatively or uses the plain walk. A uniform ray batch that can hit a single static target may also scan live dynamic layer bits to rule out the entire dynamic tree. Direct buffer writes require `UpdateBroadphase()` before queries.

A read copy of `World` shares body storage and filter checks through a refit. Keep one owner for updates and disposal. Obtain fresh copies after structural changes, tree rebuilds, restore or buffer relocation.

### Give terrain and compound children different surfaces

Register a world material for each surface. Pass one material ID per index triplet to `AddMesh` or `AddClosedMesh`, one per cell to `AddHeightfield`, or one per child to `AddCompound`. An empty span or a zero ID inherits the material on the body. Contacts use the resulting friction and restitution, and query hits report the effective ID for wheel grip tables and character material tags.

```csharp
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
```

For a heightfield of `sizeX` by `sizeZ` samples, supply `(sizeX - 1) * (sizeZ - 1)` IDs. Order cells by row along Z, with X increasing within each row. Both triangles of a cell use the same material, and their hit keys are `2 * cellIndex` and `2 * cellIndex + 1`. For example, `world.Shapes.AddHeightfield(heights, 3, 2, scale, new ushort[] { iceId, grassId })` paints the first cell ice and the second grass.

For a compound, supply materials in the same order as the `ChildShape` span. The hit key is the immediate child's index. For example, `world.Shapes.AddCompound(children, new ushort[] { 0, metalId })` creates a two-child crate whose first child inherits the crate material and whose second uses metal.

Assign `rubberId` to the body whose contacts should use the rubber and ice override. `SetMaterialPair` sets friction and restitution for either ordering of those IDs. Missing pairs use the two materials' combine policies. Use `TryGetMaterialPair` to read an override and `RemoveMaterialPair` to restore the combine policies. Change overrides between ticks after the current jobs finish. World snapshots capture the overrides. The builders copy surface IDs into the shape asset, which must be available for rollback and pose-history queries.

Use the same collision response for the body and its surface materials. The body's response and filters govern broad-phase admission and contact events.

## 5. Joints

A joint links two bodies, or a body and the world (`Joint.World`). Anchors and frames are in each body's local space; for `Joint.World` they are world positions. Make the joint with a `Joint.*` builder, change any field you like, then `world.AddJoint` it.

A servo with a target between its stops follows the allowed interval even when the shorter arc crosses a stop. Use angles in radians between `-M.Pi` and `M.Pi`. An unrestricted servo takes the shortest arc.

A door is a **hinge** with limits. A hinge turns about its frame's X axis, so the frame is turned to point X up:

```csharp
public static int AddDoor(ref World world, V3 hingeAt, float swing)
{
    int panel = world.Shapes.AddBox(new V3(0.5f, 0f, 0f), new V3(0.5f, 1f, 0.05f), Q.Identity);
    int door = world.AddDynamic(panel, new Pose(Q.Identity, hingeAt), 10f, Filter.Default);
    var upright = new Pose(M.AxisAngle(V3.Forward, M.HalfPi), V3.Zero);
    world.AddJoint(Joint.Hinge(door, upright, Joint.World, new Pose(upright.rot, hingeAt), -swing, swing));
    return door;
}
```

A hanging lamp is a **ball** joint: the point stays put, the body turns freely around it:

```csharp
public static int AddLamp(ref World world, V3 ceiling, float cord)
{
    int bulb = world.Shapes.AddSphere(V3.Zero, 0.15f);
    int lamp = world.AddDynamic(bulb, new Pose(Q.Identity, ceiling - new V3(0f, cord, 0f)), 1f, Filter.Default);
    world.AddJoint(Joint.Ball(lamp, new V3(0f, cord, 0f), Joint.World, ceiling));
    return lamp;
}
```

A **fixed** joint welds two bodies where they are now. With `BreakImpulse` set, it snaps when a single step pushes it harder than that, and `Broken` tells you it did:

```csharp
public static int Weld(ref World world, int body, int to, float breakImpulse)
{
    var at = world.Bodies[body].Pose;
    var frameB = to == Joint.World ? at : world.Bodies[to].Pose.Inverse() * at;
    var weld = Joint.Fixed(body, Pose.Identity, to, frameB);
    weld.BreakImpulse = breakImpulse;
    return world.AddJoint(weld);
}

public static bool IsBroken(in World world, int joint) => world.Joints[joint].Broken != 0;
```

The test hangs a sign on a weld that holds its weight, kicks it, and checks that it broke. Also available: `Joint.Distance` and `Joint.Rope` (section 9), `Joint.Prismatic` (slides along X, with limits and a motor), `Joint.ConeTwist` (shoulders and hips; the ragdoll uses it), a hinge motor (`EnableMotor`, `MotorSpeed`, `MaxMotorTorque`) and a ball-joint drive toward a target rotation (`EnableDrive`, `Drive`).

### Grab, carry or tow a body

A **grab** pulls a body-local point toward a target using a spring and damper. The body still collides, and a grip away from its center can turn it. Use stiffness in N/m, damping in N·s/m and maximum force in N. Under gravity the grip settles below the target, and a cap below the body's weight cannot lift it. A cap of zero disables the pull.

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

Call `SetGrabTarget` before each simulation tick. With `Joint.World`, the target is a world point. With a kinematic or dynamic second body, it is a point in that body's local space. A dynamic second body feels the opposite pull. Use the optional angular drive to hold a world rotation or a rotation relative to the second body, with stiffness in N·m/rad, damping in N·m·s/rad and a torque cap in N·m. Omit the drive to let the object rotate freely.

A changed target wakes sleeping endpoints. `RemoveGrab` wakes them and disables the joint slot, preserving other joint indices. Both methods return `false` if the index does not identify an active grab. Snapshots include the target and both warm-start impulses.

## 6. Queries and hit checks

Queries ask the world a question without changing it. They use the broadphase, which `Step` keeps up to date; if you add bodies and query before the first step, call `world.UpdateBroadphase()` first. Every query takes a `Filter` (section 11) and can ignore one body, usually yourself.

**Is there ground under me?** A ray from a point downward:

```csharp
public static bool GroundBelow(in World world, V3 from, float maxDrop, out RayHit hit) =>
    world.CastRay(new RayInput(from, from - new V3(0f, maxDrop, 0f), Filter.Default), out hit);
```

`RayHit` gives the `Body`, `Position`, `Normal`, `Fraction` (0 at the start, 1 at the end) and `Material` of the closest hit.

**Can I see it?** Cast toward the target, ignoring yourself; you can see it if nothing is hit or the first thing hit is the target:

```csharp
public static bool CanSee(in World world, V3 eye, int target, int self)
{
    var at = world.Bodies[target].Pose.pos;
    if (!world.CastRay(new RayInput(eye, at, Filter.Default, self), out RayHit hit)) return true;
    return hit.Body == target;
}
```

**Everything along a line** (a piercing shot). A collector decides which hits to keep: `ClosestCollector`, `AnyCollector` (stops at the first, cheapest for "is anything there"), or `AllCollector` into a `Buf` you own. The buffer may grow, so hand back the collector's copy:

```csharp
public static int AllAlongRay(in World world, V3 from, V3 to, ref Buf<RayHit> hits)
{
    var all = new AllCollector<RayHit>(1f, hits);
    world.CastRay(new RayInput(from, to, Filter.Default), ref all);
    hits = all.Hits;
    return hits.Length;
}
```

**Would a ball fit through?** Sweep a shape instead of a thin ray. Any shape id works:

```csharp
public static bool SphereCast(in World world, int sphere, V3 from, V3 move, out CastHit hit) =>
    world.CastShape(new CastInput(sphere, new Pose(Q.Identity, from), move, Filter.Default), out hit);
```

**What is in this area?** An overlap lists the bodies whose bounds touch a box, for explosions, pickups and AI senses:

```csharp
public static int InBox(in World world, in Aabb box, ref Buf<int> bodies)
{
    var list = new BodyListCollector(bodies);
    world.OverlapAabb(box, Filter.Default, ref list);
    bodies = list.Bodies;
    return bodies.Length;
}
```

**What is closest to me?** A distance query finds the nearest surface within a range:

```csharp
public static bool Nearest(in World world, int shape, V3 at, float within, out DistanceHit hit) =>
    world.Distance(new DistanceInput(shape, new Pose(Q.Identity, at), within, Filter.Default), out hit);
```

For hits on overlap *over time* (a pressure plate, a damage zone), use trigger bodies and contact events instead of querying every tick; see MULTIPLAYER.md 3.10. Queries also run on Unity Physics through `IQueries` (see UNITY.md), so the same blocks work against either world.

## 7. Characters, built from blocks

A character is a capsule moved by collide-and-slide: it walks, slides along walls, climbs steps, sticks to slopes and rides moving platforms. Three pieces:

- `CharacterSystem` holds the characters (`characters.States[i]` has `Pose`, `RelativeVelocity`, `IsGrounded`, `GroundHit`, ...).
- `CharacterContext` is scratch memory for one thread.
- A **rules** struct (`ICharacterRules`) decides how the character moves. This is where your game code goes.

### The quickest character

`BasicRules` walks toward `Move` and jumps on `Jump`. Call `characters.Tick` before `world.Step()` every tick:

```csharp
FirstScene.AddGround(ref world);
int capsule = world.Shapes.AddCapsule(new V3(0f, 0.5f, 0f), new V3(0f, 1.5f, 0f), 0.5f);
int hero = characters.Add(ref world, capsule, new Pose(Q.Identity, new V3(0f, 0.01f, 0f)), Filter.Default, CharacterProperties.Default);
inputs.Add(default);
var rules = BasicRules.Create(inputs);
world.UpdateBroadphase();
for (int t = 0; t < ticks; t++)
{
    rules.Inputs.Ptr[hero] = new BasicInput { Move = V3.Forward, Jump = t == 30 };
    characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
    world.Step();
}
```

`inputs` is a `Buf<BasicInput>` with one entry per character, `characters` comes from `CharacterSystem.Create()` and `ctx` from `CharacterContext.Create()`; dispose all three when you are done. `CharacterProperties.Default` is a sensible start: change `MaxGroundedSlopeDotProduct` (use `CharacterProperties.SlopeDot(degrees)`), `SnapToGround`, `SimulateDynamicBody` (so it pushes crates) and the rest as needed.

### Your own rules: a double jump and a sprint

Write a struct that implements `ICharacterRules`. Every method but one hands its work to a ready-made block in `CharacterDefaults`; only `ControlVelocity`, the part that is really your game, is new. It uses the movement blocks from `CharacterControl`:

```csharp
public unsafe struct HeroRules : ICharacterRules
{
    public StepParams StepAndSlope;
    public V3 GravityVector;
    public float Speed;
    public float JumpSpeed;
    public int AirJumps;
    public Buf<HeroInput> Inputs;
    public Buf<int> AirJumpsUsed;

    public static HeroRules Create(Buf<HeroInput> inputs, Buf<int> airJumpsUsed) => new HeroRules
    {
        StepAndSlope = StepParams.Default,
        GravityVector = new V3(0f, -30f, 0f),
        Speed = 6f,
        JumpSpeed = 10f,
        AirJumps = 1,
        Inputs = inputs,
        AirJumpsUsed = airJumpsUsed,
    };

    public readonly StepParams Steps => StepAndSlope;
    public readonly V3 Gravity(ref CharacterStep s) => GravityVector;
    public void UpdateGroundingUp(ref CharacterStep s) => CharacterDefaults.UpdateGroundingUp(ref s);
    public bool CanCollideWithHit(ref CharacterStep s, in BasicHit hit) => CharacterDefaults.CanCollideWithHit(ref s, hit);
    public bool IsGroundedOnHit<W>(ref W world, ref CharacterStep s, in BasicHit hit, GroundingEvaluation evaluation) where W : struct, ICharacterWorld =>
        CharacterDefaults.IsGroundedOnHit(ref this, ref world, ref s, hit, evaluation, StepAndSlope);
    public void OnMovementHit<W>(ref W world, ref CharacterStep s, ref CharacterHit hit, ref V3 remainingDirection, ref float remainingDistance, V3 originalDirection, float hitDistance) where W : struct, ICharacterWorld =>
        CharacterDefaults.OnMovementHit(ref this, ref world, ref s, ref hit, ref remainingDirection, ref remainingDistance, originalDirection, hitDistance, StepAndSlope);
    public void OverrideDynamicHitMasses(ref CharacterStep s, ref BodyMass self, ref BodyMass other, in BasicHit hit) { }
    public void ProjectVelocityOnHits(ref CharacterStep s, ref V3 velocity, ref bool grounded, ref BasicHit groundHit, in V3 originalDirection) =>
        CharacterDefaults.ProjectVelocityOnHits(ref s, ref velocity, ref grounded, ref groundHit, originalDirection, StepAndSlope);

    public void ControlVelocity<W>(ref W world, ref CharacterStep s) where W : struct, ICharacterWorld
    {
        ref var body = ref s.Body;
        var input = Inputs.Ptr[s.Index];
        ref int used = ref AirJumpsUsed.Ptr[s.Index];
        float speed = input.Sprint ? Speed * 1.6f : Speed;
        if (body.IsGrounded)
        {
            used = 0;
            CharacterControl.StandardGroundMoveInterpolated(ref body.RelativeVelocity, input.Move * speed, 15f, s.Dt, body.GroundingUp, body.GroundHit.Normal);
            if (input.Jump) CharacterControl.StandardJump(ref body, body.GroundingUp * JumpSpeed, true, body.GroundingUp);
            return;
        }

        CharacterControl.StandardAirMove(ref body.RelativeVelocity, input.Move * 40f, speed, body.GroundingUp, s.Dt, false);
        if (input.Jump && used < AirJumps)
        {
            used++;
            CharacterControl.StandardJump(ref body, body.GroundingUp * JumpSpeed, true, body.GroundingUp);
        }

        body.RelativeVelocity += GravityVector * s.Dt;
    }
}
```

Things to notice:

- State your rules need per character (`AirJumpsUsed`) lives in a `Buf` indexed by `s.Index`, next to the inputs. Keep it out of statics, so snapshots and rollback can save it.
- To change one behaviour, replace one method. For example, `CanCollideWithHit` can return false for a ghost layer, and `IsGroundedOnHit` can make ice count as not ground.
- Other ready blocks in `CharacterControl`: `StandardGroundMoveAccelerated`, `ApplyDragToVelocity`, `SlerpRotationTowardsDirectionAroundUp` (turn to face movement), `MovementWouldHitNonGroundedObstruction`. `CharacterMath` has the vector helpers they are made of.

### Your own update, block by block

`characters.Tick` runs a fixed list of blocks for every character (`CharacterUpdate.UpdateCharacter`): initialise, follow the moving platform, ground check, your `ControlVelocity`, slope look-ahead, push the ground, move with collisions, detect platforms, and so on. If you want a different list, call the blocks yourself. This one keeps only the core (no platforms, no ground pushing) and walks exactly like the full update on flat ground:

```csharp
public static void TickByHand<R>(ref World world, ref CharacterSystem characters, ref CharacterContext ctx, ref R rules, float dt) where R : struct, ICharacterRules
{
    characters.BeginTick(world);
    fixed (World* w = &world)
    fixed (CharacterSystem* self = &characters)
    fixed (CharacterContext* c = &ctx)
    {
        var env = new PyCharacterWorld(w, self);
        for (int i = 0; i < characters.Count; i++)
        {
            var s = characters.StepFor(w, self, c, i, dt);
            CharacterUpdate.Initialize(ref rules, ref env, ref s, dt);
            CharacterUpdate.Grounding(ref rules, ref env, ref s);
            rules.ControlVelocity(ref env, ref s);
            CharacterUpdate.MovementAndDecollisions(ref rules, ref env, ref s);
            CharacterUpdate.RecordDeferred(ref s);
        }

        characters.ApplyDeferredOrdered(ref world, c, 1);
    }

    characters.WriteBack(ref world);
}
```

`BeginTick`, `ApplyDeferredOrdered` and `WriteBack` frame the tick: they store last tick's data, apply the pushes characters gave to bodies in a fixed order, and copy character poses onto their bodies. For platformer moves on top of this (wall run, ledges, dash, glide, swimming, ropes) use `PlatformerSystem` (MULTIPLAYER.md 3.1).

### Far characters: update them less often

In a crowd, characters far from every player and camera do not need a full update every tick. `characters.SetUpdateEvery(i, n)` gives character `i` a full update only every `n`th tick (1 to `CharacterSystem.MaxUpdateEvery`, 64). You decide what "far" means from your own cameras and players; call it every tick, it does nothing when the interval does not change:

```csharp
for (int t = 0; t < ticks; t++)
{
    var eye = characters.States[hero].Pose.pos;
    for (int i = 0; i < characters.Count; i++)
    {
        var d = characters.States[i].Pose.pos - eye;
        characters.SetUpdateEvery(i, M.LengthSq(d) < 20f * 20f ? 1 : 4);
    }
    characters.Tick(ref world, ref rules, ref ctx, world.FixedDelta);
    world.Step();
}
```

What a far character does:

- **Between its turns it holds still.** Its pose, velocity, ground and contacts stay as they were, so it never moves into a wall on its own. Other characters and bodies collide with it where it stands. Pushes from others (`ApplyDeferredOrdered`) still reach it. If it was walking into another character, it resolves that contact on its own next turn.
- **On its turn it runs the full update with the time it missed**: `dt` times the ticks since its last update (`characters.States[i].LastDt` shows it). Movement is swept, so a 4x or 8x step cannot tunnel through a wall. It walks the same speed and ends up close to where an every-tick character would, but not on the same bits.
- **Turns are spread.** When the interval changes, the first turn comes after `1 + body % n` ticks, then every `n` ticks, so a crowd set to 4 updates a quarter of its far characters each tick. Changing the interval keeps the time already missed, so a character that comes near catches up on the next tick.
- **A character on a moving platform (`Parent >= 0`) updates every tick** whatever its interval, because the platform's motion is tracked one tick at a time.
- **What it does not see between turns:** a button tap shorter than its interval, and hit events (`StatefulHit` Enter, Stay, Exit) advance only on its turns. `ExternalAcceleration` is applied once, with the long `dt`. Keep players, and anything the player can see up close, at 1.

Intervals change the simulation, so in a multiplayer game every peer must set the same ones from shared state (distance to the nearest player, not to a peer's own camera); see MULTIPLAYER.md section 4. It is deterministic: the turn depends only on the character's own `characters.Lods[i]` (interval, next turn, ticks missed), which `Save` and `Restore` carry, so any thread split and any rollback give the same bits. Off by default: until a character gets an interval above 1, `Lods` stays empty and the update is the same as before. For a smooth picture, draw a far character at `Pose.pos + Velocity * (Lods[i].Waited * dt)` when `Lods` is not empty (`characters.UpdateEvery(i)` reads the interval back). `ctx.Skips` counts the skipped updates.

10,000 walking characters with 10% at 1 and 90% at 4 cost 2.3 to 2.4 times less per tick than all at 1 (one worker; numbers in PERF.md).

## 8. Attaching items to bones

A bone is just a `Pose`, so attaching something to it is one multiplication: the item's pose is the bone's pose times a fixed grip offset (the item's pose in the bone's space).

```csharp
public static Pose ItemPose(in Pose bone, in Pose grip) => bone * grip;
```

### On an animated character

When animation drives the bone (in Unity, the hand's `Transform`), make the item a **kinematic** body and give it, every tick, the velocity that lands it on the target pose at the end of the step. Using velocity instead of setting the pose means the sword actually hits and pushes what it swings through:

```csharp
public static void FollowPose(ref World world, int item, in Pose target, float dt)
{
    var now = world.Bodies[item].Pose;
    ref var motion = ref world.MotionRef(item);
    motion.Linear = (target.pos - now.pos) / dt;
    motion.Angular = M.Conjugate(now.rot) * (M.AngularDelta(now.rot, target.rot) / dt);
}
```

The loop is: read the bone, then follow, then step.

```csharp
for (int t = 1; t <= ticks; t++)
{
    hand = HandAt(t);
    FollowPose(ref world, sword, ItemPose(hand, grip), world.FixedDelta);
    world.Step();
    worst = MathF.Max(worst, M.Distance(world.Bodies[sword].Pose.pos, ItemPose(hand, grip).pos));
}
```

The test swings the hand around a circle for two seconds and checks the sword is never more than 1 mm off. Angular velocity is in the body's own frame, which is why `FollowPose` turns it with `M.Conjugate(now.rot)`. Use the same block for a held shield, a hat, or a hitbox on a limb.

### On a ragdoll (or any physics bone)

When physics drives the bone, weld the item to the bone body with a fixed joint at the grip. Give it a `BreakImpulse` and the character drops it when hit hard enough:

```csharp
public static int Hold(ref World world, int hand, int item, in Pose grip, float breakImpulse)
{
    world.BodyRef(item).Pose = ItemPose(world.Bodies[hand].Pose, grip);
    var hold = Joint.Fixed(hand, grip, item, Pose.Identity);
    hold.BreakImpulse = breakImpulse;
    return world.AddJoint(hold);
}
```

In the test a ragdoll falls to the ground still holding its sword within a few centimetres of the grip:

```csharp
var body = new Filter(1u, ~0u, -1);
Ragdoll.Create(ref world, bones, shapes, pose, body, bodies, joints);
int blade = world.Shapes.AddBox(new V3(0f, 0f, 0.4f), new V3(0.02f, 0.02f, 0.4f), Q.Identity);
int sword = world.AddDynamic(blade, Pose.Identity, 1.5f, body);
var grip = new Pose(Q.Identity, new V3(0f, -0.15f, 0f));
int hold = Hold(ref world, bodies[Ragdoll.LowerArmR], sword, grip, 1000f);
```

The sword takes the ragdoll's filter, with group index -1, so it never collides with the body that holds it (same negative group = never collide). Building the ragdoll itself (`Ragdoll.Humanoid`, `AddShapes`, `BindPose`) is in MULTIPLAYER.md 3.3; `Ragdoll.SetPoses` hands an animated pose over to the ragdoll when a character dies.

### Power a ragdoll from animation

Use the joint IDs returned by `Ragdoll.Create`. Supply a unit quaternion and `BoneGains` per bone in the same order. Each quaternion is the full bone rotation relative to its parent, expressed in the ragdoll's bone axes. Retarget animation to those axes first. The root entry is skipped. `Ragdoll.Drive` converts targets into joint frames and applies stiffness, damping and the maximum torque while the existing cone and twist limits stay enabled. A target outside those limits is first projected onto them, the same way `Snap` bounds a recovery pose, so the drive never pushes against the limit.

Feed the animation pose and the hit's tick before stepping. This example goes limp on a hit for five ticks and then brings the drive back over twelve ticks. Queue the hit with `World.AddPush` on the affected body. After stepping, read physical bone poses with `Ragdoll.GetPoses` for rendering.

```csharp
public static void PowerTick(ref World world, ReadOnlySpan<int> joints, int pelvis,
    ReadOnlySpan<Q> targetLocal, ReadOnlySpan<BoneGains> gains, Pose animatedPelvis, long hitTick)
{
    float strength = M.Clamp((world.Tick - hitTick - 4) / 12f, 0f, 1f);
    Ragdoll.Drive(ref world, joints, targetLocal, gains, strength);
    Ragdoll.PullRoot(ref world, pelvis, animatedPelvis, world.FixedDelta, 800f, 120f, 1600f * strength);
    world.Step();
}
```

Author presets as gain arrays on the character asset. For a 1.8 m, 70 kg humanoid, try `140 * mass`, `15 * mass` and `60 * mass` for a stiff bone in N·m/rad, N·m·s/rad and N·m. Use zero gains for limp, use the stiff gains on the neck and torso for protect-head, or use the stiff gains across every limb for full-body tracking. Tune against the character's size and expected impacts. Drives are springs, so they act in both of the solver's passes, and stiff gains stay stable at the default single substep. A walking 1.8 m rig was tested at 1, 3, 5, 10 and 20 times these values. Its bones peaked at 6.5 to 7.1 rad/s and its joints opened at most 4 mm. Every bone was under 0.05 rad/s 0.3 to 2.3 s after the walk stopped, sooner at lower gains. `world.Substeps = 2` keeps the joint gaps under 1.5 mm. The strength scalar scales all three gains together, and zero torque releases a bone. During replay, rebuild the target pose and blend from the same tick inputs. The world snapshot holds the current drives and their cached impulses.

`PullRoot` is optional. Call it once per tick with the animated pelvis **world** pose. It applies a linear spring and damping at the dynamic pelvis center of mass with the given force cap in newtons. The spring is integrated implicitly, so light pelvises and heavy damping settle instead of oscillating. The pelvis can still be pushed, blocked or tipped. For a kinematic pelvis use `World.Follow` instead.

For exceptional recovery, call `Ragdoll.Snap` before `Step` with one angular threshold in radians per bone and a maximum number of teleports for that tick. Zero disables a bone. Run it once per rig per tick, in the order returned by `Create`. Each selected child is moved to its parent's live joint anchor, with the target rotation bounded by its cone and twist limits, and its velocity is cleared. The cap spreads corrections across ticks. Unsnapped descendants follow through their joints. [Compiled hit reaction example](../tests/Py.Examples/PoweredRagdoll.cs)

## 9. Ropes and chains

There are three ways, from cheapest to richest.

**A rope joint** keeps a body within a length of a point, and goes slack when closer. Use it for grappling hooks and tethers:

```csharp
public static int Grapple(ref World world, int body, V3 hook, float length) =>
    world.AddJoint(Joint.Rope(body, V3.Zero, Joint.World, hook, length));
```

**A chain of bodies** is capsules linked end to end with ball joints. The links share a negative group index, so they do not collide with each other:

```csharp
public static int AddChain(ref World world, V3 top, int links, float linkLength, Span<int> bodies)
{
    float half = linkLength * 0.5f;
    float r = linkLength * 0.2f;
    int link = world.Shapes.AddCapsule(new V3(0f, r - half, 0f), new V3(0f, half - r, 0f), r);
    var noSelf = new Filter(~0u, ~0u, -7);
    int above = Joint.World;
    var hook = top;
    for (int i = 0; i < links; i++)
    {
        var at = top - new V3(0f, half + i * linkLength, 0f);
        bodies[i] = world.AddDynamic(link, new Pose(Q.Identity, at), 0.5f, noSelf);
        world.AddJoint(Joint.Ball(above, hook, bodies[i], new V3(0f, half, 0f)));
        above = bodies[i];
        hook = new V3(0f, -half, 0f);
    }

    return bodies[links - 1];
}
```

A chain can be as long as you like: chains of 7, 12 and 30 links hang perfectly still and swing without blowing up (`BlockTests.ALongChainHangingPerfectlyStillStaysStill`). For a rope with hundreds of segments a cloth rope is still cheaper.

**A cloth rope** is a line of particles, cheap even at 40 segments, that collides with the world and can be pinned to points or attached to bodies:

```csharp
public static ClothRange HangRope(ref Cloth cloth, V3 top, float length, int segments)
{
    ClothRange rope = cloth.Rope(top, top - new V3(0f, length, 0f), segments, 0.2f, 0f);
    cloth.Pin(rope.First, top);
    return rope;
}
```

Step it before the world each tick:

```csharp
for (int t = 0; t < ticks; t++)
{
    Cloth.Step(ref cloth, world, world.FixedDelta, 8);
    world.Step();
}
```

`cloth.Position(i)` reads a particle (draw the rope through them). `cloth.Attach(particle, body, localPoint)` ties a particle to a body; if it is dynamic, also call `cloth.ApplyPushes(ref world)` before `world.Step()` so the rope pulls the body back (MULTIPLAYER.md 3.7). `cloth.Sheet(...)` makes flags and capes the same way.

## 10. Rollback and multiplayer

py gives the same bits on every machine for the same inputs, and the whole world can be saved and restored in one call. Two blocks:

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

That is enough for rollback. Here a kick at tick 40 is only learned about later: the peer saves at tick 30, plays on without the kick, then loads tick 30 and replays with it. It ends with exactly the same `Digest()` as a run that knew about the kick all along:

```csharp
Play(ref straight, 120, 40, 3);
Play(ref mine, 30, -1, 0);
byte[] at30 = Save(mine);
Play(ref mine, 90, -1, 0);
ulong guessed = mine.Digest();
Load(ref mine, at30);
Play(ref mine, 90, 40, 3);
return (straight.Digest(), mine.Digest(), guessed);
```

`Play` applies the input for each tick with `Kick` (a `Push`) before `world.Step()`. Inputs are keyed by `world.Tick`. `world.Digest()` is a 64-bit hash of the world; send it to the other peers every few ticks to catch a desync.

What to keep in mind:

- Shapes are not in the snapshot. Build them at load time, in the same order, on every machine.
- Stores next to the world (`CharacterSystem`, `Cloth`, `Projectiles`, your own rules' `Buf`s) have their own `Save`/`Capture` and `Restore`; save them together with the world.
- In a real game, keep a ring of snapshots (`TickRing`) instead of allocating a `byte[]` per save.

[MULTIPLAYER.md](MULTIPLAYER.md) is the next step: lockstep rollback with a snapshot ring, server-authoritative prediction, deltas and quantised state, lag compensation and interpolation, all with compiled examples.

## 11. Rules to remember

- **Fixed tick.** Call `Step()` once per tick with a fixed `FixedDelta`. Never pass a frame time; interpolate for rendering instead.
- **Change the world between steps**, in a fixed order (for example players by id). Inputs become `Push`es, velocities, or rule inputs before `Step()`.
- **Use `M` for math that feeds the simulation** (`M.Sin`, `M.Cos`, `M.Atan2`, `M.Sqrt`), not `MathF`, whose results differ between machines.
- **Filters** decide what touches what: `new Filter(belongsTo, collidesWith, group)`. Two bodies touch when each belongs to a layer the other collides with. Equal positive groups always collide, equal negative groups never do. Queries, characters and projectiles take filters too.
- **Dispose** everything you create (`World`, `CharacterSystem`, `CharacterContext`, `Cloth`, `Buf`). They hold native memory, not managed objects.
- **No allocations in the loop.** Make buffers once and reuse them, as the query blocks do with their `ref Buf`.
- **Ids are just ints.** Keep them in your own arrays next to your game data, the way `PyScene` keeps `bodies[]` next to `crates[]`.
