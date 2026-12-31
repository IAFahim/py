# py in Unity (`unity/com.iafahim.py`)

py stays plain .NET. The Unity package is a thin adapter: py's own source compiled by Unity, a reinterpret bridge to Unity.Mathematics, optional Entities glue and an optional Unity Physics query backend. No physics logic lives in the package.

The package is compiled and tested two ways: in plain .NET against Unity's real sources or field-for-field stubs (part of the gate), and inside the Unity 7 editor. The checklist at the end is the Unity run, with the results of the last one.

## Layout

```
unity/com.iafahim.py/
  package.json                 name com.iafahim.py, version = PyVersion, unity 2022.3
  README.md
  Runtime/
    Py/                        synced copy of src/Py           + Py.asmdef            (engine references on, for Host/)
    Py.Character/              synced copy of src/Py.Character + Py.Character.asmdef  (references Py)
    Py.Vehicles/               synced copy of src/Py.Vehicles  + Py.Vehicles.asmdef   (references Py)
    Py.Unity/                  PyUnity bridge, PyUnityLayout check (Py, Unity.Mathematics, Collections, Burst; sees the engine's math module)
    Py.Unity.Entities/         components, copy jobs, PyStepSystem (only compiled when com.unity.entities >= 1.0 is present: PY_ENTITIES)
    Py.Unity.Physics/          UnityPhysicsQueries, UnityWheelGround, UnityImpulseSink, Filter/Material/hit mapping (only with com.unity.physics >= 1.0: PY_UNITY_PHYSICS)
  Editor/                      layout check at domain reload
  Py.Unity.Tests/              NUnit tests for the Unity Test Runner, PlayMode (UNITY_INCLUDE_TESTS)
```

Every folder carries a `csc.rsp` with `-nullable:enable` (py uses `?` annotations) and every file and folder carries a `.meta`.

Entities and Unity Physics are optional. Their assemblies use `versionDefines` to set `PY_ENTITIES` / `PY_UNITY_PHYSICS` when the package is installed and `defineConstraints` on the same symbol, so without the package the assembly is not compiled at all; the code is also wrapped in `#if` so the plain .NET check can compile it.

## Install

Package Manager, "Add package from git URL":

```
https://github.com/IAFahim/py.git?path=/unity/com.iafahim.py
```

For local work on py itself, add it to `Packages/manifest.json` as `"com.iafahim.py": "file:/path/to/py/unity/com.iafahim.py"`; Unity then compiles the files in place.

Dependencies pulled in: `com.unity.burst`, `com.unity.collections`, `com.unity.mathematics`. Add `com.unity.entities` and/or `com.unity.physics` to turn on the optional assemblies. Unity Physics 1.5 and Entities 1.5 need Unity 6000.0; the core and the bridge only need 2022.3.

## How the source gets into Unity (sync)

`tools/sync-unity.sh` copies every `*.cs` of `src/Py`, `src/Py.Character` and `src/Py.Vehicles` (not `bin/`, `obj/`, `Host/`) into `<assembly>/` at the package root with the same folder structure, writes the `.asmdef` and `csc.rsp`, and sets `package.json` `version` from `Directory.Build.props` `PyVersion`. Existing `.meta` files are preserved; import in Unity to generate `.meta` files for new files or folders.

Run it after any change under `src/`:

```sh
tools/sync-unity.sh
```

`tests/Py.Unity.Tests/SyncTests.cs` is in the gate and fails if any copy differs from `src` by a byte, if a file is missing or extra, if any asset lacks its `.meta`, if a GUID is not the formula's, or if the package version drifts from `PyVersion`.

Why copies and not a DLL or symlinks:

- Burst compiles IL, so a DLL would work, but source keeps py's netstandard `#if` paths visible, gives Unity's debugger and Burst inspector real files, and keeps a binary out of git.
- Git packages are immutable in Unity: assets without a committed `.meta` are ignored, and symlinks do not survive Windows checkouts. Copies plus generated metas are the only form that works from a git URL.
- One asmdef per .NET assembly: each of py's assemblies declares its own internal `SkipLocalsInitAttribute` and `[module: SkipLocalsInit]`, which cannot be merged into one assembly, and the boundaries then match .NET exactly (Py.Character and Py.Vehicles use only Py's public API).

## What Unity compiles

Each package assembly's `csc.rsp` holds only `-nullable:enable` (`SyncTests` checks that); it defines no symbols. The SIMD paths of `src/` sit behind `#if NET`, so Unity compiles them only where its own compiler defines `NET`, and otherwise compiles the netstandard2.1 scalar paths. Where `NET` is defined, two paths in `PyHash` that Burst cannot compile (AVX-512, and `AdvSimd`, which breaks x64 Burst builds) still drop out: they sit behind `#if !UNITY_5_3_OR_NEWER`, and the digest is the same without them. The netstandard2.1 check below covers the scalar paths.

`tests/Py.Unity.Check/` mirrors the package's assemblies as netstandard2.1 projects with `LangVersion 9`, nullable on and warnings as errors, compiled from the files under `unity/` (not from `src/`):

| Check project | Compiles | Against |
|---|---|---|
| `Py/Unity.Py.csproj` | `Py` | netstandard2.1 |
| `Py.Character/`, `Py.Vehicles/` | their Runtime folders | Py above |
| `Py.Unity/Unity.Py.Unity.csproj` | `Py.Unity*`, `Py.Unity.Editor`, `Py.Unity.Bakers`, `Py.Studio.Editor`, `Py.Unity.Tests`, with `PY_ENTITIES;PY_UNITY_PHYSICS;UNITY_INCLUDE_TESTS` | the stubs, NUnit 3.14 |
| `Stubs/Unity.Stubs.csproj` | stubs of the Unity APIs the package touches | - |

The stubs (`tests/Py.Unity.Check/Stubs`) declare the same public signatures and the same field order as Unity.Mathematics 1.3, Collections, Burst, Jobs, Entities 1.5, Unity.Transforms and Unity Physics 1.5, as read from their sources. Two switches check them against the real thing when the sources are on disk:

- `-p:UnityMathematicsSource=<com.unity.mathematics>/Unity.Mathematics` compiles the real Unity.Mathematics source instead of the stub (done for 1.3.3: everything builds and all tests pass).
- `PY_UNITY_REF=<folder holding com.unity.mathematics, com.unity.physics, com.unity.entities>` makes `ReferenceTests` parse those sources and compare field order and types (auto-property backing fields included) of `float3`, `float4`, `quaternion`, `RigidTransform`, `CollisionFilter`, `Material`, `LocalTransform`, `Aabb`, `OverlapAabbInput`, `Ray`, `RaycastInput`, `ColliderCastInput`, `PointDistanceInput`, `ColliderDistanceInput`, `RaycastHit`, `ColliderCastHit`, `DistanceHit` and the values of `CollisionResponsePolicy`, `CombinePolicy`, `MaterialFlags` with the stubs (passes for Mathematics 1.3.3, Physics 1.5.0, Entities 1.5.0). Without the variable the test returns at once.

```sh
dotnet test tests/Py.Unity.Tests -c Release
PY_UNITY_REF=~/ref dotnet test tests/Py.Unity.Tests -c Release -p:UnityMathematicsSource=$HOME/ref/com.unity.mathematics/Unity.Mathematics
```

## Layout bridge (`PyUnity`)

| py | Unity | Size | Offsets | Conversion |
|---|---|---|---|---|
| `V3` | `float3` | 12 | x 0, y 4, z 8 | reinterpret |
| `Q` | `quaternion` (`float4 value`) | 16 | x 0, y 4, z 8, w 12 | reinterpret |
| `Pose` | `RigidTransform` | 28 | rot 0, pos 16 | reinterpret |
| `Filter` | `CollisionFilter` | 12 | BelongsTo 0, CollidesWith 4, GroupIndex 8 | reinterpret (`PyPhysics`) |
| `Material` | `Unity.Physics.Material` | 12 both | py: Friction, Restitution, 4 bytes; Unity: Flags, 2 policies, tags, Friction, Restitution | field by field (`PyPhysics`) |
| `CombinePolicy` | `Material.CombinePolicy` | 1 | same values 0..3 | cast |
| `CollisionResponse` | `CollisionResponsePolicy` | 1 | py 0,1,2,3; Unity 0,1,3,254 | explicit mapping, never a cast |
| `Body.Pose` | `LocalTransform` | 28 / 32 | Unity: Position 0, Scale 12, Rotation 16 | two field copies |
| `Aabb` | `Unity.Physics.Aabb` | 24 | min/Min 0, max/Max 12 | reinterpret (`PyPhysics`) |
| `Aabb` + `Filter` | `OverlapAabbInput` | 24 + 12 = 36 | Aabb 0, Filter 24 | two reinterprets |
| `PointInput` (first 28 bytes) | `PointDistanceInput` (first 28 bytes) | 32 / 28 + `QueryContext` | Position 0, MaxDistance 12, Filter 16 | one 28-byte block copy (`PyPhysics.ToUnity(in PointInput)`) |
| `RayInput` | `RaycastInput` | - | Unity: Filter 0, internal `Ray` (Origin, Displacement, ReciprocalDisplacement), internal `QueryContext` | through the public `Start` and `End` setters: Unity keeps a displacement and its reciprocal, py keeps the end point |
| `RayHit`, `CastHit`, `DistanceHit` | `RaycastHit`, `ColliderCastHit`, `DistanceHit` | 40 / 56, 60, 60 | Unity: Fraction 0, RigidBodyIndex 4, ColliderKey 8, Material 12, Entity 24, Position 32, SurfaceNormal 44, QueryColliderKey 56 (casts and distances) | field by field (`PyPhysics.ToPy`): Unity's `Material` and `Entity` sit between the index and the position, so no prefix of the two layouts matches |

`ToUnity` / `ToPy` copy by value through a pointer reinterpret (`*(float3*)&v`), `AsUnity` / `AsPy` return a `ref` or pointer to the same memory (`UnsafeUtility.As`), so `NativeArray<V3>.Reinterpret<float3>()` and friends are free. All of them are static, stateless and Burst-compatible.

C# has no `static_assert` on struct sizes, so the checks are `PyUnityLayout.Check()` (V3, Q, Pose) and, when Unity Physics is installed, `PyPhysicsLayout.Check()` (Filter, Aabb, PointInput, OverlapAabbInput); 0 means every size and offset above matches. `Py.Unity.Editor/PyLayoutCheck.cs` runs both on every domain reload and logs an error if py, Unity.Mathematics or Unity Physics ever changes layout; the plain .NET `LayoutTests` and `QuerySurfaceTests` assert the same facts in the gate.

## Entities glue (`PY_ENTITIES`)

- `PyWorld : IComponentData` holds a `World*` (made with `PyWorld.Create(capacity)` on `UnsafeUtility.Malloc`, freed with `Dispose()`), one singleton per Entities world.
- `PyBody { int Id }` links an entity to a py body. `PyDriven` tags bodies whose `LocalTransform` drives py (kinematic, moved by game code); all other `PyBody` entities are driven by py.
- `PyStepSystem` (`FixedStepSimulationSystemGroup`) schedules, with no main-thread sync: `PyCopyInJob` (Burst `IJobChunk`, `LocalTransform` to `Body.Pose` for driven entities), `PyJobs.ScheduleStep` (the whole step under Burst, see below), `PyCopyOutJob` (Burst `IJobChunk`, `Body.Pose` to `LocalTransform` position and rotation, scale untouched). The copies read raw chunk pointers (`GetComponentDataPtrRO/RW`) into `PyTransforms.CopyIn/CopyOut`, plain static loops that are also tested in .NET (0 bytes allocated).
- py's tick is still py's: `World.FixedDelta` is not touched. Set the group's timestep and `FixedDelta` to the same value.
- `PyTriggerEventSystem` publishes trigger edges after `PyStepSystem`. Read each listener's `DynamicBuffer<PyTriggerEvent>` every fixed step before the next update clears it.
- Keep exactly one enabled `PyWorld` per Entities world. No world or several worlds pause the systems. A temporary gap preserves the character host. Replacing a simulation retires its old bindings before the next copy job. Rebind any manual `PyBody` links after a replacement. Create with `PyWorld.Create` so a reused address still identifies a new allocation. Complete jobs before disposing caller-owned worlds. Avoid wrapping a reused pointer manually, since it has no allocation ID.
- Disabling an authored entity removes its native simulation body. Re-enabling it starts from the current transform and reuses an unchanged shape. Disabling a control system pauses input consumption.
- `PyWorld.Workers` is the worker count of the step. A positive number is used as given. 0 (the default) leaves one job thread free for other systems: py takes `JobsUtility.JobWorkerCount - 1` job threads at most, and one worker per 250 awake bodies below that (`World.WorkersFor`). A negative number `-n` leaves `n` job threads free. `PyJobs.Team(workers)` gives the number a setting resolves to.

## Unity Physics backend (`PY_UNITY_PHYSICS`)

The query surface is a core interface, `Py.IQueries`: `CastRay<C>`, `CastShape<C>`, `Distance<C>` and `OverlapAabb<C>` over py's collectors (`ICollector<RayHit>`, `ICollector<CastHit>`, `ICollector<DistanceHit>`, `IBodyCollector`). `World` implements it with the methods it already had. `UnityPhysicsQueries` implements it on a `CollisionWorld`, so code written as `Foo<Q>(ref Q queries) where Q : struct, IQueries` runs on either backend; the generic is specialised per struct, so there is no interface call and no boxing. It also has `PointDistance<C>`, the closest-hit overloads, `IsDynamic(body)` (Unity keeps dynamic bodies first: `body < NumDynamicBodies`) and `BodyBounds(body)` (`RigidBody.CalculateAabb`, reinterpreted).

Each query wraps py's collector in a Unity `ICollector<T>` adapter, calls `CollisionWorld`, and maps hits:

- `Fraction`, `Position`, `SurfaceNormal` (reinterpret), `RigidBodyIndex` to `Body`, `ColliderKey.Value` to `SubKey`.
- `Material`: the `ushort` from `BodyMaterials[rigidBodyIndex]` when that map is given, else 0.
- `IgnoreBody` is applied in the adapter. Ray and point queries pass py's `Filter` to Unity as the query filter. Collider casts and collider distance have no query filter in Unity, so the adapter tests py's filter against the hit body's leaf filter (`Collider.GetCollisionFilter(ColliderKey)`); give the query collider blobs `CollisionFilter.Default` so they do not filter twice.
- py shape ids used as casters map to Unity colliders through `Shapes`, a `NativeArray<BlobAssetReference<Collider>>` indexed by py shape id.
- `OverlapAabb` calls `CollisionWorld.OverlapAabb(OverlapAabbInput, ref NativeList<int>)`, which visits the static tree, then the dynamic tree, and tests each leaf's filter, like py. It needs a `NativeList<int>` the caller owns (`new UnityPhysicsQueries(world, shapes, overlaps)`); the list is cleared and refilled on each call, so warm calls allocate nothing. Without the list `OverlapAabb` reports nothing.

Every query input and hit type the adapters touch is checked against Unity Physics 1.5.0's sources field by field, auto-property backing fields included (`ReferenceTests` with `PY_UNITY_REF`, see above): `Ray`, `RaycastInput`, `ColliderCastInput`, `PointDistanceInput`, `ColliderDistanceInput`, `RaycastHit`, `ColliderCastHit`, `DistanceHit`, `Aabb`, `OverlapAabbInput`, `CollisionFilter`, `Material`.

Vehicles run on it: `UnityWheelGround : IWheelGround` (the `WorldGround` logic on Unity Physics: closest solid hit, triggers and `None` responses skipped, ray distance measured from the tyre, `Surface` = the hit material's `CustomTags`, optional grip table, `BodyVelocity` from `PhysicsWorld.GetLinearVelocity`) and `UnityImpulseSink : IImpulseSink` (`PhysicsWorld.ApplyImpulse` on dynamic bodies), for `VehicleBatch.Step` and `VehicleBatch.ApplyReactions`.

Characters run on Unity Physics. The controller is generic over its backend `W : struct, ICharacterWorld`; `QueriesCharacterWorld<T>` lifts any `T : struct, IBodyQueries` (`IQueries` plus `BodyComponents`, `IsDynamic`, `BodyPose`, `BodyDistance`) into one, and `UnityCharacterBodies` is that `T` over a `PhysicsWorld` and `UnityPhysicsQueries`. Nothing on the per-character path reads `World*`: `CharacterStep` carries the character's own shape and filter (`SelfShape`, `SelfFilter`) and the material table (`Materials`, `MaterialCount`), filled by `StepFor`. Without a py `World`: `CharacterSystem.Attach(body, pose, new CharacterCollider { Shape, Filter }, props)` registers a Unity rigid body index (the shape is an index into `UnityPhysicsQueries.Shapes`), `Rebind(index, body)` follows the body when Unity reorders its bodies, `AddPlatform(body, pose)` and `UpdatePlatforms(ref env)` track moving platforms through `BodyPose`, and `Tick(ref rules, ref env, ref bodies, ref ctx, materials, dt)` (or `BeginTick()`, `UpdateRange(ref rules, ref env, ref ctx, materials, start, end, dt)`, `ApplyDeferredOrdered(ref bodies, ...)`, `WriteBack(ref bodies, start, end)`) runs a tick. Writes go through `IBodyWriter` (`ApplyImpulse` for pushes on dynamic bodies, `SetPose` for the character body, `SetShape` for the platformer's crouch shape); `UnityCharacterBodies` writes them into `MotionVelocities` and `Bodies`, `WorldBodyWriter` into a py `World`. `PlatformerSystem` has the same `UpdateRange<W>`, `ApplyShapes<B>` and `Tick<W, B>`. The rest optimisation (`CharacterSystem.Rest`) and the scoped candidate queries use py's own grids and stay on the `World` path; on another backend every query goes to the backend. `BackendTests` (Py.Character.Tests) runs the town scene and the platformer course through a test `IBodyQueries` wrapper around a py `World`, with no `World*` in the step, and gets the World path's digests bit for bit; `CharacterBackendTests` (Py.Unity.Tests) and `CharacterControllerLandsOnUnityPhysics` (package tests) run the controller on a `PhysicsWorld`.

## Authoring, bootstrap and the Playground sample (`PY_ENTITIES`)

A designer builds a py scene without code: assets hold the numbers, authoring components on GameObjects in a SubScene reference them, bakers turn them into components, and four systems in `FixedStepSimulationSystemGroup` create and step everything before `PyStepSystem`.

| Asset (Create > py > ...) | Authoring component (Add Component > py > ...) | Baked components | System that reads them |
|---|---|---|---|
| `PyWorldAsset`: gravity, capacity, solver passes, substeps | `PyWorldAuthoring` | `PyWorldSettings` | `PyWorldBootstrapSystem` creates the `PyWorld` on an entity of its own the first time settings are loaded, applies changed settings (after completing the step's jobs), sets `World.FixedDelta` to the group's delta, and releases its own simulation and bindings when its settings disappear, change owner or become ambiguous. It reports duplicate settings once per conflict. As soon as exactly one settings entity remains it can recreate the simulation. A caller-owned `PyWorld` stays under caller control. |
| `PyBodyAsset`: static, dynamic or kinematic; box, sphere, capsule or cylinder at scale 1; initial motion, mass, surfaces, events, layers | `PyBodyAuthoring` (shape scaled by the object's scale) | `PyBodyDefinition` | `PyBodySpawnSystem` adds the shape and body, then `PyBody`, `PyBodyCleanup` (and `PyDriven` for kinematic). Removing the definition or destroying the entity retires the body through `PyBodyCleanup`. `PyBodyCleanup.Generation` changes each time the entity gets a new body in the same `PyWorld`, also when the new body has the same `Id` and shape, so a system that keeps settings per body can tell a new body from the old one. Numbering starts again in a new world, so compare `PyWorld.Generation` as well. Equal materials share one slot. |
| `PyCharacterAsset`: capsule, mass, ground and air speeds, jump, own gravity, slope, snapping, steps, layers | `PyCharacterAuthoring` (at the feet) | `PyCharacterDefinition`, `PyCharacterControl`, `PyCharacterInput`, `PyCharacterState` | `PyCharacterSystem` adds the character (a kinematic `Character` body), copies `PyCharacterInput` in, runs py's `BasicRules` per character with that character's control values, writes `PyCharacterState` back and clears `Jump`. |
| `PyVehicleAsset`: chassis, wheels, suspension, tyres, engine curve, gears, steering, brakes, aero | `PyVehicleAuthoring` | `PyVehicleDefinition`, `PyWheel` and `PyVehicleTable` buffers, `PyVehicleInput`, `PyVehicleState` | `PyVehicleSystem` adds the chassis, gathers every vehicle into packed arrays, runs `VehicleWorld.Step`, stores motions, wakes, applies wheel reactions, and scatters vehicle and wheel state back. |

- Every asset's defaults are py's own: `PyCharacterAsset` reads `CharacterProperties.Default`, `BasicControlParams.Default`, `StepParams.Default` and `DefaultRules`, `PyVehicleAsset` reads `VehiclePresets.Car`, `WriteCarWheels` and `WriteCarTable`, `PyWorldAsset` matches `World.Create`. `SetupTests` checks each against the library, and that a car stepped through `PyVehicleHost` gives the same world digest every tick as the same car stepped with `VehicleWorld` directly.
- Game code drives characters and vehicles by writing `PyCharacterInput` and `PyVehicleInput` (a player, an AI or a test are interchangeable). `Jump` is a request: it stays set until a fixed tick uses it.
- A character or vehicle needs its definition, transform, controls, state and any wheel and table buffers to enter the simulation. Removing a required component retires its body. Restoring the component lets it spawn again and reuse its unchanged shape. Use the input component for ordinary play and `SetEnabled` for pooling.
- Give a vehicle 1 to 32 wheels, at least one torque sample and a forward gear. If you replace the runtime wheel or gear buffers, update the definition and buffers in the same tick. A truncated table or mismatched wheel count makes this car coast as a rigid body until you repair its data. Other cars keep their own tables. A missing buffer component retires the body as described above.
- The built-in wheel authoring uses rays. Meshes, hulls and compounds still need explicit shape setup.
- Bakers live in `Py.Unity.Bakers` (Editor only); assets and authoring in `Py.Unity.Authoring`. Both compile only with Entities. The .NET check compiles them, and the sample, against the stubs in `tests/Py.Unity.Check`.

The **Playground** sample (`Samples~/Playground`, import it from the Package Manager) has a builder: menu **py Playground > Build Scene** makes the scene, a SubScene with ground, ramp, crates, balls, a character and a car, and, on the first build only, the assets in `Settings/` (World, Ground, Crate, Ball, Player, Car, Controls, materials). **Rebuild Scene…** asks before replacing the two scenes and keeps `Settings/`. Its `PlaygroundInputSystem` reads `InputActionReference`s from `Settings/Controls.inputactions` and writes the two input components. It needs Entities, Entities Graphics, the Input System and URP. Its README lists what to change where.

Unity checks for this part:

1. Import the Playground sample, run **py Playground > Build Scene**, and press Play: crates and balls fall and rest, WASD and Space move and jump the character, the arrow keys and Right Shift drive the car. The Console shows no errors or warnings from `com.iafahim.py` or the sample.
2. Change a number in each asset (crate mass, character jump speed, car engine torque, world gravity) and see the behaviour change; clear the Body on one crate and see the baker's error naming the missing asset.
3. Run `PySetupSystemsTests` in PlayMode (`Py.Unity.Tests`): the five systems step bodies, a character and a car. The test also pauses and resumes controls, removes and restores definitions, loads conflicting settings, unloads and replaces settings and destroys the entities. Check that body handles expire with their owner and that a fresh simulation starts from the authoring data.

### Fit a collider and change its response

1. Select an object with **py Body**. Assign a body asset. Use **Create Editable Copy…** for an independent fit, or **Edit Shared Asset…** to change every object that uses that asset. Undo restores the old assignment and leaves the saved copy in the Project.
2. Pick Box, Sphere, Capsule or Cylinder, then choose **Fit to Renderers**. The fit includes enabled meshes and skinned meshes on active children up to the next py body. Use **Edit Shape in Scene** to adjust the fit in metres. The Inspector converts to unit scale. Keep every scale axis nonzero.
3. For a pressure plate choose **Raise Trigger Events**. For a bumper choose **Collide Raise Events**, set restitution and choose how the two surfaces combine. On a moving kinematic object enable **Report Triggers** to detect a static sensor. Check both masks. Equal positive group indices override them and equal negative indices suppress collisions.
4. For a dynamic prop set mass, starting velocity in metres per second and spin in degrees per second. Gravity factor zero floats and a negative value reverses gravity. The damping controls slow linear and angular movement separately.

For a runtime collider change, [preload the variants and switch on a tick](GETTING_STARTED.md#change-a-collider-on-a-physics-tick). A system caching indices into a `PyWorld` created by `PyWorld.Create` can compare `Generation` across replacements, including a new allocation at the same address. An index belongs to one world lifetime. Always complete conflicting jobs before reading through a pointer.

### Ride a platform and use character abilities

1. Add a **py Body** with a Kinematic box to a SubScene. Put a **py Character** just above the deck. Drive the deck by writing its world-space `LocalTransform` before `PyBodySpawnSystem`. Both translation and rotation affect the rider. A jump carries the velocity of the point under the rider's feet.
2. Create a **py > Platformer** asset. Assign it in the character's **Platformer** field and enable the abilities for this character. Start with Dash, set duration and speed, then try an air dash after a jump. Leave the field empty for the basic controller.
3. Mark a body **Climbable** for climbing. Add **py Platformer Zone** for water, a jump pad or a change in gravity. Set the zone's priority and layers. Place a **py Rope Anchor** above a gap and optionally assign the deck's body so the anchor follows it. Press Interact in reach while airborne. Removing the supporting body releases the attachment before another body can take its ID.
4. Send movement and one-shot jumps through `PyCharacterInput`. For a profiled character, also write look direction and button masks through `PyPlatformerInput`. Put sustained buttons in `Held` and edge-triggered actions in `Pressed`. One fixed step consumes a press. Read `PyPlatformerState.Value` only when `IsActive` is set. Authoring a profile enables the extra controller path for that character.

The [moving deck tests](../unity/com.iafahim.py/Py.Unity.Tests/PySetupSystemsTests.cs) and [profile tests](../unity/com.iafahim.py/Py.Unity.Tests/PyPlatformerSystemsTests.cs) exercise the fixed-step systems. For a standalone replay see [changing attachments](MECHANICS.md#change-decks-ropes-or-the-player-roster).

### Listen for trigger crossings and solid contacts

Select **Raise Trigger Events** on the trigger's py Body asset. For a kinematic visitor crossing a static trigger, enable **Report Triggers** on the visitor. The baker adds a `PyTriggerEvent` buffer for either setting. A runtime listener can opt in with `entities.AddBuffer<PyTriggerEvent>(bodyEntity)`. Each endpoint needs a unique `PyBody` link in the same world. Only the side reading events needs a buffer. The buffer subscribes to pairs the simulation already reports.

For solid pairs choose **Collide Raise Events**. The baker adds a separate `PyContactEvent` buffer. Runtime entities can add either buffer or both. A solid contact needs at least one body reporting contacts. Trigger crossings go only to `PyTriggerEvent`, solid contacts only to `PyContactEvent`.

Run the consumer in `FixedStepSimulationSystemGroup` with `[UpdateAfter(typeof(PyTriggerEventSystem))]`. Read each buffer once per tick, including when several ticks run in one frame. Each entry gives `Other` (the counterpart entity) and `Kind` (`ContactKind.Enter` or `ContactKind.Leave`) in simulation order. A continuing overlap produces an empty buffer. Adding a listener mid-overlap delivers future edges only.

When a body despawns, its partner receives a leave with the original entity version, even if the physics slot immediately goes to another body. Check `EntityManager.Exists(edge.Other)` before accessing it. The buffer clears even when the simulation pauses. Replacing the world starts a fresh history. No listener buffers means the delivery system skips its update.

### Controller jobs

The fixed-step group orders `PyCharacterSystem`, `PyVehicleSystem` and `PyStepSystem`. They declare write access to `PyWorld` and publish their scheduled handles through `state.Dependency`. Input jobs should run before their controller. Presentation jobs should run after the step and declare the components they read. Creating bodies, changing settings or releasing a simulation may have to wait for outstanding jobs.

The character and vehicle systems gather inputs and publish results in strict Burst `IJobChunk` jobs. With one chunk and one range a single job handles both directions. Larger groups gather every chunk first. With multiple workers (one per 64 characters or 16 vehicles, up to the job thread count), the systems split the actors into four contiguous pieces per worker, with at least 16 characters or 4 vehicles in a piece (`PyBodies.PiecesFor`). Unity hands the pieces to whichever job threads are free, so a thread that is busy with another system's job delays one small piece, not a quarter of the pass. Each character piece has its own query scratch. The pieces never change results: deferred impulses are applied in character order whichever piece or thread made them (`ShareWorkersTests.CharacterPiecesInAnyOrderGiveTheSameBits`). The last pass applies deferred impulses in character order, stores vehicle motions and wheel reactions in order, and writes results to the original entities.

For the character and vehicle passes `PyWorld.Workers = 0` uses the job worker count plus one, capped by `World.MaxWorkers`; these passes are ordinary jobs that end when their pieces are done, so they hold no thread idle. Set it to 1 to force one range. The number of jobs is an upper bound on concurrency. The main thread can execute a job when it waits for completion.

**Access from game code.** An ECS component holding a pointer cannot protect the pointed-to world by itself. A system scheduling custom jobs must register its read or write dependency on `PyWorld`, pass `state.Dependency` into its job chain and assign the last handle back. Before dereferencing a caller-owned pointer on the main thread, replacing it or disposing it, call `entityManager.CompleteDependencyBeforeRW<PyWorld>()` and complete any jobs scheduled outside that chain. Reading a singleton alone does not finish the jobs.

A custom host can still use `PyCharacterTickJob` and `PyVehicleTickJob`. Gather inputs first, schedule the character job, pass its handle to the vehicle job, and pass that handle to `PyJobs.ScheduleStep`. Keep all backing storage alive until the chain finishes.

Run `PySetupSystemsTests.WorkerRangesReplayEveryTickIncludingSharedContacts` to compare 120 ticks with one and four workers. It checks the world digest, character velocity components and wheel speeds for 193 characters, 49 cars and 32 shared crates. `MixedControllerChunksKeepInputsAndWheelState` reports submission time, time through completion and managed bytes on the calling thread after warmup.

### Reproduce a spawn across ECS worlds

Entity and chunk order can differ between an Editor bake, a streamed SubScene and a server. When native body IDs need to agree, add a `PySpawnOrder` to each actor before its first fixed step. Give each actor a distinct `Value` in the same order on every host. The key sets relative order. Py assigns the native body ID. The body, character and vehicle systems each sort their own pending batch. Use the same tick and category for each spawn on every host. Equal keys keep query order, and a missing key sorts as `int.MaxValue`. Avoid both in replicated batches.

The order is consulted only on structural changes. It leaves already spawned bodies alone. To compare simulations, check the entire `World.Digest()` each fixed tick. Matching just the visible positions can miss different IDs and differences in the warm contact state.

### Connect two bodies with a joint

In a SubScene, add **py > py Joint** to an empty GameObject. Drag two different **py Body** components into **Body A** and **Body B**. Use a static body for a fixed support and a dynamic one for a moving part. Both objects need body assets. Anchors use each body's local coordinates and the absolute scale used for its shape. Selecting the joint shows the two pivots and their connection. For a hinge or slider, the short lines mark the local axes. Align the axes in world space. The reference vectors set the zero angle.

- For a swinging gate, choose **Hinge** and place both anchors on the same hinge pin. Set both axes to local Y for upright objects. Enable **Limit** and set angles in degrees. Choose **Target** and set a target of zero to return the gate to its resting angle. Tune stiffness, damping and maximum torque.
- For a sliding platform, choose **Prismatic** and set the axes along the track. Minimum, maximum and target are in metres. **Speed** uses metres per second for a slider and degrees per second for a hinge. **Max Effort** limits the drive in newtons or newton metres. A zero cap disables the speed motor and leaves a target drive uncapped.
- **Fixed** locks both frames together. **Ball Socket** joins the pivots while allowing rotation. **Distance** sets a range of lengths. **Rope** sets a maximum length. A positive **Break Impulse** lets the solver break the joint. The broken flag persists on `PyJoint.Constraint`.

`PyStepSystem` adds active joints after caller-owned native joints and removes them after the solve. Lower **Order** values solve first. Ties use the physics IDs of **Body A** and **Body B** in that order. Two joints on the same ordered pair follow the authored hierarchy using the baker's `StableId`. Drag their parent groups into a different order to change that tie, or give them different **Order** values to make the choice explicit.

Give replicated bodies matching `PySpawnOrder` values on all peers. Set distinct, persistent `PyJoint.StableId` values for runtime joints that share both endpoints and priority, including copies of one prefab. Equal keys fall back to the local entity. A hierarchy reorder can change an existing replay, so keep the same baked data during a match. Disabling the joint, disabling either endpoint or stopping the system clears stored impulses. An unloaded endpoint cannot bind a replacement through a reused body ID.

For rollback, capture and restore the ECS `PyJoint` components and endpoint bindings alongside the native world at the same completed tick. A plain `World` snapshot excludes these authored constraints, their impulses and their break state.

## Burst

The whole step runs under Burst, on Unity's job threads and Unity's allocator, and gives the same bits as plain .NET.

One step, two hosts. Everything under `src/` is shared byte for byte except `Host/`, two files that each side writes for itself:

| File | In .NET (`src/Py/Host`) | In Unity (`Py/Host`) |
|---|---|---|
| `PyMemory.cs` | `Marshal.AllocHGlobal`, or the functions given to `SetAllocator` | `UnsafeUtility.MallocTracked` / `FreeTracked`, `Allocator.Persistent` |
| `StepPool.cs` | py's own sleeping threads | a Burst `IJobParallelFor` that lends job threads for the length of the step |

`sync-unity.sh` leaves `Host/` alone on both sides. `SyncTests` checks that both have the same files and that no other file of the core names Unity.

How workers share a step (`Threading/StepTeam.cs`): the leader publishes a phase by clearing a 64-bit mask of worker ids. Any thread claims an id with one compare-exchange and runs that id's range. The leader then runs every id nobody claimed, and waits only for the ids that were claimed. There is no barrier, so a step finishes whether one thread shows up or sixty-four, and late or missing job threads cannot deadlock it. A helper with nothing to claim asks its host whether to keep waiting (`StepPool.Wait`): .NET's threads park and are woken by the next phase, Unity's job threads spin for `StepHelpers.IdleSpins` pauses and then return to the job system.

Ways to step:

- `PyJobs.ScheduleStep(world, workers, dependsOn)`: the whole step as jobs, nothing on the main thread. `workers` 0 is automatic.
- `world.Step(workers)` on the main thread: leads the step there and borrows job threads. Inside a job it runs alone.
- `World.Open(world, workers)` once, then `World.Join(world)` from any threads: what the jobs call, for a scheduler of your own. Wait until every `Join` has returned before you open, read, change or dispose the world again. The step is done when the first one returns, but the others may still be on their way out.
- `World.Help(world)` from any thread at any time: runs at most one free piece of the step that is open and returns at once (1 ran a piece, 0 nothing free now, -1 no step open), never waiting. One thread leads with `Open` and `Join`, and pool threads mix `Help` with other work, so py, Gi pieces and tl share one pool. See [PERF.md](PERF.md#one-pool-for-py-gi-and-tl-22-december-2026).

Batched raycasts as jobs: `PyJobs.ScheduleRaycasts(world, inputs, hits, count, batch, dependsOn)` schedules a Burst `PyRaycastJob` (`IJobParallelFor`, one index per `batch` rays, default `PyJobs.RayBatch` 64) that calls `World.CastRays` on its range. `CastRays` only reads the world and keeps its scratch on the stack, so any number of ray jobs can run at once, but none while the world steps: pass the step's handle as `dependsOn`, and in Entities register a read of `PyWorld` and chain `state.Dependency` as for any job that reads the world. Each hit is the one `CastRays` returns for the same ray in one call over all of them, bit for bit, whatever `batch` is (`RaycastJobTests` in .NET, `PyRaycastJobTests` in the package): `batch` is rounded up to whole blocks of `World.RayBlock` (16) rays, because each `CastRays` call starts its blocks at its first ray. It uses the 16-ray block kernel, not one `CastRay` per index. Unity cannot see the raw pointers, so keep the world, `inputs` and `hits` alive until the returned handle completes, and pass that handle to the next step, to any job that writes the same `hits`, and before you dispose the buffers.

If a step throws because memory ran out, every worker is let go and other worlds keep working, but that world is half stepped: restore a snapshot or dispose it. After a restore the world steps with the same bits as before; `RecoveryTests` fails every single allocation of a step and of a restore in turn and checks that, and that no block is leaked or freed twice. In .NET the exception reaches the caller of `Step`, with the worker's own exception as its `InnerException`. Under Burst in a player an exception ends the program, as for any Burst job.

Rules:

- Job threads that help a step spin between phases. Two limits keep them from starving other systems: `PyWorld.Workers = 0` (the default) takes at most `JobsUtility.JobWorkerCount - 1` job threads, and a helper that finds nothing to claim for `StepHelpers.IdleSpins` spins (`Common.Pause`, default 16,384) leaves the step and gives its thread back to the job system. Leaving is safe at any point, because the leader runs every id nobody claimed, and it never changes results. A helper that leaves ends its job index. Unity can hand that thread another index of the same step while indices remain; it takes work that is ready there but does not spin again in that step (up to thread index 63), so the unused indices drain at once and the remaining phases run on fewer threads: keep the budget longer than py's longest serial gap (measured in .NET on 4 workers of a 2.1 GHz Xeon: 0.06 ms at 1,000 boxes, 0.27 ms at 4,000 and 0.78 ms at 10,000; it grows with the body count). How long one `pause` takes depends on the processor (16,384 of them took 0.7 ms on that Xeon), and ARM's is much shorter, so the same count is a shorter time on a phone: measure it there (see Measure the shared step below). `StepHelpers.IdleSpins = -1` restores the old behaviour (helpers stay until the step ends), `0` makes them leave at the first idle moment.
- Compile your own jobs that step or query py with `[BurstCompile(FloatPrecision.High, FloatMode.Strict)]`. `Fast` and `Deterministic` change results (`Deterministic` flushes tiny numbers to zero, .NET does not).
- Burst compiles `~v` on a `Vector128`/`Vector256` to all ones, without an error. Use `Wide.Not`. `BurstTrapTests` scans the built assemblies for it and for the other vector calls Burst gets wrong.

### Batched raycasts, measured

Windows 11, Ryzen 5 8500G (6 cores, 12 threads), Unity 7000.0.0b2, CoreCLR player with Burst, 24 December 2026. Rays fall into a field of 10,000 bodies. Median ms of one cast of all the rays: the median of 3 rounds, each the median of 9 casts. Threads counts the main thread.

| Rays | Threads | `World.CastRays`, one call | `PyJobs.ScheduleRaycasts` | One `CastRay` per job index, batch 64 |
|---|---|---|---|---|
| 256 | 1 | 0.029 | 0.029 | 0.031 |
| 256 | 4 | 0.029 | 0.030 | 0.031 |
| 256 | 12 | 0.030 | 0.035 | 0.031 |
| 4,096 | 1 | 0.988 | 0.986 | 0.989 |
| 4,096 | 4 | 0.996 | 0.309 | 0.342 |
| 4,096 | 12 | 1.004 | 0.178 | 0.174 |
| 100,000 | 1 | 25.654 | 25.850 | 26.578 |
| 100,000 | 4 | 27.610 | 8.048 | 7.903 |
| 100,000 | 12 | 27.681 | 3.403 | 3.403 |

`ScheduleRaycasts` gives the bits of the one call. With 4 threads or more it is 3 to 8 times faster from 4,096 rays up, and at 256 rays there is nothing to gain. Against a job that calls `CastRay` once per index, neither is clearly faster in this player: at 4,096 and 100,000 rays the two are within 3% of each other, except at 4,096 rays on 4 threads, where `ScheduleRaycasts` takes about 10% less time. That job rebuilds each ray from start and end, and 6 of 100,000 rays then differ from the one call by body or by more than 1 mm.

To run it, build the player of `benchmarks/Py.Unity.Bench` and add `-pybench-only batch`.

### Measure the shared step

Nothing in this repository runs Unity, so these numbers have to come from the Editor or a player. The question is how busy the job threads are while py steps next to other systems, and what the step costs.

1. In a project with `com.iafahim.py` and Entities, build a scene with a 10,000 box pile (or the Playground with more crates) and a few hundred characters. Add one more `ISystem` in `FixedStepSimulationSystemGroup` that does not touch `PyWorld` and schedules a Burst `IJobParallelFor` of 64 items, each about 30 µs of arithmetic (about 2 ms of work in all), on its own `state.Dependency`. It stands in for Gi, tl or SA. If bond is set up, use the real Gi `ProcessPiece` and tl jobs instead.
2. Make a Development player (or stay in the Editor with Burst on, safety checks off, leak detection off). Open Window > Analysis > Profiler, CPU Usage, Timeline view, and record 300 fixed steps.
3. Record three runs, changing only these settings before the first fixed step:
   - old: `PyWorld.Workers = JobsUtility.JobWorkerCount + 1` and `StepHelpers.IdleSpins = -1`;
   - new default: `PyWorld.Workers = 0`, `StepHelpers.IdleSpins` untouched (16,384);
   - eager leaving: `PyWorld.Workers = 0`, `StepHelpers.IdleSpins = 0`.
4. For each run read from the Timeline: the time from the first `PyOpenJob` to the end of the last `PyJoinJob` (py's step), the time from the start of the first item of the stand-in job to the end of its last item, and on each worker lane how much of py's step is covered by a `PyJoinJob` block. A `PyJoinJob` block on a helper lane that ends well before the leader's block is a helper that left. Hold Ctrl and select a range to get the summed time per marker.
5. Expected: with the old settings the stand-in job's items wait until py's step ends; with the default they run on the free thread during the step; with eager leaving they also run in py's serial gaps, and py's step gets longer. Report the three step times and the stand-in job's finish time.
6. Repeat on a phone (Development build, Autoconnect Profiler). There `Common.Pause` is much shorter, so also try `StepHelpers.IdleSpins = 65536` and `262144`, and pick the smallest value at which py's step time stops improving.
7. Check that nothing changed in the results: `PySetupSystemsTests.WorkerRangesReplayEveryTickIncludingSharedContacts` and the `BurstWorkersGiveTheManagedBits` cases pass in PlayMode with Burst on.

## What Unity 7 needs

- Unity 7 forwards `Unity.Mathematics` types to `UnityEngine.MathematicsModule`. An assembly with `noEngineReferences` cannot name `float3` (CS1069), so `Py.Unity` and `Py.Unity.Physics` have it off. `Py` has it off for its two `Host` files. `Py.Character` and `Py.Vehicles` keep it on, and `SyncTests` checks that.
- Every type with static fields must say whether Unity resets them between Play sessions (UAL0010, UAL0013). In Unity py has no static state of its own apart from the count of live blocks in `PyMemory`, which must outlive a Play session.
- Unity prints package warnings only for `file:` installs, not for git URLs.

## Playground and Burst verification, 21 Dec 2026

### Repeated Play sessions

In the Linux Vulkan Editor on 7000.0.0a23, **Reload Scene only** could leave the Game view showing only sky on subsequent plays. The simulation still had 18 live Py bodies and 22 renderable entities with valid bounds. Moving the camera and reimporting the scene did not restore visibility.

Stop Play mode. In **Edit > Project Settings > Editor > Enter Play Mode Settings**, set **When entering Play Mode** to **Reload Code and Scene**. Open `Playground.unity` and press Play twice, with a stop between sessions. Allow the SubScene to stream before judging each frame. The camera should show the blue character, yellow car, ramp, balls and stacked crates. Focus Game, move with WASD, jump with Space, drive with the arrow keys and apply the handbrake with Right Shift.

Full reload produced three consecutive visible sessions. Restoring **Reload Scene only** reproduced the blank view twice. Full reload restored rendering again. This is a tested Editor workaround on one configuration. The package leaves project reload preferences unchanged. A valid batch camera image alone does not verify repeated interactive Play sessions.

### Runtime checks

On Windows 11, Unity 7000.0.0b2 with Entities 7.0.0 and Unity Physics 7.0.0 ran 74 Play Mode tests (25 December 2026). All 74 passed. With Burst disabled, the 13 checks that need Burst failed as expected and the other 61 passed. Without Entities and Unity Physics the project compiles and its 26 tests pass. The Edit Mode run discovered zero package tests. Use Play Mode with `-assemblyNames Py.Unity.Tests` and check the XML count. A separate import compiled the core, character, vehicle and Unity adapters without Entities or Unity Physics. The Unity template emitted third-party warnings.

The Playground camera showed the runner, car, ramp, balls and crates with 18 live `PyBody` entities. One immediate render returned only sky. Rendering on 45 successive Editor updates produced the complete image. The Editor's Search database also logged an indexing exception on startup during the captures. Check the rendered output and the Console independently.

The point and layer behaviour was compared with the installed Unity Physics assembly, specifically `CollisionWorld.CalculateDistance(PointDistanceInput, ...)` and `CollisionFilter.IsCollisionEnabled`. Py keeps its own shape storage and filtering. `World.PointDistance` returns a signed distance, target point, normal, body, subkey and material. Use `UpdateBroadphase` after manually placing bodies. The collector overload preserves early exit. A tie for closest body uses the lower body index. The `IQueries` interface is unchanged.

## Earlier Unity run, 18 Dec 2026

Unity 7000.0.0a22 on Linux (Ryzen 5 8500G), Entities 7.0.0, Unity Physics 7.0.0, Burst 2.0.0, Mathematics 1.4.0, package installed with `file:`.

| Check | Result |
|---|---|
| Compile with Entities and Unity Physics, and without both | 0 errors, 0 warnings from py |
| `Py.Unity.Tests` in PlayMode, with both packages | 25 of 25, twice |
| The same with `--burst-disable-compilation` | only the 6 tests that check for Burst fail, 19 pass |
| `Py.Unity.Tests` in PlayMode, without them | all pass (the Entities and Unity Physics tests are compiled out) |
| The Burst step against the managed step, 90 ticks of 500 bodies, 1, 2, 4, 12 and 64 workers | same digest every tick, and a `[BurstDiscard]` counter proves no tick ran managed |
| py against Unity Physics: ray, cast and distance, bounds, overlap with and without a filter, cast into a moving sphere | agree within the tests' 1e-5 to 1e-3 |
| Cubes through `PyStepSystem` | fall, rest and allocate 0 B per tick on the main thread |
| `UnityPhysicsQueries` in a Burst job (`OverlapAabb`, `CastRay`) | compiles and runs under Burst |
| Linux players, CoreCLR x64 and IL2CPP x64 | all six golden scenarios match, `World.Step` and the Burst jobs, 1 and 4 workers |

Median ms of one step, a settled pile that never sleeps, Linux players:

| Bodies | Player | `World.Step`, 1 / 4 / 12 workers | Burst jobs, 1 / 4 / 12 workers | Burst jobs, automatic |
|---|---|---|---|---|
| 500 | CoreCLR | 0.35 / 0.20 / 0.22 | 0.32 / 0.20 / 0.22 | 0.21 |
| 500 | IL2CPP | 0.97 / 0.56 / 0.93 | 0.32 / 0.20 / 0.24 | 0.21 |
| 1,000 | CoreCLR | 0.69 / 0.32 / 0.40 | 0.64 / 0.31 / 0.44 | 0.28 |
| 1,000 | IL2CPP | 1.93 / 0.75 / 1.80 | 0.64 / 0.31 / 0.44 | 0.28 |
| 10,000 | CoreCLR | 6.94 / 2.67 / 1.66 | 6.53 / 2.65 / 1.61 | 1.62 |
| 10,000 | IL2CPP | 19.55 / 6.82 / 3.63 | 6.59 / 2.69 / 1.62 | 1.64 |

So on IL2CPP always step through the jobs. 12 workers lose to 4 on a small world, which is what the automatic count is for.

## Unity checklist

1. New Unity 7 project, add Entities and Unity Physics, then add the package with `file:` (Unity hides the warnings of git packages). The Console must show no errors or warnings from `com.iafahim.py`, no "has no meta file" messages and no `py: layout of ...` error (that line comes from `PyLayoutCheck` and covers Unity Physics too).
2. Remove Entities and Physics: the project must still compile. Their assemblies drop out, and `Py.Unity.Editor` names `Py.Unity.Physics` and `Unity.Physics` in its references and must not error when they are missing.
3. Put `"testables": ["com.iafahim.py"]` in `manifest.json` and run `Py.Unity.Tests` in PlayMode. EditMode lists 0 tests and still exits 0, so check the count. `UnityPhysicsQuerySurfaceMatchesPy` is the convention check the stubs cannot make: if it fails on the cast, note which of fraction, normal or position differs and by how much.
4. Build a player with CoreCLR and with IL2CPP, with the golden scenarios in it, and compare the text with `tests/Py.Tests/Golden`.
5. Run once with `--burst-disable-compilation`. Expect 13 failures: `BurstStepGivesTheManagedBits`, the four `BurstWorkersGiveTheManagedBits` cases, the three `BurstStepsAndReplaysWithSurfaceAndPairMaterials` cases, `BurstGrabMatchesManagedAcrossWorkerGroups`, `PoweredRagdollTicksGiveTheManagedBitsUnderBurst`, `UnityPhysicsQueriesRunInABurstJob`, `CharacterAndVehicleControllersRunUnderBurst` and `PointDistanceRunsInParallelUnderBurst`. All other tests should pass. Rerun with Burst enabled.

Not checked yet: the assembly of `PyCopyInJob` and `PyCopyOutJob` in the Burst inspector (they compile in the player builds).
