# py in Unity (`unity/com.iafahim.py`)

py stays plain .NET. The Unity package is a thin adapter: py's own source compiled by Unity, a reinterpret bridge to Unity.Mathematics, optional Entities glue and an optional Unity Physics query backend. No physics logic lives in the package.

The package is compiled and tested two ways: in plain .NET against Unity's real sources or field-for-field stubs (part of the gate), and inside the Unity 7 editor. The checklist at the end is the Unity run, with the results of the last one.

## Layout

```
unity/com.iafahim.py/
  package.json                 name com.iafahim.py, version = PyVersion, unity 2022.3
  README.md
  Runtime/
    Py/                        synced copy of src/Py           + Py.asmdef            (noEngineReferences)
    Py.Character/              synced copy of src/Py.Character + Py.Character.asmdef  (references Py)
    Py.Vehicles/               synced copy of src/Py.Vehicles  + Py.Vehicles.asmdef   (references Py)
    Py.Unity/                  PyUnity bridge, PyUnityLayout check (Py, Unity.Mathematics, Collections, Burst; sees the engine's math module)
    Py.Unity.Entities/         components, copy jobs, PyStepSystem (only compiled when com.unity.entities >= 1.0 is present: PY_ENTITIES)
    Py.Unity.Physics/          UnityPhysicsQueries, UnityWheelGround, UnityImpulseSink, Filter/Material/hit mapping (only with com.unity.physics >= 1.0: PY_UNITY_PHYSICS)
  Editor/                      layout check at domain reload
  Tests/Runtime/               NUnit tests for the Unity Test Runner, PlayMode (UNITY_INCLUDE_TESTS)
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

`tools/sync-unity.sh` copies every `*.cs` of `src/Py`, `src/Py.Character` and `src/Py.Vehicles` (not `bin/`, `obj/`) into `Runtime/<assembly>/` with the same folder structure, writes the `.asmdef` and `csc.rsp`, sets `package.json` `version` from `Directory.Build.props` `PyVersion`, deletes every `.meta` and writes them again. GUIDs are `md5("com.iafahim.py/" + relative path)`, so the same tree always produces the same files on any machine and a moved file gets a new GUID.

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

Unity defines neither `NET` nor `NET5_0_OR_GREATER`, so it compiles py's scalar netstandard paths (the ones `dotnet test tests/Py.Tests -p:PyNetStandard=true` covers); Burst vectorises those. Unity's C# is version 9.

`tests/Py.Unity.Check/` mirrors the package's assemblies as netstandard2.1 projects with `LangVersion 9`, nullable on and warnings as errors, compiled from the files under `unity/` (not from `src/`):

| Check project | Compiles | Against |
|---|---|---|
| `Py/Unity.Py.csproj` | `Runtime/Py` | netstandard2.1 |
| `Py.Character/`, `Py.Vehicles/` | their Runtime folders | Py above |
| `Py.Unity/Unity.Py.Unity.csproj` | `Runtime/Py.Unity*`, `Editor`, `Tests/Runtime`, with `PY_ENTITIES;PY_UNITY_PHYSICS;UNITY_INCLUDE_TESTS` | the stubs, NUnit 3.14 |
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

C# has no `static_assert` on struct sizes, so the checks are `PyUnityLayout.Check()` (V3, Q, Pose) and, when Unity Physics is installed, `PyPhysicsLayout.Check()` (Filter, Aabb, PointInput, OverlapAabbInput); 0 means every size and offset above matches. `Editor/PyLayoutCheck.cs` runs both on every domain reload and logs an error if py, Unity.Mathematics or Unity Physics ever changes layout; the plain .NET `LayoutTests` and `QuerySurfaceTests` assert the same facts in the gate.

## Entities glue (`PY_ENTITIES`)

- `PyWorld : IComponentData` holds a `World*` (made with `PyWorld.Create(capacity)` on `UnsafeUtility.Malloc`, freed with `Dispose()`), one singleton per Entities world.
- `PyBody { int Id }` links an entity to a py body. `PyDriven` tags bodies whose `LocalTransform` drives py (kinematic, moved by game code); all other `PyBody` entities are driven by py.
- `PyStepSystem` (`FixedStepSimulationSystemGroup`) schedules, with no main-thread sync: `PyCopyInJob` (Burst `IJobChunk`, `LocalTransform` to `Body.Pose` for driven entities), `PyStepJob` (`World->Step()`), `PyCopyOutJob` (Burst `IJobChunk`, `Body.Pose` to `LocalTransform` position and rotation, scale untouched). The copies read raw chunk pointers (`GetComponentDataPtrRO/RW`) into `PyTransforms.CopyIn/CopyOut`, plain static loops that are also tested in .NET (0 bytes allocated).
- py's tick is still py's: `World.FixedDelta` is not touched. Set the group's timestep and `FixedDelta` to the same value.
- `PyStepJob` is a managed job unless `PY_BURST_STEP` is defined (see Burst below).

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

Characters: every environment query `CharacterQueries` makes is on `IQueries` now (`CastShape`, `Distance` and `CastRay` into `AllCollector`s over the context buffers, `OverlapAabb` into a `BodyListCollector` for the region gather), plus two body facts the Unity backend also answers (`IsDynamic`, `BodyBounds`; py reads them from `World.Bodies` and `World.Bounds`). `QuerySurfaceTests.CharacterStyleQueriesRunOnBothBackends` runs those exact call shapes on a py `World` and on `UnityPhysicsQueries`. The controller itself still calls `s.World->...`: switching it means `CharacterQueries` taking `Q : struct, IQueries` and reading body facts through the backend, which changes `src/Py.Character` and is left to the character thread. Body ids differ between the two worlds (a hit's `Body` is a Unity rigid body index), so a character that keeps its own body in a py `World` while querying Unity colliders must not use py `BodyMath` on Unity hit ids.

## Authoring, bootstrap and the Playground sample (`PY_ENTITIES`)

A designer builds a py scene without code: assets hold the numbers, authoring components on GameObjects in a SubScene reference them, bakers turn them into components, and four systems in `FixedStepSimulationSystemGroup` create and step everything before `PyStepSystem`.

| Asset (Create > py > ...) | Authoring component (Add Component > py > ...) | Baked components | System that reads them |
|---|---|---|---|
| `PyWorldAsset`: gravity, capacity, solver passes, substeps | `PyWorldAuthoring` | `PyWorldSettings` | `PyWorldBootstrapSystem` creates the `PyWorld` on an entity of its own the first time settings are loaded, applies changed settings (after completing the step's jobs), sets `World.FixedDelta` to the group's delta, and disposes the world in `OnDestroy`. It leaves alone a `PyWorld` it did not make, and it does nothing while two `PyWorldSettings` are loaded (it logs that once). |
| `PyBodyAsset`: static, dynamic or kinematic; box, sphere or capsule at scale 1; mass, friction, restitution, layers | `PyBodyAuthoring` (shape scaled by the object's scale) | `PyBodyDefinition` | `PyBodySpawnSystem` adds the shape and body, then `PyBody`, `PyBodyCleanup` (and `PyDriven` for kinematic). A destroyed entity leaves `PyBodyCleanup`, and the system removes its body. Equal materials share one slot. |
| `PyCharacterAsset`: capsule, mass, ground and air speeds, jump, own gravity, slope, snapping, steps, layers | `PyCharacterAuthoring` (at the feet) | `PyCharacterDefinition`, `PyCharacterControl`, `PyCharacterInput`, `PyCharacterState` | `PyCharacterSystem` adds the character (a kinematic `Character` body), copies `PyCharacterInput` in, runs py's `BasicRules` per character with that character's control values, writes `PyCharacterState` back and clears `Jump`. |
| `PyVehicleAsset`: chassis, wheels, suspension, tyres, engine curve, gears, steering, brakes, aero | `PyVehicleAuthoring` | `PyVehicleDefinition`, `PyWheel` and `PyVehicleTable` buffers, `PyVehicleInput`, `PyVehicleState` | `PyVehicleSystem` adds the chassis, gathers every vehicle into packed arrays, runs `VehicleWorld.Step`, stores motions, wakes, applies wheel reactions, and scatters vehicle and wheel state back. |

- Every asset's defaults are py's own: `PyCharacterAsset` reads `CharacterProperties.Default`, `BasicControlParams.Default`, `StepParams.Default` and `DefaultRules`, `PyVehicleAsset` reads `VehiclePresets.Car`, `WriteCarWheels` and `WriteCarTable`, `PyWorldAsset` matches `World.Create`. `SetupTests` checks each against the library, and that a car stepped through `PyVehicleHost` gives the same world digest every tick as the same car stepped with `VehicleWorld` directly.
- Game code drives characters and vehicles by writing `PyCharacterInput` and `PyVehicleInput` (a player, an AI or a test are interchangeable). `Jump` is a request: it stays set until a fixed tick uses it.
- The character and vehicle systems run on the main thread and are not Burst-compiled: they complete the previous step's jobs (`CompleteDependencyBeforeRW<LocalTransform>`) and call py directly. Their state (`PyCharacterHost`, `PyVehicleHost`) belongs to the system and is freed in `OnDestroy`.
- Not covered yet: moving platforms for characters (`CharacterSystem.AddPlatform` is not called for kinematic bodies), wheel shapes other than rays, and meshes, hulls or compounds as body shapes.
- Bakers live in `Editor/Bakers` (`Py.Unity.Bakers`, Editor only); assets and authoring in `Runtime/Py.Unity.Authoring`. Both compile only with Entities. The .NET check compiles them, and the sample, against the stubs in `tests/Py.Unity.Check`.

The **Playground** sample (`Samples~/Playground`, import it from the Package Manager) has a builder: menu **py Playground > Build Scene** makes the scene, a SubScene with ground, ramp, crates, balls, a character and a car, and, on the first build only, the assets in `Settings/` (World, Ground, Crate, Ball, Player, Car, Controls, materials). **Rebuild Scene…** asks before replacing the two scenes and keeps `Settings/`. Its `PlaygroundInputSystem` reads `InputActionReference`s from `Settings/Controls.inputactions` and writes the two input components. It needs Entities, Entities Graphics, the Input System and URP. Its README lists what to change where.

Unity checks for this part:

1. Import the Playground sample, run **py Playground > Build Scene**, and press Play: crates and balls fall and rest, WASD and Space move and jump the character, the arrow keys and Right Shift drive the car. The Console shows no errors or warnings from `com.iafahim.py` or the sample.
2. Change a number in each asset (crate mass, character jump speed, car engine torque, world gravity) and see the behaviour change; clear the Body on one crate and see the baker's error naming the missing asset.
3. Run `PySetupSystemsTests` in PlayMode (`Py.Unity.Tests`): the five systems step bodies, a character and a car in a hand-made world and remove all three bodies when their entities are destroyed.

## Burst

What is known:

- The bridge, `PyTransforms`, both copy jobs and the query adapters use only pointers, `NativeArray`, unmanaged structs and static methods: Burst-safe by construction.
- py's queries, narrow phase, GJK, character and vehicle kernels are unmanaged structs and static methods, but the call graph of `World.Step` reaches `Buf<T>.Reserve` / `AlignedBuf<T>.Reserve` / `DynamicsScratch` (`Marshal.AllocHGlobal`, `ReAllocHGlobal`, `FreeHGlobal`), `Buffer.MemoryCopy` and `Span<T>.Clear`. Burst does not support the `Marshal` allocation calls, and it also reaches the worker pool's thread start, which is the first thing Burst rejects (BC1016 in `StepPool.Grow`), also for a one-worker step. `PyStepJob` is therefore a plain managed job by default; define `PY_BURST_STEP` to try Burst on it.
- `World.Step(workers > 1)` uses py's own `StepPool` threads; inside a job use `Step()` (one worker).
- Burst compiles only reachable code, so `ToString`, `GetHashCode` and `HashCode.Combine` in py's math types do not matter unless called.

## What Unity 7 needs

- Unity 7 forwards `Unity.Mathematics` types to `UnityEngine.MathematicsModule`. An assembly with `noEngineReferences` cannot name `float3` (CS1069), so `Py.Unity` and `Py.Unity.Physics` have it off. `Py`, `Py.Character` and `Py.Vehicles` keep it on, and `SyncTests` checks that.
- Every type with static fields must say whether Unity resets them between Play sessions (UAL0010, UAL0013). `StepPool`, `SpinBarrier` and `PyMemory` keep theirs: worker threads, their locks and the allocator hook outlive a Play session. The attribute is declared in `src/Py/Memory/NoAutoStaticsCleanup.cs`, because an engine-free assembly cannot see Unity's own.
- Unity prints package warnings only for `file:` installs, not for git URLs.

## Last Unity run, 18 Dec 2026

Unity 7000.0.0a22 on Linux, Entities 7.0.0, Unity Physics 7.0.0, Burst 2.0.0, Mathematics 1.4.0, package installed with `file:`.

| Check | Result |
|---|---|
| Compile with Entities and Unity Physics, and without both | 0 errors, 0 warnings from py |
| `Py.Unity.Tests` in PlayMode, with both packages | 10 of 10 |
| `Py.Unity.Tests` in PlayMode, without them | 3 of 3 (the rest is compiled out) |
| py against Unity Physics: ray, cast and distance, bounds, overlap with and without a filter, cast into a moving sphere | agree within the tests' 1e-5 to 1e-3 |
| Cubes through `PyStepSystem` | fall, rest and allocate 0 B per tick on the main thread |
| `UnityPhysicsQueries` in a Burst job (`OverlapAabb`, `CastRay`) | compiles and runs under Burst |
| Linux player, CoreCLR x64 | every golden scenario matches at 1 and 4 workers |
| Linux player, IL2CPP x64 | every golden scenario matches at 1 and 4 workers |
| Android player, IL2CPP ARM64, Snapdragon 680 phone | every golden scenario matches at 1 and 4 workers |
| `PyStepJob` with `PY_BURST_STEP` | does not compile: BC1016 on the lambda that starts a worker thread in `StepPool.Grow` |

The players ran `tools/Py.Golden/Scenarios.cs` and `Crowd.cs` inside Unity and compared the text with `tests/Py.Tests/Golden` (commit `78e43ce`, the five scenarios from before `town-rest`).

## Unity checklist

1. New Unity 7 project, add Entities and Unity Physics, then add the package with `file:` (Unity hides the warnings of git packages). The Console must show no errors or warnings from `com.iafahim.py`, no "has no meta file" messages and no `py: layout of ...` error (that line comes from `PyLayoutCheck` and covers Unity Physics too).
2. Remove Entities and Physics: the project must still compile. Their assemblies drop out, and `Py.Unity.Editor` names `Py.Unity.Physics` and `Unity.Physics` in its references and must not error when they are missing.
3. Put `"testables": ["com.iafahim.py"]` in `manifest.json` and run `Py.Unity.Tests` in PlayMode. EditMode lists 0 tests and still exits 0, so check the count. `UnityPhysicsQuerySurfaceMatchesPy` is the convention check the stubs cannot make: if it fails on the cast, note which of fraction, normal or position differs and by how much.
4. Build a player with CoreCLR and with IL2CPP, with the golden scenarios in it, and compare the text with `tests/Py.Tests/Golden`.
5. Build once with `PY_BURST_STEP` defined and record what Burst rejects.

Not checked yet: the assembly of `PyCopyInJob` and `PyCopyOutJob` in the Burst inspector (they compile in the player builds), and Burst over collectors that grow through `Marshal` (`AllCollector`, `BodyListCollector`), which waits for the allocator hook (`PyMemory.SetAllocator`) to be wired to `UnsafeUtility.Malloc`.
