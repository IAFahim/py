# py in Unity (`unity/com.iafahim.py`)

py stays plain .NET. The Unity package is a thin adapter: py's own source compiled by Unity, a reinterpret bridge to Unity.Mathematics, optional Entities glue and an optional Unity Physics query backend. No physics logic lives in the package.

Unity itself is not available on the machine that built this package, so everything here is compiled and tested against Unity's real sources or field-for-field stubs, never inside the editor. The checklist at the end is the part that still needs one real Unity run.

## Layout

```
unity/com.iafahim.py/
  package.json                 name com.iafahim.py, version = PyVersion, unity 2022.3
  README.md
  Runtime/
    Py/                        synced copy of src/Py           + Py.asmdef            (noEngineReferences)
    Py.Character/              synced copy of src/Py.Character + Py.Character.asmdef  (references Py)
    Py.Vehicles/               synced copy of src/Py.Vehicles  + Py.Vehicles.asmdef   (references Py)
    Py.Unity/                  PyUnity bridge, PyUnityLayout check (Py, Unity.Mathematics, Collections, Burst; noEngineReferences)
    Py.Unity.Entities/         components, copy jobs, PyStepSystem (only compiled when com.unity.entities >= 1.0 is present: PY_ENTITIES)
    Py.Unity.Physics/          UnityPhysicsQueries, UnityWheelGround, UnityImpulseSink, Filter/Material/hit mapping (only with com.unity.physics >= 1.0: PY_UNITY_PHYSICS)
  Editor/                      layout check at domain reload
  Tests/Runtime/               NUnit tests for the Unity Test Runner (UNITY_INCLUDE_TESTS)
```

Every folder carries a `csc.rsp` with `-nullable:enable` (py uses `?` annotations) and every file and folder carries a `.meta`.

Entities and Unity Physics are optional. Their assemblies use `versionDefines` to set `PY_ENTITIES` / `PY_UNITY_PHYSICS` when the package is installed and `defineConstraints` on the same symbol, so without the package the assembly is not compiled at all; the code is also wrapped in `#if` so the plain .NET check can compile it.

## Install

Package Manager, "Add package from git URL":

```
https://github.com/IAFahim/py.git?path=/unity/com.iafahim.py
```

The repository is private, so git on that machine needs credentials for it. For local work on py itself, add it to `Packages/manifest.json` as `"com.iafahim.py": "file:/path/to/py/unity/com.iafahim.py"`; Unity then compiles the files in place.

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
- `PY_UNITY_REF=<folder holding com.unity.mathematics, com.unity.physics, com.unity.entities>` makes `ReferenceTests` parse those sources and compare field order and types of `float3`, `float4`, `quaternion`, `RigidTransform`, `CollisionFilter`, `Material`, `LocalTransform` and the values of `CollisionResponsePolicy`, `CombinePolicy`, `MaterialFlags` with the stubs (passes for Mathematics 1.3.3, Physics 1.5.0, Entities 1.5.0). Without the variable the test returns at once.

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

`ToUnity` / `ToPy` copy by value through a pointer reinterpret (`*(float3*)&v`), `AsUnity` / `AsPy` return a `ref` or pointer to the same memory (`UnsafeUtility.As`), so `NativeArray<V3>.Reinterpret<float3>()` and friends are free. All of them are static, stateless and Burst-compatible.

C# has no `static_assert` on struct sizes, so the check is `PyUnityLayout.Check()` (0 = every size and offset above matches). `Editor/PyLayoutCheck.cs` runs it on every domain reload and logs an error if py or Unity.Mathematics ever changes layout; the plain .NET `LayoutTests` assert the same facts in the gate.

## Entities glue (`PY_ENTITIES`)

- `PyWorld : IComponentData` holds a `World*` (made with `PyWorld.Create(capacity)` on `UnsafeUtility.Malloc`, freed with `Dispose()`), one singleton per Entities world.
- `PyBody { int Id }` links an entity to a py body. `PyDriven` tags bodies whose `LocalTransform` drives py (kinematic, moved by game code); all other `PyBody` entities are driven by py.
- `PyStepSystem` (`FixedStepSimulationSystemGroup`) schedules, with no main-thread sync: `PyCopyInJob` (Burst `IJobChunk`, `LocalTransform` to `Body.Pose` for driven entities), `PyStepJob` (`World->Step()`), `PyCopyOutJob` (Burst `IJobChunk`, `Body.Pose` to `LocalTransform` position and rotation, scale untouched). The copies read raw chunk pointers (`GetComponentDataPtrRO/RW`) into `PyTransforms.CopyIn/CopyOut`, plain static loops that are also tested in .NET (0 bytes allocated).
- py's tick is still py's: `World.FixedDelta` is not touched. Set the group's timestep and `FixedDelta` to the same value.
- `PyStepJob` is a managed job unless `PY_BURST_STEP` is defined (see Burst below).

## Unity Physics backend (`PY_UNITY_PHYSICS`)

`UnityPhysicsQueries` has the same entry points as py's `World` queries, generic over py's collectors: `CastRay<C>`, `CastShape<C>`, `Distance<C>`, `PointDistance<C>` plus the closest-hit overloads. Each wraps py's collector in a Unity `ICollector<T>` adapter, calls `CollisionWorld`, and maps hits:

- `Fraction`, `Position`, `SurfaceNormal` (reinterpret), `RigidBodyIndex` to `Body`, `ColliderKey.Value` to `SubKey`.
- `Material`: the `ushort` from `BodyMaterials[rigidBodyIndex]` when that map is given, else 0.
- `IgnoreBody` is applied in the adapter. Ray and point queries pass py's `Filter` to Unity as the query filter. Collider casts and collider distance have no query filter in Unity, so the adapter tests py's filter against the hit body's leaf filter (`Collider.GetCollisionFilter(ColliderKey)`); give the query collider blobs `CollisionFilter.Default` so they do not filter twice.
- py shape ids used as casters map to Unity colliders through `Shapes`, a `NativeArray<BlobAssetReference<Collider>>` indexed by py shape id.

Vehicles run on it: `UnityWheelGround : IWheelGround` (the `WorldGround` logic on Unity Physics: closest solid hit, triggers and `None` responses skipped, ray distance measured from the tyre, `Surface` = the hit material's `CustomTags`, optional grip table, `BodyVelocity` from `PhysicsWorld.GetLinearVelocity`) and `UnityImpulseSink : IImpulseSink` (`PhysicsWorld.ApplyImpulse` on dynamic bodies), for `VehicleBatch.Step` and `VehicleBatch.ApplyReactions`.

Characters do not yet: `CharacterQueries` reads `World*` directly (`s.World->CastShape`, candidate gathering from `World.Bounds`), so the controller needs a query-backend type parameter in `src/Py.Character` before it can run on `UnityPhysicsQueries`. That is a behaviour change in src and was left for the character thread.

## Burst

What is known without the editor:

- The bridge, `PyTransforms`, both copy jobs and the query adapters use only pointers, `NativeArray`, unmanaged structs and static methods: Burst-safe by construction.
- py's queries, narrow phase, GJK, character and vehicle kernels are unmanaged structs and static methods, but the call graph of `World.Step` reaches `Buf<T>.Reserve` / `AlignedBuf<T>.Reserve` / `DynamicsScratch` (`Marshal.AllocHGlobal`, `ReAllocHGlobal`, `FreeHGlobal`), `Buffer.MemoryCopy` and `Span<T>.Clear`. Burst does not support the `Marshal` allocation calls, so a Burst-compiled `World.Step` is expected to fail to compile until py gets an allocator hook (for example `UnsafeUtility.Malloc` behind a define). `PyStepJob` is therefore a plain managed job by default; define `PY_BURST_STEP` to try Burst on it.
- `World.Step(workers > 1)` uses py's own `StepPool` threads; inside a job use `Step()` (one worker).
- Burst compiles only reachable code, so `ToString`, `GetHashCode` and `HashCode.Combine` in py's math types do not matter unless called.

## Untested without Unity

- Any compile by Unity's own compiler, Burst, IL2CPP or the job safety system.
- The `.asmdef` files: `versionDefines` + `defineConstraints` behaviour, references by name to optional assemblies, `noEngineReferences`, `csc.rsp`.
- `.meta` files accepted by the importer.
- The Entities system at runtime (scheduling, `GetComponentDataPtrRW` change versions, singleton lookup).
- `UnityPhysicsQueries` against a real `CollisionWorld`: the .NET tests feed the adapters planted hits through stubs, which proves the mapping, filtering, ignore and closest logic, but not that py's and Unity's normal and position conventions agree (the play mode test below checks that).

## Checklist for the first Unity run

1. New Unity 6000.0 project, add Entities 1.5 and Unity Physics 1.5, then add the package from the git URL (or `file:`). Console must show no errors from `com.iafahim.py` and no "has no meta file" messages. The one warning to expect is CS0436 if Unity's class library already ships `SkipLocalsInitAttribute` (py declares its own for netstandard2.1); note it if it appears.
2. Check that `Py`, `Py.Character`, `Py.Vehicles`, `Py.Unity`, `Py.Unity.Entities`, `Py.Unity.Physics` appear in the Project window's Packages view and that no layout error was logged at domain reload.
3. Remove Entities and Physics: the project must still compile (their assemblies drop out).
4. Window > General > Test Runner: enable tests for the package (`"testables": ["com.iafahim.py"]` in `manifest.json`), run `Py.Unity.Tests` in Edit Mode and Play Mode: `LayoutMatchesUnityMathematics`, `ConversionsKeepBits`, `WorldStepsInUnity`, `TransformsCopyBothWays`, `UnityPhysicsBackendMatchesPyQueries`.
5. Jobs > Burst > Open Inspector: `PyCopyInJob` and `PyCopyOutJob` compile; look at their assembly (two loads and two stores per entity, no calls).
6. Define `PY_BURST_STEP` in Player settings and record whether `PyStepJob` compiles under Burst and which call it rejects.
7. A scene with a `PyWorld` singleton, a static ground and a few `PyBody` cubes: play, cubes fall and rest, Profiler shows the three jobs on worker threads and 0 GC alloc per frame in the system.
8. Build a player (Mono and IL2CPP) once.
