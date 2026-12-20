# py

Engine-free, deterministic physics for games, in plain C#. It runs and tests in .NET without opening Unity, and a thin Unity package (`unity/com.iafahim.py`) plugs it into Unity, Entities and Unity Physics today: see [docs/UNITY.md](docs/UNITY.md).

## Find a mechanic

[Choose a physics building block](docs/MECHANICS.md) by player action, try it in Unity and open the matching C# example. For shared worlds, start with [late jumps on a moving platform](tests/Py.Examples/PlatformRollback.cs) and the [multiplayer guide](docs/MULTIPLAYER.md). Check the [measured tick and memory costs](docs/PERF.md) before choosing capacities.

## Play and inspect Py

Run `dotnet run -c Release --project tools/Py.Replay` for a [four-driver multiplayer replay](docs/SHOWCASE.md#multiplayer-replay). Compare prediction, server positions and the observer’s delayed view on three recorded network profiles. The runner checks real loopback UDP delivery against an in-process control.

Build the [offline lab and arcade](docs/SHOWCASE.md) with `cd tools/Py.Showcase && npm ci && npm run build`. Open `dist/Py-Showcase.html` in a browser. Compare 47 recordings across 21 experiments or play 16 physics games with 200 levels each. The arcade runs the C# simulation locally through WebAssembly. The Unity tab walks through the Playground sample.

## What it holds

- **Core** (`src/Py`): math with deterministic trig, shapes (sphere, capsule, box, cylinder, convex hull, triangle, quad, mesh, heightfield, compound), collision filters and materials shaped like Unity Physics, a BVH broadphase, and queries (raycast, shape cast, signed point and shape distances, overlap) with GJK and EPA.
- **Characters** (`src/Py.Character`): kinematic collide-and-slide, grounding, steps, slopes, ground snapping, moving platforms, and pushing other bodies, after Unity's Character Controller.
- **Vehicles** (`src/Py.Vehicles`): wheel casts, suspension, tyre friction, engine and gearbox, after Unity Vehicles.
- **Rigid bodies** (`World.Step`): swept pair finding, contact manifolds, a soft-step solver with friction, restitution and warm starting, speculative contacts, joints (ball, distance and rope, hinge with limits and motor, fixed, breakable, ball drives), and contact and trigger events.
- **Time**: everything steps by tick. Layer and mode spans (for example "hurt box active from tick 10 to 20") come from timelines and are a pure function of the tick, so rewind and resimulation give the same bits as a straight run.
- **Gameplay**: ragdolls with cone-twist joints, water, wind, gravity zones and explosions, projectiles and bullet bodies, destruction, ropes and cloth, dynamic triangle meshes, and a platformer layer (jumps, dash, wall run, ledges, swimming, ropes, gliding, rolling).
- **Netcode**: snapshots and deltas, quantised body state with relevancy, lag compensation, render interpolation and error smoothing, and a tested client/server prediction loop for cars.

New to py? Start with [docs/GETTING_STARTED.md](docs/GETTING_STARTED.md): short recipes for a first scene in Unity, bodies and shapes, joints, queries, characters, items on bones, ropes and chains, and rollback, with every example compiled and tested.

Making a multiplayer game? Then read [docs/MULTIPLAYER.md](docs/MULTIPLAYER.md), a guide with compiled examples.

How fast is it next to Unity Physics? [benchmarks/Py.Unity.Bench](benchmarks/Py.Unity.Bench/README.md) runs the same scenes in both engines in one Unity player: py is faster on box stacks and raycasts, Unity Physics on joint chains and on many threads.

The simulation uses unmanaged structs and flat buffers. [Allocation tests and measurements](docs/AUDIT.md) cover specific paths. A new peak in contacts or entities can grow native buffers.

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

The plan to production readiness is [PLAN.md](PLAN.md). Reference write-ups of the Unity packages py follows are in [docs/ref](docs/ref).
