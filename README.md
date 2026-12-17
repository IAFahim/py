# py

Engine-free, deterministic physics for games, in plain C#. It runs and tests in .NET without opening Unity, and a thin Unity adapter plugs it into Unity Physics and ECS later.

What it holds:

- **Core** (`src/Py`): math with deterministic trig, shapes (sphere, capsule, box, cylinder, convex hull, triangle, quad, mesh, heightfield, compound), collision filters and materials shaped like Unity Physics, a BVH broadphase, and queries (raycast, shape cast, distance, overlap) with GJK and EPA.
- **Characters** (`src/Py.Character`): kinematic collide-and-slide, grounding, steps, slopes, ground snapping, moving platforms, and pushing other bodies, after Unity's Character Controller.
- **Vehicles** (`src/Py.Vehicles`): wheel casts, suspension, tyre friction, engine and gearbox, after Unity Vehicles.
- **Rigid bodies** (`World.Step`): swept pair finding, contact manifolds, a soft-step solver with friction, restitution and warm starting, speculative contacts, joints (ball, distance and rope, hinge with limits and motor, fixed, breakable, ball drives), and contact and trigger events.
- **Time**: everything steps by tick. Layer and mode spans (for example "hurt box active from tick 10 to 20") come from timelines and are a pure function of the tick, so rewind and resimulation give the same bits as a straight run.

All warm paths are unmanaged structs and flat buffers with zero managed allocation.

## Build and test

```sh
dotnet build py.slnx -c Release
dotnet test py.slnx -c Release
dotnet test tests/Py.Tests -c Release -p:PyNetStandard=true
```

The plan to production readiness is [PLAN.md](PLAN.md). Reference write-ups of the Unity packages py follows are in [docs/ref](docs/ref).
