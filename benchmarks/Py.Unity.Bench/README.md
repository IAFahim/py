# py against Unity Physics

The same scenes in both engines, in one release Unity player, under the same conditions. These are the first numbers that compare py with another engine; py's other benchmarks compare py with itself.

## Result (20 Dec 2026)

- **On one thread py is faster at every box scene**: 2.2x on a 1,000 box pile, 2.2x on 10,000 boxes, 2.5x on the pyramid, 3.5x on the tower. It is about the same as Unity on 10,000 spheres (5 % slower), and Unity is faster on joint chains (0.55 against 0.70 ms).
- **On 4 threads py is still faster on boxes** (1.5x on both piles), Unity is faster on spheres (1.2x) and on joint chains (2.2x).
- **On all 32 threads Unity scales better.** Unity wins the 10,000 box pile (2.9 against 4.4 ms) and the spheres, ties the 1,000 pile, and still wins the chains. py stays ahead on the pyramid and the tower. py's step stops getting faster after about 4 workers.
- **Raycasts: py is 2.3x faster at every thread count**, and the two engines agree: of 100,000 rays, one hits in one engine only, and every ray that hits in both lands within 1 cm.
- **With sleeping on, py's settled scenes cost almost nothing** (0.05 ms for a settled pile of 1,000, 0.6 ms for 10,000). Unity Physics has no sleeping, so it pays the full price every step.
- **Stability, Unity defaults:** the 210 box pyramid and the 20 box tower both fall down within 10 s, and settled piles keep a box moving at 3 to 7 m/s. With Unity's solver stabilization switched on, both stand and piles settle; that costs between 15 % less (piles) and 22 % more (the pyramid on one thread).
- **Stability, py:** the pyramid stands (top box moves 3 cm) and piles settle (0.02 m/s). Without sleeping, the 20 box tower does not fall, but its top box ends 4.5 m to the side and 0.7 m lower, so it slides or leans over 10 s. With sleeping on it stands within 11 cm.
- **Joints:** py holds ball joints three times tighter: the worst gap is 4 cm against 12 cm in Unity, and the mean gap at the end is 3 mm against 15 mm.
- **Characters cannot be compared.** Unity Physics ships no character controller. py's controller can run on Unity Physics as its backend (`UnityCharacterBodies`), but that measures py twice.

## Numbers

Median ms of one step, median of 3 rounds. Every step includes what a game pays in Entities: py is `PyStepSystem` (copy transforms in, step, copy out), Unity is `PhysicsSystemGroup` (build the physics world, step it, export transforms). Both finish all their jobs inside the timed region.

| Scene | Threads | py | Unity Physics | py sleeping on | Unity stabilized |
|---|---|---|---|---|---|
| Pile of 1,000 boxes | 1 | **1.01** | 2.27 | 0.05 | 2.06 |
| | 4 | **0.52** | 0.77 | 0.06 | 0.70 |
| | 32 | 0.65 | **0.60** | 0.08 | 0.59 |
| Pile of 10,000 boxes | 1 | **11.3** | 24.6 | 6.6 | 21.2 |
| | 4 | **4.6** | 7.2 | 2.6 | 6.3 |
| | 32 | 4.4 | **2.9** | 2.0 | 2.5 |
| Pile of 10,000 spheres | 1 | 11.6 | **11.0** | 12.1 | 11.9 |
| | 4 | 4.6 | **3.8** | 4.8 | 4.0 |
| | 32 | 2.6 | **1.8** | 2.7 | 1.9 |
| Pyramid of 210 boxes | 1 | **0.22** | 0.54 | 0.01 | 0.66 |
| | 4 | **0.19** | 0.24 | 0.03 | 0.27 |
| | 32 | **0.24** | 0.28 | 0.03 | 0.29 |
| Tower of 20 boxes | 1 | **0.012** | 0.042 | 0.002 | 0.040 |
| | 4 | **0.025** | 0.060 | 0.013 | 0.060 |
| | 32 | **0.022** | 0.139 | 0.010 | 0.137 |
| 50 ball-joint chains of 20 | 1 | 0.70 | **0.55** | | |
| | 4 | 0.54 | **0.24** | | |
| | 32 | 0.59 | **0.28** | | |
| 100,000 raycasts, 10,000 bodies | 1 | **22.4** | 50.7 | | |
| | 4 | **5.9** | 13.5 | | |
| | 32 | **1.1** | 2.6 | | |

The pile medians cover the whole 5 s run (falling, then settled). Unity gets slower once a pile settles, because it has more contacts to solve (1,000 boxes: 1.3 ms while falling, 2.6 ms settled); py does not. The sphere piles roll off the edge of the ground in both engines, so they measure speed only.

Stability checks, after 5 s (piles) or 10 s (the rest), the same for every thread count:

| Scene | Check | py | Unity Physics | py sleeping on | Unity stabilized |
|---|---|---|---|---|---|
| Pile of 1,000 boxes | fastest box at the end | 0.02 m/s | 2.8 m/s | 0 | 0.08 m/s |
| Pile of 10,000 boxes | fastest box at the end | 0.02 m/s | 7.1 m/s | 0 | 0.13 m/s |
| Pyramid of 210 boxes | top box drop | 0.03 m | 19 m (fell) | 0.03 m | 0.08 m |
| Tower of 20 boxes | top box drop, sideways | 0.72 m, 4.5 m | 19 m (fell) | 0.11 m, 0.01 m | 0.15 m, 0 |
| Ball-joint chains | worst gap, mean gap at end | 4.1 cm, 3 mm | 12.4 cm, 15 mm | | |

No body sank into the ground in either engine (the lowest box centre is 0.4995 to 0.4997 m for 0.5 m half boxes).

The raw table is [Results/2026-12-20-coreclr-i9-14900k.csv](Results/2026-12-20-coreclr-i9-14900k.csv).

## Conditions

- Unity 7000.0.0a23, Entities 7.0.0, Unity Physics 7.0.0, Burst on, a release (non-development) Linux player with CoreCLR, run with `-batchmode -nographics`. Intel i9-14900K (8 performance and 16 efficiency cores, 32 threads).
- py and Unity run in the same player process, one after the other, alternating which goes first each round, each in its own Entities world, built fresh for every run.
- Timestep 1/60 s, gravity 9.81, 4 solver iterations and 1 substep in both, friction 0.5, no restitution, linear damping 0.01 and angular damping 0.05 in both (py's defaults, and the defaults of Unity's authoring components). py's sleeping is off except in the "sleeping on" column. Each engine keeps its own collision tolerance (py 0.1 m, Unity 0.01 m). Unity boxes have the authoring default bevel radius of 5 cm, which is why hit normals differ by up to 2.3 degrees at box edges.
- Threads: `JobsUtility.JobWorkerCount` is set to threads minus 1, so the main thread plus the workers make the thread count. On 1 thread py steps with 1 worker and Unity with `MultiThreaded = 0`. On 4 threads py uses 4 workers and Unity runs multi-threaded. On 32, py picks its own worker count (`Workers = 0`) and Unity runs multi-threaded.
- Raycasts are a Burst `IJobParallelFor` on each side (py's job is compiled with `FloatMode.Strict` as py requires, Unity's with Burst defaults), closest hit, on 10,000 static and dynamic boxes and spheres, median of 9 casts of all 100,000 rays.
- Load: the box was idle when the run started (load 2.0). Another Unity job started on the same machine near the end (load 11.6 when the run finished), so the 32 thread rows are the least reliable. The 1 and 4 thread rows match an earlier run within 2 %.

What was not measured: an IL2CPP player. It built, but it never called the bench's entry point (a `RuntimeInitializeOnLoadMethod` in a package), even with `[Preserve]` and a `link.xml`, so every number here is CoreCLR. The entry point is now a `BenchRunner` component on a GameObject in the bench scene, which every scripting backend starts, and the build writes the `link.xml` under `Assets/`, where the linker reads it. py's own table in [docs/UNITY.md](../../docs/UNITY.md) shows py's Burst jobs at the same speed on CoreCLR and IL2CPP.

## Run it

1. Make a Unity 7 project and add to its `Packages/manifest.json`:
   ```json
   "com.iafahim.py": "file:/path/to/py/unity/com.iafahim.py",
   "com.iafahim.py.bench": "file:/path/to/py/benchmarks/Py.Unity.Bench",
   "com.unity.entities": "7.0.0",
   "com.unity.physics": "7.0.0"
   ```
2. Build the player. The build writes a scene with one `BenchRunner` object to `Assets/PyBench.unity` and a `link.xml` to `Assets/PyBench/`. `-pybench-backend coreclr` builds CoreCLR, anything else builds IL2CPP (with managed stripping set to Minimal):
   ```sh
   Unity -batchmode -nographics -quit -projectPath <project> -executeMethod Py.Unity.Bench.BuildBenchPlayer.Build -pybench-player <project>/Builds/coreclr/PyBench -pybench-backend coreclr -logFile build.log
   Unity -batchmode -nographics -quit -projectPath <project> -executeMethod Py.Unity.Bench.BuildBenchPlayer.Build -pybench-player <project>/Builds/il2cpp/PyBench -pybench-backend il2cpp -logFile build-il2cpp.log
   ```
   Each log ends with `pybench build Succeeded <backend> 0 errors`.
3. Run it on a quiet machine:
   ```sh
   <project>/Builds/coreclr/PyBench -batchmode -nographics -logFile run.log -pybench results.csv -pybench-rounds 3
   <project>/Builds/il2cpp/PyBench -batchmode -nographics -logFile run-il2cpp.log -pybench results-il2cpp.csv -pybench-rounds 3
   ```
   The log starts with `pybench entry point reached, backend il2cpp` (or `coreclr`), and the `env` row of the CSV names the backend. Without `-pybench` the player logs an error and exits with code 2.
   `-pybench-only <text>` runs only the scenes whose name contains the text, and `Py.Unity.Bench.BuildBenchPlayer.RunInEditor` runs the same code in a batch Editor (slower, safety checks on) for debugging.
