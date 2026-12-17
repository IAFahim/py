# Performance pass on the core step (`core/perf`)

## Method

- Machine: shared Firecracker VM, Intel Xeon at 2.10 GHz, 4 cores, AVX2 and AVX-512, Linux 6.18, .NET 10. Other agents built and tested on the same machine during the runs, so single numbers move by about 5 % and multi-thread numbers by much more; every table below was taken back to back in one quiet window unless it says otherwise.
- Scenario: `dotnet run -c Release --project benchmarks/Py.Bench -- solver [sizes] [w=N] [nosleep]`. Boxes dropped in 4 layers onto a ground box, 300 ticks at 60 Hz, default solver settings (1 substep x 4 TGS iterations). "Falling" is the mean of ticks 0 to 30 (it includes first-call JIT), "settled" the mean of the last 60 ticks. Every run verifies positions and speeds before it prints and reports 0 B allocated per warm step.
- Characters: `benchmarks/Py.Character.Bench 10000`.
- Profiles: `perf record -e cpu-clock -g` with `DOTNET_PerfMapEnabled=1 DOTNET_EnableWriteXorExecute=0` and `perf report -f`. JIT output read with `DOTNET_JitDisasm`.
- Hardware counters: `perf stat -e cycles,instructions,cache-misses,branch-misses` reports `<not supported>` for all four in this VM, with and without root, so there are no IPC or cache-miss numbers here. Software sampling (`cpu-clock`) works and is what the profiles use.

## Results

Main is `origin/main` at 8f01a55, measured in the same window (the 50,000 row in a later, quieter window). All rows 0 B warm allocation.

| Bodies | main settled ms | branch, 1 worker | branch, 4 workers | main falling ms | branch falling, 1 / 4 workers |
|---|---|---|---|---|---|
| 1,000 | 8.03 | 4.33 | 2.16 | 13.06 | 13.92 / 14.06 |
| 10,000 | 89.72 | 54.27 | 20.48 | 67.48 | 40.77 / 16.16 |
| 50,000 | not run | not run | 139.63 | not run | not run / 132.74 |
| 100,000 | 1079.03 | 620.74 | 213.33 | 842.43 | 475.54 / 189.97 |

Same scene with sleeping off (`nosleep`): 1,000 boxes 4.93 ms on 1 worker and 2.27 on 4; 10,000 boxes 55.87 and 20.42. In this scene few bodies sleep (757 of 1,000 and 9,056 of 10,000 stay awake: the pile is one connected island and some boxes keep sliding at 2 to 6 cm/s), so the gain is mostly the solver and broadphase work below. A resting stack sleeps fully and then costs only its bounds check.

While another agent's build held about one core, 10,000 boxes took 39.4 ms on 2 workers, 27.9 ms on 3 and 52.3 ms on 4: the spinning barrier falls back to blocking after about 160 spins, but four workers on three free cores still lose. Run with at most as many workers as free cores.

Characters, 10,000 capsules on a course (`Py.Character.Bench`):

| | main | branch |
|---|---|---|
| 1 worker, total ms per frame | 57.43 (broadphase 8.75) | 50.18 (broadphase 0.92) |
| 4 workers, total ms per frame | 24.18 (broadphase 8.62) | 16.70 (broadphase 0.97) |

### Step by step (1 worker, settled, same scene)

| Change | 1,000 | 10,000 |
|---|---|---|
| main at fee7bdc | 7.99 | 94.83 |
| Refit the dynamic tree, rebuild only on add/remove or when its surface area grows past 1.2x | 6.9 | 81 |
| SoA contact blocks of 4 manifolds, graph colouring, Vector128 solve | 5.10 | 60 to 64 |
| Islands and sleeping | 4.33 | 56.5 |
| Range kernels and `Step(workers)` at 1 worker | 4.33 | 54.3 |

### Tried and reverted

- 8-wide solver (pairs of 4-wide blocks in Vector256 with AVX unpack and shuffle): 10,000 boxes settled at about 69 ms against about 60 ms for 4-wide in three interleaved A/B runs. The gather/scatter and the doubled transposes cost more than the wider math saves. Reverted.
- Vector128 AABB test with child pre-test in `Bvh.Overlap`: its share of samples went from 9.67 % to 9.09 %, inside the noise. The traversal is bound by node cache misses, not by the compares. Reverted.
- Rebuild ratio 1.5 for the refit tree: the character frame got slower (48 to 50 ms against 45 ms at 1 worker) because the queries walk a looser tree. 1.15 was noisy; 1.2 kept.

## Profile, 10,000 boxes settled, 1 worker

| Before (main) | % | After (branch) | % |
|---|---|---|---|
| SolveContacts (scalar AoS) | 29.8 | ContactSolver.SolveBlocks (Vector128) | 24.6 |
| Bvh.Split (rebuild twice a step) | 9.8 | Contacts.BoxPair | 10.0 |
| PrepareContacts | 7.4 | Bvh.Overlap | 9.1 |
| Contacts.BoxPair | 6.5 | Contacts.Clip | 8.3 |
| WarmStart | 6.4 | StepKernels.Prepare | 5.7 |
| Bvh.Overlap | 6.3 | StepKernels.Pairs | 5.0 |
| Contacts.Clip | 5.6 | ContactSolver.WarmStartBlocks | 4.7 |
| Bvh.Build | 3.8 | Contacts.BoxFace | 3.1 |
| FindPairs | 3.4 | StepKernels.Integrate | 2.7 |

At 4 workers about a quarter of the samples are the barrier's spin (`Thread.SpinWait`, unsymbolised), waiting for the serial parts of the step.

## Sizes (bytes)

| Struct | Before | After |
|---|---|---|
| Solver data per manifold | `ContactConstraint` 76 + 4 x `SolverPoint` 184 = 812 | `ContactBlock` 1,344 per 4 manifolds = 336 |
| Per solver body, hot | `SolverBody` about 184 (one struct) | `BodyState` 64, one cache line: V, InvMass, W, Dp, Th |
| Per solver body, cold | | `SolverBody` 124 (inertia, rotations, com; read by prepare, joints and integrate) |
| `Motion` | 88 | 96 (`SleepTicks`, `SleepIsland`) |
| `TouchPair` | 12 | 40 (keeps the last point, normal and impulse so a sleeping pair can still report Stay) |
| `Body` 80, `Manifold` 112, `ContactPoint` 20, `TreeNode` 40, `PairInfo` 52, `WarmContact` 36 | | unchanged |

`ContactBlock` stores 4 manifolds as SoA lanes: body indices, normal, first tangent, inverse masses, the 6 unique entries of each inverse inertia, friction and restitution, then 15 per-point columns of 16 floats (4 points x 4 lanes). The second tangent is recomputed as n x t1. `StepShared` (832 B, cache-line aligned) and one 128 B `WorkerScratch` per worker are allocated once and grow only with the worker count.

## What changed

- Broadphase: `Bvh.Refit` walks nodes in reverse order (children have higher indices than parents), unions leaf items and children, and sums internal surface area; `World.FinishBroadphase` rebuilds only when bodies were added or removed or the cost passes 1.2x the built cost. `Broadphase.DynamicBounds` is the range kernel for bounds.
- Contact solver: greedy first-fit graph colouring over 64 colours with per-body 64-bit masks (static and kinematic bodies do not take a colour), manifolds packed into 4-lane `ContactBlock`s per colour, the rest solved lane by lane in an overflow colour. Within a colour no two lanes write the same body, so the Vector128 path (4x4 transposes with SSE unpack or AdvSimd zip, select-based clamps that mirror the scalar `a > b ? a : b`, no FMA) gives the same bits as the scalar path. Jacobians are recomputed from anchors each substep; padded lanes write nothing.
- Sleeping: per-body timers in `Motion`, deterministic union-find in solver order over touching contacts and joints, an island sleeps when all its bodies stayed under `Solver.SleepVelocity` (default 0.05 m/s with angular extent) for `Solver.SleepTime` (0.5 s) and none touches a moving kinematic body. Sleeping bodies skip bounds, pair finding, gathering, solving and integration; their warm contacts and touching pairs carry over. Islands wake on pushes, span edges, a moving body's swept bounds, joints to awake bodies, `Remove` of a neighbour and `SetStaticPose`.
- Parallel step: the wide phases are static range kernels (`StepKernels.Pairs`, `Narrow`, `Prepare`, `Gravity`, `Integrate`, `WriteBack`, `Broadphase.DynamicBounds`, `ContactSolver.*Blocks/*Lanes` per colour) that take job structs of native pointers. `World.Step(workers)` runs them on a static pool of plain threads with a generation barrier that spins, yields and then blocks on `Monitor.Wait`. Each worker writes into its own scratch and the main thread concatenates in range order; colours run with a barrier between them, and colours under 16 blocks per worker run on the main thread with no barrier. Any worker count gives the same bits as one (tested with 1 against 4, 1 against 3 on the scalar solver with an overflow colour, and a worker count that changes every step).

## Remaining hot spots and limits

- `SolveBlocks` is a quarter of a 1-worker step. The JIT keeps about 111 stack references in the Tier1 body even with 32 EVEX registers; splitting normal and friction passes or keeping fewer live tangents would cut the spills.
- Box-box narrowphase (`BoxPair`, `Clip`, `BoxFace`, `Convex.FromShape`) is about 23 %: no persistent manifolds, every pair is collided from scratch every step.
- Pair finding queries both trees per body (`Bvh.Overlap` 9 %, `Pairs` 5 %) and visits every dynamic pair twice; a tree-against-tree self traversal would halve it.
- Serial parts at 4 workers: colouring, the key sort, `StoreWarm`, sleep islands, events, gathering, tree refit and rebuild. They and the per-colour barriers cap 10,000 boxes at about 2.7x on 4 cores.
- No hardware counter data (see Method).
